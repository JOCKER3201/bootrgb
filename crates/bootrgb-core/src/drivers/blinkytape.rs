// SPDX-License-Identifier: GPL-2.0-or-later
//
//! BlinkyTape USB LED strips (Blinkinlabs), USB 1D50:605E, driven over the
//! USB serial port.
//!
//! Ported from OpenRGB 1.1 `Controllers/BlinkyTapeController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `BlinkyTapeControllerDetect.cpp`, `BlinkyTapeController`,
//! `RGBController_BlinkyTape` and `serial_port/find_usb_serial_port_linux`.
//!
//! Detection: every entry of `/sys/class/tty` whose symlink leads through
//! a USB interface is looked at; when the parent USB device has
//! `idVendor` 1d50 and `idProduct` 605e, `/dev/<tty name>` is a BlinkyTape.
//! Detection only reads sysfs; the port is not opened until the first
//! colour write (OpenRGB opens it right away).
//!
//! The strip has one zone, "Addressable RGB Header", 0-512 LEDs. OpenRGB
//! starts with 0 LEDs and lets the user set the length; bootrgb starts with
//! 60, the length of the BlinkyTape strip, and `zone_sizes` in the
//! configuration sets the real one (resizing only changes how many LEDs
//! bootrgb writes; the strip is not told).
//!
//! Protocol (115200 baud serial, 8N1): the LED colours as `R G B` bytes in
//! LED order, each value limited to 254, followed by the byte 0xFF which
//! ends the frame.
//!
//! Serial setup: OpenRGB configures the port with termios. The core crate
//! has no termios layer and this module must not add `unsafe`, so the port
//! is configured by running `stty 115200 raw -echo -hupcl clocal cs8
//! -cstopb -crtscts` with the port as its standard input (this works with
//! both the GNU and the BSD/chimerautils `stty`). `-hupcl` keeps the
//! board from seeing a hang-up when `bootrgb apply` exits. Core change
//! wanted: a small `serial` module with raw 8N1 setup, and a `serial:` id
//! scheme in `config::wait_for_devices`, which now treats `serial:` ids as
//! present at once.
//!
//! Modes: OpenRGB lists only "Direct" (per-LED colours) and its
//! `DeviceUpdateMode` sends nothing; `set_mode` writes the colours like
//! `set_colors` does (OpenRGB's `DeviceUpdateLEDs`).
//!
//! Id: `serial:1d50:605e:<USB device name>` (for example `1-2.3`, the USB
//! port path, so it does not depend on the `ttyACM` number).

use std::fs::{self, File, OpenOptions};
use std::io::{self, Write};
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::sysfs;

const DRIVER_NAME: &str = "blinkytape";
const VENDOR_ID: u16 = 0x1D50;
const PRODUCT_ID: u16 = 0x605E;

const ZONE_NAME: &str = "Addressable RGB Header";
const DEFAULT_LEDS: usize = 60;
const MAX_LEDS: usize = 512;

/// 255 ends a frame, so it cannot be a colour value.
const MAX_VALUE: u8 = 254;
const END_OF_FRAME: u8 = 0xFF;

const SYS_TTY: &str = "/sys/class/tty";
const SYS_USB_DEVICES: &str = "/sys/bus/usb/devices";

/// `O_NOCTTY` and `O_NONBLOCK` for the architectures that use the generic
/// values; elsewhere the port is opened without them.
#[cfg(any(
    target_arch = "x86",
    target_arch = "x86_64",
    target_arch = "arm",
    target_arch = "aarch64",
    target_arch = "riscv32",
    target_arch = "riscv64",
    target_arch = "loongarch64",
    target_arch = "powerpc",
    target_arch = "powerpc64",
    target_arch = "s390x"
))]
mod open_flags {
    pub const NOCTTY: i32 = 0o400;
    pub const NONBLOCK: i32 = 0o4000;
}

#[cfg(not(any(
    target_arch = "x86",
    target_arch = "x86_64",
    target_arch = "arm",
    target_arch = "aarch64",
    target_arch = "riscv32",
    target_arch = "riscv64",
    target_arch = "loongarch64",
    target_arch = "powerpc",
    target_arch = "powerpc64",
    target_arch = "s390x"
)))]
mod open_flags {
    pub const NOCTTY: i32 = 0;
    pub const NONBLOCK: i32 = 0;
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(BlinkyTapeDriver)]
}

/// A BlinkyTape's serial port.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Port {
    /// `/dev/ttyACM0`.
    node: PathBuf,
    /// Name of the USB device in sysfs, e.g. `1-2.3`.
    usb_device: String,
}

impl Port {
    fn id(&self) -> String {
        format!(
            "serial:{VENDOR_ID:04x}:{PRODUCT_ID:04x}:{}",
            self.usb_device
        )
    }
}

/// The name of the USB device behind a `/sys/class/tty/<name>` symlink
/// target such as
/// `../../devices/pci0000:00/0000:00:14.0/usb1/1-2/1-2.3/1-2.3:1.0/tty/ttyACM0`:
/// the path component before the first USB interface (`1-2.3:1.0`) that
/// follows the `usbN` root hub.
fn usb_device_of(link: &str) -> Option<String> {
    let components: Vec<&str> = link.split('/').collect();
    let root = components.iter().position(|component| {
        component
            .strip_prefix("usb")
            .is_some_and(|rest| !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()))
    })?;
    let interface = components[root..]
        .iter()
        .position(|component| component.contains(':'))?
        + root;

    // The root hub itself has no interface before the device
    (interface > root + 1).then(|| components[interface - 1].to_string())
}

fn is_blinkytape(vendor: Option<u16>, product: Option<u16>) -> bool {
    vendor == Some(VENDOR_ID) && product == Some(PRODUCT_ID)
}

/// OpenRGB `find_usb_serial_port(0x1D50, 0x605E)`.
fn find_ports() -> Vec<Port> {
    let Ok(entries) = fs::read_dir(SYS_TTY) else {
        return Vec::new();
    };
    let mut names: Vec<String> = entries
        .filter_map(Result::ok)
        .map(|entry| entry.file_name().to_string_lossy().into_owned())
        .collect();
    names.sort();

    names
        .into_iter()
        .filter_map(|name| {
            let link = fs::read_link(Path::new(SYS_TTY).join(&name)).ok()?;
            let usb_device = usb_device_of(&link.to_string_lossy())?;
            let usb_dir = Path::new(SYS_USB_DEVICES).join(&usb_device);
            let vendor = sysfs::read_hex_u16(usb_dir.join("idVendor"));
            let product = sysfs::read_hex_u16(usb_dir.join("idProduct"));

            is_blinkytape(vendor, product).then(|| Port {
                node: Path::new("/dev").join(name),
                usb_device,
            })
        })
        .collect()
}

/// One frame: the colours in RGB order, limited to 254, then 0xFF.
fn frame(colors: &[Rgb]) -> Vec<u8> {
    let mut data = Vec::with_capacity(colors.len() * 3 + 1);

    for color in colors {
        data.extend([color.r, color.g, color.b].map(|value| value.min(MAX_VALUE)));
    }

    data.push(END_OF_FRAME);
    data
}

/// Where frames go.
trait Sink: Send {
    fn send(&mut self, data: &[u8]) -> io::Result<()>;
}

/// The serial port, configured and opened on first use.
struct SerialPort {
    node: PathBuf,
    file: Option<File>,
}

impl SerialPort {
    fn configure(&self) -> io::Result<()> {
        let port = OpenOptions::new()
            .read(true)
            .custom_flags(open_flags::NOCTTY | open_flags::NONBLOCK)
            .open(&self.node)?;
        let status = Command::new("stty")
            .args([
                "115200", "raw", "-echo", "-hupcl", "clocal", "cs8", "-cstopb", "-crtscts",
            ])
            .stdin(Stdio::from(port))
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status()
            .map_err(|err| io::Error::new(err.kind(), format!("cannot run stty: {err}")))?;

        if status.success() {
            Ok(())
        } else {
            Err(io::Error::other(format!(
                "stty failed on {} ({status})",
                self.node.display()
            )))
        }
    }
}

impl Sink for SerialPort {
    fn send(&mut self, data: &[u8]) -> io::Result<()> {
        if self.file.is_none() {
            self.configure()?;
            self.file = Some(
                OpenOptions::new()
                    .write(true)
                    .custom_flags(open_flags::NOCTTY)
                    .open(&self.node)?,
            );
        }

        match self.file.as_mut() {
            Some(file) => file.write_all(data),
            None => Err(io::Error::other("serial port not open")),
        }
    }
}

struct BlinkyTapeDriver;

impl Driver for BlinkyTapeDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for port in find_ports() {
            if !ctx.claim(port.node.display().to_string()) {
                continue;
            }

            devices.push(Box::new(BlinkyTape::new(
                &port,
                SerialPort {
                    node: port.node.clone(),
                    file: None,
                },
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != "BlinkyTape" || controller.vendor != "Blinkinlabs" {
            return None;
        }

        let node = controller.location.strip_prefix("COM: ")?.trim();
        let port = find_ports()
            .into_iter()
            .find(|port| port.node.as_os_str() == node)?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        let mut config = DeviceConfig::new(port.id(), "BlinkyTape", colors);
        config.zone_sizes = controller.zone_sizes();
        Some(config)
    }
}

struct BlinkyTape<S: Sink> {
    info: DeviceInfo,
    sink: S,
}

impl<S: Sink> BlinkyTape<S> {
    fn new(port: &Port, sink: S) -> BlinkyTape<S> {
        BlinkyTape {
            info: DeviceInfo {
                id: port.id(),
                name: "BlinkyTape".to_string(),
                vendor: "Blinkinlabs".to_string(),
                kind: DeviceKind::LedStrip,
                location: format!("COM: {}", port.node.display()),
                driver: DRIVER_NAME.to_string(),
                zones: vec![ZoneInfo::resizable(ZONE_NAME, DEFAULT_LEDS, 0, MAX_LEDS)],
            },
            sink,
        }
    }
}

impl<S: Sink> Device for BlinkyTape<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        self.sink
            .send(&frame(colors))
            .map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            ))),
        }
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        if zone != 0 {
            return Err(Error::unsupported(format!(
                "{} has no zone {zone}",
                self.info.name
            )));
        }

        if leds > MAX_LEDS {
            return Err(Error::unsupported(format!(
                "{} takes at most {MAX_LEDS} LEDs, not {leds}",
                self.info.name
            )));
        }

        self.info.zones[0].led_count = leds;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Recorder {
        frames: Vec<Vec<u8>>,
    }

    impl Sink for Recorder {
        fn send(&mut self, data: &[u8]) -> io::Result<()> {
            self.frames.push(data.to_vec());
            Ok(())
        }
    }

    fn port() -> Port {
        Port {
            node: PathBuf::from("/dev/ttyACM0"),
            usb_device: "1-2.3".into(),
        }
    }

    #[test]
    fn finds_the_usb_device_behind_a_tty() {
        let link = "../../devices/pci0000:00/0000:00:14.0/usb1/1-2/1-2.3/1-2.3:1.0/tty/ttyACM0";
        assert_eq!(usb_device_of(link).as_deref(), Some("1-2.3"));

        let direct = "../../devices/pci0000:00/0000:00:14.0/usb3/3-1/3-1:1.0/tty/ttyACM1";
        assert_eq!(usb_device_of(direct).as_deref(), Some("3-1"));

        // Not USB, and a link that stops at the root hub
        assert_eq!(
            usb_device_of("../../devices/platform/serial8250/tty/ttyS0"),
            None
        );
        assert_eq!(
            usb_device_of("../../devices/pci0000:00/usb1/1-0:1.0/tty/x"),
            None
        );
    }

    #[test]
    fn matches_the_ids() {
        assert!(is_blinkytape(Some(0x1D50), Some(0x605E)));
        assert!(!is_blinkytape(Some(0x1D50), Some(0x6018)));
        assert!(!is_blinkytape(None, Some(0x605E)));
    }

    #[test]
    fn frame_limits_values_and_ends_with_ff() {
        assert_eq!(
            frame(&[Rgb::new(255, 128, 0), Rgb::new(254, 1, 255)]),
            [254, 128, 0, 254, 1, 254, 0xFF]
        );
        assert_eq!(frame(&[]), [0xFF]);
    }

    #[test]
    fn device_defaults_and_resizing() {
        let mut tape = BlinkyTape::new(&port(), Recorder::default());

        assert_eq!(tape.info().id, "serial:1d50:605e:1-2.3");
        assert_eq!(tape.info().led_count(), 60);
        assert_eq!(tape.info().zones[0].resizable, Some((0, 512)));

        tape.resize_zone(0, 3).unwrap();
        assert_eq!(tape.info().led_count(), 3);
        assert!(tape.resize_zone(0, 513).is_err());
        assert!(tape.resize_zone(1, 3).is_err());

        tape.set_colors(&[Rgb::new(1, 2, 3); 3]).unwrap();
        assert_eq!(tape.sink.frames, [vec![1, 2, 3, 1, 2, 3, 1, 2, 3, 0xFF]]);
        assert!(tape.set_colors(&[Rgb::WHITE]).is_err());
    }

    #[test]
    fn direct_is_the_only_mode() {
        let mut tape = BlinkyTape::new(&port(), Recorder::default());
        let modes = tape.modes();

        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        tape.resize_zone(0, 2).unwrap();
        tape.set_mode(0, &modes[0].defaults, &[Rgb::new(9, 8, 7); 2])
            .unwrap();
        tape.set_colors(&[Rgb::new(9, 8, 7); 2]).unwrap();
        assert_eq!(tape.sink.frames[0], tape.sink.frames[1]);
        assert!(tape.set_mode(1, &modes[0].defaults, &[]).is_err());
    }

    #[test]
    fn zero_leds_send_an_empty_frame() {
        let mut tape = BlinkyTape::new(&port(), Recorder::default());

        tape.resize_zone(0, 0).unwrap();
        tape.set_colors(&[]).unwrap();
        assert_eq!(tape.sink.frames, [vec![0xFF]]);
    }
}
