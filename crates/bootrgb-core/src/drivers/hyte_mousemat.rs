// SPDX-License-Identifier: GPL-2.0-or-later
//
//! HYTE CNVS mousemat (50 LEDs), over its USB CDC ACM serial port.
//!
//! Ported from OpenRGB's `HYTEMousematController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! device list, the streaming packet and the firmware animation switch. The
//! Windows/macOS variant of the controller (which writes the same packets
//! to the serial port) and the Linux/FreeBSD variant (libusb bulk transfers
//! to endpoint 0x01 after detaching the kernel driver) share the protocol;
//! this port follows the serial-port variant.
//!
//! # Detection
//!
//! OpenRGB's Linux detector opens vendor 0x3402, product 0x0B00 or 0x0B01
//! (hardware revisions 1 and 2) with libusb, detaches the kernel driver and
//! claims interface 0. bootrgb never detaches a driver: it finds the
//! `/dev/ttyACM*` node of interface 0 of such a device through sysfs
//! (`/sys/class/tty/ttyACM*/device` is the interface, its parent the USB
//! device) and writes to the tty, which needs the `cdc_acm` module. Nothing
//! is opened or sent during detection; the tty is opened (and put in raw
//! mode, see `tty.rs`) at the first colour write.
//!
//! Device id: `usb:3402:<pid>:<serial or port path>`.
//!
//! # Colours
//!
//! Before the first frame the firmware animation is switched off (`FF DC 05
//! 00`), as OpenRGB's "Direct" mode does. Every frame is one 157-byte
//! packet: `FF EE 02 01 00 32 00` and 50 LEDs as green, red, blue, each
//! scaled to 72 % of the requested value (OpenRGB's `max_brightness`). The
//! firmware keeps showing the last frame; there is no save command.
//!
//! # Lighting modes
//!
//! OpenRGB's `RGBController_HYTEMousemat` has a single mode, "Direct" (value
//! 0, per-LED colours): its `DeviceUpdateMode` switches the firmware
//! animation off and `DeviceUpdateLEDs` streams a frame, which is what
//! `set_colors` does. The "Rainbow Wave" mode (firmware animation, value 1)
//! is commented out in OpenRGB because the mousemat cannot return to its
//! firmware animation after streaming; it is not ported.

use std::fs::File;
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::sysfs;

mod tty;

const VENDOR_ID: u16 = 0x3402;
/// Hardware revision 1 and 2, OpenRGB `HYTE_CNVS_HW_VER_1_PID` and `_2_`.
const PRODUCT_IDS: [u16; 2] = [0x0B00, 0x0B01];
/// OpenRGB's device name.
const NAME: &str = "HYTE CNVS";
/// OpenRGB claims interface 0 (the CDC control interface).
const INTERFACE: u8 = 0;

const LED_COUNT: usize = 50;
const PACKET_SIZE: usize = 157;
const MAX_BRIGHTNESS: u32 = 72;
const WRITE_TIMEOUT: Duration = Duration::from_secs(1);
const WRITE_RETRY: Duration = Duration::from_millis(1);

/// OpenRGB's `HYTE_CNVS_MODE_DIRECT`.
const MODE_DIRECT: u32 = 0;

/// The mode list of OpenRGB's `RGBController_HYTEMousemat`.
fn mousemat_modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()]
}

/// OpenRGB `FirmwareAnimationControl`.
fn animation_packet(enabled: bool) -> [u8; 4] {
    [0xFF, 0xDC, 0x05, u8::from(enabled)]
}

fn scale(value: u8) -> u8 {
    // At most 72 * 255 / 100 = 183
    (MAX_BRIGHTNESS * u32::from(value) / 100) as u8
}

/// OpenRGB `StreamingCommand`.
fn streaming_packet(colors: &[Rgb; LED_COUNT]) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];

    packet[..7].copy_from_slice(&[0xFF, 0xEE, 0x02, 0x01, 0x00, 0x32, 0x00]);

    for (index, color) in colors.iter().enumerate() {
        let offset = 7 + index * 3;
        packet[offset] = scale(color.g);
        packet[offset + 1] = scale(color.r);
        packet[offset + 2] = scale(color.b);
    }

    packet
}

/// A USB serial node of a supported mousemat.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Found {
    node: PathBuf,
    product_id: u16,
    /// `usb:<vid>:<pid>:<serial or port path>`.
    id: String,
    /// Port path of the USB device, e.g. `1-2.3`.
    port: String,
}

/// Lists the supported mousemats' `ttyACM` nodes below `sys_root` (`/sys`),
/// sorted by node name.
fn enumerate(sys_root: &Path, dev_root: &Path) -> Vec<Found> {
    let Ok(entries) = std::fs::read_dir(sys_root.join("class/tty")) else {
        return Vec::new();
    };

    let mut found: Vec<Found> = entries
        .flatten()
        .filter_map(|entry| {
            let name = entry.file_name().into_string().ok()?;

            if !name.starts_with("ttyACM") {
                return None;
            }

            let interface = std::fs::canonicalize(entry.path().join("device")).ok()?;
            let number = sysfs::read_string(interface.join("bInterfaceNumber"))?;

            if u8::from_str_radix(number.trim(), 16).ok()? != INTERFACE {
                return None;
            }

            let device = interface.parent()?;
            let vendor_id = sysfs::read_hex_u16(device.join("idVendor"))?;
            let product_id = sysfs::read_hex_u16(device.join("idProduct"))?;

            if vendor_id != VENDOR_ID || !PRODUCT_IDS.contains(&product_id) {
                return None;
            }

            let port = device.file_name()?.to_str()?.to_string();
            let serial = sysfs::read_string(device.join("serial")).unwrap_or_default();
            let suffix = if serial.trim().is_empty() {
                port.as_str()
            } else {
                serial.trim()
            };

            Some(Found {
                node: dev_root.join(&name),
                product_id,
                id: format!("usb:{vendor_id:04x}:{product_id:04x}:{suffix}"),
                port,
            })
        })
        .collect();

    found.sort_by(|a, b| a.node.cmp(&b.node));
    found
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(HyteMousemat)]
}

struct HyteMousemat;

impl Driver for HyteMousemat {
    fn name(&self) -> &'static str {
        "hyte_mousemat"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for found in enumerate(Path::new("/sys"), Path::new("/dev")) {
            if !ctx.claim(found.node.display().to_string()) {
                continue;
            }

            let same = devices
                .iter()
                .filter(|device| {
                    device.info().id == found.id
                        || device.info().id.starts_with(&format!("{}#", found.id))
                })
                .count();
            let id = if same == 0 {
                found.id.clone()
            } else {
                format!("{}#{}", found.id, same + 1)
            };

            devices.push(Box::new(Mousemat {
                info: DeviceInfo {
                    id,
                    name: NAME.to_string(),
                    vendor: "HYTE".to_string(),
                    kind: DeviceKind::Other,
                    location: format!(
                        "{:04x}:{:04x}, {} ({})",
                        VENDOR_ID,
                        found.product_id,
                        found.node.display(),
                        found.port
                    ),
                    driver: self.name().to_string(),
                    zones: vec![ZoneInfo::fixed("Mousemat", LED_COUNT)],
                },
                node: found.node,
                port: None,
                animation_off: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_from(controller, enumerate(Path::new("/sys"), Path::new("/dev")))
    }
}

/// Maps an OpenRGB controller onto one of the mousemats found. OpenRGB's
/// location is only `<vid>:<pid>`, so the mapping works when exactly one
/// mousemat of that product is present.
fn import_from(controller: &OpenRgbController, found: Vec<Found>) -> Option<DeviceConfig> {
    if controller.name != NAME {
        return None;
    }

    let (vendor, product) = controller.location.split_once(':')?;

    if u16::from_str_radix(vendor, 16).ok()? != VENDOR_ID {
        return None;
    }

    let product_id = u16::from_str_radix(product, 16).ok()?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    let mut matching = found
        .into_iter()
        .filter(|found| found.product_id == product_id);
    let found = matching.next()?;

    if matching.next().is_some() {
        return None;
    }

    Some(DeviceConfig::new(found.id, NAME, colors))
}

struct Mousemat {
    info: DeviceInfo,
    node: PathBuf,
    /// The open raw tty, once the first frame is written.
    port: Option<File>,
    animation_off: bool,
}

/// Writes all of `packet` to a non-blocking port, retrying `WouldBlock`
/// for up to `timeout`.
fn write_packet(port: &mut dyn Write, packet: &[u8], timeout: Duration) -> io::Result<()> {
    let start = Instant::now();
    let mut written = 0;

    while written < packet.len() {
        match port.write(&packet[written..]) {
            Ok(0) => return Err(io::ErrorKind::WriteZero.into()),
            Ok(count) => written += count,
            Err(err) if err.kind() == io::ErrorKind::WouldBlock => {
                if start.elapsed() >= timeout {
                    return Err(io::ErrorKind::TimedOut.into());
                }

                thread::sleep(WRITE_RETRY);
            }
            Err(err) if err.kind() == io::ErrorKind::Interrupted => {}
            Err(err) => return Err(err),
        }
    }

    Ok(())
}

/// Switches the firmware animation off once, then streams the frame.
fn send_frame(
    port: &mut dyn Write,
    animation_off: &mut bool,
    colors: &[Rgb; LED_COUNT],
) -> io::Result<()> {
    if !*animation_off {
        write_packet(port, &animation_packet(false), WRITE_TIMEOUT)?;
        *animation_off = true;
    }

    write_packet(port, &streaming_packet(colors), WRITE_TIMEOUT)
}

impl Device for Mousemat {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let frame: &[Rgb; LED_COUNT] = colors.try_into().map_err(|_| {
            Error::protocol(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            ))
        })?;
        let context = format!("writing the colours to {}", self.info.name);

        if self.port.is_none() {
            let port = tty::open_raw(&self.node)
                .map_err(|err| Error::io(format!("opening {}", self.node.display()), err))?;
            self.port = Some(port);
        }

        let port = self.port.as_mut().expect("opened above");

        send_frame(port, &mut self.animation_off, frame).map_err(|err| Error::io(context, err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mousemat_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let _ = settings;

        match index {
            // "Direct": animation off, then the frame
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            ))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;
    use std::os::unix::fs::symlink;

    #[test]
    fn the_only_mode_is_direct() {
        let modes = mousemat_modes();
        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].defaults.color_mode, crate::mode::ColorMode::PerLed);
        assert!(!modes[0].has_speed() && !modes[0].has_brightness());
    }

    #[test]
    fn animation_packet_matches_openrgb() {
        assert_eq!(animation_packet(false), [0xFF, 0xDC, 0x05, 0x00]);
        assert_eq!(animation_packet(true), [0xFF, 0xDC, 0x05, 0x01]);
    }

    #[test]
    fn scaling_is_72_percent_rounded_down() {
        assert_eq!(scale(0), 0);
        assert_eq!(scale(100), 72);
        assert_eq!(scale(255), 183);
        assert_eq!(scale(1), 0);
    }

    #[test]
    fn streaming_packet_is_green_red_blue() {
        let mut colors = [Rgb::BLACK; LED_COUNT];
        colors[0] = Rgb::new(100, 50, 200);
        colors[49] = Rgb::new(255, 255, 255);

        let packet = streaming_packet(&colors);

        assert_eq!(packet.len(), 157);
        assert_eq!(&packet[..7], &[0xFF, 0xEE, 0x02, 0x01, 0x00, 0x32, 0x00]);
        // g, r, b
        assert_eq!(&packet[7..10], &[scale(50), scale(100), scale(200)]);
        assert_eq!(&packet[154..157], &[183, 183, 183]);
        assert!(packet[10..154].iter().all(|byte| *byte == 0));
    }

    #[derive(Default)]
    struct Chunky {
        written: Vec<u8>,
        calls: usize,
    }

    impl Write for Chunky {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            self.calls += 1;

            match self.calls {
                1 => Err(io::ErrorKind::WouldBlock.into()),
                _ => {
                    let count = buf.len().min(40);
                    self.written.extend_from_slice(&buf[..count]);
                    Ok(count)
                }
            }
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn partial_and_blocked_writes_are_completed() {
        let mut port = Chunky::default();
        let packet = streaming_packet(&[Rgb::WHITE; LED_COUNT]);

        write_packet(&mut port, &packet, Duration::from_secs(1)).unwrap();

        assert_eq!(port.written, packet.to_vec());
        assert!(port.calls > 2);
    }

    struct Stuck;

    impl Write for Stuck {
        fn write(&mut self, _buf: &[u8]) -> io::Result<usize> {
            Err(io::ErrorKind::WouldBlock.into())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn a_stuck_port_times_out() {
        let err = write_packet(&mut Stuck, &[1, 2, 3], Duration::from_millis(5)).unwrap_err();
        assert_eq!(err.kind(), io::ErrorKind::TimedOut);
    }

    #[test]
    fn the_animation_is_switched_off_once() {
        let mut port: Vec<u8> = Vec::new();
        let mut off = false;
        let colors = [Rgb::new(1, 2, 3); LED_COUNT];

        send_frame(&mut port, &mut off, &colors).unwrap();
        assert_eq!(port.len(), 4 + PACKET_SIZE);
        assert_eq!(&port[..4], &[0xFF, 0xDC, 0x05, 0x00]);

        send_frame(&mut port, &mut off, &colors).unwrap();
        assert_eq!(port.len(), 4 + 2 * PACKET_SIZE);
    }

    fn found(product_id: u16, port: &str) -> Found {
        Found {
            node: PathBuf::from("/dev/ttyACM0"),
            product_id,
            id: format!("usb:3402:{product_id:04x}:{port}"),
            port: port.to_string(),
        }
    }

    #[test]
    fn imports_when_the_product_is_unambiguous() {
        let controller = OpenRgbController {
            name: NAME.to_string(),
            location: "3402:0b00".to_string(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };

        let config = import_from(
            &controller,
            vec![found(0x0B00, "1-2"), found(0x0B01, "1-3")],
        );
        assert_eq!(config.map(|c| c.id), Some("usb:3402:0b00:1-2".to_string()));

        // Two mousemats of the product, none, or a foreign controller
        let two = vec![found(0x0B00, "1-2"), found(0x0B00, "1-3")];
        assert!(import_from(&controller, two).is_none());
        assert!(import_from(&controller, vec![found(0x0B01, "1-3")]).is_none());

        let other = OpenRgbController {
            location: "1234:0b00".to_string(),
            ..controller
        };
        assert!(import_from(&other, vec![found(0x0B00, "1-2")]).is_none());
    }

    /// A scratch directory below the temporary directory.
    fn scratch(label: &str) -> PathBuf {
        let base = std::env::temp_dir();
        let base = if base.is_absolute() {
            base
        } else {
            PathBuf::from("/tmp")
        };
        let dir = base.join(format!("bootrgb-hyte-{label}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// Builds `/sys/devices/.../<port>/<port>:1.<interface>` and the
    /// `class/tty/<tty>/device` link.
    fn fake_tty(
        sys: &Path,
        tty: &str,
        port: &str,
        ids: (&str, &str),
        interface: &str,
        serial: &str,
    ) {
        let device = sys.join("devices/pci0/usb1").join(port);
        let iface = device.join(format!("{port}:1.{interface}"));
        fs::create_dir_all(&iface).unwrap();
        fs::write(device.join("idVendor"), format!("{}\n", ids.0)).unwrap();
        fs::write(device.join("idProduct"), format!("{}\n", ids.1)).unwrap();
        fs::write(iface.join("bInterfaceNumber"), format!("0{interface}\n")).unwrap();

        if !serial.is_empty() {
            fs::write(device.join("serial"), format!("{serial}\n")).unwrap();
        }

        let class = sys.join("class/tty").join(tty);
        fs::create_dir_all(&class).unwrap();
        symlink(&iface, class.join("device")).unwrap();
    }

    #[test]
    fn finds_the_supported_nodes_through_sysfs() {
        let sys = scratch("sys");
        fake_tty(&sys, "ttyACM0", "1-2", ("3402", "0b00"), "0", "");
        fake_tty(&sys, "ttyACM1", "1-3", ("3402", "0b01"), "0", "CNVS123");
        // The data interface, another vendor, another product, a plain tty
        fake_tty(&sys, "ttyACM2", "1-4", ("3402", "0b00"), "1", "");
        fake_tty(&sys, "ttyACM3", "1-5", ("1234", "0b00"), "0", "");
        fake_tty(&sys, "ttyACM4", "1-6", ("3402", "0b02"), "0", "");
        fake_tty(&sys, "ttyUSB0", "1-7", ("3402", "0b00"), "0", "");

        let found = enumerate(&sys, Path::new("/dev"));

        assert_eq!(
            found,
            vec![
                Found {
                    node: PathBuf::from("/dev/ttyACM0"),
                    product_id: 0x0B00,
                    id: "usb:3402:0b00:1-2".to_string(),
                    port: "1-2".to_string(),
                },
                Found {
                    node: PathBuf::from("/dev/ttyACM1"),
                    product_id: 0x0B01,
                    id: "usb:3402:0b01:CNVS123".to_string(),
                    port: "1-3".to_string(),
                },
            ]
        );

        let _ = fs::remove_dir_all(&sys);
    }
}
