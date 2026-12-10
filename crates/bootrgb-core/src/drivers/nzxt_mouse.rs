// SPDX-License-Identifier: GPL-2.0-or-later
//
//! NZXT Lift mouse, USB 1E71:2100.
//!
//! Ported from OpenRGB 1.1 `Controllers/NZXTMouseController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `NZXTMouseControllerDetect.cpp`, `NZXTMouseController` and
//! `RGBController_NZXTMouse`.
//!
//! Matching, as `REGISTER_HID_DETECTOR_IPU("NZXT Lift", ..., 0x1E71, 0x2100,
//! 0, 0xFFCA, 1)`: vendor 0x1E71, product 0x2100, interface 0 and a node
//! with usage page 0xFFCA, usage 0x01.
//!
//! LEDs: six, in the zones "Left" (3) and "Right" (3), like OpenRGB's
//! "Left LED 0-2" and "Right LED 0-2".
//!
//! Protocol: one 64-byte output report (report id 0x43) written to the
//! node:
//!
//! ```text
//! 43 AE 00 10 02 3F ...          bytes 0-5, 6-23 zero
//! [24] = 06
//! [25..28] = colour 2   [29..32] = colour 1   [33..36] = colour 0
//! [37..40] = colour 3   [41..44] = colour 4   [45..48] = colour 5
//! ```
//!
//! where each colour is `R G B` followed by a zero byte (colour 0 is the
//! first LED of the Left zone, colour 5 the last one of the Right zone).
//! The mouse has only this direct mode. OpenRGB lists one mode, "Direct"
//! (value 0xFFFF, per-LED colours), and its `DeviceUpdateMode` sends the
//! same packet, so `set_mode` is `set_colors`.
//!
//! Detection write: OpenRGB sends a firmware request (`43 81 00 01`) and
//! reads until the `43 86` answer arrives, then shows the version. bootrgb
//! does the same except in a dry run, with at most 16 reads of 250 ms each
//! (OpenRGB would wait forever); the version goes into the location text.

use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "nzxt_mouse";
const VENDOR_ID: u16 = 0x1E71;
const PRODUCT_ID_LIFT: u16 = 0x2100;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0xFFCA;
const USAGE: u16 = 0x01;

const DEVICE_NAME: &str = "NZXT Lift";
const PACKET_LENGTH: usize = 64;
const LED_COUNT: usize = 6;

/// OpenRGB's value of the only mode, "Direct".
const MODE_DIRECT: u32 = 0xFFFF;

const FIRMWARE_ATTEMPTS: usize = 16;
const FIRMWARE_TIMEOUT: Duration = Duration::from_millis(250);

/// Byte offsets of the `R G B` triple of LED 0-5 in the direct packet.
const COLOR_OFFSETS: [usize; LED_COUNT] = [33, 29, 25, 37, 41, 45];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(NzxtMouse)]
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID_LIFT)
        && node.interface_number == Some(INTERFACE)
        && node.has_usage(USAGE_PAGE, USAGE)
}

/// OpenRGB `SetLEDs`.
fn direct_packet(colors: &[Rgb; LED_COUNT]) -> [u8; PACKET_LENGTH] {
    let mut buffer = [0u8; PACKET_LENGTH];

    buffer[0x00] = 0x43;
    buffer[0x01] = 0xAE;
    buffer[0x03] = 0x10;
    buffer[0x04] = 0x02;
    buffer[0x05] = 0x3F;
    buffer[24] = 0x06;

    for (color, &offset) in colors.iter().zip(COLOR_OFFSETS.iter()) {
        buffer[offset] = color.r;
        buffer[offset + 1] = color.g;
        buffer[offset + 2] = color.b;
    }

    buffer
}

fn firmware_request() -> [u8; PACKET_LENGTH] {
    let mut buffer = [0u8; PACKET_LENGTH];

    buffer[0x00] = 0x43;
    buffer[0x01] = 0x81;
    buffer[0x03] = 0x01;
    buffer
}

/// The `major.minor.patch` of a `43 86` answer.
fn parse_firmware(report: &[u8]) -> Option<String> {
    match report {
        [0x43, 0x86, _, major, minor, patch, ..] => Some(format!("{major}.{minor}.{patch}")),
        _ => None,
    }
}

/// What the device needs from the HID layer.
trait Link: Send {
    fn write(&mut self, data: &[u8]) -> std::io::Result<()>;
    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> std::io::Result<usize>;
}

impl Link for HidDevice {
    fn write(&mut self, data: &[u8]) -> std::io::Result<()> {
        HidDevice::write(self, data).map(|_| ())
    }

    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> std::io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

/// OpenRGB `SendFirmwareRequest`, with a bounded wait.
fn read_firmware(link: &mut dyn Link) -> Option<String> {
    link.write(&firmware_request()).ok()?;

    let mut buffer = [0u8; PACKET_LENGTH];

    for _ in 0..FIRMWARE_ATTEMPTS {
        match link.read(&mut buffer, FIRMWARE_TIMEOUT) {
            Ok(length) if length > 0 => {
                if let Some(version) = parse_firmware(&buffer[..length]) {
                    return Some(version);
                }
            }
            Ok(_) => {}
            Err(_) => return None,
        }
    }

    None
}

fn build_info(node: &HidDeviceInfo, firmware: Option<&str>) -> DeviceInfo {
    let mut location = node.location();

    if let Some(version) = firmware {
        location = format!("{location}, firmware {version}");
    }

    DeviceInfo {
        id: node.stable_id(),
        name: DEVICE_NAME.to_string(),
        vendor: "NZXT".to_string(),
        kind: DeviceKind::Mouse,
        location,
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Left", 3), ZoneInfo::fixed("Right", 3)],
    }
}

struct NzxtMouse;

impl Driver for NzxtMouse {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_candidate(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let mut link = match node.open() {
                Ok(link) => link,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            let firmware = if ctx.dry_run {
                None
            } else {
                read_firmware(&mut link)
            };

            devices.push(Box::new(Lift {
                info: build_info(&node, firmware.as_deref()),
                link,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB NZXT mouse controller to the id of the node its location
/// names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != DEVICE_NAME || controller.vendor != "NZXT" {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

    if colors.len() != LED_COUNT {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), DEVICE_NAME, colors))
}

struct Lift<L: Link> {
    info: DeviceInfo,
    link: L,
}

impl<L: Link> Device for Lift<L> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let colors: &[Rgb; LED_COUNT] = colors.try_into().map_err(|_| {
            Error::protocol(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            ))
        })?;

        self.link
            .write(&direct_packet(colors))
            .map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        vec![ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()]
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
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use std::path::PathBuf;

    fn node(interface: Option<u8>) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw8"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID_LIFT,
            interface_number: interface,
            serial: "ABC123".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-4/input0".into(),
            usages: vec![HidUsage {
                page: USAGE_PAGE,
                usage: USAGE,
            }],
        }
    }

    struct Scripted {
        written: Vec<Vec<u8>>,
        answers: Vec<Vec<u8>>,
    }

    impl Link for Scripted {
        fn write(&mut self, data: &[u8]) -> std::io::Result<()> {
            self.written.push(data.to_vec());
            Ok(())
        }

        fn read(&mut self, buffer: &mut [u8], _timeout: Duration) -> std::io::Result<usize> {
            if self.answers.is_empty() {
                return Ok(0);
            }

            let answer = self.answers.remove(0);
            buffer[..answer.len()].copy_from_slice(&answer);
            Ok(answer.len())
        }
    }

    #[test]
    fn matches_interface_zero_only() {
        assert!(is_candidate(&node(Some(0))));
        assert!(!is_candidate(&node(Some(1))));
        assert!(!is_candidate(&node(None)));
    }

    #[test]
    fn direct_packet_uses_openrgb_offsets() {
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
            Rgb::new(13, 14, 15),
            Rgb::new(16, 17, 18),
        ];
        let packet = direct_packet(&colors);

        assert_eq!(packet[..6], [0x43, 0xAE, 0x00, 0x10, 0x02, 0x3F]);
        assert_eq!(packet[24], 0x06);
        assert_eq!(packet[25..28], [7, 8, 9]);
        assert_eq!(packet[29..32], [4, 5, 6]);
        assert_eq!(packet[33..36], [1, 2, 3]);
        assert_eq!(packet[37..40], [10, 11, 12]);
        assert_eq!(packet[41..44], [13, 14, 15]);
        assert_eq!(packet[45..48], [16, 17, 18]);
        assert_eq!(packet[28], 0);
        assert_eq!(packet.len(), 64);
    }

    #[test]
    fn firmware_request_skips_other_reports() {
        let mut link = Scripted {
            written: Vec::new(),
            answers: vec![vec![0x43, 0x01, 0, 0, 0, 0], vec![0x43, 0x86, 0, 1, 2, 3]],
        };

        assert_eq!(read_firmware(&mut link).as_deref(), Some("1.2.3"));
        assert_eq!(link.written[0][..4], [0x43, 0x81, 0x00, 0x01]);
    }

    #[test]
    fn firmware_wait_is_bounded() {
        let mut link = Scripted {
            written: Vec::new(),
            answers: Vec::new(),
        };

        assert_eq!(read_firmware(&mut link), None);
    }

    #[test]
    fn set_colors_needs_six_colours() {
        let mut device = Lift {
            info: build_info(&node(Some(0)), Some("1.0.0")),
            link: Scripted {
                written: Vec::new(),
                answers: Vec::new(),
            },
        };

        assert!(device.info().location.ends_with("firmware 1.0.0"));
        assert_eq!(device.info().led_count(), 6);
        assert!(device.set_colors(&[Rgb::WHITE; 3]).is_err());
        device.set_colors(&[Rgb::WHITE; 6]).unwrap();
        assert_eq!(device.link.written.len(), 1);
        assert_eq!(device.link.written[0][33..36], [255, 255, 255]);
    }

    #[test]
    fn direct_is_the_only_mode_and_sends_the_direct_packet() {
        let mut device = Lift {
            info: build_info(&node(Some(0)), None),
            link: Scripted {
                written: Vec::new(),
                answers: Vec::new(),
            },
        };
        let modes = device.modes();
        let colors = [Rgb::new(1, 2, 3); 6];

        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!((modes[0].name.as_str(), modes[0].value), ("Direct", 0xFFFF));
        device.set_mode(0, &modes[0].defaults, &colors).unwrap();
        device.set_colors(&colors).unwrap();
        assert_eq!(device.link.written[0], device.link.written[1]);
        assert!(device.set_mode(1, &modes[0].defaults, &colors).is_err());
    }

    #[test]
    fn imports_six_colours() {
        let nodes = [node(Some(0))];
        let controller = OpenRgbController {
            name: DEVICE_NAME.into(),
            vendor: "NZXT".into(),
            location: "HID: /dev/hidraw8".into(),
            colors: vec![Rgb::BLACK; 6],
            ..OpenRgbController::default()
        };

        assert!(import_with(&controller, &nodes).is_some());
        assert!(import_with(&controller, &[]).is_none());
    }
}
