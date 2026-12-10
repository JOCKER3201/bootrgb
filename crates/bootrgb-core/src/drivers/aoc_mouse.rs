// SPDX-License-Identifier: GPL-2.0-or-later
//
//! AOC GM500 gaming mouse (logo and scroll wheel) over hidraw.
//!
//! Ported from OpenRGB release 1.1 `Controllers/AOCMouseController`
//! (Adam Honse, GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU("AOC GM500", ..., 0x3938, 0x1179, 1,
//! 0xFF19, 0xFF19)`: vendor 0x3938, product 0x1179, USB interface 1, usage
//! page 0xFF19, usage 0xFF19. The node is opened (as OpenRGB does) and
//! nothing is written. Detection is identical in a dry run.
//!
//! # Writes
//!
//! `set_colors` sends one 60-byte feature report (report id 0x20) in the
//! static single colour mode ("Direct") at the highest brightness: the
//! logo colour at offset 0x33 and the scroll wheel colour at 0x36, both
//! `R G B`. The mouse has no save command in OpenRGB and none is sent here.

use std::path::Path;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "aoc_mouse";
const VENDOR: &str = "AOC";
const MODEL_NAME: &str = "AOC GM500";

const AOC_VID: u16 = 0x3938;
const AOC_GM500_PID: u16 = 0x1179;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF19;
const USAGE: u16 = 0xFF19;

const PACKET_LEN: usize = 60;

/// Effect modes (OpenRGB `AOC_MOUSE_MODE_*`). The 0x80 bit is the random
/// colour flag. Only the static mode is used.
pub const MODE_STATIC_SINGLE_COLOR: u8 = 0x00;
pub const BRIGHTNESS_HIGH: u8 = 0x03;
pub const SPEED_MEDIUM: u8 = 0x02;
pub const DIRECTION_CLOCKWISE: u8 = 0x00;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AocMouse)]
}

/// The mode packet (OpenRGB `AOCMouseController::SendPacket`), report id
/// 0x20 first.
pub fn build_packet(
    mode: u8,
    brightness: u8,
    speed: u8,
    direction: u8,
    logo: Rgb,
    wheel: Rgb,
) -> [u8; PACKET_LEN] {
    let mut buf = [0u8; PACKET_LEN];

    buf[0x00] = 0x20;
    buf[0x01] = 0x03;
    buf[0x02] = 0x01;
    buf[0x03] = mode;
    buf[0x04] = speed;
    buf[0x05] = brightness;
    buf[0x06] = direction;
    buf[0x07] = 0x01;
    buf[0x08] = 0x02;
    buf[0x09] = 0xFF;
    buf[0x0D] = 0x01;
    buf[0x0E] = 0x03;
    buf[0x0F] = 0xFF;
    buf[0x10] = 0x7F;
    buf[0x13] = 0x01;
    buf[0x14] = 0x04;
    buf[0x17] = 0xFF;
    buf[0x19] = 0x01;
    buf[0x1A] = 0x05;
    buf[0x1C] = 0xFF;
    buf[0x1F] = 0x01;
    buf[0x20] = 0x06;
    buf[0x21] = 0xFF;
    buf[0x23] = 0xFF;
    buf[0x25] = 0x01;
    buf[0x26] = 0x07;
    buf[0x27] = 0xFF;
    buf[0x28] = 0xFF;
    buf[0x2C] = 0x0A;
    buf[0x2D] = 0x0A;
    buf[0x30] = 0x14;
    buf[0x31] = 0x08;
    buf[0x3A] = 0x32;
    buf[0x3B] = 0x32;

    buf[0x33] = logo.r;
    buf[0x34] = logo.g;
    buf[0x35] = logo.b;
    buf[0x36] = wheel.r;
    buf[0x37] = wheel.g;
    buf[0x38] = wheel.b;

    buf
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(AOC_VID, AOC_GM500_PID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

struct AocMouse;

impl Driver for AocMouse {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_supported(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids: Vec<String> = Vec::new();

        for info in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let handle = match info.open() {
                Ok(handle) => handle,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let id = unique_id(&mut ids, info.stable_id());
            devices.push(Box::new(AocMouseDevice::new(handle, info, id)));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// `base`, or `base#2`, `base#3`, ... when the id is already taken.
fn unique_id(taken: &mut Vec<String>, base: String) -> String {
    let count = taken
        .iter()
        .filter(|id| **id == base || id.starts_with(&format!("{base}#")))
        .count();
    let id = if count == 0 {
        base
    } else {
        format!("{base}#{}", count + 1)
    };

    taken.push(id.clone());
    id
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != MODEL_NAME || controller.vendor != VENDOR {
        return None;
    }

    let path = Path::new(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path == path && is_supported(node))?;
    let colors = controller.effective_colors();

    (colors.len() == 2).then(|| DeviceConfig::new(node.stable_id(), MODEL_NAME, colors))
}

struct AocMouseDevice {
    info: DeviceInfo,
    handle: HidDevice,
}

impl AocMouseDevice {
    fn new(handle: HidDevice, node: &HidDeviceInfo, id: String) -> AocMouseDevice {
        AocMouseDevice {
            info: DeviceInfo {
                id,
                name: MODEL_NAME.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Mouse,
                location: node.location(),
                driver: DRIVER_NAME.to_string(),
                zones: vec![
                    ZoneInfo::fixed("Logo", 1),
                    ZoneInfo::fixed("Scroll Wheel", 1),
                ],
            },
            handle,
        }
    }
}

impl Device for AocMouseDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [logo, wheel] = colors else {
            return Err(Error::config(format!(
                "{MODEL_NAME} takes 2 colours, got {}",
                colors.len()
            )));
        };

        let packet = build_packet(
            MODE_STATIC_SINGLE_COLOR,
            BRIGHTNESS_HIGH,
            SPEED_MEDIUM,
            DIRECTION_CLOCKWISE,
            *logo,
            *wheel,
        );

        self.handle
            .send_feature_report(&packet)
            .map(|_| ())
            .map_err(|err| Error::io("AOC mouse: sending the colour packet", err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use std::path::PathBuf;

    fn node(interface: Option<u8>, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: AOC_VID,
            product_id: AOC_GM500_PID,
            interface_number: interface,
            serial: String::new(),
            name: "AOC GM500".into(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input1".into(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn matches_interface_and_usage() {
        assert!(is_supported(&node(Some(1), 0xFF19, 0xFF19)));
        assert!(!is_supported(&node(Some(0), 0xFF19, 0xFF19)));
        assert!(!is_supported(&node(None, 0xFF19, 0xFF19)));
        assert!(!is_supported(&node(Some(1), 0xFF19, 0x01)));
        assert!(!is_supported(&node(Some(1), 0x01, 0xFF19)));
    }

    #[test]
    fn packet_layout() {
        let packet = build_packet(
            MODE_STATIC_SINGLE_COLOR,
            BRIGHTNESS_HIGH,
            SPEED_MEDIUM,
            DIRECTION_CLOCKWISE,
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
        );

        assert_eq!(packet.len(), 60);
        assert_eq!(
            &packet[..10],
            &[0x20, 0x03, 0x01, 0x00, 0x02, 0x03, 0x00, 0x01, 0x02, 0xFF]
        );
        assert_eq!(&packet[0x0D..0x11], &[0x01, 0x03, 0xFF, 0x7F]);
        assert_eq!(&packet[0x30..0x39], &[0x14, 0x08, 0, 1, 2, 3, 4, 5, 6]);
        assert_eq!(&packet[0x3A..], &[0x32, 0x32]);
        // Nothing but the documented offsets is set
        assert_eq!(packet.iter().filter(|byte| **byte != 0).count(), 38);
    }

    #[test]
    fn imports_by_location() {
        let controller = OpenRgbController {
            name: "AOC GM500".into(),
            vendor: "AOC".into(),
            location: "HID: /dev/hidraw4".into(),
            colors: vec![Rgb::new(255, 0, 0), Rgb::new(0, 0, 255)],
            ..Default::default()
        };
        let nodes = [node(Some(1), 0xFF19, 0xFF19)];
        let config = import_with(&controller, &nodes).unwrap();

        assert_eq!(config.id, "hid:3938:1179:usb-0000:0d:00.0-3");
        assert_eq!(config.colors, controller.colors);

        let other = OpenRgbController {
            name: "Something else".into(),
            ..controller.clone()
        };
        assert!(import_with(&other, &nodes).is_none());
        assert!(import_with(&controller, &[]).is_none());
    }

    #[test]
    fn ids_are_made_unique() {
        let mut taken = Vec::new();
        assert_eq!(unique_id(&mut taken, "hid:a".into()), "hid:a");
        assert_eq!(unique_id(&mut taken, "hid:a".into()), "hid:a#2");
        assert_eq!(unique_id(&mut taken, "hid:a".into()), "hid:a#3");
    }
}
