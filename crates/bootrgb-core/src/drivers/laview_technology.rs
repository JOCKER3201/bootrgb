//! Laview Technology mice, sold as Glorious (Model I, wired); port of
//! OpenRGB's `LaviewTechnologyController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection (OpenRGB `REGISTER_HID_DETECTOR_IPU`): vendor 0x22D4, product
//! 0x1503, interface 1, usage page 0xFF01, usage 0x02. Nothing is read or
//! written while detecting.
//!
//! The mouse has one LED and no direct mode: its colour is set with a
//! 64-byte feature report (id 0xA1, command 0x0C, profile 1) that selects
//! the Static effect. The firmware keeps the effect in its profile (OpenRGB
//! marks the mouse "automatic save"); there is no separate save command and
//! none is sent. Brightness is 50, the default of OpenRGB's "Custom" mode.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x22D4;
const PRODUCT_ID_GLORIOUS_MODEL_I: u16 = 0x1503;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF01;
const USAGE: u16 = 0x02;

/// OpenRGB detector name; the controller takes it as its name.
const NAME: &str = "Glorious Model I";
const DEFAULT_VENDOR: &str = "Glorious";

const REPORT_LEN: usize = 64;
const MODE_STATIC: u8 = 0x01;
/// OpenRGB's default brightness of the "Custom" mode.
const BRIGHTNESS: u8 = 50;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(LaviewTechnology)]
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID_GLORIOUS_MODEL_I)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

/// OpenRGB `SetMode` for the Static effect.
fn static_report(brightness: u8, color: Rgb) -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];

    report[0] = 0xA1;
    report[1] = 0x0C;
    report[5] = 0x01; // profile
    report[16] = MODE_STATIC;
    report[17] = color.r;
    report[18] = color.g;
    report[19] = color.b;
    report[56] = brightness;
    report[58] = 0; // speed: the Static effect has none

    report
}

trait Sink {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
        self.send_feature_report(report).map(|_| ())
    }
}

struct LaviewTechnology;

impl Driver for LaviewTechnology {
    fn name(&self) -> &'static str {
        "laview_technology"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_supported(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            if !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            match node.open() {
                Ok(io) => devices.push(Box::new(LaviewDevice {
                    info: build_info(&node),
                    io,
                })),
                Err(err) => ctx.log(format!("cannot open {}: {err}", node.path.display())),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let path = controller.hid_path()?;
        let node = hid::enumerate()
            .into_iter()
            .find(|node| node.path.as_os_str() == path)?;

        import_with(controller, &node)
    }
}

fn import_with(controller: &OpenRgbController, node: &HidDeviceInfo) -> Option<DeviceConfig> {
    if controller.name != NAME || !is_supported(node) {
        return None;
    }

    // Effect modes have no colour to import; "Off" imports as black
    let colors = if matches!(controller.active_mode_name(), Some("Custom" | "Off")) {
        controller.effective_colors()
    } else {
        Vec::new()
    };

    if colors.len() != 1 {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: NAME.to_string(),
        vendor: if node.manufacturer.is_empty() {
            DEFAULT_VENDOR.to_string()
        } else {
            node.manufacturer.clone()
        },
        kind: DeviceKind::Mouse,
        location: node.location(),
        driver: "laview_technology".to_string(),
        zones: vec![ZoneInfo::fixed("Mouse", 1)],
    }
}

struct LaviewDevice {
    info: DeviceInfo,
    io: HidDevice,
}

impl Device for LaviewDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{} takes 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        self.io
            .send_feature(&static_report(BRIGHTNESS, *color))
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::openrgb;
    use std::path::PathBuf;

    fn node() -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID_GLORIOUS_MODEL_I,
            interface_number: Some(1),
            serial: "0000000000".to_string(),
            name: String::new(),
            manufacturer: "Glorious".to_string(),
            product: "Model I".to_string(),
            physical_path: "usb-0000:0d:00.0-5/input1".to_string(),
            usages: vec![HidUsage {
                page: 0xFF01,
                usage: 0x02,
            }],
        }
    }

    #[test]
    fn builds_the_static_report() {
        let report = static_report(50, Rgb::new(0xAA, 0xBB, 0xCC));

        assert_eq!(report.len(), 64);
        assert_eq!(report[..6], [0xA1, 0x0C, 0, 0, 0, 1]);
        assert_eq!(report[16..20], [1, 0xAA, 0xBB, 0xCC]);
        assert_eq!(report[56], 50);
        assert_eq!(report[58], 0);
        assert_eq!(report.iter().filter(|&&byte| byte != 0).count(), 8);
    }

    #[test]
    fn matches_interface_and_usage() {
        assert!(is_supported(&node()));

        let mut other = node();
        other.interface_number = Some(0);
        assert!(!is_supported(&other));

        let mut other = node();
        other.usages = vec![HidUsage {
            page: 0xFF01,
            usage: 0x01,
        }];
        assert!(!is_supported(&other));

        let mut other = node();
        other.product_id = 0x1504;
        assert!(!is_supported(&other));
    }

    #[test]
    fn describes_the_mouse() {
        let info = build_info(&node());

        assert_eq!(info.name, "Glorious Model I");
        assert_eq!(info.vendor, "Glorious");
        assert_eq!(info.kind, DeviceKind::Mouse);
        assert_eq!(info.led_count(), 1);
        // An all-zero serial is not an identity
        assert_eq!(info.id, "hid:22d4:1503:usb-0000:0d:00.0-5");
    }

    #[test]
    fn imports_only_the_static_and_off_modes() {
        let profile = r#"{"controllers": [
            {"name": "Glorious Model I", "location": "HID: /dev/hidraw4",
             "active_mode": 0, "modes": [{"name": "Custom"}, {"name": "Wave"}], "colors": [16711680]},
            {"name": "Glorious Model I", "location": "HID: /dev/hidraw4",
             "active_mode": 1, "modes": [{"name": "Custom"}, {"name": "Wave"}], "colors": [16711680]}
        ]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();

        let config = import_with(&controllers[0], &node()).unwrap();
        assert_eq!(config.colors, vec![Rgb::new(0, 0, 255)]);
        assert!(import_with(&controllers[1], &node()).is_none());
    }
}
