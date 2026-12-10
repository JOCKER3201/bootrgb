// SPDX-License-Identifier: GPL-2.0-or-later
//
//! GameSir Nova 2 Lite game controllers (wired and wireless dongle).
//!
//! Ported from OpenRGB's `GameSirController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection (OpenRGB `REGISTER_HID_DETECTOR_IPU`): USB 3537:100F
//! (`GameSir Nova 2 Lite`) or 3537:1098 (`GameSir Nova 2 Lite (Wireless)`),
//! interface 2, usage page 0xFF7A, usage 0x0001. Detection only opens the
//! node; it writes nothing.
//!
//! The controller has a single LED. [`Device::set_colors`] writes one 65-byte
//! output report (report id 0, so the first byte is 0):
//!
//! ```text
//! 00 | 05 08 0A 01 03 | R G B | 00 | checksum | 54 zero bytes
//! ```
//!
//! where the checksum is the low byte of the sum of bytes 1 to 9. OpenRGB's
//! mode is called Static and nothing is saved by the report.
//!
//! Lighting modes: the controller has the single "Static" mode (value
//! 0xFFFF, per-LED colours); OpenRGB's `DeviceUpdateMode()` just sends the
//! colour again, exactly like [`Device::set_colors`]. There are no hardware
//! effects and no save command.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const GAMESIR_VID: u16 = 0x3537;
const INTERFACE: u8 = 2;
const USAGE_PAGE: u16 = 0xFF7A;
const USAGE: u16 = 0x0001;

const REPORT_SIZE: usize = 65;

/// `Static.value` of OpenRGB's `RGBController_GameSir`.
const MODE_STATIC: u32 = 0xFFFF;

/// The name OpenRGB gives every controller, wired or wireless.
const OPENRGB_NAME: &str = "GameSir Nova 2 Lite";

struct Model {
    /// The detector name.
    name: &'static str,
    product_id: u16,
}

const MODELS: [Model; 2] = [
    Model {
        name: "GameSir Nova 2 Lite",
        product_id: 0x100F,
    },
    Model {
        name: "GameSir Nova 2 Lite (Wireless)",
        product_id: 0x1098,
    },
];

impl Model {
    fn matches(&self, node: &HidDeviceInfo) -> bool {
        node.matches(GAMESIR_VID, self.product_id)
            && node.interface_number == Some(INTERFACE)
            && node.has_usage(USAGE_PAGE, USAGE)
    }
}

/// The output report that shows `color`.
fn color_report(color: Rgb) -> [u8; REPORT_SIZE] {
    let mut report = [0u8; REPORT_SIZE];

    report[1..9].copy_from_slice(&[0x05, 0x08, 0x0A, 0x01, 0x03, color.r, color.g, color.b]);
    report[9] = 0x00;
    report[10] = report[1..10]
        .iter()
        .fold(0u8, |sum, &byte| sum.wrapping_add(byte));

    report
}

/// The mode list of OpenRGB's `RGBController_GameSir` constructor.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Static", MODE_STATIC).with_per_led_colors()]
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GameSir)]
}

struct GameSir;

impl Driver for GameSir {
    fn name(&self) -> &'static str {
        "gamesir"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx.hid_devices().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        // OpenRGB walks the registrations, then the nodes
        for model in &MODELS {
            for node in nodes.iter().filter(|node| model.matches(node)) {
                let path = node.path.display().to_string();

                if !ctx.claim(path.clone()) {
                    continue;
                }

                let io = match node.open() {
                    Ok(io) => io,
                    Err(err) => {
                        ctx.log(format!("cannot open {path}: {err}"));
                        continue;
                    }
                };

                devices.push(Box::new(GameSirDevice {
                    info: DeviceInfo {
                        id: node.stable_id(),
                        name: model.name.to_string(),
                        vendor: "GameSir".to_string(),
                        kind: DeviceKind::Other,
                        location: node.location(),
                        driver: self.name().to_string(),
                        zones: vec![ZoneInfo::fixed("Controller", 1)],
                    },
                    io,
                }));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB controller to the id of the node its location names.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != OPENRGB_NAME {
        return None;
    }

    let path = controller.hid_path()?;
    let (node, model) = nodes.iter().find_map(|node| {
        if node.path.as_os_str() != path {
            return None;
        }

        MODELS
            .iter()
            .find(|model| model.matches(node))
            .map(|model| (node, model))
    })?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), model.name, colors))
}

struct GameSirDevice {
    info: DeviceInfo,
    io: HidDevice,
}

impl Device for GameSirDevice {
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
            .write(&color_report(*color))
            .map(|_| ())
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        if index >= mode_list().len() {
            return Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            )));
        }

        // DeviceUpdateMode() is DeviceUpdateLEDs()
        self.set_colors(colors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, ColorMode};
    use crate::openrgb;
    use std::path::PathBuf;

    fn node(path: &str, pid: u16, interface: u8, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: GAMESIR_VID,
            product_id: pid,
            interface_number: Some(interface),
            serial: "0123456789".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-5/input2".into(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn report_layout_and_checksum() {
        let report = color_report(Rgb::new(0x10, 0x20, 0x30));

        assert_eq!(report.len(), 65);
        assert_eq!(
            report[..12],
            [0x00, 0x05, 0x08, 0x0A, 0x01, 0x03, 0x10, 0x20, 0x30, 0x00, 0x7B, 0x00]
        );
        assert!(report[11..].iter().all(|&byte| byte == 0));

        // 05 + 08 + 0A + 01 + 03 = 0x1B
        assert_eq!(color_report(Rgb::BLACK)[10], 0x1B);
        // The checksum wraps
        let white = color_report(Rgb::WHITE);
        assert_eq!(white[10], (0x1Bu32 + 3 * 255) as u8);
    }

    #[test]
    fn static_is_the_only_mode() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Static");
        assert_eq!(modes[0].value, 0xFFFF);
        assert_eq!(modes[0].flags, crate::ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert!(!modes[0].saves_automatically());
    }

    #[test]
    fn matches_both_products() {
        assert!(MODELS[0].matches(&node("/dev/hidraw1", 0x100F, 2, 0xFF7A, 0x0001)));
        assert!(MODELS[1].matches(&node("/dev/hidraw1", 0x1098, 2, 0xFF7A, 0x0001)));
        assert!(!MODELS[0].matches(&node("/dev/hidraw1", 0x1098, 2, 0xFF7A, 0x0001)));
        assert!(!MODELS[0].matches(&node("/dev/hidraw1", 0x100F, 0, 0xFF7A, 0x0001)));
        assert!(!MODELS[0].matches(&node("/dev/hidraw1", 0x100F, 2, 0x0001, 0x0005)));

        let mut other_vendor = node("/dev/hidraw1", 0x100F, 2, 0xFF7A, 0x0001);
        other_vendor.vendor_id = 0x045E;
        assert!(!MODELS[0].matches(&other_vendor));
    }

    fn controller(name: &str, path: &str) -> OpenRgbController {
        let profile = format!(
            r#"{{"controllers": [{{"name": "{name}", "location": "HID: {path}",
            "active_mode": 0, "modes": [{{"name": "Static"}}], "colors": [16711680]}}]}}"#
        );
        openrgb::parse_profile(&profile).unwrap().remove(0)
    }

    #[test]
    fn imports_by_node() {
        let nodes = [
            node("/dev/hidraw1", 0x100F, 2, 0xFF7A, 0x0001),
            node("/dev/hidraw2", 0x1098, 2, 0xFF7A, 0x0001),
        ];

        let wired =
            import_with(&controller("GameSir Nova 2 Lite", "/dev/hidraw1"), &nodes).expect("wired");
        assert_eq!(wired.id, "hid:3537:100f:0123456789");
        assert_eq!(wired.name, "GameSir Nova 2 Lite");
        // 16711680 = 0x00FF0000 = blue in OpenRGB's 0x00BBGGRR
        assert_eq!(wired.colors, vec![Rgb::new(0, 0, 255)]);

        // OpenRGB names both products alike; the node tells them apart
        let wireless = import_with(&controller("GameSir Nova 2 Lite", "/dev/hidraw2"), &nodes)
            .expect("wireless");
        assert_eq!(wireless.id, "hid:3537:1098:0123456789");
        assert_eq!(wireless.name, "GameSir Nova 2 Lite (Wireless)");

        assert!(import_with(&controller("GameSir Nova 2 Lite", "/dev/hidraw7"), &nodes).is_none());
        assert!(import_with(&controller("Other Pad", "/dev/hidraw1"), &nodes).is_none());
    }
}
