// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Mountain Everest keyboards (HID).
//!
//! Ported from OpenRGB's `MountainKeyboardController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//!
//! - [`everest`]: the Mountain Everest (full size / TKL with numpad), 150
//!   LEDs in four zones;
//! - [`everest60`]: the Mountain Everest 60 (ANSI and ISO), 147 LEDs in one
//!   zone.
//!
//! Detection (OpenRGB `REGISTER_HID_DETECTOR_IPU`, vendor 0x3282):
//!
//! | Keyboard | Product id | Interface | Usage page | Usage |
//! |---|---|---|---|---|
//! | Mountain Everest | 0x0001 | 3 | 0xFF00 | 0x01 |
//! | Mountain Everest 60 (ANSI) | 0x0005 | 2 | 0xFFFF | 0x01 |
//! | Mountain Everest 60 (ISO) | 0x0006 | 2 | 0xFFFF | 0x01 |
//!
//! Detection only opens the matching hidraw node and writes nothing. (The
//! OpenRGB controllers do write while they are set up: the Everest asks the
//! keyboard for its configuration block and the Everest 60 sends a reset
//! report. Both are left out here and, for the Everest 60, done lazily, see
//! its module.)
//!
//! Both keyboards offer OpenRGB's lighting modes (Static, Rainbow Wave,
//! ColorWave, Tornado, Breathing, Reactive, Matrix, ...), see `modes` and
//! the two protocol modules.
//!
//! The driver never sends the keyboards' "save" commands; see the two
//! protocol modules for what is shown and what is not ported.

mod everest;
mod everest60;
mod modes;
mod port;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, ZoneInfo};
use crate::hid::{self, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

pub use everest::led_names as everest_led_names;
pub use everest60::led_names as everest60_led_names;

const DRIVER_NAME: &str = "mountain_keyboard";

const MOUNTAIN_VID: u16 = 0x3282;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Family {
    Everest,
    Everest60,
}

/// One OpenRGB detector registration.
struct Variant {
    family: Family,
    /// Product name shown to users.
    name: &'static str,
    product_id: u16,
    interface: u8,
    usage_page: u16,
    usage: u16,
    /// The OpenRGB controller description, used to import profiles.
    openrgb_description: &'static str,
}

const VARIANTS: [Variant; 3] = [
    Variant {
        family: Family::Everest,
        name: "Everest",
        product_id: 0x0001,
        interface: 3,
        usage_page: 0xFF00,
        usage: 0x01,
        openrgb_description: "Mountain Everest Keyboard",
    },
    Variant {
        family: Family::Everest60,
        name: "Everest 60",
        product_id: 0x0005,
        interface: 2,
        usage_page: 0xFFFF,
        usage: 0x01,
        openrgb_description: "Mountain Everest Keyboard 60% Device",
    },
    Variant {
        family: Family::Everest60,
        name: "Everest 60",
        product_id: 0x0006,
        interface: 2,
        usage_page: 0xFFFF,
        usage: 0x01,
        openrgb_description: "Mountain Everest Keyboard 60% Device",
    },
];

impl Variant {
    fn matches(&self, node: &HidDeviceInfo) -> bool {
        node.matches(MOUNTAIN_VID, self.product_id)
            && node.interface_number == Some(self.interface)
            && node.has_usage(self.usage_page, self.usage)
    }

    fn zones(&self) -> Vec<ZoneInfo> {
        match self.family {
            Family::Everest => everest::ZONE_LEDS
                .iter()
                .map(|&(name, count)| ZoneInfo::fixed(name, count))
                .collect(),
            Family::Everest60 => vec![ZoneInfo::fixed(everest60::ZONE_NAME, everest60::LED_COUNT)],
        }
    }

    fn led_count(&self) -> usize {
        match self.family {
            Family::Everest => everest::LED_COUNT,
            Family::Everest60 => everest60::LED_COUNT,
        }
    }

    fn info(&self, node: &HidDeviceInfo) -> DeviceInfo {
        DeviceInfo {
            id: node.stable_id(),
            name: self.name.to_string(),
            vendor: "Mountain".to_string(),
            kind: DeviceKind::Keyboard,
            location: node.location(),
            driver: DRIVER_NAME.to_string(),
            zones: self.zones(),
        }
    }
}

fn variant_for(node: &HidDeviceInfo) -> Option<&'static Variant> {
    VARIANTS.iter().find(|variant| variant.matches(node))
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(MountainKeyboard)]
}

struct MountainKeyboard;

impl Driver for MountainKeyboard {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static Variant)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|node| variant_for(node).map(|variant| (node.clone(), variant)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, variant) in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let port = match node.open() {
                Ok(port) => port,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };
            let info = variant.info(&node);

            ctx.log(format!(
                "{path}: Mountain {} with {} LEDs",
                variant.name,
                variant.led_count()
            ));

            devices.push(match variant.family {
                Family::Everest => Box::new(everest::Everest::new(info, port)),
                Family::Everest60 => Box::new(everest60::Everest60::new(info, port)),
            });
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB Mountain keyboard to the id of the node its location
/// names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != "Mountain" {
        return None;
    }

    let path = controller.hid_path()?;
    let (node, variant) = nodes
        .iter()
        .filter(|node| node.path.as_os_str() == path)
        .find_map(|node| variant_for(node).map(|variant| (node, variant)))?;

    if controller.description != variant.openrgb_description {
        return None;
    }

    let mut colors = controller.effective_colors();

    // OpenRGB's Everest has one more LED, the scroll wheel selector
    if variant.family == Family::Everest && colors.len() == variant.led_count() + 1 {
        colors.truncate(variant.led_count());
    }

    if colors.len() != variant.led_count() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), variant.name, colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::Rgb;
    use crate::dmi::DmiInfo;
    use crate::hid::HidUsage;
    use crate::openrgb::OpenRgbMode;
    use std::path::PathBuf;

    fn node(product_id: u16, interface: u8, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw7"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: MOUNTAIN_VID,
            product_id,
            interface_number: Some(interface),
            serial: "ABC123".to_string(),
            name: "Mountain Everest".to_string(),
            manufacturer: "Mountain".to_string(),
            product: "Mountain Everest".to_string(),
            physical_path: "usb-0000:00:14.0-3/input0".to_string(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn matches_the_three_openrgb_detectors() {
        let everest = node(0x0001, 3, 0xFF00, 0x01);
        let ansi = node(0x0005, 2, 0xFFFF, 0x01);
        let iso = node(0x0006, 2, 0xFFFF, 0x01);

        assert_eq!(variant_for(&everest).unwrap().family, Family::Everest);
        assert_eq!(variant_for(&ansi).unwrap().family, Family::Everest60);
        assert_eq!(variant_for(&iso).unwrap().product_id, 0x0006);
        assert_eq!(VARIANTS.len(), 3);
    }

    #[test]
    fn rejects_other_interfaces_usages_and_vendors() {
        assert!(variant_for(&node(0x0001, 0, 0xFF00, 0x01)).is_none());
        assert!(variant_for(&node(0x0001, 3, 0xFF00, 0x02)).is_none());
        assert!(variant_for(&node(0x0001, 3, 0xFFFF, 0x01)).is_none());
        assert!(variant_for(&node(0x0005, 3, 0xFFFF, 0x01)).is_none());
        assert!(variant_for(&node(0x0002, 3, 0xFF00, 0x01)).is_none());

        let mut other = node(0x0001, 3, 0xFF00, 0x01);
        other.vendor_id = 0x3283;
        assert!(variant_for(&other).is_none());

        let mut bluetooth = node(0x0001, 3, 0xFF00, 0x01);
        bluetooth.interface_number = None;
        assert!(variant_for(&bluetooth).is_none());
    }

    #[test]
    fn device_info_matches_the_led_tables() {
        let everest = VARIANTS[0].info(&node(0x0001, 3, 0xFF00, 0x01));
        assert_eq!(everest.led_count(), 150);
        assert_eq!(everest.zones.len(), 4);
        assert_eq!(everest.id, "hid:3282:0001:ABC123");
        assert_eq!(everest.driver, "mountain_keyboard");
        assert_eq!(everest.location, "HID: /dev/hidraw7");

        let sixty = VARIANTS[1].info(&node(0x0005, 2, 0xFFFF, 0x01));
        assert_eq!(sixty.led_count(), 147);
        assert_eq!(sixty.zones.len(), 1);
        assert_eq!(sixty.kind, DeviceKind::Keyboard);
    }

    #[test]
    fn detection_skips_unopenable_nodes_and_stays_silent_otherwise() {
        let mut missing = node(0x0001, 3, 0xFF00, 0x01);
        missing.path = PathBuf::from("/nonexistent/hidraw");
        let unrelated = node(0x0001, 1, 0xFF00, 0x01);
        let mut ctx = DetectContext::with_parts(
            Vec::new(),
            vec![missing, unrelated],
            DmiInfo::default(),
            false,
        );

        let devices = MountainKeyboard.detect(&mut ctx);

        assert!(devices.is_empty());
        assert!(ctx
            .messages()
            .iter()
            .any(|message| message.contains("cannot open /nonexistent/hidraw")));
    }

    fn controller(description: &str, leds: usize) -> OpenRgbController {
        OpenRgbController {
            name: "Mountain Everest".to_string(),
            vendor: "Mountain".to_string(),
            description: description.to_string(),
            location: "HID: /dev/hidraw7".to_string(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: "Direct".to_string(),
                colors: Vec::new(),
            }],
            colors: vec![Rgb::new(1, 2, 3); leds],
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_openrgb_controllers() {
        let nodes = [node(0x0001, 3, 0xFF00, 0x01), node(0x0005, 2, 0xFFFF, 0x01)];

        // The Everest's 151st colour is the wheel
        let everest = controller("Mountain Everest Keyboard", 151);
        let config = import_with(&everest, &nodes[..1]).unwrap();
        assert_eq!(config.id, "hid:3282:0001:ABC123");
        assert_eq!(config.colors.len(), 150);

        let mut sixty = controller("Mountain Everest Keyboard 60% Device", 147);
        let config = import_with(&sixty, &nodes[1..]).unwrap();
        assert_eq!(config.name, "Everest 60");
        assert_eq!(config.colors.len(), 147);

        // Wrong LED count, wrong description, unknown node
        sixty.colors.pop();
        assert!(import_with(&sixty, &nodes[1..]).is_none());
        assert!(import_with(&controller("Mountain Everest Keyboard", 150), &nodes[1..]).is_none());
        assert!(import_with(&everest, &[]).is_none());
    }

    #[test]
    fn off_mode_imports_black() {
        let nodes = [node(0x0005, 2, 0xFFFF, 0x01)];
        let mut off = controller("Mountain Everest Keyboard 60% Device", 147);
        off.modes.push(OpenRgbMode {
            name: "Off".to_string(),
            colors: Vec::new(),
        });
        off.active_mode = Some(1);

        let config = import_with(&off, &nodes).unwrap();
        assert!(config.colors.iter().all(|&color| color == Rgb::BLACK));
    }
}
