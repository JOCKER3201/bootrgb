// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS legacy USB RGB devices: the Cerberus Mech keyboard, the Sagaris
//! GK1100 keyboard and the ROG Strix Claw mouse.
//!
//! Ported from OpenRGB 1.1 `Controllers/AsusLegacyUSBController`
//! (Mola19, GPL-2.0-or-later, <https://gitlab.com/CalcProgrammer1/OpenRGB>).
//! One driver per device, all matched like OpenRGB's
//! `REGISTER_HID_DETECTOR_IPU` registrations:
//!
//! | Driver | Vendor:product | Interface | Usage page | Usage |
//! |---|---|---|---|---|
//! | `asus_legacy_usb_cerberus` | 195d:2047 | 1 | 0xFF01 | 1 |
//! | `asus_legacy_usb_sagaris` | 0b05:1835 | 1 | 0xFF02 | 2 |
//! | `asus_legacy_usb_strix_claw` | 195d:1016 | 0 | 0xFF01 | 1 |
//!
//! Detection never writes: it opens the matching hidraw node and nothing
//! else. OpenRGB's constructors do write at that point (Cerberus selects
//! profile 1, the Strix Claw asks for its firmware version through a feature
//! report, the Sagaris and the Claw read state); none of that is needed to
//! identify the devices, so it is left out of detection. The Cerberus
//! profile selection moves into `set_colors`, where it is needed.
//!
//! None of these devices has a save command and none has a volatile path:
//! OpenRGB marks every mode `AUTOMATIC_SAVE`, i.e. the device applies what it
//! is sent to its own storage. `set_colors` therefore only sends what
//! OpenRGB sends to show a colour and never anything else (no profile
//! switching besides the Cerberus profile 1 OpenRGB always uses, no firmware
//! requests, no resets).
//!
//! Lighting modes: every device lists OpenRGB's modes (Cerberus 7, Sagaris 8,
//! Strix Claw 2) and sends them through `set_mode`, all marked
//! `AUTOMATIC_SAVE` as in OpenRGB. None of these controllers has zone modes
//! or a save command.
//!
//! The per-device protocols live in the submodules.

mod cerberus;
mod sagaris;
mod strix_claw;

use std::path::Path;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

pub use cerberus::led_name as cerberus_led_name;

pub(crate) const VENDOR: &str = "ASUS";

/// ASUS' older vendor id (Cerberus, Strix Claw).
pub(crate) const ASUS_LEGACY_USB_VID: u16 = 0x195D;
/// ASUSTeK's vendor id (Sagaris).
pub(crate) const ASUS_USB_VID: u16 = 0x0B05;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        Box::new(HidDriver::new(&cerberus::SPEC)),
        Box::new(HidDriver::new(&sagaris::SPEC)),
        Box::new(HidDriver::new(&strix_claw::SPEC)),
    ]
}

/// What distinguishes the three devices.
pub(crate) struct Spec {
    /// `Driver::name()`.
    driver: &'static str,
    /// OpenRGB detector name, also the controller name in OpenRGB profiles.
    name: &'static str,
    kind: DeviceKind,
    vendor_id: u16,
    product_id: u16,
    interface: u8,
    usage_page: u16,
    usage: u16,
    /// Zones of the device.
    zones: fn() -> Vec<ZoneInfo>,
    /// Opens a matched node and builds the device.
    build: fn(DeviceInfo, HidDevice) -> Box<dyn Device>,
    /// Colours an OpenRGB controller of this device stands for.
    import_colors: fn(&OpenRgbController) -> Option<Vec<Rgb>>,
}

impl Spec {
    fn matches(&self, node: &HidDeviceInfo) -> bool {
        node.matches(self.vendor_id, self.product_id)
            && node.interface_number == Some(self.interface)
            && node.has_usage(self.usage_page, self.usage)
    }

    fn info(&self, node: &HidDeviceInfo) -> DeviceInfo {
        DeviceInfo {
            id: node.stable_id(),
            name: self.name.to_string(),
            vendor: VENDOR.to_string(),
            kind: self.kind,
            location: node.location(),
            driver: self.driver.to_string(),
            zones: (self.zones)(),
        }
    }
}

struct HidDriver {
    name: &'static str,
    spec: &'static Spec,
}

impl HidDriver {
    fn new(spec: &'static Spec) -> HidDriver {
        HidDriver {
            name: spec.driver,
            spec,
        }
    }
}

impl Driver for HidDriver {
    fn name(&self) -> &'static str {
        self.name
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| self.spec.matches(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(io) => {
                    ctx.log(format!("{}: {path}", self.spec.name));
                    devices.push((self.spec.build)(self.spec.info(&node), io));
                }
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(self.spec, controller, &crate::hid::enumerate())
    }
}

/// Maps an OpenRGB controller of this device to the id of the node its
/// location names on the running system.
fn import_with(
    spec: &Spec,
    controller: &OpenRgbController,
    nodes: &[HidDeviceInfo],
) -> Option<DeviceConfig> {
    if controller.name != spec.name || controller.vendor != VENDOR {
        return None;
    }

    let path = Path::new(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path == path && spec.matches(node))?;
    let colors = (spec.import_colors)(controller)?;

    Some(DeviceConfig::new(node.stable_id(), spec.name, colors))
}

/// Sends a feature report, naming the device in the error.
pub(crate) fn send_feature(io: &mut HidDevice, name: &str, data: &[u8]) -> Result<(), Error> {
    io.send_feature_report(data)
        .map(|_| ())
        .map_err(|err| Error::io(format!("{name}: feature report"), err))
}

/// Sends an output report, naming the device in the error.
pub(crate) fn send_output(io: &mut HidDevice, name: &str, data: &[u8]) -> Result<(), Error> {
    io.write(data)
        .map(|_| ())
        .map_err(|err| Error::io(format!("{name}: output report"), err))
}

/// The error for a colour list of the wrong length.
pub(crate) fn wrong_color_count(name: &str, got: usize, want: usize) -> Error {
    Error::protocol(format!("{name}: expected {want} colours, got {got}"))
}

#[cfg(test)]
pub(crate) mod testing {
    use std::path::PathBuf;

    use crate::hid::{HidDeviceInfo, HidUsage, BUS_USB};

    /// A fake hidraw node.
    pub fn node(
        path: &str,
        vendor: u16,
        product: u16,
        interface: u8,
        page: u16,
        usage: u16,
    ) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: vendor,
            product_id: product,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: format!("usb-0000:0d:00.0-2/input{interface}"),
            usages: vec![HidUsage { page, usage }],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::testing::node;
    use super::*;

    #[test]
    fn driver_names_are_unique_snake_case() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();

        assert_eq!(
            names,
            [
                "asus_legacy_usb_cerberus",
                "asus_legacy_usb_sagaris",
                "asus_legacy_usb_strix_claw"
            ]
        );
    }

    #[test]
    fn detector_registrations_match_openrgb() {
        let cerberus = node("/dev/hidraw1", 0x195D, 0x2047, 1, 0xFF01, 1);
        let sagaris = node("/dev/hidraw2", 0x0B05, 0x1835, 1, 0xFF02, 2);
        let claw = node("/dev/hidraw3", 0x195D, 0x1016, 0, 0xFF01, 1);

        assert!(cerberus::SPEC.matches(&cerberus));
        assert!(sagaris::SPEC.matches(&sagaris));
        assert!(strix_claw::SPEC.matches(&claw));

        // wrong interface, usage page or usage
        assert!(!cerberus::SPEC.matches(&node("/dev/hidraw1", 0x195D, 0x2047, 0, 0xFF01, 1)));
        assert!(!cerberus::SPEC.matches(&node("/dev/hidraw1", 0x195D, 0x2047, 1, 0xFF02, 1)));
        assert!(!sagaris::SPEC.matches(&node("/dev/hidraw2", 0x0B05, 0x1835, 1, 0xFF02, 1)));
        assert!(!strix_claw::SPEC.matches(&node("/dev/hidraw3", 0x195D, 0x1016, 1, 0xFF01, 1)));

        // each driver only takes its own product
        assert!(!cerberus::SPEC.matches(&claw));
        assert!(!strix_claw::SPEC.matches(&cerberus));
        assert!(!sagaris::SPEC.matches(&cerberus));
    }

    #[test]
    fn unopenable_nodes_are_logged_not_fatal() {
        use crate::detect::{self, DetectContext};
        use crate::dmi::DmiInfo;

        let fake = node("/nonexistent/hidraw9", 0x195D, 0x1016, 0, 0xFF01, 1);
        let mut ctx = DetectContext::with_parts(Vec::new(), vec![fake], DmiInfo::default(), true);
        let devices = detect::detect(&mut ctx, &drivers());

        assert!(devices.is_empty());
        assert!(ctx
            .messages()
            .iter()
            .any(|line| line.starts_with("asus_legacy_usb_strix_claw: cannot open")));
    }

    #[test]
    fn imports_resolve_the_hid_path() {
        let nodes = vec![node("/dev/hidraw5", 0x195D, 0x1016, 0, 0xFF01, 1)];
        let controller = OpenRgbController {
            name: "ASUS ROG Strix Claw".into(),
            vendor: "ASUS".into(),
            location: "HID: /dev/hidraw5".into(),
            modes: vec![
                crate::openrgb::OpenRgbMode {
                    name: "Off".into(),
                    colors: Vec::new(),
                },
                crate::openrgb::OpenRgbMode {
                    name: "On".into(),
                    colors: Vec::new(),
                },
            ],
            active_mode: Some(1),
            ..OpenRgbController::default()
        };

        let config = import_with(&strix_claw::SPEC, &controller, &nodes).unwrap();

        assert_eq!(config.id, nodes[0].stable_id());
        assert_eq!(config.colors, vec![Rgb::WHITE, Rgb::WHITE]);

        // another device or another node is not ours
        assert!(import_with(&cerberus::SPEC, &controller, &nodes).is_none());
        let moved = OpenRgbController {
            location: "HID: /dev/hidraw6".into(),
            ..controller
        };
        assert!(import_with(&strix_claw::SPEC, &moved, &nodes).is_none());
    }
}
