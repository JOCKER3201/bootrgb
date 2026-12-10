// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Holtek-based RGB peripherals: the A070 "USB Gaming Mouse" and the A1FA
//! mousemat, both over hidraw feature reports.
//!
//! Ported from OpenRGB release 1.1, `Controllers/HoltekController`
//! (`HoltekA070Controller`, Santeri Pikarinen; `HoltekA1FAController`),
//! which is GPL-2.0-or-later like bootrgb. The module exports two drivers:
//! `holtek_a070` and `holtek_a1fa`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU`:
//!
//! | Name | Vendor:product | Interface | Usage page | Usage |
//! |---|---|---|---|---|
//! | Holtek USB Gaming Mouse | 04D9:A070 | 1 | 0xFF00 | 2 |
//! | Holtek Mousemat | 04D9:A1FA | 2 | 0xFF00 | 0xFF00 |
//!
//! The node is opened; nothing is written or read during detection, so a
//! dry run is identical to a real one.
//!
//! # A070 mouse (one LED, `Mouse`)
//!
//! Feature report (id 7, 8 bytes) `07 0A 00 R G B 00 00` ("SET RGB"). The
//! command has no save function (OpenRGB documents that the colour resets
//! at a power cycle). OpenRGB additionally sends `07 0B 01 <mode> ...` when
//! its mode is selected, with the byte it labels "SAVE" set to 1; bootrgb
//! never sends it, so the lighting mode that is stored in the mouse (static
//! or one of the breathing speeds) stays as it is and only the colour of
//! that mode changes. The effect modes are not ported.
//!
//! # A1FA mousemat (one LED, `Mousemat`)
//!
//! Feature report (id 0, 9 bytes) `00 08 <mode> <brightness> <speed>
//! <preset> R G B`; bootrgb sends OpenRGB's Static mode: mode 0,
//! brightness 0x20 (OpenRGB's fixed value), speed 0, preset 0. The effect
//! modes (breathing, neon, rainbow) are not ported. OpenRGB lists no save
//! for the mat; whether the firmware remembers the last report is not
//! documented there.

use std::collections::HashSet;
use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const VENDOR: &str = "Holtek";
/// Holtek Semiconductor Inc. USB vendor id.
const HOLTEK_VID: u16 = 0x04D9;

const A070_PID: u16 = 0xA070;
const A070_NAME: &str = "Holtek USB Gaming Mouse";
const A070_DESCRIPTION: &str = "Holtek USB Gaming Mouse Device";

const A1FA_PID: u16 = 0xA1FA;
const A1FA_NAME: &str = "Holtek Mousemat";
const A1FA_DESCRIPTION: &str = "Holtek Mousemat Device";

/// What a device is written through.
trait Port: Send {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize>;
}

impl Port for HidDevice {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::send_feature_report(self, data)
    }
}

/// The report of the A070 "SET RGB" command.
fn a070_color_report(color: Rgb) -> [u8; 8] {
    [0x07, 0x0A, 0x00, color.r, color.g, color.b, 0x00, 0x00]
}

const A1FA_MODE_STATIC: u8 = 0x00;
const A1FA_BRIGHTNESS: u8 = 0x20;
const A1FA_SPEED_STATIC: u8 = 0x00;
const A1FA_PRESET_NONE: u8 = 0x00;

/// OpenRGB `HoltekA1FAController::SendData`.
fn a1fa_report(mode: u8, brightness: u8, speed: u8, preset: u8, color: Rgb) -> [u8; 9] {
    [
        0x00, 0x08, mode, brightness, speed, preset, color.r, color.g, color.b,
    ]
}

/// A single-LED Holtek device; `report` turns its colour into the feature
/// report.
struct SingleLed<P: Port> {
    info: DeviceInfo,
    port: P,
    report: fn(Rgb) -> Vec<u8>,
}

impl<P: Port> Device for SingleLed<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::config(format!(
                "{} takes 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        self.port
            .send_feature_report(&(self.report)(*color))
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))?;
        Ok(())
    }
}

fn a070_report(color: Rgb) -> Vec<u8> {
    a070_color_report(color).to_vec()
}

fn a1fa_static_report(color: Rgb) -> Vec<u8> {
    a1fa_report(
        A1FA_MODE_STATIC,
        A1FA_BRIGHTNESS,
        A1FA_SPEED_STATIC,
        A1FA_PRESET_NONE,
        color,
    )
    .to_vec()
}

/// One Holtek product.
struct Product {
    driver_name: &'static str,
    display_name: &'static str,
    description: &'static str,
    kind: DeviceKind,
    zone: &'static str,
    product_id: u16,
    interface: u8,
    usage_page: u16,
    usage: u16,
    report: fn(Rgb) -> Vec<u8>,
}

const A070: Product = Product {
    driver_name: "holtek_a070",
    display_name: A070_NAME,
    description: A070_DESCRIPTION,
    kind: DeviceKind::Mouse,
    zone: "Mouse",
    product_id: A070_PID,
    interface: 1,
    usage_page: 0xFF00,
    usage: 2,
    report: a070_report,
};

const A1FA: Product = Product {
    driver_name: "holtek_a1fa",
    display_name: A1FA_NAME,
    description: A1FA_DESCRIPTION,
    kind: DeviceKind::Other,
    zone: "Mousemat",
    product_id: A1FA_PID,
    interface: 2,
    usage_page: 0xFF00,
    usage: 0xFF00,
    report: a1fa_static_report,
};

impl Product {
    /// OpenRGB `REGISTER_HID_DETECTOR_IPU`.
    fn is_supported(&self, node: &HidDeviceInfo) -> bool {
        node.matches(HOLTEK_VID, self.product_id)
            && node.interface_number == Some(self.interface)
            && node.has_usage(self.usage_page, self.usage)
    }

    fn build_info(&self, node: &HidDeviceInfo) -> DeviceInfo {
        DeviceInfo {
            id: node.stable_id(),
            name: self.display_name.to_string(),
            vendor: VENDOR.to_string(),
            kind: self.kind,
            location: node.location(),
            driver: self.driver_name.to_string(),
            zones: vec![ZoneInfo::fixed(self.zone, 1)],
        }
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| self.is_supported(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut found_ids = HashSet::new();

        for node in nodes {
            let id = node.stable_id();

            if found_ids.contains(&id) {
                continue;
            }

            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(port) => {
                    ctx.log(format!("{path}: {}", self.display_name));
                    found_ids.insert(id);
                    devices.push(Box::new(SingleLed {
                        info: self.build_info(&node),
                        port,
                        report: self.report,
                    }));
                }
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    /// Maps an OpenRGB controller of this product to the id of the node its
    /// location names on the running system.
    fn import_with(
        &self,
        controller: &OpenRgbController,
        nodes: &[HidDeviceInfo],
    ) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.description != self.description {
            return None;
        }

        let path = controller.hid_path()?;
        let node = nodes
            .iter()
            .find(|node| node.path.as_os_str() == path && self.is_supported(node))?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            node.stable_id(),
            self.display_name,
            colors,
        ))
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(HoltekDriver(&A070)), Box::new(HoltekDriver(&A1FA))]
}

struct HoltekDriver(&'static Product);

impl Driver for HoltekDriver {
    fn name(&self) -> &'static str {
        self.0.driver_name
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        self.0.detect(ctx)
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        self.0.import_with(controller, &hid::enumerate())
    }
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    use super::*;
    use crate::hid::{HidUsage, BUS_USB};

    #[derive(Default)]
    struct Recorder(Vec<Vec<u8>>);

    impl Port for Recorder {
        fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
            self.0.push(data.to_vec());
            Ok(data.len())
        }
    }

    fn node(product: &Product) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw6"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: HOLTEK_VID,
            product_id: product.product_id,
            interface_number: Some(product.interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: format!("usb-0000:0d:00.0-2/input{}", product.interface),
            usages: vec![HidUsage {
                page: product.usage_page,
                usage: product.usage,
            }],
        }
    }

    #[test]
    fn registrations_match_openrgb() {
        assert!(A070.is_supported(&node(&A070)));
        assert!(A1FA.is_supported(&node(&A1FA)));
        assert!(!A070.is_supported(&node(&A1FA)));

        let mut other = node(&A070);
        other.interface_number = Some(0);
        assert!(!A070.is_supported(&other));

        let mut other = node(&A1FA);
        other.usages = vec![HidUsage {
            page: 0xFF00,
            usage: 2,
        }];
        assert!(!A1FA.is_supported(&other));

        let mut other = node(&A070);
        other.vendor_id = 0x04D8;
        assert!(!A070.is_supported(&other));

        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        assert_eq!(names, ["holtek_a070", "holtek_a1fa"]);
    }

    #[test]
    fn a070_set_rgb_report() {
        let mut device = SingleLed {
            info: A070.build_info(&node(&A070)),
            port: Recorder::default(),
            report: A070.report,
        };

        device.set_colors(&[Rgb::new(0x11, 0x22, 0x33)]).unwrap();
        assert_eq!(
            device.port.0,
            [vec![0x07, 0x0A, 0x00, 0x11, 0x22, 0x33, 0x00, 0x00]]
        );
        assert_eq!(device.info().zones, [ZoneInfo::fixed("Mouse", 1)]);
        assert_eq!(device.info().kind, DeviceKind::Mouse);
    }

    #[test]
    fn a1fa_static_report_bytes() {
        let mut device = SingleLed {
            info: A1FA.build_info(&node(&A1FA)),
            port: Recorder::default(),
            report: A1FA.report,
        };

        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        assert_eq!(
            device.port.0,
            [vec![0x00, 0x08, 0x00, 0x20, 0x00, 0x00, 1, 2, 3]]
        );
        assert_eq!(device.info().zones, [ZoneInfo::fixed("Mousemat", 1)]);
    }

    #[test]
    fn wrong_colour_count_is_rejected_without_writing() {
        let mut device = SingleLed {
            info: A070.build_info(&node(&A070)),
            port: Recorder::default(),
            report: A070.report,
        };

        assert!(device.set_colors(&[]).is_err());
        assert!(device.set_colors(&[Rgb::WHITE; 2]).is_err());
        assert!(device.port.0.is_empty());
    }

    #[test]
    fn imports_openrgb_controllers() {
        let controller = OpenRgbController {
            name: A1FA_NAME.into(),
            vendor: VENDOR.into(),
            description: A1FA_DESCRIPTION.into(),
            location: "HID: /dev/hidraw6".into(),
            colors: vec![Rgb::new(9, 9, 9)],
            ..OpenRgbController::default()
        };

        let config = A1FA.import_with(&controller, &[node(&A1FA)]).unwrap();
        assert_eq!(config.name, A1FA_NAME);
        assert_eq!(config.colors, [Rgb::new(9, 9, 9)]);
        assert!(config.id.starts_with("hid:04d9:a1fa:"));

        // The other product must not claim it
        assert!(A070.import_with(&controller, &[node(&A070)]).is_none());
        assert!(A1FA.import_with(&controller, &[node(&A070)]).is_none());
    }
}
