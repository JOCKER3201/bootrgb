//! Tecknet M008 gaming mouse (logo LED), USB 04D9:FC05.
//!
//! Ported from OpenRGB 1.1 `Controllers/TecknetController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `TecknetControllerDetect.cpp`, `TecknetController` and
//! `RGBController_Tecknet`.
//!
//! Matching, as `REGISTER_HID_DETECTOR_PU("Tecknet M008", ..., 0x04D9,
//! 0xFC05, 0xFFA0, 0x01)`: vendor 0x04D9, product 0xFC05 and a node with
//! usage page 0xFFA0, usage 0x01 (no interface check).
//!
//! Protocol: one 16-byte feature report, report id 0x02:
//! `02 04 <!R> <!G> <!B> 03 00 00 ...`. The mouse takes inverted colours
//! (255 - value); byte 5 is the brightness (3 = high) and byte 6 the speed
//! (0 in Direct mode). The device is shown in OpenRGB's "Direct" mode.
//!
//! Detection only opens the node; nothing is written. Writing colours sends
//! the one feature report above; the "Off" and "Breathing" modes of OpenRGB
//! are not used.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "tecknet";
const VENDOR_ID: u16 = 0x04D9;
const PRODUCT_ID: u16 = 0xFC05;
const USAGE_PAGE: u16 = 0xFFA0;
const USAGE: u16 = 0x01;

const REPORT_ID: u8 = 0x02;
const PACKET_LENGTH: usize = 16;
const BRIGHTNESS_HIGH: u8 = 0x03;
/// Speed byte of the Direct mode (OpenRGB `tecknet_speed_mode_data`).
const SPEED_DIRECT: u8 = 0x00;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Tecknet)]
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID) && node.has_usage(USAGE_PAGE, USAGE)
}

/// The feature report that shows `color` in Direct mode.
fn packet(color: Rgb) -> [u8; PACKET_LENGTH] {
    let mut buffer = [0u8; PACKET_LENGTH];

    buffer[0] = REPORT_ID;
    buffer[1] = 0x04;
    buffer[2] = 255 - color.r;
    buffer[3] = 255 - color.g;
    buffer[4] = 255 - color.b;
    buffer[5] = BRIGHTNESS_HIGH;
    buffer[6] = SPEED_DIRECT;
    buffer
}

/// "Manufacturer Product" as OpenRGB builds it from the HID strings.
fn device_name(node: &HidDeviceInfo) -> String {
    let name = format!("{} {}", node.manufacturer, node.product);
    let name = name.trim();

    if name.is_empty() {
        "Tecknet M008".to_string()
    } else {
        name.to_string()
    }
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: device_name(node),
        vendor: "Tecknet".to_string(),
        kind: DeviceKind::Mouse,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Logo", 1)],
    }
}

/// What the device needs from the HID layer.
trait Link: Send {
    fn send_feature_report(&mut self, data: &[u8]) -> std::io::Result<()>;
}

impl Link for HidDevice {
    fn send_feature_report(&mut self, data: &[u8]) -> std::io::Result<()> {
        HidDevice::send_feature_report(self, data).map(|_| ())
    }
}

struct Tecknet;

impl Driver for Tecknet {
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

            match node.open() {
                Ok(io) => devices.push(Box::new(TecknetMouse {
                    info: build_info(&node),
                    link: io,
                })),
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB Tecknet controller to the id of the node its location
/// names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != "Tecknet" {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        device_name(node),
        colors,
    ))
}

struct TecknetMouse<L: Link> {
    info: DeviceInfo,
    link: L,
}

impl<L: Link> Device for TecknetMouse<L> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = *colors
            .first()
            .ok_or_else(|| Error::protocol("the Tecknet mouse takes one colour"))?;

        self.link
            .send_feature_report(&packet(color))
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use std::path::PathBuf;

    fn node(vendor: u16, product: u16, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: vendor,
            product_id: product,
            interface_number: Some(1),
            serial: String::new(),
            name: String::new(),
            manufacturer: "Tecknet".into(),
            product: "Gaming Mouse".into(),
            physical_path: "usb-0000:0d:00.0-2/input1".into(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    #[derive(Default)]
    struct Recorder {
        reports: Vec<Vec<u8>>,
    }

    impl Link for Recorder {
        fn send_feature_report(&mut self, data: &[u8]) -> std::io::Result<()> {
            self.reports.push(data.to_vec());
            Ok(())
        }
    }

    #[test]
    fn matches_the_registered_usage() {
        assert!(is_candidate(&node(0x04D9, 0xFC05, &[(0xFFA0, 1)])));
        assert!(!is_candidate(&node(0x04D9, 0xFC05, &[(0x01, 2)])));
        assert!(!is_candidate(&node(0x04D9, 0xFC06, &[(0xFFA0, 1)])));
        assert!(!is_candidate(&node(0x046D, 0xFC05, &[(0xFFA0, 1)])));
    }

    #[test]
    fn packet_inverts_the_colour() {
        let report = packet(Rgb::new(0x10, 0xFF, 0x00));

        assert_eq!(
            report,
            [0x02, 0x04, 0xEF, 0x00, 0xFF, 0x03, 0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0]
        );
    }

    #[test]
    fn device_writes_one_feature_report() {
        let info = build_info(&node(0x04D9, 0xFC05, &[(0xFFA0, 1)]));
        assert_eq!(info.name, "Tecknet Gaming Mouse");
        assert_eq!(info.led_count(), 1);

        let mut device = TecknetMouse {
            info,
            link: Recorder::default(),
        };
        device.set_colors(&[Rgb::WHITE]).unwrap();

        assert_eq!(device.link.reports.len(), 1);
        assert_eq!(device.link.reports[0][..6], [0x02, 0x04, 0, 0, 0, 0x03]);
        assert!(device.set_colors(&[]).is_err());
    }

    #[test]
    fn imports_a_profile_controller() {
        let nodes = [node(0x04D9, 0xFC05, &[(0xFFA0, 1)])];
        let controller = OpenRgbController {
            name: "Tecknet Gaming Mouse".into(),
            vendor: "Tecknet".into(),
            location: "HID: /dev/hidraw3".into(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &nodes).unwrap();

        assert_eq!(config.id, nodes[0].stable_id());
        assert_eq!(config.colors, vec![Rgb::new(1, 2, 3)]);
        assert!(import_with(&controller, &[]).is_none());
    }
}
