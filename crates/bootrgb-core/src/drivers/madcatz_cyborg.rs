//! MadCatz (Saitek) Cyborg Gaming Light, a USB ambient light.
//!
//! Ported from OpenRGB's `MadCatzCyborgController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the detector registration
//! and the feature reports.
//!
//! Matching (`REGISTER_HID_DETECTOR`): vendor 0x06A3, product 0x0DC5, any
//! interface and usage. When the light shows up on several hidraw nodes,
//! each node becomes a device (ids `...#2`, `...#3`), like in OpenRGB.
//!
//! Detection only opens the hidraw node. OpenRGB sends the "enable"
//! feature report `A1 00` and the intensity `A6 00 64` while it creates the
//! controller; bootrgb defers both to the first [`Device::set_colors`] of
//! a device, so detection writes nothing. The colour is the feature report
//! `A2 00 <r> <g> <b> 00 00 00 00`. The protocol has no save command.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x06A3;
const PRODUCT_ID: u16 = 0x0DC5;

const NAME: &str = "MadCatz Cyborg Gaming Light";

const CMD_ENABLE: u8 = 0xA1;
const CMD_COLOR: u8 = 0xA2;
const CMD_INTENSITY: u8 = 0xA6;

/// The only brightness OpenRGB's "Direct" mode starts with.
const INTENSITY: u8 = 100;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(MadCatzCyborg)]
}

fn matches(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID)
}

fn enable_report() -> [u8; 2] {
    [CMD_ENABLE, 0x00]
}

/// Intensity is clamped to 0-100 like `SetIntensity`.
fn intensity_report(intensity: u8) -> [u8; 3] {
    [CMD_INTENSITY, 0x00, intensity.min(100)]
}

fn color_report(color: Rgb) -> [u8; 9] {
    [CMD_COLOR, 0x00, color.r, color.g, color.b, 0, 0, 0, 0]
}

trait Transport: Send {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Transport for HidDevice {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<()> {
        HidDevice::send_feature_report(self, data).map(|_| ())
    }
}

struct MadCatzCyborg;

impl Driver for MadCatzCyborg {
    fn name(&self) -> &'static str {
        "madcatz_cyborg"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| matches(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids: Vec<String> = Vec::new();

        for node in nodes {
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

            let info = DeviceInfo {
                id: unique_id(node.stable_id(), &mut ids),
                name: NAME.to_string(),
                vendor: "MadCatz".to_string(),
                kind: DeviceKind::Other,
                location: node.location(),
                driver: self.name().to_string(),
                zones: vec![ZoneInfo::fixed("Cyborg", 1)],
            };

            devices.push(Box::new(Light::new(info, io)));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// `base`, or `base#2`, `base#3`, ... when a device already took it.
fn unique_id(base: String, taken: &mut Vec<String>) -> String {
    let mut id = base.clone();
    let mut number = 1;

    while taken.contains(&id) {
        number += 1;
        id = format!("{base}#{number}");
    }

    taken.push(id.clone());
    id
}

/// OpenRGB stores this controller's location without the `HID: ` prefix.
fn location_path(controller: &OpenRgbController) -> Option<&str> {
    let location = controller.location.trim();

    location
        .strip_prefix("HID: ")
        .map(str::trim)
        .or_else(|| location.starts_with("/dev/").then_some(location))
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != NAME {
        return None;
    }

    let path = location_path(controller)?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && matches(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

struct Light<T: Transport> {
    info: DeviceInfo,
    io: T,
    enabled: bool,
}

impl<T: Transport> Light<T> {
    fn new(info: DeviceInfo, io: T) -> Light<T> {
        Light {
            info,
            io,
            enabled: false,
        }
    }
}

impl<T: Transport> Device for Light<T> {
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

        let name = &self.info.name;
        let fail = |err| Error::io(format!("writing the colour to {name}"), err);

        if !self.enabled {
            self.io
                .send_feature_report(&enable_report())
                .map_err(fail)?;
            self.io
                .send_feature_report(&intensity_report(INTENSITY))
                .map_err(fail)?;
            self.enabled = true;
        }

        self.io
            .send_feature_report(&color_report(*color))
            .map_err(fail)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[derive(Default)]
    struct Fake {
        reports: Vec<Vec<u8>>,
    }

    impl Transport for Fake {
        fn send_feature_report(&mut self, data: &[u8]) -> io::Result<()> {
            self.reports.push(data.to_vec());
            Ok(())
        }
    }

    fn node() -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(0),
            serial: "00000000".to_string(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-5/input0".to_string(),
            usages: Vec::new(),
        }
    }

    fn light() -> Light<Fake> {
        Light::new(
            DeviceInfo {
                id: "hid:06a3:0dc5:x".into(),
                name: NAME.into(),
                vendor: "MadCatz".into(),
                kind: DeviceKind::Other,
                location: String::new(),
                driver: "madcatz_cyborg".into(),
                zones: vec![ZoneInfo::fixed("Cyborg", 1)],
            },
            Fake::default(),
        )
    }

    #[test]
    fn reports_follow_openrgb() {
        assert_eq!(enable_report(), [0xA1, 0x00]);
        assert_eq!(intensity_report(100), [0xA6, 0x00, 100]);
        assert_eq!(intensity_report(250), [0xA6, 0x00, 100]);
        assert_eq!(
            color_report(Rgb::new(1, 2, 3)),
            [0xA2, 0x00, 1, 2, 3, 0, 0, 0, 0]
        );
    }

    #[test]
    fn enable_and_intensity_come_with_the_first_colour_only() {
        let mut light = light();

        light.set_colors(&[Rgb::new(9, 8, 7)]).unwrap();
        light.set_colors(&[Rgb::BLACK]).unwrap();

        assert_eq!(
            light.io.reports,
            vec![
                vec![0xA1, 0x00],
                vec![0xA6, 0x00, 100],
                vec![0xA2, 0x00, 9, 8, 7, 0, 0, 0, 0],
                vec![0xA2, 0x00, 0, 0, 0, 0, 0, 0, 0],
            ]
        );
        assert!(light.set_colors(&[]).is_err());
    }

    #[test]
    fn imports_with_or_without_the_hid_prefix() {
        let nodes = [node()];
        let mut controller = OpenRgbController {
            name: NAME.into(),
            location: "/dev/hidraw4".into(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };

        let expected = "hid:06a3:0dc5:usb-0000:00:14.0-5";
        assert_eq!(import_with(&controller, &nodes).unwrap().id, expected);

        controller.location = "HID: /dev/hidraw4".into();
        assert_eq!(import_with(&controller, &nodes).unwrap().id, expected);

        controller.location = "/dev/hidraw7".into();
        assert!(import_with(&controller, &nodes).is_none());
    }
}
