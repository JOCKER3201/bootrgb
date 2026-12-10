// SPDX-License-Identifier: GPL-2.0-or-later
//
//! AOC AGON AMM700 RGB mousemat.
//!
//! Ported from OpenRGB release 1.1 `Controllers/AOCMousematController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `DetectAOCMousematControllers`, the feature report of
//! `AOCMousematController::SendPacket` and the single "Mousemat" LED of
//! `RGBController_AOCMousemat`.
//!
//! Matching, as OpenRGB's `REGISTER_HID_DETECTOR_IPU`: vendor 0x3938,
//! product 0x1162, USB interface 1, usage page 0xFF19, usage 0xFF19.
//! Detection only opens the node; it writes nothing.
//!
//! `set_colors` sends OpenRGB's "Direct" mode, a 32 byte feature report
//! (report id 0x20) with the static single-colour effect, brightness 3
//! (maximum), speed 2 and clockwise direction. The effect modes (breathing,
//! flashing, waves, spectrum cycle) are not ported: bootrgb only needs a
//! colour. The mousemat has one LED and no save command.
//!
//! Device id: `hid:3938:1162:<serial or port path>`.

use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "aoc_mousemat";
const DEVICE_NAME: &str = "AOC AGON AMM700";
const VENDOR: &str = "AOC";
const ZONE_NAME: &str = "Mousemat";

const VENDOR_ID: u16 = 0x3938;
const PRODUCT_ID: u16 = 0x1162;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF19;
const USAGE: u16 = 0xFF19;

const REPORT_LEN: usize = 32;
const REPORT_ID: u8 = 0x20;

/// `AOC_MOUSEMAT_MODE_STATIC_SINGLE_COLOR`.
const MODE_STATIC: u8 = 0x00;
const BRIGHTNESS_HIGH: u8 = 0x03;
const SPEED_MEDIUM: u8 = 0x02;
const DIRECTION_CLOCKWISE: u8 = 0x00;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AocMousematDriver)]
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

/// `AOCMousematController::SendPacket`.
fn report(mode: u8, brightness: u8, speed: u8, direction: u8, color: Rgb) -> [u8; REPORT_LEN] {
    let mut buffer = [0u8; REPORT_LEN];

    buffer[0x00] = REPORT_ID;
    buffer[0x01] = brightness;
    buffer[0x02] = speed;
    buffer[0x03] = direction;
    buffer[0x04] = 0x01;
    buffer[0x05] = mode;
    buffer[0x06] = color.r;
    buffer[0x07] = color.g;
    buffer[0x08] = color.b;
    buffer[0x09] = 0xFF;
    buffer[0x0C] = 0xFF;
    buffer[0x0D] = 0x3F;
    buffer[0x0F] = 0xFF;
    buffer[0x10] = 0xFF;
    buffer[0x13] = 0xFF;
    buffer[0x17] = 0xFF;
    buffer[0x19] = 0xFF;
    buffer[0x1A] = 0xFF;
    buffer[0x1B] = 0xFF;
    buffer[0x1D] = 0xFF;
    buffer[0x1E] = 0x32;
    buffer[0x1F] = 0x32;
    buffer
}

fn direct_report(color: Rgb) -> [u8; REPORT_LEN] {
    report(
        MODE_STATIC,
        BRIGHTNESS_HIGH,
        SPEED_MEDIUM,
        DIRECTION_CLOCKWISE,
        color,
    )
}

struct AocMousemat {
    info: DeviceInfo,
    device: HidDevice,
}

impl Device for AocMousemat {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::config(format!(
                "{}: expected 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        self.device
            .send_feature_report(&direct_report(*color))
            .map(|_| ())
            .map_err(|err| Error::io(format!("{}: sending the colour", self.info.name), err))
    }
}

/// `base` for the first device with that id, then `base#2`, `base#3`, ...
fn unique_id(base: String, used: &mut Vec<String>) -> String {
    let count = used.iter().filter(|id| **id == base).count();
    used.push(base.clone());

    if count == 0 {
        base
    } else {
        format!("{base}#{}", count + 1)
    }
}

fn device_info(info: &HidDeviceInfo, id: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Other,
        location: info.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed(ZONE_NAME, 1)],
    }
}

/// The hidraw node a profile's `HID: /dev/hidrawN` location names, as it is
/// now.
fn resolve_node(controller: &OpenRgbController) -> Option<HidDeviceInfo> {
    let path = controller.hid_path()?;
    let node = Path::new(path).file_name()?.to_str()?;

    hid::read_device_info(
        &Path::new("/sys/class/hidraw").join(node),
        PathBuf::from(path),
    )
}

struct AocMousematDriver;

impl Driver for AocMousematDriver {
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
        let mut used = Vec::new();

        for info in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            match info.open() {
                Ok(device) => {
                    let id = unique_id(info.stable_id(), &mut used);

                    devices.push(Box::new(AocMousemat {
                        info: device_info(info, id),
                        device,
                    }));
                }
                Err(err) => ctx.log(format!("cannot open {}: {err}", info.path.display())),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR {
            return None;
        }

        let info = resolve_node(controller).filter(is_supported)?;
        let colors = controller.effective_colors();

        (colors.len() == 1)
            .then(|| DeviceConfig::new(info.stable_id(), controller.name.clone(), colors))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};

    fn node(interface: Option<u8>, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input1".into(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn matches_only_the_lighting_interface() {
        assert!(is_supported(&node(Some(1), 0xFF19, 0xFF19)));
        assert!(!is_supported(&node(Some(0), 0xFF19, 0xFF19)));
        assert!(!is_supported(&node(Some(1), 0xFF19, 0x0001)));
        assert!(!is_supported(&node(None, 0xFF19, 0xFF19)));

        let mut other = node(Some(1), 0xFF19, 0xFF19);
        other.product_id = 0x1163;
        assert!(!is_supported(&other));
    }

    #[test]
    fn direct_report_layout() {
        let report = direct_report(Rgb::new(0x12, 0x34, 0x56));

        assert_eq!(
            report,
            [
                0x20, 0x03, 0x02, 0x00, 0x01, 0x00, 0x12, 0x34, 0x56, 0xFF, 0x00, 0x00, 0xFF, 0x3F,
                0x00, 0xFF, 0xFF, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00, 0xFF, 0x00, 0xFF, 0xFF, 0xFF,
                0x00, 0xFF, 0x32, 0x32
            ]
        );
    }

    #[test]
    fn effect_report_carries_mode_speed_and_direction() {
        let report = report(0x83, 0x01, 0x03, 0x01, Rgb::BLACK);

        assert_eq!(&report[..6], &[0x20, 0x01, 0x03, 0x01, 0x01, 0x83]);
    }

    #[test]
    fn numbers_duplicate_ids() {
        let mut used = Vec::new();

        assert_eq!(unique_id("hid:a".into(), &mut used), "hid:a");
        assert_eq!(unique_id("hid:a".into(), &mut used), "hid:a#2");
        assert_eq!(unique_id("hid:a".into(), &mut used), "hid:a#3");
        assert_eq!(unique_id("hid:b".into(), &mut used), "hid:b");
    }

    #[test]
    fn describes_the_device() {
        let info = node(Some(1), 0xFF19, 0xFF19);
        let described = device_info(&info, info.stable_id());

        assert_eq!(described.id, "hid:3938:1162:usb-0000:0d:00.0-3");
        assert_eq!(described.name, "AOC AGON AMM700");
        assert_eq!(described.location, "HID: /dev/hidraw3");
        assert_eq!(described.led_count(), 1);
    }

    #[test]
    fn ignores_foreign_profiles() {
        let controller = OpenRgbController {
            vendor: "Other".into(),
            location: "HID: /dev/hidraw3".into(),
            colors: vec![Rgb::WHITE],
            ..OpenRgbController::default()
        };

        assert!(AocMousematDriver.import_openrgb(&controller).is_none());
    }
}
