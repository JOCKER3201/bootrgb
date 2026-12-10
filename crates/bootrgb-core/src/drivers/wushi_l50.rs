// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Wushi L50 / JSAUX RGB docking station.
//!
//! Ported from OpenRGB release 1.1 `Controllers/WushiController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `DetectWushiL50USBControllers`, `WushiL50USBController::setMode` and the
//! four "Dock Zone" LEDs of `RGBController_WushiL50USB`.
//!
//! Matching, as OpenRGB's `REGISTER_HID_WRAPPED_DETECTOR`: vendor 0x306F,
//! product 0x1234, any interface and usage. OpenRGB would create one
//! controller per usage pair of a node; here one hidraw node is one device.
//! Detection only opens the node; it writes nothing.
//!
//! `set_colors` sends OpenRGB's "Direct" mode: a 65 byte feature report
//! (report id 0x16 is the first byte on Linux) with the static effect (1),
//! the slowest speed (1), high brightness (2), four RGB colours at offsets
//! 4, 7, 10 and 13 and both wave direction bytes 0. The effect modes
//! (breathing, rainbow wave, spectrum cycle, race, stacking) are not
//! ported: bootrgb only needs colours. Nothing is stored; the device has no
//! save command. The `0xCC` report id OpenRGB prepends on Windows is not
//! used.
//!
//! Device id: `hid:306f:1234:<serial or port path>`.

use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "wushi_l50";
const DEVICE_NAME: &str = "JSAUX RGB Docking Station";
const VENDOR: &str = "Wushi";
const ZONE_NAME: &str = "Dock";

const VENDOR_ID: u16 = 0x306F;
const PRODUCT_ID: u16 = 0x1234;

const PACKET_LEN: usize = 65;
const LED_COUNT: usize = 4;
const REPORT_ID: u8 = 0x16;
const EFFECT_STATIC: u8 = 1;
const SPEED_SLOWEST: u8 = 1;
const BRIGHTNESS_HIGH: u8 = 2;

/// The LED names OpenRGB gives the four dock zones.
pub const LED_NAMES: [&str; LED_COUNT] =
    ["Dock Zone 1", "Dock Zone 2", "Dock Zone 3", "Dock Zone 4"];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(WushiL50Driver)]
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
}

/// `WushiL50USBController::setMode` with the Linux offset.
fn packet(effect: u8, speed: u8, brightness: u8, colors: &[Rgb; LED_COUNT]) -> [u8; PACKET_LEN] {
    let mut buffer = [0u8; PACKET_LEN];

    buffer[0x00] = REPORT_ID;
    buffer[0x01] = effect;
    buffer[0x02] = speed;
    buffer[0x03] = brightness;

    for (index, color) in colors.iter().enumerate() {
        let offset = 0x04 + index * 3;
        buffer[offset..offset + 3].copy_from_slice(&[color.r, color.g, color.b]);
    }

    // wave_ltr (0x11) and wave_rtl (0x12) stay 0
    buffer
}

struct WushiL50 {
    info: DeviceInfo,
    device: HidDevice,
}

impl Device for WushiL50 {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let colors: &[Rgb; LED_COUNT] = colors.try_into().map_err(|_| {
            Error::config(format!(
                "{}: expected {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            ))
        })?;

        self.device
            .send_feature_report(&packet(
                EFFECT_STATIC,
                SPEED_SLOWEST,
                BRIGHTNESS_HIGH,
                colors,
            ))
            .map(|_| ())
            .map_err(|err| Error::io(format!("{}: sending the colours", self.info.name), err))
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
        zones: vec![ZoneInfo::fixed(ZONE_NAME, LED_COUNT)],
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

struct WushiL50Driver;

impl Driver for WushiL50Driver {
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

                    devices.push(Box::new(WushiL50 {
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

        (colors.len() == LED_COUNT)
            .then(|| DeviceConfig::new(info.stable_id(), controller.name.clone(), colors))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};

    fn node(product_id: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw8"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id,
            interface_number: Some(0),
            serial: "L50-0001".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-4/input0".into(),
            usages: vec![HidUsage {
                page: 0xFF00,
                usage: 1,
            }],
        }
    }

    #[test]
    fn matches_vendor_and_product_only() {
        assert!(is_supported(&node(0x1234)));
        assert!(!is_supported(&node(0x1235)));
    }

    #[test]
    fn packet_layout() {
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
        ];
        let packet = packet(EFFECT_STATIC, SPEED_SLOWEST, BRIGHTNESS_HIGH, &colors);

        assert_eq!(packet.len(), 65);
        assert_eq!(
            &packet[..17],
            &[0x16, 1, 1, 2, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 0]
        );
        assert!(packet[16..].iter().all(|byte| *byte == 0));
    }

    #[test]
    fn describes_the_device() {
        let info = node(0x1234);
        let described = device_info(&info, info.stable_id());

        assert_eq!(described.id, "hid:306f:1234:L50-0001");
        assert_eq!(described.name, "JSAUX RGB Docking Station");
        assert_eq!(described.vendor, "Wushi");
        assert_eq!(described.zones, vec![ZoneInfo::fixed("Dock", 4)]);
        assert_eq!(LED_NAMES[3], "Dock Zone 4");
    }

    #[test]
    fn numbers_duplicate_ids() {
        let mut used = Vec::new();

        assert_eq!(unique_id("hid:a".into(), &mut used), "hid:a");
        assert_eq!(unique_id("hid:a".into(), &mut used), "hid:a#2");
    }

    #[test]
    fn ignores_foreign_profiles() {
        let controller = OpenRgbController {
            vendor: "Other".into(),
            location: "HID: /dev/hidraw8".into(),
            colors: vec![Rgb::WHITE; 4],
            ..OpenRgbController::default()
        };

        assert!(WushiL50Driver.import_openrgb(&controller).is_none());
    }
}
