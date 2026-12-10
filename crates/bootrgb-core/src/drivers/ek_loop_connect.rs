// SPDX-License-Identifier: GPL-2.0-or-later
//
//! EK-Loop Connect (EK Water Blocks) addressable RGB controller.
//!
//! Ported from OpenRGB release 1.1 `Controllers/EKController` (Chris M,
//! GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `DetectEKControllers`, `EKController::SendUpdate` and the single "EK LED"
//! of `RGBController_EKController`.
//!
//! Matching, as OpenRGB's `REGISTER_HID_DETECTOR_IPU`: vendor 0x0483,
//! product 0x5750, USB interface 0, usage page 0xFFA0, usage 1. Detection
//! only opens the node; it writes nothing. The device is named like OpenRGB
//! names it, from the USB manufacturer and product strings.
//!
//! `set_colors` sends OpenRGB's "Static" mode: one 63 byte output report
//! (report id 0x10) with the static effect (mode byte 0x01 at offset 12,
//! speed 0) and the colour at offsets 16 to 18. The device has one colour
//! for the whole Loop Connect; the effect modes (breathing, fading,
//! marquee, covering marquee, pulse, spectrum wave, alternating, candle)
//! are not ported: bootrgb only needs a colour. Nothing is stored.
//!
//! Device id: `hid:0483:5750:<serial or port path>`.

use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "ek_loop_connect";
const DEFAULT_NAME: &str = "EK Loop Connect";
const VENDOR: &str = "EK";
const ZONE_NAME: &str = "Loop Connect";

const VENDOR_ID: u16 = 0x0483;
const PRODUCT_ID: u16 = 0x5750;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0xFFA0;
const USAGE: u16 = 1;

const PACKET_LEN: usize = 0x3F;

/// `ek_colour_mode_data[EK_MODE_STATIC]`.
const STATIC_MODE_DATA: [u8; 16] = [
    0x10, 0x12, 0x29, 0xAA, 0x01, 0x10, 0xA2, 0x60, 0x00, 0x10, 0x20, 0x01, 0x01, 0x00, 0xFF, 0x64,
];
const SPEED_BYTE: usize = 14;
const RED_BYTE: usize = 16;
const GREEN_BYTE: usize = 17;
const BLUE_BYTE: usize = 18;
/// `ek_speed_mode_data[EK_MODE_STATIC][EK_SPEED_NORMAL]`.
const STATIC_SPEED: u8 = 0x00;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(EkLoopConnectDriver)]
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

/// `EKController::SendUpdate` in static mode.
fn static_packet(color: Rgb) -> [u8; PACKET_LEN] {
    let mut buffer = [0u8; PACKET_LEN];

    buffer[..STATIC_MODE_DATA.len()].copy_from_slice(&STATIC_MODE_DATA);
    buffer[RED_BYTE] = color.r;
    buffer[GREEN_BYTE] = color.g;
    buffer[BLUE_BYTE] = color.b;
    buffer[SPEED_BYTE] = STATIC_SPEED;
    buffer[10] = 0x10;
    buffer[47] = 0xFF;
    buffer[48] = 0x00;
    buffer
}

/// OpenRGB's `<manufacturer> <product>`.
fn device_name(info: &HidDeviceInfo) -> String {
    let name = format!("{} {}", info.manufacturer.trim(), info.product.trim());
    let name = name.trim();

    if name.is_empty() {
        DEFAULT_NAME.to_string()
    } else {
        name.to_string()
    }
}

struct EkLoopConnect {
    info: DeviceInfo,
    device: HidDevice,
}

impl Device for EkLoopConnect {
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
            .write(&static_packet(*color))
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
        name: device_name(info),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::LedStrip,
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

struct EkLoopConnectDriver;

impl Driver for EkLoopConnectDriver {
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

                    devices.push(Box::new(EkLoopConnect {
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
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: "0000000000".into(),
            name: String::new(),
            manufacturer: "EKWB".into(),
            product: "EK-Loop Connect".into(),
            physical_path: "usb-0000:0d:00.0-5/input0".into(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn matches_the_control_interface() {
        assert!(is_supported(&node(Some(0), 0xFFA0, 1)));
        assert!(!is_supported(&node(Some(1), 0xFFA0, 1)));
        assert!(!is_supported(&node(Some(0), 0xFFA0, 2)));
        assert!(!is_supported(&node(Some(0), 0x0001, 1)));
        assert!(!is_supported(&node(None, 0xFFA0, 1)));
    }

    #[test]
    fn static_packet_layout() {
        let packet = static_packet(Rgb::new(0xAA, 0xBB, 0xCC));

        assert_eq!(packet.len(), 63);
        assert_eq!(
            &packet[..19],
            &[
                0x10, 0x12, 0x29, 0xAA, 0x01, 0x10, 0xA2, 0x60, 0x00, 0x10, 0x10, 0x01, 0x01, 0x00,
                0x00, 0x64, 0xAA, 0xBB, 0xCC
            ]
        );
        assert!(packet[19..47].iter().all(|byte| *byte == 0));
        assert_eq!(packet[47], 0xFF);
        assert!(packet[48..].iter().all(|byte| *byte == 0));
    }

    #[test]
    fn names_the_device_from_the_usb_strings() {
        let mut info = node(Some(0), 0xFFA0, 1);

        assert_eq!(device_name(&info), "EKWB EK-Loop Connect");

        info.manufacturer.clear();
        info.product.clear();
        assert_eq!(device_name(&info), "EK Loop Connect");
    }

    #[test]
    fn describes_the_device() {
        let info = node(Some(0), 0xFFA0, 1);
        let described = device_info(&info, "hid:0483:5750:x".into());

        assert_eq!(described.kind, DeviceKind::LedStrip);
        assert_eq!(described.vendor, "EK");
        assert_eq!(described.location, "HID: /dev/hidraw5");
        assert_eq!(described.zones, vec![ZoneInfo::fixed("Loop Connect", 1)]);
        // An all-zero serial is no serial: the id uses the port path
        assert_eq!(info.stable_id(), "hid:0483:5750:usb-0000:0d:00.0-5");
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
            location: "HID: /dev/hidraw5".into(),
            colors: vec![Rgb::WHITE],
            ..OpenRgbController::default()
        };

        assert!(EkLoopConnectDriver.import_openrgb(&controller).is_none());
    }
}
