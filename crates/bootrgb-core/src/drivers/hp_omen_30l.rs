// SPDX-License-Identifier: GPL-2.0-or-later
//
//! HP Omen 30L desktop lighting (USB HID 103c:84fd).
//!
//! Ported from OpenRGB release 1.1, `Controllers/HPOmen30LController`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR("HP Omen 30L", ..., 0x103C, 0x84FD)`: every
//! hidraw node with that vendor and product id, any interface and usage.
//! The node is only opened; nothing is written during detection (OpenRGB
//! does not write either).
//!
//! # Zones
//!
//! Seven single-LED zones, in OpenRGB's order: Omen Logo, Light Bar, Front
//! Fan, CPU Cooler, Front Bottom Fan, Front Middle Fan, Front Top Fan.
//!
//! # Writing colours
//!
//! OpenRGB "Direct" mode: one 58-byte output report per zone (report id 0,
//! then OpenRGB's `usb_buf[1..]`), selecting the zone in byte 0x36, power
//! state "on" in byte 0x37 and the direct effect (0x04) in bytes 0x03 and
//! 0x31 with the colour at `0x08 + 4 * zone` as `[brightness, R, G, B]`.
//! Only the powered-on profile is touched, never the suspend profile, and
//! nothing is saved (OpenRGB documents the device as "no save").
//!
//! Skipped: the effect modes (Static, Breathing, Colour Cycle, Blinking,
//! Wave, Radial) and the theme selection; they need a host that keeps
//! running or are not per-LED colours.

use std::path::{Path, PathBuf};
use std::sync::Mutex;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x103C;
const PRODUCT_ID: u16 = 0x84FD;

const NAME: &str = "HP Omen 30L";
const VENDOR: &str = "HP";
const DRIVER: &str = "hp_omen_30l";

const BUFFER_SIZE: usize = 58;
const VERSION_ID: u8 = 0x12;
const MAX_BRIGHTNESS: u8 = 0x64;
const MODE_DIRECT: u8 = 0x04;
const POWER_ON: u8 = 0x01;

/// Zone names and OpenRGB zone ids (`HP_OMEN_30L_*_ZONE`), in OpenRGB's
/// order.
const ZONES: [(&str, u8); 7] = [
    ("Omen Logo", 0x01),
    ("Light Bar", 0x02),
    ("Front Fan", 0x03),
    ("CPU Cooler", 0x04),
    ("Front Bottom Fan", 0x05),
    ("Front Middle Fan", 0x06),
    ("Front Top Fan", 0x07),
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(HpOmen30L)]
}

/// The direct-mode report for one zone (`zone_id` is 1-7).
fn direct_report(zone_id: u8, color: Rgb) -> [u8; BUFFER_SIZE] {
    let mut buf = [0u8; BUFFER_SIZE];
    let base = 0x08 + usize::from(zone_id - 1) * 4;

    buf[0x02] = VERSION_ID;
    buf[0x03] = MODE_DIRECT;
    buf[0x04] = 0x01;
    buf[0x05] = 0x01;
    buf[0x30] = MAX_BRIGHTNESS;
    buf[0x31] = MODE_DIRECT;
    buf[0x36] = zone_id;
    buf[0x37] = POWER_ON;
    buf[base] = MAX_BRIGHTNESS;
    buf[base + 1] = color.r;
    buf[base + 2] = color.g;
    buf[base + 3] = color.b;
    buf
}

/// The reports for a full colour update, one per zone.
fn frames(colors: &[Rgb]) -> Vec<[u8; BUFFER_SIZE]> {
    ZONES
        .iter()
        .zip(colors)
        .map(|((_, zone_id), color)| direct_report(*zone_id, *color))
        .collect()
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
}

struct HpOmen30L;

impl Driver for HpOmen30L {
    fn name(&self) -> &'static str {
        DRIVER
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_supported(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let hid = match info.open() {
                Ok(hid) => hid,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let base_id = info.stable_id();
            let id = match devices.len() {
                0 => base_id,
                taken => format!("{base_id}#{}", taken + 1),
            };

            devices.push(Box::new(Omen30L {
                info: device_info(id, info),
                hid: Mutex::new(hid),
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != NAME {
            return None;
        }

        let info = resolve_hid(controller)?;

        if !is_supported(&info) {
            return None;
        }

        let colors = controller.effective_colors();

        if colors.len() != ZONES.len() {
            return None;
        }

        Some(DeviceConfig::new(info.stable_id(), NAME, colors))
    }
}

/// The hidraw node an OpenRGB profile entry points at, read from sysfs.
fn resolve_hid(controller: &OpenRgbController) -> Option<HidDeviceInfo> {
    let path = controller.hid_path()?;
    let node = Path::new(path).file_name()?.to_str()?;

    hid::read_device_info(
        &Path::new("/sys/class/hidraw").join(node),
        PathBuf::from(path),
    )
}

fn device_info(id: String, node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id,
        name: NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Motherboard,
        location: node.location(),
        driver: DRIVER.to_string(),
        zones: ZONES
            .iter()
            .map(|(name, _)| ZoneInfo::fixed(*name, 1))
            .collect(),
    }
}

struct Omen30L {
    info: DeviceInfo,
    hid: Mutex<HidDevice>,
}

impl Device for Omen30L {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != ZONES.len() {
            return Err(Error::protocol(format!(
                "{NAME} takes {} colours, got {}",
                ZONES.len(),
                colors.len()
            )));
        }

        let mut hid = self
            .hid
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        let mut first_error = None;

        // A failed zone does not stop the others
        for frame in frames(colors) {
            if let Err(err) = hid.write(&frame) {
                first_error.get_or_insert(Error::io("writing a zone report", err));
            }
        }

        first_error.map_or(Ok(()), Err)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn direct_report_layout() {
        let report = direct_report(0x03, Rgb::new(0x11, 0x22, 0x33));

        assert_eq!(report.len(), 58);
        assert_eq!(report[0], 0x00, "report id");
        assert_eq!(report[0x02], 0x12);
        assert_eq!(report[0x03], 0x04);
        assert_eq!((report[0x04], report[0x05]), (1, 1));
        assert_eq!(report[0x30], 0x64);
        assert_eq!(report[0x31], 0x04);
        assert_eq!(report[0x36], 0x03);
        assert_eq!(report[0x37], 0x01);
        // Zone 3 sits at 0x08 + 2 * 4
        assert_eq!(&report[0x10..0x14], &[0x64, 0x11, 0x22, 0x33]);
        assert!(report[0x08..0x10].iter().all(|&b| b == 0));
        assert!(report[0x14..0x30].iter().all(|&b| b == 0));
    }

    #[test]
    fn last_zone_fits_the_color_block() {
        let report = direct_report(0x07, Rgb::new(1, 2, 3));
        assert_eq!(&report[0x20..0x24], &[0x64, 1, 2, 3]);
        assert_eq!(report[0x36], 7);
    }

    #[test]
    fn one_frame_per_zone() {
        let colors: Vec<Rgb> = (0..7).map(|i| Rgb::new(i, 0, 0)).collect();
        let frames = frames(&colors);

        assert_eq!(frames.len(), 7);

        for (index, frame) in frames.iter().enumerate() {
            assert_eq!(frame[0x36], index as u8 + 1);
            assert_eq!(frame[0x09 + index * 4], index as u8);
        }
    }

    #[test]
    fn matches_only_the_omen_ids() {
        let mut info = HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(0),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-3/input0".into(),
            usages: Vec::new(),
        };

        assert!(is_supported(&info));
        info.product_id = 0x84FE;
        assert!(!is_supported(&info));
    }

    #[test]
    fn zone_table() {
        let info = device_info(
            "hid:103c:84fd:x".into(),
            &HidDeviceInfo {
                path: PathBuf::from("/dev/hidraw3"),
                sysfs_path: PathBuf::new(),
                bus_type: hid::BUS_USB,
                vendor_id: VENDOR_ID,
                product_id: PRODUCT_ID,
                interface_number: None,
                serial: String::new(),
                name: String::new(),
                manufacturer: String::new(),
                product: String::new(),
                physical_path: String::new(),
                usages: Vec::new(),
            },
        );

        assert_eq!(info.led_count(), 7);
        assert_eq!(info.zones[3].name, "CPU Cooler");
        assert_eq!(info.location, "HID: /dev/hidraw3");
    }
}
