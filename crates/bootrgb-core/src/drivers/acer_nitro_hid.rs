// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Acer Nitro laptop keyboard backlight and extra LED (ENEK embedded
//! controller, USB HID 0cf2:5130).
//!
//! Ported from OpenRGB release 1.1, `Controllers/AcerNitroHidKeyboardController`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_PU("AcerNitroHidKeyboardController", ...,
//! 0x0CF2, 0x5130, 0xFF5A, 0x01)`: vendor 0x0CF2, product 0x5130, usage
//! page 0xFF5A, usage 0x01, any interface. The node is only opened;
//! nothing is written during detection (OpenRGB does not write either).
//! One node yields two devices that share the handle, like OpenRGB's two
//! RGB controllers: the four-zone keyboard backlight (device id 0x21) and
//! the single LED (device id 0x65). The first keeps the plain HID id, the
//! second gets the `#2` suffix.
//!
//! # Writing colours
//!
//! OpenRGB "Direct" mode: one 11-byte feature report per LED,
//! `A4 <device id> 02 <brightness 100> 00 01 R G B <1 << led> 00`, i.e. the
//! controller's static effect on one zone at a time. No effect, save or
//! brightness-persist command is sent.
//!
//! Skipped: the effect modes (Breathing, Neon, Wave, Shifting, Zoom,
//! Meteor, Twinkling) and the all-zones static report; Direct already
//! shows any colour.

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x0CF2;
const PRODUCT_ID: u16 = 0x5130;
const USAGE_PAGE: u16 = 0xFF5A;
const USAGE: u16 = 0x01;

const VENDOR: &str = "Acer";
const DRIVER: &str = "acer_nitro_hid";

const PACKET_SIZE: usize = 11;
const REPORT_ID: u8 = 0xA4;
const MODE_STATIC: u8 = 0x02;
const BRIGHTNESS: u8 = 100;
/// Zones of the keyboard backlight (`ACER_HID_NUM_ZONES`).
const KEYBOARD_ZONES: usize = 4;

/// The two logical devices behind the one HID node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Part {
    Keyboard,
    Led,
}

impl Part {
    const ALL: [Part; 2] = [Part::Keyboard, Part::Led];

    /// OpenRGB `device_id`.
    fn device_id(self) -> u8 {
        match self {
            Part::Keyboard => 0x21,
            Part::Led => 0x65,
        }
    }

    fn name(self) -> &'static str {
        match self {
            Part::Keyboard => "Acer Nitro HID Keyboard",
            Part::Led => "Acer Nitro HID LED Device",
        }
    }

    fn kind(self) -> DeviceKind {
        match self {
            Part::Keyboard => DeviceKind::Keyboard,
            Part::Led => DeviceKind::Other,
        }
    }

    fn zones(self) -> Vec<ZoneInfo> {
        match self {
            Part::Keyboard => vec![ZoneInfo::fixed("Keyboard Backlight Zone", KEYBOARD_ZONES)],
            Part::Led => vec![ZoneInfo::fixed("LED", 1)],
        }
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AcerNitroHid)]
}

/// The feature report that sets one LED to a static colour.
fn led_report(device_id: u8, led: usize, color: Rgb) -> [u8; PACKET_SIZE] {
    [
        REPORT_ID,
        device_id,
        MODE_STATIC,
        BRIGHTNESS,
        0,
        1,
        color.r,
        color.g,
        color.b,
        1 << led,
        0,
    ]
}

/// One report per LED, at most four (OpenRGB `ACER_HID_NUM_ZONES`).
fn frames(device_id: u8, colors: &[Rgb]) -> Vec<[u8; PACKET_SIZE]> {
    colors
        .iter()
        .take(KEYBOARD_ZONES)
        .enumerate()
        .map(|(led, color)| led_report(device_id, led, *color))
        .collect()
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID) && info.has_usage(USAGE_PAGE, USAGE)
}

struct AcerNitroHid;

impl Driver for AcerNitroHid {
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
                Ok(hid) => Arc::new(Mutex::new(hid)),
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let base_id = info.stable_id();

            for part in Part::ALL {
                let taken = devices.len();
                let id = if taken == 0 {
                    base_id.clone()
                } else {
                    format!("{base_id}#{}", taken + 1)
                };

                devices.push(Box::new(NitroDevice {
                    info: DeviceInfo {
                        id,
                        name: part.name().to_string(),
                        vendor: VENDOR.to_string(),
                        kind: part.kind(),
                        location: info.location(),
                        driver: DRIVER.to_string(),
                        zones: part.zones(),
                    },
                    part,
                    hid: Arc::clone(&hid),
                }));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let part = Part::ALL
            .into_iter()
            .find(|part| part.name() == controller.name)?;
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;

        if !is_supported(&info) {
            return None;
        }

        let leds: usize = part.zones().iter().map(|zone| zone.led_count).sum();
        let static_color = controller
            .active_mode
            .and_then(|index| controller.modes.get(index))
            .filter(|mode| mode.name == "Static")
            .and_then(|mode| mode.colors.first().copied());
        let colors = match static_color {
            Some(color) => vec![color; leds],
            None => controller.effective_colors(),
        };

        if colors.len() != leds {
            return None;
        }

        let base_id = info.stable_id();
        let id = match part {
            Part::Keyboard => base_id,
            Part::Led => format!("{base_id}#2"),
        };

        Some(DeviceConfig::new(id, part.name(), colors))
    }
}

struct NitroDevice {
    info: DeviceInfo,
    part: Part,
    hid: Arc<Mutex<HidDevice>>,
}

impl Device for NitroDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        // The mutex is shared with the sibling device so that the reports of
        // both never interleave
        let mut hid = self
            .hid
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());

        for frame in frames(self.part.device_id(), colors) {
            hid.send_feature_report(&frame)
                .map_err(|err| Error::io("sending a lighting report", err))?;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;

    #[test]
    fn report_layout() {
        let report = led_report(0x21, 2, Rgb::new(0xAA, 0xBB, 0xCC));

        assert_eq!(
            report,
            [0xA4, 0x21, 0x02, 100, 0, 1, 0xAA, 0xBB, 0xCC, 0b0100, 0]
        );
    }

    #[test]
    fn keyboard_sends_four_reports_with_zone_masks() {
        let colors = [Rgb::new(1, 0, 0); 4];
        let frames = frames(0x21, &colors);
        let masks: Vec<u8> = frames.iter().map(|frame| frame[9]).collect();

        assert_eq!(masks, [1, 2, 4, 8]);
        assert!(frames.iter().all(|frame| frame[1] == 0x21));
    }

    #[test]
    fn led_device_uses_its_own_id_and_one_report() {
        let frames = frames(0x65, &[Rgb::new(9, 8, 7)]);

        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0][1], 0x65);
        assert_eq!(frames[0][9], 1);
        assert_eq!(&frames[0][6..9], &[9, 8, 7]);
    }

    #[test]
    fn extra_colors_are_ignored() {
        assert_eq!(frames(0x21, &[Rgb::BLACK; 6]).len(), 4);
    }

    #[test]
    fn detection_needs_the_vendor_usage() {
        let mut info = HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(1),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: vec![HidUsage {
                page: 0x01,
                usage: 0x06,
            }],
        };

        assert!(!is_supported(&info));
        info.usages.push(HidUsage {
            page: USAGE_PAGE,
            usage: USAGE,
        });
        assert!(is_supported(&info));
        info.product_id = 0x5131;
        assert!(!is_supported(&info));
    }

    #[test]
    fn zone_layout() {
        assert_eq!(Part::Keyboard.zones()[0].led_count, 4);
        assert_eq!(Part::Led.zones()[0].led_count, 1);
        assert_eq!(Part::Keyboard.device_id(), 0x21);
        assert_eq!(Part::Led.device_id(), 0x65);
    }
}
