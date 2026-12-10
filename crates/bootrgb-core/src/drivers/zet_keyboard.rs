// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ZET Blade Optical keyboard (USB 2ea8:2125) over hidraw.
//!
//! Ported from OpenRGB release 1.1 `Controllers/ZETKeyboardController`
//! (`ZETBladeOpticalController`, based on the HyperX Alloy Elite 2 driver
//! by KundaPanda, Moon_darker (Vaker); GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IP("ZET Blade Optical", ..., 0x2EA8,
//! 0x2125, 1, 0xFF00)`: interface 1, usage page 0xFF00 (any usage). The node
//! is only opened, nothing is sent. The device is called "ZET Blade
//! Optical", the name OpenRGB passes to the controller.
//!
//! # Writing colours
//!
//! The keyboard has 104 keys in one zone, `Keyboard`, in the order of
//! [`LED_NAMES`] (the row-major order of OpenRGB's matrix). `set_colors`
//! uses OpenRGB's per-LED "Custom" mode (`SetLEDDirect`): output reports of
//! 65 bytes,
//!
//! ```text
//! 04 AE 01 00 00 1C 02 <brightness 4> FF   header (9 bytes)
//! <key> R G B  <key> R G B ...              12 colours per report
//! ```
//!
//! where the key byte is 0x80 plus the key slot. The 104 keys occupy slots
//! 0 to 124 of the keyboard's 126-slot table; the 22 slots in
//! `SKIP_SLOTS` belong to no key. After the last colour the byte 0xFF ends
//! the transfer (in the last report when it has room, otherwise in an extra
//! report). Reports are 12 ms apart, as in OpenRGB. The brightness is
//! the maximum (4), the colours carry the intensity.
//!
//! OpenRGB marks the mode "automatic save" but sends no save command; the
//! keyboard keeps no per-LED state across power cycles that this driver
//! could influence, and nothing is saved explicitly. The hardware effects
//! (static palette, breathing, ...) are not used.

use std::io;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "zet_keyboard";
const VENDOR: &str = "ZET";
const DEVICE_NAME: &str = "ZET Blade Optical";
const DESCRIPTION: &str = "ZET Blade Optical Keyboard Device";

const ZET_VID: u16 = 0x2EA8;
const ZET_BLADE_OPTICAL_PID: u16 = 0x2125;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF00;

const REPORT_SIZE: usize = 65;
const HEADER_LEN: usize = 9;
const COLOR_LEN: usize = 4;
const KEY_OFFSET: u8 = 0x80;
const MODE_CUSTOM: u8 = 0x1C;
const SPEED_DEFAULT: u8 = 2;
const BRIGHTNESS_MAX: u8 = 4;
const END_MARKER: u8 = 0xFF;
/// `ZET_BLADE_OPTICAL_DELAY`.
const REPORT_DELAY: Duration = Duration::from_millis(12);

/// Key slots of the keyboard's table that carry no key (`SKIP_INDICES`).
const SKIP_SLOTS: [usize; 22] = [
    1, 17, 18, 19, 20, 75, 77, 78, 79, 83, 85, 96, 98, 100, 108, 109, 111, 112, 113, 116, 123, 125,
];

/// The keys of the zone, in LED order (OpenRGB `led_names` without the
/// "Key: " prefix).
pub const LED_NAMES: [&str; 104] = [
    "Escape",
    "F1",
    "F2",
    "F3",
    "F4",
    "F5",
    "F6",
    "F7",
    "F8",
    "F9",
    "F10",
    "F11",
    "F12",
    "Print Screen",
    "Scroll Lock",
    "Pause/Break",
    "`",
    "1",
    "2",
    "3",
    "4",
    "5",
    "6",
    "7",
    "8",
    "9",
    "0",
    "-",
    "=",
    "Backspace",
    "Insert",
    "Home",
    "Page Up",
    "Num Lock",
    "Number Pad /",
    "Number Pad *",
    "Number Pad -",
    "Tab",
    "Q",
    "W",
    "E",
    "R",
    "T",
    "Y",
    "U",
    "I",
    "O",
    "P",
    "[",
    "]",
    "\\ (ANSI)",
    "Delete",
    "End",
    "Page Down",
    "Number Pad 7",
    "Number Pad 8",
    "Number Pad 9",
    "Number Pad +",
    "Caps Lock",
    "A",
    "S",
    "D",
    "F",
    "G",
    "H",
    "J",
    "K",
    "L",
    ";",
    "'",
    "Enter",
    "Number Pad 4",
    "Number Pad 5",
    "Number Pad 6",
    "Left Shift",
    "Z",
    "X",
    "C",
    "V",
    "B",
    "N",
    "M",
    ",",
    ".",
    "/",
    "Right Shift",
    "Up Arrow",
    "Number Pad 1",
    "Number Pad 2",
    "Number Pad 3",
    "Number Pad Enter",
    "Left Control",
    "Left Windows",
    "Left Alt",
    "Space",
    "Right Alt",
    "Right Fn",
    "Menu",
    "Right Control",
    "Left Arrow",
    "Down Arrow",
    "Right Arrow",
    "Number Pad 0",
    "Number Pad .",
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ZetKeyboardDriver)]
}

/// The output-report channel, so the write sequence can be tested.
trait Transport: Send {
    fn write_report(&mut self, report: &[u8; REPORT_SIZE]) -> io::Result<()>;
    fn pause(&mut self, duration: Duration);
}

impl Transport for HidDevice {
    fn write_report(&mut self, report: &[u8; REPORT_SIZE]) -> io::Result<()> {
        self.write(report).map(|_| ())
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

/// The key slot of LED `led`: its index plus the number of skipped slots
/// in front of it.
fn key_slot(led: usize) -> usize {
    let mut slot = led;

    for skip in SKIP_SLOTS {
        if skip <= slot {
            slot += 1;
        }
    }

    slot
}

/// `PrepareHeader(packet, brightness)`: custom mode, speed 2, separator.
fn custom_header(brightness: u8) -> [u8; REPORT_SIZE] {
    let mut report = [0u8; REPORT_SIZE];
    report[0] = 0x04; // report id
    report[1] = 0xAE; // RGB control packet
    report[2] = 0x01;
    report[5] = MODE_CUSTOM;
    report[6] = SPEED_DEFAULT;
    report[7] = brightness;
    report[8] = 0xFF; // separator
    report
}

/// `SetLEDDirect`: the reports that show `colors` (one per LED, in
/// [`LED_NAMES`] order).
fn custom_reports(colors: &[Rgb], brightness: u8) -> Vec<[u8; REPORT_SIZE]> {
    let mut reports = Vec::new();
    let mut report = custom_header(brightness);
    let mut index = HEADER_LEN;
    let mut ended = false;

    for (led, color) in colors.iter().enumerate() {
        report[index] = KEY_OFFSET.wrapping_add(key_slot(led) as u8);
        report[index + 1] = color.r;
        report[index + 2] = color.g;
        report[index + 3] = color.b;
        index += COLOR_LEN;

        let last = led + 1 == colors.len();

        // full report, or the last colour
        if index + HEADER_LEN >= REPORT_SIZE || last {
            if last && index + COLOR_LEN < REPORT_SIZE {
                report[index] = END_MARKER;
                ended = true;
            }

            reports.push(report);
            report = custom_header(brightness);
            index = HEADER_LEN;
        }
    }

    if !ended {
        report[index] = END_MARKER;
        reports.push(report);
    }

    reports
}

struct ZetKeyboard<T: Transport> {
    info: DeviceInfo,
    io: T,
}

impl<T: Transport> Device for ZetKeyboard<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_NAMES.len() {
            return Err(Error::config(format!(
                "{}: expected {} colours, got {}",
                self.info.name,
                LED_NAMES.len(),
                colors.len()
            )));
        }

        for report in custom_reports(colors, BRIGHTNESS_MAX) {
            self.io.write_report(&report).map_err(|err| {
                Error::io(format!("writing the colours of {}", self.info.name), err)
            })?;
            self.io.pause(REPORT_DELAY);
        }

        Ok(())
    }
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(ZET_VID, ZET_BLADE_OPTICAL_PID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage_page(USAGE_PAGE)
}

struct ZetKeyboardDriver;

impl Driver for ZetKeyboardDriver {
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
        let mut ids: Vec<String> = Vec::new();

        for info in &candidates {
            let path = info.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let hid = match info.open() {
                Ok(hid) => hid,
                Err(err) => {
                    ctx.log(format!("{path}: cannot open: {err}"));
                    continue;
                }
            };

            let id = unique_id(&ids, info.stable_id());
            ids.push(id.clone());
            devices.push(Box::new(ZetKeyboard {
                info: DeviceInfo {
                    id,
                    name: DEVICE_NAME.to_string(),
                    vendor: VENDOR.to_string(),
                    kind: DeviceKind::Keyboard,
                    location: info.location(),
                    driver: DRIVER_NAME.to_string(),
                    zones: vec![ZoneInfo::fixed("Keyboard", LED_NAMES.len())],
                },
                io: hid,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.description != DESCRIPTION {
            return None;
        }

        let colors = import_colors(controller)?;
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;

        is_supported(&info)
            .then(|| DeviceConfig::new(info.stable_id(), controller.name.clone(), colors))
    }
}

/// `base`, or `base#2`, `base#3`, ... when earlier devices took it.
fn unique_id(taken: &[String], base: String) -> String {
    let count = taken
        .iter()
        .filter(|id| **id == base || id.starts_with(&format!("{base}#")))
        .count();

    if count == 0 {
        base
    } else {
        format!("{base}#{}", count + 1)
    }
}

/// The per-LED colours of OpenRGB's "Custom" mode, black for "Off", the
/// mode colour of "Static" on every key.
fn import_colors(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    let mode = controller.modes.get(controller.active_mode?)?;

    match mode.name.as_str() {
        "Custom" if controller.colors.len() == LED_NAMES.len() => Some(controller.colors.clone()),
        "Off" => Some(vec![Rgb::BLACK; LED_NAMES.len()]),
        "Static" => Some(vec![*mode.colors.first()?; LED_NAMES.len()]),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb::OpenRgbMode;

    #[derive(Default)]
    struct Mock {
        reports: Vec<[u8; REPORT_SIZE]>,
        pauses: Vec<Duration>,
    }

    impl Transport for Mock {
        fn write_report(&mut self, report: &[u8; REPORT_SIZE]) -> io::Result<()> {
            self.reports.push(*report);
            Ok(())
        }

        fn pause(&mut self, duration: Duration) {
            self.pauses.push(duration);
        }
    }

    fn node(interface: Option<u8>, page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: ZET_VID,
            product_id: ZET_BLADE_OPTICAL_PID,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-2/input1".to_string(),
            usages: vec![hid::HidUsage { page, usage: 0x01 }],
        }
    }

    #[test]
    fn key_slots_skip_the_unused_slots() {
        let slots: Vec<usize> = (0..LED_NAMES.len()).map(key_slot).collect();

        assert_eq!(slots[0], 0); // Escape
        assert_eq!(slots[1], 2); // F1 (slot 1 is skipped)
        assert_eq!(slots[15], 16); // Pause Break
        assert_eq!(slots[16], 21); // Back tick (17-20 skipped)
        assert_eq!(slots[103], 124); // Numpad period
        assert!(slots.windows(2).all(|pair| pair[0] < pair[1]));
        assert!(slots.iter().all(|slot| !SKIP_SLOTS.contains(slot)));
    }

    #[test]
    fn key_slots_match_the_comments_of_the_matrix() {
        // OpenRGB led_names: after Quote (LED 58+...) slot 75 is skipped.
        let position = |name: &str| LED_NAMES.iter().position(|n| *n == name).unwrap();

        assert_eq!(key_slot(position("'")), 74);
        assert_eq!(key_slot(position("Enter")), 76);
        assert_eq!(key_slot(position("Number Pad 4")), 80);
        assert_eq!(key_slot(position("Left Shift")), 84);
        assert_eq!(key_slot(position("Z")), 86);
        assert_eq!(key_slot(position("Right Shift")), 97);
        assert_eq!(key_slot(position("Up Arrow")), 99);
        assert_eq!(key_slot(position("Space")), 110);
        assert_eq!(key_slot(position("Menu")), 117);
    }

    #[test]
    fn led_names_are_unique() {
        let mut names = LED_NAMES.to_vec();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), LED_NAMES.len());
    }

    #[test]
    fn header_layout() {
        let header = custom_header(4);

        assert_eq!(&header[..9], &[0x04, 0xAE, 0x01, 0, 0, 0x1C, 2, 4, 0xFF]);
        assert!(header[9..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn reports_for_104_keys() {
        let colors: Vec<Rgb> = (0..104).map(|i| Rgb::new(i as u8, 2, 3)).collect();
        let reports = custom_reports(&colors, 4);

        // 12 colours per report: 8 full reports and 8 colours in the 9th
        assert_eq!(reports.len(), 9);

        for report in &reports {
            assert_eq!(&report[..9], &custom_header(4)[..9]);
        }

        // first colour: Escape, slot 0
        assert_eq!(&reports[0][9..13], &[0x80, 0, 2, 3]);
        // second colour: F1, slot 2
        assert_eq!(&reports[0][13..17], &[0x82, 1, 2, 3]);
        // the 12th colour ends the first report, the 13th starts the next
        assert_eq!(reports[1][9], 0x80 + key_slot(12) as u8);
        assert_eq!(reports[1][10], 12);

        // the last report holds 8 colours and the end marker has room
        let last = &reports[8];
        assert_eq!(last[9 + 7 * 4], 0x80 + 124);
        assert_eq!(last[9 + 8 * 4], 0xFF);
        // the markers of full reports are absent
        assert_eq!(reports[0][9 + 12 * 4], 0);
    }

    #[test]
    fn end_marker_goes_into_a_full_last_report() {
        // 12 colours fill a report exactly and the marker still fits
        let colors = vec![Rgb::WHITE; 12];
        let reports = custom_reports(&colors, 4);

        assert_eq!(reports.len(), 1);
        assert_eq!(reports[0][9 + 12 * 4], 0xFF);
    }

    #[test]
    fn end_marker_for_a_single_colour_and_for_none() {
        let reports = custom_reports(&[Rgb::new(9, 8, 7)], 4);
        assert_eq!(reports.len(), 1);
        assert_eq!(&reports[0][9..14], &[0x80, 9, 8, 7, 0xFF]);

        // OpenRGB sends a lone terminator report without colours
        let reports = custom_reports(&[], 4);
        assert_eq!(reports.len(), 1);
        assert_eq!(reports[0][9], 0xFF);
    }

    #[test]
    fn device_writes_every_report_with_a_pause() {
        let mut device = ZetKeyboard {
            info: DeviceInfo {
                id: "hid:2ea8:2125:x".to_string(),
                name: DEVICE_NAME.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: DRIVER_NAME.to_string(),
                zones: vec![ZoneInfo::fixed("Keyboard", 104)],
            },
            io: Mock::default(),
        };

        assert!(device.set_colors(&[Rgb::WHITE; 3]).is_err());
        assert!(device.io.reports.is_empty());

        device.set_colors(&[Rgb::new(1, 1, 1); 104]).unwrap();
        assert_eq!(device.io.reports.len(), 9);
        assert_eq!(device.io.pauses, vec![Duration::from_millis(12); 9]);
    }

    #[test]
    fn detector_matches_the_openrgb_registration() {
        assert!(is_supported(&node(Some(1), 0xFF00)));
        assert!(!is_supported(&node(Some(0), 0xFF00)));
        assert!(!is_supported(&node(None, 0xFF00)));
        assert!(!is_supported(&node(Some(1), 0xFF01)));

        let mut other = node(Some(1), 0xFF00);
        other.product_id = 0x2126;
        assert!(!is_supported(&other));
    }

    #[test]
    fn unique_ids_get_a_suffix() {
        let taken = vec!["hid:a".to_string()];
        assert_eq!(unique_id(&taken, "hid:a".to_string()), "hid:a#2");
        assert_eq!(unique_id(&taken, "hid:b".to_string()), "hid:b");
    }

    fn controller(mode: &str, mode_colors: Vec<Rgb>, colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            vendor: VENDOR.to_string(),
            description: DESCRIPTION.to_string(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: mode.to_string(),
                colors: mode_colors,
            }],
            colors,
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn import_of_the_modes() {
        let red = Rgb::new(255, 0, 0);
        let per_led: Vec<Rgb> = (0..104).map(|i| Rgb::new(i as u8, 0, 0)).collect();

        assert_eq!(
            import_colors(&controller("Custom", vec![], per_led.clone())),
            Some(per_led.clone())
        );
        assert_eq!(
            import_colors(&controller("Custom", vec![], vec![red])),
            None
        );
        assert_eq!(
            import_colors(&controller("Static", vec![red], per_led.clone())),
            Some(vec![red; 104])
        );
        assert_eq!(
            import_colors(&controller("Off", vec![], vec![])),
            Some(vec![Rgb::BLACK; 104])
        );
        assert_eq!(import_colors(&controller("Rain", vec![], per_led)), None);
    }

    #[test]
    fn foreign_controllers_are_not_imported() {
        let mut other = controller("Custom", vec![], vec![]);
        other.description = "other".to_string();
        assert!(ZetKeyboardDriver.import_openrgb(&other).is_none());
    }
}
