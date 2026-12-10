// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Gigabyte AORUS laptop keyboards and backlights (USB 0414:7a3f, 7a42,
//! 7a43, 7a44; AORUS 17X and 15BKF) over hidraw.
//!
//! Ported from OpenRGB release 1.1 `Controllers/GigabyteAorusLaptopController`
//! (Morgan Guimard, GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU(name, ..., 0x0414, <pid>, 3, 0xFF01,
//! 0x01)`: interface 3, usage page 0xFF01, usage 0x01, for
//!
//! | Product | OpenRGB name | Device |
//! |---|---|---|
//! | 0x7A3F | Gigabyte Aorus 17X Keyboard | keyboard |
//! | 0x7A42 | Gigabyte Aorus 17X Backlight | backlight |
//! | 0x7A43 | Gigabyte Aorus 15BKF Keyboard | keyboard |
//! | 0x7A44 | Gigabyte Aorus 15BKF Backlight | backlight |
//!
//! The node is only opened, nothing is sent during detection.
//!
//! # Keyboards
//!
//! The device has one zone, `Keyboard`, with the 101 keys of OpenRGB's
//! "Keyboard layout" zone in the order of [`KEYBOARD_LED_NAMES`]. OpenRGB
//! has two ways to light a keyboard and both are used:
//!
//! - when all keys have the same colour, OpenRGB's "Direct" mode (the whole
//!   keyboard as one LED): the feature report
//!   `00 08 01 R G B <brightness> 00 <checksum>`;
//! - otherwise OpenRGB's "Custom" mode, the only real per-key mode. The
//!   sequence is the one `SetCustom()` sends: the mode report
//!   `00 08 00 33 01 <brightness> 05 01 <checksum>`, the feature report
//!   `00 92 00 00 00 00 00 00 6D`, a read of feature report 0 (the answer
//!   is ignored), the feature report `00 12 00 00 08 00 00 00 E5`, then
//!   eight output reports of `00` plus 64 bytes. The 512 data bytes hold
//!   `00 R G B` for each of 128 key positions; the key positions are the
//!   `KEY_POSITIONS` table.
//!
//! The checksum is `0xFF` minus the seven bytes before it. The brightness is
//! the maximum (0x32), the colours carry the intensity (OpenRGB starts at
//! half brightness and lets the user raise it).
//!
//! # Backlights
//!
//! The backlight (lid logo or light bar) has one LED and no direct mode.
//! It is shown in OpenRGB's "Static" hardware mode: the feature report
//! `00 08 00 01 <speed 0> <brightness> <colour index> <direction 1>
//! <checksum>`. The firmware only knows a palette of seven colours, picked
//! like OpenRGB `GetColourIndex()` does: every channel that equals the
//! largest channel counts as set, and the set of channels selects the
//! entry. Black is sent as brightness 0.
//!
//! # Persistence
//!
//! OpenRGB cannot tell whether this firmware stores the last state in
//! flash and assumes it does (all modes are "automatic save"; the device
//! has no battery-free way to find out). No save, profile or reset command
//! exists in the OpenRGB driver and none is sent, but the hardware mode of
//! the backlight and the Custom mode of the keyboard may survive a power
//! cycle on the device itself.

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "gigabyte_aorus_laptop";
const VENDOR: &str = "Gigabyte";
const DESCRIPTION: &str = "Aorus Laptop";

const GIGABYTE_VID: u16 = 0x0414;
const INTERFACE: u8 = 3;
const USAGE_PAGE: u16 = 0xFF01;
const USAGE: u16 = 0x01;

const REPORT_SIZE: usize = 9;
const REPORT_ID: u8 = 0x08;
const BRIGHTNESS_MAX: u8 = 0x32;

const MODE_STATIC: u8 = 0x01;
const MODE_CUSTOM: u8 = 0x33;
/// OpenRGB `Static.direction + 1` with the default direction 0.
const DIRECTION_DEFAULT: u8 = 0x01;

/// What a registration lights.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Part {
    Keyboard,
    Backlight,
}

/// One `REGISTER_HID_DETECTOR_IPU` line.
struct Variant {
    name: &'static str,
    product_id: u16,
    part: Part,
}

/// In OpenRGB's registration order.
const VARIANTS: [Variant; 4] = [
    Variant {
        name: "Gigabyte Aorus 17X Keyboard",
        product_id: 0x7A3F,
        part: Part::Keyboard,
    },
    Variant {
        name: "Gigabyte Aorus 17X Backlight",
        product_id: 0x7A42,
        part: Part::Backlight,
    },
    Variant {
        name: "Gigabyte Aorus 15BKF Keyboard",
        product_id: 0x7A43,
        part: Part::Keyboard,
    },
    Variant {
        name: "Gigabyte Aorus 15BKF Backlight",
        product_id: 0x7A44,
        part: Part::Backlight,
    },
];

/// The keys of the keyboard zone in LED order (OpenRGB `led_names` of the
/// default layout without the "Key: " prefix).
pub const KEYBOARD_LED_NAMES: [&str; 101] = [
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
    "Pause/Break",
    "Delete",
    "Home",
    "Page Up",
    "Page Down",
    "End",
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
    "\\",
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
    "Enter (ISO)",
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
    "Left Fn",
    "Left Windows",
    "Left Alt",
    "Space",
    "Right Alt",
    "Menu",
    "Right Control",
    "Left Arrow",
    "Down Arrow",
    "Right Arrow",
    "Number Pad 0",
    "Number Pad .",
];

/// Position of each key in the 128-slot colour buffer
/// (`led_sequence_positions`), in LED order.
const KEY_POSITIONS: [u8; 101] = [
    11, 17, 23, 29, 35, 41, 47, 53, 59, 65, 71, 77, 83, 89, 95, 101, 107, 113, 119, //
    10, 16, 22, 28, 34, 40, 46, 52, 58, 64, 70, 76, 82, 94, 100, 106, 112, 118, //
    9, 15, 21, 27, 33, 39, 45, 51, 57, 63, 69, 75, 81, 87, 99, 105, 111, 116, //
    8, 14, 20, 26, 32, 38, 44, 50, 56, 62, 68, 74, 92, 98, 104, 110, //
    7, 19, 25, 31, 37, 43, 49, 55, 61, 67, 73, 85, 91, 97, 103, 109, 114, //
    6, 12, 18, 24, 42, 60, 66, 72, 84, 90, 96, 102, 108,
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AorusLaptopDriver)]
}

/// Report access, so the write sequences can be tested.
trait Transport: Send {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()>;
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
    fn write_report(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Transport for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
        self.send_feature_report(data).map(|_| ())
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }

    fn write_report(&mut self, data: &[u8]) -> io::Result<()> {
        self.write(data).map(|_| ())
    }
}

/// A feature report: report id 0, then the eight data bytes `08 b2 .. b7`
/// and the checksum (`0xFF` minus bytes 1 to 7).
fn command(body: [u8; 7]) -> [u8; REPORT_SIZE] {
    let mut report = [0u8; REPORT_SIZE];
    report[1..8].copy_from_slice(&body);
    let sum = report[1..8].iter().fold(0u8, |sum, &b| sum.wrapping_add(b));
    report[8] = 0xFF_u8.wrapping_sub(sum);
    report
}

/// `SetDirect`: the whole keyboard in one colour.
fn direct_report(color: Rgb, brightness: u8) -> [u8; REPORT_SIZE] {
    command([REPORT_ID, 0x01, color.r, color.g, color.b, brightness, 0x00])
}

/// `SetMode`: a hardware mode.
fn mode_report(
    mode: u8,
    speed: u8,
    brightness: u8,
    direction: u8,
    color: Rgb,
) -> [u8; REPORT_SIZE] {
    command([
        REPORT_ID,
        0x00,
        mode,
        speed,
        brightness,
        palette_index(color),
        direction,
    ])
}

/// `GetColourIndex`: the firmware palette entry of a colour. Channels equal
/// to the largest one count as set (integer division, as in C++).
fn palette_index(color: Rgb) -> u8 {
    const INDEX: [[[u8; 2]; 2]; 2] = [[[0x01, 0x04], [0x02, 0x04]], [[0x01, 0x06], [0x05, 0x07]]];

    let largest = color.r.max(color.g).max(color.b).max(1);
    let set = |channel: u8| usize::from(channel / largest);

    INDEX[set(color.r)][set(color.g)][set(color.b)]
}

/// `SetCustom`'s 512 data bytes: `00 R G B` at four bytes per position.
fn custom_data(colors: &[Rgb]) -> [u8; 512] {
    let mut data = [0u8; 512];

    for (color, &position) in colors.iter().zip(KEY_POSITIONS.iter()) {
        let base = usize::from(position) * 4;
        data[base + 1] = color.r;
        data[base + 2] = color.g;
        data[base + 3] = color.b;
    }

    data
}

/// The per-key sequence of `SetCustom`.
fn show_custom<T: Transport>(io: &mut T, colors: &[Rgb], brightness: u8) -> io::Result<()> {
    io.send_feature(&command([
        REPORT_ID,
        0x00,
        MODE_CUSTOM,
        0x01,
        brightness,
        0x05,
        0x01,
    ]))?;
    io.send_feature(&[0x00, 0x92, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x6D])?;

    // GET REPORT request; OpenRGB ignores the answer
    let mut answer = [0u8; REPORT_SIZE];
    answer[1] = REPORT_ID;
    let _ = io.get_feature(&mut answer);

    io.send_feature(&[0x00, 0x12, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0xE5])?;

    let data = custom_data(colors);

    for chunk in data.chunks(64) {
        let mut report = [0u8; 65];
        report[1..].copy_from_slice(chunk);
        io.write_report(&report)?;
    }

    Ok(())
}

struct Keyboard<T: Transport> {
    info: DeviceInfo,
    io: T,
}

impl<T: Transport> Device for Keyboard<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_len(&self.info.name, colors, KEYBOARD_LED_NAMES.len())?;

        let result = if colors.iter().all(|color| *color == colors[0]) {
            self.io
                .send_feature(&direct_report(colors[0], BRIGHTNESS_MAX))
        } else {
            show_custom(&mut self.io, colors, BRIGHTNESS_MAX)
        };

        result.map_err(|err| Error::io(format!("writing the colours of {}", self.info.name), err))
    }
}

struct Backlight<T: Transport> {
    info: DeviceInfo,
    io: T,
}

impl<T: Transport> Device for Backlight<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_len(&self.info.name, colors, 1)?;

        let color = colors[0];
        // black is not in the palette: switch the LED off instead
        let brightness = if color == Rgb::BLACK {
            0
        } else {
            BRIGHTNESS_MAX
        };
        let report = mode_report(MODE_STATIC, 0, brightness, DIRECTION_DEFAULT, color);

        self.io
            .send_feature(&report)
            .map_err(|err| Error::io(format!("writing the colour of {}", self.info.name), err))
    }
}

fn check_len(name: &str, colors: &[Rgb], expected: usize) -> Result<(), Error> {
    if colors.len() == expected {
        Ok(())
    } else {
        Err(Error::config(format!(
            "{name}: expected {expected} colours, got {}",
            colors.len()
        )))
    }
}

fn is_variant(info: &HidDeviceInfo, variant: &Variant) -> bool {
    info.matches(GIGABYTE_VID, variant.product_id)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

fn variant_of(info: &HidDeviceInfo) -> Option<&'static Variant> {
    VARIANTS.iter().find(|variant| is_variant(info, variant))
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

fn build_device(
    id: String,
    info: &HidDeviceInfo,
    variant: &Variant,
    hid: HidDevice,
) -> Box<dyn Device> {
    let mut device_info = DeviceInfo {
        id,
        name: variant.name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location: info.location(),
        driver: DRIVER_NAME.to_string(),
        zones: Vec::new(),
    };

    match variant.part {
        Part::Keyboard => {
            device_info.zones = vec![ZoneInfo::fixed("Keyboard", KEYBOARD_LED_NAMES.len())];
            Box::new(Keyboard {
                info: device_info,
                io: hid,
            })
        }
        Part::Backlight => {
            device_info.kind = DeviceKind::Other;
            device_info.zones = vec![ZoneInfo::fixed("Backlight", 1)];
            Box::new(Backlight {
                info: device_info,
                io: hid,
            })
        }
    }
}

struct AorusLaptopDriver;

impl Driver for AorusLaptopDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids: Vec<String> = Vec::new();

        // OpenRGB runs its registrations one after the other
        for variant in &VARIANTS {
            let candidates: Vec<HidDeviceInfo> = ctx
                .hid_devices()
                .iter()
                .filter(|info| is_variant(info, variant))
                .cloned()
                .collect();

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
                devices.push(build_device(id, info, variant, hid));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.description != DESCRIPTION {
            return None;
        }

        let variant = VARIANTS
            .iter()
            .find(|variant| variant.name == controller.name)?;
        let colors = import_colors(controller, variant.part)?;
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;

        variant_of(&info)
            .is_some_and(|found| found.product_id == variant.product_id)
            .then(|| DeviceConfig::new(info.stable_id(), controller.name.clone(), colors))
    }
}

/// What OpenRGB shows: "Direct" is the first LED on every key, "Custom"
/// the per-key colours (its zone 2), other modes their mode colour as the
/// closest static state. The two rainbow modes have none.
fn import_colors(controller: &OpenRgbController, part: Part) -> Option<Vec<Rgb>> {
    let leds = match part {
        Part::Keyboard => KEYBOARD_LED_NAMES.len(),
        Part::Backlight => 1,
    };
    let mode = controller.modes.get(controller.active_mode?)?;

    match mode.name.as_str() {
        "Direct" => Some(vec![*controller.colors.first()?; leds]),
        // zone 1 is the single LED, zone 2 the keyboard layout
        "Custom" if controller.colors.len() == leds + 1 => Some(controller.colors[1..].to_vec()),
        "Custom" => None,
        "Rainbow Wave" | "Spectrum Cycle" => None,
        _ => Some(vec![*mode.colors.first()?; leds]),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb::OpenRgbMode;

    /// Records every report.
    #[derive(Default)]
    struct Mock {
        features: Vec<Vec<u8>>,
        reads: usize,
        writes: Vec<Vec<u8>>,
    }

    impl Transport for Mock {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
            self.features.push(data.to_vec());
            Ok(())
        }

        fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            self.reads += 1;
            Ok(buffer.len())
        }

        fn write_report(&mut self, data: &[u8]) -> io::Result<()> {
            self.writes.push(data.to_vec());
            Ok(())
        }
    }

    fn node(product: u16, interface: Option<u8>, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: GIGABYTE_VID,
            product_id: product,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-5/input3".to_string(),
            usages: vec![hid::HidUsage { page, usage }],
        }
    }

    fn info(part: Part) -> DeviceInfo {
        DeviceInfo {
            id: "hid:0414:7a3f:x".to_string(),
            name: "Gigabyte Aorus".to_string(),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Keyboard,
            location: String::new(),
            driver: DRIVER_NAME.to_string(),
            zones: match part {
                Part::Keyboard => vec![ZoneInfo::fixed("Keyboard", 101)],
                Part::Backlight => vec![ZoneInfo::fixed("Backlight", 1)],
            },
        }
    }

    #[test]
    fn key_positions_are_unique_and_fit_the_buffer() {
        let mut positions = KEY_POSITIONS.to_vec();
        positions.sort_unstable();
        positions.dedup();

        assert_eq!(positions.len(), 101);
        assert!(positions.iter().all(|&position| position < 128));
        assert_eq!(KEYBOARD_LED_NAMES.len(), KEY_POSITIONS.len());
    }

    #[test]
    fn led_names_are_unique() {
        let mut names = KEYBOARD_LED_NAMES.to_vec();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), 101);
    }

    #[test]
    fn checksums_match_the_fixed_packets() {
        // the constant packets of SetCustom carry their own checksums
        assert_eq!(command([0x92, 0, 0, 0, 0, 0, 0])[8], 0x6D);
        assert_eq!(command([0x12, 0, 0, 0x08, 0, 0, 0])[8], 0xE5);
        // the example of the OpenRGB comment: 08 01 00 00 FF 32 00 -> C5
        assert_eq!(
            direct_report(Rgb::new(0, 0, 0xFF), 0x32),
            [0x00, 0x08, 0x01, 0x00, 0x00, 0xFF, 0x32, 0x00, 0xC5]
        );
    }

    #[test]
    fn mode_report_layout() {
        let report = mode_report(MODE_STATIC, 0, 0x32, 1, Rgb::new(0, 255, 0));

        // 08 00 01 00 32 02(green) 01 <checksum>
        assert_eq!(
            &report[..8],
            &[0x00, 0x08, 0x00, 0x01, 0x00, 0x32, 0x02, 0x01]
        );
        assert_eq!(
            report[8],
            0xFF_u8.wrapping_sub(0x08 + 0x01 + 0x32 + 0x02 + 0x01)
        );
    }

    #[test]
    fn palette_follows_openrgb() {
        let index = |r, g, b| palette_index(Rgb::new(r, g, b));

        assert_eq!(index(255, 0, 0), 0x01);
        assert_eq!(index(0, 255, 0), 0x02);
        assert_eq!(index(0, 0, 255), 0x04);
        assert_eq!(index(255, 255, 0), 0x05);
        assert_eq!(index(255, 0, 255), 0x06);
        assert_eq!(index(0, 255, 255), 0x04);
        assert_eq!(index(255, 255, 255), 0x07);
        // only channels at the maximum count
        assert_eq!(index(255, 128, 0), 0x01);
        assert_eq!(index(100, 90, 200), 0x04);
        assert_eq!(index(10, 10, 10), 0x07);
        // black: table entry of "nothing set"
        assert_eq!(index(0, 0, 0), 0x01);
    }

    #[test]
    fn custom_data_places_keys_at_their_positions() {
        let colors: Vec<Rgb> = (0..101).map(|i| Rgb::new(i as u8 + 1, 2, 3)).collect();
        let data = custom_data(&colors);

        // Escape is position 11
        assert_eq!(&data[44..48], &[0, 1, 2, 3]);
        // End is position 119
        assert_eq!(&data[119 * 4..119 * 4 + 4], &[0, 19, 2, 3]);
        // unused positions stay black
        assert_eq!(&data[0..4], &[0, 0, 0, 0]);
        assert_eq!(data.len(), 512);
    }

    #[test]
    fn uniform_keyboard_uses_direct_mode() {
        let mut keyboard = Keyboard {
            info: info(Part::Keyboard),
            io: Mock::default(),
        };

        keyboard.set_colors(&[Rgb::new(0, 0, 255); 101]).unwrap();

        assert_eq!(keyboard.io.features.len(), 1);
        assert_eq!(
            keyboard.io.features[0],
            direct_report(Rgb::new(0, 0, 255), BRIGHTNESS_MAX).to_vec()
        );
        assert!(keyboard.io.writes.is_empty());
    }

    #[test]
    fn mixed_keyboard_uses_the_custom_sequence() {
        let mut keyboard = Keyboard {
            info: info(Part::Keyboard),
            io: Mock::default(),
        };
        let mut colors = vec![Rgb::BLACK; 101];
        colors[0] = Rgb::new(255, 0, 0);

        keyboard.set_colors(&colors).unwrap();

        let io = &keyboard.io;
        assert_eq!(io.features.len(), 3);
        assert_eq!(
            &io.features[0][..8],
            &[0x00, 0x08, 0x00, 0x33, 0x01, 0x32, 0x05, 0x01]
        );
        assert_eq!(io.features[1], vec![0x00, 0x92, 0, 0, 0, 0, 0, 0, 0x6D]);
        assert_eq!(io.features[2], vec![0x00, 0x12, 0, 0, 0x08, 0, 0, 0, 0xE5]);
        assert_eq!(io.reads, 1);
        assert_eq!(io.writes.len(), 8);
        assert!(io.writes.iter().all(|report| report.len() == 65));
        assert!(io.writes.iter().all(|report| report[0] == 0));
        // Escape (position 11) is in the first report: bytes 44.. -> +1 for the id
        assert_eq!(&io.writes[0][45..49], &[0, 255, 0, 0]);
    }

    #[test]
    fn keyboard_rejects_a_wrong_colour_count() {
        let mut keyboard = Keyboard {
            info: info(Part::Keyboard),
            io: Mock::default(),
        };

        assert!(keyboard.set_colors(&[Rgb::WHITE]).is_err());
        assert!(keyboard.io.features.is_empty());
    }

    #[test]
    fn backlight_uses_the_static_mode() {
        let mut backlight = Backlight {
            info: info(Part::Backlight),
            io: Mock::default(),
        };

        backlight.set_colors(&[Rgb::new(255, 0, 255)]).unwrap();
        backlight.set_colors(&[Rgb::BLACK]).unwrap();

        let sent = &backlight.io.features;
        // purple at full brightness
        assert_eq!(
            &sent[0][..8],
            &[0x00, 0x08, 0x00, 0x01, 0x00, 0x32, 0x06, 0x01]
        );
        // black = brightness 0
        assert_eq!(
            &sent[1][..8],
            &[0x00, 0x08, 0x00, 0x01, 0x00, 0x00, 0x01, 0x01]
        );
        assert!(backlight.set_colors(&[]).is_err());
    }

    #[test]
    fn detector_matches_the_openrgb_registrations() {
        for variant in &VARIANTS {
            let ok = node(variant.product_id, Some(3), 0xFF01, 0x01);
            assert_eq!(variant_of(&ok).map(|v| v.name), Some(variant.name));
        }

        assert!(variant_of(&node(0x7A3F, Some(2), 0xFF01, 0x01)).is_none());
        assert!(variant_of(&node(0x7A3F, None, 0xFF01, 0x01)).is_none());
        assert!(variant_of(&node(0x7A3F, Some(3), 0xFF00, 0x01)).is_none());
        assert!(variant_of(&node(0x7A3F, Some(3), 0xFF01, 0x02)).is_none());
        assert!(variant_of(&node(0x7A45, Some(3), 0xFF01, 0x01)).is_none());

        let mut other_vendor = node(0x7A3F, Some(3), 0xFF01, 0x01);
        other_vendor.vendor_id = 0x0415;
        assert!(variant_of(&other_vendor).is_none());
        assert_eq!(VARIANTS.len(), 4);
    }

    #[test]
    fn unique_ids_get_a_suffix() {
        let taken = vec!["hid:a".to_string()];
        assert_eq!(unique_id(&taken, "hid:a".to_string()), "hid:a#2");
    }

    fn controller(mode: &str, mode_colors: Vec<Rgb>, colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: "Gigabyte Aorus 17X Keyboard".to_string(),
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
    fn import_of_the_keyboard_modes() {
        let red = Rgb::new(255, 0, 0);
        let mut colors = vec![red];
        colors.extend((0..101).map(|i| Rgb::new(i as u8, 0, 1)));

        assert_eq!(
            import_colors(
                &controller("Direct", vec![], colors.clone()),
                Part::Keyboard
            ),
            Some(vec![red; 101])
        );
        assert_eq!(
            import_colors(
                &controller("Custom", vec![], colors.clone()),
                Part::Keyboard
            ),
            Some(colors[1..].to_vec())
        );
        assert_eq!(
            import_colors(&controller("Custom", vec![], vec![red]), Part::Keyboard),
            None
        );
        assert_eq!(
            import_colors(
                &controller("Breathing", vec![red], colors.clone()),
                Part::Keyboard
            ),
            Some(vec![red; 101])
        );
        assert_eq!(
            import_colors(
                &controller("Rainbow Wave", vec![red], colors),
                Part::Keyboard
            ),
            None
        );
    }

    #[test]
    fn import_of_the_backlight_modes() {
        let green = Rgb::new(0, 255, 0);

        assert_eq!(
            import_colors(
                &controller("Static", vec![green], vec![Rgb::BLACK]),
                Part::Backlight
            ),
            Some(vec![green])
        );
        assert_eq!(
            import_colors(
                &controller("Spectrum Cycle", vec![green], vec![]),
                Part::Backlight
            ),
            None
        );
    }

    #[test]
    fn foreign_controllers_are_not_imported() {
        let mut other = controller("Static", vec![Rgb::WHITE], vec![Rgb::WHITE]);
        other.name = "Something else".to_string();
        assert!(AorusLaptopDriver.import_openrgb(&other).is_none());

        let mut other_vendor = controller("Static", vec![Rgb::WHITE], vec![Rgb::WHITE]);
        other_vendor.vendor = "MSI".to_string();
        assert!(AorusLaptopDriver.import_openrgb(&other_vendor).is_none());
    }
}
