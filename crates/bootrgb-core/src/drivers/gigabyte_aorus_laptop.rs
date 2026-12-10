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
//! # Lighting modes
//!
//! The modes of OpenRGB's `RGBController_GigabyteAorusLaptop`, per device
//! type. Keyboards: "Direct", "Static", "Breathing", "Rainbow Wave",
//! "Spectrum Cycle", "Droplet", "Spiral", "Reactive", "Marquee", "Circle
//! Marquee", "Rainbow Marquee", "Ripple", "Hedge" and "Custom" (14).
//! Backlights: "Static", "Breathing", "Rainbow Wave", "Spectrum Cycle",
//! "Droplet", "Spiral", "Curtain", "Comet" and "Chase" (9). The hardware
//! modes send the `SetMode` report above with the mode's speed (1 to 9),
//! brightness (0 to 0x32), direction (`direction + 1`) and the palette
//! entry of the first mode colour; a black colour is sent as brightness 0.
//! "Direct" and "Custom" are per-key modes with a brightness: "Custom" is
//! the `SetCustom()` sequence, "Direct" does what `set_colors` does (one
//! `SetDirect` report when all keys agree, otherwise the custom sequence,
//! as this device has no separate one-LED zone) at the mode's brightness.
//! Every mode except "Direct" carries OpenRGB's automatic-save flag.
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
use crate::mode::{Direction, ModeFlags, ModeInfo, ModeSettings};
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

const MODE_DIRECT: u8 = 0x00;
const MODE_STATIC: u8 = 0x01;
const MODE_PULSE: u8 = 0x02;
const MODE_WAVE: u8 = 0x03;
const MODE_REACTIVE: u8 = 0x04;
const MODE_MARQUEE: u8 = 0x05;
const MODE_RIPPLE: u8 = 0x06;
const MODE_CYCLE: u8 = 0x08;
const MODE_RAINBOW_MARQUEE: u8 = 0x09;
const MODE_DROPLET: u8 = 0x0A;
const MODE_CIRCLE_MARQUEE: u8 = 0x0B;
const MODE_HEDGE: u8 = 0x0C;
const MODE_SPIRAL: u8 = 0x0D;
const MODE_CURTAIN: u8 = 0x40;
const MODE_COMET: u8 = 0x41;
const MODE_CHASE: u8 = 0x43;
const MODE_CUSTOM: u8 = 0x33;
const BRIGHTNESS_MIN: u32 = 0x00;
const SPEED_MIN: u32 = 0x01;
const SPEED_MAX: u32 = 0x09;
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

/// The modes' initial brightness (`BRIGHTNESS_MAX / 2`).
const BRIGHTNESS_DEFAULT: u32 = BRIGHTNESS_MAX as u32 / 2;

/// A hardware mode: one black mode colour, brightness, and optionally a
/// speed and directions.
fn hardware_mode(name: &str, value: u8, speed: bool) -> ModeInfo {
    let mut mode = ModeInfo::new(name, u32::from(value))
        .with_mode_colors(1, 1, &[Rgb::BLACK])
        .with_brightness(
            BRIGHTNESS_MIN,
            u32::from(BRIGHTNESS_MAX),
            BRIGHTNESS_DEFAULT,
        )
        .with_flags(ModeFlags::AUTOMATIC_SAVE);

    if speed {
        mode = mode.with_speed(SPEED_MIN, SPEED_MAX, SPEED_MAX / 2);
    }

    mode
}

/// A per-key mode with a brightness ("Direct" and "Custom").
fn per_key_mode(name: &str, value: u8, flags: ModeFlags) -> ModeInfo {
    ModeInfo::new(name, u32::from(value))
        .with_brightness(
            BRIGHTNESS_MIN,
            u32::from(BRIGHTNESS_MAX),
            BRIGHTNESS_DEFAULT,
        )
        .with_per_led_colors()
        .with_flags(flags)
}

/// Modes of both device types, up to and including "Spiral".
fn common_modes() -> Vec<ModeInfo> {
    vec![
        hardware_mode("Static", MODE_STATIC, false),
        hardware_mode("Breathing", MODE_PULSE, true),
        hardware_mode("Rainbow Wave", MODE_WAVE, true).with_directions(
            ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD,
            Direction::Left,
        ),
        hardware_mode("Spectrum Cycle", MODE_CYCLE, true),
        hardware_mode("Droplet", MODE_DROPLET, true),
        hardware_mode("Spiral", MODE_SPIRAL, true)
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
    ]
}

/// The 14 modes of a keyboard in OpenRGB's order.
fn keyboard_modes() -> Vec<ModeInfo> {
    let mut modes = vec![per_key_mode("Direct", MODE_DIRECT, ModeFlags::NONE)];
    modes.extend(common_modes());
    modes.extend([
        hardware_mode("Reactive", MODE_REACTIVE, false),
        hardware_mode("Marquee", MODE_MARQUEE, true),
        hardware_mode("Circle Marquee", MODE_CIRCLE_MARQUEE, true),
        hardware_mode("Rainbow Marquee", MODE_RAINBOW_MARQUEE, true),
        hardware_mode("Ripple", MODE_RIPPLE, true),
        hardware_mode("Hedge", MODE_HEDGE, true),
        per_key_mode("Custom", MODE_CUSTOM, ModeFlags::AUTOMATIC_SAVE),
    ]);
    modes
}

/// The 9 modes of a backlight in OpenRGB's order.
fn backlight_modes() -> Vec<ModeInfo> {
    let mut modes = common_modes();
    modes.extend([
        hardware_mode("Curtain", MODE_CURTAIN, false),
        hardware_mode("Comet", MODE_COMET, false),
        hardware_mode("Chase", MODE_CHASE, false),
    ]);
    modes
}

/// `DeviceUpdateMode()` for a hardware mode: a black mode colour (not in
/// the palette) means brightness 0.
fn hardware_mode_report(mode: &ModeInfo, settings: &ModeSettings) -> [u8; REPORT_SIZE] {
    let color = settings.colors.first().copied().unwrap_or(Rgb::BLACK);
    let brightness = if color == Rgb::BLACK {
        0
    } else {
        settings.brightness as u8
    };
    // direction + 1: 1 left, 2 right, 3 up, 4 down
    let direction = settings.direction.openrgb_value() as u8 + 1;

    mode_report(
        mode.value as u8,
        settings.speed as u8,
        brightness,
        direction,
        color,
    )
}

/// The keyboard's colours at `brightness`: one `SetDirect` report when all
/// keys agree, otherwise the custom sequence.
fn show_keys<T: Transport>(io: &mut T, colors: &[Rgb], brightness: u8) -> io::Result<()> {
    if colors.iter().all(|color| *color == colors[0]) {
        io.send_feature(&direct_report(colors[0], brightness))
    } else {
        show_custom(io, colors, brightness)
    }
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

        show_keys(&mut self.io, colors, BRIGHTNESS_MAX)
            .map_err(|err| Error::io(format!("writing the colours of {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        keyboard_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = keyboard_modes();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("{}: no mode {index}", self.info.name)))?;
        let brightness = settings.brightness as u8;

        let result = match mode.value as u8 {
            MODE_DIRECT => {
                check_len(&self.info.name, colors, KEYBOARD_LED_NAMES.len())?;
                show_keys(&mut self.io, colors, brightness)
            }
            MODE_CUSTOM => {
                check_len(&self.info.name, colors, KEYBOARD_LED_NAMES.len())?;
                show_custom(&mut self.io, colors, brightness)
            }
            _ => self.io.send_feature(&hardware_mode_report(mode, settings)),
        };

        result.map_err(|err| {
            Error::io(
                format!("writing mode {} of {}", mode.name, self.info.name),
                err,
            )
        })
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

    fn modes(&self) -> Vec<ModeInfo> {
        backlight_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = backlight_modes();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("{}: no mode {index}", self.info.name)))?;

        self.io
            .send_feature(&hardware_mode_report(mode, settings))
            .map_err(|err| {
                Error::io(
                    format!("writing mode {} of {}", mode.name, self.info.name),
                    err,
                )
            })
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
    use crate::mode::{check_modes, find_mode, ColorMode, ModeChoice};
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

    fn names(modes: &[ModeInfo]) -> Vec<&str> {
        modes.iter().map(|mode| mode.name.as_str()).collect()
    }

    /// Runs `name` with `choice` on a mock keyboard.
    fn run_keyboard(name: &str, choice: ModeChoice, colors: &[Rgb]) -> Keyboard<Mock> {
        let mut keyboard = Keyboard {
            info: info(Part::Keyboard),
            io: Mock::default(),
        };
        let modes = keyboard.modes();
        let index = find_mode(&modes, name).unwrap();
        let settings = modes[index].settings(&choice);

        keyboard.set_mode(index, &settings, colors).unwrap();
        keyboard
    }

    #[test]
    fn keyboard_modes_follow_openrgb() {
        let modes = keyboard_modes();

        assert_eq!(check_modes(&modes), Vec::<String>::new());
        assert_eq!(
            names(&modes),
            [
                "Direct",
                "Static",
                "Breathing",
                "Rainbow Wave",
                "Spectrum Cycle",
                "Droplet",
                "Spiral",
                "Reactive",
                "Marquee",
                "Circle Marquee",
                "Rainbow Marquee",
                "Ripple",
                "Hedge",
                "Custom"
            ]
        );
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0x00, 0x01, 0x02, 0x03, 0x08, 0x0A, 0x0D, 0x04, 0x05, 0x0B, 0x09, 0x06, 0x0C, 0x33]
        );

        // Direct: per-key colours and brightness, nothing is saved
        let direct = &modes[0];
        assert_eq!(
            direct.flags,
            ModeFlags::PER_LED_COLOR | ModeFlags::BRIGHTNESS
        );
        assert_eq!(
            (
                direct.brightness_min,
                direct.brightness_max,
                direct.defaults.brightness
            ),
            (0, 0x32, 0x19)
        );
        // Custom saves automatically like every other effect
        assert!(modes[1..].iter().all(|mode| mode.saves_automatically()));
        assert!(!direct.saves_automatically());

        let wave = &modes[3];
        assert_eq!(
            wave.directions(),
            vec![
                Direction::Left,
                Direction::Right,
                Direction::Up,
                Direction::Down
            ]
        );
        assert_eq!(
            (wave.speed_min, wave.speed_max, wave.defaults.speed),
            (1, 9, 4)
        );
        assert_eq!(
            modes[6].directions(),
            vec![Direction::Left, Direction::Right]
        );
        assert!(!modes[1].has_speed() && !modes[7].has_speed());
        assert_eq!((modes[1].colors_min, modes[1].colors_max), (1, 1));
        assert!(zone_modes_empty());
    }

    fn zone_modes_empty() -> bool {
        Keyboard {
            info: info(Part::Keyboard),
            io: Mock::default(),
        }
        .zone_modes(0)
        .is_empty()
    }

    #[test]
    fn backlight_modes_follow_openrgb() {
        let modes = backlight_modes();

        assert_eq!(check_modes(&modes), Vec::<String>::new());
        assert_eq!(
            names(&modes),
            [
                "Static",
                "Breathing",
                "Rainbow Wave",
                "Spectrum Cycle",
                "Droplet",
                "Spiral",
                "Curtain",
                "Comet",
                "Chase"
            ]
        );
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0x01, 0x02, 0x03, 0x08, 0x0A, 0x0D, 0x40, 0x41, 0x43]
        );
        assert!(modes.iter().all(|mode| mode.saves_automatically()));
        assert!(!modes[6].has_speed());
    }

    #[test]
    fn breathing_report_with_speed_and_colour() {
        let keyboard = run_keyboard(
            "Breathing",
            ModeChoice {
                speed: Some(7),
                brightness: Some(0x20),
                colors: Some(vec![Rgb::new(0, 255, 0)]),
                ..ModeChoice::new("Breathing")
            },
            &[],
        );

        // 08 00 <mode 2> <speed 7> <brightness 0x20> <green 2> <left 1>
        assert_eq!(
            keyboard.io.features,
            vec![mode_report(0x02, 7, 0x20, 1, Rgb::new(0, 255, 0)).to_vec()]
        );
        assert_eq!(
            &keyboard.io.features[0][..8],
            &[0x00, 0x08, 0x00, 0x02, 0x07, 0x20, 0x02, 0x01]
        );
        assert!(keyboard.io.writes.is_empty());
    }

    #[test]
    fn wave_direction_is_sent_plus_one() {
        for (direction, byte) in [
            (Direction::Left, 1),
            (Direction::Right, 2),
            (Direction::Up, 3),
            (Direction::Down, 4),
        ] {
            let keyboard = run_keyboard(
                "Rainbow Wave",
                ModeChoice {
                    direction: Some(direction),
                    colors: Some(vec![Rgb::new(255, 0, 0)]),
                    ..ModeChoice::new("Rainbow Wave")
                },
                &[],
            );

            // speed 4 and brightness 0x19 are the initial settings
            assert_eq!(
                &keyboard.io.features[0][..8],
                &[0x00, 0x08, 0x00, 0x03, 0x04, 0x19, 0x01, byte]
            );
        }
    }

    #[test]
    fn black_mode_colour_means_brightness_zero() {
        let keyboard = run_keyboard("Static", ModeChoice::new("Static"), &[]);

        // initial colour is black: speed 0 (no speed), brightness 0
        assert_eq!(
            &keyboard.io.features[0][..8],
            &[0x00, 0x08, 0x00, 0x01, 0x00, 0x00, 0x01, 0x01]
        );
    }

    #[test]
    fn backlight_modes_send_the_hardware_report() {
        let mut backlight = Backlight {
            info: info(Part::Backlight),
            io: Mock::default(),
        };
        let modes = backlight.modes();
        let index = find_mode(&modes, "Comet").unwrap();
        let settings = modes[index].settings(&ModeChoice {
            colors: Some(vec![Rgb::new(255, 255, 255)]),
            ..ModeChoice::new("Comet")
        });

        backlight.set_mode(index, &settings, &[Rgb::BLACK]).unwrap();

        assert_eq!(
            &backlight.io.features[0][..8],
            &[0x00, 0x08, 0x00, 0x41, 0x00, 0x19, 0x07, 0x01]
        );
        assert!(backlight.set_mode(9, &settings, &[]).is_err());
        assert_eq!(backlight.io.features.len(), 1);
    }

    #[test]
    fn direct_mode_uses_the_colour_path_at_its_brightness() {
        let keyboard = run_keyboard(
            "Direct",
            ModeChoice::new("Direct"),
            &[Rgb::new(0, 0, 255); 101],
        );

        assert_eq!(
            keyboard.io.features,
            vec![direct_report(Rgb::new(0, 0, 255), 0x19).to_vec()]
        );

        // different keys: the custom sequence
        let mut colors = vec![Rgb::BLACK; 101];
        colors[0] = Rgb::new(255, 0, 0);
        let keyboard = run_keyboard("Direct", ModeChoice::new("Direct"), &colors);
        assert_eq!(keyboard.io.features.len(), 3);
        assert_eq!(keyboard.io.writes.len(), 8);
        assert_eq!(keyboard.io.features[0][5], 0x19);
    }

    #[test]
    fn custom_mode_sends_the_set_custom_sequence() {
        let mut colors = vec![Rgb::BLACK; 101];
        colors[0] = Rgb::new(255, 0, 0);
        let keyboard = run_keyboard(
            "Custom",
            ModeChoice {
                brightness: Some(0x10),
                ..ModeChoice::new("Custom")
            },
            &colors,
        );

        let io = &keyboard.io;
        assert_eq!(
            &io.features[0][..8],
            &[0x00, 0x08, 0x00, 0x33, 0x01, 0x10, 0x05, 0x01]
        );
        assert_eq!(io.features[1], vec![0x00, 0x92, 0, 0, 0, 0, 0, 0, 0x6D]);
        assert_eq!(io.features[2], vec![0x00, 0x12, 0, 0, 0x08, 0, 0, 0, 0xE5]);
        assert_eq!(io.reads, 1);
        assert_eq!(io.writes.len(), 8);
        assert_eq!(&io.writes[0][45..49], &[0, 255, 0, 0]);
        // even uniform colours use the custom sequence in this mode
        let uniform = run_keyboard("Custom", ModeChoice::new("Custom"), &[Rgb::WHITE; 101]);
        assert_eq!(uniform.io.writes.len(), 8);
    }

    #[test]
    fn set_mode_checks_index_and_colour_count() {
        let mut keyboard = Keyboard {
            info: info(Part::Keyboard),
            io: Mock::default(),
        };
        let modes = keyboard.modes();
        let settings = modes[0].settings(&ModeChoice::new("Direct"));

        assert!(keyboard
            .set_mode(14, &settings, &[Rgb::WHITE; 101])
            .is_err());
        assert!(keyboard.set_mode(0, &settings, &[Rgb::WHITE]).is_err());
        assert!(keyboard.set_mode(13, &settings, &[]).is_err());
        assert!(keyboard.io.features.is_empty());
        assert_eq!(settings.color_mode, ColorMode::PerLed);
    }

    #[test]
    fn keyboard_set_colors_after_mode_ends_the_effect() {
        let uniform = vec![Rgb::new(0, 0, 255); 101];
        let mut mixed = vec![Rgb::BLACK; 101];
        mixed[0] = Rgb::new(255, 0, 0);

        for colors in [&uniform, &mixed] {
            let mut fresh = Keyboard {
                info: info(Part::Keyboard),
                io: Mock::default(),
            };
            fresh.set_colors(colors).unwrap();

            // Every colour path starts with a report that leaves the
            // hardware effects: the direct report or the custom mode report
            let first = &fresh.io.features[0];
            assert!(first[2] == 0x01 || first[3] == MODE_CUSTOM);

            let modes = keyboard_modes();

            for (index, mode) in modes.iter().enumerate() {
                let mut keyboard = Keyboard {
                    info: info(Part::Keyboard),
                    io: Mock::default(),
                };

                keyboard.set_mode(index, &mode.defaults, colors).unwrap();
                keyboard.io = Mock::default();
                keyboard.set_colors(colors).unwrap();

                assert_eq!(
                    keyboard.io.features, fresh.io.features,
                    "after {}",
                    mode.name
                );
                assert_eq!(keyboard.io.writes, fresh.io.writes, "after {}", mode.name);
                assert_eq!(keyboard.io.reads, fresh.io.reads, "after {}", mode.name);
            }
        }
    }

    #[test]
    fn backlight_set_colors_after_mode_ends_the_effect() {
        let colors = [Rgb::new(255, 0, 255)];
        let mut fresh = Backlight {
            info: info(Part::Backlight),
            io: Mock::default(),
        };
        fresh.set_colors(&colors).unwrap();

        // The static hardware mode, which replaces a running effect
        assert_eq!(fresh.io.features[0][3], MODE_STATIC);

        for (index, mode) in backlight_modes().iter().enumerate() {
            let mut backlight = Backlight {
                info: info(Part::Backlight),
                io: Mock::default(),
            };

            backlight.set_mode(index, &mode.defaults, &colors).unwrap();
            backlight.io = Mock::default();
            backlight.set_colors(&colors).unwrap();

            assert_eq!(
                backlight.io.features, fresh.io.features,
                "after {}",
                mode.name
            );
        }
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
