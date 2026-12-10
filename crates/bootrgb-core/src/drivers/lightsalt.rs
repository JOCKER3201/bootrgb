// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Light&Salt keyboards and keypads (0483:5750, USB interface 1, usage page
//! 1 usage 0).
//!
//! Ported from OpenRGB 1.1 `Controllers/LightSaltController` (James Buren,
//! GPL-2.0-or-later, <https://gitlab.com/CalcProgrammer1/OpenRGB>), matching
//! `REGISTER_HID_DETECTOR_IPU("LightSalt Peripherals", ..., 0x0483, 0x5750,
//! 1, 1, 0)`.
//!
//! Detection: the vendor/product pair is shared with other devices, so the
//! node's USB manufacturer and product strings must both contain
//! `Light&Salt` (checked first, before anything is written). Then, as
//! OpenRGB, two query reports are sent, both read-only: `FE F5 06` (model
//! name, informational) and `FE FF` (device class and firmware version).
//! The class decides what the device is: `Light&Salt_keyboard1` is the
//! 83-key keyboard, `Light&Salt_KEY_PAD` the 18-key keypad; any other class is
//! skipped. The queries do not change device state, so a dry run sends them
//! as well.
//!
//! Colours: 33-byte output reports (report id 0, 32 bytes of payload). The
//! "custom" mode is selected (`FE 05 <brightness>`, 25 ms pause, `FE 03 00
//! 00 <speed>`; OpenRGB's Custom mode, brightness 0x80), the colour filter
//! is set (`FE 04 R G B`), then for each of the 4 (keyboard) or 1 (keypad)
//! colour sets the rows are written (`<0x03 + set> <0x01 + row * columns>
//! <columns * RGB>`) and applied (`FE 01 <sets>`). Some keys have a
//! "deflection": bit `n` of it lightens the key's colour in set `n` by
//! 50 % towards white, as in OpenRGB.
//!
//! The device has a separate "save to device" command (`FE F0 <sets>`) which
//! bootrgb never sends; the colours only apply until the next power cycle or
//! mode change.
//!
//! Lighting modes are OpenRGB's 18, the same for keyboard and keypad:
//! "Custom" (per-key colours, `MODE_FLAG_MANUAL_SAVE` in OpenRGB, so no
//! `AUTOMATIC_SAVE` here and never saved), then 17 firmware effects (eight
//! "Reactive ..." effects, Breathing, Tricolor Radar, Wheel 1/2, Wave 1/2/3
//! and Rainbow 1/2, all `AUTOMATIC_SAVE`). `set_mode` sends what
//! `DeviceUpdateMode` sends: the brightness (`FE 05`), a 25 ms pause, then the
//! mode (`FE 03 <mode hi> <mode lo> <speed>`), whose two mode bytes OpenRGB
//! looks up from the mode and its direction. For "Custom" the colours follow
//! as in `DeviceUpdateLEDs` (filter, rows, apply), never `FE F0`.
//!
//! The colour filter is the last LED of the device (zone "Color Filter"),
//! a colour applied on top of the key colours. OpenRGB starts it as white,
//! which leaves the colours as they are; configurations that give one colour
//! for all LEDs set the filter to that colour as well.

use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const LIGHTSALT_VID: u16 = 0x0483;
const LIGHTSALT_PID: u16 = 0x5750;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 1;
const USAGE: u16 = 0;

const PACKET_LENGTH: usize = 32;
const WRITE_LENGTH: usize = PACKET_LENGTH + 1;
const QUERY_TIMEOUT: Duration = Duration::from_millis(100);
const MODE_PAUSE: Duration = Duration::from_millis(25);
/// Stale reports drained before the queries.
const DRAIN_LIMIT: usize = 64;

/// OpenRGB's Custom mode: wire value 0, default brightness, no direction.
const BRIGHTNESS_DEFAULT: u8 = 0x80;
const SPEED: u8 = 0;

/// OpenRGB `LIGHTSALT_SPEED_*` and `LIGHTSALT_BRIGHTNESS_*`.
const SPEED_MIN: u32 = 0x01;
const SPEED_MAX: u32 = 0x32;
const SPEED_DEFAULT: u32 = 0x19;
const BRIGHTNESS_MIN: u32 = 0x00;
const BRIGHTNESS_MAX: u32 = 0xFF;

/// OpenRGB's `mode_map`: the two mode bytes of every mode (rows, in the order
/// of OpenRGB's `LIGHTSALT_MODE_*` values) for each direction value (columns:
/// left, right, up, down, horizontal, vertical).
const MODE_MAP: [[u16; 6]; 18] = [
    [0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000],
    [0x0100, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000],
    [0x0400, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000],
    [0x0700, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000],
    [0x0A00, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000],
    [0x0D00, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000],
    [0x0E00, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000],
    [0x0F00, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000],
    [0x1100, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000],
    [0x0000, 0x0000, 0x0000, 0x0000, 0x3301, 0x3302],
    [0x3402, 0x3401, 0x0000, 0x0000, 0x0000, 0x0000],
    [0x3502, 0x3501, 0x0000, 0x0000, 0x0000, 0x0000],
    [0x3602, 0x3601, 0x0000, 0x0000, 0x0000, 0x0000],
    [0x3802, 0x3801, 0x0000, 0x0000, 0x0000, 0x0000],
    [0x0000, 0x0000, 0x3901, 0x3902, 0x0000, 0x0000],
    [0x0000, 0x0000, 0x3A01, 0x3A02, 0x0000, 0x0000],
    [0x0000, 0x0000, 0x0000, 0x0000, 0x3702, 0x3701],
    [0x3B02, 0x3B01, 0x0000, 0x0000, 0x0000, 0x0000],
];

const MANUFACTURER_MARK: &str = "Light&Salt";
const CLASS_KEYBOARD: &str = "Light&Salt_keyboard1";
const CLASS_KEYPAD: &str = "Light&Salt_KEY_PAD";

const KEYBOARD_NAMES: [&str; 83] = [
    "Key: Escape",
    "Key: F1",
    "Key: F2",
    "Key: F3",
    "Key: F4",
    "Key: F5",
    "Key: F6",
    "Key: F7",
    "Key: F8",
    "Key: F9",
    "Key: F10",
    "Key: F11",
    "Key: F12",
    "Key: `",
    "Key: 1",
    "Key: 2",
    "Key: 3",
    "Key: 4",
    "Key: 5",
    "Key: 6",
    "Key: 7",
    "Key: 8",
    "Key: 9",
    "Key: 0",
    "Key: -",
    "Key: =",
    "Key: Backspace",
    "Key: Delete",
    "Key: Tab",
    "Key: Q",
    "Key: W",
    "Key: E",
    "Key: R",
    "Key: T",
    "Key: Y",
    "Key: U",
    "Key: I",
    "Key: O",
    "Key: P",
    "Key: [",
    "Key: ]",
    "Key: \\ (ANSI)",
    "Key: Print Screen",
    "Key: Caps Lock",
    "Key: A",
    "Key: S",
    "Key: D",
    "Key: F",
    "Key: G",
    "Key: H",
    "Key: J",
    "Key: K",
    "Key: L",
    "Key: ;",
    "Key: '",
    "Key: Enter",
    "Key: Left Shift",
    "Key: Z",
    "Key: X",
    "Key: C",
    "Key: V",
    "Key: B",
    "Key: N",
    "Key: M",
    "Key: ,",
    "Key: .",
    "Key: /",
    "Key: Right Shift",
    "Key: Up Arrow",
    "Key: Left Control",
    "Key: Left Windows",
    "Key: Left Alt",
    "Key: Space",
    "Key: Space",
    "Key: Space",
    "Key: Space",
    "Key: Space",
    "Key: Right Alt",
    "Key: Right Fn",
    "Key: Right Control",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Right Arrow",
];

const KEYBOARD_INDICES: [u8; 83] = [
    // Row 1
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, // Row 2
    15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, // Row 3
    30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, // Row 4
    45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, // Row 5
    60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71, 73, // Row 6
    75, 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 87, 88, 89,
];

const KEYBOARD_DEFLECTIONS: [u8; 83] = [
    // Row 1
    0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, // Row 2
    0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0xA, 0x0, 0x0, // Row 3
    0x0, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0xA, 0xA, 0xA, 0x0, // Row 4
    0x0, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0xA, 0xA, 0x0, // Row 5
    0x0, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0x6, 0xA, 0xA, 0xA, 0x0, 0x0, // Row 6
    0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0, 0x0,
];

const KEYPAD_NAMES: [&str; 18] = [
    "Key: Tab",
    "Key: Number Pad /",
    "Key: Number Pad *",
    "Key: Backspace",
    "Key: Number Pad 7",
    "Key: Number Pad 8",
    "Key: Number Pad 9",
    "Key: Number Pad -",
    "Key: Number Pad 4",
    "Key: Number Pad 5",
    "Key: Number Pad 6",
    "Key: +",
    "Key: Number Pad 1",
    "Key: Number Pad 2",
    "Key: Number Pad 3",
    "Key: Number Pad 0",
    "Key: Number Pad .",
    "Key: Number Pad Enter",
];

const KEYPAD_INDICES: [u8; 18] = [
    // Row 1
    0, 1, 2, 3, // Row 2
    4, 5, 6, 7, // Row 3
    8, 9, 10, 11, // Row 4
    12, 13, 14, // Row 5
    16, 17, 18,
];

const KEYPAD_DEFLECTIONS: [u8; 18] = [0; 18];

/// What differs between the two device types.
struct Layout {
    class: &'static str,
    /// "Keyboard" or "Keypad", the zone and device name suffix.
    label: &'static str,
    sets: usize,
    rows: usize,
    columns: usize,
    names: &'static [&'static str],
    indices: &'static [u8],
    deflections: &'static [u8],
}

static KEYBOARD: Layout = Layout {
    class: CLASS_KEYBOARD,
    label: "Keyboard",
    sets: 4,
    rows: 9,
    columns: 10,
    names: &KEYBOARD_NAMES,
    indices: &KEYBOARD_INDICES,
    deflections: &KEYBOARD_DEFLECTIONS,
};

static KEYPAD: Layout = Layout {
    class: CLASS_KEYPAD,
    label: "Keypad",
    sets: 1,
    rows: 5,
    columns: 10,
    names: &KEYPAD_NAMES,
    indices: &KEYPAD_INDICES,
    deflections: &KEYPAD_DEFLECTIONS,
};

impl Layout {
    fn for_class(class: &str) -> Option<&'static Layout> {
        [&KEYBOARD, &KEYPAD]
            .into_iter()
            .find(|layout| layout.class == class)
    }

    fn name(&self) -> String {
        format!("LightSalt {}", self.label)
    }

    fn led_count(&self) -> usize {
        self.indices.len()
    }
}

/// The OpenRGB LED names of a device class (`Light&Salt_keyboard1`,
/// `Light&Salt_KEY_PAD`), in LED order; the colour filter follows them.
pub fn led_names(class: &str) -> Option<&'static [&'static str]> {
    Layout::for_class(class).map(|layout| layout.names)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(LightSalt)]
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(LIGHTSALT_VID, LIGHTSALT_PID)
        && node.interface_number == Some(INTERFACE)
        && node.has_usage(USAGE_PAGE, USAGE)
}

/// OpenRGB's check before it talks to the node.
fn has_lightsalt_strings(node: &HidDeviceInfo) -> bool {
    node.manufacturer.contains(MANUFACTURER_MARK) && node.product.contains(MANUFACTURER_MARK)
}

/// A NUL-terminated string at the start of `bytes`.
fn c_string(bytes: &[u8]) -> &str {
    let end = bytes
        .iter()
        .position(|&byte| byte == 0)
        .unwrap_or(bytes.len());
    std::str::from_utf8(&bytes[..end]).unwrap_or("")
}

/// Device class and firmware version of a `FE FF` answer.
fn parse_class(report: &[u8]) -> (String, String) {
    let class = c_string(report);
    let rest = report.get(class.len() + 1..).unwrap_or(&[]);

    (class.to_string(), c_string(rest).to_string())
}

/// The model name of a `FE F5 06` answer.
fn parse_model(report: &[u8]) -> String {
    c_string(report.get(3..).unwrap_or(&[])).to_string()
}

fn query_packet(args: &[u8]) -> [u8; WRITE_LENGTH] {
    let mut packet = [0u8; WRITE_LENGTH];
    packet[1] = 0xFE;
    packet[2..2 + args.len()].copy_from_slice(args);
    packet
}

/// `SetBrightness`.
fn brightness_packet(brightness: u8) -> [u8; WRITE_LENGTH] {
    query_packet(&[0x05, brightness])
}

/// `SetMode` with the two mode bytes `actual_mode` and `speed`.
fn mode_packet(actual_mode: u16, speed: u8) -> [u8; WRITE_LENGTH] {
    let [high, low] = actual_mode.to_be_bytes();

    query_packet(&[0x03, high, low, speed])
}

/// `SetMode` for the Custom mode.
fn custom_mode_packet() -> [u8; WRITE_LENGTH] {
    mode_packet(0, SPEED)
}

/// OpenRGB's `mode_map[mode][direction]`; 0 for a combination it has none for.
fn actual_mode(mode: u32, direction: Direction) -> u16 {
    usize::try_from(mode)
        .ok()
        .and_then(|mode| MODE_MAP.get(mode))
        .and_then(|row| row.get(direction.openrgb_value() as usize))
        .copied()
        .unwrap_or(0)
}

/// What the effect modes have in common: speed, brightness and the firmware
/// saving every change.
fn effect(name: &str, value: u32) -> ModeInfo {
    ModeInfo::new(name, value)
        .with_speed(SPEED_MIN, SPEED_MAX, SPEED_DEFAULT)
        .with_brightness(
            BRIGHTNESS_MIN,
            BRIGHTNESS_MAX,
            u32::from(BRIGHTNESS_DEFAULT),
        )
        .with_flags(ModeFlags::AUTOMATIC_SAVE)
}

/// OpenRGB's `SetupModes`; the keyboard and the keypad have the same list.
fn mode_list() -> Vec<ModeInfo> {
    let left_right =
        |name, value| effect(name, value).with_directions(ModeFlags::DIRECTION_LR, Direction::Left);
    let up_down =
        |name, value| effect(name, value).with_directions(ModeFlags::DIRECTION_UD, Direction::Up);
    let horizontal_vertical = |name, value| {
        effect(name, value).with_directions(ModeFlags::DIRECTION_HV, Direction::Horizontal)
    };

    vec![
        ModeInfo::new("Custom", 0)
            .with_brightness(
                BRIGHTNESS_MIN,
                BRIGHTNESS_MAX,
                u32::from(BRIGHTNESS_DEFAULT),
            )
            .with_per_led_colors(),
        effect("Reactive Point", 1),
        effect("Reactive Area", 2),
        effect("Reactive Collapse", 3),
        effect("Reactive Expand", 4),
        effect("Reactive Explode", 5),
        effect("Reactive Dart", 6),
        effect("Reactive Flame", 7),
        effect("Reactive Laser", 8),
        horizontal_vertical("Breathing", 9),
        left_right("Tricolor Radar", 10),
        left_right("Wheel 1", 11),
        left_right("Wheel 2", 12),
        left_right("Wave 1", 13),
        up_down("Wave 2", 14),
        up_down("Wave 3", 15),
        horizontal_vertical("Rainbow 1", 16),
        left_right("Rainbow 2", 17),
    ]
}

/// The reports that show `colors` (all keys, then the colour filter) in the
/// Custom mode: filter, rows and apply (`DeviceUpdateLEDs`).
fn color_packets(layout: &Layout, colors: &[Rgb]) -> Vec<[u8; WRITE_LENGTH]> {
    let keys = layout.led_count();
    let mut packets = vec![filter_packet(colors[keys])];

    packets.extend(row_packets(layout, &colors[..keys]));
    packets.push(apply_packet(layout.sets));
    packets
}

/// The reports `set_colors` sends: OpenRGB's Custom mode (default brightness,
/// then the mode with wire value 0), then the colours. Every call selects the
/// Custom mode, so a running effect ends. OpenRGB pauses between the first
/// two reports (`MODE_PAUSE`).
fn custom_packets(layout: &Layout, colors: &[Rgb]) -> Vec<[u8; WRITE_LENGTH]> {
    let mut packets = vec![brightness_packet(BRIGHTNESS_DEFAULT), custom_mode_packet()];

    packets.extend(color_packets(layout, colors));
    packets
}

/// The reports of `DeviceUpdateMode` (brightness, then the mode) for `mode`,
/// followed by the colours of a per-key colour mode. OpenRGB pauses between
/// the first two reports (`MODE_PAUSE`).
fn mode_update_packets(
    layout: &Layout,
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> Vec<[u8; WRITE_LENGTH]> {
    let mut packets = vec![
        brightness_packet(settings.brightness as u8),
        mode_packet(
            actual_mode(mode.value, settings.direction),
            settings.speed as u8,
        ),
    ];

    if settings.color_mode == ColorMode::PerLed {
        packets.extend(color_packets(layout, colors));
    }

    packets
}

/// `SetFilter`.
fn filter_packet(color: Rgb) -> [u8; WRITE_LENGTH] {
    query_packet(&[0x04, color.r, color.g, color.b])
}

/// `ApplyColors`.
fn apply_packet(sets: usize) -> [u8; WRITE_LENGTH] {
    let mut packet = query_packet(&[0x01]);

    for set in 0..sets {
        packet[3 + set] = 0x03 + set as u8;
    }

    packet
}

/// 50 % towards white (`DeflectColor`).
fn deflect(color: Rgb) -> Rgb {
    let lighten = |value: u8| {
        let value = u32::from(value);
        (value + (255 - value) * 50 / 100) as u8
    };

    Rgb::new(lighten(color.r), lighten(color.g), lighten(color.b))
}

/// The colour grid of every set, rows of `columns` colours; unused cells are
/// black.
fn color_sets(layout: &Layout, colors: &[Rgb]) -> Vec<Vec<Vec<Rgb>>> {
    let mut data = vec![vec![vec![Rgb::BLACK; layout.columns]; layout.rows]; layout.sets];

    for (led, color) in colors.iter().take(layout.led_count()).enumerate() {
        let index = usize::from(layout.indices[led]);
        let (row, column) = (index / layout.columns, index % layout.columns);

        for (set, grid) in data.iter_mut().enumerate() {
            grid[row][column] = if layout.deflections[led] & (1 << set) != 0 {
                deflect(*color)
            } else {
                *color
            };
        }
    }

    data
}

/// `SetColors`: one report per row of every set.
fn row_packets(layout: &Layout, colors: &[Rgb]) -> Vec<[u8; WRITE_LENGTH]> {
    let data = color_sets(layout, colors);
    let mut packets = Vec::new();

    for (set, grid) in data.iter().enumerate() {
        for (row, cells) in grid.iter().enumerate() {
            let mut packet = [0u8; WRITE_LENGTH];
            packet[1] = 0x03 + set as u8;
            packet[2] = 0x01 + (row * layout.columns) as u8;

            for (column, color) in cells.iter().enumerate() {
                packet[3 + column * 3] = color.r;
                packet[4 + column * 3] = color.g;
                packet[5 + column * 3] = color.b;
            }

            packets.push(packet);
        }
    }

    packets
}

struct LightSalt;

impl Driver for LightSalt {
    fn name(&self) -> &'static str {
        "lightsalt"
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

            if !has_lightsalt_strings(&node) {
                ctx.log(format!("{path}: not a Light&Salt device, skipped"));
                continue;
            }

            if !ctx.claim(path.clone()) {
                continue;
            }

            let mut io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            let Some(identity) = query_identity(&mut io) else {
                ctx.log(format!("{path}: the device did not answer the class query"));
                continue;
            };

            let Some(layout) = Layout::for_class(&identity.class) else {
                ctx.log(format!(
                    "{path}: unknown device class `{}`, skipped",
                    identity.class
                ));
                continue;
            };

            ctx.log(format!(
                "{path}: {} (model {}, firmware {})",
                layout.name(),
                identity.model,
                identity.firmware
            ));
            devices.push(Box::new(LightSaltDevice {
                info: device_info(&node, layout, &identity),
                io,
                layout,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &crate::hid::enumerate())
    }
}

/// Maps an OpenRGB "LightSalt Keyboard" or "LightSalt Keypad" controller to
/// the id of the node its location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    let layout = [&KEYBOARD, &KEYPAD]
        .into_iter()
        .find(|layout| layout.name() == controller.name)?;

    if controller.vendor != "LightSalt" || controller.colors.len() != layout.led_count() + 1 {
        return None;
    }

    let path = std::path::Path::new(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path == path && is_candidate(node))?;

    Some(DeviceConfig::new(
        node.stable_id(),
        layout.name(),
        controller.effective_colors(),
    ))
}

struct Identity {
    model: String,
    class: String,
    firmware: String,
}

/// Reads one full report; `None` for a short read, a timeout or an error
/// (OpenRGB requires exactly 32 bytes).
fn read_report(io: &mut HidDevice) -> Option<[u8; PACKET_LENGTH]> {
    let mut report = [0u8; PACKET_LENGTH];

    match io.read_timeout(&mut report, QUERY_TIMEOUT) {
        Ok(PACKET_LENGTH) => Some(report),
        _ => None,
    }
}

/// `QueryDeviceModel` and `QueryDeviceClass`. The model is informational and
/// may be missing; the class answer is required.
fn query_identity(io: &mut HidDevice) -> Option<Identity> {
    // stale input would be taken for the answer
    for _ in 0..DRAIN_LIMIT {
        let mut stale = [0u8; PACKET_LENGTH];

        if !matches!(io.read_timeout(&mut stale, Duration::ZERO), Ok(read) if read > 0) {
            break;
        }
    }

    let mut model = String::new();

    if io.write(&query_packet(&[0xF5, 0x06])).ok() == Some(WRITE_LENGTH) {
        if let Some(report) = read_report(io) {
            model = parse_model(&report);
        }
    }

    if io.write(&query_packet(&[0xFF])).ok() != Some(WRITE_LENGTH) {
        return None;
    }

    let report = read_report(io)?;
    let (class, firmware) = parse_class(&report);

    Some(Identity {
        model,
        class,
        firmware,
    })
}

fn device_info(node: &HidDeviceInfo, layout: &Layout, identity: &Identity) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: layout.name(),
        vendor: "LightSalt".to_string(),
        kind: DeviceKind::Keyboard,
        location: format!(
            "{} (model {}, firmware {})",
            node.location(),
            identity.model,
            identity.firmware
        ),
        driver: "lightsalt".to_string(),
        zones: vec![
            ZoneInfo::fixed(layout.label, layout.led_count()),
            ZoneInfo::fixed("Color Filter", 1),
        ],
    }
}

struct LightSaltDevice {
    info: DeviceInfo,
    io: HidDevice,
    layout: &'static Layout,
}

impl LightSaltDevice {
    fn send(&mut self, packet: &[u8; WRITE_LENGTH]) -> Result<(), Error> {
        self.io
            .write(packet)
            .map(|_| ())
            .map_err(|err| Error::io(format!("{}: output report", self.info.name), err))
    }
}

impl Device for LightSaltDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let keys = self.layout.led_count();

        if colors.len() != keys + 1 {
            return Err(Error::protocol(format!(
                "{}: expected {} colours, got {}",
                self.info.name,
                keys + 1,
                colors.len()
            )));
        }

        // OpenRGB's Custom mode, then the colours
        for (number, packet) in custom_packets(self.layout, colors).iter().enumerate() {
            self.send(packet)?;

            if number == 0 {
                thread::sleep(MODE_PAUSE);
            }
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{}: no such mode", self.info.name)))?;
        let wanted = self.layout.led_count() + 1;

        if settings.color_mode == ColorMode::PerLed && colors.len() != wanted {
            return Err(Error::protocol(format!(
                "{}: expected {wanted} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let packets = mode_update_packets(self.layout, &mode, settings, colors);

        for (number, packet) in packets.iter().enumerate() {
            self.send(packet)?;

            if number == 0 {
                thread::sleep(MODE_PAUSE);
            }
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, find_mode};
    use std::collections::HashSet;
    use std::path::PathBuf;

    fn node(manufacturer: &str, product: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: LIGHTSALT_VID,
            product_id: LIGHTSALT_PID,
            interface_number: Some(1),
            serial: "ABC123".into(),
            name: String::new(),
            manufacturer: manufacturer.into(),
            product: product.into(),
            physical_path: "usb-0000:0d:00.0-3/input1".into(),
            usages: vec![HidUsage { page: 1, usage: 0 }],
        }
    }

    #[test]
    fn detector_registration() {
        let good = node("Light&Salt", "Light&Salt Board");
        assert!(is_candidate(&good));
        assert!(has_lightsalt_strings(&good));

        let mut other = good.clone();
        other.interface_number = Some(0);
        assert!(!is_candidate(&other));

        let mut other = good.clone();
        other.usages = vec![HidUsage { page: 1, usage: 6 }];
        assert!(!is_candidate(&other));

        let mut other = good.clone();
        other.product_id = 0x5751;
        assert!(!is_candidate(&other));

        assert!(!has_lightsalt_strings(&node(
            "STMicroelectronics",
            "Light&Salt"
        )));
        assert!(!has_lightsalt_strings(&node("Light&Salt", "Other")));
        assert!(!has_lightsalt_strings(&node("", "")));
    }

    #[test]
    fn tables_are_consistent() {
        for layout in [&KEYBOARD, &KEYPAD] {
            assert_eq!(layout.names.len(), layout.led_count());
            assert_eq!(layout.deflections.len(), layout.led_count());

            let unique: HashSet<u8> = layout.indices.iter().copied().collect();
            assert_eq!(unique.len(), layout.led_count(), "duplicate cell");

            for &index in layout.indices {
                assert!(
                    usize::from(index) / layout.columns < layout.rows,
                    "index {index} outside the grid"
                );
            }
        }

        assert_eq!(KEYBOARD.led_count(), 83);
        assert_eq!(KEYPAD.led_count(), 18);
        assert_eq!(led_names(CLASS_KEYBOARD).unwrap()[0], "Key: Escape");
        assert_eq!(led_names(CLASS_KEYPAD).unwrap()[11], "Key: +");
        assert!(led_names("other").is_none());
    }

    #[test]
    fn identity_answers() {
        let mut report = [0u8; 32];
        report[..20].copy_from_slice(b"Light&Salt_keyboard1");
        report[21..25].copy_from_slice(b"1.23");
        let (class, firmware) = parse_class(&report);

        assert_eq!(class, "Light&Salt_keyboard1");
        assert_eq!(firmware, "1.23");
        assert!(Layout::for_class(&class).is_some());
        assert!(Layout::for_class("Light&Salt_other").is_none());
        assert_eq!(
            Layout::for_class("Light&Salt_KEY_PAD").unwrap().label,
            "Keypad"
        );

        // no terminator at all must not run out of bounds
        let full = [b'x'; 32];
        let (class, firmware) = parse_class(&full);
        assert_eq!(class.len(), 32);
        assert_eq!(firmware, "");

        let mut model = [0u8; 32];
        model[3..9].copy_from_slice(b"LS-KB1");
        assert_eq!(parse_model(&model), "LS-KB1");
    }

    #[test]
    fn command_packets() {
        let brightness = brightness_packet(0x80);
        assert_eq!(brightness.len(), 33);
        assert_eq!(&brightness[..4], &[0, 0xFE, 5, 0x80]);

        assert_eq!(&custom_mode_packet()[..6], &[0, 0xFE, 3, 0, 0, 0]);
        assert_eq!(
            &filter_packet(Rgb::new(1, 2, 3))[..6],
            &[0, 0xFE, 4, 1, 2, 3]
        );
        assert_eq!(&apply_packet(4)[..7], &[0, 0xFE, 1, 3, 4, 5, 6]);
        assert_eq!(&apply_packet(1)[..5], &[0, 0xFE, 1, 3, 0]);
        assert_eq!(&query_packet(&[0xF5, 0x06])[..4], &[0, 0xFE, 0xF5, 6]);
        assert_eq!(&query_packet(&[0xFF])[..3], &[0, 0xFE, 0xFF]);
    }

    #[test]
    fn modes_match_openrgb() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 18);
        assert_eq!(modes.len(), MODE_MAP.len());
        for (index, mode) in modes.iter().enumerate() {
            assert_eq!(mode.value as usize, index);
        }

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Custom",
                "Reactive Point",
                "Reactive Area",
                "Reactive Collapse",
                "Reactive Expand",
                "Reactive Explode",
                "Reactive Dart",
                "Reactive Flame",
                "Reactive Laser",
                "Breathing",
                "Tricolor Radar",
                "Wheel 1",
                "Wheel 2",
                "Wave 1",
                "Wave 2",
                "Wave 3",
                "Rainbow 1",
                "Rainbow 2",
            ]
        );

        // Custom: per-key colours, brightness only, never saved automatically
        let custom = &modes[0];
        assert_eq!(custom.color_modes(), vec![ColorMode::PerLed]);
        assert!(custom.has_brightness() && !custom.has_speed());
        assert!(!custom.saves_automatically());
        assert_eq!(
            (
                custom.brightness_min,
                custom.brightness_max,
                custom.defaults.brightness
            ),
            (0, 255, 128)
        );

        for mode in &modes[1..] {
            assert!(mode.saves_automatically(), "{}", mode.name);
            assert!(mode.has_speed() && mode.has_brightness(), "{}", mode.name);
            assert_eq!(
                (mode.speed_min, mode.speed_max, mode.defaults.speed),
                (1, 50, 25)
            );
            assert_eq!(mode.color_modes(), vec![ColorMode::None]);
        }

        assert!(modes[1..9].iter().all(|mode| mode.directions().is_empty()));
        assert_eq!(
            modes[9].directions(),
            vec![Direction::Horizontal, Direction::Vertical]
        );
        assert_eq!(modes[9].defaults.direction, Direction::Horizontal);
        assert_eq!(
            modes[10].directions(),
            vec![Direction::Left, Direction::Right]
        );
        assert_eq!(modes[14].directions(), vec![Direction::Up, Direction::Down]);
        assert_eq!(modes[14].defaults.direction, Direction::Up);
        assert_eq!(modes[16].defaults.direction, Direction::Horizontal);
        assert_eq!(modes[17].defaults.direction, Direction::Left);
    }

    #[test]
    fn every_offered_direction_has_a_mode_byte() {
        for mode in mode_list() {
            if mode.directions().is_empty() {
                // the default direction is index 0
                assert_eq!(mode.defaults.direction, Direction::Left);
            }

            if mode.name == "Custom" {
                continue;
            }

            let mut offered = mode.directions();
            if offered.is_empty() {
                offered.push(Direction::Left);
            }
            for direction in offered {
                assert_ne!(actual_mode(mode.value, direction), 0, "{}", mode.name);
            }
        }
    }

    #[test]
    fn mode_bytes_follow_the_table() {
        assert_eq!(actual_mode(0, Direction::Left), 0x0000);
        assert_eq!(actual_mode(1, Direction::Left), 0x0100);
        assert_eq!(actual_mode(8, Direction::Left), 0x1100);
        assert_eq!(actual_mode(9, Direction::Horizontal), 0x3301);
        assert_eq!(actual_mode(9, Direction::Vertical), 0x3302);
        assert_eq!(actual_mode(10, Direction::Left), 0x3402);
        assert_eq!(actual_mode(10, Direction::Right), 0x3401);
        assert_eq!(actual_mode(14, Direction::Up), 0x3901);
        assert_eq!(actual_mode(14, Direction::Down), 0x3902);
        assert_eq!(actual_mode(16, Direction::Horizontal), 0x3702);
        assert_eq!(actual_mode(16, Direction::Vertical), 0x3701);
        assert_eq!(actual_mode(17, Direction::Right), 0x3B01);
        // not in the table
        assert_eq!(actual_mode(17, Direction::UpLeft), 0);
        assert_eq!(actual_mode(18, Direction::Left), 0);
    }

    #[test]
    fn effect_mode_sends_brightness_then_mode() {
        let modes = mode_list();
        let index = find_mode(&modes, "Wave 2").unwrap();
        let mut settings = modes[index].defaults.clone();
        settings.speed = 40;
        settings.brightness = 200;
        settings.direction = Direction::Down;
        let packets = mode_update_packets(&KEYBOARD, &modes[index], &settings, &[]);

        assert_eq!(packets.len(), 2);
        assert_eq!(&packets[0][..4], &[0, 0xFE, 0x05, 200]);
        assert_eq!(&packets[1][..6], &[0, 0xFE, 0x03, 0x39, 0x02, 40]);
        assert!(packets[1][6..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn effect_without_direction_uses_the_first_column() {
        let modes = mode_list();
        let index = find_mode(&modes, "Reactive Dart").unwrap();
        let packets = mode_update_packets(&KEYPAD, &modes[index], &modes[index].defaults, &[]);

        assert_eq!(&packets[0][..4], &[0, 0xFE, 0x05, 0x80]);
        assert_eq!(&packets[1][..6], &[0, 0xFE, 0x03, 0x0E, 0x00, 0x19]);
    }

    #[test]
    fn custom_mode_matches_set_colors() {
        let modes = mode_list();
        let colors = vec![Rgb::new(10, 20, 30); KEYBOARD.led_count() + 1];
        let packets = mode_update_packets(&KEYBOARD, &modes[0], &modes[0].defaults, &colors);

        let mut expected = vec![brightness_packet(BRIGHTNESS_DEFAULT), custom_mode_packet()];
        expected.push(filter_packet(Rgb::new(10, 20, 30)));
        expected.extend(row_packets(&KEYBOARD, &colors[..83]));
        expected.push(apply_packet(4));

        assert_eq!(packets, expected);
        // brightness, mode, filter, 36 rows, apply; never the save report
        assert_eq!(packets.len(), 2 + 1 + 36 + 1);
        assert!(packets.iter().all(|packet| packet[2] != 0xF0));
    }

    /// `set_colors` keeps no mode state: it always selects the Custom mode
    /// before the colours, which is also what the Custom mode sends, so it
    /// ends any effect. `LightSaltDevice` wraps a hidraw node, so the packet
    /// builders it uses are tested for both layouts.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let modes = mode_list();

        for layout in [&KEYBOARD, &KEYPAD] {
            let colors = vec![Rgb::new(10, 20, 30); layout.led_count() + 1];
            let colour_path = custom_packets(layout, &colors);

            assert_eq!(colour_path[0], brightness_packet(BRIGHTNESS_DEFAULT));
            assert_eq!(colour_path[1], custom_mode_packet());
            assert_eq!(
                colour_path,
                mode_update_packets(layout, &modes[0], &modes[0].defaults, &colors)
            );

            for mode in modes.iter().skip(1) {
                let effect = mode_update_packets(layout, mode, &mode.defaults, &colors);

                assert_eq!(effect.len(), 2, "{}", mode.name);
                assert_ne!(effect[1], colour_path[1], "{}", mode.name);
            }
        }
    }

    #[test]
    fn deflection_lightens_halfway() {
        assert_eq!(deflect(Rgb::BLACK), Rgb::new(127, 127, 127));
        assert_eq!(deflect(Rgb::WHITE), Rgb::WHITE);
        assert_eq!(deflect(Rgb::new(100, 0, 255)), Rgb::new(177, 127, 255));
    }

    #[test]
    fn keyboard_rows() {
        let colors = vec![Rgb::new(200, 100, 0); KEYBOARD.led_count()];
        let packets = row_packets(&KEYBOARD, &colors);

        // 4 sets of 9 rows
        assert_eq!(packets.len(), 36);
        assert_eq!(packets[0][0], 0);
        assert_eq!(packets[0][1], 0x03);
        assert_eq!(packets[0][2], 0x01);
        assert_eq!(packets[9][1], 0x04);
        assert_eq!(packets[1][2], 0x01 + 10);
        assert_eq!(packets[8][2], 0x01 + 80);

        // Escape is cell 0 of row 0, set 0, no deflection
        assert_eq!(&packets[0][3..6], &[200, 100, 0]);
        // index 13 (row 1, column 3) is not a key
        assert_eq!(&packets[1][3 + 9..3 + 12], &[0, 0, 0]);
        // index 12 (F12) is
        assert_eq!(&packets[1][3 + 6..3 + 9], &[200, 100, 0]);
        // Backtick = index 15: row 1, column 5; deflection 0xA = sets 1 and 3
        assert_eq!(&packets[1][3 + 15..3 + 18], &[200, 100, 0]);
        assert_eq!(&packets[10][3 + 15..3 + 18], &[227, 177, 127]);
        assert_eq!(&packets[19][3 + 15..3 + 18], &[200, 100, 0]);
        assert_eq!(&packets[28][3 + 15..3 + 18], &[227, 177, 127]);
    }

    #[test]
    fn keypad_rows() {
        let mut colors = vec![Rgb::BLACK; KEYPAD.led_count()];
        colors[15] = Rgb::new(1, 2, 3); // index 16: row 1, column 6
        let packets = row_packets(&KEYPAD, &colors);

        assert_eq!(packets.len(), 5);
        assert_eq!(packets[1][1], 0x03);
        assert_eq!(packets[1][2], 0x0B);
        assert_eq!(&packets[1][3 + 18..3 + 21], &[1, 2, 3]);
    }

    #[test]
    fn imports_use_the_zone_layout() {
        let nodes = vec![node("Light&Salt", "Light&Salt")];
        let mut controller = OpenRgbController {
            name: "LightSalt Keypad".into(),
            vendor: "LightSalt".into(),
            location: "HID: /dev/hidraw4".into(),
            colors: vec![Rgb::WHITE; 19],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, nodes[0].stable_id());
        assert_eq!(config.colors.len(), 19);

        // the keyboard has 84 colours, not 19
        controller.name = "LightSalt Keyboard".into();
        assert!(import_with(&controller, &nodes).is_none());
    }
}
