// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Mountain Everest (full size and TKL with detachable numpad).
//!
//! Ported from OpenRGB's `MountainKeyboardController` and
//! `RGBController_MountainKeyboard`.
//!
//! The keyboard is lit through its "Custom" mode: the 87 TKL keys, the 17
//! numpad keys, the 32 edge LEDs of the keyboard and the 14 edge LEDs of
//! the numpad. OpenRGB's `Custom` mode (the one with a "save" button) is
//! used, not its quick `Direct` variant, because it sends the complete
//! upload sequence every time: a start packet, the colour packets, then
//! three confirm packets, first for the key LEDs (command 0x2C) and then
//! for the edge LEDs (command 0x2D). The sequence only changes what is
//! shown; the separate "save" command (0x13) is never sent.
//!
//! The keyboard is switched to the Custom mode (0x14 0x00 with mode index
//! 6) once, before the first colours. That is the same packet OpenRGB sends
//! when the mode is selected.
//!
//! Lighting modes (OpenRGB's list, in its order): Direct, Custom, Off,
//! Static, Rainbow Wave, ColorWave, Tornado, Breathing, Reactive and Matrix.
//! Selecting a mode sends the select-mode packet (0x14 0x00) when the
//! keyboard is not already in a mode with that protocol index, then the
//! mode's packet (0x14 0x2C). "Direct" is what `set_colors` does; "Custom"
//! is the same upload with its own brightness. OpenRGB's `MANUAL_SAVE` flag
//! on all but Direct is dropped and `DeviceSaveMode` (the 0x13 save command
//! and the wheel-colour write) is never sent.
//!
//! Not ported: the scroll-wheel selector LED. OpenRGB only transfers its
//! colour while saving (a read-modify-write of the keyboard's stored
//! configuration block), which this tool must not do.

use std::time::Duration;

use super::modes::{color_pair, direction_code, first_color, Ranges};
use super::port::{Port, REPORT_LEN};
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};

const HEADER_LEN: usize = 8;
const PAYLOAD_LEN: usize = REPORT_LEN - HEADER_LEN;

const CMD_SEND: u8 = 0x14;
const SUB_SELECT_MODE: u8 = 0x00;
const SUB_COLOR_DATA: u8 = 0x2C;
const SUB_EDGE_DATA: u8 = 0x2D;
const SUB_CONFIRM: u8 = 0xA0;
/// Message type of the custom (per-LED) mode in the start packet.
const MSG_CUSTOM: u8 = 0x0A;

// Mode indices of the select-mode packet (`MOUNTAIN_KEYBOARD_IDX_*`)
const MODE_STATIC: u32 = 0x00;
const MODE_COLOR_WAVE: u32 = 0x01;
const MODE_TORNADO: u32 = 0x02;
const MODE_BREATHING: u32 = 0x03;
const MODE_REACTIVE: u32 = 0x04;
const MODE_MATRIX: u32 = 0x05;
/// Index of the custom mode, behind "Direct" and "Custom".
const MODE_CUSTOM: u32 = 0x06;
const MODE_OFF: u32 = 0x08;

// Message types of the effect packets (`MOUNTAIN_KEYBOARD_*_MSG`)
const MSG_STATIC: u8 = 0x00;
const MSG_COLOR_WAVE: u8 = 0x04;
const MSG_TORNADO: u8 = 0x07;
const MSG_BREATHING: u8 = 0x01;
const MSG_REACTIVE: u8 = 0x03;
const MSG_MATRIX: u8 = 0x09;
const MSG_OFF: u8 = 0x0C;

/// Speed step (0-4) to wire value, per effect.
const WAVE_SPEEDS: [u8; 5] = [10, 9, 8, 7, 6];
const TORNADO_SPEEDS: [u8; 5] = [10, 9, 8, 7, 6];
const BREATHING_SPEEDS: [u8; 5] = [5, 4, 3, 1, 0];
const MATRIX_SPEEDS: [u8; 5] = [20, 15, 10, 5, 0];
const REACTIVE_SPEEDS: [u8; 5] = [5, 4, 3, 1, 0];

/// Speed and brightness limits of the mode list.
const RANGES: Ranges = Ranges {
    brightness_max: 100,
    speed_default: 3,
};

const MODE_DELAY: Duration = Duration::from_millis(10);

/// Brightness field of the packets, 0-100; OpenRGB's Custom mode default.
const BRIGHTNESS: u8 = 100;

/// Colour slots of the key buffer (3 bytes each).
const KEY_SLOTS: usize = 126;
/// Colour slots of the edge buffer.
const EDGE_SLOTS_TOTAL: usize = 46;

const MODE_SELECT_DELAY: Duration = Duration::from_millis(200);
const START_DELAY: Duration = Duration::from_millis(10);
const PACKET_DELAY: Duration = Duration::from_millis(5);
const CONFIRM_DELAY: Duration = Duration::from_millis(10);

pub(super) const ZONE_KEYBOARD: &str = "Keyboard";
pub(super) const ZONE_NUMPAD: &str = "Numpad";
pub(super) const ZONE_KEYBOARD_EDGE: &str = "Keyboard Edge";
pub(super) const ZONE_NUMPAD_EDGE: &str = "Numpad Edge";

/// LED count of the zones, in zone order.
pub(super) const ZONE_LEDS: [(&str, usize); 4] = [
    (ZONE_KEYBOARD, TKL_SLOTS.len()),
    (ZONE_NUMPAD, NUMPAD_SLOTS.len()),
    (ZONE_KEYBOARD_EDGE, EDGE_SLOTS.len()),
    (ZONE_NUMPAD_EDGE, NUMPAD_EDGE_SLOTS.len()),
];

/// Total LED count of the device (OpenRGB's 151 without the wheel LED).
pub(super) const LED_COUNT: usize =
    TKL_SLOTS.len() + NUMPAD_SLOTS.len() + EDGE_SLOTS.len() + NUMPAD_EDGE_SLOTS.len();

// Position of each LED of a zone in the colour buffer, from OpenRGB's
// `matrix_*_lut` tables. The first two tables index the 126-slot key
// buffer, the last two the 46-slot edge buffer.

const TKL_SLOTS: [u8; 87] = [
    0, 1, 2, 3, 4, 5, 10, 14, 9, 19, 11, 12, 22, 23, 18, 28, 20, 21, 31, 27, 37, 29, 30, 40, 36,
    46, 38, 39, 49, 55, 45, 64, 47, 48, 58, 41, 54, 73, 56, 57, 63, 82, 65, 66, 67, 72, 91, 74, 75,
    76, 83, 84, 85, 81, 100, 92, 93, 94, 68, 90, 109, 101, 102, 103, 77, 99, 87, 110, 121, 86, 108,
    119, 120, 95, 117, 96, 88, 104, 114, 105, 97, 124, 113, 123, 115, 106, 122,
];

const NUMPAD_SLOTS: [u8; 17] = [
    6, 61, 51, 34, 78, 24, 69, 52, 42, 15, 70, 60, 43, 79, 16, 7, 33,
];

const EDGE_SLOTS: [u8; 32] = [
    16, 17, 18, 19, 13, 20, 14, 21, 15, 22, 7, 23, 6, 24, 5, 25, 4, 26, 3, 27, 2, 28, 1, 29, 0, 30,
    45, 12, 9, 8, 10, 11,
];

const NUMPAD_EDGE_SLOTS: [u8; 14] = [31, 32, 33, 34, 44, 35, 43, 36, 42, 37, 41, 40, 39, 38];

const SLOT_NAMES: [&str; 126] = [
    "Escape",
    "`",
    "Tab",
    "Caps Lock",
    "Left Shift",
    "Left Control",
    "Num Lock",
    "Number Pad +",
    "",
    "F1",
    "1",
    "Q",
    "A",
    "",
    "Left Windows",
    "Number Pad *",
    "Number Pad -",
    "",
    "F2",
    "2",
    "W",
    "S",
    "Z",
    "Left Alt",
    "Number Pad /",
    "",
    "",
    "F3",
    "3",
    "E",
    "D",
    "X",
    "",
    "Number Pad Enter",
    "Number Pad 1",
    "",
    "F4",
    "4",
    "R",
    "F",
    "C",
    "Space",
    "Number Pad 2",
    "Number Pad 3",
    "",
    "F5",
    "5",
    "T",
    "G",
    "V",
    "",
    "Number Pad 4",
    "Number Pad 5",
    "",
    "F6",
    "6",
    "Y",
    "H",
    "B",
    "",
    "Number Pad 6",
    "Number Pad 7",
    "",
    "F7",
    "7",
    "U",
    "J",
    "N",
    "Right Alt",
    "Number Pad 8",
    "Number Pad 9",
    "",
    "F8",
    "8",
    "I",
    "K",
    "M",
    "Right Windows",
    "Number Pad 0",
    "Number Pad .",
    "",
    "F9",
    "9",
    "O",
    "L",
    ",",
    "Right Fn",
    "Backspace",
    "Delete",
    "",
    "F10",
    "0",
    "P",
    ";",
    ".",
    "Right Control",
    "Insert",
    "End",
    "",
    "F11",
    "-",
    "[",
    "'",
    "/",
    "Left Arrow",
    "Home",
    "Page Down",
    "",
    "F12",
    "=",
    "]",
    "",
    "",
    "Down Arrow",
    "Scroll Lock",
    "Page Up",
    "",
    "Print Screen",
    "",
    "\\ (ANSI)",
    "Enter",
    "Right Shift",
    "Right Arrow",
    "Pause/Break",
    "Up Arrow",
    "",
];

/// The LED names of all zones, in colour order.
pub fn led_names() -> Vec<String> {
    let keys = TKL_SLOTS
        .iter()
        .chain(NUMPAD_SLOTS.iter())
        .map(|&slot| SLOT_NAMES[usize::from(slot)].to_string());
    let edges = |zone: &str, count: usize| -> Vec<String> {
        (1..=count).map(|n| format!("{zone} {n}")).collect()
    };

    keys.chain(edges(ZONE_KEYBOARD_EDGE, EDGE_SLOTS.len()))
        .chain(edges(ZONE_NUMPAD_EDGE, NUMPAD_EDGE_SLOTS.len()))
        .collect()
}

/// Splits `colors` (zones concatenated) into the key and edge buffers.
fn colour_buffers(colors: &[Rgb]) -> ([u8; KEY_SLOTS * 3], [u8; EDGE_SLOTS_TOTAL * 3]) {
    let mut keys = [0u8; KEY_SLOTS * 3];
    let mut edges = [0u8; EDGE_SLOTS_TOTAL * 3];
    let tables: [(&[u8], bool); 4] = [
        (&TKL_SLOTS, false),
        (&NUMPAD_SLOTS, false),
        (&EDGE_SLOTS, true),
        (&NUMPAD_EDGE_SLOTS, true),
    ];
    let mut colors = colors.iter();

    for (table, edge) in tables {
        for &slot in table {
            let color = colors.next().copied().unwrap_or(Rgb::BLACK);
            let buffer: &mut [u8] = if edge { &mut edges } else { &mut keys };
            let at = usize::from(slot) * 3;
            buffer[at..at + 3].copy_from_slice(&[color.r, color.g, color.b]);
        }
    }

    (keys, edges)
}

fn base_report() -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];
    report[1] = CMD_SEND;
    report
}

fn select_mode_report(mode: u8) -> [u8; REPORT_LEN] {
    let mut report = base_report();
    report[2] = SUB_SELECT_MODE;
    report[5] = 0x01;
    report[6] = mode;
    report
}

/// The start of an effect packet: command, message type, speed and
/// brightness.
fn effect_report(message: u8, speed: u8, brightness: u8) -> [u8; REPORT_LEN] {
    let mut report = base_report();
    report[2] = SUB_COLOR_DATA;
    report[3] = message;
    report[5] = speed;
    report[6] = brightness;
    report
}

fn put_color(report: &mut [u8; REPORT_LEN], at: usize, color: Rgb) {
    report[at..at + 3].copy_from_slice(&[color.r, color.g, color.b]);
}

/// The "Off" packet (`SendOffCmd`).
fn off_report() -> [u8; REPORT_LEN] {
    let mut report = base_report();
    report[2] = SUB_COLOR_DATA;
    report[3] = MSG_OFF;
    report[5] = 0xFF;
    report[6] = 0x64;
    report[7..10].fill(0xFF);
    report
}

/// The "Static" packet (`SendColorStaticCmd`).
fn static_report(brightness: u8, color: Rgb) -> [u8; REPORT_LEN] {
    let mut report = base_report();
    report[2] = SUB_COLOR_DATA;
    report[3] = MSG_STATIC;
    report[5] = 0xFF;
    report[6] = brightness;
    report[8] = 0xFF;
    report[9] = 0xFF;
    put_color(&mut report, 0x0A, color);
    report
}

/// The colour part of the wave and tornado packets: a single colour or
/// the rainbow (`SendColorWaveCmd`, `SendColorTornadoCmd`).
fn wave_single(report: &mut [u8; REPORT_LEN], color: Rgb) {
    report[0x0A] = 0x01;
    report[0x0B] = 0x64;
    put_color(report, 0x0C, color);
    report[0x0F] = 0xFF;
}

fn wave_rainbow(report: &mut [u8; REPORT_LEN]) {
    report[0x07] = 0x02;
    report[0x09] = 0x02;
    report[0x0B] = 0xFF;
    report[0x0F] = 0xFF;
}

/// The "ColorWave" and "Rainbow Wave" packet.
fn wave_report(settings: &ModeSettings) -> [u8; REPORT_LEN] {
    let speed = WAVE_SPEEDS[speed_index(settings.speed)];
    let mut report = effect_report(MSG_COLOR_WAVE, speed, settings.brightness as u8);
    report[0x08] = direction_code(settings.direction, false);

    if settings.color_mode != ColorMode::ModeSpecific {
        wave_rainbow(&mut report);
    } else if settings.colors.len() >= 2 {
        let (first, second) = color_pair(&settings.colors);
        report[0x09] = 0x02;
        report[0x0A] = 0x04;
        report[0x0B] = 0x19;
        put_color(&mut report, 0x0C, first);
        report[0x0F] = 0x32;
        put_color(&mut report, 0x10, second);
        report[0x13] = 0x4B;
        put_color(&mut report, 0x14, first);
        report[0x17] = 0x64;
        put_color(&mut report, 0x18, second);
    } else {
        wave_single(&mut report, first_color(&settings.colors));
    }

    report
}

/// The "Tornado" packet.
fn tornado_report(settings: &ModeSettings) -> [u8; REPORT_LEN] {
    let speed = TORNADO_SPEEDS[speed_index(settings.speed)];
    let mut report = effect_report(MSG_TORNADO, speed, settings.brightness as u8);
    report[0x08] = direction_code(settings.direction, true);

    if settings.color_mode == ColorMode::ModeSpecific {
        wave_single(&mut report, first_color(&settings.colors));
    } else {
        wave_rainbow(&mut report);
    }

    report
}

/// The "Breathing" packet.
fn breathing_report(settings: &ModeSettings) -> [u8; REPORT_LEN] {
    let speed = BREATHING_SPEEDS[speed_index(settings.speed)];
    let mut report = effect_report(MSG_BREATHING, speed, settings.brightness as u8);
    report[0x08] = 0xFF;
    report[0x09] = 0xFF;

    if settings.color_mode != ColorMode::ModeSpecific {
        report[0x07] = 0x02;
    } else if settings.colors.len() >= 2 {
        let (first, second) = color_pair(&settings.colors);
        report[0x07] = 0x10;
        put_color(&mut report, 0x0A, first);
        put_color(&mut report, 0x0D, second);
    } else {
        put_color(&mut report, 0x0A, first_color(&settings.colors));
    }

    report
}

/// The "Matrix" and "Reactive" packets, which share their layout.
fn two_color_report(message: u8, speed: u8, settings: &ModeSettings) -> [u8; REPORT_LEN] {
    let (first, second) = color_pair(&settings.colors);
    let mut report = effect_report(message, speed, settings.brightness as u8);
    report[0x08] = 0xFF;
    report[0x09] = 0xFF;
    put_color(&mut report, 0x0A, first);
    put_color(&mut report, 0x13, second);
    report
}

/// Index into the speed tables (`speed` is already within 0-4).
fn speed_index(speed: u32) -> usize {
    (speed as usize).min(4)
}

/// The packet that opens a custom upload: everything 0xFF but the header.
fn start_report(brightness: u8) -> [u8; REPORT_LEN] {
    let mut report = [0xFF; REPORT_LEN];
    report[0] = 0x00;
    report[1] = CMD_SEND;
    report[2] = SUB_COLOR_DATA;
    report[3] = MSG_CUSTOM;
    report[4] = 0x00;
    report[6] = brightness;
    report
}

fn color_report(packet: u8, brightness: u8, payload: &[u8]) -> [u8; REPORT_LEN] {
    let mut report = base_report();
    report[2] = SUB_COLOR_DATA;
    report[4] = 0x01;
    report[5] = packet;
    report[6] = brightness;
    report[HEADER_LEN..HEADER_LEN + payload.len()].copy_from_slice(payload);
    report
}

fn edge_report(packet: u8, payload: &[u8]) -> [u8; REPORT_LEN] {
    let mut report = base_report();
    report[2] = SUB_EDGE_DATA;
    report[3] = MSG_CUSTOM;
    report[5] = packet;
    report[6] = 0xFF;
    report[HEADER_LEN..HEADER_LEN + payload.len()].copy_from_slice(payload);
    report
}

fn confirm_report(step: u8) -> [u8; REPORT_LEN] {
    let mut report = base_report();
    report[2] = SUB_CONFIRM;
    report[3] = step;
    report
}

type Step = ([u8; REPORT_LEN], Duration);

/// One complete upload of `data`: start, the data packets, three confirms.
fn upload(data: &[u8], brightness: u8, make: impl Fn(u8, &[u8]) -> [u8; REPORT_LEN]) -> Vec<Step> {
    let mut steps = vec![(start_report(brightness), START_DELAY)];
    let mut rest = data;
    let mut packet = 0u8;

    while !rest.is_empty() {
        if rest.len() >= PAYLOAD_LEN {
            steps.push((make(packet, &rest[..PAYLOAD_LEN]), PACKET_DELAY));
            packet += 1;
            rest = &rest[PAYLOAD_LEN..];
        } else {
            steps.push((make(packet, rest), PACKET_DELAY));
            break;
        }
    }

    steps.extend((0..3).map(|step| (confirm_report(step), CONFIRM_DELAY)));
    steps
}

/// Every report that shows `colors` at `brightness` (0-100), in the order
/// OpenRGB sends them for its Custom mode.
fn frame(colors: &[Rgb], brightness: u8) -> Vec<Step> {
    let (keys, edges) = colour_buffers(colors);

    let mut steps = upload(&keys, brightness, |packet, payload| {
        color_report(packet, brightness, payload)
    });
    steps.extend(upload(&edges, brightness, edge_report));
    steps
}

pub(super) struct Everest<P: Port> {
    info: DeviceInfo,
    port: P,
    /// The protocol index of the mode the keyboard was last switched to.
    selected: Option<u32>,
}

impl<P: Port> Everest<P> {
    pub(super) fn new(info: DeviceInfo, port: P) -> Everest<P> {
        Everest {
            info,
            port,
            selected: None,
        }
    }

    fn send(&mut self, report: &[u8], delay: Duration) -> Result<(), Error> {
        self.port
            .write(report)
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))?;
        self.port.pause(delay);
        Ok(())
    }

    /// Sends the select-mode packet unless the keyboard is already in
    /// `mode` (OpenRGB's `prv_mode`).
    fn select_mode(&mut self, mode: u32) -> Result<(), Error> {
        if self.selected != Some(mode) {
            self.send(&select_mode_report(mode as u8), MODE_SELECT_DELAY)?;
            self.selected = Some(mode);
        }
        Ok(())
    }

    /// One complete upload of the per-LED colours.
    fn show(&mut self, colors: &[Rgb], brightness: u8) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        self.select_mode(MODE_CUSTOM)?;

        for (report, delay) in frame(colors, brightness) {
            self.send(&report, delay)?;
        }

        Ok(())
    }
}

/// OpenRGB's mode list of the Everest, in its order.
fn mode_list() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Direct", MODE_CUSTOM).with_per_led_colors(),
        ModeInfo::new("Custom", MODE_CUSTOM)
            .with_brightness(0, 100, 100)
            .with_per_led_colors(),
        RANGES.off(MODE_OFF),
        RANGES.static_mode(MODE_STATIC),
        RANGES.rainbow_wave(MODE_COLOR_WAVE),
        RANGES.color_wave(MODE_COLOR_WAVE),
        RANGES.tornado(MODE_TORNADO),
        RANGES.breathing(MODE_BREATHING),
        RANGES.reactive(MODE_REACTIVE),
        RANGES.matrix(MODE_MATRIX),
    ]
}

impl<P: Port> Device for Everest<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.show(colors, BRIGHTNESS)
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
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        match mode.name.as_str() {
            "Direct" => return self.set_colors(colors),
            "Custom" => return self.show(colors, settings.brightness as u8),
            _ => {}
        }

        self.select_mode(mode.value)?;

        let report = match mode.value {
            MODE_OFF => off_report(),
            MODE_STATIC => static_report(settings.brightness as u8, first_color(&settings.colors)),
            MODE_COLOR_WAVE => wave_report(settings),
            MODE_TORNADO => tornado_report(settings),
            MODE_BREATHING => breathing_report(settings),
            MODE_MATRIX => two_color_report(
                MSG_MATRIX,
                MATRIX_SPEEDS[speed_index(settings.speed)],
                settings,
            ),
            MODE_REACTIVE => two_color_report(
                MSG_REACTIVE,
                REACTIVE_SPEEDS[speed_index(settings.speed)],
                settings,
            ),
            _ => return Err(Error::unsupported(format!("mode {}", mode.name))),
        };

        self.send(&report, MODE_DELAY)
    }
}

#[cfg(test)]
mod tests {
    use super::super::port::fake::{FakePort, Kind};
    use super::*;
    use crate::device::{DeviceKind, ZoneInfo};

    fn info() -> DeviceInfo {
        DeviceInfo {
            id: "hid:3282:0001:test".to_string(),
            name: "Everest".to_string(),
            vendor: "Mountain".to_string(),
            kind: DeviceKind::Keyboard,
            location: "HID: /dev/hidraw0".to_string(),
            driver: "mountain_keyboard".to_string(),
            zones: ZONE_LEDS
                .iter()
                .map(|&(name, count)| ZoneInfo::fixed(name, count))
                .collect(),
        }
    }

    #[test]
    fn tables_have_openrgb_sizes() {
        assert_eq!(TKL_SLOTS.len(), 87);
        assert_eq!(NUMPAD_SLOTS.len(), 17);
        assert_eq!(EDGE_SLOTS.len(), 32);
        assert_eq!(NUMPAD_EDGE_SLOTS.len(), 14);
        assert_eq!(LED_COUNT, 150);
        assert_eq!(led_names().len(), LED_COUNT);
    }

    #[test]
    fn slots_are_unique_and_in_range() {
        let mut keys: Vec<u8> = TKL_SLOTS.iter().chain(&NUMPAD_SLOTS).copied().collect();
        keys.sort_unstable();
        keys.dedup();
        assert_eq!(keys.len(), TKL_SLOTS.len() + NUMPAD_SLOTS.len());
        assert!(keys.iter().all(|&slot| usize::from(slot) < KEY_SLOTS));

        let mut edges: Vec<u8> = EDGE_SLOTS
            .iter()
            .chain(&NUMPAD_EDGE_SLOTS)
            .copied()
            .collect();
        edges.sort_unstable();
        // All 46 edge slots are used exactly once
        assert_eq!(edges, (0..46).collect::<Vec<u8>>());
    }

    #[test]
    fn every_key_led_has_a_name() {
        let names = led_names();
        assert!(names[..TKL_SLOTS.len() + NUMPAD_SLOTS.len()]
            .iter()
            .all(|name| !name.is_empty()));
        assert_eq!(names[0], "Escape");
        assert_eq!(names[TKL_SLOTS.len()], "Num Lock");
        assert_eq!(
            names[TKL_SLOTS.len() + NUMPAD_SLOTS.len()],
            "Keyboard Edge 1"
        );
        assert_eq!(names[LED_COUNT - 1], "Numpad Edge 14");
    }

    #[test]
    fn select_mode_packet() {
        let report = select_mode_report(MODE_CUSTOM as u8);
        assert_eq!(report.len(), 65);
        assert_eq!(&report[..8], &[0, 0x14, 0x00, 0, 0, 0x01, 0x06, 0]);
        assert!(report[8..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn start_packet_is_ff_with_header() {
        let report = start_report(100);
        assert_eq!(&report[..8], &[0, 0x14, 0x2C, 0x0A, 0, 0xFF, 100, 0xFF]);
        assert!(report[8..].iter().all(|&byte| byte == 0xFF));
    }

    #[test]
    fn colour_packet_layout() {
        let payload = [1u8, 2, 3];
        let report = color_report(4, 100, &payload);
        assert_eq!(&report[..8], &[0, 0x14, 0x2C, 0, 0x01, 4, 100, 0]);
        assert_eq!(&report[8..11], &payload);
        assert!(report[11..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn edge_packet_layout() {
        let report = edge_report(2, &[9, 8, 7]);
        assert_eq!(&report[..8], &[0, 0x14, 0x2D, 0x0A, 0, 2, 0xFF, 0]);
        assert_eq!(&report[8..11], &[9, 8, 7]);
    }

    #[test]
    fn confirm_packets() {
        for step in 0..3 {
            let report = confirm_report(step);
            assert_eq!(&report[..5], &[0, 0x14, 0xA0, step, 0]);
        }
    }

    #[test]
    fn frame_has_the_openrgb_packet_counts() {
        let steps = frame(&vec![Rgb::BLACK; LED_COUNT], BRIGHTNESS);

        // Keys: start + ceil(378 / 57) = 7 packets + 3 confirms;
        // edges: start + ceil(138 / 57) = 3 packets + 3 confirms
        assert_eq!(steps.len(), (1 + 7 + 3) + (1 + 3 + 3));

        let packets: Vec<u8> = steps[1..8].iter().map(|(report, _)| report[5]).collect();
        assert_eq!(packets, [0, 1, 2, 3, 4, 5, 6]);

        let edge_packets: Vec<u8> = steps[12..15].iter().map(|(report, _)| report[5]).collect();
        assert_eq!(edge_packets, [0, 1, 2]);

        assert!(steps.iter().all(|(report, _)| report[0] == 0));
    }

    #[test]
    fn colours_land_in_their_slots() {
        let mut colors = vec![Rgb::BLACK; LED_COUNT];
        colors[0] = Rgb::new(0x11, 0x22, 0x33); // Escape, slot 0
        colors[TKL_SLOTS.len()] = Rgb::new(0x44, 0x55, 0x66); // Num Lock, slot 6
        let edge_start = TKL_SLOTS.len() + NUMPAD_SLOTS.len();
        colors[edge_start] = Rgb::new(0x77, 0x88, 0x99); // edge slot 16
        colors[LED_COUNT - 1] = Rgb::new(0xAA, 0xBB, 0xCC); // numpad edge slot 38

        let (keys, edges) = colour_buffers(&colors);
        assert_eq!(&keys[0..3], &[0x11, 0x22, 0x33]);
        assert_eq!(&keys[18..21], &[0x44, 0x55, 0x66]);
        assert_eq!(&edges[48..51], &[0x77, 0x88, 0x99]);
        assert_eq!(&edges[114..117], &[0xAA, 0xBB, 0xCC]);

        // Escape is the first payload byte of the first colour packet
        let steps = frame(&colors, BRIGHTNESS);
        assert_eq!(&steps[1].0[8..11], &[0x11, 0x22, 0x33]);
    }

    #[test]
    fn last_packet_is_padded_with_zeroes() {
        let steps = frame(&vec![Rgb::WHITE; LED_COUNT], BRIGHTNESS);
        // 378 = 6 * 57 + 36: the seventh packet carries 36 bytes
        let last = &steps[7].0;
        assert!(last[8 + 36..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn set_colors_selects_the_mode_once() {
        let (port, log) = FakePort::new();
        let mut device = Everest::new(info(), port);
        let colors = vec![Rgb::new(1, 2, 3); LED_COUNT];

        device.set_colors(&colors).unwrap();
        let first = log.lock().unwrap().len();
        device.set_colors(&colors).unwrap();
        let second = log.lock().unwrap().len() - first;

        assert_eq!(first, second + 1);
        let entries = log.lock().unwrap();
        assert!(entries.iter().all(|(kind, _)| *kind == Kind::Output));
        assert_eq!(&entries[0].1[..7], &[0, 0x14, 0x00, 0, 0, 0x01, 0x06]);
    }

    #[test]
    fn no_save_command_is_ever_sent() {
        let (port, log) = FakePort::new();
        let mut device = Everest::new(info(), port);
        device.set_colors(&vec![Rgb::WHITE; LED_COUNT]).unwrap();

        let entries = log.lock().unwrap();
        assert!(entries.iter().all(|(_, report)| report[1] != 0x13));
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = vec![Rgb::new(1, 2, 3); LED_COUNT];
        let (port, fresh_log) = FakePort::new();
        Everest::new(info(), port).set_colors(&colors).unwrap();
        let fresh = fresh_log.lock().unwrap().clone();

        for index in 2..mode_list().len() {
            let (port, log) = FakePort::new();
            let mut device = Everest::new(info(), port);
            let modes = device.modes();

            device
                .set_mode(index, &modes[index].defaults, &colors)
                .unwrap();
            log.lock().unwrap().clear();

            // Back to the custom mode with its colours, as on a fresh
            // instance: select-mode packet first, then the upload
            device.set_colors(&colors).unwrap();
            assert_eq!(*log.lock().unwrap(), fresh, "after {}", modes[index].name);
        }
    }

    #[test]
    fn rejects_wrong_colour_count() {
        let (port, log) = FakePort::new();
        let mut device = Everest::new(info(), port);

        assert!(device.set_colors(&[Rgb::WHITE; 3]).is_err());
        assert!(log.lock().unwrap().is_empty());
    }

    #[test]
    fn write_errors_are_reported() {
        let (mut port, _log) = FakePort::new();
        port.fail = true;
        let mut device = Everest::new(info(), port);

        assert!(device.set_colors(&vec![Rgb::WHITE; LED_COUNT]).is_err());
    }

    // Lighting modes

    use crate::mode::{check_modes, find_mode, Direction, ModeChoice};

    fn run_mode(name: &str, choice: impl FnOnce(ModeChoice) -> ModeChoice) -> Vec<(Kind, Vec<u8>)> {
        let (port, log) = FakePort::new();
        let mut device = Everest::new(info(), port);
        let modes = device.modes();
        let index = find_mode(&modes, name).unwrap();
        let settings = modes[index].settings(&choice(ModeChoice::new(name)));

        device
            .set_mode(index, &settings, &vec![Rgb::BLACK; LED_COUNT])
            .unwrap();

        let entries = log.lock().unwrap().clone();
        entries
    }

    const RED: Rgb = Rgb::new(0xAA, 0x11, 0x22);
    const BLUE: Rgb = Rgb::new(0x33, 0x44, 0xBB);

    #[test]
    fn mode_list_matches_openrgb() {
        let (port, _log) = FakePort::new();
        let device = Everest::new(info(), port);
        let modes = device.modes();

        assert!(check_modes(&modes).is_empty());
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "Custom",
                "Off",
                "Static",
                "Rainbow Wave",
                "ColorWave",
                "Tornado",
                "Breathing",
                "Reactive",
                "Matrix"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [6, 6, 8, 0, 1, 1, 2, 3, 4, 5]);

        // Nothing is flagged as saving by itself
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
        assert!(!modes[0].has_brightness() && modes[1].has_brightness());
        assert_eq!(modes[4].defaults.speed, 3);
        assert_eq!(modes[5].defaults.colors, [Rgb::BLACK; 2]);
        assert!(device.zone_modes(0).is_empty());
    }

    #[test]
    fn off_selects_mode_8_then_sends_the_off_packet() {
        let entries = run_mode("Off", |choice| choice);

        assert_eq!(entries.len(), 2);
        assert_eq!(&entries[0].1[..7], &[0, 0x14, 0x00, 0, 0, 0x01, 0x08]);
        assert_eq!(
            &entries[1].1[..11],
            &[0, 0x14, 0x2C, 0x0C, 0, 0xFF, 0x64, 0xFF, 0xFF, 0xFF, 0]
        );
    }

    #[test]
    fn static_packet() {
        let entries = run_mode("Static", |choice| ModeChoice {
            brightness: Some(60),
            colors: Some(vec![RED]),
            ..choice
        });

        assert_eq!(&entries[0].1[..7], &[0, 0x14, 0x00, 0, 0, 0x01, 0x00]);
        assert_eq!(
            &entries[1].1[..14],
            &[0, 0x14, 0x2C, 0x00, 0, 0xFF, 60, 0, 0xFF, 0xFF, 0xAA, 0x11, 0x22, 0]
        );
        assert!(entries[1].1[14..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn color_wave_with_two_colours() {
        let entries = run_mode("ColorWave", |choice| ModeChoice {
            speed: Some(1),
            brightness: Some(80),
            direction: Some(Direction::Down),
            colors: Some(vec![RED, BLUE]),
            ..choice
        });

        assert_eq!(&entries[0].1[..7], &[0, 0x14, 0x00, 0, 0, 0x01, 0x01]);
        let packet = &entries[1].1;
        assert_eq!(&packet[..9], &[0, 0x14, 0x2C, 0x04, 0, 9, 80, 0, 0x02]);
        assert_eq!(
            &packet[9..0x1B],
            &[
                0x02, 0x04, 0x19, 0xAA, 0x11, 0x22, 0x32, 0x33, 0x44, 0xBB, 0x4B, 0xAA, 0x11, 0x22,
                0x64, 0x33, 0x44, 0xBB
            ]
        );
    }

    #[test]
    fn color_wave_with_one_colour() {
        let entries = run_mode("ColorWave", |choice| ModeChoice {
            direction: Some(Direction::Right),
            colors: Some(vec![RED]),
            ..choice
        });

        // Speed step 3 of the wave table is 7, direction right is 0
        assert_eq!(
            &entries[1].1[..0x10],
            &[0, 0x14, 0x2C, 0x04, 0, 7, 100, 0, 0x00, 0x00, 0x01, 0x64, 0xAA, 0x11, 0x22, 0xFF]
        );
    }

    #[test]
    fn rainbow_wave_packet() {
        let entries = run_mode("Rainbow Wave", |choice| ModeChoice {
            speed: Some(0),
            direction: Some(Direction::Up),
            ..choice
        });

        assert_eq!(
            &entries[1].1[..0x10],
            &[0, 0x14, 0x2C, 0x04, 0, 10, 100, 0x02, 0x06, 0x02, 0, 0xFF, 0, 0, 0, 0xFF]
        );
    }

    #[test]
    fn tornado_turns_and_has_random_colours() {
        let single = run_mode("Tornado", |choice| ModeChoice {
            speed: Some(4),
            direction: Some(Direction::Right),
            colors: Some(vec![BLUE]),
            ..choice
        });
        assert_eq!(&single[0].1[..7], &[0, 0x14, 0x00, 0, 0, 0x01, 0x02]);
        assert_eq!(
            &single[1].1[..0x10],
            &[0, 0x14, 0x2C, 0x07, 0, 6, 100, 0, 0x09, 0, 0x01, 0x64, 0x33, 0x44, 0xBB, 0xFF]
        );

        let random = run_mode("Tornado", |choice| ModeChoice {
            color_mode: Some(ColorMode::Random),
            ..choice
        });
        // Left turns anticlockwise
        assert_eq!(
            &random[1].1[..0x10],
            &[0, 0x14, 0x2C, 0x07, 0, 7, 100, 0x02, 0x0A, 0x02, 0, 0xFF, 0, 0, 0, 0xFF]
        );
    }

    #[test]
    fn breathing_packets() {
        let dual = run_mode("Breathing", |choice| ModeChoice {
            speed: Some(2),
            colors: Some(vec![RED, BLUE]),
            ..choice
        });
        assert_eq!(&dual[0].1[..7], &[0, 0x14, 0x00, 0, 0, 0x01, 0x03]);
        assert_eq!(
            &dual[1].1[..0x10],
            &[
                0, 0x14, 0x2C, 0x01, 0, 3, 100, 0x10, 0xFF, 0xFF, 0xAA, 0x11, 0x22, 0x33, 0x44,
                0xBB
            ]
        );

        let random = run_mode("Breathing", |choice| ModeChoice {
            speed: Some(4),
            color_mode: Some(ColorMode::Random),
            ..choice
        });
        assert_eq!(
            &random[1].1[..0x0B],
            &[0, 0x14, 0x2C, 0x01, 0, 0, 100, 0x02, 0xFF, 0xFF, 0]
        );
    }

    #[test]
    fn matrix_and_reactive_packets() {
        let matrix = run_mode("Matrix", |choice| ModeChoice {
            speed: Some(1),
            brightness: Some(10),
            colors: Some(vec![RED, BLUE]),
            ..choice
        });
        assert_eq!(&matrix[0].1[..7], &[0, 0x14, 0x00, 0, 0, 0x01, 0x05]);
        let packet = &matrix[1].1;
        assert_eq!(
            &packet[..0x0D],
            &[0, 0x14, 0x2C, 0x09, 0, 15, 10, 0, 0xFF, 0xFF, 0xAA, 0x11, 0x22]
        );
        // The second colour sits at offset 0x13
        assert_eq!(&packet[0x13..0x16], &[0x33, 0x44, 0xBB]);

        let reactive = run_mode("Reactive", |choice| ModeChoice {
            speed: Some(3),
            colors: Some(vec![RED, BLUE]),
            ..choice
        });
        assert_eq!(&reactive[0].1[..7], &[0, 0x14, 0x00, 0, 0, 0x01, 0x04]);
        assert_eq!(&reactive[1].1[3..7], &[0x03, 0, 1, 100]);
    }

    #[test]
    fn custom_uploads_the_colours_with_its_own_brightness() {
        let (port, log) = FakePort::new();
        let mut device = Everest::new(info(), port);
        let modes = device.modes();
        let settings = modes[1].settings(&ModeChoice {
            brightness: Some(35),
            ..ModeChoice::new("Custom")
        });

        device
            .set_mode(1, &settings, &vec![RED; LED_COUNT])
            .unwrap();

        let entries = log.lock().unwrap();
        assert_eq!(&entries[0].1[..7], &[0, 0x14, 0x00, 0, 0, 0x01, 0x06]);
        // Start packet and colour packets carry the brightness, the edge
        // packets 0xFF
        assert_eq!(
            &entries[1].1[..8],
            &[0, 0x14, 0x2C, 0x0A, 0, 0xFF, 35, 0xFF]
        );
        assert_eq!(&entries[2].1[..8], &[0, 0x14, 0x2C, 0, 0x01, 0, 35, 0]);
        assert_eq!(entries.len(), 1 + 11 + 7);
    }

    #[test]
    fn direct_is_what_set_colors_does() {
        let colors = vec![RED; LED_COUNT];

        let (port, direct_log) = FakePort::new();
        let mut direct = Everest::new(info(), port);
        let settings = direct.modes()[0].defaults.clone();
        direct.set_mode(0, &settings, &colors).unwrap();

        let (port, colors_log) = FakePort::new();
        Everest::new(info(), port).set_colors(&colors).unwrap();

        assert_eq!(*direct_log.lock().unwrap(), *colors_log.lock().unwrap());
    }

    #[test]
    fn a_mode_is_selected_once_and_colours_switch_back() {
        let (port, log) = FakePort::new();
        let mut device = Everest::new(info(), port);
        let modes = device.modes();
        let static_settings = modes[3].defaults.clone();

        device.set_mode(3, &static_settings, &[]).unwrap();
        device.set_mode(3, &static_settings, &[]).unwrap();
        // Select once, then the packet twice
        assert_eq!(log.lock().unwrap().len(), 3);

        device.set_colors(&vec![RED; LED_COUNT]).unwrap();
        let entries = log.lock().unwrap();
        assert_eq!(&entries[3].1[..7], &[0, 0x14, 0x00, 0, 0, 0x01, 0x06]);
    }

    #[test]
    fn modes_never_send_the_save_command() {
        let (port, log) = FakePort::new();
        let mut device = Everest::new(info(), port);
        let colors = vec![RED; LED_COUNT];

        for (index, mode) in device.modes().iter().enumerate() {
            device.set_mode(index, &mode.defaults, &colors).unwrap();
        }

        assert!(log
            .lock()
            .unwrap()
            .iter()
            .all(|(_, report)| report[1] == 0x14));
    }

    #[test]
    fn unknown_modes_and_wrong_colour_counts_are_errors() {
        let (port, log) = FakePort::new();
        let mut device = Everest::new(info(), port);
        let settings = device.modes()[1].defaults.clone();

        assert!(device.set_mode(10, &settings, &[]).is_err());
        assert!(device.set_mode(1, &settings, &[Rgb::WHITE]).is_err());
        assert!(log.lock().unwrap().is_empty());
    }
}
