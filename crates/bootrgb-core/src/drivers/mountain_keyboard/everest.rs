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
//! Not ported: the scroll-wheel selector LED. OpenRGB only transfers its
//! colour while saving (a read-modify-write of the keyboard's stored
//! configuration block), which this tool must not do. The hardware effect
//! modes (Static, Rainbow Wave, Tornado, Breathing, Reactive, Matrix, Off)
//! are not offered either: colours are always applied per LED.

use std::time::Duration;

use super::port::{Port, REPORT_LEN};
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;

const HEADER_LEN: usize = 8;
const PAYLOAD_LEN: usize = REPORT_LEN - HEADER_LEN;

const CMD_SEND: u8 = 0x14;
const SUB_SELECT_MODE: u8 = 0x00;
const SUB_COLOR_DATA: u8 = 0x2C;
const SUB_EDGE_DATA: u8 = 0x2D;
const SUB_CONFIRM: u8 = 0xA0;
/// Message type of the custom (per-LED) mode in the start packet.
const MSG_CUSTOM: u8 = 0x0A;
/// Index of the custom mode for the select-mode packet.
const MODE_CUSTOM: u8 = 0x06;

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
fn upload(data: &[u8], make: impl Fn(u8, &[u8]) -> [u8; REPORT_LEN]) -> Vec<Step> {
    let mut steps = vec![(start_report(BRIGHTNESS), START_DELAY)];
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

/// Every report that shows `colors`, in the order OpenRGB sends them for
/// its Custom mode.
fn frame(colors: &[Rgb]) -> Vec<Step> {
    let (keys, edges) = colour_buffers(colors);

    let mut steps = upload(&keys, |packet, payload| {
        color_report(packet, BRIGHTNESS, payload)
    });
    steps.extend(upload(&edges, edge_report));
    steps
}

pub(super) struct Everest<P: Port> {
    info: DeviceInfo,
    port: P,
    mode_selected: bool,
}

impl<P: Port> Everest<P> {
    pub(super) fn new(info: DeviceInfo, port: P) -> Everest<P> {
        Everest {
            info,
            port,
            mode_selected: false,
        }
    }

    fn send(&mut self, report: &[u8], delay: Duration) -> Result<(), Error> {
        self.port
            .write(report)
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))?;
        self.port.pause(delay);
        Ok(())
    }
}

impl<P: Port> Device for Everest<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        if !self.mode_selected {
            self.send(&select_mode_report(MODE_CUSTOM), MODE_SELECT_DELAY)?;
            self.mode_selected = true;
        }

        for (report, delay) in frame(colors) {
            self.send(&report, delay)?;
        }

        Ok(())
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
        let report = select_mode_report(MODE_CUSTOM);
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
        let steps = frame(&vec![Rgb::BLACK; LED_COUNT]);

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
        let steps = frame(&colors);
        assert_eq!(&steps[1].0[8..11], &[0x11, 0x22, 0x33]);
    }

    #[test]
    fn last_packet_is_padded_with_zeroes() {
        let steps = frame(&vec![Rgb::WHITE; LED_COUNT]);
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
}
