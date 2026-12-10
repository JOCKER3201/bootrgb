// SPDX-License-Identifier: GPL-2.0-only AND BSD-3-Clause
//
//! HID LampArray devices (HID Usage Page 0x59, "Lighting and Illumination"),
//! the standard lighting interface of keyboards, mice and other peripherals;
//! port of OpenRGB's `HIDLampArrayController` (GPL-2.0-only, so this file is
//! GPL-2.0-only too; OpenRGB takes the report descriptor walk from hidapi,
//! whose notice is kept above `item_size`,
//! https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection (OpenRGB `REGISTER_HID_DETECTOR_PU_ONLY`): every hidraw node
//! with the usage pair page 0x59, usage 0x01 (LampArray), whatever the
//! vendor. For each node:
//!
//! 1. The report descriptor (read from the node's sysfs `report_descriptor`)
//!    is walked like OpenRGB does to find the report ids of the six LampArray
//!    reports: attributes (usage 0x02), attributes request (0x20),
//!    attributes response (0x22), multi update (0x50), range update (0x60)
//!    and control (0x70). A node that lacks one is skipped.
//! 2. Feature report "LampArrayAttributes" is read (lamp count, kind).
//! 3. A device with no lamps is skipped.
//! 4. Feature report "LampAttributesRequest" for lamp 0 is sent. This is a
//!    request for data, it changes no lighting state, and per the HID
//!    specification it makes the device send its lamp descriptions one after
//!    the other. It is also done in a dry run.
//! 5. Feature report "LampAttributesResponse" is read once per lamp; the
//!    lamp's key (a HID keyboard usage) names the LED.
//!
//! OpenRGB ignores failed feature reports; here a failing read ends the
//! detection of that node (logged) instead of inventing lamps from zeroes.
//!
//! The device is one zone named after the LampArray kind (keyboard, mouse,
//! ...) with one LED per lamp. [`LampArrayDevice::led_names`] gives the LED
//! names OpenRGB shows ("Key: A", ...); the device model has no place for
//! them yet.
//!
//! Colour update, as OpenRGB's Direct mode: the LampArrayControl report
//! with AutonomousMode = 0 (the host takes over; this lasts until the device
//! is powered off or put back to autonomous mode), then LampMultiUpdate
//! reports of up to eight lamps each (lamp ids are the LED indices, colours
//! `r g b 255`, the last report carries the "update complete" flag). No
//! pacing is added (OpenRGB does not honour `MinUpdateInterval` either).
//! Nothing is stored in the device.
//!
//! Lighting modes (`RGBController_HIDLampArray`): the two modes of OpenRGB,
//! the same for every device and in its order. "Direct" (value 0, per-LED
//! colours) is the colour update above (`DeviceUpdateMode` sends the control
//! report with AutonomousMode = 0, then the lamp updates follow). "Autonomous"
//! (value 1, no parameters) sends the control report with AutonomousMode = 1,
//! which hands the lamps back to the device's own effects; the LampArray
//! specification keeps this state only while the device is powered, nothing
//! is written to flash. Neither mode has OpenRGB's save flags.

use std::collections::BTreeMap;
use std::fs;
use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const PAGE_LAMP_ARRAY: u16 = 0x59;
const USAGE_LAMP_ARRAY: u16 = 0x01;

/// Usages of the six reports under the LampArray page.
const USAGE_ATTRIBUTES: u32 = 0x02;
const USAGE_ATTRIBUTES_REQUEST: u32 = 0x20;
const USAGE_ATTRIBUTES_RESPONSE: u32 = 0x22;
const USAGE_MULTI_UPDATE: u32 = 0x50;
const USAGE_RANGE_UPDATE: u32 = 0x60;
const USAGE_CONTROL: u32 = 0x70;

/// `LampArrayAttributes`: u16 count, five u32 (width, height, depth, kind,
/// minimum update interval).
const ARRAY_ATTRIBUTES_LEN: usize = 22;
const ARRAY_KIND_OFFSET: usize = 14;
/// `LampAttributes`: u16 id, five u32, four level counts, programmable, key.
const LAMP_ATTRIBUTES_LEN: usize = 28;
const LAMP_KEY_OFFSET: usize = LAMP_ATTRIBUTES_LEN - 1;
/// OpenRGB reads lamp responses into a 65-byte buffer.
const LAMP_RESPONSE_BUFFER: usize = 65;

const MODE_DIRECT: u32 = 0;
const MODE_AUTONOMOUS: u32 = 1;

/// Lamps per `LampMultiUpdate` report.
const LAMPS_PER_UPDATE: usize = 8;
const MULTI_UPDATE_LEN: usize = 1 + 2 + 2 * LAMPS_PER_UPDATE + 4 * LAMPS_PER_UPDATE;
const UPDATE_COMPLETE: u8 = 1;
const INTENSITY: u8 = 255;

/// Report ids found in the report descriptor (0 = missing).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct ReportIds {
    attributes: u8,
    attributes_request: u8,
    attributes_response: u8,
    multi_update: u8,
    range_update: u8,
    control: u8,
}

impl ReportIds {
    fn complete(&self) -> bool {
        self.attributes != 0
            && self.attributes_request != 0
            && self.attributes_response != 0
            && self.multi_update != 0
            && self.range_update != 0
            && self.control != 0
    }
}

// `item_size` and `item_value` are ports of two utility functions that
// OpenRGB's `hid_util.h` takes from hidapi, used here under hidapi's
// BSD-style licence (BSD-3-Clause, full text in NOTICE). The notice of
// that file, kept as it is:
//
//  HIDAPI - Multi-Platform library for
//  communication with HID devices.
//
//  Alan Ott
//  Signal 11 Software
//
//  libusb/hidapi Team
//
//  Copyright 2022, All Rights Reserved.
//
//  At the discretion of the user of this library,
//  this software may be licensed under the terms of the
//  GNU General Public License v3, a BSD-Style license, or the
//  original HIDAPI license as outlined in the LICENSE.txt,
//  LICENSE-gpl3.txt, LICENSE-bsd.txt, and LICENSE-orig.txt
//  files located at the root of the source distribution.
//  These files may also be found in the public source
//  code repository located at:
//         https://github.com/libusb/hidapi .

/// Length of the item at `pos` as `(data length, key size)`, like hidapi's
/// `get_hid_item_size`. A long item cut off at the end of the descriptor is
/// decoded as a short item, as the original does.
fn item_size(descriptor: &[u8], pos: usize) -> (usize, usize) {
    let key = descriptor[pos];

    if key & 0xF0 == 0xF0 && pos + 1 < descriptor.len() {
        return (usize::from(descriptor[pos + 1]), 3);
    }

    match key & 0x03 {
        3 => (4, 1),
        size => (usize::from(size), 1),
    }
}

/// hidapi's `get_hid_report_bytes`: the little-endian data of the item at
/// `pos`, 0 when it does not fit or has an unusual length.
fn item_value(descriptor: &[u8], length: usize, pos: usize) -> u32 {
    if pos + length >= descriptor.len() {
        return 0;
    }

    match length {
        1 => u32::from(descriptor[pos + 1]),
        2 => u32::from(u16::from_le_bytes([
            descriptor[pos + 1],
            descriptor[pos + 2],
        ])),
        4 => u32::from_le_bytes([
            descriptor[pos + 1],
            descriptor[pos + 2],
            descriptor[pos + 3],
            descriptor[pos + 4],
        ]),
        _ => 0,
    }
}

/// OpenRGB's walk of the report descriptor: which report id belongs to
/// which LampArray usage. The usage page is kept in a byte, as in OpenRGB.
fn parse_report_ids(descriptor: &[u8]) -> ReportIds {
    let mut usage_to_report: BTreeMap<u32, u8> = BTreeMap::new();
    let mut collection_usage: u32 = 0;
    let mut usage: u32 = 0;
    let mut usage_page: u8 = 0;
    let mut report_id: u8 = 0;
    let mut pos = 0;

    while pos < descriptor.len() {
        let (data_len, key_size) = item_size(descriptor, pos);
        let key = descriptor[pos];

        match key {
            // Collection
            0xA1 => {
                collection_usage = usage;

                if u16::from(usage_page) == PAGE_LAMP_ARRAY && report_id != 0 {
                    usage_to_report.insert(collection_usage, report_id);
                }
            }
            // End Collection
            0xC0 => {
                collection_usage = 0;
                report_id = 0;
            }
            _ => {}
        }

        match key & 0xFC {
            // Usage Page
            0x04 => usage_page = item_value(descriptor, data_len, pos) as u8,
            // Usage; a 4-byte usage carries its own page
            0x08 => {
                usage = item_value(descriptor, data_len, pos);

                if data_len == 4 {
                    let page = usage >> 16;
                    usage &= 0x0000_FFFF;

                    if page == u32::from(PAGE_LAMP_ARRAY) && report_id != 0 {
                        usage_to_report.insert(usage, report_id);
                    }
                }
            }
            // Report ID
            0x84 => {
                report_id = item_value(descriptor, data_len, pos) as u8;

                if u16::from(usage_page) == PAGE_LAMP_ARRAY && collection_usage != 0 {
                    usage_to_report.insert(collection_usage, report_id);
                }
            }
            _ => {}
        }

        pos += data_len + key_size;
    }

    let mut ids = ReportIds::default();

    for (usage, id) in usage_to_report {
        match usage {
            USAGE_ATTRIBUTES => ids.attributes = id,
            USAGE_ATTRIBUTES_REQUEST => ids.attributes_request = id,
            USAGE_ATTRIBUTES_RESPONSE => ids.attributes_response = id,
            USAGE_MULTI_UPDATE => ids.multi_update = id,
            USAGE_RANGE_UPDATE => ids.range_update = id,
            USAGE_CONTROL => ids.control = id,
            _ => {}
        }
    }

    ids
}

/// The feature reports the driver needs, so detection and writes can be
/// tested without hardware.
trait Port {
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize>;
}

impl Port for HidDevice {
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }

    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
        self.send_feature_report(data)
    }
}

/// What the LampArrayAttributes report says about the device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ArrayAttributes {
    lamp_count: u16,
    kind: u32,
}

/// Parses the report without its id byte (a short report reads as zeroes).
fn parse_array_attributes(report: &[u8]) -> ArrayAttributes {
    let mut padded = [0u8; ARRAY_ATTRIBUTES_LEN];
    let length = report.len().min(ARRAY_ATTRIBUTES_LEN);
    padded[..length].copy_from_slice(&report[..length]);

    ArrayAttributes {
        lamp_count: u16::from_le_bytes([padded[0], padded[1]]),
        kind: u32::from_le_bytes([
            padded[ARRAY_KIND_OFFSET],
            padded[ARRAY_KIND_OFFSET + 1],
            padded[ARRAY_KIND_OFFSET + 2],
            padded[ARRAY_KIND_OFFSET + 3],
        ]),
    }
}

/// OpenRGB `GetLampArrayAttributesReport`, `SetLampAttributesRequestReport`
/// and `GetLampAttributesResponseReport` in one: the attributes and the key
/// of every lamp.
fn read_lamps(port: &mut dyn Port, ids: &ReportIds) -> io::Result<(ArrayAttributes, Vec<u8>)> {
    let mut report = [0u8; 1 + ARRAY_ATTRIBUTES_LEN];
    report[0] = ids.attributes;
    port.get_feature(&mut report)?;
    let attributes = parse_array_attributes(&report[1..]);

    if attributes.lamp_count == 0 {
        return Ok((attributes, Vec::new()));
    }

    // Ask for lamp 0; every following read returns the next lamp
    port.send_feature(&[ids.attributes_request, 0, 0])?;

    let mut keys = Vec::with_capacity(usize::from(attributes.lamp_count));

    for _ in 0..attributes.lamp_count {
        let mut response = [0u8; LAMP_RESPONSE_BUFFER];
        response[0] = ids.attributes_response;
        port.get_feature(&mut response)?;
        keys.push(response[1 + LAMP_KEY_OFFSET]);
    }

    Ok((attributes, keys))
}

/// OpenRGB `SetLampArrayControlReport`.
fn control_report(id: u8, autonomous: bool) -> [u8; 2] {
    [id, u8::from(autonomous)]
}

/// The LampMultiUpdate report for `colors`, which are the lamps starting
/// at index `first` (at most eight).
fn multi_update_report(id: u8, first: usize, colors: &[Rgb], last: bool) -> [u8; MULTI_UPDATE_LEN] {
    let mut report = [0u8; MULTI_UPDATE_LEN];
    report[0] = id;
    report[1] = colors.len().min(LAMPS_PER_UPDATE) as u8;
    report[2] = if last { UPDATE_COMPLETE } else { 0 };

    for (index, color) in colors.iter().take(LAMPS_PER_UPDATE).enumerate() {
        let lamp = ((first + index) as u16).to_le_bytes();
        report[3 + 2 * index] = lamp[0];
        report[4 + 2 * index] = lamp[1];

        let base = 3 + 2 * LAMPS_PER_UPDATE + 4 * index;
        report[base] = color.r;
        report[base + 1] = color.g;
        report[base + 2] = color.b;
        report[base + 3] = INTENSITY;
    }

    report
}

/// Takes the lamps over from the device's own effects, then updates them
/// eight at a time.
fn write_colors(port: &mut dyn Port, ids: &ReportIds, colors: &[Rgb]) -> io::Result<()> {
    port.send_feature(&control_report(ids.control, false))?;

    for (chunk_index, chunk) in colors.chunks(LAMPS_PER_UPDATE).enumerate() {
        let first = chunk_index * LAMPS_PER_UPDATE;
        let last = first + chunk.len() >= colors.len();
        port.send_feature(&multi_update_report(ids.multi_update, first, chunk, last))?;
    }

    Ok(())
}

/// Hands the lamps back to the device's own effects (OpenRGB's "Autonomous"
/// mode, `SetLampArrayControlReport(true)`).
fn write_autonomous(port: &mut dyn Port, ids: &ReportIds) -> io::Result<()> {
    port.send_feature(&control_report(ids.control, true))
        .map(|_| ())
}

/// The two modes of `RGBController_HIDLampArray`, the same for every
/// device: "Direct" (value 0) and "Autonomous" (value 1).
fn lamp_array_modes() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors(),
        ModeInfo::new("Autonomous", MODE_AUTONOMOUS),
    ]
}

/// What the device is, from the LampArray kind: the device kind and the
/// name of the zone (OpenRGB `DeviceTypeToString`).
fn kind_of(array_kind: u32) -> (DeviceKind, &'static str) {
    match array_kind {
        0x01 => (DeviceKind::Keyboard, "Keyboard"),
        0x02 => (DeviceKind::Mouse, "Mouse"),
        0x03 => (DeviceKind::Other, "Gamepad"),
        0x04..=0x0A => (DeviceKind::Other, "Accessory"),
        _ => (DeviceKind::Other, "Unknown"),
    }
}

/// The name OpenRGB gives the LED of a lamp whose key is HID keyboard usage
/// `usage` (`HIDUsageIDsToKeyNames`); empty for keys it does not name.
pub fn lamp_key_name(usage: u8) -> &'static str {
    KEY_NAMES.get(usize::from(usage)).copied().unwrap_or("")
}

/// Usages 0x00-0xE7 of the keyboard/keypad page.
#[rustfmt::skip]
const KEY_NAMES: [&str; 232] = [
    "", // 0x00 KEY_EN_UNUSED
    "", // 0x01 KEY_EN_UNUSED
    "", // 0x02 KEY_EN_UNUSED
    "", // 0x03 KEY_EN_UNUSED
    "Key: A", // 0x04 KEY_EN_A
    "Key: B", // 0x05 KEY_EN_B
    "Key: C", // 0x06 KEY_EN_C
    "Key: D", // 0x07 KEY_EN_D
    "Key: E", // 0x08 KEY_EN_E
    "Key: F", // 0x09 KEY_EN_F
    "Key: G", // 0x0A KEY_EN_G
    "Key: H", // 0x0B KEY_EN_H
    "Key: I", // 0x0C KEY_EN_I
    "Key: J", // 0x0D KEY_EN_J
    "Key: K", // 0x0E KEY_EN_K
    "Key: L", // 0x0F KEY_EN_L
    "Key: M", // 0x10 KEY_EN_M
    "Key: N", // 0x11 KEY_EN_N
    "Key: O", // 0x12 KEY_EN_O
    "Key: P", // 0x13 KEY_EN_P
    "Key: Q", // 0x14 KEY_EN_Q
    "Key: R", // 0x15 KEY_EN_R
    "Key: S", // 0x16 KEY_EN_S
    "Key: T", // 0x17 KEY_EN_T
    "Key: U", // 0x18 KEY_EN_U
    "Key: V", // 0x19 KEY_EN_V
    "Key: W", // 0x1A KEY_EN_W
    "Key: X", // 0x1B KEY_EN_X
    "Key: Y", // 0x1C KEY_EN_Y
    "Key: Z", // 0x1D KEY_EN_Z
    "Key: 1", // 0x1E KEY_EN_1
    "Key: 2", // 0x1F KEY_EN_2
    "Key: 3", // 0x20 KEY_EN_3
    "Key: 4", // 0x21 KEY_EN_4
    "Key: 5", // 0x22 KEY_EN_5
    "Key: 6", // 0x23 KEY_EN_6
    "Key: 7", // 0x24 KEY_EN_7
    "Key: 8", // 0x25 KEY_EN_8
    "Key: 9", // 0x26 KEY_EN_9
    "Key: 0", // 0x27 KEY_EN_0
    "Key: Enter", // 0x28 KEY_EN_ANSI_ENTER
    "Key: Escape", // 0x29 KEY_EN_ESCAPE
    "Key: Backspace", // 0x2A KEY_EN_BACKSPACE
    "Key: Tab", // 0x2B KEY_EN_TAB
    "Key: Space", // 0x2C KEY_EN_SPACE
    "Key: -", // 0x2D KEY_EN_MINUS
    "Key: =", // 0x2E KEY_EN_EQUALS
    "Key: [", // 0x2F KEY_EN_LEFT_BRACKET
    "Key: ]", // 0x30 KEY_EN_RIGHT_BRACKET
    "Key: \\", // 0x31 KEY_EN_BACK_SLASH
    "Key: #", // 0x32 KEY_EN_POUND
    "Key: ;", // 0x33 KEY_EN_SEMICOLON
    "Key: '", // 0x34 KEY_EN_QUOTE
    "Key: `", // 0x35 KEY_EN_BACK_TICK
    "Key: ,", // 0x36 KEY_EN_COMMA
    "Key: .", // 0x37 KEY_EN_PERIOD
    "Key: /", // 0x38 KEY_EN_FORWARD_SLASH
    "Key: Caps Lock", // 0x39 KEY_EN_CAPS_LOCK
    "Key: F1", // 0x3A KEY_EN_F1
    "Key: F2", // 0x3B KEY_EN_F2
    "Key: F3", // 0x3C KEY_EN_F3
    "Key: F4", // 0x3D KEY_EN_F4
    "Key: F5", // 0x3E KEY_EN_F5
    "Key: F6", // 0x3F KEY_EN_F6
    "Key: F7", // 0x40 KEY_EN_F7
    "Key: F8", // 0x41 KEY_EN_F8
    "Key: F9", // 0x42 KEY_EN_F9
    "Key: F10", // 0x43 KEY_EN_F10
    "Key: F11", // 0x44 KEY_EN_F11
    "Key: F12", // 0x45 KEY_EN_F12
    "Key: Print Screen", // 0x46 KEY_EN_PRINT_SCREEN
    "Key: Scroll Lock", // 0x47 KEY_EN_SCROLL_LOCK
    "Key: Pause/Break", // 0x48 KEY_EN_PAUSE_BREAK
    "Key: Insert", // 0x49 KEY_EN_INSERT
    "Key: Home", // 0x4A KEY_EN_HOME
    "Key: Page Up", // 0x4B KEY_EN_PAGE_UP
    "Key: Delete", // 0x4C KEY_EN_DELETE
    "Key: End", // 0x4D KEY_EN_END
    "Key: Page Down", // 0x4E KEY_EN_PAGE_DOWN
    "Key: Right Arrow", // 0x4F KEY_EN_RIGHT_ARROW
    "Key: Left Arrow", // 0x50 KEY_EN_LEFT_ARROW
    "Key: Down Arrow", // 0x51 KEY_EN_DOWN_ARROW
    "Key: Up Arrow", // 0x52 KEY_EN_UP_ARROW
    "Key: Num Lock", // 0x53 KEY_EN_NUMPAD_LOCK
    "Key: Number Pad /", // 0x54 KEY_EN_NUMPAD_DIVIDE
    "Key: Number Pad *", // 0x55 KEY_EN_NUMPAD_TIMES
    "Key: Number Pad -", // 0x56 KEY_EN_NUMPAD_MINUS
    "Key: Number Pad +", // 0x57 KEY_EN_NUMPAD_PLUS
    "Key: Number Pad Enter", // 0x58 KEY_EN_NUMPAD_ENTER
    "Key: Number Pad 1", // 0x59 KEY_EN_NUMPAD_1
    "Key: Number Pad 2", // 0x5A KEY_EN_NUMPAD_2
    "Key: Number Pad 3", // 0x5B KEY_EN_NUMPAD_3
    "Key: Number Pad 4", // 0x5C KEY_EN_NUMPAD_4
    "Key: Number Pad 5", // 0x5D KEY_EN_NUMPAD_5
    "Key: Number Pad 6", // 0x5E KEY_EN_NUMPAD_6
    "Key: Number Pad 7", // 0x5F KEY_EN_NUMPAD_7
    "Key: Number Pad 8", // 0x60 KEY_EN_NUMPAD_8
    "Key: Number Pad 9", // 0x61 KEY_EN_NUMPAD_9
    "Key: Number Pad 0", // 0x62 KEY_EN_NUMPAD_0
    "Key: Number Pad .", // 0x63 KEY_EN_NUMPAD_PERIOD
    "Key: \\", // 0x64 KEY_EN_BACK_SLASH
    "Key: Menu", // 0x65 KEY_EN_MENU
    "Key: Power", // 0x66 KEY_EN_POWER
    "Key: Number Pad =", // 0x67 KEY_EN_NUMPAD_EQUAL
    "Key: F13", // 0x68 KEY_EN_F13
    "Key: F14", // 0x69 KEY_EN_F14
    "Key: F15", // 0x6A KEY_EN_F15
    "Key: F16", // 0x6B KEY_EN_F16
    "Key: F17", // 0x6C KEY_EN_F17
    "Key: F18", // 0x6D KEY_EN_F18
    "Key: F19", // 0x6E KEY_EN_F19
    "Key: F20", // 0x6F KEY_EN_F20
    "Key: F21", // 0x70 KEY_EN_F21
    "Key: F22", // 0x71 KEY_EN_F22
    "Key: F23", // 0x72 KEY_EN_F23
    "Key: F24", // 0x73 KEY_EN_F24
    "", // 0x74 KEY_EN_UNUSED
    "", // 0x75 KEY_EN_UNUSED
    "Key: Menu", // 0x76 KEY_EN_MENU
    "", // 0x77 KEY_EN_UNUSED
    "", // 0x78 KEY_EN_UNUSED
    "", // 0x79 KEY_EN_UNUSED
    "", // 0x7A KEY_EN_UNUSED
    "", // 0x7B KEY_EN_UNUSED
    "", // 0x7C KEY_EN_UNUSED
    "", // 0x7D KEY_EN_UNUSED
    "", // 0x7E KEY_EN_UNUSED
    "Key: Media Mute", // 0x7F KEY_EN_MEDIA_MUTE
    "Key: Media Volume +", // 0x80 KEY_EN_MEDIA_VOLUME_UP
    "Key: Media Volume -", // 0x81 KEY_EN_MEDIA_VOLUME_DOWN
    "", // 0x82 KEY_EN_UNUSED
    "", // 0x83 KEY_EN_UNUSED
    "", // 0x84 KEY_EN_UNUSED
    "Key: Number Pad .", // 0x85 KEY_EN_NUMPAD_PERIOD
    "Key: Number Pad =", // 0x86 KEY_EN_NUMPAD_EQUAL
    "Key: _", // 0x87 KEY_JP_RO
    "Key: かな", // 0x88 KEY_JP_KANA
    "Key: ¥", // 0x89 KEY_JP_YEN
    "Key: 変換", // 0x8A KEY_JP_HENKAN
    "Key: 無変換", // 0x8B KEY_JP_MUHENKAN
    "Key: ,", // 0x8C KEY_EN_COMMA
    "Key: 半角/全角", // 0x8D KEY_JP_ZENKAKU
    "", // 0x8E KEY_EN_UNUSED
    "", // 0x8F KEY_EN_UNUSED
    "Key: 한/영", // 0x90 KEY_KR_HAN
    "Key: 한자", // 0x91 KEY_KR_HANJA
    "Key: カタカナ", // 0x92 KEY_JP_KATAKANA
    "Key: ひらがな", // 0x93 KEY_JP_HIRAGANA
    "Key: 半角/全角", // 0x94 KEY_JP_ZENKAKU
    "", // 0x95 KEY_EN_UNUSED
    "", // 0x96 KEY_EN_UNUSED
    "", // 0x97 KEY_EN_UNUSED
    "", // 0x98 KEY_EN_UNUSED
    "", // 0x99 KEY_EN_UNUSED
    "", // 0x9A KEY_EN_UNUSED
    "", // 0x9B KEY_EN_UNUSED
    "", // 0x9C KEY_EN_UNUSED
    "", // 0x9D KEY_EN_UNUSED
    "", // 0x9E KEY_EN_UNUSED
    "", // 0x9F KEY_EN_UNUSED
    "", // 0xA0 KEY_EN_UNUSED
    "", // 0xA1 KEY_EN_UNUSED
    "", // 0xA2 KEY_EN_UNUSED
    "", // 0xA3 KEY_EN_UNUSED
    "", // 0xA4 KEY_EN_UNUSED
    "", // 0xA5 KEY_EN_UNUSED
    "", // 0xA6 KEY_EN_UNUSED
    "", // 0xA7 KEY_EN_UNUSED
    "", // 0xA8 KEY_EN_UNUSED
    "", // 0xA9 KEY_EN_UNUSED
    "", // 0xAA KEY_EN_UNUSED
    "", // 0xAB KEY_EN_UNUSED
    "", // 0xAC KEY_EN_UNUSED
    "", // 0xAD KEY_EN_UNUSED
    "", // 0xAE KEY_EN_UNUSED
    "", // 0xAF KEY_EN_UNUSED
    "", // 0xB0 KEY_EN_UNUSED
    "", // 0xB1 KEY_EN_UNUSED
    "", // 0xB2 KEY_EN_UNUSED
    "", // 0xB3 KEY_EN_UNUSED
    "", // 0xB4 KEY_EN_UNUSED
    "", // 0xB5 KEY_EN_UNUSED
    "", // 0xB6 KEY_EN_UNUSED
    "", // 0xB7 KEY_EN_UNUSED
    "", // 0xB8 KEY_EN_UNUSED
    "", // 0xB9 KEY_EN_UNUSED
    "", // 0xBA KEY_EN_UNUSED
    "", // 0xBB KEY_EN_UNUSED
    "", // 0xBC KEY_EN_UNUSED
    "", // 0xBD KEY_EN_UNUSED
    "", // 0xBE KEY_EN_UNUSED
    "", // 0xBF KEY_EN_UNUSED
    "", // 0xC0 KEY_EN_UNUSED
    "", // 0xC1 KEY_EN_UNUSED
    "", // 0xC2 KEY_EN_UNUSED
    "", // 0xC3 KEY_EN_UNUSED
    "", // 0xC4 KEY_EN_UNUSED
    "", // 0xC5 KEY_EN_UNUSED
    "", // 0xC6 KEY_EN_UNUSED
    "", // 0xC7 KEY_EN_UNUSED
    "", // 0xC8 KEY_EN_UNUSED
    "", // 0xC9 KEY_EN_UNUSED
    "", // 0xCA KEY_EN_UNUSED
    "", // 0xCB KEY_EN_UNUSED
    "", // 0xCC KEY_EN_UNUSED
    "", // 0xCD KEY_EN_UNUSED
    "", // 0xCE KEY_EN_UNUSED
    "", // 0xCF KEY_EN_UNUSED
    "", // 0xD0 KEY_EN_UNUSED
    "", // 0xD1 KEY_EN_UNUSED
    "", // 0xD2 KEY_EN_UNUSED
    "", // 0xD3 KEY_EN_UNUSED
    "", // 0xD4 KEY_EN_UNUSED
    "", // 0xD5 KEY_EN_UNUSED
    "", // 0xD6 KEY_EN_UNUSED
    "", // 0xD7 KEY_EN_UNUSED
    "", // 0xD8 KEY_EN_UNUSED
    "", // 0xD9 KEY_EN_UNUSED
    "", // 0xDA KEY_EN_UNUSED
    "", // 0xDB KEY_EN_UNUSED
    "", // 0xDC KEY_EN_UNUSED
    "", // 0xDD KEY_EN_UNUSED
    "", // 0xDE KEY_EN_UNUSED
    "", // 0xDF KEY_EN_UNUSED
    "Key: Left Control", // 0xE0 KEY_EN_LEFT_CONTROL
    "Key: Left Shift", // 0xE1 KEY_EN_LEFT_SHIFT
    "Key: Left Alt", // 0xE2 KEY_EN_LEFT_ALT
    "Key: Left Windows", // 0xE3 KEY_EN_LEFT_WINDOWS
    "Key: Right Control", // 0xE4 KEY_EN_RIGHT_CONTROL
    "Key: Right Shift", // 0xE5 KEY_EN_RIGHT_SHIFT
    "Key: Right Alt", // 0xE6 KEY_EN_RIGHT_ALT
    "Key: Right Windows", // 0xE7 KEY_EN_RIGHT_WINDOWS
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(HidLampArray)]
}

struct HidLampArray;

impl HidLampArray {
    fn detect_node(
        &self,
        ctx: &mut DetectContext,
        node: &HidDeviceInfo,
    ) -> Option<LampArrayDevice> {
        // A vendor driver that ran earlier owns the whole USB device, for
        // example the X870 IT5711, which also has a LampArray node.
        if ctx.hid_device_claimed(node) || !ctx.claim(node.path.display().to_string()) {
            return None;
        }

        let path = node.path.display();

        let descriptor = match fs::read(node.sysfs_path.join("report_descriptor")) {
            Ok(descriptor) => descriptor,
            Err(err) => {
                ctx.log(format!(
                    "cannot read the report descriptor of {path}: {err}"
                ));
                return None;
            }
        };

        let ids = parse_report_ids(&descriptor);

        if !ids.complete() {
            ctx.log(format!("{path}: the LampArray reports are incomplete"));
            return None;
        }

        let mut port = match node.open() {
            Ok(port) => port,
            Err(err) => {
                ctx.log(format!("cannot open {path}: {err}"));
                return None;
            }
        };

        let (attributes, keys) = match read_lamps(&mut port, &ids) {
            Ok(result) => result,
            Err(err) => {
                ctx.log(format!("cannot read the lamps of {path}: {err}"));
                return None;
            }
        };

        if attributes.lamp_count == 0 {
            return None;
        }

        let (kind, zone_name) = kind_of(attributes.kind);

        let info = DeviceInfo {
            id: lamp_array_id(node),
            name: if node.product.is_empty() {
                "HID LampArray device".to_string()
            } else {
                node.product.clone()
            },
            vendor: if node.manufacturer.is_empty() {
                "Unknown".to_string()
            } else {
                node.manufacturer.clone()
            },
            kind,
            location: node.location(),
            driver: self.name().to_string(),
            zones: vec![ZoneInfo::fixed(zone_name, keys.len())],
        };

        Some(LampArrayDevice {
            info,
            port,
            ids,
            keys,
        })
    }
}

impl Driver for HidLampArray {
    fn name(&self) -> &'static str {
        "hid_lamp_array"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx.hid_devices().to_vec();
        let mut found: Vec<LampArrayDevice> = Vec::new();

        for node in nodes
            .iter()
            .filter(|node| node.has_usage(PAGE_LAMP_ARRAY, USAGE_LAMP_ARRAY))
        {
            if let Some(mut device) = self.detect_node(ctx, node) {
                // The same device can show up on several nodes
                let same = found
                    .iter()
                    .filter(|other| other.info.id.split('#').next() == Some(&device.info.id))
                    .count();

                if same > 0 {
                    device.info.id = format!("{}#{}", device.info.id, same + 1);
                }

                found.push(device);
            }
        }

        found
            .into_iter()
            .map(|device| Box::new(device) as Box<dyn Device>)
            .collect()
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &crate::hid::enumerate())
    }
}

/// Maps an OpenRGB "HID LampArray Device" controller to the id of the node
/// its location names on the running system. A device left in OpenRGB's
/// "Autonomous" mode runs its own effects and has nothing to apply.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.description != "HID LampArray Device"
        || controller.active_mode_name() == Some("Autonomous")
    {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| {
        node.path.as_os_str() == path && node.has_usage(PAGE_LAMP_ARRAY, USAGE_LAMP_ARRAY)
    })?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        lamp_array_id(node),
        controller.name.as_str(),
        colors,
    ))
}

/// The device id: the node's stable id with a `#lamparray` suffix. The
/// suffix keeps it apart from the id a vendor driver gives the same USB
/// device, so a configuration entry made for the vendor driver is never
/// applied through LampArray when that driver is switched off.
fn lamp_array_id(node: &HidDeviceInfo) -> String {
    format!("{}#lamparray", node.stable_id())
}

/// A detected LampArray device.
pub struct LampArrayDevice<P = HidDevice> {
    info: DeviceInfo,
    port: P,
    ids: ReportIds,
    /// HID keyboard usage of each lamp's key.
    keys: Vec<u8>,
}

impl<P> LampArrayDevice<P> {
    /// The LED names OpenRGB shows (`"Key: A"`, ...), one per lamp; empty
    /// for lamps that are not keys.
    pub fn led_names(&self) -> Vec<&'static str> {
        self.keys.iter().map(|&key| lamp_key_name(key)).collect()
    }
}

impl<P: Port + Send> Device for LampArrayDevice<P> {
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

        write_colors(&mut self.port, &self.ids, colors)
            .map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        lamp_array_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = lamp_array_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        if mode.value == MODE_DIRECT {
            return self.set_colors(colors);
        }

        write_autonomous(&mut self.port, &self.ids).map_err(|err| {
            Error::io(
                format!("setting mode {} on {}", mode.name, self.info.name),
                err,
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, find_mode, ColorMode, ModeFlags};
    use crate::openrgb;
    use std::path::PathBuf;

    /// A scripted LampArray device.
    #[derive(Default)]
    struct Fake {
        /// Answer to the attributes report (without the id byte).
        attributes: Vec<u8>,
        /// Lamp keys, answered one per response read.
        keys: Vec<u8>,
        responses_read: usize,
        sent: Vec<Vec<u8>>,
        fail_send_at: Option<usize>,
        fail_response_at: Option<usize>,
    }

    fn array_attributes(count: u16, kind: u32) -> Vec<u8> {
        let mut report = vec![0u8; ARRAY_ATTRIBUTES_LEN];
        report[..2].copy_from_slice(&count.to_le_bytes());
        report[ARRAY_KIND_OFFSET..ARRAY_KIND_OFFSET + 4].copy_from_slice(&kind.to_le_bytes());
        report
    }

    const IDS: ReportIds = ReportIds {
        attributes: 1,
        attributes_request: 2,
        attributes_response: 3,
        multi_update: 4,
        range_update: 5,
        control: 6,
    };

    impl Port for Fake {
        fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            match buffer[0] {
                1 => {
                    buffer[1..1 + self.attributes.len()].copy_from_slice(&self.attributes);
                    Ok(buffer.len())
                }
                3 => {
                    if self.fail_response_at == Some(self.responses_read) {
                        return Err(io::Error::other("stall"));
                    }

                    buffer[1 + LAMP_KEY_OFFSET] = self.keys[self.responses_read];
                    self.responses_read += 1;
                    Ok(buffer.len())
                }
                other => panic!("unexpected report {other}"),
            }
        }

        fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
            if self.fail_send_at == Some(self.sent.len()) {
                return Err(io::Error::other("stall"));
            }

            self.sent.push(data.to_vec());
            Ok(data.len())
        }
    }

    /// The report descriptor shape of the HID LampArray specification: an
    /// application collection with six report collections.
    fn lamp_array_descriptor() -> Vec<u8> {
        let mut descriptor = vec![
            0x05, 0x59, // Usage Page (Lighting And Illumination)
            0x09, 0x01, // Usage (LampArray)
            0xA1, 0x01, // Collection (Application)
        ];

        for (id, usage) in [
            (1u8, 0x02u8),
            (2, 0x20),
            (3, 0x22),
            (4, 0x50),
            (5, 0x60),
            (6, 0x70),
        ] {
            descriptor.extend_from_slice(&[
                0x85, id, // Report ID
                0x09, usage, // Usage
                0xA1, 0x02, // Collection (Logical)
                0x09, 0x03, // Usage
                0x75, 0x10, // Report Size (16)
                0x95, 0x01, // Report Count (1)
                0xB1, 0x03, // Feature
                0xC0, // End Collection
            ]);
        }

        descriptor.push(0xC0);
        descriptor
    }

    #[test]
    fn finds_the_report_ids() {
        assert_eq!(parse_report_ids(&lamp_array_descriptor()), IDS);
        assert!(IDS.complete());
    }

    #[test]
    fn finds_report_ids_in_a_descriptor_with_other_interfaces() {
        // A keyboard collection first, the LampArray application after it
        let mut descriptor = vec![
            0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x07, 0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7,
            0x81, 0x02, 0xC0,
        ];
        descriptor.extend(lamp_array_descriptor());
        assert_eq!(parse_report_ids(&descriptor), IDS);
    }

    #[test]
    fn finds_report_ids_with_extended_usages() {
        // Usage items that carry their own page (0x0B, usage page 0x59)
        let descriptor = [
            0x0B, 0x02, 0x00, 0x59, 0x00, // Usage (0x59:0x02)
            0x85, 0x09, // Report ID 9
            0x0B, 0x20, 0x00, 0x59, 0x00, // Usage (0x59:0x20)
        ];
        let ids = parse_report_ids(&descriptor);
        // The id is only known for usages that follow the Report ID item
        assert_eq!(ids.attributes_request, 9);
        assert_eq!(ids.attributes, 0);
        assert!(!ids.complete());
    }

    #[test]
    fn incomplete_or_foreign_descriptors_are_rejected() {
        assert!(!parse_report_ids(&[]).complete());
        // A mouse
        assert!(!parse_report_ids(&[
            0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x85, 0x01, 0x09, 0x01, 0xA1, 0x00, 0xC0, 0xC0
        ])
        .complete());

        // The LampArray collection without its control report
        let mut descriptor = lamp_array_descriptor();
        let position = descriptor
            .windows(2)
            .position(|pair| pair == [0x09, 0x70])
            .unwrap();
        descriptor[position + 1] = 0x71;
        assert!(!parse_report_ids(&descriptor).complete());

        // Truncated items do not read out of bounds
        assert!(!parse_report_ids(&[0x06, 0x59]).complete());
        assert!(!parse_report_ids(&[0xFE]).complete());
        assert!(!parse_report_ids(&[0x85]).complete());
    }

    #[test]
    fn reads_the_lamps() {
        let mut fake = Fake {
            attributes: array_attributes(3, 1),
            keys: vec![0x04, 0x05, 0xE0],
            ..Fake::default()
        };

        let (attributes, keys) = read_lamps(&mut fake, &IDS).unwrap();
        assert_eq!(
            attributes,
            ArrayAttributes {
                lamp_count: 3,
                kind: 1
            }
        );
        assert_eq!(keys, vec![0x04, 0x05, 0xE0]);
        // One request for lamp 0, then one read per lamp
        assert_eq!(fake.sent, vec![vec![2, 0, 0]]);
        assert_eq!(fake.responses_read, 3);
    }

    #[test]
    fn a_device_without_lamps_sends_nothing() {
        let mut fake = Fake {
            attributes: array_attributes(0, 1),
            ..Fake::default()
        };
        let (attributes, keys) = read_lamps(&mut fake, &IDS).unwrap();
        assert_eq!(attributes.lamp_count, 0);
        assert!(keys.is_empty());
        assert!(fake.sent.is_empty());
    }

    #[test]
    fn a_failing_read_ends_detection() {
        let mut fake = Fake {
            attributes: array_attributes(2, 2),
            keys: vec![1, 2],
            fail_response_at: Some(1),
            ..Fake::default()
        };
        assert!(read_lamps(&mut fake, &IDS).is_err());

        let mut fake = Fake {
            attributes: array_attributes(2, 2),
            keys: vec![1, 2],
            fail_send_at: Some(0),
            ..Fake::default()
        };
        assert!(read_lamps(&mut fake, &IDS).is_err());
    }

    #[test]
    fn maps_kinds() {
        assert_eq!(kind_of(1), (DeviceKind::Keyboard, "Keyboard"));
        assert_eq!(kind_of(2), (DeviceKind::Mouse, "Mouse"));
        assert_eq!(kind_of(3), (DeviceKind::Other, "Gamepad"));
        assert_eq!(kind_of(4), (DeviceKind::Other, "Accessory"));
        assert_eq!(kind_of(0x0A), (DeviceKind::Other, "Accessory"));
        assert_eq!(kind_of(0), (DeviceKind::Other, "Unknown"));
        assert_eq!(kind_of(0x0B), (DeviceKind::Other, "Unknown"));
    }

    #[test]
    fn names_the_keys() {
        assert_eq!(lamp_key_name(0x04), "Key: A");
        assert_eq!(lamp_key_name(0x28), "Key: Enter");
        assert_eq!(lamp_key_name(0x31), "Key: \\");
        assert_eq!(lamp_key_name(0x65), "Key: Menu");
        assert_eq!(lamp_key_name(0x87), "Key: _");
        assert_eq!(lamp_key_name(0xE0), "Key: Left Control");
        assert_eq!(lamp_key_name(0xE7), "Key: Right Windows");
        assert_eq!(lamp_key_name(0x00), "");
        assert_eq!(lamp_key_name(0xE8), "");
        assert_eq!(lamp_key_name(0xFF), "");
        assert_eq!(KEY_NAMES.len(), 0xE8);
    }

    #[test]
    fn builds_the_update_reports() {
        assert_eq!(control_report(6, false), [6, 0]);
        assert_eq!(control_report(6, true), [6, 1]);

        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let report = multi_update_report(4, 8, &colors, true);

        assert_eq!(report.len(), 51);
        assert_eq!(report[0], 4);
        assert_eq!(report[1], 2, "lamp count");
        assert_eq!(report[2], 1, "update complete");
        assert_eq!(&report[3..7], [8, 0, 9, 0], "lamp ids");
        assert_eq!(&report[7..19], [0; 12]);
        assert_eq!(&report[19..27], [1, 2, 3, 255, 4, 5, 6, 255]);
        assert!(report[27..].iter().all(|&byte| byte == 0));

        let report = multi_update_report(4, 0, &colors, false);
        assert_eq!(report[2], 0);
    }

    #[test]
    fn updates_in_chunks_of_eight_after_taking_control() {
        let mut fake = Fake::default();
        let colors: Vec<Rgb> = (0..19).map(|n| Rgb::new(n, 0, 0)).collect();
        write_colors(&mut fake, &IDS, &colors).unwrap();

        // Control + 8 + 8 + 3 lamps
        assert_eq!(fake.sent.len(), 4);
        assert_eq!(fake.sent[0], vec![6, 0]);
        assert_eq!(fake.sent[1][..3], [4, 8, 0]);
        assert_eq!(fake.sent[2][..3], [4, 8, 0]);
        assert_eq!(fake.sent[3][..3], [4, 3, 1]);
        // Lamp ids continue across reports
        assert_eq!(fake.sent[2][3], 8);
        assert_eq!(fake.sent[3][3], 16);
        assert_eq!(fake.sent[3][19 + 8], 18, "red of the last lamp");

        // A multiple of eight ends with a full report that completes
        let mut fake = Fake::default();
        write_colors(&mut fake, &IDS, &[Rgb::WHITE; 16]).unwrap();
        assert_eq!(fake.sent.len(), 3);
        assert_eq!(fake.sent[1][2], 0);
        assert_eq!(fake.sent[2][2], 1);

        // Only report ids of the multi update and control reports are used
        assert!(fake
            .sent
            .iter()
            .all(|report| report[0] == 4 || report[0] == 6));
    }

    #[test]
    fn the_modes_are_direct_and_autonomous() {
        let modes = lamp_array_modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 2);
        assert_eq!((modes[0].name.as_str(), modes[0].value), ("Direct", 0));
        assert_eq!(modes[0].color_modes(), [ColorMode::PerLed]);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!((modes[1].name.as_str(), modes[1].value), ("Autonomous", 1));
        assert_eq!(modes[1].flags, ModeFlags::NONE);
        assert_eq!(modes[1].defaults.color_mode, ColorMode::None);
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn autonomous_sends_one_control_report_and_nothing_else() {
        let mut fake = Fake::default();
        write_autonomous(&mut fake, &IDS).unwrap();
        assert_eq!(fake.sent, vec![vec![6, 1]]);

        let mut fake = Fake {
            fail_send_at: Some(0),
            ..Fake::default()
        };
        assert!(write_autonomous(&mut fake, &IDS).is_err());
    }

    fn lamp_array_device(lamps: usize) -> LampArrayDevice<Fake> {
        LampArrayDevice {
            info: DeviceInfo {
                id: "hid:test#lamparray".into(),
                name: "Lamp test".into(),
                vendor: "Test".into(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: "hid_lamp_array".into(),
                zones: vec![ZoneInfo::fixed("Keyboard", lamps)],
            },
            port: Fake::default(),
            ids: IDS,
            keys: vec![0; lamps],
        }
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = vec![Rgb::new(4, 5, 6); 10];
        let mut fresh = lamp_array_device(10);
        fresh.set_colors(&colors).unwrap();

        // "Autonomous" hands the lamps to the device's own effects; the
        // colour path takes the lamps back with AutonomousMode = 0 first
        let mut device = lamp_array_device(10);
        let modes = device.modes();
        let autonomous = find_mode(&modes, "Autonomous").unwrap();
        let settings = modes[autonomous].defaults.clone();

        device.set_mode(autonomous, &settings, &colors).unwrap();
        assert_eq!(device.port.sent, vec![vec![6, 1]]);

        device.port.sent.clear();
        device.set_colors(&colors).unwrap();
        assert_eq!(device.port.sent, fresh.port.sent);
        assert_eq!(device.port.sent[0], vec![6, 0]);
    }

    #[test]
    fn direct_mode_behaves_like_set_colors() {
        let colors = vec![Rgb::new(4, 5, 6); 10];
        let mut fresh = lamp_array_device(10);
        fresh.set_colors(&colors).unwrap();

        let mut device = lamp_array_device(10);
        let settings = device.modes()[0].defaults.clone();
        device.set_mode(0, &settings, &colors).unwrap();
        assert_eq!(device.port.sent, fresh.port.sent);
    }

    #[test]
    fn a_failed_update_stops() {
        let mut fake = Fake {
            fail_send_at: Some(1),
            ..Fake::default()
        };
        assert!(write_colors(&mut fake, &IDS, &[Rgb::WHITE; 16]).is_err());
        assert_eq!(fake.sent.len(), 1);
    }

    fn node(path: &str, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: 0x046D,
            product_id: 0xC34B,
            interface_number: Some(1),
            serial: "SERIAL1".into(),
            name: "Example Keyboard".into(),
            manufacturer: "Example".into(),
            product: "Example Keyboard".into(),
            physical_path: "usb-0000:73:00.4-2/input1".into(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "Example Keyboard", "vendor": "Example",
             "description": "HID LampArray Device", "active_mode": 0,
             "modes": [{"name": "Direct"}, {"name": "Autonomous"}],
             "location": "HID: /dev/hidraw4", "colors": [65280, 255]},
            {"name": "Example Keyboard", "vendor": "Example",
             "description": "HID LampArray Device", "active_mode": 1,
             "modes": [{"name": "Direct"}, {"name": "Autonomous"}],
             "location": "HID: /dev/hidraw4", "colors": [65280, 255]},
            {"name": "Other", "description": "Something else", "active_mode": 0,
             "modes": [{"name": "Direct"}], "location": "HID: /dev/hidraw4", "colors": [1]}
        ]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let nodes = [
            node("/dev/hidraw3", &[(0x01, 0x06)]),
            node(
                "/dev/hidraw4",
                &[(0x01, 0x06), (PAGE_LAMP_ARRAY, USAGE_LAMP_ARRAY)],
            ),
        ];

        let config = import_with(&controllers[0], &nodes).unwrap();
        assert_eq!(config.id, "hid:046d:c34b:SERIAL1#lamparray");
        assert_eq!(config.name, "Example Keyboard");
        assert_eq!(
            config.colors,
            vec![Rgb::new(0, 255, 0), Rgb::new(255, 0, 0)]
        );

        // Autonomous mode, other devices and unknown nodes are not imported
        assert!(import_with(&controllers[1], &nodes).is_none());
        assert!(import_with(&controllers[2], &nodes).is_none());
        assert!(import_with(&controllers[0], &nodes[..1]).is_none());
        assert!(import_with(&controllers[0], &[node("/dev/hidraw4", &[(0x01, 0x06)])]).is_none());
    }
}
