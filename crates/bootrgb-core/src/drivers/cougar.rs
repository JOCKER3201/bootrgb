// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Cougar lighting: the 700K EVO keyboard and the Revenger ST mouse, both
//! over hidraw.
//!
//! Ported from OpenRGB release 1.1 `Controllers/CougarController`
//! (`CougarKeyboardController`, Chris M (DrNo); `CougarRevengerSTController`,
//! Morgan Guimard). This module exports two drivers, `cougar_keyboard` and
//! `cougar_revenger_st`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU`:
//!
//! | Device | VID:PID | Interface | Usage page | Usage |
//! |---|---|---|---|---|
//! | Cougar 700K EVO Gaming Keyboard | 060b:7010 | 3 | 0xFF00 | 1 |
//! | Cougar Revenger ST | 12cf:0412 | 0 | 0x0001 | 2 |
//!
//! Detection only opens the hidraw node. Nothing is sent. OpenRGB's Revenger
//! ST constructor activates the direct mode of its three zones right away;
//! here that is part of the first [`Device::set_colors`] call, so detection
//! (and a dry run) never changes the device.
//!
//! # Cougar 700K EVO (`cougar_keyboard`)
//!
//! One zone "Keyboard" with 113 LEDs in OpenRGB's LED order (see
//! [`KEYBOARD_LED_NAMES`], which carries the key names OpenRGB shows; the
//! device model has no per-LED names yet). OpenRGB's "Direct" mode needs no
//! mode packet, so `set_colors` only sends the direct packets: output reports
//! of 65 bytes (report id 0) `00 14 2C 0B 00 FF 64 00 <flag>` followed by up
//! to 14 `<key value> R G B` groups. The flag is 1 for the first packet, 2 for
//! the following ones and 3 for the last one, but only when the last packet is
//! shorter than 14 LEDs (OpenRGB's rule; 113 LEDs end with a one-LED packet).
//! The packet buffer is reused, so the unused tail of the last packet repeats
//! the previous packet like in OpenRGB. 1 ms pause between packets.
//!
//! Never sent: the save sequence (`12 02`, `14 .. profile`, mode, `12 03`),
//! which OpenRGB's `DeviceSaveMode` sends.
//!
//! ## Lighting modes
//!
//! The thirteen modes of `RGBController_CougarKeyboard`: Direct, Static,
//! Breathing, Spectrum Cycle, Reactive, Wave, Ripple, Star, Scan, Rhythm,
//! Rain, Snake and Off. OpenRGB marks all but Direct and Off with
//! `MODE_FLAG_MANUAL_SAVE` (the keyboard only stores a mode on the save
//! sequence above), which has no counterpart here. `set_mode` sends the
//! single mode packet of `CougarKeyboardController::SetMode` (output report
//! of 65 bytes: `00 14 2C <mode> 00 <speed> <brightness> <random>
//! <direction> <data>`); Direct is `set_colors`, which needs no mode packet.
//! Speeds run from 10 (slowest) to 1, brightness is 0 to 100. Wave with its
//! own colour expands it to five colours (the colour, half and an eighth of
//! its value, half, the colour) as OpenRGB does.
//!
//! # Cougar Revenger ST (`cougar_revenger_st`)
//!
//! Three zones of one LED each: "Bottom", "Mouse wheel", "Logo". Feature
//! reports of 9 bytes (report id 0). Once, per zone, direct mode is activated
//! (`00 C4 0F 00 <mode map> <mode byte> 01`). Every `set_colors` sends, per
//! zone, one feature report for each of R, G and B (`00 C4 0F 00 <rgb map +
//! 0..2> <mode byte> <value>`) and one for the brightness (255). Nothing is
//! applied with the `C4 03 03 03` apply report, which OpenRGB sends only
//! after hardware effects.
//!
//! ## Lighting modes
//!
//! Five modes, as `RGBController_CougarRevengerST`: Direct, Off, Breathing,
//! Swift and Flow. Breathing, Swift and Flow take seven colours; Flow runs
//! left or right and only lights the bottom and the logo zone (the wheel is
//! switched off). Setting a mode sends `ActivateMode` and `SetModeData` of
//! `CougarRevengerSTController` for the zones (colour packets, the speed,
//! the brightness packets, then the `C4 03 03 03` apply report). OpenRGB lists
//! the device as not saving; nothing in these packets is a documented save
//! command, but the mouse may keep what it is told. Direct activates the
//! direct mode of all zones and sends the colours with the mode's brightness
//! (255 unless chosen otherwise). After any other mode the next `set_colors`
//! activates the direct mode again.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use std::io;
use std::thread;
use std::time::Duration;

use super::realtek_bridge::{hsv_to_rgb, rgb_to_hsv};

const VENDOR: &str = "Cougar";

const KEYBOARD_DRIVER: &str = "cougar_keyboard";
const KEYBOARD_VID: u16 = 0x060B;
const KEYBOARD_PID: u16 = 0x7010;
const KEYBOARD_INTERFACE: u8 = 3;
const KEYBOARD_USAGE_PAGE: u16 = 0xFF00;
const KEYBOARD_USAGE: u16 = 1;
const KEYBOARD_NAME: &str = "Cougar 700K EVO Gaming Keyboard";

const MOUSE_DRIVER: &str = "cougar_revenger_st";
const MOUSE_VID: u16 = 0x12CF;
const MOUSE_PID: u16 = 0x0412;
const MOUSE_INTERFACE: u8 = 0;
const MOUSE_USAGE_PAGE: u16 = 0x0001;
const MOUSE_USAGE: u16 = 2;
const MOUSE_NAME: &str = "Cougar Revenger ST";

const KEYBOARD_PACKET_LEN: usize = 65;
/// LED groups per direct packet.
const KEYBOARD_LEDS_PER_PACKET: usize = 14;
const KEYBOARD_DATA_OFFSET: usize = 9;
const KEYBOARD_FLAG_OFFSET: usize = 8;
/// Direct packet header, `COUGARKEYBOARDCONTROLLER_MODE_DIRECT`.
const KEYBOARD_DIRECT_HEADER: [u8; 9] = [0x00, 0x14, 0x2C, 0x0B, 0x00, 0xFF, 0x64, 0x00, 0x01];
const KEYBOARD_PACKET_PAUSE: Duration = Duration::from_millis(1);

/// Byte positions in the keyboard's mode packet.
const KEYBOARD_MODE_BYTE: usize = 3;
const KEYBOARD_SPEED_BYTE: usize = 5;
const KEYBOARD_BRIGHTNESS_BYTE: usize = 6;
const KEYBOARD_RANDOM_BYTE: usize = 7;
const KEYBOARD_DIRECTION_BYTE: usize = 8;
const KEYBOARD_DATA_BYTE: usize = 9;

/// `COUGARKEYBOARDCONTROLLER_MODE_*`.
const KEYBOARD_MODE_STATIC: u32 = 0x00;
const KEYBOARD_MODE_BREATHING: u32 = 0x01;
const KEYBOARD_MODE_CIRCLE: u32 = 0x02;
const KEYBOARD_MODE_REACTIVE: u32 = 0x03;
const KEYBOARD_MODE_WAVE: u32 = 0x04;
const KEYBOARD_MODE_RIPPLE: u32 = 0x05;
const KEYBOARD_MODE_STAR: u32 = 0x06;
const KEYBOARD_MODE_SCAN: u32 = 0x07;
const KEYBOARD_MODE_RHYTHM: u32 = 0x08;
const KEYBOARD_MODE_RAIN: u32 = 0x09;
const KEYBOARD_MODE_SNAKE: u32 = 0x0A;
const KEYBOARD_MODE_DIRECT: u32 = 0x0B;
const KEYBOARD_MODE_OFF: u32 = 0x0C;

/// `COUGARKEYBOARDCONTROLLER_BRIGHTNESS_*` and `_SPEED_*` (slowest is the
/// largest number).
const KEYBOARD_BRIGHTNESS_MIN: u32 = 0;
const KEYBOARD_BRIGHTNESS_MAX: u32 = 100;
const KEYBOARD_SPEED_SLOWEST: u32 = 0x0A;
const KEYBOARD_SPEED_NORMAL: u32 = 0x05;
const KEYBOARD_SPEED_FASTEST: u32 = 0x01;

/// `direction_map`: the protocol's direction for left, right, up, down,
/// horizontal and vertical.
const KEYBOARD_DIRECTION_MAP: [u8; 6] = [4, 0, 6, 2, 11, 12];

/// Number of LEDs of the keyboard zone.
pub const KEYBOARD_LED_COUNT: usize = 113;

/// OpenRGB's LED names of the keyboard, in LED order.
pub const KEYBOARD_LED_NAMES: [&str; KEYBOARD_LED_COUNT] = [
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
    "Key: Print Screen",
    "Key: Scroll Lock",
    "Key: Pause/Break",
    "Key: Media Play/Pause",
    "Key: Media Volume -",
    "Key: Media Volume +",
    "Key: Media Mute",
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
    "Key: Insert",
    "Key: Home",
    "Key: Page Up",
    "Key: Num Lock",
    "Key: Number Pad /",
    "Key: Number Pad *",
    "Key: Number Pad -",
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
    "Key: Delete",
    "Key: End",
    "Key: Page Down",
    "Key: Number Pad 7",
    "Key: Number Pad 8",
    "Key: Number Pad 9",
    "Key: Number Pad +",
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
    "Key: Number Pad 4",
    "Key: Number Pad 5",
    "Key: Number Pad 6",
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
    "Key: Number Pad 1",
    "Key: Number Pad 2",
    "Key: Number Pad 3",
    "Key: Number Pad Enter",
    "Key: Left Control",
    "Key: Left Windows",
    "Key: Left Alt",
    "Key: Space",
    "Key: Right Alt",
    "Key: Right Windows",
    "Key: Right Fn",
    "Key: Right Control",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Right Arrow",
    "Key: Number Pad 0",
    "Key: Number Pad .",
    "Key: G1",
    "Key: G2",
    "Key: G3",
    "Key: G4",
    "Key: G5",
];

/// The key value the controller expects for each LED (`keyvalue_map`).
const KEYVALUE_MAP: [u8; KEYBOARD_LED_COUNT] = [
    0, 9, 18, 27, 36, 45, 54, 63, 72, 81, 90, 99, 108, 117, 126, 15, 135, 140, 141, 142, 1, 10, 19,
    28, 37, 46, 55, 64, 73, 82, 91, 100, 109, 127, 128, 24, 33, 42, 51, 60, 69, 2, 11, 20, 29, 38,
    47, 56, 65, 74, 83, 92, 101, 110, 119, 129, 78, 87, 96, 105, 16, 25, 3, 12, 21, 30, 39, 48, 57,
    66, 75, 84, 93, 102, 120, 34, 43, 52, 4, 22, 31, 40, 49, 58, 67, 76, 85, 94, 103, 121, 130, 70,
    79, 88, 106, 5, 14, 23, 50, 86, 95, 104, 113, 122, 131, 132, 133, 97, 147, 148, 149, 150, 151,
];

const MOUSE_ZONE_NAMES: [&str; 3] = ["Bottom", "Mouse wheel", "Logo"];
const MOUSE_REPORT_LEN: usize = 9;
const MOUSE_PACKET_START: u8 = 0xC4;
const MOUSE_ACTION_SET: u8 = 0x0F;
const MOUSE_BRIGHTNESS_MAX: u8 = 0xFF;
/// Colours of the Breathing, Swift and Flow modes (`COLORS_SIZE`).
const MOUSE_MODE_COLORS: usize = 7;
/// `MIN_SPEED`, `MIN_SPEED_SWIFT` and `MAX_SPEED`: the speed is a delay, so
/// the fastest is 0.
const MOUSE_SPEED_SLOWEST: u32 = 0x0F;
const MOUSE_SPEED_SLOWEST_SWIFT: u32 = 0x2F;
const MOUSE_SPEED_FASTEST: u32 = 0x00;

/// `OFF_MODE_VALUE` and the other mode values.
const MOUSE_OFF_MODE: u8 = 0x00;
const MOUSE_DIRECT_MODE: u8 = 0x01;
const MOUSE_BREATHING_MODE: u8 = 0x02;
const MOUSE_FLOW_MODE: u8 = 0x03;
const MOUSE_SWIFT_MODE: u8 = 0x04;
const MOUSE_FLOW_LEFT_MODE: u8 = 0x09;
const MOUSE_FLOW_RIGHT_MODE: u8 = 0x0B;

/// OpenRGB's `cougar_mode`: where each zone keeps the mode, the colours,
/// the brightness and the speed of a mode, as `(address, page byte)`.
struct MouseTable {
    mode: [(u8, u8); 3],
    rgb: [(u8, u8); 3],
    brightness: [(u8, u8); 3],
    speed: [(u8, u8); 3],
}

const MOUSE_DIRECT_TABLE: MouseTable = MouseTable {
    mode: [(0x77, 0x01), (0x55, 0x00), (0xE6, 0x00)],
    rgb: [(0x79, 0x01), (0x57, 0x00), (0xE8, 0x00)],
    brightness: [(0x78, 0x01), (0x56, 0x00), (0xE7, 0x00)],
    speed: [(0x00, 0x01), (0x00, 0x00), (0x00, 0x00)],
};
const MOUSE_OFF_TABLE: MouseTable = MouseTable {
    mode: [(0x77, 0x01), (0x55, 0x00), (0xE6, 0x00)],
    rgb: [(0x00, 0x00); 3],
    brightness: [(0x00, 0x00); 3],
    speed: [(0x00, 0x00); 3],
};
const MOUSE_BREATHING_TABLE: MouseTable = MouseTable {
    mode: [(0x77, 0x01), (0x55, 0x00), (0xE6, 0x00)],
    rgb: [(0x85, 0x01), (0x63, 0x00), (0xF4, 0x00)],
    brightness: [(0x84, 0x01), (0x62, 0x00), (0xF3, 0x00)],
    speed: [(0x7C, 0x01), (0x5A, 0x00), (0xEB, 0x00)],
};
const MOUSE_SWIFT_TABLE: MouseTable = MouseTable {
    mode: [(0x77, 0x01), (0x55, 0x00), (0xE6, 0x00)],
    rgb: [(0xB0, 0x01), (0x8E, 0x00), (0x1F, 0x01)],
    brightness: [(0xAF, 0x01), (0x8D, 0x00), (0x1E, 0x01)],
    speed: [(0xAD, 0x01), (0x8B, 0x00), (0x1C, 0x01)],
};
const MOUSE_FLOW_TABLE: MouseTable = MouseTable {
    mode: [(0x77, 0x01), (0x00, 0x00), (0xE6, 0x00)],
    rgb: [(0xB0, 0x01), (0x00, 0x00), (0x1F, 0x01)],
    brightness: [(0xAF, 0x01), (0x00, 0x00), (0x1E, 0x01)],
    speed: [(0xAD, 0x01), (0x00, 0x00), (0x1C, 0x01)],
};

/// OpenRGB's `modes_mapping` (the Flow values 9 and 11 share one table).
fn mouse_table(mode_value: u8) -> &'static MouseTable {
    match mode_value {
        MOUSE_DIRECT_MODE => &MOUSE_DIRECT_TABLE,
        MOUSE_BREATHING_MODE => &MOUSE_BREATHING_TABLE,
        MOUSE_SWIFT_MODE => &MOUSE_SWIFT_TABLE,
        MOUSE_FLOW_LEFT_MODE | MOUSE_FLOW_RIGHT_MODE => &MOUSE_FLOW_TABLE,
        _ => &MOUSE_OFF_TABLE,
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CougarKeyboard), Box::new(CougarRevengerSt)]
}

/// What the devices need from a hidraw node; a trait so tests can record.
trait Node: Send {
    fn output(&mut self, report: &[u8]) -> io::Result<()>;
    fn feature(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Node for HidDevice {
    fn output(&mut self, report: &[u8]) -> io::Result<()> {
        let written = self.write(report)?;
        if written < report.len() {
            return Err(io::Error::new(
                io::ErrorKind::WriteZero,
                format!("short write: {written} of {} bytes", report.len()),
            ));
        }
        Ok(())
    }

    fn feature(&mut self, report: &[u8]) -> io::Result<()> {
        self.send_feature_report(report).map(|_| ())
    }
}

// ---------------------------------------------------------------------------
// Keyboard
// ---------------------------------------------------------------------------

/// OpenRGB `SetLedsDirect`: the output reports that show `colors` (one per
/// LED, in [`KEYBOARD_LED_NAMES`] order).
pub fn keyboard_direct_packets(colors: &[Rgb]) -> Vec<[u8; KEYBOARD_PACKET_LEN]> {
    let mut buffer = [0u8; KEYBOARD_PACKET_LEN];
    buffer[..KEYBOARD_DIRECT_HEADER.len()].copy_from_slice(&KEYBOARD_DIRECT_HEADER);

    let total = colors.len().min(KEYBOARD_LED_COUNT);
    let mut packets = Vec::new();
    let mut count = KEYBOARD_LEDS_PER_PACKET;
    let mut sent = 0;

    while sent < total {
        // The last packet, when it is not a full one, carries flag 3
        if sent + count > total {
            count = total - sent;
            buffer[KEYBOARD_FLAG_OFFSET] = 3;
        }

        for i in 0..count {
            let offset = KEYBOARD_DATA_OFFSET + i * 4;
            let led = sent + i;
            buffer[offset] = KEYVALUE_MAP[led];
            buffer[offset + 1] = colors[led].r;
            buffer[offset + 2] = colors[led].g;
            buffer[offset + 3] = colors[led].b;
        }

        packets.push(buffer);

        // After the first packet the flag is 2
        buffer[KEYBOARD_FLAG_OFFSET] = 2;
        sent += count;
    }

    packets
}

/// The modes of `RGBController_CougarKeyboard`, in OpenRGB's order. The
/// mode flag `MODE_FLAG_MANUAL_SAVE` is left out (see the module docs).
fn keyboard_modes() -> Vec<ModeInfo> {
    let timing = |mode: ModeInfo| {
        mode.with_speed(
            KEYBOARD_SPEED_SLOWEST,
            KEYBOARD_SPEED_FASTEST,
            KEYBOARD_SPEED_NORMAL,
        )
    };
    let dim = |mode: ModeInfo| {
        mode.with_brightness(
            KEYBOARD_BRIGHTNESS_MIN,
            KEYBOARD_BRIGHTNESS_MAX,
            KEYBOARD_BRIGHTNESS_MAX,
        )
    };
    let colored = |mode: ModeInfo| mode.with_mode_colors(1, 1, &[Rgb::BLACK]);
    // Speed, one colour of its own or random colours, brightness
    let effect = |name: &str, value: u32| {
        dim(timing(
            colored(ModeInfo::new(name, value)).with_random_colors(),
        ))
    };

    vec![
        ModeInfo::new("Direct", KEYBOARD_MODE_DIRECT).with_per_led_colors(),
        dim(colored(ModeInfo::new("Static", KEYBOARD_MODE_STATIC))),
        effect("Breathing", KEYBOARD_MODE_BREATHING),
        dim(timing(ModeInfo::new(
            "Spectrum Cycle",
            KEYBOARD_MODE_CIRCLE,
        ))),
        effect("Reactive", KEYBOARD_MODE_REACTIVE),
        effect("Wave", KEYBOARD_MODE_WAVE).with_directions(
            ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD,
            Direction::Left,
        ),
        effect("Ripple", KEYBOARD_MODE_RIPPLE),
        effect("Star", KEYBOARD_MODE_STAR),
        effect("Scan", KEYBOARD_MODE_SCAN).with_directions(
            ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD | ModeFlags::DIRECTION_HV,
            Direction::Left,
        ),
        effect("Rhythm", KEYBOARD_MODE_RHYTHM),
        effect("Rain", KEYBOARD_MODE_RAIN),
        effect("Snake", KEYBOARD_MODE_SNAKE),
        ModeInfo::new("Off", KEYBOARD_MODE_OFF),
    ]
}

/// OpenRGB `CougarKeyboardController::SetMode`: the output report that
/// starts a hardware effect. `colors` are the mode's own colours.
pub fn keyboard_mode_packet(
    mode: u32,
    speed: u32,
    brightness: u32,
    direction: Direction,
    random_colors: bool,
    colors: &[Rgb],
) -> [u8; KEYBOARD_PACKET_LEN] {
    let mut buffer = [0u8; KEYBOARD_PACKET_LEN];
    buffer[1] = 0x14;
    buffer[2] = 0x2C;
    buffer[KEYBOARD_MODE_BYTE] = mode as u8;
    buffer[KEYBOARD_SPEED_BYTE] = speed as u8;
    buffer[KEYBOARD_BRIGHTNESS_BYTE] = brightness as u8;
    buffer[KEYBOARD_RANDOM_BYTE] = u8::from(random_colors);
    buffer[KEYBOARD_DIRECTION_BYTE] = KEYBOARD_DIRECTION_MAP
        .get(direction.openrgb_value() as usize)
        .copied()
        .unwrap_or(KEYBOARD_DIRECTION_MAP[0]);

    // Several colours with a time stamp each (Wave, Ripple and Scan)
    let colour_list = |buffer: &mut [u8; KEYBOARD_PACKET_LEN]| {
        let count = colors.len().min(u8::MAX as usize) as u8;
        let timer = 100u8.checked_div(count).unwrap_or(0);

        buffer[KEYBOARD_DATA_BYTE + 1] = count;

        for (i, color) in colors.iter().take(count as usize).enumerate() {
            let offset = 11 + i * 4;

            buffer[offset] = (i as u8 + 1).wrapping_mul(timer);
            buffer[offset + 1] = color.r;
            buffer[offset + 2] = color.g;
            buffer[offset + 3] = color.b;
        }
    };
    // One colour (everything else)
    let single_color = |buffer: &mut [u8; KEYBOARD_PACKET_LEN]| {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);

        buffer[KEYBOARD_DATA_BYTE + 1] = color.r;
        buffer[KEYBOARD_DATA_BYTE + 2] = color.g;
        buffer[KEYBOARD_DATA_BYTE + 3] = color.b;
    };

    match mode {
        // Off needs nothing else
        KEYBOARD_MODE_OFF => {}
        // Spectrum Cycle always sets random
        KEYBOARD_MODE_CIRCLE => buffer[KEYBOARD_RANDOM_BYTE] = 1,
        // Wave has no true random colour: "rainbow" (2) instead
        KEYBOARD_MODE_WAVE => {
            buffer[KEYBOARD_RANDOM_BYTE] = if random_colors { 2 } else { 0 };
            buffer[KEYBOARD_DATA_BYTE] = 2;
            colour_list(&mut buffer);
        }
        KEYBOARD_MODE_RIPPLE | KEYBOARD_MODE_SCAN => colour_list(&mut buffer),
        KEYBOARD_MODE_RHYTHM => {
            buffer[KEYBOARD_RANDOM_BYTE] = if random_colors { 2 } else { 0 };
            single_color(&mut buffer);
        }
        _ => single_color(&mut buffer),
    }

    buffer
}

/// The five colours of Wave from its one colour: the colour, half and an
/// eighth of its value, half, the colour (OpenRGB `DeviceUpdateMode`).
fn wave_colors(color: Rgb) -> Vec<Rgb> {
    let mut hsv = rgb_to_hsv(color);

    hsv.value /= 2;
    let half = hsv_to_rgb(hsv);

    hsv.value /= 4;
    let eighth = hsv_to_rgb(hsv);

    vec![color, half, eighth, half, color]
}

struct KeyboardDevice<T: Node> {
    info: DeviceInfo,
    node: T,
    pause: Duration,
}

impl<T: Node> Device for KeyboardDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != KEYBOARD_LED_COUNT {
            return Err(Error::config(format!(
                "{} takes {KEYBOARD_LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        for packet in keyboard_direct_packets(colors) {
            self.node
                .output(&packet)
                .map_err(|err| Error::io(format!("writing colours to {}", self.info.name), err))?;
            thread::sleep(self.pause);
        }

        Ok(())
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
        let mode = keyboard_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        // The direct packets carry the mode themselves
        if mode.value == KEYBOARD_MODE_DIRECT {
            return self.set_colors(colors);
        }

        let mut mode_colors = settings.colors.clone();

        if mode.value == KEYBOARD_MODE_WAVE && settings.color_mode == ColorMode::ModeSpecific {
            let first = mode_colors.first().copied().unwrap_or(Rgb::BLACK);

            mode_colors = wave_colors(first);
        }

        let packet = keyboard_mode_packet(
            mode.value,
            settings.speed,
            settings.brightness,
            settings.direction,
            settings.color_mode == ColorMode::Random,
            &mode_colors,
        );

        self.node
            .output(&packet)
            .map_err(|err| Error::io(format!("setting the mode of {}", self.info.name), err))
    }
}

fn is_keyboard_node(node: &HidDeviceInfo) -> bool {
    node.matches(KEYBOARD_VID, KEYBOARD_PID)
        && node.interface_number == Some(KEYBOARD_INTERFACE)
        && node.has_usage(KEYBOARD_USAGE_PAGE, KEYBOARD_USAGE)
}

fn keyboard_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: KEYBOARD_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: KEYBOARD_DRIVER.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", KEYBOARD_LED_COUNT)],
    }
}

struct CougarKeyboard;

impl Driver for CougarKeyboard {
    fn name(&self) -> &'static str {
        KEYBOARD_DRIVER
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_keyboard_node(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(io) => devices.push(Box::new(KeyboardDevice {
                    info: keyboard_info(&node),
                    node: io,
                    pause: KEYBOARD_PACKET_PAUSE,
                })),
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(
            controller,
            KEYBOARD_NAME,
            &hid::enumerate(),
            is_keyboard_node,
        )
    }
}

// ---------------------------------------------------------------------------
// Revenger ST
// ---------------------------------------------------------------------------

fn mouse_base_report() -> [u8; MOUSE_REPORT_LEN] {
    let mut report = [0u8; MOUSE_REPORT_LEN];
    report[1] = MOUSE_PACKET_START;
    report[2] = MOUSE_ACTION_SET;
    report
}

/// OpenRGB `ActivateMode(zone, mode_value)`.
pub fn mouse_activate(zone: usize, mode_value: u8) -> [u8; MOUSE_REPORT_LEN] {
    let (address, page) = mouse_table(mode_value).mode[zone];
    let mut report = mouse_base_report();
    report[4] = address;
    report[5] = page;
    report[6] = mode_value;
    report
}

/// OpenRGB `ActivateMode(zone, DIRECT_MODE_VALUE)`.
pub fn mouse_activate_direct(zone: usize) -> [u8; MOUSE_REPORT_LEN] {
    mouse_activate(zone, MOUSE_DIRECT_MODE)
}

/// OpenRGB `SetDirect(zone, color, brightness)`: one report per colour
/// channel, then the brightness.
pub fn mouse_direct_reports(
    zone: usize,
    color: Rgb,
    brightness: u8,
) -> [[u8; MOUSE_REPORT_LEN]; 4] {
    let table = &MOUSE_DIRECT_TABLE;
    let mut report = mouse_base_report();
    report[5] = table.mode[zone].1;

    let mut reports = [[0u8; MOUSE_REPORT_LEN]; 4];

    for (channel, value) in [color.r, color.g, color.b].into_iter().enumerate() {
        report[4] = table.rgb[zone].0 + channel as u8;
        report[6] = value;
        reports[channel] = report;
    }

    report[4] = table.brightness[zone].0;
    report[6] = brightness;
    reports[3] = report;
    reports
}

/// OpenRGB `SetModeData(zone, mode_value, colors, brightness, speed)`: the
/// colour reports, the speed report, the brightness reports and the apply
/// report, in the order OpenRGB sends them. `colors` needs seven entries.
pub fn mouse_mode_data_reports(
    zone: usize,
    mode_value: u8,
    colors: &[Rgb],
    brightness: u8,
    speed: u8,
) -> Vec<[u8; MOUSE_REPORT_LEN]> {
    let table = mouse_table(mode_value);
    let breathing_logo = mode_value == MOUSE_BREATHING_MODE && zone == 2;
    let mut reports = Vec::with_capacity(MOUSE_MODE_COLORS * 4 + 2);

    // The colours: three reports each, four addresses apart; the logo zone
    // of Breathing runs past the end of its page
    let mut report = mouse_base_report();
    let mut offset = table.rgb[zone].0;
    report[5] = table.rgb[zone].1;

    for i in 0..MOUSE_MODE_COLORS {
        let color = colors.get(i).copied().unwrap_or(Rgb::BLACK);

        if breathing_logo && i >= 3 {
            report[5] = 0x01;
        }

        for (channel, value) in [color.r, color.g, color.b].into_iter().enumerate() {
            report[4] = offset.wrapping_add(channel as u8);
            report[6] = value;
            reports.push(report);
        }

        offset = offset.wrapping_add(4);
    }

    // The speed. OpenRGB's "dirty hack": at full speed Swift flashes on the
    // bottom zone, so the value is scaled there
    let mut report = mouse_base_report();
    report[4] = table.speed[zone].0;
    report[5] = table.speed[zone].1;
    report[6] = if mode_value == MOUSE_SWIFT_MODE && zone == 0 {
        (u32::from(speed) + 1).wrapping_mul(3) as u8
    } else {
        speed
    };
    reports.push(report);

    // The brightness of every colour slot
    let mut report = mouse_base_report();
    let mut offset = table.brightness[zone].0;
    report[5] = table.brightness[zone].1;
    report[6] = brightness;

    for i in 0..MOUSE_MODE_COLORS {
        if breathing_logo && i >= 4 {
            report[5] = 0x01;
        }

        report[4] = offset;
        reports.push(report);
        offset = offset.wrapping_add(4);
    }

    // `Apply()`
    let mut report = [0u8; MOUSE_REPORT_LEN];
    report[1] = MOUSE_PACKET_START;
    report[2] = 0x03;
    report[3] = 0x03;
    report[4] = 0x03;
    reports.push(report);

    reports
}

/// The modes of `RGBController_CougarRevengerST`, in OpenRGB's order.
fn mouse_modes() -> Vec<ModeInfo> {
    let dim = |mode: ModeInfo| mode.with_brightness(0, 0xFF, 0xFF);
    // Seven colours, a speed (a delay, so the fastest is 0) and a brightness
    let effect = |name: &str, value: u8, slowest: u32| {
        dim(ModeInfo::new(name, u32::from(value))
            .with_speed(slowest, MOUSE_SPEED_FASTEST, MOUSE_SPEED_FASTEST)
            .with_mode_colors(MOUSE_MODE_COLORS, MOUSE_MODE_COLORS, &[Rgb::BLACK; 7]))
    };

    vec![
        dim(ModeInfo::new("Direct", u32::from(MOUSE_DIRECT_MODE)).with_per_led_colors()),
        // OpenRGB gives Off a brightness with the range 0..0
        ModeInfo::new("Off", u32::from(MOUSE_OFF_MODE)).with_brightness(0, 0, 0),
        effect("Breathing", MOUSE_BREATHING_MODE, MOUSE_SPEED_SLOWEST),
        effect("Swift", MOUSE_SWIFT_MODE, MOUSE_SPEED_SLOWEST_SWIFT),
        effect("Flow", MOUSE_FLOW_MODE, MOUSE_SPEED_SLOWEST)
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
    ]
}

struct MouseDevice<T: Node> {
    info: DeviceInfo,
    node: T,
    activated: bool,
}

impl<T: Node> MouseDevice<T> {
    fn send(&mut self, report: &[u8; MOUSE_REPORT_LEN], what: &str) -> Result<(), Error> {
        self.node
            .feature(report)
            .map_err(|err| Error::io(format!("{what} on {}", self.info.name), err))
    }

    fn send_mode_data(
        &mut self,
        zone: usize,
        mode_value: u8,
        colors: &[Rgb],
        brightness: u8,
        speed: u8,
    ) -> Result<(), Error> {
        for report in mouse_mode_data_reports(zone, mode_value, colors, brightness, speed) {
            self.send(&report, "setting the mode")?;
        }

        Ok(())
    }
}

impl<T: Node> Device for MouseDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != MOUSE_ZONE_NAMES.len() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                MOUSE_ZONE_NAMES.len(),
                colors.len()
            )));
        }

        if !self.activated {
            for zone in 0..MOUSE_ZONE_NAMES.len() {
                self.send(&mouse_activate_direct(zone), "activating direct mode")?;
            }
            self.activated = true;
        }

        for (zone, &color) in colors.iter().enumerate() {
            for report in mouse_direct_reports(zone, color, MOUSE_BRIGHTNESS_MAX) {
                self.send(&report, "setting colours")?;
            }
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mouse_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mouse_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;
        let zones = MOUSE_ZONE_NAMES.len();
        let value = mode.value as u8;
        let brightness = u8::try_from(settings.brightness).unwrap_or(u8::MAX);
        let speed = u8::try_from(settings.speed).unwrap_or(u8::MAX);

        if value == MOUSE_DIRECT_MODE {
            if colors.len() != zones {
                return Err(Error::config(format!(
                    "{} takes {zones} colours, got {}",
                    self.info.name,
                    colors.len()
                )));
            }

            for zone in 0..zones {
                self.send(&mouse_activate(zone, value), "activating direct mode")?;
            }
            self.activated = true;

            for (zone, &color) in colors.iter().enumerate() {
                for report in mouse_direct_reports(zone, color, brightness) {
                    self.send(&report, "setting colours")?;
                }
            }

            return Ok(());
        }

        // Whatever runs now, the next set_colors has to take the zones back
        // to the direct mode
        self.activated = false;

        match value {
            MOUSE_OFF_MODE => {
                for zone in 0..zones {
                    self.send(&mouse_activate(zone, value), "switching off")?;
                }
            }
            MOUSE_BREATHING_MODE | MOUSE_SWIFT_MODE => {
                for zone in 0..zones {
                    self.send(&mouse_activate(zone, value), "activating the mode")?;
                    self.send_mode_data(zone, value, &settings.colors, brightness, speed)?;
                }
            }
            _ => {
                // Flow: the wheel stays dark
                let flow = if settings.direction == Direction::Left {
                    MOUSE_FLOW_LEFT_MODE
                } else {
                    MOUSE_FLOW_RIGHT_MODE
                };

                self.send(&mouse_activate(0, flow), "activating the mode")?;
                self.send(&mouse_activate(1, MOUSE_OFF_MODE), "activating the mode")?;
                self.send(&mouse_activate(2, flow), "activating the mode")?;
                self.send_mode_data(0, flow, &settings.colors, brightness, speed)?;
                self.send_mode_data(2, flow, &settings.colors, brightness, speed)?;
            }
        }

        Ok(())
    }
}

fn is_mouse_node(node: &HidDeviceInfo) -> bool {
    node.matches(MOUSE_VID, MOUSE_PID)
        && node.interface_number == Some(MOUSE_INTERFACE)
        && node.has_usage(MOUSE_USAGE_PAGE, MOUSE_USAGE)
}

fn mouse_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: MOUSE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Mouse,
        location: node.location(),
        driver: MOUSE_DRIVER.to_string(),
        zones: MOUSE_ZONE_NAMES
            .iter()
            .map(|name| ZoneInfo::fixed(*name, 1))
            .collect(),
    }
}

struct CougarRevengerSt;

impl Driver for CougarRevengerSt {
    fn name(&self) -> &'static str {
        MOUSE_DRIVER
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_mouse_node(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(io) => devices.push(Box::new(MouseDevice {
                    info: mouse_info(&node),
                    node: io,
                    activated: false,
                })),
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, MOUSE_NAME, &hid::enumerate(), is_mouse_node)
    }
}

// ---------------------------------------------------------------------------
// OpenRGB import
// ---------------------------------------------------------------------------

/// Maps an OpenRGB Cougar controller (named like the detector) to the id of
/// the node its location names on the running system.
fn import_with(
    controller: &OpenRgbController,
    name: &str,
    nodes: &[HidDeviceInfo],
    is_candidate: fn(&HidDeviceInfo) -> bool,
) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.name != name {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), name, colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::check_modes;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    type Log = Arc<Mutex<Vec<(&'static str, Vec<u8>)>>>;

    struct Recorder(Log);

    impl Node for Recorder {
        fn output(&mut self, report: &[u8]) -> io::Result<()> {
            self.0.lock().unwrap().push(("output", report.to_vec()));
            Ok(())
        }

        fn feature(&mut self, report: &[u8]) -> io::Result<()> {
            self.0.lock().unwrap().push(("feature", report.to_vec()));
            Ok(())
        }
    }

    fn node(vid: u16, pid: u16, interface: u8, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: vid,
            product_id: pid,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-2/input3".to_string(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn tables_have_one_entry_per_led() {
        assert_eq!(KEYBOARD_LED_NAMES.len(), 113);
        assert_eq!(KEYVALUE_MAP.len(), 113);
        assert_eq!(KEYBOARD_LED_NAMES[0], "Key: Escape");
        assert_eq!(KEYBOARD_LED_NAMES[18], "Key: Media Volume +");
        assert_eq!(KEYBOARD_LED_NAMES[108], "Key: G1");
        assert_eq!(KEYBOARD_LED_NAMES[112], "Key: G5");
        assert_eq!(KEYBOARD_LED_NAMES[54], "Key: \\ (ANSI)");
        assert_eq!(&KEYVALUE_MAP[..4], &[0, 9, 18, 27]);
        assert_eq!(&KEYVALUE_MAP[108..], &[147, 148, 149, 150, 151]);

        let mut seen = std::collections::HashSet::new();
        assert!(KEYVALUE_MAP.iter().all(|value| seen.insert(*value)));
    }

    #[test]
    fn keyboard_packets_follow_openrgb() {
        let colors: Vec<Rgb> = (0..113).map(|i| Rgb::new(i as u8, 2, 3)).collect();
        let packets = keyboard_direct_packets(&colors);

        // 8 full packets and a one-LED packet
        assert_eq!(packets.len(), 9);
        assert_eq!(
            &packets[0][..9],
            &[0, 0x14, 0x2C, 0x0B, 0, 0xFF, 0x64, 0, 1]
        );
        assert_eq!(&packets[0][9..13], &[0, 0, 2, 3]);
        assert_eq!(&packets[0][13..17], &[9, 1, 2, 3]);
        assert_eq!(packets[0][61], KEYVALUE_MAP[13]);
        assert_eq!(packets[0][64], 3);

        for packet in &packets[1..8] {
            assert_eq!(packet[8], 2);
        }

        // Last packet: LED 112 (value 148... KEYVALUE_MAP[112]), flag 3, the
        // rest repeats the previous packet
        assert_eq!(packets[8][8], 3);
        assert_eq!(&packets[8][9..13], &[KEYVALUE_MAP[112], 112, 2, 3]);
        assert_eq!(&packets[8][13..], &packets[7][13..]);
    }

    #[test]
    fn short_updates_end_with_flag_3() {
        let packets = keyboard_direct_packets(&[Rgb::new(9, 8, 7)]);

        assert_eq!(packets.len(), 1);
        assert_eq!(packets[0][8], 3);
        assert_eq!(&packets[0][9..13], &[0, 9, 8, 7]);

        let packets = keyboard_direct_packets(&[Rgb::WHITE; 28]);

        // OpenRGB gives a run of whole packets no flag 3
        assert_eq!(packets.len(), 2);
        assert_eq!(packets[0][8], 1);
        assert_eq!(packets[1][8], 2);
    }

    #[test]
    fn keyboard_device_writes_every_packet() {
        let log: Log = Arc::default();
        let mut device = KeyboardDevice {
            info: keyboard_info(&node(KEYBOARD_VID, KEYBOARD_PID, 3, 0xFF00, 1)),
            node: Recorder(log.clone()),
            pause: Duration::ZERO,
        };

        assert!(device.set_colors(&[Rgb::BLACK; 5]).is_err());
        device.set_colors(&[Rgb::new(1, 2, 3); 113]).unwrap();

        let log = log.lock().unwrap();
        assert_eq!(log.len(), 9);
        assert!(log
            .iter()
            .all(|(kind, report)| *kind == "output" && report.len() == 65 && report[0] == 0));
    }

    #[test]
    fn mouse_reports_follow_openrgb() {
        assert_eq!(
            mouse_activate_direct(0),
            [0, 0xC4, 0x0F, 0, 0x77, 0x01, 0x01, 0, 0]
        );
        assert_eq!(
            mouse_activate_direct(2),
            [0, 0xC4, 0x0F, 0, 0xE6, 0x00, 0x01, 0, 0]
        );

        let reports = mouse_direct_reports(1, Rgb::new(0x11, 0x22, 0x33), 0xFF);
        assert_eq!(reports[0], [0, 0xC4, 0x0F, 0, 0x57, 0x00, 0x11, 0, 0]);
        assert_eq!(reports[1], [0, 0xC4, 0x0F, 0, 0x58, 0x00, 0x22, 0, 0]);
        assert_eq!(reports[2], [0, 0xC4, 0x0F, 0, 0x59, 0x00, 0x33, 0, 0]);
        assert_eq!(reports[3], [0, 0xC4, 0x0F, 0, 0x56, 0x00, 0xFF, 0, 0]);

        let reports = mouse_direct_reports(0, Rgb::new(1, 2, 3), 0xFF);
        assert_eq!(reports[0][4], 0x79);
        assert_eq!(reports[0][5], 0x01);
        assert_eq!(reports[3][4], 0x78);
    }

    #[test]
    fn mouse_activates_once_then_sets_zones() {
        let log: Log = Arc::default();
        let mut device = MouseDevice {
            info: mouse_info(&node(MOUSE_VID, MOUSE_PID, 0, 1, 2)),
            node: Recorder(log.clone()),
            activated: false,
        };
        let colors = [
            Rgb::new(255, 0, 0),
            Rgb::new(0, 255, 0),
            Rgb::new(0, 0, 255),
        ];

        assert!(device.set_colors(&colors[..2]).is_err());
        device.set_colors(&colors).unwrap();
        assert_eq!(log.lock().unwrap().len(), 3 + 3 * 4);

        device.set_colors(&colors).unwrap();
        assert_eq!(log.lock().unwrap().len(), 3 + 2 * 3 * 4);
        assert!(log.lock().unwrap().iter().all(|(kind, report)| {
            *kind == "feature" && report.len() == MOUSE_REPORT_LEN && report[0] == 0
        }));
        assert_eq!(device.info().led_count(), 3);
    }

    /// The settings a mode starts with, with `colors` as its own colours.
    fn settings_for(mode: &ModeInfo, colors: &[Rgb]) -> ModeSettings {
        let mut settings = mode.defaults.clone();

        if mode.has_mode_colors() {
            settings.colors = colors.to_vec();
        }

        settings
    }

    fn keyboard_with(log: &Log) -> KeyboardDevice<Recorder> {
        KeyboardDevice {
            info: keyboard_info(&node(KEYBOARD_VID, KEYBOARD_PID, 3, 0xFF00, 1)),
            node: Recorder(log.clone()),
            pause: Duration::ZERO,
        }
    }

    fn mouse_with(log: &Log) -> MouseDevice<Recorder> {
        MouseDevice {
            info: mouse_info(&node(MOUSE_VID, MOUSE_PID, 0, 1, 2)),
            node: Recorder(log.clone()),
            activated: false,
        }
    }

    fn mode_index(modes: &[ModeInfo], name: &str) -> usize {
        crate::mode::find_mode(modes, name).unwrap()
    }

    #[test]
    fn keyboard_mode_list_matches_openrgb() {
        let modes = keyboard_modes();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert_eq!(
            names,
            [
                "Direct",
                "Static",
                "Breathing",
                "Spectrum Cycle",
                "Reactive",
                "Wave",
                "Ripple",
                "Star",
                "Scan",
                "Rhythm",
                "Rain",
                "Snake",
                "Off"
            ]
        );
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0x0B, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0x0A, 0x0C]
        );
        assert!(check_modes(&modes).is_empty());
        // Nothing is saved automatically, and the keyboard never needs the
        // whole device
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));

        let direct = &modes[0];
        assert!(!direct.has_speed() && !direct.has_brightness());
        assert_eq!(direct.defaults.color_mode, ColorMode::PerLed);

        let off = &modes[12];
        assert_eq!(off.flags, ModeFlags::NONE);

        let spectrum = &modes[3];
        assert!(spectrum.has_speed() && spectrum.has_brightness());
        assert!(!spectrum.has_mode_colors());
        assert_eq!(spectrum.defaults.color_mode, ColorMode::None);

        let static_mode = &modes[1];
        assert!(!static_mode.has_speed());
        assert_eq!(static_mode.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(static_mode.color_modes(), [ColorMode::ModeSpecific]);

        for mode in &modes[2..12] {
            if mode.name == "Spectrum Cycle" {
                continue;
            }

            assert_eq!(
                (mode.speed_min, mode.speed_max),
                (0x0A, 0x01),
                "{}",
                mode.name
            );
            assert_eq!(mode.defaults.speed, 5);
            assert_eq!(
                mode.color_modes(),
                [ColorMode::ModeSpecific, ColorMode::Random]
            );
            assert_eq!(mode.defaults.color_mode, ColorMode::ModeSpecific);
            assert_eq!((mode.colors_min, mode.colors_max), (1, 1));
            assert_eq!(
                (
                    mode.brightness_min,
                    mode.brightness_max,
                    mode.defaults.brightness
                ),
                (0, 100, 100)
            );
        }

        assert_eq!(
            modes[5].directions(),
            [
                Direction::Left,
                Direction::Right,
                Direction::Up,
                Direction::Down
            ]
        );
        assert_eq!(modes[8].directions().len(), 6);
        assert!(modes[2].directions().is_empty());
    }

    #[test]
    fn keyboard_mode_packets_follow_openrgb() {
        let color = [Rgb::new(1, 2, 3)];
        let static_packet = keyboard_mode_packet(0, 5, 100, Direction::Left, false, &color);

        assert_eq!(static_packet.len(), 65);
        assert_eq!(&static_packet[..9], &[0, 0x14, 0x2C, 0, 0, 5, 100, 0, 4]);
        assert_eq!(&static_packet[9..13], &[0, 1, 2, 3]);
        assert!(static_packet[13..].iter().all(|&byte| byte == 0));

        // Breathing, random colours, direction map for every direction
        let packet = keyboard_mode_packet(1, 2, 50, Direction::Left, true, &color);
        assert_eq!(&packet[3..9], &[1, 0, 2, 50, 1, 4]);
        assert_eq!(&packet[10..13], &[1, 2, 3]);

        for (direction, value) in [
            (Direction::Left, 4),
            (Direction::Right, 0),
            (Direction::Up, 6),
            (Direction::Down, 2),
            (Direction::Horizontal, 11),
            (Direction::Vertical, 12),
        ] {
            let packet = keyboard_mode_packet(7, 5, 100, direction, false, &color);
            assert_eq!(packet[8], value);
        }

        // Spectrum Cycle always sets random and sends no colour
        let packet = keyboard_mode_packet(2, 3, 80, Direction::Left, false, &[]);
        assert_eq!(&packet[3..9], &[2, 0, 3, 80, 1, 4]);
        assert!(packet[9..].iter().all(|&byte| byte == 0));

        // Rhythm: random is 2
        let packet = keyboard_mode_packet(8, 5, 100, Direction::Left, true, &color);
        assert_eq!(packet[7], 2);
        assert_eq!(&packet[10..13], &[1, 2, 3]);

        // Off: the mode byte and the settings only
        let packet = keyboard_mode_packet(0x0C, 0, 0, Direction::Left, false, &[]);
        assert_eq!(&packet[..9], &[0, 0x14, 0x2C, 0x0C, 0, 0, 0, 0, 4]);
        assert!(packet[9..].iter().all(|&byte| byte == 0));

        // Ripple and Scan send the colours with time stamps
        let packet = keyboard_mode_packet(5, 5, 100, Direction::Left, false, &color);
        assert_eq!(packet[9], 0);
        assert_eq!(packet[10], 1);
        assert_eq!(&packet[11..15], &[100, 1, 2, 3]);
        assert!(packet[15..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn wave_expands_its_colour_to_five() {
        assert_eq!(
            wave_colors(Rgb::new(255, 0, 0)),
            [
                Rgb::new(255, 0, 0),
                Rgb::new(127, 0, 0),
                Rgb::new(31, 0, 0),
                Rgb::new(127, 0, 0),
                Rgb::new(255, 0, 0)
            ]
        );
        // Grey stays grey
        assert_eq!(wave_colors(Rgb::new(80, 80, 80))[1], Rgb::new(40, 40, 40));

        let log: Log = Arc::default();
        let mut device = keyboard_with(&log);
        let modes = device.modes();
        let index = mode_index(&modes, "Wave");
        let mut settings = settings_for(&modes[index], &[Rgb::new(255, 0, 0)]);

        settings.direction = Direction::Down;
        device.set_mode(index, &settings, &[]).unwrap();

        let log = log.lock().unwrap();
        assert_eq!(log.len(), 1);

        let (kind, packet) = &log[0];
        assert_eq!(*kind, "output");
        assert_eq!(&packet[..9], &[0, 0x14, 0x2C, 4, 0, 5, 100, 0, 2]);
        // Data byte 2, five colours every 20 percent
        assert_eq!(packet[9], 2);
        assert_eq!(packet[10], 5);
        assert_eq!(&packet[11..15], &[20, 255, 0, 0]);
        assert_eq!(&packet[15..19], &[40, 127, 0, 0]);
        assert_eq!(&packet[19..23], &[60, 31, 0, 0]);
        assert_eq!(&packet[23..27], &[80, 127, 0, 0]);
        assert_eq!(&packet[27..31], &[100, 255, 0, 0]);

        // Rainbow colours: random is 2 and the single colour is sent
        drop(log);
        let log2: Log = Arc::default();
        let mut device = keyboard_with(&log2);
        let mut settings = settings_for(&modes[index], &[Rgb::new(9, 8, 7)]);

        settings.color_mode = ColorMode::Random;
        device.set_mode(index, &settings, &[]).unwrap();

        let packet = log2.lock().unwrap()[0].1.clone();
        assert_eq!(packet[7], 2);
        assert_eq!(packet[9], 2);
        assert_eq!(packet[10], 1);
        assert_eq!(&packet[11..15], &[100, 9, 8, 7]);
    }

    #[test]
    fn keyboard_set_mode_sends_one_packet_or_the_direct_ones() {
        let log: Log = Arc::default();
        let mut device = keyboard_with(&log);
        let modes = device.modes();

        // Direct: the colour packets, no mode packet
        let direct = settings_for(&modes[0], &[]);
        device
            .set_mode(0, &direct, &[Rgb::new(1, 2, 3); 113])
            .unwrap();
        assert_eq!(log.lock().unwrap().len(), 9);
        assert!(log
            .lock()
            .unwrap()
            .iter()
            .all(|(_, packet)| packet[3] == 0x0B));

        log.lock().unwrap().clear();

        let index = mode_index(&modes, "Static");
        let settings = settings_for(&modes[index], &[Rgb::new(10, 20, 30)]);
        device.set_mode(index, &settings, &[]).unwrap();

        let log = log.lock().unwrap();
        assert_eq!(log.len(), 1);
        assert_eq!(log[0].0, "output");
        assert_eq!(log[0].1.len(), 65);
        assert_eq!(
            &log[0].1[..13],
            &[0, 0x14, 0x2C, 0, 0, 0, 100, 0, 4, 0, 10, 20, 30]
        );
        // No save report anywhere
        assert!(log.iter().all(|(_, packet)| packet[1] != 0x12));
        drop(log);

        assert!(device.set_mode(13, &settings, &[]).is_err());
    }

    #[test]
    fn mouse_mode_list_matches_openrgb() {
        let modes = mouse_modes();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert_eq!(names, ["Direct", "Off", "Breathing", "Swift", "Flow"]);
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [1, 0, 2, 4, 3]
        );
        assert!(check_modes(&modes).is_empty());

        let direct = &modes[0];
        assert_eq!(direct.defaults.color_mode, ColorMode::PerLed);
        assert_eq!(
            (
                direct.brightness_min,
                direct.brightness_max,
                direct.defaults.brightness
            ),
            (0, 255, 255)
        );
        assert!(!direct.has_speed());

        let off = &modes[1];
        assert!(off.has_brightness() && !off.has_speed());
        assert_eq!((off.brightness_min, off.brightness_max), (0, 0));
        assert_eq!(off.defaults.color_mode, ColorMode::None);

        for (name, slowest) in [("Breathing", 0x0F), ("Swift", 0x2F), ("Flow", 0x0F)] {
            let mode = &modes[mode_index(&modes, name)];

            assert_eq!(
                (mode.speed_min, mode.speed_max, mode.defaults.speed),
                (slowest, 0, 0)
            );
            assert_eq!((mode.colors_min, mode.colors_max), (7, 7));
            assert_eq!(mode.defaults.colors.len(), 7);
            assert_eq!(mode.color_modes(), [ColorMode::ModeSpecific]);
            assert_eq!(mode.defaults.brightness, 255);
        }

        assert_eq!(modes[4].directions(), [Direction::Left, Direction::Right]);
        assert!(modes[2].directions().is_empty());
    }

    #[test]
    fn mouse_activation_reports() {
        assert_eq!(
            mouse_activate(1, 0),
            [0, 0xC4, 0x0F, 0, 0x55, 0x00, 0, 0, 0]
        );
        assert_eq!(
            mouse_activate(0, 0),
            [0, 0xC4, 0x0F, 0, 0x77, 0x01, 0, 0, 0]
        );
        assert_eq!(
            mouse_activate(0, 0x09),
            [0, 0xC4, 0x0F, 0, 0x77, 0x01, 9, 0, 0]
        );
        assert_eq!(
            mouse_activate(2, 0x0B),
            [0, 0xC4, 0x0F, 0, 0xE6, 0x00, 0x0B, 0, 0]
        );
        assert_eq!(mouse_activate(0, 2)[4], 0x77);
        assert_eq!(mouse_activate(2, 4)[4], 0xE6);
    }

    #[test]
    fn mouse_breathing_data_reports() {
        let colors: Vec<Rgb> = (0..7)
            .map(|i| Rgb::new(i * 10 + 1, i * 10 + 2, i * 10 + 3))
            .collect();
        let reports = mouse_mode_data_reports(0, 2, &colors, 0x80, 0x03);

        // 7 colours of 3 reports, the speed, 7 brightness reports, apply
        assert_eq!(reports.len(), 21 + 1 + 7 + 1);
        assert_eq!(reports[0], [0, 0xC4, 0x0F, 0, 0x85, 0x01, 1, 0, 0]);
        assert_eq!(reports[1], [0, 0xC4, 0x0F, 0, 0x86, 0x01, 2, 0, 0]);
        assert_eq!(reports[2], [0, 0xC4, 0x0F, 0, 0x87, 0x01, 3, 0, 0]);
        assert_eq!(reports[3], [0, 0xC4, 0x0F, 0, 0x89, 0x01, 11, 0, 0]);
        assert_eq!(
            reports[20],
            [0, 0xC4, 0x0F, 0, 0x85 + 24 + 2, 0x01, 63, 0, 0]
        );
        assert_eq!(reports[21], [0, 0xC4, 0x0F, 0, 0x7C, 0x01, 3, 0, 0]);
        assert_eq!(reports[22], [0, 0xC4, 0x0F, 0, 0x84, 0x01, 0x80, 0, 0]);
        assert_eq!(reports[23][4], 0x88);
        assert_eq!(reports[28][4], 0x84 + 24);
        assert_eq!(reports[29], [0, 0xC4, 0x03, 0x03, 0x03, 0, 0, 0, 0]);
    }

    #[test]
    fn mouse_breathing_logo_wraps_to_the_next_page() {
        let colors = [Rgb::new(1, 2, 3); 7];
        let reports = mouse_mode_data_reports(2, 2, &colors, 0xFF, 0);

        // Colours at F4, F8, FC, then 00 on the page byte 1
        assert_eq!((reports[0][4], reports[0][5]), (0xF4, 0));
        assert_eq!((reports[3][4], reports[3][5]), (0xF8, 0));
        assert_eq!((reports[8][4], reports[8][5]), (0xFE, 0));
        assert_eq!((reports[9][4], reports[9][5]), (0x00, 1));
        assert_eq!((reports[11][4], reports[11][5]), (0x02, 1));
        assert_eq!((reports[20][4], reports[20][5]), (0x0E, 1));
        // Speed
        assert_eq!((reports[21][4], reports[21][5]), (0xEB, 0));
        // Brightness at F3, F7, FB, FF, then 03 on page 1
        assert_eq!((reports[22][4], reports[22][5]), (0xF3, 0));
        assert_eq!((reports[25][4], reports[25][5]), (0xFF, 0));
        assert_eq!((reports[26][4], reports[26][5]), (0x03, 1));
        assert_eq!((reports[28][4], reports[28][5]), (0x0B, 1));
    }

    #[test]
    fn mouse_swift_scales_the_bottom_zone_speed() {
        let colors = [Rgb::new(1, 2, 3); 7];
        let bottom = mouse_mode_data_reports(0, 4, &colors, 0xFF, 0x10);
        let wheel = mouse_mode_data_reports(1, 4, &colors, 0xFF, 0x10);

        assert_eq!(bottom[0], [0, 0xC4, 0x0F, 0, 0xB0, 0x01, 1, 0, 0]);
        assert_eq!(bottom[21], [0, 0xC4, 0x0F, 0, 0xAD, 0x01, 51, 0, 0]);
        assert_eq!(bottom[22], [0, 0xC4, 0x0F, 0, 0xAF, 0x01, 0xFF, 0, 0]);
        assert_eq!(wheel[0][4], 0x8E);
        assert_eq!(wheel[0][5], 0x00);
        assert_eq!(wheel[21], [0, 0xC4, 0x0F, 0, 0x8B, 0x00, 0x10, 0, 0]);

        // The scale wraps like an unsigned char
        let fast = mouse_mode_data_reports(0, 4, &colors, 0xFF, 0x00);
        assert_eq!(fast[21][6], 3);
    }

    #[test]
    fn mouse_breathing_and_swift_cover_all_zones() {
        let log: Log = Arc::default();
        let mut device = mouse_with(&log);
        let modes = device.modes();
        let index = mode_index(&modes, "Breathing");
        let colors = [Rgb::new(5, 6, 7); 7];
        let settings = settings_for(&modes[index], &colors);

        device.set_mode(index, &settings, &[Rgb::BLACK; 3]).unwrap();

        let log = log.lock().unwrap();
        // Three zones: one activation and 30 data reports each
        assert_eq!(log.len(), 3 * 31);
        assert!(log
            .iter()
            .all(|(kind, report)| *kind == "feature" && report.len() == 9 && report[0] == 0));
        assert_eq!(log[0].1, [0, 0xC4, 0x0F, 0, 0x77, 0x01, 2, 0, 0]);
        assert_eq!(log[31].1, [0, 0xC4, 0x0F, 0, 0x55, 0x00, 2, 0, 0]);
        assert_eq!(log[62].1, [0, 0xC4, 0x0F, 0, 0xE6, 0x00, 2, 0, 0]);
        assert_eq!(log[1].1[4], 0x85);
        assert_eq!(log[31 + 1].1[4], 0x63);
    }

    #[test]
    fn mouse_flow_skips_the_wheel() {
        let log: Log = Arc::default();
        let mut device = mouse_with(&log);
        let modes = device.modes();
        let index = mode_index(&modes, "Flow");
        let mut settings = settings_for(&modes[index], &[Rgb::new(5, 6, 7); 7]);

        device.set_mode(index, &settings, &[Rgb::BLACK; 3]).unwrap();

        {
            let log = log.lock().unwrap();
            assert_eq!(log.len(), 3 + 2 * 30);
            assert_eq!(log[0].1, [0, 0xC4, 0x0F, 0, 0x77, 0x01, 0x09, 0, 0]);
            // The wheel is switched off
            assert_eq!(log[1].1, [0, 0xC4, 0x0F, 0, 0x55, 0x00, 0x00, 0, 0]);
            assert_eq!(log[2].1, [0, 0xC4, 0x0F, 0, 0xE6, 0x00, 0x09, 0, 0]);
            assert_eq!(log[3].1[4], 0xB0);
            assert_eq!(log[3 + 30].1[4], 0x1F);
            assert_eq!(log[3 + 29].1, [0, 0xC4, 0x03, 0x03, 0x03, 0, 0, 0, 0]);
        }

        log.lock().unwrap().clear();
        settings.direction = Direction::Right;
        device.set_mode(index, &settings, &[Rgb::BLACK; 3]).unwrap();
        assert_eq!(log.lock().unwrap()[0].1[6], 0x0B);
    }

    #[test]
    fn mouse_off_and_direct_modes() {
        let log: Log = Arc::default();
        let mut device = mouse_with(&log);
        let modes = device.modes();
        let colors = [
            Rgb::new(255, 0, 0),
            Rgb::new(0, 255, 0),
            Rgb::new(0, 0, 255),
        ];

        // Off: one activation per zone
        let off = settings_for(&modes[1], &[]);
        device.set_mode(1, &off, &colors).unwrap();
        {
            let log = log.lock().unwrap();
            assert_eq!(log.len(), 3);
            assert_eq!(log[0].1, [0, 0xC4, 0x0F, 0, 0x77, 0x01, 0, 0, 0]);
            assert_eq!(log[1].1, [0, 0xC4, 0x0F, 0, 0x55, 0x00, 0, 0, 0]);
            assert_eq!(log[2].1, [0, 0xC4, 0x0F, 0, 0xE6, 0x00, 0, 0, 0]);
        }

        // Colours afterwards activate the direct mode again
        device.set_colors(&colors).unwrap();
        assert_eq!(log.lock().unwrap().len(), 3 + 3 + 12);
        log.lock().unwrap().clear();

        // Direct: activation, then the colours with the mode's brightness
        let mut direct = settings_for(&modes[0], &[]);
        direct.brightness = 0x40;
        device.set_mode(0, &direct, &colors).unwrap();

        let log = log.lock().unwrap();
        assert_eq!(log.len(), 3 + 12);
        assert_eq!(log[0].1, [0, 0xC4, 0x0F, 0, 0x77, 0x01, 1, 0, 0]);
        assert_eq!(log[3].1, [0, 0xC4, 0x0F, 0, 0x79, 0x01, 255, 0, 0]);
        assert_eq!(log[6].1, [0, 0xC4, 0x0F, 0, 0x78, 0x01, 0x40, 0, 0]);
        drop(log);

        assert!(device.set_mode(0, &direct, &colors[..2]).is_err());
        assert!(device.set_mode(5, &direct, &colors).is_err());
    }

    fn take(log: &Log) -> Vec<(&'static str, Vec<u8>)> {
        std::mem::take(&mut *log.lock().unwrap())
    }

    #[test]
    fn keyboard_set_colors_after_mode_sends_the_direct_packets() {
        let colors: Vec<Rgb> = (0..113).map(|i| Rgb::new(i as u8, 5, 6)).collect();

        let fresh_log: Log = Arc::default();
        keyboard_with(&fresh_log).set_colors(&colors).unwrap();
        let expected = take(&fresh_log);

        let log: Log = Arc::default();
        let mut device = keyboard_with(&log);
        let modes = device.modes();

        for name in ["Static", "Breathing", "Wave", "Off"] {
            let index = mode_index(&modes, name);
            let settings = settings_for(&modes[index], &[Rgb::new(1, 2, 3)]);
            device.set_mode(index, &settings, &colors).unwrap();
            assert_eq!(take(&log).len(), 1, "{name}");

            // The direct packets carry the direct mode byte themselves, so
            // they end whatever effect ran
            device.set_colors(&colors).unwrap();
            let sent = take(&log);
            assert_eq!(sent, expected, "{name}");
            assert!(sent.iter().all(|(_, packet)| packet[3] == 0x0B));
        }
    }

    #[test]
    fn mouse_set_colors_after_mode_activates_direct_mode_again() {
        let colors = [
            Rgb::new(255, 0, 0),
            Rgb::new(0, 255, 0),
            Rgb::new(0, 0, 255),
        ];

        let fresh_log: Log = Arc::default();
        mouse_with(&fresh_log).set_colors(&colors).unwrap();
        let expected = take(&fresh_log);
        assert_eq!(expected.len(), 3 + 12);

        let log: Log = Arc::default();
        let mut device = mouse_with(&log);
        let modes = device.modes();
        // Whatever ran last, even after a Direct mode that dimmed the zones
        device.set_colors(&colors).unwrap();
        take(&log);

        for name in ["Breathing", "Swift", "Flow", "Off", "Direct"] {
            let index = mode_index(&modes, name);
            let mut settings = settings_for(&modes[index], &[Rgb::new(9, 9, 9); 7]);
            settings.brightness = 0x10;
            device.set_mode(index, &settings, &colors).unwrap();
            take(&log);

            device.set_colors(&colors).unwrap();
            let sent = take(&log);

            if name == "Direct" {
                // Already in the direct mode: only the colours, full brightness
                assert_eq!(sent, expected[3..], "{name}");
            } else {
                assert_eq!(sent, expected, "{name}");
            }
        }
    }

    #[test]
    fn detection_filters_match_openrgb() {
        assert!(is_keyboard_node(&node(0x060B, 0x7010, 3, 0xFF00, 1)));
        assert!(!is_keyboard_node(&node(0x060B, 0x7010, 2, 0xFF00, 1)));
        assert!(!is_keyboard_node(&node(0x060B, 0x7010, 3, 0xFF00, 2)));
        assert!(!is_keyboard_node(&node(0x12CF, 0x7010, 3, 0xFF00, 1)));
        assert!(is_mouse_node(&node(0x12CF, 0x0412, 0, 0x0001, 2)));
        assert!(!is_mouse_node(&node(0x12CF, 0x0412, 1, 0x0001, 2)));
        assert!(!is_mouse_node(&node(0x12CF, 0x0412, 0, 0x0001, 6)));
        assert!(!is_mouse_node(&node(0x060B, 0x0412, 0, 0x0001, 2)));
    }

    #[test]
    fn device_info_layouts() {
        let keyboard = keyboard_info(&node(KEYBOARD_VID, KEYBOARD_PID, 3, 0xFF00, 1));
        assert_eq!(keyboard.kind, DeviceKind::Keyboard);
        assert_eq!(keyboard.led_count(), 113);
        assert_eq!(keyboard.driver, "cougar_keyboard");
        assert!(keyboard.id.starts_with("hid:060b:7010:"));

        let mouse = mouse_info(&node(MOUSE_VID, MOUSE_PID, 0, 1, 2));
        assert_eq!(mouse.kind, DeviceKind::Mouse);
        let names: Vec<&str> = mouse.zones.iter().map(|zone| zone.name.as_str()).collect();
        assert_eq!(names, ["Bottom", "Mouse wheel", "Logo"]);
        assert!(mouse.zones.iter().all(|zone| zone.led_count == 1));
    }

    #[test]
    fn driver_names() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        assert_eq!(names, ["cougar_keyboard", "cougar_revenger_st"]);
    }
}
