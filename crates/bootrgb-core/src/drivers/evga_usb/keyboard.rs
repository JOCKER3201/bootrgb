// SPDX-License-Identifier: GPL-2.0-or-later
//
//! EVGA Z15 and Z20 keyboards.
//!
//! Ported from OpenRGB 1.1 `EVGAKeyboardController` (Chris M (Dr_No)).
//!
//! # Detection
//!
//! Nodes of vendor 0x3842 with product 0x260E or 0x2608 ("EVGA Z15
//! Keyboard") or 0x260A or 0x2610 ("EVGA Z20 Keyboard"), USB interface 1,
//! usage page 0x0008 usage 0x4B. The node is only opened; no report is sent
//! or read during detection, like OpenRGB's detector.
//!
//! # Zones and LEDs
//!
//! One zone `Keyboard` with the 108 keys of a full size board (OpenRGB's
//! 6 x 21 matrix, here a plain list). The Z20 adds `Right Side LEDs` (9),
//! `Left Side LEDs` (9) and `Macro Keys` (6: the feature button and macro
//! keys 1 to 5). [`KEYBOARD_LED_NAMES`] holds the OpenRGB LED name of every
//! colour index.
//!
//! # Direct mode
//!
//! OpenRGB's "Direct" mode is one 792 byte feature report with report id 6:
//! `06 EA 02 01`, the checksum at byte 7 (0 minus the sum of bytes 8 to
//! 791), and from byte 8 four bytes per key slot `<brightness 0xFF> <R> <G>
//! <B>`. The slot of colour index `i` is `SLOT_OF_LED[i]`. No mode packet
//! is needed to enter it.
//!
//! # Lighting modes
//!
//! The ten modes of OpenRGB's `RGBController_EVGAKeyboard`, in its order:
//! Direct (the report above), Static, Breathing, Flashing, Spiral, Rainbow
//! Wave, Star Shining, Typing Lighting, Reactive (Single Key) and Reactive
//! (3x3 Key). Every hardware effect is sent by `DeviceUpdateMode`:
//!
//! 1. when the keyboard was last in Direct mode, the "initialise hardware
//!    modes" report `06 EA 02` (792 bytes, otherwise zero);
//! 2. the same report again (`SetMode` starts with it);
//! 3. the mode select report `07 EA 02 0C`: mode at byte 8, direction at
//!    byte 9, checksum at byte 7 (136 bytes);
//! 4. the colour report `07 EA 02 0C+mode`: zone 0x80 (all keys) at byte 8,
//!    speed (little endian, times 100, times 10 for the reactive modes) at
//!    bytes 24 and 25, then the colours as `<brightness> <R> <G> <B>` (Static
//!    from byte 24, Breathing as `0A <brightness> <R> <G> <B>` from byte 26,
//!    Flashing from byte 33 after `0A 0A FF`, the others from byte 27).
//!    Star Shining puts the brightness at byte 26 and the reactive modes
//!    use `0C+6` where Star Shining uses `0C+7` (EVGA's own numbering).
//!
//! Random colours are generated in software, like OpenRGB does: one random
//! colour for every colour slot of the mode.
//!
//! The three reactive modes share protocol value 7 and differ in the
//! direction byte: Typing Lighting sends 0, Reactive (Single Key) 1 and
//! Reactive (3x3 Key) 2 (OpenRGB gives them the initial directions left,
//! right and up, without offering a direction). The two "Reactive" modes
//! have a speed in the protocol but OpenRGB does not offer it (no speed
//! flag), so they always run at the normal speed, as in OpenRGB.
//!
//! OpenRGB's `MODE_FLAG_MANUAL_SAVE` and its "save mode" report (`04 EA 02
//! 12`) are not ported: the library never saves. None of the keyboard modes
//! stores itself in the firmware. OpenRGB's named colours (`COLOR_RED`, ...)
//! are `0xRRGGBB` constants used as `0x00BBGGRR` values, so its default
//! effect colours come out with red and blue swapped; the named colours
//! are used here, as intended.
//!
//! # Differences from OpenRGB
//!
//! - OpenRGB's constructor sends two "sleep time" reports (feature 0x1B and
//!   0x03 with minutes = 0, which disables the lighting sleep timer). They
//!   are not part of detection here; they go out once before the first
//!   `set_colors` or `set_mode` of a device, so listing or a dry run never
//!   writes.
//! - OpenRGB reads each mode's stored settings from the keyboard in its
//!   constructor (`GetStatus`, commented out in 1.1, which also leaves the
//!   initial colours black); the initial settings here are the defaults
//!   OpenRGB's constructor sets.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use std::time::{SystemTime, UNIX_EPOCH};

use super::{
    detect_hid, find_registration, import_config, resolve_import, Registration, Transport, VENDOR,
};

pub const DRIVER_NAME: &str = "evga_usb_keyboard";

pub const Z15_ISO_PID: u16 = 0x260E;
pub const Z15_ANSI_PID: u16 = 0x2608;
pub const Z20_ANSI_PID: u16 = 0x260A;
pub const Z20_UK_PID: u16 = 0x2610;

/// The four `REGISTER_HID_DETECTOR_IPU` entries.
pub const REGISTRATIONS: [Registration; 4] = [
    Registration {
        name: "EVGA Z15 Keyboard",
        product_id: Z15_ISO_PID,
        interface: 1,
        usage_page: 0x08,
        usage: 0x4B,
    },
    Registration {
        name: "EVGA Z15 Keyboard",
        product_id: Z15_ANSI_PID,
        interface: 1,
        usage_page: 0x08,
        usage: 0x4B,
    },
    Registration {
        name: "EVGA Z20 Keyboard",
        product_id: Z20_ANSI_PID,
        interface: 1,
        usage_page: 0x08,
        usage: 0x4B,
    },
    Registration {
        name: "EVGA Z20 Keyboard",
        product_id: Z20_UK_PID,
        interface: 1,
        usage_page: 0x08,
        usage: 0x4B,
    },
];

/// Keys of a full size board (`EVGA_KEYBOARD_FULL_SIZE_KEYCOUNT`).
pub const FULL_SIZE_KEYS: usize = 108;
/// LEDs the Z20 adds (`EVGA_KEYBOARD_Z20_EXTRA_KEYS`).
pub const Z20_EXTRA_KEYS: usize = 24;
/// Total LEDs of a Z20.
pub const Z20_LEDS: usize = FULL_SIZE_KEYS + Z20_EXTRA_KEYS;

/// Report ids and sizes (`EVGA_KEYBOARD_CONTROLLER_ID_N_SIZE`).
const ID_6_SIZE: usize = 792;
const ID_7_SIZE: usize = 136;
const BRIGHTNESS_MAX: u8 = 0xFF;
const BRIGHTNESS_MIN: u8 = 0x00;
const CRC_BYTE: usize = 7;
const PAYLOAD_BYTE: usize = 8;
const MODE_BYTE: usize = 3;
const ZONE_BYTE: usize = 8;
const DIRECTION_BYTE: usize = 9;
const SPEED_LSB: usize = 24;
const SPEED_MSB: usize = 25;
const COLORS_SIZE_BYTE: usize = 26;

/// `EVGA_Keyboard_Controller_Modes`.
pub const MODE_STATIC: u8 = 0x01;
pub const MODE_BREATHING: u8 = 0x02;
pub const MODE_PULSE: u8 = 0x03;
pub const MODE_SPIRAL: u8 = 0x04;
pub const MODE_RAINBOW: u8 = 0x05;
pub const MODE_STAR: u8 = 0x06;
pub const MODE_TRIGGER: u8 = 0x07;
pub const MODE_DIRECT: u8 = 0xFF;

/// `EVGA_KEYBOARD_CONTROLLER_ZONE_ALL_KEYS`.
const ZONE_ALL_KEYS: u8 = 1 << 7;

/// `EVGA_Keyboard_Controller_Speed`: the protocol counts a delay, so the
/// slowest speed is the largest number.
pub const SPEED_SLOWEST: u32 = 0x64;
pub const SPEED_SLOWISH: u32 = 0x3E;
pub const SPEED_NORMAL: u32 = 0x32;
pub const SPEED_FASTEST: u32 = 0x05;

/// OpenRGB `direction_map`: the protocol direction byte of each OpenRGB
/// direction (left, right, up, down), indexed by the protocol mode. Spiral
/// (4): left = 1, right = 0; Rainbow Wave (5); the reactive modes (7) pick
/// their kind: 0 Typing, 1 Single Key, 2 3x3 Key.
const DIRECTION_MAP: [[u8; 4]; 8] = [
    [0, 0, 0, 0],
    [0, 0, 0, 0],
    [0, 0, 0, 0],
    [0, 0, 0, 0],
    [1, 0, 0, 0],
    [3, 2, 0, 1],
    [0, 0, 0, 0],
    [0, 1, 2, 0],
];

/// The default colours of the effects that cycle through the rainbow
/// (`COLOR_RED`, `COLOR_DARKORANGE`, `COLOR_YELLOW`, `COLOR_LIME`,
/// `COLOR_BLUE`, `COLOR_DARKVIOLET`, `COLOR_MAGENTA`).
const RAINBOW: [Rgb; 7] = [
    Rgb::new(0xFF, 0x00, 0x00),
    Rgb::new(0xFF, 0x8C, 0x00),
    Rgb::new(0xFF, 0xFF, 0x00),
    Rgb::new(0x00, 0xFF, 0x00),
    Rgb::new(0x00, 0x00, 0xFF),
    Rgb::new(0x94, 0x00, 0xD3),
    Rgb::new(0xFF, 0x00, 0xFF),
];

/// The Z20 extra zones: name and LED count.
pub const Z20_EXTRA_ZONES: [(&str, usize); 3] = [
    ("Right Side LEDs", 9),
    ("Left Side LEDs", 9),
    ("Macro Keys", 6),
];

/// OpenRGB's `led_names`, the name of every colour index: 108 keys, then
/// the Z20 side LEDs and macro keys.
pub const KEYBOARD_LED_NAMES: [&str; Z20_LEDS] = [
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
    "Key: Right Alt",
    "Key: Right Fn",
    "Key: Menu",
    "Key: Right Control",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Right Arrow",
    "Key: Num Lock",
    "Key: Number Pad /",
    "Key: Number Pad *",
    "Key: Number Pad -",
    "Key: Number Pad +",
    "Key: Number Pad Enter",
    "Key: Number Pad 1",
    "Key: Number Pad 2",
    "Key: Number Pad 3",
    "Key: Number Pad 4",
    "Key: Number Pad 5",
    "Key: Number Pad 6",
    "Key: Number Pad 7",
    "Key: Number Pad 8",
    "Key: Number Pad 9",
    "Key: Number Pad 0",
    "Key: Number Pad .",
    "Key: Media Previous",
    "Key: Media Play/Pause",
    "Key: Media Next",
    "Key: Media Mute",
    "Key: Right LED 1",
    "Key: Right LED 2",
    "Key: Right LED 3",
    "Key: Right LED 4",
    "Key: Right LED 5",
    "Key: Right LED 6",
    "Key: Right LED 7",
    "Key: Right LED 8",
    "Key: Right LED 9",
    "Key: Left LED 1",
    "Key: Left LED 2",
    "Key: Left LED 3",
    "Key: Left LED 4",
    "Key: Left LED 5",
    "Key: Left LED 6",
    "Key: Left LED 7",
    "Key: Left LED 8",
    "Key: Left LED 9",
    "Key: Feature Button",
    "Key: Macro 1",
    "Key: Macro 2",
    "Key: Macro 3",
    "Key: Macro 4",
    "Key: Macro 5",
];

/// OpenRGB `packet_map`: the key slot in the direct packet of every colour
/// index.
pub const SLOT_OF_LED: [u8; Z20_LEDS] = [
    // 0: Esc F1-F9
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, //
    // 10: F10-F12 Prt Scr Pause, ` 1 2 3
    11, 12, 13, 14, 15, 16, 22, 23, 24, 25, //
    // 20: 4-0 - = Bksp
    26, 27, 28, 29, 30, 31, 32, 33, 34, 35, //
    // 30: Ins Home PgUp Tab Q-Y
    36, 37, 38, 44, 45, 46, 47, 48, 49, 50, //
    // 40: U I O P [ ] \ Del End PgDn
    51, 52, 53, 54, 55, 56, 57, 58, 59, 60, //
    // 50: Caps A-L
    66, 67, 68, 69, 70, 71, 72, 73, 74, 75, //
    // 60: ; ' Enter LShift Z-N
    76, 77, 78, 83, 84, 85, 86, 87, 88, 89, //
    // 70: M , . / RShift Up LCtrl LWin LAlt Space
    90, 91, 92, 93, 94, 96, 103, 104, 105, 106, //
    // 80: RAlt RFn Menu RCtrl Left Down Right NumLk Num/ Num*
    107, 108, 109, 110, 111, 112, 113, 39, 40, 41, //
    // 90: Num- Num+ NumEnter Num1-7
    42, 64, 101, 98, 99, 100, 79, 80, 81, 61, //
    // 100: Num8 Num9 Num0 Num. Prev Play Next Mute, right LEDs 1-2
    62, 63, 114, 115, 18, 19, 20, 118, 176, 177, //
    // 110: right LEDs 3-9, left LEDs 1-3
    178, 179, 180, 181, 182, 183, 184, 160, 161, 162, //
    // 120: left LEDs 4-9, feature button, macro 1-3
    163, 164, 165, 166, 167, 168, 0, 21, 43, 65, //
    // 130: macro 4-5
    82, 102,
];

/// Number of LEDs of the keyboard with this product id.
pub fn led_count(product_id: u16) -> usize {
    if is_z20(product_id) {
        Z20_LEDS
    } else {
        FULL_SIZE_KEYS
    }
}

pub fn is_z20(product_id: u16) -> bool {
    matches!(product_id, Z20_ANSI_PID | Z20_UK_PID)
}

/// The zones of the keyboard with this product id.
pub fn zones(product_id: u16) -> Vec<ZoneInfo> {
    let mut zones = vec![ZoneInfo::fixed("Keyboard", FULL_SIZE_KEYS)];

    if is_z20(product_id) {
        zones.extend(
            Z20_EXTRA_ZONES
                .iter()
                .map(|&(name, leds)| ZoneInfo::fixed(name, leds)),
        );
    }

    zones
}

/// OpenRGB `GetChecksum`: 0 minus the sum of the bytes.
pub fn checksum(data: &[u8]) -> u8 {
    data.iter().fold(0u8, |sum, &byte| sum.wrapping_sub(byte))
}

/// The Direct mode report (`SetLedsDirect`) for `colors`, one per LED.
pub fn direct_packet(colors: &[Rgb]) -> Result<Vec<u8>, Error> {
    if colors.len() > Z20_LEDS {
        return Err(Error::config(format!(
            "an EVGA keyboard has at most {Z20_LEDS} LEDs, got {} colours",
            colors.len()
        )));
    }

    let mut buffer = vec![0u8; ID_6_SIZE];
    buffer[..4].copy_from_slice(&[0x06, 0xEA, 0x02, 0x01]);

    for (color, &slot) in colors.iter().zip(SLOT_OF_LED.iter()) {
        let offset = PAYLOAD_BYTE + usize::from(slot) * 4;

        buffer[offset] = BRIGHTNESS_MAX;
        buffer[offset + 1] = color.r;
        buffer[offset + 2] = color.g;
        buffer[offset + 3] = color.b;
    }

    buffer[CRC_BYTE] = checksum(&buffer[PAYLOAD_BYTE..]);
    Ok(buffer)
}

/// The two reports of `SetSleepTime()` with the timer disabled (0 minutes).
pub fn sleep_time_packets() -> [Vec<u8>; 2] {
    let mut first = vec![0u8; ID_7_SIZE];
    first[..9].copy_from_slice(&[0x07, 0xEA, 0x02, 0x1B, 0x00, 0x00, 0x00, 0xFE, 0x02]);

    // Zone byte 0 and sleep time 0 (little endian in bytes 9 to 11)
    let mut second = vec![0u8; ID_7_SIZE];
    second[..4].copy_from_slice(&[0x07, 0xEA, 0x02, 0x03]);
    second[CRC_BYTE] = checksum(&second[PAYLOAD_BYTE..]);

    [first, second]
}

/// The "initialise hardware modes" report (`SetHWModes`).
pub fn hardware_modes_packet() -> Vec<u8> {
    let mut buffer = vec![0u8; ID_6_SIZE];
    buffer[..3].copy_from_slice(&[0x06, 0xEA, 0x02]);
    buffer
}

/// The mode select report (`SendMode`).
pub fn mode_select_packet(mode: u8, direction: u8) -> Vec<u8> {
    let mut buffer = vec![0u8; ID_7_SIZE];
    buffer[..4].copy_from_slice(&[0x07, 0xEA, 0x02, 0x0C]);
    buffer[ZONE_BYTE] = mode;
    buffer[DIRECTION_BYTE] = direction;
    buffer[CRC_BYTE] = checksum(&buffer[PAYLOAD_BYTE..]);
    buffer
}

/// Writes `<brightness> <R> <G> <B>` for every colour from `offset` on
/// (`FillColours`).
fn fill_colors(buffer: &mut [u8], offset: usize, brightness: u8, colors: &[Rgb]) {
    for (i, color) in colors.iter().enumerate() {
        let at = offset + i * 4;

        buffer[at] = brightness;
        buffer[at + 1] = color.r;
        buffer[at + 2] = color.g;
        buffer[at + 3] = color.b;
    }
}

/// The colour report of a hardware effect (`SendColour`). `direction` is
/// the protocol byte from [`DIRECTION_MAP`].
pub fn mode_color_packet(
    mode: u8,
    speed: u16,
    brightness: u8,
    direction: u8,
    colors: &[Rgb],
) -> Vec<u8> {
    let mut buffer = vec![0u8; ID_7_SIZE];
    buffer[..4].copy_from_slice(&[0x07, 0xEA, 0x02, 0x0C]);

    let speed = speed.wrapping_mul(if mode == MODE_TRIGGER { 10 } else { 100 });
    buffer[MODE_BYTE] = buffer[MODE_BYTE].wrapping_add(mode);
    buffer[ZONE_BYTE] = ZONE_ALL_KEYS;

    // Static mode has no speed, its colour overwrites these bytes
    buffer[SPEED_LSB] = (speed & 0xFF) as u8;
    buffer[SPEED_MSB] = (speed >> 8) as u8;
    // Static, Breathing and Star Shining overwrite this count
    buffer[COLORS_SIZE_BYTE] = colors.len() as u8;

    match mode {
        MODE_STATIC => fill_colors(&mut buffer, 24, brightness, colors),
        MODE_BREATHING => {
            for (i, color) in colors.iter().enumerate() {
                let offset = 26 + i * 5;

                buffer[offset] = 0x0A;
                buffer[offset + 1] = brightness;
                buffer[offset + 2] = color.r;
                buffer[offset + 3] = color.g;
                buffer[offset + 4] = color.b;
            }
        }
        MODE_PULSE => {
            // Bytes 27 to 32 look like a "transition colour" (black)
            buffer[27] = 0x0A;
            buffer[28] = 0x0A;
            buffer[29] = 0xFF;
            fill_colors(&mut buffer, 33, brightness, colors);
        }
        MODE_SPIRAL => {
            buffer[11] = direction;
            fill_colors(&mut buffer, 27, brightness, colors);
        }
        MODE_RAINBOW => {
            buffer[12] = direction;
            fill_colors(&mut buffer, 27, brightness, colors);
        }
        MODE_TRIGGER => {
            // EVGA numbers the reactive and the star mode the other way round
            buffer[MODE_BYTE] = buffer[MODE_BYTE].wrapping_sub(1);
            buffer[12] = direction;
            fill_colors(&mut buffer, 27, brightness, colors);
        }
        MODE_STAR => {
            buffer[MODE_BYTE] = buffer[MODE_BYTE].wrapping_add(1);
            buffer[COLORS_SIZE_BYTE] = brightness;
        }
        _ => {}
    }

    buffer[CRC_BYTE] = checksum(&buffer[PAYLOAD_BYTE..]);
    buffer
}

/// The protocol direction byte of `direction` for the effect `mode`
/// (`direction_map[mode][direction]`).
pub fn direction_byte(mode: u8, direction: Direction) -> u8 {
    let row = DIRECTION_MAP.get(usize::from(mode));
    let column = direction.openrgb_value() as usize;

    row.and_then(|row| row.get(column)).copied().unwrap_or(0)
}

/// A mode with a protocol speed that OpenRGB sets without offering it as a
/// parameter: speed range and initial value, no `SPEED` flag.
fn hidden_speed(mut mode: ModeInfo, min: u32, max: u32, default: u32) -> ModeInfo {
    mode.speed_min = min;
    mode.speed_max = max;
    mode.defaults.speed = default;
    mode
}

/// OpenRGB's mode list, in its order (`MODE_FLAG_MANUAL_SAVE` left out).
pub fn keyboard_modes() -> Vec<ModeInfo> {
    let brightness = |mode: ModeInfo| {
        mode.with_brightness(
            u32::from(BRIGHTNESS_MIN),
            u32::from(BRIGHTNESS_MAX),
            u32::from(BRIGHTNESS_MAX),
        )
    };
    let speed = |mode: ModeInfo| mode.with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL);
    let reactive = |name: &str, direction: Direction| {
        let mode = ModeInfo::new(name, u32::from(MODE_TRIGGER))
            .with_mode_colors(1, 7, &RAINBOW)
            .with_random_colors()
            .with_directions(ModeFlags::NONE, direction);

        hidden_speed(brightness(mode), SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
    };

    vec![
        ModeInfo::new("Direct", u32::from(MODE_DIRECT)).with_per_led_colors(),
        brightness(
            ModeInfo::new("Static", u32::from(MODE_STATIC)).with_mode_colors(1, 1, &[Rgb::BLACK]),
        ),
        speed(brightness(
            ModeInfo::new("Breathing", u32::from(MODE_BREATHING))
                .with_mode_colors(1, 2, &[Rgb::BLACK; 2])
                .with_random_colors(),
        )),
        speed(brightness(
            ModeInfo::new("Flashing", u32::from(MODE_PULSE))
                .with_mode_colors(2, 7, &[Rgb::BLACK; 7])
                .with_random_colors(),
        )),
        speed(brightness(
            ModeInfo::new("Spiral", u32::from(MODE_SPIRAL))
                .with_mode_colors(7, 7, &RAINBOW)
                .with_random_colors()
                .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        )),
        brightness(
            ModeInfo::new("Rainbow Wave", u32::from(MODE_RAINBOW))
                .with_speed(SPEED_SLOWISH, SPEED_FASTEST, SPEED_NORMAL)
                .with_mode_colors(3, 7, &RAINBOW)
                .with_random_colors()
                .with_directions(
                    ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD,
                    Direction::Left,
                ),
        ),
        speed(brightness(ModeInfo::new(
            "Star Shining",
            u32::from(MODE_STAR),
        ))),
        speed(reactive("Typing Lighting", Direction::Left)),
        reactive("Reactive (Single Key)", Direction::Right),
        reactive("Reactive (3x3 Key)", Direction::Up),
    ]
}

/// One random colour for every slot (`rand() % 16777215` in OpenRGB),
/// from a xorshift generator whose state is `state`.
fn random_colors(state: &mut u64, count: usize) -> Vec<Rgb> {
    (0..count)
        .map(|_| {
            *state ^= *state << 13;
            *state ^= *state >> 7;
            *state ^= *state << 17;

            let value = (*state >> 8) % 16_777_215;
            Rgb::new(value as u8, (value >> 8) as u8, (value >> 16) as u8)
        })
        .collect()
}

/// A seed for [`random_colors`] from the clock.
fn clock_seed() -> u64 {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |elapsed| elapsed.as_nanos() as u64);

    nanos | 1
}

pub struct KeyboardDevice<T: Transport> {
    info: DeviceInfo,
    transport: T,
    sleep_disabled: bool,
    /// The protocol value of the mode last sent (`current_mode`); a fresh
    /// device counts as being in Direct mode.
    current_mode: u8,
    random: u64,
}

impl<T: Transport> KeyboardDevice<T> {
    pub fn new(info: DeviceInfo, transport: T) -> KeyboardDevice<T> {
        KeyboardDevice {
            info,
            transport,
            sleep_disabled: false,
            current_mode: MODE_DIRECT,
            random: clock_seed(),
        }
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }

    fn send(&mut self, data: &[u8]) -> Result<(), Error> {
        self.transport
            .send_feature(data)
            .map(|_| ())
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))
    }

    /// Disables the lighting sleep timer once (OpenRGB's `SetSleepTime`).
    fn disable_sleep(&mut self) -> Result<(), Error> {
        if !self.sleep_disabled {
            for report in sleep_time_packets() {
                self.send(&report)?;
            }

            self.sleep_disabled = true;
        }

        Ok(())
    }
}

impl<T: Transport> Device for KeyboardDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        let packet = direct_packet(colors)?;

        self.disable_sleep()?;
        self.send(&packet)?;
        self.current_mode = MODE_DIRECT;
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

        if mode.value == u32::from(MODE_DIRECT) {
            return self.set_colors(colors);
        }

        let value = mode.value as u8;
        let direction = direction_byte(value, settings.direction);
        // Random colours come from software: one for every colour slot
        let mode_colors = if settings.color_mode == ColorMode::Random {
            random_colors(&mut self.random, settings.colors.len())
        } else {
            settings.colors.clone()
        };

        self.disable_sleep()?;

        // `DeviceUpdateMode`: an extra initialisation after Direct mode,
        // then `SetMode`'s own
        if self.current_mode == MODE_DIRECT {
            self.send(&hardware_modes_packet())?;
        }

        self.current_mode = value;
        self.send(&hardware_modes_packet())?;
        self.send(&mode_select_packet(value, direction))?;
        self.send(&mode_color_packet(
            value,
            settings.speed as u16,
            settings.brightness as u8,
            direction,
            &mode_colors,
        ))
    }
}

pub fn is_supported(info: &HidDeviceInfo) -> bool {
    find_registration(&REGISTRATIONS, info).is_some()
}

pub struct KeyboardDriver;

impl KeyboardDriver {
    fn probe(
        &self,
        ctx: &mut DetectContext,
        info: &HidDeviceInfo,
        id: String,
    ) -> Option<Box<dyn Device>> {
        let registration = find_registration(&REGISTRATIONS, info)?;
        let path = info.path.display().to_string();

        let transport = match info.open() {
            Ok(hid) => hid,
            Err(err) => {
                ctx.log(format!("{path}: cannot open: {err}"));
                return None;
            }
        };

        ctx.log(format!(
            "{path}: {} (product 0x{:04x})",
            registration.name, info.product_id
        ));

        let device_info = DeviceInfo {
            id,
            name: registration.name.to_string(),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Keyboard,
            location: info.location(),
            driver: DRIVER_NAME.to_string(),
            zones: zones(info.product_id),
        };

        Some(Box::new(KeyboardDevice::new(device_info, transport)))
    }
}

impl Driver for KeyboardDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_hid(ctx, is_supported, |ctx, info, id| self.probe(ctx, info, id))
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let info = resolve_import(controller, is_supported)?;
        import_config(&info, controller, import_colors(controller))
    }
}

/// Direct mode shows the per-LED colours; Static mode its one mode colour
/// on every LED; the other hardware effects have no static equivalent, so
/// their stored per-LED colours stand in.
fn import_colors(controller: &OpenRgbController) -> Vec<Rgb> {
    let leds: usize = controller.zones.iter().map(|zone| zone.leds_count).sum();
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    match mode {
        Some(mode) if mode.name == "Static" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; leds]
        }
        _ => controller.effective_colors(),
    }
}

#[cfg(test)]
mod tests {
    use super::super::test_support::Recorder;
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, find_mode, ModeChoice};
    use crate::openrgb::OpenRgbMode;
    use std::collections::HashSet;
    use std::path::PathBuf;

    fn device(pid: u16) -> KeyboardDevice<Recorder> {
        let info = DeviceInfo {
            id: "hid:3842:260a:test".into(),
            name: "EVGA Z20 Keyboard".into(),
            vendor: VENDOR.into(),
            kind: DeviceKind::Keyboard,
            location: "HID: /dev/hidraw1".into(),
            driver: DRIVER_NAME.into(),
            zones: zones(pid),
        };
        KeyboardDevice::new(info, Recorder::default())
    }

    #[test]
    fn tables_are_consistent() {
        assert_eq!(KEYBOARD_LED_NAMES.len(), 132);
        assert_eq!(SLOT_OF_LED.len(), 132);

        // Every LED has its own slot and the slot fits the report
        let slots: HashSet<u8> = SLOT_OF_LED.iter().copied().collect();
        assert_eq!(slots.len(), SLOT_OF_LED.len());
        assert!(SLOT_OF_LED
            .iter()
            .all(|&slot| PAYLOAD_BYTE + usize::from(slot) * 4 + 3 < ID_6_SIZE));

        let names: HashSet<&str> = KEYBOARD_LED_NAMES.iter().copied().collect();
        assert_eq!(names.len(), KEYBOARD_LED_NAMES.len());
        assert_eq!(KEYBOARD_LED_NAMES[0], "Key: Escape");
        assert_eq!(KEYBOARD_LED_NAMES[46], "Key: \\ (ANSI)");
        assert_eq!(KEYBOARD_LED_NAMES[107], "Key: Media Mute");
        assert_eq!(KEYBOARD_LED_NAMES[126], "Key: Feature Button");
        assert_eq!(KEYBOARD_LED_NAMES[131], "Key: Macro 5");
        assert_eq!(SLOT_OF_LED[126], 0);
        assert_eq!(SLOT_OF_LED[131], 102);
    }

    #[test]
    fn zones_by_model() {
        let z15 = zones(Z15_ANSI_PID);
        assert_eq!(z15.len(), 1);
        assert_eq!(z15[0].led_count, 108);

        let z20 = zones(Z20_UK_PID);
        let counts: Vec<usize> = z20.iter().map(|zone| zone.led_count).collect();
        assert_eq!(counts, [108, 9, 9, 6]);
        assert_eq!(z20[3].name, "Macro Keys");
        assert_eq!(led_count(Z20_ANSI_PID), 132);
        assert_eq!(led_count(Z15_ISO_PID), 108);
    }

    #[test]
    fn direct_packet_layout() {
        let mut colors = vec![Rgb::BLACK; 108];
        colors[0] = Rgb::new(255, 0, 0); // Escape, slot 1
        colors[107] = Rgb::new(1, 2, 3); // Mute, slot 118

        let packet = direct_packet(&colors).unwrap();

        assert_eq!(packet.len(), 792);
        assert_eq!(&packet[..4], &[0x06, 0xEA, 0x02, 0x01]);
        assert_eq!(&packet[12..16], &[0xFF, 255, 0, 0]);
        assert_eq!(&packet[8 + 118 * 4..8 + 118 * 4 + 4], &[0xFF, 1, 2, 3]);
        // Slot 0 belongs to the Z20 feature button only
        assert_eq!(&packet[8..12], &[0, 0, 0, 0]);
        // The sum of everything after the checksum plus the checksum is 0
        let sum: u32 = packet[8..].iter().map(|&b| u32::from(b)).sum();
        assert_eq!((sum + u32::from(packet[7])) % 256, 0);
    }

    #[test]
    fn checksum_matches_openrgb() {
        assert_eq!(checksum(&[]), 0);
        assert_eq!(checksum(&[0xFF, 0xFF]), 2);
        assert_eq!(checksum(&[1]), 255);
    }

    #[test]
    fn too_many_colors_are_refused() {
        assert!(direct_packet(&vec![Rgb::WHITE; 133]).is_err());
    }

    #[test]
    fn sleep_packets() {
        let [first, second] = sleep_time_packets();

        assert_eq!(first.len(), 136);
        assert_eq!(&first[..9], &[0x07, 0xEA, 0x02, 0x1B, 0, 0, 0, 0xFE, 0x02]);
        assert_eq!(&second[..4], &[0x07, 0xEA, 0x02, 0x03]);
        assert!(second[4..].iter().all(|&b| b == 0));
    }

    #[test]
    fn sleep_timer_is_disabled_once_before_the_first_write() {
        let mut keyboard = device(Z20_ANSI_PID);
        let colors = vec![Rgb::new(9, 8, 7); 132];

        keyboard.set_colors(&colors).unwrap();
        keyboard.set_colors(&colors).unwrap();

        let sent = &keyboard.transport().sent;
        assert_eq!(sent.len(), 4);
        assert_eq!(sent[0][3], 0x1B);
        assert_eq!(sent[1][3], 0x03);
        assert_eq!(sent[2][..4], [0x06, 0xEA, 0x02, 0x01]);
        assert_eq!(sent[3][..4], [0x06, 0xEA, 0x02, 0x01]);
    }

    /// OpenRGB leaves a hardware effect with its Direct report alone (no
    /// extra packet): after any mode, `set_colors` sends the same Direct
    /// report as on a fresh keyboard and the next mode change starts with the
    /// extra initialisation again.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = vec![Rgb::new(9, 8, 7); 132];
        let mut fresh = device(Z20_ANSI_PID);
        fresh.set_colors(&colors).unwrap();
        let direct = fresh.transport().sent.last().unwrap().clone();
        assert_eq!(direct[..4], [0x06, 0xEA, 0x02, 0x01]);

        let modes = keyboard_modes();

        for (index, mode) in modes.iter().enumerate() {
            if mode.value == u32::from(MODE_DIRECT) {
                continue;
            }

            let mut keyboard = device(Z20_ANSI_PID);
            keyboard
                .set_mode(index, &mode.defaults, &colors)
                .unwrap_or_else(|err| panic!("{}: {err}", mode.name));
            keyboard.transport.sent.clear();
            keyboard.set_colors(&colors).unwrap();

            assert_eq!(
                keyboard.transport().sent,
                std::slice::from_ref(&direct),
                "{} must be ended by the next colour write",
                mode.name
            );

            // Back in Direct: the next effect initialises the hardware modes
            // twice, as from a fresh keyboard
            keyboard.transport.sent.clear();
            keyboard.set_mode(index, &mode.defaults, &colors).unwrap();
            assert_eq!(keyboard.transport().sent[0], hardware_modes_packet());
            assert_eq!(keyboard.transport().sent[1], hardware_modes_packet());
        }
    }

    #[test]
    fn wrong_color_count_is_refused() {
        let mut keyboard = device(Z20_ANSI_PID);
        assert!(keyboard.set_colors(&vec![Rgb::WHITE; 108]).is_err());
        assert!(keyboard.transport().sent.is_empty());
    }

    #[test]
    fn send_errors_are_reported() {
        let mut keyboard = device(Z20_ANSI_PID);
        keyboard.transport.fail_sends = true;
        assert!(keyboard.set_colors(&vec![Rgb::WHITE; 132]).is_err());
    }

    /// Sets mode `name` with `choice` on a fresh Z20 and returns what was
    /// sent after the two sleep reports.
    fn run_mode(choice: ModeChoice) -> Vec<Vec<u8>> {
        let mut keyboard = device(Z20_ANSI_PID);
        let modes = keyboard.modes();
        let index = find_mode(&modes, &choice.name).unwrap();
        let settings = modes[index].settings(&choice);

        keyboard
            .set_mode(index, &settings, &vec![Rgb::BLACK; 132])
            .unwrap();

        let sent = keyboard.transport().sent.clone();
        assert_eq!(&sent[0][..4], &[0x07, 0xEA, 0x02, 0x1B]);
        assert_eq!(&sent[1][..4], &[0x07, 0xEA, 0x02, 0x03]);
        sent[2..].to_vec()
    }

    fn crc_ok(packet: &[u8]) -> bool {
        let sum: u32 = packet[8..].iter().map(|&b| u32::from(b)).sum();
        (sum + u32::from(packet[7])).is_multiple_of(256)
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = keyboard_modes();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "Static",
                "Breathing",
                "Flashing",
                "Spiral",
                "Rainbow Wave",
                "Star Shining",
                "Typing Lighting",
                "Reactive (Single Key)",
                "Reactive (3x3 Key)"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0xFF, 1, 2, 3, 4, 5, 6, 7, 7, 7]);
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
        assert!(modes.iter().all(|mode| !mode.requires_entire_device()));

        // Ranges and flags
        let breathing = &modes[2];
        assert_eq!((breathing.speed_min, breathing.speed_max), (0x64, 0x05));
        assert_eq!(breathing.defaults.speed, 0x32);
        assert_eq!(breathing.defaults.brightness, 255);
        assert_eq!((breathing.colors_min, breathing.colors_max), (1, 2));
        assert_eq!(breathing.defaults.color_mode, ColorMode::ModeSpecific);
        assert!(breathing.flags.contains(ModeFlags::RANDOM_COLOR));
        assert_eq!(modes[3].defaults.colors.len(), 7);
        assert_eq!((modes[5].speed_min, modes[5].speed_max), (0x3E, 0x05));
        assert_eq!(
            modes[5].directions(),
            [
                Direction::Left,
                Direction::Right,
                Direction::Up,
                Direction::Down
            ]
        );
        assert_eq!(modes[4].directions(), [Direction::Left, Direction::Right]);
        assert_eq!(modes[4].defaults.colors, RAINBOW);
        assert_eq!(modes[6].color_modes(), [ColorMode::None]);
        // Reactive modes: no speed or direction to choose, fixed protocol values
        assert!(!modes[8].has_speed() && modes[8].directions().is_empty());
        assert_eq!(modes[8].defaults.speed, 0x32);
        assert_eq!(modes[7].defaults.direction, Direction::Left);
        assert_eq!(modes[8].defaults.direction, Direction::Right);
        assert_eq!(modes[9].defaults.direction, Direction::Up);
        assert!(modes[7].has_speed());
        assert_eq!(modes[0].color_modes(), [ColorMode::PerLed]);
        assert!(keyboard_modes()
            .iter()
            .all(|m| device(Z15_ANSI_PID).modes().contains(m)));
        assert!(device(Z15_ANSI_PID).zone_modes(0).is_empty());
    }

    #[test]
    fn direct_mode_is_set_colors() {
        let mut keyboard = device(Z15_ANSI_PID);
        let modes = keyboard.modes();
        let colors = vec![Rgb::new(5, 6, 7); 108];

        keyboard
            .set_mode(0, &modes[0].settings(&ModeChoice::new("Direct")), &colors)
            .unwrap();

        let sent = &keyboard.transport().sent;
        assert_eq!(sent.len(), 3);
        assert_eq!(sent[2], direct_packet(&colors).unwrap());
    }

    #[test]
    fn static_mode_packets() {
        let sent = run_mode(ModeChoice {
            brightness: Some(200),
            colors: Some(vec![Rgb::new(1, 2, 3)]),
            ..ModeChoice::new("Static")
        });

        // Coming from Direct: the extra initialisation, SetMode's own, the
        // mode select and the colour report
        assert_eq!(sent.len(), 4);
        assert_eq!(sent[0], hardware_modes_packet());
        assert_eq!(sent[1], hardware_modes_packet());
        assert_eq!(sent[0].len(), 792);
        assert_eq!(&sent[0][..4], &[0x06, 0xEA, 0x02, 0x00]);
        assert!(sent[0][3..].iter().all(|&b| b == 0));

        let select = &sent[2];
        assert_eq!(select.len(), 136);
        assert_eq!(&select[..4], &[0x07, 0xEA, 0x02, 0x0C]);
        assert_eq!((select[8], select[9]), (1, 0));
        assert!(crc_ok(select));

        let colour = &sent[3];
        assert_eq!(&colour[..4], &[0x07, 0xEA, 0x02, 0x0D]);
        assert_eq!(colour[8], 0x80);
        assert_eq!(&colour[24..28], &[200, 1, 2, 3]);
        assert!(colour[28..].iter().all(|&b| b == 0));
        assert!(crc_ok(colour));
    }

    #[test]
    fn second_mode_skips_the_extra_initialisation() {
        let mut keyboard = device(Z20_ANSI_PID);
        let modes = keyboard.modes();
        let settings = modes[1].settings(&ModeChoice::new("Static"));

        keyboard.set_mode(1, &settings, &[]).unwrap();
        keyboard.transport.sent.clear();
        keyboard.set_mode(1, &settings, &[]).unwrap();
        assert_eq!(keyboard.transport().sent.len(), 3);

        // Back to Direct and again to an effect
        keyboard.set_colors(&vec![Rgb::WHITE; 132]).unwrap();
        keyboard.transport.sent.clear();
        keyboard.set_mode(1, &settings, &[]).unwrap();
        assert_eq!(keyboard.transport().sent.len(), 4);
    }

    #[test]
    fn breathing_packets() {
        let sent = run_mode(ModeChoice {
            speed: Some(0x10),
            brightness: Some(0x80),
            colors: Some(vec![Rgb::new(0x11, 0x22, 0x33), Rgb::new(0x44, 0x55, 0x66)]),
            ..ModeChoice::new("Breathing")
        });
        let colour = &sent[3];

        assert_eq!(&colour[..4], &[0x07, 0xEA, 0x02, 0x0E]);
        // Speed 0x10 * 100 = 1600 = 0x0640
        assert_eq!((colour[24], colour[25]), (0x40, 0x06));
        assert_eq!(&colour[26..31], &[0x0A, 0x80, 0x11, 0x22, 0x33]);
        assert_eq!(&colour[31..36], &[0x0A, 0x80, 0x44, 0x55, 0x66]);
        assert!(colour[36..].iter().all(|&b| b == 0));
        assert!(crc_ok(colour));
    }

    #[test]
    fn flashing_packets() {
        let sent = run_mode(ModeChoice {
            colors: Some(vec![Rgb::new(9, 8, 7), Rgb::new(6, 5, 4)]),
            ..ModeChoice::new("Flashing")
        });
        let colour = &sent[3];

        assert_eq!(colour[3], 0x0F);
        // Default speed 0x32 * 100 = 5000 = 0x1388
        assert_eq!((colour[24], colour[25], colour[26]), (0x88, 0x13, 2));
        assert_eq!(&colour[27..30], &[0x0A, 0x0A, 0xFF]);
        assert_eq!(&colour[33..37], &[255, 9, 8, 7]);
        assert_eq!(&colour[37..41], &[255, 6, 5, 4]);
        assert!(colour[41..].iter().all(|&b| b == 0));
    }

    #[test]
    fn spiral_and_rainbow_directions() {
        let spiral_left = run_mode(ModeChoice {
            direction: Some(Direction::Left),
            ..ModeChoice::new("Spiral")
        });
        let spiral_right = run_mode(ModeChoice {
            direction: Some(Direction::Right),
            ..ModeChoice::new("Spiral")
        });

        assert_eq!((spiral_left[2][9], spiral_left[3][11]), (1, 1));
        assert_eq!((spiral_right[2][9], spiral_right[3][11]), (0, 0));
        assert_eq!(spiral_left[3][3], 0x10);
        assert_eq!(spiral_left[3][26], 7);
        assert_eq!(&spiral_left[3][27..31], &[255, 255, 0, 0]);
        assert_eq!(&spiral_left[3][51..55], &[255, 0xFF, 0, 0xFF]);

        for (direction, expected) in [
            (Direction::Left, 3),
            (Direction::Right, 2),
            (Direction::Up, 0),
            (Direction::Down, 1),
        ] {
            let sent = run_mode(ModeChoice {
                direction: Some(direction),
                speed: Some(0x20),
                ..ModeChoice::new("Rainbow Wave")
            });

            assert_eq!(sent[2][9], expected);
            assert_eq!(sent[3][12], expected);
            assert_eq!(sent[3][3], 0x11);
            // Speed 0x20 * 100 = 3200 = 0x0C80
            assert_eq!((sent[3][24], sent[3][25]), (0x80, 0x0C));
            assert_eq!(sent[3][26], 7);
            assert!(crc_ok(&sent[3]));
        }
    }

    #[test]
    fn star_shining_packets() {
        let sent = run_mode(ModeChoice {
            brightness: Some(0x40),
            ..ModeChoice::new("Star Shining")
        });
        let colour = &sent[3];

        assert_eq!(colour[3], 0x13);
        assert_eq!((colour[24], colour[25], colour[26]), (0x88, 0x13, 0x40));
        assert!(colour[27..].iter().all(|&b| b == 0));
        assert!(crc_ok(colour));
    }

    #[test]
    fn reactive_modes_share_a_value_and_differ_in_direction() {
        for (name, direction) in [
            ("Typing Lighting", 0),
            ("Reactive (Single Key)", 1),
            ("Reactive (3x3 Key)", 2),
        ] {
            let sent = run_mode(ModeChoice {
                direction: Some(Direction::Down), // not offered: ignored
                colors: Some(vec![Rgb::new(1, 2, 3)]),
                ..ModeChoice::new(name)
            });

            assert_eq!(sent[2][8], 7, "{name}");
            assert_eq!(sent[2][9], direction, "{name}");
            // 0x0C + 7 - 1; speed 0x32 * 10 = 500 = 0x01F4
            assert_eq!(sent[3][3], 0x12, "{name}");
            assert_eq!(sent[3][12], direction, "{name}");
            assert_eq!((sent[3][24], sent[3][25]), (0xF4, 0x01), "{name}");
            assert_eq!(sent[3][26], 1, "{name}");
            assert_eq!(&sent[3][27..31], &[255, 1, 2, 3], "{name}");
            assert!(crc_ok(&sent[3]));
        }
    }

    #[test]
    fn typing_lighting_takes_a_speed() {
        let sent = run_mode(ModeChoice {
            speed: Some(0x28),
            ..ModeChoice::new("Typing Lighting")
        });

        // 0x28 * 10 = 400 = 0x0190
        assert_eq!((sent[3][24], sent[3][25]), (0x90, 0x01));
        // The default colours are the rainbow
        assert_eq!(sent[3][26], 7);
    }

    #[test]
    fn random_colours_fill_every_slot() {
        let sent = run_mode(ModeChoice {
            color_mode: Some(ColorMode::Random),
            colors: Some(vec![Rgb::BLACK; 3]),
            ..ModeChoice::new("Flashing")
        });
        let colour = &sent[3];

        assert_eq!(colour[26], 3);
        assert!((0..3).all(|i| colour[33 + i * 4] == 255));
        // Three random colours are not all black
        assert!(colour[34..45].iter().any(|&b| b != 0));
        assert!(crc_ok(colour));

        let mut state = 1u64;
        let first = random_colors(&mut state, 4);
        let second = random_colors(&mut state, 4);
        assert_eq!(first.len(), 4);
        assert_ne!(first, second);
    }

    #[test]
    fn out_of_range_mode_is_refused() {
        let mut keyboard = device(Z20_ANSI_PID);

        assert!(keyboard
            .set_mode(10, &ModeSettings::default(), &[])
            .is_err());
        assert!(keyboard.transport().sent.is_empty());
    }

    #[test]
    fn mode_send_errors_are_reported() {
        let mut keyboard = device(Z20_ANSI_PID);
        keyboard.transport.fail_sends = true;
        let modes = keyboard.modes();

        assert!(keyboard
            .set_mode(1, &modes[1].settings(&ModeChoice::new("Static")), &[])
            .is_err());
    }

    fn node(pid: u16, interface: u8, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw2"),
            sysfs_path: PathBuf::new(),
            bus_type: crate::hid::BUS_USB,
            vendor_id: super::super::EVGA_VID,
            product_id: pid,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn detector_matches_the_four_registrations() {
        for pid in [0x260E, 0x2608, 0x260A, 0x2610] {
            assert!(is_supported(&node(pid, 1, 0x08, 0x4B)));
            assert!(!is_supported(&node(pid, 0, 0x08, 0x4B)));
            assert!(!is_supported(&node(pid, 1, 0xFF00, 1)));
        }

        assert!(!is_supported(&node(0x2422, 1, 0x08, 0x4B)));
        assert_eq!(REGISTRATIONS.len(), 4);
    }

    #[test]
    fn imports_static_mode_as_one_colour() {
        let controller = OpenRgbController {
            name: "EVGA Z20 Keyboard".into(),
            vendor: "EVGA".into(),
            zones: vec![crate::openrgb::OpenRgbZone {
                name: "Keyboard".into(),
                leds_count: 3,
                leds_min: 3,
                leds_max: 3,
            }],
            active_mode: Some(1),
            modes: vec![
                OpenRgbMode {
                    name: "Direct".into(),
                    colors: vec![],
                },
                OpenRgbMode {
                    name: "Static".into(),
                    colors: vec![Rgb::new(1, 2, 3)],
                },
            ],
            colors: vec![Rgb::BLACK; 3],
            ..OpenRgbController::default()
        };

        assert_eq!(import_colors(&controller), vec![Rgb::new(1, 2, 3); 3]);
    }
}
