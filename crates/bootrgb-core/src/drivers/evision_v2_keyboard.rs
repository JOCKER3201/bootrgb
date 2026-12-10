// SPDX-License-Identifier: GPL-2.0-or-later
//
//! EVision "V2" RGB keyboards over hidraw: the BYGG CSB-ICL01 (`320F:5041`)
//! and the Endorfy Omnis (`3299:0012`).
//!
//! Ported from OpenRGB release 1.1, `Controllers/EVisionKeyboardController/
//! EVisionV2KeyboardController` (Le Philousophe, GPL-2.0-or-later). The LED
//! tables live in `evision_v2_keyboard/layouts.rs`, generated from OpenRGB's
//! `evisionv2_map`, `endorfy_map`, `led_evisionv2` and `led_endorfy`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IP` (interface 1, usage page 0xFF1C) for
//! `320F:5041` ("EVision Keyboard 320F:5041", layout of 106 LEDs, extra
//! Logo and Edge zones) and `3299:0012` ("Endorfy Omnis", 104 LEDs). The
//! node is opened and OpenRGB's constructor query is sent: "read
//! capabilities" (command 3, 7 bytes). The answer must carry OpenRGB's
//! `0xAA 0x55` signature (like OpenRGB, one matching byte is enough) and its
//! byte 5 is the size of the keyboard's colour map in slots. A node that
//! does not answer, or whose map is too small for the layout, is skipped
//! (OpenRGB would carry on with an uninitialised map size). Reading is all
//! the detection does, so a dry run is identical to a normal one.
//!
//! # Protocol
//!
//! 64-byte output reports with report id 4 and one 64-byte answer per
//! request:
//!
//! | byte | meaning |
//! |---|---|
//! | 0 | report id `0x04` |
//! | 1, 2 | checksum, little endian: the sum of bytes 3..64 |
//! | 3 | command |
//! | 4 | payload size (at most 56) |
//! | 5, 6 | offset, little endian |
//! | 7 | status in answers, 0 = ok |
//! | 8.. | payload |
//!
//! An answer is accepted when it has 64 bytes, the same report id, command,
//! offset and checksum bytes as the request and status 0; foreign reports
//! (another report id) are skipped. Reads and writes longer than 56 bytes
//! are split into 56-byte pieces.
//!
//! # Colours
//!
//! The keyboard zone uses the keyboard's *dynamic colour* ("Direct") mode,
//! which is volatile: `set_colors` sends `3 * map_size` bytes with command
//! `0x12`, the colour of LED `i` at slot `map[i]` (`r, g, b`). The keyboard
//! falls back to its own mode when it stops receiving frames, so, as in
//! OpenRGB, a keep-alive thread repeats a one-byte frame (command `0x12`,
//! offset 18) whenever 200 ms went by without a frame, and the device sends
//! "end dynamic colours" (command `0x13`) when it is dropped. The keyboard
//! colours are therefore shown while a bootrgb process holds the device, not
//! after it exits. The thread is only started by the first `set_colors`.
//!
//! The Logo and Edge zones (EVision layout only) have no direct mode. Each
//! is one LED shown with the hardware Static mode, as OpenRGB does when that
//! mode is chosen: with the keyboard in configuration mode (command 1 and
//! 2) the 10-byte logo block (profile offset 0x1A) or the 7-byte edge block
//! (profile offset 0x24) of the current profile is written with
//! `[mode 4, brightness, speed 0, direction 1, random 0, r, g, b, ..]` and
//! `0` as the logo on/off byte. The brightness stays what it is when the
//! zone already was in Static mode with a non-zero brightness, otherwise it
//! becomes 4 (OpenRGB's default). **These blocks are stored in the
//! keyboard's active profile**; OpenRGB marks them as automatic save and
//! there is no volatile alternative. To keep flash writes rare the block is
//! read first and nothing is written when it already holds the wanted
//! values.
//!
//! # Differences from OpenRGB
//!
//! - The current-profile index is never repaired: when it is above 2 the
//!   profile 0 offsets are used (like OpenRGB's reads) but OpenRGB's
//!   additional write of 0 to the index is not sent.
//! - Configuration mode is always ended, also after a failed read.
//! - Nothing is read from the keyboard during detection beyond the
//!   capabilities (OpenRGB's `LoadConfig` mode read, which only fills the
//!   UI, is not needed).
//! - The Endorfy edge has no colour in OpenRGB (its modes are only
//!   Freeze/Wave/Spectrum/Breathing/Static/Off and send colour 0), so the
//!   Endorfy has no Edge zone here.
//! - Custom-colourset writes (`SetLedsCustom`, command 0x0B, OpenRGB's
//!   "save" of a Custom mode) are not ported, and neither are the reads
//!   that follow a mode change (`GetLedsCustom`) or OpenRGB's `LoadConfig`
//!   read of the stored mode, so every mode starts with OpenRGB's
//!   constructor settings.
//! - Answers are waited for 500 ms instead of blocking forever, and a write
//!   acknowledged with size 0 is an error (OpenRGB stops silently).
//! - OpenRGB's `AdditionalZones` settings switch is not read: the Logo and
//!   Edge zones are always present on the EVision layout.
//!
//! # Lighting modes
//!
//! The keyboard's 29 modes are those of OpenRGB's keyboard part: "Direct"
//! (the dynamic colours of [`Device::set_colors`]), 18 hardware effects and
//! "Custom 1" to "Custom 10" (the keyboard's ten stored colour sets). The
//! Logo and Edge zones are separate controllers in OpenRGB; here they are
//! zones and their six modes (Color Wave, Breathing, Yoyo, Blink, Static,
//! Off) are the zone modes of zones 1 and 2.
//!
//! **Choosing a hardware mode writes the keyboard's active profile**, which
//! is what OpenRGB does and what it flags with `MODE_FLAG_AUTOMATIC_SAVE`:
//! after `BeginConfigure` and a read of the profile index, the 18-byte mode
//! block `[mode, brightness, speed, direction, random 255 or 0, r, g, b,
//! 0, ..]` (byte `0x11`: the Surmount colour index chosen from the hue of
//! the mode colour) goes to profile offset 0, the Logo's 10-byte block to
//! offset `0x1A` and the Edge's 7-byte block to offset `0x24` (the colour's
//! blue byte is cut off there, see the quirk below), then `EndConfigure`.
//! The direction byte is `1 - (direction & 1)`. For Custom N the block
//! carries mode `0x14` and the colour set index goes to profile offset
//! `0x19`. A hardware mode also ends the dynamic colours when they were on,
//! like OpenRGB's keep-alive thread.
//!
//! Not ported: the colour sets themselves. OpenRGB writes a Custom set's
//! colours only on "Save to device" (`MODE_FLAG_MANUAL_SAVE`, which bootrgb
//! has no counterpart for), so choosing Custom N only switches the keyboard
//! to its stored set and the per-LED colours are not sent. Custom N carries
//! `AUTOMATIC_SAVE` here although OpenRGB flags it `MANUAL_SAVE`, because
//! switching the set writes the profile like every other mode. Initial
//! settings are the constructor's: OpenRGB's `LoadConfig` then replaces
//! them with what the keyboard reports, which needs reads and is not done.
//! "Rainbow Wave vertical" starts in direction Up (OpenRGB's `Left` is not
//! a direction of the mode; both send the same byte). The Endorfy's edge
//! controller (modes Freeze to Off, no colour) is not a zone here, see
//! above.
//!
//! # Known OpenRGB quirk, reproduced
//!
//! The edge block is 7 bytes (`EVISION_V2_PARAMETER_END` minus
//! `EVISION_V2_PARAMETER_EDGE`) while the colour sits at bytes 5 to 7, so
//! OpenRGB writes red and green of the edge but never blue. This driver does
//! the same; whether the keyboard's edge block really is 7 bytes wide is
//! unverified.

mod layouts;

use std::collections::HashSet;
use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "evision_v2_keyboard";

const EVISION_VID: u16 = 0x320F;
const SPCGEAR_VID: u16 = 0x3299;
const BYGG_CSB_ICL01_PID: u16 = 0x5041;
const ENDORFY_OMNIS_PID: u16 = 0x0012;
/// OpenRGB `EVISION_KEYBOARD_USAGE_PAGE`.
const USAGE_PAGE: u16 = 0xFF1C;
const INTERFACE: u8 = 1;

const REPORT_ID: u8 = 4;
const PACKET_LEN: usize = 64;
const PAYLOAD_OFFSET: usize = 8;
/// Largest payload of one packet.
const MAX_PAYLOAD: usize = PACKET_LEN - PAYLOAD_OFFSET;

const CMD_BEGIN_CONFIGURE: u8 = 0x01;
const CMD_END_CONFIGURE: u8 = 0x02;
const CMD_READ_CAPABILITIES: u8 = 0x03;
const CMD_READ_CONFIG: u8 = 0x05;
const CMD_WRITE_CONFIG: u8 = 0x06;
const CMD_SEND_DYNAMIC_COLORS: u8 = 0x12;
const CMD_END_DYNAMIC_COLORS: u8 = 0x13;

/// Config offset of the current-profile index.
const OFFSET_CURRENT_PROFILE: u16 = 0x00;
const OFFSET_FIRST_PROFILE: u16 = 0x01;
const PROFILE_SIZE: u16 = 0x40;

/// Offset of the Custom mode's colour set index inside a profile.
const PARAMETER_CURRENT_CUSTOM_MODE: u16 = 0x19;
const PARAMETER_LOGO: u16 = 0x1A;
const PARAMETER_LOGO_ON_OFF: u16 = 0x23;
const PARAMETER_EDGE: u16 = 0x24;
/// Address after the last parameter.
const PARAMETER_END: u16 = 0x2B;

/// The Static mode of the logo and edge (OpenRGB `EVISION_V2_MODE2_STATIC`).
const MODE2_STATIC: u8 = 0x04;
const BRIGHTNESS_LOWEST: u8 = 0x00;
const BRIGHTNESS_HIGHEST: u8 = 0x04;
const SPEED_SLOWEST: u8 = 0x05;
const SPEED_NORMAL: u8 = 0x03;
const SPEED_FASTEST: u8 = 0x00;

/// Size of the keyboard's mode block in a profile (OpenRGB's 18-byte
/// buffer).
const MODE_BLOCK_SIZE: usize = 18;
/// Index of the Surmount colour in the mode block
/// (`EVISION_V2_PARAMETER_LED_MODE_COLOR`).
const BLOCK_LED_MODE: usize = 0x11;

// Keyboard hardware modes (OpenRGB `EVISION_V2_MODE_*`)
const MODE_COLOR_WAVE_SHORT: u8 = 0x01;
const MODE_COLOR_WAVE_LONG: u8 = 0x02;
const MODE_COLOR_WHEEL: u8 = 0x03;
const MODE_SPECTRUM_CYCLE: u8 = 0x04;
const MODE_BREATHING: u8 = 0x05;
const MODE_STATIC: u8 = 0x06;
const MODE_REACTIVE: u8 = 0x07;
const MODE_REACTIVE_RIPPLE: u8 = 0x08;
const MODE_REACTIVE_LINE: u8 = 0x09;
const MODE_STARLIGHT_FAST: u8 = 0x0A;
const MODE_BLOOMING: u8 = 0x0B;
const MODE_RAINBOW_WAVE_VERTICAL: u8 = 0x0C;
const MODE_HURRICANE: u8 = 0x0D;
const MODE_ACCUMULATE: u8 = 0x0E;
const MODE_STARLIGHT_SLOW: u8 = 0x0F;
const MODE_VISOR: u8 = 0x10;
const MODE_SURMOUNT: u8 = 0x11;
const MODE_RAINBOW_WAVE_CIRCLE: u8 = 0x12;
const MODE_CUSTOM: u8 = 0x14;
/// `EVISION_V2_MODE_DIRECT`: software-controlled, no mode packet.
const MODE_DIRECT: u8 = 0xFF;
/// Colour sets of the Custom mode.
const CUSTOM_SETS: u32 = 10;

// Logo and edge modes (OpenRGB `EVISION_V2_MODE2_*`)
const MODE2_COLOR_WAVE: u8 = 0x00;
const MODE2_BREATHING: u8 = 0x01;
const MODE2_YOYO: u8 = 0x02;
const MODE2_BLINK: u8 = 0x03;
const MODE2_OFF: u8 = 0x05;

/// Slot whose first byte the keep-alive frame writes (OpenRGB `BLANK_SPACE`).
const BLANK_SPACE: u16 = 6;
/// A keep-alive frame is due after this long without a frame.
const KEEPALIVE_AFTER: Duration = Duration::from_millis(200);
const KEEPALIVE_TICK: Duration = Duration::from_millis(100);
const REPLY_TIMEOUT: Duration = Duration::from_millis(500);
/// Foreign reports skipped while waiting for one answer.
const MAX_FOREIGN_REPORTS: usize = 32;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(EvisionV2Keyboard)]
}

// ---------------------------------------------------------------------------
// Layouts and models
// ---------------------------------------------------------------------------

/// The two LED layouts of the family.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// BYGG CSB-ICL01: 106 LEDs plus Logo and Edge.
    Evision,
    /// Endorfy Omnis: 104 LEDs.
    Endorfy,
}

impl Layout {
    /// The key name of every keyboard LED, in LED order (the strings
    /// OpenRGB shows); `led_names().len()` is the LED count of the zone.
    pub fn led_names(self) -> &'static [&'static str] {
        match self {
            Layout::Evision => &layouts::EVISION_NAMES,
            Layout::Endorfy => &layouts::ENDORFY_NAMES,
        }
    }

    pub fn led_count(self) -> usize {
        self.led_names().len()
    }

    /// Hardware slot of every keyboard LED.
    fn map(self) -> &'static [u8] {
        match self {
            Layout::Evision => &layouts::EVISION_MAP,
            Layout::Endorfy => &layouts::ENDORFY_MAP,
        }
    }

    /// Slots the keyboard's colour map must hold for this layout.
    fn required_map_size(self) -> usize {
        self.map().iter().copied().max().map_or(0, usize::from) + 1
    }

    /// The single-LED hardware-mode zones after the keyboard zone.
    fn parts(self) -> &'static [Part] {
        match self {
            Layout::Evision => &[Part::Logo, Part::Edge],
            Layout::Endorfy => &[],
        }
    }
}

struct Model {
    vendor_id: u16,
    product_id: u16,
    /// OpenRGB's detector name, the controller name.
    name: &'static str,
    vendor: &'static str,
    layout: Layout,
}

const MODELS: [Model; 2] = [
    Model {
        vendor_id: EVISION_VID,
        product_id: BYGG_CSB_ICL01_PID,
        name: "EVision Keyboard 320F:5041",
        vendor: "EVision",
        layout: Layout::Evision,
    },
    Model {
        vendor_id: SPCGEAR_VID,
        product_id: ENDORFY_OMNIS_PID,
        name: "Endorfy Omnis",
        vendor: "Endorfy",
        layout: Layout::Endorfy,
    },
];

/// A zone that is driven by a hardware mode block, one LED each.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Part {
    Logo,
    Edge,
}

impl Part {
    fn zone_name(self) -> &'static str {
        match self {
            Part::Logo => "Logo",
            Part::Edge => "Edge",
        }
    }

    /// Offset of the block inside a profile.
    fn parameter(self) -> u16 {
        match self {
            Part::Logo => PARAMETER_LOGO,
            Part::Edge => PARAMETER_EDGE,
        }
    }

    /// Bytes OpenRGB reads and writes for the block.
    fn size(self) -> usize {
        match self {
            Part::Logo => usize::from(PARAMETER_LOGO_ON_OFF - PARAMETER_LOGO + 1),
            Part::Edge => usize::from(PARAMETER_END - PARAMETER_EDGE),
        }
    }
}

// ---------------------------------------------------------------------------
// Packets and blocks
// ---------------------------------------------------------------------------

/// A request packet and its checksum. `data` is copied behind the header
/// (at most `size` bytes); reads and the keep-alive frame pass none.
fn build_query(
    command: u8,
    offset: u16,
    data: Option<&[u8]>,
    size: usize,
) -> ([u8; PACKET_LEN], u16) {
    let size = size.min(MAX_PAYLOAD);
    let mut packet = [0u8; PACKET_LEN];

    packet[0] = REPORT_ID;
    packet[3] = command;
    packet[4] = size as u8;
    packet[5] = offset as u8;
    packet[6] = (offset >> 8) as u8;

    if let Some(data) = data {
        let len = data.len().min(size);
        packet[PAYLOAD_OFFSET..PAYLOAD_OFFSET + len].copy_from_slice(&data[..len]);
    }

    let checksum = packet[3..]
        .iter()
        .fold(0u16, |sum, &byte| sum.wrapping_add(u16::from(byte)));

    packet[1] = checksum as u8;
    packet[2] = (checksum >> 8) as u8;
    (packet, checksum)
}

/// The dynamic colour frame: `3 * map_size` bytes, LED `i` at slot
/// `map[i]`, unused slots black. LEDs whose slot is outside the map are
/// dropped (OpenRGB would write past its buffer).
fn direct_frame(map: &[u8], map_size: usize, colors: &[Rgb]) -> Vec<u8> {
    let mut frame = vec![0u8; 3 * map_size];

    for (&slot, color) in map.iter().zip(colors) {
        let index = usize::from(slot) * 3;

        if let Some(target) = frame.get_mut(index..index + 3) {
            target.copy_from_slice(&[color.r, color.g, color.b]);
        }
    }

    frame
}

/// The block OpenRGB writes for the Static mode of a logo or edge:
/// `[4, brightness, speed 0, direction 1, random 0, r, g, b, 0, on/off 0]`
/// cut to the part's size. The brightness stays when the zone already shows
/// Static at a non-zero brightness, else it is the highest.
fn static_block(part: Part, color: Rgb, current: &[u8]) -> Vec<u8> {
    let brightness = match current {
        [MODE2_STATIC, brightness, ..] if *brightness > 0 => *brightness,
        _ => BRIGHTNESS_HIGHEST,
    };
    let mut block = vec![
        MODE2_STATIC,
        brightness,
        0,
        1,
        0,
        color.r,
        color.g,
        color.b,
        0,
        0,
    ];

    block.truncate(part.size());
    block
}

/// What the capabilities answer says about the keyboard.
fn parse_capabilities(answer: &[u8]) -> Result<usize, Error> {
    if answer.len() < 7 {
        return Err(Error::protocol("capabilities answer is too short"));
    }

    // OpenRGB: `buffer[0] != 0xAA && buffer[1] != 0x55` aborts
    if answer[0] != 0xAA && answer[1] != 0x55 {
        return Err(Error::protocol("capabilities signature is not 0xAA 0x55"));
    }

    Ok(usize::from(answer[5]))
}

// ---------------------------------------------------------------------------
// Modes
// ---------------------------------------------------------------------------

/// Brightness range and initial value shared by every mode.
fn with_brightness(mode: ModeInfo) -> ModeInfo {
    mode.with_brightness(
        u32::from(BRIGHTNESS_LOWEST),
        u32::from(BRIGHTNESS_HIGHEST),
        u32::from(BRIGHTNESS_HIGHEST),
    )
}

fn with_speed(mode: ModeInfo) -> ModeInfo {
    mode.with_speed(
        u32::from(SPEED_SLOWEST),
        u32::from(SPEED_FASTEST),
        u32::from(SPEED_NORMAL),
    )
}

/// A mode with brightness, one (black) mode colour and random colours
/// (initially random), that the keyboard saves; `speed` adds a speed.
fn colored_mode(name: &str, value: u8, speed: bool) -> ModeInfo {
    let mode = with_brightness(ModeInfo::new(name, u32::from(value)));
    let mode = if speed { with_speed(mode) } else { mode };

    mode.with_mode_colors(1, 1, &[Rgb::BLACK])
        .with_random_colors()
        .with_color_mode(ColorMode::Random)
        .with_flags(ModeFlags::AUTOMATIC_SAVE)
}

/// A mode with speed and brightness but no colours of its own.
fn plain_mode(name: &str, value: u8) -> ModeInfo {
    with_brightness(with_speed(ModeInfo::new(name, u32::from(value))))
        .with_flags(ModeFlags::AUTOMATIC_SAVE)
}

/// The modes of the keyboard part of OpenRGB's
/// `RGBController_EVisionV2Keyboard`, in its order.
fn keyboard_modes() -> Vec<ModeInfo> {
    let lr = |mode: ModeInfo| mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Left);
    let mut modes = vec![
        ModeInfo::new("Direct", u32::from(MODE_DIRECT)).with_per_led_colors(),
        lr(colored_mode(
            "Color Wave short",
            MODE_COLOR_WAVE_SHORT,
            true,
        )),
        lr(colored_mode("Color Wave long", MODE_COLOR_WAVE_LONG, true)),
        lr(colored_mode("Color Wheel", MODE_COLOR_WHEEL, true)),
        plain_mode("Spectrum Cycle", MODE_SPECTRUM_CYCLE),
        colored_mode("Breathing", MODE_BREATHING, true),
        colored_mode("Static", MODE_STATIC, false),
        colored_mode("Reactive", MODE_REACTIVE, true),
        colored_mode("Reactive Ripple", MODE_REACTIVE_RIPPLE, true),
        colored_mode("Reactive Line", MODE_REACTIVE_LINE, true),
        colored_mode("Starlight", MODE_STARLIGHT_FAST, true),
        plain_mode("Blooming", MODE_BLOOMING),
        // OpenRGB leaves the direction at Left, which this mode does not
        // offer; Up sends the same byte
        plain_mode("Rainbow Wave vertical", MODE_RAINBOW_WAVE_VERTICAL)
            .with_directions(ModeFlags::DIRECTION_UD, Direction::Up),
        colored_mode("Hurricane", MODE_HURRICANE, true),
        colored_mode("Accumulate", MODE_ACCUMULATE, true),
        colored_mode("Starlight slow", MODE_STARLIGHT_SLOW, true),
        colored_mode("Visor", MODE_VISOR, true),
        with_brightness(ModeInfo::new("Surmount", u32::from(MODE_SURMOUNT)))
            .with_mode_colors(1, 1, &[Rgb::BLACK])
            .with_flags(ModeFlags::AUTOMATIC_SAVE),
        lr(with_brightness(ModeInfo::new(
            "Rainbow Circle",
            u32::from(MODE_RAINBOW_WAVE_CIRCLE),
        ))
        .with_flags(ModeFlags::AUTOMATIC_SAVE)),
    ];

    // OpenRGB flags these MANUAL_SAVE (their colours are only written by
    // "Save to device", which bootrgb has no counterpart of); choosing one
    // still writes the profile, so AUTOMATIC_SAVE tells the truth here
    for set in 0..CUSTOM_SETS {
        modes.push(
            with_brightness(ModeInfo::new(
                format!("Custom {}", set + 1),
                u32::from(MODE_CUSTOM) | set << 8,
            ))
            .with_per_led_colors()
            .with_flags(ModeFlags::AUTOMATIC_SAVE),
        );
    }

    modes
}

/// The modes of the Logo and Edge controllers of OpenRGB's
/// `RGBController_EVisionV2Keyboard` (`SetupLogoEdgeModes`), in its order.
fn part_modes() -> Vec<ModeInfo> {
    vec![
        colored_mode("Color Wave", MODE2_COLOR_WAVE, true)
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        colored_mode("Breathing", MODE2_BREATHING, true),
        colored_mode("Yoyo", MODE2_YOYO, true),
        colored_mode("Blink", MODE2_BLINK, true),
        colored_mode("Static", MODE2_STATIC, false),
        ModeInfo::new("Off", u32::from(MODE2_OFF)).with_flags(ModeFlags::AUTOMATIC_SAVE),
    ]
}

/// The Surmount colour index OpenRGB derives from the hue of the mode
/// colour: red up to 30 degrees and above 300, yellow to 90, green to 150,
/// cyan to 300. OpenRGB's integer hue of a grey is -1 stored unsigned, so
/// greys (and black) are red.
fn surmount_color_index(color: Rgb) -> u8 {
    let (r, g, b) = (i32::from(color.r), i32::from(color.g), i32::from(color.b));
    let max = r.max(g).max(b);
    let delta = max - r.min(g).min(b);

    if delta == 0 {
        return 0;
    }

    let mut hue = if r == max {
        (g - b) * 60 / delta
    } else if g == max {
        (b - r) * 60 / delta + 120
    } else {
        (r - g) * 60 / delta + 240
    };

    if hue < 0 {
        hue += 360;
    }

    match hue {
        0..=30 | 301.. => 0,
        31..=90 => 1,
        91..=150 => 2,
        _ => 3,
    }
}

/// The 18-byte block of `SetMode` for `mode` and `settings`, indexed by
/// OpenRGB's parameter ids: mode, brightness, speed, direction, random flag
/// (255 or 0) and the first mode colour (black when there is none).
fn mode_block(mode: &ModeInfo, settings: &ModeSettings) -> [u8; MODE_BLOCK_SIZE] {
    let color = settings.colors.first().copied().unwrap_or(Rgb::BLACK);
    let mut block = [0u8; MODE_BLOCK_SIZE];

    block[0] = mode.value as u8;
    block[1] = settings.brightness as u8;
    block[2] = settings.speed as u8;
    block[3] = 1 - (settings.direction.openrgb_value() & 1) as u8;
    block[4] = if settings.color_mode == ColorMode::Random {
        255
    } else {
        0
    };
    block[5..8].copy_from_slice(&[color.r, color.g, color.b]);
    block
}

/// The block written for a keyboard mode: Custom keeps byte `0x11` clear
/// (its colour set index goes elsewhere), Surmount puts its colour index
/// there.
fn keyboard_block(mode: &ModeInfo, settings: &ModeSettings) -> [u8; MODE_BLOCK_SIZE] {
    let mut block = mode_block(mode, settings);

    if mode.value as u8 == MODE_SURMOUNT {
        block[BLOCK_LED_MODE] =
            surmount_color_index(settings.colors.first().copied().unwrap_or(Rgb::BLACK));
    }

    block
}

/// The block written for a Logo or Edge mode: the first bytes of the same
/// layout, as many as the part's block holds.
fn part_block(part: Part, mode: &ModeInfo, settings: &ModeSettings) -> Vec<u8> {
    mode_block(mode, settings)[..part.size()].to_vec()
}

// ---------------------------------------------------------------------------
// Transport and link
// ---------------------------------------------------------------------------

/// The two operations the protocol needs from a hidraw node; a trait so
/// tests can script a device.
trait Transport: Send {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize>;
    /// Reads one report; 0 when nothing arrived within `timeout`.
    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Transport for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
        self.write(report)
    }

    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

/// Request/answer exchange with one keyboard (OpenRGB `Query`, `Read`,
/// `Write`).
struct Link<T: Transport> {
    io: T,
}

impl<T: Transport> Link<T> {
    /// One request. Returns the payload of the answer.
    fn query(
        &mut self,
        command: u8,
        offset: u16,
        data: Option<&[u8]>,
        size: usize,
    ) -> Result<Vec<u8>, Error> {
        let (request, checksum) = build_query(command, offset, data, size);

        self.io
            .write_report(&request)
            .map_err(|err| Error::io("writing to the keyboard", err))?;

        let mut reply = [0u8; PACKET_LEN];
        let mut len = 0;

        // OpenRGB: read until a report with our id (or nothing) arrives
        for _ in 0..=MAX_FOREIGN_REPORTS {
            len = self
                .io
                .read_report(&mut reply, REPLY_TIMEOUT)
                .map_err(|err| Error::io("reading from the keyboard", err))?;

            if len == 0 || reply[0] == REPORT_ID {
                break;
            }
        }

        if len == 0 {
            return Err(Error::protocol(format!(
                "no answer to command 0x{command:02x}"
            )));
        }

        let wanted = [
            (len == PACKET_LEN, "length"),
            (reply[0] == REPORT_ID, "report id"),
            (reply[1] == checksum as u8, "checksum"),
            (reply[2] == (checksum >> 8) as u8, "checksum"),
            (reply[3] == command, "command"),
            (reply[5] == offset as u8, "offset"),
            (reply[6] == (offset >> 8) as u8, "offset"),
        ];

        if let Some((_, what)) = wanted.iter().find(|(ok, _)| !ok) {
            return Err(Error::protocol(format!(
                "answer to command 0x{command:02x} has a wrong {what}"
            )));
        }

        if reply[7] != 0 {
            return Err(Error::protocol(format!(
                "command 0x{command:02x} failed with status {}",
                reply[7]
            )));
        }

        let size = usize::from(reply[4]);

        if size > MAX_PAYLOAD {
            return Err(Error::protocol(format!(
                "answer to command 0x{command:02x} claims {size} payload bytes"
            )));
        }

        Ok(reply[PAYLOAD_OFFSET..PAYLOAD_OFFSET + size].to_vec())
    }

    /// OpenRGB `Read`: `size` bytes from `offset`, in pieces of 56.
    fn read(&mut self, command: u8, mut offset: u16, size: usize) -> Result<Vec<u8>, Error> {
        let mut bytes = Vec::with_capacity(size);

        while bytes.len() < size {
            let wanted = size - bytes.len();
            let piece = self.query(command, offset, None, wanted.min(MAX_PAYLOAD))?;

            if piece.is_empty() || piece.len() > wanted {
                return Err(Error::protocol(format!(
                    "read of command 0x{command:02x} returned {} of {wanted} bytes",
                    piece.len()
                )));
            }

            offset = offset.wrapping_add(piece.len() as u16);
            bytes.extend_from_slice(&piece);
        }

        Ok(bytes)
    }

    /// OpenRGB `Write`: `data` to `offset`, in pieces of 56.
    fn write(&mut self, command: u8, mut offset: u16, data: &[u8]) -> Result<(), Error> {
        for piece in data.chunks(MAX_PAYLOAD) {
            let answer = self.query(command, offset, Some(piece), piece.len())?;

            if answer.is_empty() {
                return Err(Error::protocol(format!(
                    "write of command 0x{command:02x} was acknowledged with size 0"
                )));
            }

            offset = offset.wrapping_add(piece.len() as u16);
        }

        Ok(())
    }

    /// The size of the keyboard's colour map in slots.
    fn read_capabilities(&mut self) -> Result<usize, Error> {
        parse_capabilities(&self.read(CMD_READ_CAPABILITIES, 0, 7)?)
    }

    fn send_direct(
        &mut self,
        layout: Layout,
        map_size: usize,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let frame = direct_frame(layout.map(), map_size, colors);
        self.write(CMD_SEND_DYNAMIC_COLORS, 0, &frame)
    }

    /// OpenRGB `RefreshLedDirect`: one zero byte in the first blank slot.
    fn refresh_direct(&mut self) -> Result<(), Error> {
        self.query(CMD_SEND_DYNAMIC_COLORS, BLANK_SPACE * 3, None, 1)
            .map(|_| ())
    }

    fn end_direct(&mut self) -> Result<(), Error> {
        self.query(CMD_END_DYNAMIC_COLORS, 0, None, 0).map(|_| ())
    }

    /// The current profile index, 0 when it is out of range.
    fn current_profile(&mut self) -> Result<u16, Error> {
        let profile = self.read(CMD_READ_CONFIG, OFFSET_CURRENT_PROFILE, 1)?[0];
        Ok(if profile > 2 { 0 } else { u16::from(profile) })
    }

    /// Shows `color` on a logo or edge with the hardware Static mode.
    /// Returns whether the keyboard had to be written.
    fn show_static(&mut self, part: Part, color: Rgb) -> Result<bool, Error> {
        let offset =
            self.current_profile()? * PROFILE_SIZE + OFFSET_FIRST_PROFILE + part.parameter();
        let current = self.read(CMD_READ_CONFIG, offset, part.size())?;
        let block = static_block(part, color, &current);

        if block == current {
            return Ok(false);
        }

        self.query(CMD_BEGIN_CONFIGURE, 0, None, 0)?;

        let written = self.write(CMD_WRITE_CONFIG, offset, &block);
        let ended = self.query(CMD_END_CONFIGURE, 0, None, 0).map(|_| ());

        written.and(ended).map(|()| true)
    }

    /// OpenRGB `SetMode`: in configuration mode, `block` goes to the current
    /// profile (at the offset of `part`, or of the keyboard's mode block),
    /// followed for a Custom mode by its colour set index. Configuration
    /// mode is always ended. **Writes the keyboard's profile.**
    fn write_mode(
        &mut self,
        part: Option<Part>,
        block: &[u8],
        custom_set: Option<u8>,
    ) -> Result<(), Error> {
        self.query(CMD_BEGIN_CONFIGURE, 0, None, 0)?;

        let written = self.write_mode_blocks(part, block, custom_set);
        let ended = self.query(CMD_END_CONFIGURE, 0, None, 0).map(|_| ());

        written.and(ended)
    }

    fn write_mode_blocks(
        &mut self,
        part: Option<Part>,
        block: &[u8],
        custom_set: Option<u8>,
    ) -> Result<(), Error> {
        let base = self.current_profile()? * PROFILE_SIZE + OFFSET_FIRST_PROFILE;

        self.write(
            CMD_WRITE_CONFIG,
            base + part.map_or(0, Part::parameter),
            block,
        )?;

        match custom_set {
            Some(set) => self.write(
                CMD_WRITE_CONFIG,
                base + PARAMETER_CURRENT_CUSTOM_MODE,
                &[set],
            ),
            None => Ok(()),
        }
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

struct Shared<T: Transport> {
    link: Link<T>,
    /// Dynamic colours are on (frames were sent).
    direct_active: bool,
    last_frame: Instant,
}

fn lock<T: Transport>(shared: &Mutex<Shared<T>>) -> MutexGuard<'_, Shared<T>> {
    shared
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// OpenRGB `KeepaliveThread`: repeat a frame while dynamic colours are on.
fn keepalive<T: Transport>(shared: &Mutex<Shared<T>>, stop: &AtomicBool) {
    while !stop.load(Ordering::Acquire) {
        thread::sleep(KEEPALIVE_TICK);

        let mut shared = lock(shared);

        if shared.direct_active && shared.last_frame.elapsed() > KEEPALIVE_AFTER {
            // A failed refresh is retried at the next tick
            let _ = shared.link.refresh_direct();
            shared.last_frame = Instant::now();
        }
    }
}

struct EvisionV2Device<T: Transport + 'static> {
    info: DeviceInfo,
    layout: Layout,
    map_size: usize,
    shared: Arc<Mutex<Shared<T>>>,
    stop: Arc<AtomicBool>,
    keepalive: Option<JoinHandle<()>>,
}

impl<T: Transport + 'static> EvisionV2Device<T> {
    fn new(info: DeviceInfo, layout: Layout, map_size: usize, link: Link<T>) -> Self {
        EvisionV2Device {
            info,
            layout,
            map_size,
            shared: Arc::new(Mutex::new(Shared {
                link,
                direct_active: false,
                last_frame: Instant::now(),
            })),
            stop: Arc::new(AtomicBool::new(false)),
            keepalive: None,
        }
    }

    /// The Logo or Edge part that zone `zone` is (zone 0 is the keys).
    fn part_of(&self, zone: usize) -> Option<Part> {
        self.layout.parts().get(zone.checked_sub(1)?).copied()
    }

    fn start_keepalive(&mut self) -> Result<(), Error> {
        if self.keepalive.is_some() {
            return Ok(());
        }

        let shared = Arc::clone(&self.shared);
        let stop = Arc::clone(&self.stop);
        let handle = thread::Builder::new()
            .name("evision-keepalive".to_string())
            .spawn(move || keepalive(&shared, &stop))
            .map_err(|err| Error::io("starting the keep-alive thread", err))?;

        self.keepalive = Some(handle);
        Ok(())
    }
}

impl<T: Transport + 'static> Device for EvisionV2Device<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let keys = self.layout.led_count();
        let parts = self.layout.parts();

        if colors.len() != keys + parts.len() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                keys + parts.len(),
                colors.len()
            )));
        }

        let mut first_error = None;

        {
            let mut shared = lock(&self.shared);

            match shared
                .link
                .send_direct(self.layout, self.map_size, &colors[..keys])
            {
                Ok(()) => {
                    shared.direct_active = true;
                    shared.last_frame = Instant::now();
                }
                Err(err) => first_error = Some(err),
            }
        }

        if first_error.is_none() {
            if let Err(err) = self.start_keepalive() {
                first_error = Some(err);
            }
        }

        for (part, &color) in parts.iter().zip(&colors[keys..]) {
            let result = lock(&self.shared).link.show_static(*part, color);

            if let Err(err) = result {
                first_error.get_or_insert(err);
            }
        }

        first_error.map_or(Ok(()), Err)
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
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        // No mode packet for Direct, the dynamic colours are the mode
        if mode.value == u32::from(MODE_DIRECT) {
            return self.set_colors(colors);
        }

        let block = keyboard_block(mode, settings);
        let custom_set = (mode.value as u8 == MODE_CUSTOM).then_some((mode.value >> 8) as u8);
        let mut shared = lock(&self.shared);

        shared.link.write_mode(None, &block, custom_set)?;

        // OpenRGB's keep-alive thread ends the dynamic colours once the
        // active mode is no longer Direct
        if shared.direct_active {
            shared.direct_active = false;
            shared.link.end_direct()?;
        }

        Ok(())
    }

    fn zone_modes(&self, zone: usize) -> Vec<ModeInfo> {
        if self.part_of(zone).is_some() {
            part_modes()
        } else {
            Vec::new()
        }
    }

    fn set_zone_mode(
        &mut self,
        zone: usize,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let part = self.part_of(zone).ok_or_else(|| {
            Error::unsupported(format!(
                "{}: zone {zone} has no lighting modes of its own",
                self.info.name
            ))
        })?;
        let modes = part_modes();
        let mode = modes.get(index).ok_or_else(|| {
            Error::unsupported(format!("{}: no zone mode {index}", self.info.name))
        })?;
        let block = part_block(part, mode, settings);

        lock(&self.shared).link.write_mode(Some(part), &block, None)
    }
}

impl<T: Transport + 'static> Drop for EvisionV2Device<T> {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);

        if let Some(handle) = self.keepalive.take() {
            let _ = handle.join();
        }

        let mut shared = lock(&self.shared);

        if shared.direct_active {
            let _ = shared.link.end_direct();
            shared.direct_active = false;
        }
    }
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

fn model_of(info: &HidDeviceInfo) -> Option<&'static Model> {
    MODELS
        .iter()
        .find(|model| info.matches(model.vendor_id, model.product_id))
        .filter(|_| info.interface_number == Some(INTERFACE) && info.has_usage_page(USAGE_PAGE))
}

fn build_info(node: &HidDeviceInfo, model: &Model) -> DeviceInfo {
    let mut zones = vec![ZoneInfo::fixed("Keyboard", model.layout.led_count())];
    zones.extend(
        model
            .layout
            .parts()
            .iter()
            .map(|part| ZoneInfo::fixed(part.zone_name(), 1)),
    );

    DeviceInfo {
        id: node.stable_id(),
        name: model.name.to_string(),
        vendor: model.vendor.to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones,
    }
}

struct EvisionV2Keyboard;

impl Driver for EvisionV2Keyboard {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static Model)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|info| model_of(info).map(|model| (info.clone(), model)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut found_ids = HashSet::new();

        for (node, model) in nodes {
            let id = node.stable_id();

            if found_ids.contains(&id) {
                continue;
            }

            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };
            let mut link = Link { io };

            let map_size = match link.read_capabilities() {
                Ok(map_size) => map_size,
                Err(err) => {
                    ctx.log(format!("{path}: {err}"));
                    continue;
                }
            };

            if map_size < model.layout.required_map_size() {
                ctx.log(format!(
                    "{path}: colour map of {map_size} slots is too small for {}",
                    model.name
                ));
                continue;
            }

            let info = build_info(&node, model);
            ctx.log(format!(
                "{path}: {} with {} LEDs, colour map of {map_size} slots",
                info.name,
                info.led_count()
            ));
            found_ids.insert(id);
            devices.push(Box::new(EvisionV2Device::new(
                info,
                model.layout,
                map_size,
                link,
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

// ---------------------------------------------------------------------------
// OpenRGB import
// ---------------------------------------------------------------------------

/// The colours OpenRGB shows for the keyboard part: per-LED colours in
/// Direct mode, the mode colour on every LED in Static mode, otherwise the
/// stored per-LED colours as the closest static equivalent. The logo and
/// edge are separate controllers in OpenRGB; they get the colour of the
/// first key.
fn import_colors(controller: &OpenRgbController, layout: Layout) -> Vec<Rgb> {
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));
    let mut colors = match mode {
        Some(mode) if mode.name == "Static" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; layout.led_count()]
        }
        _ => controller.effective_colors(),
    };

    if let Some(&first) = colors.first() {
        colors.resize(layout.led_count(), first);
        colors.extend(std::iter::repeat_n(first, layout.parts().len()));
    }

    colors
}

/// Maps the keyboard controller of an OpenRGB EVision V2 / Endorfy device to
/// the id of the node its location names on the running system. OpenRGB's
/// Logo and Edge controllers are recognised by their names and the Endorfy
/// edge (same name, no "Direct" mode) is ignored.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    let model = MODELS.iter().find(|model| {
        controller.name == model.name && controller.vendor.eq_ignore_ascii_case("EVision")
    })?;

    if !controller.modes.iter().any(|mode| mode.name == "Direct") {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| {
        node.path.as_os_str() == path && model_of(node).is_some_and(|m| m.name == model.name)
    })?;
    let colors = import_colors(controller, model.layout);

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        controller.name.clone(),
        colors,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ModeChoice};
    use crate::openrgb::OpenRgbMode;
    use std::collections::VecDeque;
    use std::path::PathBuf;

    type Written = Arc<Mutex<Vec<Vec<u8>>>>;

    const MAP_SIZE: usize = 128;

    /// A V2 keyboard: answers like the firmware (echoes the header and the
    /// checksum), serves capabilities and a config area, stores config
    /// writes, and records every request.
    struct FakeKeyboard {
        written: Written,
        queue: VecDeque<Vec<u8>>,
        config: Arc<Mutex<Vec<u8>>>,
        /// Foreign reports queued before every answer.
        noise: bool,
    }

    impl FakeKeyboard {
        fn new() -> (FakeKeyboard, Written, Arc<Mutex<Vec<u8>>>) {
            let written = Arc::new(Mutex::new(Vec::new()));
            let config = Arc::new(Mutex::new(vec![0u8; 0x100]));
            let node = FakeKeyboard {
                written: Arc::clone(&written),
                queue: VecDeque::new(),
                config: Arc::clone(&config),
                noise: false,
            };
            (node, written, config)
        }
    }

    impl Transport for FakeKeyboard {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.written.lock().unwrap().push(report.to_vec());

            if self.noise {
                self.queue.push_back(vec![0x01, 0x00, 0x00]);
            }

            let mut reply = report.to_vec();
            let size = usize::from(report[4]);
            let offset = usize::from(report[5]) | usize::from(report[6]) << 8;
            let mut config = self.config.lock().unwrap();

            match report[3] {
                CMD_READ_CAPABILITIES => {
                    reply[8..15].copy_from_slice(&[0xAA, 0x55, 0, 0, 0, MAP_SIZE as u8, 4]);
                }
                CMD_READ_CONFIG => {
                    reply[8..8 + size].copy_from_slice(&config[offset..offset + size]);
                }
                CMD_WRITE_CONFIG => {
                    config[offset..offset + size].copy_from_slice(&report[8..8 + size]);
                }
                _ => {}
            }

            self.queue.push_back(reply);
            Ok(report.len())
        }

        fn read_report(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            match self.queue.pop_front() {
                Some(report) => {
                    buffer[..report.len()].copy_from_slice(&report);
                    Ok(report.len())
                }
                None => Ok(0),
            }
        }
    }

    fn node(vendor_id: u16, product_id: u16, interface: Option<u8>, page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id,
            product_id,
            interface_number: interface,
            serial: "ABC123".to_string(),
            name: "Keyboard".to_string(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input1".to_string(),
            usages: vec![hid::HidUsage { page, usage: 1 }],
        }
    }

    fn device(model: &Model) -> (EvisionV2Device<FakeKeyboard>, Written, Arc<Mutex<Vec<u8>>>) {
        let (io, written, config) = FakeKeyboard::new();
        let info = build_info(
            &node(model.vendor_id, model.product_id, Some(1), USAGE_PAGE),
            model,
        );
        (
            EvisionV2Device::new(info, model.layout, MAP_SIZE, Link { io }),
            written,
            config,
        )
    }

    fn commands(written: &Written) -> Vec<u8> {
        written.lock().unwrap().iter().map(|p| p[3]).collect()
    }

    #[test]
    fn layout_tables_are_consistent() {
        for layout in [Layout::Evision, Layout::Endorfy] {
            let map = layout.map();
            let mut slots: Vec<u8> = map.to_vec();
            slots.sort_unstable();
            slots.dedup();

            assert_eq!(map.len(), layout.led_count());
            assert_eq!(slots.len(), map.len(), "slots must be unique");
            assert_eq!(layout.required_map_size(), 125);
        }

        assert_eq!(Layout::Evision.led_count(), 106);
        assert_eq!(Layout::Endorfy.led_count(), 104);
        assert_eq!(Layout::Evision.parts(), &[Part::Logo, Part::Edge]);
        assert!(Layout::Endorfy.parts().is_empty());
    }

    #[test]
    fn layout_spot_checks_follow_openrgb() {
        let names = Layout::Evision.led_names();
        let map = Layout::Evision.map();

        assert_eq!(names[0], "Key: Escape");
        assert_eq!(names[1], "Key: F1");
        assert_eq!(names[16], "Key: `");
        assert_eq!(names[71], "Key: Enter (ISO)");
        assert_eq!(names[105], "Key: Number Pad .");
        assert_eq!((map[0], map[1], map[16], map[105]), (0, 12, 1, 119));

        let endorfy = Layout::Endorfy.led_names();
        assert_eq!(endorfy[70], "Key: Enter");
        assert_eq!(endorfy[103], "Key: Number Pad .");
        assert_eq!(Layout::Endorfy.map()[103], 124);
    }

    #[test]
    fn registers_both_models() {
        let bygg = node(0x320F, 0x5041, Some(1), USAGE_PAGE);
        let endorfy = node(0x3299, 0x0012, Some(1), USAGE_PAGE);

        assert_eq!(model_of(&bygg).unwrap().layout, Layout::Evision);
        assert_eq!(model_of(&endorfy).unwrap().name, "Endorfy Omnis");
        assert!(model_of(&node(0x320F, 0x5041, Some(0), USAGE_PAGE)).is_none());
        assert!(model_of(&node(0x320F, 0x5041, Some(1), 0xFF00)).is_none());
        assert!(model_of(&node(0x320F, 0x5000, Some(1), USAGE_PAGE)).is_none());
        assert!(model_of(&node(0x3299, 0x5041, Some(1), USAGE_PAGE)).is_none());
    }

    #[test]
    fn builds_queries() {
        let (packet, checksum) = build_query(CMD_READ_CAPABILITIES, 0, None, 7);

        assert_eq!(
            &packet[..8],
            &[0x04, 0x0A, 0x00, 0x03, 0x07, 0x00, 0x00, 0x00]
        );
        assert_eq!(checksum, 10);

        let (packet, checksum) = build_query(CMD_WRITE_CONFIG, 0x0141, Some(&[0xFF, 0x80]), 2);

        assert_eq!(&packet[3..10], &[0x06, 0x02, 0x41, 0x01, 0x00, 0xFF, 0x80]);
        assert_eq!(checksum, 0x06 + 0x02 + 0x41 + 0x01 + 0xFF + 0x80);
        assert_eq!(u16::from(packet[1]) | u16::from(packet[2]) << 8, checksum);

        // Longer than a packet: clamped
        let (packet, _) = build_query(CMD_WRITE_CONFIG, 0, Some(&[1; 100]), 100);
        assert_eq!(packet[4], 56);
        assert_eq!(packet[63], 1);
    }

    #[test]
    fn places_leds_at_their_slots() {
        let colors: Vec<Rgb> = (0..106).map(|i| Rgb::new(i as u8 + 1, 2, 3)).collect();
        let frame = direct_frame(Layout::Evision.map(), MAP_SIZE, &colors);

        assert_eq!(frame.len(), 3 * MAP_SIZE);
        // LED 0 (Escape) at slot 0, LED 1 (F1) at slot 12, LED 105 at 119
        assert_eq!(&frame[0..3], &[1, 2, 3]);
        assert_eq!(&frame[36..39], &[2, 2, 3]);
        assert_eq!(&frame[357..360], &[106, 2, 3]);
        // Slot 6 is a blank space and stays black
        assert_eq!(&frame[18..21], &[0, 0, 0]);

        // A map too small for the layout drops the LEDs that do not fit
        let small = direct_frame(Layout::Evision.map(), 10, &colors);
        assert_eq!(small.len(), 30);
        assert_eq!(&small[0..3], &[1, 2, 3]);
    }

    #[test]
    fn builds_static_blocks() {
        let color = Rgb::new(0x11, 0x22, 0x33);
        let off = [5, 0, 0, 0, 0, 0, 0, 0, 0, 0];

        assert_eq!(
            static_block(Part::Logo, color, &off),
            vec![4, 4, 0, 1, 0, 0x11, 0x22, 0x33, 0, 0]
        );
        // OpenRGB's 7-byte edge block holds red and green only
        assert_eq!(
            static_block(Part::Edge, color, &off),
            vec![4, 4, 0, 1, 0, 0x11, 0x22]
        );
        // Static at brightness 2 stays at 2, brightness 0 becomes 4
        assert_eq!(static_block(Part::Edge, color, &[4, 2])[1], 2);
        assert_eq!(static_block(Part::Edge, color, &[4, 0])[1], 4);
        assert_eq!(Part::Logo.size(), 10);
        assert_eq!(Part::Edge.size(), 7);
    }

    #[test]
    fn parses_capabilities() {
        assert_eq!(
            parse_capabilities(&[0xAA, 0x55, 0, 0, 0, 125, 4]).unwrap(),
            125
        );
        // OpenRGB accepts one matching signature byte
        assert_eq!(parse_capabilities(&[0xAA, 0x00, 0, 0, 0, 7, 4]).unwrap(), 7);
        assert!(parse_capabilities(&[0x00, 0x00, 0, 0, 0, 7, 4]).is_err());
        assert!(parse_capabilities(&[0xAA, 0x55]).is_err());
    }

    #[test]
    fn queries_verify_answers() {
        let (io, written, _) = FakeKeyboard::new();
        let mut link = Link { io };

        assert_eq!(link.read_capabilities().unwrap(), MAP_SIZE);
        assert_eq!(commands(&written), vec![CMD_READ_CAPABILITIES]);

        // Foreign reports are skipped
        link.io.noise = true;
        assert_eq!(link.read_capabilities().unwrap(), MAP_SIZE);
    }

    #[test]
    fn rejects_bad_answers() {
        struct Broken(u8);

        impl Transport for Broken {
            fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
                Ok(report.len())
            }

            fn read_report(&mut self, buffer: &mut [u8], _t: Duration) -> io::Result<usize> {
                if self.0 == 0 {
                    return Ok(0);
                }

                buffer.fill(0);
                buffer[0] = REPORT_ID;
                buffer[7] = self.0;
                Ok(PACKET_LEN)
            }
        }

        // No answer
        assert!(Link { io: Broken(0) }.query(3, 0, None, 7).is_err());
        // Wrong checksum and command (the broken answer echoes nothing)
        assert!(Link { io: Broken(1) }.query(3, 0, None, 7).is_err());
    }

    #[test]
    fn splits_the_direct_frame_into_pieces() {
        let (mut device, written, _) = device(&MODELS[0]);
        let mut colors = vec![Rgb::new(0, 0, 0); 108];
        colors[1] = Rgb::new(9, 8, 7);

        device.set_colors(&colors).unwrap();

        let written = written.lock().unwrap();
        let direct: Vec<&Vec<u8>> = written
            .iter()
            .filter(|p| p[3] == CMD_SEND_DYNAMIC_COLORS)
            .collect();

        // 3 * 128 = 384 bytes: six pieces of 56 and one of 48
        assert_eq!(direct.len(), 7);
        assert!(direct[..6].iter().all(|p| p[4] == 56));
        assert_eq!(direct[6][4], 48);
        let offsets: Vec<usize> = direct
            .iter()
            .map(|p| usize::from(p[5]) | usize::from(p[6]) << 8)
            .collect();
        assert_eq!(offsets, vec![0, 56, 112, 168, 224, 280, 336]);
        // F1 is LED 1 at slot 12, byte 36 = piece 0 offset 36 + header 8
        assert_eq!(&direct[0][8 + 36..8 + 39], &[9, 8, 7]);
    }

    #[test]
    fn logo_and_edge_use_the_static_mode_and_skip_equal_blocks() {
        let (mut device, written, config) = device(&MODELS[0]);
        let mut colors = vec![Rgb::BLACK; 108];
        colors[106] = Rgb::new(1, 2, 3);
        colors[107] = Rgb::new(4, 5, 6);

        device.set_colors(&colors).unwrap();

        {
            let config = config.lock().unwrap();
            // Profile 0: logo at 1 + 0x1A, edge at 1 + 0x24
            assert_eq!(&config[0x1B..0x25], &[4, 4, 0, 1, 0, 1, 2, 3, 0, 0]);
            assert_eq!(&config[0x25..0x2C], &[4, 4, 0, 1, 0, 4, 5]);
        }

        let first = commands(&written);
        let configure = |cmd: u8| first.iter().filter(|&&c| c == cmd).count();
        assert_eq!(configure(CMD_BEGIN_CONFIGURE), 2);
        assert_eq!(configure(CMD_END_CONFIGURE), 2);
        assert_eq!(configure(CMD_WRITE_CONFIG), 2);

        // The same colours again write nothing to the profile
        written.lock().unwrap().clear();
        device.set_colors(&colors).unwrap();
        let second = commands(&written);
        assert!(!second.contains(&CMD_WRITE_CONFIG));
        assert!(!second.contains(&CMD_BEGIN_CONFIGURE));
        assert!(second.contains(&CMD_READ_CONFIG));
    }

    #[test]
    fn uses_the_current_profile_of_the_keyboard() {
        let (mut device, _, config) = device(&MODELS[0]);
        config.lock().unwrap()[0] = 2;

        let mut colors = vec![Rgb::BLACK; 108];
        colors[106] = Rgb::new(1, 2, 3);
        device.set_colors(&colors).unwrap();

        // Profile 2 starts at 1 + 2 * 0x40
        let config = config.lock().unwrap();
        assert_eq!(
            &config[0x81 + 0x1A..0x81 + 0x1A + 8],
            &[4, 4, 0, 1, 0, 1, 2, 3]
        );
        assert_eq!(config[0x1B], 0);
    }

    #[test]
    fn endorfy_has_only_the_keyboard_zone() {
        let (mut device, written, _) = device(&MODELS[1]);

        assert_eq!(device.info().zones.len(), 1);
        assert_eq!(device.info().led_count(), 104);

        device.set_colors(&vec![Rgb::WHITE; 104]).unwrap();

        let commands = commands(&written);
        assert!(commands.iter().all(|&c| c == CMD_SEND_DYNAMIC_COLORS));
        assert!(device.set_colors(&vec![Rgb::WHITE; 105]).is_err());
    }

    #[test]
    fn ends_dynamic_colors_when_dropped() {
        let (mut device, written, _) = device(&MODELS[1]);

        // Never used: nothing is sent on drop
        let (idle, idle_written, _) = self::device(&MODELS[1]);
        drop(idle);
        assert!(idle_written.lock().unwrap().is_empty());

        device.set_colors(&vec![Rgb::WHITE; 104]).unwrap();
        written.lock().unwrap().clear();
        drop(device);

        assert_eq!(commands(&written), vec![CMD_END_DYNAMIC_COLORS]);
    }

    #[test]
    fn describes_the_devices() {
        let (bygg, _, _) = device(&MODELS[0]);
        let info = bygg.info();

        assert_eq!(info.id, "hid:320f:5041:ABC123");
        assert_eq!(info.name, "EVision Keyboard 320F:5041");
        assert_eq!(info.vendor, "EVision");
        assert_eq!(info.kind, DeviceKind::Keyboard);
        let zones: Vec<(&str, usize)> = info
            .zones
            .iter()
            .map(|zone| (zone.name.as_str(), zone.led_count))
            .collect();
        assert_eq!(zones, vec![("Keyboard", 106), ("Logo", 1), ("Edge", 1)]);

        let (endorfy, _, _) = device(&MODELS[1]);
        assert_eq!(endorfy.info().name, "Endorfy Omnis");
        assert_eq!(endorfy.info().vendor, "Endorfy");
    }

    fn controller(name: &str, modes: &[&str], colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: name.to_string(),
            vendor: "Evision".to_string(),
            location: "HID: /dev/hidraw5".to_string(),
            active_mode: Some(0),
            modes: modes
                .iter()
                .map(|name| OpenRgbMode {
                    name: name.to_string(),
                    colors: vec![Rgb::new(9, 8, 7)],
                })
                .collect(),
            colors,
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_the_keyboard_controller() {
        let nodes = [node(0x320F, 0x5041, Some(1), USAGE_PAGE)];
        let per_led: Vec<Rgb> = (0..106).map(|i| Rgb::new(i as u8, 0, 0)).collect();

        let config = import_with(
            &controller("EVision Keyboard 320F:5041", &["Direct", "Static"], per_led),
            &nodes,
        )
        .unwrap();

        assert_eq!(config.id, "hid:320f:5041:ABC123");
        assert_eq!(config.colors.len(), 108);
        assert_eq!(config.colors[5], Rgb::new(5, 0, 0));
        // Logo and Edge take the first key's colour
        assert_eq!(config.colors[106], Rgb::BLACK);

        let fixed = import_with(
            &controller(
                "EVision Keyboard 320F:5041",
                &["Static", "Direct"],
                vec![Rgb::WHITE; 106],
            ),
            &nodes,
        )
        .unwrap();
        assert_eq!(fixed.colors, vec![Rgb::new(9, 8, 7); 108]);
    }

    #[test]
    fn import_skips_other_controllers() {
        let nodes = [
            node(0x320F, 0x5041, Some(1), USAGE_PAGE),
            node(0x3299, 0x0012, Some(1), USAGE_PAGE),
        ];
        let colors = vec![Rgb::WHITE; 106];

        // The logo and edge controllers carry a suffix
        for name in [
            "EVision Keyboard 320F:5041 Logo",
            "EVision Keyboard 320F:5041 Edge",
        ] {
            assert!(import_with(&controller(name, &["Static"], colors.clone()), &nodes).is_none());
        }

        // The Endorfy edge shares the keyboard's name but has no Direct mode
        let edge = controller("Endorfy Omnis", &["Freeze", "Static"], colors.clone());
        assert!(import_with(&edge, &nodes).is_none());

        let keyboard = controller("Endorfy Omnis", &["Direct"], vec![Rgb::WHITE; 104]);
        let config = import_with(&keyboard, &nodes).unwrap();
        assert_eq!(config.id, "hid:3299:0012:ABC123");
        assert_eq!(config.colors.len(), 104);

        let mut moved = controller("Endorfy Omnis", &["Direct"], vec![Rgb::WHITE; 104]);
        moved.location = "HID: /dev/hidraw9".to_string();
        assert!(import_with(&moved, &nodes).is_none());

        let mut foreign = controller("Endorfy Omnis", &["Direct"], vec![Rgb::WHITE; 104]);
        foreign.vendor = "Corsair".to_string();
        assert!(import_with(&foreign, &nodes).is_none());
    }

    fn mode_index(modes: &[ModeInfo], name: &str) -> usize {
        find_mode(modes, name).unwrap()
    }

    fn settings(mode: &ModeInfo, choice: ModeChoice) -> ModeSettings {
        mode.settings(&choice)
    }

    #[test]
    fn keyboard_mode_list_follows_openrgb() {
        let modes = keyboard_modes();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert_eq!(modes.len(), 29);
        assert_eq!(
            &names[..19],
            [
                "Direct",
                "Color Wave short",
                "Color Wave long",
                "Color Wheel",
                "Spectrum Cycle",
                "Breathing",
                "Static",
                "Reactive",
                "Reactive Ripple",
                "Reactive Line",
                "Starlight",
                "Blooming",
                "Rainbow Wave vertical",
                "Hurricane",
                "Accumulate",
                "Starlight slow",
                "Visor",
                "Surmount",
                "Rainbow Circle",
            ]
        );
        assert_eq!(names[19], "Custom 1");
        assert_eq!(names[28], "Custom 10");
        assert_eq!(modes[19].value, 0x14);
        assert_eq!(modes[28].value, 0x0914);

        let direct = &modes[0];
        assert_eq!(direct.value, 0xFF);
        assert_eq!(direct.defaults.color_mode, ColorMode::PerLed);
        assert!(!direct.saves_automatically());

        let wave = &modes[1];
        assert_eq!(wave.value, 0x01);
        assert_eq!(
            (wave.speed_min, wave.speed_max, wave.defaults.speed),
            (5, 0, 3)
        );
        assert_eq!(wave.defaults.brightness, 4);
        assert_eq!(wave.defaults.color_mode, ColorMode::Random);
        assert_eq!(
            wave.color_modes(),
            [ColorMode::ModeSpecific, ColorMode::Random]
        );
        assert_eq!(wave.directions(), [Direction::Left, Direction::Right]);
        assert!(wave.saves_automatically());

        let static_mode = &modes[6];
        assert!(!static_mode.has_speed());
        assert_eq!(static_mode.defaults.colors, vec![Rgb::BLACK]);
        assert_eq!(modes[4].color_modes(), [ColorMode::None]);
        assert_eq!(modes[11].color_modes(), [ColorMode::None]);
        assert_eq!(modes[12].directions(), [Direction::Up, Direction::Down]);
        assert_eq!(modes[17].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(modes[17].color_modes(), [ColorMode::ModeSpecific]);
        assert!(!modes[17].has_speed());
        assert!(modes[18].has(ModeFlags::DIRECTION_LR) && !modes[18].has_speed());
        assert!(modes[19..].iter().all(|mode| mode.saves_automatically()));
    }

    #[test]
    fn part_mode_list_follows_openrgb() {
        let modes = part_modes();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert_eq!(
            names,
            ["Color Wave", "Breathing", "Yoyo", "Blink", "Static", "Off"]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0, 1, 2, 3, 4, 5]);
        assert_eq!(modes[0].directions(), [Direction::Left, Direction::Right]);
        assert!(modes[..5].iter().all(|mode| mode.has_brightness()));
        assert!(!modes[5].has_brightness() && modes[5].color_modes() == [ColorMode::None]);
        assert!(modes.iter().all(ModeInfo::saves_automatically));
    }

    #[test]
    fn only_the_evision_layout_has_zone_modes() {
        let (bygg, _, _) = device(&MODELS[0]);
        let (endorfy, _, _) = device(&MODELS[1]);

        assert_eq!(bygg.modes().len(), 29);
        assert!(bygg.zone_modes(0).is_empty());
        assert_eq!(bygg.zone_modes(1).len(), 6);
        assert_eq!(bygg.zone_modes(2).len(), 6);
        assert!(bygg.zone_modes(3).is_empty());
        assert_eq!(endorfy.modes().len(), 29);
        assert!(endorfy.zone_modes(1).is_empty());
    }

    #[test]
    fn writes_the_mode_block_with_speed_direction_and_color() {
        let (mut device, written, config) = device(&MODELS[0]);
        let modes = keyboard_modes();
        let index = mode_index(&modes, "Color Wave long");
        let wave = settings(
            &modes[index],
            ModeChoice {
                speed: Some(1),
                brightness: Some(2),
                direction: Some(Direction::Right),
                color_mode: Some(ColorMode::ModeSpecific),
                colors: Some(vec![Rgb::new(0x11, 0x22, 0x33)]),
                ..ModeChoice::new("Color Wave long")
            },
        );

        device.set_mode(index, &wave, &[]).unwrap();

        assert_eq!(
            commands(&written),
            vec![
                CMD_BEGIN_CONFIGURE,
                CMD_READ_CONFIG,
                CMD_WRITE_CONFIG,
                CMD_END_CONFIGURE
            ]
        );
        let written = written.lock().unwrap();
        // The block goes to profile 0 at offset 1, 18 bytes
        assert_eq!(written[2][4], 18);
        assert_eq!((written[2][5], written[2][6]), (1, 0));

        let config = config.lock().unwrap();
        // mode, brightness, speed, direction (Right: 1 - 1), random, colour
        assert_eq!(&config[1..9], &[0x02, 2, 1, 0, 0, 0x11, 0x22, 0x33]);
        assert!(config[9..19].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn left_sends_one_and_random_sends_255() {
        let (mut device, _, config) = device(&MODELS[0]);
        let modes = keyboard_modes();
        let index = mode_index(&modes, "Breathing");
        let random = settings(&modes[index], ModeChoice::new("Breathing"));

        assert_eq!(random.color_mode, ColorMode::Random);
        device.set_mode(index, &random, &[]).unwrap();
        // Random colours: flag 255, the mode colour is still sent
        assert_eq!(
            &config.lock().unwrap()[1..9],
            &[0x05, 4, 3, 1, 255, 0, 0, 0]
        );

        let index = mode_index(&modes, "Color Wheel");
        let wheel = settings(&modes[index], ModeChoice::new("Color Wheel"));
        assert_eq!(wheel.direction, Direction::Left);
        device.set_mode(index, &wheel, &[]).unwrap();
        assert_eq!(&config.lock().unwrap()[1..5], &[0x03, 4, 3, 1]);

        let index = mode_index(&modes, "Rainbow Wave vertical");
        let down = settings(
            &modes[index],
            ModeChoice {
                direction: Some(Direction::Down),
                ..ModeChoice::new("Rainbow Wave vertical")
            },
        );
        device.set_mode(index, &down, &[]).unwrap();
        // Down is 3: 1 - (3 & 1) = 0; Up (the default) sends 1
        assert_eq!(&config.lock().unwrap()[1..5], &[0x0C, 4, 3, 0]);
        let up = settings(&modes[index], ModeChoice::new("Rainbow Wave vertical"));
        device.set_mode(index, &up, &[]).unwrap();
        assert_eq!(config.lock().unwrap()[4], 1);
    }

    #[test]
    fn surmount_picks_its_color_index_from_the_hue() {
        let cases = [
            (Rgb::new(255, 0, 0), 0),
            // Exactly 30 degrees is still red
            (Rgb::new(255, 128, 0), 0),
            (Rgb::new(255, 200, 0), 1),
            (Rgb::new(255, 255, 0), 1),
            (Rgb::new(0, 255, 0), 2),
            (Rgb::new(0, 255, 255), 3),
            (Rgb::new(0, 0, 255), 3),
            // Magenta is exactly 300 degrees: cyan, as in OpenRGB
            (Rgb::new(255, 0, 255), 3),
            (Rgb::new(255, 0, 128), 0),
            // Greys have no hue: OpenRGB's -1 is stored unsigned, so red
            (Rgb::new(90, 90, 90), 0),
            (Rgb::BLACK, 0),
        ];

        for (color, index) in cases {
            assert_eq!(surmount_color_index(color), index, "{color:?}");
        }

        let (mut device, _, config) = device(&MODELS[0]);
        let modes = keyboard_modes();
        let surmount = mode_index(&modes, "Surmount");
        let green = settings(
            &modes[surmount],
            ModeChoice {
                colors: Some(vec![Rgb::new(0, 255, 0)]),
                ..ModeChoice::new("Surmount")
            },
        );

        device.set_mode(surmount, &green, &[]).unwrap();

        let config = config.lock().unwrap();
        assert_eq!(&config[1..9], &[0x11, 4, 0, 1, 0, 0, 255, 0]);
        assert_eq!(config[1 + BLOCK_LED_MODE], 2);
    }

    #[test]
    fn custom_sets_switch_the_stored_colour_set() {
        let (mut device, written, config) = device(&MODELS[0]);
        let modes = keyboard_modes();
        let index = mode_index(&modes, "Custom 4");
        let custom = settings(&modes[index], ModeChoice::new("Custom 4"));

        assert_eq!(custom.color_mode, ColorMode::PerLed);
        device
            .set_mode(index, &custom, &vec![Rgb::WHITE; 108])
            .unwrap();

        // No colour data is written, only the mode block and the set index
        assert_eq!(
            commands(&written),
            vec![
                CMD_BEGIN_CONFIGURE,
                CMD_READ_CONFIG,
                CMD_WRITE_CONFIG,
                CMD_WRITE_CONFIG,
                CMD_END_CONFIGURE
            ]
        );
        let config = config.lock().unwrap();
        assert_eq!(&config[1..9], &[0x14, 4, 0, 1, 0, 0, 0, 0]);
        // Byte 0x11 stays clear; the set index goes to profile offset 0x19
        assert_eq!(config[1 + BLOCK_LED_MODE], 0);
        assert_eq!(config[1 + usize::from(PARAMETER_CURRENT_CUSTOM_MODE)], 3);
    }

    #[test]
    fn writes_into_the_current_profile() {
        let (mut device, _, config) = device(&MODELS[1]);
        config.lock().unwrap()[0] = 1;
        let modes = keyboard_modes();
        let index = mode_index(&modes, "Spectrum Cycle");
        let spectrum = settings(&modes[index], ModeChoice::new("Spectrum Cycle"));

        device.set_mode(index, &spectrum, &[]).unwrap();

        let config = config.lock().unwrap();
        // Profile 1 starts at 1 + 0x40; no colours: black, random 0
        assert_eq!(&config[0x41..0x49], &[0x04, 4, 3, 1, 0, 0, 0, 0]);
        assert_eq!(config[1], 0);
    }

    #[test]
    fn direct_sends_colors_and_a_mode_ends_them() {
        let (mut device, written, config) = device(&MODELS[1]);
        let modes = keyboard_modes();

        let direct = settings(&modes[0], ModeChoice::new("Direct"));
        device.set_mode(0, &direct, &vec![Rgb::WHITE; 104]).unwrap();
        assert!(commands(&written)
            .iter()
            .all(|&command| command == CMD_SEND_DYNAMIC_COLORS));
        assert_eq!(config.lock().unwrap()[1], 0);

        written.lock().unwrap().clear();
        let index = mode_index(&modes, "Static");
        let fixed = settings(&modes[index], ModeChoice::new("Static"));
        device.set_mode(index, &fixed, &[]).unwrap();

        assert_eq!(
            commands(&written),
            vec![
                CMD_BEGIN_CONFIGURE,
                CMD_READ_CONFIG,
                CMD_WRITE_CONFIG,
                CMD_END_CONFIGURE,
                CMD_END_DYNAMIC_COLORS
            ]
        );
        assert_eq!(config.lock().unwrap()[1], 0x06);

        // Dynamic colours are off now: a drop sends nothing more
        written.lock().unwrap().clear();
        drop(device);
        assert!(written.lock().unwrap().is_empty());
    }

    #[test]
    fn zone_modes_write_the_logo_and_edge_blocks() {
        let (mut device, written, config) = device(&MODELS[0]);
        let modes = part_modes();
        let breathing = mode_index(&modes, "Breathing");
        let logo = settings(
            &modes[breathing],
            ModeChoice {
                speed: Some(5),
                brightness: Some(3),
                color_mode: Some(ColorMode::ModeSpecific),
                colors: Some(vec![Rgb::new(1, 2, 3)]),
                ..ModeChoice::new("Breathing")
            },
        );

        device.set_zone_mode(1, breathing, &logo, &[]).unwrap();

        {
            let config = config.lock().unwrap();
            // Logo block: 10 bytes at profile offset 1 + 0x1A
            assert_eq!(&config[0x1B..0x25], &[0x01, 3, 5, 1, 0, 1, 2, 3, 0, 0]);
            assert_eq!(config[0x25], 0);
        }
        assert_eq!(
            commands(&written),
            vec![
                CMD_BEGIN_CONFIGURE,
                CMD_READ_CONFIG,
                CMD_WRITE_CONFIG,
                CMD_END_CONFIGURE
            ]
        );

        // The edge block is 7 bytes: blue is cut off (OpenRGB quirk)
        let blink = mode_index(&modes, "Blink");
        let edge = settings(
            &modes[blink],
            ModeChoice {
                direction: None,
                color_mode: Some(ColorMode::ModeSpecific),
                colors: Some(vec![Rgb::new(4, 5, 6)]),
                ..ModeChoice::new("Blink")
            },
        );
        device.set_zone_mode(2, blink, &edge, &[]).unwrap();
        {
            let config = config.lock().unwrap();
            assert_eq!(&config[0x25..0x2C], &[0x03, 4, 3, 1, 0, 4, 5]);
            assert_eq!(config[0x2C], 0);
        }

        // Off: mode 5, everything else zero (direction byte 1)
        let off = mode_index(&modes, "Off");
        let dark = settings(&modes[off], ModeChoice::new("Off"));
        device.set_zone_mode(1, off, &dark, &[]).unwrap();
        assert_eq!(
            &config.lock().unwrap()[0x1B..0x25],
            &[0x05, 0, 0, 1, 0, 0, 0, 0, 0, 0]
        );

        // Left and right of the wave
        let wave = mode_index(&modes, "Color Wave");
        let right = settings(
            &modes[wave],
            ModeChoice {
                direction: Some(Direction::Right),
                ..ModeChoice::new("Color Wave")
            },
        );
        device.set_zone_mode(2, wave, &right, &[]).unwrap();
        assert_eq!(&config.lock().unwrap()[0x25..0x29], &[0x00, 4, 3, 0]);
    }

    fn requests(written: &Written) -> Vec<Vec<u8>> {
        std::mem::take(&mut *written.lock().unwrap())
    }

    /// The dynamic colour frames among `packets`.
    fn frames(packets: &[Vec<u8>]) -> Vec<Vec<u8>> {
        packets
            .iter()
            .filter(|p| p[3] == CMD_SEND_DYNAMIC_COLORS)
            .cloned()
            .collect()
    }

    #[test]
    fn set_colors_after_mode_sends_the_dynamic_colours_again() {
        for model in &MODELS {
            let count = model.layout.led_count() + model.layout.parts().len();
            let colors: Vec<Rgb> = (0..count).map(|i| Rgb::new(i as u8, 7, 9)).collect();

            let (mut fresh, fresh_written, _) = device(model);
            fresh.set_colors(&colors).unwrap();
            let expected = requests(&fresh_written);
            assert_eq!(expected[0][3], CMD_SEND_DYNAMIC_COLORS);

            let modes = keyboard_modes();

            for name in ["Static", "Custom 1", "Direct"] {
                let (mut device, written, _) = device(model);
                let index = mode_index(&modes, name);
                let choice = settings(&modes[index], ModeChoice::new(name));

                // The mode on a fresh keyboard, then the colours: the
                // traffic is that of a fresh `set_colors`
                device.set_mode(index, &choice, &colors).unwrap();
                requests(&written);
                device.set_colors(&colors).unwrap();
                let sent = requests(&written);

                // Direct already wrote the logo and edge, which stay as
                // they are; every other mode leaves them for `set_colors`
                if name == "Direct" {
                    assert_eq!(frames(&sent), frames(&expected), "{name}");
                    assert!(sent.iter().all(|p| p[3] != CMD_WRITE_CONFIG));
                } else {
                    assert_eq!(sent, expected, "{} {name}", model.name);
                }

                // Dynamic colours on, then a mode that has to end them,
                // then the colours again: the same frame
                device.set_mode(index, &choice, &colors).unwrap();
                requests(&written);
                device.set_colors(&colors).unwrap();
                assert_eq!(frames(&requests(&written)), frames(&expected), "{name}");

                // Dynamic colours are on again: dropping ends them
                drop(device);
                assert_eq!(
                    requests(&written).last().map(|p| p[3]),
                    Some(CMD_END_DYNAMIC_COLORS)
                );
            }
        }
    }

    #[test]
    fn set_colors_after_zone_mode_shows_the_static_colour() {
        let model = &MODELS[0];
        let count = model.layout.led_count() + 2;
        let colors = vec![Rgb::new(10, 20, 30); count];

        let (mut fresh, fresh_written, fresh_config) = device(model);
        fresh.set_colors(&colors).unwrap();
        let expected = requests(&fresh_written);
        let expected_config = fresh_config.lock().unwrap().clone();

        let modes = part_modes();

        for name in ["Breathing", "Blink", "Off", "Static"] {
            let (mut device, written, config) = device(model);
            let index = mode_index(&modes, name);
            let choice = settings(&modes[index], ModeChoice::new(name));

            device.set_zone_mode(1, index, &choice, &[]).unwrap();
            device.set_zone_mode(2, index, &choice, &[]).unwrap();
            requests(&written);

            device.set_colors(&colors).unwrap();
            let sent = requests(&written);

            if name == "Static" {
                // Already the wanted Static mode: only the colour changes
                assert_eq!(config.lock().unwrap()[0x1B], 0x04);
            } else {
                assert_eq!(sent, expected, "{name}");
                assert_eq!(*config.lock().unwrap(), expected_config, "{name}");
            }
        }
    }

    #[test]
    fn rejects_unknown_modes_and_zones() {
        let (mut device, written, _) = device(&MODELS[1]);
        let part = ModeSettings::default();

        assert!(device.set_mode(29, &part, &[]).is_err());
        assert!(device.set_zone_mode(0, 0, &part, &[]).is_err());
        assert!(device.set_zone_mode(1, 0, &part, &[]).is_err());
        assert!(written.lock().unwrap().is_empty());

        let (mut bygg, written, _) = self::device(&MODELS[0]);
        assert!(bygg.set_zone_mode(1, 6, &part, &[]).is_err());
        assert!(bygg.set_zone_mode(3, 0, &part, &[]).is_err());
        assert!(written.lock().unwrap().is_empty());
    }
}
