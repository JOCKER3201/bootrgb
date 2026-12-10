// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Packet layouts of the MSI Mystic Light controllers (OpenRGB release 1.1
//! `MSIMotherboardCommon.h` and the four `MSIMotherboard*Controller.cpp`).
//!
//! Every function here is pure: it builds the bytes OpenRGB would send for
//! a list of zones and their colours. Zones are given as `(zone type,
//! colours)` pairs in the controller's zone order, and every LED is applied
//! in OpenRGB's `DeviceUpdateLEDs()` order (zones in order, LEDs of a zone
//! from last to first), so overlapping slots end up with the same colour.

use crate::device::Rgb;

use super::boards::{Board185, DirectMode};

// OpenRGB `MSI_ZONE`.
pub const ZONE_J_RGB_1: u8 = 1;
pub const ZONE_J_RGB_2: u8 = 2;
pub const ZONE_J_PIPE_1: u8 = 3;
pub const ZONE_J_PIPE_2: u8 = 4;
pub const ZONE_J_RAINBOW_1: u8 = 8;
pub const ZONE_J_RAINBOW_2: u8 = 9;
pub const ZONE_J_RAINBOW_3: u8 = 10;
pub const ZONE_J_CORSAIR: u8 = 11;
pub const ZONE_J_CORSAIR_OUTERLL120: u8 = 12;
pub const ZONE_ON_BOARD_LED_0: u8 = 13;
pub const ZONE_ON_BOARD_LED_1: u8 = 14;
pub const ZONE_JAF: u8 = 24;
pub const ZONE_JARGB_1: u8 = 25;
pub const ZONE_JARGB_2: u8 = 26;
pub const ZONE_JARGB_3: u8 = 27;

// OpenRGB `MSI_MODE` values that are used here.
pub const MODE_STATIC: u8 = 1;
pub const MODE_BREATHING: u8 = 2;
pub const MODE_FLASHING: u8 = 3;
pub const MODE_DOUBLE_FLASHING: u8 = 4;
pub const MODE_LIGHTNING: u8 = 5;
pub const MODE_METEOR: u8 = 7;
pub const MODE_WATER_DROP: u8 = 8;
pub const MODE_COLOR_RING: u8 = 15;
pub const MODE_PLANETARY: u8 = 16;
pub const MODE_DOUBLE_METEOR: u8 = 17;
pub const MODE_ENERGY: u8 = 18;
pub const MODE_BLINK: u8 = 19;
pub const MODE_CLOCK: u8 = 20;
pub const MODE_COLOR_PULSE: u8 = 21;
pub const MODE_COLOR_SHIFT: u8 = 22;
pub const MODE_COLOR_WAVE: u8 = 23;
pub const MODE_MARQUEE: u8 = 24;
pub const MODE_RAINBOW_WAVE: u8 = 26;
pub const MODE_VISOR: u8 = 27;
pub const MODE_RAINBOW_FLASHING: u8 = 29;
pub const MODE_RAINBOW_DOUBLE_FLASHING: u8 = 30;
pub const MODE_COLOR_RING_DOUBLE_FLASHING: u8 = 35;
pub const MODE_STACK: u8 = 36;
pub const MODE_FIRE: u8 = 38;
/// OpenRGB's "Direct" placeholder (`MSI_MODE_DIRECT_DUMMY`), never sent.
pub const MODE_DIRECT_DUMMY: u8 = 100;
/// Effect byte that switches a zone to per-LED data (`MSI_DIRECT_MODE`).
const MODE_DIRECT: u8 = 0x25;

const BRIGHTNESS_100: u8 = 10;
const BRIGHTNESS_SHIFT: u8 = 2;
const BRIGHTNESS_MASK: u8 = 0x1F << BRIGHTNESS_SHIFT;
const SPEED_MASK: u8 = 0x03;
const FLAG_SYNC_JRGB: u8 = 1 << 7;
const FLAG_SYNC_ONBOARD: u8 = 1 << 0;
const FLAG_SYNC_JRAINBOW1: u8 = 1 << 1;
const FLAG_SYNC_JRAINBOW2: u8 = 1 << 2;
const FLAG_SYNC_JCORSAIR: u8 = 1 << 3;
const FLAG_SYNC_JPIPE1: u8 = 1 << 4;
const FLAG_SYNC_JPIPE2: u8 = 1 << 5;
const FLAG_CUSTOM_COLOR: u8 = 1 << 7;

const PER_LED_BASIC_SYNC: u8 =
    FLAG_CUSTOM_COLOR | FLAG_SYNC_ONBOARD | FLAG_SYNC_JPIPE1 | FLAG_SYNC_JPIPE2;
const PER_LED_FULL_SYNC: u8 =
    PER_LED_BASIC_SYNC | FLAG_SYNC_JRAINBOW1 | FLAG_SYNC_JRAINBOW2 | FLAG_SYNC_JCORSAIR;

/// Report id of the zone configuration packets (all three sizes).
pub const REPORT_CONFIG: u8 = 0x52;
/// Report id of the 185-byte per-LED packets.
pub const REPORT_PER_LED_185: u8 = 0x53;
/// Report id of the 761-byte family's per-LED packets.
pub const REPORT_PER_LED_761: u8 = 0x51;
/// Report id of the 761-byte family's header setup.
pub const REPORT_SETUP_761: u8 = 0x50;

pub const SIZE_112: usize = 112;
pub const SIZE_162: usize = 162;
pub const SIZE_185: usize = 185;

// Field offsets inside a `ZoneData` (10 bytes), `RainbowZoneData` (11) and
// `CorsairZoneData` (11).
const EFFECT: usize = 0;
const COLOR: usize = 1;
const SPEED_BRIGHTNESS: usize = 4;
const COLOR2: usize = 5;
const COLOR_FLAGS: usize = 8;
const PADDING: usize = 9;
/// `RainbowZoneData::cycle_or_led_num`, `CorsairZoneData::is_individual`.
const CYCLE_OR_LED_NUM: usize = 10;
const ZONE_DATA_SIZE: usize = 10;

/// `ZoneData` defaults: static effect, everything else zero.
fn default_config_packet(
    size: usize,
    rainbow_zones: &[usize],
    corsair_zone: Option<usize>,
) -> Vec<u8> {
    let mut packet = vec![0u8; size];
    packet[0] = REPORT_CONFIG;

    let mut offset = 1;
    while offset + ZONE_DATA_SIZE < size {
        packet[offset + EFFECT] = MODE_STATIC;
        offset += if rainbow_zones.contains(&offset) || corsair_zone == Some(offset) {
            ZONE_DATA_SIZE + 1
        } else {
            ZONE_DATA_SIZE
        };
    }

    for &zone in rainbow_zones {
        packet[zone + CYCLE_OR_LED_NUM] = 100;
    }

    if let Some(zone) = corsair_zone {
        // fan_flags = 40, corsair_quantity / padding / is_individual = 0
        packet[zone + SPEED_BRIGHTNESS] = 40;
    }

    packet
}

fn set_colors(packet: &mut [u8], offset: usize, color: Rgb) {
    packet[offset + COLOR] = color.r;
    packet[offset + COLOR + 1] = color.g;
    packet[offset + COLOR + 2] = color.b;
    packet[offset + COLOR2] = color.r;
    packet[offset + COLOR2 + 1] = color.g;
    packet[offset + COLOR2 + 2] = color.b;
}

fn speed_brightness(speed: u8, brightness: u8) -> u8 {
    ((brightness << BRIGHTNESS_SHIFT) & BRIGHTNESS_MASK) | (speed & SPEED_MASK)
}

/// The parameters of OpenRGB's `SetMode(zone, mode, speed, brightness,
/// rainbow_color)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Effect {
    /// `MSI_MODE`.
    pub mode: u8,
    /// `MSI_SPEED` (0-2).
    pub speed: u8,
    /// `MSI_BRIGHTNESS` (0-10).
    pub brightness: u8,
    /// Random colours: the custom colour flag is cleared.
    pub random: bool,
}

impl Effect {
    /// Static effect at full brightness with a custom colour, what OpenRGB's
    /// "Static" (185, 112) and "Direct" (162) modes set by default.
    pub const STATIC: Effect = Effect {
        mode: MODE_STATIC,
        speed: 0,
        brightness: BRIGHTNESS_100,
        random: false,
    };

    fn speed_brightness(self) -> u8 {
        speed_brightness(self.speed, self.brightness)
    }

    /// `effect`, the speed/brightness byte, the custom colour flag and
    /// `padding` of one zone slot.
    fn apply(self, packet: &mut [u8], offset: usize, padding: u8) {
        packet[offset + EFFECT] = self.mode;
        packet[offset + SPEED_BRIGHTNESS] = self.speed_brightness();
        self.apply_custom_color(packet, offset);
        packet[offset + PADDING] = padding;
    }

    fn apply_custom_color(self, packet: &mut [u8], offset: usize) {
        if self.random {
            packet[offset + COLOR_FLAGS] &= !FLAG_CUSTOM_COLOR;
        } else {
            packet[offset + COLOR_FLAGS] |= FLAG_CUSTOM_COLOR;
        }
    }
}

/// Calls `apply(zone type, led index, colour)` in `DeviceUpdateLEDs()`
/// order.
fn for_each_led(zones: &[(u8, &[Rgb])], mut apply: impl FnMut(u8, usize, Rgb)) {
    for &(zone, colors) in zones {
        for (led, &color) in colors.iter().enumerate().rev() {
            apply(zone, led, color);
        }
    }
}

// ---------------------------------------------------------------------------
// 112 and 162 bytes
// ---------------------------------------------------------------------------

/// `FeaturePacket_112` offsets of `GetZoneData()`.
pub fn zone_offset_112(zone: u8) -> Option<usize> {
    match zone {
        ZONE_J_RGB_1 => Some(1),
        ZONE_J_RAINBOW_1 => Some(11),
        ZONE_J_CORSAIR => Some(21),
        13..=19 => Some(41 + (zone - ZONE_ON_BOARD_LED_0) as usize * ZONE_DATA_SIZE),
        _ => None,
    }
}

/// `FeaturePacket_162` offsets of `GetZoneData()`; JRAINBOW2 shares the
/// slot of onboard LED 10.
pub fn zone_offset_162(zone: u8) -> Option<usize> {
    match zone {
        ZONE_J_RGB_1 => Some(1),
        ZONE_J_RGB_2 => Some(151),
        ZONE_J_RAINBOW_1 => Some(11),
        ZONE_J_RAINBOW_2 => Some(141),
        ZONE_J_CORSAIR => Some(21),
        13..=23 => Some(41 + (zone - ZONE_ON_BOARD_LED_0) as usize * ZONE_DATA_SIZE),
        _ => None,
    }
}

/// The 112-byte "Direct" packet (`zone_based_per_led_data`): built from
/// the struct defaults, not from the controller's settings, sent with the
/// save flag cleared. LED `i` of a zone is zone type + `i`; onboard LEDs
/// are shifted by one (`SetLedColor`), so the last of the seven onboard
/// LEDs has no slot, exactly as in OpenRGB.
pub fn direct_packet_112(zones: &[(u8, &[Rgb])]) -> Vec<u8> {
    let mut packet = default_config_packet(SIZE_112, &[], None);

    for offset in [1, 11]
        .into_iter()
        .chain((0..7).map(|i| 41 + i * ZONE_DATA_SIZE))
    {
        packet[offset + SPEED_BRIGHTNESS] = BRIGHTNESS_100 << BRIGHTNESS_SHIFT;
        packet[offset + COLOR_FLAGS] |= FLAG_CUSTOM_COLOR;
    }

    for_each_led(zones, |zone, led, color| {
        let mut value = zone + led as u8;

        if value >= ZONE_ON_BOARD_LED_0 {
            value += 1;
        }

        if let Some(offset) = zone_offset_112(value) {
            set_colors(&mut packet, offset, color);
        }
    });

    packet
}

/// `SetMode()` of the 112/162-byte controllers: a zone up to onboard LED
/// 0 takes the effect itself (synchronised above double flashing), an
/// onboard LED `i` also (only up to double flashing) the slot of `i + 1`.
fn legacy_set_mode(
    packet: &mut [u8],
    offset_of: fn(u8) -> Option<usize>,
    zone: u8,
    effect: Effect,
) {
    let Some(offset) = offset_of(zone) else {
        return;
    };

    if zone <= ZONE_ON_BOARD_LED_0 {
        effect.apply(packet, offset, 0);

        if effect.mode > MODE_DOUBLE_FLASHING {
            packet[offset + SPEED_BRIGHTNESS] |= FLAG_SYNC_JRGB;
            packet[offset + COLOR_FLAGS] |= FLAG_SYNC_ONBOARD;
        } else {
            packet[offset + SPEED_BRIGHTNESS] &= !FLAG_SYNC_JRGB;
            packet[offset + COLOR_FLAGS] &= !FLAG_SYNC_ONBOARD;
        }
    }

    if zone >= ZONE_ON_BOARD_LED_0 && effect.mode <= MODE_DOUBLE_FLASHING {
        if let Some(next) = offset_of(zone + 1) {
            effect.apply(packet, next, 0);
        }
    }
}

/// `SetZoneColor(zone, colour, colour)` of the 112/162-byte controllers.
fn legacy_set_zone_color(
    packet: &mut [u8],
    offset_of: fn(u8) -> Option<usize>,
    zone: u8,
    color: Rgb,
) {
    let Some(offset) = offset_of(zone) else {
        return;
    };

    if zone <= ZONE_ON_BOARD_LED_0 {
        set_colors(packet, offset, color);
    }

    if zone >= ZONE_ON_BOARD_LED_0 {
        if let Some(next) = offset_of(zone + 1) {
            set_colors(packet, next, color);
        }
    }
}

/// The packet `DeviceUpdateLEDs()` of the 112/162-byte controllers sends
/// outside direct mode: the controller's settings (`size` bytes) with the
/// onboard zone made sync master (`colorFlags = 0x81`, set once by
/// OpenRGB's constructor; `SetMode()` only changes its bits 0 and 7) and
/// the save flag cleared, then `SetMode()` and `SetZoneColor()` for every
/// LED (LED `i` of a zone is zone type + `i`).
pub fn legacy_mode_packet(
    settings: &[u8],
    size: usize,
    offset_of: fn(u8) -> Option<usize>,
    zones: &[(u8, &[Rgb])],
    effect: Effect,
) -> Vec<u8> {
    let mut packet = settings_packet(settings, size);
    packet[41 + COLOR_FLAGS] = FLAG_CUSTOM_COLOR | FLAG_SYNC_ONBOARD;

    for_each_led(zones, |zone, led, color| {
        let value = zone + led as u8;
        legacy_set_mode(&mut packet, offset_of, value, effect);
        legacy_set_zone_color(&mut packet, offset_of, value, color);
    });

    packet
}

/// The 162-byte packet OpenRGB's "Direct" mode (a static effect) sends:
/// the controller's settings as read at start, with the onboard zone made
/// sync master (`colorFlags = 0x81`) and the save flag cleared, then every
/// LED set to a static colour. Onboard LED `i` lands in slot `i + 1` (LED 0
/// also in slot 0).
pub fn static_packet_162(settings: &[u8], zones: &[(u8, &[Rgb])]) -> Vec<u8> {
    legacy_mode_packet(settings, SIZE_162, zone_offset_162, zones, Effect::STATIC)
}

/// A settings buffer read from the controller, trimmed or padded to the
/// packet size, with the report id and a cleared save flag.
pub fn settings_packet(settings: &[u8], size: usize) -> Vec<u8> {
    let mut packet = vec![0u8; size];
    let len = settings.len().min(size);
    packet[..len].copy_from_slice(&settings[..len]);
    packet[0] = REPORT_CONFIG;
    packet[size - 1] = 0;
    packet
}

// ---------------------------------------------------------------------------
// 185 bytes
// ---------------------------------------------------------------------------

const OFFSET_185_J_RGB_1: usize = 1;
const OFFSET_185_J_PIPE_1: usize = 11;
const OFFSET_185_J_PIPE_2: usize = 21;
const OFFSET_185_J_RAINBOW_1: usize = 31;
const OFFSET_185_J_RAINBOW_2: usize = 42;
const OFFSET_185_J_CORSAIR: usize = 53;
const OFFSET_185_OUTERLL120: usize = 64;
const OFFSET_185_ON_BOARD: usize = 74;
const OFFSET_185_J_RGB_2: usize = 174;

/// LEDs per 185-byte per-LED packet.
pub const PER_LED_LEDS: usize = 240;
pub const PER_LED_PACKET_SIZE: usize = 5 + PER_LED_LEDS * 3;

const SYNC_JRAINBOW_LEDS: usize = 40;
const SYNC_CORSAIR_LEDS: usize = 120;
pub const JRAINBOW1_MAX_LEDS: usize = 200;
pub const JRAINBOW2_MAX_LEDS: usize = 240;
pub const JCORSAIR_MAX_LEDS: usize = 240;

fn default_packet_185() -> Vec<u8> {
    default_config_packet(
        SIZE_185,
        &[OFFSET_185_J_RAINBOW_1, OFFSET_185_J_RAINBOW_2],
        Some(OFFSET_185_J_CORSAIR),
    )
}

/// The resolved layout of one 185-byte controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout185 {
    pub board: Board185,
    /// Boards from 0x7D03 on move JRGB2 and onboard LED 6 (`mixed_mode_support`).
    pub mixed: bool,
}

impl Layout185 {
    pub fn new(board: Board185, pid: u16) -> Layout185 {
        Layout185 {
            board,
            mixed: pid >= 0x7D03,
        }
    }

    fn has(&self, zone: u8) -> bool {
        self.board.zones.contains(&zone)
    }

    fn no_onboards(&self) -> bool {
        !self.has(ZONE_ON_BOARD_LED_0)
    }

    fn no_jrainbow1(&self) -> bool {
        !self.has(ZONE_J_RAINBOW_1)
    }

    fn no_jrainbow2(&self) -> bool {
        !self.has(ZONE_J_RAINBOW_2)
    }

    fn no_jcorsair(&self) -> bool {
        !self.has(ZONE_J_CORSAIR) && !self.has(ZONE_J_RAINBOW_3)
    }

    /// `Update()` refuses per-LED data when none of these zones exist.
    pub fn has_per_led_zones(&self) -> bool {
        !self.no_onboards() || !self.no_jrainbow1() || !self.no_jrainbow2() || !self.no_jcorsair()
    }

    /// `GetZoneData()`.
    pub fn zone_offset(&self, zone: u8) -> Option<usize> {
        let onboard = |index: usize| OFFSET_185_ON_BOARD + index * ZONE_DATA_SIZE;

        match zone {
            ZONE_J_RGB_1 => Some(OFFSET_185_J_RGB_1),
            ZONE_J_RGB_2 if self.mixed => Some(onboard(6)),
            ZONE_J_RGB_2 => Some(OFFSET_185_J_RGB_2),
            ZONE_J_RAINBOW_1 => Some(OFFSET_185_J_RAINBOW_1),
            ZONE_J_RAINBOW_2 => Some(OFFSET_185_J_RAINBOW_2),
            ZONE_J_RAINBOW_3 | ZONE_J_CORSAIR => Some(OFFSET_185_J_CORSAIR),
            ZONE_J_PIPE_1 => Some(OFFSET_185_J_PIPE_1),
            ZONE_J_PIPE_2 => Some(OFFSET_185_J_PIPE_2),
            ZONE_J_CORSAIR_OUTERLL120 => Some(OFFSET_185_OUTERLL120),
            19 if self.mixed => Some(OFFSET_185_OUTERLL120),
            13..=22 => Some(onboard((zone - ZONE_ON_BOARD_LED_0) as usize)),
            _ => None,
        }
    }

    /// `GetMaxDirectLeds()`.
    pub fn max_direct_leds(&self, zone: u8) -> usize {
        let per_led = self.board.direct == DirectMode::PerLed;

        match zone {
            ZONE_J_RGB_1 | ZONE_J_RGB_2 => 1,
            ZONE_J_PIPE_1 => self.board.pipe1_leds,
            ZONE_J_PIPE_2 => self.board.pipe2_leds,
            ZONE_J_RAINBOW_1 if per_led => JRAINBOW1_MAX_LEDS,
            ZONE_J_RAINBOW_2 | ZONE_J_RAINBOW_3 if per_led => JRAINBOW2_MAX_LEDS,
            ZONE_J_CORSAIR if per_led => JCORSAIR_MAX_LEDS,
            ZONE_ON_BOARD_LED_0 => self.board.onboard_leds,
            _ => 1,
        }
    }

    /// Stores the ARGB header sizes in the settings (`SetZoneLEDCount()`):
    /// JRAINBOW1/2/3 only, JCORSAIR has no size byte.
    pub fn set_led_counts(&self, settings: &mut [u8], zones: &[(u8, usize)]) {
        for &(zone, leds) in zones {
            let offset = match zone {
                ZONE_J_RAINBOW_1 => OFFSET_185_J_RAINBOW_1,
                ZONE_J_RAINBOW_2 => OFFSET_185_J_RAINBOW_2,
                ZONE_J_RAINBOW_3 => OFFSET_185_J_CORSAIR,
                _ => continue,
            };
            settings[offset + CYCLE_OR_LED_NUM] = leds.min(u8::MAX as usize) as u8;
        }
    }

    /// `SelectPerLedProtocol()`: all headers fit into the one synchronised
    /// per-LED packet when JRAINBOW1/2 have at most 40 LEDs and
    /// JRAINBOW3/JCORSAIR at most 120.
    pub fn sync_mode(&self, settings: &[u8]) -> bool {
        settings[OFFSET_185_J_RAINBOW_1 + CYCLE_OR_LED_NUM] as usize <= SYNC_JRAINBOW_LEDS
            && settings[OFFSET_185_J_RAINBOW_2 + CYCLE_OR_LED_NUM] as usize <= SYNC_JRAINBOW_LEDS
            && settings[OFFSET_185_J_CORSAIR + CYCLE_OR_LED_NUM] as usize <= SYNC_CORSAIR_LEDS
    }

    /// The configuration packet that switches the controller to per-LED
    /// data (`enable_per_led_msg`), save flag cleared.
    pub fn enable_per_led_packet(&self, sync: bool) -> Vec<u8> {
        let mut packet = default_packet_185();
        let mut set = |offset: usize, speed_brightness: u8, color_flags: u8| {
            packet[offset + SPEED_BRIGHTNESS] = speed_brightness;
            packet[offset + COLOR_FLAGS] = color_flags;
        };

        set(OFFSET_185_J_RGB_1, 0x08, 0x80);
        set(OFFSET_185_J_PIPE_1, 0x2A, 0x80);
        set(OFFSET_185_J_PIPE_2, 0x2A, 0x80);
        set(OFFSET_185_J_RAINBOW_1, 0x29, 0x80);
        set(OFFSET_185_J_RAINBOW_2, 0x29, 0x80);
        set(OFFSET_185_OUTERLL120, 0x28, 0x80);
        set(
            OFFSET_185_ON_BOARD,
            0x29 | FLAG_SYNC_JRGB,
            PER_LED_FULL_SYNC,
        );
        for index in 1..=9 {
            set(OFFSET_185_ON_BOARD + index * ZONE_DATA_SIZE, 0x28, 0x80);
        }
        set(OFFSET_185_J_RGB_2, 0x2A, 0x80);

        packet[OFFSET_185_J_RAINBOW_1 + CYCLE_OR_LED_NUM] = 0x28;
        packet[OFFSET_185_J_RAINBOW_2 + CYCLE_OR_LED_NUM] = 0x28;
        // CorsairZoneData: fan_flags, corsair_quantity, padding[2], is_individual
        packet[OFFSET_185_J_CORSAIR + 4] = 0x29;
        packet[OFFSET_185_J_CORSAIR + 5] = 0x00;
        packet[OFFSET_185_J_CORSAIR + 8] = 0x82;
        packet[OFFSET_185_J_CORSAIR + CYCLE_OR_LED_NUM] = 0x78;
        packet[OFFSET_185_ON_BOARD + EFFECT] = MODE_DIRECT;

        if sync {
            packet[OFFSET_185_J_RAINBOW_1 + EFFECT] = MODE_STATIC;
            packet[OFFSET_185_J_RAINBOW_1 + CYCLE_OR_LED_NUM] = SYNC_JRAINBOW_LEDS as u8;
            packet[OFFSET_185_J_RAINBOW_2 + EFFECT] = MODE_STATIC;
            packet[OFFSET_185_J_RAINBOW_2 + CYCLE_OR_LED_NUM] = SYNC_JRAINBOW_LEDS as u8;
            packet[OFFSET_185_J_CORSAIR + EFFECT] = MODE_STATIC;
            packet[OFFSET_185_J_CORSAIR + CYCLE_OR_LED_NUM] = SYNC_CORSAIR_LEDS as u8;
            packet[OFFSET_185_ON_BOARD + COLOR_FLAGS] = PER_LED_FULL_SYNC;
        } else {
            if !self.no_jrainbow1() {
                packet[OFFSET_185_J_RAINBOW_1 + EFFECT] = MODE_DIRECT;
                packet[OFFSET_185_J_RAINBOW_1 + CYCLE_OR_LED_NUM] = JRAINBOW1_MAX_LEDS as u8;
            }
            if !self.no_jrainbow2() {
                packet[OFFSET_185_J_RAINBOW_2 + EFFECT] = MODE_DIRECT;
                packet[OFFSET_185_J_RAINBOW_2 + CYCLE_OR_LED_NUM] = JRAINBOW2_MAX_LEDS as u8;
            }
            if !self.no_jcorsair() {
                packet[OFFSET_185_J_CORSAIR + EFFECT] = MODE_DIRECT;
                packet[OFFSET_185_J_CORSAIR + CYCLE_OR_LED_NUM] = JCORSAIR_MAX_LEDS as u8;
            }
            packet[OFFSET_185_ON_BOARD + COLOR_FLAGS] = PER_LED_BASIC_SYNC;
        }

        packet
    }

    /// The per-LED packets for `zones`: the combined onboard/sync packet
    /// last, preceded (when not synchronised) by the separate JRAINBOW1,
    /// JRAINBOW2 and JCORSAIR packets of the headers the board has.
    pub fn per_led_packets(&self, sync: bool, zones: &[(u8, &[Rgb])]) -> Vec<Vec<u8>> {
        let board = &self.board;
        let pipe1 = board.onboard_leds;
        let pipe2 = pipe1 + board.pipe1_leds;
        let jrgb = pipe2 + board.pipe2_leds;
        let jrainbow1_sync = jrgb + board.jrgbs;
        let jrainbow2_sync = jrainbow1_sync + SYNC_JRAINBOW_LEDS;
        let jcorsair_sync = jrainbow2_sync + SYNC_JRAINBOW_LEDS;

        // 0: onboard and sync, 1: JRAINBOW1, 2: JRAINBOW2, 3: JCORSAIR
        let mut leds = [[Rgb::BLACK; PER_LED_LEDS]; 4];

        for_each_led(zones, |zone, index, color| {
            let (buffer, start) = match zone {
                ZONE_J_RAINBOW_1 if sync => (0, jrainbow1_sync),
                ZONE_J_RAINBOW_1 => (1, 0),
                ZONE_J_RAINBOW_2 if sync => (0, jrainbow2_sync),
                ZONE_J_RAINBOW_2 => (2, 0),
                ZONE_J_RAINBOW_3 | ZONE_J_CORSAIR if sync => (0, jcorsair_sync),
                ZONE_J_RAINBOW_3 | ZONE_J_CORSAIR => (3, 0),
                ZONE_ON_BOARD_LED_0 => (0, 0),
                ZONE_J_RGB_1 => (0, jrgb),
                ZONE_J_RGB_2 => (0, jrgb + 1),
                ZONE_J_PIPE_1 => (0, pipe1),
                ZONE_J_PIPE_2 => (0, pipe2),
                _ => return,
            };
            let max = match zone {
                ZONE_J_RAINBOW_1 | ZONE_J_RAINBOW_2 if sync => SYNC_JRAINBOW_LEDS,
                ZONE_J_RAINBOW_3 | ZONE_J_CORSAIR if sync => SYNC_CORSAIR_LEDS,
                _ => self.max_direct_leds(zone),
            };

            if index < max {
                if let Some(slot) = leds[buffer].get_mut(start + index) {
                    *slot = color;
                }
            }
        });

        let packet = |hdr1: u8, hdr2: u8, leds: &[Rgb; PER_LED_LEDS]| {
            let mut packet = Vec::with_capacity(PER_LED_PACKET_SIZE);
            packet.extend_from_slice(&[REPORT_PER_LED_185, MODE_DIRECT, hdr1, hdr2, 0x00]);
            for led in leds {
                packet.extend_from_slice(&[led.r, led.g, led.b]);
            }
            packet
        };

        let mut packets = Vec::new();

        if !sync {
            if !self.no_jrainbow1() {
                packets.push(packet(0x04, 0x00, &leds[1]));
            }
            if !self.no_jrainbow2() {
                packets.push(packet(0x04, 0x01, &leds[2]));
            }
            if !self.no_jcorsair() {
                packets.push(packet(0x05, 0x00, &leds[3]));
            }
        }

        packets.push(packet(0x06, 0x00, &leds[0]));
        packets
    }

    /// `zone_based_per_led_data` with the colours: one colour per zone,
    /// onboard LED `i` in onboard slot `i + 1`, sent with the save flag
    /// cleared.
    pub fn zone_based_packet(&self, zones: &[(u8, &[Rgb])]) -> Vec<u8> {
        let mut packet = default_packet_185();
        let initialised = [
            OFFSET_185_J_RGB_1,
            OFFSET_185_J_PIPE_1,
            OFFSET_185_J_PIPE_2,
            OFFSET_185_J_RAINBOW_1,
            OFFSET_185_J_RAINBOW_2,
            OFFSET_185_J_RGB_2,
        ];

        for offset in initialised
            .into_iter()
            .chain((0..10).map(|i| OFFSET_185_ON_BOARD + i * ZONE_DATA_SIZE))
        {
            packet[offset + SPEED_BRIGHTNESS] = BRIGHTNESS_100 << BRIGHTNESS_SHIFT;
            packet[offset + COLOR_FLAGS] |= FLAG_CUSTOM_COLOR;
        }

        for_each_led(zones, |zone, index, color| {
            let single = matches!(
                zone,
                ZONE_J_RAINBOW_1 | ZONE_J_RAINBOW_2 | ZONE_J_PIPE_1 | ZONE_J_PIPE_2
            );

            if single && index != 0 {
                return;
            }

            let target = if zone >= ZONE_ON_BOARD_LED_0 {
                zone as usize + index + 1
            } else {
                zone as usize
            };

            if let Some(offset) = u8::try_from(target)
                .ok()
                .and_then(|target| self.zone_offset(target))
            {
                set_colors(&mut packet, offset, color);
            }
        });

        packet
    }

    /// OpenRGB "Static" mode for boards without a usable direct mode: the
    /// settings with every zone's first LED as a static colour.
    pub fn static_packet(&self, settings: &[u8], zones: &[(u8, &[Rgb])]) -> Vec<u8> {
        self.mode_packet(settings, zones, Effect::STATIC)
    }

    /// The packet `DeviceUpdateLEDs()` sends outside direct mode: the
    /// settings (save flag cleared) with `SetMode()` and `SetZoneColor()`
    /// for the first LED of every zone that has LEDs.
    pub fn mode_packet(&self, settings: &[u8], zones: &[(u8, &[Rgb])], effect: Effect) -> Vec<u8> {
        let mut packet = settings_packet(settings, SIZE_185);

        for &(zone, colors) in zones {
            if let Some(&color) = colors.first() {
                self.set_mode(&mut packet, zone, effect);
                self.set_zone_color(&mut packet, zone, color);
            }
        }

        packet
    }

    /// Zone-based boards ignore zones above onboard LED 0 in `SetMode()`
    /// and `SetZoneColor()`.
    fn ignores(&self, zone: u8) -> bool {
        self.board.direct == DirectMode::ZoneBased && zone > ZONE_ON_BOARD_LED_0
    }

    fn is_header(zone: u8) -> bool {
        matches!(
            zone,
            ZONE_J_RGB_1 | ZONE_J_RGB_2 | ZONE_J_PIPE_1 | ZONE_J_PIPE_2
        )
    }

    /// The onboard LED slots after onboard LED 0.
    fn onboard_slots(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.board.onboard_leds)
            .filter_map(|index| self.zone_offset(ZONE_ON_BOARD_LED_1 + index as u8))
    }

    /// `SetMode()`.
    fn set_mode(&self, packet: &mut [u8], zone: u8, effect: Effect) {
        if self.ignores(zone) {
            return;
        }

        let Some(offset) = self.zone_offset(zone) else {
            return;
        };
        let on_board = OFFSET_185_ON_BOARD;

        // J_RAINBOW_3 needs a padding of 4.
        effect.apply(packet, offset, if zone == ZONE_J_RAINBOW_3 { 4 } else { 0 });

        // Without onboard LEDs the onboard zone follows JRGB and JPIPE.
        if self.no_onboards() && Self::is_header(zone) {
            packet[on_board + EFFECT] = packet[offset + EFFECT];
            packet[on_board + COLOR_FLAGS] |= FLAG_SYNC_ONBOARD;
            packet[on_board + PADDING] = 0;
        }

        // Above lightning the onboard zone syncs JRGB, JPIPE1 and JPIPE2.
        if effect.mode > MODE_LIGHTNING {
            packet[on_board + SPEED_BRIGHTNESS] |= FLAG_SYNC_JRGB;
            packet[on_board + COLOR_FLAGS] |= FLAG_SYNC_JPIPE1 | FLAG_SYNC_JPIPE2;
        } else {
            packet[on_board + SPEED_BRIGHTNESS] &= !FLAG_SYNC_JRGB;
            packet[on_board + COLOR_FLAGS] &= !(FLAG_SYNC_JPIPE1 | FLAG_SYNC_JPIPE2);
        }

        if zone == ZONE_ON_BOARD_LED_0 && effect.mode <= MODE_LIGHTNING {
            for slot in self.onboard_slots() {
                effect.apply(packet, slot, 0);
            }
        }
    }

    /// `SetZoneColor(zone, colour, colour)`.
    fn set_zone_color(&self, packet: &mut [u8], zone: u8, color: Rgb) {
        if self.ignores(zone) {
            return;
        }

        let Some(offset) = self.zone_offset(zone) else {
            return;
        };

        set_colors(packet, offset, color);

        if self.no_onboards() && Self::is_header(zone) {
            set_colors(packet, OFFSET_185_ON_BOARD, color);
        }

        if zone == ZONE_ON_BOARD_LED_0 {
            for slot in self.onboard_slots() {
                set_colors(packet, slot, color);
            }
        }
    }
}

/// `GetFirmwareVersion` request (APROM) of the 185-byte family; the
/// version is byte 2 of the 64-byte answer.
pub fn firmware_request() -> [u8; 64] {
    let mut request = [0xCCu8; 64];
    request[0] = 0x01;
    request[1] = 0xB0;
    request
}

// ---------------------------------------------------------------------------
// 761 bytes
// ---------------------------------------------------------------------------

pub const SETUP_SIZE_761: usize = 290;
/// `sizeof(FeaturePacket_PerLED_761)`.
pub const PER_LED_PACKET_SIZE_761: usize = 7 + 720;
/// Size of the detection probe OpenRGB sends (all zeros after the id).
pub const PROBE_SIZE_761: usize = 761;
pub const MAX_LEDS_761: usize = 240;

/// `initial_setup_array` (from SignalRGB): the report id and 18 rows of
/// 16 bytes, the last byte of a row is the header's LED count.
const INITIAL_SETUP_761: [u8; SETUP_SIZE_761] = {
    const ACTIVE: [u8; 16] = [
        0x09, 0xFF, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x03, 0x15,
        0x78,
    ];
    const PIPE_ACTIVE: [u8; 16] = [
        0x09, 0xFF, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x03, 0x95,
        0x1E,
    ];
    const INACTIVE: [u8; 16] = [
        0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x94,
        0x1E,
    ];
    // JARGB 1-3, JAF, JPIPE1-5, JRGB1-2, onboard 1-6, "select all?"
    const ROWS: [[u8; 16]; 18] = [
        ACTIVE,
        ACTIVE,
        ACTIVE,
        ACTIVE,
        PIPE_ACTIVE,
        INACTIVE,
        PIPE_ACTIVE,
        INACTIVE,
        INACTIVE,
        PIPE_ACTIVE,
        INACTIVE,
        INACTIVE,
        INACTIVE,
        INACTIVE,
        INACTIVE,
        INACTIVE,
        INACTIVE,
        PIPE_ACTIVE,
    ];

    let mut array = [0u8; SETUP_SIZE_761];
    array[0] = REPORT_SETUP_761;
    let mut row = 0;
    while row < 18 {
        let mut column = 0;
        while column < 16 {
            array[1 + row * 16 + column] = ROWS[row][column];
            column += 1;
        }
        row += 1;
    }
    array
};

/// Row of a zone in the setup array (`setup_map`).
fn setup_row(zone: u8) -> Option<usize> {
    const SETUP_MAP: [u8; 17] = [
        ZONE_JARGB_1,
        ZONE_JARGB_2,
        ZONE_JARGB_3,
        ZONE_JAF,
        ZONE_J_PIPE_1,
        ZONE_J_PIPE_2,
        5, // J_PIPE_3
        6, // J_PIPE_4
        7, // J_PIPE_5
        ZONE_J_RGB_1,
        ZONE_J_RGB_2,
        ZONE_ON_BOARD_LED_0,
        ZONE_ON_BOARD_LED_1,
        15,
        16,
        17,
        18,
    ];
    SETUP_MAP.iter().position(|&entry| entry == zone)
}

/// The header setup packet: OpenRGB's array with rows 4-16 cleared, the
/// supported non-ARGB zones (row > 3) enabled and the ARGB headers' LED
/// counts (`SetZoneLEDCount()`). `ARRAY_ROW(zone, n)` is byte `row * 16 +
/// n`, i.e. byte `n - 1` of the row.
pub fn setup_packet_761(zones: &[(u8, usize)]) -> Vec<u8> {
    let mut array = INITIAL_SETUP_761.to_vec();

    for row in 4..17 {
        for column in [1, 2, 6, 10, 11, 12, 13, 14, 15] {
            array[row * 16 + column] = 0x00;
        }
    }

    for &(zone, leds) in zones {
        let Some(row) = setup_row(zone) else {
            continue;
        };

        if row > 3 {
            for (column, value) in [
                (1, 0x09),
                (2, 0xFF),
                (6, 0xFF),
                (10, 0xFF),
                (11, 0xFF),
                (12, 0xFF),
                (13, 0xFF),
                (14, 0x03),
                (15, 0x95),
            ] {
                array[row * 16 + column] = value;
            }
        } else {
            array[row * 16 + 16] = leds.min(u8::MAX as usize) as u8;
        }
    }

    array
}

/// One per-LED packet per output of the 761-byte family, in OpenRGB's
/// `Update()` order: JAF, JARGB 1-3, JPIPE1 (IO shield).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Packet761 {
    pub zone: u8,
    pub bytes: Vec<u8>,
    /// At least one LED was set (`dirty`).
    pub dirty: bool,
}

/// Builds the per-LED packets of the 761-byte family. `zones` holds every
/// supported zone with its colours (the ARGB zones' sizes are the packets'
/// LED counts); `pipe1_leds` is the IO shield size.
pub fn per_led_packets_761(zones: &[(u8, &[Rgb])], pipe1_leds: usize) -> Vec<Packet761> {
    const OUTPUTS: [(u8, u8, u8); 5] = [
        (ZONE_JAF, 0x08, 0x00),
        (ZONE_JARGB_1, 0x04, 0x00),
        (ZONE_JARGB_2, 0x04, 0x01),
        (ZONE_JARGB_3, 0x04, 0x02),
        (ZONE_J_PIPE_1, 0x06, 0x00),
    ];

    let mut packets: Vec<Packet761> = OUTPUTS
        .iter()
        .map(|&(zone, hdr0, hdr1)| {
            let leds = if zone == ZONE_J_PIPE_1 {
                pipe1_leds
            } else {
                zones
                    .iter()
                    .find(|(candidate, _)| *candidate == zone)
                    .map_or(MAX_LEDS_761, |(_, colors)| colors.len())
            };
            let mut bytes = vec![0u8; PER_LED_PACKET_SIZE_761];
            bytes[..7].copy_from_slice(&[
                REPORT_PER_LED_761,
                0x09,
                hdr0,
                hdr1,
                0x00,
                0x00,
                leds.min(u8::MAX as usize) as u8,
            ]);
            Packet761 {
                zone,
                bytes,
                dirty: false,
            }
        })
        .collect();

    for_each_led(zones, |zone, index, color| {
        let max = if zone == ZONE_J_PIPE_1 {
            pipe1_leds
        } else {
            MAX_LEDS_761
        };

        if let Some(packet) = packets.iter_mut().find(|packet| packet.zone == zone) {
            if index < max {
                let start = 7 + index * 3;
                packet.bytes[start..start + 3].copy_from_slice(&[color.r, color.g, color.b]);
                packet.dirty = true;
            }
        }
    });

    packets
}

/// Whether `Update()` sends a packet: never the IO shield packet of a
/// board without one; on boards with an IO shield only packets with LEDs.
pub fn send_packet_761(packet: &Packet761, pipe1_leds: usize) -> bool {
    if packet.zone == ZONE_J_PIPE_1 && pipe1_leds == 0 {
        return false;
    }

    pipe1_leds == 0 || packet.dirty
}
