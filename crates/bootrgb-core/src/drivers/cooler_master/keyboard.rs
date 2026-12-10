// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Cooler Master keyboards, OpenRGB `CMKeyboardV1Controller` (MasterKeys
//! Pro S / Pro L / Pro L White) and `CMKeyboardV2Controller` (SK622,
//! SK630, SK650, SK652, SK653, MK730, MK750, CK530, CK530 V2, CK550 V2,
//! CK550 V1 / CK552). Every command is write+read (OpenRGB `SendCommand`).
//!
//! V1, every call (`SetLeds`): `41 02` (manual LED control), then 8
//! packets `C0 02 <2 x i> 00 <16 x RGB>` covering LED indices 0-127.
//!
//! V2, first call (selecting OpenRGB's Direct mode): `41 80`, `52`, `56 81
//! 00 00 01 00 00 00 01 00 00 00 88 88 88 88`. Every call (`SetLeds`):
//! `41 05`, the model's `Initialize()` sequence (profile select `51 00 00
//! 00 <profile>`, the "magic" `56 81 ... <id> 00 00 00 BB BB BB BB` and,
//! on SK622/SK652/SK653, `12`, `12 20`, `12 01`, `12 22`, `42 00 00 00 01
//! 00 00 01 01`, `43 00 00 00 01`), then `56 83 00 00 01 00 00 00 80 01 00
//! C1 00 00 00 00 FF FF FF FF 00 00 00 00 <40 bytes>`, 9 packets `56 83 <i>
//! 00 <60 bytes>` of the RGB map (LED indices 0-192) and `51 28 00 00 FF`.
//! The profile select is what OpenRGB sends with every direct update;
//! `50 55` (save profile) is never sent.
//!
//! # Modes
//!
//! V1 (`CMKeyboardV1Controller::InitializeModes`): 11 modes. OpenRGB gives
//! "Direct" and "Spectrum Cycle" the same value 0x02 and its effect table
//! maps 0x02 to the spectrum effect; modes are found by name here, and
//! "Direct" is the direct path. "Rainbow Wave" starts at speed 0x2A
//! (OpenRGB: 0x29, outside its range 0x48-0x2A). `SetEffect()`: `41 01`, `51 28 00 00
//! <effect>`, `51 2C 00 00 <effect> <p1> <p2> <p3> FF FF <colour 1>
//! <colour 2> <48 x FF>`.
//!
//! V2 (`CMKeyboardV2_modes`): 18 modes. `SetMode()`: `41 80`, `52`, the
//! effect's `56 81` header (an all-zero report for "Off", as OpenRGB sends
//! an empty command), the effect's `56 83` packets, then `41 80` and `51
//! 28 00 00 FF` (`51 28 00 00 10` and `41 80` for "Off"). OpenRGB pads some
//! effects with more `FF` bytes once `Initialize()` has run for SK630,
//! SK650, SK652, SK653 and MK730, which happens with the first direct
//! update; the same rule applies here. All commands are write+read.

use super::keyboard_layouts as layouts;
use super::{byte, report, ModePlan, ModeState, Protocol, Step};
use super::{
    PID_CK530, PID_CK530_V2, PID_CK550_V2, PID_CK552_V2, PID_MK730, PID_MK750, PID_PRO_L,
    PID_PRO_L_WHITE, PID_PRO_S, PID_SK622B, PID_SK622W, PID_SK630, PID_SK650, PID_SK652, PID_SK653,
};
use crate::device::{Rgb, ZoneInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};

/// Size of OpenRGB's colour map (`CM_MAX_LEDS`).
const MAX_LEDS: usize = 255;

// V1 effect values.
const V1_STATIC: u32 = 0x00;
const V1_BREATHE: u32 = 0x01;
const V1_CYCLE: u32 = 0x02;
const V1_REACTIVE: u32 = 0x03;
const V1_WAVE: u32 = 0x04;
const V1_RIPPLE: u32 = 0x05;
const V1_CROSS: u32 = 0x06;
const V1_RAINDROPS: u32 = 0x07;
const V1_STARS: u32 = 0x08;
const V1_SNAKE: u32 = 0x09;

// `cm_keyboard_effect_type`, the V2 mode values.
const DIRECT: u32 = 1;
const STATIC: u32 = 4;
const BREATHE: u32 = 5;
const CYCLE: u32 = 6;
const WAVE: u32 = 7;
const RIPPLE: u32 = 8;
const CROSS: u32 = 9;
const RAINDROPS: u32 = 10;
const STARS: u32 = 11;
const REACTIVE_FADE: u32 = 16;
const REACTIVE_PUNCH: u32 = 17;
const REACTIVE_TORNADO: u32 = 18;
const HEARTBEAT: u32 = 19;
const FIREBALL: u32 = 20;
const SNOW: u32 = 21;
const CIRCLE_SPECTRUM: u32 = 22;
const WATER_RIPPLE: u32 = 23;
const OFF: u32 = 24;

/// One byte of a V2 effect packet template.
#[derive(Clone, Copy)]
enum T {
    K(u8),
    C1R,
    C1G,
    C1B,
    C2R,
    C2G,
    C2B,
    Br,
    S1,
    S2,
    Dir,
}

use T::{Br, Dir, C1B, C1G, C1R, C2B, C2G, C2R, K, S1, S2};

// The `56 83` packets of `CMKeyboardV2Controller::SetMode()`.
const V2_STATIC: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0xC1),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    C1R,
    C1G,
    C1B,
    Br,
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
];
const V2_WAVE: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x32),
    K(0x00),
    K(0xC1),
    S1,
    K(0x00),
    K(0x00),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    Br,
    K(0x00),
    Dir,
    S2,
    K(0x00),
    K(0x00),
    K(0x04),
    K(0x08),
];
const V2_STARS: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x0D),
    K(0x00),
    K(0x0D),
    K(0x00),
    K(0x03),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x07),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0xC1),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    C2R,
    C2G,
    C2B,
    Br,
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x40),
    K(0x00),
    K(0x80),
    S1,
    K(0x10),
    K(0x00),
    K(0x00),
    C1R,
    C1G,
    C1B,
    Br,
    K(0x00),
    K(0x00),
    S2,
    K(0x01),
    K(0x01),
    K(0x10),
    K(0x08),
    K(0x01),
    K(0x10),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_STARS_SHORT: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_STARS_LONG: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_RAINDROPS: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x0D),
    K(0x00),
    K(0x0D),
    K(0x00),
    K(0x03),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x07),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0xC1),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    C2R,
    C2G,
    C2B,
    Br,
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x81),
    K(0x40),
    K(0x00),
    K(0x80),
    S1,
    K(0x10),
    K(0x00),
    K(0x00),
    C1R,
    C1G,
    C1B,
    Br,
    K(0x00),
    K(0x00),
    K(0x03),
    K(0x00),
    S2,
    K(0x18),
    K(0x04),
    K(0x10),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_RAINDROPS_SHORT: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_RAINDROPS_LONG: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_SNOW: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x0D),
    K(0x00),
    K(0x0D),
    K(0x00),
    K(0x03),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x07),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0xC1),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    C2R,
    C2G,
    C2B,
    Br,
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x81),
    K(0x40),
    K(0x00),
    K(0x80),
    S1,
    K(0x10),
    K(0x00),
    K(0x00),
    C1R,
    C1G,
    C1B,
    Br,
    K(0x00),
    K(0x00),
    K(0x03),
    K(0x00),
    S2,
    K(0xFF),
    K(0x10),
    K(0x10),
    K(0x01),
    K(0x40),
    K(0x00),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_SNOW_TAIL: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_CYCLE: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x31),
    K(0x00),
    K(0xC1),
    S1,
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x40),
    K(0x00),
    K(0xFF),
    Br,
    K(0x00),
    K(0x00),
    K(0x03),
    K(0x00),
];
const V2_BREATHE: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x30),
    K(0x00),
    K(0xC1),
    S1,
    K(0x00),
    K(0x00),
    K(0x00),
    C1R,
    C1G,
    C1B,
    Br,
    K(0x01),
    K(0x00),
    S2,
    K(0x00),
];
const V2_CIRCLE_SPECTRUM: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x34),
    K(0x00),
    K(0xC1),
    K(0x04),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0xFF),
    Br,
    K(0x00),
    K(0x00),
    S1,
    K(0x00),
    K(0x00),
    S2,
    K(0x00),
    K(0x04),
    K(0xA0),
    K(0x00),
    K(0x30),
    K(0x00),
];
const V2_CROSS: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x0C),
    K(0x00),
    K(0x0C),
    K(0x00),
    K(0x03),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x07),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0xC1),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    C2R,
    C2G,
    C2B,
    Br,
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x80),
    K(0x00),
    K(0x80),
    S1,
    K(0x10),
    K(0x00),
    K(0x00),
    C1R,
    C1G,
    C1B,
    Br,
    K(0x00),
    K(0x00),
    S2,
    K(0x01),
    K(0x03),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_CROSS_SHORT: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_CROSS_LONG: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_RIPPLE: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x0C),
    K(0x00),
    K(0x0C),
    K(0x00),
    K(0x03),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x07),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0xC1),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    C2R,
    C2G,
    C2B,
    Br,
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x82),
    K(0x00),
    K(0x80),
    S1,
    K(0x10),
    K(0x00),
    K(0x00),
    C1R,
    C1G,
    C1B,
    Br,
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_RIPPLE_TAIL: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_REACTIVE_PUNCH: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x0B),
    K(0x00),
    K(0x0B),
    K(0x00),
    K(0x03),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x07),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0xC1),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    C2R,
    C2G,
    C2B,
    Br,
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x28),
    K(0x80),
    K(0x00),
    K(0x80),
    S1,
    K(0x10),
    K(0x00),
    K(0x00),
    C1R,
    C1G,
    C1B,
    Br,
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_REACTIVE_PUNCH_SHORT: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_REACTIVE_PUNCH_LONG: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_REACTIVE_FADE: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x0C),
    K(0x00),
    K(0x0C),
    K(0x00),
    K(0x03),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x07),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0xC1),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    C2R,
    C2G,
    C2B,
    Br,
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x80),
    K(0x00),
    K(0x80),
    S1,
    K(0x10),
    K(0x00),
    K(0x00),
    C1R,
    C1G,
    C1B,
    Br,
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_REACTIVE_FADE_SHORT: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_REACTIVE_FADE_LONG: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_REACTIVE_TORNADO: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x83),
    K(0x00),
    K(0xC1),
    K(0x04),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0xFF),
    Br,
    K(0x00),
    K(0x00),
    S1,
    K(0x00),
    K(0x00),
    S2,
    K(0x00),
    K(0x00),
    K(0x30),
    K(0x00),
    K(0x10),
    K(0x00),
];
const V2_HEARTBEAT: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x0C),
    K(0x00),
    K(0x0C),
    K(0x00),
    K(0x03),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x07),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0xC1),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    C2R,
    C2G,
    C2B,
    Br,
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x20),
    K(0xA0),
    K(0x00),
    K(0x80),
    K(0x20),
    K(0x10),
    K(0x00),
    K(0x00),
    C1R,
    C1G,
    C1B,
    Br,
    K(0x00),
    K(0x00),
    S1,
    K(0x00),
    K(0x02),
    K(0xFF),
    K(0x00),
    K(0x03),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_HEARTBEAT_TAIL: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_FIREBALL: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x0C),
    K(0x00),
    K(0x0C),
    K(0x00),
    K(0x03),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x07),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0xC1),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    C2R,
    C2G,
    C2B,
    Br,
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x20),
    K(0xA0),
    K(0x00),
    K(0x80),
    K(0x10),
    K(0x10),
    K(0x00),
    K(0x00),
    C1R,
    C1G,
    C1B,
    Br,
    K(0x00),
    K(0x00),
    S1,
    K(0x00),
    K(0x01),
    K(0x08),
    K(0x09),
    K(0x04),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_FIREBALL_TAIL: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_WATER_RIPPLE: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x00),
    K(0x00),
    K(0x0C),
    K(0x00),
    K(0x0C),
    K(0x00),
    K(0x03),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x07),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x00),
    K(0xC1),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    C2R,
    C2G,
    C2B,
    Br,
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x00),
    K(0x01),
    K(0x82),
    K(0x00),
    K(0x80),
    S1,
    K(0x10),
    K(0x00),
    K(0x00),
    C1R,
    C1G,
    C1B,
    Br,
    K(0x00),
    K(0x00),
    K(0x06),
    K(0x00),
    K(0x00),
    K(0x90),
    K(0x14),
    K(0x20),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];
const V2_WATER_RIPPLE_TAIL: &[T] = &[
    K(0x56),
    K(0x83),
    K(0x01),
    K(0x00),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
    K(0xFF),
];

/// The values a V2 template is filled with.
struct V2Values {
    color1: Rgb,
    color2: Rgb,
    brightness: u8,
    speed1: u8,
    speed2: u8,
    direction: u8,
}

impl V2Values {
    fn fill(&self, template: &[T]) -> Vec<u8> {
        template
            .iter()
            .map(|t| match *t {
                K(value) => value,
                C1R => self.color1.r,
                C1G => self.color1.g,
                C1B => self.color1.b,
                C2R => self.color2.r,
                C2G => self.color2.g,
                C2B => self.color2.b,
                Br => self.brightness,
                S1 => self.speed1,
                S2 => self.speed2,
                Dir => self.direction,
            })
            .collect()
    }
}

/// `CMKeyboardV2Controller::_UpdateSpeed()`.
fn v2_speeds(value: u32, speed: u32, direction: Direction) -> (u8, u8) {
    let (speed1, speed2): ([u8; 5], [u8; 5]) = match value {
        CROSS | REACTIVE_FADE => (
            [0x17, 0x0E, 0x0B, 0x0A, 0x04],
            [0x01, 0x01, 0x02, 0x05, 0x04],
        ),
        WAVE => (
            [0x17, 0x0D, 0x07, 0x09, 0x08],
            [0x01, 0x04, 0x06, 0x0C, 0x11],
        ),
        REACTIVE_PUNCH => ([0x0E, 0x0A, 0x04, 0x07, 0x01], [0; 5]),
        BREATHE => (
            [0x08, 0x0A, 0x0C, 0x07, 0x09],
            [0x01, 0x02, 0x04, 0x04, 0x09],
        ),
        CIRCLE_SPECTRUM | REACTIVE_TORNADO if direction == Direction::Left => (
            [0xFF, 0xFE, 0xFD, 0xFC, 0xFC],
            [0x04, 0x08, 0x08, 0x0C, 0x00],
        ),
        CIRCLE_SPECTRUM | REACTIVE_TORNADO => (
            [0x00, 0x01, 0x02, 0x03, 0x04],
            [0x0C, 0x08, 0x08, 0x04, 0x00],
        ),
        CYCLE => ([0x10, 0x0C, 0x08, 0x04, 0x00], [0; 5]),
        RIPPLE | WATER_RIPPLE => ([0x36, 0x18, 0x0C, 0x06, 0x02], [0; 5]),
        FIREBALL | HEARTBEAT => ([0x01, 0x02, 0x03, 0x05, 0x09], [0; 5]),
        RAINDROPS | SNOW => (
            [0x0B, 0x08, 0x05, 0x02, 0x00],
            [0x08, 0x18, 0x30, 0x38, 0x40],
        ),
        STARS => (
            [0x17, 0x0E, 0x08, 0x0A, 0x0A],
            [0x01, 0x01, 0x01, 0x02, 0x04],
        ),
        _ => ([0; 5], [0; 5]),
    };

    match usize::try_from(speed) {
        Ok(index @ 1..=5) => (speed1[index - 1], speed2[index - 1]),
        _ => (0, 0),
    }
}

/// The `56 81` header of `_SetEffectMode()`; empty for effects without
/// one.
fn v2_effect_header(value: u32) -> Vec<u8> {
    let (a, b, magic) = match value {
        STATIC | DIRECT | CYCLE | BREATHE | CIRCLE_SPECTRUM | REACTIVE_TORNADO => {
            (0x01, 0x01, 0x88)
        }
        WAVE => (0x01, 0x01, 0x99),
        STARS | RAINDROPS | SNOW | CROSS | RIPPLE | REACTIVE_PUNCH | REACTIVE_FADE | HEARTBEAT
        | FIREBALL | WATER_RIPPLE => (0x02, 0x02, 0x88),
        _ => return Vec::new(),
    };
    vec![
        0x56, 0x81, 0x00, 0x00, a, 0x00, 0x00, 0x00, b, 0x00, 0x00, 0x00, magic, magic, magic,
        magic,
    ]
}

/// The `56 83` templates of a V2 effect.
fn v2_effect_templates(value: u32, more_ffs: bool) -> Vec<&'static [T]> {
    let pick = |short: &'static [T], long: &'static [T]| if more_ffs { long } else { short };
    match value {
        STATIC => vec![V2_STATIC],
        WAVE => vec![V2_WAVE],
        STARS => vec![V2_STARS, pick(V2_STARS_SHORT, V2_STARS_LONG)],
        RAINDROPS => vec![V2_RAINDROPS, pick(V2_RAINDROPS_SHORT, V2_RAINDROPS_LONG)],
        SNOW => vec![V2_SNOW, V2_SNOW_TAIL],
        CYCLE => vec![V2_CYCLE],
        BREATHE => vec![V2_BREATHE],
        CIRCLE_SPECTRUM => vec![V2_CIRCLE_SPECTRUM],
        CROSS => vec![V2_CROSS, pick(V2_CROSS_SHORT, V2_CROSS_LONG)],
        RIPPLE => vec![V2_RIPPLE, V2_RIPPLE_TAIL],
        REACTIVE_PUNCH => vec![
            V2_REACTIVE_PUNCH,
            pick(V2_REACTIVE_PUNCH_SHORT, V2_REACTIVE_PUNCH_LONG),
        ],
        REACTIVE_FADE => vec![
            V2_REACTIVE_FADE,
            pick(V2_REACTIVE_FADE_SHORT, V2_REACTIVE_FADE_LONG),
        ],
        REACTIVE_TORNADO => vec![V2_REACTIVE_TORNADO],
        HEARTBEAT => vec![V2_HEARTBEAT, V2_HEARTBEAT_TAIL],
        FIREBALL => vec![V2_FIREBALL, V2_FIREBALL_TAIL],
        WATER_RIPPLE => vec![V2_WATER_RIPPLE, V2_WATER_RIPPLE_TAIL],
        _ => Vec::new(),
    }
}

/// One `CMKeyboardV2_modes` entry: speed 1-5 (3), brightness 0-255 (255),
/// `colors` black colours, initial direction left.
fn v2_mode(
    name: &str,
    value: u32,
    flags: ModeFlags,
    color_mode: ColorMode,
    colors: usize,
) -> ModeInfo {
    let mut mode = ModeInfo::new(name, value).with_flags(flags);
    mode.speed_min = 1;
    mode.speed_max = 5;
    mode.defaults.speed = 3;
    mode.brightness_min = 0;
    mode.brightness_max = 0xFF;
    mode.defaults.brightness = 0xFF;
    mode.colors_min = colors;
    mode.colors_max = colors;
    mode.defaults.colors = vec![Rgb::BLACK; colors];
    mode.defaults.color_mode = color_mode;
    mode.defaults.direction = Direction::Left;
    mode
}

fn v2_modes() -> Vec<ModeInfo> {
    let effect = ModeFlags::MODE_SPECIFIC_COLOR
        .union(ModeFlags::BRIGHTNESS)
        .union(ModeFlags::SPEED);
    let moving = ModeFlags::BRIGHTNESS.union(ModeFlags::SPEED);
    let specific = ColorMode::ModeSpecific;

    let mut off = v2_mode("Off", OFF, ModeFlags::NONE, ColorMode::None, 0);
    off.speed_min = 0;
    off.speed_max = 0;
    off.defaults.speed = 0;

    vec![
        v2_mode(
            "Direct",
            DIRECT,
            ModeFlags::PER_LED_COLOR,
            ColorMode::PerLed,
            0,
        ),
        v2_mode(
            "Static",
            STATIC,
            ModeFlags::MODE_SPECIFIC_COLOR.union(ModeFlags::BRIGHTNESS),
            specific,
            1,
        ),
        v2_mode(
            "Wave",
            WAVE,
            moving
                .union(ModeFlags::DIRECTION_LR)
                .union(ModeFlags::DIRECTION_UD),
            ColorMode::None,
            1,
        ),
        v2_mode("Crosshair", CROSS, effect, specific, 2),
        v2_mode("Reactive Fade", REACTIVE_FADE, effect, specific, 2),
        v2_mode("Stars", STARS, effect, specific, 2),
        v2_mode("Raindrops", RAINDROPS, effect, specific, 2),
        v2_mode("Color Cycle", CYCLE, moving, ColorMode::None, 0),
        v2_mode("Breathing", BREATHE, effect, specific, 1),
        v2_mode("Ripple", RIPPLE, effect, specific, 2),
        v2_mode("Fireball", FIREBALL, effect, specific, 2),
        v2_mode("Water Ripple", WATER_RIPPLE, effect, specific, 2),
        v2_mode("Reactive Punch", REACTIVE_PUNCH, effect, specific, 2),
        v2_mode("Snowing", SNOW, effect, specific, 2),
        v2_mode("Heartbeat", HEARTBEAT, effect, specific, 2),
        v2_mode(
            "Circle Spectrum",
            CIRCLE_SPECTRUM,
            moving.union(ModeFlags::DIRECTION_LR),
            ColorMode::None,
            0,
        ),
        v2_mode(
            "Reactive Tornado",
            REACTIVE_TORNADO,
            moving.union(ModeFlags::DIRECTION_LR),
            ColorMode::None,
            0,
        ),
        off,
    ]
}

/// A V1 effect with OpenRGB's speed range (slowest, fastest, initial).
fn v1_mode(name: &str, value: u32, speed: (u32, u32, u32)) -> ModeInfo {
    ModeInfo::new(name, value).with_speed(speed.0, speed.1, speed.2)
}

fn v1_modes() -> Vec<ModeInfo> {
    let black = [Rgb::BLACK; 2];
    vec![
        ModeInfo::new("Direct", 0x02).with_per_led_colors(),
        ModeInfo::new("Static", V1_STATIC).with_mode_colors(1, 1, &black[..1]),
        v1_mode("Breathing", V1_BREATHE, (0x46, 0x27, 0x36)).with_mode_colors(1, 1, &black[..1]),
        v1_mode("Spectrum Cycle", V1_CYCLE, (0x96, 0x68, 0x7F)),
        v1_mode("Reactive", V1_REACTIVE, (0x3C, 0x2F, 0x35)).with_mode_colors(2, 2, &black),
        // OpenRGB starts at 0x29, just outside its own range 0x48-0x2A;
        // the nearest speed in the range is used
        v1_mode("Rainbow Wave", V1_WAVE, (0x48, 0x2A, 0x2A))
            .with_mode_colors(1, 1, &black[..1])
            .with_directions(
                ModeFlags::DIRECTION_LR.union(ModeFlags::DIRECTION_UD),
                Direction::Left,
            ),
        v1_mode("Ripple Effect", V1_RIPPLE, (0x96, 0x62, 0x7C))
            .with_mode_colors(2, 2, &black)
            .with_random_colors(),
        v1_mode("Cross", V1_CROSS, (0x2A, 0x48, 0x39)).with_mode_colors(2, 2, &black),
        v1_mode("Raindrops", V1_RAINDROPS, (0x40, 0x08, 0x24)).with_mode_colors(2, 2, &black),
        v1_mode("Starfield", V1_STARS, (0x46, 0x32, 0x3C)).with_mode_colors(2, 2, &black),
        v1_mode("Snake", V1_SNAKE, (0x48, 0x2A, 0x39)),
    ]
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Generation {
    V1,
    V2,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Model {
    pub product_id: u16,
    pub generation: Generation,
    /// (LED name, colour map index), in zone order.
    pub layout: &'static [(&'static str, u8)],
}

/// The keyboards OpenRGB 1.1 creates a controller for.
pub(crate) fn model(product_id: u16) -> Option<Model> {
    let (generation, layout) = match product_id {
        PID_PRO_S | PID_PRO_L_WHITE => (Generation::V1, layouts::MK_PRO_S),
        PID_PRO_L => (Generation::V1, layouts::MK_PRO_L),
        PID_SK622W | PID_SK622B => (Generation::V2, layouts::SK622),
        PID_SK630 => (Generation::V2, layouts::SK630),
        PID_SK650 => (Generation::V2, layouts::SK650),
        PID_SK652 | PID_SK653 => (Generation::V2, layouts::SK652),
        PID_MK730 => (Generation::V2, layouts::MK730),
        PID_MK750 => (Generation::V2, layouts::MK750),
        PID_CK530 => (Generation::V2, layouts::CK530),
        PID_CK530_V2 => (Generation::V2, layouts::CK530_V2),
        PID_CK550_V2 => (Generation::V2, layouts::CK550_V2),
        PID_CK552_V2 => (Generation::V2, layouts::CK552),
        _ => return None,
    };

    Some(Model {
        product_id,
        generation,
        layout,
    })
}

pub(crate) struct KeyboardProtocol {
    model: Model,
}

impl KeyboardProtocol {
    pub(crate) fn new(model: Model) -> KeyboardProtocol {
        KeyboardProtocol { model }
    }

    /// `rgbColorMap`: colours by controller LED index.
    fn color_map(&self, colors: &[Rgb]) -> Vec<Rgb> {
        let mut map = vec![Rgb::BLACK; MAX_LEDS];

        for (&(_, index), &color) in self.model.layout.iter().zip(colors) {
            map[usize::from(index)] = color;
        }

        map
    }

    fn command(bytes: &[u8]) -> Step {
        Step::WriteRead(report(bytes))
    }

    fn magic_command(profile: u8) -> Step {
        Self::command(&[
            0x56, 0x81, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, profile, 0x00, 0x00, 0x00, 0xBB, 0xBB,
            0xBB, 0xBB,
        ])
    }

    fn active_profile(profile: u8) -> Step {
        Self::command(&[0x51, 0x00, 0x00, 0x00, profile])
    }

    fn magic_startup() -> Vec<Step> {
        vec![
            Self::command(&[0x12]),
            Self::command(&[0x12, 0x20]),
            Self::command(&[0x12, 0x01]),
            Self::command(&[0x12, 0x22]),
            Self::command(&[0x42, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x01, 0x01]),
            Self::command(&[0x43, 0x00, 0x00, 0x00, 0x01]),
        ]
    }

    /// `CMKeyboardV2Controller::Initialize()`.
    fn v2_initialize(&self) -> Vec<Step> {
        match self.model.product_id {
            PID_SK622B | PID_SK622W => {
                let mut steps = Self::magic_startup();
                steps.push(Self::magic_command(0x09));
                steps
            }
            PID_SK630 | PID_SK650 => vec![Self::active_profile(0x0C)],
            PID_SK652 | PID_SK653 => {
                let mut steps = Self::magic_startup();
                steps.push(Self::magic_command(0x0C));
                steps
            }
            PID_CK530 | PID_CK530_V2 | PID_MK730 => {
                vec![Self::active_profile(0x05), Self::magic_command(0x0A)]
            }
            PID_CK550_V2 => vec![Self::active_profile(0x05), Self::magic_command(0x09)],
            PID_CK552_V2 => vec![Self::command(&[0x41, 0x80]), Self::magic_command(0x01)],
            _ => vec![Self::command(&[
                0x56, 0x81, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x0A, 0x00, 0x00, 0x00, 0xBB, 0xBB,
                0xBB,
            ])],
        }
    }

    fn v1_plan(&self, colors: &[Rgb]) -> Vec<Step> {
        let map = self.color_map(colors);
        let mut steps = vec![Self::command(&[0x41, 0x02])];

        for (packet, chunk) in map.chunks(16).take(8).enumerate() {
            let mut data = vec![0xC0, 0x02, (packet * 2) as u8, 0x00];
            data.extend(chunk.iter().flat_map(|c| [c.r, c.g, c.b]));
            steps.push(Self::command(&data));
        }

        steps
    }

    fn v2_plan(&self, colors: &[Rgb], first: bool) -> Vec<Step> {
        let mut steps = Vec::new();

        if first {
            steps.push(Self::command(&[0x41, 0x80]));
            steps.push(Self::command(&[0x52]));
            steps.push(Self::command(&[
                0x56, 0x81, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x88, 0x88,
                0x88, 0x88,
            ]));
        }

        steps.push(Self::command(&[0x41, 0x05]));
        steps.extend(self.v2_initialize());

        let linear: Vec<u8> = self
            .color_map(colors)
            .iter()
            .flat_map(|c| [c.r, c.g, c.b])
            .collect();

        let mut data = vec![
            0x56, 0x83, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x80, 0x01, 0x00, 0xC1, 0x00, 0x00,
            0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00,
        ];
        data.extend_from_slice(&linear[..40]);
        steps.push(Self::command(&data));

        let mut offset = 40;
        for packet in 1..10u8 {
            let mut data = vec![0x56, 0x83, packet, 0x00];
            data.extend_from_slice(&linear[offset..offset + 60]);
            offset += 60;
            steps.push(Self::command(&data));
        }

        steps.push(Self::command(&[0x51, 0x28, 0x00, 0x00, 0xFF]));
        steps
    }
}

impl KeyboardProtocol {
    /// `CMKeyboardV1Controller::SetMode()` for an effect.
    fn v1_mode_plan(mode: &ModeInfo, settings: &ModeSettings) -> Vec<Step> {
        let color = |index: usize| settings.colors.get(index).copied().unwrap_or(Rgb::BLACK);
        let speed = byte(settings.speed);
        let direction = match settings.direction {
            Direction::Left | Direction::Horizontal => 0x00,
            Direction::Right => 0x04,
            Direction::Up | Direction::Vertical => 0x06,
            Direction::Down => 0x02,
            _ => 0x00,
        };
        let random = settings.color_mode == ColorMode::Random;

        let (p1, p2, p3) = match mode.value {
            V1_STATIC => (0, 0, 0),
            V1_WAVE => (speed, direction, 0xFF),
            V1_RIPPLE => (speed, if random { 0x80 } else { 0x00 }, 0xFF),
            V1_RAINDROPS => (0x6A, 0x00, speed),
            V1_STARS => (speed, 0x00, 0x10),
            _ => (speed, 0, 0xFF),
        };

        let effect = byte(mode.value);
        let (c1, c2) = (color(0), color(1));
        let mut data = vec![
            0x51, 0x2C, 0x00, 0x00, effect, p1, p2, p3, 0xFF, 0xFF, c1.r, c1.g, c1.b, c2.r, c2.g,
            c2.b,
        ];
        data.extend([0xFF; 48]);

        vec![
            Self::command(&[0x41, 0x01]),
            Self::command(&[0x51, 0x28, 0x00, 0x00, effect]),
            Self::command(&data),
        ]
    }

    /// `CMKeyboardV2Controller::SetMode()` for an effect.
    fn v2_mode_plan(
        &self,
        mode: &ModeInfo,
        settings: &ModeSettings,
        state: ModeState,
    ) -> Vec<Step> {
        let color = |index: usize| settings.colors.get(index).copied().unwrap_or(Rgb::BLACK);
        let (speed1, speed2) = v2_speeds(mode.value, settings.speed, settings.direction);
        let values = V2Values {
            color1: color(0),
            color2: color(1),
            brightness: byte(settings.brightness),
            speed1,
            speed2,
            direction: match settings.direction {
                Direction::Left | Direction::Horizontal => 0x04,
                Direction::Right => 0x00,
                Direction::Up | Direction::Vertical => 0x06,
                Direction::Down => 0x02,
                _ => 0x00,
            },
        };
        // OpenRGB's m_bMoreFFs, set by Initialize() in the first SetLeds()
        let more_ffs = state.colors_sent
            && matches!(
                self.model.product_id,
                PID_SK630 | PID_SK650 | PID_SK652 | PID_SK653 | PID_MK730
            );

        let mut steps = vec![Self::command(&[0x41, 0x80]), Self::command(&[0x52])];
        steps.push(Self::command(&v2_effect_header(mode.value)));
        for template in v2_effect_templates(mode.value, more_ffs) {
            steps.push(Self::command(&values.fill(template)));
        }

        if mode.value == OFF {
            steps.push(Self::command(&[0x51, 0x28, 0x00, 0x00, 0x10]));
            steps.push(Self::command(&[0x41, 0x80]));
        } else {
            steps.push(Self::command(&[0x41, 0x80]));
            steps.push(Self::command(&[0x51, 0x28, 0x00, 0x00, 0xFF]));
        }
        steps
    }
}

impl Protocol for KeyboardProtocol {
    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], first: bool) -> Vec<Step> {
        match self.model.generation {
            Generation::V1 => self.v1_plan(colors),
            Generation::V2 => self.v2_plan(colors, first),
        }
    }

    fn modes(&self) -> Vec<ModeInfo> {
        match self.model.generation {
            Generation::V1 => v1_modes(),
            Generation::V2 => v2_modes(),
        }
    }

    fn mode_plan(
        &self,
        zones: &[ZoneInfo],
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
        state: ModeState,
    ) -> ModePlan {
        if mode.name == "Direct" {
            return ModePlan::direct(self.plan(zones, colors, true));
        }

        ModePlan::effect(match self.model.generation {
            Generation::V1 => Self::v1_mode_plan(mode, settings),
            Generation::V2 => self.v2_mode_plan(mode, settings, state),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::super::REGISTRATIONS;
    use super::super::{Family, PID_MK850, PID_SK620B, PID_SK620W};
    use super::*;
    use crate::mode::{check_modes, find_mode, ModeChoice};
    use std::collections::HashSet;

    fn settings(mode: &ModeInfo) -> ModeSettings {
        mode.settings(&ModeChoice::new(mode.name.clone()))
    }

    fn mode_reports(
        pid: u16,
        name: &str,
        s: Option<ModeSettings>,
        state: ModeState,
    ) -> Vec<Vec<u8>> {
        let protocol = KeyboardProtocol::new(model(pid).unwrap());
        let modes = protocol.modes();
        let mode = &modes[find_mode(&modes, name).unwrap()];
        let s = s.unwrap_or_else(|| settings(mode));
        let plan = protocol.mode_plan(&[], mode, &s, &[], state);
        assert!(!plan.direct);
        reports(&plan.steps)
    }

    #[test]
    fn mode_lists_are_consistent() {
        for pid in [PID_PRO_S, PID_SK653] {
            let modes = KeyboardProtocol::new(model(pid).unwrap()).modes();
            assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        }
        assert_eq!(v1_modes().len(), 11);
        assert_eq!(v2_modes().len(), 18);
    }

    #[test]
    fn v1_effect_packets() {
        let protocol = KeyboardProtocol::new(model(PID_PRO_L).unwrap());
        let modes = protocol.modes();
        let wave = &modes[find_mode(&modes, "Rainbow Wave").unwrap()];
        let mut s = settings(wave);
        s.direction = Direction::Down;
        s.speed = 0x30;
        s.colors = vec![Rgb::new(1, 2, 3)];
        let r = reports(
            &protocol
                .mode_plan(&[], wave, &s, &[], ModeState::default())
                .steps,
        );
        assert_eq!(r.len(), 3);
        assert_eq!(&r[0][..3], &[0, 0x41, 0x01]);
        assert_eq!(&r[1][..6], &[0, 0x51, 0x28, 0, 0, 0x04]);
        assert_eq!(
            &r[2][..17],
            &[0, 0x51, 0x2C, 0, 0, 0x04, 0x30, 0x02, 0xFF, 0xFF, 0xFF, 1, 2, 3, 0, 0, 0]
        );
        assert!(r[2][17..].iter().all(|&b| b == 0xFF));

        let ripple = &modes[find_mode(&modes, "Ripple Effect").unwrap()];
        let mut s = settings(ripple);
        s.color_mode = ColorMode::Random;
        let r = reports(
            &protocol
                .mode_plan(&[], ripple, &s, &[], ModeState::default())
                .steps,
        );
        assert_eq!(&r[2][5..9], &[0x05, 0x7C, 0x80, 0xFF]);

        let rain = &modes[find_mode(&modes, "Raindrops").unwrap()];
        let r = reports(
            &protocol
                .mode_plan(&[], rain, &settings(rain), &[], ModeState::default())
                .steps,
        );
        assert_eq!(&r[2][5..9], &[0x07, 0x6A, 0x00, 0x24]);

        let direct = &modes[0];
        let colors = vec![Rgb::BLACK; layouts::MK_PRO_L.len()];
        let plan = protocol.mode_plan(
            &[],
            direct,
            &settings(direct),
            &colors,
            ModeState::default(),
        );
        assert!(plan.direct);
    }

    #[test]
    fn v2_effect_packets() {
        // Breathing: speed 3 -> 0x0C / 0x04
        let mut s = v2_modes()[8].settings(&ModeChoice::new("Breathing"));
        s.colors = vec![Rgb::new(9, 8, 7)];
        s.brightness = 0x80;
        let r = mode_reports(PID_CK550_V2, "Breathing", Some(s), ModeState::default());
        assert_eq!(r.len(), 6);
        assert_eq!(&r[0][..3], &[0, 0x41, 0x80]);
        assert_eq!(&r[1][..2], &[0, 0x52]);
        assert_eq!(&r[2][13..17], &[0x88; 4]);
        assert_eq!(
            &r[3][..25],
            &[
                0, 0x56, 0x83, 0, 0, 0x01, 0, 0, 0, 0, 0x30, 0, 0xC1, 0x0C, 0, 0, 0, 9, 8, 7, 0x80,
                0x01, 0, 0x04, 0
            ]
        );
        assert_eq!(&r[4][..3], &[0, 0x41, 0x80]);
        assert_eq!(&r[5][..6], &[0, 0x51, 0x28, 0, 0, 0xFF]);

        // Wave to the right, speed 5
        let mut s = v2_modes()[2].settings(&ModeChoice::new("Wave"));
        s.direction = Direction::Right;
        s.speed = 5;
        let r = mode_reports(PID_SK622B, "Wave", Some(s), ModeState::default());
        assert_eq!(&r[2][13..17], &[0x99; 4]);
        assert_eq!(&r[3][13], &0x08);
        assert_eq!(&r[3][21..24], &[0x00, 0x00, 0x11]);

        // Stars: the padding depends on Initialize() having run
        let short = mode_reports(PID_SK653, "Stars", None, ModeState::default());
        let long = mode_reports(
            PID_SK653,
            "Stars",
            None,
            ModeState {
                direct: true,
                colors_sent: true,
            },
        );
        assert_eq!(short.len(), 7);
        assert_eq!(&short[4][..5], &[0, 0x56, 0x83, 0x01, 0x00]);
        assert_eq!(short[4].iter().filter(|&&b| b == 0xFF).count(), 32);
        assert_eq!(long[4].iter().filter(|&&b| b == 0xFF).count(), 48);
        assert_eq!(&short[3][25..29], &[0, 0, 0, 0xFF]);

        // Off: empty effect header, then 51 28 .. 10 and 41 80
        let r = mode_reports(PID_SK630, "Off", None, ModeState::default());
        assert_eq!(r.len(), 5);
        assert!(r[2].iter().all(|&b| b == 0));
        assert_eq!(&r[3][..6], &[0, 0x51, 0x28, 0, 0, 0x10]);
        assert_eq!(&r[4][..3], &[0, 0x41, 0x80]);
    }

    fn reports(steps: &[Step]) -> Vec<Vec<u8>> {
        steps.iter().map(|s| s.report().to_vec()).collect()
    }

    #[test]
    fn every_registered_keyboard_has_a_model_or_is_skipped_like_openrgb() {
        for registration in REGISTRATIONS
            .iter()
            .filter(|r| matches!(r.family, Family::KeyboardV1 | Family::KeyboardV2))
        {
            let skipped = [PID_MK850, PID_SK620W, PID_SK620B].contains(&registration.product_id);
            assert_eq!(
                model(registration.product_id).is_none(),
                skipped,
                "{}",
                registration.name
            );
        }
    }

    #[test]
    fn layouts_have_unique_indices_within_range() {
        for table in [
            layouts::MK_PRO_S,
            layouts::MK_PRO_L,
            layouts::SK622,
            layouts::SK630,
            layouts::SK650,
            layouts::SK652,
            layouts::MK730,
            layouts::MK750,
            layouts::CK530,
            layouts::CK530_V2,
            layouts::CK550_V2,
            layouts::CK552,
        ] {
            let indices: HashSet<u8> = table.iter().map(|&(_, index)| index).collect();
            assert_eq!(indices.len(), table.len());
            assert!(table.iter().all(|&(_, index)| index < 0xC1));
        }

        assert_eq!(layouts::MK_PRO_S[0], ("Key: Escape", 96));
        assert_eq!(layouts::MK_PRO_L.len(), 106 + 4);
        assert_eq!(layouts::SK622[0], ("Light: Top 1", 7));
        assert_eq!(layouts::SK622[15], ("Light: Left 1", 0));
        assert_eq!(layouts::SK622[16], ("Key: Escape", 8));
    }

    #[test]
    fn v1_packets() {
        let protocol = KeyboardProtocol::new(model(PID_PRO_S).unwrap());
        let mut colors = vec![Rgb::BLACK; layouts::MK_PRO_S.len()];
        colors[0] = Rgb::new(1, 2, 3); // Escape, LED 96
        let r = reports(&protocol.plan(&[], &colors, true));
        assert_eq!(r.len(), 9);
        assert_eq!(&r[0][..3], &[0, 0x41, 0x02]);
        assert_eq!(&r[7][..5], &[0, 0xC0, 0x02, 12, 0]);
        // LED 96 is the first of packet 6 (LEDs 96-111)
        assert_eq!(&r[7][5..8], &[1, 2, 3]);
        assert_eq!(&r[8][..4], &[0, 0xC0, 0x02, 14]);
    }

    #[test]
    fn v2_packets() {
        let protocol = KeyboardProtocol::new(model(PID_CK550_V2).unwrap());
        let mut colors = vec![Rgb::BLACK; layouts::CK550_V2.len()];
        colors[0] = Rgb::new(1, 2, 3); // Escape, LED 0
        colors[1] = Rgb::new(4, 5, 6); // F1, LED 18
        let r = reports(&protocol.plan(&[], &colors, true));
        // 3 mode packets, 41 05, profile, magic, 10 data packets, apply
        assert_eq!(r.len(), 3 + 1 + 2 + 10 + 1);
        assert_eq!(&r[3][..3], &[0, 0x41, 0x05]);
        assert_eq!(&r[4][..6], &[0, 0x51, 0, 0, 0, 0x05]);
        assert_eq!(r[5][9], 0x09);
        assert_eq!(&r[6][..5], &[0, 0x56, 0x83, 0x00, 0x00]);
        assert_eq!(&r[6][25..28], &[1, 2, 3]);
        // LED 18 -> byte 54 -> second packet at 54 - 40 = 14
        assert_eq!(&r[7][..4], &[0, 0x56, 0x83, 0x01]);
        assert_eq!(&r[7][5 + 14..5 + 17], &[4, 5, 6]);
        assert_eq!(&r[16][..6], &[0, 0x51, 0x28, 0, 0, 0xFF]);

        let later = reports(&protocol.plan(&[], &colors, false));
        assert_eq!(later.len(), 14);
        assert!(!later.iter().any(|p| p[1] == 0x50), "no save packet");
    }
}
