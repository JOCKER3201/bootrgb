// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Lighting modes of the three QMK protocols, ported from OpenRGB 1.1's
//! `RGBController_QMKOpenRGBRev{9,B,D,E}`, `RGBController_QMKVialRGB` and
//! `RGBController_QMKKeychron` constructors.
//!
//! Names, order, values, flags and ranges are OpenRGB's. Three details
//! differ because detection (read-only, unchanged) does not ask the
//! keyboard for its current state:
//!
//! - QMK OpenRGB: OpenRGB starts every colour mode with the colour the
//!   keyboard reports (`GET_MODE_INFO`); bootrgb starts them white.
//! - VialRGB: OpenRGB starts the colour of the keyboard's active mode with
//!   the colour it reports (`VIALRGB_GET_MODE`) and the others black;
//!   bootrgb starts all of them white.
//! - VialRGB: an effect id of 45 or more is skipped (OpenRGB only skips
//!   ids above 45 and then reads past the end of its name table for 45),
//!   and an effect the keyboard lists twice is listed once.
//!
//! OpenRGB marks most of these modes `MODE_FLAG_MANUAL_SAVE`; that flag
//! has no counterpart in bootrgb, which never saves a mode.

use super::openrgb_protocol::Revision;
use crate::device::Rgb;
use crate::mode::ModeInfo;

/// The colour QMK OpenRGB and VialRGB modes with colours of their own start
/// with, see the module documentation.
const INITIAL_COLOR: Rgb = Rgb::WHITE;

/// `QMK_OPENRGB_SPEED_SLOWEST`, `_FASTEST` and `_NORMAL`.
const OPENRGB_SPEED: (u32, u32, u32) = (0x00, 0xFF, 0x7F);
/// The speed range of VialRGB: 0 to 255, 128 initially.
const VIALRGB_SPEED: (u32, u32, u32) = (0, 255, 128);
/// `KEYCHRON_QHE_MIN_SPEED`, `_MAX_SPEED` and OpenRGB's initial
/// `KEYCHRON_QHE_MAX_SPEED / 2`.
const KEYCHRON_SPEED: (u32, u32, u32) = (0x00, 0xFF, 0x7F);
/// `KEYCHRON_QHE_MIN_BRIGHTNESS`, `_MAX_BRIGHTNESS` and the initial one.
const KEYCHRON_BRIGHTNESS: (u32, u32, u32) = (0x00, 0xFF, 0xFF);

/// What a mode offers, which is all that differs between most rows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    /// Per-LED colours (OpenRGB's Direct).
    Direct,
    /// No parameters, no colours.
    Plain,
    /// A speed.
    Speed,
    /// One colour of its own.
    Color,
    /// A speed and one colour of its own.
    ColorSpeed,
}

/// One QMK OpenRGB mode: the firmware's mode id, OpenRGB's name for it and
/// what it offers.
#[derive(Clone, Copy, Debug)]
struct Row {
    id: u8,
    name: &'static str,
    kind: Kind,
}

impl Row {
    const fn new(id: u8, name: &'static str, kind: Kind) -> Row {
        Row { id, name, kind }
    }
}

/// Revision 9: the modes in OpenRGB's order.
const REV9_MODES: &[Row] = &[
    Row::new(1, "Direct", Kind::Direct),
    Row::new(2, "Static", Kind::Color),
    Row::new(3, "Alpha Mod", Kind::ColorSpeed),
    Row::new(4, "Gradient Up Down", Kind::ColorSpeed),
    Row::new(5, "Gradient Left Right", Kind::ColorSpeed),
    Row::new(6, "Breathing", Kind::ColorSpeed),
    Row::new(7, "Band Saturation", Kind::ColorSpeed),
    Row::new(8, "Band Value", Kind::ColorSpeed),
    Row::new(9, "Band Pinwheel Saturation", Kind::ColorSpeed),
    Row::new(10, "Band Pinwheel Value", Kind::ColorSpeed),
    Row::new(11, "Band Spiral Saturation", Kind::ColorSpeed),
    Row::new(12, "Band Spiral Value", Kind::ColorSpeed),
    Row::new(13, "Cycle All", Kind::Speed),
    Row::new(14, "Cycle Left Right", Kind::Speed),
    Row::new(15, "Cycle Up Down", Kind::Speed),
    Row::new(16, "Cycle Out In", Kind::Speed),
    Row::new(17, "Cycle Out In Dual", Kind::Speed),
    Row::new(18, "Rainbow Moving Chevron", Kind::Speed),
    Row::new(19, "Cycle Pinwheel", Kind::Speed),
    Row::new(20, "Cycle Spiral", Kind::Speed),
    Row::new(21, "Dual Beacon", Kind::Speed),
    Row::new(22, "Rainbow Beacon", Kind::Speed),
    Row::new(23, "Rainbow Pinwheels", Kind::Speed),
    Row::new(24, "Raindrops", Kind::Plain),
    Row::new(25, "Jellybean Raindrops", Kind::Plain),
    Row::new(26, "Hue Breathing", Kind::ColorSpeed),
    Row::new(27, "Hue Pendulum", Kind::ColorSpeed),
    Row::new(28, "Hue Wave", Kind::ColorSpeed),
    Row::new(29, "Typing Heatmap", Kind::Plain),
    Row::new(30, "Digital Rain", Kind::Plain),
    Row::new(31, "Solid Reactive Simple", Kind::ColorSpeed),
    Row::new(32, "Solid Reactive", Kind::ColorSpeed),
    Row::new(33, "Solid Reactive Wide", Kind::ColorSpeed),
    Row::new(34, "Solid Reactive Multi Wide", Kind::ColorSpeed),
    Row::new(35, "Solid Reactive Cross", Kind::ColorSpeed),
    Row::new(36, "Solid Reactive Multi Cross", Kind::ColorSpeed),
    Row::new(37, "Solid Reactive Nexus", Kind::ColorSpeed),
    Row::new(38, "Solid Reactive Multi Nexus", Kind::ColorSpeed),
    Row::new(39, "Rainbow Reactive Splash", Kind::Speed),
    Row::new(40, "Rainbow Reactive Multi Splash", Kind::Speed),
    Row::new(41, "Solid Reactive Splash", Kind::ColorSpeed),
    Row::new(42, "Solid Reactive Multi Splash", Kind::ColorSpeed),
];

/// Revision B: the modes in OpenRGB's order.
const REV_B_MODES: &[Row] = &[
    Row::new(2, "Static", Kind::Color),
    Row::new(3, "Alpha Mod", Kind::ColorSpeed),
    Row::new(4, "Gradient Up Down", Kind::ColorSpeed),
    Row::new(5, "Gradient Left Right", Kind::ColorSpeed),
    Row::new(6, "Breathing", Kind::ColorSpeed),
    Row::new(7, "Band Saturation", Kind::ColorSpeed),
    Row::new(8, "Band Value", Kind::ColorSpeed),
    Row::new(9, "Band Pinwheel Saturation", Kind::ColorSpeed),
    Row::new(10, "Band Pinwheel Value", Kind::ColorSpeed),
    Row::new(11, "Band Spiral Saturation", Kind::ColorSpeed),
    Row::new(12, "Band Spiral Value", Kind::ColorSpeed),
    Row::new(13, "Cycle All", Kind::Speed),
    Row::new(14, "Cycle Left Right", Kind::Speed),
    Row::new(15, "Cycle Up Down", Kind::Speed),
    Row::new(16, "Cycle Out In", Kind::Speed),
    Row::new(17, "Cycle Out In Dual", Kind::Speed),
    Row::new(18, "Rainbow Moving Chevron", Kind::Speed),
    Row::new(19, "Cycle Pinwheel", Kind::Speed),
    Row::new(20, "Cycle Spiral", Kind::Speed),
    Row::new(21, "Dual Beacon", Kind::Speed),
    Row::new(22, "Rainbow Beacon", Kind::Speed),
    Row::new(23, "Rainbow Pinwheels", Kind::Speed),
    Row::new(24, "Raindrops", Kind::Plain),
    Row::new(25, "Jellybean Raindrops", Kind::Plain),
    Row::new(26, "Hue Breathing", Kind::ColorSpeed),
    Row::new(27, "Hue Pendulum", Kind::ColorSpeed),
    Row::new(28, "Hue Wave", Kind::ColorSpeed),
    Row::new(29, "Typing Heatmap", Kind::Plain),
    Row::new(30, "Digital Rain", Kind::Plain),
    Row::new(31, "Solid Reactive Simple", Kind::ColorSpeed),
    Row::new(32, "Solid Reactive", Kind::ColorSpeed),
    Row::new(33, "Solid Reactive Wide", Kind::ColorSpeed),
    Row::new(34, "Solid Reactive Multi Wide", Kind::ColorSpeed),
    Row::new(35, "Solid Reactive Cross", Kind::ColorSpeed),
    Row::new(36, "Solid Reactive Multi Cross", Kind::ColorSpeed),
    Row::new(37, "Solid Reactive Nexus", Kind::ColorSpeed),
    Row::new(38, "Solid Reactive Multi Nexus", Kind::ColorSpeed),
    Row::new(39, "Rainbow Reactive Splash", Kind::Speed),
    Row::new(40, "Rainbow Reactive Multi Splash", Kind::Speed),
    Row::new(41, "Solid Reactive Splash", Kind::ColorSpeed),
    Row::new(42, "Solid Reactive Multi Splash", Kind::ColorSpeed),
    Row::new(1, "Direct", Kind::Direct),
];

/// Revision E: the modes in OpenRGB's order.
const REV_E_MODES: &[Row] = &[
    Row::new(2, "Static", Kind::Color),
    Row::new(3, "Alpha Mod", Kind::Color),
    Row::new(4, "Gradient Up Down", Kind::Color),
    Row::new(5, "Gradient Left Right", Kind::Color),
    Row::new(6, "Breathing", Kind::ColorSpeed),
    Row::new(7, "Band Saturation", Kind::ColorSpeed),
    Row::new(8, "Band Value", Kind::ColorSpeed),
    Row::new(9, "Band Pinwheel Saturation", Kind::ColorSpeed),
    Row::new(10, "Band Pinwheel Value", Kind::ColorSpeed),
    Row::new(11, "Band Spiral Saturation", Kind::ColorSpeed),
    Row::new(12, "Band Spiral Value", Kind::ColorSpeed),
    Row::new(13, "Cycle All", Kind::Speed),
    Row::new(14, "Cycle Left Right", Kind::Speed),
    Row::new(15, "Cycle Up Down", Kind::Speed),
    Row::new(18, "Rainbow Moving Chevron", Kind::Speed),
    Row::new(16, "Cycle Out In", Kind::Speed),
    Row::new(17, "Cycle Out In Dual", Kind::Speed),
    Row::new(19, "Cycle Pinwheel", Kind::Speed),
    Row::new(20, "Cycle Spiral", Kind::Speed),
    Row::new(21, "Dual Beacon", Kind::ColorSpeed),
    Row::new(22, "Rainbow Beacon", Kind::ColorSpeed),
    Row::new(23, "Rainbow Pinwheels", Kind::ColorSpeed),
    Row::new(24, "Raindrops", Kind::Color),
    Row::new(25, "Jellybean Raindrops", Kind::Color),
    Row::new(26, "Hue Breathing", Kind::ColorSpeed),
    Row::new(27, "Hue Pendulum", Kind::ColorSpeed),
    Row::new(28, "Hue Wave", Kind::ColorSpeed),
    Row::new(29, "Typing Heatmap", Kind::Plain),
    Row::new(30, "Digital Rain", Kind::Plain),
    Row::new(31, "Solid Reactive Simple", Kind::ColorSpeed),
    Row::new(32, "Solid Reactive", Kind::ColorSpeed),
    Row::new(33, "Solid Reactive Wide", Kind::ColorSpeed),
    Row::new(34, "Solid Reactive Multi Wide", Kind::ColorSpeed),
    Row::new(35, "Solid Reactive Cross", Kind::ColorSpeed),
    Row::new(36, "Solid Reactive Multi Cross", Kind::ColorSpeed),
    Row::new(37, "Solid Reactive Nexus", Kind::ColorSpeed),
    Row::new(38, "Solid Reactive Multi Nexus", Kind::ColorSpeed),
    Row::new(39, "Rainbow Reactive Splash", Kind::Speed),
    Row::new(40, "Rainbow Reactive Multi Splash", Kind::Speed),
    Row::new(41, "Solid Reactive Splash", Kind::ColorSpeed),
    Row::new(42, "Solid Reactive Multi Splash", Kind::ColorSpeed),
    Row::new(43, "Pixel Rain", Kind::Speed),
    Row::new(44, "Pixel Flow", Kind::Speed),
    Row::new(45, "Pixel Fractal", Kind::ColorSpeed),
    Row::new(1, "Direct", Kind::Direct),
];

fn openrgb_rows(revision: Revision) -> &'static [Row] {
    match revision {
        Revision::Rev9 => REV9_MODES,
        Revision::RevB | Revision::RevC | Revision::RevD => REV_B_MODES,
        Revision::RevE => REV_E_MODES,
    }
}

/// The firmware mode ids of `revision` in the order OpenRGB numbers the
/// enabled ones (the `value` of a mode is its place among the enabled
/// ids, counted from 1).
pub fn openrgb_mode_ids(revision: Revision) -> impl Iterator<Item = u8> {
    openrgb_rows(revision).iter().map(|row| row.id)
}

/// The `value` OpenRGB gives the mode with firmware id `id`, given the
/// enabled ids: its place among them in `revision`'s numbering order.
pub fn openrgb_value(revision: Revision, enabled: &[u8], id: u8) -> Option<u8> {
    let mut value = 1u8;

    for row in openrgb_rows(revision) {
        if !enabled.contains(&row.id) {
            continue;
        }

        if row.id == id {
            return Some(value);
        }

        value = value.wrapping_add(1);
    }

    None
}

/// The modes OpenRGB's `RGBController_QMKOpenRGBRev*` builds for a
/// keyboard with the firmware modes `enabled`: the enabled ones numbered
/// from 1 in the revision's order, with Direct (the last firmware mode
/// from revision B on) shown first.
pub fn openrgb_modes(revision: Revision, enabled: &[u8]) -> Vec<ModeInfo> {
    let mut direct = None;
    let mut modes = Vec::new();
    let mut value = 1u32;

    for row in openrgb_rows(revision) {
        if !enabled.contains(&row.id) {
            continue;
        }

        let mode = ModeInfo::new(row.name, value);
        value += 1;

        let (speed_min, speed_max, speed) = OPENRGB_SPEED;
        let mode = match row.kind {
            Kind::Direct => mode.with_per_led_colors(),
            Kind::Plain => mode,
            Kind::Speed => mode.with_speed(speed_min, speed_max, speed),
            Kind::Color => mode.with_mode_colors(1, 1, &[INITIAL_COLOR]),
            Kind::ColorSpeed => mode
                .with_speed(speed_min, speed_max, speed)
                .with_mode_colors(1, 1, &[INITIAL_COLOR]),
        };

        if row.kind == Kind::Direct {
            direct = Some(mode);
        } else {
            modes.push(mode);
        }
    }

    if let Some(direct) = direct {
        modes.insert(0, direct);
    }

    modes
}

/// `vialrgb_modes`: OpenRGB's name for each VialRGB effect id (the index)
/// and whether it has a speed.
const VIALRGB_EFFECTS: [(&str, bool); 45] = [
    ("Off", false),
    ("Direct", false),
    ("Static", false),
    ("Alphas Mods", true),
    ("Gradient Up Down", true),
    ("Gradient Left Right", true),
    ("Breathing", true),
    ("Band Sat", true),
    ("Band Val", true),
    ("Band Pinwheel Sat", true),
    ("Band Pinwheel Val", true),
    ("Band Spiral Sat", true),
    ("Band Spiral Val", true),
    ("Cycle All", true),
    ("Cycle Left Right", true),
    ("Cycle Up Down", true),
    ("Rainbow Moving Chevron", true),
    ("Cycle Out In", true),
    ("Cycle Out In Dual", true),
    ("Cycle Pinwheel", true),
    ("Cycle Spiral", true),
    ("Dual Beacon", true),
    ("Rainbow Beacon", true),
    ("Rainbow Pinwheels", true),
    ("Raindrops", true),
    ("Jellybean Raindrops", true),
    ("Hue Breathing", true),
    ("Hue Pendulum", true),
    ("Hue Wave", true),
    ("Typing Heatmap", true),
    ("Digital Rain", true),
    ("Solid Reactive Simple", true),
    ("Solid Reactive", true),
    ("Solid Reactive Wide", true),
    ("Solid Reactive Multiwide", true),
    ("Solid Reactive Cross", true),
    ("Solid Reactive Multicross", true),
    ("Solid Reactive Nexus", true),
    ("Solid Reactive Multinexus", true),
    ("Splash", true),
    ("Multisplash", true),
    ("Solid Splash", true),
    ("Solid Multisplash", true),
    ("Pixel Rain", true),
    ("Pixel Fractal", true),
];

/// The modes OpenRGB's `RGBController_QMKVialRGB` builds from the
/// effects the keyboard supports (in the order it lists them): Off has
/// nothing, Direct per-LED colours, every effect from Solid Color on one
/// colour of its own, and a speed where the table has one. The `value` is
/// the VialRGB effect id.
pub fn vialrgb_modes(effects: &[u16]) -> Vec<ModeInfo> {
    let mut modes: Vec<ModeInfo> = Vec::new();

    for &effect in effects {
        let Some(&(name, has_speed)) = VIALRGB_EFFECTS.get(usize::from(effect)) else {
            continue;
        };

        if modes.iter().any(|mode| mode.value == u32::from(effect)) {
            continue;
        }

        let mut mode = ModeInfo::new(name, u32::from(effect));

        if effect == super::vialrgb::EFFECT_DIRECT {
            mode = mode.with_per_led_colors();
        } else if effect >= super::vialrgb::EFFECT_SOLID_COLOR {
            mode = mode.with_mode_colors(1, 1, &[INITIAL_COLOR]);
        }

        if has_speed {
            let (min, max, default) = VIALRGB_SPEED;
            mode = mode.with_speed(min, max, default);
        }

        modes.push(mode);
    }

    modes
}

/// What a Keychron effect offers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum KeychronKind {
    Direct,
    /// One colour of its own.
    Color,
    /// One colour of its own and a speed.
    ColorSpeed,
    /// Random colours, a speed and a brightness.
    RandomSpeedBrightness,
    /// Random colours and a brightness.
    RandomBrightness,
    /// Random colours and a speed.
    RandomSpeed,
}

/// `kc_effects`: name, effect value (0xFFFF for Direct) and what it has.
const KEYCHRON_EFFECTS: [(&str, u32, KeychronKind); 23] = [
    ("Direct", 0xFFFF, KeychronKind::Direct),
    ("Solid Color", 1, KeychronKind::Color),
    ("Breathing", 2, KeychronKind::ColorSpeed),
    ("Band Spiral", 3, KeychronKind::ColorSpeed),
    ("Cycle All", 4, KeychronKind::RandomSpeedBrightness),
    ("Cycle Left Right", 5, KeychronKind::RandomSpeedBrightness),
    ("Cycle Up Down", 6, KeychronKind::RandomSpeedBrightness),
    (
        "Rainbow Moving Chevron",
        7,
        KeychronKind::RandomSpeedBrightness,
    ),
    ("Cycle Out In", 8, KeychronKind::RandomSpeedBrightness),
    ("Cycle Out In Dual", 9, KeychronKind::RandomSpeedBrightness),
    ("Cycle Pinwheel", 10, KeychronKind::RandomSpeedBrightness),
    ("Cycle Spiral", 11, KeychronKind::RandomSpeedBrightness),
    ("Dual Beacon", 12, KeychronKind::RandomSpeedBrightness),
    ("Rainbow Beacon", 13, KeychronKind::RandomSpeedBrightness),
    ("Jellybean Raindrops", 14, KeychronKind::RandomBrightness),
    ("Pixel Rain", 15, KeychronKind::RandomBrightness),
    ("Typing Heatmap", 16, KeychronKind::RandomBrightness),
    ("Digital Rain", 17, KeychronKind::RandomSpeed),
    ("Solid Reactive Simple", 18, KeychronKind::ColorSpeed),
    ("Solid Reactive Multiwide", 19, KeychronKind::ColorSpeed),
    ("Solid Reactive Multinexus", 20, KeychronKind::ColorSpeed),
    ("Splash", 21, KeychronKind::RandomSpeedBrightness),
    ("Solid Splash", 22, KeychronKind::ColorSpeed),
];

/// The modes of `RGBController_QMKKeychron`: a fixed list. Its one colour
/// of its own starts black, as in OpenRGB.
pub fn keychron_modes() -> Vec<ModeInfo> {
    KEYCHRON_EFFECTS
        .iter()
        .map(|&(name, value, kind)| {
            let mode = ModeInfo::new(name, value);
            let (speed_min, speed_max, speed) = KEYCHRON_SPEED;
            let (bright_min, bright_max, bright) = KEYCHRON_BRIGHTNESS;

            match kind {
                KeychronKind::Direct => mode.with_per_led_colors(),
                KeychronKind::Color => mode.with_mode_colors(1, 1, &[Rgb::BLACK]),
                KeychronKind::ColorSpeed => mode
                    .with_speed(speed_min, speed_max, speed)
                    .with_mode_colors(1, 1, &[Rgb::BLACK]),
                KeychronKind::RandomSpeedBrightness => mode
                    .with_speed(speed_min, speed_max, speed)
                    .with_brightness(bright_min, bright_max, bright)
                    .with_random_colors(),
                KeychronKind::RandomBrightness => mode
                    .with_brightness(bright_min, bright_max, bright)
                    .with_random_colors(),
                KeychronKind::RandomSpeed => mode
                    .with_speed(speed_min, speed_max, speed)
                    .with_random_colors(),
            }
        })
        .collect()
}
