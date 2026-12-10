// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS TUF Gaming and ROG keyboards (OpenRGB `AuraTUFKeyboardController`,
//! `RGBController_AuraTUFKeyboard`, `AsusAuraTUFKeyboardLayouts.h`): ROG
//! Azoth, Claymore, Falchion, Strix Flare (II / Animate), Strix Scope
//! (RX, NX, II, II 96), TUF Gaming K1/K3/K3 Gen II/K5/K7.
//!
//! Reports are 65 bytes without report id (byte 0 is 0x00).
//!
//! Detection: the layout query `[0x00, 0x12, 0x12]` (reply bytes 4 and 5
//! give `layout = b4 * 100 + b5`, truncated to 8 bits like OpenRGB's
//! `unsigned char`) for all models except the Claymore, which takes the
//! layout from the USB `bcdDevice` (read from sysfs) and is asked for its
//! numpad position with `[0x00, 0x40, 0x60]` (reply `b5 * 2 + b4`). Both are
//! read-only requests. OpenRGB's firmware version query is not sent.
//! OpenRGB's lookup: `layout % 100` when the model's table has it, else UK
//! (layout 2xx) or US; a model without that fallback layout would end up
//! with no LEDs in OpenRGB and is skipped here.
//!
//! Colours (OpenRGB Direct): `[0x00, 0xC0, 0x81, n, 0x00, (key id, R, G,
//! B) x n]` with up to 15 LEDs per report; the K1 and K5 (no per-key
//! lighting) send key id 0. Every report is preceded by draining pending
//! input and followed by a 20 ms read, as in OpenRGB. The Claymore gets
//! `AllowRemoteControl(1)` and `(3)` (`[0x00, 0x41, type]`) before the
//! colours; OpenRGB sends them when it selects Direct at detection time.
//!
//! Modes (OpenRGB `RGBController_AuraTUFKeyboard`): Direct, Static,
//! Breathing, Spectrum Cycle and Rainbow Wave on every model, plus Reactive,
//! Ripple, Starry Night, Quicksand, Current and Rain Drop on per-key
//! keyboards; the speed range depends on the model. The Claymore has its
//! own ten, all `MODE_FLAG_AUTOMATIC_SAVE`. `DeviceUpdateMode` sends one
//! `UpdateDevice` report `[0x00, 0x51, 0x2C, mode, 0x00, speed, 25 x
//! brightness, colour mode, direction, colours...]` (layouts per model as
//! in OpenRGB: K1 wave, Scope II / Azoth / Scope NX rainbow, ripple and
//! quicksand in two or three reports, Claymore `[0x00, 0x51, 0x2C, 0x00,
//! 0x00, mode, speed, flags + direction, 0xFF, 0xFF, lightness, colours]`
//! preceded by `[0x00, 0x51, 0x91, ...]` for Quicksand). Every report gets
//! the drain and the 20 ms read. The Claymore wraps it in
//! `AllowRemoteControl(1)`, ..., `UpdateMode` `[0x00, 0x51, 0x28, 0x00,
//! 0x00, mode]` and `AllowRemoteControl(0)`. Direct does what the colours
//! do.
//!
//! Never sent: `SaveMode` `[0x00, 0x50, 0x55]`, also not where OpenRGB's
//! Claymore `DeviceUpdateMode` sends it between `UpdateMode` and
//! `AllowRemoteControl(0)`. OpenRGB's `MODE_FLAG_MANUAL_SAVE` on the other
//! models' effects is not ported.

use std::fs;
use std::path::Path;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::tuf_layouts::{self, TufLayout};
use super::{
    detect_nodes, device_info, drain, import_hid, ip, no_such_mode, open, query, write, Entry,
    Transport,
};

const NAME: &str = "asus_aura_usb_tuf_keyboard";

const PACKET_LEN: usize = 65;
const LEDS_PER_PACKET: usize = 15;
const AWAIT_RESPONSE: Duration = Duration::from_millis(20);

const PID_AZOTH_USB: u16 = 0x1A83;
const PID_AZOTH_2_4: u16 = 0x1A85;
const PID_CLAYMORE: u16 = 0x184D;
const PID_FALCHION_WIRED: u16 = 0x193C;
const PID_FALCHION_WIRELESS: u16 = 0x193E;
const PID_STRIX_FLARE: u16 = 0x1875;
const PID_STRIX_FLARE_PNK_LTD: u16 = 0x18CF;
const PID_STRIX_FLARE_COD_BO4: u16 = 0x18AF;
const PID_STRIX_FLARE_II_ANIMATE: u16 = 0x19FC;
const PID_STRIX_FLARE_II: u16 = 0x19FE;
const PID_STRIX_SCOPE: u16 = 0x18F8;
const PID_STRIX_SCOPE_RX: u16 = 0x1951;
const PID_STRIX_SCOPE_RX_EVA_02: u16 = 0x1B12;
const PID_STRIX_SCOPE_NX_USB: u16 = 0x19F6;
const PID_STRIX_SCOPE_NX_2_4: u16 = 0x19F8;
const PID_STRIX_SCOPE_II: u16 = 0x1AB3;
const PID_STRIX_SCOPE_II_RX: u16 = 0x1AB5;
const PID_STRIX_SCOPE_II_96_WIRELESS: u16 = 0x1AAE;
const PID_STRIX_SCOPE_II_96_RX_WIRELESS: u16 = 0x1B78;
const PID_TUF_K1: u16 = 0x1945;
const PID_TUF_K3: u16 = 0x194B;
const PID_TUF_K3_GEN_II: u16 = 0x1B30;
const PID_TUF_K5: u16 = 0x1899;
const PID_TUF_K7: u16 = 0x18AA;
const PID_TUF_K3_GEN_II_MIKU: u16 = 0x1C5E;

// OpenRGB `AURA_KEYBOARD_MODE_*`.
const MODE_STATIC: u32 = 0;
const MODE_BREATHING: u32 = 1;
const MODE_COLOR_CYCLE: u32 = 2;
const MODE_REACTIVE: u32 = 3;
const MODE_WAVE: u32 = 4;
const MODE_RIPPLE: u32 = 5;
const MODE_STARRY_NIGHT: u32 = 6;
const MODE_QUICKSAND: u32 = 7;
const MODE_CURRENT: u32 = 8;
const MODE_RAIN_DROP: u32 = 9;
const MODE_DIRECT: u32 = 15;

const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u32 = 4;
const BRIGHTNESS_DEFAULT: u32 = 4;
const CLAYMORE_SPEED_MIN: u32 = 254;
const CLAYMORE_SPEED_MAX: u32 = 0;

const LAYOUT_UK: u8 = 4;
const LAYOUT_US: u8 = 17;

pub(super) const ENTRIES: [Entry; 25] = [
    ip("ASUS ROG Azoth USB", PID_AZOTH_USB, 1, 0xFF00),
    ip("ASUS ROG Azoth 2.4GHz", PID_AZOTH_2_4, 1, 0xFF00),
    ip("ASUS ROG Claymore", PID_CLAYMORE, 1, 0xFF00),
    ip("ASUS ROG Falchion (Wired)", PID_FALCHION_WIRED, 1, 0xFF00),
    ip(
        "ASUS ROG Falchion (Wireless)",
        PID_FALCHION_WIRELESS,
        1,
        0xFF00,
    ),
    ip("ASUS ROG Strix Flare", PID_STRIX_FLARE, 1, 0xFF00),
    ip(
        "ASUS ROG Strix Flare PNK LTD",
        PID_STRIX_FLARE_PNK_LTD,
        1,
        0xFF00,
    ),
    ip(
        "ASUS ROG Strix Flare CoD Black Ops 4 Edition",
        PID_STRIX_FLARE_COD_BO4,
        1,
        0xFF00,
    ),
    ip(
        "ASUS ROG Strix Flare II Animate",
        PID_STRIX_FLARE_II_ANIMATE,
        1,
        0xFF00,
    ),
    ip("ASUS ROG Strix Flare II", PID_STRIX_FLARE_II, 1, 0xFF00),
    ip("ASUS ROG Strix Scope", PID_STRIX_SCOPE, 1, 0xFF00),
    ip("ASUS ROG Strix Scope RX", PID_STRIX_SCOPE_RX, 1, 0xFF00),
    ip(
        "ASUS ROG Strix Scope RX EVA-02 Edition",
        PID_STRIX_SCOPE_RX_EVA_02,
        1,
        0xFF00,
    ),
    ip(
        "ASUS ROG Strix Scope NX Wireless Deluxe USB",
        PID_STRIX_SCOPE_NX_USB,
        1,
        0xFF00,
    ),
    ip(
        "ASUS ROG Strix Scope NX Wireless Deluxe 2.4GHz",
        PID_STRIX_SCOPE_NX_2_4,
        1,
        0xFF00,
    ),
    ip("ASUS ROG Strix Scope II", PID_STRIX_SCOPE_II, 1, 0xFF00),
    ip(
        "ASUS ROG Strix Scope II RX",
        PID_STRIX_SCOPE_II_RX,
        1,
        0xFF00,
    ),
    ip(
        "ASUS ROG Strix Scope II 96 Wireless USB",
        PID_STRIX_SCOPE_II_96_WIRELESS,
        1,
        0xFF00,
    ),
    ip(
        "ASUS ROG Strix Scope II 96 RX Wireless USB",
        PID_STRIX_SCOPE_II_96_RX_WIRELESS,
        1,
        0xFF00,
    ),
    ip("ASUS TUF Gaming K1", PID_TUF_K1, 2, 0xFF00),
    ip("ASUS TUF Gaming K3", PID_TUF_K3, 1, 0xFF00),
    ip("ASUS TUF Gaming K3 GEN II", PID_TUF_K3_GEN_II, 1, 0xFF00),
    ip("ASUS TUF Gaming K5", PID_TUF_K5, 2, 0xFF00),
    ip("ASUS TUF Gaming K7", PID_TUF_K7, 1, 0xFF00),
    ip(
        "ASUS TUF Gaming K3 GEN II MIKU EDITION",
        PID_TUF_K3_GEN_II_MIKU,
        1,
        0xFF00,
    ),
];

/// OpenRGB `is_per_led_keyboard`.
fn is_per_led(pid: u16) -> bool {
    pid != PID_TUF_K1 && pid != PID_TUF_K5
}

/// The layout table of a model (OpenRGB `SetupZones`). `numpad` is the
/// Claymore's numpad position.
fn layouts(pid: u16, numpad: u8) -> &'static [TufLayout] {
    match pid {
        PID_STRIX_FLARE | PID_STRIX_FLARE_PNK_LTD | PID_STRIX_FLARE_COD_BO4 => {
            tuf_layouts::ROG_STRIX_FLARE
        }
        PID_TUF_K3 | PID_TUF_K7 => tuf_layouts::TUF_K7,
        PID_STRIX_SCOPE
        | PID_STRIX_SCOPE_RX
        | PID_STRIX_SCOPE_RX_EVA_02
        | PID_STRIX_SCOPE_NX_USB
        | PID_STRIX_SCOPE_NX_2_4 => tuf_layouts::ROG_STRIX_SCOPE,
        PID_STRIX_SCOPE_II | PID_STRIX_SCOPE_II_RX => tuf_layouts::ROG_STRIX_SCOPE_II,
        PID_STRIX_SCOPE_II_96_WIRELESS => tuf_layouts::ROG_STRIX_SCOPE_II_96_WIRELESS,
        PID_STRIX_SCOPE_II_96_RX_WIRELESS => tuf_layouts::ROG_STRIX_SCOPE_II_96_RX_WIRELESS,
        PID_STRIX_FLARE_II => tuf_layouts::ROG_STRIX_FLARE_II,
        PID_STRIX_FLARE_II_ANIMATE => tuf_layouts::ROG_STRIX_FLARE_II_ANIMATE,
        PID_AZOTH_USB | PID_AZOTH_2_4 => tuf_layouts::ROG_AZOTH,
        PID_FALCHION_WIRED | PID_FALCHION_WIRELESS => tuf_layouts::FALCHION,
        PID_CLAYMORE => match numpad {
            2 => tuf_layouts::CLAYMORE_NUMPAD_RIGHT,
            3 => tuf_layouts::CLAYMORE_NUMPAD_LEFT,
            _ => tuf_layouts::CLAYMORE_NO_NUMPAD,
        },
        PID_TUF_K1 | PID_TUF_K5 => tuf_layouts::TUF_K1,
        PID_TUF_K3_GEN_II | PID_TUF_K3_GEN_II_MIKU => tuf_layouts::TUF_K3_GAMING_GEN2,
        _ => tuf_layouts::TUF_K7,
    }
}

/// OpenRGB's layout choice for a reported layout number.
fn select_layout(table: &'static [TufLayout], reported: u8) -> Option<&'static TufLayout> {
    let find = |id: u8| table.iter().find(|layout| layout.id == id);

    find(reported % 100).or_else(|| {
        let fallback = if reported / 100 == 2 {
            LAYOUT_UK
        } else {
            LAYOUT_US
        };
        find(fallback)
    })
}

/// The Claymore layout from the USB release number (OpenRGB `GetLayout`).
fn claymore_layout(release: u16) -> u8 {
    match release >> 12 {
        2 => 204,
        3 => 221,
        _ => 117,
    }
}

/// OpenRGB's `AURA_KEYBOARD_SPEED_MIN`, `_MAX` and `_DEFAULT` per model.
fn speed_range(pid: u16) -> (u32, u32, u32) {
    match pid {
        PID_TUF_K1 => (0, 2, 1),
        PID_AZOTH_USB
        | PID_AZOTH_2_4
        | PID_FALCHION_WIRED
        | PID_FALCHION_WIRELESS
        | PID_STRIX_FLARE_II
        | PID_STRIX_FLARE_II_ANIMATE
        | PID_STRIX_SCOPE_RX
        | PID_STRIX_SCOPE_RX_EVA_02
        | PID_STRIX_SCOPE
        | PID_STRIX_SCOPE_NX_2_4
        | PID_STRIX_SCOPE_NX_USB
        | PID_STRIX_SCOPE_II
        | PID_STRIX_SCOPE_II_RX
        | PID_STRIX_SCOPE_II_96_WIRELESS
        | PID_STRIX_SCOPE_II_96_RX_WIRELESS
        | PID_TUF_K5 => (255, 0, 30),
        // Strix Flare (all three), K3, K7, K3 Gen II (MIKU) and the rest.
        _ => (15, 0, 8),
    }
}

/// The modes of `RGBController_AuraTUFKeyboard` for every model but the
/// Claymore.
fn keyboard_modes(pid: u16) -> Vec<ModeInfo> {
    let per_led = is_per_led(pid);
    let (min, max, default) = speed_range(pid);
    let black = |count: usize| vec![Rgb::BLACK; count];
    let brightness =
        |mode: ModeInfo| mode.with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_DEFAULT);
    let effect = |name: &str, value: u32| {
        brightness(ModeInfo::new(name, value).with_speed(min, max, default))
    };
    // Per-key effects with their own or random colours.
    let colored = |name: &str, value: u32, colors_max: usize, defaults: usize| {
        effect(name, value)
            .with_mode_colors(1, colors_max, &black(defaults))
            .with_random_colors()
    };

    let mut breathing = effect("Breathing", MODE_BREATHING).with_mode_colors(1, 2, &black(1));
    if per_led {
        breathing = breathing.with_random_colors();
    }

    let mut wave_directions = ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_HV;
    if per_led {
        wave_directions |= ModeFlags::DIRECTION_UD;
    }
    let (wave_min, wave_max) = if per_led { (1, 7) } else { (5, 5) };

    let mut modes = vec![
        ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors(),
        brightness(ModeInfo::new("Static", MODE_STATIC).with_mode_colors(1, 1, &black(1))),
        breathing,
        effect("Spectrum Cycle", MODE_COLOR_CYCLE),
        effect("Rainbow Wave", MODE_WAVE)
            .with_mode_colors(wave_min, wave_max, &black(wave_max))
            .with_directions(wave_directions, Direction::Left),
    ];

    if per_led {
        modes.extend([
            colored("Reactive", MODE_REACTIVE, 2, 1),
            colored("Ripple", MODE_RIPPLE, 8, 7),
            colored("Starry Night", MODE_STARRY_NIGHT, 3, 1),
            effect("Quicksand", MODE_QUICKSAND)
                .with_mode_colors(6, 6, &black(6))
                .with_random_colors()
                .with_directions(ModeFlags::DIRECTION_UD, Direction::Down),
            colored("Current", MODE_CURRENT, 3, 1),
            colored("Rain Drop", MODE_RAIN_DROP, 3, 1),
        ]);
    }

    modes
}

/// The modes of the Claymore (`RGBController_AuraTUFKeyboard`, Claymore
/// branch). The firmware stores every effect change.
fn claymore_modes() -> Vec<ModeInfo> {
    let black = |count: usize| vec![Rgb::BLACK; count];
    let effect = |name: &str, value: u32, speed: u32| {
        ModeInfo::new(name, value)
            .with_speed(CLAYMORE_SPEED_MIN, CLAYMORE_SPEED_MAX, speed)
            .with_flags(ModeFlags::AUTOMATIC_SAVE)
    };
    let waves = ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD;

    vec![
        ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors(),
        ModeInfo::new("Static", MODE_STATIC)
            .with_mode_colors(1, 1, &black(1))
            .with_flags(ModeFlags::AUTOMATIC_SAVE),
        effect("Breathing", MODE_BREATHING, 107).with_mode_colors(1, 2, &black(2)),
        effect("Spectrum Cycle", MODE_COLOR_CYCLE, 121),
        effect("Reactive", MODE_REACTIVE, 56)
            .with_mode_colors(1, 2, &black(2))
            .with_random_colors(),
        effect("Rainbow Wave", MODE_WAVE, 50).with_directions(waves, Direction::Left),
        effect("Color Wave", MODE_WAVE, 50)
            .with_mode_colors(1, 2, &black(2))
            .with_directions(waves, Direction::Left),
        effect("Ripple", MODE_RIPPLE, 108)
            .with_mode_colors(1, 2, &black(2))
            .with_random_colors(),
        effect("Starry Night", MODE_STARRY_NIGHT, 54)
            .with_mode_colors(1, 2, &black(2))
            .with_random_colors(),
        // OpenRGB sets the direction to Down without offering directions.
        effect("Quicksand", MODE_QUICKSAND, 103)
            .with_mode_colors(6, 6, &black(6))
            .with_random_colors()
            .with_directions(ModeFlags::NONE, Direction::Down),
    ]
}

/// The arguments of OpenRGB's `UpdateDevice`.
struct Update<'a> {
    mode: u8,
    colors: &'a [Rgb],
    direction: u8,
    color_mode: u8,
    speed: u8,
    brightness: u8,
}

/// OpenRGB's `direction_map[0]` (Left, Right, Up, Down, Horizontal,
/// Vertical) and `direction_map[1]` (Claymore).
fn keyboard_direction(direction: Direction, claymore: bool) -> u8 {
    let index = direction.openrgb_value() as usize;
    let map: [u8; 6] = if claymore {
        [0, 4, 6, 2, 0xFF, 0xFF]
    } else {
        [4, 0, 6, 2, 8, 1]
    };
    map.get(index).copied().unwrap_or(0)
}

/// The colour mode and direction bytes of `DeviceUpdateMode`.
fn mode_bytes(mode: u32, settings: &ModeSettings, per_led: bool, claymore: bool) -> (u8, u8) {
    let random = settings.color_mode == ColorMode::Random;
    let mut color_mode = 0;
    let mut direction = 0;

    if !claymore {
        if matches!(
            mode,
            MODE_BREATHING | MODE_REACTIVE | MODE_STARRY_NIGHT | MODE_CURRENT | MODE_RAIN_DROP
        ) {
            let colors = &settings.colors;
            if !per_led && colors.len() > 1 {
                color_mode = 1;
            } else {
                let second_is_black = colors.len() > 1 && colors[1] == Rgb::BLACK;
                if settings.color_mode == ColorMode::ModeSpecific && !second_is_black {
                    color_mode = 16;
                }
            }
        }

        if random {
            color_mode = 1;
        }

        if mode == MODE_WAVE || mode == MODE_QUICKSAND {
            direction = keyboard_direction(settings.direction, false);
        }
    } else {
        if random {
            color_mode = 1;
        }

        if mode == MODE_WAVE {
            if settings.color_mode == ColorMode::ModeSpecific {
                color_mode = 2;
            }
            direction = keyboard_direction(settings.direction, true);
        }
    }

    (color_mode, direction)
}

/// OpenRGB's wave/ripple colour stop: `100 / count * (index + 1)` in
/// `float`, truncated.
fn stop(count: usize, index: usize) -> u8 {
    (100.0f32 / count as f32 * (index + 1) as f32) as u8
}

/// `UpdateDevice` for the Azoth, Scope NX and Scope II family.
fn scope_ii_family(pid: u16) -> bool {
    matches!(
        pid,
        PID_AZOTH_USB
            | PID_AZOTH_2_4
            | PID_STRIX_SCOPE_NX_USB
            | PID_STRIX_SCOPE_NX_2_4
            | PID_STRIX_SCOPE_II
            | PID_STRIX_SCOPE_II_RX
            | PID_STRIX_SCOPE_II_96_WIRELESS
            | PID_STRIX_SCOPE_II_96_RX_WIRELESS
    )
}

/// Every report of OpenRGB `UpdateDevice`, in order.
fn update_packets(pid: u16, update: &Update) -> Vec<[u8; PACKET_LEN]> {
    let Update {
        mode,
        colors,
        direction,
        color_mode,
        speed,
        brightness,
    } = *update;
    let color = |index: usize| colors.get(index).copied().unwrap_or(Rgb::BLACK);
    let put = |packet: &mut [u8; PACKET_LEN], at: usize, color: Rgb| {
        packet[at] = color.r;
        packet[at + 1] = color.g;
        packet[at + 2] = color.b;
    };
    let header = |sub: u8| {
        let mut packet = request(0x51, 0x2C);
        packet[3] = mode;
        packet[4] = sub;
        packet[5] = speed;
        packet[6] = brightness;
        packet[7] = color_mode;
        packet[8] = direction;
        packet
    };

    // UpdateK1Wave
    if pid == PID_TUF_K1 && u32::from(mode) == MODE_WAVE {
        let mut first = request(0x51, 0x2C);
        first[3] = 0x03;
        first[5] = speed;
        first[6] = brightness;
        first[8] = direction;
        first[10] = 5;
        put(&mut first, 11, color(4));

        let mut second = first;
        for index in 0..4 {
            second[10 + index * 4] = index as u8 + 1;
            put(&mut second, 11 + index * 4, color(index));
        }

        return vec![first, second];
    }

    if scope_ii_family(pid) {
        let count = colors.len();

        // UpdateScopeIIRainbowRipple
        if u32::from(mode) == MODE_WAVE || u32::from(mode) == MODE_RIPPLE {
            let mut first = header(0x02);
            first[9] = 0x02;
            first[10] = count as u8;
            for index in 0..2.min(count) {
                first[11 + index * 4] = stop(count, index);
                put(&mut first, 12 + index * 4, colors[index]);
            }

            let mut second = request(0x51, 0x2C);
            second[3] = mode;
            second[4] = 0x01;
            for index in 0..4 {
                if index + 2 < count {
                    second[5 + index * 4] = stop(count, index + 2);
                    put(&mut second, 6 + index * 4, colors[index + 2]);
                }
            }

            let mut third = request(0x51, 0x2C);
            third[3] = mode;
            third[4] = 0x00;
            if count > 6 {
                third[5] = stop(count, 6);
                put(&mut third, 6, colors[6]);
            }

            return vec![first, second, third];
        }

        // UpdateScopeIIQuicksand
        if u32::from(mode) == MODE_QUICKSAND {
            let mut first = header(0x01);
            first[3] = 0x07;
            first[9] = 0x02;
            for index in 0..3 {
                put(&mut first, 10 + index * 3, color(index));
            }

            let mut second = request(0x51, 0x2C);
            second[3] = 0x07;
            second[4] = 0x00;
            for index in 0..3 {
                put(&mut second, 5 + index * 3, color(index + 3));
            }

            return vec![first, second];
        }
    }

    let mut packets = Vec::new();
    let mut packet = request(0x51, 0x2C);

    if pid != PID_CLAYMORE {
        packet = header(0x00);

        if is_per_led(pid) {
            packet[9] = 0x02;
            if u32::from(mode) == MODE_WAVE || u32::from(mode) == MODE_RIPPLE {
                packet[10] = colors.len() as u8;
                for (index, &color) in colors.iter().enumerate() {
                    if color != Rgb::BLACK {
                        packet[11 + index * 4] = stop(colors.len(), index);
                        put(&mut packet, 12 + index * 4, color);
                    }
                }
            } else {
                for (index, &color) in colors.iter().enumerate() {
                    if color != Rgb::BLACK {
                        put(&mut packet, 10 + index * 3, color);
                    }
                }
            }
        } else if u32::from(mode) == MODE_WAVE {
            packet[9] = 0x05;
            for index in 0..5 {
                packet[10 + index * 4] = index as u8 + 1;
                put(&mut packet, 11 + index * 4, color(index));
            }
        } else {
            for (index, &color) in colors.iter().enumerate() {
                if color != Rgb::BLACK {
                    put(&mut packet, 9 + index * 3, color);
                }
            }
        }
    } else {
        let random = color_mode == 1;
        let pattern = color_mode == 2;
        packet[3] = 0x00;
        packet[4] = 0x00;
        packet[5] = mode;
        packet[6] = speed;
        packet[7] = (u8::from(random) * 128)
            .wrapping_add(u8::from(pattern) * 32)
            .wrapping_add(direction);
        packet[8] = 0xFF;
        packet[9] = 0xFF;
        packet[10] = if mode == 2 { 0x80 } else { 0xFF };

        if u32::from(mode) == MODE_QUICKSAND {
            // UpdateQuicksandColors, sent before the effect.
            let mut colors_packet = request(0x51, 0x91);
            for index in 0..6 {
                let color = color(index);
                if color != Rgb::BLACK {
                    put(&mut colors_packet, 5 + index * 3, color);
                }
            }
            packets.push(colors_packet);
        } else {
            if u32::from(mode) == MODE_WAVE && color_mode == 0 {
                packet[11..14].copy_from_slice(&[0xFF; 3]);
            }
            for (index, &color) in colors.iter().enumerate() {
                if color != Rgb::BLACK {
                    put(&mut packet, 11 + index * 3, color);
                }
            }
        }

        for index in 1..5 {
            packet[5 + index * 12] = 0xFF;
        }
    }

    packets.push(packet);
    packets
}

fn request(command: u8, argument: u8) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[1] = command;
    packet[2] = argument;
    packet
}

/// OpenRGB `AllowRemoteControl(type)`.
fn remote_control_packet(kind: u8) -> [u8; PACKET_LEN] {
    request(0x41, kind)
}

/// OpenRGB `UpdateLeds`.
fn led_packets(ids: &[u8], colors: &[Rgb], per_led: bool) -> Vec<[u8; PACKET_LEN]> {
    ids.chunks(LEDS_PER_PACKET)
        .zip(colors.chunks(LEDS_PER_PACKET))
        .map(|(ids, colors)| {
            let mut packet = request(0xC0, 0x81);
            packet[3] = ids.len() as u8;
            packet[4] = 0x00;

            for (index, (&id, color)) in ids.iter().zip(colors).enumerate() {
                packet[5 + index * 4] = if per_led { id } else { 0x00 };
                packet[6 + index * 4] = color.r;
                packet[7 + index * 4] = color.g;
                packet[8 + index * 4] = color.b;
            }

            packet
        })
        .collect()
}

/// The USB `bcdDevice` above a hidraw node in sysfs (hidapi
/// `release_number`), 0 when not found.
fn release_number(node: &HidDeviceInfo) -> u16 {
    let Ok(start) = fs::canonicalize(&node.sysfs_path) else {
        return 0;
    };

    start
        .ancestors()
        .take(6)
        .map(|dir: &Path| dir.join("bcdDevice"))
        .find_map(|path| fs::read_to_string(path).ok())
        .and_then(|text| u16::from_str_radix(text.trim(), 16).ok())
        .unwrap_or(0)
}

struct TufKeyboard<T: Transport> {
    info: DeviceInfo,
    io: T,
    ids: Vec<u8>,
    pid: u16,
    per_led: bool,
    claymore: bool,
}

impl<T: Transport> TufKeyboard<T> {
    /// ClearResponses, write, AwaitResponse(20).
    fn send(&mut self, packet: &[u8]) -> Result<(), Error> {
        drain(&mut self.io);
        write(&mut self.io, packet, "ASUS keyboard: write")?;
        let mut answer = [0u8; PACKET_LEN];
        let _ = self.io.read_timeout(&mut answer, AWAIT_RESPONSE);
        Ok(())
    }
}

impl<T: Transport> Device for TufKeyboard<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() < self.ids.len() {
            return Err(Error::protocol(format!(
                "{}: too few colours",
                self.info.name
            )));
        }

        if self.claymore {
            self.send(&remote_control_packet(1))?;
            self.send(&remote_control_packet(3))?;
        }

        for packet in led_packets(&self.ids, colors, self.per_led) {
            self.send(&packet)?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        if self.claymore {
            claymore_modes()
        } else {
            keyboard_modes(self.pid)
        }
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = self
            .modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| no_such_mode(index))?;

        if mode.value == MODE_DIRECT {
            // AllowRemoteControl(1) and (3) on the Claymore, then the LEDs.
            return self.set_colors(colors);
        }

        let (color_mode, direction) = mode_bytes(mode.value, settings, self.per_led, self.claymore);
        let brightness = if self.claymore {
            0
        } else {
            (settings.brightness * 25) as u8
        };
        let update = Update {
            mode: mode.value as u8,
            colors: &settings.colors,
            direction,
            color_mode,
            speed: settings.speed as u8,
            brightness,
        };

        if self.claymore {
            self.send(&remote_control_packet(1))?;
        }

        for packet in update_packets(self.pid, &update) {
            self.send(&packet)?;
        }

        if self.claymore {
            // UpdateMode; OpenRGB's SaveMode that follows is not sent.
            let mut packet = request(0x51, 0x28);
            packet[5] = mode.value as u8;
            self.send(&packet)?;
            self.send(&remote_control_packet(0))?;
        }

        Ok(())
    }
}

fn build<T: Transport>(
    io: T,
    node: &HidDeviceInfo,
    id: String,
    name: &str,
    pid: u16,
    layout: &TufLayout,
) -> TufKeyboard<T> {
    let zones = vec![ZoneInfo::fixed("Keyboard", layout.leds.len())];

    TufKeyboard {
        info: device_info(node, id, name, DeviceKind::Keyboard, NAME, zones),
        io,
        ids: layout.leds.iter().map(|&(_, id)| id).collect(),
        pid,
        per_led: is_per_led(pid),
        claymore: pid == PID_CLAYMORE,
    }
}

/// Asks the keyboard which layout it has.
fn probe_layout(
    io: &mut dyn Transport,
    node: &HidDeviceInfo,
) -> Result<&'static TufLayout, String> {
    let pid = node.product_id;
    let (reported, numpad) = if pid == PID_CLAYMORE {
        drain(io);
        let answer = query(io, &request(0x40, 0x60))
            .map_err(|err| err.to_string())?
            .ok_or("no answer to the numpad request")?;
        let numpad = answer[5].wrapping_mul(2).wrapping_add(answer[4]);
        (claymore_layout(release_number(node)), numpad)
    } else {
        drain(io);
        let answer = query(io, &request(0x12, 0x12))
            .map_err(|err| err.to_string())?
            .ok_or("no answer to the layout request")?;
        let layout = u16::from(answer[4]) * 100 + u16::from(answer[5]);
        (layout as u8, 0)
    };

    select_layout(layouts(pid, numpad), reported)
        .ok_or_else(|| format!("no LED layout for layout {reported}"))
}

struct AsusAuraTufKeyboard;

impl Driver for AsusAuraTufKeyboard {
    fn name(&self) -> &'static str {
        NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_nodes(ctx, &ENTRIES, |ctx, node, entry, id| {
            let mut io = open(ctx, node)?;

            match probe_layout(&mut io, node) {
                Ok(layout) => {
                    Some(
                        Box::new(build(io, node, id, entry.name, node.product_id, layout))
                            as Box<dyn Device>,
                    )
                }
                Err(message) => {
                    ctx.log(format!("{}: {message}", node.path.display()));
                    None
                }
            }
        })
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, &ENTRIES)
    }
}

pub(super) fn driver() -> Box<dyn Driver> {
    Box::new(AsusAuraTufKeyboard)
}

#[cfg(test)]
mod tests {
    use super::super::testing::{hid_info, Recorder};
    use super::*;
    use crate::mode::{check_modes, find_mode, ModeChoice};

    #[test]
    fn every_layout_has_unique_ids() {
        let tables = [
            tuf_layouts::TUF_K7,
            tuf_layouts::ROG_AZOTH,
            tuf_layouts::ROG_STRIX_SCOPE,
            tuf_layouts::ROG_STRIX_SCOPE_II,
            tuf_layouts::ROG_STRIX_SCOPE_II_96_RX_WIRELESS,
            tuf_layouts::ROG_STRIX_SCOPE_II_96_WIRELESS,
            tuf_layouts::ROG_STRIX_FLARE,
            tuf_layouts::ROG_STRIX_FLARE_II,
            tuf_layouts::ROG_STRIX_FLARE_II_ANIMATE,
            tuf_layouts::FALCHION,
            tuf_layouts::CLAYMORE_NO_NUMPAD,
            tuf_layouts::CLAYMORE_NUMPAD_RIGHT,
            tuf_layouts::CLAYMORE_NUMPAD_LEFT,
            tuf_layouts::TUF_K1,
            tuf_layouts::TUF_K3_GAMING_GEN2,
        ];

        for table in tables {
            assert!(!table.is_empty());

            for layout in table {
                let mut ids: Vec<u8> = layout.leds.iter().map(|&(_, id)| id).collect();
                ids.sort_unstable();
                ids.dedup();
                assert_eq!(ids.len(), layout.leds.len(), "layout {}", layout.id);
            }
        }

        assert_eq!(
            select_layout(tuf_layouts::TUF_K7, 117).unwrap().leds.len(),
            104
        );
        assert_eq!(
            select_layout(tuf_layouts::TUF_K7, 204).unwrap().leds.len(),
            105
        );
        assert_eq!(tuf_layouts::TUF_K1[0].leds.len(), 5);
    }

    #[test]
    fn layout_fallback_follows_openrgb() {
        let table = tuf_layouts::TUF_K7;
        // Unknown layout 2xx falls back to UK, anything else to US.
        assert_eq!(select_layout(table, 250).unwrap().id, LAYOUT_UK);
        assert_eq!(select_layout(table, 99).unwrap().id, LAYOUT_US);
        assert_eq!(select_layout(table, 117).unwrap().id, LAYOUT_US);
        // The K3 Gen II table only has US.
        assert_eq!(
            select_layout(tuf_layouts::TUF_K3_GAMING_GEN2, 204).map(|l| l.id),
            None
        );
        assert_eq!(claymore_layout(0x2100), 204);
        assert_eq!(claymore_layout(0x0100), 117);
    }

    #[test]
    fn probe_reads_the_layout() {
        let mut answer = vec![0u8; 65];
        answer[4] = 1;
        answer[5] = 4;
        let mut io = Recorder::with_replies(vec![answer]);
        let node = hid_info(PID_TUF_K7, Some(1), &[(0xFF00, 1)]);

        let layout = probe_layout(&mut io, &node).unwrap();
        assert_eq!(layout.id, LAYOUT_UK);
        assert_eq!(io.writes()[0][..3], [0x00, 0x12, 0x12]);

        let mut silent = Recorder::default();
        assert!(probe_layout(&mut silent, &node).is_err());
    }

    #[test]
    fn colour_packets() {
        let ids: Vec<u8> = (0..17).collect();
        let colors = vec![Rgb::new(9, 8, 7); 17];
        let packets = led_packets(&ids, &colors, true);

        assert_eq!(packets.len(), 2);
        assert_eq!(packets[0][..9], [0x00, 0xC0, 0x81, 15, 0x00, 0, 9, 8, 7]);
        assert_eq!(
            packets[1][..13],
            [0x00, 0xC0, 0x81, 2, 0x00, 15, 9, 8, 7, 16, 9, 8, 7]
        );

        let k1 = led_packets(&[0, 1, 2, 3, 4], &colors[..5], false);
        assert_eq!(k1[0][5..13], [0, 9, 8, 7, 0, 9, 8, 7]);
    }

    const ALL_PIDS: [u16; 25] = [
        PID_AZOTH_USB,
        PID_AZOTH_2_4,
        PID_CLAYMORE,
        PID_FALCHION_WIRED,
        PID_FALCHION_WIRELESS,
        PID_STRIX_FLARE,
        PID_STRIX_FLARE_PNK_LTD,
        PID_STRIX_FLARE_COD_BO4,
        PID_STRIX_FLARE_II_ANIMATE,
        PID_STRIX_FLARE_II,
        PID_STRIX_SCOPE,
        PID_STRIX_SCOPE_RX,
        PID_STRIX_SCOPE_RX_EVA_02,
        PID_STRIX_SCOPE_NX_USB,
        PID_STRIX_SCOPE_NX_2_4,
        PID_STRIX_SCOPE_II,
        PID_STRIX_SCOPE_II_RX,
        PID_STRIX_SCOPE_II_96_WIRELESS,
        PID_STRIX_SCOPE_II_96_RX_WIRELESS,
        PID_TUF_K1,
        PID_TUF_K3,
        PID_TUF_K3_GEN_II,
        PID_TUF_K5,
        PID_TUF_K7,
        PID_TUF_K3_GEN_II_MIKU,
    ];

    #[test]
    fn every_mode_list_is_consistent() {
        for pid in ALL_PIDS {
            let modes = if pid == PID_CLAYMORE {
                claymore_modes()
            } else {
                keyboard_modes(pid)
            };
            let problems = check_modes(&modes);
            // The Claymore's "Rainbow Wave" and "Color Wave" share value 4,
            // which check_modes does not look at.
            assert!(problems.is_empty(), "{pid:04x}: {problems:?}");
        }

        assert_eq!(keyboard_modes(PID_TUF_K7).len(), 11);
        assert_eq!(keyboard_modes(PID_TUF_K1).len(), 5);
        assert_eq!(claymore_modes().len(), 10);
        assert!(claymore_modes()[1..]
            .iter()
            .all(ModeInfo::saves_automatically));
        assert!(!keyboard_modes(PID_TUF_K7)
            .iter()
            .any(ModeInfo::saves_automatically));

        let k1 = keyboard_modes(PID_TUF_K1);
        assert_eq!(
            (k1[2].speed_min, k1[2].speed_max, k1[2].defaults.speed),
            (0, 2, 1)
        );
        assert!(!k1[2].has(ModeFlags::RANDOM_COLOR));
        assert_eq!(k1[4].colors_min, 5);
        let scope = keyboard_modes(PID_STRIX_SCOPE_II);
        assert_eq!(scope[2].defaults.speed, 30);
        assert_eq!(scope[6].defaults.colors.len(), 7);
        assert_eq!(claymore_modes()[9].defaults.direction, Direction::Down);
    }

    fn keyboard(pid: u16) -> (Recorder, TufKeyboard<Recorder>) {
        let io = Recorder::default();
        let node = hid_info(pid, Some(1), &[(0xFF00, 1)]);
        let table = layouts(pid, 0);
        let device = build(io.clone(), &node, "id".into(), "kb", pid, &table[0]);
        (io, device)
    }

    fn set(device: &mut TufKeyboard<Recorder>, name: &str, choice: ModeChoice) {
        let modes = device.modes();
        let index = find_mode(&modes, name).unwrap();
        let leds = vec![Rgb::WHITE; device.info().led_count()];
        device
            .set_mode(index, &modes[index].settings(&choice), &leds)
            .unwrap();
    }

    #[test]
    fn per_key_effects() {
        let red = Rgb::new(255, 0, 0);
        let blue = Rgb::new(0, 0, 255);
        let (io, mut device) = keyboard(PID_TUF_K7);

        // Breathing, one colour: colour mode 16, brightness 4 * 25.
        set(
            &mut device,
            "Breathing",
            ModeChoice {
                speed: Some(3),
                colors: Some(vec![red]),
                ..ModeChoice::default()
            },
        );
        // Starry Night, random colours.
        set(
            &mut device,
            "Starry Night",
            ModeChoice {
                color_mode: Some(ColorMode::Random),
                ..ModeChoice::default()
            },
        );
        // Rainbow Wave up with a black and a blue stop.
        set(
            &mut device,
            "Rainbow Wave",
            ModeChoice {
                brightness: Some(2),
                direction: Some(Direction::Up),
                colors: Some(vec![Rgb::BLACK, blue, red]),
                ..ModeChoice::default()
            },
        );

        let writes = io.writes();
        assert_eq!(writes.len(), 3);
        assert_eq!(
            writes[0][..13],
            [0x00, 0x51, 0x2C, 1, 0, 3, 100, 16, 0, 0x02, 255, 0, 0]
        );
        assert_eq!(writes[1][3..10], [6, 0, 8, 100, 1, 0, 0x02]);
        assert_eq!(
            writes[2][..23],
            [
                0x00, 0x51, 0x2C, 4, 0, 8, 50, 0, 6, 0x02, 3, 0, 0, 0, 0, 66, 0, 0, 255, 100, 255,
                0, 0
            ]
        );
    }

    #[test]
    fn k1_and_scope_ii_layouts() {
        let (io, mut device) = keyboard(PID_TUF_K1);
        let colors: Vec<Rgb> = (1..=5).map(|i| Rgb::new(i, i, i)).collect();
        set(
            &mut device,
            "Rainbow Wave",
            ModeChoice {
                direction: Some(Direction::Right),
                colors: Some(colors.clone()),
                ..ModeChoice::default()
            },
        );
        // Non-per-key Breathing with two colours: colour mode 1, colours at 9.
        set(
            &mut device,
            "Breathing",
            ModeChoice {
                colors: Some(vec![Rgb::new(7, 7, 7), Rgb::new(8, 8, 8)]),
                ..ModeChoice::default()
            },
        );
        let writes = io.writes();
        assert_eq!(writes.len(), 3);
        assert_eq!(
            writes[0][..14],
            [0x00, 0x51, 0x2C, 3, 0, 1, 100, 0, 0, 0, 5, 5, 5, 5]
        );
        assert_eq!(writes[1][10..18], [1, 1, 1, 1, 2, 2, 2, 2]);
        assert_eq!(writes[1][22..26], [4, 4, 4, 4]);
        assert_eq!(writes[2][3..15], [1, 0, 1, 100, 1, 0, 7, 7, 7, 8, 8, 8]);

        let (io, mut device) = keyboard(PID_STRIX_SCOPE_II);
        let colors: Vec<Rgb> = (1..=7).map(|i| Rgb::new(i, 0, 0)).collect();
        set(
            &mut device,
            "Ripple",
            ModeChoice {
                colors: Some(colors),
                ..ModeChoice::default()
            },
        );
        let writes = io.writes();
        assert_eq!(writes.len(), 3);
        assert_eq!(
            writes[0][..19],
            [0x00, 0x51, 0x2C, 5, 0x02, 30, 100, 0, 0, 0x02, 7, 14, 1, 0, 0, 28, 2, 0, 0]
        );
        assert_eq!(writes[1][3..9], [5, 0x01, 42, 3, 0, 0]);
        assert_eq!(writes[1][17..21], [85, 6, 0, 0]);
        assert_eq!(writes[2][3..9], [5, 0x00, 100, 7, 0, 0]);
    }

    #[test]
    fn claymore_effects_skip_the_save() {
        let (io, mut device) = keyboard(PID_CLAYMORE);
        set(
            &mut device,
            "Color Wave",
            ModeChoice {
                direction: Some(Direction::Right),
                colors: Some(vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]),
                ..ModeChoice::default()
            },
        );
        let writes = io.writes();
        assert_eq!(writes.len(), 4);
        assert_eq!(writes[0][..3], [0x00, 0x41, 0x01]);
        assert_eq!(
            writes[1][..17],
            [
                0x00,
                0x51,
                0x2C,
                0,
                0,
                4,
                50,
                32 + 4,
                0xFF,
                0xFF,
                0xFF,
                1,
                2,
                3,
                4,
                5,
                6
            ]
        );
        assert_eq!(
            [writes[1][17], writes[1][29], writes[1][41], writes[1][53]],
            [0xFF; 4]
        );
        assert_eq!(writes[2][..6], [0x00, 0x51, 0x28, 0, 0, 4]);
        assert_eq!(writes[3][..3], [0x00, 0x41, 0x00]);
        assert!(writes.iter().all(|packet| packet[1] != 0x50));

        // Quicksand, random: the colour report comes first.
        let (io, mut device) = keyboard(PID_CLAYMORE);
        set(
            &mut device,
            "Quicksand",
            ModeChoice {
                color_mode: Some(ColorMode::Random),
                ..ModeChoice::default()
            },
        );
        let writes = io.writes();
        assert_eq!(writes.len(), 5);
        assert_eq!(writes[1][..3], [0x00, 0x51, 0x91]);
        assert_eq!(writes[2][5..11], [7, 103, 128, 0xFF, 0xFF, 0xFF]);
    }

    #[test]
    fn claymore_takes_remote_control_first() {
        let io = Recorder::default();
        let node = hid_info(PID_CLAYMORE, Some(1), &[(0xFF00, 1)]);
        let layout = &tuf_layouts::CLAYMORE_NO_NUMPAD[0];
        let mut device = build(
            io.clone(),
            &node,
            "id".into(),
            "ASUS ROG Claymore",
            PID_CLAYMORE,
            layout,
        );

        device
            .set_colors(&vec![Rgb::WHITE; device.info().led_count()])
            .unwrap();
        let writes = io.writes();
        assert_eq!(writes[0][..3], [0x00, 0x41, 0x01]);
        assert_eq!(writes[1][..3], [0x00, 0x41, 0x03]);
        assert_eq!(writes[2][..3], [0x00, 0xC0, 0x81]);
        assert!(writes.iter().all(|packet| packet[1] != 0x50));
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // The colour path keeps no state: every call sends the LED frames
        // (on the Claymore after AllowRemoteControl(1) and (3), which
        // follows the effect's AllowRemoteControl(0)).
        for (pid, name) in [
            (PID_TUF_K7, "Breathing"),
            (PID_TUF_K1, "Rainbow Wave"),
            (PID_STRIX_SCOPE_II, "Ripple"),
            (PID_CLAYMORE, "Color Wave"),
        ] {
            let (fresh_io, mut fresh) = keyboard(pid);
            let leds = vec![Rgb::new(1, 2, 3); fresh.info().led_count()];
            fresh.set_colors(&leds).unwrap();

            let (io, mut device) = keyboard(pid);
            set(&mut device, name, ModeChoice::default());
            let after_mode = io.writes().len();
            device.set_colors(&leds).unwrap();
            assert_eq!(io.writes()[after_mode..], fresh_io.writes(), "{name}");
        }
    }
}
