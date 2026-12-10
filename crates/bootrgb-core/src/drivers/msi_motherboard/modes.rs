// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Lighting mode lists of the MSI Mystic Light controllers, as the
//! `SetupModes()` of OpenRGB release 1.1 `RGBController_MSIMotherboard112`,
//! `_162`, `_185` and `_761` push them.
//!
//! OpenRGB marks every effect `MODE_FLAG_MANUAL_SAVE` ("Save to device"
//! sets the packet's save flag); that flag has no counterpart here and the
//! save flag is always sent as 0. No mode has `MODE_FLAG_AUTOMATIC_SAVE`.

use crate::mode::ModeInfo;

use super::protocol::{
    MODE_BLINK, MODE_BREATHING, MODE_CLOCK, MODE_COLOR_PULSE, MODE_COLOR_RING,
    MODE_COLOR_RING_DOUBLE_FLASHING, MODE_COLOR_SHIFT, MODE_COLOR_WAVE, MODE_DIRECT_DUMMY,
    MODE_DOUBLE_FLASHING, MODE_DOUBLE_METEOR, MODE_ENERGY, MODE_FIRE, MODE_FLASHING,
    MODE_LIGHTNING, MODE_MARQUEE, MODE_METEOR, MODE_PLANETARY, MODE_RAINBOW_DOUBLE_FLASHING,
    MODE_RAINBOW_FLASHING, MODE_RAINBOW_WAVE, MODE_STACK, MODE_STATIC, MODE_VISOR, MODE_WATER_DROP,
};

// `MSI_SPEED` and `MSI_BRIGHTNESS`.
const SPEED_LOW: u32 = 0;
const SPEED_MEDIUM: u32 = 1;
const SPEED_HIGH: u32 = 2;
const BRIGHTNESS_OFF: u32 = 0;
pub const BRIGHTNESS_LEVEL_100: u32 = 10;

/// The colour options of an OpenRGB `SetupMode()` flag set.
#[derive(Clone, Copy)]
enum Colors {
    /// `MODE_FLAG_HAS_PER_LED_COLOR` only.
    PerLed,
    /// `MODE_FLAG_HAS_RANDOM_COLOR` only.
    Random,
    /// Both; per-LED colours first.
    Both,
}

/// OpenRGB's `PER_LED_ONLY`, `RANDOM_ONLY` and `COMMON` effects: speed
/// low..high (medium), brightness off..100 % (100 %), the colour options.
fn effect(name: &str, value: u8, colors: Colors) -> ModeInfo {
    let mode = ModeInfo::new(name, u32::from(value))
        .with_speed(SPEED_LOW, SPEED_HIGH, SPEED_MEDIUM)
        .with_brightness(BRIGHTNESS_OFF, BRIGHTNESS_LEVEL_100, BRIGHTNESS_LEVEL_100);

    match colors {
        Colors::PerLed => mode.with_per_led_colors(),
        Colors::Random => mode.with_random_colors(),
        Colors::Both => mode.with_per_led_colors().with_random_colors(),
    }
}

/// "Direct": per-LED colours, no parameters (`MSI_MODE_DIRECT_DUMMY`).
fn direct() -> ModeInfo {
    ModeInfo::new("Direct", u32::from(MODE_DIRECT_DUMMY)).with_per_led_colors()
}

/// A static effect with brightness and per-LED colours, named `name`.
fn static_mode(name: &str) -> ModeInfo {
    ModeInfo::new(name, u32::from(MODE_STATIC))
        .with_brightness(BRIGHTNESS_OFF, BRIGHTNESS_LEVEL_100, BRIGHTNESS_LEVEL_100)
        .with_per_led_colors()
}

/// The effects the 112- and 162-byte controllers share after their first
/// mode ("Direct" + "Static" on 112 bytes, a static "Direct" on 162).
fn legacy_effects() -> Vec<ModeInfo> {
    use Colors::{Both, PerLed, Random};

    vec![
        effect("Breathing", MODE_BREATHING, PerLed),
        effect("Flashing", MODE_FLASHING, Both),
        effect("Double flashing", MODE_DOUBLE_FLASHING, Both),
        effect("Lightning", MODE_LIGHTNING, PerLed),
        effect("Meteor", MODE_METEOR, Both),
        effect("Stack", MODE_WATER_DROP, Both),
        effect("Rainbow", MODE_COLOR_RING, Both),
        effect("Planetary", MODE_PLANETARY, Random),
        effect("Double meteor", MODE_DOUBLE_METEOR, Random),
        effect("Energy", MODE_ENERGY, Random),
        effect("Blink", MODE_BLINK, Both),
        effect("Clock", MODE_CLOCK, Random),
        effect("Color pulse", MODE_COLOR_PULSE, Both),
        effect("Color shift", MODE_COLOR_SHIFT, Random),
        effect("Color wave", MODE_COLOR_WAVE, Both),
        effect("Marquee", MODE_MARQUEE, PerLed),
        effect("Rainbow wave", MODE_RAINBOW_WAVE, Random),
        effect("Visor", MODE_VISOR, Both),
        effect("Rainbow flashing", MODE_RAINBOW_FLASHING, Random),
        effect(
            "Rainbow double flashing",
            MODE_RAINBOW_DOUBLE_FLASHING,
            Random,
        ),
    ]
}

/// `RGBController_MSIMotherboard112::SetupModes()`: 22 modes.
pub fn modes_112() -> Vec<ModeInfo> {
    let mut modes = vec![direct(), static_mode("Static")];
    modes.extend(legacy_effects());
    modes
}

/// `RGBController_MSIMotherboard162::SetupModes()`: 21 modes. Its
/// "Direct" is the static effect with a brightness.
pub fn modes_162() -> Vec<ModeInfo> {
    let mut modes = vec![static_mode("Direct")];
    modes.extend(legacy_effects());
    modes
}

/// `RGBController_MSIMotherboard185::SetupModes()`: 23 modes, 22 on boards
/// without a direct mode.
pub fn modes_185(has_direct: bool) -> Vec<ModeInfo> {
    use Colors::{Both, PerLed, Random};

    let mut modes = Vec::with_capacity(23);

    if has_direct {
        modes.push(direct());
    }

    modes.extend([
        static_mode("Static"),
        effect("Breathing", MODE_BREATHING, PerLed),
        effect("Flashing", MODE_FLASHING, Both),
        effect("Double flashing", MODE_DOUBLE_FLASHING, Both),
        effect("Lightning", MODE_LIGHTNING, PerLed),
        effect("Meteor", MODE_METEOR, Both),
        effect("Color ring", MODE_COLOR_RING, Random),
        effect("Planetary", MODE_PLANETARY, Random),
        effect("Double meteor", MODE_DOUBLE_METEOR, Random),
        effect("Energy", MODE_ENERGY, Random),
        effect("Blink", MODE_BLINK, Both),
        effect("Clock", MODE_CLOCK, Random),
        effect("Color pulse", MODE_COLOR_PULSE, Both),
        effect("Color shift", MODE_COLOR_SHIFT, Random),
        effect("Color wave", MODE_COLOR_WAVE, Both),
        effect("Marquee", MODE_MARQUEE, PerLed),
        effect("Rainbow wave", MODE_RAINBOW_WAVE, Random),
        effect("Visor", MODE_VISOR, Both),
        effect("Rainbow flashing", MODE_RAINBOW_FLASHING, Random),
        effect(
            "Color ring double flashing",
            MODE_COLOR_RING_DOUBLE_FLASHING,
            Random,
        ),
        effect("Stack", MODE_STACK, Both),
        effect("Fire", MODE_FIRE, Random),
    ]);

    modes
}

/// `RGBController_MSIMotherboard761::SetupModes()`: only "Direct"
/// (`GetSupportedDirectMode()` is always per-LED).
pub fn modes_761() -> Vec<ModeInfo> {
    vec![direct()]
}
