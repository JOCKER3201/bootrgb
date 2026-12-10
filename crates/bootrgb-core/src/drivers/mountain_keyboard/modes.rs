// SPDX-License-Identifier: GPL-2.0-only
//
//! Lighting-mode pieces shared by the two Mountain keyboards: the mode
//! entries both OpenRGB controllers push (with their different ranges),
//! the direction codes and the colour helpers. The Everest 60 entries come
//! from OpenRGB's GPL-2.0-only `RGBController_Mountain60Keyboard`, so this
//! file is GPL-2.0-only.
//!
//! OpenRGB flags every mode of both keyboards with `MODE_FLAG_MANUAL_SAVE`
//! and the Everest 60 sends its "save" report after each mode packet. None
//! of that is ported, see the module headers of the two keyboards.

use crate::device::Rgb;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo};

/// Fewest and most speed steps (OpenRGB `*_SPEED_MIN`/`*_SPEED_MAX`).
const SPEED_MIN: u32 = 0;
const SPEED_MAX: u32 = 4;

/// The keyboards' direction codes (`*_KEYBOARD_DIRECTION_*`).
const DIRECTION_UP: u8 = 0x06;
const DIRECTION_DOWN: u8 = 0x02;
const DIRECTION_LEFT: u8 = 0x04;
const DIRECTION_RIGHT: u8 = 0x00;
const DIRECTION_ANTICLOCKWISE: u8 = 0x0A;
const DIRECTION_CLOCKWISE: u8 = 0x09;

/// What differs between the two keyboards' mode lists.
pub(super) struct Ranges {
    /// Highest brightness step (the lowest is 0, the initial one the
    /// highest).
    pub brightness_max: u32,
    /// Initial speed step.
    pub speed_default: u32,
}

impl Ranges {
    /// A mode with OpenRGB's speed and brightness parameters.
    pub fn effect(&self, name: &str, value: u32) -> ModeInfo {
        ModeInfo::new(name, value)
            .with_speed(SPEED_MIN, SPEED_MAX, self.speed_default)
            .with_brightness(0, self.brightness_max, self.brightness_max)
    }

    /// "Off": no parameters.
    pub fn off(&self, value: u32) -> ModeInfo {
        ModeInfo::new("Off", value)
    }

    /// "Static": one colour and a brightness.
    pub fn static_mode(&self, value: u32) -> ModeInfo {
        ModeInfo::new("Static", value)
            .with_brightness(0, self.brightness_max, self.brightness_max)
            .with_mode_colors(1, 1, &[Rgb::BLACK])
    }

    /// "Rainbow Wave": random colours only.
    pub fn rainbow_wave(&self, value: u32) -> ModeInfo {
        self.effect("Rainbow Wave", value)
            .with_directions(
                ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD,
                Direction::Left,
            )
            .with_random_colors()
    }

    /// "ColorWave": one or two colours.
    pub fn color_wave(&self, value: u32) -> ModeInfo {
        self.effect("ColorWave", value)
            .with_directions(
                ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD,
                Direction::Left,
            )
            .with_mode_colors(1, 2, &[Rgb::BLACK; 2])
    }

    /// "Tornado": one colour or random colours.
    pub fn tornado(&self, value: u32) -> ModeInfo {
        self.effect("Tornado", value)
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left)
            .with_mode_colors(1, 1, &[Rgb::BLACK])
            .with_random_colors()
            .with_color_mode(ColorMode::ModeSpecific)
    }

    /// "Breathing": one or two colours, or random colours.
    pub fn breathing(&self, value: u32) -> ModeInfo {
        self.effect("Breathing", value)
            .with_mode_colors(1, 2, &[Rgb::BLACK; 2])
            .with_random_colors()
            .with_color_mode(ColorMode::ModeSpecific)
    }

    /// "Reactive": one or two colours.
    pub fn reactive(&self, value: u32) -> ModeInfo {
        self.effect("Reactive", value)
            .with_mode_colors(1, 2, &[Rgb::BLACK; 2])
    }

    /// "Matrix": one or two colours.
    pub fn matrix(&self, value: u32) -> ModeInfo {
        self.effect("Matrix", value)
            .with_mode_colors(1, 2, &[Rgb::BLACK; 2])
    }
}

/// OpenRGB's `ConvertDirection`: the direction code of a mode. `rotation`
/// is set for Tornado, which turns instead of moving left or right.
pub(super) fn direction_code(direction: Direction, rotation: bool) -> u8 {
    match direction {
        Direction::Left if rotation => DIRECTION_ANTICLOCKWISE,
        Direction::Left => DIRECTION_LEFT,
        Direction::Right if rotation => DIRECTION_CLOCKWISE,
        Direction::Right => DIRECTION_RIGHT,
        Direction::Up => DIRECTION_UP,
        Direction::Down => DIRECTION_DOWN,
        _ => DIRECTION_LEFT,
    }
}

/// The first colour of a mode (black where there is none).
pub(super) fn first_color(colors: &[Rgb]) -> Rgb {
    colors.first().copied().unwrap_or(Rgb::BLACK)
}

/// The two colours of a two-colour mode. OpenRGB's colour list always has
/// two entries there; a shorter one repeats the first colour.
pub(super) fn color_pair(colors: &[Rgb]) -> (Rgb, Rgb) {
    let first = first_color(colors);
    (first, colors.get(1).copied().unwrap_or(first))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::check_modes;

    const RANGES: Ranges = Ranges {
        brightness_max: 100,
        speed_default: 3,
    };

    #[test]
    fn direction_codes_follow_openrgb() {
        assert_eq!(direction_code(Direction::Left, false), 0x04);
        assert_eq!(direction_code(Direction::Right, false), 0x00);
        assert_eq!(direction_code(Direction::Up, false), 0x06);
        assert_eq!(direction_code(Direction::Down, false), 0x02);
        assert_eq!(direction_code(Direction::Left, true), 0x0A);
        assert_eq!(direction_code(Direction::Right, true), 0x09);
        // Rotation does not change up and down
        assert_eq!(direction_code(Direction::Up, true), 0x06);
        assert_eq!(direction_code(Direction::Horizontal, false), 0x04);
    }

    #[test]
    fn colour_helpers() {
        let red = Rgb::new(255, 0, 0);
        let blue = Rgb::new(0, 0, 255);
        assert_eq!(first_color(&[]), Rgb::BLACK);
        assert_eq!(color_pair(&[red]), (red, red));
        assert_eq!(color_pair(&[red, blue]), (red, blue));
    }

    #[test]
    fn shared_entries_have_the_openrgb_parameters() {
        let list = [
            RANGES.off(8),
            RANGES.static_mode(0),
            RANGES.rainbow_wave(1),
            RANGES.color_wave(1),
            RANGES.tornado(2),
            RANGES.breathing(3),
            RANGES.reactive(4),
            RANGES.matrix(5),
        ];
        assert!(check_modes(&list).is_empty());

        let [off, static_mode, rainbow, wave, tornado, breathing, reactive, matrix] = list;
        assert_eq!(off.flags, ModeFlags::NONE);
        assert!(!static_mode.has_speed() && static_mode.has_brightness());
        assert_eq!(rainbow.color_modes(), [ColorMode::Random]);
        assert_eq!(rainbow.defaults.color_mode, ColorMode::Random);
        assert_eq!(wave.color_modes(), [ColorMode::ModeSpecific]);
        assert_eq!(
            wave.directions(),
            [
                Direction::Left,
                Direction::Right,
                Direction::Up,
                Direction::Down
            ]
        );
        assert_eq!(tornado.directions(), [Direction::Left, Direction::Right]);
        for mode in [&tornado, &breathing] {
            assert_eq!(
                mode.color_modes(),
                [ColorMode::ModeSpecific, ColorMode::Random]
            );
            assert_eq!(mode.defaults.color_mode, ColorMode::ModeSpecific);
        }
        assert_eq!((tornado.colors_min, tornado.colors_max), (1, 1));
        assert_eq!((breathing.colors_min, breathing.colors_max), (1, 2));
        assert!(reactive.directions().is_empty() && matrix.directions().is_empty());
        assert_eq!(matrix.defaults.colors.len(), 2);
        assert_eq!(
            (matrix.speed_min, matrix.speed_max, matrix.defaults.speed),
            (0, 4, 3)
        );
        assert_eq!(
            (
                matrix.brightness_min,
                matrix.brightness_max,
                matrix.defaults.brightness
            ),
            (0, 100, 100)
        );
    }
}
