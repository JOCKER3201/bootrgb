// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The lighting modes of the SteelSeries families, as the OpenRGB 1.1
//! `RGBController_SteelSeries*` constructors push them: same names, order,
//! values, flags, ranges and initial settings.
//!
//! - OpenRGB's `MODE_FLAG_MANUAL_SAVE` (Rival, Rival 3 family, Arctis Nova
//!   3, Apex 3) has no counterpart in BootRGB and is dropped. No mode of
//!   this family carries `MODE_FLAG_AUTOMATIC_SAVE` or
//!   `MODE_FLAG_REQUIRES_ENTIRE_DEVICE`.
//! - The Rival 3 family, the Aerox 3/5 and the Aerox wireless family share
//!   OpenRGB's `RGBController_SteelSeriesRival3`; the mouse's table decides
//!   which of its modes exist (`mouse.modes`, in that order).
//! - OpenRGB offers the Apex "Onboard" brightness only when the keyboard
//!   answers a read-back request during detection (`0xA3`). Detection here
//!   sends no such request, so "Onboard" has no brightness parameter.

use crate::device::Rgb;
use crate::mode::ModeInfo;

use super::devices::{Family, WirelessModel};

// Rival (100, 300, 600, 650, 700): `STEELSERIES_RIVAL_*`
pub(super) const RIVAL_DIRECT: u32 = 0x00;
pub(super) const RIVAL_PULSATE: u32 = 0x01;
const RIVAL_PULSATE_MIN: u32 = 0x02;
const RIVAL_PULSATE_MID: u32 = 0x03;
const RIVAL_PULSATE_MAX: u32 = 0x04;

// Sensei: `STEELSERIES_SENSEI_*`
pub(super) const SENSEI_DIRECT: u32 = 0x00;
pub(super) const SENSEI_BREATHING: u32 = 0x01;
pub(super) const SENSEI_RAINBOW: u32 = 0x02;
const SENSEI_BREATHING_MIN: u32 = 0x02;
const SENSEI_BREATHING_MID: u32 = 0x03;
const SENSEI_BREATHING_MAX: u32 = 0x04;
const SENSEI_RAINBOW_MIN: u32 = 0x05;
const SENSEI_RAINBOW_MID: u32 = 0x06;
const SENSEI_RAINBOW_MAX: u32 = 0x07;

// Rival 3 family: `STEELSERIES_MOUSE_EFFECT_*`
pub(super) const MOUSE_SPECTRUM_CYCLE: u32 = 0x00;
pub(super) const MOUSE_BREATHING_MIN: u32 = 0x03;
pub(super) const MOUSE_DIRECT: u32 = 0x04;
pub(super) const MOUSE_RAINBOW_BREATHING: u32 = 0x05;
pub(super) const MOUSE_REACTIVE: u32 = 0x07;
pub(super) const MOUSE_RAINBOW: u32 = 0x08;
/// `STEELSERIES_MOUSE_BRIGHTNESS_MAX`.
const MOUSE_BRIGHTNESS_MAX: u32 = 0x64;

// Arctis Nova 3: `ARCTIS_NOVA3_MODE_*`
pub(super) const NOVA3_OFF: u32 = 0x00;
pub(super) const NOVA3_DIRECT: u32 = 0x01;
pub(super) const NOVA3_BREATHE: u32 = 0x02;
pub(super) const NOVA3_COLORSHIFT_RAINBOW: u32 = 0x03;
pub(super) const NOVA3_COLORSHIFT_ORANGE: u32 = 0x04;
pub(super) const NOVA3_COLORSHIFT_BLUE: u32 = 0x05;

// Apex 3, Apex 3 TKL: `APEX3_MODES`
pub(super) const APEX3_DIRECT: u32 = 0;
pub(super) const APEX3_RAINBOW_WAVE: u32 = 1;
const APEX3_BRIGHTNESS_MAX: u32 = 0x64;
const APEX3_TKL_BRIGHTNESS_MAX: u32 = 0x10;

// Apex, Apex M750: `APEX_MODE_*`
pub(super) const APEX_DIRECT: u32 = 0;
pub(super) const APEX_ONBOARD: u32 = 1;

/// Old Apex: `STEELSERIES_OLDAPEX_DIRECT`.
pub(super) const OLD_APEX_DIRECT: u32 = 0x08;

/// The modes of a family, in OpenRGB's order. Never touches the device.
pub fn modes(family: Family) -> Vec<ModeInfo> {
    match family {
        Family::Rival100
        | Family::Rival300
        | Family::Rival600
        | Family::Rival650
        | Family::Rival700 => vec![
            ModeInfo::new("Direct", RIVAL_DIRECT).with_per_led_colors(),
            ModeInfo::new("Pulsate", RIVAL_PULSATE)
                .with_speed(RIVAL_PULSATE_MIN, RIVAL_PULSATE_MAX, RIVAL_PULSATE_MID)
                .with_per_led_colors(),
        ],
        Family::Sensei => vec![
            ModeInfo::new("Direct", SENSEI_DIRECT).with_per_led_colors(),
            ModeInfo::new("Breathing", SENSEI_BREATHING)
                .with_speed(
                    SENSEI_BREATHING_MIN,
                    SENSEI_BREATHING_MAX,
                    SENSEI_BREATHING_MID,
                )
                .with_per_led_colors(),
            ModeInfo::new("Rainbow", SENSEI_RAINBOW).with_speed(
                SENSEI_RAINBOW_MIN,
                SENSEI_RAINBOW_MAX,
                SENSEI_RAINBOW_MID,
            ),
        ],
        // mouse.modes = { 0x04, 0x03, 0x00, 0x05 }
        Family::Rival3 => vec![
            mouse_direct(),
            ModeInfo::new("Breathing", MOUSE_BREATHING_MIN)
                .with_speed(0, 2, 1)
                .with_per_led_colors(),
            ModeInfo::new("Spectrum Cycle", MOUSE_SPECTRUM_CYCLE),
            ModeInfo::new("Rainbow Breathing", MOUSE_RAINBOW_BREATHING),
        ],
        // mouse.modes = { 0x04 }
        Family::Aerox3
        | Family::Aerox5
        | Family::AeroxWireless {
            model: WirelessModel::Rival3,
            ..
        } => vec![mouse_direct()],
        // mouse.modes = { 0x04, 0x05 }
        Family::AeroxWireless { .. } => vec![
            mouse_direct(),
            ModeInfo::new("Rainbow Breathing", MOUSE_RAINBOW_BREATHING),
        ],
        // mouse.modes = { 0x04, 0x07, 0x08 }
        Family::Rival5 => vec![
            mouse_direct(),
            ModeInfo::new("Reactive", MOUSE_REACTIVE).with_mode_colors(1, 1, &[Rgb::WHITE]),
            ModeInfo::new("Rainbow", MOUSE_RAINBOW).with_brightness(
                0,
                MOUSE_BRIGHTNESS_MAX,
                MOUSE_BRIGHTNESS_MAX,
            ),
        ],
        Family::Siberia => vec![ModeInfo::new("Static", 0).with_per_led_colors()],
        Family::Arctis5 | Family::QckMat => {
            vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
        }
        Family::ArctisNova3 => vec![
            ModeInfo::new("Direct", NOVA3_DIRECT).with_per_led_colors(),
            ModeInfo::new("Off", NOVA3_OFF),
            ModeInfo::new("Breathe", NOVA3_BREATHE)
                .with_speed(1, 10, 9)
                .with_per_led_colors(),
            ModeInfo::new("Color Shift - Rainbow", NOVA3_COLORSHIFT_RAINBOW).with_speed(1, 10, 6),
            ModeInfo::new("Color Shift - Heat Orange", NOVA3_COLORSHIFT_ORANGE)
                .with_speed(1, 10, 6),
            ModeInfo::new("Color Shift - Frost Blue", NOVA3_COLORSHIFT_BLUE).with_speed(1, 10, 6),
        ],
        Family::Apex3 => vec![ModeInfo::new("Direct", APEX3_DIRECT)
            .with_brightness(0, APEX3_BRIGHTNESS_MAX, APEX3_BRIGHTNESS_MAX)
            .with_per_led_colors()],
        Family::Apex3Tkl => vec![
            ModeInfo::new("Direct", APEX3_DIRECT)
                .with_brightness(0, APEX3_TKL_BRIGHTNESS_MAX, APEX3_TKL_BRIGHTNESS_MAX)
                .with_per_led_colors(),
            ModeInfo::new("Rainbow Wave", APEX3_RAINBOW_WAVE).with_brightness(
                0,
                APEX3_TKL_BRIGHTNESS_MAX,
                APEX3_TKL_BRIGHTNESS_MAX,
            ),
        ],
        Family::Apex | Family::ApexM => vec![
            ModeInfo::new("Direct", APEX_DIRECT).with_per_led_colors(),
            ModeInfo::new("Onboard", APEX_ONBOARD),
        ],
        Family::ApexOld => vec![ModeInfo::new("Direct", OLD_APEX_DIRECT).with_per_led_colors()],
    }
}

/// The Direct mode of `RGBController_SteelSeriesRival3` and `Rival5`.
fn mouse_direct() -> ModeInfo {
    ModeInfo::new("Direct", MOUSE_DIRECT)
        .with_brightness(0, MOUSE_BRIGHTNESS_MAX, MOUSE_BRIGHTNESS_MAX)
        .with_per_led_colors()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drivers::steelseries::devices::REGISTRATIONS;
    use crate::mode::{check_modes, ColorMode, ModeFlags};

    fn names(modes: &[ModeInfo]) -> Vec<&str> {
        modes.iter().map(|mode| mode.name.as_str()).collect()
    }

    #[test]
    fn every_mode_list_is_consistent() {
        for registration in &REGISTRATIONS {
            let modes = modes(registration.family);
            assert!(!modes.is_empty(), "{}", registration.name);
            assert!(
                check_modes(&modes).is_empty(),
                "{}: {:?}",
                registration.name,
                check_modes(&modes)
            );
            assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        }
    }

    #[test]
    fn mode_counts_match_openrgb() {
        let count = |family| modes(family).len();
        assert_eq!(count(Family::Rival100), 2);
        assert_eq!(count(Family::Rival650), 2);
        assert_eq!(count(Family::Sensei), 3);
        assert_eq!(count(Family::Rival3), 4);
        assert_eq!(count(Family::Aerox3), 1);
        assert_eq!(count(Family::Aerox5), 1);
        assert_eq!(
            count(Family::AeroxWireless {
                model: WirelessModel::Aerox3,
                wireless: true
            }),
            2
        );
        assert_eq!(
            count(Family::AeroxWireless {
                model: WirelessModel::Aerox9,
                wireless: false
            }),
            2
        );
        assert_eq!(
            count(Family::AeroxWireless {
                model: WirelessModel::Rival3,
                wireless: false
            }),
            1
        );
        assert_eq!(count(Family::Rival5), 3);
        assert_eq!(count(Family::Siberia), 1);
        assert_eq!(count(Family::Arctis5), 1);
        assert_eq!(count(Family::ArctisNova3), 6);
        assert_eq!(count(Family::QckMat), 1);
        assert_eq!(count(Family::Apex3), 1);
        assert_eq!(count(Family::Apex3Tkl), 2);
        assert_eq!(count(Family::Apex), 2);
        assert_eq!(count(Family::ApexM), 2);
        assert_eq!(count(Family::ApexOld), 1);
    }

    #[test]
    fn names_order_and_values_match_openrgb() {
        let rival = modes(Family::Rival300);
        assert_eq!(names(&rival), ["Direct", "Pulsate"]);
        assert_eq!(rival[1].value, 1);
        assert_eq!(
            (
                rival[1].speed_min,
                rival[1].speed_max,
                rival[1].defaults.speed
            ),
            (2, 4, 3)
        );

        let sensei = modes(Family::Sensei);
        assert_eq!(names(&sensei), ["Direct", "Breathing", "Rainbow"]);
        assert_eq!((sensei[2].speed_min, sensei[2].speed_max), (5, 7));
        assert_eq!(sensei[2].defaults.speed, 6);
        assert_eq!(sensei[2].defaults.color_mode, ColorMode::None);

        let rival3 = modes(Family::Rival3);
        assert_eq!(
            names(&rival3),
            ["Direct", "Breathing", "Spectrum Cycle", "Rainbow Breathing"]
        );
        let values: Vec<u32> = rival3.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [4, 3, 0, 5]);
        assert_eq!(rival3[0].flags.bits(), (1 << 5) | (1 << 4));
        assert_eq!(rival3[0].brightness_max, 0x64);
        assert_eq!(rival3[0].defaults.brightness, 0x64);
        assert_eq!(rival3[1].defaults.speed, 1);
        assert_eq!(rival3[2].flags, ModeFlags::NONE);

        let rival5 = modes(Family::Rival5);
        assert_eq!(names(&rival5), ["Direct", "Reactive", "Rainbow"]);
        assert_eq!(rival5[1].colors_min, 1);
        assert_eq!(rival5[1].colors_max, 1);
        assert_eq!(rival5[1].defaults.colors, vec![Rgb::WHITE]);
        assert_eq!(rival5[1].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(rival5[2].flags, ModeFlags::BRIGHTNESS);

        let nova = modes(Family::ArctisNova3);
        assert_eq!(
            names(&nova),
            [
                "Direct",
                "Off",
                "Breathe",
                "Color Shift - Rainbow",
                "Color Shift - Heat Orange",
                "Color Shift - Frost Blue"
            ]
        );
        let values: Vec<u32> = nova.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [1, 0, 2, 3, 4, 5]);
        assert_eq!(nova[2].defaults.speed, 9);
        assert_eq!(nova[3].defaults.speed, 6);

        let tkl = modes(Family::Apex3Tkl);
        assert_eq!(names(&tkl), ["Direct", "Rainbow Wave"]);
        assert_eq!(tkl[0].brightness_max, 0x10);
        assert_eq!(modes(Family::Apex3)[0].brightness_max, 0x64);

        let apex = modes(Family::Apex);
        assert_eq!(names(&apex), ["Direct", "Onboard"]);
        assert_eq!(apex[1].flags, ModeFlags::NONE);
        assert_eq!(modes(Family::ApexOld)[0].value, 8);
        assert_eq!(names(&modes(Family::Siberia)), ["Static"]);
    }

    #[test]
    fn no_mode_saves_or_covers_the_whole_device() {
        for registration in &REGISTRATIONS {
            for mode in modes(registration.family) {
                assert!(!mode.saves_automatically(), "{}", registration.name);
                assert!(!mode.requires_entire_device(), "{}", registration.name);
            }
        }
    }
}
