// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Lighting modes of the HyperX keyboards, ported from the
//! `RGBController_HyperX*` constructors and `DeviceUpdateMode()` of OpenRGB
//! release 1.1.
//!
//! | Family | Modes |
//! |---|---|
//! | Alloy Elite | Direct, Static, Wave, Breathing |
//! | Alloy Origins Core, Eve 1800 | Direct with a brightness (0 to 255) |
//! | Alloy FPS, Alloy Elite 2, Alloy Origins, Origins 60/65, Origins 2 65 | Direct |
//!
//! There are no zone modes.
//!
//! # Alloy Elite effects write onboard profile 1
//!
//! The Alloy Elite has no live effect protocol: Static, Wave and Breathing
//! are written into the keyboard's onboard profile 1 (effect packet `07 02
//! 01 ...`, colour packets `07 06 01 <channel>`), which the keyboard stores
//! itself. OpenRGB marks all three `MODE_FLAG_AUTOMATIC_SAVE`, and so does
//! this port: every `set_mode` of one of them changes what the keyboard
//! shows after a power cycle, until a later write replaces it. No other
//! persistence command (profile selection, save) is sent.
//!
//! # Differences from OpenRGB
//!
//! - The Alloy Elite sends the direction as OpenRGB's `MODE_DIRECTION_*`
//!   number (left 0, right 1) although the protocol constants name 0 right
//!   and 1 left, exactly as OpenRGB does; "Left" may therefore run to the
//!   right on real hardware.
//! - Where OpenRGB leaves bytes of the extended colour report
//!   uninitialised (Static mode), they are zero.
//! - The Origins Core and Eve 1800 brightness commands are sent by the
//!   Direct mode before its colours (OpenRGB's `DeviceUpdateMode()`, which
//!   the Eve 1800 follows with `DeviceUpdateLEDs()`; for the Origins Core
//!   the colours leave with the keepalive thread, which is not ported).

use std::time::Duration;

use super::{build_frame, elite_frame, CoreLayout, EliteTarget, Model, Step, REPORT_65};
use crate::device::Rgb;
use crate::error::Error;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};

/// `HYPERX_ALLOY_ELITE_PACKET_ID_SET_EFFECT`.
const ELITE_PACKET_SET_EFFECT: u8 = 0x02;
/// `HYPERX_ALLOY_ELITE_PACKET_ID_SET_COLOR`.
pub(super) const ELITE_PACKET_SET_COLOR: u8 = 0x06;
/// The onboard profile OpenRGB writes (`SetMode()` and `SetLEDs()` pass 1).
pub(super) const ELITE_PROFILE: u8 = 0x01;

/// `HYPERX_ALLOY_ELITE_MODE_*`.
const ELITE_MODE_WAVE: u32 = 0x00;
const ELITE_MODE_STATIC: u32 = 0x01;
const ELITE_MODE_BREATHING: u32 = 0x02;

/// `HYPERX_ALLOY_ELITE_REACTIVE_MODE_NONE`.
const ELITE_REACTIVE_NONE: u8 = 0xFF;

/// `HYPERX_ALLOY_ELITE_COLOR_MODE_*`.
const ELITE_COLOR_SINGLE: u8 = 0x00;
const ELITE_COLOR_DUAL: u8 = 0x01;
const ELITE_COLOR_SPECTRUM: u8 = 0x02;

const ELITE_SPEED_SLOWEST: u32 = 0x00;
const ELITE_SPEED_FASTEST: u32 = 0x09;

/// The pause `SetMode()` makes after the effect packet.
const ELITE_EFFECT_PAUSE: Duration = Duration::from_millis(100);
/// The pause between the Alloy Elite colour reports.
const ELITE_COLOR_PAUSE: Duration = Duration::from_millis(5);

/// `HYPERX_MIN_BRIGHTNESS` / `HYPERX_MAX_BRIGHTNESS` (Origins Core) and
/// `HYPERX_EVE_1800_BRIGHTNESS_MIN` / `_MAX`.
const BRIGHTNESS_MIN: u32 = 0x00;
const BRIGHTNESS_MAX: u32 = 0xFF;

/// The mode list of OpenRGB's `RGBController_<Model>` constructor.
pub(super) fn mode_list(model: Model) -> Vec<ModeInfo> {
    match model {
        Model::AlloyElite => vec![
            ModeInfo::new("Direct", ELITE_MODE_STATIC).with_per_led_colors(),
            ModeInfo::new("Static", ELITE_MODE_STATIC)
                .with_per_led_colors()
                .with_flags(ModeFlags::AUTOMATIC_SAVE),
            ModeInfo::new("Wave", ELITE_MODE_WAVE)
                .with_speed(
                    ELITE_SPEED_SLOWEST,
                    ELITE_SPEED_FASTEST,
                    ELITE_SPEED_FASTEST,
                )
                .with_directions(ModeFlags::DIRECTION_LR, Direction::Left)
                .with_flags(ModeFlags::AUTOMATIC_SAVE),
            ModeInfo::new("Breathing", ELITE_MODE_BREATHING)
                .with_speed(
                    ELITE_SPEED_SLOWEST,
                    ELITE_SPEED_FASTEST,
                    ELITE_SPEED_FASTEST,
                )
                .with_mode_colors(1, 2, &[Rgb::BLACK, Rgb::BLACK])
                .with_random_colors()
                .with_flags(ModeFlags::AUTOMATIC_SAVE),
        ],
        Model::AlloyFps => vec![ModeInfo::new("Direct", 0).with_per_led_colors()],
        Model::AlloyOriginsCore | Model::Eve1800 => vec![ModeInfo::new("Direct", 0xFFFF)
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
            .with_per_led_colors()],
        Model::AlloyElite2
        | Model::AlloyOrigins
        | Model::AlloyOrigins60
        | Model::AlloyOrigins65
        | Model::Origins2_65 => vec![ModeInfo::new("Direct", 0xFFFF).with_per_led_colors()],
    }
}

/// Everything `DeviceUpdateMode()` (and, for per-LED colour modes,
/// `DeviceUpdateLEDs()`) sends for `mode`, in order.
pub(super) fn mode_steps(
    model: Model,
    layout: CoreLayout,
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> Result<Vec<Step>, Error> {
    if mode.name == "Direct" {
        let mut steps = Vec::new();

        match model {
            Model::AlloyOriginsCore => {
                steps.push(Step::Output(core_brightness(settings.brightness)));
            }
            Model::Eve1800 => {
                steps.push(Step::Output(eve_brightness(settings.brightness)));
            }
            _ => {}
        }

        steps.extend(build_frame(model, layout, colors));
        return Ok(steps);
    }

    if model != Model::AlloyElite {
        return Err(Error::unsupported(format!("{}: no such mode", mode.name)));
    }

    let mut steps = vec![
        Step::Feature(elite_effect(mode.value, settings)),
        Step::Pause(ELITE_EFFECT_PAUSE),
    ];

    if settings.color_mode == ColorMode::PerLed {
        let mut colors = colors.to_vec();
        colors.resize(
            super::ELITE_KEY_COUNT + super::ELITE_EXTENDED_COUNT,
            Rgb::BLACK,
        );
        steps.extend(elite_frame(
            EliteTarget::Profile,
            &colors,
            true,
            ELITE_COLOR_PAUSE,
        ));
    }

    Ok(steps)
}

/// The Origins Core `SetBrightness()` report.
fn core_brightness(brightness: u32) -> Vec<u8> {
    let mut report = vec![0u8; REPORT_65];
    report[1] = 0xA7;
    report[4] = 0x01;
    report[5] = brightness as u8;
    report
}

/// The Eve 1800 `SetBrightness()` report.
fn eve_brightness(brightness: u32) -> Vec<u8> {
    let mut report = vec![0u8; REPORT_65];
    report[0] = 0x40;
    report[1] = 0x01;
    report[4] = (brightness & 0xFF) as u8;
    report
}

/// The Alloy Elite `SendEffect()` report for onboard profile 1, built from
/// `SetMode()`'s arguments: only a mode with colours of its own (Breathing)
/// passes them; with none the keyboard cycles its spectrum.
fn elite_effect(value: u32, settings: &ModeSettings) -> Vec<u8> {
    let colors: &[Rgb] = if settings.color_mode == ColorMode::ModeSpecific {
        &settings.colors
    } else {
        &[]
    };
    let mut mode_colors = [0u8; 9];
    let color_mode = match colors {
        [one] => {
            mode_colors[..3].copy_from_slice(&[one.r, one.g, one.b]);
            ELITE_COLOR_SINGLE
        }
        [first, second] => {
            mode_colors[3..]
                .copy_from_slice(&[first.r, first.g, first.b, second.r, second.g, second.b]);
            ELITE_COLOR_DUAL
        }
        _ => ELITE_COLOR_SPECTRUM,
    };
    let direction = settings.direction.openrgb_value() as u8;

    let mut report = vec![0u8; super::ELITE_REPORT_LEN];
    report[0x00] = super::ELITE_REPORT_ID;
    report[0x01] = ELITE_PACKET_SET_EFFECT;
    report[0x02] = ELITE_PROFILE;
    report[0x09] = 0x01;
    report[0x0A] = value as u8;
    report[0x0D] = direction;
    report[0x0E] = direction;
    report[0x1B..=0x22].fill(ELITE_REACTIVE_NONE);

    // Red, green and blue of the single colour and of the two dual colours.
    for (offsets, channel) in [
        ([0x29, 0x2A, 0x2B], 0),
        ([0x41, 0x42, 0x43], 1),
        ([0x59, 0x5A, 0x5B], 2),
    ] {
        report[offsets[0]] = mode_colors[channel];
        report[offsets[1]] = mode_colors[3 + channel];
        report[offsets[2]] = mode_colors[6 + channel];
    }

    report[0x6B..=0x70].copy_from_slice(&[0x09, 0x09, 0x05, 0x05, 0x06, 0x05]);
    report[0x71] = settings.speed as u8;
    report[0x72] = 0x09;
    report[0x73..=0x7A].fill(color_mode);
    report
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ModeChoice};

    const ALL_MODELS: [Model; 9] = [
        Model::AlloyElite,
        Model::AlloyElite2,
        Model::AlloyFps,
        Model::AlloyOrigins,
        Model::AlloyOrigins60,
        Model::AlloyOrigins65,
        Model::AlloyOriginsCore,
        Model::Eve1800,
        Model::Origins2_65,
    ];

    fn ramp(count: usize) -> Vec<Rgb> {
        (0..count)
            .map(|i| Rgb::new(i as u8, (i as u8).wrapping_add(100), 255 - i as u8))
            .collect()
    }

    fn led_count(model: Model) -> usize {
        model
            .zones(CoreLayout::Ansi)
            .iter()
            .map(|zone| zone.led_count)
            .sum()
    }

    fn steps_for(model: Model, name: &str, choice: ModeChoice) -> Vec<Step> {
        let modes = mode_list(model);
        let index = crate::mode::find_mode(&modes, name).unwrap();
        let settings = modes[index].settings(&choice);
        let colors = ramp(led_count(model));

        mode_steps(model, CoreLayout::Ansi, &modes[index], &settings, &colors).unwrap()
    }

    fn feature(step: &Step) -> &Vec<u8> {
        match step {
            Step::Feature(report) => report,
            other => panic!("not a feature report: {other:?}"),
        }
    }

    #[test]
    fn mode_lists_are_consistent() {
        for model in ALL_MODELS {
            let modes = mode_list(model);
            assert!(check_modes(&modes).is_empty(), "{model:?}");
            assert_eq!(modes[0].name, "Direct", "{model:?}");
        }
    }

    #[test]
    fn mode_counts_and_values() {
        for model in ALL_MODELS {
            let expected = if model == Model::AlloyElite { 4 } else { 1 };
            assert_eq!(mode_list(model).len(), expected, "{model:?}");
        }

        let elite = mode_list(Model::AlloyElite);
        let names: Vec<&str> = elite.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(names, ["Direct", "Static", "Wave", "Breathing"]);
        let values: Vec<u32> = elite.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [1, 1, 0, 2]);

        assert_eq!(mode_list(Model::AlloyFps)[0].value, 0);
        assert_eq!(mode_list(Model::Eve1800)[0].value, 0xFFFF);
    }

    #[test]
    fn elite_flags_and_ranges() {
        let modes = mode_list(Model::AlloyElite);
        assert!(!modes[0].saves_automatically());
        assert!(modes[1..].iter().all(ModeInfo::saves_automatically));

        let wave = &modes[2];
        assert_eq!((wave.speed_min, wave.speed_max), (0, 9));
        assert_eq!(wave.defaults.speed, 9);
        assert_eq!(wave.defaults.direction, Direction::Left);
        assert_eq!(wave.color_modes(), [ColorMode::None]);

        let breathing = &modes[3];
        assert_eq!((breathing.colors_min, breathing.colors_max), (1, 2));
        assert_eq!(breathing.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(breathing.defaults.colors, [Rgb::BLACK, Rgb::BLACK]);
        assert_eq!(
            breathing.color_modes(),
            [ColorMode::ModeSpecific, ColorMode::Random]
        );

        for model in ALL_MODELS {
            let brightness = mode_list(model)[0].has_brightness();
            assert_eq!(
                brightness,
                matches!(model, Model::AlloyOriginsCore | Model::Eve1800),
                "{model:?}"
            );
        }
    }

    #[test]
    fn direct_is_the_colour_frame() {
        for model in ALL_MODELS {
            let steps = steps_for(model, "Direct", ModeChoice::new("Direct"));
            let frame = build_frame(model, CoreLayout::Ansi, &ramp(led_count(model)));

            match model {
                Model::AlloyOriginsCore | Model::Eve1800 => {
                    assert_eq!(steps.len(), frame.len() + 1, "{model:?}");
                    assert_eq!(steps[1..], frame[..], "{model:?}");
                }
                _ => assert_eq!(steps, frame, "{model:?}"),
            }
        }
    }

    #[test]
    fn core_brightness_packet() {
        let choice = ModeChoice {
            brightness: Some(0x40),
            ..ModeChoice::new("Direct")
        };
        let steps = steps_for(Model::AlloyOriginsCore, "Direct", choice);
        let Step::Output(report) = &steps[0] else {
            panic!("expected an output report");
        };
        assert_eq!(report.len(), 65);
        assert_eq!(&report[..6], &[0x00, 0xA7, 0x00, 0x00, 0x01, 0x40]);
        assert!(report[6..].iter().all(|&byte| byte == 0));
        assert_eq!(steps.len(), 8);
    }

    #[test]
    fn core_default_brightness_is_maximum() {
        let steps = steps_for(Model::AlloyOriginsCore, "Direct", ModeChoice::new("Direct"));
        let Step::Output(report) = &steps[0] else {
            panic!("expected an output report");
        };
        assert_eq!(report[5], 0xFF);
    }

    #[test]
    fn eve_brightness_packet() {
        let choice = ModeChoice {
            brightness: Some(0x80),
            ..ModeChoice::new("Direct")
        };
        let steps = steps_for(Model::Eve1800, "Direct", choice);
        let Step::Output(report) = &steps[0] else {
            panic!("expected an output report");
        };
        assert_eq!(report.len(), 65);
        assert_eq!(&report[..5], &[0x40, 0x01, 0x00, 0x00, 0x80]);
        assert!(report[5..].iter().all(|&byte| byte == 0));
        // The direct frame (DeviceUpdateLEDs) follows.
        assert_eq!(steps.len(), 3);
        let Step::Output(init) = &steps[1] else {
            panic!("expected an output report");
        };
        assert_eq!(&init[..4], &[0x44, 0x01, 0x04, 0x00]);
    }

    #[test]
    fn elite_wave_effect() {
        let choice = ModeChoice {
            speed: Some(3),
            direction: Some(Direction::Right),
            ..ModeChoice::new("Wave")
        };
        let steps = steps_for(Model::AlloyElite, "Wave", choice);
        assert_eq!(steps.len(), 2);
        assert_eq!(steps[1], Step::Pause(Duration::from_millis(100)));

        let report = feature(&steps[0]);
        assert_eq!(report.len(), 264);
        assert_eq!(&report[..3], &[0x07, 0x02, 0x01]);
        assert_eq!(report[0x09], 0x01);
        assert_eq!(report[0x0A], 0x00);
        assert_eq!((report[0x0D], report[0x0E]), (1, 1));
        assert!(report[0x1B..=0x22].iter().all(|&byte| byte == 0xFF));
        assert_eq!(report[0x71], 3);
        assert!(report[0x73..=0x7A].iter().all(|&byte| byte == 0x02));
        assert_eq!(&report[0x6B..=0x70], &[0x09, 0x09, 0x05, 0x05, 0x06, 0x05]);
        assert_eq!(report[0x72], 0x09);
        // Wave has no colours of its own.
        assert!(report[0x29..=0x2B].iter().all(|&byte| byte == 0));
        assert!(report[0x41..=0x43].iter().all(|&byte| byte == 0));
        assert!(report[0x59..=0x5B].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn elite_wave_defaults() {
        let steps = steps_for(Model::AlloyElite, "Wave", ModeChoice::new("Wave"));
        let report = feature(&steps[0]);
        assert_eq!(report[0x71], 9);
        assert_eq!((report[0x0D], report[0x0E]), (0, 0));
    }

    #[test]
    fn elite_breathing_single_colour() {
        let choice = ModeChoice {
            speed: Some(5),
            colors: Some(vec![Rgb::new(0x11, 0x22, 0x33)]),
            ..ModeChoice::new("Breathing")
        };
        let steps = steps_for(Model::AlloyElite, "Breathing", choice);
        assert_eq!(steps.len(), 2);

        let report = feature(&steps[0]);
        assert_eq!(report[0x0A], 0x02);
        assert_eq!(report[0x71], 5);
        assert_eq!(report[0x29], 0x11);
        assert_eq!(report[0x41], 0x22);
        assert_eq!(report[0x59], 0x33);
        assert!(report[0x2A..=0x2B].iter().all(|&byte| byte == 0));
        assert!(report[0x73..=0x7A].iter().all(|&byte| byte == 0x00));
    }

    #[test]
    fn elite_breathing_two_colours() {
        let choice = ModeChoice {
            colors: Some(vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]),
            ..ModeChoice::new("Breathing")
        };
        let steps = steps_for(Model::AlloyElite, "Breathing", choice);
        let report = feature(&steps[0]);

        assert_eq!((report[0x29], report[0x41], report[0x59]), (0, 0, 0));
        assert_eq!((report[0x2A], report[0x42], report[0x5A]), (1, 2, 3));
        assert_eq!((report[0x2B], report[0x43], report[0x5B]), (4, 5, 6));
        assert!(report[0x73..=0x7A].iter().all(|&byte| byte == 0x01));
    }

    #[test]
    fn elite_breathing_random_cycles_the_spectrum() {
        let choice = ModeChoice {
            color_mode: Some(ColorMode::Random),
            colors: Some(vec![Rgb::new(9, 9, 9)]),
            ..ModeChoice::new("Breathing")
        };
        let steps = steps_for(Model::AlloyElite, "Breathing", choice);
        let report = feature(&steps[0]);

        assert!(report[0x73..=0x7A].iter().all(|&byte| byte == 0x02));
        assert!(report[0x29..=0x2B].iter().all(|&byte| byte == 0));
        assert!(report[0x41..=0x43].iter().all(|&byte| byte == 0));
        assert!(report[0x59..=0x5B].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn elite_static_sends_effect_then_profile_colours() {
        let colors = ramp(128);
        let steps = steps_for(Model::AlloyElite, "Static", ModeChoice::new("Static"));

        // Effect + pause, then three colour reports and the extended one,
        // each pair separated by 5 ms.
        assert_eq!(steps.len(), 2 + 7);
        let effect = feature(&steps[0]);
        assert_eq!(effect[0x0A], 0x01);
        assert_eq!(effect[0x71], 0);
        assert!(effect[0x73..=0x7A].iter().all(|&byte| byte == 0x02));

        assert_eq!(steps[3], Step::Pause(Duration::from_millis(5)));
        let red = feature(&steps[2]);
        assert_eq!(&red[..4], &[0x07, 0x06, 0x01, 0x01]);
        assert_eq!(red[0x08], colors[0].r);
        assert_eq!(feature(&steps[4])[..4], [0x07, 0x06, 0x01, 0x02]);
        assert_eq!(feature(&steps[4])[0x09], colors[1].g);
        assert_eq!(feature(&steps[6])[..4], [0x07, 0x06, 0x01, 0x03]);
        assert_eq!(feature(&steps[6])[0x95], colors[105].b);

        let extended = feature(&steps[8]);
        assert_eq!(&extended[..4], &[0x07, 0x06, 0x01, 0x04]);
        assert_eq!(extended[0x08], colors[106].r);
        assert_eq!(extended[0x29], colors[106].g);
        assert_eq!(extended[0x32], colors[127].b);
    }

    #[test]
    fn elite_static_never_sends_direct_packets() {
        let steps = steps_for(Model::AlloyElite, "Static", ModeChoice::new("Static"));

        for step in &steps {
            if let Step::Feature(report) = step {
                assert_ne!(report[1], 0x16);
                assert!(report[1] == 0x02 || report[1] == 0x06);
            }
        }
    }

    /// `HyperxKeyboard` owns a hidraw node, so this checks the step lists
    /// `set_mode` and `set_colors` are built from. The keyboard keeps no
    /// host-side state: `set_colors` is always the complete Direct frame,
    /// which the firmware shows in place of an onboard effect.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        for model in ALL_MODELS {
            let colors = ramp(led_count(model));
            let direct = build_frame(model, CoreLayout::Ansi, &colors);

            for mode in mode_list(model).iter().filter(|mode| mode.name != "Direct") {
                let settings = mode.defaults.clone();
                let mode_steps =
                    mode_steps(model, CoreLayout::Ansi, mode, &settings, &colors).unwrap();

                // The effect steps are not the Direct frame; `set_colors`
                // builds that frame from the colours alone (no device state),
                // so after an effect it sends what a fresh device sends
                assert_ne!(mode_steps, direct, "{model:?} {}", mode.name);
            }
        }

        // Alloy Elite: the live frame uses the direct packet 0x16 only
        let colors = ramp(led_count(Model::AlloyElite));
        let frame = build_frame(Model::AlloyElite, CoreLayout::Ansi, &colors);
        assert!(frame.iter().any(|step| matches!(step, Step::Feature(_))));

        for step in &frame {
            if let Step::Feature(report) = step {
                assert_eq!(report[1], 0x16);
            }
        }
    }

    #[test]
    fn single_mode_devices_reject_other_modes() {
        let fake = ModeInfo::new("Static", 1);
        let result = mode_steps(
            Model::AlloyElite2,
            CoreLayout::Ansi,
            &fake,
            &ModeSettings::default(),
            &[],
        );
        assert!(result.is_err());
    }
}
