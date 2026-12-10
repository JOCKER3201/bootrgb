// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Lenovo Legion K510 Mini Pro keyboard: OpenRGB `LenovoK510Controller` and
//! `RGBController_LenovoK510`.
//!
//! Matching: Lenovo 0x17EF, product 0x619A, interface 1, usage page 0xFF1C
//! usage 0x92 (OpenRGB `REGISTER_HID_DETECTOR_IPU`).
//!
//! Detection sends nothing. OpenRGB's constructor reads the current state
//! (output report `[0x04, 0, 0, 0x05, 0x38, ...]` and an input report); it
//! only fills OpenRGB's mode widgets, so bootrgb leaves it out.
//!
//! The keyboard has one zone with one colour and no direct mode;
//! `set_colors` selects OpenRGB's "Static" mode (0x06) with a mode-specific
//! colour: a 64-byte output report `[0x04, 0, 0, 0x06, 0x38, 0 x4, 0x06,
//! brightness 2, speed 2, 0x01, 0x00, R, G, B, 0 ...]`. Byte 0x0C is 0x01
//! because OpenRGB's Static mode keeps the default direction (left), which
//! it encodes as 0x01.
//!
//! Modes (OpenRGB order and values 0x01-0x12, brightness 0-2, speed 4
//! (slowest) to 0 (fastest)): "Corrugated", "Cloud", "Serpentine",
//! "Spectrum Cycle", "Breathing", "Static", "Reaction", "Ripples",
//! "Traverse", "Stars", "Flowers", "Rainbow Wave", "Wave", "Cartoon",
//! "Rain", "Scan", "Surmount" and "Speed". `set_mode` sends the one report
//! of OpenRGB's `SetMode`: byte 0x0C is 0x01 for the directions left and up
//! (also for modes without a direction, whose initial direction is left),
//! byte 0x0D is 0x00 with the mode colour at 0x0E for mode-specific
//! colours and 0x01 (automatic colours) otherwise. Modes without speed
//! ("Static", "Scan") send OpenRGB's unset speed 0; `set_colors` keeps
//! sending speed 2.
//!
//! Deviations from OpenRGB:
//! - OpenRGB's constructor reads the active mode back and makes its
//!   settings the initial ones; detection sends nothing here, so the
//!   initial settings are the constructor's.
//! - OpenRGB gives the mode colours no `colors_min`/`colors_max`; here
//!   they are 1, the resized count.
//! - "Rainbow Wave" (up/down only) starts at OpenRGB's direction 0 (left),
//!   which this API cannot offer for an up/down mode; it starts at up,
//!   which sends the same byte (0x0C = 0x01).
//!
//! OpenRGB marks every K510 mode "automatic save": the keyboard keeps the
//! last mode itself, so every `set_colors` and `set_mode` write is
//! retained. No separate save command exists or is sent.

use super::{
    check_color_count, device_info, import_hid, mode_at, open_matching, write_output, HidIo,
    Registration, LENOVO_VID,
};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "lenovo_k510";

/// OpenRGB `LenovoK510ControllerDetect.cpp`.
pub(super) const REGISTRATIONS: &[Registration] = &[Registration {
    name: "Lenovo Legion K510 Mini Pro",
    vendor_id: LENOVO_VID,
    product_id: 0x619A,
    interface: Some(0x01),
    usage: Some((0xFF1C, 0x0092)),
}];

pub const DATA_SIZE: usize = 64;
const MODE_CORRUGATED: u8 = 0x01;
const MODE_CLOUD: u8 = 0x02;
const MODE_SERPENTINE: u8 = 0x03;
const MODE_SPECTRUM: u8 = 0x04;
const MODE_BREATH: u8 = 0x05;
const MODE_NORMAL: u8 = 0x06;
const MODE_REACTION: u8 = 0x07;
const MODE_RIPPLES: u8 = 0x08;
const MODE_TRAVERSE: u8 = 0x09;
const MODE_STARS: u8 = 0x0A;
const MODE_FLOWERS: u8 = 0x0B;
const MODE_ROLL: u8 = 0x0C;
const MODE_WAVE: u8 = 0x0D;
const MODE_CARTOON: u8 = 0x0E;
const MODE_RAIN: u8 = 0x0F;
const MODE_SCAN: u8 = 0x10;
const MODE_SURMOUNT: u8 = 0x11;
const MODE_SPEED: u8 = 0x12;
const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u32 = 2;
const BRIGHTNESS_DEFAULT: u8 = 2;
/// The lower the speed value, the faster the animation.
const SPEED_MIN: u32 = 4;
const SPEED_MAX: u32 = 0;
const SPEED_DEFAULT: u8 = 2;

/// OpenRGB `LenovoK510Controller::SetMode`.
pub fn mode_report(
    mode: u8,
    brightness: u8,
    speed: u8,
    direction: Direction,
    color: Option<Rgb>,
) -> [u8; DATA_SIZE] {
    let mut report = [0u8; DATA_SIZE];
    report[0x00] = 0x04;
    // magic bytes that trigger an LED update
    report[0x03] = 0x06;
    report[0x04] = 0x38;
    report[0x09] = mode;
    report[0x0A] = brightness;
    report[0x0B] = speed;

    if matches!(direction, Direction::Up | Direction::Left) {
        // reverses the animation
        report[0x0C] = 0x01;
    }

    match color {
        Some(color) => {
            report[0x0D] = 0x00;
            report[0x0E] = color.r;
            report[0x0F] = color.g;
            report[0x10] = color.b;
        }
        // automatic colours
        None => report[0x0D] = 0x01,
    }

    report
}

/// OpenRGB `LenovoK510Controller::SetMode` for Static with a mode-specific
/// colour.
pub fn static_report(color: Rgb) -> [u8; DATA_SIZE] {
    mode_report(
        MODE_NORMAL,
        BRIGHTNESS_DEFAULT,
        SPEED_DEFAULT,
        Direction::Left,
        Some(color),
    )
}

/// OpenRGB `RGBController_LenovoK510`'s modes.
fn k510_modes() -> Vec<ModeInfo> {
    let base = |name: &str, value: u8| {
        ModeInfo::new(name, value.into())
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_DEFAULT.into())
            .with_flags(ModeFlags::AUTOMATIC_SAVE)
    };
    let timed = |name: &str, value: u8| {
        base(name, value).with_speed(SPEED_MIN, SPEED_MAX, SPEED_DEFAULT.into())
    };
    // a mode colour or random colours, random first
    let colored = |mode: ModeInfo| {
        mode.with_mode_colors(1, 1, &[Rgb::BLACK])
            .with_random_colors()
            .with_color_mode(ColorMode::Random)
    };
    let left_right =
        |mode: ModeInfo| mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Left);

    vec![
        left_right(colored(timed("Corrugated", MODE_CORRUGATED))),
        left_right(colored(timed("Cloud", MODE_CLOUD))),
        left_right(colored(timed("Serpentine", MODE_SERPENTINE))),
        timed("Spectrum Cycle", MODE_SPECTRUM),
        colored(timed("Breathing", MODE_BREATH)),
        colored(base("Static", MODE_NORMAL)),
        colored(timed("Reaction", MODE_REACTION)),
        colored(timed("Ripples", MODE_RIPPLES)),
        colored(timed("Traverse", MODE_TRAVERSE)),
        colored(timed("Stars", MODE_STARS)),
        timed("Flowers", MODE_FLOWERS).with_random_colors(),
        timed("Rainbow Wave", MODE_ROLL).with_directions(ModeFlags::DIRECTION_UD, Direction::Up),
        colored(timed("Wave", MODE_WAVE)),
        colored(timed("Cartoon", MODE_CARTOON)),
        colored(timed("Rain", MODE_RAIN)),
        base("Scan", MODE_SCAN),
        // OpenRGB sets the speed flag but no speed range or initial speed
        base("Surmount", MODE_SURMOUNT).with_speed(0, 0, 0),
        left_right(timed("Speed", MODE_SPEED)),
    ]
}

pub(super) struct LenovoK510;

impl Driver for LenovoK510 {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, entry, hid) in open_matching(ctx, REGISTRATIONS) {
            let zones = vec![ZoneInfo::fixed("Keyboard", 1)];
            ctx.log(format!("{}: {}", node.path.display(), entry.name));
            devices.push(Box::new(K510Device {
                info: device_info(&node, entry.name, DeviceKind::Keyboard, DRIVER_NAME, zones),
                io: Box::new(hid),
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, REGISTRATIONS)
    }
}

struct K510Device {
    info: DeviceInfo,
    io: Box<dyn HidIo>,
}

impl Device for K510Device {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors.len())?;
        write_output(self.io.as_mut(), &static_report(colors[0]), "K510 mode")
    }

    fn modes(&self) -> Vec<ModeInfo> {
        k510_modes()
    }

    /// OpenRGB `DeviceUpdateMode` (the K510 has no `DeviceUpdateLEDs`).
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_at(&self.info, self.modes(), index)?;
        let color = (settings.color_mode == ColorMode::ModeSpecific)
            .then(|| settings.colors.first().copied().unwrap_or(Rgb::BLACK));
        let report = mode_report(
            mode.value as u8,
            settings.brightness as u8,
            settings.speed as u8,
            settings.direction,
            color,
        );

        write_output(self.io.as_mut(), &report, "K510 mode")
    }
}

#[cfg(test)]
mod tests {
    use super::super::test_support::{MockIo, Sent};
    use super::*;
    use crate::mode::{check_modes, ModeChoice};

    #[test]
    fn static_report_layout() {
        let report = static_report(Rgb::new(0x11, 0x22, 0x33));

        assert_eq!(
            &report[..0x12],
            &[0x04, 0, 0, 0x06, 0x38, 0, 0, 0, 0, 0x06, 2, 2, 1, 0, 0x11, 0x22, 0x33, 0]
        );
        assert!(report[0x11..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn matching_needs_interface_and_usage() {
        let entry = &REGISTRATIONS[0];

        assert!(entry.matches(&super::super::tests::node(
            LENOVO_VID,
            0x619A,
            Some(1),
            &[(0xFF1C, 0x92)]
        )));
        assert!(!entry.matches(&super::super::tests::node(
            LENOVO_VID,
            0x619A,
            Some(0),
            &[(0xFF1C, 0x92)]
        )));
    }

    fn device(mock: &MockIo) -> K510Device {
        let node = super::super::tests::node(LENOVO_VID, 0x619A, Some(1), &[(0xFF1C, 0x92)]);
        K510Device {
            info: device_info(
                &node,
                "Lenovo Legion K510 Mini Pro",
                DeviceKind::Keyboard,
                DRIVER_NAME,
                vec![ZoneInfo::fixed("Keyboard", 1)],
            ),
            io: Box::new(mock.clone()),
        }
    }

    #[test]
    fn set_colors_writes_one_report() {
        let mock = MockIo::default();
        let mut device = device(&mock);

        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        assert_eq!(
            mock.sent(),
            vec![Sent::Output(static_report(Rgb::new(1, 2, 3)).to_vec())]
        );
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(1, 2, 3);
        let fresh = MockIo::default();
        device(&fresh).set_colors(&[color]).unwrap();

        for name in ["Breathing", "Spectrum Cycle", "Rainbow Wave"] {
            let mock = MockIo::default();
            let mut device = device(&mock);
            let modes = device.modes();
            let index = modes.iter().position(|mode| mode.name == name).unwrap();
            let settings = modes[index].defaults.clone();

            device.set_mode(index, &settings, &[color]).unwrap();
            mock.record.lock().unwrap().sent.clear();
            device.set_colors(&[color]).unwrap();

            // Static (0x06) with the colour
            assert_eq!(mock.sent(), fresh.sent(), "{name}");
            let Sent::Output(data) = &mock.sent()[0] else {
                panic!("expected an output report");
            };
            assert_eq!(data[0x09], MODE_NORMAL);
        }
    }

    #[test]
    fn modes_match_openrgb() {
        let modes = k510_modes();
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(values, (1..=0x12).collect::<Vec<u32>>());
        assert!(modes.iter().all(ModeInfo::saves_automatically));
        assert_eq!(modes[0].defaults.color_mode, ColorMode::Random);
        assert_eq!(
            modes[0].color_modes(),
            vec![ColorMode::ModeSpecific, ColorMode::Random]
        );
        assert_eq!(modes[3].color_modes(), vec![ColorMode::None]);
        assert_eq!(modes[10].color_modes(), vec![ColorMode::Random]);
        assert_eq!(modes[11].directions(), vec![Direction::Up, Direction::Down]);
        assert!(!modes[5].has_speed() && !modes[15].has_speed());
        assert_eq!((modes[0].speed_min, modes[0].speed_max), (4, 0));
    }

    fn run(index: usize, choice: &ModeChoice) -> Vec<u8> {
        let mock = MockIo::default();
        let mut device = device(&mock);
        let settings = device.modes()[index].settings(choice);

        device.set_mode(index, &settings, &[Rgb::WHITE]).unwrap();
        match mock.sent().as_slice() {
            [Sent::Output(data)] => data.clone(),
            other => panic!("expected one output report, got {other:?}"),
        }
    }

    #[test]
    fn mode_colour_speed_brightness_and_direction() {
        let mut choice = ModeChoice::new("Corrugated");
        choice.speed = Some(1);
        choice.brightness = Some(1);
        choice.direction = Some(Direction::Right);
        choice.color_mode = Some(ColorMode::ModeSpecific);
        choice.colors = Some(vec![Rgb::new(0x11, 0x22, 0x33)]);
        let data = run(0, &choice);

        assert_eq!(
            &data[..0x12],
            &[0x04, 0, 0, 0x06, 0x38, 0, 0, 0, 0, 0x01, 1, 1, 0, 0, 0x11, 0x22, 0x33, 0]
        );
        assert_eq!(data.len(), DATA_SIZE);
    }

    #[test]
    fn random_colours_and_initial_direction() {
        let data = run(0, &ModeChoice::new("Corrugated"));
        assert_eq!(&data[0x09..0x11], &[0x01, 2, 2, 0x01, 0x01, 0, 0, 0]);

        let mut choice = ModeChoice::new("Rainbow Wave");
        choice.direction = Some(Direction::Down);
        let data = run(11, &choice);
        assert_eq!(&data[0x09..0x0E], &[0x0C, 2, 2, 0x00, 0x01]);

        // Static has no speed: OpenRGB sends its unset speed 0 (set_colors
        // keeps sending 2)
        let mut choice = ModeChoice::new("Static");
        choice.color_mode = Some(ColorMode::ModeSpecific);
        choice.colors = Some(vec![Rgb::new(1, 2, 3)]);
        let data = run(5, &choice);
        assert_eq!(&data[0x09..0x11], &[0x06, 2, 0, 0x01, 0x00, 1, 2, 3]);

        // Scan has no speed: OpenRGB sends its unset speed 0
        let data = run(15, &ModeChoice::new("Scan"));
        assert_eq!(&data[0x09..0x0E], &[0x10, 2, 0, 0x01, 0x01]);
    }
}
