// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Legion 5 (2020-2023) and IdeaPad 4-zone keyboards: OpenRGB
//! `Lenovo4ZoneUSBController` and `RGBController_Lenovo4ZoneUSB`.
//!
//! Matching: ITE 0x048D, usage page 0xFF89 usage 0xCC (OpenRGB
//! `REGISTER_HID_DETECTOR_PU`) with product ids 0xC963 (IdeaPad 3-15ach6,
//! also registered as "Lenovo 5 2021 Ideapad"), 0xC985, 0xC984, 0xC975,
//! 0xC973, 0xC965 and 0xC955. OpenRGB registers 0xC963 twice and so lists
//! such a keyboard twice; bootrgb creates one device, named after the first
//! registration.
//!
//! Detection sends nothing (as in OpenRGB).
//!
//! `set_colors` sends OpenRGB's Direct mode state, one 33-byte feature
//! report: `[0xCC, 0x16, effect 0x01 (static), speed 0x01, brightness,
//! zone 0..3 R G B, 0x00, wave LTR 0, wave RTL 0, 0 ...]`. OpenRGB takes the
//! brightness (1 low, 2 high) from its mode settings, which start at 0;
//! bootrgb always sends 2 (high).
//!
//! Modes (OpenRGB order; the value is the effect byte): "Direct" (static
//! effect 1, brightness), "Breathing" (effect 3, per-LED colours), "Rainbow
//! Wave" (effect 4, left/right) and "Spectrum Cycle" (effect 6), all with
//! brightness 1-2 and, but for Direct, speed 1-4. `set_mode` sends the one
//! report of OpenRGB's `DeviceUpdateMode`, which always carries the four
//! LED colours; Direct is `set_colors` with the chosen brightness. The
//! wave bytes are `left: (1, 0)`, `right: (0, 1)`, OpenRGB's
//! `direction ? 0 : 1`. OpenRGB's `DeviceUpdateLEDs` would send the same
//! report again, so it is sent once.
//!
//! OpenRGB starts every mode at brightness 0 and speed 0, outside the
//! ranges it declares; here the initial brightness is 2 (as `set_colors`
//! sends) and the initial speed 1 (the slowest, the packet's default).
//! The firmware does not save anything (OpenRGB: no save support).

use super::{
    check_color_count, device_info, import_hid, mode_at, open_matching, send_feature, HidIo,
    Registration, ITE_VID,
};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "lenovo_4zone";

const LENOVO_PAGE: u16 = 0xFF89;
const LENOVO_USAGE: u16 = 0xCC;

const fn registration(name: &'static str, product_id: u16) -> Registration {
    Registration {
        name,
        vendor_id: ITE_VID,
        product_id,
        interface: None,
        usage: Some((LENOVO_PAGE, LENOVO_USAGE)),
    }
}

/// OpenRGB `Lenovo4ZoneUSBControllerDetect.cpp`.
pub(super) const REGISTRATIONS: &[Registration] = &[
    registration("Lenovo Ideapad 3-15ach6", 0xC963),
    registration("Lenovo 5 2023", 0xC985),
    registration("Lenovo 5 2023 Ideapad", 0xC984),
    registration("Lenovo 5 2022", 0xC975),
    registration("Lenovo 5 2022 Ideapad", 0xC973),
    registration("Lenovo 5 2021", 0xC965),
    registration("Lenovo 5 2021 Ideapad", 0xC963),
    registration("Lenovo 5 2020", 0xC955),
];

pub const PACKET_SIZE: usize = 33;
const EFFECT_STATIC: u8 = 1;
const EFFECT_BREATH: u8 = 3;
const EFFECT_WAVE: u8 = 4;
const EFFECT_SMOOTH: u8 = 6;
const SPEED_SLOWEST: u8 = 1;
const SPEED_FASTEST: u8 = 4;
const BRIGHTNESS_LOW: u8 = 1;
const BRIGHTNESS_HIGH: u8 = 2;

/// OpenRGB `lenovo_4_zone_leds`.
const LED_NAMES: [&str; 4] = ["Left side", "Left center", "Right center", "Right side"];

/// OpenRGB `Lenovo4ZoneUSBController::setMode`: one `KeyboardState`.
pub fn state_report(
    effect: u8,
    speed: u8,
    brightness: u8,
    colors: &[Rgb; 4],
    wave: (u8, u8),
) -> [u8; PACKET_SIZE] {
    let mut report = [0u8; PACKET_SIZE];
    report[0] = 0xCC;
    report[1] = 0x16;
    report[2] = effect;
    report[3] = speed;
    report[4] = brightness;

    for (index, color) in colors.iter().enumerate() {
        let offset = 5 + index * 3;
        report[offset..offset + 3].copy_from_slice(&[color.r, color.g, color.b]);
    }

    report[18] = wave.0;
    report[19] = wave.1;
    report
}

/// OpenRGB `Lenovo4ZoneUSBController::setMode` for the static effect.
pub fn static_report(colors: &[Rgb; 4], brightness: u8) -> [u8; PACKET_SIZE] {
    state_report(EFFECT_STATIC, SPEED_SLOWEST, brightness, colors, (0, 0))
}

/// OpenRGB `RGBController_Lenovo4ZoneUSB`'s modes.
fn four_zone_modes() -> Vec<ModeInfo> {
    let mode = |name: &str, effect: u8| {
        ModeInfo::new(name, effect.into()).with_brightness(
            BRIGHTNESS_LOW.into(),
            BRIGHTNESS_HIGH.into(),
            BRIGHTNESS_HIGH.into(),
        )
    };
    let timed = |name: &str, effect: u8| {
        mode(name, effect).with_speed(
            SPEED_SLOWEST.into(),
            SPEED_FASTEST.into(),
            SPEED_SLOWEST.into(),
        )
    };

    vec![
        mode("Direct", EFFECT_STATIC).with_per_led_colors(),
        timed("Breathing", EFFECT_BREATH).with_per_led_colors(),
        // OpenRGB: direction = MODE_DIRECTION_LEFT | MODE_DIRECTION_RIGHT (1, right)
        timed("Rainbow Wave", EFFECT_WAVE)
            .with_random_colors()
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Right),
        timed("Spectrum Cycle", EFFECT_SMOOTH).with_random_colors(),
    ]
}

pub(super) struct Lenovo4Zone;

impl Driver for Lenovo4Zone {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, entry, hid) in open_matching(ctx, REGISTRATIONS) {
            let zones = vec![ZoneInfo::fixed("Keyboard", LED_NAMES.len())];
            ctx.log(format!("{}: {}", node.path.display(), entry.name));
            devices.push(Box::new(FourZoneDevice {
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

struct FourZoneDevice {
    info: DeviceInfo,
    io: Box<dyn HidIo>,
}

impl Device for FourZoneDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors.len())?;

        let zones = [colors[0], colors[1], colors[2], colors[3]];
        send_feature(
            self.io.as_mut(),
            &static_report(&zones, BRIGHTNESS_HIGH),
            "4-zone colours",
        )
    }

    fn modes(&self) -> Vec<ModeInfo> {
        four_zone_modes()
    }

    /// OpenRGB `DeviceUpdateMode`: the state for the mode, with the LED
    /// colours (white, the state's default, where none are given for a
    /// mode without per-LED colours).
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_at(&self.info, self.modes(), index)?;
        let effect = mode.value as u8;

        if settings.color_mode == ColorMode::PerLed {
            check_color_count(&self.info, colors.len())?;
        }

        let color = |index: usize| colors.get(index).copied().unwrap_or(Rgb::WHITE);
        let zones = [color(0), color(1), color(2), color(3)];
        let speed = if effect == EFFECT_STATIC {
            SPEED_SLOWEST
        } else {
            settings.speed as u8
        };
        let wave = match (effect, settings.direction) {
            (EFFECT_WAVE, Direction::Left) => (1, 0),
            (EFFECT_WAVE, _) => (0, 1),
            _ => (0, 0),
        };
        let report = state_report(effect, speed, settings.brightness as u8, &zones, wave);

        send_feature(self.io.as_mut(), &report, "4-zone mode")
    }
}

#[cfg(test)]
mod tests {
    use super::super::test_support::{MockIo, Sent};
    use super::*;
    use crate::mode::{check_modes, ModeChoice};

    #[test]
    fn static_report_layout() {
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
        ];
        let report = static_report(&colors, 2);

        assert_eq!(
            &report[..20],
            &[0xCC, 0x16, 1, 1, 2, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 0, 0, 0]
        );
        assert!(report[20..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn duplicate_product_id_resolves_to_the_first_name() {
        let node = super::super::tests::node(ITE_VID, 0xC963, Some(0), &[(0xFF89, 0xCC)]);
        let entry = super::super::registration_for(REGISTRATIONS, &node).unwrap();

        assert_eq!(entry.name, "Lenovo Ideapad 3-15ach6");
        assert_eq!(REGISTRATIONS.len(), 8);
    }

    fn device(mock: &MockIo) -> FourZoneDevice {
        let node = super::super::tests::node(ITE_VID, 0xC965, Some(0), &[(0xFF89, 0xCC)]);
        FourZoneDevice {
            info: device_info(
                &node,
                "Lenovo 5 2021",
                DeviceKind::Keyboard,
                DRIVER_NAME,
                vec![ZoneInfo::fixed("Keyboard", 4)],
            ),
            io: Box::new(mock.clone()),
        }
    }

    #[test]
    fn set_colors_sends_one_feature_report() {
        let mock = MockIo::default();
        let mut device = device(&mock);

        assert!(device.set_colors(&[Rgb::WHITE; 3]).is_err());
        device.set_colors(&[Rgb::WHITE; 4]).unwrap();
        assert_eq!(
            mock.sent(),
            vec![Sent::Feature(static_report(&[Rgb::WHITE; 4], 2).to_vec())]
        );
    }

    #[test]
    fn modes_match_openrgb() {
        let modes = four_zone_modes();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(
            names,
            ["Direct", "Breathing", "Rainbow Wave", "Spectrum Cycle"]
        );
        assert!(!modes[0].has_speed());
        assert_eq!(modes[2].defaults.direction, Direction::Right);
        assert_eq!(modes[2].defaults.color_mode, ColorMode::Random);
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    const COLORS: [Rgb; 4] = [
        Rgb::new(1, 2, 3),
        Rgb::new(4, 5, 6),
        Rgb::new(7, 8, 9),
        Rgb::new(10, 11, 12),
    ];

    fn run(index: usize, choice: &ModeChoice, colors: &[Rgb]) -> Vec<u8> {
        let mock = MockIo::default();
        let mut device = device(&mock);
        let settings = device.modes()[index].settings(choice);

        device.set_mode(index, &settings, colors).unwrap();
        match mock.sent().as_slice() {
            [Sent::Feature(data)] => data.clone(),
            other => panic!("expected one feature report, got {other:?}"),
        }
    }

    #[test]
    fn direct_is_set_colors_with_brightness() {
        assert_eq!(
            run(0, &ModeChoice::new("Direct"), &COLORS),
            static_report(&COLORS, 2).to_vec()
        );

        let mut choice = ModeChoice::new("Direct");
        choice.brightness = Some(1);
        choice.speed = Some(4); // Direct has no speed: stays 1
        assert_eq!(&run(0, &choice, &COLORS)[..5], &[0xCC, 0x16, 1, 1, 1]);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let fresh = MockIo::default();
        device(&fresh).set_colors(&COLORS).unwrap();

        for index in 1..4 {
            let mock = MockIo::default();
            let mut device = device(&mock);
            let settings = device.modes()[index].defaults.clone();

            device.set_mode(index, &settings, &COLORS).unwrap();
            mock.record.lock().unwrap().sent.clear();
            device.set_colors(&COLORS).unwrap();

            // Back to the static effect (0x01) with the colours
            assert_eq!(mock.sent(), fresh.sent(), "mode {index}");
            match mock.sent().as_slice() {
                [Sent::Feature(data)] => assert_eq!(data[2], EFFECT_STATIC),
                other => panic!("expected one feature report, got {other:?}"),
            }
        }
    }

    #[test]
    fn breathing_sends_speed_and_per_led_colours() {
        let mut choice = ModeChoice::new("Breathing");
        choice.speed = Some(3);
        choice.brightness = Some(1);
        let data = run(1, &choice, &COLORS);

        assert_eq!(
            &data[..20],
            &[0xCC, 0x16, 3, 3, 1, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 0, 0, 0]
        );
        assert_eq!(data.len(), PACKET_SIZE);
    }

    #[test]
    fn wave_direction_bytes_follow_openrgb() {
        let data = run(2, &ModeChoice::new("Rainbow Wave"), &COLORS);
        assert_eq!(&data[..5], &[0xCC, 0x16, 4, 1, 2]);
        assert_eq!(&data[17..20], &[0, 0, 1]);

        let mut choice = ModeChoice::new("Rainbow Wave");
        choice.direction = Some(Direction::Left);
        choice.speed = Some(4);
        let data = run(2, &choice, &[]);
        assert_eq!(&data[..5], &[0xCC, 0x16, 4, 4, 2]);
        // no colours given: the state's white
        assert!(data[5..17].iter().all(|&byte| byte == 0xFF));
        assert_eq!(&data[17..20], &[0, 1, 0]);

        let data = run(3, &ModeChoice::new("Spectrum Cycle"), &COLORS);
        assert_eq!(&data[..5], &[0xCC, 0x16, 6, 1, 2]);
        assert_eq!(&data[17..20], &[0, 0, 0]);
    }
}
