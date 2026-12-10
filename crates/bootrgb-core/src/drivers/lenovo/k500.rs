// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Lenovo Legion K500 keyboard: OpenRGB `LenovoK500Controller` and
//! `RGBController_LenovoK500`.
//!
//! Matching: Lenovo 0x17EF, product 0x60D5, interface 3 (OpenRGB
//! `REGISTER_HID_DETECTOR_I`). Detection sends nothing (as in OpenRGB).
//!
//! The K500 has no direct mode and no per-key colours. OpenRGB offers
//! "Static" (one colour) and "Custom", a key mask with a single colour for
//! all lit keys. `set_colors` uses, per OpenRGB's `SetMode`:
//! - Static (0x01) when all 104 colours are equal;
//! - Custom (0x06) otherwise: the first non-black colour lights every key
//!   whose colour is not black, black keys stay dark. Keys with other
//!   colours show that first colour (a hardware limit OpenRGB shares).
//!
//! Each update is the feature report `[0x00, 0x14, 0x00, 0x5A, 0 x5]`
//! followed by a 65-byte output report `[0x00, 0x01, mode, brightness 2,
//! speed 3, 0 ..., palette at 0x11, key mask at 0x31]`.
//!
//! Modes (OpenRGB order and values 0x01-0x0B): "Static", "Spiral",
//! "Laser", "Drifting", "Fading Trace", "Breathing", "Custom" (per-LED key
//! mask, see above), "Breathing (Rainbow)", "Starlight", "Starlight (Dual
//! Colors)" and "Surfing", all with brightness 0-2 and speed 0-3. `set_mode`
//! sends the same two reports with the mode's value, brightness and speed;
//! mode colours go to palette slots 0x11, 0x15 and 0x19, "Custom" sends the
//! key mask of the per-LED colours. OpenRGB's `DeviceUpdateLEDs` for Custom
//! sends the same report again (it only differs in which colour it picks
//! after an edit of one key), so it is sent once.
//!
//! OpenRGB marks every K500 mode "automatic save": the keyboard keeps the
//! last mode itself. There is no separate save command and none is sent,
//! but every update (`set_colors` and `set_mode`) is retained by the
//! keyboard firmware.

use super::tables::K500_KEY_NAMES;
use super::{
    check_color_count, device_info, import_hid, mode_at, open_matching, send_feature, write_output,
    HidIo, Registration, LENOVO_VID,
};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "lenovo_k500";

/// OpenRGB `LenovoK500ControllerDetect.cpp`.
pub(super) const REGISTRATIONS: &[Registration] = &[Registration {
    name: "Lenovo Legion K500",
    vendor_id: LENOVO_VID,
    product_id: 0x60D5,
    interface: Some(3),
    usage: None,
}];

const LED_COUNT: usize = K500_KEY_NAMES.len();
pub const DATA_SIZE: usize = 64;
const MODE_STATIC: u8 = 0x01;
const MODE_SPIRAL: u8 = 0x02;
const MODE_LASER: u8 = 0x03;
const MODE_DRIFTING: u8 = 0x04;
const MODE_FADING_TRACE: u8 = 0x05;
const MODE_CUSTOMIZE: u8 = 0x06;
const MODE_BREATHING: u8 = 0x07;
const MODE_BREATHING_RAINBOW: u8 = 0x08;
const MODE_STARLIGHT: u8 = 0x09;
const MODE_STARLIGHT_DUAL: u8 = 0x0A;
const MODE_SURFING: u8 = 0x0B;
const BRIGHTNESS_MIN: u8 = 0;
const BRIGHTNESS_MAX: u8 = 2;
const BRIGHTNESS_DEFAULT: u8 = 2;
const SPEED_MIN: u8 = 0;
const SPEED_MAX: u8 = 3;
const SPEED_DEFAULT: u8 = 3;
const PALETTE_OFFSET: usize = 0x11;
const MASK_OFFSET: usize = 0x31;

/// OpenRGB `default_palette`, copied to byte 0x11 of every mode report.
const DEFAULT_PALETTE: [u8; 30] = [
    0xff, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0x00, 0x00, 0xff, 0x00, 0x00, 0x00, 0x00, 0xff, 0x00,
    0xff, 0x00, 0xff, 0x00, 0xff, 0x00, 0xff, 0xff, 0x00, 0x00, 0x00, 0xff, 0xff, 0x00,
];

/// OpenRGB `k500_matrix`: (mask byte, bit) of every key in LED order.
#[rustfmt::skip]
const KEY_BITS: [(u8, u8); LED_COUNT] = [
    (0, 0), (0, 1), (0, 2), (0, 3), (0, 4), (0, 5), (0, 6), (0, 7),
    (1, 0), (1, 1), (1, 2), (1, 3), (1, 4), (1, 5), (1, 6), (1, 7),
    (2, 0), (2, 1), (2, 2), (2, 3), (2, 4), (2, 5), (2, 6), (2, 7),
    (3, 0), (3, 1), (3, 2), (3, 3), (3, 4), (3, 5), (3, 6), (3, 7),
    (7, 6), (12, 0), (12, 5), (13, 1), (14, 0),
    (4, 0), (4, 1), (4, 2), (4, 3), (4, 4), (4, 5), (4, 6), (4, 7),
    (5, 0), (5, 1), (5, 2), (5, 3), (5, 4), (5, 5), (5, 6), (5, 7),
    (7, 7), (12, 1), (12, 6), (13, 2), (14, 1),
    (6, 0), (6, 1), (6, 2), (6, 3), (6, 4), (6, 5), (6, 6), (6, 7),
    (7, 0), (7, 1), (7, 2), (7, 3), (7, 4), (12, 2), (12, 7), (13, 3),
    (8, 0), (8, 1), (8, 2), (8, 3), (8, 4), (8, 5), (8, 6), (8, 7),
    (9, 0), (9, 1), (9, 2), (9, 3), (9, 6), (12, 3), (13, 0), (13, 4), (14, 3),
    (10, 0), (10, 1), (10, 2), (10, 5), (11, 0), (11, 1), (11, 2), (11, 3),
    (11, 6), (11, 7), (9, 7), (12, 4), (13, 5),
];

/// The feature report OpenRGB sends before every mode report.
pub fn prepare_report() -> [u8; 9] {
    [0x00, 0x14, 0x00, 0x5A, 0, 0, 0, 0, 0]
}

/// OpenRGB `LenovoK500Controller::SetMode`: the output report for `mode`.
/// Custom lights every key whose colour in `colors` is not black with the
/// first non-black colour; the other modes put up to three mode colours
/// into the palette.
pub fn k500_report(mode: u8, colors: &[Rgb], brightness: u8, speed: u8) -> [u8; DATA_SIZE + 1] {
    let mut report = [0u8; DATA_SIZE + 1];
    report[1] = 0x01;
    report[2] = mode;
    report[3] = brightness;
    report[4] = speed;
    report[PALETTE_OFFSET..PALETTE_OFFSET + DEFAULT_PALETTE.len()]
        .copy_from_slice(&DEFAULT_PALETTE);

    if mode == MODE_CUSTOMIZE {
        let lit = || {
            colors
                .iter()
                .take(LED_COUNT)
                .copied()
                .enumerate()
                .filter(|&(_, color)| color != Rgb::BLACK)
        };

        for (index, _) in lit() {
            let (byte, bit) = KEY_BITS[index];
            report[MASK_OFFSET + usize::from(byte)] |= 1 << bit;
        }

        let color = lit().map(|(_, color)| color).next().unwrap_or(Rgb::BLACK);
        report[PALETTE_OFFSET..PALETTE_OFFSET + 3].copy_from_slice(&[color.r, color.g, color.b]);
    } else {
        for (slot, color) in colors.iter().take(3).enumerate() {
            let offset = PALETTE_OFFSET + slot * 4;
            report[offset..offset + 3].copy_from_slice(&[color.r, color.g, color.b]);
        }
    }

    report
}

/// The report `set_colors` sends: Static when all colours are equal,
/// otherwise Custom, both at the default brightness and speed.
pub fn mode_report(colors: &[Rgb]) -> [u8; DATA_SIZE + 1] {
    let first = colors.first().copied().unwrap_or(Rgb::BLACK);

    if colors.iter().all(|&color| color == first) {
        k500_report(MODE_STATIC, &[first], BRIGHTNESS_DEFAULT, SPEED_DEFAULT)
    } else {
        k500_report(MODE_CUSTOMIZE, colors, BRIGHTNESS_DEFAULT, SPEED_DEFAULT)
    }
}

/// OpenRGB `RGBController_LenovoK500`'s modes.
fn k500_modes() -> Vec<ModeInfo> {
    let mode = |name: &str, value: u8| {
        ModeInfo::new(name, value.into())
            .with_brightness(
                BRIGHTNESS_MIN.into(),
                BRIGHTNESS_MAX.into(),
                BRIGHTNESS_DEFAULT.into(),
            )
            .with_speed(SPEED_MIN.into(), SPEED_MAX.into(), SPEED_DEFAULT.into())
            .with_flags(ModeFlags::AUTOMATIC_SAVE)
    };
    let one_color = |name: &str, value: u8| mode(name, value).with_mode_colors(1, 1, &[Rgb::BLACK]);

    vec![
        one_color("Static", MODE_STATIC),
        mode("Spiral", MODE_SPIRAL),
        mode("Laser", MODE_LASER),
        mode("Drifting", MODE_DRIFTING),
        one_color("Fading Trace", MODE_FADING_TRACE),
        one_color("Breathing", MODE_BREATHING),
        mode("Custom", MODE_CUSTOMIZE).with_per_led_colors(),
        mode("Breathing (Rainbow)", MODE_BREATHING_RAINBOW),
        one_color("Starlight", MODE_STARLIGHT),
        mode("Starlight (Dual Colors)", MODE_STARLIGHT_DUAL).with_mode_colors(
            2,
            2,
            &[Rgb::BLACK, Rgb::BLACK],
        ),
        mode("Surfing", MODE_SURFING),
    ]
}

pub(super) struct LenovoK500;

impl Driver for LenovoK500 {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, entry, hid) in open_matching(ctx, REGISTRATIONS) {
            let zones = vec![ZoneInfo::fixed("Keyboard", LED_COUNT)];
            ctx.log(format!("{}: {}", node.path.display(), entry.name));
            devices.push(Box::new(K500Device {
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

struct K500Device {
    info: DeviceInfo,
    io: Box<dyn HidIo>,
}

impl Device for K500Device {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors.len())?;
        send_feature(self.io.as_mut(), &prepare_report(), "K500 prepare report")?;
        write_output(self.io.as_mut(), &mode_report(colors), "K500 mode")
    }

    fn modes(&self) -> Vec<ModeInfo> {
        k500_modes()
    }

    /// OpenRGB `DeviceUpdateMode`: the prepare report, then the mode report
    /// with the per-LED colours (Custom) or the mode colours.
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_at(&self.info, self.modes(), index)?;
        let value = mode.value as u8;
        let mode_colors = if value == MODE_CUSTOMIZE {
            check_color_count(&self.info, colors.len())?;
            colors
        } else {
            &settings.colors
        };
        let report = k500_report(
            value,
            mode_colors,
            settings.brightness as u8,
            settings.speed as u8,
        );

        send_feature(self.io.as_mut(), &prepare_report(), "K500 prepare report")?;
        write_output(self.io.as_mut(), &report, "K500 mode")
    }
}

#[cfg(test)]
mod tests {
    use super::super::test_support::{MockIo, Sent};
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice};
    use std::collections::HashSet;

    #[test]
    fn key_bits_are_unique() {
        let unique: HashSet<(u8, u8)> = KEY_BITS.iter().copied().collect();

        assert_eq!(unique.len(), LED_COUNT);
        assert!(KEY_BITS.iter().all(|&(byte, bit)| byte < 16 && bit < 8));
        assert_eq!(K500_KEY_NAMES[0], "Key: Escape");
        assert_eq!(K500_KEY_NAMES[LED_COUNT - 1], "Key: Number Pad .");
    }

    #[test]
    fn uniform_colours_use_static() {
        let report = mode_report(&[Rgb::new(10, 20, 30); LED_COUNT]);

        assert_eq!(&report[..5], &[0x00, 0x01, MODE_STATIC, 2, 3]);
        assert_eq!(&report[0x11..0x14], &[10, 20, 30]);
        assert_eq!(&report[0x14..0x2F], &DEFAULT_PALETTE[3..]);
        assert!(report[MASK_OFFSET..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn mixed_colours_use_the_custom_mask() {
        let mut colors = vec![Rgb::BLACK; LED_COUNT];
        colors[0] = Rgb::new(1, 2, 3); // Escape: byte 0 bit 0
        colors[32] = Rgb::new(9, 9, 9); // Page Up: byte 7 bit 6
        colors[103] = Rgb::new(1, 2, 3); // Number pad period: byte 13 bit 5
        let report = mode_report(&colors);

        assert_eq!(report[2], MODE_CUSTOMIZE);
        assert_eq!(&report[0x11..0x14], &[1, 2, 3]);
        assert_eq!(report[MASK_OFFSET], 0x01);
        assert_eq!(report[MASK_OFFSET + 7], 0x40);
        assert_eq!(report[MASK_OFFSET + 13], 0x20);
        assert_eq!(report.len(), 65);
    }

    fn device(mock: &MockIo) -> K500Device {
        let node = super::super::tests::node(LENOVO_VID, 0x60D5, Some(3), &[]);
        K500Device {
            info: device_info(
                &node,
                "Lenovo Legion K500",
                DeviceKind::Keyboard,
                DRIVER_NAME,
                vec![ZoneInfo::fixed("Keyboard", LED_COUNT)],
            ),
            io: Box::new(mock.clone()),
        }
    }

    #[test]
    fn set_colors_sends_prepare_then_mode() {
        let mock = MockIo::default();
        let mut device = device(&mock);
        let colors = vec![Rgb::WHITE; LED_COUNT];

        device.set_colors(&colors).unwrap();
        assert_eq!(
            mock.sent(),
            vec![
                Sent::Feature(prepare_report().to_vec()),
                Sent::Output(mode_report(&colors).to_vec())
            ]
        );
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let mut colors = vec![Rgb::BLACK; LED_COUNT];
        colors[1] = Rgb::new(7, 8, 9);
        colors[2] = Rgb::new(7, 8, 9);

        for (uniform, colors) in [
            (false, colors.clone()),
            (true, vec![Rgb::new(10, 20, 30); LED_COUNT]),
        ] {
            let fresh = MockIo::default();
            device(&fresh).set_colors(&colors).unwrap();

            let mock = MockIo::default();
            let mut device = device(&mock);
            let modes = device.modes();
            let breathing = modes.iter().position(|m| m.name == "Breathing").unwrap();
            let settings = modes[breathing].defaults.clone();

            device.set_mode(breathing, &settings, &colors).unwrap();
            mock.record.lock().unwrap().sent.clear();
            device.set_colors(&colors).unwrap();

            // Prepare report, then Static or Custom at the default speed
            assert_eq!(mock.sent(), fresh.sent());
            let Sent::Output(data) = &mock.sent()[1] else {
                panic!("expected an output report");
            };
            assert_eq!(data[2], if uniform { MODE_STATIC } else { MODE_CUSTOMIZE });
        }
    }

    #[test]
    fn modes_match_openrgb() {
        let modes = k500_modes();
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(values, [1, 2, 3, 4, 5, 7, 6, 8, 9, 10, 11]);
        assert_eq!(modes[6].name, "Custom");
        assert_eq!(modes[6].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[9].colors_max, 2);
        assert!(modes.iter().all(|mode| mode.saves_automatically()
            && (mode.speed_min, mode.speed_max, mode.defaults.speed) == (0, 3, 3)
            && (mode.brightness_min, mode.brightness_max) == (0, 2)));
    }

    fn run(index: usize, choice: &ModeChoice, colors: &[Rgb]) -> Vec<Sent> {
        let mock = MockIo::default();
        let mut device = device(&mock);
        let settings = device.modes()[index].settings(choice);

        device.set_mode(index, &settings, colors).unwrap();
        mock.sent()
    }

    #[test]
    fn dual_starlight_sends_speed_brightness_and_two_colours() {
        let mut choice = ModeChoice::new("Starlight (Dual Colors)");
        choice.speed = Some(1);
        choice.brightness = Some(0);
        choice.colors = Some(vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);
        let sent = run(9, &choice, &[Rgb::WHITE; LED_COUNT]);

        assert_eq!(sent.len(), 2);
        assert_eq!(sent[0], Sent::Feature(prepare_report().to_vec()));
        let Sent::Output(data) = &sent[1] else {
            panic!("expected an output report");
        };
        assert_eq!(&data[..5], &[0, 0x01, 0x0A, 0, 1]);
        assert_eq!(&data[0x11..0x19], &[1, 2, 3, 0x00, 4, 5, 6, 0x00]);
        assert_eq!(&data[0x19..0x2F], &DEFAULT_PALETTE[8..]);
        assert!(data[MASK_OFFSET..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn colourless_mode_keeps_the_default_palette() {
        let sent = run(1, &ModeChoice::new("Spiral"), &[Rgb::WHITE; LED_COUNT]);
        let Sent::Output(data) = &sent[1] else {
            panic!("expected an output report");
        };

        assert_eq!(&data[..5], &[0, 0x01, 0x02, 2, 3]);
        assert_eq!(&data[0x11..0x2F], &DEFAULT_PALETTE);
    }

    #[test]
    fn custom_mode_sends_the_per_led_mask() {
        let mut colors = vec![Rgb::BLACK; LED_COUNT];
        colors[1] = Rgb::new(7, 8, 9); // F1: byte 0 bit 1
        colors[103] = Rgb::new(1, 1, 1); // number pad period: byte 13 bit 5
        let mut choice = ModeChoice::new("Custom");
        choice.brightness = Some(1);
        let sent = run(6, &choice, &colors);
        let Sent::Output(data) = &sent[1] else {
            panic!("expected an output report");
        };

        assert_eq!(&data[..5], &[0, 0x01, MODE_CUSTOMIZE, 1, 3]);
        assert_eq!(&data[0x11..0x14], &[7, 8, 9]);
        assert_eq!(data[MASK_OFFSET], 0x02);
        assert_eq!(data[MASK_OFFSET + 13], 0x20);

        let mock = MockIo::default();
        let mut device = device(&mock);
        let settings = device.modes()[6].settings(&ModeChoice::new("Custom"));
        assert!(device.set_mode(6, &settings, &colors[1..]).is_err());
        assert!(mock.sent().is_empty());
    }
}
