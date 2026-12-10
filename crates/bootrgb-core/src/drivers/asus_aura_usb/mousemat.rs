// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS ROG Balteus and Balteus Qi mousemats (OpenRGB
//! `AuraMousematController`, `RGBController_AuraMousemat`).
//!
//! One "Mousemat" zone of 15 LEDs. Detection sends nothing (OpenRGB's
//! version query only fills in the version string). Colours (OpenRGB
//! Direct): one 65-byte report `[0xEE, 0xC0, 0x81, 0x00, 0x00, (0x00, R, G,
//! B) x 15]`.
//!
//! Modes (OpenRGB `DeviceUpdateMode`): Direct sends the colours as above;
//! the effects send one report `[0xEE, 0x51, 0x28, 0x00, 0x00, mode, speed,
//! brightness, pattern, 0x00, (R, G, B) x mode colours]`, where `pattern`
//! encodes the colour count, random colours or the direction as in
//! OpenRGB. OpenRGB marks the effects `MODE_FLAG_MANUAL_SAVE`; that flag and
//! its `SaveMode` `[0xEE, 0x50, 0x03]` are never ported.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::{detect_nodes, device_info, import_hid, open, pu, write, Entry, Transport};

const NAME: &str = "asus_aura_usb_mousemat";
const LEDS: usize = 15;

pub(super) const ENTRIES: [Entry; 2] = [
    pu("ASUS ROG Balteus", 0x1891, 0xFF06, 1),
    pu("ASUS ROG Balteus Qi", 0x1890, 0xFF06, 1),
];

const MODE_STATIC: u32 = 0;
const MODE_BREATHING: u32 = 1;
const MODE_COLOR_CYCLE: u32 = 2;
const MODE_WAVE: u32 = 3;
const MODE_WAVE_PLANE: u32 = 4;
const MODE_COMET: u32 = 5;
const MODE_GLOWING_YOYO: u32 = 6;
const MODE_CROSS: u32 = 7;
const MODE_STARRY_NIGHT: u32 = 8;
const MODE_DIRECT: u32 = 0xFF;

const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u32 = 4;
const BRIGHTNESS_DEFAULT: u32 = 4;
const SPEED_MIN: u32 = 127;
const SPEED_MAX: u32 = 0;

/// The modes of `RGBController_AuraMousemat`.
fn mousemat_modes() -> Vec<ModeInfo> {
    let black = |count: usize| vec![Rgb::BLACK; count];
    let effect = |name: &str, value: u32, speed: u32| {
        ModeInfo::new(name, value)
            .with_speed(SPEED_MIN, SPEED_MAX, speed)
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_DEFAULT)
    };

    vec![
        ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors(),
        ModeInfo::new("Static", MODE_STATIC)
            .with_mode_colors(1, 1, &black(1))
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_DEFAULT),
        // OpenRGB's initial colour mode is `MODE_COLORS_MODE_SPECIFIC |
        // MODE_COLORS_RANDOM`, which equals `MODE_COLORS_RANDOM`.
        effect("Breathing", MODE_BREATHING, 1)
            .with_mode_colors(1, 2, &black(1))
            .with_random_colors()
            .with_color_mode(ColorMode::Random),
        effect("Color Cycle", MODE_COLOR_CYCLE, 1),
        effect("Wave", MODE_WAVE, 14)
            .with_mode_colors(7, 7, &black(7))
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        effect("Wave Plane", MODE_WAVE_PLANE, 2).with_directions(
            ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD,
            Direction::Left,
        ),
        effect("Comet", MODE_COMET, 2)
            .with_mode_colors(1, 1, &black(1))
            .with_directions(
                ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_HV,
                Direction::Left,
            ),
        effect("Glowing Yoyo", MODE_GLOWING_YOYO, 4)
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        effect("Cross", MODE_CROSS, 12).with_mode_colors(2, 2, &black(2)),
        effect("Starry Night", MODE_STARRY_NIGHT, 2)
            .with_mode_colors(2, 2, &black(2))
            .with_random_colors()
            .with_color_mode(ColorMode::Random),
    ]
}

/// The `pattern` byte of `RGBController_AuraMousemat::DeviceUpdateMode`.
fn pattern(mode: u32, settings: &ModeSettings) -> u8 {
    let random = settings.color_mode == ColorMode::Random;
    let direction = settings.direction.openrgb_value();

    match mode {
        MODE_BREATHING if random => 2,
        MODE_BREATHING => settings.colors.len().saturating_sub(1) as u8,
        MODE_WAVE => (settings.colors.len() as u32 * 16 + direction) as u8,
        MODE_WAVE_PLANE => match settings.direction {
            Direction::Left => 2,
            Direction::Right => 3,
            Direction::Up => 0,
            Direction::Down => 1,
            _ => 0,
        },
        MODE_COMET => match settings.direction {
            Direction::Horizontal | Direction::Vertical => 2,
            _ => direction as u8,
        },
        MODE_GLOWING_YOYO => direction as u8,
        MODE_STARRY_NIGHT => 16 + u8::from(random),
        _ => 255,
    }
}

/// OpenRGB `UpdateDevice`.
fn effect_packet(mode: u8, colors: &[Rgb], speed: u8, brightness: u8, pattern: u8) -> [u8; 65] {
    let mut packet = [0u8; 65];
    packet[0] = 0xEE;
    packet[1] = 0x51;
    packet[2] = 0x28;
    packet[5] = mode;
    packet[6] = speed;
    packet[7] = brightness;
    packet[8] = pattern;

    for (index, color) in colors.iter().take(18).enumerate() {
        packet[0x0A + index * 3] = color.r;
        packet[0x0B + index * 3] = color.g;
        packet[0x0C + index * 3] = color.b;
    }

    packet
}

/// OpenRGB `UpdateLeds`.
fn leds_packet(colors: &[Rgb]) -> [u8; 65] {
    let mut packet = [0u8; 65];
    packet[0] = 0xEE;
    packet[1] = 0xC0;
    packet[2] = 0x81;

    for (index, color) in colors.iter().take(LEDS).enumerate() {
        packet[5 + index * 4] = 0x00;
        packet[6 + index * 4] = color.r;
        packet[7 + index * 4] = color.g;
        packet[8 + index * 4] = color.b;
    }

    packet
}

struct Mousemat<T: Transport> {
    info: DeviceInfo,
    io: T,
}

impl<T: Transport> Device for Mousemat<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() < LEDS {
            return Err(Error::protocol(format!(
                "{}: too few colours",
                self.info.name
            )));
        }

        write(&mut self.io, &leds_packet(colors), "ASUS mousemat: direct")
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mousemat_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mousemat_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("no mode {index}")))?;

        if mode.value == MODE_DIRECT {
            return self.set_colors(colors);
        }

        let packet = effect_packet(
            mode.value as u8,
            &settings.colors,
            settings.speed as u8,
            settings.brightness as u8,
            pattern(mode.value, settings),
        );
        write(&mut self.io, &packet, "ASUS mousemat: mode")
    }
}

fn build<T: Transport>(io: T, node: &HidDeviceInfo, id: String, name: &str) -> Mousemat<T> {
    let zones = vec![ZoneInfo::fixed("Mousemat", LEDS)];

    Mousemat {
        info: device_info(node, id, name, DeviceKind::Other, NAME, zones),
        io,
    }
}

struct AsusAuraMousemat;

impl Driver for AsusAuraMousemat {
    fn name(&self) -> &'static str {
        NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_nodes(ctx, &ENTRIES, |ctx, node, entry, id| {
            let io = open(ctx, node)?;
            Some(Box::new(build(io, node, id, entry.name)) as Box<dyn Device>)
        })
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, &ENTRIES)
    }
}

pub(super) fn driver() -> Box<dyn Driver> {
    Box::new(AsusAuraMousemat)
}

#[cfg(test)]
mod tests {
    use super::super::testing::{hid_info, Recorder};
    use super::*;
    use crate::mode::{check_modes, ModeChoice};

    #[test]
    fn one_report_with_fifteen_leds() {
        let io = Recorder::default();
        let node = hid_info(0x1891, None, &[(0xFF06, 1)]);
        let mut device = build(io.clone(), &node, "id".into(), "ASUS ROG Balteus");

        let colors: Vec<Rgb> = (0..15).map(|i| Rgb::new(i, 0, 0)).collect();
        device.set_colors(&colors).unwrap();
        let writes = io.writes();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0][..9], [0xEE, 0xC0, 0x81, 0, 0, 0, 0, 0, 0]);
        assert_eq!(writes[0][61..65], [0, 14, 0, 0]);
    }

    #[test]
    fn modes_follow_openrgb() {
        let modes = mousemat_modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 10);
        assert_eq!(modes[2].defaults.color_mode, ColorMode::Random);
        assert_eq!(modes[4].defaults.colors.len(), 7);
    }

    fn run(index: usize, choice: &ModeChoice) -> Vec<u8> {
        let io = Recorder::default();
        let node = hid_info(0x1891, None, &[(0xFF06, 1)]);
        let mut device = build(io.clone(), &node, "id".into(), "ASUS ROG Balteus");
        let modes = device.modes();
        device
            .set_mode(index, &modes[index].settings(choice), &[Rgb::WHITE; 15])
            .unwrap();
        let writes = io.writes();
        assert_eq!(writes.len(), 1);
        writes[0].clone()
    }

    #[test]
    fn effect_reports() {
        let red = Rgb::new(255, 0, 0);
        let blue = Rgb::new(0, 0, 255);

        // Breathing with two colours: pattern = colours - 1.
        let choice = ModeChoice {
            speed: Some(64),
            brightness: Some(3),
            color_mode: Some(ColorMode::ModeSpecific),
            colors: Some(vec![red, blue]),
            ..ModeChoice::default()
        };
        assert_eq!(
            run(2, &choice)[..16],
            [0xEE, 0x51, 0x28, 0, 0, 1, 64, 3, 1, 0, 255, 0, 0, 0, 0, 255]
        );

        // Breathing, random: pattern 2, the colour still sent.
        let packet = run(2, &ModeChoice::default());
        assert_eq!(packet[5..13], [1, 1, 4, 2, 0, 0, 0, 0]);

        // Wave to the right: 7 colours * 16 + 1.
        let choice = ModeChoice {
            direction: Some(Direction::Right),
            ..ModeChoice::default()
        };
        assert_eq!(run(4, &choice)[5..9], [3, 14, 4, 7 * 16 + 1]);

        // Wave Plane down = 1, Comet vertical = 2, Starry Night random = 17.
        let down = ModeChoice {
            direction: Some(Direction::Down),
            ..ModeChoice::default()
        };
        assert_eq!(run(5, &down)[5..9], [4, 2, 4, 1]);
        let vertical = ModeChoice {
            direction: Some(Direction::Vertical),
            ..ModeChoice::default()
        };
        assert_eq!(run(6, &vertical)[5..9], [5, 2, 4, 2]);
        assert_eq!(run(9, &ModeChoice::default())[5..9], [8, 2, 4, 17]);

        // Static: pattern 255, speed 0.
        let choice = ModeChoice {
            colors: Some(vec![red]),
            ..ModeChoice::default()
        };
        assert_eq!(run(1, &choice)[5..13], [0, 0, 4, 255, 0, 255, 0, 0]);

        // Direct streams the colours.
        assert_eq!(run(0, &ModeChoice::default())[..3], [0xEE, 0xC0, 0x81]);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let node = hid_info(0x1891, None, &[(0xFF06, 1)]);
        let colors = [Rgb::new(1, 2, 3); 15];

        let fresh_io = Recorder::default();
        let mut fresh = build(fresh_io.clone(), &node, "id".into(), "ASUS ROG Balteus");
        fresh.set_colors(&colors).unwrap();

        // Breathing, then Static (an effect report, not the colour path).
        for index in [2, 1] {
            let io = Recorder::default();
            let mut device = build(io.clone(), &node, "id".into(), "ASUS ROG Balteus");
            let modes = device.modes();
            device
                .set_mode(
                    index,
                    &modes[index].settings(&ModeChoice::default()),
                    &colors,
                )
                .unwrap();
            let after_mode = io.writes().len();
            device.set_colors(&colors).unwrap();
            assert_eq!(io.writes()[after_mode..], fresh_io.writes());
        }
    }
}
