// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ZET Fury Pro (OpenRGB `SinowealthController1007`,
//! `RGBController_Sinowealth1007`).
//!
//! Seven LEDs around the mouse. The state lives in feature report 4
//! (59 bytes); OpenRGB's `SendPacket` reads it, sets byte 21 to the mode
//! plus speed (or brightness), byte 22 to the direction or colour sub-mode
//! and bytes 23..43 to seven RGB colours, and sends it back. `set_colors`
//! uses OpenRGB's per-LED "Custom" mode with its defaults: mode 0x60 +
//! speed 2 = 0x62, direction 0x00.
//!
//! # Modes
//!
//! The twelve modes of `RGBController_Sinowealth1007`, all "automatic
//! save". `DeviceUpdateMode` sends one state write:
//!
//! - byte 21 = mode value + (speed, or brightness when the speed is 0, or
//!   2 when both are 0);
//! - byte 22 = 0x80 (random colours), 0x07 (own colours: modes that offer
//!   random colours, and Breathing), else the direction (0x00 right, 0x80
//!   left; right for modes without directions);
//! - bytes 23.. = the mode's own colours, zero where it has fewer than
//!   seven.
//!
//! "Custom" (per-LED) sends nothing in `DeviceUpdateMode`; its colours go
//! out with `DeviceUpdateLEDs`, which is what `set_colors` does.

use super::{color_at, mode_at, FeatureIo};
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::hid::HidDevice;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};

pub(super) const STATE_REPORT_ID: u8 = 0x04;
/// `ZET_FURY_PRO_STATE_BUFFER_LENGTH`.
pub(super) const STATE_LENGTH: usize = 59;
const MODE_OFFSET: usize = 21;
const DIRECTION_OFFSET: usize = 22;
const COLORS_OFFSET: usize = 23;

/// `ZET_FURY_PRO_MODE_*`.
const MODE_OFF: u8 = 0x00;
const MODE_RAINBOW: u8 = 0x10;
const MODE_STATIC: u8 = 0x20;
const MODE_BREATHING: u8 = 0x30;
const MODE_PENDULUM: u8 = 0x40;
const MODE_SPECTRUM: u8 = 0x50;
const MODE_CUSTOM: u8 = 0x60;
const MODE_TWO_COLORS: u8 = 0x70;
const MODE_REACTIVE: u8 = 0x80;
const MODE_FLICKER: u8 = 0x90;
const MODE_RAIN: u8 = 0xA0;
const MODE_SNAKE: u8 = 0xB0;
/// `ZET_FURY_PRO_SPEED_*` and `ZET_FURY_PRO_BRIGHTNESS_*`.
const SPEED_MIN: u32 = 1;
const SPEED_MAX: u32 = 3;
const SPEED_DEFAULT: u32 = 2;
const BRIGHTNESS_MIN: u32 = 1;
const BRIGHTNESS_MAX: u32 = 9;
const BRIGHTNESS_DEFAULT: u32 = 9;
/// `ZET_FURY_PRO_SUBMODE_*`.
const SUBMODE_SET_COLOR: u8 = 0x07;
const SUBMODE_RANDOM: u8 = 0x80;
/// `ZET_FURY_PRO_DIR_*`.
const DIRECTION_LEFT: u8 = 0x80;
const DIRECTION_RIGHT: u8 = 0x00;
/// `ZET_FURY_PRO_MODE_CUSTOM + ZET_FURY_PRO_SPEED_DEF`.
const MODE_CUSTOM_DEFAULT_SPEED: u8 = MODE_CUSTOM + SPEED_DEFAULT as u8;

/// OpenRGB's LED names, in colour order.
pub(super) const LED_NAMES: [&str; 7] = [
    "Top Left",
    "Middle Left",
    "Bottom Left",
    "Bottom Middle",
    "Bottom Right",
    "Middle Right",
    "Top Right",
];

/// The state report with byte 21 = `mode`, byte 22 = `direction` and
/// `colors` (zero where fewer than seven).
pub(super) fn state_packet(state: &[u8], mode: u8, direction: u8, colors: &[Rgb]) -> Vec<u8> {
    let mut packet = vec![0u8; STATE_LENGTH];
    let length = state.len().min(STATE_LENGTH);
    packet[..length].copy_from_slice(&state[..length]);
    packet[0] = STATE_REPORT_ID;

    for (led, chunk) in packet[COLORS_OFFSET..COLORS_OFFSET + 3 * LED_NAMES.len()]
        .as_chunks_mut::<3>()
        .0
        .iter_mut()
        .enumerate()
    {
        let color = color_at(colors, led);
        chunk.copy_from_slice(&[color.r, color.g, color.b]);
    }

    packet[MODE_OFFSET] = mode;
    packet[DIRECTION_OFFSET] = direction;
    packet
}

/// The state report with `colors` in the per-LED mode.
#[cfg(test)]
pub(super) fn custom_state(state: &[u8], colors: &[Rgb]) -> Vec<u8> {
    state_packet(state, MODE_CUSTOM_DEFAULT_SPEED, DIRECTION_RIGHT, colors)
}

/// OpenRGB `GetProfile` + `SendPacket`.
fn write_state<I: FeatureIo>(
    io: &mut I,
    mode: u8,
    direction: u8,
    colors: &[Rgb],
) -> Result<(), Error> {
    let mut state = vec![0u8; STATE_LENGTH];
    state[0] = STATE_REPORT_ID;
    io.get_feature(&mut state)
        .map_err(|err| Error::io("ZET Fury Pro: reading the state", err))?;
    io.send_feature(&state_packet(&state, mode, direction, colors))
        .map_err(|err| Error::io("ZET Fury Pro: writing the state", err))?;
    Ok(())
}

/// The per-LED "Custom" write (`set_colors`).
pub(super) fn write_custom<I: FeatureIo>(io: &mut I, colors: &[Rgb]) -> Result<(), Error> {
    write_state(io, MODE_CUSTOM_DEFAULT_SPEED, DIRECTION_RIGHT, colors)
}

/// The modes of `RGBController_Sinowealth1007`, in its order.
pub(super) fn fury_modes() -> Vec<ModeInfo> {
    let mode = |name: &str, value: u8| {
        ModeInfo::new(name, u32::from(value)).with_flags(ModeFlags::AUTOMATIC_SAVE)
    };
    let speed =
        |name: &str, value: u8| mode(name, value).with_speed(SPEED_MIN, SPEED_MAX, SPEED_DEFAULT);

    // OpenRGB gives Custom and Off a speed (and Off a brightness) without
    // offering them; `DeviceUpdateMode` sends that speed.
    let mut custom = mode("Custom", MODE_CUSTOM).with_per_led_colors();
    custom.defaults.speed = SPEED_DEFAULT;
    let mut off = mode("Off", MODE_OFF);
    off.defaults.speed = SPEED_DEFAULT;
    off.defaults.brightness = BRIGHTNESS_DEFAULT;

    vec![
        custom,
        off,
        speed("Rainbow Wave", MODE_RAINBOW)
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Right),
        mode("Static", MODE_STATIC)
            .with_mode_colors(1, 1, &[Rgb::BLACK])
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_DEFAULT),
        speed("Breathing", MODE_BREATHING).with_mode_colors(7, 7, &[Rgb::BLACK; 7]),
        speed("Pendulum", MODE_PENDULUM),
        speed("Spectrum Cycle", MODE_SPECTRUM),
        mode("Two Colors", MODE_TWO_COLORS).with_mode_colors(2, 2, &[Rgb::BLACK; 2]),
        speed("Reactive", MODE_REACTIVE)
            .with_mode_colors(7, 7, &[Rgb::BLACK; 7])
            .with_random_colors()
            .with_color_mode(ColorMode::Random),
        speed("Flicker", MODE_FLICKER).with_directions(ModeFlags::DIRECTION_LR, Direction::Right),
        speed("Rain", MODE_RAIN),
        speed("Snake", MODE_SNAKE),
    ]
}

/// OpenRGB `RGBController_Sinowealth1007::DeviceUpdateMode` plus
/// `SetMode`: bytes 21 and 22 for `mode` with `settings`.
pub(super) fn mode_bytes(mode: &ModeInfo, settings: &ModeSettings) -> (u8, u8) {
    let mut submode = if mode.has(ModeFlags::RANDOM_COLOR) {
        SUBMODE_SET_COLOR
    } else {
        0x00
    };
    if settings.color_mode == ColorMode::Random {
        submode = SUBMODE_RANDOM;
    }
    if mode.value == u32::from(MODE_BREATHING) {
        submode = SUBMODE_SET_COLOR;
    }

    let direction = if mode.has(ModeFlags::DIRECTION_LR) && settings.direction == Direction::Left {
        DIRECTION_LEFT
    } else {
        DIRECTION_RIGHT
    };
    let speed_or_brightness = match (settings.speed, settings.brightness) {
        (0, 0) => SPEED_DEFAULT,
        (0, brightness) => brightness,
        (speed, _) => speed,
    };
    let mode_byte = (mode.value as u8).wrapping_add(speed_or_brightness as u8);

    (mode_byte, if submode != 0 { submode } else { direction })
}

pub(super) struct ZetFuryPro {
    info: DeviceInfo,
    io: HidDevice,
}

impl ZetFuryPro {
    pub(super) fn new(info: DeviceInfo, io: HidDevice) -> Self {
        ZetFuryPro { info, io }
    }
}

/// OpenRGB's mode write for `mode`: per-LED modes send the LED colours
/// (`DeviceUpdateLEDs`), the others their own colours.
fn write_mode<I: FeatureIo>(
    io: &mut I,
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> Result<(), Error> {
    let (mode_byte, direction) = mode_bytes(mode, settings);
    let colors = if settings.color_mode == ColorMode::PerLed {
        colors
    } else {
        &settings.colors
    };
    write_state(io, mode_byte, direction, colors)
}

impl Device for ZetFuryPro {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        write_custom(&mut self.io, colors)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        fury_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_at(fury_modes(), index, &self.info.name)?;
        write_mode(&mut self.io, &mode, settings, colors)
    }
}

#[cfg(test)]
mod tests {
    use super::super::fake::FakeIo;
    use super::*;
    use crate::mode::{check_modes, ModeChoice};

    #[test]
    fn custom_state_layout() {
        let state = vec![0xEE; STATE_LENGTH];
        let colors: Vec<Rgb> = (0..7).map(|i| Rgb::new(i, 0x10 + i, 0x20 + i)).collect();
        let packet = custom_state(&state, &colors);

        assert_eq!(packet.len(), 59);
        assert_eq!(packet[0], 0x04);
        assert_eq!(packet[20], 0xEE);
        assert_eq!(packet[21], 0x62);
        assert_eq!(packet[22], 0x00);
        assert_eq!(&packet[23..26], &[0, 0x10, 0x20]);
        assert_eq!(&packet[41..44], &[6, 0x16, 0x26]);
        assert_eq!(packet[44], 0xEE);
    }

    #[test]
    fn reads_then_writes() {
        let mut io = FakeIo::answering(0x04, vec![0x04; STATE_LENGTH]);
        write_custom(&mut io, &[Rgb::WHITE; 7]).unwrap();

        assert_eq!(io.reads, 1);
        assert_eq!(io.sent.len(), 1);
        assert_eq!(io.sent[0][23], 0xFF);
    }

    #[test]
    fn mode_list_is_consistent() {
        let modes = fury_modes();
        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert_eq!(modes.len(), 12);
        assert!(modes.iter().all(ModeInfo::saves_automatically));
        assert_eq!(modes[8].name, "Reactive");
        assert_eq!(modes[8].defaults.color_mode, ColorMode::Random);
    }

    #[test]
    fn set_colors_after_mode_matches_a_fresh_device() {
        let colors: Vec<Rgb> = (0..7).map(|i| Rgb::new(i, 0x10 + i, 0x20 + i)).collect();
        let mut fresh = FakeIo::answering(0x04, vec![0xEE; STATE_LENGTH]);

        write_custom(&mut fresh, &colors).unwrap();

        // The state write names the mode every time: Custom again replaces
        // every effect
        for mode in fury_modes().iter().filter(|mode| mode.name != "Custom") {
            let mut io = FakeIo::answering(0x04, vec![0xEE; STATE_LENGTH]);
            let settings = mode.settings(&ModeChoice::new(&mode.name));

            write_mode(&mut io, mode, &settings, &colors).unwrap();
            let before = io.sent.len();
            write_custom(&mut io, &colors).unwrap();

            assert_eq!(io.sent[before..], fresh.sent[..], "{}", mode.name);
            assert_eq!(io.sent[before][21], 0x62, "{}", mode.name);
        }
    }

    /// The state write of mode `index` with `choice` and LED `colors`.
    fn written(index: usize, choice: ModeChoice, colors: &[Rgb]) -> Vec<u8> {
        let mode = &fury_modes()[index];
        let mut io = FakeIo::answering(0x04, vec![0xEE; STATE_LENGTH]);
        write_mode(&mut io, mode, &mode.settings(&choice), colors).unwrap();
        assert_eq!(io.reads, 1);
        io.sent.pop().unwrap()
    }

    #[test]
    fn custom_mode_matches_set_colors() {
        let colors: Vec<Rgb> = (0..7).map(|i| Rgb::new(i, 0x10 + i, 0x20 + i)).collect();
        let packet = written(0, ModeChoice::new("Custom"), &colors);
        assert_eq!(packet, custom_state(&[0xEE; STATE_LENGTH], &colors));
    }

    #[test]
    fn speed_and_direction() {
        let left = written(
            2,
            ModeChoice {
                speed: Some(3),
                direction: Some(Direction::Left),
                ..ModeChoice::new("Rainbow Wave")
            },
            &[],
        );
        assert_eq!(&left[21..23], &[0x13, 0x80]);
        // Mode colours are zero for modes without them
        assert!(left[23..44].iter().all(|&byte| byte == 0));
        assert_eq!(left[44], 0xEE);

        let right = written(9, ModeChoice::new("Flicker"), &[]);
        assert_eq!(&right[21..23], &[0x92, 0x00]);
    }

    #[test]
    fn brightness_and_mode_colours() {
        let packet = written(
            3,
            ModeChoice {
                brightness: Some(5),
                colors: Some(vec![Rgb::new(1, 2, 3)]),
                ..ModeChoice::new("Static")
            },
            &[],
        );
        assert_eq!(&packet[21..27], &[0x25, 0x00, 1, 2, 3, 0]);

        // No speed and no brightness: the default speed
        let two = written(
            7,
            ModeChoice {
                colors: Some(vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]),
                ..ModeChoice::new("Two Colors")
            },
            &[],
        );
        assert_eq!(&two[21..30], &[0x72, 0x00, 1, 2, 3, 4, 5, 6, 0]);

        let off = written(1, ModeChoice::new("Off"), &[]);
        assert_eq!(&off[21..24], &[0x02, 0x00, 0]);

        // Breathing always uses the colour sub-mode
        let breathing = written(4, ModeChoice::new("Breathing"), &[]);
        assert_eq!(&breathing[21..23], &[0x32, 0x07]);
    }

    #[test]
    fn random_and_set_colours() {
        let random = written(8, ModeChoice::new("Reactive"), &[]);
        assert_eq!(&random[21..23], &[0x82, 0x80]);

        let colors = vec![Rgb::WHITE; 7];
        let own = written(
            8,
            ModeChoice {
                color_mode: Some(ColorMode::ModeSpecific),
                colors: Some(colors),
                speed: Some(1),
                ..ModeChoice::new("Reactive")
            },
            &[],
        );
        assert_eq!(&own[21..23], &[0x81, 0x07]);
        assert!(own[23..44].iter().all(|&byte| byte == 0xFF));
    }
}
