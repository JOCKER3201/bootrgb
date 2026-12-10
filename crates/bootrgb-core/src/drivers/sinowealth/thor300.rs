// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Genesis Thor 300 (OpenRGB `SinowealthKeyboard90Controller`,
//! `RGBController_SinowealthKeyboard90`).
//!
//! The keyboard has no volatile direct mode. OpenRGB's per-LED "Custom"
//! mode (`DeviceUpdateLEDs`) sends 8-byte feature reports with report id
//! 0x0A:
//!
//! 1. `0A 03 01 ..` then `0A 0A <mode 0x13> <brightness> <speed 2>
//!    <colour 7> ..` (`SendMode` with its default speed and colour);
//! 2. per key `0A 0C 01 <key index> R G B 00` (`SendSingleLED`), in the
//!    order of [`LEDS`];
//! 3. `0A 0C 01 89 00 00 00 00`, the end-of-colours marker OpenRGB calls
//!    `SendCommit`; it applies the colours just sent (the keyboard keeps
//!    them, OpenRGB marks the mode "automatic save").
//!
//! `set_colors` sends Custom with brightness 4 (full), OpenRGB's default.
//!
//! # Modes
//!
//! The 21 modes of `RGBController_SinowealthKeyboard90`, all "automatic
//! save": 19 effects (speed 0..4, brightness 0..4; those with colour
//! support offer one own colour or random colours, random first), then
//! "Custom" and "Off". `DeviceUpdateMode` sends `0A 03 01 ..` and
//! `0A 0A <mode> <brightness> <speed> <colour>`; the colour is a palette
//! entry chosen from the mode's own colour (OpenRGB `MapRGBToColorEnum`:
//! bitwise AND of the channels, so only some RGB values map to white,
//! yellow, violet or cyan), and 7 (rainbow) otherwise. "Off" is the static
//! effect (0x10) with brightness 0, speed 0 and colour 7. "Custom" sends
//! nothing in `DeviceUpdateMode`; its colours go out with
//! `DeviceUpdateLEDs` as above, with the mode's brightness.

use super::{color_at, mode_at, FeatureIo};
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::hid::HidDevice;
use crate::mode::{ColorMode, ModeFlags, ModeInfo, ModeSettings};

const REPORT_ID: u8 = 0x0A;
const REPORT_SIZE: usize = 8;
const COMMAND_PREPARE: u8 = 0x03;
const COMMAND_MODE: u8 = 0x0A;
const COMMAND_LED: u8 = 0x0C;
/// `thor300::MODE_*`.
const MODE_PRISMO: u8 = 0x00;
const MODE_BREATHING: u8 = 0x01;
const MODE_WAVE_1: u8 = 0x02;
const MODE_FLOWERS_BLOSSOM: u8 = 0x03;
const MODE_RAINBOW: u8 = 0x04;
const MODE_WAVE_2: u8 = 0x05;
const MODE_CW_ROTATION: u8 = 0x06;
const MODE_WAVE_3: u8 = 0x07;
const MODE_RESPONSE: u8 = 0x08;
const MODE_CCW_ROTATION: u8 = 0x09;
const MODE_SNAKE: u8 = 0x0A;
const MODE_WAVE_4: u8 = 0x0B;
const MODE_TORNADO: u8 = 0x0C;
const MODE_NEON: u8 = 0x0D;
const MODE_TWINKLING: u8 = 0x0E;
const MODE_RESPONSE_SINGLE: u8 = 0x0F;
const MODE_STATIC: u8 = 0x10;
const MODE_RAINDROPS: u8 = 0x11;
const MODE_WAVE_5: u8 = 0x12;
const MODE_CUSTOM: u8 = 0x13;
/// `thor300::SPEED_*`: slowest, normal (`SendMode`'s default), fastest.
const SPEED_SLOWEST: u32 = 0x00;
const SPEED_NORMAL: u32 = 0x02;
const SPEED_FASTEST: u32 = 0x04;
/// `thor300::BRIGHTNESS_OFF` and `BRIGHTNESS_FULL` (OpenRGB's default).
const BRIGHTNESS_OFF: u32 = 0x00;
const BRIGHTNESS_FULL: u32 = 0x04;
/// `thor300::COLOR_*`.
const COLOR_RED: u8 = 0x00;
const COLOR_GREEN: u8 = 0x01;
const COLOR_BLUE: u8 = 0x02;
const COLOR_YELLOW: u8 = 0x03;
const COLOR_VIOLET: u8 = 0x04;
const COLOR_CYAN: u8 = 0x05;
const COLOR_WHITE: u8 = 0x06;
/// `thor300::COLOR_RAINBOW`, `SendMode`'s default.
const COLOR_RAINBOW: u8 = 0x07;
/// The key index of `SendCommit`.
const COMMIT_KEY: u8 = 0x89;

/// OpenRGB's `thor300::led_names`: hardware key index and name, in colour
/// order.
pub(super) const LEDS: [(u8, &str); 104] = [
    (0x01, "Key: Escape"),
    (0x03, "Key: F1"),
    (0x04, "Key: F2"),
    (0x05, "Key: F3"),
    (0x06, "Key: F4"),
    (0x07, "Key: F5"),
    (0x08, "Key: F6"),
    (0x09, "Key: F7"),
    (0x0A, "Key: F8"),
    (0x0B, "Key: F9"),
    (0x0C, "Key: F10"),
    (0x0D, "Key: F11"),
    (0x0F, "Key: F12"),
    (0x10, "Key: Print Screen"),
    (0x11, "Key: Scroll Lock"),
    (0x12, "Key: Pause/Break"),
    (0x18, "Key: `"),
    (0x19, "Key: 1"),
    (0x1A, "Key: 2"),
    (0x1B, "Key: 3"),
    (0x1C, "Key: 4"),
    (0x1D, "Key: 5"),
    (0x1E, "Key: 6"),
    (0x1F, "Key: 7"),
    (0x20, "Key: 8"),
    (0x21, "Key: 9"),
    (0x22, "Key: 0"),
    (0x23, "Key: -"),
    (0x24, "Key: ="),
    (0x26, "Key: Backspace"),
    (0x27, "Key: Insert"),
    (0x28, "Key: Home"),
    (0x29, "Key: Page Up"),
    (0x2A, "Key: Num Lock"),
    (0x2B, "Key: Number Pad /"),
    (0x2C, "Key: Number Pad *"),
    (0x2D, "Key: Number Pad -"),
    (0x2F, "Key: Tab"),
    (0x30, "Key: Q"),
    (0x31, "Key: W"),
    (0x32, "Key: E"),
    (0x33, "Key: R"),
    (0x34, "Key: T"),
    (0x35, "Key: Y"),
    (0x36, "Key: U"),
    (0x37, "Key: I"),
    (0x38, "Key: O"),
    (0x39, "Key: P"),
    (0x3A, "Key: ["),
    (0x3B, "Key: ]"),
    (0x3E, "Key: Delete"),
    (0x3F, "Key: End"),
    (0x40, "Key: Page Down"),
    (0x41, "Key: Number Pad 7"),
    (0x42, "Key: Number Pad 8"),
    (0x43, "Key: Number Pad 9"),
    (0x46, "Key: Caps Lock"),
    (0x47, "Key: A"),
    (0x48, "Key: S"),
    (0x49, "Key: D"),
    (0x4A, "Key: F"),
    (0x4B, "Key: G"),
    (0x4C, "Key: H"),
    (0x4D, "Key: J"),
    (0x4E, "Key: K"),
    (0x4F, "Key: L"),
    (0x50, "Key: ;"),
    (0x51, "Key: '"),
    (0x52, "Key: \\ (ANSI)"),
    (0x54, "Key: Enter"),
    (0x58, "Key: Number Pad 4"),
    (0x59, "Key: Number Pad 5"),
    (0x5A, "Key: Number Pad 6"),
    (0x44, "Key: Number Pad +"),
    (0x5D, "Key: Left Shift"),
    (0x5F, "Key: Z"),
    (0x60, "Key: X"),
    (0x61, "Key: C"),
    (0x62, "Key: V"),
    (0x63, "Key: B"),
    (0x64, "Key: N"),
    (0x65, "Key: M"),
    (0x66, "Key: ,"),
    (0x67, "Key: ."),
    (0x68, "Key: /"),
    (0x6B, "Key: Right Shift"),
    (0x6D, "Key: Up Arrow"),
    (0x6F, "Key: Number Pad 1"),
    (0x70, "Key: Number Pad 2"),
    (0x71, "Key: Number Pad 3"),
    (0x74, "Key: Left Control"),
    (0x75, "Key: Left Windows"),
    (0x76, "Key: Left Alt"),
    (0x79, "Key: Space"),
    (0x7C, "Key: Right Alt"),
    (0x7D, "Key: Right Fn"),
    (0x7E, "Key: Menu"),
    (0x80, "Key: Right Control"),
    (0x83, "Key: Left Arrow"),
    (0x84, "Key: Down Arrow"),
    (0x85, "Key: Right Arrow"),
    (0x86, "Key: Number Pad 0"),
    (0x88, "Key: Number Pad ."),
    (0x72, "Key: Number Pad Enter"),
];

/// One feature report (OpenRGB `SendFeatureReport`).
fn report(command: u8, args: [u8; 5]) -> [u8; REPORT_SIZE] {
    let mut packet = [0u8; REPORT_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = command;
    packet[2..7].copy_from_slice(&args);
    packet
}

/// `SendMode`: the prepare report and the mode report.
fn mode_reports(mode: u8, brightness: u8, speed: u8, color: u8) -> [[u8; REPORT_SIZE]; 2] {
    [
        report(COMMAND_PREPARE, [0x01, 0, 0, 0, 0]),
        report(COMMAND_MODE, [mode, brightness, speed, color, 0]),
    ]
}

/// Every report of one Custom-mode update with `brightness`, in sending
/// order (OpenRGB `DeviceUpdateLEDs`).
pub(super) fn custom_reports(colors: &[Rgb], brightness: u8) -> Vec<[u8; REPORT_SIZE]> {
    let mut reports = Vec::with_capacity(LEDS.len() + 3);
    reports.extend(mode_reports(
        MODE_CUSTOM,
        brightness,
        SPEED_NORMAL as u8,
        COLOR_RAINBOW,
    ));

    for (led, (key, _)) in LEDS.iter().enumerate() {
        let color = color_at(colors, led);
        reports.push(report(COMMAND_LED, [0x01, *key, color.r, color.g, color.b]));
    }

    reports.push(report(COMMAND_LED, [0x01, COMMIT_KEY, 0, 0, 0]));
    reports
}

fn send_reports<I: FeatureIo>(io: &mut I, reports: &[[u8; REPORT_SIZE]]) -> Result<(), Error> {
    for packet in reports {
        io.send_feature(packet)
            .map_err(|err| Error::io("Genesis Thor 300", err))?;
    }

    Ok(())
}

pub(super) fn write_custom<I: FeatureIo>(io: &mut I, colors: &[Rgb]) -> Result<(), Error> {
    send_reports(io, &custom_reports(colors, BRIGHTNESS_FULL as u8))
}

/// OpenRGB `MapRGBToColorEnum`: the palette entry for `color`, testing the
/// channels with a bitwise AND like OpenRGB does.
pub(super) fn palette_color(color: Rgb) -> u8 {
    let Rgb { r, g, b } = color;

    if r & g & b != 0 {
        COLOR_WHITE
    } else if r & g != 0 {
        COLOR_YELLOW
    } else if r & b != 0 {
        COLOR_VIOLET
    } else if g & b != 0 {
        COLOR_CYAN
    } else if r != 0 {
        COLOR_RED
    } else if g != 0 {
        COLOR_GREEN
    } else if b != 0 {
        COLOR_BLUE
    } else {
        COLOR_RAINBOW
    }
}

/// The modes of `RGBController_SinowealthKeyboard90`, in its order.
pub(super) fn keyboard_modes() -> Vec<ModeInfo> {
    // OpenRGB `AddMode`
    let effect = |name: &str, value: u8, color_support: bool| {
        let mode = ModeInfo::new(name, u32::from(value))
            .with_flags(ModeFlags::AUTOMATIC_SAVE)
            .with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
            .with_brightness(BRIGHTNESS_OFF, BRIGHTNESS_FULL, BRIGHTNESS_FULL);

        if color_support {
            mode.with_mode_colors(1, 1, &[Rgb::BLACK])
                .with_random_colors()
                .with_color_mode(ColorMode::Random)
        } else {
            mode
        }
    };

    vec![
        effect("Breathing", MODE_BREATHING, true),
        effect("CCW Rotation", MODE_CCW_ROTATION, false),
        effect("CW Rotation", MODE_CW_ROTATION, false),
        effect("Flowers Blossom", MODE_FLOWERS_BLOSSOM, false),
        effect("Neon", MODE_NEON, true),
        effect("Prismo", MODE_PRISMO, false),
        effect("Rainbow Wave", MODE_RAINBOW, false),
        effect("Raindrops", MODE_RAINDROPS, true),
        effect("Reactive", MODE_RESPONSE, false),
        effect("Single Key Reactive", MODE_RESPONSE_SINGLE, true),
        effect("Snake", MODE_SNAKE, true),
        effect("Stars Twinkling", MODE_TWINKLING, true),
        effect("Static", MODE_STATIC, true),
        effect("Tornado", MODE_TORNADO, true),
        effect("Wave 1", MODE_WAVE_1, true),
        effect("Wave 2", MODE_WAVE_2, false),
        effect("Wave 3", MODE_WAVE_3, true),
        effect("Wave 4", MODE_WAVE_4, true),
        effect("Wave 5", MODE_WAVE_5, false),
        ModeInfo::new("Custom", u32::from(MODE_CUSTOM))
            .with_flags(ModeFlags::AUTOMATIC_SAVE)
            .with_brightness(BRIGHTNESS_OFF, BRIGHTNESS_FULL, BRIGHTNESS_FULL)
            .with_per_led_colors(),
        ModeInfo::new("Off", u32::from(MODE_STATIC)).with_flags(ModeFlags::AUTOMATIC_SAVE),
    ]
}

/// The reports `set_mode` sends for `mode` with `settings` and the LED
/// `colors` (OpenRGB `DeviceUpdateMode`, or `DeviceUpdateLEDs` for Custom).
pub(super) fn mode_update(
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> Vec<[u8; REPORT_SIZE]> {
    let brightness = settings.brightness as u8;

    if mode.value == u32::from(MODE_CUSTOM) {
        return custom_reports(colors, brightness);
    }

    let color = if settings.color_mode == ColorMode::ModeSpecific {
        palette_color(color_at(&settings.colors, 0))
    } else {
        COLOR_RAINBOW
    };
    mode_reports(mode.value as u8, brightness, settings.speed as u8, color).to_vec()
}

pub(super) struct Thor300 {
    info: DeviceInfo,
    io: HidDevice,
}

impl Thor300 {
    pub(super) fn new(info: DeviceInfo, io: HidDevice) -> Self {
        Thor300 { info, io }
    }
}

impl Device for Thor300 {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        write_custom(&mut self.io, colors)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        keyboard_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_at(keyboard_modes(), index, &self.info.name)?;
        send_reports(&mut self.io, &mode_update(&mode, settings, colors))
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::super::fake::FakeIo;
    use super::*;
    use crate::mode::{check_modes, ModeChoice};

    #[test]
    fn key_table_is_unique() {
        let keys: HashSet<u8> = LEDS.iter().map(|(key, _)| *key).collect();
        assert_eq!(keys.len(), 104);
        assert!(!keys.contains(&COMMIT_KEY));
        assert_eq!(LEDS[0], (0x01, "Key: Escape"));
        assert_eq!(LEDS[103], (0x72, "Key: Number Pad Enter"));
    }

    #[test]
    fn custom_update_sequence() {
        let mut colors = vec![Rgb::BLACK; 104];
        colors[1] = Rgb::new(0x11, 0x22, 0x33);
        let mut io = FakeIo::default();
        write_custom(&mut io, &colors).unwrap();

        assert_eq!(io.sent.len(), 107);
        assert_eq!(io.sent[0], [0x0A, 0x03, 0x01, 0, 0, 0, 0, 0]);
        assert_eq!(io.sent[1], [0x0A, 0x0A, 0x13, 0x04, 0x02, 0x07, 0, 0]);
        // F1 is key 0x03
        assert_eq!(io.sent[3], [0x0A, 0x0C, 0x01, 0x03, 0x11, 0x22, 0x33, 0]);
        assert_eq!(io.sent[106], [0x0A, 0x0C, 0x01, 0x89, 0, 0, 0, 0]);
    }

    #[test]
    fn mode_list_is_consistent() {
        let modes = keyboard_modes();
        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert_eq!(modes.len(), 21);
        assert!(modes.iter().all(ModeInfo::saves_automatically));
        assert_eq!(modes[0].defaults.color_mode, ColorMode::Random);
        assert_eq!(modes[1].color_modes(), [ColorMode::None]);
        assert_eq!((modes[19].name.as_str(), modes[19].value), ("Custom", 0x13));
        assert_eq!((modes[20].name.as_str(), modes[20].value), ("Off", 0x10));
    }

    fn update(index: usize, choice: ModeChoice, colors: &[Rgb]) -> Vec<[u8; REPORT_SIZE]> {
        let mode = &keyboard_modes()[index];
        let reports = mode_update(mode, &mode.settings(&choice), colors);
        let mut io = FakeIo::default();
        send_reports(&mut io, &reports).unwrap();
        assert_eq!(io.sent.len(), reports.len());
        reports
    }

    #[test]
    fn effect_speed_brightness_and_colours() {
        let random = update(0, ModeChoice::new("Breathing"), &[]);
        assert_eq!(
            random,
            [
                [0x0A, 0x03, 0x01, 0, 0, 0, 0, 0],
                [0x0A, 0x0A, 0x01, 0x04, 0x02, 0x07, 0, 0]
            ]
        );

        let own = update(
            12,
            ModeChoice {
                speed: Some(4),
                brightness: Some(1),
                color_mode: Some(ColorMode::ModeSpecific),
                colors: Some(vec![Rgb::new(0xFF, 0xFF, 0)]),
                ..ModeChoice::new("Static")
            },
            &[],
        );
        assert_eq!(own[1], [0x0A, 0x0A, 0x10, 0x01, 0x04, 0x03, 0, 0]);

        let no_colour = update(6, ModeChoice::new("Rainbow Wave"), &[]);
        assert_eq!(no_colour[1], [0x0A, 0x0A, 0x04, 0x04, 0x02, 0x07, 0, 0]);

        let off = update(20, ModeChoice::new("Off"), &[]);
        assert_eq!(off[1], [0x0A, 0x0A, 0x10, 0, 0, 0x07, 0, 0]);
    }

    #[test]
    fn set_colors_after_mode_matches_a_fresh_device() {
        let mut colors = vec![Rgb::BLACK; 104];
        colors[1] = Rgb::new(0x11, 0x22, 0x33);
        let mut fresh = FakeIo::default();

        write_custom(&mut fresh, &colors).unwrap();

        // Custom sends its own mode report (0x13) before the keys, so every
        // effect is replaced
        for mode in keyboard_modes()
            .iter()
            .filter(|mode| mode.value != u32::from(MODE_CUSTOM))
        {
            let mut io = FakeIo::default();
            let settings = mode.settings(&ModeChoice::new(&mode.name));

            send_reports(&mut io, &mode_update(mode, &settings, &colors)).unwrap();
            let before = io.sent.len();
            write_custom(&mut io, &colors).unwrap();

            assert_eq!(io.sent[before..], fresh.sent[..], "{}", mode.name);
            assert_eq!(io.sent[before + 1][2], MODE_CUSTOM, "{}", mode.name);
        }
    }

    #[test]
    fn palette_follows_openrgb() {
        assert_eq!(palette_color(Rgb::WHITE), 0x06);
        // 0x01 & 0x02 & 0x04 is zero: not white, and no pair shares a bit
        assert_eq!(palette_color(Rgb::new(1, 2, 4)), 0x00);
        assert_eq!(palette_color(Rgb::new(0xFF, 0, 0xFF)), 0x04);
        assert_eq!(palette_color(Rgb::new(0, 0x80, 0x80)), 0x05);
        assert_eq!(palette_color(Rgb::new(0, 0x10, 0)), 0x01);
        assert_eq!(palette_color(Rgb::new(0, 0, 0x10)), 0x02);
        assert_eq!(palette_color(Rgb::BLACK), 0x07);
    }

    #[test]
    fn custom_mode_sends_led_colours_with_brightness() {
        let mut colors = vec![Rgb::BLACK; 104];
        colors[0] = Rgb::new(1, 2, 3);
        let reports = update(
            19,
            ModeChoice {
                brightness: Some(2),
                ..ModeChoice::new("Custom")
            },
            &colors,
        );
        assert_eq!(reports.len(), 107);
        assert_eq!(reports[1], [0x0A, 0x0A, 0x13, 0x02, 0x02, 0x07, 0, 0]);
        assert_eq!(reports[2], [0x0A, 0x0C, 0x01, 0x01, 1, 2, 3, 0]);
        assert_eq!(reports[106], [0x0A, 0x0C, 0x01, 0x89, 0, 0, 0, 0]);

        // At full brightness it is exactly what set_colors sends
        let full = update(19, ModeChoice::new("Custom"), &colors);
        assert_eq!(full, custom_reports(&colors, 4));
    }
}
