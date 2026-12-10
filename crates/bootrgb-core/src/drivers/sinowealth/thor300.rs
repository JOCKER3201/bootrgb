//! Genesis Thor 300 (OpenRGB `SinowealthKeyboard90Controller`,
//! `RGBController_SinowealthKeyboard90`).
//!
//! The keyboard has no volatile direct mode. OpenRGB's per-LED "Custom"
//! mode (`DeviceUpdateLEDs`) sends 8-byte feature reports with report id
//! 0x0A:
//!
//! 1. `0A 03 01 ..` then `0A 0A <mode 0x13> <brightness 4> <speed 2>
//!    <colour 7> ..` (`SendMode` with OpenRGB's Custom defaults);
//! 2. per key `0A 0C 01 <key index> R G B 00` (`SendSingleLED`), in the
//!    order of [`LEDS`];
//! 3. `0A 0C 01 89 00 00 00 00`, the end-of-colours marker OpenRGB calls
//!    `SendCommit`; it applies the colours just sent (the keyboard keeps
//!    them, OpenRGB marks the mode "automatic save").

use super::FeatureIo;
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::hid::HidDevice;

const REPORT_ID: u8 = 0x0A;
const REPORT_SIZE: usize = 8;
const COMMAND_PREPARE: u8 = 0x03;
const COMMAND_MODE: u8 = 0x0A;
const COMMAND_LED: u8 = 0x0C;
/// `thor300::MODE_CUSTOM`.
const MODE_CUSTOM: u8 = 0x13;
/// `thor300::BRIGHTNESS_FULL`, OpenRGB's default for Custom.
const BRIGHTNESS_FULL: u8 = 0x04;
/// `thor300::SPEED_NORMAL`, `SendMode`'s default.
const SPEED_NORMAL: u8 = 0x02;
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

/// Every report of one Custom-mode update, in sending order.
pub(super) fn custom_reports(colors: &[Rgb]) -> Vec<[u8; REPORT_SIZE]> {
    let mut reports = Vec::with_capacity(LEDS.len() + 3);
    reports.push(report(COMMAND_PREPARE, [0x01, 0, 0, 0, 0]));
    reports.push(report(
        COMMAND_MODE,
        [MODE_CUSTOM, BRIGHTNESS_FULL, SPEED_NORMAL, COLOR_RAINBOW, 0],
    ));

    for (led, (key, _)) in LEDS.iter().enumerate() {
        let color = colors.get(led).copied().unwrap_or(Rgb::BLACK);
        reports.push(report(COMMAND_LED, [0x01, *key, color.r, color.g, color.b]));
    }

    reports.push(report(COMMAND_LED, [0x01, COMMIT_KEY, 0, 0, 0]));
    reports
}

pub(super) fn write_custom<I: FeatureIo>(io: &mut I, colors: &[Rgb]) -> Result<(), Error> {
    for packet in custom_reports(colors) {
        io.send_feature(&packet)
            .map_err(|err| Error::io("Genesis Thor 300", err))?;
    }

    Ok(())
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
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::super::fake::FakeIo;
    use super::*;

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
}
