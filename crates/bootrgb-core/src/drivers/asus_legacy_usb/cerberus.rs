// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS Cerberus Mech keyboard (195d:2047), OpenRGB
//! `AsusCerberusKeyboardController`.
//!
//! Protocol: 8-byte feature reports with report id 7. The keyboard has six
//! profiles that cannot be read back; like OpenRGB everything goes to the
//! first profile. Showing per-key colours takes OpenRGB's "Custom" mode
//! (value 7 on the wire, direction 1, brightness 4 = maximum, every key
//! "static"), then one report per key (id 0x0D) and a terminator for key
//! 0xFF. Colours are sent as plain R, G, B bytes.
//!
//! The 105 keys are one zone in the order of OpenRGB's LED list; the key code
//! of each LED is in the table below (OpenRGB `led_names`). The device
//! applies what it is sent to profile 1 by itself (OpenRGB: `AUTOMATIC_SAVE`),
//! there is no separate save command to leave out.
//!
//! Lighting modes are OpenRGB's seven: "Custom" (per-key colours, the mode
//! `set_colors` uses), "Static", "Breathing" (one colour, or per-key colours
//! with every key breathing), "Reactive", "Explosion", "Spectrum Cycle" and
//! "Rainbow Wave". `set_mode` sends what `DeviceUpdateMode` sends: for per-key
//! colours the four per-key mode reports and the "custom" mode (7, direction 1),
//! otherwise the mode, its direction byte and its colour; then the brightness,
//! and for per-key colours the key colours with the terminator
//! (`DeviceUpdateLEDs`). As in `set_colors`, the profile 1 selection OpenRGB
//! makes in its constructor goes first. All modes are `AUTOMATIC_SAVE`.

use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDevice;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::{send_feature, wrong_color_count, Spec, ASUS_LEGACY_USB_VID};

const PACKET_LEN: usize = 8;
const REPORT_ID: u8 = 0x07;

/// OpenRGB always writes to the first profile.
const PROFILE: u8 = 1;
/// Wire value of OpenRGB's "Custom" (per-key) mode.
const MODE_CUSTOM: u8 = 7;
/// Per-key mode byte: 0 = static, 1 = breathing; OpenRGB's Custom mode is
/// static.
const KEY_MODE_STATIC: u8 = 0x00;
/// Key id that ends a per-key colour update.
const KEY_END: u8 = 0xFF;
/// OpenRGB `CERBERUS_MECH_BRIGHTNESS_DEFAULT` (range 0..=4).
const BRIGHTNESS: u8 = 4;
/// The per-key mode is sent as four groups of 8 keys.
const KEY_MODE_GROUPS: u8 = 4;

/// Wire values of OpenRGB's modes (`CERBERUS_KEYBOARD_MODE_*`); "Custom"
/// shares the value of "Static".
const MODE_STATIC: u32 = 0;
const MODE_BREATHING: u32 = 1;
const MODE_REACTIVE: u32 = 2;
const MODE_EXPLOSION: u32 = 3;
const MODE_COLOR_CYCLE: u32 = 4;
const MODE_WAVE: u32 = 6;
/// OpenRGB `CERBERUS_MECH_BRIGHTNESS_MIN`.
const BRIGHTNESS_MIN: u32 = 0;

/// (OpenRGB LED name, key code), in OpenRGB's LED order.
const LEDS: [(&str, u8); 105] = [
    ("Key: Escape", 0x0B),
    ("Key: `", 0x0E),
    ("Key: Tab", 0x09),
    ("Key: Caps Lock", 0x11),
    ("Key: Left Shift", 0x79),
    ("Key: Left Control", 0x06),
    ("Key: 1", 0x0F),
    ("Key: \\ (ISO)", 0x13),
    ("Key: Left Windows", 0x7C),
    ("Key: F1", 0x16),
    ("Key: 2", 0x17),
    ("Key: Q", 0x08),
    ("Key: A", 0x0A),
    ("Key: Z", 0x0C),
    ("Key: Left Alt", 0x4B),
    ("Key: F2", 0x1E),
    ("Key: 3", 0x1F),
    ("Key: W", 0x10),
    ("Key: S", 0x12),
    ("Key: X", 0x14),
    ("Key: F3", 0x19),
    ("Key: 4", 0x27),
    ("Key: E", 0x18),
    ("Key: D", 0x1A),
    ("Key: C", 0x1C),
    ("Key: F4", 0x1B),
    ("Key: 5", 0x26),
    ("Key: R", 0x20),
    ("Key: F", 0x22),
    ("Key: V", 0x24),
    ("Key: 6", 0x2E),
    ("Key: T", 0x21),
    ("Key: G", 0x23),
    ("Key: B", 0x25),
    ("Key: Space", 0x5B),
    ("Key: F5", 0x07),
    ("Key: 7", 0x2F),
    ("Key: Y", 0x29),
    ("Key: H", 0x2B),
    ("Key: N", 0x2D),
    ("Key: F6", 0x33),
    ("Key: 8", 0x37),
    ("Key: U", 0x28),
    ("Key: J", 0x2A),
    ("Key: M", 0x2C),
    ("Key: F7", 0x39),
    ("Key: 9", 0x3F),
    ("Key: I", 0x30),
    ("Key: K", 0x32),
    ("Key: ,", 0x34),
    ("Key: F8", 0x3E),
    ("Key: 0", 0x47),
    ("Key: O", 0x38),
    ("Key: L", 0x3A),
    ("Key: .", 0x3C),
    ("Key: Right Alt", 0x4D),
    ("Key: F9", 0x56),
    ("Key: -", 0x46),
    ("Key: P", 0x40),
    ("Key: ;", 0x42),
    ("Key: /", 0x45),
    ("Key: Right Fn", 0x7D),
    ("Key: F10", 0x57),
    ("Key: =", 0x36),
    ("Key: [", 0x41),
    ("Key: '", 0x43),
    ("Key: Menu", 0x3D),
    ("Key: F11", 0x53),
    ("Key: Backspace", 0x51),
    ("Key: ]", 0x31),
    ("Key: #", 0x44),
    ("Key: Right Shift", 0x7A),
    ("Key: F12", 0x55),
    ("Key: Enter (ISO)", 0x54),
    ("Key: Right Control", 0x04),
    ("Key: Print Screen", 0x4F),
    ("Key: Insert", 0x66),
    ("Key: Delete", 0x5E),
    ("Key: Left Arrow", 0x75),
    ("Key: Scroll Lock", 0x48),
    ("Key: Home", 0x76),
    ("Key: End", 0x77),
    ("Key: Up Arrow", 0x73),
    ("Key: Down Arrow", 0x5D),
    ("Key: Pause/Break", 0x00),
    ("Key: Page Up", 0x6E),
    ("Key: Page Down", 0x6F),
    ("Key: Right Arrow", 0x65),
    ("Key: Num Lock", 0x5C),
    ("Key: Number Pad 7", 0x58),
    ("Key: Number Pad 4", 0x59),
    ("Key: Number Pad 1", 0x5A),
    ("Key: Number Pad 0", 0x63),
    ("Key: Number Pad /", 0x64),
    ("Key: Number Pad 8", 0x60),
    ("Key: Number Pad 5", 0x61),
    ("Key: Number Pad 2", 0x62),
    ("Key: Number Pad *", 0x6C),
    ("Key: Number Pad 9", 0x68),
    ("Key: Number Pad 6", 0x69),
    ("Key: Number Pad 3", 0x6A),
    ("Key: Number Pad .", 0x6B),
    ("Key: Number Pad -", 0x6D),
    ("Key: Number Pad +", 0x70),
    ("Key: Number Pad Enter", 0x72),
];

pub(super) static SPEC: Spec = Spec {
    driver: "asus_legacy_usb_cerberus",
    name: "ASUS Cerberus Mech",
    kind: DeviceKind::Keyboard,
    vendor_id: ASUS_LEGACY_USB_VID,
    product_id: 0x2047,
    interface: 1,
    usage_page: 0xFF01,
    usage: 1,
    zones,
    build,
    import_colors,
};

/// The OpenRGB name of LED `index` ("Key: Escape", ...).
pub fn led_name(index: usize) -> Option<&'static str> {
    LEDS.get(index).map(|(name, _)| *name)
}

fn zones() -> Vec<ZoneInfo> {
    vec![ZoneInfo::fixed("Keyboard", LEDS.len())]
}

fn build(info: DeviceInfo, io: HidDevice) -> Box<dyn Device> {
    Box::new(Cerberus { info, io })
}

fn import_colors(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    let colors = controller.effective_colors();
    (colors.len() == LEDS.len()).then_some(colors)
}

fn packet(command: u8, args: &[u8]) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0] = REPORT_ID;
    packet[1] = command;
    packet[2..2 + args.len()].copy_from_slice(args);
    packet
}

/// `SetProfile`.
fn profile_packet(profile: u8) -> [u8; PACKET_LEN] {
    packet(0x03, &[profile])
}

/// `SetPerLEDColor`.
fn key_color_packet(profile: u8, key: u8, color: Rgb) -> [u8; PACKET_LEN] {
    packet(0x0D, &[profile, key, color.r, color.g, color.b])
}

/// `SetPerLEDMode` for one group of keys.
fn key_mode_packet(profile: u8, group: u8, mode_byte: u8) -> [u8; PACKET_LEN] {
    packet(
        0x0E,
        &[profile, group, mode_byte, mode_byte, mode_byte, mode_byte],
    )
}

/// The three reports of `SetMode`.
fn mode_packets(
    profile: u8,
    mode: u8,
    color: Rgb,
    direction: u8,
    brightness: u8,
) -> [[u8; PACKET_LEN]; 3] {
    [
        packet(0x0A, &[profile, mode, direction]),
        packet(0x0B, &[profile, mode, color.r, color.g, color.b]),
        packet(0x0C, &[profile, brightness]),
    ]
}

/// OpenRGB's `modes` list. The "Static" family have one colour of their own
/// (initially black, as `colors.resize(1)` leaves it).
fn mode_list() -> Vec<ModeInfo> {
    let brightness = |mode: ModeInfo| {
        mode.with_brightness(BRIGHTNESS_MIN, u32::from(BRIGHTNESS), u32::from(BRIGHTNESS))
            .with_flags(ModeFlags::AUTOMATIC_SAVE)
    };
    let one_color = [Rgb::BLACK];

    vec![
        brightness(ModeInfo::new("Custom", MODE_STATIC).with_per_led_colors()),
        brightness(ModeInfo::new("Static", MODE_STATIC).with_mode_colors(1, 1, &one_color)),
        brightness(
            ModeInfo::new("Breathing", MODE_BREATHING)
                .with_mode_colors(1, 1, &one_color)
                .with_per_led_colors(),
        ),
        brightness(ModeInfo::new("Reactive", MODE_REACTIVE).with_mode_colors(1, 1, &one_color)),
        brightness(
            ModeInfo::new("Explosion", MODE_EXPLOSION)
                .with_directions(ModeFlags::DIRECTION_HV, Direction::Vertical)
                .with_mode_colors(1, 1, &one_color),
        ),
        brightness(
            ModeInfo::new("Spectrum Cycle", MODE_COLOR_CYCLE)
                .with_directions(ModeFlags::DIRECTION_HV, Direction::Horizontal),
        ),
        brightness(
            ModeInfo::new("Rainbow Wave", MODE_WAVE)
                .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        ),
    ]
}

/// Every report `DeviceUpdateMode` (and, for per-key colours,
/// `DeviceUpdateLEDs`) sends for `mode` with `settings`, in order, after the
/// profile selection.
fn mode_update_packets(
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> Vec<[u8; PACKET_LEN]> {
    let per_led = settings.color_mode == ColorMode::PerLed;
    let mut packets = vec![profile_packet(PROFILE)];
    let mut wire_mode = mode.value as u8;
    let mut direction = 0u8;
    let mut color = Rgb::BLACK;

    if per_led {
        wire_mode = MODE_CUSTOM;
        direction = 1;

        // OpenRGB has no per-key modes: all keys breathe or all are static
        let key_mode = if mode.value == MODE_BREATHING {
            0xFF
        } else {
            0x00
        };
        for group in 0..KEY_MODE_GROUPS {
            packets.push(key_mode_packet(PROFILE, group, key_mode));
        }
    }

    match mode.value {
        MODE_EXPLOSION => direction = u8::from(settings.direction == Direction::Horizontal),
        MODE_COLOR_CYCLE => direction = u8::from(settings.direction != Direction::Horizontal),
        MODE_WAVE => direction = settings.direction.openrgb_value() as u8,
        _ => {}
    }

    if settings.color_mode == ColorMode::ModeSpecific {
        color = settings.colors.first().copied().unwrap_or(Rgb::BLACK);
    }

    packets.extend(mode_packets(
        PROFILE,
        wire_mode,
        color,
        direction,
        settings.brightness as u8,
    ));

    if per_led {
        for ((_, key), color) in LEDS.iter().zip(colors) {
            packets.push(key_color_packet(PROFILE, *key, *color));
        }

        packets.push(key_color_packet(PROFILE, KEY_END, Rgb::BLACK));
    }

    packets
}

/// Every report `set_colors` sends, in order.
fn update_packets(colors: &[Rgb]) -> Vec<[u8; PACKET_LEN]> {
    let mut packets = vec![profile_packet(PROFILE)];

    for group in 0..KEY_MODE_GROUPS {
        packets.push(key_mode_packet(PROFILE, group, KEY_MODE_STATIC));
    }

    packets.extend(mode_packets(
        PROFILE,
        MODE_CUSTOM,
        Rgb::BLACK,
        1,
        BRIGHTNESS,
    ));

    for ((_, key), color) in LEDS.iter().zip(colors) {
        packets.push(key_color_packet(PROFILE, *key, *color));
    }

    packets.push(key_color_packet(PROFILE, KEY_END, Rgb::BLACK));
    packets
}

struct Cerberus {
    info: DeviceInfo,
    io: HidDevice,
}

impl Device for Cerberus {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LEDS.len() {
            return Err(wrong_color_count(&self.info.name, colors.len(), LEDS.len()));
        }

        for packet in update_packets(colors) {
            send_feature(&mut self.io, &self.info.name, &packet)?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{}: no such mode", self.info.name)))?;

        if settings.color_mode == ColorMode::PerLed && colors.len() != LEDS.len() {
            return Err(wrong_color_count(&self.info.name, colors.len(), LEDS.len()));
        }

        for packet in mode_update_packets(&mode, settings, colors) {
            send_feature(&mut self.io, &self.info.name, &packet)?;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::check_modes;
    use std::collections::HashSet;

    fn settings(mode: &ModeInfo) -> ModeSettings {
        mode.defaults.clone()
    }

    fn find(name: &str) -> (ModeInfo, usize) {
        let modes = mode_list();
        let index = crate::mode::find_mode(&modes, name).unwrap();
        (modes[index].clone(), index)
    }

    #[test]
    fn modes_match_openrgb() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(
            modes
                .iter()
                .map(|mode| mode.name.as_str())
                .collect::<Vec<_>>(),
            [
                "Custom",
                "Static",
                "Breathing",
                "Reactive",
                "Explosion",
                "Spectrum Cycle",
                "Rainbow Wave"
            ]
        );
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0, 0, 1, 2, 3, 4, 6]
        );
        for mode in &modes {
            assert!(mode.saves_automatically());
            assert!(mode.has_brightness());
            assert_eq!(
                (
                    mode.brightness_min,
                    mode.brightness_max,
                    mode.defaults.brightness
                ),
                (0, 4, 4)
            );
        }

        assert_eq!(modes[0].color_modes(), vec![ColorMode::PerLed]);
        assert_eq!(modes[1].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(
            modes[2].color_modes(),
            vec![ColorMode::PerLed, ColorMode::ModeSpecific]
        );
        assert_eq!(modes[2].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(
            modes[4].directions(),
            vec![Direction::Horizontal, Direction::Vertical]
        );
        assert_eq!(modes[4].defaults.direction, Direction::Vertical);
        assert_eq!(modes[5].defaults.direction, Direction::Horizontal);
        assert_eq!(
            modes[6].directions(),
            vec![Direction::Left, Direction::Right]
        );
        assert_eq!(modes[5].color_modes(), vec![ColorMode::None]);
        assert!(modes.iter().all(|mode| !mode.has_speed()));
    }

    #[test]
    fn custom_mode_matches_set_colors() {
        let (mode, _) = find("Custom");
        let colors = vec![Rgb::new(9, 8, 7); LEDS.len()];

        assert_eq!(
            mode_update_packets(&mode, &settings(&mode), &colors),
            update_packets(&colors)
        );
    }

    #[test]
    fn static_mode_sends_colour_and_brightness() {
        let (mode, _) = find("Static");
        let mut settings = settings(&mode);
        settings.colors = vec![Rgb::new(10, 20, 30)];
        settings.brightness = 2;

        assert_eq!(
            mode_update_packets(&mode, &settings, &[]),
            vec![
                [7, 3, 1, 0, 0, 0, 0, 0],
                [7, 0x0A, 1, 0, 0, 0, 0, 0],
                [7, 0x0B, 1, 0, 10, 20, 30, 0],
                [7, 0x0C, 1, 2, 0, 0, 0, 0],
            ]
        );
    }

    #[test]
    fn breathing_per_key_makes_every_key_breathe() {
        let (mode, _) = find("Breathing");
        let mut settings = settings(&mode);
        settings.color_mode = ColorMode::PerLed;
        let colors = vec![Rgb::new(1, 2, 3); LEDS.len()];
        let packets = mode_update_packets(&mode, &settings, &colors);

        // profile + 4 key modes + 3 mode reports + 105 keys + terminator
        assert_eq!(packets.len(), 1 + 4 + 3 + 105 + 1);
        assert_eq!(packets[1], [7, 0x0E, 1, 0, 0xFF, 0xFF, 0xFF, 0xFF]);
        assert_eq!(packets[4], [7, 0x0E, 1, 3, 0xFF, 0xFF, 0xFF, 0xFF]);
        // "custom" mode 7, direction 1, no colour
        assert_eq!(packets[5], [7, 0x0A, 1, 7, 1, 0, 0, 0]);
        assert_eq!(packets[6], [7, 0x0B, 1, 7, 0, 0, 0, 0]);
        assert_eq!(packets[7], [7, 0x0C, 1, 4, 0, 0, 0, 0]);
        assert_eq!(packets[8], [7, 0x0D, 1, 0x0B, 1, 2, 3, 0]);
        assert_eq!(packets[packets.len() - 1], [7, 0x0D, 1, 0xFF, 0, 0, 0, 0]);
    }

    #[test]
    fn breathing_one_colour_uses_the_mode_byte() {
        let (mode, _) = find("Breathing");
        let mut settings = settings(&mode);
        settings.colors = vec![Rgb::new(5, 6, 7)];
        settings.brightness = 1;
        let packets = mode_update_packets(&mode, &settings, &[]);

        assert_eq!(packets.len(), 4);
        assert_eq!(packets[1], [7, 0x0A, 1, 1, 0, 0, 0, 0]);
        assert_eq!(packets[2], [7, 0x0B, 1, 1, 5, 6, 7, 0]);
        assert_eq!(packets[3], [7, 0x0C, 1, 1, 0, 0, 0, 0]);
    }

    #[test]
    fn direction_bytes_follow_openrgb() {
        let direction_byte = |name: &str, direction: Direction| {
            let (mode, _) = find(name);
            let mut settings = settings(&mode);
            settings.direction = direction;
            mode_update_packets(&mode, &settings, &[])[1][4]
        };

        assert_eq!(direction_byte("Explosion", Direction::Horizontal), 1);
        assert_eq!(direction_byte("Explosion", Direction::Vertical), 0);
        assert_eq!(direction_byte("Spectrum Cycle", Direction::Horizontal), 0);
        assert_eq!(direction_byte("Spectrum Cycle", Direction::Vertical), 1);
        assert_eq!(direction_byte("Rainbow Wave", Direction::Left), 0);
        assert_eq!(direction_byte("Rainbow Wave", Direction::Right), 1);

        // effects that bring their own colours send black
        let (mode, _) = find("Spectrum Cycle");
        let packets = mode_update_packets(&mode, &settings(&mode), &[]);
        assert_eq!(packets[0], [7, 3, 1, 0, 0, 0, 0, 0]);
        assert_eq!(packets[1], [7, 0x0A, 1, 4, 0, 0, 0, 0]);
        assert_eq!(packets[2], [7, 0x0B, 1, 4, 0, 0, 0, 0]);
    }

    /// `set_colors` keeps no mode state: every call selects profile 1, sets
    /// all four key groups to static, enters the "custom" mode (7, direction
    /// 1, full brightness) and only then sends the keys, so it ends whichever
    /// effect ran before. `Cerberus` wraps a hidraw node, so the packet
    /// builder it uses is tested.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = vec![Rgb::new(9, 8, 7); LEDS.len()];
        let packets = update_packets(&colors);

        assert_eq!(packets[0], profile_packet(1));

        for group in 0..4 {
            assert_eq!(
                packets[1 + group as usize],
                key_mode_packet(1, group, KEY_MODE_STATIC)
            );
        }

        assert_eq!(packets[5], [7, 0x0A, 1, 7, 1, 0, 0, 0]);
        assert_eq!(packets[6], [7, 0x0B, 1, 7, 0, 0, 0, 0]);
        assert_eq!(packets[7], [7, 0x0C, 1, 4, 0, 0, 0, 0]);

        // Whatever an effect mode sends, the colour path starts with the
        // same profile, key mode and "custom" mode reports as the Custom mode
        let (custom, _) = find("Custom");
        let custom_packets = mode_update_packets(&custom, &settings(&custom), &colors);
        assert_eq!(packets, custom_packets);

        for mode in mode_list().iter().filter(|mode| mode.name != "Custom") {
            let effect = mode_update_packets(mode, &settings(mode), &colors);
            assert_ne!(effect, packets, "{}", mode.name);
        }
    }

    #[test]
    fn key_table_is_complete_and_unique() {
        let codes: HashSet<u8> = LEDS.iter().map(|(_, code)| *code).collect();
        let names: HashSet<&str> = LEDS.iter().map(|(name, _)| *name).collect();

        assert_eq!(LEDS.len(), 105);
        assert_eq!(codes.len(), 105);
        assert_eq!(names.len(), 105);
        assert_eq!(led_name(0), Some("Key: Escape"));
        assert_eq!(led_name(104), Some("Key: Number Pad Enter"));
        assert_eq!(led_name(105), None);
        assert_eq!(LEDS[1], ("Key: `", 0x0E));
    }

    #[test]
    fn packets_match_the_protocol() {
        assert_eq!(profile_packet(1), [7, 3, 1, 0, 0, 0, 0, 0]);
        assert_eq!(
            key_color_packet(1, 0x0B, Rgb::new(1, 2, 3)),
            [7, 0x0D, 1, 0x0B, 1, 2, 3, 0]
        );
        assert_eq!(key_mode_packet(1, 2, 0), [7, 0x0E, 1, 2, 0, 0, 0, 0]);
        assert_eq!(
            mode_packets(1, 7, Rgb::BLACK, 1, 4),
            [
                [7, 0x0A, 1, 7, 1, 0, 0, 0],
                [7, 0x0B, 1, 7, 0, 0, 0, 0],
                [7, 0x0C, 1, 4, 0, 0, 0, 0],
            ]
        );
    }

    #[test]
    fn update_sequence() {
        let colors = vec![Rgb::new(9, 8, 7); LEDS.len()];
        let packets = update_packets(&colors);

        // profile + 4 key modes + 3 mode reports + 105 keys + terminator
        assert_eq!(packets.len(), 1 + 4 + 3 + 105 + 1);
        assert_eq!(packets[0], profile_packet(1));
        assert_eq!(packets[4][1], 0x0E);
        assert_eq!(packets[5][1], 0x0A);
        assert_eq!(packets[7][1], 0x0C);
        assert_eq!(packets[8], [7, 0x0D, 1, 0x0B, 9, 8, 7, 0]);
        assert_eq!(packets[packets.len() - 1], [7, 0x0D, 1, 0xFF, 0, 0, 0, 0]);
    }

    #[test]
    fn imports_only_full_colour_lists() {
        let mut controller = OpenRgbController::default();
        assert!(import_colors(&controller).is_none());

        controller.colors = vec![Rgb::WHITE; 105];
        assert_eq!(import_colors(&controller).unwrap().len(), 105);
    }
}
