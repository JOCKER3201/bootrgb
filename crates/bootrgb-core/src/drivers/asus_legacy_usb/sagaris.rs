// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS Sagaris GK1100 keyboard (0b05:1835), OpenRGB
//! `AsusSagarisKeyboardController`.
//!
//! Protocol: 65-byte output reports with report id 6, command byte 0x0B:
//!
//! - `06 0B 03`: read the current mode, answered with `.. .. .. <mode>
//!   <brightness> <speed> <colour index>`;
//! - `06 0B 04 00 <index> <r> <g> <b>`: store colour `index` (0..=6) in the
//!   keyboard's global colour table, 4 bits per channel;
//! - `06 0B 01 <mode> <brightness> <speed> <colour index>`: select a mode.
//!
//! OpenRGB exposes the keyboard without any LED (its zone list is empty,
//! the modes carry their own colours) and says the modifier keys are lit
//! independently. bootrgb shows one LED, the static colour: colour 0 is
//! stored and the Static mode (1) with colour index 0 is selected, exactly
//! OpenRGB's "Static" mode. The brightness is kept when the keyboard is
//! already in the Static mode (read with `06 0B 03`, which only reads),
//! otherwise it is OpenRGB's default, 3. Spiral, Custom, Breathing, Reactive,
//! Starry Night and Laser (which take up to 7 colours) are not reachable
//! from bootrgb, the device has no per-key direct mode.
//!
//! The keyboard keeps what it is sent (OpenRGB: `AUTOMATIC_SAVE`).
//!
//! Lighting modes are OpenRGB's eight: Off, Static, Spiral, Custom,
//! Breathing, Reactive, Starry Night and Laser (all `AUTOMATIC_SAVE`). The
//! keyboard has one global table of 7 colours; OpenRGB's `DeviceUpdateMode`
//! stores the mode's colours (1 or 7, 4 bits per channel) with `06 0B 04` and
//! then selects the mode with `06 0B 01`, colour index 0 (7 for Starry Night,
//! which uses the whole table). `set_mode` sends the branch OpenRGB takes
//! when the mode is edited: the colour reports, then the mode report (after
//! draining stale input, then waiting 20 ms for the acknowledgement). The
//! other branch, which OpenRGB takes when it switches to another mode,
//! only reads the stored colours into its GUI state and sends no colours; a
//! stateless tool has no such state. OpenRGB's constructor also reads the
//! current mode and colours back; `modes()` cannot do I/O, so the initial
//! colours are black (what `colors.resize` leaves). Breathing has no
//! brightness, Starry Night and Laser use OpenRGB's swapped brightness and
//! speed defaults (brightness 2, speed 3).

use std::time::Duration;

use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDevice;
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::{send_output, wrong_color_count, Spec, ASUS_USB_VID};

const PACKET_LEN: usize = 65;
const REPORT_ID: u8 = 0x06;
const COMMAND: u8 = 0x0B;

const MODE_STATIC: u8 = 1;
const BRIGHTNESS_MAX: u8 = 3;
const BRIGHTNESS_DEFAULT: u8 = 3;

/// Wire values of OpenRGB's modes (`SAGARIS_KEYBOARD_MODE_*`).
const MODE_OFF: u32 = 0;
const MODE_SPIRAL: u32 = 2;
const MODE_CUSTOM: u32 = 3;
const MODE_BREATHING: u32 = 4;
const MODE_REACTIVE: u32 = 5;
const MODE_STARRY_NIGHT: u32 = 6;
const MODE_LASER: u32 = 7;
/// Size of the keyboard's global colour table.
const COLOR_SLOTS: usize = 7;
/// OpenRGB `SAGARIS_KEYBOARD_SPEED_*` (0..=3, default 2).
const SPEED_MAX: u32 = 3;
const SPEED_DEFAULT: u32 = 2;
/// The colour index Starry Night selects (all 7 colours).
const STARRY_NIGHT_COLOR_INDEX: u8 = 7;
/// OpenRGB's Static mode never sets a speed.
const SPEED: u8 = 0;
/// The colour slot the Static mode shows.
const COLOR_INDEX: u8 = 0;

/// How long to wait for the mode answer (OpenRGB: 100 ms).
const READ_TIMEOUT: Duration = Duration::from_millis(100);
/// How long to wait for the acknowledgement of a mode change (20 ms).
const ACK_TIMEOUT: Duration = Duration::from_millis(20);
/// Stale reports drained before a request.
const DRAIN_LIMIT: usize = 64;

pub(super) static SPEC: Spec = Spec {
    driver: "asus_legacy_usb_sagaris",
    name: "ASUS Sagaris GK1100",
    kind: DeviceKind::Keyboard,
    vendor_id: ASUS_USB_VID,
    product_id: 0x1835,
    interface: 1,
    usage_page: 0xFF02,
    usage: 2,
    zones,
    build,
    import_colors,
};

fn zones() -> Vec<ZoneInfo> {
    vec![ZoneInfo::fixed("Keyboard", 1)]
}

fn build(info: DeviceInfo, io: HidDevice) -> Box<dyn Device> {
    Box::new(Sagaris { info, io })
}

/// The static colour of a profile: the first colour of the active mode, black
/// for "Off". OpenRGB's zone list is empty, so the profile has no LED colours.
fn import_colors(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    let mode = controller.modes.get(controller.active_mode?)?;

    if mode.name == "Off" {
        return Some(vec![Rgb::BLACK]);
    }

    mode.colors.first().map(|color| vec![*color])
}

fn packet(command: u8, args: &[u8]) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0] = REPORT_ID;
    packet[1] = COMMAND;
    packet[2] = command;
    packet[3..3 + args.len()].copy_from_slice(args);
    packet
}

/// `GetMode`.
fn get_mode_packet() -> [u8; PACKET_LEN] {
    packet(0x03, &[])
}

/// `SetColor`; the keyboard takes 4 bits per channel.
fn set_color_packet(index: u8, color: Rgb) -> [u8; PACKET_LEN] {
    packet(
        0x04,
        &[0x00, index, color.r / 16, color.g / 16, color.b / 16],
    )
}

/// `SetMode`.
fn set_mode_packet(mode: u8, brightness: u8, speed: u8, color_index: u8) -> [u8; PACKET_LEN] {
    packet(0x01, &[mode, brightness, speed, color_index])
}

/// The two reports `set_colors` sends: colour 0 into the table, then the
/// Static mode on that colour (OpenRGB's "Static" mode). Every call selects
/// the Static mode, so a running effect ends.
fn static_color_packets(color: Rgb, brightness: u8) -> [[u8; PACKET_LEN]; 2] {
    [
        set_color_packet(COLOR_INDEX, color),
        set_mode_packet(MODE_STATIC, brightness, SPEED, COLOR_INDEX),
    ]
}

/// OpenRGB's `modes` list. The colours start black (`colors.resize`).
fn mode_list() -> Vec<ModeInfo> {
    let max = u32::from(BRIGHTNESS_MAX);
    let default = u32::from(BRIGHTNESS_DEFAULT);
    let colors = |count: usize| vec![Rgb::BLACK; count];
    let base = |name: &str, value: u32, count: usize| {
        ModeInfo::new(name, value)
            .with_mode_colors(count, count, &colors(count))
            .with_flags(ModeFlags::AUTOMATIC_SAVE)
    };

    vec![
        ModeInfo::new("Off", MODE_OFF).with_flags(ModeFlags::AUTOMATIC_SAVE),
        base("Static", u32::from(MODE_STATIC), 1).with_brightness(0, max, default),
        base("Spiral", MODE_SPIRAL, COLOR_SLOTS)
            .with_brightness(0, max, default)
            .with_speed(0, SPEED_MAX, SPEED_DEFAULT),
        base("Custom", MODE_CUSTOM, COLOR_SLOTS).with_brightness(0, max, default),
        // OpenRGB takes the speed range and default from the brightness constants
        base("Breathing", MODE_BREATHING, COLOR_SLOTS).with_speed(0, max, default),
        base("Reactive", MODE_REACTIVE, 1)
            .with_brightness(0, max, default)
            .with_speed(0, SPEED_MAX, SPEED_DEFAULT),
        // brightness and speed constants are swapped in OpenRGB
        base("Starry Night", MODE_STARRY_NIGHT, COLOR_SLOTS)
            .with_brightness(0, SPEED_MAX, SPEED_DEFAULT)
            .with_speed(0, max, default),
        base("Laser", MODE_LASER, COLOR_SLOTS)
            .with_brightness(0, SPEED_MAX, SPEED_DEFAULT)
            .with_speed(0, max, default),
    ]
}

/// The reports of `DeviceUpdateMode`: one colour report per mode colour,
/// then the mode report.
fn mode_update_packets(
    mode: &ModeInfo,
    settings: &ModeSettings,
) -> (Vec<[u8; PACKET_LEN]>, [u8; PACKET_LEN]) {
    let colors = settings
        .colors
        .iter()
        .take(mode.colors_max)
        .enumerate()
        .map(|(index, color)| set_color_packet(index as u8, *color))
        .collect();
    let color_index = if mode.value == MODE_STARRY_NIGHT {
        STARRY_NIGHT_COLOR_INDEX
    } else {
        0
    };
    let mode_report = set_mode_packet(
        mode.value as u8,
        settings.brightness as u8,
        settings.speed as u8,
        color_index,
    );

    (colors, mode_report)
}

/// The mode and brightness of a `GetMode` answer.
fn parse_mode(report: &[u8]) -> Option<(u8, u8)> {
    if report.len() < 7 {
        return None;
    }

    Some((report[3], report[4]))
}

/// The brightness to use: the current one when the keyboard already shows
/// the Static mode, else the default.
fn choose_brightness(current: Option<(u8, u8)>) -> u8 {
    match current {
        Some((MODE_STATIC, brightness)) if brightness <= BRIGHTNESS_MAX => brightness,
        _ => BRIGHTNESS_DEFAULT,
    }
}

struct Sagaris {
    info: DeviceInfo,
    io: HidDevice,
}

impl Sagaris {
    /// Throws away reports that are waiting (`ClearResponses`).
    fn drain(&mut self) {
        let mut buffer = [0u8; PACKET_LEN];

        for _ in 0..DRAIN_LIMIT {
            match self.io.read_timeout(&mut buffer, Duration::ZERO) {
                Ok(read) if read > 0 => {}
                _ => break,
            }
        }
    }

    /// `GetMode`: `None` when the keyboard does not answer.
    fn current_mode(&mut self) -> Option<(u8, u8)> {
        self.drain();
        send_output(&mut self.io, &self.info.name, &get_mode_packet()).ok()?;

        let mut buffer = [0u8; PACKET_LEN];
        let read = self.io.read_timeout(&mut buffer, READ_TIMEOUT).ok()?;
        parse_mode(&buffer[..read])
    }
}

impl Device for Sagaris {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(wrong_color_count(&self.info.name, colors.len(), 1));
        };

        let brightness = choose_brightness(self.current_mode());

        self.drain();

        for packet in static_color_packets(*color, brightness) {
            send_output(&mut self.io, &self.info.name, &packet)?;
        }

        // OpenRGB waits for the acknowledgement of a mode change
        let mut ack = [0u8; PACKET_LEN];
        let _ = self.io.read_timeout(&mut ack, ACK_TIMEOUT);

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{}: no such mode", self.info.name)))?;
        let (color_reports, mode_report) = mode_update_packets(&mode, settings);

        for report in &color_reports {
            send_output(&mut self.io, &self.info.name, report)?;
        }

        // `SetMode` clears stale input first and waits for the answer after
        self.drain();
        send_output(&mut self.io, &self.info.name, &mode_report)?;

        let mut ack = [0u8; PACKET_LEN];
        let _ = self.io.read_timeout(&mut ack, ACK_TIMEOUT);

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ColorMode};
    use crate::openrgb::OpenRgbMode;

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
                "Off",
                "Static",
                "Spiral",
                "Custom",
                "Breathing",
                "Reactive",
                "Starry Night",
                "Laser"
            ]
        );
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0, 1, 2, 3, 4, 5, 6, 7]
        );
        assert!(modes.iter().all(|mode| mode.saves_automatically()));
        assert_eq!(
            modes.iter().map(|mode| mode.colors_max).collect::<Vec<_>>(),
            [0, 1, 7, 7, 7, 1, 7, 7]
        );
        assert_eq!(modes[0].color_modes(), vec![ColorMode::None]);

        // Breathing: speed only, 0..=3, default 3
        let breathing = &modes[4];
        assert!(breathing.has_speed() && !breathing.has_brightness());
        assert_eq!(
            (
                breathing.speed_min,
                breathing.speed_max,
                breathing.defaults.speed
            ),
            (0, 3, 3)
        );

        // Starry Night and Laser: brightness default 2, speed default 3
        for mode in &modes[6..] {
            assert_eq!(mode.defaults.brightness, 2);
            assert_eq!(mode.defaults.speed, 3);
        }

        // Spiral: brightness default 3, speed default 2
        assert_eq!(modes[2].defaults.brightness, 3);
        assert_eq!(modes[2].defaults.speed, 2);
        assert!(!modes[1].has_speed() && modes[1].has_brightness());
    }

    #[test]
    fn static_mode_stores_the_colour_then_selects_the_mode() {
        let modes = mode_list();
        let mut settings = modes[1].defaults.clone();
        settings.colors = vec![Rgb::new(255, 128, 15)];
        settings.brightness = 2;
        let (colors, mode) = mode_update_packets(&modes[1], &settings);

        assert_eq!(colors.len(), 1);
        assert_eq!(&colors[0][..8], &[6, 0x0B, 4, 0, 0, 15, 8, 0]);
        assert_eq!(&mode[..7], &[6, 0x0B, 1, 1, 2, 0, 0]);
        // the same as set_colors: static, colour index 0
        assert_eq!(mode, set_mode_packet(MODE_STATIC, 2, 0, 0));
    }

    /// `set_colors` keeps no mode state: after any mode (the keyboard reports
    /// that mode, so the default brightness is used) it stores colour 0 and
    /// selects the Static mode on it again. `Sagaris` wraps a hidraw node, so
    /// the packet builders it uses are tested.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(255, 128, 15);
        let packets =
            static_color_packets(color, choose_brightness(Some((MODE_BREATHING as u8, 2))));

        assert_eq!(packets[0], set_color_packet(0, color));
        assert_eq!(&packets[1][..7], &[6, 0x0B, 1, MODE_STATIC, 3, 0, 0]);

        for mode in &mode_list() {
            let (colors, report) = mode_update_packets(mode, &mode.defaults);

            if mode.value == u32::from(MODE_STATIC) {
                assert_eq!(report[2..4], packets[1][2..4]);
                continue;
            }

            // The effect's own report selects another mode, which the Static
            // report of `set_colors` replaces
            assert_eq!(report[3], mode.value as u8, "{}", mode.name);
            assert_ne!(report[3], packets[1][3], "{}", mode.name);
            assert!(colors.iter().all(|packet| packet[2] == 0x04));
        }
    }

    #[test]
    fn seven_colour_modes_fill_the_table() {
        let modes = mode_list();
        let index = find_mode(&modes, "Spiral").unwrap();
        let mut settings = modes[index].defaults.clone();
        settings.colors = (0..7).map(|n| Rgb::new(n * 16, 32, 255)).collect();
        settings.speed = 1;
        let (colors, mode) = mode_update_packets(&modes[index], &settings);

        assert_eq!(colors.len(), 7);
        assert_eq!(&colors[3][..8], &[6, 0x0B, 4, 0, 3, 3, 2, 15]);
        assert_eq!(&colors[6][..5], &[6, 0x0B, 4, 0, 6]);
        // brightness 3 (default), speed 1, colour index 0
        assert_eq!(&mode[..7], &[6, 0x0B, 1, 2, 3, 1, 0]);
    }

    #[test]
    fn starry_night_selects_colour_index_seven() {
        let modes = mode_list();
        let index = find_mode(&modes, "Starry Night").unwrap();
        let (_, mode) = mode_update_packets(&modes[index], &modes[index].defaults);

        assert_eq!(&mode[..7], &[6, 0x0B, 1, 6, 2, 3, 7]);
    }

    #[test]
    fn off_and_breathing_send_what_they_have() {
        let modes = mode_list();
        let (colors, mode) = mode_update_packets(&modes[0], &modes[0].defaults);

        assert!(colors.is_empty());
        assert_eq!(&mode[..7], &[6, 0x0B, 1, 0, 0, 0, 0]);

        let (colors, mode) = mode_update_packets(&modes[4], &modes[4].defaults);
        assert_eq!(colors.len(), 7);
        // no brightness byte, speed 3
        assert_eq!(&mode[..7], &[6, 0x0B, 1, 4, 0, 3, 0]);
    }

    #[test]
    fn packets_match_the_protocol() {
        let get = get_mode_packet();
        assert_eq!(get.len(), 65);
        assert_eq!(&get[..4], &[6, 0x0B, 3, 0]);

        let color = set_color_packet(0, Rgb::new(255, 128, 15));
        assert_eq!(&color[..8], &[6, 0x0B, 4, 0, 0, 15, 8, 0]);
        assert!(color[8..].iter().all(|&byte| byte == 0));

        let mode = set_mode_packet(1, 3, 0, 0);
        assert_eq!(&mode[..7], &[6, 0x0B, 1, 1, 3, 0, 0]);
    }

    #[test]
    fn mode_answers() {
        let mut report = [0u8; 65];
        report[..7].copy_from_slice(&[6, 0x0B, 3, 1, 2, 2, 0]);

        assert_eq!(parse_mode(&report), Some((1, 2)));
        assert_eq!(parse_mode(&report[..6]), None);

        assert_eq!(choose_brightness(Some((1, 2))), 2);
        assert_eq!(choose_brightness(Some((1, 9))), 3);
        assert_eq!(choose_brightness(Some((4, 1))), 3);
        assert_eq!(choose_brightness(None), 3);
    }

    #[test]
    fn imports_the_active_mode_colour() {
        let mut controller = OpenRgbController {
            modes: vec![
                OpenRgbMode {
                    name: "Off".into(),
                    colors: Vec::new(),
                },
                OpenRgbMode {
                    name: "Static".into(),
                    colors: vec![Rgb::new(1, 2, 3)],
                },
            ],
            active_mode: Some(1),
            ..OpenRgbController::default()
        };

        assert_eq!(import_colors(&controller), Some(vec![Rgb::new(1, 2, 3)]));

        controller.active_mode = Some(0);
        assert_eq!(import_colors(&controller), Some(vec![Rgb::BLACK]));

        controller.active_mode = None;
        assert_eq!(import_colors(&controller), None);
    }
}
