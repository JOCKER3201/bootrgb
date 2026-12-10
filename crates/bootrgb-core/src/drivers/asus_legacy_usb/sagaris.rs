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

use std::time::Duration;

use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDevice;
use crate::openrgb::OpenRgbController;

use super::{send_output, wrong_color_count, Spec, ASUS_USB_VID};

const PACKET_LEN: usize = 65;
const REPORT_ID: u8 = 0x06;
const COMMAND: u8 = 0x0B;

const MODE_STATIC: u8 = 1;
const BRIGHTNESS_MAX: u8 = 3;
const BRIGHTNESS_DEFAULT: u8 = 3;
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
        send_output(
            &mut self.io,
            &self.info.name,
            &set_color_packet(COLOR_INDEX, *color),
        )?;
        send_output(
            &mut self.io,
            &self.info.name,
            &set_mode_packet(MODE_STATIC, brightness, SPEED, COLOR_INDEX),
        )?;

        // OpenRGB waits for the acknowledgement of a mode change
        let mut ack = [0u8; PACKET_LEN];
        let _ = self.io.read_timeout(&mut ack, ACK_TIMEOUT);

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb::OpenRgbMode;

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
