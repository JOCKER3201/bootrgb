// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Wireless Glorious Model O / D, over the dongle or the cable (OpenRGB
//! `SinowealthGMOWController`, `RGBController_GMOW`).
//!
//! OpenRGB gives these mice no LEDs, only modes with their own colours.
//! bootrgb shows one LED and `set_colors` uses the "Static" mode (4) for
//! it, or "Off" (0) for black (OpenRGB's Static turns pure black into
//! 01 00 00). Every change sends three 65-byte feature reports with report
//! id 0, 50 ms apart, exactly like `SetMode`:
//!
//! - the mode packet: byte 3 = 0x02, byte 4 = length, byte 5 = 0x02, byte 7
//!   = 0x01, byte 8 = 0xFF, byte 9 = mode, byte 11 = rate, bytes 12.. = the
//!   mode's colours as R, G, B (pure black is sent as 01 00 00);
//! - the wired brightness packet: bytes 3..6 = 0x02, byte 7 = 0x01, byte 8
//!   = brightness;
//! - the wireless brightness packet: the same with byte 7 = 0x00.
//!
//! `set_colors` sends brightness 0xFF (OpenRGB's default is 0x7F).
//!
//! # Modes
//!
//! The nine modes of `RGBController_GMOW`, all "automatic save"; the mode
//! number is the position in the list, as in OpenRGB (which sends
//! `active_mode`). Length and rate per mode:
//!
//! | Mode | Length | Rate | Colours |
//! |---|---|---|---|
//! | Off | 5 | 9 | none |
//! | Rainbow Wave, Tail, Wave | 5 | speed | none |
//! | Spectrum Cycle | 5 | speed | byte 12 = 0xFF |
//! | Custom Breathing, Rave | 3 * colours + 5 | speed | 2..7 / 1..2 |
//! | Static | 5 | 9 | 1 |
//! | Breathing | 8 | speed | 1 |
//!
//! Both brightness packets carry the mode's brightness (0 for "Off", which
//! has none in OpenRGB).

use std::thread;
use std::time::Duration;

use super::{color_at, mode_at, FeatureIo};
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::hid::HidDevice;
use crate::mode::{Direction, ModeFlags, ModeInfo, ModeSettings};

/// `GMOW_PACKET_SIZE`: report id 0 plus 64 bytes.
const PACKET_SIZE: usize = 65;
/// `GMOW_MODE_*`.
const MODE_OFF: u8 = 0x00;
const MODE_RAINBOW_WAVE: u8 = 0x01;
const MODE_SPECTRUM_CYCLE: u8 = 0x02;
const MODE_CUSTOM_BREATHING: u8 = 0x03;
const MODE_STATIC: u8 = 0x04;
const MODE_BREATHING: u8 = 0x05;
const MODE_TAIL: u8 = 0x06;
const MODE_RAVE: u8 = 0x07;
const MODE_WAVE: u8 = 0x08;
/// `GMOW_SPEED1_*` and `GMOW_SPEED2_*` (slowest, middle, fastest).
const SPEED1: (u32, u32, u32) = (0x14, 0x0B, 0x01);
const SPEED2: (u32, u32, u32) = (0xC8, 0x6E, 0x0A);
/// `GMOW_BRIGHTNESS_*`.
const BRIGHTNESS_MIN: u32 = 0x00;
const BRIGHTNESS_MID: u32 = 0x7F;
const BRIGHTNESS_MAX: u32 = 0xFF;
/// The rate byte of Static and Off.
const FIXED_RATE: u8 = 0x09;
const PACKET_DELAY: Duration = Duration::from_millis(50);

/// A colour as the mouse takes it: pure black becomes 01 00 00.
fn wire_color(color: Rgb) -> [u8; 3] {
    if color == Rgb::BLACK {
        [0x01, 0x00, 0x00]
    } else {
        [color.r, color.g, color.b]
    }
}

/// The mode packet of OpenRGB's `SetMode` for `mode` with `speed` and
/// the mode colours `colors`.
pub(super) fn mode_packet_for(mode: u8, speed: u8, colors: &[Rgb]) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[0x03] = 0x02;
    packet[0x05] = 0x02;
    packet[0x07] = 0x01;
    packet[0x08] = 0xFF;
    packet[0x09] = mode;

    let put_colors = |packet: &mut [u8; PACKET_SIZE], count: usize| {
        for index in 0..count {
            let offset = 0x0C + 3 * index;
            packet[offset..offset + 3].copy_from_slice(&wire_color(color_at(colors, index)));
        }
    };

    match mode {
        MODE_RAINBOW_WAVE | MODE_TAIL | MODE_WAVE => {
            packet[0x04] = 0x05;
            packet[0x0B] = speed;
        }
        MODE_SPECTRUM_CYCLE => {
            packet[0x04] = 0x05;
            packet[0x0B] = speed;
            packet[0x0C] = 0xFF;
        }
        MODE_CUSTOM_BREATHING | MODE_RAVE => {
            // The colour list is at most 7 long (`colors_max`)
            let count = colors.len().min(7);
            packet[0x04] = count as u8 * 3 + 5;
            packet[0x0B] = speed;
            put_colors(&mut packet, count);
        }
        MODE_STATIC => {
            packet[0x04] = 0x05;
            packet[0x0B] = FIXED_RATE;
            put_colors(&mut packet, 1);
        }
        MODE_BREATHING => {
            packet[0x04] = 0x08;
            packet[0x0B] = speed;
            put_colors(&mut packet, 1);
        }
        MODE_OFF => {
            packet[0x04] = 0x05;
            packet[0x0B] = FIXED_RATE;
        }
        _ => {}
    }

    packet
}

/// The mode packet for a static colour (black selects "Off").
pub(super) fn mode_packet(color: Rgb) -> [u8; PACKET_SIZE] {
    if color == Rgb::BLACK {
        mode_packet_for(MODE_OFF, 0, &[])
    } else {
        mode_packet_for(MODE_STATIC, 0, &[color])
    }
}

/// The wired (`wired == true`) or wireless brightness packet.
pub(super) fn brightness_packet(wired: bool, brightness: u8) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[0x03] = 0x02;
    packet[0x04] = 0x02;
    packet[0x05] = 0x02;
    packet[0x06] = 0x02;
    packet[0x07] = u8::from(wired);
    packet[0x08] = brightness;
    packet
}

/// Sends a mode packet and both brightness packets, 50 ms apart (OpenRGB
/// `SetMode`).
fn send_mode<I: FeatureIo>(
    io: &mut I,
    mode_packet: [u8; PACKET_SIZE],
    brightness: u8,
    delay: Duration,
) -> Result<(), Error> {
    let packets = [
        mode_packet,
        brightness_packet(true, brightness),
        brightness_packet(false, brightness),
    ];

    for packet in packets {
        thread::sleep(delay);
        io.send_feature(&packet)
            .map_err(|err| Error::io("Glorious wireless mouse", err))?;
    }

    Ok(())
}

/// OpenRGB `SetMode` for Static/Off.
pub(super) fn write_static<I: FeatureIo>(
    io: &mut I,
    color: Rgb,
    delay: Duration,
) -> Result<(), Error> {
    send_mode(io, mode_packet(color), BRIGHTNESS_MAX as u8, delay)
}

/// OpenRGB `RGBController_GMOW::DeviceUpdateMode` for `mode` with
/// `settings`.
pub(super) fn write_mode<I: FeatureIo>(
    io: &mut I,
    mode: &ModeInfo,
    settings: &ModeSettings,
    delay: Duration,
) -> Result<(), Error> {
    let packet = mode_packet_for(mode.value as u8, settings.speed as u8, &settings.colors);
    send_mode(io, packet, settings.brightness as u8, delay)
}

/// The modes of `RGBController_GMOW`, in its order (the order is the mode
/// number).
pub(super) fn wireless_modes() -> Vec<ModeInfo> {
    let mode = |name: &str, value: u8| {
        ModeInfo::new(name, u32::from(value)).with_flags(ModeFlags::AUTOMATIC_SAVE)
    };
    let effect = |name: &str, value: u8, (slowest, middle, fastest): (u32, u32, u32)| {
        mode(name, value)
            .with_speed(slowest, fastest, middle)
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MID)
    };

    vec![
        mode("Off", MODE_OFF),
        // OpenRGB sets the direction "up" without offering directions
        effect("Rainbow Wave", MODE_RAINBOW_WAVE, SPEED1)
            .with_directions(ModeFlags::NONE, Direction::Up),
        effect("Spectrum Cycle", MODE_SPECTRUM_CYCLE, SPEED1),
        effect("Custom Breathing", MODE_CUSTOM_BREATHING, SPEED1).with_mode_colors(
            2,
            7,
            &[Rgb::BLACK; 7],
        ),
        mode("Static", MODE_STATIC)
            .with_mode_colors(1, 1, &[Rgb::BLACK])
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MID),
        effect("Breathing", MODE_BREATHING, SPEED1).with_mode_colors(1, 1, &[Rgb::BLACK]),
        effect("Tail", MODE_TAIL, SPEED1),
        effect("Rave", MODE_RAVE, SPEED2).with_mode_colors(1, 2, &[Rgb::BLACK; 2]),
        effect("Wave", MODE_WAVE, SPEED2),
    ]
}

pub(super) struct WirelessMouse {
    info: DeviceInfo,
    io: HidDevice,
}

impl WirelessMouse {
    pub(super) fn new(info: DeviceInfo, io: HidDevice) -> Self {
        WirelessMouse { info, io }
    }
}

impl Device for WirelessMouse {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);
        write_static(&mut self.io, color, PACKET_DELAY)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        wireless_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_at(wireless_modes(), index, &self.info.name)?;
        write_mode(&mut self.io, &mode, settings, PACKET_DELAY)
    }
}

#[cfg(test)]
mod tests {
    use super::super::fake::FakeIo;
    use super::*;
    use crate::mode::{check_modes, ModeChoice};

    #[test]
    fn static_and_off_packets() {
        let packet = mode_packet(Rgb::new(0x10, 0x20, 0x30));
        assert_eq!(
            &packet[..15],
            &[0, 0, 0, 0x02, 0x05, 0x02, 0, 0x01, 0xFF, 0x04, 0, 0x09, 0x10, 0x20, 0x30]
        );

        let off = mode_packet(Rgb::BLACK);
        assert_eq!(off[0x09], 0x00);
        assert_eq!(off[0x0B], 0x09);
        assert_eq!(&off[0x0C..0x0F], &[0, 0, 0]);
    }

    #[test]
    fn sends_mode_then_both_brightness_packets() {
        let mut io = FakeIo::default();
        write_static(&mut io, Rgb::WHITE, Duration::ZERO).unwrap();

        assert_eq!(io.sent.len(), 3);
        assert!(io
            .sent
            .iter()
            .all(|packet| packet.len() == 65 && packet[0] == 0));
        assert_eq!(&io.sent[1][3..9], &[2, 2, 2, 2, 1, 0xFF]);
        assert_eq!(&io.sent[2][3..9], &[2, 2, 2, 2, 0, 0xFF]);
    }

    #[test]
    fn mode_list_is_consistent() {
        let modes = wireless_modes();
        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        // OpenRGB sends the position in the list as the mode number
        for (index, mode) in modes.iter().enumerate() {
            assert_eq!(mode.value as usize, index, "{}", mode.name);
            assert!(mode.saves_automatically());
        }
        assert_eq!(modes[3].name, "Custom Breathing");
        assert_eq!((modes[3].colors_min, modes[3].colors_max), (2, 7));
        assert_eq!((modes[7].speed_min, modes[7].speed_max), (0xC8, 0x0A));
        assert_eq!(modes[1].defaults.speed, 0x0B);
    }

    fn sent_for(index: usize, choice: ModeChoice) -> Vec<Vec<u8>> {
        let mode = &wireless_modes()[index];
        let mut io = FakeIo::default();
        write_mode(&mut io, mode, &mode.settings(&choice), Duration::ZERO).unwrap();
        assert_eq!(io.sent.len(), 3);
        io.sent
    }

    #[test]
    fn set_colors_after_mode_matches_a_fresh_device() {
        let color = Rgb::new(0x10, 0x20, 0x30);
        let mut fresh = FakeIo::default();

        write_static(&mut fresh, color, Duration::ZERO).unwrap();

        // The mode packet names its mode and the brightness packets follow:
        // Static replaces every effect
        for mode in wireless_modes()
            .iter()
            .filter(|mode| mode.value != u32::from(MODE_STATIC))
        {
            let mut io = FakeIo::default();
            let settings = mode.settings(&ModeChoice::new(&mode.name));

            write_mode(&mut io, mode, &settings, Duration::ZERO).unwrap();
            let before = io.sent.len();
            write_static(&mut io, color, Duration::ZERO).unwrap();

            assert_eq!(io.sent[before..], fresh.sent[..], "{}", mode.name);
            assert_eq!(io.sent[before][9], MODE_STATIC, "{}", mode.name);
        }
    }

    #[test]
    fn rainbow_wave_speed_and_brightness() {
        let sent = sent_for(
            1,
            ModeChoice {
                speed: Some(0x05),
                brightness: Some(0x40),
                ..ModeChoice::new("Rainbow Wave")
            },
        );
        assert_eq!(
            &sent[0][..13],
            &[0, 0, 0, 0x02, 0x05, 0x02, 0, 0x01, 0xFF, 0x01, 0, 0x05, 0]
        );
        assert_eq!(&sent[1][3..9], &[2, 2, 2, 2, 1, 0x40]);
        assert_eq!(&sent[2][3..9], &[2, 2, 2, 2, 0, 0x40]);
    }

    #[test]
    fn custom_breathing_colours() {
        let sent = sent_for(
            3,
            ModeChoice {
                colors: Some(vec![Rgb::new(0x10, 0x20, 0x30), Rgb::BLACK, Rgb::WHITE]),
                ..ModeChoice::new("Custom Breathing")
            },
        );
        let packet = &sent[0];
        assert_eq!((packet[0x04], packet[0x09], packet[0x0B]), (14, 0x03, 0x0B));
        assert_eq!(
            &packet[0x0C..0x15],
            &[0x10, 0x20, 0x30, 0x01, 0, 0, 0xFF, 0xFF, 0xFF]
        );
        assert!(packet[0x15..].iter().all(|&byte| byte == 0));

        // The initial list has seven (black) colours
        let sent = sent_for(3, ModeChoice::new("Custom Breathing"));
        assert_eq!(sent[0][0x04], 26);
        assert_eq!(&sent[0][0x0C..0x0F], &[0x01, 0, 0]);
    }

    #[test]
    fn static_breathing_spectrum_and_off() {
        let red = Rgb::new(0xFF, 0, 0);
        let sent = sent_for(
            4,
            ModeChoice {
                colors: Some(vec![red]),
                ..ModeChoice::new("Static")
            },
        );
        assert_eq!(
            &sent[0][0x04..0x0F],
            &[0x05, 0x02, 0, 0x01, 0xFF, 0x04, 0, 0x09, 0xFF, 0, 0]
        );
        assert_eq!(sent[1][8], 0x7F);

        let sent = sent_for(
            5,
            ModeChoice {
                colors: Some(vec![red]),
                speed: Some(0x14),
                ..ModeChoice::new("Breathing")
            },
        );
        assert_eq!(
            (sent[0][0x04], sent[0][0x0B], sent[0][0x0C]),
            (0x08, 0x14, 0xFF)
        );

        let sent = sent_for(2, ModeChoice::new("Spectrum Cycle"));
        assert_eq!(
            (sent[0][0x04], sent[0][0x0B], sent[0][0x0C]),
            (0x05, 0x0B, 0xFF)
        );

        // Off has no brightness in OpenRGB, so both brightness packets carry 0
        let sent = sent_for(0, ModeChoice::new("Off"));
        assert_eq!(sent[0], mode_packet(Rgb::BLACK));
        assert_eq!((sent[1][8], sent[2][8]), (0, 0));
    }
}
