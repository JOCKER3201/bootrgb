// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Sinowealth 0x010C keyboards: AULA F75 / F87 Pro / F99, Kreo Swarm,
//! LEOBOG Hi75C Pro, Redragon K686 Eisa Pro (OpenRGB
//! `SinowealthKeyboard10cController`, `RGBController_SinowealthKeyboard10c`,
//! `SinowealthKeyboard10cDevices`).
//!
//! Detection asks for the model with the 520-byte feature report
//! `06 82 01 00 01 00 06 00..` and reads feature report 6 back; byte 13 is
//! the model id (see `MODELS` in the layouts module).
//!
//! Direct mode: one 520-byte feature report `06 08 00 00 01 00 7A 01`
//! followed by R, G, B per LED index from byte 8, then 1 ms of rest. The
//! LED index is the hardware index of the layout, so the zone has as many
//! LEDs as the highest index plus one; indices without a key are sent like
//! any other.
//!
//! The keyboard falls back to its own effect when it stops receiving direct
//! packets; OpenRGB resends the colours every second from a keep-alive
//! thread. bootrgb applies colours once, so the colours only stay while
//! something keeps sending them.
//!
//! # Modes
//!
//! OpenRGB's two modes, "Off" (0) and "Direct" (1), neither "automatic
//! save". `DeviceUpdateMode` sends nothing; OpenRGB's "Off" only stops its
//! keep-alive thread, so the keyboard returns to its own effect. bootrgb's
//! "Off" therefore sends nothing either, and "Direct" is `set_colors`.

use std::thread;
use std::time::Duration;

use super::keyboard_10c_layouts::MODELS;
use super::{mode_at, FeatureIo};
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::hid::HidDevice;
use crate::mode::{ModeInfo, ModeSettings};

pub(super) const REPORT_ID: u8 = 0x06;
pub(super) const REPORT_SIZE: usize = 520;
/// Where the model id sits in the detection answer.
pub(super) const MODEL_ID_OFFSET: usize = 13;
const COLORS_OFFSET: usize = 8;
const PACKET_REST: Duration = Duration::from_millis(1);
/// `MODE_OFF` and `MODE_DIRECT`.
const MODE_OFF: u32 = 0x00;
const MODE_DIRECT: u32 = 0x01;

/// A known model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Model {
    pub id: u8,
    pub name: &'static str,
    pub vendor: &'static str,
    /// Key name per hardware LED index; empty where no key sits.
    pub leds: &'static [&'static str],
}

fn from_entry(entry: &(u8, &'static str, &'static str, &'static [&'static str])) -> Model {
    Model {
        id: entry.0,
        name: entry.1,
        vendor: entry.2,
        leds: entry.3,
    }
}

/// The model with detection id `id`.
pub(super) fn model(id: u8) -> Option<Model> {
    MODELS.iter().find(|entry| entry.0 == id).map(from_entry)
}

/// The model OpenRGB names `name` (its controller name).
pub(super) fn model_by_name(name: &str) -> Option<Model> {
    MODELS.iter().find(|entry| entry.1 == name).map(from_entry)
}

/// The model query sent during detection.
pub(super) fn model_request() -> Vec<u8> {
    let mut request = vec![0u8; REPORT_SIZE];
    request[..7].copy_from_slice(&[REPORT_ID, 0x82, 0x01, 0x00, 0x01, 0x00, 0x06]);
    request
}

/// The direct-mode packet (OpenRGB `SetLEDsDirect`).
pub(super) fn direct_packet(colors: &[Rgb]) -> Vec<u8> {
    let mut packet = vec![0u8; REPORT_SIZE];
    packet[0x00] = REPORT_ID;
    packet[0x01] = 0x08;
    packet[0x04] = 0x01;
    packet[0x06] = 0x7A;
    packet[0x07] = 0x01;

    for (chunk, color) in packet[COLORS_OFFSET..]
        .as_chunks_mut::<3>()
        .0
        .iter_mut()
        .zip(colors)
    {
        chunk.copy_from_slice(&[color.r, color.g, color.b]);
    }

    packet
}

pub(super) fn write_direct<I: FeatureIo>(io: &mut I, colors: &[Rgb]) -> Result<(), Error> {
    io.send_feature(&direct_packet(colors))
        .map_err(|err| Error::io("Sinowealth keyboard", err))?;
    thread::sleep(PACKET_REST);
    Ok(())
}

/// The modes of `RGBController_SinowealthKeyboard10c`, in its order.
pub(super) fn keyboard_modes() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Off", MODE_OFF),
        ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors(),
    ]
}

pub(super) struct Keyboard10c {
    info: DeviceInfo,
    io: HidDevice,
}

impl Keyboard10c {
    pub(super) fn new(info: DeviceInfo, io: HidDevice) -> Self {
        Keyboard10c { info, io }
    }
}

impl Device for Keyboard10c {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        write_direct(&mut self.io, colors)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        keyboard_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match mode_at(keyboard_modes(), index, &self.info.name)?.value {
            MODE_DIRECT => self.set_colors(colors),
            // OpenRGB's DeviceUpdateMode sends nothing
            _ => Ok(()),
        }
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::super::fake::FakeIo;
    use super::*;
    use crate::mode::{check_modes, ColorMode};

    #[test]
    fn model_table() {
        let ids: HashSet<u8> = MODELS.iter().map(|entry| entry.0).collect();
        assert_eq!(ids.len(), MODELS.len());

        let expected = [
            (0xBE, 96, 82),
            (0xCD, 90, 80),
            (0xA4, 113, 99),
            (0x0B, 102, 87),
            (0xA3, 90, 81),
            (0x20, 113, 100),
            (0x05, 113, 100),
        ];

        for (id, leds, keys) in expected {
            let model = model(id).unwrap();
            assert_eq!(model.leds.len(), leds, "{}", model.name);
            assert_eq!(
                model.leds.iter().filter(|name| !name.is_empty()).count(),
                keys,
                "{}",
                model.name
            );
            // The highest index always carries a key
            assert!(!model.leds[leds - 1].is_empty());
            // Every colour fits in the packet
            assert!(COLORS_OFFSET + 3 * leds <= REPORT_SIZE);
        }

        assert_eq!(model(0x00), None);
        assert_eq!(model_by_name("AULA F75").unwrap().id, 0xCD);
        assert_eq!(model(0x05).unwrap().leds[4], "Key: Left Shift");
        assert_eq!(model(0xCD).unwrap().leds[0], "Key: Escape");
    }

    #[test]
    fn detection_request() {
        let request = model_request();
        assert_eq!(request.len(), 520);
        assert_eq!(
            &request[..8],
            &[0x06, 0x82, 0x01, 0x00, 0x01, 0x00, 0x06, 0x00]
        );
        assert!(request[7..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn direct_packet_layout() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let mut io = FakeIo::default();
        write_direct(&mut io, &colors).unwrap();
        let packet = &io.sent[0];

        assert_eq!(packet.len(), 520);
        assert_eq!(&packet[..8], &[0x06, 0x08, 0, 0, 0x01, 0, 0x7A, 0x01]);
        assert_eq!(&packet[8..14], &[1, 2, 3, 4, 5, 6]);
        assert!(packet[14..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn mode_list_is_consistent() {
        let modes = keyboard_modes();
        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert_eq!(modes[0].name, "Off");
        assert_eq!(modes[0].flags, crate::mode::ModeFlags::NONE);
        assert_eq!(modes[1].name, "Direct");
        assert_eq!(modes[1].defaults.color_mode, ColorMode::PerLed);
        assert!(!modes.iter().any(ModeInfo::saves_automatically));
    }
}
