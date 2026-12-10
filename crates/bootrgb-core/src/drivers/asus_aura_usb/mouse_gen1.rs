// SPDX-License-Identifier: GPL-2.0-or-later
//
//! First-generation ASUS ROG mice (OpenRGB `AsusAuraMouseGen1Controller`,
//! `RGBController_AsusROGStrixEvolve`, `RGBController_AsusROGSpatha`):
//! ROG Strix Evolve, ROG Spatha (wired and wireless).
//!
//! Feature reports with report id 0x0C (9 bytes) or 0x10 (33 bytes).
//! Detection sends nothing (OpenRGB's version query only fills in the
//! version string).
//!
//! Colours:
//! - Strix Evolve, one "Underglow" LED: OpenRGB's Direct mode is effect
//!   0x01, so `SendUpdate(0x19, 0x01)` (mode), `SendUpdate(0x1A, 255)`
//!   (brightness) and `SendUpdate(0x1C..0x1E, R/G/B)`, where `SendUpdate`
//!   is `[0x0C, 0xC4, 0x0F, 0x00, key, value, 0, 0, 0]`, a feature read and
//!   a 15 ms pause;
//! - Spatha, zones Side / Scroll Wheel / Logo: `[0x10, 0x00, 0xF0, 0x00,
//!   R, G, B x 3]` (33 bytes).
//!
//! Modes (OpenRGB `DeviceUpdateMode`, then `DeviceUpdateLEDs` for per-LED
//! colour modes):
//! - Strix Evolve: Direct (0x01), Breathing, Spectrum Cycle, Reactive, all
//!   with brightness 0-255: `SendUpdate(0x19, mode)`, `SendUpdate(0x1A,
//!   brightness)` and, with per-LED colours, `SendUpdate(0x1C..0x1E,
//!   R/G/B)`;
//! - Spatha: Direct (0xFF) sends the colours as above; the effects Static,
//!   Breathing (2 colours), Spectrum Cycle (12 colours), Random, Reactive
//!   and Battery (brightness 0-15) send `ResetToSavedLighting` `[0x0C,
//!   0xC4, 0, ...]` (it leaves Direct and stores nothing), then per zone
//!   `i`: `SendUpdate(0x11 + 38 i, mode)`, `SendUpdate(0x12 + 38 i,
//!   brightness * 17)` and for Breathing / Spectrum Cycle the mode colours
//!   at `0x13 + 3 j + 38 i`; Static and Reactive then send each zone's
//!   colour at `0x13 + 38 i`.
//!
//! OpenRGB marks every mode but the Spatha's Direct `MODE_FLAG_MANUAL_SAVE`;
//! that flag is not ported. Never sent: the profile writes `[0x0C, 0xDE,
//! ...]` and the active-profile query (OpenRGB's "Save to device").

use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::{
    detect_nodes, device_info, import_hid, ip, no_such_mode, open, send_feature, Entry, Transport,
};

const NAME: &str = "asus_aura_usb_mouse_gen1";

const PID_STRIX_EVOLVE: u16 = 0x185B;
const EVOLVE_MODE_DIRECT: u8 = 0x01;
const EVOLVE_MODE_BREATHING: u32 = 0x02;
const EVOLVE_MODE_SPECTRUM_CYCLE: u32 = 0x03;
const EVOLVE_MODE_REACTIVE: u32 = 0x04;
const EVOLVE_BRIGHTNESS: u8 = 255;

const SPATHA_MODE_DIRECT: u32 = 0xFF;
const SPATHA_MODE_STATIC: u32 = 0x01;
const SPATHA_MODE_SPECTRUM_CYCLE: u32 = 0x05;
const SPATHA_MODE_RANDOM: u32 = 0x06;
const SPATHA_MODE_BREATHING: u32 = 0x0A;
const SPATHA_MODE_BATTERY: u32 = 0x0B;
const SPATHA_MODE_REACTIVE: u32 = 0x0C;
const SPATHA_BRIGHTNESS_MAX: u32 = 15;
/// Distance between the settings of two Spatha zones.
const SPATHA_ZONE_STRIDE: usize = 38;
const UPDATE_PAUSE: Duration = Duration::from_millis(15);

pub(super) const ENTRIES: [Entry; 3] = [
    ip("ASUS ROG Strix Evolve", PID_STRIX_EVOLVE, 1, 0x0008),
    ip("ASUS ROG Spatha Wired", 0x181C, 1, 0x0008),
    ip("ASUS ROG Spatha Wireless", 0x1824, 1, 0x0008),
];

/// The modes of `RGBController_AsusROGStrixEvolve`.
fn evolve_modes() -> Vec<ModeInfo> {
    let max = u32::from(EVOLVE_BRIGHTNESS);
    let brightness = |mode: ModeInfo| mode.with_brightness(0, max, max);

    vec![
        brightness(ModeInfo::new("Direct", u32::from(EVOLVE_MODE_DIRECT)).with_per_led_colors()),
        brightness(ModeInfo::new("Breathing", EVOLVE_MODE_BREATHING).with_per_led_colors()),
        brightness(ModeInfo::new("Spectrum Cycle", EVOLVE_MODE_SPECTRUM_CYCLE)),
        brightness(ModeInfo::new("Reactive", EVOLVE_MODE_REACTIVE).with_per_led_colors()),
    ]
}

/// The modes of `RGBController_AsusROGSpatha`.
fn spatha_modes() -> Vec<ModeInfo> {
    let max = SPATHA_BRIGHTNESS_MAX;
    let brightness = |mode: ModeInfo| mode.with_brightness(0, max, max);

    vec![
        ModeInfo::new("Direct", SPATHA_MODE_DIRECT).with_per_led_colors(),
        brightness(ModeInfo::new("Static", SPATHA_MODE_STATIC).with_per_led_colors()),
        brightness(
            ModeInfo::new("Breathing", SPATHA_MODE_BREATHING).with_mode_colors(
                2,
                2,
                &[Rgb::BLACK; 2],
            ),
        ),
        brightness(
            ModeInfo::new("Spectrum Cycle", SPATHA_MODE_SPECTRUM_CYCLE).with_mode_colors(
                12,
                12,
                &[Rgb::BLACK; 12],
            ),
        ),
        brightness(ModeInfo::new("Random", SPATHA_MODE_RANDOM)),
        brightness(ModeInfo::new("Reactive", SPATHA_MODE_REACTIVE).with_per_led_colors()),
        brightness(ModeInfo::new("Battery", SPATHA_MODE_BATTERY)),
    ]
}

/// OpenRGB `ResetToSavedLighting`: leaves Direct for the stored lighting
/// (sent before every Spatha effect).
fn reset_to_saved_lighting_packet() -> [u8; 9] {
    [0x0C, 0xC4, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
}

/// `SendUpdate(key, value)`.
fn update_packet(key: u8, value: u8) -> [u8; 9] {
    [0x0C, 0xC4, 0x0F, 0x00, key, value, 0x00, 0x00, 0x00]
}

/// `SendDirectSpatha`.
fn spatha_packet(colors: &[Rgb]) -> [u8; 33] {
    let mut packet = [0u8; 33];
    packet[0] = 0x10;
    packet[1] = 0x00;
    packet[2] = 0xF0;
    packet[3] = 0x00;

    for (index, color) in colors.iter().take(3).enumerate() {
        packet[4 + index * 3] = color.r;
        packet[5 + index * 3] = color.g;
        packet[6 + index * 3] = color.b;
    }

    packet
}

/// The Strix Evolve sequence: `(key, value)` pairs.
fn evolve_updates(color: Rgb) -> [(u8, u8); 5] {
    [
        (0x19, EVOLVE_MODE_DIRECT),
        (0x1A, EVOLVE_BRIGHTNESS),
        (0x1C, color.r),
        (0x1D, color.g),
        (0x1E, color.b),
    ]
}

struct Gen1Mouse<T: Transport> {
    info: DeviceInfo,
    io: T,
    evolve: bool,
    pause: Duration,
}

impl<T: Transport> Gen1Mouse<T> {
    /// OpenRGB `SendUpdate`: the report, a feature read and a 15 ms pause.
    fn send_update(&mut self, key: u8, value: u8) -> Result<(), Error> {
        send_feature(
            &mut self.io,
            &update_packet(key, value),
            "ASUS mouse: update",
        )?;
        let mut answer = [0u8; 9];
        answer[0] = 0x0C;
        let _ = self.io.get_feature_report(&mut answer);
        thread::sleep(self.pause);
        Ok(())
    }

    fn set_evolve_mode(
        &mut self,
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        self.send_update(0x19, mode.value as u8)?;
        self.send_update(0x1A, settings.brightness as u8)?;

        if settings.color_mode == ColorMode::PerLed {
            let color = colors
                .first()
                .copied()
                .ok_or_else(|| Error::protocol(format!("{}: too few colours", self.info.name)))?;
            self.send_update(0x1C, color.r)?;
            self.send_update(0x1D, color.g)?;
            self.send_update(0x1E, color.b)?;
        }

        Ok(())
    }

    fn set_spatha_mode(
        &mut self,
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        if settings.color_mode == ColorMode::PerLed && colors.len() < 3 {
            return Err(Error::protocol(format!(
                "{}: too few colours",
                self.info.name
            )));
        }

        send_feature(
            &mut self.io,
            &reset_to_saved_lighting_packet(),
            "ASUS mouse: leave direct",
        )?;

        let brightness = settings.brightness as u8;
        let mode_colors =
            mode.value == SPATHA_MODE_SPECTRUM_CYCLE || mode.value == SPATHA_MODE_BREATHING;

        for zone in 0..3 {
            let base = zone * SPATHA_ZONE_STRIDE;
            self.send_update((0x11 + base) as u8, mode.value as u8)?;
            self.send_update(
                (0x12 + base) as u8,
                (brightness << 4).wrapping_add(brightness),
            )?;

            if mode_colors {
                for (index, color) in settings.colors.iter().enumerate() {
                    let key = 0x13 + index * 3 + base;
                    self.send_update(key as u8, color.r)?;
                    self.send_update((key + 1) as u8, color.g)?;
                    self.send_update((key + 2) as u8, color.b)?;
                }
            }
        }

        if settings.color_mode == ColorMode::PerLed {
            // DeviceUpdateLEDs: DeviceUpdateSingleLED(0..3).
            for (zone, color) in colors.iter().take(3).enumerate() {
                let key = 0x13 + zone * SPATHA_ZONE_STRIDE;
                self.send_update(key as u8, color.r)?;
                self.send_update((key + 1) as u8, color.g)?;
                self.send_update((key + 2) as u8, color.b)?;
            }
        }

        Ok(())
    }
}

impl<T: Transport> Device for Gen1Mouse<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let needed = self.info.led_count();

        if colors.len() < needed {
            return Err(Error::protocol(format!(
                "{}: too few colours",
                self.info.name
            )));
        }

        if self.evolve {
            for (key, value) in evolve_updates(colors[0]) {
                self.send_update(key, value)?;
            }
        } else {
            send_feature(&mut self.io, &spatha_packet(colors), "ASUS mouse: direct")?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        if self.evolve {
            evolve_modes()
        } else {
            spatha_modes()
        }
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = self
            .modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| no_such_mode(index))?;

        if self.evolve {
            self.set_evolve_mode(&mode, settings, colors)
        } else if mode.value == SPATHA_MODE_DIRECT {
            self.set_colors(colors)
        } else {
            self.set_spatha_mode(&mode, settings, colors)
        }
    }
}

fn build<T: Transport>(io: T, node: &HidDeviceInfo, id: String, entry: &Entry) -> Gen1Mouse<T> {
    let evolve = entry.pid == PID_STRIX_EVOLVE;
    let zones = if evolve {
        vec![ZoneInfo::fixed("Underglow", 1)]
    } else {
        ["Side", "Scroll Wheel", "Logo"]
            .into_iter()
            .map(|zone| ZoneInfo::fixed(zone, 1))
            .collect()
    };

    Gen1Mouse {
        info: device_info(node, id, entry.name, DeviceKind::Mouse, NAME, zones),
        io,
        evolve,
        pause: UPDATE_PAUSE,
    }
}

struct AsusAuraMouseGen1;

impl Driver for AsusAuraMouseGen1 {
    fn name(&self) -> &'static str {
        NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_nodes(ctx, &ENTRIES, |ctx, node, entry, id| {
            let io = open(ctx, node)?;
            Some(Box::new(build(io, node, id, entry)) as Box<dyn Device>)
        })
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, &ENTRIES)
    }
}

pub(super) fn driver() -> Box<dyn Driver> {
    Box::new(AsusAuraMouseGen1)
}

#[cfg(test)]
mod tests {
    use super::super::testing::{hid_info, Recorder};
    use super::*;
    use crate::mode::{check_modes, ModeChoice};

    #[test]
    fn evolve_sends_mode_brightness_and_colour() {
        let io = Recorder::default();
        let node = hid_info(PID_STRIX_EVOLVE, Some(1), &[(0x0008, 1)]);
        let mut device = build(io.clone(), &node, "id".into(), &ENTRIES[0]);
        device.pause = Duration::ZERO;

        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        let features = io.features();
        assert_eq!(features.len(), 5);
        assert_eq!(features[0], [0x0C, 0xC4, 0x0F, 0x00, 0x19, 0x01, 0, 0, 0]);
        assert_eq!(features[1][4..6], [0x1A, 255]);
        assert_eq!(features[4][4..6], [0x1E, 3]);
    }

    #[test]
    fn modes_follow_openrgb() {
        let evolve = evolve_modes();
        let spatha = spatha_modes();
        assert!(check_modes(&evolve).is_empty());
        assert!(check_modes(&spatha).is_empty());
        assert_eq!(evolve.len(), 4);
        assert_eq!(spatha.len(), 7);
        assert_eq!(spatha[3].defaults.colors.len(), 12);
        assert!(!spatha[0].has_brightness());
    }

    #[test]
    fn evolve_modes_send_mode_brightness_and_colour() {
        let io = Recorder::default();
        let node = hid_info(PID_STRIX_EVOLVE, Some(1), &[(0x0008, 1)]);
        let mut device = build(io.clone(), &node, "id".into(), &ENTRIES[0]);
        device.pause = Duration::ZERO;
        let modes = device.modes();

        // Direct at the default brightness equals the colour path.
        device
            .set_mode(
                0,
                &modes[0].settings(&ModeChoice::default()),
                &[Rgb::new(1, 2, 3)],
            )
            .unwrap();
        let expected = Recorder::default();
        let mut other = build(expected.clone(), &node, "id".into(), &ENTRIES[0]);
        other.pause = Duration::ZERO;
        other.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        assert_eq!(io.features(), expected.features());

        // Breathing at brightness 100, Spectrum Cycle without colours.
        let choice = ModeChoice {
            brightness: Some(100),
            ..ModeChoice::default()
        };
        device
            .set_mode(1, &modes[1].settings(&choice), &[Rgb::new(4, 5, 6)])
            .unwrap();
        device
            .set_mode(2, &modes[2].settings(&ModeChoice::default()), &[Rgb::BLACK])
            .unwrap();
        let features = io.features();
        assert_eq!(features.len(), 12);
        assert_eq!(features[5], [0x0C, 0xC4, 0x0F, 0x00, 0x19, 0x02, 0, 0, 0]);
        assert_eq!(features[6][4..6], [0x1A, 100]);
        assert_eq!(features[9][4..6], [0x1E, 6]);
        assert_eq!(features[10][4..6], [0x19, 0x03]);
        assert_eq!(features[11][4..6], [0x1A, 255]);
    }

    #[test]
    fn spatha_effects() {
        let io = Recorder::default();
        let node = hid_info(0x181C, Some(1), &[(0x0008, 1)]);
        let mut device = build(io.clone(), &node, "id".into(), &ENTRIES[1]);
        device.pause = Duration::ZERO;
        let modes = device.modes();
        let leds = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];

        // Breathing with two colours at brightness 5.
        let choice = ModeChoice {
            brightness: Some(5),
            colors: Some(vec![Rgb::new(10, 11, 12), Rgb::new(13, 14, 15)]),
            ..ModeChoice::default()
        };
        device
            .set_mode(2, &modes[2].settings(&choice), &leds)
            .unwrap();
        let features = io.features();
        assert_eq!(features[0], [0x0C, 0xC4, 0, 0, 0, 0, 0, 0, 0]);
        // Per zone: mode, brightness, 2 x RGB.
        assert_eq!(features.len(), 1 + 3 * 8);
        assert_eq!(features[1][4..6], [0x11, 0x0A]);
        assert_eq!(features[2][4..6], [0x12, 0x55]);
        assert_eq!(features[3][4..6], [0x13, 10]);
        assert_eq!(features[8][4..6], [0x18, 15]);
        assert_eq!(features[9][4..6], [0x11 + 38, 0x0A]);
        assert_eq!(features[17][4..6], [0x11 + 76, 0x0A]);

        // Static: mode and brightness per zone, then the zone colours.
        let io = Recorder::default();
        let mut device = build(io.clone(), &node, "id".into(), &ENTRIES[1]);
        device.pause = Duration::ZERO;
        device
            .set_mode(1, &modes[1].settings(&ModeChoice::default()), &leds)
            .unwrap();
        let features = io.features();
        assert_eq!(features.len(), 1 + 6 + 9);
        assert_eq!(features[2][4..6], [0x12, 0xFF]);
        assert_eq!(features[7][4..6], [0x13, 1]);
        assert_eq!(features[10][4..6], [0x13 + 38, 4]);
        assert_eq!(features[15][4..6], [0x15 + 76, 9]);
        assert!(features.iter().all(|packet| packet[1] != 0xDE));

        // Direct streams the colours.
        let io = Recorder::default();
        let mut device = build(io.clone(), &node, "id".into(), &ENTRIES[1]);
        device
            .set_mode(0, &modes[0].settings(&ModeChoice::default()), &leds)
            .unwrap();
        assert_eq!(io.features()[0][..5], [0x10, 0x00, 0xF0, 0x00, 1]);
    }

    #[test]
    fn spatha_direct_report() {
        let packet = spatha_packet(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)]);
        assert_eq!(
            packet[..13],
            [0x10, 0x00, 0xF0, 0x00, 1, 2, 3, 4, 5, 6, 7, 8, 9]
        );
        assert_eq!(packet.len(), 33);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        for (entry, pid) in [(&ENTRIES[0], PID_STRIX_EVOLVE), (&ENTRIES[1], 0x181C)] {
            let node = hid_info(pid, Some(1), &[(0x0008, 1)]);
            let fresh_io = Recorder::default();
            let mut fresh = build(fresh_io.clone(), &node, "id".into(), entry);
            fresh.pause = Duration::ZERO;
            let leds = vec![Rgb::new(1, 2, 3); fresh.info().led_count()];
            fresh.set_colors(&leds).unwrap();

            // Breathing; the Spatha leaves Direct with ResetToSavedLighting
            // and the colour path enters it again with its direct report.
            let io = Recorder::default();
            let mut device = build(io.clone(), &node, "id".into(), entry);
            device.pause = Duration::ZERO;
            let modes = device.modes();
            let index = if entry.pid == PID_STRIX_EVOLVE { 1 } else { 2 };
            device
                .set_mode(index, &modes[index].settings(&ModeChoice::default()), &leds)
                .unwrap();
            let after_mode = io.features().len();
            device.set_colors(&leds).unwrap();
            assert_eq!(io.features()[after_mode..], fresh_io.features());
        }
    }
}
