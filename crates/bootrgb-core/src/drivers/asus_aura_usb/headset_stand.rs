// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS ROG Throne headset stands (OpenRGB `AuraHeadsetStandController`,
//! `RGBController_AuraHeadsetStand`): Throne, Throne Qi, Throne Qi GUNDAM.
//!
//! Zones "Underglow" (17 LEDs) and "Logo" (1). Detection sends nothing
//! (OpenRGB's version query only fills in the version string). Colours
//! (OpenRGB Direct): two 65-byte reports `[0x00, 0xC0, 0x81, part, 0x00,
//! (0x00, R, G, B) x n]`, part 0 with LEDs 0-14 and part 1 with LEDs 15-17.
//!
//! Modes (OpenRGB `DeviceUpdateMode`): Direct sends the colours as above;
//! the effects send one report `[0x00, 0x51, 0x28, 0x00, 0x00, mode, speed,
//! brightness, 0x00, 0x00, R, G, B]` (colour 0 for the rainbow effects).
//! OpenRGB marks the effects `MODE_FLAG_MANUAL_SAVE`; that flag and its
//! `SaveMode` `[0x00, 0x50, 0x55]` are never ported.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::{detect_nodes, device_info, i, import_hid, open, write, Entry, Transport};

const NAME: &str = "asus_aura_usb_headset_stand";
const LEDS: usize = 18;

pub(super) const ENTRIES: [Entry; 3] = [
    i("ASUS ROG Throne", 0x18D9, 0),
    i("ASUS ROG Throne QI", 0x18C5, 0),
    i("ASUS ROG Throne QI GUNDAM", 0x1994, 0),
];

const MODE_DIRECT: u32 = 0;
const MODE_STATIC: u32 = 1;
const MODE_BREATHING: u32 = 2;
const MODE_STROBING: u32 = 3;
const MODE_COLOR_CYCLE: u32 = 4;
const MODE_RAINBOW: u32 = 5;
const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u32 = 4;
const BRIGHTNESS_DEFAULT: u32 = 4;
const SPEED_MIN: u32 = 0;
const SPEED_MAX: u32 = 255;
const SPEED_DEFAULT: u32 = 127;

/// The modes of `RGBController_AuraHeadsetStand`.
fn stand_modes() -> Vec<ModeInfo> {
    let black = [Rgb::BLACK];

    vec![
        ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors(),
        ModeInfo::new("Static", MODE_STATIC)
            .with_mode_colors(1, 1, &black)
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_DEFAULT),
        ModeInfo::new("Breathing", MODE_BREATHING)
            .with_speed(SPEED_MIN, SPEED_MAX, SPEED_DEFAULT)
            .with_mode_colors(1, 1, &black)
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_DEFAULT),
        ModeInfo::new("Flashing", MODE_STROBING)
            .with_mode_colors(1, 1, &black)
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_DEFAULT),
        ModeInfo::new("Spectrum Cycle", MODE_COLOR_CYCLE)
            .with_speed(SPEED_MIN, SPEED_MAX, SPEED_DEFAULT)
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_DEFAULT),
        ModeInfo::new("Rainbow Wave", MODE_RAINBOW)
            .with_speed(SPEED_MIN, SPEED_MAX, SPEED_DEFAULT)
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_DEFAULT),
    ]
}

/// OpenRGB `UpdateDevice`.
fn effect_packet(mode: u8, color: Rgb, speed: u8, brightness: u8) -> [u8; 65] {
    let mut packet = [0u8; 65];
    packet[1] = 0x51;
    packet[2] = 0x28;
    packet[5] = mode;
    packet[6] = speed;
    packet[7] = brightness;
    packet[10] = color.r;
    packet[11] = color.g;
    packet[12] = color.b;
    packet
}

/// OpenRGB `UpdateLeds`.
fn leds_packets(colors: &[Rgb]) -> [[u8; 65]; 2] {
    let mut packets = [[0u8; 65]; 2];

    for (part, (packet, range)) in packets.iter_mut().zip([0..15, 15..18]).enumerate() {
        packet[0] = 0x00;
        packet[1] = 0xC0;
        packet[2] = 0x81;
        packet[3] = part as u8;
        packet[4] = 0x00;

        for (index, color) in colors[range].iter().enumerate() {
            packet[5 + index * 4] = 0x00;
            packet[6 + index * 4] = color.r;
            packet[7 + index * 4] = color.g;
            packet[8 + index * 4] = color.b;
        }
    }

    packets
}

struct HeadsetStand<T: Transport> {
    info: DeviceInfo,
    io: T,
}

impl<T: Transport> Device for HeadsetStand<T> {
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

        for packet in leds_packets(colors) {
            write(&mut self.io, &packet, "ASUS headset stand: direct")?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        stand_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = stand_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("no mode {index}")))?;

        if mode.value == MODE_DIRECT {
            return self.set_colors(colors);
        }

        // Spectrum Cycle and Rainbow Wave send colour 0.
        let color = match settings.color_mode {
            ColorMode::ModeSpecific => settings.colors.first().copied().unwrap_or(Rgb::BLACK),
            _ => Rgb::BLACK,
        };
        let packet = effect_packet(
            mode.value as u8,
            color,
            settings.speed as u8,
            settings.brightness as u8,
        );
        write(&mut self.io, &packet, "ASUS headset stand: mode")
    }
}

fn build<T: Transport>(io: T, node: &HidDeviceInfo, id: String, name: &str) -> HeadsetStand<T> {
    let zones = vec![ZoneInfo::fixed("Underglow", 17), ZoneInfo::fixed("Logo", 1)];

    HeadsetStand {
        info: device_info(node, id, name, DeviceKind::Headset, NAME, zones),
        io,
    }
}

struct AsusAuraHeadsetStand;

impl Driver for AsusAuraHeadsetStand {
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
    Box::new(AsusAuraHeadsetStand)
}

#[cfg(test)]
mod tests {
    use super::super::testing::{hid_info, Recorder};
    use super::*;
    use crate::mode::{check_modes, ModeChoice};

    #[test]
    fn two_reports() {
        let io = Recorder::default();
        let node = hid_info(0x18D9, Some(0), &[]);
        let mut device = build(io.clone(), &node, "id".into(), "ASUS ROG Throne");
        assert_eq!(device.info().led_count(), 18);

        let colors: Vec<Rgb> = (0..18).map(|i| Rgb::new(i, 1, 2)).collect();
        device.set_colors(&colors).unwrap();
        let writes = io.writes();
        assert_eq!(writes.len(), 2);
        assert_eq!(writes[0][..9], [0x00, 0xC0, 0x81, 0, 0, 0, 0, 1, 2]);
        assert_eq!(writes[1][..9], [0x00, 0xC0, 0x81, 1, 0, 0, 15, 1, 2]);
        assert_eq!(writes[1][13..17], [0, 17, 1, 2]);
        assert_eq!(writes[1][17], 0);
    }

    #[test]
    fn modes_follow_openrgb() {
        let modes = stand_modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 6);
        assert_eq!(modes[3].name, "Flashing");
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn effect_report() {
        let io = Recorder::default();
        let node = hid_info(0x18D9, Some(0), &[]);
        let mut device = build(io.clone(), &node, "id".into(), "ASUS ROG Throne");
        let modes = device.modes();
        let colors = vec![Rgb::WHITE; 18];

        let choice = ModeChoice {
            speed: Some(200),
            brightness: Some(2),
            colors: Some(vec![Rgb::new(1, 2, 3)]),
            ..ModeChoice::new("Breathing")
        };
        device
            .set_mode(2, &modes[2].settings(&choice), &colors)
            .unwrap();
        // Spectrum Cycle: no colour, default speed and brightness.
        device
            .set_mode(4, &modes[4].settings(&ModeChoice::default()), &colors)
            .unwrap();
        device
            .set_mode(0, &modes[0].settings(&ModeChoice::default()), &colors)
            .unwrap();

        let writes = io.writes();
        assert_eq!(writes.len(), 4);
        assert_eq!(
            writes[0][..13],
            [0x00, 0x51, 0x28, 0, 0, 2, 200, 2, 0, 0, 1, 2, 3]
        );
        assert_eq!(writes[0].len(), 65);
        assert_eq!(
            writes[1][..13],
            [0x00, 0x51, 0x28, 0, 0, 4, 127, 4, 0, 0, 0, 0, 0]
        );
        assert_eq!(writes[2][..3], [0x00, 0xC0, 0x81]);
        assert!(writes.iter().all(|packet| packet[1] != 0x50));
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let node = hid_info(0x18D9, Some(0), &[]);
        let colors = vec![Rgb::new(1, 2, 3); 18];

        let fresh_io = Recorder::default();
        let mut fresh = build(fresh_io.clone(), &node, "id".into(), "ASUS ROG Throne");
        fresh.set_colors(&colors).unwrap();

        let io = Recorder::default();
        let mut device = build(io.clone(), &node, "id".into(), "ASUS ROG Throne");
        let modes = device.modes();
        device
            .set_mode(2, &modes[2].settings(&ModeChoice::default()), &colors)
            .unwrap();
        let after_mode = io.writes().len();
        device.set_colors(&colors).unwrap();
        assert_eq!(io.writes()[after_mode..], fresh_io.writes());
    }
}
