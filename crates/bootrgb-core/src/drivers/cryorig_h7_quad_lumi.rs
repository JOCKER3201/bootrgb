// SPDX-License-Identifier: GPL-2.0-or-later
//
//! CRYORIG H7 Quad Lumi CPU cooler (NZXT vendor id 0x1E71, product 0x1712).
//!
//! Ported from OpenRGB 1.1 `Controllers/CryorigH7QuadLumiController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `CryorigH7QuadLumiControllerDetect.cpp`, `CryorigH7QuadLumiController`
//! and `RGBController_CryorigH7QuadLumi`.
//!
//! Matching, as `REGISTER_HID_DETECTOR("CRYORIG H7 Quad Lumi", ..., 0x1E71,
//! 0x1712)`: vendor and product id only.
//!
//! Two zones of five LEDs each: "Logo" (channel 0) and "Underglow"
//! (channel 1). Colours are sent per channel in the Fixed mode (OpenRGB's
//! "Direct" mode): a 65-byte report `02 4C <channel + 1> 00 00` followed by
//! the channel's five colours at byte `5 + channel * 15`, each as G, R, B.
//! `set_colors` sends one report per channel.
//!
//! Detection sends nothing. OpenRGB's constructor asks the cooler for its
//! firmware version (report `02 5C`, then reads until a 17-byte answer
//! arrives, which never ends when the cooler is silent); bootrgb does not
//! need the version and skips that request, so detection is read-only.
//!
//! Lighting modes, as `RGBController_CryorigH7QuadLumi`: Direct (the Fixed
//! mode above, `REQUIRES_ENTIRE_DEVICE`), Fading, Rainbow Wave, Marquee,
//! Cover Marquee, Alternating, Pulsing and Breathing. Every effect is also a
//! zone mode of both zones ("Logo" and "Underglow"), so each zone can run its
//! own effect. An effect is one report per channel (`SetChannelEffect`): the
//! mode, the speed (0 slowest to 4 fastest), the direction bit (set for
//! "left") and, per mode colour, one report that carries the colour index and
//! the colour in all five LED slots of the channel. Per-LED colours are not
//! sent for an effect (OpenRGB's `DeviceUpdateZoneLEDs` only sends them in the
//! Fixed mode). The cooler has no save request.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "cryorig_h7_quad_lumi";
const NAME: &str = "CRYORIG H7 Quad Lumi";
const VENDOR: &str = "CRYORIG";
const OPENRGB_DESCRIPTION: &str = "CRYORIG H7 Quad Lumi Device";
const NZXT_VID: u16 = 0x1E71;
const CRYORIG_H7_QUAD_LUMI_PID: u16 = 0x1712;

pub const REPORT_LEN: usize = 65;
pub const LEDS_PER_ZONE: usize = 5;
pub const ZONE_NAMES: [&str; 2] = ["Logo", "Underglow"];

/// Fixed colours mode, OpenRGB `CRYORIG_H7_QUAD_LUMI_MODE_FIXED`.
pub const MODE_FIXED: u8 = 0x00;
/// Effect modes, OpenRGB `CRYORIG_H7_QUAD_LUMI_MODE_*`.
pub const MODE_FADING: u8 = 0x01;
pub const MODE_SPECTRUM: u8 = 0x02;
pub const MODE_MARQUEE: u8 = 0x03;
pub const MODE_COVER_MARQUEE: u8 = 0x04;
pub const MODE_ALTERNATING: u8 = 0x05;
pub const MODE_BREATHING: u8 = 0x06;
pub const MODE_PULSING: u8 = 0x07;

/// Effect speeds, OpenRGB `CRYORIG_H7_QUAD_LUMI_SPEED_*`.
pub const SPEED_SLOWEST: u32 = 0x00;
pub const SPEED_NORMAL: u32 = 0x02;
pub const SPEED_FASTEST: u32 = 0x04;
/// Most mode colours an effect takes (the colour index has three bits).
const MAX_EFFECT_COLORS: usize = 8;

/// Builds one RGB report (OpenRGB `SendPacket`). `color_data` holds the
/// colours as G, R, B and is copied to `5 + channel * 15`; at most the bytes
/// that fit in the report are used.
pub fn build_packet(
    channel: u8,
    mode: u8,
    direction: bool,
    color_idx: u8,
    speed: u8,
    color_data: &[u8],
) -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];

    report[0x00] = 0x02;
    report[0x01] = 0x4C;
    report[0x02] = (channel + 1) | if direction { 1 << 4 } else { 0 };
    report[0x03] = mode;
    report[0x04] = (color_idx << 5) | speed;

    let start = 0x05 + usize::from(channel) * 15;
    let length = color_data.len().min(REPORT_LEN - start);
    report[start..start + length].copy_from_slice(&color_data[..length]);

    report
}

/// OpenRGB `SetChannelLEDs`: the colours of one channel in the Fixed mode.
pub fn channel_leds_packet(channel: u8, colors: &[Rgb]) -> [u8; REPORT_LEN] {
    let data: Vec<u8> = colors
        .iter()
        .flat_map(|color| [color.g, color.r, color.b])
        .collect();

    build_packet(channel, MODE_FIXED, false, 0, 0, &data)
}

/// OpenRGB `SetChannelEffect`: the reports that start `mode` on `channel`.
/// No colours: one report without colour data. Otherwise one report per
/// colour (at most eight), each with the colour index and the colour in the
/// channel's five LED slots (G, R, B).
pub fn channel_effect_packets(
    channel: u8,
    mode: u8,
    speed: u8,
    direction_left: bool,
    colors: &[Rgb],
) -> Vec<[u8; REPORT_LEN]> {
    if colors.is_empty() {
        return vec![build_packet(channel, mode, direction_left, 0, speed, &[])];
    }

    colors
        .iter()
        .take(MAX_EFFECT_COLORS)
        .enumerate()
        .map(|(index, color)| {
            let data: Vec<u8> = (0..LEDS_PER_ZONE)
                .flat_map(|_| [color.g, color.r, color.b])
                .collect();

            build_packet(channel, mode, direction_left, index as u8, speed, &data)
        })
        .collect()
}

/// The reports `set_colors` sends: the Fixed mode packet of every channel
/// with its five LED colours (missing colours are black). Every packet
/// carries the Fixed mode byte, so it ends an effect running on that
/// channel.
fn colors_packets(colors: &[Rgb]) -> Vec<[u8; REPORT_LEN]> {
    (0..ZONE_NAMES.len())
        .map(|channel| {
            let start = channel * LEDS_PER_ZONE;
            let mut zone = [Rgb::BLACK; LEDS_PER_ZONE];

            for (led, slot) in zone.iter_mut().enumerate() {
                if let Some(color) = colors.get(start + led) {
                    *slot = *color;
                }
            }

            channel_leds_packet(channel as u8, &zone)
        })
        .collect()
}

/// The effect modes: OpenRGB pushes them to the device and to both zones
/// (after Direct, which is a device mode only).
fn effect_modes() -> Vec<ModeInfo> {
    let speed = |mode: ModeInfo| mode.with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL);
    let direction =
        |mode: ModeInfo| mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Right);
    let black = |count: usize| vec![Rgb::BLACK; count];

    vec![
        speed(ModeInfo::new("Fading", u32::from(MODE_FADING))).with_mode_colors(1, 8, &black(2)),
        direction(speed(ModeInfo::new(
            "Rainbow Wave",
            u32::from(MODE_SPECTRUM),
        ))),
        direction(speed(ModeInfo::new("Marquee", u32::from(MODE_MARQUEE)))).with_mode_colors(
            1,
            1,
            &black(1),
        ),
        direction(speed(ModeInfo::new(
            "Cover Marquee",
            u32::from(MODE_COVER_MARQUEE),
        )))
        .with_mode_colors(1, 8, &black(2)),
        direction(speed(ModeInfo::new(
            "Alternating",
            u32::from(MODE_ALTERNATING),
        )))
        .with_mode_colors(1, 2, &black(2)),
        speed(ModeInfo::new("Pulsing", u32::from(MODE_PULSING))).with_mode_colors(1, 8, &black(2)),
        speed(ModeInfo::new("Breathing", u32::from(MODE_BREATHING)))
            .with_mode_colors(1, 8, &black(2))
            .with_per_led_colors(),
    ]
}

/// The device modes: Direct, then the effects.
fn cooler_modes() -> Vec<ModeInfo> {
    let mut modes = vec![ModeInfo::new("Direct", u32::from(MODE_FIXED))
        .with_per_led_colors()
        .with_flags(ModeFlags::REQUIRES_ENTIRE_DEVICE)];

    modes.extend(effect_modes());
    modes
}

/// The reports of one effect on one channel with checked settings.
fn effect_packets(
    channel: usize,
    mode: &ModeInfo,
    settings: &ModeSettings,
) -> Vec<[u8; REPORT_LEN]> {
    let colors: &[Rgb] = if mode.has_mode_colors() {
        &settings.colors
    } else {
        &[]
    };

    channel_effect_packets(
        channel as u8,
        mode.value as u8,
        settings.speed as u8,
        settings.direction == Direction::Left,
        colors,
    )
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CryorigH7QuadLumi)]
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(NZXT_VID, CRYORIG_H7_QUAD_LUMI_PID)
}

struct CryorigH7QuadLumi;

impl Driver for CryorigH7QuadLumi {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_candidate(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(io) => {
                    ctx.log(format!("{path}: {NAME}"));
                    devices.push(Box::new(Cooler {
                        info: build_info(&node),
                        io,
                    }));
                }
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Cooler,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: ZONE_NAMES
            .iter()
            .map(|name| ZoneInfo::fixed(*name, LEDS_PER_ZONE))
            .collect(),
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.description != OPENRGB_DESCRIPTION {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

struct Cooler {
    info: DeviceInfo,
    io: HidDevice,
}

impl Cooler {
    fn write(&mut self, report: &[u8; REPORT_LEN]) -> Result<(), Error> {
        match self.io.write(report) {
            Ok(written) if written >= REPORT_LEN => Ok(()),
            Ok(written) => Err(Error::io(
                "writing the RGB report",
                io::Error::new(
                    io::ErrorKind::WriteZero,
                    format!("{written} of {REPORT_LEN} bytes written"),
                ),
            )),
            Err(err) => Err(Error::io("writing the RGB report", err)),
        }
    }
}

impl Device for Cooler {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        for report in colors_packets(colors) {
            self.write(&report)?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        cooler_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = self.modes();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("no lighting mode {index}")))?;

        // OpenRGB's DeviceUpdateMode: the Fixed mode sends the LED colours,
        // an effect runs on every channel
        if mode.value == u32::from(MODE_FIXED) {
            return self.set_colors(colors);
        }

        for channel in 0..ZONE_NAMES.len() {
            for report in effect_packets(channel, mode, settings) {
                self.write(&report)?;
            }
        }

        Ok(())
    }

    fn zone_modes(&self, zone: usize) -> Vec<ModeInfo> {
        if zone < ZONE_NAMES.len() {
            effect_modes()
        } else {
            Vec::new()
        }
    }

    fn set_zone_mode(
        &mut self,
        zone: usize,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let _ = colors;
        let modes = self.zone_modes(zone);
        let mode = modes.get(index).ok_or_else(|| {
            Error::unsupported(format!("zone {zone} has no lighting mode {index}"))
        })?;

        for report in effect_packets(zone, mode, settings) {
            self.write(&report)?;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode, ModeChoice};
    use std::path::PathBuf;

    fn node(vendor_id: u16, product_id: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id,
            product_id,
            interface_number: Some(0),
            serial: "ABC123".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-2/input0".into(),
            usages: vec![HidUsage {
                page: 0xFF00,
                usage: 1,
            }],
        }
    }

    #[test]
    fn matching_is_by_vendor_and_product() {
        assert!(is_candidate(&node(0x1E71, 0x1712)));
        assert!(!is_candidate(&node(0x1E71, 0x1711)));
        assert!(!is_candidate(&node(0x1E70, 0x1712)));
    }

    #[test]
    fn logo_channel_packet() {
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
            Rgb::new(13, 14, 15),
        ];
        let report = channel_leds_packet(0, &colors);

        assert_eq!(&report[..5], &[0x02, 0x4C, 0x01, 0x00, 0x00]);
        // G, R, B order
        assert_eq!(&report[5..11], &[2, 1, 3, 5, 4, 6]);
        assert_eq!(&report[11..20], &[8, 7, 9, 11, 10, 12, 14, 13, 15]);
        assert!(report[20..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn underglow_channel_packet() {
        let colors = [Rgb::new(0xAA, 0xBB, 0xCC); 5];
        let report = channel_leds_packet(1, &colors);

        assert_eq!(&report[..5], &[0x02, 0x4C, 0x02, 0x00, 0x00]);
        assert!(report[5..20].iter().all(|&byte| byte == 0));
        assert_eq!(&report[20..23], &[0xBB, 0xAA, 0xCC]);
        assert_eq!(&report[32..35], &[0xBB, 0xAA, 0xCC]);
        assert!(report[35..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn effect_header_bits() {
        // Direction bit, colour index and speed share their bytes
        let report = build_packet(1, 0x03, true, 2, 4, &[]);

        assert_eq!(report[2], 0x02 | 0x10);
        assert_eq!(report[3], 0x03);
        assert_eq!(report[4], (2 << 5) | 4);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // The cooler keeps no state: set_colors sends the Fixed mode packet
        // of both channels whatever ran before, which ends every effect
        let colors: Vec<Rgb> = (0..10u8).map(|led| Rgb::new(led, 20 + led, 40)).collect();
        let fixed = colors_packets(&colors);

        assert_eq!(fixed.len(), 2);
        assert_eq!(fixed[0], channel_leds_packet(0, &colors[..5]));
        assert_eq!(fixed[1], channel_leds_packet(1, &colors[5..]));

        for report in &fixed {
            assert_eq!(report[3], MODE_FIXED);
        }

        for mode in cooler_modes().iter().skip(1) {
            let settings = mode.settings(&ModeChoice::new(&mode.name));

            for channel in 0..2 {
                let effect = effect_packets(channel, mode, &settings);

                assert!(!effect.is_empty(), "{}", mode.name);
                assert!(
                    effect.iter().all(|report| report[3] == mode.value as u8),
                    "{}",
                    mode.name
                );
                assert!(
                    effect.iter().all(|report| !fixed.contains(report)),
                    "{}",
                    mode.name
                );
            }
        }
    }

    #[test]
    fn set_colors_after_zone_mode_ends_the_effect() {
        // A zone effect runs on one channel only; set_colors still sends the
        // Fixed mode packet to that channel
        let colors = vec![Rgb::new(9, 8, 7); 10];
        let fixed = colors_packets(&colors);

        for mode in effect_modes() {
            let settings = mode.settings(&ModeChoice::new(&mode.name));

            for (zone, fixed_report) in fixed.iter().enumerate() {
                let effect = effect_packets(zone, &mode, &settings);

                assert!(effect
                    .iter()
                    .all(|report| report[2] & 0x0F == zone as u8 + 1 && report[3] != MODE_FIXED));
                assert_eq!(fixed_report[2] & 0x0F, zone as u8 + 1);
                assert_eq!(fixed_report[3], MODE_FIXED);
            }
        }
    }

    #[test]
    fn info_and_import() {
        let node = node(0x1E71, 0x1712);
        let info = build_info(&node);

        assert_eq!(info.kind, DeviceKind::Cooler);
        assert_eq!(info.id, "hid:1e71:1712:ABC123");
        assert_eq!(info.zones.len(), 2);
        assert_eq!(info.zones[1].name, "Underglow");
        assert_eq!(info.led_count(), 10);

        let controller = OpenRgbController {
            name: NAME.into(),
            description: OPENRGB_DESCRIPTION.into(),
            location: "HID: /dev/hidraw5".into(),
            colors: vec![Rgb::new(1, 1, 1); 10],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &[node]).unwrap();

        assert_eq!(config.id, "hid:1e71:1712:ABC123");
        assert_eq!(config.colors.len(), 10);
    }

    #[test]
    fn mode_lists_are_consistent() {
        assert!(check_modes(&cooler_modes()).is_empty());
        assert!(check_modes(&effect_modes()).is_empty());
    }

    #[test]
    fn modes_follow_openrgb() {
        let modes = cooler_modes();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert_eq!(
            names,
            [
                "Direct",
                "Fading",
                "Rainbow Wave",
                "Marquee",
                "Cover Marquee",
                "Alternating",
                "Pulsing",
                "Breathing"
            ]
        );
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0, 1, 2, 3, 4, 5, 7, 6]
        );
        assert_eq!(
            modes[0].flags,
            ModeFlags::PER_LED_COLOR | ModeFlags::REQUIRES_ENTIRE_DEVICE
        );
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);

        // Fading: speed and 1-8 mode colours, two black by default
        assert_eq!(
            modes[1].flags,
            ModeFlags::SPEED | ModeFlags::MODE_SPECIFIC_COLOR
        );
        assert_eq!((modes[1].speed_min, modes[1].speed_max), (0, 4));
        assert_eq!(modes[1].defaults.speed, 2);
        assert_eq!((modes[1].colors_min, modes[1].colors_max), (1, 8));
        assert_eq!(modes[1].defaults.colors, vec![Rgb::BLACK; 2]);

        // Rainbow Wave: no colours, direction right
        assert_eq!(modes[2].flags, ModeFlags::SPEED | ModeFlags::DIRECTION_LR);
        assert_eq!(modes[2].defaults.direction, Direction::Right);
        assert_eq!(modes[2].defaults.color_mode, ColorMode::None);

        // Marquee: exactly one colour; Alternating: at most two
        assert_eq!((modes[3].colors_min, modes[3].colors_max), (1, 1));
        assert_eq!(modes[3].defaults.colors.len(), 1);
        assert_eq!((modes[5].colors_min, modes[5].colors_max), (1, 2));

        // Breathing offers per-LED colours too, but starts with mode colours
        assert_eq!(
            modes[7].flags,
            ModeFlags::SPEED | ModeFlags::MODE_SPECIFIC_COLOR | ModeFlags::PER_LED_COLOR
        );
        assert_eq!(modes[7].defaults.color_mode, ColorMode::ModeSpecific);
    }

    #[test]
    fn zone_modes_are_the_effects_of_both_zones() {
        let device_modes = cooler_modes();
        let effects = effect_modes();

        assert_eq!(effects.len(), device_modes.len() - 1);
        assert_eq!(effects, device_modes[1..].to_vec());
        assert!(effects.iter().all(|mode| !mode.requires_entire_device()));
        assert!(!effects.iter().any(|mode| mode.name == "Direct"));
    }

    #[test]
    fn rainbow_wave_sends_one_report_without_colours() {
        let modes = cooler_modes();
        let right = modes[2].settings(&ModeChoice::new("Rainbow Wave"));
        let left = modes[2].settings(&ModeChoice {
            speed: Some(4),
            direction: Some(Direction::Left),
            ..ModeChoice::new("Rainbow Wave")
        });

        let reports = effect_packets(0, &modes[2], &right);
        assert_eq!(reports.len(), 1);
        assert_eq!(&reports[0][..5], &[0x02, 0x4C, 0x01, 0x02, 0x02]);
        assert!(reports[0][5..].iter().all(|&byte| byte == 0));

        // Left sets bit 4 of the channel byte; speed is in the low bits
        let reports = effect_packets(1, &modes[2], &left);
        assert_eq!(&reports[0][..5], &[0x02, 0x4C, 0x02 | 0x10, 0x02, 0x04]);
    }

    #[test]
    fn mode_colours_get_one_report_each_with_their_index() {
        let modes = cooler_modes();
        let settings = modes[1].settings(&ModeChoice {
            speed: Some(3),
            colors: Some(vec![
                Rgb::new(1, 2, 3),
                Rgb::new(4, 5, 6),
                Rgb::new(7, 8, 9),
            ]),
            ..ModeChoice::new("Fading")
        });

        let reports = effect_packets(1, &modes[1], &settings);

        assert_eq!(reports.len(), 3);
        for (index, report) in reports.iter().enumerate() {
            let [r, g, b] = [[1, 2, 3], [4, 5, 6], [7, 8, 9]][index];

            // Fading has no direction, so OpenRGB's initial direction
            // (left, value 0) still sets the direction bit
            assert_eq!(report[2], 0x02 | 0x10);
            assert_eq!(report[3], 0x01);
            assert_eq!(report[4], ((index as u8) << 5) | 3);
            // Channel 1 starts at byte 20; five LEDs as G, R, B
            assert!(report[5..20].iter().all(|&byte| byte == 0));
            for led in 0..5 {
                assert_eq!(&report[20 + led * 3..23 + led * 3], &[g, r, b]);
            }
            assert!(report[35..].iter().all(|&byte| byte == 0));
        }
    }

    #[test]
    fn marquee_and_breathing_packets() {
        let modes = cooler_modes();
        let marquee = modes[3].settings(&ModeChoice {
            colors: Some(vec![Rgb::new(0xAA, 0xBB, 0xCC)]),
            direction: Some(Direction::Left),
            ..ModeChoice::new("Marquee")
        });
        let reports = effect_packets(0, &modes[3], &marquee);

        assert_eq!(reports.len(), 1);
        assert_eq!(&reports[0][..5], &[0x02, 0x4C, 0x11, 0x03, 0x02]);
        assert_eq!(&reports[0][5..8], &[0xBB, 0xAA, 0xCC]);
        assert_eq!(&reports[0][17..20], &[0xBB, 0xAA, 0xCC]);
        assert!(reports[0][20..].iter().all(|&byte| byte == 0));

        // Per-LED colour mode of Breathing still sends the mode colours
        let breathing = modes[7].settings(&ModeChoice {
            color_mode: Some(ColorMode::PerLed),
            ..ModeChoice::new("Breathing")
        });
        let reports = effect_packets(0, &modes[7], &breathing);

        assert_eq!(reports.len(), 2);
        assert_eq!(reports[0][3], 0x06);
        assert_eq!(reports[1][4], (1 << 5) | 2);
    }
}
