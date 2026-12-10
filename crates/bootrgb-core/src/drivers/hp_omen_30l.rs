// SPDX-License-Identifier: GPL-2.0-or-later
//
//! HP Omen 30L desktop lighting (USB HID 103c:84fd).
//!
//! Ported from OpenRGB release 1.1, `Controllers/HPOmen30LController`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR("HP Omen 30L", ..., 0x103C, 0x84FD)`: every
//! hidraw node with that vendor and product id, any interface and usage.
//! The node is only opened; nothing is written during detection (OpenRGB
//! does not write either).
//!
//! # Zones
//!
//! Seven single-LED zones, in OpenRGB's order: Omen Logo, Light Bar, Front
//! Fan, CPU Cooler, Front Bottom Fan, Front Middle Fan, Front Top Fan.
//!
//! # Writing colours
//!
//! OpenRGB "Direct" mode: one 58-byte output report per zone (report id 0,
//! then OpenRGB's `usb_buf[1..]`), selecting the zone in byte 0x36, power
//! state "on" in byte 0x37 and the direct effect (0x04) in bytes 0x03 and
//! 0x31 with the colour at `0x08 + 4 * zone` as `[brightness, R, G, B]`.
//! Only the powered-on profile is touched, never the suspend profile, and
//! nothing is saved (OpenRGB documents the device as "no save").
//!
//! # Modes
//!
//! OpenRGB's eight modes, with the protocol value of `HP_OMEN_30L_*` in
//! `value` (Direct 0x04, Static 0x01, Off 0x05, Breathing 0x06, Color
//! Cycle 0x07, Blinking 0x08, Wave 0x09, Radial 0x0A). `DeviceUpdateMode`
//! stores mode, speed and brightness for every zone and then runs
//! `DeviceUpdateLEDs`, which sends the reports of [`zone_reports`] zone by
//! zone: Direct and Static use the per-LED colours (Static in the 3-byte
//! RGB layout, type 0x02), Off sends the bare mode, the five effects send
//! type 0x0A with the speed in byte 0x39 and one report per mode colour
//! (the same colours on every zone). Only the powered-on profile is
//! written; OpenRGB documents the device as "no save", and so does this
//! port. The theme selection (predefined themes) is skipped, like in
//! OpenRGB, which always uses the custom theme.

use std::io;
use std::path::{Path, PathBuf};
use std::sync::Mutex;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x103C;
const PRODUCT_ID: u16 = 0x84FD;

const NAME: &str = "HP Omen 30L";
const VENDOR: &str = "HP";
const DRIVER: &str = "hp_omen_30l";

const BUFFER_SIZE: usize = 58;
const VERSION_ID: u8 = 0x12;
const MAX_BRIGHTNESS: u8 = 0x64;
const POWER_ON: u8 = 0x01;

/// OpenRGB `HP_OMEN_30L_*` mode values (byte 0x03 of every report).
const MODE_STATIC: u8 = 0x01;
const MODE_DIRECT: u8 = 0x04;
const MODE_OFF: u8 = 0x05;
const MODE_BREATHING: u8 = 0x06;
const MODE_COLOR_CYCLE: u8 = 0x07;
const MODE_BLINKING: u8 = 0x08;
const MODE_WAVE: u8 = 0x09;
const MODE_RADIAL: u8 = 0x0A;

/// OpenRGB `HP_OMEN_30L_SPEED_*`.
const SPEED_SLOW: u32 = 0x01;
const SPEED_MEDIUM: u32 = 0x02;
const SPEED_FAST: u32 = 0x03;

/// Brightness range of the modes that have one.
const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u32 = 100;
/// Report type (byte 0x31) of the static, direct and changing-colour
/// layouts.
const TYPE_STATIC: u8 = 0x02;
const TYPE_CHANGING: u8 = 0x0A;

/// Zone names and OpenRGB zone ids (`HP_OMEN_30L_*_ZONE`), in OpenRGB's
/// order.
const ZONES: [(&str, u8); 7] = [
    ("Omen Logo", 0x01),
    ("Light Bar", 0x02),
    ("Front Fan", 0x03),
    ("CPU Cooler", 0x04),
    ("Front Bottom Fan", 0x05),
    ("Front Middle Fan", 0x06),
    ("Front Top Fan", 0x07),
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(HpOmen30L)]
}

/// The direct-mode report for one zone (`zone_id` is 1-7), at full
/// brightness.
fn direct_report(zone_id: u8, color: Rgb) -> [u8; BUFFER_SIZE] {
    direct_report_with(zone_id, MAX_BRIGHTNESS, color)
}

/// The direct-mode report for one zone with the brightness of byte 0x30.
fn direct_report_with(zone_id: u8, brightness: u8, color: Rgb) -> [u8; BUFFER_SIZE] {
    let mut buf = [0u8; BUFFER_SIZE];
    let base = 0x08 + usize::from(zone_id - 1) * 4;

    buf[0x02] = VERSION_ID;
    buf[0x03] = MODE_DIRECT;
    buf[0x04] = 0x01;
    buf[0x05] = 0x01;
    buf[0x30] = brightness;
    buf[0x31] = MODE_DIRECT;
    buf[0x36] = zone_id;
    buf[0x37] = POWER_ON;
    buf[base] = MAX_BRIGHTNESS;
    buf[base + 1] = color.r;
    buf[base + 2] = color.g;
    buf[base + 3] = color.b;
    buf
}

/// What OpenRGB's `SendZoneUpdate` writes for zone `zone_id` (1-7) in a
/// mode: `mode` is the protocol value, `color` the zone's LED colour (used
/// by Direct and Static) and `mode_colors` the mode's own colours (used by
/// the effects, one report each).
fn zone_reports(
    zone_id: u8,
    mode: u8,
    speed: u8,
    brightness: u8,
    color: Rgb,
    mode_colors: &[Rgb],
) -> Vec<[u8; BUFFER_SIZE]> {
    if mode == MODE_DIRECT {
        return vec![direct_report_with(zone_id, brightness, color)];
    }

    let mut buf = [0u8; BUFFER_SIZE];
    let slot = 0x08 + usize::from(zone_id - 1) * 3;

    buf[0x02] = VERSION_ID;
    buf[0x36] = zone_id;
    buf[0x37] = POWER_ON;
    buf[0x03] = mode;

    if mode == MODE_OFF {
        return vec![buf];
    }

    buf[0x30] = brightness;

    if mode == MODE_STATIC {
        buf[0x31] = TYPE_STATIC;
        buf[0x04] = 0x01;
        buf[0x05] = 0x01;
        buf[slot..slot + 3].copy_from_slice(&[color.r, color.g, color.b]);
        return vec![buf];
    }

    // Effects: the custom theme (byte 0x38 stays 0), the colour count in
    // byte 0x04 and one report per colour, numbered from 1 in byte 0x05
    buf[0x31] = TYPE_CHANGING;
    buf[0x39] = speed;
    buf[0x04] = mode_colors.len() as u8;

    mode_colors
        .iter()
        .enumerate()
        .map(|(index, color)| {
            let mut report = buf;

            report[0x05] = index as u8 + 1;
            report[slot..slot + 3].copy_from_slice(&[color.r, color.g, color.b]);
            report
        })
        .collect()
}

/// OpenRGB's mode list (`RGBController_HPOmen30L`).
fn mode_list() -> Vec<ModeInfo> {
    let effect = |name: &str, value: u8, colors_min: usize, colors_max: usize, colors: usize| {
        ModeInfo::new(name, u32::from(value))
            .with_speed(SPEED_SLOW, SPEED_FAST, SPEED_MEDIUM)
            .with_mode_colors(colors_min, colors_max, &vec![Rgb::BLACK; colors])
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
    };

    vec![
        ModeInfo::new("Direct", u32::from(MODE_DIRECT))
            .with_per_led_colors()
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX),
        ModeInfo::new("Static", u32::from(MODE_STATIC))
            .with_per_led_colors()
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX),
        ModeInfo::new("Off", u32::from(MODE_OFF)),
        effect("Breathing", MODE_BREATHING, 1, 6, 4),
        effect("Color Cycle", MODE_COLOR_CYCLE, 1, 6, 4),
        effect("Blinking", MODE_BLINKING, 1, 6, 4),
        effect("Wave", MODE_WAVE, 6, 6, 6),
        effect("Radial", MODE_RADIAL, 1, 6, 4),
    ]
}

/// The reports for a full colour update, one per zone.
fn frames(colors: &[Rgb]) -> Vec<[u8; BUFFER_SIZE]> {
    ZONES
        .iter()
        .zip(colors)
        .map(|((_, zone_id), color)| direct_report(*zone_id, *color))
        .collect()
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
}

struct HpOmen30L;

impl Driver for HpOmen30L {
    fn name(&self) -> &'static str {
        DRIVER
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_supported(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let hid = match info.open() {
                Ok(hid) => hid,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let base_id = info.stable_id();
            let id = match devices.len() {
                0 => base_id,
                taken => format!("{base_id}#{}", taken + 1),
            };

            devices.push(Box::new(Omen30L {
                info: device_info(id, info),
                hid: Mutex::new(hid),
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != NAME {
            return None;
        }

        let info = resolve_hid(controller)?;

        if !is_supported(&info) {
            return None;
        }

        let colors = controller.effective_colors();

        if colors.len() != ZONES.len() {
            return None;
        }

        Some(DeviceConfig::new(info.stable_id(), NAME, colors))
    }
}

/// The hidraw node an OpenRGB profile entry points at, read from sysfs.
fn resolve_hid(controller: &OpenRgbController) -> Option<HidDeviceInfo> {
    let path = controller.hid_path()?;
    let node = Path::new(path).file_name()?.to_str()?;

    hid::read_device_info(
        &Path::new("/sys/class/hidraw").join(node),
        PathBuf::from(path),
    )
}

fn device_info(id: String, node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id,
        name: NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Motherboard,
        location: node.location(),
        driver: DRIVER.to_string(),
        zones: ZONES
            .iter()
            .map(|(name, _)| ZoneInfo::fixed(*name, 1))
            .collect(),
    }
}

/// Output-report writer, so tests can record the traffic.
trait ReportWriter: Send {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize>;
}

impl ReportWriter for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
        self.write(report)
    }
}

struct Omen30L<W: ReportWriter> {
    info: DeviceInfo,
    hid: Mutex<W>,
}

impl<W: ReportWriter> Device for Omen30L<W> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != ZONES.len() {
            return Err(Error::protocol(format!(
                "{NAME} takes {} colours, got {}",
                ZONES.len(),
                colors.len()
            )));
        }

        let mut hid = self
            .hid
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        let mut first_error = None;

        // A failed zone does not stop the others. Every report selects the
        // direct effect for its zone, so the colours also end an effect set
        // by `set_mode`: there is no state to reset
        for frame in frames(colors) {
            if let Err(err) = hid.write_report(&frame) {
                first_error.get_or_insert(Error::io("writing a zone report", err));
            }
        }

        first_error.map_or(Ok(()), Err)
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
            .ok_or_else(|| Error::unsupported(format!("{NAME} has no mode {index}")))?;

        if colors.len() != ZONES.len() {
            return Err(Error::protocol(format!(
                "{NAME} takes {} colours, got {}",
                ZONES.len(),
                colors.len()
            )));
        }

        let mode_value = mode.value as u8;
        let mut hid = self
            .hid
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        let mut first_error = None;

        // Like `DeviceUpdateMode`: every zone gets the mode, a failed zone
        // does not stop the others
        for (zone, (_, zone_id)) in ZONES.iter().enumerate() {
            let reports = zone_reports(
                *zone_id,
                mode_value,
                settings.speed as u8,
                settings.brightness as u8,
                colors[zone],
                &settings.colors,
            );

            for report in reports {
                if let Err(err) = hid.write_report(&report) {
                    first_error.get_or_insert(Error::io("writing a zone report", err));
                }
            }
        }

        first_error.map_or(Ok(()), Err)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode};

    #[test]
    fn direct_report_layout() {
        let report = direct_report(0x03, Rgb::new(0x11, 0x22, 0x33));

        assert_eq!(report.len(), 58);
        assert_eq!(report[0], 0x00, "report id");
        assert_eq!(report[0x02], 0x12);
        assert_eq!(report[0x03], 0x04);
        assert_eq!((report[0x04], report[0x05]), (1, 1));
        assert_eq!(report[0x30], 0x64);
        assert_eq!(report[0x31], 0x04);
        assert_eq!(report[0x36], 0x03);
        assert_eq!(report[0x37], 0x01);
        // Zone 3 sits at 0x08 + 2 * 4
        assert_eq!(&report[0x10..0x14], &[0x64, 0x11, 0x22, 0x33]);
        assert!(report[0x08..0x10].iter().all(|&b| b == 0));
        assert!(report[0x14..0x30].iter().all(|&b| b == 0));
    }

    #[test]
    fn last_zone_fits_the_color_block() {
        let report = direct_report(0x07, Rgb::new(1, 2, 3));
        assert_eq!(&report[0x20..0x24], &[0x64, 1, 2, 3]);
        assert_eq!(report[0x36], 7);
    }

    #[test]
    fn one_frame_per_zone() {
        let colors: Vec<Rgb> = (0..7).map(|i| Rgb::new(i, 0, 0)).collect();
        let frames = frames(&colors);

        assert_eq!(frames.len(), 7);

        for (index, frame) in frames.iter().enumerate() {
            assert_eq!(frame[0x36], index as u8 + 1);
            assert_eq!(frame[0x09 + index * 4], index as u8);
        }
    }

    #[test]
    fn matches_only_the_omen_ids() {
        let mut info = HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(0),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-3/input0".into(),
            usages: Vec::new(),
        };

        assert!(is_supported(&info));
        info.product_id = 0x84FE;
        assert!(!is_supported(&info));
    }

    #[test]
    fn zone_table() {
        let info = device_info(
            "hid:103c:84fd:x".into(),
            &HidDeviceInfo {
                path: PathBuf::from("/dev/hidraw3"),
                sysfs_path: PathBuf::new(),
                bus_type: hid::BUS_USB,
                vendor_id: VENDOR_ID,
                product_id: PRODUCT_ID,
                interface_number: None,
                serial: String::new(),
                name: String::new(),
                manufacturer: String::new(),
                product: String::new(),
                physical_path: String::new(),
                usages: Vec::new(),
            },
        );

        assert_eq!(info.led_count(), 7);
        assert_eq!(info.zones[3].name, "CPU Cooler");
        assert_eq!(info.location, "HID: /dev/hidraw3");
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(
            names,
            [
                "Direct",
                "Static",
                "Off",
                "Breathing",
                "Color Cycle",
                "Blinking",
                "Wave",
                "Radial"
            ]
        );
        assert_eq!(values, [4, 1, 5, 6, 7, 8, 9, 10]);

        let breathing = &modes[3];

        assert_eq!(
            (
                breathing.speed_min,
                breathing.speed_max,
                breathing.defaults.speed
            ),
            (1, 3, 2)
        );
        assert_eq!(
            (breathing.brightness_min, breathing.brightness_max),
            (0, 100)
        );
        assert_eq!((breathing.colors_min, breathing.colors_max), (1, 6));
        assert_eq!(breathing.defaults.colors, vec![Rgb::BLACK; 4]);
        assert_eq!(breathing.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[0].defaults.brightness, 100);
        assert_eq!(modes[2].defaults.color_mode, ColorMode::None);

        let wave = &modes[6];

        assert_eq!((wave.colors_min, wave.colors_max), (6, 6));
        assert_eq!(wave.defaults.colors.len(), 6);
    }

    #[test]
    fn direct_report_honours_brightness() {
        let color = Rgb::new(1, 2, 3);
        let full = zone_reports(0x02, MODE_DIRECT, 0, 100, color, &[]);

        assert_eq!(full, vec![direct_report(0x02, color)]);

        let dim = zone_reports(0x02, MODE_DIRECT, 0, 40, color, &[]);

        assert_eq!(dim[0][0x30], 40);
        // The colour block keeps the maximum, like OpenRGB
        assert_eq!(&dim[0][0x0C..0x10], &[0x64, 1, 2, 3]);
    }

    #[test]
    fn static_report_uses_the_rgb_layout() {
        let reports = zone_reports(0x03, MODE_STATIC, 2, 70, Rgb::new(9, 8, 7), &[]);

        assert_eq!(reports.len(), 1);

        let report = &reports[0];

        assert_eq!(report[0x02], 0x12);
        assert_eq!(report[0x03], 0x01);
        assert_eq!((report[0x04], report[0x05]), (1, 1));
        assert_eq!(report[0x30], 70);
        assert_eq!(report[0x31], 0x02);
        assert_eq!(report[0x36], 3);
        assert_eq!(report[0x37], 1);
        // Zone 3 sits at 0x08 + 2 * 3
        assert_eq!(&report[0x0E..0x11], &[9, 8, 7]);
        assert_eq!(report[0x39], 0);
    }

    #[test]
    fn off_report_is_the_bare_mode() {
        let reports = zone_reports(0x05, MODE_OFF, 2, 100, Rgb::WHITE, &[Rgb::WHITE]);

        assert_eq!(reports.len(), 1);

        let report = &reports[0];
        let mut expected = [0u8; BUFFER_SIZE];

        expected[0x02] = 0x12;
        expected[0x03] = 0x05;
        expected[0x36] = 5;
        expected[0x37] = 1;
        assert_eq!(report, &expected);
    }

    #[test]
    fn effect_sends_one_report_per_color() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];
        let reports = zone_reports(0x02, MODE_BREATHING, 3, 55, Rgb::BLACK, &colors);

        assert_eq!(reports.len(), 3);

        for (index, report) in reports.iter().enumerate() {
            assert_eq!(report[0x03], 0x06);
            assert_eq!(report[0x04], 3, "colour count");
            assert_eq!(report[0x05], index as u8 + 1, "colour number");
            assert_eq!(report[0x30], 55);
            assert_eq!(report[0x31], 0x0A);
            assert_eq!(report[0x36], 2);
            assert_eq!(report[0x37], 1);
            assert_eq!(report[0x38], 0, "custom theme");
            assert_eq!(report[0x39], 3, "speed");
            // Zone 2 sits at 0x08 + 1 * 3
            let color = colors[index];

            assert_eq!(&report[0x0B..0x0E], &[color.r, color.g, color.b]);
        }
    }

    #[test]
    fn wave_uses_six_colors_on_the_last_zone() {
        let colors: Vec<Rgb> = (1..=6).map(|i| Rgb::new(i, i, i)).collect();
        let reports = zone_reports(0x07, MODE_WAVE, 1, 100, Rgb::BLACK, &colors);

        assert_eq!(reports.len(), 6);
        assert_eq!(reports[5][0x05], 6);
        // Zone 7 sits at 0x08 + 6 * 3
        assert_eq!(&reports[5][0x1A..0x1D], &[6, 6, 6]);
        assert_eq!(reports[0][0x03], 0x09);
    }

    #[derive(Default)]
    struct Recorder {
        reports: Vec<Vec<u8>>,
    }

    impl ReportWriter for Recorder {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.reports.push(report.to_vec());
            Ok(report.len())
        }
    }

    fn recording_device() -> Omen30L<Recorder> {
        Omen30L {
            info: DeviceInfo {
                id: "hid:103c:84fd:test".into(),
                name: NAME.into(),
                vendor: VENDOR.into(),
                kind: DeviceKind::Other,
                location: String::new(),
                driver: DRIVER.into(),
                zones: ZONES
                    .iter()
                    .map(|(name, _)| ZoneInfo::fixed(*name, 1))
                    .collect(),
            },
            hid: Mutex::new(Recorder::default()),
        }
    }

    fn take_reports(device: &Omen30L<Recorder>) -> Vec<Vec<u8>> {
        std::mem::take(&mut device.hid.lock().unwrap().reports)
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors: Vec<Rgb> = (1..=7).map(|i| Rgb::new(i, 2 * i, 3 * i)).collect();
        let mut fresh = recording_device();

        fresh.set_colors(&colors).unwrap();
        let expected = take_reports(&fresh);

        // One direct-effect report per zone
        assert_eq!(expected.len(), ZONES.len());
        assert!(expected.iter().all(|report| report[0x03] == MODE_DIRECT));

        let mut device = recording_device();

        for (index, mode) in mode_list().iter().enumerate() {
            let mut settings = mode.defaults.clone();

            // Give the effects colours like a user would
            for color in &mut settings.colors {
                *color = Rgb::new(200, 100, 50);
            }

            device.set_mode(index, &settings, &colors).unwrap();
            take_reports(&device);
            device.set_colors(&colors).unwrap();

            assert_eq!(take_reports(&device), expected, "after {}", mode.name);
        }
    }
}
