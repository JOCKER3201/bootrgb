// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Gigabyte AORUS ATC800 CPU cooler (fan ring and top cap) over hidraw.
//!
//! Ported from OpenRGB release 1.1,
//! `Controllers/GigabyteAorusCPUCoolerController` (Felipe Cavalcanti),
//! which is GPL-2.0-or-later like bootrgb.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU("Gigabyte AORUS ATC800", ...,
//! 0x1044, 0x7A42, interface 0, usage page 0xFF01, usage 1)`. The node is
//! opened; nothing is written or read during detection, so a dry run is
//! identical to a real one. (OpenRGB's `HOLTEK_VID` define for 0x1044 is
//! Gigabyte's own id.)
//!
//! # Layout
//!
//! Two single-LED zones: `Fan` (the four fan LED groups) and `Top`.
//!
//! # Protocol
//!
//! Every message is a 9-byte feature report with report id 0. `set_colors`
//! shows the colour in OpenRGB's "Custom" mode at full brightness (mode
//! 0x01, brightness `(5 + 1) * 0x0A = 0x3C`, speed 2), zone by zone like
//! OpenRGB's `DeviceUpdateLEDs` (fan first):
//!
//! * `Fan`: `C9 01 3C 02 00 01`, then `B0..B3 01 R G B R G B` (one report
//!   per LED group, the colour twice), then `B6` (OpenRGB `SendOk`).
//! * `Top`: `BE ... CC` (temperature/RPM indicator off), `C9 01 3C 02 00
//!   00`, `BC R G B`, then `B6`.
//!
//! # Modes
//!
//! OpenRGB lists 12 modes, all flagged `MODE_FLAG_AUTOMATIC_SAVE` (the
//! firmware keeps the last mode itself; there is no direct mode and no save
//! command), and sends the active mode for zone 0 (`Fan`) and then zone 1
//! (`Top`) from `DeviceUpdateMode()` and from `DeviceUpdateLEDs()` alike
//! (`SendCoolerMode`). [`Device::set_mode`] does the same; the per-LED colour
//! of a zone is its entry of `colors`, the mode's own colours replace it for
//! the "mode specific" modes. `Custom` is what [`Device::set_colors`] sends.
//! The effects:
//!
//! | Mode | Value | Speed | Brightness | Colours |
//! |---|---|---|---|---|
//! | Custom | 0x01 | | 0-5 | per LED |
//! | Off | 0x00 | | | |
//! | Flashing, Double Flashing | 0x04, 0x05 | 0-5 | 0-5 | per LED |
//! | Breathing | 0x02 | 0-5 | | per LED |
//! | Gradient | 0x06 | 0-5 | 0-5 | 1 |
//! | Color Shift | 0x07 | 0-5 | 0-5 | 2 to 8 |
//! | Rainbow Wave | 0x08 | 0-5 | 0-5 | |
//! | Radiate | 0x09 | 0-5 | 0-5 | 8 |
//! | Rainbow Loop | 0x0A | 0-5 | 0-5 | |
//! | Tricolor | 0x0B | 0-5 | 0-5 | 3 |
//! | Spectrum Cycle | 0x03 | 0-5 | 0-5 | |
//!
//! Quirks that are kept as OpenRGB has them:
//!
//! * `Color Shift` and `Radiate` do not look at the zone, so both packet
//!   sequences go out twice (once per zone).
//! * `Rainbow Loop` passes OpenRGB's zone number (`Fan` 0, `Top` 1) as the
//!   last byte of the mode report, where every other mode sends 1 for the fan
//!   and 0 for the top.
//! * `Breathing` always sends brightness 0x3C; its brightness is not
//!   adjustable.
//! * `Color Shift` and `Radiate` read eight colours although a mode can hold
//!   fewer (`Color Shift`: 2 to 8); OpenRGB reads uninitialised memory for the
//!   missing ones, bootrgb sends black.
//! * The mode colour defaults in OpenRGB are `RGBColor` values (`0xBBGGRR`),
//!   so `0x0000FF` is red.
//!
//! # Persistence
//!
//! OpenRGB marks every mode of this cooler `MODE_FLAG_AUTOMATIC_SAVE`: the
//! firmware keeps the last mode itself, there is no separate save command.
//! bootrgb therefore cannot avoid that the colour or mode becomes the
//! cooler's remembered state; it sends nothing beyond what OpenRGB sends for
//! a mode, and keeps the flag on every mode.

use std::collections::HashSet;
use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "gigabyte_aorus_cpu_cooler";
const NAME: &str = "Gigabyte AORUS ATC800";
const VENDOR: &str = "Gigabyte";
const OPENRGB_DESCRIPTION: &str = "Aorus ATC800 CPU Cooler Device";

/// OpenRGB calls this `HOLTEK_VID`; it is Gigabyte's USB vendor id.
const VENDOR_ID: u16 = 0x1044;
const PRODUCT_ID: u16 = 0x7A42;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0xFF01;
const USAGE: u16 = 1;

const MODE_OFF: u8 = 0x00;
const MODE_CUSTOM: u8 = 0x01;
const MODE_BREATHING: u8 = 0x02;
const MODE_SPECTRUM_CYCLE: u8 = 0x03;
const MODE_FLASHING: u8 = 0x04;
const MODE_DOUBLE_FLASHING: u8 = 0x05;
const MODE_GRADIENT: u8 = 0x06;
const MODE_COLOR_SHIFT: u8 = 0x07;
const MODE_RAINBOW_WAVE: u8 = 0x08;
const MODE_RADIATE: u8 = 0x09;
const MODE_RAINBOW_LOOP: u8 = 0x0A;
const MODE_TRICOLOR: u8 = 0x0B;

const SPEED_SLOWEST: u32 = 0x00;
const SPEED_NORMAL: u32 = 0x02;
const SPEED_FASTEST: u32 = 0x05;
const BRIGHTNESS_MIN: u32 = 0x00;
const BRIGHTNESS_MAX: u32 = 0x05;

/// OpenRGB's zone numbers: `Fan` is 0 and `Top` 1, the order of `zones` and
/// of `colors`.
const ZONE_TOP: usize = 1;
const ZONE_COUNT: usize = 2;

/// Mode report byte for a brightness of 0 to 5: `(brightness + 1) * 0x0A`.
const fn brightness_byte(brightness: u8) -> u8 {
    (brightness + 1) * 0x0A
}

/// What OpenRGB's `SendMode` calls `mystery_flag` is passed through as is.
const FLAG_ZONE_FAN: u8 = 0x01;
const FLAG_ZONE_TOP: u8 = 0x00;

type Report = [u8; 9];

fn disable_temp_rpm_indicator() -> Report {
    [0x00, 0xBE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xCC]
}

fn send_mode(mode: u8, brightness: u8, speed: u8, mystery_flag: u8, zone: u8) -> Report {
    [
        0x00,
        0xC9,
        mode,
        brightness,
        speed,
        mystery_flag,
        zone,
        0x00,
        0x00,
    ]
}

fn send_one_color(flag: u8, color: Rgb) -> Report {
    [
        0x00, flag, color.r, color.g, color.b, 0x00, 0x00, 0x00, 0x00,
    ]
}

fn send_multi_color(flag: u8, mode: u8, first: Rgb, second: Rgb) -> Report {
    [
        0x00, flag, mode, first.r, first.g, first.b, second.r, second.g, second.b,
    ]
}

fn send_ok() -> Report {
    [0x00, 0xB6, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
}

/// OpenRGB `aorus_atc800_mode_config`: what `SendCoolerMode` takes.
#[derive(Clone, Debug, PartialEq, Eq)]
struct ZoneConfig {
    /// `colors[0]` is the zone's per-LED colour or the first mode colour.
    colors: [Rgb; 8],
    number_of_colors: u8,
    speed: u8,
    brightness: u8,
}

impl ZoneConfig {
    /// The configuration of `set_colors`: the colour at full brightness.
    fn custom(color: Rgb) -> ZoneConfig {
        let mut colors = [Rgb::BLACK; 8];
        colors[0] = color;
        ZoneConfig {
            colors,
            number_of_colors: 0,
            speed: SPEED_NORMAL as u8,
            brightness: BRIGHTNESS_MAX as u8,
        }
    }

    /// OpenRGB `DeviceUpdateZoneLEDs`: the zone's colour, the mode's speed
    /// and brightness, and the mode's own colours for a mode that has some.
    fn for_mode(zone_color: Rgb, settings: &ModeSettings) -> ZoneConfig {
        let mut config = ZoneConfig::custom(zone_color);
        config.number_of_colors = u8::try_from(settings.colors.len()).unwrap_or(u8::MAX);
        config.speed = settings.speed as u8;
        config.brightness = settings.brightness as u8;

        if settings.color_mode == ColorMode::ModeSpecific {
            for (slot, color) in config.colors.iter_mut().zip(&settings.colors) {
                *slot = *color;
            }
        }

        config
    }
}

/// Four colour reports `B0..B3`, each with two colours.
fn multi_color_reports(mode: u8, colors: [[Rgb; 2]; 4]) -> impl Iterator<Item = Report> {
    colors
        .into_iter()
        .zip(0xB0..=0xB3)
        .map(move |([first, second], flag)| send_multi_color(flag, mode, first, second))
}

/// The same colour twice in each of the four reports.
fn uniform_reports(mode: u8, color: Rgb) -> impl Iterator<Item = Report> {
    multi_color_reports(mode, [[color; 2]; 4])
}

/// The eight mode colours as four pairs.
fn paired(colors: &[Rgb; 8]) -> [[Rgb; 2]; 4] {
    [
        [colors[0], colors[1]],
        [colors[2], colors[3]],
        [colors[4], colors[5]],
        [colors[6], colors[7]],
    ]
}

/// OpenRGB `ATC800Controller::SendCoolerMode`: the reports that put one
/// zone (0 for the fan, `ZONE_TOP`) into `mode`.
fn cooler_mode_reports(zone: usize, mode: u8, config: &ZoneConfig) -> Vec<Report> {
    let top = zone == ZONE_TOP;
    let zone_flag = if top { FLAG_ZONE_TOP } else { FLAG_ZONE_FAN };
    let color = config.colors[0];
    let speed = config.speed;
    let bright = brightness_byte(config.brightness);
    let mut reports = Vec::new();

    if !(MODE_OFF..=MODE_TRICOLOR).contains(&mode) {
        return reports;
    }

    // The top zone starts by switching the temperature/RPM readout off, and
    // so do the two modes that ignore the zone
    if top || matches!(mode, MODE_COLOR_SHIFT | MODE_RADIATE) {
        reports.push(disable_temp_rpm_indicator());
    }

    match mode {
        MODE_OFF => {
            reports.push(send_mode(0x01, 0x3C, 0x02, 0x02, zone_flag));
            if top {
                reports.push(send_one_color(0xBC, Rgb::BLACK));
            } else {
                reports.extend(uniform_reports(0x01, Rgb::BLACK));
            }
            reports.push(send_ok());
        }
        MODE_CUSTOM | MODE_BREATHING | MODE_FLASHING | MODE_DOUBLE_FLASHING => {
            let (brightness, speed) = match mode {
                MODE_CUSTOM => (bright, SPEED_NORMAL as u8),
                MODE_BREATHING => (0x3C, speed),
                _ => (bright, speed),
            };
            reports.push(send_mode(mode, brightness, speed, 0x00, zone_flag));
            if top {
                reports.push(send_one_color(0xBC, color));
            } else {
                reports.extend(uniform_reports(mode, color));
            }
            reports.push(send_ok());
        }
        MODE_SPECTRUM_CYCLE => {
            reports.push(send_mode(mode, bright, speed, 0x00, zone_flag));
            reports.push(send_ok());
        }
        MODE_GRADIENT => {
            let first = if top { 0x00 } else { 0x08 };
            reports.push(send_mode(mode, bright, speed, first, zone_flag));
            reports.push(send_one_color(0xCD, color));
            reports.push(send_mode(mode, bright, speed, 0x0A, zone_flag));
            reports.push(send_ok());
        }
        MODE_COLOR_SHIFT => {
            reports.push(send_mode(
                mode,
                bright,
                speed,
                config.number_of_colors,
                0x02,
            ));
            reports.extend(multi_color_reports(mode, paired(&config.colors)));
            reports.push(send_ok());
        }
        MODE_RAINBOW_WAVE => {
            reports.push(send_mode(mode, bright, speed, 0x02, zone_flag));
            reports.push(send_ok());
        }
        MODE_RADIATE => {
            reports.push(send_mode(mode, bright, speed, 0x02, 0x02));
            reports.extend(multi_color_reports(mode, paired(&config.colors)));
            reports.push(send_ok());
        }
        MODE_RAINBOW_LOOP => {
            // OpenRGB passes its zone number here, not the zone byte
            let first = if top { 0x00 } else { 0x08 };
            reports.push(send_mode(mode, bright, speed, first, zone as u8));
            reports.push(send_ok());
        }
        MODE_TRICOLOR => {
            let c = &config.colors;
            reports.push(send_mode(mode, bright, speed, 0x02, zone_flag));
            reports.extend(multi_color_reports(
                mode,
                [
                    [c[0], c[1]],
                    [c[2], Rgb::BLACK],
                    [Rgb::BLACK; 2],
                    [Rgb::BLACK; 2],
                ],
            ));
            reports.push(send_ok());
        }
        _ => {}
    }

    reports
}

/// What the cooler is written through.
trait Port: Send {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize>;
}

impl Port for HidDevice {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::send_feature_report(self, data)
    }
}

struct Atc800<P: Port> {
    info: DeviceInfo,
    port: P,
}

impl<P: Port> Atc800<P> {
    fn send(&mut self, reports: Vec<Report>) -> Result<(), Error> {
        for report in reports {
            self.port
                .send_feature_report(&report)
                .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))?;
        }

        Ok(())
    }

    fn check_colors(&self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() == ZONE_COUNT {
            Ok(())
        } else {
            Err(Error::config(format!(
                "{} takes {ZONE_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )))
        }
    }
}

/// An `RGBColor` constant of OpenRGB (`0xBBGGRR`).
const fn openrgb_color(value: u32) -> Rgb {
    Rgb::new(value as u8, (value >> 8) as u8, (value >> 16) as u8)
}

/// The initial colours of OpenRGB's `Color Shift` and `Radiate` modes.
const RAINBOW_COLORS: [u32; 8] = [
    0x0000FF, 0x0072FF, 0x00FFFF, 0x00FF00, 0xFFFF00, 0xFF0000, 0xFF00FF, 0x8080FF,
];

fn rainbow_colors() -> Vec<Rgb> {
    RAINBOW_COLORS.into_iter().map(openrgb_color).collect()
}

/// A mode that has a speed and a brightness, like most of OpenRGB's.
fn mode_with_speed_and_brightness(name: &str, value: u8) -> ModeInfo {
    ModeInfo::new(name, u32::from(value))
        .with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
        .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
}

/// The modes of OpenRGB's `RGBController_AorusATC800`, in its order.
fn atc800_modes() -> Vec<ModeInfo> {
    let save = ModeFlags::AUTOMATIC_SAVE;
    let radiate_colors = {
        let mut colors = rainbow_colors();
        // OpenRGB's list has 0xFFFF00 twice and no 0xFF0000
        colors[5] = openrgb_color(0xFFFF00);
        colors
    };

    vec![
        ModeInfo::new("Custom", u32::from(MODE_CUSTOM))
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
            .with_per_led_colors()
            .with_flags(save),
        ModeInfo::new("Off", u32::from(MODE_OFF)).with_flags(save),
        mode_with_speed_and_brightness("Flashing", MODE_FLASHING)
            .with_per_led_colors()
            .with_flags(save),
        mode_with_speed_and_brightness("Double Flashing", MODE_DOUBLE_FLASHING)
            .with_per_led_colors()
            .with_flags(save),
        ModeInfo::new("Breathing", u32::from(MODE_BREATHING))
            .with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
            .with_per_led_colors()
            .with_flags(save),
        mode_with_speed_and_brightness("Gradient", MODE_GRADIENT)
            .with_mode_colors(1, 1, &[openrgb_color(0x0000FF)])
            .with_flags(save),
        mode_with_speed_and_brightness("Color Shift", MODE_COLOR_SHIFT)
            .with_mode_colors(2, 8, &rainbow_colors())
            .with_flags(save),
        mode_with_speed_and_brightness("Rainbow Wave", MODE_RAINBOW_WAVE).with_flags(save),
        mode_with_speed_and_brightness("Radiate", MODE_RADIATE)
            .with_mode_colors(8, 8, &radiate_colors)
            .with_flags(save),
        mode_with_speed_and_brightness("Rainbow Loop", MODE_RAINBOW_LOOP).with_flags(save),
        mode_with_speed_and_brightness("Tricolor", MODE_TRICOLOR)
            .with_mode_colors(
                3,
                3,
                &[
                    openrgb_color(0xFF0000),
                    openrgb_color(0xFF00FF),
                    openrgb_color(0xFFFF00),
                ],
            )
            .with_flags(save),
        mode_with_speed_and_brightness("Spectrum Cycle", MODE_SPECTRUM_CYCLE).with_flags(save),
    ]
}

impl<P: Port> Device for Atc800<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.check_colors(colors)?;

        let reports = (0..ZONE_COUNT)
            .flat_map(|zone| {
                cooler_mode_reports(zone, MODE_CUSTOM, &ZoneConfig::custom(colors[zone]))
            })
            .collect();
        self.send(reports)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        atc800_modes()
    }

    /// OpenRGB `DeviceUpdateMode()`, which is `DeviceUpdateLEDs()`: the zone
    /// reports for the fan, then for the top.
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let Some(mode) = atc800_modes().get(index).cloned() else {
            return Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            )));
        };
        self.check_colors(colors)?;

        let reports = (0..ZONE_COUNT)
            .flat_map(|zone| {
                let config = ZoneConfig::for_mode(colors[zone], settings);
                cooler_mode_reports(zone, mode.value as u8, &config)
            })
            .collect();
        self.send(reports)
    }
}

fn is_supported(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID)
        && node.interface_number == Some(INTERFACE)
        && node.has_usage(USAGE_PAGE, USAGE)
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Cooler,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Fan", 1), ZoneInfo::fixed("Top", 1)],
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GigabyteAorusCpuCooler)]
}

struct GigabyteAorusCpuCooler;

impl Driver for GigabyteAorusCpuCooler {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_supported(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut found_ids = HashSet::new();

        for node in nodes {
            let id = node.stable_id();

            if found_ids.contains(&id) {
                continue;
            }

            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(port) => {
                    ctx.log(format!("{path}: {NAME}"));
                    found_ids.insert(id);
                    devices.push(Box::new(Atc800 {
                        info: build_info(&node),
                        port,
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

/// Maps an OpenRGB ATC800 controller to the id of the node its location
/// names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.description != OPENRGB_DESCRIPTION {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_supported(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, find_mode, ModeChoice};

    #[derive(Default)]
    struct Recorder(Vec<Vec<u8>>);

    impl Port for Recorder {
        fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
            self.0.push(data.to_vec());
            Ok(data.len())
        }
    }

    fn node() -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(0),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-5/input0".into(),
            usages: vec![HidUsage {
                page: USAGE_PAGE,
                usage: USAGE,
            }],
        }
    }

    #[test]
    fn matching_follows_the_openrgb_registration() {
        assert!(is_supported(&node()));

        let mut other = node();
        other.interface_number = Some(1);
        assert!(!is_supported(&other));

        let mut other = node();
        other.usages = vec![HidUsage {
            page: 0xFF01,
            usage: 2,
        }];
        assert!(!is_supported(&other));

        let mut other = node();
        other.product_id = 0x7A43;
        assert!(!is_supported(&other));
    }

    fn device() -> Atc800<Recorder> {
        Atc800 {
            info: build_info(&node()),
            port: Recorder::default(),
        }
    }

    fn mode_index(name: &str) -> usize {
        find_mode(&atc800_modes(), name).unwrap()
    }

    /// `set_mode` with the mode's initial settings, adjusted by `change`.
    fn send_mode_with(
        name: &str,
        colors: &[Rgb],
        change: impl FnOnce(&mut ModeSettings),
    ) -> Vec<Vec<u8>> {
        let mut device = device();
        let index = mode_index(name);
        let mut settings = device.modes()[index].settings(&ModeChoice::new(name));
        change(&mut settings);
        device.set_mode(index, &settings, colors).unwrap();
        device.port.0
    }

    const COLORS: [Rgb; 2] = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];

    #[test]
    fn top_zone_sequence() {
        let reports = cooler_mode_reports(
            ZONE_TOP,
            MODE_CUSTOM,
            &ZoneConfig::custom(Rgb::new(1, 2, 3)),
        );

        assert_eq!(
            reports,
            vec![
                [0x00, 0xBE, 0, 0, 0, 0, 0, 0, 0xCC],
                [0x00, 0xC9, 0x01, 0x3C, 0x02, 0x00, 0x00, 0, 0],
                [0x00, 0xBC, 1, 2, 3, 0, 0, 0, 0],
                [0x00, 0xB6, 0, 0, 0, 0, 0, 0, 0],
            ]
        );
    }

    #[test]
    fn fan_zone_sequence() {
        let reports =
            cooler_mode_reports(0, MODE_CUSTOM, &ZoneConfig::custom(Rgb::new(10, 20, 30)));

        assert_eq!(reports.len(), 6);
        assert_eq!(reports[0], [0x00, 0xC9, 0x01, 0x3C, 0x02, 0x00, 0x01, 0, 0]);

        for (index, report) in reports[1..5].iter().enumerate() {
            assert_eq!(
                *report,
                [0x00, 0xB0 + index as u8, 0x01, 10, 20, 30, 10, 20, 30]
            );
        }

        assert_eq!(reports[5][1], 0xB6);
    }

    #[test]
    fn writes_fan_then_top() {
        let mut device = device();

        device
            .set_colors(&[Rgb::new(1, 1, 1), Rgb::new(2, 2, 2)])
            .unwrap();

        let writes = &device.port.0;
        assert_eq!(writes.len(), 10);
        assert!(writes.iter().all(|report| report.len() == 9));
        assert_eq!(writes[0][6], FLAG_ZONE_FAN);
        assert_eq!(writes[6][1], 0xBE);
        assert_eq!(writes[8][2..5], [2, 2, 2]);

        assert!(device.set_colors(&[Rgb::WHITE]).is_err());
        assert_eq!(device.port.0.len(), 10);
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = atc800_modes();
        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Custom",
                "Off",
                "Flashing",
                "Double Flashing",
                "Breathing",
                "Gradient",
                "Color Shift",
                "Rainbow Wave",
                "Radiate",
                "Rainbow Loop",
                "Tricolor",
                "Spectrum Cycle",
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [1, 0, 4, 5, 2, 6, 7, 8, 9, 10, 11, 3]);

        // Every mode is flagged as automatically saved
        assert!(modes.iter().all(ModeInfo::saves_automatically));
        assert!(modes.iter().all(|mode| !mode.requires_entire_device()));

        let breathing = &modes[4];
        assert!(breathing.has_speed() && !breathing.has_brightness());
        assert_eq!(
            (
                breathing.speed_min,
                breathing.speed_max,
                breathing.defaults.speed
            ),
            (0, 5, 2)
        );
        assert_eq!(breathing.defaults.color_mode, ColorMode::PerLed);

        let custom = &modes[0];
        assert!(!custom.has_speed() && custom.has_brightness());
        assert_eq!(custom.defaults.brightness, 5);

        let color_shift = &modes[6];
        assert_eq!(color_shift.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!((color_shift.colors_min, color_shift.colors_max), (2, 8));
        // 0x0000FF is red in OpenRGB's 0xBBGGRR colours
        assert_eq!(color_shift.defaults.colors[0], Rgb::new(255, 0, 0));
        assert_eq!(color_shift.defaults.colors[5], Rgb::new(0, 0, 255));
        assert_eq!(modes[8].defaults.colors[5], Rgb::new(0, 255, 255));
        assert_eq!(modes[10].defaults.colors[1], Rgb::new(255, 0, 255));

        assert!(device().zone_modes(0).is_empty());
        assert!(device().zone_modes(1).is_empty());
    }

    #[test]
    fn custom_mode_is_what_set_colors_sends() {
        let mut direct = device();
        direct.set_colors(&COLORS).unwrap();

        let writes = send_mode_with("Custom", &COLORS, |_| {});
        assert_eq!(writes, direct.port.0);

        // A dimmer Custom mode: brightness (2 + 1) * 0x0A
        let writes = send_mode_with("Custom", &COLORS, |settings| settings.brightness = 2);
        assert_eq!(writes[0], [0x00, 0xC9, 0x01, 0x1E, 0x02, 0x00, 0x01, 0, 0]);
        assert_eq!(writes[6], [0x00, 0xBE, 0, 0, 0, 0, 0, 0, 0xCC]);
        assert_eq!(writes[7], [0x00, 0xC9, 0x01, 0x1E, 0x02, 0x00, 0x00, 0, 0]);
    }

    #[test]
    fn off_mode_blanks_both_zones() {
        let writes = send_mode_with("Off", &COLORS, |_| {});

        assert_eq!(writes.len(), 10);
        assert_eq!(writes[0], [0x00, 0xC9, 0x01, 0x3C, 0x02, 0x02, 0x01, 0, 0]);
        assert_eq!(writes[1], [0x00, 0xB0, 0x01, 0, 0, 0, 0, 0, 0]);
        assert_eq!(writes[4], [0x00, 0xB3, 0x01, 0, 0, 0, 0, 0, 0]);
        assert_eq!(writes[5][1], 0xB6);
        assert_eq!(writes[6][1], 0xBE);
        assert_eq!(writes[7], [0x00, 0xC9, 0x01, 0x3C, 0x02, 0x02, 0x00, 0, 0]);
        assert_eq!(writes[8], [0x00, 0xBC, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(writes[9][1], 0xB6);
    }

    #[test]
    fn speed_and_brightness_modes() {
        // Spectrum Cycle: speed 4, brightness 3 -> 0x28, no colours
        let writes = send_mode_with("Spectrum Cycle", &COLORS, |settings| {
            settings.speed = 4;
            settings.brightness = 3;
        });
        assert_eq!(
            writes,
            [
                [0x00, 0xC9, 0x03, 0x28, 0x04, 0x00, 0x01, 0, 0],
                [0x00, 0xB6, 0, 0, 0, 0, 0, 0, 0],
                [0x00, 0xBE, 0, 0, 0, 0, 0, 0, 0xCC],
                [0x00, 0xC9, 0x03, 0x28, 0x04, 0x00, 0x00, 0, 0],
                [0x00, 0xB6, 0, 0, 0, 0, 0, 0, 0],
            ]
        );

        // Breathing sends a fixed brightness and the per-LED colour of each zone
        let writes = send_mode_with("Breathing", &COLORS, |settings| settings.speed = 5);
        assert_eq!(writes.len(), 10);
        assert_eq!(writes[0], [0x00, 0xC9, 0x02, 0x3C, 0x05, 0x00, 0x01, 0, 0]);
        assert_eq!(writes[1], [0x00, 0xB0, 0x02, 1, 2, 3, 1, 2, 3]);
        assert_eq!(writes[7], [0x00, 0xC9, 0x02, 0x3C, 0x05, 0x00, 0x00, 0, 0]);
        assert_eq!(writes[8], [0x00, 0xBC, 4, 5, 6, 0, 0, 0, 0]);

        // Flashing: per-LED colour, speed and brightness
        let writes = send_mode_with("Flashing", &COLORS, |settings| settings.speed = 1);
        assert_eq!(writes[0], [0x00, 0xC9, 0x04, 0x3C, 0x01, 0x00, 0x01, 0, 0]);
        assert_eq!(writes[1], [0x00, 0xB0, 0x04, 1, 2, 3, 1, 2, 3]);
        let writes = send_mode_with("Double Flashing", &COLORS, |_| {});
        assert_eq!(writes[0], [0x00, 0xC9, 0x05, 0x3C, 0x02, 0x00, 0x01, 0, 0]);
    }

    #[test]
    fn gradient_uses_its_own_colour() {
        let own = Rgb::new(9, 8, 7);
        let writes = send_mode_with("Gradient", &COLORS, |settings| settings.colors = vec![own]);

        assert_eq!(
            writes,
            [
                [0x00, 0xC9, 0x06, 0x3C, 0x02, 0x08, 0x01, 0, 0],
                [0x00, 0xCD, 9, 8, 7, 0, 0, 0, 0],
                [0x00, 0xC9, 0x06, 0x3C, 0x02, 0x0A, 0x01, 0, 0],
                [0x00, 0xB6, 0, 0, 0, 0, 0, 0, 0],
                [0x00, 0xBE, 0, 0, 0, 0, 0, 0, 0xCC],
                [0x00, 0xC9, 0x06, 0x3C, 0x02, 0x00, 0x00, 0, 0],
                [0x00, 0xCD, 9, 8, 7, 0, 0, 0, 0],
                [0x00, 0xC9, 0x06, 0x3C, 0x02, 0x0A, 0x00, 0, 0],
                [0x00, 0xB6, 0, 0, 0, 0, 0, 0, 0],
            ]
        );
    }

    #[test]
    fn color_shift_and_radiate_ignore_the_zone() {
        let colors: Vec<Rgb> = (1..=3u8).map(|i| Rgb::new(i, 10 + i, 20 + i)).collect();
        let writes = send_mode_with("Color Shift", &COLORS, |settings| {
            settings.colors = colors.clone();
            settings.speed = 3;
        });

        // The whole sequence goes out once per zone
        assert_eq!(writes.len(), 14);
        assert_eq!(writes[..7], writes[7..]);
        assert_eq!(writes[0], [0x00, 0xBE, 0, 0, 0, 0, 0, 0, 0xCC]);
        // The mystery flag carries the colour count, the zone byte is 2
        assert_eq!(writes[1], [0x00, 0xC9, 0x07, 0x3C, 0x03, 0x03, 0x02, 0, 0]);
        assert_eq!(writes[2], [0x00, 0xB0, 0x07, 1, 11, 21, 2, 12, 22]);
        assert_eq!(writes[3], [0x00, 0xB1, 0x07, 3, 13, 23, 0, 0, 0]);
        assert_eq!(writes[4], [0x00, 0xB2, 0x07, 0, 0, 0, 0, 0, 0]);
        assert_eq!(writes[6][1], 0xB6);

        let writes = send_mode_with("Radiate", &COLORS, |_| {});
        assert_eq!(writes.len(), 14);
        assert_eq!(writes[1], [0x00, 0xC9, 0x09, 0x3C, 0x02, 0x02, 0x02, 0, 0]);
        assert_eq!(writes[2], [0x00, 0xB0, 0x09, 255, 0, 0, 255, 114, 0]);
        assert_eq!(writes[5], [0x00, 0xB3, 0x09, 255, 0, 255, 255, 128, 128]);
    }

    #[test]
    fn rainbow_modes_and_tricolor() {
        let writes = send_mode_with("Rainbow Wave", &COLORS, |settings| settings.speed = 5);
        assert_eq!(writes[0], [0x00, 0xC9, 0x08, 0x3C, 0x05, 0x02, 0x01, 0, 0]);
        assert_eq!(writes[1][1], 0xB6);
        assert_eq!(writes[3], [0x00, 0xC9, 0x08, 0x3C, 0x05, 0x02, 0x00, 0, 0]);

        // Rainbow Loop sends OpenRGB's zone number as the last byte: fan 0, top 1
        let writes = send_mode_with("Rainbow Loop", &COLORS, |_| {});
        assert_eq!(writes[0], [0x00, 0xC9, 0x0A, 0x3C, 0x02, 0x08, 0x00, 0, 0]);
        assert_eq!(writes[3], [0x00, 0xC9, 0x0A, 0x3C, 0x02, 0x00, 0x01, 0, 0]);

        let writes = send_mode_with("Tricolor", &COLORS, |settings| {
            settings.colors = vec![Rgb::new(1, 1, 1), Rgb::new(2, 2, 2), Rgb::new(3, 3, 3)];
        });
        assert_eq!(writes.len(), 13);
        assert_eq!(writes[0], [0x00, 0xC9, 0x0B, 0x3C, 0x02, 0x02, 0x01, 0, 0]);
        assert_eq!(writes[1], [0x00, 0xB0, 0x0B, 1, 1, 1, 2, 2, 2]);
        assert_eq!(writes[2], [0x00, 0xB1, 0x0B, 3, 3, 3, 0, 0, 0]);
        assert_eq!(writes[3], [0x00, 0xB2, 0x0B, 0, 0, 0, 0, 0, 0]);
        assert_eq!(writes[4], [0x00, 0xB3, 0x0B, 0, 0, 0, 0, 0, 0]);
        assert_eq!(writes[5][1], 0xB6);
        assert_eq!(writes[6][..2], [0x00, 0xBE]);
        assert_eq!(writes[7], [0x00, 0xC9, 0x0B, 0x3C, 0x02, 0x02, 0x00, 0, 0]);
    }

    #[test]
    fn invalid_mode_requests_write_nothing() {
        let mut device = device();
        let settings = device.modes()[0].settings(&ModeChoice::new("Custom"));

        assert!(device.set_mode(12, &settings, &COLORS).is_err());
        assert!(device.set_mode(0, &settings, &COLORS[..1]).is_err());
        assert!(device.set_zone_mode(0, 0, &settings, &COLORS[..1]).is_err());
        assert!(device.port.0.is_empty());
    }

    #[test]
    fn imports_an_openrgb_controller() {
        let controller = OpenRgbController {
            name: NAME.into(),
            vendor: VENDOR.into(),
            description: OPENRGB_DESCRIPTION.into(),
            location: "HID: /dev/hidraw5".into(),
            colors: vec![Rgb::new(5, 6, 7), Rgb::new(8, 9, 10)],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &[node()]).unwrap();
        assert_eq!(config.id, "hid:1044:7a42:usb-0000:0d:00.0-5");
        assert_eq!(config.colors.len(), 2);

        let mut elsewhere = controller.clone();
        elsewhere.location = "HID: /dev/hidraw9".into();
        assert!(import_with(&elsewhere, &[node()]).is_none());
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let mut fresh = device();
        fresh.set_colors(&COLORS).unwrap();

        // Every call sends the Custom mode of both zones, so any effect
        // (also the ones that ignore the zone) is replaced.
        for name in ["Breathing", "Color Shift", "Rainbow Loop", "Off"] {
            let mut effect_device = device();
            let index = mode_index(name);
            let settings = effect_device.modes()[index].settings(&ModeChoice::new(name));
            effect_device.set_mode(index, &settings, &COLORS).unwrap();
            let after_mode = effect_device.port.0.len();
            effect_device.set_colors(&COLORS).unwrap();
            assert_eq!(effect_device.port.0[after_mode..], fresh.port.0, "{name}");
        }
    }
}
