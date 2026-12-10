// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Trust GXT 114 and GXT 180 gaming mice.
//!
//! Ported from OpenRGB 1.1 `Controllers/TrustController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `TrustControllerDetect.cpp`, `TrustGXT114Controller` and
//! `TrustGXT180Controller` with their RGB controllers.
//!
//! Matching, as the two `REGISTER_HID_DETECTOR_IPU` registrations:
//!
//! | Device | Vendor | Product | Interface | Usage page | Usage |
//! |---|---|---|---|---|---|
//! | Trust GXT 114 | 0x145F | 0x026D | 1 | 0xFF00 | 1 |
//! | Trust GXT 180 | 0x145F | 0x0248 | 1 | 0xFFA0 | 1 |
//!
//! Both mice have one single-LED zone ("Mouse").
//!
//! Detection: the GXT 114 is only accepted when a feature report 0x04
//! (154 bytes) can be read from the node (OpenRGB `Test()`, filters out the
//! interfaces that do not answer). That is a read. The GXT 180 is accepted
//! without a request. Detection is identical in a dry run.
//!
//! Protocol: both mice take one feature report per update and have no
//! separate "direct" mode, so `set_colors` shows the colour in the Static
//! mode at full brightness (the mode OpenRGB's per-LED path uses).
//!
//! - GXT 114: report id 0x04, 154 bytes, mode byte 93 (Static 0x28),
//!   brightness byte 96 (0xA2), colour R, G, B at bytes 103-105 and a block
//!   of constant bytes.
//! - GXT 180: report id 0x03, 64 bytes, header `06 BB AA 2A 00 0A`, colour
//!   R, G, B at bytes 8-10, mode byte 11 (Static 0x01), brightness byte 13
//!   (0-5, here 5) and speed byte 14 (0).
//!
//! Persistence: neither mouse has a volatile colour mode in this protocol
//! (OpenRGB marks all its modes `MODE_FLAG_AUTOMATIC_SAVE`), so the colour
//! shown is also the colour the mouse keeps after power-up. There is no
//! "save" request to leave out; the Static report is the only way to set a
//! colour.
//!
//! Lighting modes (`Device::modes`, `Device::set_mode`), as OpenRGB's
//! `RGBController_TrustGXT114` and `RGBController_TrustGXT180`; both send the
//! same single feature report as `set_colors`, with the mode's values:
//!
//! - GXT 114: Static (mode colour, brightness 0x12-0xA2), Breathing and Blink
//!   (mode colour, speed 0x12-0x62; the report carries the brightness byte
//!   only in Static, the speed in the others).
//! - GXT 180: Static (per-LED colour, brightness 0-5), Breathing (per-LED
//!   colour, speed 0x0A slowest to 0x00 fastest, brightness), ColorShift
//!   (random colours, speed, brightness) and Off. The report always carries
//!   the colour of the first LED, except in Off.
//!
//! Every mode keeps OpenRGB's `MODE_FLAG_AUTOMATIC_SAVE`: the mouse stores
//! each report in its own memory, and front ends warn about it.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "trust";
const VENDOR: &str = "Trust";
const TRUST_VID: u16 = 0x145F;
const ZONE_NAME: &str = "Mouse";

/// GXT 114 report size and id.
pub const GXT114_REPORT_SIZE: usize = 154;
pub const GXT114_REPORT_ID: u8 = 0x04;
/// GXT 114 mode codes.
pub const GXT114_MODE_STATIC: u8 = 0x28;
pub const GXT114_MODE_BREATHING: u8 = 0x22;
pub const GXT114_MODE_BLINK: u8 = 0x42;
/// GXT 114 brightness range; Static uses the maximum.
pub const GXT114_BRIGHTNESS_MIN: u8 = 0x12;
pub const GXT114_BRIGHTNESS_MAX: u8 = 0xA2;
/// GXT 114 speed range (Breathing, Blink).
pub const GXT114_SPEED_MIN: u8 = 0x12;
pub const GXT114_SPEED_MAX: u8 = 0x62;

/// GXT 180 report size and id.
pub const GXT180_REPORT_SIZE: usize = 64;
pub const GXT180_REPORT_ID: u8 = 0x03;
/// GXT 180 mode codes.
pub const GXT180_MODE_STATIC: u8 = 0x01;
pub const GXT180_MODE_BREATHING: u8 = 0x02;
pub const GXT180_MODE_COLORSHIFT: u8 = 0x03;
pub const GXT180_MODE_OFF: u8 = 0x04;
/// GXT 180 brightness range; Static uses the maximum.
pub const GXT180_BRIGHTNESS_MIN: u8 = 0x00;
pub const GXT180_BRIGHTNESS_MAX: u8 = 0x05;
/// GXT 180 speed range (slowest 0x0A, fastest 0x00); Static sends 0.
pub const GXT180_SPEED_SLOWEST: u8 = 0x0A;
pub const GXT180_SPEED_FASTEST: u8 = 0x00;

/// Bytes of the GXT 114 report that are always 0xFF.
const GXT114_FF_BYTES: [usize; 21] = [
    101, 108, 109, 113, 114, 115, 117, 118, 119, 124, 127, 128, 131, 134, 135, 138, 139, 141, 142,
    143, 144,
];

/// Builds the GXT 114 feature report (OpenRGB `TrustGXT114Controller::SetMode`).
/// `speed_or_brightness` is the brightness in Static mode, else the speed.
pub fn gxt114_report(color: Rgb, mode: u8, speed_or_brightness: u8) -> [u8; GXT114_REPORT_SIZE] {
    let mut report = [0u8; GXT114_REPORT_SIZE];

    report[0] = GXT114_REPORT_ID;
    report[93] = mode;
    // Frequency and times: extra parameters, left at zero
    report[94] = 0x00;
    report[95] = 0x00;
    report[96] = speed_or_brightness;
    report[103] = color.r;
    report[104] = color.g;
    report[105] = color.b;

    report[79..=89].fill(0x80);

    for index in GXT114_FF_BYTES {
        report[index] = 0xFF;
    }

    report[8] = 0x4C;
    report[71] = 0x11;
    report[72] = 0xB0;
    report[74] = 0x89;
    report[75] = 0x0E;
    report[76] = 0x9D;
    report[77] = 0xA7;
    report[78] = 0xB7;
    report[148..=153].copy_from_slice(b"X01010");

    report
}

/// Builds the GXT 180 feature report (OpenRGB `TrustGXT180Controller::SetMode`).
/// The colour is left out in the Off mode.
pub fn gxt180_report(color: Rgb, mode: u8, brightness: u8, speed: u8) -> [u8; GXT180_REPORT_SIZE] {
    let mut report = [0u8; GXT180_REPORT_SIZE];

    report[0] = GXT180_REPORT_ID;
    report[1] = 0x06;
    report[2] = 0xBB;
    report[3] = 0xAA;
    report[4] = 0x2A;
    report[6] = 0x0A;

    if mode != GXT180_MODE_OFF {
        report[8] = color.r;
        report[9] = color.g;
        report[10] = color.b;
    }

    report[11] = mode;
    report[13] = brightness;
    report[14] = speed;

    report
}

/// The mode list of OpenRGB's `RGBController_TrustGXT114` /
/// `RGBController_TrustGXT180` constructors.
fn trust_modes(model: Model) -> Vec<ModeInfo> {
    let save = ModeFlags::AUTOMATIC_SAVE;

    match model {
        Model::Gxt114 => {
            let speed = (
                u32::from(GXT114_SPEED_MIN),
                u32::from(GXT114_SPEED_MAX),
                u32::from(GXT114_SPEED_MIN),
            );

            vec![
                ModeInfo::new("Static", u32::from(GXT114_MODE_STATIC))
                    .with_mode_colors(1, 1, &[Rgb::BLACK])
                    .with_brightness(
                        u32::from(GXT114_BRIGHTNESS_MIN),
                        u32::from(GXT114_BRIGHTNESS_MAX),
                        u32::from(GXT114_BRIGHTNESS_MAX),
                    )
                    .with_flags(save),
                ModeInfo::new("Breathing", u32::from(GXT114_MODE_BREATHING))
                    .with_mode_colors(1, 1, &[Rgb::BLACK])
                    .with_speed(speed.0, speed.1, speed.2)
                    .with_flags(save),
                ModeInfo::new("Blink", u32::from(GXT114_MODE_BLINK))
                    .with_mode_colors(1, 1, &[Rgb::BLACK])
                    .with_speed(speed.0, speed.1, speed.2)
                    .with_flags(save),
            ]
        }
        Model::Gxt180 => {
            let speed = (
                u32::from(GXT180_SPEED_SLOWEST),
                u32::from(GXT180_SPEED_FASTEST),
                u32::from(GXT180_SPEED_SLOWEST),
            );
            let brightness = (
                u32::from(GXT180_BRIGHTNESS_MIN),
                u32::from(GXT180_BRIGHTNESS_MAX),
                u32::from(GXT180_BRIGHTNESS_MAX),
            );

            vec![
                ModeInfo::new("Static", u32::from(GXT180_MODE_STATIC))
                    .with_per_led_colors()
                    .with_brightness(brightness.0, brightness.1, brightness.2)
                    .with_flags(save),
                ModeInfo::new("Breathing", u32::from(GXT180_MODE_BREATHING))
                    .with_per_led_colors()
                    .with_speed(speed.0, speed.1, speed.2)
                    .with_brightness(brightness.0, brightness.1, brightness.2)
                    .with_flags(save),
                ModeInfo::new("ColorShift", u32::from(GXT180_MODE_COLORSHIFT))
                    .with_random_colors()
                    .with_speed(speed.0, speed.1, speed.2)
                    .with_brightness(brightness.0, brightness.1, brightness.2)
                    .with_flags(save),
                ModeInfo::new("Off", u32::from(GXT180_MODE_OFF)).with_flags(save),
            ]
        }
    }
}

/// The feature report OpenRGB's `DeviceUpdateMode` sends for `mode`:
/// the GXT 114 uses the mode's own colour and sends the brightness in Static
/// and the speed in the other modes; the GXT 180 uses the first LED colour.
fn mode_report(model: Model, mode: &ModeInfo, settings: &ModeSettings, colors: &[Rgb]) -> Vec<u8> {
    match model {
        Model::Gxt114 => {
            let value = mode.value as u8;
            let color = settings.colors.first().copied().unwrap_or(Rgb::BLACK);
            let speed_or_brightness = if value == GXT114_MODE_STATIC {
                settings.brightness
            } else {
                settings.speed
            };

            gxt114_report(color, value, speed_or_brightness as u8).to_vec()
        }
        Model::Gxt180 => {
            let color = colors.first().copied().unwrap_or(Rgb::BLACK);

            gxt180_report(
                color,
                mode.value as u8,
                settings.brightness as u8,
                settings.speed as u8,
            )
            .to_vec()
        }
    }
}

/// The feature report `set_colors` sends: the first colour in the Static
/// mode at full brightness. Every report carries its mode, so it replaces
/// whatever effect the mouse was running (and, like every report, is kept
/// by the mouse).
fn colors_report(model: Model, colors: &[Rgb]) -> Vec<u8> {
    let color = colors.first().copied().unwrap_or(Rgb::BLACK);

    match model {
        Model::Gxt114 => gxt114_report(color, GXT114_MODE_STATIC, GXT114_BRIGHTNESS_MAX).to_vec(),
        Model::Gxt180 => gxt180_report(
            color,
            GXT180_MODE_STATIC,
            GXT180_BRIGHTNESS_MAX,
            GXT180_SPEED_FASTEST,
        )
        .to_vec(),
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Model {
    Gxt114,
    Gxt180,
}

/// One OpenRGB registration.
struct Variant {
    model: Model,
    name: &'static str,
    /// OpenRGB controller description, for the profile import.
    description: &'static str,
    product_id: u16,
    interface: u8,
    usage_page: u16,
}

const VARIANTS: [Variant; 2] = [
    Variant {
        model: Model::Gxt114,
        name: "Trust GXT 114",
        description: "Trust GXT 114 Device",
        product_id: 0x026D,
        interface: 1,
        usage_page: 0xFF00,
    },
    Variant {
        model: Model::Gxt180,
        name: "Trust GXT 180",
        description: "Trust GXT 180 Device",
        product_id: 0x0248,
        interface: 1,
        usage_page: 0xFFA0,
    },
];

fn variant_of(node: &HidDeviceInfo) -> Option<&'static Variant> {
    VARIANTS.iter().find(|variant| {
        node.matches(TRUST_VID, variant.product_id)
            && node.interface_number == Some(variant.interface)
            && node.has_usage(variant.usage_page, 1)
    })
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Trust)]
}

struct Trust;

impl Driver for Trust {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static Variant)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|node| variant_of(node).map(|variant| (node.clone(), variant)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, variant) in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let mut io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            // OpenRGB Test(): a feature report that is read back filters
            // out the nodes that do not belong to the lighting interface
            if variant.model == Model::Gxt114 && !gxt114_test(&mut io) {
                ctx.log(format!("{path}: no answer to the feature report 0x04"));
                continue;
            }

            ctx.log(format!("{path}: {}", variant.name));
            devices.push(Box::new(TrustMouse {
                info: build_info(&node, variant),
                model: variant.model,
                io,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// OpenRGB `TrustGXT114Controller::Test()`: a feature report read of report
/// id 0x04 that returns data.
fn gxt114_test(io: &mut HidDevice) -> bool {
    let mut buffer = [0u8; GXT114_REPORT_SIZE];
    buffer[0] = GXT114_REPORT_ID;
    matches!(io.get_feature_report(&mut buffer), Ok(length) if length > 0)
}

fn build_info(node: &HidDeviceInfo, variant: &Variant) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: variant.name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Mouse,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed(ZONE_NAME, 1)],
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    let variant = VARIANTS
        .iter()
        .find(|variant| variant.description == controller.description)?;
    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && variant_of(node).is_some())?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), variant.name, colors))
}

struct TrustMouse {
    info: DeviceInfo,
    model: Model,
    io: HidDevice,
}

impl TrustMouse {
    fn send_feature(&mut self, report: &[u8]) -> Result<(), Error> {
        self.io
            .send_feature_report(report)
            .map_err(|err| Error::io("sending the feature report", err))?;
        Ok(())
    }
}

impl Device for TrustMouse {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.send_feature(&colors_report(self.model, colors))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        trust_modes(self.model)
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
        let report = mode_report(self.model, mode, settings, colors);

        self.send_feature(&report)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode, Direction, ModeChoice};
    use std::path::PathBuf;

    fn node(product_id: u16, interface: Option<u8>, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: TRUST_VID,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-4/input1".into(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn matching_follows_the_registrations() {
        let gxt114 = node(0x026D, Some(1), 0xFF00, 1);
        let gxt180 = node(0x0248, Some(1), 0xFFA0, 1);

        assert_eq!(variant_of(&gxt114).unwrap().model, Model::Gxt114);
        assert_eq!(variant_of(&gxt180).unwrap().model, Model::Gxt180);

        // Wrong interface, usage page or usage
        assert!(variant_of(&node(0x026D, Some(0), 0xFF00, 1)).is_none());
        assert!(variant_of(&node(0x026D, Some(1), 0xFFA0, 1)).is_none());
        assert!(variant_of(&node(0x0248, Some(1), 0xFFA0, 2)).is_none());
        assert!(variant_of(&node(0x0248, None, 0xFFA0, 1)).is_none());
        assert!(variant_of(&node(0x1234, Some(1), 0xFF00, 1)).is_none());
    }

    #[test]
    fn gxt114_static_report() {
        let report = gxt114_report(Rgb::new(0x12, 0x34, 0x56), GXT114_MODE_STATIC, 0xA2);

        assert_eq!(report.len(), 154);
        assert_eq!(report[0], 0x04);
        assert_eq!(report[93], 0x28);
        assert_eq!(report[94], 0);
        assert_eq!(report[95], 0);
        assert_eq!(report[96], 0xA2);
        assert_eq!(&report[103..106], &[0x12, 0x34, 0x56]);

        assert!(report[79..=89].iter().all(|&byte| byte == 0x80));
        for index in GXT114_FF_BYTES {
            assert_eq!(report[index], 0xFF, "byte {index}");
        }
        assert_eq!(report[8], 0x4C);
        assert_eq!(&report[71..=72], &[0x11, 0xB0]);
        assert_eq!(&report[74..=78], &[0x89, 0x0E, 0x9D, 0xA7, 0xB7]);
        assert_eq!(&report[148..=153], b"X01010");

        // Everything else stays zero
        let known: Vec<usize> = [0, 8, 71, 72, 93, 96, 103, 104, 105]
            .into_iter()
            .chain(74..=78)
            .chain(79..=89)
            .chain(GXT114_FF_BYTES)
            .chain(148..=153)
            .collect();
        for (index, byte) in report.iter().enumerate() {
            if !known.contains(&index) {
                assert_eq!(*byte, 0, "byte {index}");
            }
        }
    }

    #[test]
    fn gxt114_effect_uses_the_speed_byte() {
        let report = gxt114_report(Rgb::WHITE, GXT114_MODE_BREATHING, GXT114_SPEED_MAX);
        assert_eq!(report[93], 0x22);
        assert_eq!(report[96], 0x62);
    }

    #[test]
    fn gxt180_reports() {
        let report = gxt180_report(Rgb::new(1, 2, 3), GXT180_MODE_STATIC, 5, 0);

        assert_eq!(report.len(), 64);
        assert_eq!(&report[..7], &[0x03, 0x06, 0xBB, 0xAA, 0x2A, 0x00, 0x0A]);
        assert_eq!(&report[8..11], &[1, 2, 3]);
        assert_eq!(report[11], 0x01);
        assert_eq!(report[13], 5);
        assert_eq!(report[14], 0);
        assert!(report[15..].iter().all(|&byte| byte == 0));

        // The colour is not sent in the Off mode
        let off = gxt180_report(Rgb::new(1, 2, 3), GXT180_MODE_OFF, 0, 0);
        assert_eq!(&off[8..11], &[0, 0, 0]);
        assert_eq!(off[11], 0x04);
    }

    #[test]
    fn info_and_import() {
        let node = node(0x0248, Some(1), 0xFFA0, 1);
        let info = build_info(&node, &VARIANTS[1]);

        assert_eq!(info.name, "Trust GXT 180");
        assert_eq!(info.kind, DeviceKind::Mouse);
        assert_eq!(info.id, "hid:145f:0248:usb-0000:0d:00.0-4");
        assert_eq!(info.led_count(), 1);

        let controller = OpenRgbController {
            name: "Trust GXT 180".into(),
            description: "Trust GXT 180 Device".into(),
            location: "HID: /dev/hidraw3".into(),
            colors: vec![Rgb::new(9, 8, 7)],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &[node]).unwrap();

        assert_eq!(config.id, "hid:145f:0248:usb-0000:0d:00.0-4");
        assert_eq!(config.colors, vec![Rgb::new(9, 8, 7)]);
        assert!(import_with(&controller, &[]).is_none());
    }

    fn settings_of(mode: &ModeInfo, choice: ModeChoice) -> ModeSettings {
        mode.settings(&choice)
    }

    #[test]
    fn mode_lists_are_consistent() {
        for model in [Model::Gxt114, Model::Gxt180] {
            assert!(check_modes(&trust_modes(model)).is_empty());
        }
    }

    #[test]
    fn gxt114_modes_follow_openrgb() {
        let modes = trust_modes(Model::Gxt114);
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert_eq!(names, ["Static", "Breathing", "Blink"]);
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0x28, 0x22, 0x42]
        );
        assert!(modes.iter().all(ModeInfo::saves_automatically));
        assert_eq!(
            modes[0].flags,
            ModeFlags::MODE_SPECIFIC_COLOR | ModeFlags::BRIGHTNESS | ModeFlags::AUTOMATIC_SAVE
        );
        assert_eq!(modes[0].defaults.brightness, 0xA2);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(modes[0].defaults.colors, vec![Rgb::BLACK]);
        assert_eq!((modes[0].colors_min, modes[0].colors_max), (1, 1));
        assert_eq!(
            modes[1].flags,
            ModeFlags::MODE_SPECIFIC_COLOR | ModeFlags::SPEED | ModeFlags::AUTOMATIC_SAVE
        );
        assert_eq!((modes[1].speed_min, modes[1].speed_max), (0x12, 0x62));
        assert_eq!(modes[1].defaults.speed, 0x12);
    }

    #[test]
    fn gxt114_static_sends_the_mode_colour_and_brightness() {
        let modes = trust_modes(Model::Gxt114);
        let settings = settings_of(
            &modes[0],
            ModeChoice {
                brightness: Some(0x40),
                colors: Some(vec![Rgb::new(1, 2, 3)]),
                ..ModeChoice::new("Static")
            },
        );
        let report = mode_report(Model::Gxt114, &modes[0], &settings, &[Rgb::WHITE]);

        assert_eq!(
            report,
            gxt114_report(Rgb::new(1, 2, 3), 0x28, 0x40).to_vec()
        );
        assert_eq!(report[93], 0x28);
        assert_eq!(report[96], 0x40);
        assert_eq!(&report[103..106], &[1, 2, 3]);
    }

    #[test]
    fn gxt114_effects_send_the_speed() {
        let modes = trust_modes(Model::Gxt114);

        for (index, value) in [(1, 0x22), (2, 0x42)] {
            let settings = settings_of(
                &modes[index],
                ModeChoice {
                    speed: Some(0x50),
                    colors: Some(vec![Rgb::new(9, 8, 7)]),
                    ..ModeChoice::new(&modes[index].name)
                },
            );
            let report = mode_report(Model::Gxt114, &modes[index], &settings, &[]);

            assert_eq!(report[93], value);
            assert_eq!(report[96], 0x50);
            assert_eq!(&report[103..106], &[9, 8, 7]);
        }
    }

    #[test]
    fn gxt180_modes_follow_openrgb() {
        let modes = trust_modes(Model::Gxt180);
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert_eq!(names, ["Static", "Breathing", "ColorShift", "Off"]);
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [1, 2, 3, 4]
        );
        assert!(modes.iter().all(ModeInfo::saves_automatically));
        assert_eq!(
            modes[0].flags,
            ModeFlags::PER_LED_COLOR | ModeFlags::BRIGHTNESS | ModeFlags::AUTOMATIC_SAVE
        );
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!((modes[1].speed_min, modes[1].speed_max), (0x0A, 0x00));
        assert_eq!(modes[1].defaults.speed, 0x0A);
        assert_eq!(modes[1].defaults.brightness, 5);
        assert_eq!(modes[2].defaults.color_mode, ColorMode::Random);
        assert_eq!(modes[3].flags, ModeFlags::AUTOMATIC_SAVE);
        assert_eq!(modes[3].defaults.color_mode, ColorMode::None);
        assert_eq!(modes[3].defaults.direction, Direction::Left);
    }

    #[test]
    fn gxt180_mode_reports() {
        let modes = trust_modes(Model::Gxt180);
        let colors = [Rgb::new(4, 5, 6)];

        // Static: brightness from the settings, speed stays 0
        let settings = settings_of(
            &modes[0],
            ModeChoice {
                brightness: Some(3),
                ..ModeChoice::new("Static")
            },
        );
        let report = mode_report(Model::Gxt180, &modes[0], &settings, &colors);
        assert_eq!(report, gxt180_report(colors[0], 1, 3, 0).to_vec());
        assert_eq!(&report[8..11], &[4, 5, 6]);
        assert_eq!(report[13], 3);
        assert_eq!(report[14], 0);

        // Breathing: speed and brightness
        let settings = settings_of(
            &modes[1],
            ModeChoice {
                speed: Some(2),
                brightness: Some(4),
                ..ModeChoice::new("Breathing")
            },
        );
        let report = mode_report(Model::Gxt180, &modes[1], &settings, &colors);
        assert_eq!(report[11], 2);
        assert_eq!(report[13], 4);
        assert_eq!(report[14], 2);

        // ColorShift keeps the first LED colour in the report
        let settings = settings_of(&modes[2], ModeChoice::new("ColorShift"));
        let report = mode_report(Model::Gxt180, &modes[2], &settings, &colors);
        assert_eq!(report[11], 3);
        assert_eq!(&report[8..11], &[4, 5, 6]);
        assert_eq!(report[13], 5);
        assert_eq!(report[14], 0x0A);

        // Off: no colour, brightness and speed zero
        let settings = settings_of(&modes[3], ModeChoice::new("Off"));
        let report = mode_report(Model::Gxt180, &modes[3], &settings, &colors);
        assert_eq!(report, gxt180_report(colors[0], 4, 0, 0).to_vec());
        assert_eq!(&report[8..11], &[0, 0, 0]);
        assert_eq!(report[11], 4);
        assert_eq!(report[13], 0);
        assert_eq!(report[14], 0);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // Every report carries its mode byte, so set_colors (the Static mode
        // at full brightness) replaces any effect, and Static through
        // set_mode with its default settings is the same report
        let color = Rgb::new(4, 5, 6);

        for model in [Model::Gxt114, Model::Gxt180] {
            let modes = trust_modes(model);
            let plain = colors_report(model, &[color]);
            let static_settings = ModeSettings {
                colors: vec![color],
                ..modes[0].settings(&ModeChoice::new("Static"))
            };

            let mode_byte = if model == Model::Gxt114 { 93 } else { 11 };

            assert_eq!(plain[mode_byte], modes[0].value as u8);
            assert_eq!(
                mode_report(model, &modes[0], &static_settings, &[color]),
                plain
            );

            for mode in modes.iter().skip(1) {
                let settings = ModeSettings {
                    colors: vec![color],
                    ..mode.settings(&ModeChoice::new(&mode.name))
                };
                let effect = mode_report(model, mode, &settings, &[color]);

                assert_ne!(effect, plain, "{}", mode.name);
            }
        }

        assert_eq!(colors_report(Model::Gxt114, &[]).len(), GXT114_REPORT_SIZE);
        assert_eq!(colors_report(Model::Gxt180, &[]).len(), GXT180_REPORT_SIZE);
    }
}
