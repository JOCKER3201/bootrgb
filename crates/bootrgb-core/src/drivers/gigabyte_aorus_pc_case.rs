// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Gigabyte AORUS PC cases with a Holtek lighting controller (AORUS C300
//! GLASS, VID 0x1044 PID 0x7A30): one RGB zone for the whole case.
//!
//! Ported from OpenRGB 1.1 `Controllers/GigabyteAorusPCCaseController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Matching, as OpenRGB's
//! `REGISTER_HID_DETECTOR_IPU("Gigabyte AORUS C300 GLASS", 0x1044, 0x7A30,
//! interface 0, usage page 0xFF01, usage 0x01)`: one device per matching
//! hidraw node. Detection opens the node and sends nothing (OpenRGB sends
//! nothing either).
//!
//! # Writing colours
//!
//! The controller has no direct mode. OpenRGB's `Custom` mode (a fixed
//! colour) is used, as three 9-byte feature reports (report id 0):
//!
//! 1. `00 01 C8 R G B 08 01 00` the colour,
//! 2. `00 01 C9 01 <brightness> <speed> 01 08 00` mode `Custom` (1), OpenRGB's
//!    maximum brightness 9 and normal speed 9,
//! 3. `00 01 B6 00 00 00 00 00 00` the "ok" that applies the settings.
//!
//! Black uses OpenRGB's `Off` mode: colour `00 00 00`, then mode `Custom`
//! with slowest speed 10 and brightness 10.
//!
//! OpenRGB marks every mode of this controller as automatically saved: the
//! firmware keeps the last mode and colour over a power cycle, and there is
//! no way to show a colour without it. This is the one place where the
//! "never persist" rule of the driver contract cannot be kept; bootrgb sends
//! no explicit save command (the protocol has none), only the three reports
//! above when colours are set.
//!
//! # Lighting modes
//!
//! `modes()` lists OpenRGB's six modes (Custom, Off, Breathing, Spectrum
//! Cycle, Flashing, Double Flashing), all with `AUTOMATIC_SAVE`: the
//! firmware stores whatever `set_mode` sends. `set_mode` sends what
//! `SetMode()` of the controller sends (colour report, mode report, "ok").
//! The controller has no direct mode, so there is no "Direct" entry; Custom
//! is the static colour. Flashing and Double Flashing send OpenRGB's
//! `brightness * 10` as the brightness byte, as OpenRGB does.

use std::path::PathBuf;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "gigabyte_aorus_pc_case";
const DEVICE_NAME: &str = "Gigabyte AORUS C300 GLASS";
const VENDOR: &str = "Gigabyte";

const VENDOR_ID: u16 = 0x1044;
const PRODUCT_ID: u16 = 0x7A30;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0xFF01;
const USAGE: u16 = 0x01;

const MODE_OFF: u8 = 0x00;
const MODE_CUSTOM: u8 = 0x01;
const MODE_BREATHING: u8 = 0x02;
const MODE_SPECTRUM_CYCLE: u8 = 0x03;
const MODE_FLASHING: u8 = 0x04;
const MODE_DOUBLE_FLASHING: u8 = 0x05;
const SPEED_SLOWEST: u8 = 0x0A;
const SPEED_NORMAL: u8 = 0x09;
const SPEED_FASTEST: u8 = 0x06;
const BRIGHTNESS_MIN: u8 = 0x00;
const BRIGHTNESS_MAX: u8 = 0x09;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GigabyteAorusPcCase)]
}

/// OpenRGB `SendColor`.
fn color_report(color: Rgb) -> [u8; 9] {
    [
        0x00, 0x01, 0xC8, color.r, color.g, color.b, 0x08, 0x01, 0x00,
    ]
}

/// OpenRGB `SendMode`.
fn mode_report(mode: u8, speed: u8, brightness: u8) -> [u8; 9] {
    [0x00, 0x01, 0xC9, mode, brightness, speed, 0x01, 0x08, 0x00]
}

/// OpenRGB `SendOk`.
fn ok_report() -> [u8; 9] {
    [0x00, 0x01, 0xB6, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
}

/// The feature reports that show `color` (OpenRGB `SetMode` for `Custom`
/// at full brightness, or for `Off` when the colour is black).
fn reports(color: Rgb) -> [[u8; 9]; 3] {
    if color == Rgb::BLACK {
        [
            color_report(Rgb::BLACK),
            mode_report(MODE_CUSTOM, SPEED_SLOWEST, BRIGHTNESS_MAX + 1),
            ok_report(),
        ]
    } else {
        [
            color_report(color),
            mode_report(MODE_CUSTOM, SPEED_NORMAL, BRIGHTNESS_MAX),
            ok_report(),
        ]
    }
}

/// The modes of the case controller, in OpenRGB's order.
fn case_modes() -> Vec<ModeInfo> {
    let colored = |name: &str, value: u8| {
        ModeInfo::new(name, u32::from(value))
            .with_mode_colors(1, 1, &[Rgb::BLACK])
            .with_flags(ModeFlags::AUTOMATIC_SAVE)
    };
    let speed = |mode: ModeInfo| {
        mode.with_speed(
            u32::from(SPEED_SLOWEST),
            u32::from(SPEED_FASTEST),
            u32::from(SPEED_NORMAL),
        )
    };
    let brightness = |mode: ModeInfo| {
        mode.with_brightness(
            u32::from(BRIGHTNESS_MIN),
            u32::from(BRIGHTNESS_MAX),
            u32::from(BRIGHTNESS_MAX),
        )
    };

    vec![
        brightness(colored("Custom", MODE_CUSTOM)),
        ModeInfo::new("Off", u32::from(MODE_OFF)).with_flags(ModeFlags::AUTOMATIC_SAVE),
        speed(colored("Breathing", MODE_BREATHING)),
        speed(ModeInfo::new(
            "Spectrum Cycle",
            u32::from(MODE_SPECTRUM_CYCLE),
        ))
        .with_flags(ModeFlags::AUTOMATIC_SAVE),
        brightness(speed(colored("Flashing", MODE_FLASHING))),
        brightness(speed(colored("Double Flashing", MODE_DOUBLE_FLASHING))),
    ]
}

/// The feature reports of OpenRGB `SetMode` for `mode` with `settings`,
/// each followed by the "ok" report.
fn mode_reports(mode: &ModeInfo, settings: &ModeSettings) -> Vec<[u8; 9]> {
    let color = if mode.has_mode_colors() {
        settings.colors.first().copied().unwrap_or(Rgb::BLACK)
    } else {
        Rgb::BLACK
    };
    let speed = settings.speed as u8;
    let brightness = settings.brightness as u8;

    let (color_report, mode_report) = match mode.value as u8 {
        MODE_CUSTOM => (
            color_report(color),
            mode_report(MODE_CUSTOM, SPEED_NORMAL, brightness),
        ),
        MODE_OFF => (
            color_report(Rgb::BLACK),
            mode_report(MODE_CUSTOM, SPEED_SLOWEST, BRIGHTNESS_MAX + 1),
        ),
        MODE_BREATHING => (
            color_report(color),
            mode_report(MODE_BREATHING, speed, BRIGHTNESS_MAX),
        ),
        MODE_SPECTRUM_CYCLE => (
            color_report(Rgb::new(0xFF, 0x00, 0x00)),
            mode_report(MODE_SPECTRUM_CYCLE, speed, BRIGHTNESS_MAX),
        ),
        value => (
            color_report(color),
            mode_report(value, speed, brightness.wrapping_mul(0x0A)),
        ),
    };

    vec![color_report, mode_report, ok_report()]
}

fn is_candidate(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

struct GigabyteAorusPcCase;

impl Driver for GigabyteAorusPcCase {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_candidate(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut taken: Vec<String> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            let base_id = node.stable_id();
            let count = taken.iter().filter(|id| **id == base_id).count();
            taken.push(base_id.clone());
            let id = if count == 0 {
                base_id
            } else {
                format!("{base_id}#{}", count + 1)
            };

            ctx.log(format!("{DEVICE_NAME} on {path}"));
            devices.push(Box::new(CaseDevice {
                info: build_info(&node, id),
                io,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn build_info(node: &HidDeviceInfo, id: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Other,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Case", 1)],
    }
}

/// The colour an OpenRGB profile shows: the `Custom` mode's colour, or
/// black for `Off`. The other modes are effects without a static
/// equivalent.
fn import_color(controller: &OpenRgbController) -> Option<Rgb> {
    match controller.active_mode_name()? {
        "Off" => Some(Rgb::BLACK),
        "Custom" => controller
            .modes
            .get(controller.active_mode?)?
            .colors
            .first()
            .copied(),
        _ => None,
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.name != DEVICE_NAME {
        return None;
    }

    let path = PathBuf::from(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path == path && is_candidate(node))?;
    let color = import_color(controller)?;

    Some(DeviceConfig::new(
        node.stable_id(),
        DEVICE_NAME,
        vec![color],
    ))
}

struct CaseDevice {
    info: DeviceInfo,
    io: HidDevice,
}

impl Device for CaseDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);

        for report in reports(color) {
            self.io
                .send_feature_report(&report)
                .map_err(|err| Error::io(format!("writing to {}", self.info.location), err))?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        case_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = case_modes()
            .get(index)
            .cloned()
            .ok_or_else(|| Error::unsupported("no such mode"))?;

        for report in mode_reports(&mode, settings) {
            self.io
                .send_feature_report(&report)
                .map_err(|err| Error::io(format!("writing to {}", self.info.location), err))?;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::check_modes;
    use crate::openrgb::OpenRgbMode;

    fn node(interface: Option<u8>, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: String::new(),
            name: "Holtek".into(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.3-2/input0".into(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn custom_colour_reports() {
        let [color, mode, ok] = reports(Rgb::new(1, 2, 3));

        assert_eq!(color, [0x00, 0x01, 0xC8, 1, 2, 3, 0x08, 0x01, 0x00]);
        // mode, brightness 9, speed 9
        assert_eq!(mode, [0x00, 0x01, 0xC9, 0x01, 0x09, 0x09, 0x01, 0x08, 0x00]);
        assert_eq!(ok, [0x00, 0x01, 0xB6, 0, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn black_is_openrgb_off() {
        let [color, mode, ok] = reports(Rgb::BLACK);

        assert_eq!(color, [0x00, 0x01, 0xC8, 0, 0, 0, 0x08, 0x01, 0x00]);
        // Custom mode, brightness 10, slowest speed 10
        assert_eq!(mode, [0x00, 0x01, 0xC9, 0x01, 0x0A, 0x0A, 0x01, 0x08, 0x00]);
        assert_eq!(ok[2], 0xB6);
    }

    #[test]
    fn matches_openrgb_registration() {
        assert!(is_candidate(&node(Some(0), &[(0xFF01, 1)])));
        assert!(!is_candidate(&node(Some(1), &[(0xFF01, 1)])));
        assert!(!is_candidate(&node(Some(0), &[(0xFF00, 1)])));
        assert!(!is_candidate(&node(Some(0), &[(0xFF01, 2)])));
    }

    fn profile_controller(mode: &str, color: Option<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: DEVICE_NAME.into(),
            vendor: VENDOR.into(),
            location: "HID: /dev/hidraw5".into(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: mode.into(),
                colors: color.into_iter().collect(),
            }],
            colors: vec![Rgb::BLACK],
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_custom_and_off() {
        let nodes = [node(Some(0), &[(0xFF01, 1)])];
        let green = Rgb::new(0, 255, 0);

        let config = import_with(&profile_controller("Custom", Some(green)), &nodes).unwrap();
        assert_eq!(config.colors, vec![green]);
        assert!(config.id.starts_with("hid:1044:7a30:"));

        let off = import_with(&profile_controller("Off", None), &nodes).unwrap();
        assert_eq!(off.colors, vec![Rgb::BLACK]);

        assert!(import_with(&profile_controller("Breathing", Some(green)), &nodes).is_none());
        assert!(import_with(&profile_controller("Custom", Some(green)), &[]).is_none());
    }

    fn mode_named(name: &str) -> ModeInfo {
        let modes = case_modes();
        let index = crate::mode::find_mode(&modes, name).unwrap();
        modes[index].clone()
    }

    #[test]
    fn mode_list_is_consistent() {
        let modes = case_modes();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Custom",
                "Off",
                "Breathing",
                "Spectrum Cycle",
                "Flashing",
                "Double Flashing"
            ]
        );
        assert!(modes.iter().all(|mode| mode.saves_automatically()));
    }

    #[test]
    fn custom_mode_reports() {
        let mode = mode_named("Custom");
        let mut settings = mode.defaults.clone();
        settings.colors = vec![Rgb::new(1, 2, 3)];
        settings.brightness = 5;
        let reports = mode_reports(&mode, &settings);

        assert_eq!(reports[0], [0x00, 0x01, 0xC8, 1, 2, 3, 0x08, 0x01, 0x00]);
        // mode 1, brightness 5, normal speed 9
        assert_eq!(
            reports[1],
            [0x00, 0x01, 0xC9, 0x01, 0x05, 0x09, 0x01, 0x08, 0x00]
        );
        assert_eq!(reports[2], ok_report());
    }

    #[test]
    fn default_custom_matches_set_colors_path() {
        let mode = mode_named("Custom");
        let mut settings = mode.defaults.clone();
        settings.colors = vec![Rgb::new(7, 8, 9)];

        assert_eq!(
            mode_reports(&mode, &settings),
            reports(Rgb::new(7, 8, 9)).to_vec()
        );
    }

    /// `set_colors` keeps no mode state: it always sends the colour, the
    /// Custom mode and the "ok" report, so it replaces any effect.
    /// `CaseDevice` wraps a hidraw node, so the report builders it uses are
    /// tested.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(7, 8, 9);
        let colour_path = reports(color);
        assert_eq!(colour_path[0], color_report(color));
        assert_eq!(colour_path[1][3], MODE_CUSTOM);
        assert_eq!(colour_path[2], ok_report());

        for mode in case_modes()
            .iter()
            .filter(|mode| mode.value != u32::from(MODE_CUSTOM))
        {
            let effect = mode_reports(mode, &mode.defaults);
            assert_eq!(effect.len(), 3, "{}", mode.name);

            // Off sends a Custom mode report of its own (black, slowest);
            // every other effect selects another mode byte
            if mode.value != u32::from(MODE_OFF) {
                assert_ne!(effect[1][3], MODE_CUSTOM, "{}", mode.name);
            }

            assert_ne!(effect[1], colour_path[1], "{}", mode.name);
        }
    }

    #[test]
    fn off_mode_reports() {
        let mode = mode_named("Off");
        let reports = mode_reports(&mode, &mode.defaults);

        assert_eq!(reports, super::reports(Rgb::BLACK).to_vec());
        assert_eq!(reports[1][4], 0x0A);
        assert_eq!(reports[1][5], 0x0A);
    }

    #[test]
    fn breathing_uses_speed_and_full_brightness() {
        let mode = mode_named("Breathing");
        let mut settings = mode.defaults.clone();
        settings.speed = 7;
        settings.colors = vec![Rgb::new(10, 20, 30)];
        let reports = mode_reports(&mode, &settings);

        assert_eq!(reports[0], [0x00, 0x01, 0xC8, 10, 20, 30, 0x08, 0x01, 0x00]);
        assert_eq!(
            reports[1],
            [0x00, 0x01, 0xC9, 0x02, 0x09, 0x07, 0x01, 0x08, 0x00]
        );
        assert_eq!(reports.len(), 3);
    }

    #[test]
    fn spectrum_cycle_sends_red_and_speed() {
        let mode = mode_named("Spectrum Cycle");
        let mut settings = mode.defaults.clone();
        settings.speed = 6;
        let reports = mode_reports(&mode, &settings);

        assert_eq!(reports[0], [0x00, 0x01, 0xC8, 0xFF, 0, 0, 0x08, 0x01, 0x00]);
        assert_eq!(
            reports[1],
            [0x00, 0x01, 0xC9, 0x03, 0x09, 0x06, 0x01, 0x08, 0x00]
        );
    }

    #[test]
    fn flashing_scales_brightness_by_ten() {
        for (name, value) in [("Flashing", 0x04), ("Double Flashing", 0x05)] {
            let mode = mode_named(name);
            let mut settings = mode.defaults.clone();
            settings.speed = 8;
            settings.brightness = 3;
            settings.colors = vec![Rgb::new(4, 5, 6)];
            let reports = mode_reports(&mode, &settings);

            assert_eq!(reports[0], [0x00, 0x01, 0xC8, 4, 5, 6, 0x08, 0x01, 0x00]);
            assert_eq!(
                reports[1],
                [0x00, 0x01, 0xC9, value, 30, 8, 0x01, 0x08, 0x00]
            );
        }
    }
}
