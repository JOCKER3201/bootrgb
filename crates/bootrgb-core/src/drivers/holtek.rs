// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Holtek-based RGB peripherals: the A070 "USB Gaming Mouse" and the A1FA
//! mousemat, both over hidraw feature reports.
//!
//! Ported from OpenRGB release 1.1, `Controllers/HoltekController`
//! (`HoltekA070Controller`, Santeri Pikarinen; `HoltekA1FAController`),
//! which is GPL-2.0-or-later like bootrgb. The module exports two drivers:
//! `holtek_a070` and `holtek_a1fa`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU`:
//!
//! | Name | Vendor:product | Interface | Usage page | Usage |
//! |---|---|---|---|---|
//! | Holtek USB Gaming Mouse | 04D9:A070 | 1 | 0xFF00 | 2 |
//! | Holtek Mousemat | 04D9:A1FA | 2 | 0xFF00 | 0xFF00 |
//!
//! The node is opened; nothing is written or read during detection, so a
//! dry run is identical to a real one.
//!
//! # A070 mouse (one LED, `Mouse`)
//!
//! Feature report (id 7, 8 bytes) `07 0A 00 R G B 00 00` ("SET RGB"). The
//! command has no save function (OpenRGB documents that the colour resets
//! at a power cycle). It does not end a running effect, so the first
//! [`Device::set_colors`] of an instance, and the first one after any mode
//! but Static, sends the Static "SET LIGHTING MODE" report below first (OpenRGB
//! does the same through its Static mode; this is a volatile write because
//! its save byte stays 0).
//!
//! Modes (OpenRGB order): `Static` and `Breathing`, both with per-LED
//! colour. OpenRGB's `DeviceUpdateMode()` sends the "SET LIGHTING MODE"
//! report `07 0B <SAVE> <mode> 00 00 00 00` where `mode` is the *speed* field
//! of the OpenRGB mode (Static 1, Breathing slow/medium/fast 2/3/4) and it
//! sets the byte it labels "SAVE" to 1. bootrgb sends the same report with
//! that byte at 0 ([`A070_MODE_SAVE`]), because the byte may make the mouse
//! store the lighting mode in its flash; whether the mouse applies the mode
//! without it has not been verified (no A070 was available), and if it does
//! not, choosing a mode changes nothing (and neither does the Static report
//! that `set_colors` sends, which is then a harmless no-op). **`set_mode` on
//! the A070 is therefore unverified on hardware and may not take effect
//! without the save byte.** The colour report follows the mode report, as
//! OpenRGB's `DeviceUpdateLEDs()` does for a per-LED mode.
//! OpenRGB declares brightness for both modes with an empty range (0 to 0);
//! it is never sent.
//!
//! # A1FA mousemat (one LED, `Mousemat`)
//!
//! Feature report (id 0, 9 bytes) `00 08 <mode> <brightness> <speed>
//! <preset> R G B`; [`Device::set_colors`] sends OpenRGB's Static mode: mode 0,
//! brightness 0x20 (OpenRGB's fixed value), speed 0, preset 0. OpenRGB lists
//! no save for the mat; whether the firmware remembers the last report is not
//! documented there.
//!
//! Modes (OpenRGB order): `Static` (0), `Breathing` (1, speed 0 to 5, random
//! colours), `Neon` (2) and `Rainbow` (3, both speed 0 to 5 without
//! colours). Every mode sends the one report above with the mode's value,
//! its speed (Static: 0), the brightness byte 0x20 (OpenRGB declares a
//! brightness range of 0 to 0 and "will change this when brightness support
//! is added"), preset 0x70 when `Breathing` uses random colours (else 0) and
//! the colour of the LED (also for `Neon` and `Rainbow`, which ignore it).
//! The 1 to 7 colours OpenRGB reserves for `Static` and `Breathing` are only
//! used to copy colours between those two modes and are never sent, so they
//! are not listed.

use std::collections::HashSet;
use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR: &str = "Holtek";
/// Holtek Semiconductor Inc. USB vendor id.
const HOLTEK_VID: u16 = 0x04D9;

const A070_PID: u16 = 0xA070;
const A070_NAME: &str = "Holtek USB Gaming Mouse";
const A070_DESCRIPTION: &str = "Holtek USB Gaming Mouse Device";

const A1FA_PID: u16 = 0xA1FA;
const A1FA_NAME: &str = "Holtek Mousemat";
const A1FA_DESCRIPTION: &str = "Holtek Mousemat Device";

/// What a device is written through.
trait Port: Send {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize>;
}

impl Port for HidDevice {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::send_feature_report(self, data)
    }
}

/// The report of the A070 "SET RGB" command.
fn a070_color_report(color: Rgb) -> [u8; 8] {
    [0x07, 0x0A, 0x00, color.r, color.g, color.b, 0x00, 0x00]
}

/// OpenRGB's `HOLTEK_A070_MODE_*`: the byte of the "SET LIGHTING MODE" report.
const A070_MODE_STATIC: u8 = 0x01;
const A070_MODE_BREATHING_SLOW: u8 = 0x02;
const A070_MODE_BREATHING_MEDIUM: u8 = 0x03;
const A070_MODE_BREATHING_FAST: u8 = 0x04;

/// The byte OpenRGB labels "SAVE" in the A070 "SET LIGHTING MODE" report. It
/// sends 1; bootrgb sends 0 so that nothing is asked to be stored.
const A070_MODE_SAVE: u8 = 0x00;

const A1FA_MODE_STATIC: u8 = 0x00;
const A1FA_MODE_BREATHING: u8 = 0x01;
const A1FA_MODE_NEON: u8 = 0x02;
const A1FA_MODE_RAINBOW: u8 = 0x03;
const A1FA_BRIGHTNESS: u8 = 0x20;
const A1FA_SPEED_STATIC: u8 = 0x00;
const A1FA_SPEED_SLOWEST: u32 = 0x00;
const A1FA_SPEED_NORMAL: u32 = 0x03;
const A1FA_SPEED_FASTEST: u32 = 0x05;
const A1FA_PRESET_NONE: u8 = 0x00;
const A1FA_PRESET_RANDOM: u8 = 0x70;

/// OpenRGB `HoltekA1FAController::SendData`.
fn a1fa_report(mode: u8, brightness: u8, speed: u8, preset: u8, color: Rgb) -> [u8; 9] {
    [
        0x00, 0x08, mode, brightness, speed, preset, color.r, color.g, color.b,
    ]
}

/// The report of the A070 "SET LIGHTING MODE" command (OpenRGB `SendMode`).
fn a070_mode_report(mode: u8) -> [u8; 8] {
    [0x07, 0x0B, A070_MODE_SAVE, mode, 0x00, 0x00, 0x00, 0x00]
}

/// The modes of OpenRGB's `RGBController_HoltekA070`.
fn a070_modes() -> Vec<ModeInfo> {
    let mut static_mode = ModeInfo::new("Static", 0)
        .with_brightness(0, 0, 0)
        .with_per_led_colors();
    // OpenRGB keeps the protocol byte in the (unflagged) speed
    static_mode.defaults.speed = u32::from(A070_MODE_STATIC);

    vec![
        static_mode,
        ModeInfo::new("Breathing", 0)
            .with_speed(
                u32::from(A070_MODE_BREATHING_SLOW),
                u32::from(A070_MODE_BREATHING_FAST),
                u32::from(A070_MODE_BREATHING_MEDIUM),
            )
            .with_brightness(0, 0, 0)
            .with_per_led_colors(),
    ]
}

/// The modes of OpenRGB's `RGBController_HoltekA1FA`.
fn a1fa_modes() -> Vec<ModeInfo> {
    let speed =
        |mode: ModeInfo| mode.with_speed(A1FA_SPEED_SLOWEST, A1FA_SPEED_FASTEST, A1FA_SPEED_NORMAL);

    vec![
        ModeInfo::new("Static", u32::from(A1FA_MODE_STATIC))
            .with_brightness(0, 0, 0)
            .with_per_led_colors(),
        speed(ModeInfo::new("Breathing", u32::from(A1FA_MODE_BREATHING)))
            .with_brightness(0, 0, 0)
            .with_per_led_colors()
            .with_random_colors(),
        speed(ModeInfo::new("Neon", u32::from(A1FA_MODE_NEON))).with_brightness(0, 0, 0),
        speed(ModeInfo::new("Rainbow", u32::from(A1FA_MODE_RAINBOW))).with_brightness(0, 0, 0),
    ]
}

/// Which of the two protocols a device speaks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Protocol {
    A070,
    A1FA,
}

impl Protocol {
    fn modes(self) -> Vec<ModeInfo> {
        match self {
            Protocol::A070 => a070_modes(),
            Protocol::A1FA => a1fa_modes(),
        }
    }

    /// The reports of OpenRGB's `DeviceUpdateMode()` followed by
    /// `DeviceUpdateLEDs()` for `mode`.
    fn mode_reports(self, mode: &ModeInfo, settings: &ModeSettings, color: Rgb) -> Vec<Vec<u8>> {
        let per_led = settings.color_mode == ColorMode::PerLed;

        match self {
            Protocol::A070 => {
                let mut reports = vec![a070_mode_report(settings.speed as u8).to_vec()];
                if per_led {
                    reports.push(a070_color_report(color).to_vec());
                }
                reports
            }
            Protocol::A1FA => {
                let preset = if settings.color_mode == ColorMode::Random {
                    A1FA_PRESET_RANDOM
                } else {
                    A1FA_PRESET_NONE
                };

                // Static has no speed flag, so it sends its initial speed, 0
                vec![a1fa_report(
                    mode.value as u8,
                    A1FA_BRIGHTNESS,
                    settings.speed as u8,
                    preset,
                    color,
                )
                .to_vec()]
            }
        }
    }
}

/// A single-LED Holtek device; `report` turns its colour into the feature
/// report.
struct SingleLed<P: Port> {
    info: DeviceInfo,
    port: P,
    protocol: Protocol,
    report: fn(Rgb) -> Vec<u8>,
    /// The A070 has been told to run its Static mode (its colour path), so
    /// [`Device::set_colors`] only needs the colour report. Cleared by every
    /// other mode; unused by the A1FA, whose colour report carries its mode.
    static_selected: bool,
}

impl<P: Port> SingleLed<P> {
    fn new(info: DeviceInfo, port: P, product: &Product) -> SingleLed<P> {
        SingleLed {
            info,
            port,
            protocol: product.protocol,
            report: product.report,
            static_selected: false,
        }
    }

    fn send(&mut self, report: &[u8]) -> Result<(), Error> {
        self.port
            .send_feature_report(report)
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))?;
        Ok(())
    }
}

impl<P: Port> Device for SingleLed<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::config(format!(
                "{} takes 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        // The A070's "SET RGB" report does not leave a running effect: select
        // Static (volatile, see the module documentation) before the colour,
        // once per instance and again after any other mode.
        if self.protocol == Protocol::A070 && !self.static_selected {
            self.static_selected = true;

            if let Err(err) = self.send(&a070_mode_report(A070_MODE_STATIC)) {
                self.static_selected = false;
                return Err(err);
            }
        }

        self.send(&(self.report)(*color))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        self.protocol.modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let Some(mode) = self.protocol.modes().get(index).cloned() else {
            return Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            )));
        };
        let [color] = colors else {
            return Err(Error::config(format!(
                "{} takes 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        // The mouse is about to run another mode (or the write may stop half
        // way): the next `set_colors` selects Static again.
        self.static_selected = false;

        for report in self.protocol.mode_reports(&mode, settings, *color) {
            self.send(&report)?;
        }

        self.static_selected = self.protocol == Protocol::A070 && mode.name == "Static";
        Ok(())
    }
}

fn a070_report(color: Rgb) -> Vec<u8> {
    a070_color_report(color).to_vec()
}

fn a1fa_static_report(color: Rgb) -> Vec<u8> {
    a1fa_report(
        A1FA_MODE_STATIC,
        A1FA_BRIGHTNESS,
        A1FA_SPEED_STATIC,
        A1FA_PRESET_NONE,
        color,
    )
    .to_vec()
}

/// One Holtek product.
struct Product {
    driver_name: &'static str,
    display_name: &'static str,
    description: &'static str,
    kind: DeviceKind,
    zone: &'static str,
    protocol: Protocol,
    product_id: u16,
    interface: u8,
    usage_page: u16,
    usage: u16,
    report: fn(Rgb) -> Vec<u8>,
}

const A070: Product = Product {
    driver_name: "holtek_a070",
    display_name: A070_NAME,
    description: A070_DESCRIPTION,
    kind: DeviceKind::Mouse,
    zone: "Mouse",
    protocol: Protocol::A070,
    product_id: A070_PID,
    interface: 1,
    usage_page: 0xFF00,
    usage: 2,
    report: a070_report,
};

const A1FA: Product = Product {
    driver_name: "holtek_a1fa",
    display_name: A1FA_NAME,
    description: A1FA_DESCRIPTION,
    kind: DeviceKind::Other,
    zone: "Mousemat",
    protocol: Protocol::A1FA,
    product_id: A1FA_PID,
    interface: 2,
    usage_page: 0xFF00,
    usage: 0xFF00,
    report: a1fa_static_report,
};

impl Product {
    /// OpenRGB `REGISTER_HID_DETECTOR_IPU`.
    fn is_supported(&self, node: &HidDeviceInfo) -> bool {
        node.matches(HOLTEK_VID, self.product_id)
            && node.interface_number == Some(self.interface)
            && node.has_usage(self.usage_page, self.usage)
    }

    fn build_info(&self, node: &HidDeviceInfo) -> DeviceInfo {
        DeviceInfo {
            id: node.stable_id(),
            name: self.display_name.to_string(),
            vendor: VENDOR.to_string(),
            kind: self.kind,
            location: node.location(),
            driver: self.driver_name.to_string(),
            zones: vec![ZoneInfo::fixed(self.zone, 1)],
        }
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| self.is_supported(node))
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
                    ctx.log(format!("{path}: {}", self.display_name));
                    found_ids.insert(id);
                    devices.push(Box::new(SingleLed::new(self.build_info(&node), port, self)));
                }
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    /// Maps an OpenRGB controller of this product to the id of the node its
    /// location names on the running system.
    fn import_with(
        &self,
        controller: &OpenRgbController,
        nodes: &[HidDeviceInfo],
    ) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.description != self.description {
            return None;
        }

        let path = controller.hid_path()?;
        let node = nodes
            .iter()
            .find(|node| node.path.as_os_str() == path && self.is_supported(node))?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            node.stable_id(),
            self.display_name,
            colors,
        ))
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(HoltekDriver(&A070)), Box::new(HoltekDriver(&A1FA))]
}

struct HoltekDriver(&'static Product);

impl Driver for HoltekDriver {
    fn name(&self) -> &'static str {
        self.0.driver_name
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        self.0.detect(ctx)
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        self.0.import_with(controller, &hid::enumerate())
    }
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

    fn node(product: &Product) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw6"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: HOLTEK_VID,
            product_id: product.product_id,
            interface_number: Some(product.interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: format!("usb-0000:0d:00.0-2/input{}", product.interface),
            usages: vec![HidUsage {
                page: product.usage_page,
                usage: product.usage,
            }],
        }
    }

    #[test]
    fn registrations_match_openrgb() {
        assert!(A070.is_supported(&node(&A070)));
        assert!(A1FA.is_supported(&node(&A1FA)));
        assert!(!A070.is_supported(&node(&A1FA)));

        let mut other = node(&A070);
        other.interface_number = Some(0);
        assert!(!A070.is_supported(&other));

        let mut other = node(&A1FA);
        other.usages = vec![HidUsage {
            page: 0xFF00,
            usage: 2,
        }];
        assert!(!A1FA.is_supported(&other));

        let mut other = node(&A070);
        other.vendor_id = 0x04D8;
        assert!(!A070.is_supported(&other));

        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        assert_eq!(names, ["holtek_a070", "holtek_a1fa"]);
    }

    #[test]
    fn a070_set_rgb_report() {
        let mut device = device(&A070);

        device.set_colors(&[Rgb::new(0x11, 0x22, 0x33)]).unwrap();
        // The first call selects Static (no save byte), later ones only
        // send the colour.
        device.set_colors(&[Rgb::new(0x11, 0x22, 0x33)]).unwrap();
        assert_eq!(
            device.port.0,
            [
                vec![0x07, 0x0B, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00],
                vec![0x07, 0x0A, 0x00, 0x11, 0x22, 0x33, 0x00, 0x00],
                vec![0x07, 0x0A, 0x00, 0x11, 0x22, 0x33, 0x00, 0x00],
            ]
        );
        assert_eq!(device.info().zones, [ZoneInfo::fixed("Mouse", 1)]);
        assert_eq!(device.info().kind, DeviceKind::Mouse);
    }

    #[test]
    fn a1fa_static_report_bytes() {
        let mut device = device(&A1FA);

        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        assert_eq!(
            device.port.0,
            [vec![0x00, 0x08, 0x00, 0x20, 0x00, 0x00, 1, 2, 3]]
        );
        assert_eq!(device.info().zones, [ZoneInfo::fixed("Mousemat", 1)]);
    }

    #[test]
    fn wrong_colour_count_is_rejected_without_writing() {
        let mut device = device(&A070);

        assert!(device.set_colors(&[]).is_err());
        assert!(device.set_colors(&[Rgb::WHITE; 2]).is_err());
        assert!(device.port.0.is_empty());
    }

    fn device(product: &Product) -> SingleLed<Recorder> {
        SingleLed::new(
            product.build_info(&node(product)),
            Recorder::default(),
            product,
        )
    }

    /// `set_mode` with the named mode's initial settings, adjusted by `change`.
    fn send_mode_with(
        product: &Product,
        name: &str,
        color: Rgb,
        change: impl FnOnce(&mut ModeSettings),
    ) -> Vec<Vec<u8>> {
        let mut device = device(product);
        let modes = device.modes();
        let index = find_mode(&modes, name).unwrap();
        let mut settings = modes[index].settings(&ModeChoice::new(name));
        change(&mut settings);
        device.set_mode(index, &settings, &[color]).unwrap();
        device.port.0
    }

    #[test]
    fn mode_lists_match_openrgb() {
        let a070 = a070_modes();
        let a1fa = a1fa_modes();
        assert!(check_modes(&a070).is_empty());
        assert!(check_modes(&a1fa).is_empty());

        let names = |modes: &[ModeInfo]| -> Vec<String> {
            modes.iter().map(|mode| mode.name.clone()).collect()
        };
        assert_eq!(names(&a070), ["Static", "Breathing"]);
        assert_eq!(names(&a1fa), ["Static", "Breathing", "Neon", "Rainbow"]);

        // A070: Static has no speed flag but starts with speed 1
        assert!(!a070[0].has_speed());
        assert_eq!(a070[0].defaults.speed, 1);
        assert_eq!(
            (a070[1].speed_min, a070[1].speed_max, a070[1].defaults.speed),
            (2, 4, 3)
        );
        assert!(a070.iter().all(|mode| mode.has_brightness()));
        assert!(a070
            .iter()
            .all(|mode| mode.defaults.color_mode == ColorMode::PerLed));

        // A1FA values and speeds
        let values: Vec<u32> = a1fa.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0, 1, 2, 3]);
        assert!(!a1fa[0].has_speed());
        for mode in &a1fa[1..] {
            assert_eq!(
                (mode.speed_min, mode.speed_max, mode.defaults.speed),
                (0, 5, 3)
            );
        }
        assert_eq!(
            a1fa[1].color_modes(),
            [ColorMode::PerLed, ColorMode::Random]
        );
        assert_eq!(a1fa[1].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(a1fa[2].color_modes(), [ColorMode::None]);
        assert!(a1fa.iter().all(|mode| !mode.saves_automatically()));

        for product in [&A070, &A1FA] {
            let device = device(product);
            assert_eq!(device.modes().len(), product.protocol.modes().len());
            assert!(device.zone_modes(0).is_empty());
        }
    }

    #[test]
    fn a070_modes_send_the_lighting_mode_then_the_colour() {
        let color = Rgb::new(0x11, 0x22, 0x33);

        let writes = send_mode_with(&A070, "Static", color, |_| {});
        assert_eq!(
            writes,
            [
                vec![0x07, 0x0B, 0x00, 0x01, 0, 0, 0, 0],
                vec![0x07, 0x0A, 0x00, 0x11, 0x22, 0x33, 0, 0],
            ]
        );

        let writes = send_mode_with(&A070, "Breathing", color, |settings| settings.speed = 4);
        assert_eq!(writes[0], [0x07, 0x0B, 0x00, 0x04, 0, 0, 0, 0]);
        assert_eq!(writes[1], [0x07, 0x0A, 0x00, 0x11, 0x22, 0x33, 0, 0]);

        // The default is the medium breathing speed
        let writes = send_mode_with(&A070, "Breathing", color, |_| {});
        assert_eq!(writes[0][3], 0x03);
        assert_eq!(writes.len(), 2);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(0x11, 0x22, 0x33);

        // A070: the colour report alone does not end Breathing, so the next
        // set_colors selects Static again; the traffic then equals a fresh
        // instance's first set_colors.
        let mut fresh = device(&A070);
        fresh.set_colors(&[color]).unwrap();
        let mut device_a070 = device(&A070);
        let modes = device_a070.modes();
        let index = find_mode(&modes, "Breathing").unwrap();
        let settings = modes[index].settings(&ModeChoice::new("Breathing"));
        device_a070.set_mode(index, &settings, &[color]).unwrap();
        let after_mode = device_a070.port.0.len();
        device_a070.set_colors(&[color]).unwrap();
        assert_eq!(device_a070.port.0[after_mode..], fresh.port.0);
        assert_eq!(
            device_a070.port.0[after_mode][..4],
            [0x07, 0x0B, 0x00, 0x01]
        );

        // Once Static is selected the colour report is all that is sent.
        let before = device_a070.port.0.len();
        device_a070.set_colors(&[color]).unwrap();
        assert_eq!(device_a070.port.0.len(), before + 1);

        // The Static mode is the colour path: no second mode report.
        let mut device_static = device(&A070);
        let index = find_mode(&modes, "Static").unwrap();
        let settings = modes[index].settings(&ModeChoice::new("Static"));
        device_static.set_mode(index, &settings, &[color]).unwrap();
        let after_static = device_static.port.0.len();
        device_static.set_colors(&[color]).unwrap();
        assert_eq!(device_static.port.0.len(), after_static + 1);

        // A1FA: every colour report carries the Static mode itself.
        let mut fresh = device(&A1FA);
        fresh.set_colors(&[color]).unwrap();
        let mut mat = device(&A1FA);
        let modes = mat.modes();
        let index = find_mode(&modes, "Rainbow").unwrap();
        let settings = modes[index].settings(&ModeChoice::new("Rainbow"));
        mat.set_mode(index, &settings, &[color]).unwrap();
        let after_mode = mat.port.0.len();
        mat.set_colors(&[color]).unwrap();
        assert_eq!(mat.port.0[after_mode..], fresh.port.0);
    }

    #[test]
    fn a070_mode_report_never_asks_for_a_save() {
        assert_eq!(A070_MODE_SAVE, 0);
        assert_eq!(a070_mode_report(2)[2], 0);
    }

    #[test]
    fn a1fa_static_mode_is_what_set_colors_sends() {
        let color = Rgb::new(1, 2, 3);
        let mut direct = device(&A1FA);
        direct.set_colors(&[color]).unwrap();

        assert_eq!(
            send_mode_with(&A1FA, "Static", color, |_| {}),
            direct.port.0
        );
    }

    #[test]
    fn a1fa_effect_modes_send_mode_speed_and_preset() {
        let color = Rgb::new(7, 8, 9);

        let writes = send_mode_with(&A1FA, "Breathing", color, |settings| settings.speed = 5);
        assert_eq!(writes, [vec![0x00, 0x08, 0x01, 0x20, 0x05, 0x00, 7, 8, 9]]);

        // Random colours select the 0x70 preset
        let writes = send_mode_with(&A1FA, "Breathing", color, |settings| {
            settings.color_mode = ColorMode::Random;
        });
        assert_eq!(writes, [vec![0x00, 0x08, 0x01, 0x20, 0x03, 0x70, 7, 8, 9]]);

        let writes = send_mode_with(&A1FA, "Neon", color, |settings| settings.speed = 0);
        assert_eq!(writes, [vec![0x00, 0x08, 0x02, 0x20, 0x00, 0x00, 7, 8, 9]]);

        // The colour of the LED is sent even though Rainbow ignores it
        let writes = send_mode_with(&A1FA, "Rainbow", color, |_| {});
        assert_eq!(writes, [vec![0x00, 0x08, 0x03, 0x20, 0x03, 0x00, 7, 8, 9]]);
    }

    #[test]
    fn invalid_mode_requests_write_nothing() {
        for product in [&A070, &A1FA] {
            let mut device = device(product);
            let settings = device.modes()[0].settings(&ModeChoice::new("Static"));

            assert!(device.set_mode(9, &settings, &[Rgb::WHITE]).is_err());
            assert!(device.set_mode(0, &settings, &[]).is_err());
            assert!(device
                .set_zone_mode(0, 0, &settings, &[Rgb::WHITE])
                .is_err());
            assert!(device.port.0.is_empty());
        }
    }

    #[test]
    fn imports_openrgb_controllers() {
        let controller = OpenRgbController {
            name: A1FA_NAME.into(),
            vendor: VENDOR.into(),
            description: A1FA_DESCRIPTION.into(),
            location: "HID: /dev/hidraw6".into(),
            colors: vec![Rgb::new(9, 9, 9)],
            ..OpenRgbController::default()
        };

        let config = A1FA.import_with(&controller, &[node(&A1FA)]).unwrap();
        assert_eq!(config.name, A1FA_NAME);
        assert_eq!(config.colors, [Rgb::new(9, 9, 9)]);
        assert!(config.id.starts_with("hid:04d9:a1fa:"));

        // The other product must not claim it
        assert!(A070.import_with(&controller, &[node(&A070)]).is_none());
        assert!(A1FA.import_with(&controller, &[node(&A070)]).is_none());
    }
}
