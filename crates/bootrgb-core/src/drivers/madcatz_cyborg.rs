// SPDX-License-Identifier: GPL-2.0-or-later
//
//! MadCatz (Saitek) Cyborg Gaming Light, a USB ambient light.
//!
//! Ported from OpenRGB's `MadCatzCyborgController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the detector registration
//! and the feature reports.
//!
//! Matching (`REGISTER_HID_DETECTOR`): vendor 0x06A3, product 0x0DC5, any
//! interface and usage. When the light shows up on several hidraw nodes,
//! each node becomes a device (ids `...#2`, `...#3`), like in OpenRGB.
//!
//! Detection only opens the hidraw node. OpenRGB sends the "enable"
//! feature report `A1 00` and the intensity `A6 00 64` while it creates the
//! controller; bootrgb defers both to the first [`Device::set_colors`] of
//! a device, so detection writes nothing. The colour is the feature report
//! `A2 00 <r> <g> <b> 00 00 00 00`. The protocol has no save command.
//!
//! Modes: OpenRGB offers one, "Direct" (value 0, per-LED colour, brightness
//! 0-100, initially 100). [`Device::set_mode`] sends what
//! `DeviceUpdateMode()` and `DeviceUpdateLEDs()` send: the intensity report
//! `A6 00 <brightness>`, then the colour report (after the one-time enable
//! report, as for [`Device::set_colors`]). The colour path always shows the
//! default intensity: when a mode left another one on the device, the next
//! [`Device::set_colors`] sends `A6 00 64` again.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x06A3;
const PRODUCT_ID: u16 = 0x0DC5;

const NAME: &str = "MadCatz Cyborg Gaming Light";

const CMD_ENABLE: u8 = 0xA1;
const CMD_COLOR: u8 = 0xA2;
const CMD_INTENSITY: u8 = 0xA6;

/// The brightness OpenRGB's "Direct" mode starts with (its maximum).
const INTENSITY: u8 = 100;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(MadCatzCyborg)]
}

fn matches(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID)
}

fn enable_report() -> [u8; 2] {
    [CMD_ENABLE, 0x00]
}

/// Intensity is clamped to 0-100 like `SetIntensity`.
fn intensity_report(intensity: u8) -> [u8; 3] {
    [CMD_INTENSITY, 0x00, intensity.min(100)]
}

fn color_report(color: Rgb) -> [u8; 9] {
    [CMD_COLOR, 0x00, color.r, color.g, color.b, 0, 0, 0, 0]
}

trait Transport: Send {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Transport for HidDevice {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<()> {
        HidDevice::send_feature_report(self, data).map(|_| ())
    }
}

struct MadCatzCyborg;

impl Driver for MadCatzCyborg {
    fn name(&self) -> &'static str {
        "madcatz_cyborg"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| matches(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids: Vec<String> = Vec::new();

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

            let info = DeviceInfo {
                id: unique_id(node.stable_id(), &mut ids),
                name: NAME.to_string(),
                vendor: "MadCatz".to_string(),
                kind: DeviceKind::Other,
                location: node.location(),
                driver: self.name().to_string(),
                zones: vec![ZoneInfo::fixed("Cyborg", 1)],
            };

            devices.push(Box::new(Light::new(info, io)));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// `base`, or `base#2`, `base#3`, ... when a device already took it.
fn unique_id(base: String, taken: &mut Vec<String>) -> String {
    let mut id = base.clone();
    let mut number = 1;

    while taken.contains(&id) {
        number += 1;
        id = format!("{base}#{number}");
    }

    taken.push(id.clone());
    id
}

/// OpenRGB stores this controller's location without the `HID: ` prefix.
fn location_path(controller: &OpenRgbController) -> Option<&str> {
    let location = controller.location.trim();

    location
        .strip_prefix("HID: ")
        .map(str::trim)
        .or_else(|| location.starts_with("/dev/").then_some(location))
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != NAME {
        return None;
    }

    let path = location_path(controller)?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && matches(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

/// OpenRGB's only mode for this controller: "Direct" (value 0) with per-LED
/// colours and a brightness of 0-100, initially 100.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0)
        .with_per_led_colors()
        .with_brightness(0, 100, u32::from(INTENSITY))]
}

struct Light<T: Transport> {
    info: DeviceInfo,
    io: T,
    enabled: bool,
    /// The intensity last sent, `None` before the first write.
    intensity: Option<u8>,
}

impl<T: Transport> Light<T> {
    fn new(info: DeviceInfo, io: T) -> Light<T> {
        Light {
            info,
            io,
            enabled: false,
            intensity: None,
        }
    }
}

impl<T: Transport> Light<T> {
    /// Sends the colour. The enable report goes first on the device's first
    /// write; the intensity goes with it, whenever a mode brings its own
    /// brightness, and again when a colour write (`brightness` is `None`)
    /// finds an intensity other than the default on the device.
    fn write_color(&mut self, colors: &[Rgb], brightness: Option<u32>) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{} takes 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        let name = &self.info.name;
        let fail = |err| Error::io(format!("writing the colour to {name}"), err);

        if !self.enabled {
            self.io
                .send_feature_report(&enable_report())
                .map_err(fail)?;
            self.enabled = true;
        }

        let intensity = brightness.map_or(INTENSITY, |brightness| brightness.min(100) as u8);

        if brightness.is_some() || self.intensity != Some(intensity) {
            self.io
                .send_feature_report(&intensity_report(intensity))
                .map_err(fail)?;
            self.intensity = Some(intensity);
        }

        self.io
            .send_feature_report(&color_report(*color))
            .map_err(fail)
    }
}

impl<T: Transport> Device for Light<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.write_color(colors, None)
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
        match index {
            // DeviceUpdateMode() sends the brightness, then the LED colours
            0 => self.write_color(colors, Some(settings.brightness)),
            _ => Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            ))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ModeFlags};
    use std::path::PathBuf;

    #[derive(Default)]
    struct Fake {
        reports: Vec<Vec<u8>>,
    }

    impl Transport for Fake {
        fn send_feature_report(&mut self, data: &[u8]) -> io::Result<()> {
            self.reports.push(data.to_vec());
            Ok(())
        }
    }

    fn node() -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(0),
            serial: "00000000".to_string(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-5/input0".to_string(),
            usages: Vec::new(),
        }
    }

    fn light() -> Light<Fake> {
        Light::new(
            DeviceInfo {
                id: "hid:06a3:0dc5:x".into(),
                name: NAME.into(),
                vendor: "MadCatz".into(),
                kind: DeviceKind::Other,
                location: String::new(),
                driver: "madcatz_cyborg".into(),
                zones: vec![ZoneInfo::fixed("Cyborg", 1)],
            },
            Fake::default(),
        )
    }

    #[test]
    fn reports_follow_openrgb() {
        assert_eq!(enable_report(), [0xA1, 0x00]);
        assert_eq!(intensity_report(100), [0xA6, 0x00, 100]);
        assert_eq!(intensity_report(250), [0xA6, 0x00, 100]);
        assert_eq!(
            color_report(Rgb::new(1, 2, 3)),
            [0xA2, 0x00, 1, 2, 3, 0, 0, 0, 0]
        );
    }

    #[test]
    fn enable_and_intensity_come_with_the_first_colour_only() {
        let mut light = light();

        light.set_colors(&[Rgb::new(9, 8, 7)]).unwrap();
        light.set_colors(&[Rgb::BLACK]).unwrap();

        assert_eq!(
            light.io.reports,
            vec![
                vec![0xA1, 0x00],
                vec![0xA6, 0x00, 100],
                vec![0xA2, 0x00, 9, 8, 7, 0, 0, 0, 0],
                vec![0xA2, 0x00, 0, 0, 0, 0, 0, 0, 0],
            ]
        );
        assert!(light.set_colors(&[]).is_err());
    }

    #[test]
    fn imports_with_or_without_the_hid_prefix() {
        let nodes = [node()];
        let mut controller = OpenRgbController {
            name: NAME.into(),
            location: "/dev/hidraw4".into(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };

        let expected = "hid:06a3:0dc5:usb-0000:00:14.0-5";
        assert_eq!(import_with(&controller, &nodes).unwrap().id, expected);

        controller.location = "HID: /dev/hidraw4".into();
        assert_eq!(import_with(&controller, &nodes).unwrap().id, expected);

        controller.location = "/dev/hidraw7".into();
        assert!(import_with(&controller, &nodes).is_none());
    }

    #[test]
    fn the_only_mode_is_direct_with_brightness() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(
            modes[0].flags,
            ModeFlags::PER_LED_COLOR | ModeFlags::BRIGHTNESS
        );
        assert_eq!(modes[0].defaults.brightness, 100);
        assert_eq!((modes[0].brightness_min, modes[0].brightness_max), (0, 100));
    }

    #[test]
    fn direct_mode_sends_intensity_then_colour() {
        let mut light = light();
        let modes = light.modes();
        let mut settings = modes[0].defaults.clone();
        settings.brightness = 40;

        light.set_mode(0, &settings, &[Rgb::new(9, 8, 7)]).unwrap();
        settings.brightness = 0;
        light.set_mode(0, &settings, &[Rgb::BLACK]).unwrap();

        assert_eq!(
            light.io.reports,
            vec![
                vec![0xA1, 0x00],
                vec![0xA6, 0x00, 40],
                vec![0xA2, 0x00, 9, 8, 7, 0, 0, 0, 0],
                vec![0xA6, 0x00, 0],
                vec![0xA2, 0x00, 0, 0, 0, 0, 0, 0, 0],
            ]
        );
        assert!(light.set_mode(1, &settings, &[Rgb::BLACK]).is_err());
        assert!(light.set_mode(0, &settings, &[]).is_err());
        assert_eq!(light.io.reports.len(), 5);
    }

    #[test]
    fn set_colors_after_mode_restores_the_default_intensity() {
        let mut fresh = light();
        fresh.set_colors(&[Rgb::new(9, 8, 7)]).unwrap();

        let mut light = light();
        let modes = light.modes();
        let mut settings = modes[0].defaults.clone();
        settings.brightness = 40;
        light.set_mode(0, &settings, &[Rgb::new(1, 2, 3)]).unwrap();
        light.io.reports.clear();

        // The mode dimmed the light: the colour path sets the default again,
        // as a new process does
        light.set_colors(&[Rgb::new(9, 8, 7)]).unwrap();
        assert_eq!(
            light.io.reports,
            vec![fresh.io.reports[1].clone(), fresh.io.reports[2].clone()]
        );

        // At the default intensity only the colour goes out
        light.io.reports.clear();
        light.set_colors(&[Rgb::new(9, 8, 7)]).unwrap();
        assert_eq!(light.io.reports, vec![fresh.io.reports[2].clone()]);
    }
}
