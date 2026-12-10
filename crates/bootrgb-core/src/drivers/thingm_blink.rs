// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ThingM blink(1) mk2 USB LED, 27B8:01ED.
//!
//! Ported from OpenRGB 1.1 `Controllers/ThingMController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `ThingMControllerDetect.cpp`, `BlinkController` and
//! `RGBController_BlinkController`.
//!
//! Matching, as `REGISTER_HID_DETECTOR_PU("ThingM blink(1) mk2", ...,
//! 0x27B8, 0x01ED, 0xFF00, 0x01)`: vendor 0x27B8, product 0x01ED and a node
//! with usage page 0xFF00, usage 0x01 (no interface check).
//!
//! LEDs: one zone "blink(1) mk2" with two LEDs, "LED A" (device LED 1) and
//! "LED B" (device LED 2).
//!
//! Protocol: one 9-byte feature report per LED, report id 1, the blink(1)
//! "fade to RGB" command `c`:
//! `01 63 R G B <fade time high> <fade time low> <LED> 00`. OpenRGB's
//! "Direct" mode has speed 0, so the fade time is 0 (immediate) and both
//! bytes stay zero.
//!
//! Modes (OpenRGB `RGBController_BlinkController`, in its order): "Off",
//! "Direct" and "Fade". `set_mode` sends what `DeviceUpdateMode` sends: one
//! report per LED (`DeviceUpdateLEDs`) with the mode's fade time. "Direct"
//! has fade time 0; "Fade" takes the fade time from the speed (0xFFFF =
//! slowest, 0 = immediately, in units of 10 ms). OpenRGB sends the current
//! colours for "Off" as well, which leaves the LEDs lit; bootrgb sends black
//! so that "Off" switches the LEDs off. `colors_min`/`colors_max` of 1 and
//! one initial colour are kept from OpenRGB's "Direct" and "Fade", although
//! neither mode has the mode-specific-colour flag. The blink(1) has no save
//! command in this protocol path.
//!
//! Detection only opens the node.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "thingm_blink";
const VENDOR_ID: u16 = 0x27B8;
const PRODUCT_ID: u16 = 0x01ED;
const USAGE_PAGE: u16 = 0xFF00;
const USAGE: u16 = 0x01;

const DEVICE_NAME: &str = "Blink";
const PACKET_SIZE: usize = 9;
const REPORT_ID: u8 = 0x01;
const COMMAND_FADE_TO_RGB: u8 = 0x63;
/// Device LED numbers of "LED A" and "LED B" (0 would address both).
const LEDS: [u8; 2] = [1, 2];

const MODE_OFF: u32 = 0;
const MODE_DIRECT: u32 = 1;
const MODE_FADE: u32 = 2;

/// OpenRGB's mode list, in its order.
fn mode_list() -> Vec<ModeInfo> {
    let own_color = |mut mode: ModeInfo| {
        // OpenRGB: `colors_min = colors_max = 1; colors.resize(1)`
        mode.colors_min = 1;
        mode.colors_max = 1;
        mode.defaults.colors = vec![Rgb::BLACK];
        mode
    };

    vec![
        ModeInfo::new("Off", MODE_OFF),
        own_color(ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()),
        own_color(
            ModeInfo::new("Fade", MODE_FADE)
                .with_speed(0xFFFF, 0x0000, 0x0000)
                .with_per_led_colors(),
        ),
    ]
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ThingmBlink)]
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID) && node.has_usage(USAGE_PAGE, USAGE)
}

/// OpenRGB `BlinkController::SendUpdate`; `fade` is the fade time in
/// units of 10 ms, 0 = immediately.
fn packet(led: u8, color: Rgb, fade: u16) -> [u8; PACKET_SIZE] {
    let mut buffer = [0u8; PACKET_SIZE];

    buffer[0x00] = REPORT_ID;
    buffer[0x01] = COMMAND_FADE_TO_RGB;
    buffer[0x02] = color.r;
    buffer[0x03] = color.g;
    buffer[0x04] = color.b;

    if fade > 0 {
        buffer[0x05] = (fade >> 8) as u8;
        buffer[0x06] = fade as u8;
    }

    buffer[0x07] = led;
    buffer
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: DEVICE_NAME.to_string(),
        vendor: "ThingM".to_string(),
        kind: DeviceKind::LedStrip,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("blink(1) mk2", LEDS.len())],
    }
}

/// What the device needs from the HID layer.
trait Link: Send {
    fn send_feature_report(&mut self, data: &[u8]) -> std::io::Result<()>;
}

impl Link for HidDevice {
    fn send_feature_report(&mut self, data: &[u8]) -> std::io::Result<()> {
        HidDevice::send_feature_report(self, data).map(|_| ())
    }
}

struct ThingmBlink;

impl Driver for ThingmBlink {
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
                Ok(link) => devices.push(Box::new(Blink {
                    info: build_info(&node),
                    link,
                })),
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB ThingM controller to the id of the node its location
/// names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != DEVICE_NAME || controller.vendor != "ThingM" {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

    if colors.len() != LEDS.len() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), DEVICE_NAME, colors))
}

struct Blink<L: Link> {
    info: DeviceInfo,
    link: L,
}

impl<L: Link> Device for Blink<L> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LEDS.len() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                LEDS.len(),
                colors.len()
            )));
        }

        for (&led, &color) in LEDS.iter().zip(colors) {
            self.link
                .send_feature_report(&packet(led, color, 0))
                .map_err(|err| {
                    Error::io(format!("writing the colours to {}", self.info.name), err)
                })?;
        }

        Ok(())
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
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        if colors.len() != LEDS.len() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                LEDS.len(),
                colors.len()
            )));
        }

        let fade = match mode.value {
            MODE_FADE => settings.speed as u16,
            _ => 0,
        };
        let shown = settings.color_mode == ColorMode::PerLed && mode.value != MODE_OFF;

        for (&led, &color) in LEDS.iter().zip(colors) {
            let color = if shown { color } else { Rgb::BLACK };

            self.link
                .send_feature_report(&packet(led, color, fade))
                .map_err(|err| {
                    Error::io(format!("writing the colours to {}", self.info.name), err)
                })?;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use std::path::PathBuf;

    fn node(page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw2"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(0),
            serial: "20001234".into(),
            name: String::new(),
            manufacturer: "ThingM".into(),
            product: "blink(1) mk2".into(),
            physical_path: "usb-0000:0d:00.0-5/input0".into(),
            usages: vec![HidUsage { page, usage: 1 }],
        }
    }

    #[derive(Default)]
    struct Recorder {
        reports: Vec<Vec<u8>>,
    }

    impl Link for Recorder {
        fn send_feature_report(&mut self, data: &[u8]) -> std::io::Result<()> {
            self.reports.push(data.to_vec());
            Ok(())
        }
    }

    #[test]
    fn matches_vendor_usage() {
        assert!(is_candidate(&node(0xFF00)));
        assert!(!is_candidate(&node(0xFF01)));
    }

    #[test]
    fn packet_layout() {
        assert_eq!(
            packet(2, Rgb::new(10, 20, 30), 0),
            [0x01, 0x63, 10, 20, 30, 0, 0, 2, 0]
        );
        assert_eq!(
            packet(1, Rgb::BLACK, 0x0123),
            [0x01, 0x63, 0, 0, 0, 0x01, 0x23, 1, 0]
        );
    }

    #[test]
    fn writes_one_report_per_led() {
        let mut device = Blink {
            info: build_info(&node(0xFF00)),
            link: Recorder::default(),
        };

        assert_eq!(device.info().led_count(), 2);
        device
            .set_colors(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)])
            .unwrap();
        assert_eq!(
            device.link.reports,
            vec![
                vec![0x01, 0x63, 1, 2, 3, 0, 0, 1, 0],
                vec![0x01, 0x63, 4, 5, 6, 0, 0, 2, 0],
            ]
        );
        assert!(device.set_colors(&[Rgb::WHITE]).is_err());
    }

    fn blink() -> Blink<Recorder> {
        Blink {
            info: build_info(&node(0xFF00)),
            link: Recorder::default(),
        }
    }

    #[test]
    fn mode_list_is_consistent() {
        let modes = blink().modes();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(names, ["Off", "Direct", "Fade"]);
        assert_eq!((modes[2].speed_min, modes[2].speed_max), (0xFFFF, 0));
        assert_eq!((modes[1].colors_min, modes[1].colors_max), (1, 1));
    }

    #[test]
    fn fade_sends_the_fade_time_and_direct_matches_set_colors() {
        let mut device = blink();
        let modes = device.modes();
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let mut fade = modes[2].defaults.clone();
        fade.speed = 0x0123;

        device.set_mode(2, &fade, &colors).unwrap();
        device.set_mode(1, &modes[1].defaults, &colors).unwrap();
        device.set_colors(&colors).unwrap();
        device.set_mode(0, &modes[0].defaults, &colors).unwrap();

        let reports = &device.link.reports;
        assert_eq!(reports[0], [0x01, 0x63, 1, 2, 3, 0x01, 0x23, 1, 0]);
        assert_eq!(reports[1], [0x01, 0x63, 4, 5, 6, 0x01, 0x23, 2, 0]);
        assert_eq!(reports[2..4], reports[4..6]);
        assert_eq!(reports[6], [0x01, 0x63, 0, 0, 0, 0, 0, 1, 0]);
        assert_eq!(reports[7], [0x01, 0x63, 0, 0, 0, 0, 0, 2, 0]);
        assert!(device.set_mode(3, &fade, &colors).is_err());
        assert!(device.set_mode(1, &fade, &colors[..1]).is_err());
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        let mut fresh = blink();

        fresh.set_colors(&colors).unwrap();
        // The colour path fades in zero time, which cuts a running fade short
        assert!(fresh
            .link
            .reports
            .iter()
            .all(|report| report[5..7] == [0, 0]));

        for (index, mode) in mode_list().iter().enumerate() {
            let mut device = blink();
            let mut settings = mode.defaults.clone();

            // A long fade (1.9 s), still running when the colours arrive
            settings.speed = settings.speed.max(0x0123);

            device.set_mode(index, &settings, &colors).unwrap();
            device.link.reports.clear();
            device.set_colors(&colors).unwrap();

            assert_eq!(
                device.link.reports, fresh.link.reports,
                "after {}",
                mode.name
            );
        }
    }

    #[test]
    fn imports_two_colours() {
        let nodes = [node(0xFF00)];
        let controller = OpenRgbController {
            name: DEVICE_NAME.into(),
            vendor: "ThingM".into(),
            location: "HID: /dev/hidraw2".into(),
            colors: vec![Rgb::WHITE, Rgb::BLACK],
            ..OpenRgbController::default()
        };

        assert!(import_with(&controller, &nodes).is_some());
        assert!(import_with(&controller, &[]).is_none());
    }
}
