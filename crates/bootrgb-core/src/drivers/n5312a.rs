// SPDX-License-Identifier: GPL-2.0-or-later
//
//! N5312A optical mouse chip (ANT Esports KM540, Marvo M115 and other mice
//! with this chip), USB 4E53:5406.
//!
//! Ported from OpenRGB 1.1 `Controllers/N5312AController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `N5312AControllerDetect.cpp`, `N5312AController` and
//! `RGBController_N5312A`.
//!
//! Matching, as `REGISTER_HID_DETECTOR_IPU("N5312A USB Optical Mouse", ...,
//! 0x4E53, 0x5406, 1, 0xFF01, 0x01)`: vendor 0x4E53, product 0x5406,
//! interface 1 and a node with usage page 0xFF01, usage 0x01.
//!
//! Protocol: 8-byte feature reports with report id 0x07:
//! - init: `07 A0 00 ...`;
//! - colour: `07 0B 01 R G B 00 00`;
//! - mode: `07 0A <mode> 01 01 01 <speed> <brightness>`, mode 0 = Breathing,
//!   1 = Single Breath, 2 = Direct, 3 = Off; brightness 0x0A-0x64.
//!
//! The mouse has one LED. Writing colours sends the colour packet and then
//! the Direct mode packet at full brightness (0x64), speed 0, which is what
//! OpenRGB sends when "Direct" is selected.
//!
//! Modes (OpenRGB `RGBController_N5312A`, in its order): "Direct",
//! "Breathing", "Single Breath", "Off". `set_mode` sends what
//! `DeviceUpdateMode` sends: the colour packet (the first LED colour; black
//! for "Off") and then the mode packet with the mode's value, brightness
//! 10-100 and speed 1-10. "Direct" and "Off" take no speed (sent as 0;
//! "Off" also sends brightness 0, OpenRGB's unset default). The mouse has
//! no save command.
//!
//! Detection write: OpenRGB sends the init packet when it creates the
//! controller. bootrgb does the same, except in a dry run, where the init
//! packet is deferred to the first colour write.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "n5312a";
const VENDOR_ID: u16 = 0x4E53;
const PRODUCT_ID: u16 = 0x5406;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF01;
const USAGE: u16 = 0x01;

/// OpenRGB names the controller after the detector.
const DEVICE_NAME: &str = "N5312A USB Optical Mouse";

const REPORT_ID: u8 = 0x07;
const PACKET_LENGTH: usize = 8;
const INIT_BYTE: u8 = 0xA0;
const SET_MODE_BYTE: u8 = 0x0A;
const SET_COLOR_BYTE: u8 = 0x0B;
const MODE_BREATHING: u32 = 0x00;
const MODE_SINGLE_BREATH: u32 = 0x01;
const MODE_DIRECT: u32 = 0x02;
const MODE_OFF: u32 = 0x03;
const BRIGHTNESS_MIN: u32 = 0x0A;
const BRIGHTNESS_MAX: u32 = 0x64;
const SPEED_MIN: u32 = 0x01;
const SPEED_MAX: u32 = 0x0A;
/// The Direct mode has no speed; OpenRGB leaves it at 0.
const SPEED_NONE: u8 = 0;

/// OpenRGB's mode list, in its order.
fn mode_list() -> Vec<ModeInfo> {
    let breathing = |name: &str, value: u32| {
        ModeInfo::new(name, value)
            .with_speed(SPEED_MIN, SPEED_MAX, SPEED_MIN)
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
            .with_per_led_colors()
    };

    vec![
        ModeInfo::new("Direct", MODE_DIRECT)
            .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
            .with_per_led_colors(),
        breathing("Breathing", MODE_BREATHING),
        breathing("Single Breath", MODE_SINGLE_BREATH),
        ModeInfo::new("Off", MODE_OFF),
    ]
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(N5312a)]
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID)
        && node.interface_number == Some(INTERFACE)
        && node.has_usage(USAGE_PAGE, USAGE)
}

fn init_packet() -> [u8; PACKET_LENGTH] {
    let mut buffer = [0u8; PACKET_LENGTH];

    buffer[0] = REPORT_ID;
    buffer[1] = INIT_BYTE;
    buffer
}

fn color_packet(color: Rgb) -> [u8; PACKET_LENGTH] {
    let mut buffer = [0u8; PACKET_LENGTH];

    buffer[0] = REPORT_ID;
    buffer[1] = SET_COLOR_BYTE;
    buffer[2] = 1;
    buffer[3] = color.r;
    buffer[4] = color.g;
    buffer[5] = color.b;
    buffer
}

fn mode_packet(mode: u32, brightness: u32, speed: u32) -> [u8; PACKET_LENGTH] {
    let mut buffer = [0u8; PACKET_LENGTH];

    buffer[0] = REPORT_ID;
    buffer[1] = SET_MODE_BYTE;
    buffer[2] = mode as u8;
    buffer[3] = 0x01;
    buffer[4] = 0x01;
    buffer[5] = 0x01;
    buffer[6] = speed as u8;
    buffer[7] = brightness as u8;
    buffer
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: DEVICE_NAME.to_string(),
        vendor: "Unknown".to_string(),
        kind: DeviceKind::Mouse,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Mouse", 1)],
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

struct N5312a;

impl Driver for N5312a {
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

            let link = match node.open() {
                Ok(link) => link,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };
            let mut mouse = N5312aMouse {
                info: build_info(&node),
                link,
                initialized: false,
            };

            // OpenRGB initialises the mouse when it creates the controller
            if !ctx.dry_run {
                if let Err(err) = mouse.initialize() {
                    ctx.log(format!("{path}: {err}"));
                    continue;
                }
            }

            devices.push(Box::new(mouse));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB N5312A controller to the id of the node its location
/// names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != DEVICE_NAME {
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

    Some(DeviceConfig::new(node.stable_id(), DEVICE_NAME, colors))
}

struct N5312aMouse<L: Link> {
    info: DeviceInfo,
    link: L,
    initialized: bool,
}

impl<L: Link> N5312aMouse<L> {
    fn send(&mut self, packet: &[u8]) -> Result<(), Error> {
        self.link
            .send_feature_report(packet)
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))
    }

    fn initialize(&mut self) -> Result<(), Error> {
        self.send(&init_packet())?;
        self.initialized = true;
        Ok(())
    }
}

impl<L: Link> Device for N5312aMouse<L> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = *colors
            .first()
            .ok_or_else(|| Error::protocol("the N5312A mouse takes one colour"))?;

        if !self.initialized {
            self.initialize()?;
        }

        self.send(&color_packet(color))?;
        self.send(&mode_packet(
            MODE_DIRECT,
            BRIGHTNESS_MAX,
            u32::from(SPEED_NONE),
        ))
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
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);

        if !self.initialized {
            self.initialize()?;
        }

        match mode.value {
            MODE_OFF => {
                self.send(&color_packet(Rgb::BLACK))?;
                self.send(&mode_packet(MODE_OFF, 0, 0))
            }
            MODE_DIRECT => {
                self.send(&color_packet(color))?;
                self.send(&mode_packet(MODE_DIRECT, settings.brightness, 0))
            }
            value => {
                self.send(&color_packet(color))?;
                self.send(&mode_packet(value, settings.brightness, settings.speed))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::check_modes;
    use std::path::PathBuf;

    fn node(interface: Option<u8>, page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input1".into(),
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
    fn matches_interface_and_usage() {
        assert!(is_candidate(&node(Some(1), 0xFF01)));
        assert!(!is_candidate(&node(Some(0), 0xFF01)));
        assert!(!is_candidate(&node(None, 0xFF01)));
        assert!(!is_candidate(&node(Some(1), 0xFF00)));
    }

    #[test]
    fn packets_match_openrgb() {
        assert_eq!(init_packet(), [0x07, 0xA0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(
            color_packet(Rgb::new(1, 2, 3)),
            [0x07, 0x0B, 1, 1, 2, 3, 0, 0]
        );
        assert_eq!(
            mode_packet(MODE_DIRECT, 0x64, 0),
            [0x07, 0x0A, 0x02, 1, 1, 1, 0, 0x64]
        );
    }

    #[test]
    fn first_write_initialises_a_deferred_mouse() {
        let mut mouse = N5312aMouse {
            info: build_info(&node(Some(1), 0xFF01)),
            link: Recorder::default(),
            initialized: false,
        };
        mouse.set_colors(&[Rgb::new(9, 8, 7)]).unwrap();
        mouse.set_colors(&[Rgb::new(9, 8, 7)]).unwrap();

        let kinds: Vec<u8> = mouse.link.reports.iter().map(|report| report[1]).collect();
        assert_eq!(kinds, [0xA0, 0x0B, 0x0A, 0x0B, 0x0A]);
    }

    fn mouse() -> N5312aMouse<Recorder> {
        N5312aMouse {
            info: build_info(&node(Some(1), 0xFF01)),
            link: Recorder::default(),
            initialized: true,
        }
    }

    #[test]
    fn mode_list_is_consistent() {
        let modes = mouse().modes();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(names, ["Direct", "Breathing", "Single Breath", "Off"]);
        assert_eq!(modes[0].defaults.brightness, 0x64);
        assert_eq!((modes[1].speed_min, modes[1].speed_max), (1, 10));
        assert!(!modes[0].has_speed() && !modes[3].has_brightness());
    }

    #[test]
    fn breathing_sends_colour_then_mode_with_speed_and_brightness() {
        let mut device = mouse();
        let mut settings = device.modes()[2].defaults.clone();
        settings.speed = 7;
        settings.brightness = 0x32;

        device.set_mode(2, &settings, &[Rgb::new(1, 2, 3)]).unwrap();

        assert_eq!(
            device.link.reports,
            [
                vec![0x07, 0x0B, 1, 1, 2, 3, 0, 0],
                vec![0x07, 0x0A, 0x01, 1, 1, 1, 7, 0x32],
            ]
        );
    }

    #[test]
    fn direct_matches_set_colors_and_off_clears_the_colour() {
        let mut device = mouse();
        let modes = device.modes();

        device
            .set_mode(0, &modes[0].defaults, &[Rgb::new(9, 8, 7)])
            .unwrap();
        device.set_colors(&[Rgb::new(9, 8, 7)]).unwrap();
        device
            .set_mode(3, &modes[3].defaults, &[Rgb::new(9, 8, 7)])
            .unwrap();

        assert_eq!(device.link.reports[..2], device.link.reports[2..4]);
        assert_eq!(device.link.reports[4], [0x07, 0x0B, 1, 0, 0, 0, 0, 0]);
        assert_eq!(device.link.reports[5], [0x07, 0x0A, 0x03, 1, 1, 1, 0, 0]);
        assert!(device.set_mode(4, &modes[0].defaults, &[]).is_err());
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = [Rgb::new(9, 8, 7)];
        let mut fresh = mouse();

        fresh.set_colors(&colors).unwrap();
        // The colour is followed by the Direct mode packet, which ends
        // Breathing and Single Breath
        assert_eq!(fresh.link.reports[1][2], MODE_DIRECT as u8);

        for (index, mode) in mode_list().iter().enumerate() {
            let mut device = mouse();

            device.set_mode(index, &mode.defaults, &colors).unwrap();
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
    fn imports_by_name_and_node() {
        let nodes = [node(Some(1), 0xFF01)];
        let controller = OpenRgbController {
            name: DEVICE_NAME.into(),
            location: "HID: /dev/hidraw5".into(),
            colors: vec![Rgb::new(4, 5, 6)],
            ..OpenRgbController::default()
        };

        assert_eq!(
            import_with(&controller, &nodes).unwrap().id,
            nodes[0].stable_id()
        );
        assert!(import_with(&controller, &[]).is_none());
    }
}
