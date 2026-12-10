// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Clevo laptop lightbar (ITE 8291 rev 0.03, USB 048D:7001) over hidraw.
//!
//! Ported from OpenRGB's `ClevoLightbarController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB; protocol
//! there based on the tuxedo-drivers `ite_8291_lb` module): the detector,
//! the 8-byte feature reports and the "Direct" colour path.
//!
//! Matching (OpenRGB `REGISTER_HID_DETECTOR_PU`): vendor 0x048D, product
//! 0x7001, usage page 0xFF03, usage 0x02, any interface. Detection only
//! opens the node; nothing is sent to the device.
//!
//! Writing colours (`set_colors`) sends two feature reports, as OpenRGB's
//! `DeviceUpdateLEDs` does in its "Direct" mode:
//!
//! 1. colour: `14 00 01 R G B 00 00`;
//! 2. mode: `08 22 <mode 01> <speed> <brightness 100> 01 00 00`, where the
//!    speed byte is OpenRGB's inverted speed `(10 + 1) - speed` with the
//!    Direct mode's speed of 0, i.e. 0x0B. The effect modes use speeds of
//!    1 (fast) to 10 (slow); Direct does not use the value.
//!
//! The lightbar has no save command in this protocol and none is sent.
//!
//! Not ported: the effect modes (Breathing, Wave, Bounce, Marquee, Scan),
//! the brightness-only report and the "Off" sequence, because bootrgb only
//! sets static colours (black is sent as a black Direct colour). The
//! firmware version OpenRGB shows comes from the USB release number, which
//! the hidraw layer does not expose, so it is not reported.

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "clevo_lightbar";

const NAME: &str = "CLEVO Lightbar";
const VENDOR: &str = "CLEVO Computers";

/// ITE Tech vendor id.
const ITE_VID: u16 = 0x048D;
const LIGHTBAR_PID: u16 = 0x7001;
const USAGE_PAGE: u16 = 0xFF03;
const USAGE: u16 = 0x02;

const REPORT_SIZE: usize = 8;

const MODE_DIRECT: u8 = 0x01;
const BRIGHTNESS_MAX: u8 = 100;
const SPEED_MIN: u8 = 1;
const SPEED_MAX: u8 = 10;
/// The speed OpenRGB's Direct mode carries (never set, so 0).
const DIRECT_SPEED: u8 = 0;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ClevoLightbar)]
}

fn is_lightbar(info: &HidDeviceInfo) -> bool {
    info.matches(ITE_VID, LIGHTBAR_PID) && info.has_usage(USAGE_PAGE, USAGE)
}

/// Where feature reports go; the hidraw node, or a recorder in tests.
trait Sink {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
        self.send_feature_report(report).map(|_| ())
    }
}

/// OpenRGB `SetColor`.
fn color_report(color: Rgb) -> [u8; REPORT_SIZE] {
    [0x14, 0x00, 0x01, color.r, color.g, color.b, 0x00, 0x00]
}

/// OpenRGB `SetMode`; `speed` is the user-facing value (1 slow, 10 fast)
/// and is inverted for the protocol.
fn mode_report(mode: u8, brightness: u8, speed: u8) -> [u8; REPORT_SIZE] {
    let inverted_speed = (SPEED_MAX + SPEED_MIN).wrapping_sub(speed);

    [
        0x08,
        0x22,
        mode,
        inverted_speed,
        brightness,
        0x01,
        0x00,
        0x00,
    ]
}

/// What OpenRGB's `DeviceUpdateLEDs` sends in Direct mode.
fn show(sink: &mut dyn Sink, color: Rgb) -> io::Result<()> {
    sink.send_feature(&color_report(color))?;
    sink.send_feature(&mode_report(MODE_DIRECT, BRIGHTNESS_MAX, DIRECT_SPEED))
}

struct ClevoLightbar;

impl Driver for ClevoLightbar {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_lightbar(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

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

            devices.push(Box::new(Lightbar {
                info: build_info(&node),
                io,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;

        import_with(controller, &info)
    }
}

fn import_with(controller: &OpenRgbController, node: &HidDeviceInfo) -> Option<DeviceConfig> {
    if controller.name != NAME || !is_lightbar(node) {
        return None;
    }

    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::LedStrip,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Lightbar", 1)],
    }
}

struct Lightbar {
    info: DeviceInfo,
    io: HidDevice,
}

impl Device for Lightbar {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let Some(&color) = colors.first() else {
            return Err(Error::protocol(format!(
                "{} takes one colour",
                self.info.name
            )));
        };

        show(&mut self.io, color)
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::openrgb;

    #[derive(Default)]
    struct Recorder {
        reports: Vec<Vec<u8>>,
    }

    impl Sink for Recorder {
        fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
            self.reports.push(report.to_vec());
            Ok(())
        }
    }

    fn node(vendor_id: u16, product_id: u16, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: "/dev/hidraw4".into(),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id,
            product_id,
            interface_number: Some(0),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-3/input0".into(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn matches_the_openrgb_registration() {
        assert!(is_lightbar(&node(0x048D, 0x7001, &[(0xFF03, 0x02)])));
        // Other ITE devices and other usages are not the lightbar
        assert!(!is_lightbar(&node(0x048D, 0x5702, &[(0xFF03, 0x02)])));
        assert!(!is_lightbar(&node(0x048D, 0x7001, &[(0xFF03, 0x01)])));
        assert!(!is_lightbar(&node(0x048D, 0x7001, &[(0xFF00, 0x02)])));
        assert!(!is_lightbar(&node(0x046D, 0x7001, &[(0xFF03, 0x02)])));
        // The usage may be one of several on the node
        assert!(is_lightbar(&node(
            0x048D,
            0x7001,
            &[(0x0001, 0x06), (0xFF03, 0x02)]
        )));
    }

    #[test]
    fn colour_report_layout() {
        assert_eq!(
            color_report(Rgb::new(0x11, 0x22, 0x33)),
            [0x14, 0x00, 0x01, 0x11, 0x22, 0x33, 0x00, 0x00]
        );
    }

    #[test]
    fn mode_report_inverts_the_speed() {
        assert_eq!(
            mode_report(0x02, 100, 5),
            [0x08, 0x22, 0x02, 6, 100, 0x01, 0x00, 0x00]
        );
        assert_eq!(mode_report(0x03, 50, 10)[3], 1);
        assert_eq!(mode_report(0x03, 50, 1)[3], 10);
    }

    #[test]
    fn direct_sends_colour_then_mode() {
        let mut recorder = Recorder::default();
        show(&mut recorder, Rgb::new(1, 2, 3)).unwrap();

        assert_eq!(
            recorder.reports,
            [
                vec![0x14, 0x00, 0x01, 1, 2, 3, 0x00, 0x00],
                vec![0x08, 0x22, 0x01, 0x0B, 100, 0x01, 0x00, 0x00],
            ]
        );
    }

    #[test]
    fn info_describes_one_led() {
        let info = build_info(&node(0x048D, 0x7001, &[(0xFF03, 0x02)]));

        assert_eq!(info.name, "CLEVO Lightbar");
        assert_eq!(info.kind, DeviceKind::LedStrip);
        assert_eq!(info.led_count(), 1);
        assert_eq!(info.id, "hid:048d:7001:usb-0000:00:14.0-3");
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "CLEVO Lightbar", "active_mode": 0, "modes": [{"name": "Direct"}],
             "location": "HID: /dev/hidraw4", "colors": [65280]}
        ]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let lightbar = node(0x048D, 0x7001, &[(0xFF03, 0x02)]);

        let config = import_with(&controllers[0], &lightbar).unwrap();
        assert_eq!(config.id, "hid:048d:7001:usb-0000:00:14.0-3");
        assert_eq!(config.colors, vec![Rgb::new(0, 255, 0)]);

        // A node of another device is never mapped
        assert!(import_with(&controllers[0], &node(0x048D, 0x5702, &[(0xFF03, 0x02)])).is_none());
    }
}
