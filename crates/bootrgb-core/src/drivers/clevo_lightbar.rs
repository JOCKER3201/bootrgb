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
//! Modes (OpenRGB's seven, in its order): Direct, Breathing, Wave, Bounce,
//! Marquee, Scan and Off. `set_mode` ports `DeviceUpdateMode`: Off sends
//! OpenRGB's four-report turn-off sequence (`12 00 03`, `08 05`, `08 01`,
//! `1A ... 01`, none of them a save command); every other mode sends the
//! colour report first when the mode has per-LED colour (Direct, Breathing,
//! Bounce, Scan), then the mode report with the mode's speed (inverted for
//! the protocol; 0 for modes without speed) and brightness (0 to 100; 0
//! for modes without brightness). Direct honours its brightness setting,
//! which is 100 by default, the value `set_colors` uses.
//!
//! Not ported: the brightness-only report, which OpenRGB never sends. The
//! firmware version OpenRGB shows comes from the USB release number, which
//! the hidraw layer does not expose, so it is not reported.

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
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

const MODE_OFF: u8 = 0x00;
const MODE_DIRECT: u8 = 0x01;
const MODE_BREATHING: u8 = 0x02;
const MODE_WAVE: u8 = 0x03;
const MODE_BOUNCE: u8 = 0x04;
const MODE_MARQUEE: u8 = 0x05;
const MODE_SCAN: u8 = 0x06;

const BRIGHTNESS_MIN: u8 = 0;
const BRIGHTNESS_MAX: u8 = 100;
const SPEED_MIN: u8 = 1;
const SPEED_MAX: u8 = 10;
const SPEED_DEFAULT: u8 = 5;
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

/// OpenRGB `TurnOff`: the four reports of the turn-off sequence.
fn off_reports() -> [[u8; REPORT_SIZE]; 4] {
    [
        [0x12, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x08, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x08, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        [0x1A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01],
    ]
}

/// What OpenRGB's `DeviceUpdateLEDs` sends in Direct mode.
fn show(sink: &mut dyn Sink, color: Rgb) -> io::Result<()> {
    sink.send_feature(&color_report(color))?;
    sink.send_feature(&mode_report(MODE_DIRECT, BRIGHTNESS_MAX, DIRECT_SPEED))
}

/// OpenRGB's mode list (`RGBController_ClevoLightbar`).
fn mode_list() -> Vec<ModeInfo> {
    let (min, max) = (u32::from(BRIGHTNESS_MIN), u32::from(BRIGHTNESS_MAX));
    let brightness = |mode: ModeInfo| mode.with_brightness(min, max, max);
    let effect = |mode: ModeInfo| {
        brightness(mode).with_speed(
            u32::from(SPEED_MIN),
            u32::from(SPEED_MAX),
            u32::from(SPEED_DEFAULT),
        )
    };

    vec![
        brightness(ModeInfo::new("Direct", u32::from(MODE_DIRECT)).with_per_led_colors()),
        effect(ModeInfo::new("Breathing", u32::from(MODE_BREATHING)).with_per_led_colors()),
        effect(ModeInfo::new("Wave", u32::from(MODE_WAVE))),
        effect(ModeInfo::new("Bounce", u32::from(MODE_BOUNCE)).with_per_led_colors()),
        effect(ModeInfo::new("Marquee", u32::from(MODE_MARQUEE))),
        effect(ModeInfo::new("Scan", u32::from(MODE_SCAN)).with_per_led_colors()),
        ModeInfo::new("Off", u32::from(MODE_OFF)),
    ]
}

/// OpenRGB `DeviceUpdateMode` (plus the colour of `DeviceUpdateLEDs` for
/// Direct) for the mode `index` of [`mode_list`].
fn send_mode(
    sink: &mut dyn Sink,
    index: usize,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> Result<(), Error> {
    let modes = mode_list();
    let mode = modes
        .get(index)
        .ok_or_else(|| Error::unsupported(format!("no mode number {index}")))?;
    let value = mode.value as u8;
    let name = &mode.name;

    let result = if value == MODE_OFF {
        off_reports()
            .iter()
            .try_for_each(|report| sink.send_feature(report))
    } else {
        let brightness = if mode.has_brightness() {
            settings.brightness.min(u32::from(BRIGHTNESS_MAX)) as u8
        } else {
            0
        };
        let speed = if mode.has_speed() {
            settings.speed as u8
        } else {
            0
        };

        let colour = if mode.has(ModeFlags::PER_LED_COLOR) {
            colors.first().map(|&color| color_report(color))
        } else {
            None
        };

        colour
            .map_or(Ok(()), |report| sink.send_feature(&report))
            .and_then(|()| sink.send_feature(&mode_report(value, brightness, speed)))
    };

    result.map_err(|err| Error::io(format!("setting the {name} mode"), err))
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

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        send_mode(&mut self.io, index, settings, colors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode};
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

    fn defaults(index: usize) -> ModeSettings {
        mode_list()[index].defaults.clone()
    }

    fn sent(index: usize, settings: &ModeSettings, colors: &[Rgb]) -> Vec<Vec<u8>> {
        let mut recorder = Recorder::default();
        send_mode(&mut recorder, index, settings, colors).unwrap();
        recorder.reports
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();
        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "Breathing",
                "Wave",
                "Bounce",
                "Marquee",
                "Scan",
                "Off"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [1, 2, 3, 4, 5, 6, 0]);

        // Direct: brightness 0..100 (initial 100), no speed
        assert!(!modes[0].has_speed());
        assert_eq!(modes[0].defaults.brightness, 100);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        // Effects: speed 1..10 (initial 5)
        for mode in &modes[1..=5] {
            assert_eq!((mode.speed_min, mode.speed_max), (1, 10));
            assert_eq!(mode.defaults.speed, 5);
            assert!(mode.has_brightness());
        }
        // Per-LED colour only for Direct, Breathing, Bounce and Scan
        let coloured: Vec<bool> = modes
            .iter()
            .map(|mode| mode.has(ModeFlags::PER_LED_COLOR))
            .collect();
        assert_eq!(coloured, [true, true, false, true, false, true, false]);
        // No mode saves
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
        assert!(!modes[6].has_speed() && !modes[6].has_brightness());
    }

    #[test]
    fn direct_mode_equals_the_colour_path() {
        let mut recorder = Recorder::default();
        show(&mut recorder, Rgb::new(1, 2, 3)).unwrap();

        assert_eq!(
            sent(0, &defaults(0), &[Rgb::new(1, 2, 3)]),
            recorder.reports
        );

        // A dimmer Direct keeps the colour and lowers the brightness byte
        let mut settings = defaults(0);
        settings.brightness = 40;
        let reports = sent(0, &settings, &[Rgb::new(1, 2, 3)]);
        assert_eq!(reports[1], [0x08, 0x22, 0x01, 0x0B, 40, 0x01, 0x00, 0x00]);
    }

    #[test]
    fn breathing_sends_colour_then_mode_with_inverted_speed() {
        let mut settings = defaults(1);
        settings.speed = 3;
        settings.brightness = 70;
        let reports = sent(1, &settings, &[Rgb::new(0xAA, 0xBB, 0xCC)]);

        assert_eq!(
            reports,
            [
                vec![0x14, 0x00, 0x01, 0xAA, 0xBB, 0xCC, 0x00, 0x00],
                vec![0x08, 0x22, 0x02, 8, 70, 0x01, 0x00, 0x00],
            ]
        );
    }

    #[test]
    fn wave_and_marquee_send_only_the_mode_report() {
        let mut settings = defaults(2);
        settings.speed = 10;
        let reports = sent(2, &settings, &[Rgb::WHITE]);
        assert_eq!(reports, [vec![0x08, 0x22, 0x03, 1, 100, 0x01, 0x00, 0x00]]);

        let reports = sent(4, &defaults(4), &[Rgb::WHITE]);
        assert_eq!(reports, [vec![0x08, 0x22, 0x05, 6, 100, 0x01, 0x00, 0x00]]);
    }

    #[test]
    fn bounce_and_scan_send_the_colour_first() {
        for (index, value) in [(3, 0x04u8), (5, 0x06)] {
            let reports = sent(index, &defaults(index), &[Rgb::new(1, 2, 3)]);
            assert_eq!(reports.len(), 2);
            assert_eq!(reports[0][0], 0x14);
            assert_eq!(&reports[0][3..6], [1, 2, 3]);
            assert_eq!(reports[1][2], value);
        }
    }

    #[test]
    fn off_runs_the_four_report_sequence() {
        let reports = sent(6, &defaults(6), &[Rgb::WHITE]);

        assert_eq!(
            reports,
            [
                vec![0x12, 0x00, 0x03, 0, 0, 0, 0, 0],
                vec![0x08, 0x05, 0, 0, 0, 0, 0, 0],
                vec![0x08, 0x01, 0, 0, 0, 0, 0, 0],
                vec![0x1A, 0, 0, 0, 0, 0, 0, 0x01],
            ]
        );
    }

    /// The colour path keeps no state: after any mode, `show` sends the same
    /// colour and Direct mode reports as on a fresh device. `Lightbar` wraps a
    /// hidraw node, so the sink-level functions it calls are tested.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = Rgb::new(9, 8, 7);
        let mut fresh = Recorder::default();
        show(&mut fresh, color).unwrap();
        assert_eq!(fresh.reports.len(), 2);
        assert_eq!(fresh.reports[1][2], MODE_DIRECT);

        for (index, mode) in mode_list().iter().enumerate() {
            if mode.value == u32::from(MODE_DIRECT) {
                continue;
            }

            let mut recorder = Recorder::default();
            send_mode(&mut recorder, index, &defaults(index), &[color]).unwrap();
            let before = recorder.reports.len();
            show(&mut recorder, color).unwrap();

            assert_eq!(
                recorder.reports[before..],
                fresh.reports[..],
                "{} must be ended by the next colour write",
                mode.name
            );
        }
    }

    #[test]
    fn unknown_mode_is_unsupported() {
        let mut recorder = Recorder::default();
        assert!(send_mode(&mut recorder, 7, &defaults(0), &[]).is_err());
        assert!(recorder.reports.is_empty());
    }
}
