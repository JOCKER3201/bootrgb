// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Ducky RGB keyboards (Shine 7 / One 2 RGB and One 2 RGB TKL) over HID.
//!
//! Ported from OpenRGB's `DuckyKeyboardController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! detectors, the "direct mode" initialisation and the 8-packet colour
//! upload.
//!
//! Detection (OpenRGB `REGISTER_HID_DETECTOR_I`, vendor 0x04D9, USB
//! interface 1): product 0x0348 ("Ducky Shine 7/Ducky One 2 RGB", 132
//! LEDs) and 0x0356 ("Ducky One 2 RGB TKL", 108 LEDs). OpenRGB sends the
//! direct-mode packet while creating the controller; bootrgb sends it
//! right before the first colour upload instead, so detection itself only
//! opens the hidraw node and never writes.
//!
//! The keyboard is one zone ("Keyboard") whose LEDs are the entries of
//! OpenRGB's LED table, in table order; [`LED_NAMES`] holds the key names
//! (OpenRGB's empty names for matrix holes are called "Unused"). Colours are
//! sent as plain R, G, B bytes, one triple per LED. Nothing is ever saved
//! to the keyboard.
//!
//! Lighting modes: OpenRGB's controller has the single mode "Direct" (value
//! 0xFFFF, per-LED colours) and an empty `DeviceUpdateMode()`, so
//! [`Device::modes`] lists just that one and selecting it uploads the
//! colours exactly like [`Device::set_colors`].

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DUCKY_VID: u16 = 0x04D9;
const INTERFACE: u8 = 1;

/// The HID report size OpenRGB writes (report id 0 plus 64 bytes).
const REPORT_LEN: usize = 65;
/// OpenRGB's colour buffer: 155 LEDs of 3 bytes.
const COLOR_BUFFER_LEN: usize = 155 * 3;
const PACKET_DELAY: Duration = Duration::from_millis(2);
/// Value of OpenRGB's "Direct" mode.
const MODE_DIRECT: u32 = 0xFFFF;

/// One keyboard the OpenRGB detector registers.
#[derive(Debug, PartialEq, Eq)]
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    product_id: u16,
    /// Number of LEDs (OpenRGB zone size).
    leds: usize,
}

const MODELS: [Model; 2] = [
    Model {
        name: "Ducky Shine 7/Ducky One 2 RGB",
        product_id: 0x0348,
        leds: 132,
    },
    Model {
        name: "Ducky One 2 RGB TKL",
        product_id: 0x0356,
        leds: 108,
    },
];

/// Key names of the LEDs, in LED order. The TKL uses the first 108.
pub const LED_NAMES: [&str; 132] = [
    "Key: Escape",
    "Key: `",
    "Key: Tab",
    "Key: Caps Lock",
    "Key: Left Shift",
    "Key: Left Control",
    "Unused",
    "Key: 1",
    "Key: Q",
    "Key: A",
    "Key: \\ (ISO)",
    "Key: Left Windows",
    "Key: F1",
    "Key: 2",
    "Key: W",
    "Key: S",
    "Key: Z",
    "Key: Left Alt",
    "Key: F2",
    "Key: 3",
    "Key: E",
    "Key: D",
    "Key: X",
    "Unused",
    "Key: F3",
    "Key: 4",
    "Key: R",
    "Key: F",
    "Key: C",
    "Unused",
    "Key: F4",
    "Key: 5",
    "Key: T",
    "Key: G",
    "Key: V",
    "Unused",
    "Unused",
    "Key: 6",
    "Key: Y",
    "Key: H",
    "Key: B",
    "Key: Space",
    "Key: F5",
    "Key: 7",
    "Key: U",
    "Key: J",
    "Key: N",
    "Unused",
    "Key: F6",
    "Key: 8",
    "Key: I",
    "Key: K",
    "Key: M",
    "Unused",
    "Key: F7",
    "Key: 9",
    "Key: O",
    "Key: L",
    "Key: ,",
    "Unused",
    "Key: F8",
    "Key: 0",
    "Key: P",
    "Key: ;",
    "Key: .",
    "Key: Right Alt",
    "Key: F9",
    "Key: -",
    "Key: [",
    "Key: '",
    "Key: /",
    "Unused",
    "Key: F10",
    "Key: =",
    "Key: ]",
    "Key: #",
    "Unused",
    "Key: Right Windows",
    "Key: F11",
    "Unused",
    "Unused",
    "Unused",
    "Key: Right Shift",
    "Key: Right Fn",
    "Key: F12",
    "Key: Backspace",
    "Key: \\ (ANSI)",
    "Key: Enter",
    "Unused",
    "Key: Right Control",
    "Key: Print Screen",
    "Key: Insert",
    "Key: Delete",
    "Unused",
    "Unused",
    "Key: Left Arrow",
    "Key: Scroll Lock",
    "Key: Home",
    "Key: End",
    "Unused",
    "Key: Up Arrow",
    "Key: Down Arrow",
    "Key: Pause/Break",
    "Key: Page Up",
    "Key: Page Down",
    "Unused",
    "Unused",
    "Key: Right Arrow",
    "Key: Calculator",
    "Key: Num Lock",
    "Key: Number Pad 7",
    "Key: Number Pad 4",
    "Key: Number Pad 1",
    "Key: Number Pad 0",
    "Key: Media Mute",
    "Key: Number Pad /",
    "Key: Number Pad 8",
    "Key: Number Pad 5",
    "Key: Number Pad 2",
    "Unused",
    "Key: Media Volume -",
    "Key: Number Pad *",
    "Key: Number Pad 9",
    "Key: Number Pad 6",
    "Key: Number Pad 3",
    "Key: Number Pad .",
    "Key: Media Volume +",
    "Key: Number Pad -",
    "Key: Number Pad +",
    "Unused",
    "Unused",
    "Key: Number Pad Enter",
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(DuckyKeyboard)]
}

fn model_for(node: &HidDeviceInfo) -> Option<&'static Model> {
    if node.vendor_id != DUCKY_VID || node.interface_number != Some(INTERFACE) {
        return None;
    }

    MODELS
        .iter()
        .find(|model| node.product_id == model.product_id)
}

type Report = [u8; REPORT_LEN];

/// "Initialize Direct Mode": 0x41 0x01.
fn direct_mode_report() -> Report {
    let mut report = [0u8; REPORT_LEN];
    report[0x01] = 0x41;
    report[0x02] = 0x01;
    report
}

fn start_colors_report() -> Report {
    let mut report = [0u8; REPORT_LEN];
    report[0x01] = 0x56;
    report[0x02] = 0x81;
    report[0x05] = 0x01;
    report[0x09] = 0x08;
    report[0x0D..=0x10].fill(0xAA);
    report
}

fn end_colors_report() -> Report {
    let mut report = [0u8; REPORT_LEN];
    report[0x01] = 0x51;
    report[0x02] = 0x28;
    report[0x05] = 0xFF;
    report
}

/// One colour data packet; returns the report and the number of colour
/// bytes it carried (OpenRGB `SendColorDataPacket`).
fn color_data_report(packet_id: u8, color_data: &[u8]) -> (Report, usize) {
    let mut report = [0u8; REPORT_LEN];
    report[0x01] = 0x56;
    report[0x02] = 0x83;
    report[0x03] = packet_id;

    let offset = if packet_id == 0 {
        report[0x05] = 0x01;
        report[0x09] = 0x80;
        report[0x0A] = 0x01;
        report[0x0C] = 0xC1;
        report[0x11..=0x14].fill(0xFF);
        0x19
    } else {
        0x05
    };

    let carried = (REPORT_LEN - offset).min(color_data.len());
    report[offset..offset + carried].copy_from_slice(&color_data[..carried]);
    (report, carried)
}

/// The colour bytes OpenRGB sends: R, G, B per LED, zero-padded to its
/// 465-byte buffer (OpenRGB leaves the tail uninitialised).
fn color_buffer(colors: &[Rgb]) -> [u8; COLOR_BUFFER_LEN] {
    let mut buffer = [0u8; COLOR_BUFFER_LEN];

    for (led, color) in colors.iter().take(COLOR_BUFFER_LEN / 3).enumerate() {
        buffer[led * 3] = color.r;
        buffer[led * 3 + 1] = color.g;
        buffer[led * 3 + 2] = color.b;
    }

    buffer
}

/// All reports of one colour upload, in the order they are sent.
fn upload_reports(colors: &[Rgb]) -> Vec<Report> {
    let buffer = color_buffer(colors);
    let mut data: &[u8] = &buffer;
    let mut reports = vec![start_colors_report()];

    for packet_id in 0..8u8 {
        let (report, carried) = color_data_report(packet_id, data);
        reports.push(report);
        data = &data[carried..];
    }

    reports.push(end_colors_report());
    reports
}

struct DuckyKeyboard;

impl Driver for DuckyKeyboard {
    fn name(&self) -> &'static str {
        "ducky_keyboard"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static Model)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|node| model_for(node).map(|model| (node.clone(), model)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, model) in nodes {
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
                id: node.stable_id(),
                name: model.name.to_string(),
                vendor: "Ducky".to_string(),
                kind: DeviceKind::Keyboard,
                location: node.location(),
                driver: self.name().to_string(),
                zones: vec![ZoneInfo::fixed("Keyboard", model.leds)],
            };

            devices.push(Box::new(Keyboard {
                info,
                io: Box::new(io),
                initialized: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    let model = MODELS.iter().find(|model| model.name == controller.name)?;
    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| {
        node.path.as_os_str() == path
            && node.product_id == model.product_id
            && model_for(node).is_some()
    })?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), model.name, colors))
}

/// Report output, so the upload can be tested without hardware.
trait Output: Send {
    fn send(&mut self, report: &Report) -> io::Result<()>;
}

impl Output for HidDevice {
    fn send(&mut self, report: &Report) -> io::Result<()> {
        self.write(report)?;
        thread::sleep(PACKET_DELAY);
        Ok(())
    }
}

struct Keyboard {
    info: DeviceInfo,
    io: Box<dyn Output>,
    /// Whether the direct-mode packet was sent.
    initialized: bool,
}

impl Device for Keyboard {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        let context = format!("writing the colours to {}", self.info.name);

        if !self.initialized {
            self.io
                .send(&direct_mode_report())
                .map_err(|err| Error::io(context.clone(), err))?;
            self.initialized = true;
        }

        for report in upload_reports(colors) {
            self.io
                .send(&report)
                .map_err(|err| Error::io(context.clone(), err))?;
        }

        Ok(())
    }

    /// OpenRGB: "Direct" only.
    fn modes(&self) -> Vec<ModeInfo> {
        direct_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match direct_modes().get(index) {
            Some(_) => self.set_colors(colors),
            None => Err(Error::unsupported("no such mode")),
        }
    }
}

fn direct_modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::openrgb;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    #[derive(Clone, Default)]
    struct Recorder(Arc<Mutex<Vec<Report>>>);

    impl Output for Recorder {
        fn send(&mut self, report: &Report) -> io::Result<()> {
            self.0.lock().unwrap().push(*report);
            Ok(())
        }
    }

    fn node(vendor_id: u16, product_id: u16, interface: Option<u8>) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input1".to_string(),
            usages: vec![HidUsage {
                page: 0xFF00,
                usage: 1,
            }],
        }
    }

    #[test]
    fn detector_table() {
        let full = node(0x04D9, 0x0348, Some(1));
        let tkl = node(0x04D9, 0x0356, Some(1));

        assert_eq!(model_for(&full).unwrap().leds, 132);
        assert_eq!(model_for(&tkl).unwrap().leds, 108);
        assert!(model_for(&node(0x04D9, 0x0348, Some(0))).is_none());
        assert!(model_for(&node(0x04D9, 0x0348, None)).is_none());
        assert!(model_for(&node(0x04D9, 0x0349, Some(1))).is_none());
        assert!(model_for(&node(0x046D, 0x0348, Some(1))).is_none());
        assert_eq!(full.stable_id(), "hid:04d9:0348:usb-0000:0d:00.0-3");
    }

    #[test]
    fn names_cover_every_led() {
        assert_eq!(LED_NAMES.len(), 132);
        assert_eq!(LED_NAMES[0], "Key: Escape");
        assert_eq!(LED_NAMES[131], "Key: Number Pad Enter");
        assert_eq!(LED_NAMES[127], "Key: Number Pad -");
        assert!(MODELS.iter().all(|model| model.leds <= LED_NAMES.len()));
    }

    #[test]
    fn fixed_packets() {
        let direct = direct_mode_report();
        assert_eq!(&direct[..4], [0x00, 0x41, 0x01, 0x00]);
        assert!(direct[4..].iter().all(|&byte| byte == 0));

        let start = start_colors_report();
        assert_eq!(&start[..4], [0x00, 0x56, 0x81, 0x00]);
        assert_eq!(start[0x05], 0x01);
        assert_eq!(start[0x09], 0x08);
        assert_eq!(&start[0x0D..=0x10], [0xAA; 4]);
        assert_eq!(start[0x11], 0x00);

        let end = end_colors_report();
        assert_eq!(&end[..4], [0x00, 0x51, 0x28, 0x00]);
        assert_eq!(end[0x05], 0xFF);
    }

    #[test]
    fn upload_layout() {
        let colors: Vec<Rgb> = (0..132u8).map(|i| Rgb::new(i, i + 1, i + 2)).collect();
        let reports = upload_reports(&colors);

        // start, 8 data packets, end
        assert_eq!(reports.len(), 10);
        assert_eq!(reports[0][1..3], [0x56, 0x81]);
        assert_eq!(reports[9][1..3], [0x51, 0x28]);

        let first = &reports[1];
        assert_eq!(first[1..4], [0x56, 0x83, 0x00]);
        assert_eq!(first[0x05], 0x01);
        assert_eq!(first[0x09], 0x80);
        assert_eq!(first[0x0A], 0x01);
        assert_eq!(first[0x0C], 0xC1);
        assert_eq!(first[0x11..=0x14], [0xFF; 4]);
        // LED 0 at 0x19, LED 1 right behind it
        assert_eq!(first[0x19..0x1C], [0, 1, 2]);
        assert_eq!(first[0x1C..0x1F], [1, 2, 3]);

        // The first packet carries 40 colour bytes, the next ones 60: the
        // payloads together are the first 460 bytes of the colour buffer
        let mut payload: Vec<u8> = reports[1][0x19..].to_vec();
        assert_eq!(payload.len(), 40);

        for (index, report) in reports[2..9].iter().enumerate() {
            assert_eq!(report[1..4], [0x56, 0x83, index as u8 + 1]);
            payload.extend_from_slice(&report[0x05..]);
        }

        assert_eq!(payload, color_buffer(&colors)[..460]);

        // Colour bytes after the last LED are zero
        assert!(payload[132 * 3..].iter().all(|&byte| byte == 0));
        assert_eq!(payload[131 * 3..132 * 3], [131, 132, 133]);
    }

    #[test]
    fn rejects_a_wrong_colour_count_and_initialises_once() {
        let recorder = Recorder::default();
        let mut keyboard = Keyboard {
            info: DeviceInfo {
                id: "hid:04d9:0356:x".into(),
                name: MODELS[1].name.into(),
                vendor: "Ducky".into(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: "ducky_keyboard".into(),
                zones: vec![ZoneInfo::fixed("Keyboard", 108)],
            },
            io: Box::new(recorder.clone()),
            initialized: false,
        };

        assert!(keyboard.set_colors(&[Rgb::WHITE; 3]).is_err());
        assert!(recorder.0.lock().unwrap().is_empty());

        keyboard.set_colors(&[Rgb::WHITE; 108]).unwrap();
        keyboard.set_colors(&[Rgb::BLACK; 108]).unwrap();

        let sent = recorder.0.lock().unwrap();
        assert_eq!(sent.len(), 1 + 10 + 10);
        assert_eq!(sent[0][1..3], [0x41, 0x01]);
        assert_eq!(sent[11][1..3], [0x56, 0x81]);
        // 324 colour bytes, then padding
        assert_eq!(sent[2][0x19..0x1C], [255, 255, 255]);
        assert_eq!(sent[9][0x05..], [0; 60]);
    }

    fn keyboard(recorder: &Recorder) -> Keyboard {
        Keyboard {
            info: DeviceInfo {
                id: "hid:04d9:0356:x".into(),
                name: MODELS[1].name.into(),
                vendor: "Ducky".into(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: "ducky_keyboard".into(),
                zones: vec![ZoneInfo::fixed("Keyboard", 108)],
            },
            io: Box::new(recorder.clone()),
            initialized: false,
        }
    }

    #[test]
    fn modes_are_direct_only() {
        let recorder = Recorder::default();
        let mut keyboard = keyboard(&recorder);
        let modes = keyboard.modes();

        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0xFFFF);
        assert_eq!(modes[0].flags.bits(), 1 << 5);
        assert_eq!(modes[0].defaults.color_mode, crate::mode::ColorMode::PerLed);
        assert!(keyboard.zone_modes(0).is_empty());

        // Direct does what set_colors does: direct-mode packet, then 10 reports
        let colors = vec![Rgb::new(1, 2, 3); 108];
        keyboard.set_mode(0, &modes[0].defaults, &colors).unwrap();
        assert!(keyboard.set_mode(1, &modes[0].defaults, &colors).is_err());

        let sent = recorder.0.lock().unwrap();
        assert_eq!(sent.len(), 1 + 10);
        assert_eq!(sent[0][1..3], [0x41, 0x01]);
        assert_eq!(sent[2][0x19..0x1C], [1, 2, 3]);
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "Ducky One 2 RGB TKL", "active_mode": 0, "modes": [{"name": "Direct"}],
             "location": "HID: /dev/hidraw5", "colors": [65280, 255]},
            {"name": "Ducky One 3", "location": "HID: /dev/hidraw5", "colors": [1]}
        ]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let nodes = [node(0x04D9, 0x0356, Some(1))];

        let config = import_with(&controllers[0], &nodes).unwrap();
        assert_eq!(config.id, "hid:04d9:0356:usb-0000:0d:00.0-3");
        assert_eq!(
            config.colors,
            vec![Rgb::new(0, 255, 0), Rgb::new(255, 0, 0)]
        );
        assert!(import_with(&controllers[1], &nodes).is_none());
        assert!(import_with(&controllers[0], &[node(0x04D9, 0x0348, Some(1))]).is_none());
    }
}
