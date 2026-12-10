// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Valkyrie VK99 and VK99 Pro keyboards (per-key RGB) over hidraw.
//!
//! Ported from OpenRGB release 1.1, `Controllers/ValkyrieKeyboardController`
//! (GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU` with vendor 0x05AC, product 0x024F,
//! usage page 0xFF13, usage 1:
//!
//! - "Valkyrie VK99 Pro": USB interface 3, 98 LEDs;
//! - "Valkyrie VK99": USB interface 2, 102 LEDs.
//!
//! The node is only opened; nothing is sent during detection, so a dry run
//! behaves like a normal run. Vendor 0x05AC is Apple's id, which other
//! keyboards use as well; the interface and the vendor usage page 0xFF13
//! are the only filter, exactly as in OpenRGB.
//!
//! # Writing
//!
//! `set_colors` is the keyboard's only mode ("Direct"), the same
//! sequence as OpenRGB `SendColors`, with 65-byte feature reports (report
//! id 0):
//!
//! 1. initialise: `00 04 20 00 00 00 00 00 00 08 ...`, 1 ms, read the
//!    feature report back, 1 ms;
//! 2. seven data reports of up to 16 LEDs each, `[key code, R, G, B]` per
//!    LED starting at byte 1, 1 ms after each;
//! 3. terminate: an all-zero report, 1 ms, `00 04 02 ...`, 1 ms, read the
//!    feature report back, 1 ms;
//! 4. 33 ms pause.
//!
//! No save command exists in this protocol (OpenRGB marks the device as
//! not saveable) and none is sent.
//!
//! # Lighting modes
//!
//! OpenRGB's controller has exactly one mode, "Direct" (value 0xFFFF, per-LED
//! colours), and its `DeviceUpdateMode` sends nothing, so [`Device::modes`]
//! lists just that and `set_mode` is `set_colors`.
//!
//! # LED layout
//!
//! One zone, "Keyboard": 98 LEDs on the Pro, 102 on the VK99, in OpenRGB's
//! LED order (the order of the key code tables); [`led_names`] lists the
//! names. Skipped from OpenRGB: the matrix maps.

use std::io;
use std::path::Path;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "valkyrie_keyboard";
const VENDOR: &str = "Valkyrie";

/// `VALKYRIE_VID`, `VALKYRIE_99_PRO_PID` and `VALKYRIE_99_NORMAL_PID`.
const VENDOR_ID: u16 = 0x05AC;
const PRODUCT_ID: u16 = 0x024F;
const USAGE_PAGE: u16 = 0xFF13;
const USAGE: u16 = 0x0001;

const REPORT_SIZE: usize = 65;
/// LEDs per data report.
const LEDS_PER_REPORT: usize = 16;
/// Data reports per frame (`for i in 0..=6`).
const DATA_REPORTS: usize = 7;

/// The two models, told apart by the USB interface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Model {
    /// "Valkyrie VK99 Pro", interface 3.
    Pro,
    /// "Valkyrie VK99", interface 2.
    Normal,
}

impl Model {
    fn name(self) -> &'static str {
        match self {
            Model::Pro => "Valkyrie VK99 Pro",
            Model::Normal => "Valkyrie VK99",
        }
    }

    fn interface(self) -> u8 {
        match self {
            Model::Pro => 3,
            Model::Normal => 2,
        }
    }

    fn key_codes(self) -> &'static [u8] {
        match self {
            Model::Pro => &KEY_CODES_99,
            Model::Normal => &KEY_CODES_103,
        }
    }

    fn led_names(self) -> &'static [&'static str] {
        match self {
            Model::Pro => &LED_NAMES_99,
            Model::Normal => &LED_NAMES_103,
        }
    }

    fn led_count(self) -> usize {
        self.key_codes().len()
    }
}

/// `key_code_99`: the key code of each LED of the VK99 Pro.
const KEY_CODES_99: [u8; 98] = [
    0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x77, //
    0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F, 0x67, //
    0x74, 0x20, 0x21, 0x22, 0x7A, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x2B, 0x2C, 0x2D, //
    0x2E, 0x2F, 0x30, 0x31, 0x43, 0x76, 0x32, 0x33, 0x34, 0x7B, 0x37, 0x38, 0x39, 0x3A, //
    0x3B, 0x3C, 0x3D, 0x3E, 0x3F, 0x40, 0x41, 0x42, 0x55, 0x79, 0x44, 0x45, 0x46, 0x49, //
    0x4A, 0x4B, 0x4C, 0x4D, 0x4E, 0x4F, 0x50, 0x51, 0x52, 0x53, 0x54, 0x65, 0x56, 0x57, //
    0x58, 0x6A, 0x5B, 0x5C, 0x5D, 0x5E, 0x5F, 0x60, 0x62, 0x63, 0x64, 0x66, 0x68, 0x69,
];

/// `key_code_103`: the key code of each LED of the VK99.
const KEY_CODES_103: [u8; 102] = [
    0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x77, 0x70,
    0x73, //
    0x75, 0x78, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F,
    0x67, //
    0x74, 0x20, 0x21, 0x22, 0x7A, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x2B, 0x2C, 0x2D, 0x2E,
    0x2F, //
    0x30, 0x31, 0x43, 0x76, 0x32, 0x33, 0x34, 0x7B, 0x37, 0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D,
    0x3E, //
    0x3F, 0x40, 0x41, 0x42, 0x55, 0x79, 0x44, 0x45, 0x46, 0x49, 0x4A, 0x4B, 0x4C, 0x4D, 0x4E,
    0x4F, //
    0x50, 0x51, 0x52, 0x53, 0x54, 0x65, 0x56, 0x57, 0x58, 0x6A, 0x5B, 0x5C, 0x5D, 0x5E, 0x5F,
    0x60, //
    0x62, 0x63, 0x64, 0x66, 0x68, 0x69,
];

/// `led_names`: the LEDs of the VK99 Pro.
const LED_NAMES_99: [&str; 98] = [
    "Key: Escape",
    "Key: F1",
    "Key: F2",
    "Key: F3",
    "Key: F4",
    "Key: F5",
    "Key: F6",
    "Key: F7",
    "Key: F8",
    "Key: F9",
    "Key: F10",
    "Key: F11",
    "Key: F12",
    "Key: Delete",
    "Key: `",
    "Key: 1",
    "Key: 2",
    "Key: 3",
    "Key: 4",
    "Key: 5",
    "Key: 6",
    "Key: 7",
    "Key: 8",
    "Key: 9",
    "Key: 0",
    "Key: -",
    "Key: +",
    "Key: Backspace",
    "Key: Insert",
    "Key: Num Lock",
    "Key: Number Pad /",
    "Key: Number Pad *",
    "Key: Number Pad -",
    "Key: Tab",
    "Key: Q",
    "Key: W",
    "Key: E",
    "Key: R",
    "Key: T",
    "Key: Y",
    "Key: U",
    "Key: I",
    "Key: O",
    "Key: P",
    "Key: [",
    "Key: ]",
    "Key: \\",
    "Key: Page Up",
    "Key: Number Pad 7",
    "Key: Number Pad 8",
    "Key: Number Pad 9",
    "Key: Number Pad +",
    "Key: Caps Lock",
    "Key: A",
    "Key: S",
    "Key: D",
    "Key: F",
    "Key: G",
    "Key: H",
    "Key: J",
    "Key: K",
    "Key: L",
    "Key: ;",
    "Key: '",
    "Key: Enter",
    "Key: Page Down",
    "Key: Number Pad 4",
    "Key: Number Pad 5",
    "Key: Number Pad 6",
    "Key: Left Shift",
    "Key: Z",
    "Key: X",
    "Key: C",
    "Key: V",
    "Key: B",
    "Key: N",
    "Key: M",
    "Key: ,",
    "Key: .",
    "Key: /",
    "Key: Right Shift",
    "Key: Up Arrow",
    "Key: Number Pad 1",
    "Key: Number Pad 2",
    "Key: Number Pad 3",
    "Key: Number Pad Enter",
    "Key: Left Control",
    "Key: Left Windows",
    "Key: Left Alt",
    "Key: Space",
    "Key: Right Alt",
    "Key: Right Fn",
    "Key: Right Control",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Right Arrow",
    "Key: Number Pad 0",
    "Key: Number Pad .",
];

/// `normal_led_names`: the LEDs of the VK99.
const LED_NAMES_103: [&str; 102] = [
    "Key: Escape",
    "Key: F1",
    "Key: F2",
    "Key: F3",
    "Key: F4",
    "Key: F5",
    "Key: F6",
    "Key: F7",
    "Key: F8",
    "Key: F9",
    "Key: F10",
    "Key: F11",
    "Key: F12",
    "Key: Delete",
    "Key: Print Screen",
    "Key: Pause/Break",
    "Key: Home",
    "Key: End",
    "Key: `",
    "Key: 1",
    "Key: 2",
    "Key: 3",
    "Key: 4",
    "Key: 5",
    "Key: 6",
    "Key: 7",
    "Key: 8",
    "Key: 9",
    "Key: 0",
    "Key: -",
    "Key: +",
    "Key: Backspace",
    "Key: Insert",
    "Key: Num Lock",
    "Key: Number Pad /",
    "Key: Number Pad *",
    "Key: Number Pad -",
    "Key: Tab",
    "Key: Q",
    "Key: W",
    "Key: E",
    "Key: R",
    "Key: T",
    "Key: Y",
    "Key: U",
    "Key: I",
    "Key: O",
    "Key: P",
    "Key: [",
    "Key: ]",
    "Key: \\",
    "Key: Page Up",
    "Key: Number Pad 7",
    "Key: Number Pad 8",
    "Key: Number Pad 9",
    "Key: Number Pad +",
    "Key: Caps Lock",
    "Key: A",
    "Key: S",
    "Key: D",
    "Key: F",
    "Key: G",
    "Key: H",
    "Key: J",
    "Key: K",
    "Key: L",
    "Key: ;",
    "Key: '",
    "Key: Enter",
    "Key: Page Down",
    "Key: Number Pad 4",
    "Key: Number Pad 5",
    "Key: Number Pad 6",
    "Key: Left Shift",
    "Key: Z",
    "Key: X",
    "Key: C",
    "Key: V",
    "Key: B",
    "Key: N",
    "Key: M",
    "Key: ,",
    "Key: .",
    "Key: /",
    "Key: Right Shift",
    "Key: Up Arrow",
    "Key: Number Pad 1",
    "Key: Number Pad 2",
    "Key: Number Pad 3",
    "Key: Number Pad Enter",
    "Key: Left Control",
    "Key: Left Windows",
    "Key: Left Alt",
    "Key: Space",
    "Key: Right Alt",
    "Key: Right Fn",
    "Key: Right Control",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Right Arrow",
    "Key: Number Pad 0",
    "Key: Number Pad .",
];

/// The names of the LEDs of a model, in colour order.
pub fn led_names(pro: bool) -> Vec<&'static str> {
    let model = if pro { Model::Pro } else { Model::Normal };
    model.led_names().to_vec()
}

/// The report data of `SendInitializeColorPacket`'s write.
fn initialize_report() -> [u8; REPORT_SIZE] {
    let mut report = [0u8; REPORT_SIZE];
    report[1] = 0x04;
    report[2] = 0x20;
    report[9] = 0x08;
    report
}

/// The second report of `SendTerminateColorPacket`.
fn terminate_report() -> [u8; REPORT_SIZE] {
    let mut report = [0u8; REPORT_SIZE];
    report[1] = 0x04;
    report[2] = 0x02;
    report
}

/// The seven data reports of `SendColors`: LED `n` of report `i` is LED
/// `16 * i + n`, `[key code, R, G, B]` from byte 1.
fn data_reports(model: Model, colors: &[Rgb]) -> Vec<[u8; REPORT_SIZE]> {
    let codes = model.key_codes();
    let leds = model.led_count();

    (0..DATA_REPORTS)
        .map(|report_index| {
            let first = report_index * LEDS_PER_REPORT;
            let count = leds.saturating_sub(first).min(LEDS_PER_REPORT);
            let mut report = [0u8; REPORT_SIZE];

            for index in 0..count {
                let led = first + index;
                report[index * 4 + 1] = codes[led];
                report[index * 4 + 2] = colors[led].r;
                report[index * 4 + 3] = colors[led].g;
                report[index * 4 + 4] = colors[led].b;
            }

            report
        })
        .collect()
}

/// Feature-report access, so the write sequence can be tested.
trait Sink {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()>;
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
    fn pause(&mut self, duration: Duration);
}

impl Sink for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
        self.send_feature_report(data).map(|_| ())
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

struct ValkyrieDevice<S: Sink> {
    info: DeviceInfo,
    model: Model,
    sink: S,
}

impl<S: Sink> ValkyrieDevice<S> {
    fn pause_ms(&mut self, millis: u64) {
        self.sink.pause(Duration::from_millis(millis));
    }

    /// Sends a report, waits 1 ms, reads the feature report back (the
    /// answer is not used, OpenRGB ignores it as well) and waits again.
    fn send_and_read(&mut self, report: &[u8; REPORT_SIZE]) -> io::Result<()> {
        self.sink.send_feature(report)?;
        self.pause_ms(1);

        let mut answer = [0u8; REPORT_SIZE];
        // OpenRGB ignores the result of the read-back.
        let _ = self.sink.get_feature(&mut answer);
        self.pause_ms(1);

        Ok(())
    }

    fn send_frame(&mut self, colors: &[Rgb]) -> io::Result<()> {
        self.send_and_read(&initialize_report())?;

        for report in data_reports(self.model, colors) {
            self.sink.send_feature(&report)?;
            self.pause_ms(1);
        }

        self.sink.send_feature(&[0u8; REPORT_SIZE])?;
        self.pause_ms(1);
        self.send_and_read(&terminate_report())?;
        self.pause_ms(33);

        Ok(())
    }
}

impl<S: Sink + Send> Device for ValkyrieDevice<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let leds = self.model.led_count();

        if colors.len() != leds {
            return Err(Error::config(format!(
                "{}: expected {leds} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        self.send_frame(colors)
            .map_err(|err| Error::io(format!("writing the colours of {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        valkyrie_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        if index != 0 {
            return Err(Error::unsupported(format!(
                "{}: no mode {index}",
                self.info.name
            )));
        }

        // OpenRGB's `DeviceUpdateMode` is empty; "Direct" is the colours.
        self.set_colors(colors)
    }
}

/// The mode list of `RGBController_ValkyrieKeyboard`: "Direct" only.
fn valkyrie_modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0xFFFF).with_per_led_colors()]
}

/// The model of a matching node.
fn model_of(info: &HidDeviceInfo) -> Option<Model> {
    if !info.matches(VENDOR_ID, PRODUCT_ID) || !info.has_usage(USAGE_PAGE, USAGE) {
        return None;
    }

    [Model::Pro, Model::Normal]
        .into_iter()
        .find(|model| info.interface_number == Some(model.interface()))
}

fn device_info(id: String, model: Model, location: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: model.name().to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location,
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", model.led_count())],
    }
}

/// `base`, or `base#2`, `base#3`, ... when an earlier device took it.
fn unique_id(devices: &[Box<dyn Device>], base: String) -> String {
    let prefix = format!("{base}#");
    let taken = devices
        .iter()
        .filter(|device| device.info().id == base || device.info().id.starts_with(&prefix))
        .count();

    if taken == 0 {
        base
    } else {
        format!("{base}#{}", taken + 1)
    }
}

struct ValkyrieKeyboardDriver;

impl Driver for ValkyrieKeyboardDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<(HidDeviceInfo, Model)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|info| model_of(info).map(|model| (info.clone(), model)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (info, model) in &candidates {
            let path = info.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let hid = match info.open() {
                Ok(hid) => hid,
                Err(err) => {
                    ctx.log(format!("{path}: cannot open: {err}"));
                    continue;
                }
            };

            let id = unique_id(&devices, info.stable_id());
            devices.push(Box::new(ValkyrieDevice {
                info: device_info(id, *model, info.location()),
                model: *model,
                sink: hid,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB "Valkyrie VK99 (Pro)" controller to the node its
/// location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR {
        return None;
    }

    let path = Path::new(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path.as_path() == path && model_of(node).is_some())?;
    let model = model_of(node)?;

    if controller.name != model.name() {
        return None;
    }

    // Direct is the only mode, so the stored per-LED colours are the state.
    let colors = controller.effective_colors();

    (colors.len() == model.led_count())
        .then(|| DeviceConfig::new(node.stable_id(), model.name(), colors))
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ValkyrieKeyboardDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dmi::DmiInfo;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, ColorMode, ModeChoice};
    use crate::openrgb::OpenRgbMode;
    use std::path::PathBuf;

    fn node(path: &str, interface: u8, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: format!("usb-0000:0d:00.0-6/input{interface}"),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[derive(Debug, PartialEq, Eq)]
    enum Sent {
        Feature(Vec<u8>),
        Read,
        Pause(u64),
    }

    #[derive(Default)]
    struct Recorder {
        sent: Vec<Sent>,
    }

    impl Sink for Recorder {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
            self.sent.push(Sent::Feature(data.to_vec()));
            Ok(())
        }

        fn get_feature(&mut self, _buffer: &mut [u8]) -> io::Result<usize> {
            self.sent.push(Sent::Read);
            Ok(REPORT_SIZE)
        }

        fn pause(&mut self, duration: Duration) {
            self.sent.push(Sent::Pause(duration.as_millis() as u64));
        }
    }

    fn device(model: Model) -> ValkyrieDevice<Recorder> {
        ValkyrieDevice {
            info: device_info("hid:05ac:024f:x".into(), model, String::new()),
            model,
            sink: Recorder::default(),
        }
    }

    #[test]
    fn the_only_mode_is_direct() {
        let modes = valkyrie_modes();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0xFFFF);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert!(modes[0].flags == crate::mode::ModeFlags::PER_LED_COLOR);

        for model in [Model::Pro, Model::Normal] {
            assert_eq!(device(model).modes(), modes);
        }
    }

    #[test]
    fn direct_mode_sends_what_set_colors_sends() {
        for model in [Model::Pro, Model::Normal] {
            let colors: Vec<Rgb> = (0..model.led_count())
                .map(|i| Rgb::new(i as u8, 2 * i as u8, 3))
                .collect();

            let mut by_colors = device(model);
            by_colors.set_colors(&colors).unwrap();

            let mut by_mode = device(model);
            let modes = by_mode.modes();
            let settings = modes[0].settings(&ModeChoice::new("Direct"));
            by_mode.set_mode(0, &settings, &colors).unwrap();

            assert!(!by_colors.sink.sent.is_empty());
            assert_eq!(by_mode.sink.sent, by_colors.sink.sent);

            let mut bad = device(model);
            assert!(bad.set_mode(1, &settings, &colors).is_err());
            assert!(bad.set_mode(0, &settings, &colors[1..]).is_err());
            assert!(bad.sink.sent.is_empty());
        }
    }

    #[test]
    fn model_follows_the_interface() {
        assert_eq!(
            model_of(&node("/dev/hidraw4", 3, 0xFF13, 1)),
            Some(Model::Pro)
        );
        assert_eq!(
            model_of(&node("/dev/hidraw4", 2, 0xFF13, 1)),
            Some(Model::Normal)
        );
        assert_eq!(model_of(&node("/dev/hidraw4", 1, 0xFF13, 1)), None);
        assert_eq!(model_of(&node("/dev/hidraw4", 3, 0xFF13, 2)), None);
        assert_eq!(model_of(&node("/dev/hidraw4", 3, 0xFF60, 1)), None);

        let mut other = node("/dev/hidraw4", 3, 0xFF13, 1);
        other.product_id = 0x024E;
        assert_eq!(model_of(&other), None);
        let mut other = node("/dev/hidraw4", 3, 0xFF13, 1);
        other.vendor_id = 0x05AD;
        assert_eq!(model_of(&other), None);
    }

    #[test]
    fn tables_are_consistent() {
        assert_eq!(Model::Pro.led_count(), 98);
        assert_eq!(Model::Normal.led_count(), 102);
        assert_eq!(led_names(true).len(), 98);
        assert_eq!(led_names(false).len(), 102);

        for model in [Model::Pro, Model::Normal] {
            let mut codes = model.key_codes().to_vec();
            codes.sort_unstable();
            codes.dedup();
            assert_eq!(codes.len(), model.led_count(), "{model:?} key codes");

            let mut names = model.led_names().to_vec();
            names.sort_unstable();
            names.dedup();
            assert_eq!(names.len(), model.led_count(), "{model:?} names");
        }

        assert_eq!(led_names(true)[0], "Key: Escape");
        assert_eq!(led_names(true)[13], "Key: Delete");
        assert_eq!(led_names(true)[97], "Key: Number Pad .");
        assert_eq!(led_names(false)[14], "Key: Print Screen");
        assert_eq!(led_names(false)[101], "Key: Number Pad .");
        assert_eq!(led_names(false)[30], "Key: +");
    }

    #[test]
    fn data_reports_pack_sixteen_leds_each() {
        let colors: Vec<Rgb> = (0..98u8)
            .map(|i| Rgb::new(i, i + 100, i.wrapping_add(200)))
            .collect();
        let reports = data_reports(Model::Pro, &colors);

        assert_eq!(reports.len(), 7);
        assert!(reports
            .iter()
            .all(|report| report.len() == 65 && report[0] == 0));

        // LED 0: Escape, key code 0x01.
        assert_eq!(reports[0][1..5], [0x01, 0, 100, 200]);
        // LED 15 is the last of the first report: key code 0x14 (index 15).
        assert_eq!(reports[0][61..65], [KEY_CODES_99[15], 15, 115, 215]);
        // LED 16 starts the second report.
        assert_eq!(reports[1][1..5], [KEY_CODES_99[16], 16, 116, 216]);
        // Report 6 carries LEDs 96 and 97 only.
        assert_eq!(reports[6][1..5], [KEY_CODES_99[96], 96, 196, 40]);
        assert_eq!(reports[6][5..9], [KEY_CODES_99[97], 97, 197, 41]);
        assert!(reports[6][9..].iter().all(|&byte| byte == 0));

        // The VK99 fills the last report with six LEDs.
        let colors = vec![Rgb::new(1, 2, 3); 102];
        let reports = data_reports(Model::Normal, &colors);
        assert_eq!(reports[6][21..25], [KEY_CODES_103[101], 1, 2, 3]);
        assert!(reports[6][25..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn control_reports() {
        let init = initialize_report();
        assert_eq!(init.len(), 65);
        assert_eq!(init[..11], [0, 0x04, 0x20, 0, 0, 0, 0, 0, 0, 0x08, 0]);

        let end = terminate_report();
        assert_eq!(end[..4], [0, 0x04, 0x02, 0]);
        assert!(end[3..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn frame_sequence_matches_send_colors() {
        let mut device = device(Model::Pro);
        let colors = vec![Rgb::new(9, 8, 7); 98];

        device.set_colors(&colors).unwrap();

        let mut expected = vec![
            Sent::Feature(initialize_report().to_vec()),
            Sent::Pause(1),
            Sent::Read,
            Sent::Pause(1),
        ];
        for report in data_reports(Model::Pro, &colors) {
            expected.push(Sent::Feature(report.to_vec()));
            expected.push(Sent::Pause(1));
        }
        expected.extend([
            Sent::Feature(vec![0; 65]),
            Sent::Pause(1),
            Sent::Feature(terminate_report().to_vec()),
            Sent::Pause(1),
            Sent::Read,
            Sent::Pause(1),
            Sent::Pause(33),
        ]);

        assert_eq!(device.sink.sent, expected);
        assert!(device.set_colors(&colors[..10]).is_err());
    }

    #[test]
    fn unopenable_node_is_logged_not_fatal() {
        let mut ctx = DetectContext::with_parts(
            Vec::new(),
            vec![node("/nonexistent/hidraw99", 2, 0xFF13, 1)],
            DmiInfo::default(),
            true,
        );

        assert!(ValkyrieKeyboardDriver.detect(&mut ctx).is_empty());
        assert!(ctx
            .messages()
            .iter()
            .any(|line| line.contains("cannot open")));
    }

    fn controller(name: &str, colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: name.to_string(),
            vendor: VENDOR.to_string(),
            location: "HID: /dev/hidraw4".to_string(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: "Direct".to_string(),
                colors: vec![],
            }],
            colors,
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_the_model_of_the_node() {
        let nodes = vec![node("/dev/hidraw4", 3, 0xFF13, 1)];
        let colors = vec![Rgb::new(1, 2, 3); 98];

        let config = import_with(&controller("Valkyrie VK99 Pro", colors.clone()), &nodes).unwrap();
        assert_eq!(config.id, nodes[0].stable_id());
        assert_eq!(config.colors, colors);

        assert!(import_with(&controller("Valkyrie VK99", colors.clone()), &nodes).is_none());
        assert!(import_with(
            &controller("Valkyrie VK99 Pro", vec![Rgb::BLACK; 102]),
            &nodes
        )
        .is_none());
        assert!(import_with(&controller("Valkyrie VK99 Pro", colors), &[]).is_none());
    }
}
