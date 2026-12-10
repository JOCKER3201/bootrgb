// SPDX-License-Identifier: GPL-2.0-or-later
//
//! MNT Reform and MNT Pocket Reform keyboards (per-key RGB over a raw HID
//! output report).
//!
//! Ported from OpenRGB release 1.1, `Controllers/MNTKeyboardController`
//! (Christian Heller).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU` for `1209:6d02` (MNT Reform) and
//! `1209:6d06` (MNT Pocket Reform), USB interface 0, usage page 0x01 (Generic
//! Desktop), usage 0x06 (Keyboard). The node is only opened; nothing is
//! written. OpenRGB additionally paints the keyboard white as soon as it
//! is detected; bootrgb does not, the first write is the first
//! [`Device::set_colors`].
//!
//! # Protocol
//!
//! One output report per matrix row, `xXRGB <row> <B G R> * columns`, sent
//! with `hid_write` semantics: the first byte (`'x'`, 0x78) is passed to
//! hidraw as it is, exactly like OpenRGB does. The matrix has 6 rows and
//! 14 (Reform) or 12 (Pocket Reform) columns, so the single `Keyboard` zone
//! has 84 or 72 LEDs in row-major order. Positions without a key (and the
//! Pocket Reform's trackball buttons) are LEDs too, because every position
//! has a colour in the report; their names are empty or the button names
//! OpenRGB uses. The keyboard has no hardware effects and no direct-mode
//! switch, so the one OpenRGB mode (`Direct`, per-LED colours, no
//! parameters) is the only one; `DeviceUpdateMode` is empty there.
//!
//! Never sent: anything else; the keyboard firmware needs no commit.

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "mnt_reform";
const VENDOR: &str = "MNT Research";

/// OpenRGB `KBD_VID`.
const VENDOR_ID: u16 = 0x1209;
/// OpenRGB `KBD_INTERFACE`.
const INTERFACE: u8 = 0;
/// OpenRGB `HID_USAGE_PAGE_DESKTOP` / `HID_USAGE_DESKTOP_KEYBOARD`.
const USAGE_PAGE: u16 = 0x01;
const USAGE: u16 = 0x06;

/// OpenRGB `KBD_ROWS`.
const ROWS: usize = 6;
const COLOR_SIZE: usize = 3;
/// OpenRGB `CMD_PREFIX`.
const COMMAND_PREFIX: &[u8; 5] = b"xXRGB";

/// A keyboard model of the family.
#[derive(Clone, Copy, Debug)]
pub struct Model {
    pub name: &'static str,
    pub product_id: u16,
    /// OpenRGB `KBD_COLS_REFORM` / `KBD_COLS_POCKET_REFORM`.
    pub columns: usize,
    /// One name per LED, row-major (OpenRGB `led_names_*`).
    pub led_names: &'static [&'static str],
}

impl Model {
    pub fn led_count(&self) -> usize {
        ROWS * self.columns
    }
}

/// The two keyboards OpenRGB registers.
pub static MODELS: [Model; 2] = [
    Model {
        name: "MNT Reform Keyboard",
        product_id: 0x6D02,
        columns: 14,
        led_names: &REFORM_LED_NAMES,
    },
    Model {
        name: "MNT Pocket Reform Keyboard",
        product_id: 0x6D06,
        columns: 12,
        led_names: &POCKET_LED_NAMES,
    },
];

/// LED names of the Reform, row-major (OpenRGB `led_names_MNTReform`).
pub const REFORM_LED_NAMES: [&str; 84] = [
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
    "Key: Power",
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
    "Key: =",
    "Key: Backspace",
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
    "Key: \\ (ANSI)",
    "Key: Left Control",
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
    "",
    "Key: Left Shift",
    "Key: Delete",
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
    "Key: Up Arrow",
    "Key: Right Shift",
    "Key: Left Fn",
    "Key: Left Windows",
    "Key: Left Alt",
    "Key: Space",
    "Key: Space",
    "Key: Space",
    "Key: Right Alt",
    "Key: Right Control",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Right Arrow",
    "",
    "",
    "",
];

/// LED names of the Pocket Reform (OpenRGB `led_names_MNTPocketReform`).
pub const POCKET_LED_NAMES: [&str; 72] = [
    "Key: Escape",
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
    "Key: Backspace",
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
    "Key: ;",
    "Key: Left Control",
    "Key: A",
    "Key: S",
    "Key: D",
    "Key: F",
    "Key: G",
    "Key: H",
    "Key: J",
    "Key: K",
    "Key: L",
    "Key: '",
    "Key: Enter",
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
    "Key: Up Arrow",
    "Key: Right Alt",
    "Key: Left Fn",
    "Key: Left Windows",
    "Key: Left Alt",
    "Key: \\",
    "Key: =",
    "Key: Space",
    "Key: Space",
    "Key: -",
    "Key: /",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Right Arrow",
    "",
    "",
    "",
    "Key: Left Button",
    "Key: Scroll Mode",
    "",
    "",
    "",
    "",
    "Key: Middle Button",
    "Key: Right Button",
    "",
];

/// Where output reports go; a mock in the tests.
trait ReportSink: Send {
    fn write_report(&mut self, report: &[u8]) -> io::Result<()>;
}

impl ReportSink for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<()> {
        self.write(report).map(|_| ())
    }
}

/// The report for one matrix row (OpenRGB `SendColorMatrix`): prefix, row
/// index and the row's colours in blue, green, red order.
fn row_report(row: usize, colors: &[Rgb]) -> Vec<u8> {
    let mut report = Vec::with_capacity(COMMAND_PREFIX.len() + 1 + colors.len() * COLOR_SIZE);

    report.extend_from_slice(COMMAND_PREFIX);
    report.push(row as u8);

    for color in colors {
        report.extend_from_slice(&[color.b, color.g, color.r]);
    }

    report
}

struct MntKeyboard {
    info: DeviceInfo,
    columns: usize,
    sink: Box<dyn ReportSink>,
}

impl Device for MntKeyboard {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let expected = ROWS * self.columns;

        if colors.len() != expected {
            return Err(Error::protocol(format!(
                "{}: expected {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        for (row, row_colors) in colors.chunks(self.columns).enumerate() {
            self.sink
                .write_report(&row_report(row, row_colors))
                .map_err(|err| Error::io(format!("{}: writing row {row}", self.info.name), err))?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        vec![direct_mode()]
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{}: no lighting mode {index}",
                self.info.name
            ))),
        }
    }
}

/// OpenRGB's only mode, `Direct` (its value is never set in OpenRGB, so 0; `DeviceUpdateMode` is empty).
fn direct_mode() -> ModeInfo {
    ModeInfo::new("Direct", 0).with_per_led_colors()
}

/// The model a hidraw node belongs to, using the exact OpenRGB match:
/// vendor/product, interface 0 and the desktop keyboard usage.
fn model_of(info: &HidDeviceInfo) -> Option<&'static Model> {
    if info.interface_number != Some(INTERFACE) || !info.has_usage(USAGE_PAGE, USAGE) {
        return None;
    }

    MODELS
        .iter()
        .find(|model| info.matches(VENDOR_ID, model.product_id))
}

fn device_info(model: &Model, id: String, location: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: model.name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location,
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", model.led_count())],
    }
}

struct MntReformDriver;

impl Driver for MntReformDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<(HidDeviceInfo, &'static Model)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|info| model_of(info).map(|model| (info.clone(), model)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (info, model) in candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let device = match info.open() {
                Ok(device) => device,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let base_id = info.stable_id();
            let taken = devices
                .iter()
                .filter(|known| {
                    known.info().id == base_id
                        || known.info().id.starts_with(&format!("{base_id}#"))
                })
                .count();
            let id = if taken == 0 {
                base_id
            } else {
                format!("{base_id}#{}", taken + 1)
            };

            devices.push(Box::new(MntKeyboard {
                info: device_info(model, id, info.location()),
                columns: model.columns,
                sink: Box::new(device),
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let model = MODELS.iter().find(|model| model.name == controller.name)?;
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;

        if model_of(&info)?.product_id != model.product_id {
            return None;
        }

        let colors = controller.effective_colors();

        (!colors.is_empty())
            .then(|| DeviceConfig::new(info.stable_id(), controller.name.clone(), colors))
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(MntReformDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode, ModeChoice, ModeFlags};
    use std::sync::{Arc, Mutex};

    #[derive(Clone, Default)]
    struct Recorder(Arc<Mutex<Vec<Vec<u8>>>>);

    impl ReportSink for Recorder {
        fn write_report(&mut self, report: &[u8]) -> io::Result<()> {
            self.0.lock().unwrap().push(report.to_vec());
            Ok(())
        }
    }

    fn node(product_id: u16, interface: Option<u8>, usage: (u16, u16)) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: "MNT Research MNT Reform Keyboard".to_string(),
            manufacturer: "MNT Research".to_string(),
            product: "MNT Reform Keyboard".to_string(),
            physical_path: "usb-0000:00:14.0-3/input0".to_string(),
            usages: vec![HidUsage {
                page: usage.0,
                usage: usage.1,
            }],
        }
    }

    #[test]
    fn name_tables_match_the_matrix_sizes() {
        for model in &MODELS {
            assert_eq!(model.led_names.len(), model.led_count(), "{}", model.name);
        }

        assert_eq!(MODELS[0].led_count(), 84);
        assert_eq!(MODELS[1].led_count(), 72);
        assert_eq!(REFORM_LED_NAMES[0], "Key: Escape");
        // Unused matrix position of the Reform's row 3.
        assert_eq!(REFORM_LED_NAMES[55], "");
        assert_eq!(POCKET_LED_NAMES[63], "Key: Left Button");
    }

    #[test]
    fn matches_what_openrgb_registers() {
        let reform = node(0x6D02, Some(0), (0x01, 0x06));
        let pocket = node(0x6D06, Some(0), (0x01, 0x06));

        assert_eq!(model_of(&reform).unwrap().name, "MNT Reform Keyboard");
        assert_eq!(model_of(&pocket).unwrap().columns, 12);
        assert!(model_of(&node(0x6D02, Some(1), (0x01, 0x06))).is_none());
        assert!(model_of(&node(0x6D02, None, (0x01, 0x06))).is_none());
        assert!(model_of(&node(0x6D02, Some(0), (0x01, 0x02))).is_none());
        assert!(model_of(&node(0x6D03, Some(0), (0x01, 0x06))).is_none());
    }

    #[test]
    fn row_reports_are_bgr() {
        let report = row_report(3, &[Rgb::new(0x11, 0x22, 0x33), Rgb::new(0xAA, 0xBB, 0xCC)]);

        assert_eq!(
            report,
            [b'x', b'X', b'R', b'G', b'B', 3, 0x33, 0x22, 0x11, 0xCC, 0xBB, 0xAA]
        );
    }

    #[test]
    fn sends_one_report_per_row() {
        let recorder = Recorder::default();
        let model = &MODELS[1];
        let mut keyboard = MntKeyboard {
            info: device_info(model, "hid:test".into(), String::new()),
            columns: model.columns,
            sink: Box::new(recorder.clone()),
        };
        let colors: Vec<Rgb> = (0..72).map(|index| Rgb::new(index as u8, 0, 1)).collect();

        keyboard.set_colors(&colors).unwrap();

        let reports = recorder.0.lock().unwrap();
        assert_eq!(reports.len(), 6);

        for (row, report) in reports.iter().enumerate() {
            // CMD_OFFSET (6) + 12 columns * 3 bytes
            assert_eq!(report.len(), 6 + 36);
            assert_eq!(&report[..5], b"xXRGB");
            assert_eq!(report[5], row as u8);
            // Blue first: the LED's red value is its index.
            assert_eq!(report[6], 1);
            assert_eq!(report[8], (row * 12) as u8);
        }

        assert!(keyboard.set_colors(&colors[..10]).is_err());
    }

    #[test]
    fn direct_is_the_only_mode_for_both_models() {
        for model in &MODELS {
            let reference = Recorder::default();
            let recorder = Recorder::default();
            let make = |recorder: &Recorder| MntKeyboard {
                info: device_info(model, "hid:test".into(), String::new()),
                columns: model.columns,
                sink: Box::new(recorder.clone()),
            };
            let colors: Vec<Rgb> = (0..model.led_count())
                .map(|index| Rgb::new(index as u8, 7, 9))
                .collect();
            make(&reference).set_colors(&colors).unwrap();

            let mut keyboard = make(&recorder);
            let modes = keyboard.modes();

            assert!(check_modes(&modes).is_empty(), "{}", model.name);
            assert_eq!(modes.len(), 1);
            assert_eq!(modes[0].name, "Direct");
            assert_eq!(modes[0].value, 0);
            assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
            assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);

            let settings = modes[0].settings(&ModeChoice::new("Direct"));
            keyboard.set_mode(0, &settings, &colors).unwrap();

            assert_eq!(*recorder.0.lock().unwrap(), *reference.0.lock().unwrap());
            assert!(keyboard.set_mode(1, &settings, &colors).is_err());
        }
    }
}
