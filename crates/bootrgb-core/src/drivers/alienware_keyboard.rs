//! Alienware AW410K and AW510K keyboards (USB, Alienware/Primax vendor id
//! 0x04F2): per-key direct lighting.
//!
//! Ported from OpenRGB 1.1 `Controllers/AlienwareKeyboardController`
//! (`AlienwareAW410KController` and `AlienwareAW510KController`,
//! GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). The two
//! controllers share one protocol; they differ in product id, LED table
//! and LED count (107 keys for the AW410K, 106 keys plus logo for the
//! AW510K).
//!
//! Matching, as OpenRGB's `REGISTER_HID_DETECTOR_IPU(..., 0x04F2, pid,
//! 0x02, 0xFF00, 0x01)`: vendor 0x04F2, product 0x1968 (AW410K) or 0x1830
//! (AW510K), interface 2, usage page 0xFF00, usage 1.
//!
//! Detection writes nothing: it only opens the hidraw node. OpenRGB's
//! controller constructor sends one "commit" packet on open; it is not
//! needed here because every frame sequence starts with the same packet.
//!
//! Frame sequence of `set_colors` (OpenRGB `DeviceUpdateLEDs`, Direct
//! mode), colours as R, G, B bytes:
//! 1. output report "initialize" (0x0E ... 0xAD 0x80 0x10 0xA5, 2 ms);
//! 2. feature report `05 01 51 00` (10 ms);
//! 3. output report "commit" (`05 01 ... 0x10 0x0A 0x01 0x02 0x01`, 20 ms);
//! 4. feature report `0E <LED count> 00 01` (10 ms);
//! 5. the colours, four keys per 64-byte output report; the key list is
//!    padded with zero keys to a multiple of four.
//!
//! The "commit" packet is part of every direct update in OpenRGB (it is
//! re-sent for each frame by effect engines), so it is a frame boundary
//! rather than a store to flash. The hardware effect modes (static, pulse,
//! morph, breathing, spectrum, waves) are not exposed: the device model has
//! no effects and Direct covers a static colour.
//!
//! Differences from OpenRGB: every call sends all keys (OpenRGB's AW510K
//! only sends keys whose colour changed since the last frame, which would
//! send nothing for a first all-black update); the per-zone and per-LED
//! entry points and the effect modes are not ported.

mod keys;

use std::io;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

use keys::{Key, AW410K_KEYS, AW510K_KEYS};

const DRIVER_NAME: &str = "alienware_keyboard";
const VENDOR: &str = "Alienware";
const ALIENWARE_VID: u16 = 0x04F2;
const INTERFACE: u8 = 0x02;
const USAGE_PAGE: u16 = 0xFF00;
const USAGE: u16 = 0x01;

/// Report id 0 followed by 64 data bytes.
const REPORT_LEN: usize = 65;
/// Keys carried by one frame report.
const KEYS_PER_REPORT: usize = 4;

/// One supported keyboard model.
#[derive(Clone, Copy, Debug)]
pub struct Model {
    /// OpenRGB's controller name (the detector name).
    pub name: &'static str,
    pub product_id: u16,
    /// Name of the single lighting zone.
    zone: &'static str,
    /// Label and hardware index of every LED, in LED order.
    keys: &'static [Key],
}

impl Model {
    pub fn led_count(&self) -> usize {
        self.keys.len()
    }

    /// The label of every LED, in the order `set_colors` expects.
    pub fn led_names(&self) -> Vec<&'static str> {
        self.keys.iter().map(|(label, _)| *label).collect()
    }
}

/// OpenRGB `REGISTER_HID_DETECTOR_IPU` entries, one per model.
pub const MODELS: [Model; 2] = [
    Model {
        name: "Alienware AW410K",
        product_id: 0x1968,
        zone: "AW410K",
        keys: &AW410K_KEYS,
    },
    Model {
        name: "Alienware AW510K",
        product_id: 0x1830,
        zone: "AW510K",
        keys: &AW510K_KEYS,
    },
];

fn model_for(info: &HidDeviceInfo) -> Option<&'static Model> {
    MODELS.iter().find(|model| {
        info.matches(ALIENWARE_VID, model.product_id)
            && info.interface_number == Some(INTERFACE)
            && info.has_usage(USAGE_PAGE, USAGE)
    })
}

// ---------------------------------------------------------------------------
// Protocol
// ---------------------------------------------------------------------------

type Report = [u8; REPORT_LEN];

/// One transfer of a frame sequence and the pause after it.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Step {
    /// Interrupt output report (`hid_write`).
    Output(Report, u64),
    /// Feature report (`hid_send_feature_report`).
    Feature(Report, u64),
}

/// OpenRGB `SendInitialize`.
fn initialize_report() -> Report {
    let mut report = [0u8; REPORT_LEN];
    report[0x01] = 0x0E;
    report[0x02] = 0x01;
    report[0x04] = 0x01;
    report[0x05] = 0xAD;
    report[0x06] = 0x80;
    report[0x07] = 0x10;
    report[0x08] = 0xA5;
    report[0x0A] = 0x0A;
    report[0x12] = 0x01;
    report
}

/// OpenRGB `SendCommit`.
fn commit_report() -> Report {
    let mut report = [0u8; REPORT_LEN];
    report[0x01] = 0x05;
    report[0x02] = 0x01;
    report[0x0A] = 0x10;
    report[0x0B] = 0x0A;
    report[0x0C] = 0x01;
    report[0x0D] = 0x02;
    report[0x0E] = 0x01;
    report
}

/// OpenRGB `SendfeatureReport`.
fn feature_report(first: u8, second: u8, third: u8, fourth: u8) -> Report {
    let mut report = [0u8; REPORT_LEN];
    report[0x01] = first;
    report[0x02] = second;
    report[0x03] = third;
    report[0x04] = fourth;
    report
}

/// One key of a frame: hardware index and colour.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct KeyColor {
    index: u8,
    color: Rgb,
}

/// Where one of the four key slots of a frame report starts. A slot is
/// `index, 0x81, 0x00, 0xA5, _, 0x0A, R, G, B` from `index`, closed by a
/// constant 0x01 at `tail`.
struct Slot {
    /// Offset of the key index byte.
    index: usize,
    /// Offset of the closing 0x01.
    tail: usize,
}

const SLOTS: [Slot; KEYS_PER_REPORT] = [
    Slot {
        index: 0x05,
        tail: 0x12,
    },
    Slot {
        index: 0x14,
        tail: 0x21,
    },
    Slot {
        index: 0x23,
        tail: 0x30,
    },
    Slot {
        index: 0x32,
        tail: 0x3F,
    },
];

/// The frame reports of OpenRGB `SendDirectOn`: four keys per report, the
/// list padded with black index-0 keys to a multiple of four.
fn frame_reports(keys: &[KeyColor]) -> Vec<Report> {
    let mut padded = keys.to_vec();

    while !padded.len().is_multiple_of(KEYS_PER_REPORT) {
        padded.push(KeyColor {
            index: 0,
            color: Rgb::BLACK,
        });
    }

    padded
        .chunks(KEYS_PER_REPORT)
        .enumerate()
        .map(|(number, chunk)| {
            let mut report = [0u8; REPORT_LEN];
            report[0x01] = 0x0E;
            report[0x02] = 0x01;
            report[0x03] = 0x00;
            // One-based report counter, wraps like OpenRGB's unsigned char.
            report[0x04] = (number as u8).wrapping_add(1);

            for (slot, key) in SLOTS.iter().zip(chunk) {
                report[slot.index] = key.index;
                report[slot.index + 1] = 0x81;
                report[slot.index + 2] = 0x00;
                report[slot.index + 3] = 0xA5;
                report[slot.index + 5] = 0x0A;
                report[slot.index + 6] = key.color.r;
                report[slot.index + 7] = key.color.g;
                report[slot.index + 8] = key.color.b;
                report[slot.tail] = 0x01;
            }

            report
        })
        .collect()
}

/// The complete sequence of OpenRGB's Direct-mode `DeviceUpdateLEDs`.
fn direct_sequence(model: &Model, colors: &[Rgb]) -> Vec<Step> {
    let keys: Vec<KeyColor> = model
        .keys
        .iter()
        .zip(colors)
        .map(|((_, index), color)| KeyColor {
            index: *index,
            color: *color,
        })
        .collect();

    let mut steps = vec![
        Step::Output(initialize_report(), 2),
        Step::Feature(feature_report(0x05, 0x01, 0x51, 0x00), 10),
        Step::Output(commit_report(), 20),
        // The count is the unpadded key count, truncated to a byte.
        Step::Feature(feature_report(0x0E, keys.len() as u8, 0x00, 0x01), 10),
    ];

    steps.extend(
        frame_reports(&keys)
            .into_iter()
            .map(|report| Step::Output(report, 0)),
    );
    steps
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

/// What the protocol needs from the hidraw node; a trait so tests can
/// record the traffic.
trait Transport: Send {
    fn write_output(&mut self, report: &Report) -> io::Result<()>;
    fn send_feature(&mut self, report: &Report) -> io::Result<()>;
    fn pause(&mut self, millis: u64);
}

impl Transport for HidDevice {
    fn write_output(&mut self, report: &Report) -> io::Result<()> {
        self.write(report).map(|_| ())
    }

    fn send_feature(&mut self, report: &Report) -> io::Result<()> {
        self.send_feature_report(report).map(|_| ())
    }

    fn pause(&mut self, millis: u64) {
        if millis > 0 {
            thread::sleep(Duration::from_millis(millis));
        }
    }
}

struct Keyboard {
    info: DeviceInfo,
    model: &'static Model,
    transport: Box<dyn Transport>,
}

impl Device for Keyboard {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.model.led_count() {
            return Err(Error::protocol(format!(
                "{} expects {} colours, got {}",
                self.model.name,
                self.model.led_count(),
                colors.len()
            )));
        }

        for step in direct_sequence(self.model, colors) {
            let (result, pause) = match &step {
                Step::Output(report, pause) => (self.transport.write_output(report), *pause),
                Step::Feature(report, pause) => (self.transport.send_feature(report), *pause),
            };

            result.map_err(|err| Error::io(format!("{}: write failed", self.model.name), err))?;
            self.transport.pause(pause);
        }

        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Driver
// ---------------------------------------------------------------------------

struct AlienwareKeyboardDriver;

impl AlienwareKeyboardDriver {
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
}

impl Driver for AlienwareKeyboardDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<(HidDeviceInfo, &'static Model)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|info| model_for(info).map(|model| (info.clone(), model)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (info, model) in candidates {
            let path = info.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let hid = match info.open() {
                Ok(hid) => hid,
                Err(err) => {
                    ctx.log(format!("{path}: cannot open {}: {err}", model.name));
                    continue;
                }
            };

            let id = Self::unique_id(&devices, info.stable_id());
            let device_info = DeviceInfo {
                id,
                name: model.name.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: info.location(),
                driver: DRIVER_NAME.to_string(),
                zones: vec![ZoneInfo::fixed(model.zone, model.led_count())],
            };

            devices.push(Box::new(Keyboard {
                info: device_info,
                model,
                transport: Box::new(hid),
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let model = MODELS.iter().find(|model| model.name == controller.name)?;

        if controller.vendor != VENDOR {
            return None;
        }

        // The hidraw number is only valid in the boot the profile was saved
        // in; the node must still be this keyboard.
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;

        if !std::ptr::eq(model_for(&info)?, model) {
            return None;
        }

        let colors = import_colors(controller, model)?;
        Some(DeviceConfig::new(
            info.stable_id(),
            controller.name.clone(),
            colors,
        ))
    }
}

/// The colours OpenRGB shows: per-LED colours in Direct mode, the mode
/// colour on every LED in Static mode, otherwise the stored per-LED
/// colours as the closest static equivalent.
fn import_colors(controller: &OpenRgbController, model: &Model) -> Option<Vec<Rgb>> {
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    let colors = match mode {
        Some(mode) if mode.name == "Static" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; model.led_count()]
        }
        _ => controller.effective_colors(),
    };

    (colors.len() == model.led_count()).then_some(colors)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AlienwareKeyboardDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb::{OpenRgbMode, OpenRgbZone};
    use std::collections::HashSet;
    use std::sync::{Arc, Mutex};

    #[derive(Default)]
    struct Log {
        steps: Vec<Step>,
        pauses: Vec<u64>,
    }

    struct Recorder(Arc<Mutex<Log>>);

    impl Transport for Recorder {
        fn write_output(&mut self, report: &Report) -> io::Result<()> {
            self.0.lock().unwrap().steps.push(Step::Output(*report, 0));
            Ok(())
        }

        fn send_feature(&mut self, report: &Report) -> io::Result<()> {
            self.0.lock().unwrap().steps.push(Step::Feature(*report, 0));
            Ok(())
        }

        fn pause(&mut self, millis: u64) {
            self.0.lock().unwrap().pauses.push(millis);
        }
    }

    #[test]
    fn tables_have_the_openrgb_sizes_and_unique_indices() {
        assert_eq!(AW410K_KEYS.len(), 107);
        assert_eq!(AW510K_KEYS.len(), 106);

        for model in &MODELS {
            let indices: HashSet<u8> = model.keys.iter().map(|(_, index)| *index).collect();
            let labels: HashSet<&str> = model.keys.iter().map(|(label, _)| *label).collect();

            assert_eq!(indices.len(), model.keys.len(), "{}", model.name);
            assert_eq!(labels.len(), model.keys.len(), "{}", model.name);
        }

        assert_eq!(AW410K_KEYS[0], ("Key: Escape", 0xB0));
        assert_eq!(AW410K_KEYS[106], ("Key: Number Pad .", 0x0D));
        assert_eq!(AW510K_KEYS[16], ("Key: Media Mute", 0x18));
        assert_eq!(AW510K_KEYS[105], ("Logo", 0x07));
    }

    #[test]
    fn model_ids_match_the_detectors() {
        assert_eq!(MODELS[0].product_id, 0x1968);
        assert_eq!(MODELS[1].product_id, 0x1830);
        assert_eq!(MODELS[0].led_names()[1], "Key: F1");
    }

    #[test]
    fn builds_the_fixed_packets() {
        let init = initialize_report();
        assert_eq!(
            init[..9],
            [0x00, 0x0E, 0x01, 0x00, 0x01, 0xAD, 0x80, 0x10, 0xA5]
        );
        assert_eq!((init[0x0A], init[0x12]), (0x0A, 0x01));

        let commit = commit_report();
        assert_eq!(commit[1..3], [0x05, 0x01]);
        assert_eq!(commit[0x0A..0x0F], [0x10, 0x0A, 0x01, 0x02, 0x01]);

        let feature = feature_report(0x05, 0x01, 0x51, 0x00);
        assert_eq!(feature[..6], [0x00, 0x05, 0x01, 0x51, 0x00, 0x00]);
    }

    #[test]
    fn frame_report_layout_matches_senddirecton() {
        let keys: Vec<KeyColor> = (0..4)
            .map(|n| KeyColor {
                index: 0x10 + n,
                color: Rgb::new(n + 1, n + 11, n + 21),
            })
            .collect();
        let reports = frame_reports(&keys);

        assert_eq!(reports.len(), 1);
        let r = &reports[0];
        assert_eq!(
            r[..9],
            [0x00, 0x0E, 0x01, 0x00, 0x01, 0x10, 0x81, 0x00, 0xA5]
        );
        assert_eq!(r[0x0A..0x0E], [0x0A, 1, 11, 21]);
        assert_eq!(r[0x12], 0x01);
        assert_eq!(r[0x14..0x18], [0x11, 0x81, 0x00, 0xA5]);
        assert_eq!(r[0x19..0x1D], [0x0A, 2, 12, 22]);
        assert_eq!(r[0x21], 0x01);
        assert_eq!(r[0x23..0x27], [0x12, 0x81, 0x00, 0xA5]);
        assert_eq!(r[0x28..0x2C], [0x0A, 3, 13, 23]);
        assert_eq!(r[0x30], 0x01);
        assert_eq!(r[0x32..0x36], [0x13, 0x81, 0x00, 0xA5]);
        assert_eq!(r[0x37..0x3B], [0x0A, 4, 14, 24]);
        assert_eq!(r[0x3F], 0x01);
    }

    #[test]
    fn frames_are_padded_and_counted() {
        let keys = vec![
            KeyColor {
                index: 0xB0,
                color: Rgb::WHITE,
            };
            6
        ];
        let reports = frame_reports(&keys);

        assert_eq!(reports.len(), 2);
        assert_eq!((reports[0][4], reports[1][4]), (1, 2));
        // Slots 2 and 3 of the last report are zero keys with the constants.
        assert_eq!(reports[1][0x23], 0x00);
        assert_eq!(reports[1][0x24], 0x81);
        assert_eq!(reports[1][0x29..0x2C], [0, 0, 0]);
        assert_eq!(reports[1][0x3F], 0x01);
        assert!(frame_reports(&[]).is_empty());
    }

    #[test]
    fn direct_sequence_order_and_counts() {
        for model in &MODELS {
            let colors = vec![Rgb::new(1, 2, 3); model.led_count()];
            let steps = direct_sequence(model, &colors);

            assert_eq!(steps[0], Step::Output(initialize_report(), 2));
            assert_eq!(
                steps[1],
                Step::Feature(feature_report(0x05, 0x01, 0x51, 0x00), 10)
            );
            assert_eq!(steps[2], Step::Output(commit_report(), 20));
            assert_eq!(
                steps[3],
                Step::Feature(feature_report(0x0E, model.led_count() as u8, 0, 1), 10)
            );
            assert_eq!(steps.len(), 4 + model.led_count().div_ceil(4));
        }
    }

    #[test]
    fn colours_go_out_as_rgb_by_key_index() {
        let model = &MODELS[1];
        let mut colors = vec![Rgb::BLACK; model.led_count()];
        colors[0] = Rgb::new(0x11, 0x22, 0x33);
        let steps = direct_sequence(model, &colors);

        let Step::Output(first, _) = &steps[4] else {
            panic!("frame report expected");
        };
        assert_eq!(first[0x05], 0xB0);
        assert_eq!(first[0x0B..0x0E], [0x11, 0x22, 0x33]);
    }

    #[test]
    fn device_sends_the_sequence_and_checks_the_colour_count() {
        let log = Arc::new(Mutex::new(Log::default()));
        let model = &MODELS[0];
        let mut keyboard = Keyboard {
            info: DeviceInfo {
                id: "hid:test".to_string(),
                name: model.name.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: DRIVER_NAME.to_string(),
                zones: vec![ZoneInfo::fixed(model.zone, model.led_count())],
            },
            model,
            transport: Box::new(Recorder(log.clone())),
        };

        assert!(keyboard.set_colors(&[Rgb::WHITE; 3]).is_err());
        assert!(log.lock().unwrap().steps.is_empty());

        keyboard
            .set_colors(&vec![Rgb::WHITE; model.led_count()])
            .unwrap();

        let log = log.lock().unwrap();
        assert_eq!(log.steps.len(), 4 + 27);
        assert_eq!(log.pauses[..4], [2, 10, 20, 10]);
        assert_eq!(keyboard.info().led_count(), 107);
    }

    fn node(
        vendor: u16,
        product: u16,
        interface: Option<u8>,
        usages: &[(u16, u16)],
    ) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw9"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: vendor,
            product_id: product,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input2".to_string(),
            usages: usages
                .iter()
                .map(|&(page, usage)| hid::HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn matches_only_the_vendor_interface_and_usage() {
        let usage = [(0xFF00, 0x01)];

        assert_eq!(
            model_for(&node(0x04F2, 0x1968, Some(2), &usage)).map(|m| m.name),
            Some("Alienware AW410K")
        );
        assert_eq!(
            model_for(&node(0x04F2, 0x1830, Some(2), &usage)).map(|m| m.name),
            Some("Alienware AW510K")
        );
        assert!(model_for(&node(0x04F2, 0x1830, Some(1), &usage)).is_none());
        assert!(model_for(&node(0x04F2, 0x1830, Some(2), &[(0xFF00, 0x02)])).is_none());
        assert!(model_for(&node(0x04F2, 0x1830, None, &usage)).is_none());
        assert!(model_for(&node(0x04F3, 0x1830, Some(2), &usage)).is_none());
        assert!(model_for(&node(0x04F2, 0x1111, Some(2), &usage)).is_none());
    }

    fn controller(mode: &str, colors: Vec<Rgb>, mode_colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: "Alienware AW510K".to_string(),
            vendor: VENDOR.to_string(),
            description: String::new(),
            version: String::new(),
            serial: String::new(),
            location: "HID: /dev/hidraw3".to_string(),
            device_type: 5,
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: mode.to_string(),
                colors: mode_colors,
            }],
            zones: vec![OpenRgbZone {
                name: "AW510K".to_string(),
                leds_count: 106,
                leds_min: 106,
                leds_max: 106,
            }],
            colors,
        }
    }

    #[test]
    fn imports_direct_static_and_off() {
        let model = &MODELS[1];
        let per_led: Vec<Rgb> = (0..106).map(|n| Rgb::new(n as u8, 0, 0)).collect();

        let direct = controller("Direct", per_led.clone(), Vec::new());
        assert_eq!(import_colors(&direct, model), Some(per_led.clone()));

        let fixed = controller("Static", per_led.clone(), vec![Rgb::new(9, 8, 7)]);
        assert_eq!(
            import_colors(&fixed, model),
            Some(vec![Rgb::new(9, 8, 7); 106])
        );

        let off = controller("Off", per_led, Vec::new());
        assert_eq!(import_colors(&off, model), Some(vec![Rgb::BLACK; 106]));

        let short = controller("Direct", vec![Rgb::WHITE; 3], Vec::new());
        assert_eq!(import_colors(&short, model), None);
    }
}
