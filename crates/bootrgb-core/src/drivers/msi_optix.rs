// SPDX-License-Identifier: GPL-2.0-or-later
//
//! MSI Optix MAG274QRF monitor back-side lighting (12 LEDs) over hidraw.
//!
//! Ported from OpenRGB release 1.1, `Controllers/MSIOptixController`
//! (Morgan Guimard, GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU("MSI Optix controller", ...,
//! 0x1462, 0x3FA4, 0, 0xFF00, 1)`: vendor 0x1462, product 0x3FA4, USB
//! interface 0, usage page 0xFF00, usage 1. The node is only opened; the
//! driver sends nothing during detection (like OpenRGB), so a dry run
//! behaves exactly like a normal run.
//!
//! # Writing
//!
//! `set_colors` is OpenRGB's "Direct" mode (`SetDirect`): one 168-byte
//! feature report with report id 0x72 that holds two identical mode blocks
//! (mode 0x01, white, full brightness 0x64, the vendor's 0x80 flag) and the
//! 12 LED colours in R, G, B order starting at byte 95. The monitor has no
//! save command in this protocol and none is sent.
//!
//! Skipped from OpenRGB: the hardware effect modes (`SetMode`: Rainbow,
//! Meteor, Stack, Breathing, Flashing, ...), which the boot tool does not
//! use.

use std::io;
use std::path::Path;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "msi_optix";
/// The name OpenRGB registers the detector (and so the controller) under.
const DEVICE_NAME: &str = "MSI Optix controller";
const VENDOR: &str = "MSI";

/// `MSI_VID`, `MSI_OPTIX_MAG274QRF_PID`.
const VENDOR_ID: u16 = 0x1462;
const PRODUCT_ID: u16 = 0x3FA4;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0xFF00;
const USAGE: u16 = 1;

/// `MSI_OPTIX_REPORT_SIZE`, including the report id.
const REPORT_SIZE: usize = 168;
/// `MSI_OPTIC_REPORT_ID`.
const REPORT_ID: u8 = 0x72;
/// `MSI_OPTIX_NUMBER_OF_LEDS`.
const LED_COUNT: usize = 12;
/// `DIRECT_MODE_VALUE`.
const MODE_DIRECT: u8 = 0x01;
/// `MSI_OPTIX_MYSTERIOUS_FLAG`.
const MYSTERIOUS_FLAG: u8 = 0x80;
/// `MSI_OPTIX_BRIGHTNESS_MAX`, the Direct mode's default brightness.
const BRIGHTNESS_MAX: u8 = 0x64;
/// Length of one mode block (bytes 1..=11 and 12..=22).
const BLOCK_SIZE: usize = 0x0B;
/// Index of the byte before the first colour: `2 * BLOCK_SIZE` plus
/// `MSI_OPTIX_DIRECT_COLOR_OFFSET` (24 * 3).
const COLOR_BASE: usize = 2 * BLOCK_SIZE + 24 * 3;

/// Writes one mode block at `offset` (the index of the byte before it).
fn write_block(report: &mut [u8; REPORT_SIZE], offset: usize, brightness: u8) {
    report[offset + 0x01] = MODE_DIRECT;
    report[offset + 0x02] = 0xFF;
    report[offset + 0x03] = 0xFF;
    report[offset + 0x04] = 0xFF;
    report[offset + 0x05] = 0x00; // speed
    report[offset + 0x06] = brightness;
    report[offset + 0x07] = 0x00;
    report[offset + 0x08] = 0xFF;
    report[offset + 0x09] = 0x00;
    report[offset + 0x0A] = MYSTERIOUS_FLAG;
    report[offset + 0x0B] = 0x00;
}

/// OpenRGB `MSIOptixController::SetDirect`.
fn direct_report(colors: &[Rgb], brightness: u8) -> [u8; REPORT_SIZE] {
    let mut report = [0u8; REPORT_SIZE];
    report[0] = REPORT_ID;

    write_block(&mut report, 0, brightness);
    write_block(&mut report, BLOCK_SIZE, brightness);

    for (index, color) in colors.iter().take(LED_COUNT).enumerate() {
        let at = COLOR_BASE + 1 + index * 3;
        report[at] = color.r;
        report[at + 1] = color.g;
        report[at + 2] = color.b;
    }

    report
}

/// Feature-report output, so the packets can be tested.
trait Sink {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
        self.send_feature_report(data).map(|_| ())
    }
}

struct OptixDevice<S: Sink> {
    info: DeviceInfo,
    sink: S,
}

impl<S: Sink + Send> Device for OptixDevice<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{DEVICE_NAME}: expected {LED_COUNT} colours, got {}",
                colors.len()
            )));
        }

        self.sink
            .send_feature(&direct_report(colors, BRIGHTNESS_MAX))
            .map_err(|err| Error::io(format!("writing the colours of {DEVICE_NAME}"), err))
    }
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

fn device_info(id: String, location: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::LedStrip,
        location,
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Backside", LED_COUNT)],
    }
}

/// The names of the 12 LEDs (`LED 0` ... `LED 11`), in colour order.
pub fn led_names() -> Vec<String> {
    (0..LED_COUNT).map(|index| format!("LED {index}")).collect()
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

struct MsiOptixDriver;

impl Driver for MsiOptixDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_supported(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in &candidates {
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
            devices.push(Box::new(OptixDevice {
                info: device_info(id, info.location()),
                sink: hid,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB "MSI Optix controller" to the node its location names
/// on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.name != DEVICE_NAME {
        return None;
    }

    let path = Path::new(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path.as_path() == path && is_supported(node))?;
    let colors = import_colors(controller)?;

    Some(DeviceConfig::new(node.stable_id(), DEVICE_NAME, colors))
}

/// The colour of every LED as OpenRGB shows it: the stored per-LED colours
/// in Direct mode, the mode colour on every LED in Static mode, black when
/// the mode is Off.
fn import_colors(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    let colors = match mode {
        Some(mode) if mode.name == "Static" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; LED_COUNT]
        }
        _ => controller.effective_colors(),
    };

    (colors.len() == LED_COUNT).then_some(colors)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(MsiOptixDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dmi::DmiInfo;
    use crate::hid::HidUsage;
    use crate::openrgb::OpenRgbMode;
    use std::path::PathBuf;

    fn node(path: &str, interface: Option<u8>, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: "SN1".to_string(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[derive(Default)]
    struct Recorder {
        reports: Vec<Vec<u8>>,
    }

    impl Sink for Recorder {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
            self.reports.push(data.to_vec());
            Ok(())
        }
    }

    #[test]
    fn matches_the_registered_detector_only() {
        assert!(is_supported(&node("/dev/hidraw3", Some(0), 0xFF00, 1)));
        assert!(!is_supported(&node("/dev/hidraw3", Some(1), 0xFF00, 1)));
        assert!(!is_supported(&node("/dev/hidraw3", Some(0), 0xFF00, 2)));
        assert!(!is_supported(&node("/dev/hidraw3", Some(0), 0xFF01, 1)));
        assert!(!is_supported(&node("/dev/hidraw3", None, 0xFF00, 1)));

        let mut other = node("/dev/hidraw3", Some(0), 0xFF00, 1);
        other.product_id = 0x3FA5;
        assert!(!is_supported(&other));
    }

    #[test]
    fn direct_report_layout() {
        let colors: Vec<Rgb> = (0..LED_COUNT as u8)
            .map(|i| Rgb::new(i + 1, 0x40 + i, 0x80 + i))
            .collect();
        let report = direct_report(&colors, BRIGHTNESS_MAX);

        assert_eq!(report.len(), 168);
        assert_eq!(report[0], 0x72);
        // First mode block.
        assert_eq!(
            report[1..=11],
            [0x01, 0xFF, 0xFF, 0xFF, 0x00, 0x64, 0x00, 0xFF, 0x00, 0x80, 0x00]
        );
        // Identical second block.
        assert_eq!(report[12..=22], report[1..=11]);
        // Nothing between the blocks and the colours.
        assert!(report[23..95].iter().all(|&byte| byte == 0));
        // Colours: R, G, B per LED from byte 95.
        assert_eq!(report[95..98], [1, 0x40, 0x80]);
        assert_eq!(report[128..131], [12, 0x4B, 0x8B]);
        assert!(report[131..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn set_colors_sends_one_feature_report() {
        let mut device = OptixDevice {
            info: device_info("hid:1462:3fa4:SN1".into(), "HID: /dev/hidraw3".into()),
            sink: Recorder::default(),
        };

        device.set_colors(&[Rgb::new(9, 8, 7); LED_COUNT]).unwrap();
        assert_eq!(device.sink.reports.len(), 1);
        assert_eq!(device.sink.reports[0].len(), REPORT_SIZE);
        assert_eq!(device.sink.reports[0][95..98], [9, 8, 7]);

        assert!(device.set_colors(&[Rgb::BLACK; 3]).is_err());
        assert_eq!(device.sink.reports.len(), 1);
    }

    #[test]
    fn device_model() {
        let info = device_info("id".into(), String::new());

        assert_eq!(info.kind, DeviceKind::LedStrip);
        assert_eq!(info.led_count(), 12);
        assert_eq!(info.zones[0].name, "Backside");
        assert_eq!(led_names().len(), 12);
        assert_eq!(led_names()[11], "LED 11");
    }

    #[test]
    fn unopenable_node_is_logged_not_fatal() {
        let mut ctx = DetectContext::with_parts(
            Vec::new(),
            vec![node("/nonexistent/hidraw99", Some(0), 0xFF00, 1)],
            DmiInfo::default(),
            true,
        );

        assert!(MsiOptixDriver.detect(&mut ctx).is_empty());
        assert!(ctx
            .messages()
            .iter()
            .any(|line| line.contains("cannot open")));
    }

    fn controller(mode: &str, colors: Vec<Rgb>, mode_colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: DEVICE_NAME.to_string(),
            vendor: VENDOR.to_string(),
            location: "HID: /dev/hidraw3".to_string(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: mode.to_string(),
                colors: mode_colors,
            }],
            colors,
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_direct_static_and_off_profiles() {
        let nodes = vec![node("/dev/hidraw3", Some(0), 0xFF00, 1)];
        let id = nodes[0].stable_id();
        let direct = vec![Rgb::new(1, 2, 3); LED_COUNT];

        let config = import_with(&controller("Direct", direct.clone(), vec![]), &nodes).unwrap();
        assert_eq!(config.id, id);
        assert_eq!(config.colors, direct);

        let green = Rgb::new(0, 255, 0);
        let config =
            import_with(&controller("Static", direct.clone(), vec![green]), &nodes).unwrap();
        assert_eq!(config.colors, vec![green; LED_COUNT]);

        let config = import_with(&controller("Off", direct, vec![]), &nodes).unwrap();
        assert_eq!(config.colors, vec![Rgb::BLACK; LED_COUNT]);

        // Wrong node, wrong name, wrong LED count.
        assert!(import_with(&controller("Direct", vec![Rgb::BLACK; 12], vec![]), &[]).is_none());
        assert!(import_with(&controller("Direct", vec![Rgb::BLACK; 5], vec![]), &nodes).is_none());
        let mut other = controller("Direct", vec![Rgb::BLACK; 12], vec![]);
        other.name = "Something else".to_string();
        assert!(import_with(&other, &nodes).is_none());
    }

    #[test]
    fn duplicate_ids_get_a_suffix() {
        let device = |id: &str| -> Box<dyn Device> {
            Box::new(OptixDevice {
                info: device_info(id.to_string(), String::new()),
                sink: Recorder::default(),
            })
        };
        let mut devices = vec![device("hid:a")];

        assert_eq!(unique_id(&devices, "hid:b".into()), "hid:b");
        assert_eq!(unique_id(&devices, "hid:a".into()), "hid:a#2");
        devices.push(device("hid:a#2"));
        assert_eq!(unique_id(&devices, "hid:a".into()), "hid:a#3");
    }
}
