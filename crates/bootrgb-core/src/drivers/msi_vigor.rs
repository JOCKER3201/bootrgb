//! MSI Vigor GK30 keyboard (USB id 0DB0:0B30), six lighting zones with a
//! seven-colour palette.
//!
//! Ported from OpenRGB 1.1 `Controllers/MSIVigorController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Matching, as `REGISTER_HID_DETECTOR_IPU("MSI Vigor GK30 controller",
//! ..., 0x0DB0, 0x0B30, 1, 0xFF01, 1)`: interface 1, usage page 0xFF01,
//! usage 1. Detection only opens the node; nothing is sent.
//!
//! The keyboard takes 8-byte feature reports with report id 7:
//! `07 FF <mode> <colours> <direction> <speed> <brightness>`. OpenRGB's
//! "Custom" mode (mode value 0x70, brightness 3) gives each of the six
//! zones its own colour, two zones per byte (zone 0 in the high nibble of
//! byte 3, zone 1 in the low one, zones 2/3 in byte 4, zones 4/5 in byte
//! 5). A colour is an index into the keyboard's palette (0 red, 1 yellow,
//! 2 green, 3 cyan, 4 blue, 5 magenta, 6 white), which OpenRGB picks with
//! its own rule: the channels that equal the brightest channel are "on"
//! (integer division, as in OpenRGB, so `(200, 100, 0)` is red and `(10,
//! 10, 200)` is blue). Black is not in the palette: when all six zones are
//! black the report selects the Off mode (0x00); a black zone next to
//! coloured ones becomes red, exactly as in OpenRGB.
//!
//! The keyboard stores the mode it was given (OpenRGB marks every mode
//! "automatic save"); there is no save command and none is sent. The
//! effect modes (static, breathing, rainbow, meteor, ripple, dimming) are
//! not ported.

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "msi_vigor";
const DEVICE_NAME: &str = "MSI Vigor GK30 controller";
const VENDOR: &str = "MSI";

const VENDOR_ID: u16 = 0x0DB0;
const PRODUCT_ID: u16 = 0x0B30;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF01;
const USAGE: u16 = 1;

const REPORT_SIZE: usize = 8;
const REPORT_ID: u8 = 0x07;
const LED_COUNT: usize = 6;
const PAUSE: Duration = Duration::from_millis(10);

const MODE_OFF: u8 = 0x00;
const MODE_CUSTOM: u8 = 0x70;
const BRIGHTNESS_MAX: u8 = 0x03;

/// `argb_colour_index_data[r][g][b]`, with r, g and b 0 or 1.
const PALETTE: [[[u8; 2]; 2]; 2] = [[[0x00, 0x04], [0x02, 0x03]], [[0x00, 0x05], [0x01, 0x06]]];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(MsiVigor)]
}

/// `GetColourIndex`: the palette index of a colour.
fn colour_index(color: Rgb) -> u8 {
    let largest = color.r.max(color.g).max(color.b).max(1);
    // Integer division like OpenRGB: a channel is on only when it equals
    // the largest one
    let on = |channel: u8| usize::from(channel / largest);

    PALETTE[on(color.r)][on(color.g)][on(color.b)]
}

/// `SetMode` for the Custom mode: the report for six zone colours.
fn custom_report(colors: &[Rgb; LED_COUNT]) -> [u8; REPORT_SIZE] {
    let mut report = [0u8; REPORT_SIZE];

    report[0] = REPORT_ID;
    report[1] = 0xFF;

    // Black is not a palette colour: all black means Off
    if colors.iter().all(|color| *color == Rgb::BLACK) {
        report[2] = MODE_OFF;
        return report;
    }

    report[2] = MODE_CUSTOM;

    for (zone, color) in colors.iter().enumerate() {
        let index = colour_index(*color);

        report[3 + zone / 2] += if zone % 2 == 0 { index << 4 } else { index };
    }

    report[6] = BRIGHTNESS_MAX;
    report
}

/// The feature report channel, so reports can be checked in the tests.
trait Port {
    /// Sends one feature report (`report[0]` is the report id).
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Port for HidDevice {
    fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
        let result = self.send_feature_report(report).map(|_| ());

        thread::sleep(PAUSE);
        result
    }
}

struct VigorDevice<P: Port> {
    info: DeviceInfo,
    port: P,
}

impl<P: Port + Send> Device for VigorDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let mut zones = [Rgb::BLACK; LED_COUNT];

        for (zone, color) in zones.iter_mut().zip(colors) {
            *zone = *color;
        }

        self.port
            .send_feature(&custom_report(&zones))
            .map_err(|err| Error::io(format!("{DEVICE_NAME}: setting colours"), err))
    }
}

fn is_candidate(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

fn device_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", LED_COUNT)],
    }
}

struct MsiVigor;

impl Driver for MsiVigor {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_candidate(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in candidates {
            if !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            match node.open() {
                Ok(port) => devices.push(Box::new(VigorDevice {
                    info: device_info(&node),
                    port,
                })),
                Err(err) => ctx.log(format!("cannot open {}: {err}", node.path.display())),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// The colours OpenRGB shows: the mode colour on every zone in the Static
/// and the colour modes, otherwise the per-zone colours (all black in Off).
fn import_colors(controller: &OpenRgbController) -> Vec<Rgb> {
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    match mode {
        Some(mode)
            if matches!(mode.name.as_str(), "Static" | "Breathing" | "Dimming")
                && !mode.colors.is_empty() =>
        {
            vec![mode.colors[0]; LED_COUNT]
        }
        _ => controller.effective_colors(),
    }
}

/// Maps an OpenRGB GK30 controller to the id of the node its location names
/// on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != DEVICE_NAME || controller.vendor != VENDOR {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = import_colors(controller);

    if colors.len() != LED_COUNT {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), DEVICE_NAME, colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::openrgb::OpenRgbMode;
    use std::path::PathBuf;

    #[derive(Default)]
    struct Recorder {
        reports: Vec<Vec<u8>>,
    }

    impl Port for Recorder {
        fn send_feature(&mut self, report: &[u8]) -> io::Result<()> {
            self.reports.push(report.to_vec());
            Ok(())
        }
    }

    fn node(interface: Option<u8>, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw2"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-3/input1".to_string(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn palette_indices() {
        let index = |r, g, b| colour_index(Rgb::new(r, g, b));

        assert_eq!(index(255, 0, 0), 0x00); // red
        assert_eq!(index(255, 255, 0), 0x01); // yellow
        assert_eq!(index(0, 255, 0), 0x02); // green
        assert_eq!(index(0, 255, 255), 0x03); // cyan
        assert_eq!(index(0, 0, 255), 0x04); // blue
        assert_eq!(index(255, 0, 255), 0x05); // magenta
        assert_eq!(index(255, 255, 255), 0x06); // white
    }

    #[test]
    fn palette_uses_openrgbs_integer_division() {
        let index = |r, g, b| colour_index(Rgb::new(r, g, b));

        // Only channels equal to the brightest one are on
        assert_eq!(index(200, 100, 0), 0x00);
        assert_eq!(index(10, 10, 200), 0x04);
        assert_eq!(index(30, 30, 30), 0x06);
        assert_eq!(index(1, 1, 0), 0x01);
        // Black is red in the table; the Off mode covers all-black
        assert_eq!(index(0, 0, 0), 0x00);
    }

    #[test]
    fn custom_report_packs_two_zones_per_byte() {
        let colors = [
            Rgb::new(255, 0, 0),     // 0 red
            Rgb::new(0, 255, 0),     // 2 green
            Rgb::new(0, 0, 255),     // 4 blue
            Rgb::new(255, 255, 255), // 6 white
            Rgb::new(255, 255, 0),   // 1 yellow
            Rgb::new(255, 0, 255),   // 5 magenta
        ];

        assert_eq!(
            custom_report(&colors),
            [0x07, 0xFF, 0x70, 0x02, 0x46, 0x15, 0x03, 0x00]
        );
    }

    #[test]
    fn all_black_selects_the_off_mode() {
        assert_eq!(
            custom_report(&[Rgb::BLACK; LED_COUNT]),
            [0x07, 0xFF, 0x00, 0, 0, 0, 0, 0]
        );
    }

    #[test]
    fn a_black_zone_among_colours_is_red() {
        let mut colors = [Rgb::new(0, 0, 255); LED_COUNT];
        colors[1] = Rgb::BLACK;

        // Zone 1 is the low nibble of byte 3: index 0
        assert_eq!(custom_report(&colors)[3], 0x40);
        assert_eq!(custom_report(&colors)[2], 0x70);
    }

    #[test]
    fn device_sends_one_report() {
        let mut device = VigorDevice {
            info: device_info(&node(Some(1), 0xFF01, 1)),
            port: Recorder::default(),
        };

        assert_eq!(device.info().led_count(), 6);
        assert_eq!(device.info().id, "hid:0db0:0b30:usb-0000:00:14.0-3");

        device.set_colors(&[Rgb::new(0, 255, 0); 6]).unwrap();
        assert_eq!(device.port.reports.len(), 1);
        assert_eq!(
            device.port.reports[0],
            [0x07, 0xFF, 0x70, 0x22, 0x22, 0x22, 0x03, 0x00]
        );

        // Fewer colours than zones: the rest is black
        device.set_colors(&[Rgb::WHITE]).unwrap();
        assert_eq!(device.port.reports[1][3], 0x60);
        assert_eq!(device.port.reports[1][4], 0x00);
    }

    #[test]
    fn detection_requires_interface_and_usage() {
        assert!(is_candidate(&node(Some(1), 0xFF01, 1)));
        assert!(!is_candidate(&node(Some(0), 0xFF01, 1)));
        assert!(!is_candidate(&node(Some(1), 0xFF00, 1)));
        assert!(!is_candidate(&node(Some(1), 0xFF01, 2)));
        assert!(!is_candidate(&node(None, 0xFF01, 1)));
    }

    #[test]
    fn imports_a_profile_controller() {
        let nodes = [node(Some(1), 0xFF01, 1)];
        let controller = OpenRgbController {
            name: "MSI Vigor GK30 controller".to_string(),
            vendor: "MSI".to_string(),
            location: "HID: /dev/hidraw2".to_string(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: "Static".to_string(),
                colors: vec![Rgb::new(0, 255, 255)],
            }],
            colors: vec![Rgb::BLACK; 6],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:0db0:0b30:usb-0000:00:14.0-3");
        assert_eq!(config.colors, vec![Rgb::new(0, 255, 255); 6]);

        let custom = OpenRgbController {
            modes: vec![OpenRgbMode {
                name: "Custom".to_string(),
                colors: Vec::new(),
            }],
            colors: vec![Rgb::new(255, 0, 0); 6],
            ..controller.clone()
        };
        assert_eq!(
            import_with(&custom, &nodes).unwrap().colors,
            vec![Rgb::new(255, 0, 0); 6]
        );

        let moved = OpenRgbController {
            location: "HID: /dev/hidraw8".to_string(),
            ..controller
        };
        assert!(import_with(&moved, &nodes).is_none());
    }
}
