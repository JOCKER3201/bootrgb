// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Red Square Keyrox TKL keyboards (87 keys, per-key RGB) over hidraw.
//!
//! Ported from OpenRGB release 1.1, `Controllers/RedSquareKeyroxController`
//! (cafeed28, GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU` for "Red Square Keyrox TKL"
//! (0x1A2C:0x1511) and "Red Square Keyrox TKL V2" (0x1A2C:0x2511), both USB
//! interface 3, usage page 0xFF00, usage 2. The node is only opened;
//! nothing is sent during detection, so a dry run behaves like a normal run.
//!
//! # Writing
//!
//! `set_colors` is OpenRGB's "Custom" mode, the only per-key mode. Every
//! command is a 521-byte feature report (report id 0 followed by 520 data
//! bytes) followed by a 10 ms pause. On the first call of a device instance
//! the mode switch OpenRGB sends is replayed: data `[4]=0x01, [6]=0x04,
//! [8]=0x0C` ("set mode, custom"). Each call then sends the LED data
//! packet: `[4]=0xB0, [5]=0x01, [6]=0x07` and, for LED `i`, `R G B 0xFF` at
//! data offset `8 + 4 * position[i]` (the position table of the TKL
//! board, brightness 0xFF in the alpha slot).
//!
//! The mode command only selects the active effect. No save command exists
//! in OpenRGB's protocol for this keyboard and none is sent; whether the
//! keyboard remembers the selected mode itself is not known.
//!
//! # LED layout
//!
//! One zone, "Keyboard", with 87 LEDs in OpenRGB's matrix scan order (rows
//! top to bottom, left to right: Escape ... Right Arrow); [`led_names`]
//! lists the names.
//!
//! Skipped from OpenRGB: the hardware effect modes (wave, const, breathe,
//! heartrate, point, winnower, stars, spectrum, plumflower, shoot,
//! ambilight rotate, ripple; `SetModeData`), which the boot tool does not
//! use, and the matrix map. OpenRGB only knows the TKL variant ("other
//! Keyrox boards" are a TODO there), so only the TKL is matched.

use std::io;
use std::path::Path;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "red_square_keyrox";
const VENDOR: &str = "Red Square";

/// `RED_SQUARE_VID`, `RED_SQUARE_KEYROX_TKL_PID`,
/// `RED_SQUARE_KEYROX_TKL_V2_PID` with the names OpenRGB registers.
const VENDOR_ID: u16 = 0x1A2C;
const VARIANTS: [(u16, &str); 2] = [
    (0x1511, "Red Square Keyrox TKL"),
    (0x2511, "Red Square Keyrox TKL V2"),
];
const INTERFACE: u8 = 3;
const USAGE_PAGE: u16 = 0xFF00;
const USAGE: u16 = 2;

/// `PACKET_DATA_LENGTH`; the report adds the leading report id.
const PACKET_DATA_LENGTH: usize = 520;
/// `CUSTOM_MODE_VALUE`.
const MODE_CUSTOM: u8 = 0x0C;
/// Custom mode stores brightness in the alpha byte, 0x00-0xFF.
const CUSTOM_BRIGHTNESS: u8 = 0xFF;

/// Names of the 87 keys, in matrix scan order (`keyrox_tkl.led_names`).
const LED_NAMES: [&str; 87] = [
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
    "Key: Print Screen",
    "Key: Scroll Lock",
    "Key: Pause/Break",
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
    "Key: Insert",
    "Key: Home",
    "Key: Page Up",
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
    "Key: Delete",
    "Key: End",
    "Key: Page Down",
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
    "Key: Left Control",
    "Key: Left Windows",
    "Key: Left Alt",
    "Key: Space",
    "Key: Right Alt",
    "Key: Right Fn",
    "Key: Menu",
    "Key: Right Control",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Right Arrow",
];

/// Position of each LED in the data packet (`led_sequence_positions`).
const POSITIONS: [u8; 87] = [
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25,
    26, 27, 28, 29, 30, 31, 32, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 70, 51, 52, 53,
    58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 50, 75, 77, 78, 79, 80, 81, 82, 83, 84, 85, 86,
    88, 89, 94, 95, 96, 98, 100, 101, 102, 103, 104, 105, 106,
];

/// The matrix of the TKL board (`keyrox_tkl.matrix_map`, `NA` = 0xFF),
/// kept to document that the scan order is the LED order.
#[cfg(test)]
const MATRIX: [[u8; 18]; 6] = {
    const NA: u8 = 0xFF;
    [
        [0, NA, 1, 2, 3, 4, 5, 6, 7, 8, NA, 9, 10, 11, 12, 13, 14, 15],
        [
            16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, NA, 30, 31, 32,
        ],
        [
            33, NA, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49,
        ],
        [
            50, NA, 51, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, NA, 62, NA, NA, NA,
        ],
        [
            63, NA, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, NA, 74, NA, NA, 75, NA,
        ],
        [
            76, 77, 78, NA, NA, NA, 79, NA, NA, NA, 80, 81, NA, 82, 83, 84, 85, 86,
        ],
    ]
};

/// The names of the 87 LEDs, in colour order.
pub fn led_names() -> Vec<&'static str> {
    LED_NAMES.to_vec()
}

/// A command as OpenRGB's `Send` frames it: report id 0, then 520 bytes.
fn report(data: &[u8; PACKET_DATA_LENGTH]) -> [u8; PACKET_DATA_LENGTH + 1] {
    let mut report = [0u8; PACKET_DATA_LENGTH + 1];
    report[1..].copy_from_slice(data);
    report
}

/// `SetMode` for the custom mode.
fn mode_data() -> [u8; PACKET_DATA_LENGTH] {
    let mut data = [0u8; PACKET_DATA_LENGTH];
    data[4] = 0x01;
    data[6] = 0x04;
    data[8] = MODE_CUSTOM;
    data
}

/// `SetLEDsData` in custom mode.
fn leds_data(colors: &[Rgb]) -> [u8; PACKET_DATA_LENGTH] {
    let mut data = [0u8; PACKET_DATA_LENGTH];
    data[4] = 0xB0;
    data[5] = 0x01;
    data[6] = 0x07;

    for (color, &position) in colors.iter().zip(POSITIONS.iter()) {
        let offset = 7 + usize::from(position) * 4;
        data[offset + 1] = color.r;
        data[offset + 2] = color.g;
        data[offset + 3] = color.b;
        data[offset + 4] = CUSTOM_BRIGHTNESS;
    }

    data
}

/// Feature-report output, so the write sequences can be tested.
trait Sink {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()>;
    fn pause(&mut self, duration: Duration);
}

impl Sink for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
        self.send_feature_report(data).map(|_| ())
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

struct KeyroxDevice<S: Sink> {
    info: DeviceInfo,
    sink: S,
    /// Custom mode has been selected by this instance.
    custom_selected: bool,
}

impl<S: Sink> KeyroxDevice<S> {
    /// OpenRGB `Send`: one feature report, then 10 ms.
    fn send(&mut self, data: &[u8; PACKET_DATA_LENGTH]) -> io::Result<()> {
        self.sink.send_feature(&report(data))?;
        self.sink.pause(Duration::from_millis(10));
        Ok(())
    }
}

impl<S: Sink + Send> Device for KeyroxDevice<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_NAMES.len() {
            return Err(Error::config(format!(
                "{}: expected {} colours, got {}",
                self.info.name,
                LED_NAMES.len(),
                colors.len()
            )));
        }

        let context = format!("writing the colours of {}", self.info.name);

        if !self.custom_selected {
            self.send(&mode_data())
                .map_err(|err| Error::io(context.clone(), err))?;
            self.custom_selected = true;
        }

        self.send(&leds_data(colors))
            .map_err(|err| Error::io(context, err))
    }
}

/// The name OpenRGB registers for a matching node.
fn variant_name(info: &HidDeviceInfo) -> Option<&'static str> {
    if info.vendor_id != VENDOR_ID
        || info.interface_number != Some(INTERFACE)
        || !info.has_usage(USAGE_PAGE, USAGE)
    {
        return None;
    }

    VARIANTS
        .iter()
        .find(|&&(product_id, _)| product_id == info.product_id)
        .map(|&(_, name)| name)
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    variant_name(info).is_some()
}

fn device_info(id: String, name: &str, location: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location,
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", LED_NAMES.len())],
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

struct RedSquareKeyroxDriver;

impl Driver for RedSquareKeyroxDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<(HidDeviceInfo, &'static str)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|info| variant_name(info).map(|name| (info.clone(), name)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (info, name) in &candidates {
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
            devices.push(Box::new(KeyroxDevice {
                info: device_info(id, name, info.location()),
                sink: hid,
                custom_selected: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB "Red Square Keyrox TKL" controller to the node its
/// location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR {
        return None;
    }

    let path = Path::new(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path.as_path() == path && is_supported(node))?;
    let name = variant_name(node)?;

    if controller.name != name {
        return None;
    }

    let colors = import_colors(controller)?;

    Some(DeviceConfig::new(node.stable_id(), name, colors))
}

/// The colour of every key as OpenRGB shows it: the stored per-LED colours
/// in Custom mode, the "Const" colour on every key in that mode.
fn import_colors(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    let colors = match mode {
        Some(mode) if mode.name == "Const" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; LED_NAMES.len()]
        }
        _ => controller.effective_colors(),
    };

    (colors.len() == LED_NAMES.len()).then_some(colors)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(RedSquareKeyroxDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dmi::DmiInfo;
    use crate::hid::HidUsage;
    use crate::openrgb::OpenRgbMode;
    use std::path::PathBuf;

    fn node(path: &str, product_id: u16, interface: u8, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input3".to_string(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[derive(Debug, PartialEq, Eq)]
    enum Sent {
        Feature(Vec<u8>),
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

        fn pause(&mut self, duration: Duration) {
            self.sent.push(Sent::Pause(duration.as_millis() as u64));
        }
    }

    fn device() -> KeyroxDevice<Recorder> {
        KeyroxDevice {
            info: device_info(
                "hid:1a2c:1511:x".into(),
                "Red Square Keyrox TKL",
                String::new(),
            ),
            sink: Recorder::default(),
            custom_selected: false,
        }
    }

    #[test]
    fn matches_both_variants_on_interface_3() {
        let tkl = node("/dev/hidraw2", 0x1511, 3, 0xFF00, 2);
        let v2 = node("/dev/hidraw2", 0x2511, 3, 0xFF00, 2);

        assert_eq!(variant_name(&tkl), Some("Red Square Keyrox TKL"));
        assert_eq!(variant_name(&v2), Some("Red Square Keyrox TKL V2"));
        assert_eq!(
            variant_name(&node("/dev/hidraw2", 0x1511, 2, 0xFF00, 2)),
            None
        );
        assert_eq!(
            variant_name(&node("/dev/hidraw2", 0x1511, 3, 0xFF00, 1)),
            None
        );
        assert_eq!(
            variant_name(&node("/dev/hidraw2", 0x1511, 3, 0xFF01, 2)),
            None
        );
        assert_eq!(
            variant_name(&node("/dev/hidraw2", 0x3511, 3, 0xFF00, 2)),
            None
        );
    }

    #[test]
    fn scan_order_is_the_led_order() {
        let mut next = 0u8;

        for row in MATRIX {
            for key in row {
                if key != 0xFF {
                    assert_eq!(key, next);
                    next += 1;
                }
            }
        }

        assert_eq!(usize::from(next), LED_NAMES.len());
        assert_eq!(POSITIONS.len(), LED_NAMES.len());

        // Every position once, inside the packet.
        let mut positions = POSITIONS.to_vec();
        positions.sort_unstable();
        positions.dedup();
        assert_eq!(positions.len(), 87);
        assert!(positions
            .iter()
            .all(|&p| 8 + usize::from(p) * 4 + 3 < PACKET_DATA_LENGTH));

        let names = led_names();
        assert_eq!(names[0], "Key: Escape");
        assert_eq!(names[16], "Key: `");
        assert_eq!(names[46], "Key: \\ (ANSI)");
        assert_eq!(names[86], "Key: Right Arrow");
        let mut unique = names.clone();
        unique.sort_unstable();
        unique.dedup();
        assert_eq!(unique.len(), 87);
    }

    #[test]
    fn mode_and_led_packets() {
        let framed = report(&mode_data());

        assert_eq!(framed.len(), 521);
        assert_eq!(framed[0], 0);
        assert_eq!(framed[5], 0x01);
        assert_eq!(framed[7], 0x04);
        assert_eq!(framed[9], 0x0C);
        assert_eq!(framed.iter().filter(|&&byte| byte != 0).count(), 3);

        let mut colors = vec![Rgb::BLACK; 87];
        colors[0] = Rgb::new(1, 2, 3); // Escape, position 0
        colors[46] = Rgb::new(4, 5, 6); // backslash, position 70
        colors[86] = Rgb::new(7, 8, 9); // Right Arrow, position 106
        let data = leds_data(&colors);

        assert_eq!(data[4..7], [0xB0, 0x01, 0x07]);
        assert_eq!(data[8..12], [1, 2, 3, 0xFF]);
        assert_eq!(data[8 + 70 * 4..12 + 70 * 4], [4, 5, 6, 0xFF]);
        assert_eq!(data[8 + 106 * 4..12 + 106 * 4], [7, 8, 9, 0xFF]);
        // A LED that is off still carries full brightness.
        assert_eq!(data[8 + 4..12 + 4], [0, 0, 0, 0xFF]);
        // Positions without a key stay zero (position 33 is unused).
        assert!(data[8 + 33 * 4..12 + 33 * 4].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn first_write_selects_custom_mode() {
        let mut device = device();
        let colors = vec![Rgb::new(5, 6, 7); 87];

        device.set_colors(&colors).unwrap();
        assert_eq!(
            device.sink.sent,
            vec![
                Sent::Feature(report(&mode_data()).to_vec()),
                Sent::Pause(10),
                Sent::Feature(report(&leds_data(&colors)).to_vec()),
                Sent::Pause(10),
            ]
        );

        device.sink.sent.clear();
        device.set_colors(&colors).unwrap();
        assert_eq!(device.sink.sent.len(), 2);

        assert!(device.set_colors(&colors[..5]).is_err());
    }

    #[test]
    fn unopenable_node_is_logged_not_fatal() {
        let mut ctx = DetectContext::with_parts(
            Vec::new(),
            vec![node("/nonexistent/hidraw99", 0x2511, 3, 0xFF00, 2)],
            DmiInfo::default(),
            true,
        );

        assert!(RedSquareKeyroxDriver.detect(&mut ctx).is_empty());
        assert!(ctx
            .messages()
            .iter()
            .any(|line| line.contains("cannot open")));
    }

    fn controller(
        name: &str,
        mode: &str,
        colors: Vec<Rgb>,
        mode_colors: Vec<Rgb>,
    ) -> OpenRgbController {
        OpenRgbController {
            name: name.to_string(),
            vendor: VENDOR.to_string(),
            location: "HID: /dev/hidraw2".to_string(),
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
    fn imports_profiles_for_the_matching_variant() {
        let nodes = vec![node("/dev/hidraw2", 0x2511, 3, 0xFF00, 2)];
        let custom = vec![Rgb::new(1, 2, 3); 87];
        let v2 = "Red Square Keyrox TKL V2";

        let config =
            import_with(&controller(v2, "Custom", custom.clone(), vec![]), &nodes).unwrap();
        assert_eq!(config.id, nodes[0].stable_id());
        assert_eq!(config.name, v2);
        assert_eq!(config.colors, custom);

        let white = Rgb::WHITE;
        let config = import_with(
            &controller(v2, "Const", custom.clone(), vec![white]),
            &nodes,
        )
        .unwrap();
        assert_eq!(config.colors, vec![white; 87]);

        // The name must be the one of the variant the node is.
        assert!(import_with(
            &controller("Red Square Keyrox TKL", "Custom", custom, vec![]),
            &nodes
        )
        .is_none());
        assert!(import_with(
            &controller(v2, "Custom", vec![Rgb::BLACK; 3], vec![]),
            &nodes
        )
        .is_none());
    }
}
