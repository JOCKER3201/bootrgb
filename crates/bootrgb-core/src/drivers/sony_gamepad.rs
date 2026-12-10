// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Sony DualShock 4 and DualSense (and DualSense Edge) gamepads: the light
//! bar and, on the DualSense, the five player LEDs.
//!
//! Ported from OpenRGB 1.1 `Controllers/SonyGamepadController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `SonyGamepadControllerDetect.cpp`, `SonyDS4Controller`,
//! `SonyDualSenseController` and their RGB controllers.
//!
//! Matching, as the `REGISTER_HID_DETECTOR` registrations (vendor 0x054C,
//! product id only):
//!
//! | Product | Id | Device |
//! |---|---|---|
//! | DualShock 4 v1 | 0x05C4 | Sony DualShock 4 |
//! | DualShock 4 v2 | 0x09CC | Sony DualShock 4 |
//! | DualShock 4 USB wireless adapter | 0x0BA0 | Sony DualShock 4 |
//! | DualSense | 0x0CE6 | Sony DualSense |
//! | DualSense Edge | 0x0DF2 | Sony DualSense Edge |
//!
//! Zones: DualShock 4 "Controller Zone" (1 LED); DualSense "Lightbar" (1
//! LED) and "Player LEDs" (5 LEDs). A DualSense on Bluetooth (no USB
//! interface number) is named "... (BT)".
//!
//! Protocol (direct colours, no save request exists):
//! - DualShock 4 USB: report 0x05, 11 bytes, `05 07 00 00 00 00 R G B 00 00`.
//! - DualShock 4 Bluetooth: report 0x11, 78 bytes, `11 C0 00 07 00 00 00 00
//!   R G B ...`, the last four bytes are the CRC-32 (little endian) of 0xA2
//!   followed by the first 74 bytes.
//! - DualSense USB: report 0x02, 48 bytes: valid flags `0F 55`, mic LED
//!   byte 9, byte 39 = 0xFF, lightbar brightness byte 43 (`2 - level`),
//!   player LED bitmap byte 44 (`0x20` plus one bit per lit player LED, an
//!   LED is lit when its colour is not black), light bar R, G, B at 45-47.
//! - DualSense Bluetooth: report 0x31, 78 bytes, the same fields one byte
//!   later (after an extra tag byte 0x02), byte 43 = 0x02 (replaces the default blue light bar) and the
//!   CRC-32 over 0xA2 and the first 74 bytes in the last four bytes.
//!
//! The player LEDs only know on and off; any non-black colour lights one.
//!
//! Detection: the DualShock 4 constructor of OpenRGB reads feature report
//! 0x02 and then up to five input reports; a report that starts with 0x11
//! means Bluetooth. Both are reads (on a Bluetooth DualShock 4 the feature
//! report read also makes the controller send its extended 0x11 reports).
//! bootrgb also treats a node on the Bluetooth bus as Bluetooth, and waits
//! at most 200 ms for each report instead of blocking. Nothing is written.
//!
//! Differences from OpenRGB, on the safe side or where its behaviour is
//! undefined:
//! - The DualSense "Direct" mode of OpenRGB sends mic LED mode 1, which
//!   lights the microphone LED. bootrgb sends 0 (off, OpenRGB's "Mic Off
//!   (Direct)" mode) so only the colours that were asked for light up.
//! - `set_colors` uses the DualSense light bar brightness OpenRGB starts
//!   with, level 1 of 2.
//!
//! Lighting modes, as OpenRGB's `RGBController_SonyDS4` and
//! `RGBController_SonyDualSense` (the DualSense modes are values for the mic
//! LED byte; each one is a "direct" mode with per-LED colours and the
//! brightness slider 0-2, initially 1):
//!
//! | Controller | Mode | Value |
//! |---|---|---|
//! | DualShock 4 | Direct | 0 |
//! | DualSense | Direct | 0x01 |
//! | DualSense | Mic Off (Direct) | 0x00 |
//! | DualSense | Mic Pulse (Direct) | 0x02 |
//!
//! "Direct" does what `set_colors` does with the chosen brightness, so it
//! keeps the mic LED off (see above); "Mic Off (Direct)" sends the same
//! report, and "Mic Pulse (Direct)" sets the mic LED byte to 2. None of the
//! modes saves anything: the gamepad shows the report until it is switched
//! off or reconnected.

use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo, BUS_BLUETOOTH};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "sony_gamepad";
const VENDOR: &str = "Sony";
const SONY_VID: u16 = 0x054C;

const DS4_REPORT_USB_LEN: usize = 11;
const BT_REPORT_LEN: usize = 78;
const DUALSENSE_USB_REPORT_LEN: usize = 48;
const PLAYER_LEDS: usize = 5;

/// Brightness range of the DualSense LEDs and the default (OpenRGB).
pub const DUALSENSE_BRIGHTNESS_MAX: u8 = 2;
pub const DUALSENSE_DEFAULT_BRIGHTNESS: u8 = 1;
/// DualSense mic LED modes (OpenRGB `SONY_DUALSENSE_MIC_*_MODE_VALUE`).
pub const DUALSENSE_MIC_LED_OFF: u8 = 0x00;
pub const DUALSENSE_MIC_LED_ON: u8 = 0x01;
pub const DUALSENSE_MIC_LED_PULSE: u8 = 0x02;

/// How long to wait for each input report while looking for the
/// Bluetooth DualShock 4's 0x11 reports, and how many to look at.
const DS4_PROBE_TIMEOUT: Duration = Duration::from_millis(200);
const DS4_PROBE_READS: usize = 5;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Model {
    DualShock4,
    DualSense,
}

/// One OpenRGB registration.
struct Variant {
    model: Model,
    /// The name given to the detector.
    name: &'static str,
    description: &'static str,
    product_id: u16,
}

const VARIANTS: [Variant; 5] = [
    Variant {
        model: Model::DualShock4,
        name: "Sony DualShock 4",
        description: "Sony DualShock 4 Device",
        product_id: 0x05C4,
    },
    Variant {
        model: Model::DualShock4,
        name: "Sony DualShock 4",
        description: "Sony DualShock 4 Device",
        product_id: 0x09CC,
    },
    Variant {
        model: Model::DualShock4,
        name: "Sony DualShock 4",
        description: "Sony DualShock 4 Device",
        product_id: 0x0BA0,
    },
    Variant {
        model: Model::DualSense,
        name: "Sony DualSense",
        description: "Sony DualSense Device",
        product_id: 0x0CE6,
    },
    Variant {
        model: Model::DualSense,
        name: "Sony DualSense Edge",
        description: "Sony DualSense Device",
        product_id: 0x0DF2,
    },
];

fn variant_of(node: &HidDeviceInfo) -> Option<&'static Variant> {
    VARIANTS
        .iter()
        .find(|variant| node.matches(SONY_VID, variant.product_id))
}

/// CRC-32 (IEEE, reflected, as OpenRGB's `CRCPP::CRC::CRC_32`).
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;

    for &byte in data {
        crc ^= u32::from(byte);

        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }

    !crc
}

/// Turns a Bluetooth report that was written with its 0xA2 header in front
/// (79 bytes) into the 78 bytes to write: the CRC-32 over the first 75
/// bytes (header included) goes into the last four bytes, and the header
/// is dropped because the kernel adds it.
fn finish_bluetooth_report(buffer: [u8; BT_REPORT_LEN + 1]) -> [u8; BT_REPORT_LEN] {
    let crc = crc32(&buffer[..BT_REPORT_LEN - 3]);
    let mut out = [0u8; BT_REPORT_LEN];

    out.copy_from_slice(&buffer[1..]);
    out[BT_REPORT_LEN - 4..].copy_from_slice(&crc.to_le_bytes());
    out
}

/// DualShock 4 output report for USB (11 bytes).
pub fn ds4_usb_report(color: Rgb) -> [u8; DS4_REPORT_USB_LEN] {
    [
        0x05, 0x07, 0x00, 0x00, 0x00, 0x00, color.r, color.g, color.b, 0x00, 0x00,
    ]
}

/// DualShock 4 output report for Bluetooth (78 bytes, with CRC).
pub fn ds4_bluetooth_report(color: Rgb) -> [u8; BT_REPORT_LEN] {
    let mut buffer = [0u8; BT_REPORT_LEN + 1];

    buffer[0] = 0xA2;
    buffer[1] = 0x11;
    buffer[2] = 0xC0;
    buffer[3] = 0x00;
    buffer[4] = 0x07;
    buffer[9] = color.r;
    buffer[10] = color.g;
    buffer[11] = color.b;

    finish_bluetooth_report(buffer)
}

/// The player LED bitmap byte: 0x20 plus one bit per non-black colour.
fn player_led_bits(players: &[Rgb]) -> u8 {
    players
        .iter()
        .take(PLAYER_LEDS)
        .enumerate()
        .fold(0x20, |bits, (index, color)| {
            bits + (u8::from(*color != Rgb::BLACK) << index)
        })
}

/// DualSense output report for USB (48 bytes). `colors[0]` is the light
/// bar, `colors[1..=5]` the player LEDs.
pub fn dualsense_usb_report(
    colors: &[Rgb],
    brightness: u8,
    mic_led: u8,
) -> [u8; DUALSENSE_USB_REPORT_LEN] {
    let bar = colors.first().copied().unwrap_or(Rgb::BLACK);
    let players = colors.get(1..).unwrap_or(&[]);
    let mut report = [0u8; DUALSENSE_USB_REPORT_LEN];

    report[0] = 0x02;
    report[1] = 0x0F;
    report[2] = 0x55;
    report[9] = mic_led;
    // Must be above 0 to control the brightness
    report[39] = 0xFF;
    report[43] = 0x02 - brightness.min(DUALSENSE_BRIGHTNESS_MAX);
    report[44] = player_led_bits(players);
    report[45] = bar.r;
    report[46] = bar.g;
    report[47] = bar.b;

    report
}

/// DualSense output report for Bluetooth (78 bytes, with CRC).
pub fn dualsense_bluetooth_report(
    colors: &[Rgb],
    brightness: u8,
    mic_led: u8,
) -> [u8; BT_REPORT_LEN] {
    let bar = colors.first().copied().unwrap_or(Rgb::BLACK);
    let players = colors.get(1..).unwrap_or(&[]);
    let mut buffer = [0u8; BT_REPORT_LEN + 1];

    buffer[0] = 0xA2;
    buffer[1] = 0x31;
    buffer[2] = 0x02;
    buffer[3] = 0x0F;
    buffer[4] = 0x55;
    buffer[11] = mic_led;
    buffer[41] = 0xFF;
    // Bypasses the default blue colour of a Bluetooth connection
    buffer[44] = 0x02;
    buffer[45] = 0x02 - brightness.min(DUALSENSE_BRIGHTNESS_MAX);
    buffer[46] = player_led_bits(players);
    buffer[47] = bar.r;
    buffer[48] = bar.g;
    buffer[49] = bar.b;

    finish_bluetooth_report(buffer)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(SonyGamepad)]
}

struct SonyGamepad;

impl Driver for SonyGamepad {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static Variant)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|node| variant_of(node).map(|variant| (node.clone(), variant)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, variant) in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let mut io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            let (bluetooth, name) = match variant.model {
                Model::DualShock4 => (
                    node.bus_type == BUS_BLUETOOTH || ds4_probe_bluetooth(&mut io),
                    variant.name.to_string(),
                ),
                Model::DualSense => {
                    // OpenRGB: interface number -1 means Bluetooth
                    let bluetooth = node.interface_number.is_none();
                    let name = if bluetooth {
                        format!("{} (BT)", variant.name)
                    } else {
                        variant.name.to_string()
                    };
                    (bluetooth, name)
                }
            };

            ctx.log(format!(
                "{path}: {name} over {}",
                if bluetooth { "Bluetooth" } else { "USB" }
            ));
            devices.push(Box::new(Gamepad {
                info: build_info(&node, variant.model, name),
                model: variant.model,
                bluetooth,
                io,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// OpenRGB `SonyDS4Controller` constructor: read feature report 0x02, then
/// look at up to five input reports; a report id of 0x11 means Bluetooth.
fn ds4_probe_bluetooth(io: &mut HidDevice) -> bool {
    let mut feature = [0u8; 64];
    feature[0] = 0x02;
    let _ = io.get_feature_report(&mut feature);

    let mut report = [0u8; 64];

    for _ in 0..DS4_PROBE_READS {
        report.fill(0);

        match io.read_timeout(&mut report, DS4_PROBE_TIMEOUT) {
            Ok(length) if length > 0 && report[0] == 0x11 => return true,
            Ok(_) => {}
            Err(_) => return false,
        }
    }

    false
}

fn build_info(node: &HidDeviceInfo, model: Model, name: String) -> DeviceInfo {
    let zones = match model {
        Model::DualShock4 => vec![ZoneInfo::fixed("Controller Zone", 1)],
        Model::DualSense => vec![
            ZoneInfo::fixed("Lightbar", 1),
            ZoneInfo::fixed("Player LEDs", PLAYER_LEDS),
        ],
    };

    DeviceInfo {
        id: node.stable_id(),
        name,
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Other,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones,
    }
}

/// Maps an OpenRGB gamepad controller to the node its location names. The
/// controller names are "Sony DualShock 4", "Sony DualSense", "Sony
/// DualSense Edge" and the DualSense ones with " (BT)".
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    let base_name = controller
        .name
        .strip_suffix(" (BT)")
        .unwrap_or(&controller.name);
    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| {
        node.path.as_os_str() == path
            && variant_of(node).is_some_and(|variant| {
                variant.description == controller.description && variant.name == base_name
            })
    })?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        controller.name.clone(),
        colors,
    ))
}

struct Gamepad {
    info: DeviceInfo,
    model: Model,
    bluetooth: bool,
    io: HidDevice,
}

/// OpenRGB's `SONY_DUALSENSE_BRIGHTNESS_MIN`.
const DUALSENSE_BRIGHTNESS_MIN: u32 = 0;
/// OpenRGB's `SONY_DUALSENSE_DIRECT_MODE_VALUE`.
const DUALSENSE_DIRECT_MODE: u32 = 0x01;

/// The mode list of OpenRGB's `RGBController_SonyDS4` and
/// `RGBController_SonyDualSense` constructors.
fn gamepad_modes(model: Model) -> Vec<ModeInfo> {
    match model {
        Model::DualShock4 => vec![ModeInfo::new("Direct", 0).with_per_led_colors()],
        Model::DualSense => {
            let mode = |name: &str, value: u8| {
                ModeInfo::new(name, u32::from(value))
                    .with_per_led_colors()
                    .with_brightness(
                        DUALSENSE_BRIGHTNESS_MIN,
                        u32::from(DUALSENSE_BRIGHTNESS_MAX),
                        u32::from(DUALSENSE_DEFAULT_BRIGHTNESS),
                    )
            };

            vec![
                mode("Direct", DUALSENSE_DIRECT_MODE as u8),
                mode("Mic Off (Direct)", DUALSENSE_MIC_LED_OFF),
                mode("Mic Pulse (Direct)", DUALSENSE_MIC_LED_PULSE),
            ]
        }
    }
}

/// The output report `DeviceUpdateLEDs` sends in mode `mode` of a gamepad.
fn mode_report(
    model: Model,
    bluetooth: bool,
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> Vec<u8> {
    match (model, bluetooth) {
        (Model::DualShock4, false) => {
            ds4_usb_report(colors.first().copied().unwrap_or(Rgb::BLACK)).to_vec()
        }
        (Model::DualShock4, true) => {
            ds4_bluetooth_report(colors.first().copied().unwrap_or(Rgb::BLACK)).to_vec()
        }
        (Model::DualSense, bluetooth) => {
            // The "Direct" mode keeps the mic LED off, like `set_colors`
            let mic_led = if mode.value == DUALSENSE_DIRECT_MODE {
                DUALSENSE_MIC_LED_OFF
            } else {
                mode.value as u8
            };
            let brightness = settings.brightness as u8;

            if bluetooth {
                dualsense_bluetooth_report(colors, brightness, mic_led).to_vec()
            } else {
                dualsense_usb_report(colors, brightness, mic_led).to_vec()
            }
        }
    }
}

/// The output report `set_colors` sends: the lights as asked, the
/// DualSense microphone LED off (which also ends the "Mic Pulse" mode) and
/// the default light bar brightness.
fn colors_report(model: Model, bluetooth: bool, colors: &[Rgb]) -> Vec<u8> {
    match (model, bluetooth) {
        (Model::DualShock4, false) => {
            ds4_usb_report(colors.first().copied().unwrap_or(Rgb::BLACK)).to_vec()
        }
        (Model::DualShock4, true) => {
            ds4_bluetooth_report(colors.first().copied().unwrap_or(Rgb::BLACK)).to_vec()
        }
        (Model::DualSense, false) => {
            dualsense_usb_report(colors, DUALSENSE_DEFAULT_BRIGHTNESS, DUALSENSE_MIC_LED_OFF)
                .to_vec()
        }
        (Model::DualSense, true) => {
            dualsense_bluetooth_report(colors, DUALSENSE_DEFAULT_BRIGHTNESS, DUALSENSE_MIC_LED_OFF)
                .to_vec()
        }
    }
}

impl Gamepad {
    fn write(&mut self, report: &[u8]) -> Result<(), Error> {
        self.io
            .write(report)
            .map_err(|err| Error::io("writing the output report", err))?;
        Ok(())
    }
}

impl Device for Gamepad {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let report = colors_report(self.model, self.bluetooth, colors);

        self.write(&report)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        gamepad_modes(self.model)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = self.modes();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("no lighting mode {index}")))?;
        let report = mode_report(self.model, self.bluetooth, mode, settings, colors);

        self.write(&report)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ColorMode, ModeChoice, ModeFlags};
    use std::path::PathBuf;

    fn node(product_id: u16, interface: Option<u8>, bus_type: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw9"),
            sysfs_path: PathBuf::new(),
            bus_type,
            vendor_id: SONY_VID,
            product_id,
            interface_number: interface,
            serial: "aa:bb:cc:dd:ee:ff".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: vec![HidUsage {
                page: 0x01,
                usage: 0x05,
            }],
        }
    }

    #[test]
    fn crc32_matches_the_standard_check_value() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32(b""), 0);
    }

    #[test]
    fn registrations() {
        for (product, model, name) in [
            (0x05C4, Model::DualShock4, "Sony DualShock 4"),
            (0x09CC, Model::DualShock4, "Sony DualShock 4"),
            (0x0BA0, Model::DualShock4, "Sony DualShock 4"),
            (0x0CE6, Model::DualSense, "Sony DualSense"),
            (0x0DF2, Model::DualSense, "Sony DualSense Edge"),
        ] {
            let variant = variant_of(&node(product, Some(3), BUS_USB)).unwrap();
            assert_eq!(variant.model, model);
            assert_eq!(variant.name, name);
        }

        assert!(variant_of(&node(0x05C5, Some(3), BUS_USB)).is_none());
    }

    #[test]
    fn ds4_usb() {
        assert_eq!(
            ds4_usb_report(Rgb::new(1, 2, 3)),
            [0x05, 0x07, 0, 0, 0, 0, 1, 2, 3, 0, 0]
        );
    }

    #[test]
    fn ds4_bluetooth() {
        let report = ds4_bluetooth_report(Rgb::new(0x11, 0x22, 0x33));

        assert_eq!(&report[..4], &[0x11, 0xC0, 0x00, 0x07]);
        assert_eq!(&report[8..11], &[0x11, 0x22, 0x33]);
        assert!(report[11..74].iter().all(|&byte| byte == 0));

        // The CRC covers the 0xA2 header and the first 74 bytes
        let mut signed = vec![0xA2];
        signed.extend_from_slice(&report[..74]);
        assert_eq!(report[74..], crc32(&signed).to_le_bytes());
    }

    #[test]
    fn dualsense_usb() {
        let colors = [
            Rgb::new(10, 20, 30),
            Rgb::new(1, 0, 0),
            Rgb::BLACK,
            Rgb::new(0, 0, 1),
            Rgb::BLACK,
            Rgb::new(5, 5, 5),
        ];
        let report = dualsense_usb_report(&colors, 1, DUALSENSE_MIC_LED_OFF);

        assert_eq!(report.len(), 48);
        assert_eq!(&report[..3], &[0x02, 0x0F, 0x55]);
        assert_eq!(report[9], 0);
        assert_eq!(report[39], 0xFF);
        assert_eq!(report[43], 0x01);
        // Players 1, 3 and 5
        assert_eq!(report[44], 0x20 + 0b10101);
        assert_eq!(&report[45..48], &[10, 20, 30]);

        let bright = dualsense_usb_report(&colors, 2, DUALSENSE_MIC_LED_ON);
        assert_eq!(bright[43], 0x00);
        assert_eq!(bright[9], 1);
        // Out-of-range brightness is clamped
        assert_eq!(dualsense_usb_report(&colors, 9, 0)[43], 0x00);
    }

    #[test]
    fn dualsense_bluetooth_is_the_usb_report_shifted() {
        let colors = [Rgb::new(10, 20, 30), Rgb::new(1, 1, 1), Rgb::BLACK];
        let usb = dualsense_usb_report(&colors, 1, 0);
        let bt = dualsense_bluetooth_report(&colors, 1, 0);

        assert_eq!(bt.len(), 78);
        assert_eq!(bt[0], 0x31);
        assert_eq!(bt[1], 0x02);
        assert_eq!(&bt[2..4], &[0x0F, 0x55]);
        // Shared fields sit one byte later (bt[1] is an extra tag byte)
        assert_eq!(bt[10], usb[9]);
        assert_eq!(bt[40], usb[39]);
        assert_eq!(bt[43], 0x02);
        assert_eq!(bt[44], usb[43]);
        assert_eq!(bt[45], usb[44]);
        assert_eq!(&bt[46..49], &usb[45..48]);

        let mut signed = vec![0xA2];
        signed.extend_from_slice(&bt[..74]);
        assert_eq!(bt[74..], crc32(&signed).to_le_bytes());
    }

    #[test]
    fn dualsense_names_and_import() {
        let usb = node(0x0CE6, Some(3), BUS_USB);
        let info = build_info(&usb, Model::DualSense, "Sony DualSense".into());

        assert_eq!(info.zones.len(), 2);
        assert_eq!(info.led_count(), 6);
        assert_eq!(info.id, "hid:054c:0ce6:aa:bb:cc:dd:ee:ff");

        let controller = OpenRgbController {
            name: "Sony DualSense (BT)".into(),
            description: "Sony DualSense Device".into(),
            location: "HID: /dev/hidraw9".into(),
            colors: vec![Rgb::new(1, 2, 3); 6],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &[usb]).unwrap();

        assert_eq!(config.name, "Sony DualSense (BT)");
        assert_eq!(config.colors.len(), 6);

        let ds4 = OpenRgbController {
            name: "Sony DualShock 4".into(),
            description: "Sony DualShock 4 Device".into(),
            location: "HID: /dev/hidraw9".into(),
            colors: vec![Rgb::WHITE],
            ..OpenRgbController::default()
        };
        // The node is a DualSense, not a DualShock 4
        assert!(import_with(&ds4, &[node(0x0CE6, Some(3), BUS_USB)]).is_none());
        assert!(import_with(&ds4, &[node(0x09CC, Some(3), BUS_USB)]).is_some());
    }

    #[test]
    fn mode_lists_are_consistent() {
        for model in [Model::DualShock4, Model::DualSense] {
            assert!(check_modes(&gamepad_modes(model)).is_empty());
        }
    }

    #[test]
    fn mode_lists_follow_openrgb() {
        let ds4 = gamepad_modes(Model::DualShock4);

        assert_eq!(ds4.len(), 1);
        assert_eq!(ds4[0].name, "Direct");
        assert_eq!(ds4[0].value, 0);
        assert_eq!(ds4[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(ds4[0].defaults.color_mode, ColorMode::PerLed);

        let dualsense = gamepad_modes(Model::DualSense);
        let names: Vec<&str> = dualsense.iter().map(|mode| mode.name.as_str()).collect();

        assert_eq!(names, ["Direct", "Mic Off (Direct)", "Mic Pulse (Direct)"]);
        assert_eq!(
            dualsense.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0x01, 0x00, 0x02]
        );
        for mode in &dualsense {
            assert_eq!(mode.flags, ModeFlags::PER_LED_COLOR | ModeFlags::BRIGHTNESS);
            assert_eq!((mode.brightness_min, mode.brightness_max), (0, 2));
            assert_eq!(mode.defaults.brightness, 1);
            assert_eq!(mode.defaults.color_mode, ColorMode::PerLed);
        }
    }

    #[test]
    fn dualsense_modes_set_the_mic_led_and_brightness() {
        let modes = gamepad_modes(Model::DualSense);
        let colors = [Rgb::new(10, 20, 30), Rgb::new(1, 0, 0), Rgb::BLACK];

        for (index, mic_led, brightness) in [(0, 0, 2), (1, 0, 0), (2, 2, 1)] {
            let settings = modes[index].settings(&ModeChoice {
                brightness: Some(brightness),
                ..ModeChoice::new(&modes[index].name)
            });
            let usb = mode_report(Model::DualSense, false, &modes[index], &settings, &colors);
            let bt = mode_report(Model::DualSense, true, &modes[index], &settings, &colors);

            assert_eq!(
                usb,
                dualsense_usb_report(&colors, brightness as u8, mic_led).to_vec()
            );
            assert_eq!(
                bt,
                dualsense_bluetooth_report(&colors, brightness as u8, mic_led).to_vec()
            );
            assert_eq!(usb[9], mic_led);
            assert_eq!(usb[43], 2 - brightness as u8);
            assert_eq!(&usb[45..48], &[10, 20, 30]);
            assert_eq!(bt[10], mic_led);
        }
    }

    #[test]
    fn direct_mode_equals_the_colour_path_at_default_brightness() {
        let modes = gamepad_modes(Model::DualSense);
        let colors = [Rgb::new(7, 8, 9), Rgb::WHITE];
        let settings = modes[0].settings(&ModeChoice::new("Direct"));

        assert_eq!(
            mode_report(Model::DualSense, false, &modes[0], &settings, &colors),
            dualsense_usb_report(&colors, DUALSENSE_DEFAULT_BRIGHTNESS, DUALSENSE_MIC_LED_OFF)
                .to_vec()
        );
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // Every report is complete, the microphone LED byte included, so
        // set_colors after "Mic Pulse" switches the pulse off and sends what
        // a fresh instance sends
        let modes = gamepad_modes(Model::DualSense);
        let colors = [Rgb::new(7, 8, 9), Rgb::WHITE, Rgb::BLACK];
        let pulse = &modes[2];
        let settings = pulse.settings(&ModeChoice::new("Mic Pulse (Direct)"));

        for bluetooth in [false, true] {
            let effect = mode_report(Model::DualSense, bluetooth, pulse, &settings, &colors);
            let plain = colors_report(Model::DualSense, bluetooth, &colors);
            let mic = if bluetooth { 10 } else { 9 };

            assert_eq!(effect[mic], DUALSENSE_MIC_LED_PULSE);
            assert_eq!(plain[mic], DUALSENSE_MIC_LED_OFF);
            assert_ne!(effect, plain);

            // Direct is the colour path at the default brightness
            let direct = modes[0].settings(&ModeChoice::new("Direct"));
            assert_eq!(
                mode_report(Model::DualSense, bluetooth, &modes[0], &direct, &colors),
                plain
            );
        }

        // The DualShock 4 has only Direct, which is the colour path
        let ds4 = gamepad_modes(Model::DualShock4);
        let direct = ds4[0].settings(&ModeChoice::new("Direct"));

        for bluetooth in [false, true] {
            assert_eq!(
                mode_report(Model::DualShock4, bluetooth, &ds4[0], &direct, &colors),
                colors_report(Model::DualShock4, bluetooth, &colors)
            );
        }
    }

    #[test]
    fn dualshock_direct_mode_reports() {
        let modes = gamepad_modes(Model::DualShock4);
        let settings = modes[0].settings(&ModeChoice::new("Direct"));
        let colors = [Rgb::new(1, 2, 3)];

        assert_eq!(
            mode_report(Model::DualShock4, false, &modes[0], &settings, &colors),
            ds4_usb_report(colors[0]).to_vec()
        );
        assert_eq!(
            mode_report(Model::DualShock4, true, &modes[0], &settings, &colors),
            ds4_bluetooth_report(colors[0]).to_vec()
        );
    }
}
