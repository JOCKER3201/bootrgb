// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Wooting analog keyboards (One, Two, Two LE/HE, 60HE family, 80HE, UwU
//! RGB) over hidraw: legacy V1 firmware, V2 firmware and V2.12+ ("V3")
//! firmware.
//!
//! **This driver is meant to be disabled by default** ([`DEFAULT_DISABLED`]).
//! Wooting's own software (Wootility) drives the same configuration
//! interface; the owner of this machine uses Wootility, so bootrgb must not
//! touch these keyboards unless the driver is switched on explicitly.
//!
//! Ported from OpenRGB release 1.1
//! `Controllers/WootingKeyboardController` (Chris M, Diogo Trindade,
//! GPL-2.0-or-later). Note that the OpenRGB tree on this machine has the
//! Wooting detector registrations under `#if 0`; the ported table is the one
//! upstream registers.
//!
//! # Detection
//!
//! * Legacy V1 firmware: vendor 0x03EB, products 0xFF01 (One) and 0xFF02
//!   (Two), any node with usage page 0x1337 (`REGISTER_HID_DETECTOR_P`).
//! * Everything else: vendor 0x31E3, the base products 0x1100 (One), 0x1200
//!   (Two), 0x1210 (Two Lekker Edition), 0x1220 (Two HE), 0x1230 (Two HE
//!   ARM), 0x1300 (60HE), 0x1310 (60HE ARM), 0x1320 (60HE+), 0x1340
//!   (60HEv2), 0x1400 (80HE) and 0x1510 (UwU RGB), each with the three
//!   gamepad emulation variants `base | 0` (Xbox input), `base | 1`
//!   (DirectInput) and `base | 2` (none), on any interface and usage.
//!   A node with usage page 0x1337 uses the V2 protocol, a node with usage
//!   page 0xFF55 the V3 protocol, other nodes of the keyboard are ignored.
//!
//! The keyboard size comes from the product id (`pid & 0xFFF0`, the legacy
//! products by exact value); unknown products would be treated as full size.
//!
//! Nothing is written during detection. OpenRGB's constructors send the
//! "colour init" feature report (command 33) right away; here it is sent
//! with the first [`Device::set_colors`] call, followed by the same 50 ms
//! pause. The reset commands (single/all keys back to the profile colours)
//! are never sent, so the colours stay until the keyboard loses power or
//! another program resets them.
//!
//! # Protocol
//!
//! All three variants take one frame of 6 x 21 positions (row * 21 +
//! column of the full-size keyboard). Keys are looked up in the layout of
//! the keyboard size (`layouts.rs`, LED order as in OpenRGB's `leds`
//! vector, one zone named `Keys`).
//!
//! * V1: five output reports of 129 bytes, `00 D0 DA 0B <slave> <start>
//!   <96 PWM bytes> <CRC16-CCITT little endian>`, 8-bit colour, PWM memory
//!   map of the LED driver chips.
//! * V2: one output report of 257 bytes, `00 D0 DA 0B` followed by the
//!   frame as RGB565, little endian.
//! * V3: one output report of 2046 bytes, report id 4, `04 D1 DA 0B`
//!   followed by the same RGB565 frame.
//!
//! # Lighting modes
//!
//! OpenRGB (`effects :x:`) offers one mode, "Direct" (value 0xFFFF, per-LED
//! colours), and its `DeviceUpdateMode()` is empty; the keyboard's own
//! effects belong to Wootility and are not ported.
//!
//! Features the OpenRGB driver does not have (profiles, key mapping,
//! analog settings) are not touched.

mod layouts;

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

const DRIVER_NAME: &str = "wooting";
const VENDOR: &str = "Wooting";

/// OpenRGB's value of the Direct mode.
const DIRECT_MODE_VALUE: u32 = 0xFFFF;

/// The driver is off unless the user enables it (the owner uses
/// Wootility). The integrator must honour this when building the default
/// list of disabled drivers.
pub const DEFAULT_DISABLED: bool = true;

/// Atmel vendor id of the V1 firmware.
const OLD_VID: u16 = 0x03EB;
/// Wooting vendor id.
const NEW_VID: u16 = 0x31E3;

const USAGE_PAGE_V2: u16 = 0x1337;
const USAGE_PAGE_V3: u16 = 0xFF55;

const LEGACY_ONE_PID: u16 = 0xFF01;
const LEGACY_TWO_PID: u16 = 0xFF02;

/// Base product ids and names; the registered ids are `base | 0`,
/// `base | 1` and `base | 2`.
const PRODUCTS: [(u16, &str); 11] = [
    (0x1100, "Wooting One"),
    (0x1200, "Wooting Two"),
    (0x1210, "Wooting Two Lekker Edition"),
    (0x1220, "Wooting Two HE"),
    (0x1230, "Wooting Two HE (ARM)"),
    (0x1300, "Wooting 60HE"),
    (0x1310, "Wooting 60HE (ARM)"),
    (0x1320, "Wooting 60HE+"),
    (0x1340, "Wooting 60HEv2"),
    (0x1400, "Wooting 80HE"),
    (0x1510, "Wooting UwU RGB"),
];

const FRAME_ROWS: usize = 6;
const FRAME_COLUMNS: usize = 21;
/// Positions in the frame.
const FRAME_LEN: usize = FRAME_ROWS * FRAME_COLUMNS;

const MAGIC: u8 = 0xDA;
/// `WOOTING_RAW_COLORS_REPORT`.
const RAW_COLORS_REPORT: u8 = 11;
/// `WOOTING_COLOR_INIT_COMMAND`.
const COLOR_INIT_COMMAND: u8 = 33;
const FEATURE_COMMAND_SIZE: usize = 8;
const INIT_PAUSE: Duration = Duration::from_millis(50);

const V1_REPORT_SIZE: usize = 129;
const V1_PWM_SIZE: usize = 96;
/// Highest LED index the V1 driver chips know (the Wooting Two's); OpenRGB
/// uses it for every V1 keyboard.
const V1_KEY_CODE_LIMIT: u8 = 116;
const V2_REPORT_SIZE: usize = 257;
const V3_REPORT_SIZE: usize = 2046;

/// Register offsets of the first 24 LEDs of a V1 LED driver chip.
const V1_PWM_MEM_MAP: [u8; 24] = [
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x30, 0x31, 0x32, 0x33,
    0x34, 0x35, 0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D,
];

/// V1 LED index of each frame position (`rgb_led_index`); `NA` has no LED.
const NA: u8 = 0xFF;
#[rustfmt::skip]
const V1_LED_INDEX: [[u8; FRAME_COLUMNS]; FRAME_ROWS] = [
    [  0,  NA,  11,  12,  23,  24,  36,  47,  85,  84,  49,  48,  59,  61,  73,  81,  80, 113, 114, 115, 116],
    [  2,   1,  14,  13,  26,  25,  35,  38,  37,  87,  86,  95,  51,  63,  75,  72,  74,  96,  97,  98,  99],
    [  3,   4,  15,  16,  27,  28,  39,  42,  40,  88,  89,  52,  53,  71,  76,  83,  77, 102, 103, 104, 100],
    [  5,   6,  17,  18,  29,  30,  41,  46,  44,  90,  93,  54,  57,  65,  NA,  NA,  NA, 105, 106, 107,  NA],
    [  9,   8,  19,  20,  31,  34,  32,  45,  43,  91,  92,  55,  NA,  66,  NA,  78,  NA, 108, 109, 110, 101],
    [ 10,  22,  21,  NA,  NA,  NA,  33,  NA,  NA,  NA,  94,  58,  67,  68,  70,  79,  82,  NA, 111, 112,  NA],
];

/// The LEDs of one keyboard size: frame position and name of each LED in
/// OpenRGB's LED order.
#[derive(Clone, Copy, Debug)]
pub struct Layout {
    pub rows: usize,
    pub columns: usize,
    pub keys: &'static [(u8, &'static str)],
}

/// Keyboard sizes (`WOOTING_DEVICE_TYPE`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Size {
    Tkl,
    Full,
    Sixty,
    ThreePad,
    Eighty,
}

impl Size {
    fn layout(self) -> &'static Layout {
        match self {
            Size::Tkl => &layouts::TKL,
            Size::Full => &layouts::FULL,
            Size::Sixty => &layouts::SIXTY,
            Size::ThreePad => &layouts::THREE_PAD,
            Size::Eighty => &layouts::EIGHTY,
        }
    }

    /// OpenRGB's mapping of product ids to keyboard sizes.
    fn from_product(product_id: u16) -> Size {
        match product_id {
            LEGACY_ONE_PID => return Size::Tkl,
            LEGACY_TWO_PID => return Size::Full,
            _ => {}
        }

        match product_id & 0xFFF0 {
            0xFF00 | 0x1100 => Size::Tkl,
            0x1200 | 0x1210 | 0x1220 | 0x1230 => Size::Full,
            0x1300 | 0x1310 | 0x1320 | 0x1340 => Size::Sixty,
            0x1400 => Size::Eighty,
            0x1510 => Size::ThreePad,
            _ => Size::Full,
        }
    }
}

/// Firmware generation, which selects the report format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Protocol {
    V1,
    V2,
    V3,
}

impl Protocol {
    fn label(self) -> &'static str {
        match self {
            Protocol::V1 => "V1 firmware",
            Protocol::V2 => "V2 firmware",
            Protocol::V3 => "V2.12+ firmware",
        }
    }
}

/// What a hidraw node is, when it is a Wooting configuration interface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Identified {
    name: &'static str,
    protocol: Protocol,
    size: Size,
}

/// OpenRGB's detector registrations plus `DetectWootingControllers`'
/// decision on the usage page.
fn identify(info: &HidDeviceInfo) -> Option<Identified> {
    let name = if info.vendor_id == OLD_VID {
        match info.product_id {
            LEGACY_ONE_PID => "Wooting One (Legacy)",
            LEGACY_TWO_PID => "Wooting Two (Legacy)",
            _ => return None,
        }
    } else if info.vendor_id == NEW_VID {
        PRODUCTS
            .iter()
            .find(|(base, _)| (0..=2).any(|variant| base | variant == info.product_id))?
            .1
    } else {
        return None;
    };

    let protocol = if info.vendor_id == OLD_VID {
        if !info.has_usage_page(USAGE_PAGE_V2) {
            return None;
        }
        Protocol::V1
    } else if info.has_usage_page(USAGE_PAGE_V2) {
        Protocol::V2
    } else if info.has_usage_page(USAGE_PAGE_V3) {
        Protocol::V3
    } else {
        return None;
    };

    Some(Identified {
        name,
        protocol,
        size: Size::from_product(info.product_id),
    })
}

/// The LED names of the keyboard with this product id, in the order of the
/// colours passed to `set_colors`.
pub fn led_names(product_id: u16) -> Vec<&'static str> {
    Size::from_product(product_id)
        .layout()
        .keys
        .iter()
        .map(|(_, name)| *name)
        .collect()
}

// ---------------------------------------------------------------------------
// Report building
// ---------------------------------------------------------------------------

/// CRC-16/XMODEM (poly 0x1021, initial value 0), `getCrc16ccitt`.
fn crc16_ccitt(bytes: &[u8]) -> u16 {
    let mut crc: u16 = 0;

    for &byte in bytes {
        crc ^= u16::from(byte) << 8;

        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }

    crc
}

/// RGB565 (`RGB32ToRGBcolor16`).
fn rgb565(color: Rgb) -> u16 {
    (u16::from(color.r & 0xF8) << 8) | (u16::from(color.g & 0xFC) << 3) | u16::from(color.b >> 3)
}

/// The V1 reports of one frame: five 129-byte output reports.
fn build_v1_reports(frame: &[Rgb; FRAME_LEN]) -> Vec<[u8; V1_REPORT_SIZE]> {
    let mut parts = [[0u8; V1_PWM_SIZE]; 5];

    for (position, color) in frame.iter().enumerate() {
        let led = V1_LED_INDEX[position / FRAME_COLUMNS][position % FRAME_COLUMNS];

        if led > V1_KEY_CODE_LIMIT {
            continue;
        }

        let part = usize::from(led) / 24;
        let offset = usize::from(V1_PWM_MEM_MAP[usize::from(led) % 24]);

        parts[part][offset] = color.r;
        parts[part][offset + 0x10] = color.g;
        parts[part][offset + 0x20] = color.b;
    }

    // (slave number, start register) of PART0 ... PART4
    const DESTINATIONS: [(u8, u8); 5] = [(0, 0), (0, 96), (1, 0), (1, 96), (2, 0)];

    parts
        .iter()
        .zip(DESTINATIONS)
        .map(|(pwm, (slave, start))| {
            let mut report = [0u8; V1_REPORT_SIZE];
            report[1] = 0xD0;
            report[2] = MAGIC;
            report[3] = RAW_COLORS_REPORT;
            report[4] = slave;
            report[5] = start;
            report[6..6 + V1_PWM_SIZE].copy_from_slice(pwm);

            let crc = crc16_ccitt(&report[..V1_REPORT_SIZE - 2]);
            report[V1_REPORT_SIZE - 2] = crc as u8;
            report[V1_REPORT_SIZE - 1] = (crc >> 8) as u8;
            report
        })
        .collect()
}

/// A V2 or V3 report: `header` (report id and magic bytes), then the frame
/// as little-endian RGB565 from byte 4 on.
fn build_rgb565_report(header: [u8; 4], size: usize, frame: &[Rgb; FRAME_LEN]) -> Vec<u8> {
    let mut report = vec![0u8; size];
    report[..4].copy_from_slice(&header);

    for (position, color) in frame.iter().enumerate() {
        let at = 4 + position * 2;
        report[at..at + 2].copy_from_slice(&rgb565(*color).to_le_bytes());
    }

    report
}

fn build_v2_report(frame: &[Rgb; FRAME_LEN]) -> Vec<u8> {
    build_rgb565_report([0, 0xD0, MAGIC, RAW_COLORS_REPORT], V2_REPORT_SIZE, frame)
}

fn build_v3_report(frame: &[Rgb; FRAME_LEN]) -> Vec<u8> {
    build_rgb565_report([4, 0xD1, MAGIC, RAW_COLORS_REPORT], V3_REPORT_SIZE, frame)
}

/// `wooting_usb_send_feature` with all parameters zero.
fn feature_command(command: u8) -> [u8; FEATURE_COMMAND_SIZE] {
    [0, 0xD0, MAGIC, command, 0, 0, 0, 0]
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

/// The operations the protocol needs from the node; a trait so tests can
/// record the traffic.
trait Transport: Send {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize>;
    fn send_feature(&mut self, report: &[u8]) -> io::Result<usize>;
    fn pause(&mut self, duration: Duration);
}

impl Transport for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
        self.write(report)
    }

    fn send_feature(&mut self, report: &[u8]) -> io::Result<usize> {
        self.send_feature_report(report)
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

struct WootingKeyboard<T: Transport> {
    info: DeviceInfo,
    protocol: Protocol,
    layout: &'static Layout,
    io: T,
    initialized: bool,
}

impl<T: Transport> WootingKeyboard<T> {
    fn new(info: DeviceInfo, protocol: Protocol, size: Size, io: T) -> Self {
        WootingKeyboard {
            info,
            protocol,
            layout: size.layout(),
            io,
            initialized: false,
        }
    }

    fn write(&mut self, report: &[u8]) -> Result<(), Error> {
        match self.io.write_report(report) {
            Ok(written) if written == report.len() => Ok(()),
            Ok(written) => Err(Error::protocol(format!(
                "{}: short write ({written} of {} bytes)",
                self.info.name,
                report.len()
            ))),
            Err(err) => Err(Error::io(
                format!("{}: writing colours", self.info.name),
                err,
            )),
        }
    }

    /// `SendInitialize()`: OpenRGB ignores the result, so do we.
    fn initialize(&mut self) {
        if !self.initialized {
            let _ = self.io.send_feature(&feature_command(COLOR_INIT_COMMAND));
            self.io.pause(INIT_PAUSE);
            self.initialized = true;
        }
    }
}

impl<T: Transport> Device for WootingKeyboard<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.layout.keys.len() {
            return Err(Error::protocol(format!(
                "{}: expected {} colours, got {}",
                self.info.name,
                self.layout.keys.len(),
                colors.len()
            )));
        }

        let mut frame = [Rgb::BLACK; FRAME_LEN];

        for (&(position, _), color) in self.layout.keys.iter().zip(colors) {
            frame[usize::from(position)] = *color;
        }

        self.initialize();

        match self.protocol {
            Protocol::V1 => {
                for report in build_v1_reports(&frame) {
                    self.write(&report)?;
                }
            }
            Protocol::V2 => self.write(&build_v2_report(&frame))?,
            Protocol::V3 => self.write(&build_v3_report(&frame))?,
        }

        Ok(())
    }

    /// OpenRGB's `RGBController_WootingKeyboard` has one mode, Direct.
    fn modes(&self) -> Vec<ModeInfo> {
        vec![ModeInfo::new("Direct", DIRECT_MODE_VALUE).with_per_led_colors()]
    }

    /// Direct sends the colours; OpenRGB's `DeviceUpdateMode()` does nothing.
    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{}: no mode {index}",
                self.info.name
            ))),
        }
    }
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

struct WootingDriver;

fn device_info(info: &HidDeviceInfo, identified: &Identified, id: String) -> DeviceInfo {
    let vendor = if info.manufacturer.is_empty() {
        VENDOR.to_string()
    } else {
        info.manufacturer.clone()
    };

    DeviceInfo {
        id,
        name: identified.name.to_string(),
        vendor,
        kind: DeviceKind::Keyboard,
        location: format!("{}, {}", info.location(), identified.protocol.label()),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Keys", identified.size.layout().keys.len())],
    }
}

/// `base_id`, or `base_id#N` when a device of this driver already has it.
fn unique_id(devices: &[Box<dyn Device>], base_id: String) -> String {
    let prefix = format!("{base_id}#");
    let taken = devices
        .iter()
        .filter(|device| device.info().id == base_id || device.info().id.starts_with(&prefix))
        .count();

    if taken == 0 {
        base_id
    } else {
        format!("{base_id}#{}", taken + 1)
    }
}

impl Driver for WootingDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<(HidDeviceInfo, Identified)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|info| identify(info).map(|identified| (info.clone(), identified)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (info, identified) in candidates {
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

            ctx.log(format!(
                "{path}: {} ({}, keyboard size {:?})",
                identified.name,
                identified.protocol.label(),
                identified.size
            ));

            let id = unique_id(&devices, info.stable_id());
            let device_info = device_info(&info, &identified, id);
            devices.push(Box::new(WootingKeyboard::new(
                device_info,
                identified.protocol,
                identified.size,
                hid,
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        // The hidraw number is only valid in the boot the profile was saved
        // in; the node must still be one of our keyboards.
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(&Path::new("/sys/class/hidraw").join(node), path.into())?;
        let identified = identify(&info)?;
        let colors = controller.effective_colors();

        (colors.len() == identified.size.layout().keys.len())
            .then(|| DeviceConfig::new(info.stable_id(), controller.name.clone(), colors))
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(WootingDriver)]
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;
    use std::path::PathBuf;

    use super::*;
    use crate::hid::{HidUsage, BUS_USB};

    #[derive(Default)]
    struct Recorder {
        writes: Vec<Vec<u8>>,
        features: Vec<Vec<u8>>,
        pauses: Vec<Duration>,
    }

    impl Transport for Recorder {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.writes.push(report.to_vec());
            Ok(report.len())
        }

        fn send_feature(&mut self, report: &[u8]) -> io::Result<usize> {
            self.features.push(report.to_vec());
            Ok(report.len())
        }

        fn pause(&mut self, duration: Duration) {
            self.pauses.push(duration);
        }
    }

    fn hid_info(vendor_id: u16, product_id: u16, pages: &[u16]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw9"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id,
            product_id,
            interface_number: Some(2),
            serial: "WT0001".to_string(),
            name: String::new(),
            manufacturer: "Wooting".to_string(),
            product: String::new(),
            physical_path: String::new(),
            usages: pages
                .iter()
                .map(|&page| HidUsage { page, usage: 1 })
                .collect(),
        }
    }

    fn keyboard(protocol: Protocol, size: Size) -> WootingKeyboard<Recorder> {
        let info = DeviceInfo {
            id: "hid:31e3:1222:WT0001".into(),
            name: "Wooting Two HE".into(),
            vendor: "Wooting".into(),
            kind: DeviceKind::Keyboard,
            location: String::new(),
            driver: DRIVER_NAME.into(),
            zones: vec![ZoneInfo::fixed("Keys", size.layout().keys.len())],
        };

        WootingKeyboard::new(info, protocol, size, Recorder::default())
    }

    #[test]
    fn crc_matches_the_xmodem_check_value() {
        assert_eq!(crc16_ccitt(b"123456789"), 0x31C3);
        assert_eq!(crc16_ccitt(&[]), 0);
    }

    #[test]
    fn rgb565_packs_like_openrgb() {
        assert_eq!(rgb565(Rgb::new(0xFF, 0xFF, 0xFF)), 0xFFFF);
        assert_eq!(rgb565(Rgb::new(0xFF, 0, 0)), 0xF800);
        assert_eq!(rgb565(Rgb::new(0, 0xFF, 0)), 0x07E0);
        assert_eq!(rgb565(Rgb::new(0, 0, 0xFF)), 0x001F);
        assert_eq!(rgb565(Rgb::new(0x07, 0x03, 0x07)), 0);
    }

    #[test]
    fn layouts_are_consistent() {
        let expected = [
            (&layouts::FULL, 6, 21),
            (&layouts::TKL, 6, 17),
            (&layouts::EIGHTY, 6, 17),
            (&layouts::SIXTY, 5, 14),
            (&layouts::THREE_PAD, 5, 7),
        ];

        for (layout, rows, columns) in expected {
            let positions: HashSet<u8> =
                layout.keys.iter().map(|(position, _)| *position).collect();

            assert_eq!((layout.rows, layout.columns), (rows, columns));
            assert_eq!(positions.len(), layout.keys.len(), "duplicate position");
            assert!(positions
                .iter()
                .all(|&position| usize::from(position) < FRAME_LEN));
            assert!(layout.keys.iter().all(|(_, name)| !name.is_empty()));
        }

        assert_eq!(layouts::FULL.keys.len(), 110);
        assert_eq!(layouts::TKL.keys.len(), 89);
        assert_eq!(layouts::EIGHTY.keys.len(), 94);
        assert_eq!(layouts::SIXTY.keys.len(), 67);
        assert_eq!(layouts::THREE_PAD.keys.len(), 17);
        assert_eq!(layouts::FULL.keys[0], (0, "Key: Escape"));
    }

    #[test]
    fn product_ids_select_the_size() {
        assert_eq!(Size::from_product(0xFF01), Size::Tkl);
        assert_eq!(Size::from_product(0xFF02), Size::Full);
        assert_eq!(Size::from_product(0x1100), Size::Tkl);
        assert_eq!(Size::from_product(0x1102), Size::Tkl);
        assert_eq!(Size::from_product(0x1221), Size::Full);
        assert_eq!(Size::from_product(0x1322), Size::Sixty);
        assert_eq!(Size::from_product(0x1341), Size::Sixty);
        assert_eq!(Size::from_product(0x1400), Size::Eighty);
        assert_eq!(Size::from_product(0x1511), Size::ThreePad);
        assert_eq!(Size::from_product(0x1999), Size::Full);
    }

    #[test]
    fn detector_table_is_ported_completely() {
        // 11 base products x 3 gamepad variants + 2 legacy products.
        let mut count = 0;

        for (base, name) in PRODUCTS {
            for variant in 0..=2 {
                let info = hid_info(NEW_VID, base | variant, &[USAGE_PAGE_V2]);
                let identified = identify(&info).expect("registered product");

                assert_eq!(identified.name, name);
                assert_eq!(identified.protocol, Protocol::V2);
                count += 1;
            }

            assert!(identify(&hid_info(NEW_VID, base | 3, &[USAGE_PAGE_V2])).is_none());
        }

        for pid in [LEGACY_ONE_PID, LEGACY_TWO_PID] {
            let identified = identify(&hid_info(OLD_VID, pid, &[USAGE_PAGE_V2])).unwrap();

            assert_eq!(identified.protocol, Protocol::V1);
            count += 1;
        }

        assert_eq!(count, 35);
    }

    #[test]
    fn usage_page_selects_the_protocol() {
        let v3 = identify(&hid_info(NEW_VID, 0x1222, &[USAGE_PAGE_V3])).unwrap();
        assert_eq!(v3.protocol, Protocol::V3);
        assert_eq!(v3.size, Size::Full);

        // Other interfaces of the keyboard, other vendors, legacy without
        // the config page.
        assert!(identify(&hid_info(NEW_VID, 0x1222, &[0x01, 0x0C])).is_none());
        assert!(identify(&hid_info(OLD_VID, LEGACY_ONE_PID, &[USAGE_PAGE_V3])).is_none());
        assert!(identify(&hid_info(OLD_VID, 0x1100, &[USAGE_PAGE_V2])).is_none());
        assert!(identify(&hid_info(0x046D, 0x1222, &[USAGE_PAGE_V2])).is_none());
    }

    #[test]
    fn v1_reports_carry_pwm_data_and_crc() {
        let mut frame = [Rgb::BLACK; FRAME_LEN];
        // Escape is LED 0 (part 0, offset 0x00); Print Screen position 14
        // is LED 73 (part 3, 73 % 24 = 1 -> offset 0x01).
        frame[0] = Rgb::new(1, 2, 3);
        frame[14] = Rgb::new(4, 5, 6);
        // Unused position of the frame (NA in the V1 table).
        frame[1] = Rgb::new(9, 9, 9);

        let reports = build_v1_reports(&frame);

        assert_eq!(reports.len(), 5);

        for (report, (slave, start)) in
            reports
                .iter()
                .zip([(0, 0), (0, 96), (1, 0), (1, 96), (2, 0)])
        {
            assert_eq!(&report[..6], &[0, 0xD0, 0xDA, 11, slave, start]);

            let crc = crc16_ccitt(&report[..127]);
            assert_eq!(report[127], crc as u8);
            assert_eq!(report[128], (crc >> 8) as u8);
            assert!(report[102..127].iter().all(|&byte| byte == 0));
        }

        assert_eq!(&reports[0][6..9], &[1, 0, 0]);
        assert_eq!(reports[0][6 + 0x10], 2);
        assert_eq!(reports[0][6 + 0x20], 3);
        assert_eq!(reports[3][6 + 0x01], 4);
        assert_eq!(reports[3][6 + 0x11], 5);
        assert_eq!(reports[3][6 + 0x21], 6);

        let lit: usize = reports
            .iter()
            .map(|report| report[6..102].iter().filter(|&&byte| byte != 0).count())
            .sum();
        assert_eq!(lit, 6);
    }

    #[test]
    fn v1_led_table_covers_every_led_once() {
        let mut seen = HashSet::new();

        for row in V1_LED_INDEX {
            for led in row.into_iter().filter(|&led| led != NA) {
                assert!(led <= V1_KEY_CODE_LIMIT);
                assert!(seen.insert(led), "LED {led} appears twice");
            }
        }

        // Every LED of the full-size keyboard; the indices have gaps up to 116.
        assert_eq!(seen.len(), layouts::FULL.keys.len());

        // The highest register offset must stay inside one 96 byte part.
        let top = usize::from(*V1_PWM_MEM_MAP.iter().max().unwrap()) + 0x20;
        assert!(top < V1_PWM_SIZE);
    }

    #[test]
    fn v2_and_v3_reports_have_the_documented_layout() {
        let mut frame = [Rgb::BLACK; FRAME_LEN];
        frame[0] = Rgb::new(0xFF, 0, 0);
        frame[125] = Rgb::new(0, 0, 0xFF);

        let v2 = build_v2_report(&frame);
        assert_eq!(v2.len(), 257);
        assert_eq!(&v2[..4], &[0, 0xD0, 0xDA, 11]);
        assert_eq!(&v2[4..6], &[0x00, 0xF8]);
        assert_eq!(&v2[254..256], &[0x1F, 0x00]);
        assert_eq!(v2[256], 0);

        let v3 = build_v3_report(&frame);
        assert_eq!(v3.len(), 2046);
        assert_eq!(&v3[..4], &[4, 0xD1, 0xDA, 11]);
        assert_eq!(&v3[4..6], &[0x00, 0xF8]);
        assert!(v3[256..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn set_colors_initializes_once_then_writes_the_frame() {
        let mut device = keyboard(Protocol::V2, Size::Full);
        let count = device.layout.keys.len();
        let mut colors = vec![Rgb::BLACK; count];
        colors[0] = Rgb::new(0xFF, 0, 0);

        device.set_colors(&colors).unwrap();
        device.set_colors(&colors).unwrap();

        assert_eq!(
            device.io.features,
            vec![vec![0, 0xD0, 0xDA, COLOR_INIT_COMMAND, 0, 0, 0, 0]]
        );
        assert_eq!(device.io.pauses, vec![Duration::from_millis(50)]);
        assert_eq!(device.io.writes.len(), 2);
        assert_eq!(&device.io.writes[0][4..6], &[0x00, 0xF8]);
    }

    #[test]
    fn set_colors_maps_leds_to_frame_positions() {
        let mut device = keyboard(Protocol::V3, Size::Sixty);
        let mut colors = vec![Rgb::BLACK; device.layout.keys.len()];
        // The first LED of the 60% layout is Escape at frame position 21.
        colors[0] = Rgb::new(0, 0xFF, 0);

        device.set_colors(&colors).unwrap();

        let report = &device.io.writes[0];
        assert_eq!(report.len(), V3_REPORT_SIZE);
        assert_eq!(&report[4 + 21 * 2..4 + 21 * 2 + 2], &[0xE0, 0x07]);
    }

    #[test]
    fn v1_set_colors_sends_five_reports() {
        let mut device = keyboard(Protocol::V1, Size::Tkl);
        let colors = vec![Rgb::WHITE; device.layout.keys.len()];

        device.set_colors(&colors).unwrap();

        assert_eq!(device.io.writes.len(), 5);
        assert!(device.io.writes.iter().all(|report| report.len() == 129));
    }

    #[test]
    fn wrong_colour_count_is_rejected_without_writing() {
        let mut device = keyboard(Protocol::V2, Size::Full);

        assert!(device.set_colors(&[Rgb::WHITE]).is_err());
        assert!(device.io.writes.is_empty());
        assert!(device.io.features.is_empty());
    }

    #[test]
    fn led_names_follow_the_layout_order() {
        let names = led_names(0x1222);

        assert_eq!(names.len(), layouts::FULL.keys.len());
        assert_eq!(names[0], "Key: Escape");
        assert_eq!(led_names(0x1511)[0], "Lightbar 14");
    }

    #[test]
    fn direct_is_the_only_mode() {
        use crate::mode::{check_modes, ColorMode};

        for protocol in [Protocol::V1, Protocol::V2, Protocol::V3] {
            let device = keyboard(protocol, Size::Full);
            let modes = device.modes();

            assert!(check_modes(&modes).is_empty());
            assert_eq!(modes.len(), 1);
            assert_eq!(modes[0].name, "Direct");
            assert_eq!(modes[0].value, 0xFFFF);
            assert_eq!(modes[0].color_modes(), [ColorMode::PerLed]);
            assert!(!modes[0].saves_automatically());
        }
    }

    #[test]
    fn direct_mode_sends_what_set_colors_sends() {
        let mut by_mode = keyboard(Protocol::V2, Size::Full);
        let mut by_colors = keyboard(Protocol::V2, Size::Full);
        let count = by_mode.layout.keys.len();
        let colors: Vec<Rgb> = (0..count).map(|i| Rgb::new(i as u8, 7, 9)).collect();
        let settings = by_mode.modes()[0].settings(&crate::mode::ModeChoice::new("Direct"));

        by_mode.set_mode(0, &settings, &colors).unwrap();
        by_colors.set_colors(&colors).unwrap();

        assert_eq!(by_mode.io.writes, by_colors.io.writes);
        assert_eq!(by_mode.io.features, by_colors.io.features);
        assert_eq!(by_mode.io.writes.len(), 1);
    }

    #[test]
    fn unknown_mode_is_rejected_without_writing() {
        let mut device = keyboard(Protocol::V3, Size::Tkl);
        let settings = ModeSettings::default();

        assert!(device.set_mode(1, &settings, &[]).is_err());
        assert!(device.io.writes.is_empty());
        assert!(device.io.features.is_empty());
    }

    #[test]
    fn driver_is_registered_and_disabled_by_default() {
        let drivers = drivers();

        assert_eq!(drivers.len(), 1);
        assert_eq!(drivers[0].name(), "wooting");
        const { assert!(DEFAULT_DISABLED) };
    }
}
