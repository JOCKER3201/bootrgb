// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Gigabyte RGB Fusion 2 USB motherboard lighting (ITE IT8297, IT5702,
//! IT5711, IT82950 and the GC-USB card) over hidraw.
//!
//! Ported from OpenRGB release 1.1,
//! `Controllers/GigabyteRGBFusion2USBController` (jackun, megadjc,
//! chrism). The per-board layout tables live in `gigabyte_fusion2_usb/
//! layouts.rs`, generated from `GigabyteFusion2USB_Devices.cpp`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_PU` for 048d:8297, 048d:8950, 048d:5702,
//! 048d:5711 and 0414:a100 with usage page 0xFF89, usage 0xCC (any
//! interface). The node is opened and exactly one query is made, the same
//! one OpenRGB's `RefreshHardwareInfo()` starts with:
//!
//! 1. send feature report `CC 60 00 00 ...` (64 bytes),
//! 2. get feature report 0xCC (64 bytes): the `IT8297Report` with device
//!    number, firmware version, ARGB length classes, feature flags, product
//!    string, calibration and chip id.
//!
//! A device whose report is shorter than 64 bytes is skipped (OpenRGB keeps
//! it with an uninitialised report). Nothing else is sent during detection
//! or when the device is dropped: OpenRGB's constructor additionally sends
//! `EnableLampArray(false)`, `ResetController()` and `EnableBeat(false)`;
//! here they are part of the first [`Device::set_colors`] call.
//!
//! The board layout is chosen like OpenRGB `Init_Controller()`: the first
//! table entry whose name equals the DMI board name (`GC-USB` for 0414:a100)
//! and whose device number equals the report's, otherwise the generic
//! layout for the product id and device number. On IT5711 the onboard ARGB
//! zones LED10/LED11 get their LED counts from the firmware id table.
//!
//! # Write sequence of `set_colors` (OpenRGB "Direct" mode)
//!
//! Once per opened device (OpenRGB constructor and first `SetupZones()`):
//!
//! 1. IT5711 only: `CC 61 00` + get feature report 0xCC, the calibration
//!    (byte order) of ARGB outputs 3-6; zeros when it fails, like OpenRGB.
//! 2. When `support_cmd_flag & 0x02`: `CC 48 00` (`EnableLampArray(false)`),
//!    hands the LEDs from the HID LampArray interface back to the RGB
//!    Fusion protocol. OpenRGB sends it on every start; without it direct
//!    writes on LampArray firmware may be ignored.
//! 3. `ResetController()`: `CC 20 00 00` ... `CC 27 00 00`, on IT5711 also
//!    `CC 90 00 00` ... `CC 92 00 00`, then the fast apply `CC 28 FF 07`
//!    (IT5711) or `CC 28 FF 00`. This clears the effect slots (the LEDs go
//!    dark until step 6); it is not a flash or factory reset.
//! 4. `CC 31 00` (`EnableBeat(false)`, audio sync off).
//!
//! Every call:
//!
//! 5. `CC 34 <d2:d1> <d4:d3> <d6:d5>` (`SetLedCount`), only when a header's
//!    length class (<=32, <=64, <=256, <=512, more) differs from the
//!    controller's current one, so a resize takes effect here.
//! 6. `CC 32 <mask>` + 50 ms (`SetStripBuiltinEffectState(-1, false)`),
//!    only when the mask changes: built-in effects off on all ARGB outputs
//!    (0x7B on IT5711, 0x01 on GC-USB, 0x03 otherwise).
//! 7. Per fixed zone (one LED): a static effect packet `CC <0x20+led or
//!    0x90+led-8> <zone mask u32> ... 01 FF 00 <B G R 00>` (brightness 255).
//! 8. Per ARGB zone with LEDs: `CC <0x58/0x59/0x62/0x63/0x64/0x65> <byte
//!    offset u16> <byte count> <19 LEDs x 3 bytes>` in calibrated byte order.
//! 9. `CC 28 <zone mask u32> 00000000` (`ApplyEffect()`).
//!
//! # ARGB Gen2 LED counts ([`Device::detect_led_counts`])
//!
//! Only on request (the GUI's button, `bootrgb detect-leds`), never during
//! detection or `set_colors`. OpenRGB `SupportsGen2()`: device 0 of an
//! IT5702, IT5711 or IT82950 whose report has `support_cmd_flag & 0x01` and
//! `strip_detect == 1`. Per resizable zone, with OpenRGB's slot mapping
//! (`GetGen2HeaderSlot`: LED4/HDR_D_LED2 -> 1, HDR_D_LED3 -> 2,
//! HDR_D_LED4 -> 3, any other -> 0; slots 0-3 on IT5711, 0-1 otherwise),
//! the sequence of `ScanGen2Strips`:
//!
//! 1. `CC <0x38 + {4, 5, 0, 1}[slot]> 00 00` starts the scan, then 700 ms;
//! 2. `CC <scan + 2> 00 00` and get feature report 0xCC: byte 1 is the
//!    number of Gen2 segments (at most 15 are read), followed by one
//!    little-endian u16 LED count per segment;
//! 3. `SetLedCount(0, ...)` (`CC 34`, only when a class changes), 20 ms,
//!    `CC 47 00` (persistent lighting off), 20 ms.
//!
//! The controller is initialised first (steps 1-4 above) like OpenRGB's.
//! Plain (Gen1) ARGB devices cannot report anything, their header reads 0
//! segments. The LEDs may stay dark until the next `set_colors`.
//!
//! Never sent: `CC 33` (calibration write, followed by a flash save in
//! OpenRGB), `CC 47 01` and `CC 47` outside the Gen2 scan (persistent
//! lighting), `CC 5E` (save to flash) and the hardware effect modes.
//!
//! Not ported: the calibration override setting and the effect modes.

mod layouts;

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

const DRIVER_NAME: &str = "gigabyte_fusion2_usb";
const VENDOR: &str = "Gigabyte";

/// OpenRGB GC_USB_VID / IT8297_VID and the registered product ids.
const SUPPORTED_IDS: [(u16, u16); 5] = [
    (0x048D, 0x8297),
    (0x048D, 0x8950),
    (0x048D, 0x5702),
    (0x048D, 0x5711),
    (0x0414, 0xA100),
];
const USAGE_PAGE: u16 = 0xFF89;
const USAGE: u16 = 0xCC;

const PID_IT8950: u16 = 0x8950;
const PID_IT5702: u16 = 0x5702;
const PID_IT5711: u16 = 0x5711;
const PID_GC_USB: u16 = 0xA100;

const REPORT_ID: u8 = 0xCC;
const PACKET_SIZE: usize = 64;

/// LEDs per ARGB packet (`PktRGB::leds[19]`).
const LEDS_PER_PACKET: usize = 19;
const EFFECT_STATIC: u8 = 1;
const BRIGHTNESS_MAX: u8 = 255;

const CMD_APPLY: u8 = 0x28;
const CMD_BEAT: u8 = 0x31;
const CMD_BUILTIN_EFFECT_DISABLE: u8 = 0x32;
const CMD_LED_COUNT: u8 = 0x34;
const CMD_LAMP_ARRAY: u8 = 0x48;
const CMD_PERSISTENT_LIGHTING: u8 = 0x47;
/// First Gen2 scan command (`GEN2_LED_BASE_SCAN`).
const CMD_GEN2_SCAN_BASE: u8 = 0x38;
/// Gen2 scan command offset per slot.
const GEN2_SCAN_DELTA: [u8; 4] = [4, 5, 0, 1];
const GEN2_MAX_SEGMENTS: usize = 15;
const GEN2_SCAN_DELAY: Duration = Duration::from_millis(700);
const GEN2_SETTLE_DELAY: Duration = Duration::from_millis(20);
const CMD_INFO: u8 = 0x60;
const CMD_CALIBRATION_5711: u8 = 0x61;

/// LED indices of `GB_FUSION2_LED_IDX` that select ARGB outputs.
const LED4: u8 = 3;
const HDR_D_LED2: u8 = 6;
const HDR_D_LED3: u8 = 7;
const HDR_D_LED4: u8 = 8;
const LED10: u8 = 9;
const LED11: u8 = 10;

/// One zone of a board layout (`gb_fusion2_zone`). `idx` is a
/// `GB_FUSION2_LED_IDX` value: the effect slot of a fixed zone or, for an
/// ARGB zone, the value that selects its output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ZoneDef {
    pub idx: u8,
    pub leds_min: u16,
    pub leds_max: u16,
    pub name: &'static str,
}

impl ZoneDef {
    /// OpenRGB `fixed_zone`: a single motherboard LED driven by an effect
    /// slot. Everything else is driven like an ARGB header.
    pub fn is_single(&self) -> bool {
        self.leds_min == 1 && self.leds_max == 1
    }
}

/// One entry of OpenRGB's `gb_fusion2_device_list`.
#[derive(Debug)]
pub struct BoardLayout {
    pub zones: &'static [&'static ZoneDef],
    pub layout_id: u32,
    pub device_num: u8,
    pub name: &'static str,
}

/// The board layout table, in OpenRGB order (generic fallbacks first).
pub fn board_layouts() -> &'static [BoardLayout] {
    &layouts::DEVICES
}

/// `IT8297Report`, the answer to `CC 60`.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct Report {
    product: u8,
    device_num: u8,
    strip_detect: u8,
    fw_ver: u32,
    argb_counts: [u8; 3],
    support_cmd_flag: u8,
    product_string: String,
    cal_spare0: u32,
    cal_strip0: u32,
    cal_strip1: u32,
    rgb_cali: u32,
    chip_id: u32,
    cal_spare1: u32,
}

fn le_u32(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([
        bytes[offset],
        bytes[offset + 1],
        bytes[offset + 2],
        bytes[offset + 3],
    ])
}

impl Report {
    /// Parses a feature report of `received` bytes; `None` when it is
    /// shorter than the 64-byte structure (OpenRGB `report_loaded = false`).
    fn parse(buffer: &[u8; PACKET_SIZE], received: usize) -> Option<Report> {
        if received < PACKET_SIZE {
            return None;
        }

        let text = &buffer[12..40];
        let end = text.iter().position(|&b| b == 0).unwrap_or(text.len());

        Some(Report {
            product: buffer[1],
            device_num: buffer[2],
            strip_detect: buffer[3],
            fw_ver: le_u32(buffer, 4),
            argb_counts: [buffer[8], buffer[9], buffer[10]],
            support_cmd_flag: buffer[11],
            product_string: String::from_utf8_lossy(&text[..end]).into_owned(),
            cal_spare0: le_u32(buffer, 40),
            cal_strip0: le_u32(buffer, 44),
            cal_strip1: le_u32(buffer, 48),
            rgb_cali: le_u32(buffer, 52),
            chip_id: le_u32(buffer, 56),
            cal_spare1: le_u32(buffer, 60),
        })
    }

    /// `GetFWID()`.
    fn fw_id(&self) -> u8 {
        (self.fw_ver >> 24) as u8
    }

    /// `GetFWRevision()`.
    fn fw_revision(&self) -> u8 {
        (self.fw_ver >> 16) as u8
    }

    /// `GetFWVersion()`: the four bytes, least significant first.
    fn version(&self) -> String {
        let b = self.fw_ver.to_le_bytes();
        format!("{}.{}.{}.{}", b[0], b[1], b[2], b[3])
    }

    /// `GetSerial()`.
    fn serial(&self) -> String {
        format!("0x{:08X}", self.chip_id)
    }

    /// The current length class of the six ARGB outputs (`ARGB_count`).
    fn led_count_classes(&self) -> [u8; 6] {
        let [a, b, c] = self.argb_counts;
        [a, a >> 4, b, b >> 4, c, c >> 4].map(led_count_from_class)
    }
}

/// `LedCountToEnum`: LEDS_32, LEDS_64, LEDS_256, LEDS_512, LEDS_1024.
fn led_count_class(leds: usize) -> u8 {
    match leds {
        0..=32 => 0,
        33..=64 => 1,
        65..=256 => 2,
        257..=512 => 3,
        _ => 4,
    }
}

/// `LedCountFromEnum`: unknown values mean LEDS_1024.
fn led_count_from_class(value: u8) -> u8 {
    match value & 0x0F {
        class @ 0..=3 => class,
        _ => 4,
    }
}

/// Decodes a calibration word into an order such as "GRB" (OpenRGB
/// `DecodeCalibrationBuffer`).
fn decode_calibration(value: u32) -> &'static str {
    const ORDERS: [(&str, [u8; 3]); 6] = [
        ("RGB", [0, 1, 2]),
        ("RBG", [0, 2, 1]),
        ("GRB", [1, 0, 2]),
        ("GBR", [2, 0, 1]),
        ("BRG", [1, 2, 0]),
        ("BGR", [2, 1, 0]),
    ];

    if value == 0 {
        return "OFF";
    }

    let [b, g, r, reserved] = value.to_le_bytes();

    if reserved != 0 {
        return "INVALID";
    }

    ORDERS
        .iter()
        .find(|(_, positions)| *positions == [r, g, b])
        .map_or("INVALID", |(name, _)| name)
}

/// Positions of red, green and blue inside one 3-byte LED slot. OpenRGB
/// uses the calibration bytes unchecked; values above 2 would write past
/// the LED slot (or the packet), so such words fall back to plain RGB.
fn byte_order(calibration: u32) -> [usize; 3] {
    let [b, g, r, _] = calibration.to_le_bytes();

    if r < 3 && g < 3 && b < 3 {
        [r as usize, g as usize, b as usize]
    } else {
        [0, 1, 2]
    }
}

/// The ARGB output (0-5) a zone index selects: OpenRGB `PktRGB::Init`,
/// `SetStripColors`, `SetStripBuiltinEffectState` and the LED-count slots
/// of `SetupZones` all use this mapping.
fn argb_slot(idx: u8) -> usize {
    match idx {
        LED4 | HDR_D_LED2 => 1,
        HDR_D_LED3 => 2,
        HDR_D_LED4 => 3,
        LED10 => 4,
        LED11 => 5,
        _ => 0,
    }
}

/// OpenRGB `GetGen2HeaderSlot`: the Gen2 scan slot of a resizable zone.
fn gen2_slot(zone: &ZoneDef) -> Option<usize> {
    if zone.leds_min >= zone.leds_max {
        return None;
    }

    Some(match zone.idx {
        LED4 | HDR_D_LED2 => 1,
        HDR_D_LED3 => 2,
        HDR_D_LED4 => 3,
        _ => 0,
    })
}

/// The `PktRGB` header byte of an ARGB output.
const ARGB_HEADERS: [u8; 6] = [0x58, 0x59, 0x62, 0x63, 0x64, 0x65];

/// The built-in effect bit of an ARGB output for `CC 32`.
const ARGB_EFFECT_BITS: [u8; 6] = [0x01, 0x02, 0x08, 0x10, 0x20, 0x40];

/// `SetStripBuiltinEffectState(-1, ...)`: every ARGB output.
fn all_argb_effect_bits(pid: u16) -> u8 {
    match pid {
        PID_GC_USB => 0x01,
        PID_IT5711 => 0x01 | 0x02 | 0x08 | 0x10 | 0x20 | 0x40,
        _ => 0x01 | 0x02,
    }
}

/// `GetIT5711ZoneCounts`: LED counts of the onboard ARGB zones LED10 and
/// LED11 by firmware series; `(0, 0)` = unknown, keep the layout's counts.
fn it5711_zone_counts(fw_id: u8, fw_revision: u8, layout_id: u32) -> (u16, u16) {
    match fw_id {
        0x00 => (27, 2),
        0x02 => match layout_id {
            0x013001DF => (4, 6),
            0x015001DF => (6, 6),
            _ => (14, 6),
        },
        0x03 | 0x08 => (13, 0),
        0x05 => match layout_id {
            0x017001DF => (16, 4),
            0x028001DF => (26, 18),
            _ => (8, 4),
        },
        0x06 | 0x09 => (12, 0),
        0x0C => match (fw_revision, layout_id) {
            (0x06 | 0x08, 0x017001DF) => (16, 4),
            (0x06 | 0x08, 0x028001DF) => (26, 18),
            (0x06, _) => (8, 4),
            (0x08, _) => (10, 4),
            _ => (0, 0),
        },
        _ => (0, 0),
    }
}

/// OpenRGB `Init_Controller()`: picks the layout and applies the IT5711
/// onboard LED counts. `name` is the DMI board name (`GC-USB` for the
/// card).
fn resolve_layout(
    name: &str,
    pid: u16,
    device_num: u8,
    fw_id: u8,
    fw_revision: u8,
) -> (&'static BoardLayout, Vec<ZoneDef>) {
    let table = board_layouts();

    let fallback = if device_num == 1 {
        match pid {
            PID_IT5711 => 4,
            _ => 1,
        }
    } else {
        match pid {
            PID_IT8950 => 2,
            PID_IT5711 => 3,
            PID_GC_USB => 5,
            _ => 0,
        }
    };

    let layout = table
        .iter()
        .find(|layout| layout.name == name && layout.device_num == device_num)
        .unwrap_or(&table[fallback]);

    let mut zones: Vec<ZoneDef> = layout.zones.iter().map(|zone| **zone).collect();

    if pid == PID_IT5711 {
        let (led10, led11) = it5711_zone_counts(fw_id, fw_revision, layout.layout_id);

        for zone in &mut zones {
            let count = match zone.idx {
                LED10 => led10,
                LED11 => led11,
                _ => continue,
            };

            if count != 0 {
                zone.leds_min = count;
                zone.leds_max = count;
            }
        }
    }

    (layout, zones)
}

/// The zone as the front ends see it. ARGB zones start at `leds_min`, like
/// OpenRGB before a size is configured.
fn zone_info(zone: &ZoneDef) -> ZoneInfo {
    let min = usize::from(zone.leds_min);
    let max = usize::from(zone.leds_max);

    if min == max {
        ZoneInfo::fixed(zone.name, min)
    } else {
        ZoneInfo::resizable(zone.name, min, min, max)
    }
}

fn cc_packet(a: u8, b: u8, c: u8) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = a;
    packet[2] = b;
    packet[3] = c;
    packet
}

/// `PktEffect::Init` + `SetLEDEffect(led, EFFECT_STATIC, 0, 255, false,
/// color)`. Returns the packet and its zone bit for the apply mask.
fn static_effect_packet(led: u8, pid: u16, color: Rgb) -> ([u8; PACKET_SIZE], u32) {
    let (header, zone0) = if pid == PID_GC_USB {
        (0x20, 0xFF)
    } else if led < 8 {
        (0x20 + led, 1u32 << led)
    } else if led < 11 {
        (0x90 + (led - 8), 1u32 << led)
    } else {
        (0, 0)
    };

    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = header;
    packet[2..6].copy_from_slice(&zone0.to_le_bytes());
    packet[11] = EFFECT_STATIC;
    packet[12] = BRIGHTNESS_MAX;
    // color0 = RGBToBGRColor(color), a little-endian 0x00RRGGBB
    packet[14] = color.b;
    packet[15] = color.g;
    packet[16] = color.r;
    (packet, zone0)
}

/// `SetStripColors(hdr, colors, n)`: the per-LED packets of one ARGB
/// output, 19 LEDs each, with a running byte offset.
fn strip_packets(slot: usize, colors: &[Rgb], calibration: u32) -> Vec<[u8; PACKET_SIZE]> {
    let [pos_r, pos_g, pos_b] = byte_order(calibration);
    let mut packets = Vec::new();
    let mut byte_offset = 0usize;

    for chunk in colors.chunks(LEDS_PER_PACKET) {
        let mut packet = [0u8; PACKET_SIZE];
        let byte_count = chunk.len() * 3;

        packet[0] = REPORT_ID;
        packet[1] = ARGB_HEADERS[slot];
        // boffset is a uint16_t; OpenRGB truncates the same way
        packet[2..4].copy_from_slice(&(byte_offset as u16).to_le_bytes());
        packet[4] = byte_count as u8;

        for (i, color) in chunk.iter().enumerate() {
            let base = 5 + i * 3;
            packet[base + pos_r] = color.r;
            packet[base + pos_g] = color.g;
            packet[base + pos_b] = color.b;
        }

        byte_offset += byte_count;
        packets.push(packet);
    }

    packets
}

/// `SetLedCount`: `CC 34` with the six length classes as nibbles.
fn led_count_packet(classes: [u8; 6]) -> [u8; PACKET_SIZE] {
    let mut packet = cc_packet(CMD_LED_COUNT, 0, 0);
    packet[2] = (classes[1] << 4) | classes[0];
    packet[3] = (classes[3] << 4) | classes[2];
    packet[4] = (classes[5] << 4) | classes[4];
    packet
}

/// `ApplyEffect()` with a zone mask (`PktEffectApply`).
fn apply_packet(zone_mask: u32) -> [u8; PACKET_SIZE] {
    let mut packet = cc_packet(CMD_APPLY, 0, 0);
    packet[2..6].copy_from_slice(&zone_mask.to_le_bytes());
    packet
}

/// Feature-report access, so the write sequences can be tested.
trait Transport {
    fn send_feature(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()>;
    fn get_feature(&mut self, buffer: &mut [u8; PACKET_SIZE]) -> io::Result<usize>;
    fn pause(&mut self, duration: Duration);
}

impl Transport for HidDevice {
    fn send_feature(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()> {
        self.send_feature_report(packet).map(|_| ())
    }

    fn get_feature(&mut self, buffer: &mut [u8; PACKET_SIZE]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

/// `CC <command> 00` followed by a read of feature report 0xCC.
fn query<T: Transport>(transport: &mut T, command: u8) -> io::Result<([u8; PACKET_SIZE], usize)> {
    transport.send_feature(&cc_packet(command, 0, 0))?;
    let mut buffer = [0u8; PACKET_SIZE];
    buffer[0] = REPORT_ID;
    let received = transport.get_feature(&mut buffer)?;
    Ok((buffer, received))
}

/// The protocol state OpenRGB's `RGBFusion2USBController` keeps.
struct Controller<T: Transport> {
    transport: T,
    pid: u16,
    report: Report,
    /// Calibration of the six ARGB outputs (`cal_data.dled`).
    calibration: [u32; 6],
    /// Length classes last sent with (or read before) `CC 34`.
    argb_count: [u8; 6],
    /// Last `CC 32` mask; `None` = never sent (OpenRGB -1).
    effect_disabled: Option<u8>,
    initialized: bool,
}

impl<T: Transport> Controller<T> {
    fn new(transport: T, pid: u16, report: Report) -> Controller<T> {
        Controller {
            transport,
            pid,
            calibration: [report.cal_strip0, report.cal_strip1, 0, 0, 0, 0],
            argb_count: report.led_count_classes(),
            report,
            effect_disabled: None,
            initialized: false,
        }
    }

    fn send_cc(&mut self, a: u8, b: u8, c: u8) -> io::Result<()> {
        self.transport.send_feature(&cc_packet(a, b, c))
    }

    /// Steps 1-4 of the module documentation. Errors are ignored like in
    /// OpenRGB; a vanished device fails the colour writes afterwards.
    fn initialize(&mut self) {
        if self.pid == PID_IT5711 {
            // RefreshHardwareInfo(): CC 61, IT5711Calibration
            self.calibration[2..].fill(0);
            if let Ok((buffer, received)) = query(&mut self.transport, CMD_CALIBRATION_5711) {
                if received >= PACKET_SIZE {
                    for (i, value) in self.calibration[2..].iter_mut().enumerate() {
                        *value = le_u32(&buffer, 4 + i * 4);
                    }
                }
            }
        }

        if self.report.support_cmd_flag & 0x02 != 0 {
            let _ = self.send_cc(CMD_LAMP_ARRAY, 0, 0);
        }

        // ResetController()
        for register in 0x20..=0x27 {
            let _ = self.send_cc(register, 0, 0);
        }
        if self.pid == PID_IT5711 {
            for register in 0x90..=0x92 {
                let _ = self.send_cc(register, 0, 0);
            }
        }
        let fast_mask = if self.pid == PID_IT5711 { 0x07 } else { 0x00 };
        let _ = self.send_cc(CMD_APPLY, 0xFF, fast_mask);

        let _ = self.send_cc(CMD_BEAT, 0, 0);
        self.initialized = true;
    }

    /// `SetLedCount(d1, ..., d6)`.
    fn set_led_count(&mut self, counts: [usize; 6]) -> io::Result<()> {
        let classes = counts.map(led_count_class);

        if classes == self.argb_count {
            return Ok(());
        }

        self.argb_count = classes;
        self.transport.send_feature(&led_count_packet(classes))
    }

    /// OpenRGB `SupportsGen2()`.
    fn supports_gen2(&self) -> bool {
        self.report.device_num == 0
            && [PID_IT5702, PID_IT5711, PID_IT8950].contains(&self.pid)
            && self.report.support_cmd_flag & 0x01 != 0
            && self.report.strip_detect == 0x01
    }

    /// Gen2 scan slots: four on IT5711, two otherwise.
    fn gen2_slots(&self) -> usize {
        if self.pid == PID_IT5711 {
            4
        } else {
            2
        }
    }

    /// One header of OpenRGB `ScanGen2Strips`: the LED count of every Gen2
    /// segment on it (empty when nothing answers).
    fn scan_gen2(&mut self, slot: usize) -> io::Result<Vec<u16>> {
        let scan = CMD_GEN2_SCAN_BASE + GEN2_SCAN_DELTA[slot];
        self.send_cc(scan, 0, 0)?;
        self.transport.pause(GEN2_SCAN_DELAY);

        let (buffer, received) = query(&mut self.transport, scan + 2)?;

        if received < PACKET_SIZE {
            return Err(io::Error::other(format!(
                "short answer to the Gen2 scan of header slot {slot}"
            )));
        }

        let segments = usize::from(buffer[1]).min(GEN2_MAX_SEGMENTS);
        let counts = (0..segments)
            .map(|segment| u16::from_le_bytes([buffer[2 + 2 * segment], buffer[3 + 2 * segment]]))
            .collect();

        // What OpenRGB sends after every header
        self.set_led_count([0; 6])?;
        self.transport.pause(GEN2_SETTLE_DELAY);
        self.send_cc(CMD_PERSISTENT_LIGHTING, 0, 0)?;
        self.transport.pause(GEN2_SETTLE_DELAY);

        Ok(counts)
    }

    /// `SetStripBuiltinEffectState(hdr, false)`; `None` = every output.
    fn disable_builtin_effect(&mut self, slot: Option<usize>) -> io::Result<()> {
        let bits = match slot {
            Some(slot) => ARGB_EFFECT_BITS[slot],
            None => all_argb_effect_bits(self.pid),
        };
        let mask = self.effect_disabled.unwrap_or(0) | bits;

        if self.effect_disabled == Some(mask) {
            return Ok(());
        }

        self.effect_disabled = Some(mask);
        let result = self.send_cc(CMD_BUILTIN_EFFECT_DISABLE, mask, 0);
        self.transport.pause(Duration::from_millis(50));
        result
    }

    /// OpenRGB `SetupZones()` hardware part followed by
    /// `DeviceUpdateLEDs()` in Direct mode.
    fn show(&mut self, zones: &[ZoneDef], sizes: &[usize], colors: &[Rgb]) -> io::Result<()> {
        if !self.initialized {
            self.initialize();
        }

        let mut counts = [0usize; 6];
        for (zone, &size) in zones.iter().zip(sizes) {
            if !zone.is_single() {
                counts[argb_slot(zone.idx)] = size;
            }
        }
        self.set_led_count(counts)?;
        self.disable_builtin_effect(None)?;

        let mut zone_mask = 0u32;
        let mut offset = 0usize;

        for (zone, &size) in zones.iter().zip(sizes) {
            let zone_colors = &colors[offset..offset + size];
            offset += size;

            if zone.is_single() {
                for &color in zone_colors {
                    let (packet, bit) = static_effect_packet(zone.idx, self.pid, color);
                    if self.pid == PID_GC_USB {
                        zone_mask = bit;
                    } else {
                        zone_mask |= bit;
                    }
                    self.transport.send_feature(&packet)?;
                }
            } else if size > 0 {
                let slot = argb_slot(zone.idx);
                self.disable_builtin_effect(Some(slot))?;
                for packet in strip_packets(slot, zone_colors, self.calibration[slot]) {
                    self.transport.send_feature(&packet)?;
                }
            }
        }

        self.transport.send_feature(&apply_packet(zone_mask))
    }
}

/// A detected RGB Fusion 2 USB controller.
struct Fusion2Device<T: Transport> {
    info: DeviceInfo,
    zones: Vec<ZoneDef>,
    controller: Controller<T>,
}

impl<T: Transport + Send> Device for Fusion2Device<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let expected = self.info.led_count();

        if colors.len() != expected {
            return Err(Error::config(format!(
                "{}: expected {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let sizes: Vec<usize> = self.info.zones.iter().map(|zone| zone.led_count).collect();
        self.controller
            .show(&self.zones, &sizes, colors)
            .map_err(|err| Error::io(format!("writing the colours of {}", self.info.name), err))
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let name = &self.info.name;
        let Some(info) = self.info.zones.get_mut(zone) else {
            return Err(Error::NotFound(format!("{name}: no zone {zone}")));
        };
        let Some((min, max)) = info.resizable else {
            return Err(Error::unsupported(format!(
                "{name}: zone {} has a fixed size",
                info.name
            )));
        };

        if !(min..=max).contains(&leds) {
            return Err(Error::config(format!(
                "{name}: zone {} takes {min} to {max} LEDs, not {leds}",
                info.name
            )));
        }

        // The length class (CC 34) is sent by the next set_colors.
        info.led_count = leds;
        Ok(())
    }

    fn can_detect_led_counts(&self) -> bool {
        self.controller.supports_gen2()
            && self
                .zones
                .iter()
                .filter_map(gen2_slot)
                .any(|slot| slot < self.controller.gen2_slots())
    }

    fn detect_led_counts(&mut self) -> Result<Vec<Option<usize>>, Error> {
        if !self.can_detect_led_counts() {
            return Err(Error::unsupported(format!(
                "{} has no ARGB Gen2 header detection",
                self.info.name
            )));
        }

        if !self.controller.initialized {
            self.controller.initialize();
        }

        let slots = self.controller.gen2_slots();
        let mut counts = Vec::with_capacity(self.zones.len());

        for zone in &self.zones {
            let Some(slot) = gen2_slot(zone).filter(|&slot| slot < slots) else {
                counts.push(None);
                continue;
            };

            let segments = self.controller.scan_gen2(slot).map_err(|err| {
                Error::io(
                    format!(
                        "scanning {} of {} for Gen2 devices",
                        zone.name, self.info.name
                    ),
                    err,
                )
            })?;
            let total: usize = segments.iter().map(|&leds| usize::from(leds)).sum();
            counts.push((total > 0).then_some(total));
        }

        Ok(counts)
    }
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    SUPPORTED_IDS
        .iter()
        .any(|&(vid, pid)| info.matches(vid, pid))
        && info.has_usage(USAGE_PAGE, USAGE)
}

/// `GetDeviceName()`: the DMI board name, `GC-USB` for the card.
fn controller_name(pid: u16, board_name: &str) -> String {
    if pid == PID_GC_USB {
        "GC-USB".to_string()
    } else {
        board_name.to_string()
    }
}

struct Fusion2UsbDriver;

impl Fusion2UsbDriver {
    fn probe(
        &self,
        ctx: &mut DetectContext,
        info: &HidDeviceInfo,
        id: String,
    ) -> Option<Box<dyn Device>> {
        let path = info.path.display().to_string();

        let mut hid = match info.open() {
            Ok(hid) => hid,
            Err(err) => {
                ctx.log(format!("{path}: cannot open: {err}"));
                return None;
            }
        };

        let report = match query(&mut hid, CMD_INFO) {
            Ok((buffer, received)) => Report::parse(&buffer, received),
            Err(err) => {
                ctx.log(format!("{path}: information query failed: {err}"));
                return None;
            }
        };
        let Some(report) = report else {
            ctx.log(format!("{path}: short information report, skipped"));
            return None;
        };

        let name = controller_name(info.product_id, &ctx.dmi().board_name);
        let (layout, zones) = resolve_layout(
            &name,
            info.product_id,
            report.device_num,
            report.fw_id(),
            report.fw_revision(),
        );

        ctx.log(format!(
            "{path}: {} (product 0x{:02x}), firmware {}, device {}, flags 0x{:02x}, chip {}, layout \"{}\" (0x{:08X}), calibration D_LED1 {} D_LED2 {} LED_C {}",
            report.product_string,
            report.product,
            report.version(),
            report.device_num,
            report.support_cmd_flag,
            report.serial(),
            layout.name,
            layout.layout_id,
            decode_calibration(report.cal_strip0),
            decode_calibration(report.cal_strip1),
            decode_calibration(report.rgb_cali),
        ));

        let display_name = if name.is_empty() {
            "Gigabyte RGB Fusion 2 USB".to_string()
        } else {
            name
        };

        let device_info = DeviceInfo {
            id,
            name: display_name,
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Motherboard,
            location: format!(
                "{}, {}, firmware {}, layout {}",
                info.location(),
                report.product_string,
                report.version(),
                layout.name
            ),
            driver: DRIVER_NAME.to_string(),
            zones: zones.iter().map(zone_info).collect(),
        };

        Some(Box::new(Fusion2Device {
            info: device_info,
            zones,
            controller: Controller::new(hid, info.product_id, report),
        }))
    }
}

impl Driver for Fusion2UsbDriver {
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
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let base_id = info.stable_id();
            let taken = devices
                .iter()
                .filter(|device| {
                    device.info().id == base_id
                        || device.info().id.starts_with(&format!("{base_id}#"))
                })
                .count();
            let id = if taken == 0 {
                base_id
            } else {
                format!("{base_id}#{}", taken + 1)
            };

            if let Some(device) = self.probe(ctx, info, id) {
                devices.push(device);
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR {
            return None;
        }

        // The hidraw number is only valid in the boot the profile was saved
        // in; the node must still be one of our controllers.
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;

        if !is_supported(&info) {
            return None;
        }

        import_colors(controller).map(|colors| DeviceConfig {
            zone_sizes: controller.zone_sizes(),
            ..DeviceConfig::new(info.stable_id(), controller.name.clone(), colors)
        })
    }
}

/// The colours OpenRGB shows: per-LED colours in Direct mode, the mode
/// colour on every LED in Static mode, otherwise the stored per-LED
/// colours as the closest static equivalent.
fn import_colors(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    let leds: usize = controller.zones.iter().map(|zone| zone.leds_count).sum();
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    let colors = match mode {
        Some(mode) if mode.name == "Static" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; leds]
        }
        _ => controller.effective_colors(),
    };

    (!colors.is_empty()).then_some(colors)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Fusion2UsbDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb::{OpenRgbMode, OpenRgbZone};

    /// Records every feature report and answers queries with canned data.
    #[derive(Default)]
    struct MockTransport {
        sent: Vec<[u8; PACKET_SIZE]>,
        pauses: Vec<Duration>,
        answer: Option<[u8; PACKET_SIZE]>,
        /// Answers used first, in order, before `answer`.
        queued: std::collections::VecDeque<[u8; PACKET_SIZE]>,
    }

    impl Transport for MockTransport {
        fn send_feature(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()> {
            self.sent.push(*packet);
            Ok(())
        }

        fn get_feature(&mut self, buffer: &mut [u8; PACKET_SIZE]) -> io::Result<usize> {
            if let Some(answer) = self.queued.pop_front() {
                *buffer = answer;
                return Ok(PACKET_SIZE);
            }

            match self.answer {
                Some(answer) => {
                    *buffer = answer;
                    Ok(PACKET_SIZE)
                }
                None => Ok(0),
            }
        }

        fn pause(&mut self, duration: Duration) {
            self.pauses.push(duration);
        }
    }

    /// An X870 AORUS ELITE WIFI7 style `IT8297Report`.
    fn x870_report_bytes() -> [u8; PACKET_SIZE] {
        let mut buffer = [0u8; PACKET_SIZE];
        buffer[0] = REPORT_ID;
        buffer[1] = 0x01;
        buffer[2] = 0; // device_num
        buffer[3] = 1; // strip_detect
        buffer[4..8].copy_from_slice(&[1, 0, 19, 5]); // 1.0.19.5
        buffer[8] = 0x00;
        buffer[11] = 0x03; // support_cmd_flag
        buffer[12..37].copy_from_slice(b"IT5711-GIGABYTE V1.0.19.5");
        buffer[44..48].copy_from_slice(&0x0000_0102u32.to_le_bytes()); // RGB
        buffer[48..52].copy_from_slice(&0x0001_0002u32.to_le_bytes()); // GRB
        buffer[52..56].copy_from_slice(&0x0002_0001u32.to_le_bytes()); // GBR
        buffer[56..60].copy_from_slice(&0x5711_C000u32.to_le_bytes());
        buffer
    }

    fn cc(a: u8, b: u8, c: u8) -> [u8; PACKET_SIZE] {
        cc_packet(a, b, c)
    }

    #[test]
    fn parses_the_information_report() {
        let report = Report::parse(&x870_report_bytes(), PACKET_SIZE).unwrap();

        assert_eq!(report.device_num, 0);
        assert_eq!(report.version(), "1.0.19.5");
        assert_eq!(report.fw_id(), 5);
        assert_eq!(report.fw_revision(), 19);
        assert_eq!(report.product_string, "IT5711-GIGABYTE V1.0.19.5");
        assert_eq!(report.serial(), "0x5711C000");
        assert_eq!(report.led_count_classes(), [0; 6]);
        assert_eq!(decode_calibration(report.cal_strip0), "RGB");
        assert_eq!(decode_calibration(report.cal_strip1), "GRB");
        assert!(Report::parse(&x870_report_bytes(), 63).is_none());
    }

    #[test]
    fn calibration_codes() {
        // GigabyteCalibrationsLookup, encoded LSB first, named the way
        // DecodeCalibrationBuffer and SetStripColors read it. OpenRGB's
        // encoder table calls [1, 0, 2] "BRG" and [0, 2, 1] "GBR"; only its
        // calibration write (CC 33, not ported) uses those names.
        let table = [
            ("BGR", [0, 1, 2, 0]),
            ("GBR", [1, 0, 2, 0]),
            ("GRB", [2, 0, 1, 0]),
            ("BRG", [0, 2, 1, 0]),
            ("RGB", [2, 1, 0, 0]),
            ("RBG", [1, 2, 0, 0]),
        ];

        for (name, raw) in table {
            let value = u32::from_le_bytes(raw);
            assert_eq!(decode_calibration(value), name);
            let [r, g, b] = byte_order(value);
            let mut slot = [' '; 3];
            slot[r] = 'R';
            slot[g] = 'G';
            slot[b] = 'B';
            assert_eq!(slot.iter().collect::<String>(), name);
        }

        assert_eq!(decode_calibration(0), "OFF");
        assert_eq!(decode_calibration(0x0100_0102), "INVALID");
        assert_eq!(decode_calibration(0x0000_0101), "INVALID");
        assert_eq!(byte_order(0x00FF_0102), [0, 1, 2]);
        assert_eq!(byte_order(0), [0, 0, 0]);
    }

    #[test]
    fn length_classes() {
        assert_eq!(led_count_class(0), 0);
        assert_eq!(led_count_class(32), 0);
        assert_eq!(led_count_class(33), 1);
        assert_eq!(led_count_class(64), 1);
        assert_eq!(led_count_class(256), 2);
        assert_eq!(led_count_class(512), 3);
        assert_eq!(led_count_class(513), 4);
        assert_eq!(led_count_from_class(0x0F), 4);
        assert_eq!(
            led_count_packet([1, 2, 0, 3, 4, 0])[..5],
            [0xCC, 0x34, 0x21, 0x30, 0x04]
        );
    }

    #[test]
    fn layout_table() {
        let table = board_layouts();

        assert_eq!(table.len(), 549);
        let generic: Vec<(&str, u8)> = table[..6]
            .iter()
            .map(|layout| (layout.name, layout.device_num))
            .collect();
        assert_eq!(
            generic,
            [
                ("GENERIC IT8297/IT5702 LAYOUT", 1),
                ("GENERIC IT8297/IT5702 MCU1 LAYOUT", 1),
                ("GENERIC IT82950 LAYOUT", 0),
                ("GENERIC IT5711 LAYOUT", 0),
                ("GENERIC IT5711 MCU1 LAYOUT", 1),
                ("GC-USB", 0),
            ]
        );

        for layout in table {
            assert!(!layout.name.is_empty());
            assert!(!layout.zones.is_empty() && layout.zones.len() <= 12);
            for zone in layout.zones {
                assert!(zone.leds_min <= zone.leds_max, "{}", layout.name);
                assert!(zone.idx <= LED11);
            }
        }
    }

    #[test]
    fn resolves_the_x870_aorus_elite_wifi7() {
        let (layout, zones) = resolve_layout("X870 AORUS ELITE WIFI7", PID_IT5711, 0, 5, 19);

        assert_eq!(layout.name, "X870 AORUS ELITE WIFI7");
        assert_eq!(layout.layout_id, 0x014001DF);
        let summary: Vec<(&str, u8, u16, u16)> = zones
            .iter()
            .map(|zone| (zone.name, zone.idx, zone.leds_min, zone.leds_max))
            .collect();
        assert_eq!(
            summary,
            [
                ("ARGB_V2_1", 5, 0, 256),
                ("ARGB_V2_2", 6, 0, 256),
                ("ARGB_V2_3", 7, 0, 256),
                ("Chipset Accent", 2, 1, 1),
                ("LED_C", 4, 1, 1),
            ]
        );
        let infos: Vec<ZoneInfo> = zones.iter().map(zone_info).collect();
        assert_eq!(infos[0], ZoneInfo::resizable("ARGB_V2_1", 0, 0, 256));
        assert_eq!(infos[3], ZoneInfo::fixed("Chipset Accent", 1));
        assert_eq!(
            zones
                .iter()
                .map(|zone| argb_slot(zone.idx))
                .collect::<Vec<_>>(),
            [0, 1, 2, 0, 0]
        );
    }

    #[test]
    fn generic_fallbacks_and_it5711_counts() {
        let pick = |pid, num| resolve_layout("Unknown Board", pid, num, 0, 0).0.name;

        assert_eq!(pick(0x8297, 0), "GENERIC IT8297/IT5702 LAYOUT");
        assert_eq!(pick(0x5702, 1), "GENERIC IT8297/IT5702 MCU1 LAYOUT");
        assert_eq!(pick(PID_IT8950, 0), "GENERIC IT82950 LAYOUT");
        assert_eq!(pick(PID_IT5711, 0), "GENERIC IT5711 LAYOUT");
        assert_eq!(pick(PID_IT5711, 1), "GENERIC IT5711 MCU1 LAYOUT");
        assert_eq!(pick(PID_GC_USB, 1), "GENERIC IT8297/IT5702 MCU1 LAYOUT");
        let (gc, _) = resolve_layout(&controller_name(PID_GC_USB, "X"), PID_GC_USB, 0, 0, 0);
        assert_eq!(gc.name, "GC-USB");

        // Firmware series 0x05 with an unlisted layout id: LED10 = 8, LED11 = 4
        let (_, zones) = resolve_layout("Unknown Board", PID_IT5711, 0, 0x05, 0);
        let led10 = zones.iter().find(|zone| zone.idx == LED10).unwrap();
        let led11 = zones.iter().find(|zone| zone.idx == LED11).unwrap();
        assert_eq!((led10.leds_min, led10.leds_max), (8, 8));
        assert_eq!((led11.leds_min, led11.leds_max), (4, 4));
        assert!(!led10.is_single());
        assert_eq!(ARGB_HEADERS[argb_slot(led10.idx)], 0x64);
        assert_eq!(it5711_zone_counts(0x0C, 0x07, 0), (0, 0));
        assert_eq!(it5711_zone_counts(0x0C, 0x08, 0), (10, 4));
        assert_eq!(it5711_zone_counts(0x02, 0, 0x013001DF), (4, 6));
    }

    #[test]
    fn effect_and_strip_packets() {
        let (packet, bit) = static_effect_packet(2, PID_IT5711, Rgb::new(0x11, 0x22, 0x33));
        assert_eq!(bit, 0x04);
        assert_eq!(
            packet[..18],
            [0xCC, 0x22, 4, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0xFF, 0, 0x33, 0x22, 0x11, 0]
        );
        assert!(packet[18..].iter().all(|&b| b == 0));
        let (packet, bit) = static_effect_packet(9, PID_IT5711, Rgb::BLACK);
        assert_eq!((packet[1], bit), (0x91, 0x200));
        let (packet, bit) = static_effect_packet(0, PID_GC_USB, Rgb::BLACK);
        assert_eq!((packet[1], bit), (0x20, 0xFF));

        let colors: Vec<Rgb> = (0..20).map(|i| Rgb::new(i, 100 + i, 200 + i)).collect();
        let grb = u32::from_le_bytes([2, 0, 1, 0]);
        let packets = strip_packets(1, &colors, grb);
        assert_eq!(packets.len(), 2);
        assert_eq!(packets[0][..8], [0xCC, 0x59, 0, 0, 57, 100, 0, 200]);
        assert_eq!(packets[0][59..64], [118, 18, 218, 0, 0]);
        assert_eq!(packets[1][..8], [0xCC, 0x59, 57, 0, 3, 119, 19, 219]);
        assert!(packets[1][8..].iter().all(|&b| b == 0));
        assert_eq!(
            apply_packet(0x14)[..10],
            [0xCC, 0x28, 0x14, 0, 0, 0, 0, 0, 0, 0]
        );
    }

    fn x870_device(transport: MockTransport) -> Fusion2Device<MockTransport> {
        let report = Report::parse(&x870_report_bytes(), PACKET_SIZE).unwrap();
        let (_, zones) = resolve_layout("X870 AORUS ELITE WIFI7", PID_IT5711, 0, 5, 19);

        Fusion2Device {
            info: DeviceInfo {
                id: "hid:048d:5711:usb-0000:0d:00.0-6".to_string(),
                name: "X870 AORUS ELITE WIFI7".to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Motherboard,
                location: String::new(),
                driver: DRIVER_NAME.to_string(),
                zones: zones.iter().map(zone_info).collect(),
            },
            zones,
            controller: Controller::new(transport, PID_IT5711, report),
        }
    }

    #[test]
    fn x870_write_sequence() {
        let mut calibration = [0u8; PACKET_SIZE];
        calibration[0] = REPORT_ID;
        calibration[4..8].copy_from_slice(&[0, 1, 2, 0]); // D_LED3: BGR
        let mut device = x870_device(MockTransport {
            answer: Some(calibration),
            ..MockTransport::default()
        });

        assert!(device.resize_zone(3, 2).is_err());
        assert!(device.resize_zone(0, 257).is_err());
        device.resize_zone(0, 40).unwrap();
        device.resize_zone(2, 1).unwrap();
        assert_eq!(device.info().led_count(), 43);
        assert!(device.set_colors(&[Rgb::WHITE; 3]).is_err());

        let mut colors = vec![Rgb::new(1, 2, 3); 40];
        colors.push(Rgb::new(4, 5, 6)); // ARGB_V2_3
        colors.push(Rgb::new(7, 8, 9)); // Chipset Accent
        colors.push(Rgb::new(10, 11, 12)); // LED_C
        device.set_colors(&colors).unwrap();

        let sent = &device.controller.transport.sent;
        let mut expected = vec![cc(0x61, 0, 0), cc(0x48, 0, 0)];
        expected.extend((0x20..=0x27).map(|reg| cc(reg, 0, 0)));
        expected.extend((0x90..=0x92).map(|reg| cc(reg, 0, 0)));
        expected.push(cc(0x28, 0xFF, 0x07));
        expected.push(cc(0x31, 0, 0));
        expected.push(led_count_packet([1, 0, 0, 0, 0, 0]));
        expected.push(cc(0x32, 0x7B, 0));
        expected.extend(strip_packets(0, &colors[..40], 0x0000_0102));
        expected.extend(strip_packets(2, &colors[40..41], 0x0002_0100));
        expected.push(static_effect_packet(2, PID_IT5711, colors[41]).0);
        expected.push(static_effect_packet(4, PID_IT5711, colors[42]).0);
        expected.push(apply_packet(0x14));
        assert_eq!(*sent, expected);
        assert_eq!(
            device.controller.transport.pauses,
            [Duration::from_millis(50)]
        );
        // BGR on D_LED3: blue first
        assert_eq!(sent[sent.len() - 4][5..8], [6, 5, 4]);

        // Later calls only send colours, unless a length class changes
        device.controller.transport.sent.clear();
        device.set_colors(&colors).unwrap();
        assert_eq!(device.controller.transport.sent.len(), 3 + 1 + 2 + 1);
        device.resize_zone(0, 70).unwrap();
        let mut colors = vec![Rgb::BLACK; 70];
        colors.extend([Rgb::BLACK; 3]);
        device.controller.transport.sent.clear();
        device.set_colors(&colors).unwrap();
        assert_eq!(
            device.controller.transport.sent[0],
            led_count_packet([2, 0, 0, 0, 0, 0])
        );
        assert!(!device
            .controller
            .transport
            .sent
            .iter()
            .any(|packet| [0x33, 0x47, 0x5E].contains(&packet[1])));
    }

    /// A Gen2 info answer with the given segment LED counts.
    fn gen2_answer(segments: &[u16]) -> [u8; PACKET_SIZE] {
        let mut buffer = [0u8; PACKET_SIZE];
        buffer[0] = REPORT_ID;
        buffer[1] = segments.len() as u8;
        for (index, &leds) in segments.iter().enumerate() {
            buffer[2 + 2 * index..4 + 2 * index].copy_from_slice(&leds.to_le_bytes());
        }
        buffer
    }

    #[test]
    fn gen2_support_and_slots() {
        let device = x870_device(MockTransport::default());
        assert!(device.controller.supports_gen2());
        assert!(device.can_detect_led_counts());
        assert_eq!(device.controller.gen2_slots(), 4);

        let slots: Vec<Option<usize>> = device.zones.iter().map(gen2_slot).collect();
        assert_eq!(slots, [Some(0), Some(1), Some(2), None, None]);

        // No strip detection bit, another device number, or a chip without
        // Gen2: no detection
        for change in [
            (|report: &mut Report| report.strip_detect = 0) as fn(&mut Report),
            |report| report.device_num = 1,
            |report| report.support_cmd_flag = 0x02,
        ] {
            let mut device = x870_device(MockTransport::default());
            change(&mut device.controller.report);
            assert!(!device.can_detect_led_counts());
            assert!(device.detect_led_counts().is_err());
            assert!(device.controller.transport.sent.is_empty());
        }

        let mut device = x870_device(MockTransport::default());
        device.controller.pid = PID_IT8950;
        assert_eq!(device.controller.gen2_slots(), 2);
        device.controller.pid = 0x8297;
        assert!(!device.controller.supports_gen2());
    }

    #[test]
    fn gen2_scan_like_openrgb() {
        let mut calibration = [0u8; PACKET_SIZE];
        calibration[0] = REPORT_ID;
        let mut transport = MockTransport::default();
        transport.queued.extend([
            calibration,              // CC 61 during initialisation
            gen2_answer(&[8, 8, 12]), // ARGB_V2_1: three Gen2 fans
            gen2_answer(&[]),         // ARGB_V2_2: plain ARGB or empty
            gen2_answer(&[300]),      // ARGB_V2_3: one long Gen2 strip
        ]);
        let mut device = x870_device(transport);

        let counts = device.detect_led_counts().unwrap();
        assert_eq!(counts, [Some(28), None, Some(300), None, None]);
        // Sizes are the caller's business
        assert_eq!(device.info().led_count(), 2);

        let sent = &device.controller.transport.sent;
        let start = sent.iter().position(|packet| packet[1] == 0x3C).unwrap();
        // Initialisation first, as in OpenRGB
        assert_eq!(sent[0], cc(0x61, 0, 0));
        assert_eq!(sent[start - 1], cc(0x31, 0, 0));

        // Slot 0 (0x3C/0x3E), slot 1 (0x3D/0x3F), slot 2 (0x38/0x3A); the
        // length classes are already zero, so CC 34 is not repeated
        let expected = [
            cc(0x3C, 0, 0),
            cc(0x3E, 0, 0),
            cc(0x47, 0, 0),
            cc(0x3D, 0, 0),
            cc(0x3F, 0, 0),
            cc(0x47, 0, 0),
            cc(0x38, 0, 0),
            cc(0x3A, 0, 0),
            cc(0x47, 0, 0),
        ];
        assert_eq!(sent[start..], expected);
        assert_eq!(
            device.controller.transport.pauses,
            [GEN2_SCAN_DELAY, GEN2_SETTLE_DELAY, GEN2_SETTLE_DELAY].repeat(3)
        );

        // Never the persistent-lighting "on" or a flash save
        assert!(!sent.iter().any(|packet| packet[1] == 0x5E
            || packet[1] == 0x33
            || (packet[1] == 0x47 && packet[2] != 0)));
    }

    #[test]
    fn a_failed_gen2_scan_stops_like_openrgb() {
        let mut transport = MockTransport::default();
        transport
            .queued
            .extend([[0u8; PACKET_SIZE], gen2_answer(&[10])]);
        let mut device = x870_device(transport);

        // The second header gets no answer: the scan stops there
        assert!(device.detect_led_counts().is_err());
        let scans: Vec<u8> = device
            .controller
            .transport
            .sent
            .iter()
            .map(|packet| packet[1])
            .filter(|command| (0x38..=0x3F).contains(command))
            .collect();
        assert_eq!(scans, [0x3C, 0x3E, 0x3D, 0x3F]);
    }

    #[test]
    fn gen2_scan_resets_the_length_classes() {
        let mut transport = MockTransport::default();
        transport.queued.extend([
            [0u8; PACKET_SIZE],
            gen2_answer(&[10]),
            gen2_answer(&[]),
            gen2_answer(&[]),
        ]);
        let mut device = x870_device(transport);

        // Colours with 40 LEDs on ARGB_V2_1 first: class 1 is sent
        device.resize_zone(0, 40).unwrap();
        device.set_colors(&[Rgb::WHITE; 42]).unwrap();
        assert_eq!(device.controller.argb_count, [1, 0, 0, 0, 0, 0]);
        device.controller.transport.sent.clear();

        device.detect_led_counts().unwrap();
        let sent = &device.controller.transport.sent;
        assert_eq!(sent[0], cc(0x3C, 0, 0));
        assert_eq!(sent[1], cc(0x3E, 0, 0));
        assert_eq!(sent[2], led_count_packet([0; 6]));
        assert_eq!(sent[3], cc(0x47, 0, 0));
        assert_eq!(device.controller.argb_count, [0; 6]);

        // The next colours send the length class again
        device.controller.transport.sent.clear();
        device.set_colors(&[Rgb::WHITE; 42]).unwrap();
        assert_eq!(
            device.controller.transport.sent[0],
            led_count_packet([1, 0, 0, 0, 0, 0])
        );
    }

    #[test]
    fn failed_calibration_query_means_zero() {
        let mut device = x870_device(MockTransport::default());
        device.set_colors(&[Rgb::BLACK; 2]).unwrap();
        assert_eq!(device.controller.calibration[2..], [0, 0, 0, 0]);
    }

    #[test]
    fn imports_static_and_direct_profiles() {
        let mut controller = OpenRgbController {
            name: "X870 AORUS ELITE WIFI7".to_string(),
            vendor: VENDOR.to_string(),
            location: "HID: /dev/hidraw12".to_string(),
            active_mode: Some(1),
            modes: vec![
                OpenRgbMode {
                    name: "Direct".to_string(),
                    ..OpenRgbMode::default()
                },
                OpenRgbMode {
                    name: "Static".to_string(),
                    colors: vec![Rgb::new(0, 0, 255)],
                },
            ],
            zones: vec![
                OpenRgbZone {
                    name: "ARGB_V2_1".to_string(),
                    leds_count: 2,
                    leds_min: 0,
                    leds_max: 256,
                },
                OpenRgbZone {
                    name: "LED_C".to_string(),
                    leds_count: 1,
                    leds_min: 1,
                    leds_max: 1,
                },
            ],
            colors: vec![Rgb::new(0, 255, 0); 3],
            ..OpenRgbController::default()
        };

        assert_eq!(
            import_colors(&controller),
            Some(vec![Rgb::new(0, 0, 255); 3])
        );
        controller.active_mode = Some(0);
        assert_eq!(
            import_colors(&controller),
            Some(vec![Rgb::new(0, 255, 0); 3])
        );
        controller.vendor = "ASUS".to_string();
        assert!(Fusion2UsbDriver.import_openrgb(&controller).is_none());
    }
}
