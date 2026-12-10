//! Corsair USB peripherals of the older "CUE" protocol generation: the
//! K55/K65/K68/K70/K95/Strafe RGB keyboards, the Glaive, Harpoon, Ironclaw,
//! M65, Nightsword, Scimitar and Sabre mice, the MM800 RGB Polaris mousemat
//! and the ST100 RGB headset stand, plus the K55 RGB PRO XT and K65 Mini
//! keyboards, which speak their own protocols.
//!
//! Ported from OpenRGB 1.1 `Controllers/CorsairPeripheralController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `CorsairPeripheralController`, `CorsairK55RGBPROXTController`,
//! `CorsairK65MiniController`, their RGB controllers (zones, LED tables,
//! LED names) and `CorsairPeripheralControllerDetect.cpp`. The tables live
//! in [`tables`], generated from the OpenRGB sources.
//!
//! Three drivers, one per OpenRGB detector function:
//!
//! - `corsair_peripheral` (`DetectCorsairPeripheralControllers`): vendor
//!   0x1B1C, the 35 keyboard and mouse product ids registered with
//!   `REGISTER_HID_DETECTOR_IP(..., 1, 0xFFC2)` (interface 1, usage page
//!   0xFFC2) and the MM800 RGB Polaris (0x1B3B) and ST100 RGB (0x0A34)
//!   registered with `REGISTER_HID_DETECTOR_P(..., 0xFFC2)`.
//! - `corsair_peripheral_k55_pro_xt` (`DetectCorsairK55RGBPROXTControllers`):
//!   0x1BA1, interface 1, usage page 0xFF42.
//! - `corsair_peripheral_k65_mini` (`DetectCorsairK65MiniControllers`):
//!   0x1BAF, interface 1.
//!
//! Detection writes, exactly as OpenRGB's `ReadFirmwareInfo` (CUE devices
//! only): the "read firmware info" request `00 0E 01 00...` (65 bytes) as an
//! output report, then a read with a 1 s timeout; when nothing arrives, the
//! same request as a feature report followed by a feature-report read. This
//! is repeated up to 10 times until the device-type byte is 0xC0 (keyboard),
//! 0xC1 (mouse) or 0xC2 (mousemat, headset stand); otherwise the node is not
//! a device. The request only reads, so it is sent in a dry run as well.
//! The K55 RGB PRO XT and K65 Mini are matched by their ids alone and get no
//! detection writes.
//!
//! Writing colours (`set_colors`), in Direct mode:
//! - CUE devices, once per device object (OpenRGB's constructor and
//!   `SwitchMode(true)`): "special function" `07 04 02` for mice, mousemats,
//!   headset stands and the K55/K95 PLATINUM/K70 MK.2/K68 layouts; "lighting
//!   control" `07 05 02 00 xx` (xx = 3 keyboard and stand, 1 mouse, 4
//!   mousemat); for those four keyboard layouts also `07 05 08 00 01` and
//!   the four `07 40 1E` key-id packets. Then the colours: per-key keyboards
//!   stream red, green and blue planes (`7F nn len`) each followed by
//!   `07 28 channel 03 finish`; the K55 RGB sends its three zones with
//!   `07 25`; mice `07 22 n 00` + `[zone, R, G, B]`; mousemat and stand
//!   `07 22 n 00` + `[R, G, B]` (the stand's logo LED is moved to hardware
//!   index 4, as OpenRGB does).
//! - K55 RGB PRO XT: the three software-mode packets of OpenRGB's
//!   `LightingControl` once, then the colour bank in seven packets
//!   (`08 06 00 9B 01`, then six `08 07`).
//! - K65 Mini: the three software-mode packets once, then one 1025-byte
//!   direct packet `08 06 01 73 01 00 00 12 00 RR GG BB...`.
//! - Both keyboards fall back to their rainbow effect when the host is
//!   silent for a minute. Like OpenRGB's keepalive thread, a background
//!   thread repeats the last frame after 50 s without an update, for as long
//!   as the device object lives (it stops when the device is dropped).
//!
//! Differences from OpenRGB, all on the safe side:
//! - No hardware effects: `SetHardwareMode` writes the effect into the
//!   keyboard's lighting file (`07 17 05 "lght_00.d"`, `07 17 09`/`08`) and
//!   the K55 RGB PRO XT's effect is stored on the device as well; the
//!   matching `SwitchMode(false)` (back to hardware lighting) is not sent
//!   either.
//! - The mouse, mousemat and stand "special function" packet that OpenRGB
//!   sends inside `ReadFirmwareInfo` (during detection) is deferred to the
//!   first `set_colors`, so detection only sends the read request.
//! - The K55 RGB PRO XT and K65 Mini software-mode packets that OpenRGB's
//!   constructors send during detection are deferred to the first
//!   `set_colors` too.
//! - OpenRGB's K55 RGB PRO XT streams 8 bytes past the end of its 411-byte
//!   colour bank; bootrgb sends zeros there.
//! - LED names of mice: OpenRGB means to name the M65 RGB Elite, Ironclaw
//!   RGB, Harpoon RGB PRO and Sabre RGB LEDs but, through an `if`/`else`
//!   slip, only the Ironclaw and Sabre names stick; [`led_names`] uses the
//!   intended tables. Empty OpenRGB names become "Mouse LED n".
//!
//! Not ported: `SetLEDsKeyboardLimited` (9-bit colour keyboards), which
//! OpenRGB 1.1 never calls. Nothing here is Windows- or macOS-only.

use std::collections::HashSet;
use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

pub mod tables;

const CORSAIR_VID: u16 = 0x1B1C;
const USAGE_PAGE_CUE: u16 = 0xFFC2;
const USAGE_PAGE_K55_PRO_XT: u16 = 0xFF42;

const VENDOR: &str = "Corsair";

// ---------------------------------------------------------------------------
// Registrations
// ---------------------------------------------------------------------------

/// One OpenRGB `REGISTER_HID_DETECTOR_*` line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Registration {
    pub name: &'static str,
    pub product_id: u16,
    /// `Some(1)` for `_IP`/`_I` registrations, `None` for `_P`.
    pub interface: Option<u8>,
}

const fn reg(name: &'static str, product_id: u16, interface: Option<u8>) -> Registration {
    Registration {
        name,
        product_id,
        interface,
    }
}

/// `DetectCorsairPeripheralControllers` registrations (usage page 0xFFC2).
pub const CUE_REGISTRATIONS: [Registration; 37] = [
    // Keyboards
    reg("Corsair K55 RGB", 0x1B3D, Some(1)),
    reg("Corsair K65 RGB", 0x1B17, Some(1)),
    reg("Corsair K65 LUX RGB", 0x1B37, Some(1)),
    reg("Corsair K65 RGB RAPIDFIRE", 0x1B39, Some(1)),
    reg("Corsair K68 RGB", 0x1B4F, Some(1)),
    reg("Corsair K68 RED", 0x1B3F, Some(1)),
    reg("Corsair K68 RED SHADOW", 0x1BA5, Some(1)),
    reg("Corsair K70 RGB", 0x1B13, Some(1)),
    reg("Corsair K70 LUX", 0x1B36, Some(1)),
    reg("Corsair K70 LUX RGB", 0x1B33, Some(1)),
    reg("Corsair K70 RGB RAPIDFIRE", 0x1B38, Some(1)),
    reg("Corsair K70 RGB MK.2", 0x1B49, Some(1)),
    reg("Corsair K70 RGB MK.2 SE", 0x1B6B, Some(1)),
    reg("Corsair K70 RGB MK.2 Low Profile", 0x1B55, Some(1)),
    reg("Corsair K70 RGB PRO Optomechanical", 0x1BC6, Some(1)),
    reg("Corsair K95 RGB", 0x1B11, Some(1)),
    reg("Corsair K95 RGB PLATINUM", 0x1B2D, Some(1)),
    reg("Corsair K95 RGB PLATINUM SE", 0x1B82, Some(1)),
    reg("Corsair Strafe", 0x1B20, Some(1)),
    reg("Corsair Strafe Red", 0x1B44, Some(1)),
    reg("Corsair Strafe MK.2", 0x1B48, Some(1)),
    // Mice
    reg("Corsair Glaive RGB", 0x1B34, Some(1)),
    reg("Corsair Glaive RGB PRO", 0x1B74, Some(1)),
    reg("Corsair Harpoon RGB", 0x1B3C, Some(1)),
    reg("Corsair Harpoon RGB PRO", 0x1B75, Some(1)),
    reg("Corsair Ironclaw RGB", 0x1B5D, Some(1)),
    reg("Corsair M65", 0x1B12, Some(1)),
    reg("Corsair M65 PRO", 0x1B2E, Some(1)),
    reg("Corsair M65 RGB Elite", 0x1B5A, Some(1)),
    reg("Corsair Nightsword", 0x1B5C, Some(1)),
    reg("Corsair Scimitar RGB", 0x1B1E, Some(1)),
    reg("Corsair Scimitar PRO RGB", 0x1B3E, Some(1)),
    reg("Corsair Scimitar Elite RGB", 0x1B8B, Some(1)),
    reg("Corsair Sabre RGB", 0x1B2F, Some(1)),
    reg("Corsair Sabre RGB Optical", 0x1B32, Some(1)),
    // Mousemat and headset stand
    reg("Corsair MM800 RGB Polaris", 0x1B3B, None),
    reg("Corsair ST100 RGB", 0x0A34, None),
];

/// `DetectCorsairK55RGBPROXTControllers` (interface 1, usage page 0xFF42).
pub const K55_PRO_XT_REGISTRATION: Registration = reg("Corsair K55 RGB PRO XT", 0x1BA1, Some(1));

/// `DetectCorsairK65MiniControllers` (interface 1, any usage).
pub const K65_MINI_REGISTRATION: Registration = reg("Corsair K65 Mini", 0x1BAF, Some(1));

fn interface_matches(info: &HidDeviceInfo, registration: &Registration) -> bool {
    registration.interface.is_none() || info.interface_number == registration.interface
}

fn cue_registration(info: &HidDeviceInfo) -> Option<&'static Registration> {
    CUE_REGISTRATIONS.iter().find(|registration| {
        info.matches(CORSAIR_VID, registration.product_id)
            && interface_matches(info, registration)
            && info.has_usage_page(USAGE_PAGE_CUE)
    })
}

fn is_k55_pro_xt(info: &HidDeviceInfo) -> bool {
    info.matches(CORSAIR_VID, K55_PRO_XT_REGISTRATION.product_id)
        && interface_matches(info, &K55_PRO_XT_REGISTRATION)
        && info.has_usage_page(USAGE_PAGE_K55_PRO_XT)
}

fn is_k65_mini(info: &HidDeviceInfo) -> bool {
    info.matches(CORSAIR_VID, K65_MINI_REGISTRATION.product_id)
        && interface_matches(info, &K65_MINI_REGISTRATION)
}

// ---------------------------------------------------------------------------
// Transport
// ---------------------------------------------------------------------------

/// What the protocols need from a hidraw node; a trait so tests can script
/// a device.
trait Transport: Send {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize>;
    /// Reads one input report; 0 when nothing arrived within `timeout`.
    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
    fn send_feature(&mut self, report: &[u8]) -> io::Result<usize>;
    /// `buffer[0]` holds the report id; the result starts with it.
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
}

impl Transport for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
        self.write(report)
    }

    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }

    fn send_feature(&mut self, report: &[u8]) -> io::Result<usize> {
        self.send_feature_report(report)
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }
}

fn send_packets<T: Transport, P: AsRef<[u8]>>(
    io: &mut T,
    packets: &[P],
    what: &str,
) -> Result<(), Error> {
    for packet in packets {
        io.write_report(packet.as_ref())
            .map_err(|err| Error::io(what.to_string(), err))?;
    }

    Ok(())
}

fn check_color_count(info: &DeviceInfo, colors: &[Rgb]) -> Result<(), Error> {
    let expected = info.led_count();

    if colors.len() == expected {
        Ok(())
    } else {
        Err(Error::config(format!(
            "{} takes {expected} colours, got {}",
            info.name,
            colors.len()
        )))
    }
}

// ---------------------------------------------------------------------------
// CUE protocol (CorsairPeripheralController)
// ---------------------------------------------------------------------------

/// Report length including the report id byte (OpenRGB
/// `CORSAIR_PERIPHERAL_PACKET_LENGTH`).
pub const CUE_PACKET_LEN: usize = 65;
pub type CuePacket = [u8; CUE_PACKET_LEN];

const CMD_WRITE: u8 = 0x07;
const CMD_READ: u8 = 0x0E;
const CMD_STREAM: u8 = 0x7F;

const PROP_FIRMWARE_INFO: u8 = 0x01;
const PROP_SPECIAL_FUNCTION: u8 = 0x04;
const PROP_LIGHTING_CONTROL: u8 = 0x05;
const PROP_KEY_MAPPING: u8 = 0x40;
const PROP_SUBMIT_MOUSE_COLOR: u8 = 0x22;
const PROP_SUBMIT_KBZONES_COLOR_24: u8 = 0x25;
const PROP_SUBMIT_KEYBOARD_COLOR_24: u8 = 0x28;

const LIGHTING_CONTROL_SOFTWARE: u8 = 0x02;

/// OpenRGB `CORSAIR_FW_INFO_MAX_ATTEMPTS`.
const FW_INFO_ATTEMPTS: usize = 10;
const FW_INFO_TIMEOUT: Duration = Duration::from_secs(1);

/// What the firmware-info answer says the device is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PeripheralType {
    Keyboard,
    Mouse,
    Mousemat,
    HeadsetStand,
}

/// OpenRGB's "logical layout" (`CORSAIR_TYPE_*`), chosen from the product
/// id in the firmware-info answer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LogicalLayout {
    Normal,
    K95Platinum,
    K95,
    K55,
    K70Mk2,
    K68,
    K70LuxRgb,
}

impl LogicalLayout {
    fn from_product_id(product_id: u16) -> LogicalLayout {
        match product_id {
            0x1B2D => LogicalLayout::K95Platinum,
            0x1B11 => LogicalLayout::K95,
            0x1B3D => LogicalLayout::K55,
            0x1B33 => LogicalLayout::K70LuxRgb,
            0x1B38 | 0x1B49 | 0x1B6B | 0x1B55 | 0x1B48 => LogicalLayout::K70Mk2,
            0x1B4F => LogicalLayout::K68,
            _ => LogicalLayout::Normal,
        }
    }

    /// The layouts that need "special function" and key-id setup packets.
    fn needs_setup(self) -> bool {
        matches!(
            self,
            LogicalLayout::K55
                | LogicalLayout::K95Platinum
                | LogicalLayout::K70Mk2
                | LogicalLayout::K68
        )
    }
}

/// Physical key layout (`CORSAIR_LAYOUT_*`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PhysicalLayout {
    Ansi,
    Iso,
    Abnt,
    Jis,
    Dubeolsik,
}

impl PhysicalLayout {
    fn from_byte(value: u8) -> PhysicalLayout {
        match value {
            0x01 => PhysicalLayout::Iso,
            0x02 => PhysicalLayout::Abnt,
            0x03 => PhysicalLayout::Jis,
            0x04 => PhysicalLayout::Dubeolsik,
            _ => PhysicalLayout::Ansi,
        }
    }
}

/// What detection learnt from the firmware-info answer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Identity {
    pub kind: PeripheralType,
    /// `Normal` for everything but keyboards.
    pub logical: LogicalLayout,
    pub physical: PhysicalLayout,
    /// `major.minor`.
    pub firmware: String,
}

fn cue_packet(header: &[u8]) -> CuePacket {
    let mut packet = [0u8; CUE_PACKET_LEN];
    packet[1..1 + header.len()].copy_from_slice(header);
    packet
}

/// The "read firmware info" request.
pub fn firmware_info_request() -> CuePacket {
    cue_packet(&[CMD_READ, PROP_FIRMWARE_INFO])
}

/// Parses a firmware-info answer. `offset` is 0 for an input report and 1
/// for a feature report (which starts with the report id). The product id
/// bytes are read without the offset, exactly as OpenRGB does.
pub fn parse_firmware_info(buffer: &[u8], offset: usize) -> Option<Identity> {
    let byte = |index: usize| buffer.get(index).copied().unwrap_or(0);
    let firmware = format!("{}.{}", byte(0x09 + offset), byte(0x08 + offset));

    let (kind, logical, physical) = match byte(0x14 + offset) {
        0xC0 => {
            let product_id = u16::from_be_bytes([byte(0x0E), byte(0x0F)]);
            (
                PeripheralType::Keyboard,
                LogicalLayout::from_product_id(product_id),
                PhysicalLayout::from_byte(byte(0x17 + offset)),
            )
        }
        0xC1 => (
            PeripheralType::Mouse,
            LogicalLayout::Normal,
            PhysicalLayout::Ansi,
        ),
        0xC2 => {
            let product_id = u16::from_le_bytes([byte(0x0E), byte(0x0F)]);
            let kind = if product_id == 0x0A34 {
                PeripheralType::HeadsetStand
            } else {
                PeripheralType::Mousemat
            };
            (kind, LogicalLayout::Normal, PhysicalLayout::Ansi)
        }
        _ => return None,
    };

    Some(Identity {
        kind,
        logical,
        physical,
        firmware,
    })
}

/// OpenRGB `ReadFirmwareInfo`: up to 10 rounds of "request, read with a 1 s
/// timeout, else request and read as feature reports". Returns the identity
/// and the number of rounds used.
fn read_identity<T: Transport>(io: &mut T) -> Option<(Identity, usize)> {
    for attempt in 1..=FW_INFO_ATTEMPTS {
        let mut buffer = firmware_info_request();
        let mut offset = 0;

        // OpenRGB ignores the result of the write
        let _ = io.write_report(&buffer);

        if matches!(io.read_report(&mut buffer, FW_INFO_TIMEOUT), Ok(0)) {
            buffer = firmware_info_request();
            let _ = io.send_feature(&buffer);
            let _ = io.get_feature(&mut buffer);
            offset = 1;
        }

        if let Some(identity) = parse_firmware_info(&buffer, offset) {
            return Some((identity, attempt));
        }
    }

    None
}

fn special_function_packet() -> CuePacket {
    cue_packet(&[CMD_WRITE, PROP_SPECIAL_FUNCTION, LIGHTING_CONTROL_SOFTWARE])
}

fn lighting_control_packet(kind: PeripheralType) -> CuePacket {
    let value = match kind {
        PeripheralType::Keyboard | PeripheralType::HeadsetStand => 0x03,
        PeripheralType::Mouse => 0x01,
        PeripheralType::Mousemat => 0x04,
    };

    cue_packet(&[
        CMD_WRITE,
        PROP_LIGHTING_CONTROL,
        LIGHTING_CONTROL_SOFTWARE,
        0x00,
        value,
    ])
}

const KEY_IDS_SKIPPED_K95_PLATINUM_ANSI: [u32; 12] = [
    0x31, 0x3f, 0x41, 0x42, 0x51, 0x53, 0x55, 0x6f, 0x7e, 0x7f, 0x80, 0x81,
];
const KEY_IDS_SKIPPED_K95_PLATINUM_ISO: [u32; 12] = [
    0x3f, 0x41, 0x42, 0x50, 0x53, 0x55, 0x6f, 0x78, 0x7e, 0x7f, 0x80, 0x81,
];
const KEY_IDS_SKIPPED_K70_MK2_ISO: [u32; 17] = [
    0x3f, 0x41, 0x42, 0x50, 0x53, 0x55, 0x6f, 0x78, 0x79, 0x7a, 0x7b, 0x7c, 0x7d, 0x7e, 0x7f, 0x80,
    0x81,
];

/// OpenRGB `SetupK55AndK95LightingControl`: `07 05 08 00 01`, then four
/// packets of 30 key ids (each followed by 0xC0), skipping the ids of
/// absent keys.
pub fn key_setup_packets(logical: LogicalLayout, physical: PhysicalLayout) -> Vec<CuePacket> {
    let mut packets = vec![cue_packet(&[
        CMD_WRITE,
        PROP_LIGHTING_CONTROL,
        0x08,
        0x00,
        0x01,
    ])];

    let skipped: &[u32] = match (physical, logical) {
        (PhysicalLayout::Iso, LogicalLayout::K70Mk2 | LogicalLayout::K70LuxRgb) => {
            &KEY_IDS_SKIPPED_K70_MK2_ISO
        }
        (PhysicalLayout::Iso, _) => &KEY_IDS_SKIPPED_K95_PLATINUM_ISO,
        _ => &KEY_IDS_SKIPPED_K95_PLATINUM_ANSI,
    };

    let mut identifier: u32 = 0;

    for _ in 0..4 {
        let mut packet = cue_packet(&[CMD_WRITE, PROP_KEY_MAPPING, 0x1E]);

        for slot in 0..30 {
            // One pass over the (sorted) list, like OpenRGB
            for &id in skipped {
                if identifier == id {
                    identifier += 1;
                }
            }

            packet[5 + 2 * slot] = identifier as u8;
            packet[6 + 2 * slot] = 0xC0;
            identifier += 1;
        }

        packets.push(packet);
    }

    packets
}

/// The software-control packets OpenRGB sends before Direct mode.
pub fn init_packets(identity: &Identity) -> Vec<CuePacket> {
    let mut packets = Vec::new();

    match identity.kind {
        PeripheralType::Keyboard => {
            let setup = identity.logical.needs_setup();

            if setup {
                packets.push(special_function_packet());
            }

            packets.push(lighting_control_packet(identity.kind));

            if setup {
                packets.extend(key_setup_packets(identity.logical, identity.physical));
            }
        }
        _ => {
            // Sent by OpenRGB's ReadFirmwareInfo, then LightingControl
            packets.push(special_function_packet());
            packets.push(lighting_control_packet(identity.kind));
        }
    }

    packets
}

fn stream_packet(packet_id: u8, data: &[u8]) -> CuePacket {
    let mut packet = cue_packet(&[CMD_STREAM, packet_id, data.len() as u8]);
    packet[5..5 + data.len()].copy_from_slice(data);
    packet
}

/// The colour-buffer index table and the size of the third stream packet
/// of a per-key keyboard.
fn keyboard_table(logical: LogicalLayout) -> (&'static [u8], usize) {
    match logical {
        LogicalLayout::K95Platinum => (&tables::KEYS_K95_PLATINUM, 48),
        LogicalLayout::K95 => (&tables::KEYS_K95, 48),
        LogicalLayout::K70Mk2 | LogicalLayout::K70LuxRgb => (&tables::KEYS_K70_MK2, 24),
        _ => (&tables::KEYS_NORMAL, 24),
    }
}

/// OpenRGB `SetLEDsKeyboardFull`: for red, green and blue, three stream
/// packets of the 168-byte plane and a "submit 24-bit colours" packet.
pub fn keyboard_full_packets(logical: LogicalLayout, colors: &[Rgb]) -> Vec<CuePacket> {
    let (keys, last_len) = keyboard_table(logical);
    let mut planes = [[0u8; 168]; 3];

    for (&key, color) in keys.iter().zip(colors) {
        let index = usize::from(key);
        planes[0][index] = color.r;
        planes[1][index] = color.g;
        planes[2][index] = color.b;
    }

    let mut packets = Vec::with_capacity(12);

    for (channel, plane) in planes.iter().enumerate() {
        packets.push(stream_packet(1, &plane[0..60]));
        packets.push(stream_packet(2, &plane[60..120]));
        packets.push(stream_packet(3, &plane[120..120 + last_len]));

        let finish = if channel == 2 { 2 } else { 1 };
        packets.push(cue_packet(&[
            CMD_WRITE,
            PROP_SUBMIT_KEYBOARD_COLOR_24,
            channel as u8 + 1,
            3,
            finish,
        ]));
    }

    packets
}

/// OpenRGB `SubmitKeyboardZonesColors` (K55 RGB: left, middle, right).
pub fn keyboard_zones_packet(left: Rgb, middle: Rgb, right: Rgb) -> CuePacket {
    let mut packet = cue_packet(&[CMD_WRITE, PROP_SUBMIT_KBZONES_COLOR_24]);

    for (index, color) in [left, middle, right].iter().enumerate() {
        packet[5 + index * 3] = color.r;
        packet[6 + index * 3] = color.g;
        packet[7 + index * 3] = color.b;
    }

    packet
}

/// OpenRGB `SubmitMouseColors`: `[zone, R, G, B]` per LED (at most 15).
pub fn mouse_packet(colors: &[Rgb]) -> CuePacket {
    let count = colors.len().min(15);
    let mut packet = cue_packet(&[CMD_WRITE, PROP_SUBMIT_MOUSE_COLOR, count as u8]);

    for (index, color) in colors.iter().take(count).enumerate() {
        packet[5 + index * 4] = index as u8;
        packet[6 + index * 4] = color.r;
        packet[7 + index * 4] = color.g;
        packet[8 + index * 4] = color.b;
    }

    packet
}

/// OpenRGB `SubmitMousematColors`: `[R, G, B]` per LED (at most 20).
pub fn mousemat_packet(colors: &[Rgb]) -> CuePacket {
    let count = colors.len().min(20);
    let mut packet = cue_packet(&[CMD_WRITE, PROP_SUBMIT_MOUSE_COLOR, count as u8]);

    for (index, color) in colors.iter().take(count).enumerate() {
        packet[5 + index * 3] = color.r;
        packet[6 + index * 3] = color.g;
        packet[7 + index * 3] = color.b;
    }

    packet
}

/// Hardware index of each ST100 LED: the 8 base LEDs, then the logo, which
/// sits in the middle of the strip (OpenRGB `st100`).
const ST100_ORDER: [usize; 9] = [0, 1, 2, 3, 5, 6, 7, 8, 4];

/// OpenRGB `SetLEDs`: the colour packets for one frame.
pub fn frame_packets(identity: &Identity, colors: &[Rgb]) -> Vec<CuePacket> {
    match identity.kind {
        PeripheralType::Keyboard if identity.logical == LogicalLayout::K55 => {
            let color = |index: usize| colors.get(index).copied().unwrap_or_default();
            vec![keyboard_zones_packet(color(0), color(1), color(2))]
        }
        PeripheralType::Keyboard => keyboard_full_packets(identity.logical, colors),
        PeripheralType::Mouse => vec![mouse_packet(colors)],
        PeripheralType::Mousemat => vec![mousemat_packet(colors)],
        PeripheralType::HeadsetStand => {
            let mut remapped = vec![Rgb::BLACK; colors.len()];

            for (&target, &color) in ST100_ORDER.iter().zip(colors) {
                if let Some(slot) = remapped.get_mut(target) {
                    *slot = color;
                }
            }

            vec![mousemat_packet(&remapped)]
        }
    }
}

/// OpenRGB `SetupZones`.
pub fn cue_zones(identity: &Identity) -> Vec<ZoneInfo> {
    match identity.kind {
        PeripheralType::Keyboard => match identity.logical {
            LogicalLayout::K95Platinum => vec![
                ZoneInfo::fixed("Keyboard", 120),
                ZoneInfo::fixed("Light Bar", 19),
            ],
            LogicalLayout::K95 => vec![ZoneInfo::fixed("Keyboard", 135)],
            LogicalLayout::K55 => vec![
                ZoneInfo::fixed("Left", 1),
                ZoneInfo::fixed("Middle", 1),
                ZoneInfo::fixed("Right", 1),
            ],
            LogicalLayout::K70LuxRgb | LogicalLayout::K70Mk2 => {
                vec![ZoneInfo::fixed("Keyboard", 116)]
            }
            LogicalLayout::Normal | LogicalLayout::K68 => vec![ZoneInfo::fixed("Keyboard", 113)],
        },
        PeripheralType::Mouse => vec![ZoneInfo::fixed("Mouse Zone", 15)],
        PeripheralType::Mousemat => vec![ZoneInfo::fixed("Mousemat Zone", 15)],
        PeripheralType::HeadsetStand => vec![
            ZoneInfo::fixed("Base LED Strip", 8),
            ZoneInfo::fixed("Logo", 1),
        ],
    }
}

fn cue_kind(kind: PeripheralType) -> DeviceKind {
    match kind {
        PeripheralType::Keyboard => DeviceKind::Keyboard,
        PeripheralType::Mouse => DeviceKind::Mouse,
        PeripheralType::Mousemat | PeripheralType::HeadsetStand => DeviceKind::Other,
    }
}

struct CueDevice<T: Transport> {
    info: DeviceInfo,
    io: T,
    identity: Identity,
    initialized: bool,
}

impl<T: Transport> Device for CueDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors)?;

        if !self.initialized {
            let what = format!("switching {} to software control", self.info.name);
            send_packets(&mut self.io, &init_packets(&self.identity), &what)?;
            self.initialized = true;
        }

        let what = format!("setting colours of {}", self.info.name);
        let result = send_packets(&mut self.io, &frame_packets(&self.identity, colors), &what);

        if result.is_err() {
            // Repeat the software-control claim after a replug
            self.initialized = false;
        }

        result
    }
}

// ---------------------------------------------------------------------------
// K55 RGB PRO XT and K65 Mini
// ---------------------------------------------------------------------------

const K55_PRO_XT_PACKET_LEN: usize = 65;
const K55_PRO_XT_BANK_SIZE: usize = 137;
const K55_PRO_XT_FIRST_PAYLOAD: usize = K55_PRO_XT_PACKET_LEN - 12;
const K55_PRO_XT_PAYLOAD: usize = K55_PRO_XT_PACKET_LEN - 4;

const K65_MINI_PACKET_LEN: usize = 1025;

/// Silence after which the keyboards fall back to their rainbow effect is
/// one minute; the last frame is repeated after this long.
const KEEPALIVE_AFTER: Duration = Duration::from_secs(50);
/// How often the keepalive thread looks at the clock (OpenRGB: 3 s).
const KEEPALIVE_POLL: Duration = Duration::from_secs(3);
const KEEPALIVE_TICK: Duration = Duration::from_millis(100);

fn short_packet(len: usize, bytes: &[(usize, u8)]) -> Vec<u8> {
    let mut packet = vec![0u8; len];

    for &(index, value) in bytes {
        packet[index] = value;
    }

    packet
}

/// The keyboards with their own protocols.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Model {
    K55ProXt,
    K65Mini,
}

impl Model {
    fn driver_name(self) -> &'static str {
        match self {
            Model::K55ProXt => DRIVER_K55_PRO_XT,
            Model::K65Mini => DRIVER_K65_MINI,
        }
    }

    fn registration(self) -> &'static Registration {
        match self {
            Model::K55ProXt => &K55_PRO_XT_REGISTRATION,
            Model::K65Mini => &K65_MINI_REGISTRATION,
        }
    }

    fn led_count(self) -> usize {
        match self {
            Model::K55ProXt => tables::K55_PRO_XT_KEYS.len(),
            Model::K65Mini => tables::K65_MINI_LEDS.len(),
        }
    }

    fn init_packets(self) -> Vec<Vec<u8>> {
        match self {
            Model::K55ProXt => k55_pro_xt_init_packets(),
            Model::K65Mini => k65_mini_init_packets(),
        }
    }

    fn frame_packets(self, colors: &[Rgb]) -> Vec<Vec<u8>> {
        match self {
            Model::K55ProXt => k55_pro_xt_frame_packets(colors),
            Model::K65Mini => vec![k65_mini_frame_packet(colors)],
        }
    }
}

/// OpenRGB `CorsairK55RGBPROXTController::LightingControl`.
pub fn k55_pro_xt_init_packets() -> Vec<Vec<u8>> {
    let len = K55_PRO_XT_PACKET_LEN;
    vec![
        short_packet(len, &[(1, 0x08), (2, 0x01), (3, 0x03), (5, 0x02)]),
        short_packet(len, &[(1, 0x08), (2, 0x02), (3, 0x5F)]),
        short_packet(len, &[(1, 0x08), (2, 0x0D), (4, 0x01)]),
    ]
}

/// OpenRGB `CorsairK55RGBPROXTController::SetLEDs`: the red, green and blue
/// banks (137 bytes each) in one `08 06` packet and six `08 07` packets.
pub fn k55_pro_xt_frame_packets(colors: &[Rgb]) -> Vec<Vec<u8>> {
    let total = K55_PRO_XT_FIRST_PAYLOAD + 6 * K55_PRO_XT_PAYLOAD;
    // OpenRGB reads past its 3 x 137 byte bank here; those bytes are zero
    let mut bank = vec![0u8; total.max(3 * K55_PRO_XT_BANK_SIZE)];

    for (&key, color) in tables::K55_PRO_XT_KEYS.iter().zip(colors) {
        let index = usize::from(key);
        bank[index] = color.r;
        bank[K55_PRO_XT_BANK_SIZE + index] = color.g;
        bank[2 * K55_PRO_XT_BANK_SIZE + index] = color.b;
    }

    let mut packet = short_packet(
        K55_PRO_XT_PACKET_LEN,
        &[(1, 0x08), (2, 0x06), (4, 0x9B), (5, 0x01)],
    );
    packet[12..].copy_from_slice(&bank[..K55_PRO_XT_FIRST_PAYLOAD]);

    let mut packets = vec![packet.clone()];
    let mut position = K55_PRO_XT_FIRST_PAYLOAD;
    packet[2] = 0x07;

    for _ in 0..6 {
        packet[4..].copy_from_slice(&bank[position..position + K55_PRO_XT_PAYLOAD]);
        position += K55_PRO_XT_PAYLOAD;
        packets.push(packet.clone());
    }

    packets
}

/// OpenRGB `CorsairK65MiniController::LightingControl`.
pub fn k65_mini_init_packets() -> Vec<Vec<u8>> {
    let len = K65_MINI_PACKET_LEN;
    vec![
        short_packet(len, &[(1, 0x08), (2, 0x01), (3, 0x03), (5, 0x02)]),
        short_packet(len, &[(1, 0x08), (2, 0x02), (3, 0x6E)]),
        short_packet(len, &[(1, 0x08), (2, 0x0D), (3, 0x01), (4, 0x22)]),
    ]
}

/// OpenRGB `CorsairK65MiniController::SetLEDs`:
/// `08 06 01 73 01 00 00 12 00` then R, G, B at `0x0A + 3 * position`.
pub fn k65_mini_frame_packet(colors: &[Rgb]) -> Vec<u8> {
    let mut packet = short_packet(
        K65_MINI_PACKET_LEN,
        &[
            (1, 0x08),
            (2, 0x06),
            (3, 0x01),
            (4, 0x73),
            (5, 0x01),
            (8, 0x12),
        ],
    );

    for (&(position, _), color) in tables::K65_MINI_LEDS.iter().zip(colors) {
        let base = 0x0A + usize::from(position) * 3;
        packet[base] = color.r;
        packet[base + 1] = color.g;
        packet[base + 2] = color.b;
    }

    packet
}

/// State shared with the keepalive thread.
struct Link<T> {
    io: T,
    initialized: bool,
    frame: Vec<Vec<u8>>,
    last_update: Instant,
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

struct KeepaliveDevice<T: Transport + 'static> {
    info: DeviceInfo,
    model: Model,
    link: Arc<Mutex<Link<T>>>,
    stop: Arc<AtomicBool>,
    worker: Option<JoinHandle<()>>,
    keepalive_after: Duration,
}

impl<T: Transport + 'static> KeepaliveDevice<T> {
    fn new(info: DeviceInfo, model: Model, io: T) -> KeepaliveDevice<T> {
        KeepaliveDevice {
            info,
            model,
            link: Arc::new(Mutex::new(Link {
                io,
                initialized: false,
                frame: Vec::new(),
                last_update: Instant::now(),
            })),
            stop: Arc::new(AtomicBool::new(false)),
            worker: None,
            keepalive_after: KEEPALIVE_AFTER,
        }
    }

    fn start_keepalive(&mut self) {
        if self.worker.is_some() {
            return;
        }

        let link = Arc::clone(&self.link);
        let stop = Arc::clone(&self.stop);
        let after = self.keepalive_after;

        let spawned = thread::Builder::new()
            .name(format!("{}-keepalive", self.model.driver_name()))
            .spawn(move || keepalive_loop(&link, &stop, after));

        // Without the thread the colours still show, for a minute
        self.worker = spawned.ok();
    }
}

fn keepalive_loop<T: Transport>(link: &Mutex<Link<T>>, stop: &AtomicBool, after: Duration) {
    loop {
        let mut waited = Duration::ZERO;

        while waited < KEEPALIVE_POLL {
            if stop.load(Ordering::Relaxed) {
                return;
            }

            thread::sleep(KEEPALIVE_TICK);
            waited += KEEPALIVE_TICK;
        }

        let mut link = lock(link);

        if !link.frame.is_empty() && link.last_update.elapsed() > after {
            let frame = std::mem::take(&mut link.frame);

            for packet in &frame {
                if link.io.write_report(packet).is_err() {
                    break;
                }
            }

            link.frame = frame;
            link.last_update = Instant::now();
        }
    }
}

impl<T: Transport + 'static> Device for KeepaliveDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors)?;

        let frame = self.model.frame_packets(colors);
        {
            let mut link = lock(&self.link);

            if !link.initialized {
                let what = format!("switching {} to software control", self.info.name);
                send_packets(&mut link.io, &self.model.init_packets(), &what)?;
                link.initialized = true;
            }

            let what = format!("setting colours of {}", self.info.name);

            if let Err(err) = send_packets(&mut link.io, &frame, &what) {
                link.initialized = false;
                return Err(err);
            }

            link.frame = frame;
            link.last_update = Instant::now();
        }

        self.start_keepalive();
        Ok(())
    }
}

impl<T: Transport + 'static> Drop for KeepaliveDevice<T> {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);

        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

// ---------------------------------------------------------------------------
// LED names
// ---------------------------------------------------------------------------

const M65_ELITE_LEDS: [&str; 15] = [
    "",
    "",
    "Logo",
    "DPI",
    "Scroll Wheel",
    "",
    "",
    "",
    "",
    "",
    "",
    "",
    "",
    "",
    "",
];
const SABRE_RGB_LEDS: [&str; 15] = [
    "",
    "Underglow",
    "Logo",
    "DPI",
    "Scroll Wheel",
    "",
    "",
    "",
    "",
    "",
    "",
    "",
    "",
    "",
    "",
];
const HARPOON_PRO_LEDS: [&str; 15] = [
    "", "", "", "Logo", "", "", "", "", "", "", "", "", "", "", "",
];
const K55_ZONE_LEDS: [&str; 3] = ["LEFT", "MIDDLE", "RIGHT"];

fn owned(names: &[&str]) -> Vec<String> {
    names.iter().map(|name| name.to_string()).collect()
}

/// The LED names of a mouse, by its OpenRGB name.
pub fn mouse_led_names(name: &str) -> Vec<String> {
    let table: Option<&[&str; 15]> = match name {
        "Corsair M65 RGB Elite" | "Corsair Ironclaw RGB" => Some(&M65_ELITE_LEDS),
        "Corsair Harpoon RGB PRO" => Some(&HARPOON_PRO_LEDS),
        "Corsair Sabre RGB" => Some(&SABRE_RGB_LEDS),
        _ => None,
    };

    (0..15)
        .map(|index| match table.map(|names| names[index]) {
            Some(name) if !name.is_empty() => name.to_string(),
            _ => format!("Mouse LED {}", index + 1),
        })
        .collect()
}

/// OpenRGB's LED names of a device detected by this module, in
/// `set_colors` order, or `None` for other devices. (bootrgb's `ZoneInfo`
/// has no LED names yet; front ends can label LEDs with this.)
pub fn led_names(info: &DeviceInfo) -> Option<Vec<String>> {
    match info.driver.as_str() {
        DRIVER_K55_PRO_XT => Some(owned(&tables::K55_PRO_XT_NAMES)),
        DRIVER_K65_MINI => Some(
            tables::K65_MINI_LEDS
                .iter()
                .map(|(_, name)| name.to_string())
                .collect(),
        ),
        DRIVER_CUE => {
            let sizes: Vec<usize> = info.zones.iter().map(|zone| zone.led_count).collect();

            match (info.kind, sizes.as_slice()) {
                (DeviceKind::Keyboard, [113]) => Some(owned(&tables::NAMES_NORMAL)),
                (DeviceKind::Keyboard, [116]) => Some(owned(&tables::NAMES_K70_MK2)),
                (DeviceKind::Keyboard, [135]) => Some(owned(&tables::NAMES_K95)),
                (DeviceKind::Keyboard, [120, 19]) => Some(owned(&tables::NAMES_K95_PLATINUM)),
                (DeviceKind::Keyboard, [1, 1, 1]) => Some(owned(&K55_ZONE_LEDS)),
                (DeviceKind::Mouse, _) => Some(mouse_led_names(&info.name)),
                (DeviceKind::Other, _) => Some(
                    (1..=info.led_count())
                        .map(|index| format!("Mousemat LED {index}"))
                        .collect(),
                ),
                _ => None,
            }
        }
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// Drivers
// ---------------------------------------------------------------------------

const DRIVER_CUE: &str = "corsair_peripheral";
const DRIVER_K55_PRO_XT: &str = "corsair_peripheral_k55_pro_xt";
const DRIVER_K65_MINI: &str = "corsair_peripheral_k65_mini";

/// OpenRGB descriptions of the controllers these drivers replace.
const DESCRIPTION_CUE: &str = "Corsair RGB Peripheral Device";
const DESCRIPTION_K55_PRO_XT: &str = "Corsair K55 RGB PRO XT Keyboard Device";
const DESCRIPTION_K65_MINI: &str = "Corsair K65 Mini Keyboard Device";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        Box::new(CuePeripherals),
        Box::new(KeyboardDriver(Model::K55ProXt)),
        Box::new(KeyboardDriver(Model::K65Mini)),
    ]
}

/// The candidates of one driver, one node per device.
fn take_candidates(
    ctx: &mut DetectContext,
    matches: impl Fn(&HidDeviceInfo) -> bool,
) -> Vec<HidDeviceInfo> {
    let nodes: Vec<HidDeviceInfo> = ctx
        .hid_devices()
        .iter()
        .filter(|info| matches(info))
        .cloned()
        .collect();
    let mut seen = HashSet::new();
    let mut result = Vec::new();

    for node in nodes {
        if !seen.insert(node.stable_id()) {
            continue;
        }

        if ctx.claim(node.path.display().to_string()) {
            result.push(node);
        }
    }

    result
}

fn import_with(
    controller: &OpenRgbController,
    nodes: &[HidDeviceInfo],
    description: &str,
    matches: impl Fn(&HidDeviceInfo) -> bool,
) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.description != description {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && matches(node))?;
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

struct CuePeripherals;

impl Driver for CuePeripherals {
    fn name(&self) -> &'static str {
        DRIVER_CUE
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in take_candidates(ctx, |info| cue_registration(info).is_some()) {
            let Some(registration) = cue_registration(&node) else {
                continue;
            };
            let path = node.path.display().to_string();

            let mut io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            let Some((identity, attempts)) = read_identity(&mut io) else {
                ctx.log(format!(
                    "{path}: {} did not report a device type",
                    registration.name
                ));
                continue;
            };

            ctx.log(format!(
                "{path}: {} ({:?}, {:?} {:?}, firmware {}) after {attempts} request(s)",
                registration.name,
                identity.kind,
                identity.logical,
                identity.physical,
                identity.firmware
            ));

            let info = DeviceInfo {
                id: node.stable_id(),
                name: registration.name.to_string(),
                vendor: VENDOR.to_string(),
                kind: cue_kind(identity.kind),
                location: format!("{}, firmware {}", node.location(), identity.firmware),
                driver: DRIVER_CUE.to_string(),
                zones: cue_zones(&identity),
            };

            devices.push(Box::new(CueDevice {
                info,
                io,
                identity,
                initialized: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate(), DESCRIPTION_CUE, |node| {
            cue_registration(node).is_some()
        })
    }
}

struct KeyboardDriver(Model);

impl KeyboardDriver {
    fn matches(&self, info: &HidDeviceInfo) -> bool {
        match self.0 {
            Model::K55ProXt => is_k55_pro_xt(info),
            Model::K65Mini => is_k65_mini(info),
        }
    }

    fn description(&self) -> &'static str {
        match self.0 {
            Model::K55ProXt => DESCRIPTION_K55_PRO_XT,
            Model::K65Mini => DESCRIPTION_K65_MINI,
        }
    }
}

fn keyboard_info(model: Model, node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: model.registration().name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: model.driver_name().to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", model.led_count())],
    }
}

impl Driver for KeyboardDriver {
    fn name(&self) -> &'static str {
        self.0.driver_name()
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in take_candidates(ctx, |info| self.matches(info)) {
            let path = node.path.display().to_string();

            match node.open() {
                Ok(io) => {
                    let info = keyboard_info(self.0, &node);
                    ctx.log(format!("{path}: {}", info.name));
                    devices.push(Box::new(KeepaliveDevice::new(info, self.0, io)));
                }
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate(), self.description(), |node| {
            self.matches(node)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use std::collections::VecDeque;
    use std::path::PathBuf;

    type Written = Arc<Mutex<Vec<Vec<u8>>>>;

    /// A scripted node: replies to reads from a queue and records writes.
    struct FakeNode {
        written: Written,
        reads: VecDeque<Vec<u8>>,
        feature: Option<Vec<u8>>,
    }

    impl FakeNode {
        fn new() -> (FakeNode, Written) {
            let written = Written::default();
            let node = FakeNode {
                written: Arc::clone(&written),
                reads: VecDeque::new(),
                feature: None,
            };
            (node, written)
        }
    }

    impl Transport for FakeNode {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.written.lock().unwrap().push(report.to_vec());
            Ok(report.len())
        }

        fn read_report(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            match self.reads.pop_front() {
                Some(reply) => {
                    let len = reply.len().min(buffer.len());
                    buffer[..len].copy_from_slice(&reply[..len]);
                    Ok(len)
                }
                None => Ok(0),
            }
        }

        fn send_feature(&mut self, report: &[u8]) -> io::Result<usize> {
            let mut tagged = vec![0xFE];
            tagged.extend_from_slice(report);
            self.written.lock().unwrap().push(tagged);
            Ok(report.len())
        }

        fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            match &self.feature {
                Some(reply) => {
                    let len = reply.len().min(buffer.len());
                    buffer[..len].copy_from_slice(&reply[..len]);
                    Ok(len)
                }
                None => Ok(buffer.len()),
            }
        }
    }

    /// A firmware-info answer as an input report.
    fn answer(device_type: u8, pid_bytes: [u8; 2], layout: u8) -> Vec<u8> {
        let mut reply = vec![0u8; 64];
        reply[0] = CMD_READ;
        reply[1] = PROP_FIRMWARE_INFO;
        reply[0x08] = 0x05;
        reply[0x09] = 0x03;
        reply[0x0E] = pid_bytes[0];
        reply[0x0F] = pid_bytes[1];
        reply[0x14] = device_type;
        reply[0x17] = layout;
        reply
    }

    fn node(product_id: u16, interface: Option<u8>, page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: CORSAIR_VID,
            product_id,
            interface_number: interface,
            serial: "0F02F026AEDC1BD25D2C7F8BF5001C05".to_string(),
            name: "Corsair keyboard".to_string(),
            manufacturer: "Corsair".to_string(),
            product: "keyboard".to_string(),
            physical_path: "usb-0000:00:14.0-3/input1".to_string(),
            usages: vec![HidUsage {
                page,
                usage: 0x0002,
            }],
        }
    }

    #[test]
    fn registrations_match_openrgb() {
        let ids: HashSet<u16> = CUE_REGISTRATIONS.iter().map(|r| r.product_id).collect();
        assert_eq!(ids.len(), 37);
        assert_eq!(
            CUE_REGISTRATIONS
                .iter()
                .filter(|r| r.interface.is_none())
                .count(),
            2
        );
        assert!(!ids.contains(&K55_PRO_XT_REGISTRATION.product_id));
        assert!(!ids.contains(&K65_MINI_REGISTRATION.product_id));
        assert_eq!(drivers().len(), 3);
    }

    #[test]
    fn matching_follows_the_registrations() {
        assert_eq!(
            cue_registration(&node(0x1B49, Some(1), 0xFFC2)).map(|r| r.name),
            Some("Corsair K70 RGB MK.2")
        );
        assert!(cue_registration(&node(0x1B49, Some(0), 0xFFC2)).is_none());
        assert!(cue_registration(&node(0x1B49, Some(1), 0xFF42)).is_none());
        // _P registrations ignore the interface
        assert!(cue_registration(&node(0x1B3B, Some(0), 0xFFC2)).is_some());
        assert!(cue_registration(&node(0x0A34, None, 0xFFC2)).is_some());
        assert!(is_k55_pro_xt(&node(0x1BA1, Some(1), 0xFF42)));
        assert!(!is_k55_pro_xt(&node(0x1BA1, Some(1), 0xFFC2)));
        assert!(is_k65_mini(&node(0x1BAF, Some(1), 0x0001)));
        assert!(!is_k65_mini(&node(0x1BAF, Some(0), 0xFFC2)));

        let mut other_vendor = node(0x1B49, Some(1), 0xFFC2);
        other_vendor.vendor_id = 0x046D;
        assert!(cue_registration(&other_vendor).is_none());
    }

    #[test]
    fn parses_firmware_info() {
        let k95 = parse_firmware_info(&answer(0xC0, [0x1B, 0x2D], 0x01), 0).unwrap();
        assert_eq!(k95.kind, PeripheralType::Keyboard);
        assert_eq!(k95.logical, LogicalLayout::K95Platinum);
        assert_eq!(k95.physical, PhysicalLayout::Iso);
        assert_eq!(k95.firmware, "3.5");

        let mk2 = parse_firmware_info(&answer(0xC0, [0x1B, 0x49], 0x09), 0).unwrap();
        assert_eq!(mk2.logical, LogicalLayout::K70Mk2);
        assert_eq!(mk2.physical, PhysicalLayout::Ansi);

        let mouse = parse_firmware_info(&answer(0xC1, [0, 0], 0), 0).unwrap();
        assert_eq!(mouse.kind, PeripheralType::Mouse);

        // Mousemat/stand product ids are little-endian
        let stand = parse_firmware_info(&answer(0xC2, [0x34, 0x0A], 0), 0).unwrap();
        assert_eq!(stand.kind, PeripheralType::HeadsetStand);
        let pad = parse_firmware_info(&answer(0xC2, [0x3B, 0x1B], 0), 0).unwrap();
        assert_eq!(pad.kind, PeripheralType::Mousemat);

        assert!(parse_firmware_info(&answer(0x00, [0x1B, 0x2D], 0), 0).is_none());
        assert!(parse_firmware_info(&[], 0).is_none());

        // Feature report: everything but the product id moves by one
        let mut feature = vec![0u8];
        feature.extend(answer(0xC0, [0x1B, 0x11], 0));
        feature[0x0E] = 0x1B;
        feature[0x0F] = 0x11;
        let k95 = parse_firmware_info(&feature, 1).unwrap();
        assert_eq!(k95.logical, LogicalLayout::K95);
        assert_eq!(k95.firmware, "3.5");
    }

    #[test]
    fn identity_query_falls_back_to_feature_reports() {
        let (mut io, written) = FakeNode::new();
        let mut feature = vec![0u8];
        feature.extend(answer(0xC1, [0, 0], 0));
        io.feature = Some(feature);

        let (identity, attempts) = read_identity(&mut io).unwrap();
        assert_eq!(identity.kind, PeripheralType::Mouse);
        assert_eq!(attempts, 1);

        let written = written.lock().unwrap();
        assert_eq!(written.len(), 2);
        assert_eq!(written[0], firmware_info_request().to_vec());
        assert_eq!(written[1][0], 0xFE);
        assert_eq!(&written[1][1..], &firmware_info_request()[..]);
        assert_eq!(&written[0][..3], &[0x00, 0x0E, 0x01]);
        assert!(written[0][3..].iter().all(|&b| b == 0));
    }

    #[test]
    fn identity_query_retries_ten_times() {
        let (mut io, written) = FakeNode::new();
        io.feature = Some(vec![0u8; 65]);
        io.reads.push_back(vec![0x01, 0x02]);

        assert!(read_identity(&mut io).is_none());
        // 10 requests, 9 of them also as feature reports
        assert_eq!(written.lock().unwrap().len(), 19);

        let (mut io, _) = FakeNode::new();
        io.reads.push_back(answer(0x00, [0, 0], 0));
        io.reads.push_back(answer(0xC0, [0x1B, 0x3D], 0));
        let (identity, attempts) = read_identity(&mut io).unwrap();
        assert_eq!(identity.logical, LogicalLayout::K55);
        assert_eq!(attempts, 2);
    }

    #[test]
    fn key_setup_skips_absent_keys() {
        let packets = key_setup_packets(LogicalLayout::K95Platinum, PhysicalLayout::Ansi);
        assert_eq!(packets.len(), 5);
        assert_eq!(&packets[0][..6], &[0x00, 0x07, 0x05, 0x08, 0x00, 0x01]);
        assert_eq!(&packets[1][..5], &[0x00, 0x07, 0x40, 0x1E, 0x00]);
        assert_eq!(&packets[1][5..9], &[0x00, 0xC0, 0x01, 0xC0]);
        // Slot 29 fills the last two bytes of the report
        assert_eq!(packets[1][64], 0xC0);

        let ids: Vec<u8> = packets[1..]
            .iter()
            .flat_map(|packet| (0..30).map(move |slot| packet[5 + 2 * slot]))
            .collect();
        assert_eq!(ids.len(), 120);
        assert!(!ids.contains(&0x31));
        assert!(!ids.contains(&0x41) && !ids.contains(&0x42));
        assert_eq!(ids[0x31], 0x32);
        assert_eq!(*ids.last().unwrap(), 131);

        let iso = key_setup_packets(LogicalLayout::K70Mk2, PhysicalLayout::Iso);
        let ids: Vec<u8> = iso[1..]
            .iter()
            .flat_map(|packet| (0..30).map(move |slot| packet[5 + 2 * slot]))
            .collect();
        assert!(ids.contains(&0x31));
        assert!(!(0x78..=0x81).any(|id| ids.contains(&id)));
    }

    #[test]
    fn init_sequences() {
        let keyboard = |logical| Identity {
            kind: PeripheralType::Keyboard,
            logical,
            physical: PhysicalLayout::Ansi,
            firmware: String::new(),
        };

        let plain = init_packets(&keyboard(LogicalLayout::Normal));
        assert_eq!(plain.len(), 1);
        assert_eq!(&plain[0][..6], &[0x00, 0x07, 0x05, 0x02, 0x00, 0x03]);

        let mk2 = init_packets(&keyboard(LogicalLayout::K70Mk2));
        assert_eq!(mk2.len(), 7);
        assert_eq!(&mk2[0][..4], &[0x00, 0x07, 0x04, 0x02]);

        let mouse = init_packets(&Identity {
            kind: PeripheralType::Mouse,
            ..keyboard(LogicalLayout::Normal)
        });
        assert_eq!(mouse.len(), 2);
        assert_eq!(&mouse[0][..4], &[0x00, 0x07, 0x04, 0x02]);
        assert_eq!(mouse[1][5], 0x01);

        let pad = init_packets(&Identity {
            kind: PeripheralType::Mousemat,
            ..keyboard(LogicalLayout::Normal)
        });
        assert_eq!(pad[1][5], 0x04);

        // Nothing that saves: only properties 0x04, 0x05 and 0x40
        for packet in mk2.iter().chain(&mouse).chain(&pad) {
            assert_eq!(packet[1], CMD_WRITE);
            assert!(matches!(packet[2], 0x04 | 0x05 | 0x40));
        }
    }

    #[test]
    fn keyboard_planes() {
        let mut colors = vec![Rgb::BLACK; 116];
        colors[0] = Rgb::new(0x11, 0x22, 0x33); // Escape, buffer index 0
        colors[115] = Rgb::new(0xAA, 0xBB, 0xCC); // Profile, buffer index 125

        let packets = keyboard_full_packets(LogicalLayout::K70Mk2, &colors);
        assert_eq!(packets.len(), 12);
        assert_eq!(&packets[0][..6], &[0x00, 0x7F, 0x01, 60, 0x00, 0x11]);
        assert_eq!(&packets[2][..4], &[0x00, 0x7F, 0x03, 24]);
        assert_eq!(packets[2][5 + 125 - 120], 0xAA);
        assert_eq!(&packets[3][..6], &[0x00, 0x07, 0x28, 0x01, 0x03, 0x01]);
        assert_eq!(packets[4][5], 0x22);
        assert_eq!(packets[6][5 + 5], 0xBB);
        assert_eq!(packets[8][5], 0x33);
        assert_eq!(&packets[11][..6], &[0x00, 0x07, 0x28, 0x03, 0x03, 0x02]);

        let platinum = keyboard_full_packets(LogicalLayout::K95Platinum, &[Rgb::WHITE; 139]);
        assert_eq!(platinum[2][3], 48);
        // Light bar LED 19 sits at buffer index 157
        assert_eq!(platinum[2][5 + 157 - 120], 0xFF);
    }

    #[test]
    fn zone_mouse_and_mousemat_packets() {
        let k55 = Identity {
            kind: PeripheralType::Keyboard,
            logical: LogicalLayout::K55,
            physical: PhysicalLayout::Ansi,
            firmware: String::new(),
        };
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];
        let packets = frame_packets(&k55, &colors);
        assert_eq!(packets.len(), 1);
        assert_eq!(
            &packets[0][..14],
            &[0x00, 0x07, 0x25, 0x00, 0x00, 1, 2, 3, 4, 5, 6, 7, 8, 9]
        );

        let mouse = mouse_packet(&[Rgb::new(0x10, 0x20, 0x30); 15]);
        assert_eq!(
            &mouse[..9],
            &[0x00, 0x07, 0x22, 15, 0x00, 0, 0x10, 0x20, 0x30]
        );
        assert_eq!(&mouse[61..65], &[14, 0x10, 0x20, 0x30]);

        let mut stand_colors = vec![Rgb::BLACK; 9];
        stand_colors[8] = Rgb::new(0xFF, 0, 0); // logo
        stand_colors[4] = Rgb::new(0, 0xFF, 0); // fifth strip LED
        let stand = Identity {
            kind: PeripheralType::HeadsetStand,
            ..k55
        };
        let packet = &frame_packets(&stand, &stand_colors)[0];
        assert_eq!(packet[3], 9);
        assert_eq!(&packet[5 + 4 * 3..5 + 5 * 3], &[0xFF, 0, 0]);
        assert_eq!(&packet[5 + 5 * 3..5 + 6 * 3], &[0, 0xFF, 0]);
    }

    #[test]
    fn k55_pro_xt_packets() {
        let init = k55_pro_xt_init_packets();
        assert_eq!(init.len(), 3);
        assert!(init.iter().all(|packet| packet.len() == 65));
        assert_eq!(&init[0][..6], &[0x00, 0x08, 0x01, 0x03, 0x00, 0x02]);

        let mut colors = vec![Rgb::BLACK; 111];
        colors[0] = Rgb::new(0x12, 0x34, 0x56); // G1, bank index 127
        let frame = k55_pro_xt_frame_packets(&colors);
        assert_eq!(frame.len(), 7);
        assert!(frame.iter().all(|packet| packet.len() == 65));
        assert_eq!(&frame[0][..6], &[0x00, 0x08, 0x06, 0x00, 0x9B, 0x01]);
        assert!(frame[1..].iter().all(|packet| packet[2] == 0x07));

        // Flatten the payloads back into the bank
        let mut bank = frame[0][12..].to_vec();
        for packet in &frame[1..] {
            bank.extend_from_slice(&packet[4..]);
        }
        assert_eq!(bank.len(), 419);
        assert_eq!(bank[127], 0x12);
        assert_eq!(bank[137 + 127], 0x34);
        assert_eq!(bank[274 + 127], 0x56);
        assert!(bank[411..].iter().all(|&b| b == 0));
    }

    #[test]
    fn k65_mini_packets() {
        let init = k65_mini_init_packets();
        assert!(init.iter().all(|packet| packet.len() == 1025));
        assert_eq!(&init[2][..5], &[0x00, 0x08, 0x0D, 0x01, 0x22]);

        let mut colors = vec![Rgb::BLACK; 64];
        colors[0] = Rgb::new(1, 2, 3); // Escape, position 41
        let packet = k65_mini_frame_packet(&colors);
        assert_eq!(packet.len(), 1025);
        assert_eq!(
            &packet[..9],
            &[0x00, 0x08, 0x06, 0x01, 0x73, 0x01, 0x00, 0x00, 0x12]
        );
        assert_eq!(&packet[0x0A + 41 * 3..0x0A + 42 * 3], &[1, 2, 3]);

        let positions: HashSet<u8> = tables::K65_MINI_LEDS.iter().map(|(p, _)| *p).collect();
        assert_eq!(positions.len(), 64);
    }

    #[test]
    fn tables_are_consistent() {
        for keys in [
            &tables::KEYS_NORMAL[..],
            &tables::KEYS_K70_MK2,
            &tables::KEYS_K95_PLATINUM,
            &tables::KEYS_K95,
        ] {
            let unique: HashSet<u8> = keys.iter().copied().collect();
            assert_eq!(unique.len(), keys.len());
            assert!(keys.iter().all(|&key| key < 168));
        }

        let unique: HashSet<u8> = tables::K55_PRO_XT_KEYS.iter().copied().collect();
        assert_eq!(unique.len(), 111);
        assert!(tables::K55_PRO_XT_KEYS
            .iter()
            .all(|&key| usize::from(key) < 137));
        assert_eq!(tables::NAMES_NORMAL[0], "Key: Escape");
        assert_eq!(tables::K55_PRO_XT_NAMES[0], "Key: G1");
        assert_eq!(tables::K65_MINI_LEDS[0], (41, "Key: Escape"));
    }

    fn cue_info(identity: &Identity, name: &str) -> DeviceInfo {
        DeviceInfo {
            id: "hid:1b1c:1b49:serial".to_string(),
            name: name.to_string(),
            vendor: VENDOR.to_string(),
            kind: cue_kind(identity.kind),
            location: String::new(),
            driver: DRIVER_CUE.to_string(),
            zones: cue_zones(identity),
        }
    }

    #[test]
    fn led_names_cover_every_led() {
        let identity = |kind, logical| Identity {
            kind,
            logical,
            physical: PhysicalLayout::Ansi,
            firmware: String::new(),
        };

        for (kind, logical) in [
            (PeripheralType::Keyboard, LogicalLayout::Normal),
            (PeripheralType::Keyboard, LogicalLayout::K68),
            (PeripheralType::Keyboard, LogicalLayout::K70Mk2),
            (PeripheralType::Keyboard, LogicalLayout::K70LuxRgb),
            (PeripheralType::Keyboard, LogicalLayout::K95),
            (PeripheralType::Keyboard, LogicalLayout::K95Platinum),
            (PeripheralType::Keyboard, LogicalLayout::K55),
            (PeripheralType::Mouse, LogicalLayout::Normal),
            (PeripheralType::Mousemat, LogicalLayout::Normal),
            (PeripheralType::HeadsetStand, LogicalLayout::Normal),
        ] {
            let identity = identity(kind, logical);
            let info = cue_info(&identity, "Corsair Sabre RGB");
            let names = led_names(&info).unwrap();
            assert_eq!(names.len(), info.led_count(), "{kind:?} {logical:?}");
        }

        let mouse = mouse_led_names("Corsair Sabre RGB");
        assert_eq!(mouse[0], "Mouse LED 1");
        assert_eq!(mouse[1], "Underglow");
        assert_eq!(mouse_led_names("Corsair M65 RGB Elite")[2], "Logo");

        for model in [Model::K55ProXt, Model::K65Mini] {
            let info = keyboard_info(model, &node(0x1BA1, Some(1), 0xFF42));
            assert_eq!(led_names(&info).unwrap().len(), info.led_count());
        }
    }

    #[test]
    fn cue_device_initialises_once() {
        let (io, written) = FakeNode::new();
        let identity = Identity {
            kind: PeripheralType::Mouse,
            logical: LogicalLayout::Normal,
            physical: PhysicalLayout::Ansi,
            firmware: "1.0".to_string(),
        };
        let mut device = CueDevice {
            info: cue_info(&identity, "Corsair M65 RGB Elite"),
            io,
            identity,
            initialized: false,
        };

        assert!(device.set_colors(&[Rgb::WHITE; 3]).is_err());
        device.set_colors(&[Rgb::WHITE; 15]).unwrap();
        device.set_colors(&[Rgb::BLACK; 15]).unwrap();

        let written = written.lock().unwrap();
        assert_eq!(written.len(), 4);
        assert_eq!(written[0][2], PROP_SPECIAL_FUNCTION);
        assert_eq!(written[1][2], PROP_LIGHTING_CONTROL);
        assert_eq!(written[2][2], PROP_SUBMIT_MOUSE_COLOR);
        assert_eq!(written[3][6], 0x00);
    }

    #[test]
    fn keepalive_device_repeats_the_last_frame() {
        let (io, written) = FakeNode::new();
        let info = keyboard_info(Model::K65Mini, &node(0x1BAF, Some(1), 0xFFC2));
        let mut device = KeepaliveDevice::new(info, Model::K65Mini, io);
        device.keepalive_after = Duration::ZERO;

        device.set_colors(&[Rgb::WHITE; 64]).unwrap();
        assert_eq!(written.lock().unwrap().len(), 4);

        // The thread checks every 3 s; wait for one repetition
        let deadline = Instant::now() + Duration::from_secs(10);
        while written.lock().unwrap().len() < 5 && Instant::now() < deadline {
            thread::sleep(Duration::from_millis(50));
        }

        drop(device);
        let written = written.lock().unwrap();
        assert!(written.len() >= 5);
        assert_eq!(written[4], written[3]);
        assert_eq!(written[3][2], 0x06);
    }

    #[test]
    fn imports_openrgb_controllers() {
        let nodes = vec![node(0x1B49, Some(1), 0xFFC2)];
        let controller = OpenRgbController {
            name: "Corsair K70 RGB MK.2".to_string(),
            vendor: "Corsair".to_string(),
            description: DESCRIPTION_CUE.to_string(),
            location: "HID: /dev/hidraw3".to_string(),
            colors: vec![Rgb::new(1, 2, 3); 116],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes, DESCRIPTION_CUE, |node| {
            cue_registration(node).is_some()
        })
        .unwrap();
        assert_eq!(config.id, nodes[0].stable_id());
        assert_eq!(config.colors.len(), 116);

        assert!(import_with(&controller, &nodes, DESCRIPTION_K65_MINI, is_k65_mini).is_none());

        let elsewhere = OpenRgbController {
            location: "HID: /dev/hidraw9".to_string(),
            ..controller
        };
        assert!(import_with(&elsewhere, &nodes, DESCRIPTION_CUE, |node| {
            cue_registration(node).is_some()
        })
        .is_none());
    }
}
