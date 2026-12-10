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
//! # Lighting modes ([`Device::modes`], [`Device::zone_modes`])
//!
//! OpenRGB's mode list: Direct, Static, Breathing, Flashing, Color Cycle,
//! Double Flash, Wave, Random, Wave 1, Wave 2, Wave 3 and Wave 4, culled
//! by the effect bits of the board layout id (`layout_id & 0x1FF`, see
//! `Init_Controller()`); Direct and Static always stay. Wave and Wave 1-4
//! need the entire device. Every zone offers the device modes without the
//! entire-device ones (OpenRGB `zones[i].modes`). The firmware does not
//! store modes by itself; OpenRGB's `MODE_FLAG_MANUAL_SAVE` belongs to its
//! "save to device", which is not ported.
//!
//! Before the first mode the controller is set up like the first
//! `set_colors` (steps 1-4, then `CC 34` and `CC 32` as in steps 5-6);
//! later only a changed length class is sent. Then, like OpenRGB
//! `DeviceUpdateLEDs()` for the device mode:
//!
//! - Direct: the `set_colors` sequence above; the mode's brightness goes
//!   into the static effect packets of the fixed zones (255 by default,
//!   as in `set_colors`).
//! - Wave, Wave 1-4: `CC 32` with the bits of all ARGB outputs cleared
//!   (built-in effects on), a static black effect for every slot (`CC 20
//!   <zone mask 0x7FF on IT5711, else 0xFF>`), `CC 28 <that mask>`, the
//!   effect in slot 2 (`CC 22 04 ...`) and `CC 28 04`.
//! - every other mode: after an entire-device mode first slot 2 back to
//!   static black (`CC 22`, `CC 28 04`); then per fixed zone the effect
//!   packet of its slot, per ARGB zone with LEDs its `CC 32` bit cleared
//!   and the effect packet of its zone index; finally `CC 28 <mask>`.
//!
//! Colours end effects. In this process [`Device::set_colors`] sends `CC
//! 32` again whenever a mode or zone mode turned an ARGB output's built-in
//! effects on (the cached mask differs), takes slot 2 back to static black
//! (`CC 22`, `CC 28 04`) while the entire-device flag is set, overwrites
//! every fixed zone's slot with a static effect and sends the ARGB colours:
//! OpenRGB's `DeviceUpdateLEDs()` after switching back to Direct. Its
//! traffic after a mode equals a fresh instance's first `set_colors` minus
//! steps 1-4 (and minus `CC 32` when the mode left the mask unchanged). An
//! effect left running by an earlier process (another `bootrgb` command,
//! the boot service) is ended by the first write of the new process:
//! `ResetController()` (step 3) clears every slot, slot 2 included, and
//! `CC 32` turns the built-in effects of every ARGB output off. The ARGB
//! effect slots a mode used in this process keep their effect behind the
//! disabled built-in effects, as in OpenRGB. Mode colours default to black
//! as in OpenRGB; the driver sends whatever colour the settings carry and
//! does not rely on that default.
//!
//! Effect packets (`SetLEDEffect`) carry the type at byte 11, brightness
//! at 12, the colour (mode colour, or black) as B G R at 14-16, the
//! periods (u16) at 22-29 and the parameters at 30-33, computed from the
//! speed as OpenRGB does. A zone mode (`DeviceUpdateZoneLEDs()`) sends the
//! same for one zone; an ARGB zone in Direct gets its `CC 32` bit set and
//! its colour packets without `CC 28`, like OpenRGB. Zone modes are
//! refused while an entire-device mode runs.
//!
//! Never sent: `CC 33` (calibration write, followed by a flash save in
//! OpenRGB), `CC 47 01` and `CC 47` outside the Gen2 scan (persistent
//! lighting) and `CC 5E` (save to flash): OpenRGB's `DeviceSaveMode()` and
//! its "persist lighting on exit" setting are not ported.
//!
//! Not ported: the calibration override setting.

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
use crate::mode::{ColorMode, ModeFlags, ModeInfo, ModeSettings};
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
const BRIGHTNESS_MAX: u8 = 255;

/// `EffectType`: the effect numbers of `SetLEDEffect`.
const EFFECT_STATIC: u8 = 1;
const EFFECT_PULSE: u8 = 2;
const EFFECT_BLINKING: u8 = 3;
const EFFECT_COLORCYCLE: u8 = 4;
const EFFECT_WAVE: u8 = 6;
const EFFECT_RANDOM: u8 = 8;
const EFFECT_WAVE1: u8 = 9;
const EFFECT_WAVE2: u8 = 10;
const EFFECT_WAVE3: u8 = 11;
const EFFECT_WAVE4: u8 = 12;
const EFFECT_DFLASH: u8 = 15;

/// The value of OpenRGB's "Direct" mode.
const MODE_DIRECT: u32 = 0xFFFF;
/// `RGBFUSION2_SPEED_MIN` (slowest), `_MAX` (fastest) and `_MID`.
const SPEED_SLOWEST: u32 = 9;
const SPEED_FASTEST: u32 = 0;
const SPEED_NORMAL: u32 = 4;
/// `RGBFUSION2_BRIGHTNESS_MIN` / `_MAX`.
const MODE_BRIGHTNESS_MIN: u32 = 0;
const MODE_BRIGHTNESS_MAX: u32 = 255;
/// OpenRGB caps Breathing at 100 "due to controller quirks".
const BREATHING_BRIGHTNESS_MAX: u32 = 100;

/// `GB_EFF_*`: the effect bits of a layout id (`GB_EFF_CORE_MASK`).
const GB_EFF_BREATH: u32 = 0x001;
const GB_EFF_CYCLE: u32 = 0x004;
const GB_EFF_FLASH: u32 = 0x008;
const GB_EFF_RANDOM: u32 = 0x010;
const GB_EFF_WAVE: u32 = 0x020;
const GB_EFF_DFLASH: u32 = 0x040;
const GB_EFF_WAVE1: u32 = 0x080;
const GB_EFF_WAVE2: u32 = 0x100;
const GB_EFF_CORE_MASK: u32 = 0x1FF;

/// The effect slot entire-device modes run in.
const ENTIRE_DEVICE_SLOT: u8 = 2;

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

/// The arguments of OpenRGB `SetLEDEffect(led, mode, speed, brightness,
/// random, color)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Effect {
    kind: u8,
    speed: u32,
    brightness: u8,
    random: bool,
    color: Rgb,
}

impl Effect {
    /// `EFFECT_STATIC` without timing, as Direct and the resets use it.
    fn fixed(color: Rgb, brightness: u8) -> Effect {
        Effect {
            kind: EFFECT_STATIC,
            speed: 0,
            brightness,
            random: false,
            color,
        }
    }

    /// What OpenRGB passes for an effect mode: the mode's value, speed
    /// and brightness, random when that colour mode is chosen, and the
    /// first mode colour for mode-specific colours, black otherwise.
    fn from_mode(mode: &ModeInfo, settings: &ModeSettings) -> Effect {
        let color = match settings.color_mode {
            ColorMode::ModeSpecific => settings.colors.first().copied().unwrap_or(Rgb::BLACK),
            _ => Rgb::BLACK,
        };

        Effect {
            kind: mode.value as u8,
            speed: settings.speed,
            brightness: settings.brightness.min(255) as u8,
            random: settings.color_mode == ColorMode::Random,
            color,
        }
    }
}

/// `PktEffect::Init` + `SetLEDEffect(led, ...)`; `led` `None` is OpenRGB's
/// -1 (every slot), which the GC-USB card always uses. Returns the packet
/// and its zone bits for the apply mask.
fn effect_packet(led: Option<u8>, pid: u16, effect: &Effect) -> ([u8; PACKET_SIZE], u32) {
    let led = if pid == PID_GC_USB { None } else { led };
    let (header, zone0) = match led {
        None if pid == PID_IT5711 => (0x20, 0x07FF),
        None => (0x20, 0xFF),
        Some(led) if led < 8 => (0x20 + led, 1u32 << led),
        Some(led) if led < 11 => (0x90 + (led - 8), 1u32 << led),
        Some(_) => (0, 0),
    };

    let mut periods = [0u16; 4];
    let mut params = [u8::from(effect.random) * 7, 0, 0, 0];
    let mut kind = effect.kind;
    // C arithmetic on `unsigned int`, stored in uint16_t fields
    let speed = effect.speed;

    match effect.kind {
        EFFECT_PULSE => {
            let period = if speed <= 6 {
                400 + speed * 100
            } else {
                1000 + (speed - 6) * 200
            } as u16;
            periods[..3].copy_from_slice(&[period, period, 200]);
        }
        EFFECT_BLINKING | EFFECT_DFLASH => {
            if effect.kind == EFFECT_DFLASH {
                kind = EFFECT_BLINKING;
                params[1] = 1;
                params[2] = 2;
            }
            periods[..3].copy_from_slice(&[100, 100, (speed * 200 + 700) as u16]);
        }
        EFFECT_COLORCYCLE => {
            let extra = if speed > 8 { 1300 * (speed - 8) } else { 0 };
            let period = (speed * 100 + 300 + extra) as u16;
            periods[..2].copy_from_slice(&[period, period.wrapping_sub(200)]);
            params[0] = 7;
        }
        EFFECT_WAVE => {
            let step = speed + 1;
            periods[0] = ((step * step + step + 10) * 5 / 2) as u16;
            params[0] = 7;
            params[1] = 1;
        }
        EFFECT_RANDOM => {
            periods[0] = 100;
            params[0] = 1;
            params[1] = 5;
        }
        EFFECT_WAVE1 => periods = [1200, 100, 360, 1200],
        EFFECT_WAVE2 | EFFECT_WAVE4 => {
            periods[0] = 200;
            params[0] = 7;
        }
        EFFECT_WAVE3 => periods = [840, 20, 200, 840],
        _ => {}
    }

    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = header;
    packet[2..6].copy_from_slice(&zone0.to_le_bytes());
    packet[11] = kind;
    packet[12] = effect.brightness;
    // color0 = RGBToBGRColor(color), a little-endian 0x00RRGGBB
    packet[14] = effect.color.b;
    packet[15] = effect.color.g;
    packet[16] = effect.color.r;
    for (i, period) in periods.iter().enumerate() {
        packet[22 + 2 * i..24 + 2 * i].copy_from_slice(&period.to_le_bytes());
    }
    packet[30..34].copy_from_slice(&params);
    (packet, zone0)
}

/// OpenRGB's mode list in constructor order, culled by the effect bits of
/// the layout id like `Init_Controller()`.
fn device_modes(layout_id: u32) -> Vec<ModeInfo> {
    let speed = |mode: ModeInfo| mode.with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL);
    let brightness =
        |mode: ModeInfo| mode.with_brightness(MODE_BRIGHTNESS_MIN, MODE_BRIGHTNESS_MAX, 255);
    let one_color = |mode: ModeInfo| mode.with_mode_colors(1, 1, &[Rgb::BLACK]);
    let entire = |mode: ModeInfo| mode.with_flags(ModeFlags::REQUIRES_ENTIRE_DEVICE);

    let all = [
        (
            0,
            brightness(ModeInfo::new("Direct", MODE_DIRECT)).with_per_led_colors(),
        ),
        (
            0,
            one_color(brightness(ModeInfo::new("Static", EFFECT_STATIC.into()))),
        ),
        (
            GB_EFF_BREATH,
            one_color(speed(
                ModeInfo::new("Breathing", EFFECT_PULSE.into()).with_brightness(
                    MODE_BRIGHTNESS_MIN,
                    BREATHING_BRIGHTNESS_MAX,
                    BREATHING_BRIGHTNESS_MAX,
                ),
            ))
            .with_random_colors(),
        ),
        (
            GB_EFF_FLASH,
            one_color(speed(brightness(ModeInfo::new(
                "Flashing",
                EFFECT_BLINKING.into(),
            ))))
            .with_random_colors(),
        ),
        (
            GB_EFF_CYCLE,
            speed(brightness(ModeInfo::new(
                "Color Cycle",
                EFFECT_COLORCYCLE.into(),
            ))),
        ),
        (
            GB_EFF_DFLASH,
            one_color(speed(brightness(ModeInfo::new(
                "Double Flash",
                EFFECT_DFLASH.into(),
            ))))
            .with_random_colors(),
        ),
        (
            GB_EFF_WAVE,
            entire(speed(brightness(ModeInfo::new("Wave", EFFECT_WAVE.into())))),
        ),
        (
            GB_EFF_RANDOM,
            brightness(ModeInfo::new("Random", EFFECT_RANDOM.into())),
        ),
        (
            GB_EFF_WAVE1,
            entire(brightness(ModeInfo::new("Wave 1", EFFECT_WAVE1.into()))),
        ),
        (
            GB_EFF_WAVE2,
            entire(brightness(ModeInfo::new("Wave 2", EFFECT_WAVE2.into()))),
        ),
        // OpenRGB maps Wave 3 to GB_EFF_WAVE1 and Wave 4 to GB_EFF_WAVE2
        (
            GB_EFF_WAVE1,
            entire(brightness(ModeInfo::new("Wave 3", EFFECT_WAVE3.into()))),
        ),
        (
            GB_EFF_WAVE2,
            entire(brightness(ModeInfo::new("Wave 4", EFFECT_WAVE4.into()))),
        ),
    ];
    let effects = layout_id & GB_EFF_CORE_MASK;

    all.into_iter()
        .filter(|(bit, _)| *bit == 0 || effects & bit != 0)
        .map(|(_, mode)| mode)
        .collect()
}

/// OpenRGB `zones[i].modes`: the device modes without the entire-device
/// ones, the same for every zone.
fn zone_mode_list(layout_id: u32) -> Vec<ModeInfo> {
    device_modes(layout_id)
        .into_iter()
        .filter(|mode| !mode.requires_entire_device())
        .collect()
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
    /// An entire-device mode runs (or may run, after a failed write) in
    /// slot 2 (OpenRGB `entire_device_effect_active`). Only this process's
    /// own modes need it: one left running by an earlier process is cleared
    /// by the `ResetController()` of [`Controller::initialize`] (`CC 22 00
    /// 00` and the apply `CC 28 FF ..`) before this process's first write.
    entire_device_effect: bool,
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
            entire_device_effect: false,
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
        self.set_builtin_effect(slot, false)
    }

    /// `SetStripBuiltinEffectState(hdr, enable)`: `CC 32` with the mask of
    /// outputs whose built-in effects are off, only when it changes.
    fn set_builtin_effect(&mut self, slot: Option<usize>, enable: bool) -> io::Result<()> {
        let bits = match slot {
            Some(slot) => ARGB_EFFECT_BITS[slot],
            None => all_argb_effect_bits(self.pid),
        };
        let base = self.effect_disabled.unwrap_or(0);
        let mask = if enable { base & !bits } else { base | bits };

        if self.effect_disabled == Some(mask) {
            return Ok(());
        }

        self.effect_disabled = Some(mask);
        let result = self.send_cc(CMD_BUILTIN_EFFECT_DISABLE, mask, 0);
        self.transport.pause(Duration::from_millis(50));
        result
    }

    /// `SetLEDEffect(led, ...)`: sends the effect packet and adds its zone
    /// bits to `mask` (replaces it for `led` -1, as OpenRGB does).
    fn send_effect(&mut self, led: Option<u8>, effect: &Effect, mask: &mut u32) -> io::Result<()> {
        let (packet, zone0) = effect_packet(led, self.pid, effect);

        if led.is_none() || self.pid == PID_GC_USB {
            *mask = zone0;
        } else {
            *mask |= zone0;
        }

        self.transport.send_feature(&packet)
    }

    /// `ApplyEffect()`: `CC 28` with the collected zone mask.
    fn apply_effect(&mut self, mask: u32) -> io::Result<()> {
        self.transport.send_feature(&apply_packet(mask))
    }

    /// The controller set-up OpenRGB's constructor and `SetupZones()` do
    /// before any mode: steps 1-4 once, the length classes (only when they
    /// change) and, if never sent, built-in effects off on every output.
    fn prepare(&mut self, zones: &[ZoneDef], sizes: &[usize]) -> io::Result<()> {
        if !self.initialized {
            self.initialize();
        }

        self.set_led_count(header_counts(zones, sizes))?;

        if self.effect_disabled.is_none() {
            self.disable_builtin_effect(None)?;
        }

        Ok(())
    }

    /// The start of `DeviceUpdateLEDs()` outside entire-device modes: slot
    /// 2 back to static black after an entire-device mode.
    fn end_entire_device_effect(&mut self) -> io::Result<()> {
        if !self.entire_device_effect {
            return Ok(());
        }

        let mut mask = 0;
        self.send_effect(
            Some(ENTIRE_DEVICE_SLOT),
            &Effect::fixed(Rgb::BLACK, BRIGHTNESS_MAX),
            &mut mask,
        )?;
        self.apply_effect(mask)?;
        self.entire_device_effect = false;
        Ok(())
    }

    /// OpenRGB `SetupZones()` hardware part followed by
    /// `DeviceUpdateLEDs()` in Direct mode; `brightness` is Direct's
    /// (255 for `set_colors`).
    fn show(
        &mut self,
        zones: &[ZoneDef],
        sizes: &[usize],
        colors: &[Rgb],
        brightness: u8,
    ) -> io::Result<()> {
        if !self.initialized {
            self.initialize();
        }

        self.set_led_count(header_counts(zones, sizes))?;
        self.disable_builtin_effect(None)?;
        self.end_entire_device_effect()?;

        let mut zone_mask = 0u32;
        let mut offset = 0usize;

        for (zone, &size) in zones.iter().zip(sizes) {
            let zone_colors = &colors[offset..offset + size];
            offset += size;

            if zone.is_single() {
                for &color in zone_colors {
                    let effect = Effect::fixed(color, brightness);
                    self.send_effect(Some(zone.idx), &effect, &mut zone_mask)?;
                }
            } else if size > 0 {
                let slot = argb_slot(zone.idx);
                self.disable_builtin_effect(Some(slot))?;
                for packet in strip_packets(slot, zone_colors, self.calibration[slot]) {
                    self.transport.send_feature(&packet)?;
                }
            }
        }

        self.apply_effect(zone_mask)
    }

    /// `DeviceUpdateLEDs()` for an entire-device mode (Wave, Wave 1-4).
    fn show_entire_device_mode(
        &mut self,
        zones: &[ZoneDef],
        sizes: &[usize],
        effect: &Effect,
    ) -> io::Result<()> {
        self.prepare(zones, sizes)?;
        self.set_builtin_effect(None, true)?;

        let mut mask = 0;
        self.send_effect(None, &Effect::fixed(Rgb::BLACK, BRIGHTNESS_MAX), &mut mask)?;
        self.apply_effect(mask)?;
        // Recorded before the effect is sent, as OpenRGB (which ignores
        // write errors) always records it: should a write below fail, the
        // next colours still take slot 2 back to static black.
        self.entire_device_effect = true;
        let mut mask = 0;
        self.send_effect(Some(ENTIRE_DEVICE_SLOT), effect, &mut mask)?;
        self.apply_effect(mask)
    }

    /// `DeviceUpdateLEDs()` for an effect mode on every zone.
    fn show_mode(&mut self, zones: &[ZoneDef], sizes: &[usize], effect: &Effect) -> io::Result<()> {
        self.prepare(zones, sizes)?;
        self.end_entire_device_effect()?;

        let mut mask = 0u32;

        for (zone, &size) in zones.iter().zip(sizes) {
            if zone.is_single() {
                for _ in 0..size {
                    self.send_effect(Some(zone.idx), effect, &mut mask)?;
                }
            } else if size > 0 {
                self.set_builtin_effect(Some(argb_slot(zone.idx)), true)?;
                self.send_effect(Some(zone.idx), effect, &mut mask)?;
            }
        }

        self.apply_effect(mask)
    }

    /// `DeviceUpdateZoneLEDs(zone)`: `effect` on zone `index`, or the
    /// zone's own colours (`colors`) with Direct's `brightness` when
    /// `effect` is `None`.
    fn show_zone_mode(
        &mut self,
        zones: &[ZoneDef],
        sizes: &[usize],
        index: usize,
        effect: Option<&Effect>,
        colors: &[Rgb],
        brightness: u8,
    ) -> io::Result<()> {
        self.prepare(zones, sizes)?;

        let zone = zones[index];
        let size = sizes[index];
        let mut mask = 0u32;

        if zone.is_single() {
            for led in 0..size {
                let direct =
                    Effect::fixed(colors.get(led).copied().unwrap_or(Rgb::BLACK), brightness);
                self.send_effect(Some(zone.idx), effect.unwrap_or(&direct), &mut mask)?;
            }
            return self.apply_effect(mask);
        }

        if size == 0 {
            return Ok(());
        }

        let slot = argb_slot(zone.idx);

        match effect {
            None => {
                self.disable_builtin_effect(Some(slot))?;
                for packet in strip_packets(slot, &colors[..size], self.calibration[slot]) {
                    self.transport.send_feature(&packet)?;
                }
                Ok(())
            }
            Some(effect) => {
                self.set_builtin_effect(Some(slot), true)?;
                self.send_effect(Some(zone.idx), effect, &mut mask)?;
                self.apply_effect(mask)
            }
        }
    }
}

/// The LED count of each of the six ARGB outputs (`SetupZones()` d1-d6).
fn header_counts(zones: &[ZoneDef], sizes: &[usize]) -> [usize; 6] {
    let mut counts = [0usize; 6];
    for (zone, &size) in zones.iter().zip(sizes) {
        if !zone.is_single() {
            counts[argb_slot(zone.idx)] = size;
        }
    }
    counts
}

/// A detected RGB Fusion 2 USB controller.
struct Fusion2Device<T: Transport> {
    info: DeviceInfo,
    zones: Vec<ZoneDef>,
    /// The board layout id; its low bits say which effects exist.
    layout_id: u32,
    controller: Controller<T>,
}

impl<T: Transport> Fusion2Device<T> {
    fn zone_sizes(&self) -> Vec<usize> {
        self.info.zones.iter().map(|zone| zone.led_count).collect()
    }

    fn check_color_count(&self, colors: &[Rgb], expected: usize) -> Result<(), Error> {
        if colors.len() != expected {
            return Err(Error::config(format!(
                "{}: expected {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }
        Ok(())
    }

    fn write_error(&self, what: &str, err: io::Error) -> Error {
        Error::io(format!("{what} of {}", self.info.name), err)
    }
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
            .show(&self.zones, &sizes, colors, BRIGHTNESS_MAX)
            .map_err(|err| Error::io(format!("writing the colours of {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        device_modes(self.layout_id)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let Some(mode) = self.modes().into_iter().nth(index) else {
            return Err(Error::NotFound(format!(
                "{}: no mode {index}",
                self.info.name
            )));
        };
        let sizes = self.zone_sizes();

        let result = if mode.value == MODE_DIRECT {
            self.check_color_count(colors, self.info.led_count())?;
            let brightness = settings.brightness.min(255) as u8;
            self.controller
                .show(&self.zones, &sizes, colors, brightness)
        } else if mode.requires_entire_device() {
            let effect = Effect::from_mode(&mode, settings);
            self.controller
                .show_entire_device_mode(&self.zones, &sizes, &effect)
        } else {
            let effect = Effect::from_mode(&mode, settings);
            self.controller.show_mode(&self.zones, &sizes, &effect)
        };

        result.map_err(|err| self.write_error(&format!("setting mode {}", mode.name), err))
    }

    fn zone_modes(&self, zone: usize) -> Vec<ModeInfo> {
        if zone < self.zones.len() {
            zone_mode_list(self.layout_id)
        } else {
            Vec::new()
        }
    }

    fn set_zone_mode(
        &mut self,
        zone: usize,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let Some(info) = self.info.zones.get(zone) else {
            return Err(Error::NotFound(format!(
                "{}: no zone {zone}",
                self.info.name
            )));
        };
        let zone_name = info.name.clone();
        let zone_leds = info.led_count;
        let Some(mode) = self.zone_modes(zone).into_iter().nth(index) else {
            return Err(Error::NotFound(format!(
                "{}: zone {zone_name} has no mode {index}",
                self.info.name
            )));
        };

        // OpenRGB redraws the entire-device mode instead
        if self.controller.entire_device_effect {
            return Err(Error::unsupported(format!(
                "{}: zone modes do not apply while a mode runs on the entire device",
                self.info.name
            )));
        }

        let sizes = self.zone_sizes();
        let brightness = settings.brightness.min(255) as u8;
        let effect = (mode.value != MODE_DIRECT).then(|| Effect::from_mode(&mode, settings));

        if effect.is_none() {
            self.check_color_count(colors, zone_leds)?;
        }

        self.controller
            .show_zone_mode(
                &self.zones,
                &sizes,
                zone,
                effect.as_ref(),
                colors,
                brightness,
            )
            .map_err(|err| {
                self.write_error(&format!("setting mode {} on {zone_name}", mode.name), err)
            })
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
            layout_id: layout.layout_id,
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
    use crate::mode::{check_modes, find_mode, ModeChoice};
    use crate::openrgb::{OpenRgbMode, OpenRgbZone};

    /// `SetLEDEffect(led, EFFECT_STATIC, 0, 255, false, color)`, the packet
    /// of a fixed zone in `set_colors`.
    fn static_effect_packet(led: u8, pid: u16, color: Rgb) -> ([u8; PACKET_SIZE], u32) {
        effect_packet(Some(led), pid, &Effect::fixed(color, BRIGHTNESS_MAX))
    }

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
        let (layout, zones) = resolve_layout("X870 AORUS ELITE WIFI7", PID_IT5711, 0, 5, 19);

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
            layout_id: layout.layout_id,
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

    fn mode_names(modes: &[ModeInfo]) -> Vec<&str> {
        modes.iter().map(|mode| mode.name.as_str()).collect()
    }

    fn mode_index(device: &Fusion2Device<MockTransport>, name: &str) -> usize {
        find_mode(&device.modes(), name).unwrap()
    }

    #[test]
    fn mode_lists_are_consistent_for_every_layout() {
        let mut masks: Vec<u32> = board_layouts()
            .iter()
            .map(|layout| layout.layout_id & GB_EFF_CORE_MASK)
            .collect();
        masks.sort_unstable();
        masks.dedup();
        assert_eq!(masks, [0x4D, 0x5F, 0x7F, 0xFF, 0x15F, 0x1DF]);

        for layout in board_layouts() {
            let modes = device_modes(layout.layout_id);
            assert!(check_modes(&modes).is_empty(), "{}", layout.name);
            let zone_modes = zone_mode_list(layout.layout_id);
            assert!(check_modes(&zone_modes).is_empty(), "{}", layout.name);
            assert!(zone_modes.iter().all(|mode| !mode.requires_entire_device()));
            assert!(modes.iter().all(|mode| !mode.saves_automatically()));
        }

        // Every mode OpenRGB knows, in constructor order
        assert_eq!(
            mode_names(&device_modes(0x1FF)),
            [
                "Direct",
                "Static",
                "Breathing",
                "Flashing",
                "Color Cycle",
                "Double Flash",
                "Wave",
                "Random",
                "Wave 1",
                "Wave 2",
                "Wave 3",
                "Wave 4"
            ]
        );
        assert!(check_modes(&device_modes(0x1FF)).is_empty());
        assert!(check_modes(&zone_mode_list(0x1FF)).is_empty());
        // Generic layouts (0x5F): no waves
        assert_eq!(
            mode_names(&device_modes(0x0000_005F)),
            [
                "Direct",
                "Static",
                "Breathing",
                "Flashing",
                "Color Cycle",
                "Double Flash",
                "Random"
            ]
        );
        assert_eq!(
            mode_names(&device_modes(0x0000_004D)),
            [
                "Direct",
                "Static",
                "Breathing",
                "Flashing",
                "Color Cycle",
                "Double Flash"
            ]
        );
    }

    #[test]
    fn x870_modes_like_openrgb() {
        let device = x870_device(MockTransport::default());
        let modes = device.modes();

        // Layout 0x014001DF: everything but Wave (GB_EFF_WAVE)
        assert_eq!(
            mode_names(&modes),
            [
                "Direct",
                "Static",
                "Breathing",
                "Flashing",
                "Color Cycle",
                "Double Flash",
                "Random",
                "Wave 1",
                "Wave 2",
                "Wave 3",
                "Wave 4"
            ]
        );
        assert!(check_modes(&modes).is_empty());

        let direct = &modes[0];
        assert_eq!(direct.value, 0xFFFF);
        assert_eq!(
            direct.flags,
            ModeFlags::BRIGHTNESS | ModeFlags::PER_LED_COLOR
        );
        assert_eq!((direct.brightness_min, direct.brightness_max), (0, 255));
        assert_eq!(direct.defaults.brightness, 255);
        assert_eq!(direct.defaults.color_mode, ColorMode::PerLed);

        let breathing = &modes[2];
        assert_eq!(breathing.value, 2);
        assert_eq!(
            breathing.flags,
            ModeFlags::BRIGHTNESS
                | ModeFlags::SPEED
                | ModeFlags::MODE_SPECIFIC_COLOR
                | ModeFlags::RANDOM_COLOR
        );
        assert_eq!(
            (breathing.brightness_max, breathing.defaults.brightness),
            (100, 100)
        );
        assert_eq!((breathing.speed_min, breathing.speed_max), (9, 0));
        assert_eq!(breathing.defaults.speed, 4);
        assert_eq!((breathing.colors_min, breathing.colors_max), (1, 1));
        assert_eq!(breathing.defaults.colors, [Rgb::BLACK]);
        assert_eq!(breathing.defaults.color_mode, ColorMode::ModeSpecific);

        let cycle = &modes[4];
        assert_eq!(cycle.flags, ModeFlags::BRIGHTNESS | ModeFlags::SPEED);
        assert_eq!(cycle.defaults.color_mode, ColorMode::None);
        assert_eq!(modes[6].flags, ModeFlags::BRIGHTNESS);
        assert_eq!(
            modes[7].flags,
            ModeFlags::BRIGHTNESS | ModeFlags::REQUIRES_ENTIRE_DEVICE
        );
        assert_eq!(
            device_modes(0x1FF)[6].flags,
            ModeFlags::BRIGHTNESS | ModeFlags::SPEED | ModeFlags::REQUIRES_ENTIRE_DEVICE
        );

        // Zone modes: the device modes without the waves, on every zone
        for zone in 0..device.zones.len() {
            let zone_modes = device.zone_modes(zone);
            assert_eq!(
                mode_names(&zone_modes),
                [
                    "Direct",
                    "Static",
                    "Breathing",
                    "Flashing",
                    "Color Cycle",
                    "Double Flash",
                    "Random"
                ]
            );
            assert!(check_modes(&zone_modes).is_empty());
        }
        assert!(device.zone_modes(device.zones.len()).is_empty());
    }

    /// `SetLEDEffect` bytes: header, zone0, type, brightness, colour,
    /// periods and parameters.
    fn effect_bytes(
        header: u8,
        zone0: u32,
        kind: u8,
        brightness: u8,
        color: Rgb,
        periods: [u16; 4],
        params: [u8; 4],
    ) -> [u8; PACKET_SIZE] {
        let mut packet = [0u8; PACKET_SIZE];
        packet[0] = 0xCC;
        packet[1] = header;
        packet[2..6].copy_from_slice(&zone0.to_le_bytes());
        packet[11] = kind;
        packet[12] = brightness;
        packet[14..17].copy_from_slice(&[color.b, color.g, color.r]);
        for (i, period) in periods.iter().enumerate() {
            packet[22 + 2 * i..24 + 2 * i].copy_from_slice(&period.to_le_bytes());
        }
        packet[30..34].copy_from_slice(&params);
        packet
    }

    fn effect(kind: u8, speed: u32, brightness: u8, random: bool, color: Rgb) -> Effect {
        Effect {
            kind,
            speed,
            brightness,
            random,
            color,
        }
    }

    #[test]
    fn effect_packets_like_set_led_effect() {
        let red = Rgb::new(0xFF, 0x10, 0x01);
        let packet = |led, e: Effect| effect_packet(led, PID_IT5711, &e).0;

        // Breathing: 400 + speed * 100 up to speed 6, then 200 ms steps
        assert_eq!(
            packet(Some(2), effect(EFFECT_PULSE, 3, 80, false, red)),
            effect_bytes(0x22, 0x04, 2, 80, red, [700, 700, 200, 0], [0; 4])
        );
        assert_eq!(
            packet(Some(2), effect(EFFECT_PULSE, 9, 100, true, Rgb::BLACK)),
            effect_bytes(
                0x22,
                0x04,
                2,
                100,
                Rgb::BLACK,
                [1600, 1600, 200, 0],
                [7, 0, 0, 0]
            )
        );
        // Flashing and Double Flash (sent as type 3 with two repeats)
        assert_eq!(
            packet(Some(9), effect(EFFECT_BLINKING, 4, 255, false, red)),
            effect_bytes(0x91, 0x200, 3, 255, red, [100, 100, 1500, 0], [0; 4])
        );
        assert_eq!(
            packet(Some(5), effect(EFFECT_DFLASH, 0, 255, true, Rgb::BLACK)),
            effect_bytes(
                0x25,
                0x20,
                3,
                255,
                Rgb::BLACK,
                [100, 100, 700, 0],
                [7, 1, 2, 0]
            )
        );
        // Color Cycle jumps at speed 9
        assert_eq!(
            packet(
                Some(0),
                effect(EFFECT_COLORCYCLE, 9, 255, false, Rgb::BLACK)
            ),
            effect_bytes(
                0x20,
                0x01,
                4,
                255,
                Rgb::BLACK,
                [2500, 2300, 0, 0],
                [7, 0, 0, 0]
            )
        );
        assert_eq!(
            packet(
                Some(0),
                effect(EFFECT_COLORCYCLE, 4, 255, false, Rgb::BLACK)
            )[22..26],
            [0xBC, 0x02, 0xF4, 0x01] // 700, 500
        );
        // Wave: 2.5(s+1)^2 + 2.5(s+1) + 25
        assert_eq!(
            packet(Some(2), effect(EFFECT_WAVE, 4, 255, false, Rgb::BLACK)),
            effect_bytes(0x22, 0x04, 6, 255, Rgb::BLACK, [100, 0, 0, 0], [7, 1, 0, 0])
        );
        assert_eq!(
            packet(Some(4), effect(EFFECT_RANDOM, 0, 10, false, Rgb::BLACK)),
            effect_bytes(0x24, 0x10, 8, 10, Rgb::BLACK, [100, 0, 0, 0], [1, 5, 0, 0])
        );
        assert_eq!(
            packet(Some(2), effect(EFFECT_WAVE1, 0, 255, false, Rgb::BLACK))[22..30],
            [0xB0, 0x04, 100, 0, 0x68, 0x01, 0xB0, 0x04]
        );
        assert_eq!(
            packet(Some(2), effect(EFFECT_WAVE4, 0, 255, false, Rgb::BLACK)),
            effect_bytes(
                0x22,
                0x04,
                12,
                255,
                Rgb::BLACK,
                [200, 0, 0, 0],
                [7, 0, 0, 0]
            )
        );
        assert_eq!(
            packet(Some(2), effect(EFFECT_WAVE3, 0, 255, false, Rgb::BLACK))[22..30],
            [0x48, 0x03, 20, 0, 200, 0, 0x48, 0x03]
        );

        // Every slot: 0x7FF on IT5711, 0xFF elsewhere; the GC-USB card
        // always addresses every slot
        let fixed = Effect::fixed(Rgb::BLACK, 255);
        assert_eq!(effect_packet(None, PID_IT5711, &fixed).1, 0x07FF);
        assert_eq!(effect_packet(None, 0x8297, &fixed).1, 0xFF);
        let (gc, bits) = effect_packet(Some(5), PID_GC_USB, &fixed);
        assert_eq!((gc[1], bits), (0x20, 0xFF));
        assert_eq!(
            static_effect_packet(4, PID_IT5711, red).0,
            effect_bytes(0x24, 0x10, 1, 255, red, [0; 4], [0; 4])
        );
    }

    /// Initialisation on the X870 without a calibration answer.
    fn x870_init() -> Vec<[u8; PACKET_SIZE]> {
        let mut expected = vec![cc(0x61, 0, 0), cc(0x48, 0, 0)];
        expected.extend((0x20..=0x27).map(|reg| cc(reg, 0, 0)));
        expected.extend((0x90..=0x92).map(|reg| cc(reg, 0, 0)));
        expected.push(cc(0x28, 0xFF, 0x07));
        expected.push(cc(0x31, 0, 0));
        expected
    }

    #[test]
    fn x870_effect_mode_sequence() {
        let mut device = x870_device(MockTransport::default());
        device.resize_zone(0, 10).unwrap();
        device.resize_zone(1, 40).unwrap();
        let blue = Rgb::new(0, 0, 0xFF);

        // Static with its mode colour
        let static_mode = &device.modes()[1];
        let settings = static_mode.settings(&ModeChoice {
            colors: Some(vec![blue]),
            brightness: Some(200),
            ..ModeChoice::new("Static")
        });
        device.set_mode(1, &settings, &[]).unwrap();

        let mut expected = x870_init();
        expected.push(led_count_packet([0, 1, 0, 0, 0, 0]));
        expected.push(cc(0x32, 0x7B, 0)); // SetupZones: built-in effects off
        expected.push(cc(0x32, 0x7A, 0)); // ARGB_V2_1 effects on
        expected.push(effect_bytes(0x25, 0x20, 1, 200, blue, [0; 4], [0; 4]));
        expected.push(cc(0x32, 0x78, 0)); // ARGB_V2_2 effects on
        expected.push(effect_bytes(0x26, 0x40, 1, 200, blue, [0; 4], [0; 4]));
        // ARGB_V2_3 has no LEDs; Chipset Accent and LED_C
        expected.push(effect_bytes(0x22, 0x04, 1, 200, blue, [0; 4], [0; 4]));
        expected.push(effect_bytes(0x24, 0x10, 1, 200, blue, [0; 4], [0; 4]));
        expected.push(apply_packet(0x74));
        assert_eq!(device.controller.transport.sent, expected);

        // Breathing with random colours: no colour, parameter 7
        device.controller.transport.sent.clear();
        let index = mode_index(&device, "Breathing");
        let mode = &device.modes()[index];
        let settings = mode.settings(&ModeChoice {
            speed: Some(0),
            color_mode: Some(ColorMode::Random),
            ..ModeChoice::new("Breathing")
        });
        device.set_mode(index, &settings, &[]).unwrap();
        let breathe = |header, zone0| {
            effect_bytes(
                header,
                zone0,
                2,
                100,
                Rgb::BLACK,
                [400, 400, 200, 0],
                [7, 0, 0, 0],
            )
        };
        assert_eq!(
            device.controller.transport.sent,
            [
                breathe(0x25, 0x20),
                breathe(0x26, 0x40),
                breathe(0x22, 0x04),
                breathe(0x24, 0x10),
                apply_packet(0x74)
            ]
        );

        // Never a save, persistent lighting or calibration write
        assert!(!device
            .controller
            .transport
            .sent
            .iter()
            .any(|packet| [0x33, 0x47, 0x5E].contains(&packet[1])));
    }

    #[test]
    fn x870_entire_device_mode_and_back() {
        let mut device = x870_device(MockTransport::default());
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        device.set_colors(&colors).unwrap();
        device.controller.transport.sent.clear();

        let index = mode_index(&device, "Wave 1");
        let mode = &device.modes()[index];
        let settings = mode.settings(&ModeChoice {
            brightness: Some(128),
            ..ModeChoice::new("Wave 1")
        });
        device.set_mode(index, &settings, &colors).unwrap();
        assert_eq!(
            device.controller.transport.sent,
            [
                cc(0x32, 0x00, 0), // built-in effects on everywhere
                effect_bytes(0x20, 0x07FF, 1, 255, Rgb::BLACK, [0; 4], [0; 4]),
                apply_packet(0x07FF),
                effect_bytes(
                    0x22,
                    0x04,
                    9,
                    128,
                    Rgb::BLACK,
                    [1200, 100, 360, 1200],
                    [0; 4]
                ),
                apply_packet(0x04),
            ]
        );
        assert!(device.controller.entire_device_effect);

        // Zone modes do not apply while the wave runs
        device.controller.transport.sent.clear();
        let static_settings = device.zone_modes(3)[1].settings(&ModeChoice::new("Static"));
        assert!(device.set_zone_mode(3, 1, &static_settings, &[]).is_err());
        assert!(device.controller.transport.sent.is_empty());

        // Colours again: built-in effects off, slot 2 back to static
        device.set_colors(&colors).unwrap();
        assert_eq!(
            device.controller.transport.sent,
            [
                cc(0x32, 0x7B, 0),
                effect_bytes(0x22, 0x04, 1, 255, Rgb::BLACK, [0; 4], [0; 4]),
                apply_packet(0x04),
                static_effect_packet(2, PID_IT5711, colors[0]).0,
                static_effect_packet(4, PID_IT5711, colors[1]).0,
                apply_packet(0x14),
            ]
        );
        assert!(!device.controller.entire_device_effect);
    }

    #[test]
    fn direct_mode_is_set_colors_with_brightness() {
        let colors = [Rgb::new(9, 8, 7), Rgb::new(6, 5, 4)];
        let mut plain = x870_device(MockTransport::default());
        plain.set_colors(&colors).unwrap();

        let mut direct = x870_device(MockTransport::default());
        let defaults = direct.modes()[0].defaults.clone();
        direct.set_mode(0, &defaults, &colors).unwrap();
        assert_eq!(
            direct.controller.transport.sent,
            plain.controller.transport.sent
        );
        assert!(direct.set_mode(0, &defaults, &colors[..1]).is_err());

        direct.controller.transport.sent.clear();
        let dim = ModeSettings {
            brightness: 64,
            ..defaults
        };
        direct.set_mode(0, &dim, &colors).unwrap();
        let mut packet = static_effect_packet(2, PID_IT5711, colors[0]).0;
        packet[12] = 64;
        assert_eq!(direct.controller.transport.sent[0], packet);
        assert!(direct.set_mode(11, &dim, &colors).is_err());
    }

    #[test]
    fn x870_zone_modes() {
        let mut device = x870_device(MockTransport::default());
        device.resize_zone(0, 3).unwrap();
        let green = Rgb::new(0, 0xFF, 0);

        // Double Flash on ARGB_V2_1 with a mode colour
        let index = 5;
        let mode = &device.zone_modes(0)[index];
        assert_eq!(mode.name, "Double Flash");
        let settings = mode.settings(&ModeChoice {
            speed: Some(9),
            colors: Some(vec![green]),
            ..ModeChoice::new("Double Flash")
        });
        device.set_zone_mode(0, index, &settings, &[]).unwrap();
        let mut expected = x870_init();
        expected.push(cc(0x32, 0x7B, 0));
        expected.push(cc(0x32, 0x7A, 0));
        expected.push(effect_bytes(
            0x25,
            0x20,
            3,
            255,
            green,
            [100, 100, 2500, 0],
            [0, 1, 2, 0],
        ));
        expected.push(apply_packet(0x20));
        assert_eq!(device.controller.transport.sent, expected);

        // Color Cycle on the fixed LED_C
        device.controller.transport.sent.clear();
        let settings = device.zone_modes(4)[4].settings(&ModeChoice::new("Color Cycle"));
        device.set_zone_mode(4, 4, &settings, &[]).unwrap();
        assert_eq!(
            device.controller.transport.sent,
            [
                effect_bytes(
                    0x24,
                    0x10,
                    4,
                    255,
                    Rgb::BLACK,
                    [700, 500, 0, 0],
                    [7, 0, 0, 0]
                ),
                apply_packet(0x10)
            ]
        );

        // Direct on ARGB_V2_1: effects off and colours, no apply (OpenRGB)
        device.controller.transport.sent.clear();
        let strip = [Rgb::new(1, 2, 3); 3];
        let defaults = device.zone_modes(0)[0].defaults.clone();
        assert!(device.set_zone_mode(0, 0, &defaults, &strip[..2]).is_err());
        device.set_zone_mode(0, 0, &defaults, &strip).unwrap();
        let mut expected = vec![cc(0x32, 0x7B, 0)];
        expected.extend(strip_packets(0, &strip, 0x0000_0102));
        assert_eq!(device.controller.transport.sent, expected);

        // Direct on Chipset Accent: static with the zone colour
        device.controller.transport.sent.clear();
        device.set_zone_mode(3, 0, &defaults, &[green]).unwrap();
        assert_eq!(
            device.controller.transport.sent,
            [
                static_effect_packet(2, PID_IT5711, green).0,
                apply_packet(0x04)
            ]
        );

        // No such zone or mode
        assert!(device.set_zone_mode(5, 0, &defaults, &[]).is_err());
        assert!(device.set_zone_mode(0, 7, &defaults, &[]).is_err());
    }

    /// The X870 with 10 and 20 LEDs on ARGB_V2_1 and ARGB_V2_2 (length
    /// class 0, so no `CC 34`), nothing on ARGB_V2_3, and its colours.
    fn x870_with_strips() -> (Fusion2Device<MockTransport>, Vec<Rgb>) {
        let mut device = x870_device(MockTransport::default());
        device.resize_zone(0, 10).unwrap();
        device.resize_zone(1, 20).unwrap();
        let colors: Vec<Rgb> = (0..device.info().led_count() as u8)
            .map(|n| Rgb::new(n, 0x40 + n, 0x80 + n))
            .collect();
        (device, colors)
    }

    /// What a fresh X870 sends for `colors` after steps 1-4.
    fn x870_fresh_colors(colors: &[Rgb]) -> Vec<[u8; PACKET_SIZE]> {
        let (mut fresh, _) = x870_with_strips();
        fresh.set_colors(colors).unwrap();
        let sent = &fresh.controller.transport.sent;
        let init = x870_init();
        assert_eq!(sent[..init.len()], init[..]);

        let rest = sent[init.len()..].to_vec();
        assert_eq!(rest[0], cc(0x32, 0x7B, 0));
        assert_eq!(*rest.last().unwrap(), apply_packet(0x14));
        rest
    }

    /// Settings for `mode` with `color_mode` and a non-black mode colour,
    /// as the core seeds them from the configured colours.
    fn seeded_settings(mode: &ModeInfo, color_mode: ColorMode) -> ModeSettings {
        mode.settings(&ModeChoice {
            color_mode: Some(color_mode),
            colors: mode
                .has_mode_colors()
                .then(|| vec![Rgb::new(0x12, 0x34, 0x56)]),
            ..ModeChoice::new(mode.name.clone())
        })
    }

    #[test]
    fn set_colors_after_mode_ends_every_device_effect() {
        let (device, colors) = x870_with_strips();
        let fresh = x870_fresh_colors(&colors);
        let modes = device.modes();
        assert_eq!(
            mode_names(&modes),
            [
                "Direct",
                "Static",
                "Breathing",
                "Flashing",
                "Color Cycle",
                "Double Flash",
                "Random",
                "Wave 1",
                "Wave 2",
                "Wave 3",
                "Wave 4"
            ]
        );

        for (index, mode) in modes.iter().enumerate().skip(1) {
            for color_mode in mode.color_modes() {
                let (mut device, colors) = x870_with_strips();
                let settings = seeded_settings(mode, color_mode);
                device.set_mode(index, &settings, &colors).unwrap();
                assert_eq!(
                    device.controller.entire_device_effect,
                    mode.requires_entire_device()
                );
                device.controller.transport.sent.clear();

                device.set_colors(&colors).unwrap();

                // Built-in effects off again, slot 2 back to static black
                // after Wave 1-4, then the same colours as a fresh device
                let mut expected = vec![fresh[0]];
                if mode.requires_entire_device() {
                    expected.push(effect_bytes(0x22, 0x04, 1, 255, Rgb::BLACK, [0; 4], [0; 4]));
                    expected.push(apply_packet(0x04));
                }
                expected.extend_from_slice(&fresh[1..]);
                assert_eq!(
                    device.controller.transport.sent, expected,
                    "{} ({color_mode:?})",
                    mode.name
                );
                assert!(!device.controller.entire_device_effect);
                assert_eq!(device.controller.effect_disabled, Some(0x7B));
            }
        }
    }

    #[test]
    fn set_colors_after_zone_mode_ends_every_zone_effect() {
        let (device, colors) = x870_with_strips();
        let fresh = x870_fresh_colors(&colors);

        for zone in 0..device.zones.len() {
            let argb_with_leds = !device.zones[zone].is_single() && device.zone_sizes()[zone] > 0;

            for (index, mode) in device.zone_modes(zone).iter().enumerate().skip(1) {
                for color_mode in mode.color_modes() {
                    let (mut device, colors) = x870_with_strips();
                    let settings = seeded_settings(mode, color_mode);
                    device.set_zone_mode(zone, index, &settings, &[]).unwrap();
                    device.controller.transport.sent.clear();

                    device.set_colors(&colors).unwrap();

                    // `CC 32` only when the zone mode turned the built-in
                    // effects of an ARGB output on; the rest as on a fresh
                    // device, every fixed slot overwritten with its colour
                    let skip = usize::from(!argb_with_leds);
                    assert_eq!(
                        device.controller.transport.sent[..],
                        fresh[skip..],
                        "zone {zone}, {} ({color_mode:?})",
                        mode.name
                    );
                }
            }
        }
    }

    #[test]
    fn set_colors_after_zone_and_entire_device_modes_together() {
        // Zone mode on ARGB_V2_2, then Wave 2 on the entire device, then
        // colours: one CC 32, the slot 2 tear-down, the colours
        let (mut device, colors) = x870_with_strips();
        let fresh = x870_fresh_colors(&colors);
        let flashing = mode_index(&device, "Flashing");
        let settings = seeded_settings(&device.zone_modes(1)[flashing], ColorMode::ModeSpecific);
        device.set_zone_mode(1, flashing, &settings, &[]).unwrap();
        let wave = mode_index(&device, "Wave 2");
        let defaults = device.modes()[wave].defaults.clone();
        device.set_mode(wave, &defaults, &colors).unwrap();
        device.controller.transport.sent.clear();

        device.set_colors(&colors).unwrap();
        let sent = &device.controller.transport.sent;
        assert_eq!(sent[0], cc(0x32, 0x7B, 0));
        assert_eq!(sent[2], apply_packet(0x04));
        assert_eq!(sent[3..], fresh[1..]);
    }

    #[test]
    fn fresh_instance_colors_after_mode_of_an_earlier_process() {
        // An earlier process left Wave 1 in slot 2 and the built-in ARGB
        // effects on, then exited
        let (mut earlier, colors) = x870_with_strips();
        let wave = mode_index(&earlier, "Wave 1");
        let defaults = earlier.modes()[wave].defaults.clone();
        earlier.set_mode(wave, &defaults, &colors).unwrap();
        assert!(earlier.controller.entire_device_effect);
        assert_eq!(earlier.controller.effect_disabled, Some(0));

        // A new process knows nothing of it. Its first colours start with
        // ResetController(): every slot cleared (slot 2 is CC 22 00 00) and
        // applied with CC 28 FF 07, before CC 32 turns the built-in effects
        // of every ARGB output off and the colours follow
        let (mut device, colors) = x870_with_strips();
        assert!(!device.controller.entire_device_effect);
        device.set_colors(&colors).unwrap();
        let sent = &device.controller.transport.sent;
        let init = x870_init();
        assert_eq!(sent[..init.len()], init[..]);
        let position = |packet: [u8; PACKET_SIZE]| sent.iter().position(|sent| *sent == packet);
        let reset = position(cc(0x22, 0, 0)).unwrap();
        let apply = position(cc(0x28, 0xFF, 0x07)).unwrap();
        let effects_off = position(cc(0x32, 0x7B, 0)).unwrap();
        assert!(reset < apply && apply < effects_off);
        assert_eq!(sent[init.len()..], x870_fresh_colors(&colors)[..]);

        // The same for a zone mode or a mode as the new process's first write
        for first in ["Breathing", "Wave 3"] {
            let (mut device, colors) = x870_with_strips();
            let index = mode_index(&device, first);
            let defaults = device.modes()[index].defaults.clone();
            device.set_mode(index, &defaults, &colors).unwrap();
            assert_eq!(device.controller.transport.sent[..init.len()], init[..]);
        }
        let (mut device, _) = x870_with_strips();
        let defaults = device.zone_modes(3)[2].defaults.clone();
        device.set_zone_mode(3, 2, &defaults, &[]).unwrap();
        assert_eq!(device.controller.transport.sent[..init.len()], init[..]);
    }

    #[test]
    fn a_failed_entire_device_mode_is_still_torn_down() {
        /// Fails every write after the first `fail_after`.
        struct Flaky {
            inner: MockTransport,
            fail_after: usize,
        }

        impl Transport for Flaky {
            fn send_feature(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()> {
                if self.inner.sent.len() >= self.fail_after {
                    return Err(io::Error::other("gone"));
                }
                self.inner.send_feature(packet)
            }

            fn get_feature(&mut self, buffer: &mut [u8; PACKET_SIZE]) -> io::Result<usize> {
                self.inner.get_feature(buffer)
            }

            fn pause(&mut self, duration: Duration) {
                self.inner.pause(duration);
            }
        }

        let (template, colors) = x870_with_strips();
        let mut device = Fusion2Device {
            info: template.info.clone(),
            zones: template.zones.clone(),
            layout_id: template.layout_id,
            controller: Controller::new(
                Flaky {
                    inner: MockTransport::default(),
                    fail_after: usize::MAX,
                },
                PID_IT5711,
                template.controller.report.clone(),
            ),
        };
        device.set_colors(&colors).unwrap();
        let wave = mode_index(&template, "Wave 4");
        let defaults = device.modes()[wave].defaults.clone();

        // The slot 2 effect goes out, its apply fails
        let sent = device.controller.transport.inner.sent.len();
        device.controller.transport.fail_after = sent + 4;
        assert!(device.set_mode(wave, &defaults, &colors).is_err());
        assert!(device.controller.entire_device_effect);

        device.controller.transport.fail_after = usize::MAX;
        device.controller.transport.inner.sent.clear();
        device.set_colors(&colors).unwrap();
        let sent = &device.controller.transport.inner.sent;
        assert_eq!(sent[0], cc(0x32, 0x7B, 0));
        assert_eq!(
            sent[1],
            effect_bytes(0x22, 0x04, 1, 255, Rgb::BLACK, [0; 4], [0; 4])
        );
        assert_eq!(sent[2], apply_packet(0x04));
        assert!(!device.controller.entire_device_effect);
    }
}
