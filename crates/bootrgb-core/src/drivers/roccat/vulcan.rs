// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Roccat Vulcan keyboard family: Vulcan 100/120 Aimo, Vulcan TKL (Pro),
//! Vulcan Pro, Vulcan II (Mini, Max), Pyro, Magma (Mini) and the Turtle
//! Beach Vulcan II (TKL, TKL Pro), ported from OpenRGB 1.1
//! `RoccatVulcanKeyboardController` (GPL-2.0-or-later).
//!
//! Each keyboard has a control interface (feature reports: firmware info,
//! direct-mode switch, ready poll) and an LED interface (65-byte output
//! reports carrying one colour frame). OpenRGB's `DetectRoccatVulcan...`
//! finds both among the nodes with the same vendor/product id; bootrgb
//! additionally requires the same USB port path.
//!
//! Detection reads the firmware info report twice, like OpenRGB's
//! `InitDeviceInfo`. The first `set_colors` sends the direct-mode switch
//! and waits for the ready report; OpenRGB also writes the stored mode
//! report (Direct) first, which bootrgb never does (see `roccat.rs`).
//!
//! Modes (OpenRGB order): Direct (with brightness except on the Vulcan
//! 100/120 Aimo; bootrgb's Direct is `set_colors`, which does not send the
//! stored mode report, so that brightness is not applied), Static,
//! Rainbow Wave and Default, the last three `AUTOMATIC_SAVE`. An effect is
//! OpenRGB's `DeviceUpdateMode`: the stored mode report (0x0D on protocol
//! 1, 0x11 on protocol 2, with the per-LED colours for Static), on the
//! Vulcan II Mini's Static the 0x13 keepalive three times, then the ready
//! poll, the direct-mode switch turned off and the ready poll again.

use std::time::Duration;

use super::vulcan_layouts::{self, LayoutTable};
use std::thread;

use super::{
    additive_checksum, byte, io_error, wait_until_ready, Io, Registration, DRIVER_NAME, VENDOR,
};
use crate::detect::DetectContext;
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};

/// Product ids (OpenRGB `RoccatVulcanKeyboardController.h`).
pub mod pids {
    pub const VULCAN_100_AIMO: u16 = 0x307A;
    pub const VULCAN_120_AIMO: u16 = 0x3098;
    pub const VULCAN_TKL: u16 = 0x2FEE;
    pub const VULCAN_PRO: u16 = 0x30F7;
    pub const VULCAN_TKL_PRO: u16 = 0x311A;
    pub const VULCAN_II: u16 = 0x2F4E;
    pub const VULCAN_II_MINI: u16 = 0x2F09;
    pub const VULCAN_II_MAX: u16 = 0x2EE2;
    pub const PYRO: u16 = 0x314C;
    pub const MAGMA: u16 = 0x3124;
    pub const MAGMA_MINI: u16 = 0x69A0;
    pub const TB_VULCAN_II: u16 = 0x501B;
    pub const TB_VULCAN_II_TKL: u16 = 0x5023;
    pub const TB_VULCAN_II_TKL_PRO: u16 = 0x5001;
}

use pids::*;

/// Firmware layout ids (OpenRGB `ROCCAT_VULCAN_LAYOUT_*`).
pub const LAYOUT_US: u8 = 0;
pub const LAYOUT_DE: u8 = 1;
pub const LAYOUT_UK: u8 = 2;
pub const LAYOUT_FR: u8 = 3;
pub const LAYOUT_JP: u8 = 6;

/// One HID report on the LED interface: report id 0 + 64 bytes.
pub const FRAME_LEN: usize = 65;
const FRAME_DATA: usize = 64;

/// Extra zones of the Vulcan II Max after its keys, with their LED counts.
const VULCAN_II_MAX_EXTRA_ZONES: [(&str, usize); 7] = [
    ("F-Key Indicators", 15),
    ("Nav Cluster Indicators", 3),
    ("Num Lock Indicator", 1),
    ("Nav Cluster Indicators 2", 3),
    ("Caps Lock Indicator", 1),
    ("Win Key Indicator", 1),
    ("Palm Rest", 16),
];

const VULCAN_II_MINI_LED_COUNT: usize = 69;

/// Vulcan II Mini: logical LED index to frame slot.
const VULCAN_II_MINI_SLOT_MAP: [u8; VULCAN_II_MINI_LED_COUNT] = [
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, //
    18, 19, 20, 21, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, //
    34, 35, 36, 37, 38, 39, 40, 42, 43, 45, 46, 48, 49, 50, 51, //
    52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 64, 65, 66, 68, //
    70, 71, 72, 73, 74, 75, 76,
];

/// The per-model protocol parameters OpenRGB switches on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Params {
    pub ctrl_interface: u8,
    pub ctrl_page: u16,
    pub led_interface: u8,
    pub led_page: u16,
    /// Firmware info report: id and length.
    pub info_report: (u8, usize),
    /// Direct-mode switch (OpenRGB `EnableDirect(true)`).
    pub direct_switch: &'static [u8],
    /// Length of the ready report 0x04.
    pub ready_len: usize,
    /// Colour frame: logical length, column length, protocol version.
    pub frame: (usize, usize, u8),
    pub layouts: LayoutTable,
}

const SWITCH_NEW: [u8; 5] = [0x0E, 0x05, 0x01, 0x00, 0x00];
const SWITCH_OLD: [u8; 3] = [0x15, 0x00, 0x01];

impl Params {
    pub fn for_product(pid: u16) -> Params {
        let (ctrl_interface, ctrl_page, led_interface, led_page) = match pid {
            VULCAN_PRO | VULCAN_TKL_PRO | PYRO | MAGMA | MAGMA_MINI | VULCAN_II
            | VULCAN_II_MINI | VULCAN_II_MAX | TB_VULCAN_II => (1, 0xFF01, 3, 0xFF00),
            TB_VULCAN_II_TKL_PRO => (1, 0x0001, 4, 0xFF00),
            _ => (1, 0x000B, 3, 0x0001),
        };

        let new_generation = matches!(
            pid,
            PYRO | MAGMA
                | MAGMA_MINI
                | VULCAN_PRO
                | VULCAN_TKL_PRO
                | VULCAN_II
                | VULCAN_II_MINI
                | VULCAN_II_MAX
                | TB_VULCAN_II
                | TB_VULCAN_II_TKL_PRO
        );

        let ready_len = match pid {
            PYRO | MAGMA | MAGMA_MINI | VULCAN_PRO | VULCAN_TKL_PRO => 4,
            _ => 3,
        };

        let frame = match pid {
            MAGMA | MAGMA_MINI => (64, 5, 2),
            PYRO => (378, 1, 2),
            VULCAN_PRO | VULCAN_TKL_PRO => (384, 12, 2),
            VULCAN_II | TB_VULCAN_II => (396, 1, 2),
            VULCAN_II_MAX => (567, 1, 2),
            VULCAN_II_MINI => (345, 1, 2),
            TB_VULCAN_II_TKL_PRO => (320, 1, 2),
            _ => (436, 12, 1),
        };

        let layouts = match pid {
            VULCAN_TKL | VULCAN_TKL_PRO | TB_VULCAN_II_TKL => vulcan_layouts::ROCCAT_VULCAN_TKL,
            TB_VULCAN_II_TKL_PRO => vulcan_layouts::TURTLE_BEACH_VULCAN_II_TKL_PRO,
            VULCAN_PRO | PYRO => vulcan_layouts::ROCCAT_PYRO,
            VULCAN_II | TB_VULCAN_II => vulcan_layouts::ROCCAT_VULCAN_II,
            VULCAN_II_MAX => vulcan_layouts::ROCCAT_VULCAN_II_MAX,
            VULCAN_II_MINI => vulcan_layouts::ROCCAT_VULCAN_II_MINI,
            MAGMA | MAGMA_MINI => vulcan_layouts::ROCCAT_MAGMA,
            _ => vulcan_layouts::ROCCAT_VULCAN_120_AIMO,
        };

        Params {
            ctrl_interface,
            ctrl_page,
            led_interface,
            led_page,
            info_report: if new_generation { (0x09, 9) } else { (0x0F, 8) },
            direct_switch: if new_generation {
                &SWITCH_NEW
            } else {
                &SWITCH_OLD
            },
            ready_len,
            frame,
            layouts,
        }
    }
}

/// What the firmware info report says.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FirmwareInfo {
    pub version_major: u8,
    pub version_minor: u8,
    pub layout: u8,
}

/// OpenRGB `InitDeviceInfo`: version from byte 2, layout from byte 6 when
/// the first read returned at least 7 bytes (Magma: always US).
pub fn parse_firmware_info(pid: u16, first_read_len: Option<usize>, buffer: &[u8]) -> FirmwareInfo {
    let version = buffer.get(2).copied().unwrap_or(0);
    let layout = if matches!(pid, MAGMA | MAGMA_MINI) {
        LAYOUT_US
    } else if first_read_len.is_some_and(|len| len >= 7) {
        buffer.get(6).copied().unwrap_or(LAYOUT_US)
    } else {
        LAYOUT_US
    };

    FirmwareInfo {
        version_major: version / 100,
        version_minor: version % 100,
        layout,
    }
}

/// OpenRGB `IsBigEndianDirectMode` (the condition is kept as is).
pub fn big_endian_frame_length(pid: u16, firmware: &FirmwareInfo) -> bool {
    pid != VULCAN_II_MINI && firmware.version_major >= 1 && firmware.version_minor >= 16
}

/// The LED table for a reported layout. DE, UK and FR use the UK table;
/// when the model has no table for the layout, the first one is used.
pub fn layout_leds(params: &Params, reported: u8) -> &'static [(&'static str, u8)] {
    let wanted = match reported {
        LAYOUT_DE | LAYOUT_UK | LAYOUT_FR => LAYOUT_UK,
        LAYOUT_JP => LAYOUT_JP,
        _ => LAYOUT_US,
    };

    params
        .layouts
        .iter()
        .find(|(id, _)| *id == wanted)
        .or_else(|| params.layouts.first())
        .map(|(_, leds)| *leds)
        .unwrap_or(&[])
}

/// Zones in LED order: the keys, and for the Vulcan II Max its indicator
/// and palm rest zones.
pub fn zones(pid: u16, led_count: usize) -> Vec<ZoneInfo> {
    if pid == VULCAN_II_MAX {
        let extra: usize = VULCAN_II_MAX_EXTRA_ZONES.iter().map(|(_, n)| n).sum();
        let mut zones = vec![ZoneInfo::fixed("Keyboard", led_count.saturating_sub(extra))];
        zones.extend(
            VULCAN_II_MAX_EXTRA_ZONES
                .iter()
                .map(|&(name, count)| ZoneInfo::fixed(name, count)),
        );
        zones
    } else {
        vec![ZoneInfo::fixed("Keyboard", led_count)]
    }
}

/// OpenRGB `SendColors`: the colour frames for `(hardware LED id, colour)`
/// pairs. Positions outside the frames are skipped.
pub fn build_frames(pid: u16, big_endian: bool, leds: &[(u8, Rgb)]) -> Vec<[u8; FRAME_LEN]> {
    let (packet_length, column_length, protocol) = Params::for_product(pid).frame;
    let packet_count = packet_length.div_ceil(FRAME_DATA);
    let mut frames = vec![[0u8; FRAME_LEN]; packet_count];

    if protocol > 1 {
        for (i, frame) in frames.iter_mut().enumerate() {
            frame[1] = 0xA1;
            frame[2] = i as u8 + 1;
        }
    } else {
        frames[0][1] = 0xA1;
        frames[0][2] = 0x01;
    }

    let header = if packet_length > 255 { 4 } else { 3 };
    let [high, low] = (packet_length as u16).to_be_bytes();

    if header == 3 {
        frames[0][3] = low;
    } else if big_endian {
        frames[0][3] = high;
        frames[0][4] = low;
    } else {
        frames[0][3] = low;
        frames[0][4] = high;
    }

    let data_length = FRAME_DATA - header;

    // Logical position in the v2 data stream (headers repeated per frame)
    let put_v2 = |frames: &mut [[u8; FRAME_LEN]], position: usize, value: u8| {
        if let Some(frame) = frames.get_mut(position / data_length) {
            frame[position % data_length + header + 1] = value;
        }
    };

    if pid == TB_VULCAN_II_TKL_PRO {
        // Planar: all reds, then all greens, then all blues
        let hw_leds = leds
            .iter()
            .map(|&(id, _)| usize::from(id))
            .max()
            .unwrap_or(0)
            + 1;

        for &(id, color) in leds {
            let index = usize::from(id);
            put_v2(&mut frames, index, color.r);
            put_v2(&mut frames, index + hw_leds, color.g);
            put_v2(&mut frames, index + 2 * hw_leds, color.b);
        }

        return frames;
    }

    for &(id, color) in leds {
        let mut index = usize::from(id);

        if pid == VULCAN_II_MINI {
            let Some(&slot) = VULCAN_II_MINI_SLOT_MAP.get(index) else {
                continue;
            };
            index = usize::from(slot);
        }

        let column = index / column_length;
        let row = index % column_length;
        let channels = [color.r, color.g, color.b];

        if protocol == 1 {
            // One continuous stream, the header counted in the offsets
            let offset = column * 3 * column_length + row + header;

            for (k, value) in channels.into_iter().enumerate() {
                let position = offset + k * column_length;

                if let Some(frame) = frames.get_mut(position / FRAME_DATA) {
                    frame[position % FRAME_DATA + 1] = value;
                }
            }
        } else {
            let offset = column * 3 * column_length + row;

            for (k, value) in channels.into_iter().enumerate() {
                put_v2(&mut frames, offset + k * column_length, value);
            }
        }
    }

    frames
}

// ---------------------------------------------------------------------------
// Modes
// ---------------------------------------------------------------------------

/// OpenRGB `ROCCAT_VULCAN_MODE_*`.
pub const MODE_DIRECT: u32 = 0x0B;
pub const MODE_STATIC: u32 = 0x01;
pub const MODE_WAVE: u32 = 0x0A;
/// Not a firmware mode: what the keyboard shows while no software drives
/// it (OpenRGB picked 2 because 0 is refused by some keyboards).
pub const MODE_DEFAULT: u32 = 0x02;

const SPEED_MIN: u32 = 0x01;
const SPEED_MAX: u32 = 0x0B;
const SPEED_DEFAULT: u32 = 0x06;
const BRIGHTNESS_MIN: u32 = 0x01;
const BRIGHTNESS_MAX: u32 = 0x45;
const BRIGHTNESS_DEFAULT: u32 = 0x45;

/// The modes of a keyboard (OpenRGB `RGBController_RoccatVulcanKeyboard`).
pub fn modes(pid: u16) -> Vec<ModeInfo> {
    let bright = |name: &str, value: u32| {
        ModeInfo::new(name, value).with_brightness(
            BRIGHTNESS_MIN,
            BRIGHTNESS_MAX,
            BRIGHTNESS_DEFAULT,
        )
    };

    let direct = if matches!(pid, VULCAN_120_AIMO | VULCAN_100_AIMO) {
        ModeInfo::new("Direct", MODE_DIRECT)
    } else {
        bright("Direct", MODE_DIRECT)
    };

    vec![
        direct.with_per_led_colors(),
        bright("Static", MODE_STATIC)
            .with_per_led_colors()
            .with_flags(ModeFlags::AUTOMATIC_SAVE),
        bright("Rainbow Wave", MODE_WAVE)
            .with_speed(SPEED_MIN, SPEED_MAX, SPEED_DEFAULT)
            .with_flags(ModeFlags::AUTOMATIC_SAVE),
        bright("Default", MODE_DEFAULT).with_flags(ModeFlags::AUTOMATIC_SAVE),
    ]
}

/// The stored mode report: length, column length, protocol version
/// (OpenRGB `SendMode`).
fn mode_report_params(pid: u16) -> (usize, usize, u8) {
    match pid {
        PYRO => (365, 1, 2),
        MAGMA | MAGMA_MINI => (26, 5, 2),
        VULCAN_PRO | VULCAN_TKL_PRO => (371, 12, 2),
        VULCAN_II | TB_VULCAN_II => (377, 1, 2),
        VULCAN_II_MAX => (542, 1, 2),
        VULCAN_II_MINI => (332, 1, 2),
        TB_VULCAN_II_TKL_PRO => (284, 1, 2),
        _ => (443, 12, 1),
    }
}

/// OpenRGB `SendMode`: the stored mode feature report with its checksum.
/// A speed or brightness of 0 becomes the default, like in OpenRGB; `leds`
/// are `(hardware LED id, colour)` pairs (Static only).
pub fn build_mode_report(
    pid: u16,
    mode: u8,
    speed: u8,
    brightness: u8,
    leds: &[(u8, Rgb)],
) -> Vec<u8> {
    let speed = if speed == 0 {
        SPEED_DEFAULT as u8
    } else {
        speed
    };
    let brightness = if brightness == 0 {
        BRIGHTNESS_DEFAULT as u8
    } else {
        brightness
    };
    let (length, column_length, protocol) = mode_report_params(pid);
    let mut report = vec![0u8; length];

    report[0] = if protocol == 1 { 0x0D } else { 0x11 };
    let offset = if length > 255 {
        report[1..3].copy_from_slice(&(length as u16).to_le_bytes());
        3
    } else {
        report[1] = length as u8;
        2
    };

    report[offset + 1] = mode;
    report[offset + 2] = speed;

    if protocol == 1 {
        report[offset + 4] = brightness;
    } else {
        report[offset + 3] = brightness;
    }

    if pid == VULCAN_II_MINI {
        report[offset] = 0x02;
        report[offset + 4] = 0xFB;
    }

    if pid == TB_VULCAN_II_TKL_PRO {
        report[offset] = 0x03;
        report[offset + 4] = 0x0B;
        report[offset + 5] = 0x01;
    }

    // Colours start at byte 9 whatever the header length
    const COLOR_START: usize = 9;

    if pid == TB_VULCAN_II_TKL_PRO {
        let hw_leds = leds
            .iter()
            .map(|&(id, _)| usize::from(id))
            .max()
            .unwrap_or(0)
            + 1;

        for &(id, color) in leds {
            let red = COLOR_START + usize::from(id);
            let blue = red + 2 * hw_leds;

            if blue < length - 2 {
                report[red] = color.r;
                report[red + hw_leds] = color.g;
                report[blue] = color.b;
            }
        }
    } else {
        for &(id, color) in leds {
            let mut index = usize::from(id);

            if pid == VULCAN_II_MINI {
                let Some(&slot) = VULCAN_II_MINI_SLOT_MAP.get(index) else {
                    continue;
                };
                index = usize::from(slot);
            }

            let column = index / column_length;
            let row = index % column_length;
            let red = column * 3 * column_length + row + COLOR_START;

            if red + 2 * column_length < length - 2 {
                report[red] = color.r;
                report[red + column_length] = color.g;
                report[red + 2 * column_length] = color.b;
            }
        }
    }

    let sum = additive_checksum(&report[..length - 2]);
    report[length - 2..].copy_from_slice(&sum.to_le_bytes());
    report
}

/// The Vulcan II Mini keepalive that makes it commit a Static mode report
/// (OpenRGB `SendMode`).
pub fn vulcan_ii_mini_keepalive() -> [u8; 123] {
    let mut report = [0u8; 123];
    report[0] = 0x13;
    report[1] = 0x7B;
    report[2] = 0x1E;
    report[3 + 4 * 4] = 0xA4;
    report[3 + 4 * 5] = 0xA5;
    report[3 + 4 * 16] = 0xB0;
    report[3 + 4 * 22] = 0xB6;
    report
}

// ---------------------------------------------------------------------------
// Detection and device
// ---------------------------------------------------------------------------

fn is_interface(node: &HidDeviceInfo, reference: &HidDeviceInfo, interface: u8, page: u16) -> bool {
    node.matches(reference.vendor_id, reference.product_id)
        && node.port_path() == reference.port_path()
        && node.interface_number == Some(interface)
        && node.has_usage_page(page)
}

/// Finds the control and LED interfaces of the keyboard `node` belongs to,
/// reads its firmware info and builds the device.
pub(super) fn detect(
    ctx: &mut DetectContext,
    registration: &Registration,
    node: &HidDeviceInfo,
    all: &[HidDeviceInfo],
) -> Option<Box<dyn Device>> {
    let pid = registration.product_id;
    let params = Params::for_product(pid);
    let path = node.path.display().to_string();
    let find = |interface, page| {
        all.iter()
            .find(|candidate| is_interface(candidate, node, interface, page))
    };

    let (Some(ctrl_node), Some(led_node)) = (
        find(params.ctrl_interface, params.ctrl_page),
        find(params.led_interface, params.led_page),
    ) else {
        ctx.log(format!(
            "{path}: {}: control or LED interface not found",
            registration.name
        ));
        return None;
    };

    let ctrl_path = ctrl_node.path.display().to_string();
    let led_path = led_node.path.display().to_string();

    if !ctx.claim(ctrl_path.clone()) || !ctx.claim(led_path.clone()) {
        return None;
    }

    let (mut ctrl, led) = match (ctrl_node.open(), led_node.open()) {
        (Ok(ctrl), Ok(led)) => (ctrl, led),
        (Err(err), _) | (_, Err(err)) => {
            ctx.log(format!("cannot open {ctrl_path} / {led_path}: {err}"));
            return None;
        }
    };

    let firmware = read_firmware_info(&mut ctrl, pid, &params);
    let leds = layout_leds(&params, firmware.layout);
    let info = DeviceInfo {
        id: node.stable_id(),
        name: registration.name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location: format!("{}, LEDs {led_path}", ctrl_node.location()),
        driver: DRIVER_NAME.to_string(),
        zones: zones(pid, leds.len()),
    };

    ctx.log(format!(
        "{ctrl_path} + {led_path}: {}, firmware {}.{:02}, layout 0x{:02x}, {} LEDs",
        info.name,
        firmware.version_major,
        firmware.version_minor,
        firmware.layout,
        leds.len()
    ));

    Some(Box::new(VulcanDevice {
        info,
        pid,
        params,
        big_endian: big_endian_frame_length(pid, &firmware),
        led_ids: leds.iter().map(|&(_, id)| id).collect(),
        ctrl: Box::new(ctrl),
        led: Box::new(led),
        prepared: false,
    }))
}

/// OpenRGB `InitDeviceInfo`: the info report read twice, read-only.
fn read_firmware_info(ctrl: &mut dyn Io, pid: u16, params: &Params) -> FirmwareInfo {
    let (report_id, length) = params.info_report;
    let mut buffer = vec![0u8; length];
    buffer[0] = report_id;

    let first = ctrl.get_feature(&mut buffer).ok();
    let _ = ctrl.get_feature(&mut buffer);

    parse_firmware_info(pid, first, &buffer)
}

struct VulcanDevice {
    info: DeviceInfo,
    pid: u16,
    params: Params,
    big_endian: bool,
    /// Hardware LED id per colour, in colour order.
    led_ids: Vec<u8>,
    ctrl: Box<dyn Io>,
    led: Box<dyn Io>,
    prepared: bool,
}

/// Reads queued answers on the LED interface (OpenRGB `ClearResponses`).
const DRAIN_BUDGET: usize = 64;

impl Device for VulcanDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.led_ids.len() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.led_ids.len(),
                colors.len()
            )));
        }

        if !self.prepared {
            self.ctrl
                .send_feature(self.params.direct_switch)
                .map_err(|err| io_error(&self.info.name, "switching to direct mode", err))?;
            self.wait_until_ready();
            self.prepared = true;
        }

        let leds: Vec<(u8, Rgb)> = self
            .led_ids
            .iter()
            .copied()
            .zip(colors.iter().copied())
            .collect();

        for frame in build_frames(self.pid, self.big_endian, &leds) {
            self.led
                .write(&frame)
                .map_err(|err| io_error(&self.info.name, "sending a colour frame", err))?;
        }

        let mut buffer = [0u8; FRAME_LEN];

        for _ in 0..DRAIN_BUDGET {
            match self.led.read(&mut buffer, Duration::ZERO) {
                Ok(n) if n > 0 => continue,
                _ => break,
            }
        }

        let _ = self.led.read(&mut buffer, Duration::from_millis(20));
        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        modes(self.pid)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = modes(self.pid)
            .get(index)
            .cloned()
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        if mode.value == MODE_DIRECT {
            return self.set_colors(colors);
        }

        let leds: Vec<(u8, Rgb)> = if mode.value == MODE_STATIC {
            if colors.len() != self.led_ids.len() {
                return Err(Error::config(format!(
                    "{} takes {} colours, got {}",
                    self.info.name,
                    self.led_ids.len(),
                    colors.len()
                )));
            }

            self.led_ids
                .iter()
                .copied()
                .zip(colors.iter().copied())
                .collect()
        } else {
            Vec::new()
        };

        let report = build_mode_report(
            self.pid,
            byte(mode.value),
            byte(settings.speed),
            byte(settings.brightness),
            &leds,
        );
        self.ctrl
            .send_feature(&report)
            .map_err(|err| io_error(&self.info.name, "writing the stored mode", err))?;
        self.prepared = false;

        if self.pid == VULCAN_II_MINI && mode.value == MODE_STATIC {
            self.wait_until_ready();
            let keepalive = vulcan_ii_mini_keepalive();

            for _ in 0..3 {
                self.ctrl
                    .send_feature(&keepalive)
                    .map_err(|err| io_error(&self.info.name, "sending the keepalive", err))?;
                thread::sleep(KEEPALIVE_INTERVAL);
            }
        }

        self.wait_until_ready();
        let mut release = self.params.direct_switch.to_vec();
        release[SWITCH_STATE_BYTE] = 0x00;
        self.ctrl
            .send_feature(&release)
            .map_err(|err| io_error(&self.info.name, "handing control to the firmware", err))?;
        self.wait_until_ready();
        Ok(())
    }
}

/// The on/off byte of both direct-mode switches.
const SWITCH_STATE_BYTE: usize = 2;
const READY_INTERVAL: Duration = Duration::from_millis(25);
const KEEPALIVE_INTERVAL: Duration = Duration::from_millis(25);

impl VulcanDevice {
    /// OpenRGB `WaitUntilReady` on the control interface.
    fn wait_until_ready(&mut self) {
        wait_until_ready(self.ctrl.as_mut(), self.params.ready_len, READY_INTERVAL);
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::{node, FakeIo, Log};
    use super::super::{registration_for, ROCCAT_VID, TURTLE_BEACH_VID};
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice};
    use std::sync::Arc;

    fn red(id: u8) -> (u8, Rgb) {
        (id, Rgb::new(0x11, 0x22, 0x33))
    }

    #[test]
    fn every_table_is_consistent() {
        for pid in [
            VULCAN_100_AIMO,
            VULCAN_120_AIMO,
            VULCAN_TKL,
            VULCAN_PRO,
            VULCAN_TKL_PRO,
            VULCAN_II,
            VULCAN_II_MINI,
            VULCAN_II_MAX,
            PYRO,
            MAGMA,
            MAGMA_MINI,
            TB_VULCAN_II,
            TB_VULCAN_II_TKL,
            TB_VULCAN_II_TKL_PRO,
        ] {
            let params = Params::for_product(pid);
            assert!(!params.layouts.is_empty());

            for &(_, leds) in params.layouts {
                let zones = zones(pid, leds.len());
                let total: usize = zones.iter().map(|zone| zone.led_count).sum();
                assert_eq!(total, leds.len());

                // Every LED lands inside the frames
                let pairs: Vec<(u8, Rgb)> = leds.iter().map(|&(_, id)| red(id)).collect();
                let frames = build_frames(pid, false, &pairs);
                let written: usize = frames
                    .iter()
                    .map(|frame| frame[1..].iter().filter(|&&b| b == 0x11).count())
                    .sum();
                let expected = if pid == VULCAN_II_MINI {
                    leds.iter()
                        .filter(|&&(_, id)| usize::from(id) < VULCAN_II_MINI_LED_COUNT)
                        .count()
                } else {
                    leds.len()
                };
                assert_eq!(written, expected, "pid {pid:04x}");
            }
        }
    }

    #[test]
    fn layout_sizes_match_openrgb() {
        let sizes = |table: LayoutTable| -> Vec<(u8, usize)> {
            table.iter().map(|(id, leds)| (*id, leds.len())).collect()
        };

        assert_eq!(
            sizes(vulcan_layouts::ROCCAT_VULCAN_120_AIMO),
            [(LAYOUT_UK, 105), (LAYOUT_US, 104)]
        );
        assert_eq!(sizes(vulcan_layouts::ROCCAT_VULCAN_II), [(LAYOUT_UK, 108)]);
        assert_eq!(
            sizes(vulcan_layouts::ROCCAT_VULCAN_II_MAX),
            [(LAYOUT_US, 148), (LAYOUT_JP, 151)]
        );
        assert_eq!(
            sizes(vulcan_layouts::ROCCAT_VULCAN_TKL),
            [(LAYOUT_UK, 86), (LAYOUT_US, 85)]
        );
        assert_eq!(
            sizes(vulcan_layouts::TURTLE_BEACH_VULCAN_II_TKL_PRO),
            [(LAYOUT_UK, 85)]
        );
        assert_eq!(sizes(vulcan_layouts::ROCCAT_MAGMA), [(LAYOUT_US, 5)]);
    }

    #[test]
    fn layout_selection() {
        let aimo = Params::for_product(VULCAN_120_AIMO);
        assert_eq!(layout_leds(&aimo, LAYOUT_DE).len(), 105);
        assert_eq!(layout_leds(&aimo, LAYOUT_FR).len(), 105);
        assert_eq!(layout_leds(&aimo, LAYOUT_US).len(), 104);
        assert_eq!(layout_leds(&aimo, 0x42).len(), 104);
        assert_eq!(layout_leds(&aimo, LAYOUT_US)[0], ("Key: Escape", 0x00));

        // No US table: the first (UK) one instead of OpenRGB's zero LEDs
        let tkl_pro = Params::for_product(TB_VULCAN_II_TKL_PRO);
        assert_eq!(layout_leds(&tkl_pro, LAYOUT_US).len(), 85);

        let max = Params::for_product(VULCAN_II_MAX);
        assert_eq!(layout_leds(&max, LAYOUT_JP).len(), 151);
        let max_zones = zones(VULCAN_II_MAX, 151);
        assert_eq!(max_zones[0].led_count, 111);
        assert_eq!(max_zones.len(), 8);
        assert_eq!(max_zones[7].name, "Palm Rest");
    }

    #[test]
    fn firmware_info_and_byte_order() {
        let buffer = [0x09, 0x00, 116, 0, 0, 0, LAYOUT_UK, 0, 0];
        let info = parse_firmware_info(VULCAN_II, Some(9), &buffer);
        assert_eq!(
            info,
            FirmwareInfo {
                version_major: 1,
                version_minor: 16,
                layout: LAYOUT_UK
            }
        );
        assert!(big_endian_frame_length(VULCAN_II, &info));
        assert!(!big_endian_frame_length(VULCAN_II_MINI, &info));

        // Short first read: US; Magma: always US
        assert_eq!(
            parse_firmware_info(VULCAN_II, Some(6), &buffer).layout,
            LAYOUT_US
        );
        assert_eq!(
            parse_firmware_info(VULCAN_II, None, &buffer).layout,
            LAYOUT_US
        );
        assert_eq!(
            parse_firmware_info(MAGMA, Some(9), &buffer).layout,
            LAYOUT_US
        );

        // OpenRGB's minor-only comparison: 2.05 is little endian
        let old = parse_firmware_info(VULCAN_II, Some(9), &[0, 0, 205, 0, 0, 0, 0]);
        assert!(!big_endian_frame_length(VULCAN_II, &old));
    }

    #[test]
    fn protocol_1_frames() {
        // Vulcan 120 Aimo: 436 bytes, 12-row columns, one stream
        let frames = build_frames(VULCAN_120_AIMO, false, &[red(0), red(13)]);
        assert_eq!(frames.len(), 7);
        assert_eq!(frames[0][..5], [0x00, 0xA1, 0x01, 0xB4, 0x01]);
        assert_eq!(frames[1][1], 0x00, "only the first frame has a header");
        assert_eq!(
            (frames[0][5], frames[0][17], frames[0][29]),
            (0x11, 0x22, 0x33)
        );
        // LED 13: column 1, row 1: offset 36 + 1 + 4 = 41
        assert_eq!(
            (frames[0][42], frames[0][54], frames[1][2]),
            (0x11, 0x22, 0x33)
        );

        let big = build_frames(VULCAN_120_AIMO, true, &[]);
        assert_eq!(big[0][3..5], [0x01, 0xB4]);
    }

    #[test]
    fn protocol_2_frames() {
        // Magma: one 64-byte frame, 3-byte header, 5-row columns
        let frames = build_frames(MAGMA, false, &[red(4)]);
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0][..4], [0x00, 0xA1, 0x01, 64]);
        assert_eq!(
            (frames[0][8], frames[0][13], frames[0][18]),
            (0x11, 0x22, 0x33)
        );

        // Vulcan II: 396 bytes, 4-byte header in every frame, 60 data bytes
        let frames = build_frames(VULCAN_II, true, &[red(0x83)]);
        assert_eq!(frames.len(), 7);
        assert_eq!(frames[0][..5], [0x00, 0xA1, 0x01, 0x01, 0x8C]);
        assert_eq!(frames[6][..3], [0x00, 0xA1, 0x07]);
        // 131 * 3 = 393 = frame 6, byte 33 (+5)
        assert_eq!(frames[6][38..41], [0x11, 0x22, 0x33]);
    }

    #[test]
    fn special_frames() {
        // Turtle Beach Vulcan II TKL Pro: planar channels after hw_leds
        let frames = build_frames(TB_VULCAN_II_TKL_PRO, false, &[red(0), red(84)]);
        assert_eq!(frames.len(), 5);
        assert_eq!(frames[0][5], 0x11);
        // Green of LED 0 at 85 = frame 1 byte 25; blue at 170 = frame 2 byte 50
        assert_eq!(frames[1][25 + 5], 0x22);
        assert_eq!(frames[2][50 + 5], 0x33);

        // Vulcan II Mini: logical 17 is slot 18; 69 and above are skipped
        let mapped = build_frames(VULCAN_II_MINI, false, &[red(17)]);
        let direct = build_frames(VULCAN_II, false, &[red(18)]);
        assert_eq!(mapped[0][5..], direct[0][5..]);
        let skipped = build_frames(VULCAN_II_MINI, false, &[red(69)]);
        assert!(skipped.iter().all(|f| !f.contains(&0x11)));
    }

    #[test]
    fn registrations_find_both_interfaces() {
        let ctrl = node(ROCCAT_VID, VULCAN_II, 1, &[(0xFF01, 1)]);
        let led = node(ROCCAT_VID, VULCAN_II, 3, &[(0xFF00, 1)]);
        let registration = registration_for(&ctrl).unwrap();
        let params = Params::for_product(registration.product_id);
        assert!(is_interface(
            &ctrl,
            &ctrl,
            params.ctrl_interface,
            params.ctrl_page
        ));
        assert!(is_interface(
            &led,
            &ctrl,
            params.led_interface,
            params.led_page
        ));

        let mut elsewhere = led.clone();
        elsewhere.physical_path = "usb-0000:00:14.0-4/input3".to_string();
        assert!(!is_interface(
            &elsewhere,
            &ctrl,
            params.led_interface,
            params.led_page
        ));

        let tb = node(TURTLE_BEACH_VID, TB_VULCAN_II_TKL_PRO, 1, &[(0x0001, 6)]);
        assert_eq!(
            registration_for(&tb).unwrap().name,
            "Turtle Beach Vulcan II TKL Pro"
        );
        assert_eq!(Params::for_product(TB_VULCAN_II_TKL_PRO).led_interface, 4);
    }

    #[test]
    fn device_traffic() {
        let ctrl_log: Log = Arc::default();
        let led_log: Log = Arc::default();
        let params = Params::for_product(VULCAN_120_AIMO);
        let leds = layout_leds(&params, LAYOUT_US);
        let mut device = VulcanDevice {
            info: DeviceInfo {
                id: "hid:1e7d:3098:x".to_string(),
                name: "Roccat Vulcan 120-Series Aimo".to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: DRIVER_NAME.to_string(),
                zones: zones(VULCAN_120_AIMO, leds.len()),
            },
            pid: VULCAN_120_AIMO,
            params,
            big_endian: false,
            led_ids: leds.iter().map(|&(_, id)| id).collect(),
            ctrl: Box::new(FakeIo::new(ctrl_log.clone())),
            led: Box::new(FakeIo::new(led_log.clone())),
            prepared: false,
        };

        let colors = vec![Rgb::new(1, 2, 3); device.info.led_count()];
        device.set_colors(&colors).unwrap();
        device.set_colors(&colors).unwrap();
        assert!(device.set_colors(&colors[1..]).is_err());

        let ctrl_log = ctrl_log.lock().unwrap();
        assert_eq!(ctrl_log[0], ('s', SWITCH_OLD.to_vec()));
        assert_eq!(ctrl_log[1], ('g', vec![0x04, 0, 0]));
        assert_eq!(ctrl_log.len(), 2);

        let led_log = led_log.lock().unwrap();
        assert_eq!(led_log.len(), 14);
        assert!(led_log
            .iter()
            .all(|(kind, frame)| *kind == 'w' && frame.len() == FRAME_LEN));
    }

    const ALL_PIDS: [u16; 14] = [
        VULCAN_100_AIMO,
        VULCAN_120_AIMO,
        VULCAN_TKL,
        VULCAN_PRO,
        VULCAN_TKL_PRO,
        VULCAN_II,
        VULCAN_II_MINI,
        VULCAN_II_MAX,
        PYRO,
        MAGMA,
        MAGMA_MINI,
        TB_VULCAN_II,
        TB_VULCAN_II_TKL,
        TB_VULCAN_II_TKL_PRO,
    ];

    /// A keyboard with fake control and LED interfaces.
    fn keyboard(pid: u16) -> (VulcanDevice, Log, Log) {
        let ctrl_log: Log = Arc::default();
        let led_log: Log = Arc::default();
        let params = Params::for_product(pid);
        let leds = layout_leds(&params, LAYOUT_US);
        let device = VulcanDevice {
            info: DeviceInfo {
                id: format!("hid:1e7d:{pid:04x}:x"),
                name: "Roccat Vulcan".to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: DRIVER_NAME.to_string(),
                zones: zones(pid, leds.len()),
            },
            pid,
            params,
            big_endian: false,
            led_ids: leds.iter().map(|&(_, id)| id).collect(),
            ctrl: Box::new(FakeIo::new(ctrl_log.clone())),
            led: Box::new(FakeIo::new(led_log.clone())),
            prepared: false,
        };
        (device, ctrl_log, led_log)
    }

    fn sum_ok(report: &[u8]) -> bool {
        let end = report.len() - 2;
        let sum = additive_checksum(&report[..end]);
        report[end..] == sum.to_le_bytes()
    }

    #[test]
    fn mode_lists_match_openrgb() {
        for pid in ALL_PIDS {
            let modes = modes(pid);
            assert!(check_modes(&modes).is_empty(), "pid {pid:04x}");
            let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
            assert_eq!(names, ["Direct", "Static", "Rainbow Wave", "Default"]);
            let aimo = matches!(pid, VULCAN_100_AIMO | VULCAN_120_AIMO);
            assert_eq!(modes[0].has_brightness(), !aimo, "pid {pid:04x}");
            assert!(!modes[0].saves_automatically());
            assert!(modes[1..].iter().all(|mode| mode.saves_automatically()));
        }

        let wave = &modes(VULCAN_II)[2];
        assert_eq!(
            (wave.speed_min, wave.speed_max, wave.defaults.speed),
            (1, 11, 6)
        );
        assert_eq!(
            (
                wave.brightness_min,
                wave.brightness_max,
                wave.defaults.brightness
            ),
            (1, 0x45, 0x45)
        );
        assert_eq!(modes(VULCAN_II)[1].defaults.color_mode, ColorMode::PerLed);
    }

    #[test]
    fn protocol_1_mode_report() {
        // Vulcan 120 Aimo: 443 bytes, report 0x0D, 12-row columns
        let report = build_mode_report(VULCAN_120_AIMO, 0x01, 0, 0x20, &[red(0), red(13)]);
        assert_eq!(report.len(), 443);
        assert_eq!(
            report[..9],
            [0x0D, 0xBB, 0x01, 0x00, 0x01, 0x06, 0x00, 0x20, 0x00]
        );
        assert_eq!((report[9], report[21], report[33]), (0x11, 0x22, 0x33));
        // LED 13: column 1, row 1: 36 + 1 + 9
        assert_eq!((report[46], report[58], report[70]), (0x11, 0x22, 0x33));
        assert!(sum_ok(&report));

        // Brightness 0 becomes the default
        let wave = build_mode_report(VULCAN_TKL, 0x0A, 0x03, 0, &[]);
        assert_eq!(wave[3..9], [0x00, 0x0A, 0x03, 0x00, 0x45, 0x00]);
    }

    #[test]
    fn protocol_2_mode_reports() {
        // Magma: 26 bytes, one length byte, 5-row columns
        let report = build_mode_report(MAGMA, 0x01, 0x06, 0x45, &[red(4)]);
        assert_eq!(report.len(), 26);
        assert_eq!(report[..7], [0x11, 26, 0x00, 0x01, 0x06, 0x45, 0x00]);
        assert_eq!((report[13], report[18], report[23]), (0x11, 0x22, 0x33));
        assert!(sum_ok(&report));

        // Vulcan II: 377 bytes, two length bytes
        let report = build_mode_report(VULCAN_II, 0x02, 0x06, 0x10, &[]);
        assert_eq!(
            report[..8],
            [0x11, 0x79, 0x01, 0x00, 0x02, 0x06, 0x10, 0x00]
        );
        assert!(sum_ok(&report));

        // Vulcan II Mini: marker bytes and the slot map
        let mini = build_mode_report(VULCAN_II_MINI, 0x01, 0x06, 0x45, &[red(17)]);
        assert_eq!(mini[3..9], [0x02, 0x01, 0x06, 0x45, 0xFB, 0x00]);
        // Logical 17 is slot 18: 18 * 3 + 9
        assert_eq!((mini[63], mini[64], mini[65]), (0x11, 0x22, 0x33));

        // Turtle Beach Vulcan II TKL Pro: markers, planar colours
        let tb = build_mode_report(TB_VULCAN_II_TKL_PRO, 0x01, 0x06, 0x45, &[red(0), red(84)]);
        assert_eq!(tb.len(), 284);
        assert_eq!(tb[3..9], [0x03, 0x01, 0x06, 0x45, 0x0B, 0x01]);
        assert_eq!((tb[9], tb[9 + 85], tb[9 + 170]), (0x11, 0x22, 0x33));
        assert_eq!((tb[93], tb[93 + 85], tb[93 + 170]), (0x11, 0x22, 0x33));
        assert!(sum_ok(&tb));
    }

    #[test]
    fn effect_traffic() {
        let (mut device, ctrl_log, led_log) = keyboard(VULCAN_120_AIMO);
        let colors = vec![Rgb::new(1, 2, 3); device.info.led_count()];
        let modes = device.modes();
        let wave = modes[2].settings(&ModeChoice {
            speed: Some(9),
            brightness: Some(0x30),
            ..ModeChoice::new("Rainbow Wave")
        });
        device.set_mode(2, &wave, &colors).unwrap();
        device.set_colors(&colors).unwrap();

        let ctrl_log = ctrl_log.lock().unwrap();
        let ready = ('g', vec![0x04, 0, 0]);
        assert_eq!(
            ctrl_log[0],
            ('s', build_mode_report(VULCAN_120_AIMO, 0x0A, 9, 0x30, &[]))
        );
        assert_eq!(ctrl_log[1], ready);
        assert_eq!(ctrl_log[2], ('s', vec![0x15, 0x00, 0x00]));
        assert_eq!(ctrl_log[3], ready);
        // The colours switch back to direct control
        assert_eq!(ctrl_log[4], ('s', SWITCH_OLD.to_vec()));
        assert_eq!(ctrl_log.len(), 6);
        assert_eq!(led_log.lock().unwrap().len(), 7);
    }

    #[test]
    fn vulcan_ii_mini_static_sends_the_keepalive() {
        let (mut device, ctrl_log, led_log) = keyboard(VULCAN_II_MINI);
        let colors = vec![Rgb::new(0x11, 0x22, 0x33); device.info.led_count()];
        let modes = device.modes();
        let stat = modes[1].settings(&ModeChoice::new("Static"));
        device.set_mode(1, &stat, &colors).unwrap();

        let leds: Vec<(u8, Rgb)> = device
            .led_ids
            .iter()
            .map(|&id| (id, Rgb::new(0x11, 0x22, 0x33)))
            .collect();
        let ctrl_log = ctrl_log.lock().unwrap();
        let ready = ('g', vec![0x04, 0, 0]);
        let keepalive = ('s', vulcan_ii_mini_keepalive().to_vec());
        assert_eq!(
            ctrl_log[0],
            ('s', build_mode_report(VULCAN_II_MINI, 0x01, 0, 0x45, &leds))
        );
        assert_eq!(ctrl_log[0].1[4..8], [0x01, 0x06, 0x45, 0xFB]);
        assert_eq!(ctrl_log[1], ready);
        assert_eq!(
            ctrl_log[2..5],
            [keepalive.clone(), keepalive.clone(), keepalive]
        );
        assert_eq!(ctrl_log[5], ready);
        assert_eq!(ctrl_log[6], ('s', vec![0x0E, 0x05, 0x00, 0x00, 0x00]));
        assert_eq!(ctrl_log[7], ready);
        assert_eq!(ctrl_log.len(), 8);
        assert!(led_log.lock().unwrap().is_empty());

        let keepalive = vulcan_ii_mini_keepalive();
        assert_eq!(keepalive[..3], [0x13, 0x7B, 0x1E]);
        assert_eq!(
            (keepalive[19], keepalive[23], keepalive[67], keepalive[91]),
            (0xA4, 0xA5, 0xB0, 0xB6)
        );
    }

    #[test]
    fn set_colors_after_mode_matches_a_fresh_device() {
        for pid in ALL_PIDS {
            let (mut fresh, fresh_ctrl, fresh_led) = keyboard(pid);
            let colors = vec![Rgb::new(1, 2, 3); fresh.info.led_count()];
            fresh.set_colors(&colors).unwrap();

            // Every stored mode, with and without colours of its own
            for index in 1..modes(pid).len() {
                let (mut device, ctrl, led) = keyboard(pid);
                let mode = device.modes()[index].clone();
                let settings = mode.settings(&ModeChoice::new(&mode.name));

                device.set_colors(&colors).unwrap();
                device.set_mode(index, &settings, &colors).unwrap();

                let ctrl_before = ctrl.lock().unwrap().len();
                let led_before = led.lock().unwrap().len();
                device.set_colors(&colors).unwrap();

                // The direct-mode switch (and its ready poll) comes back
                // before the colour frames
                let ctrl = ctrl.lock().unwrap();
                assert_eq!(
                    ctrl[ctrl_before..],
                    fresh_ctrl.lock().unwrap()[..],
                    "pid {pid:04x} after {}",
                    mode.name
                );
                assert_eq!(
                    led.lock().unwrap()[led_before..],
                    fresh_led.lock().unwrap()[..],
                    "pid {pid:04x} after {}",
                    mode.name
                );
            }
        }
    }

    #[test]
    fn direct_mode_is_set_colors() {
        let (mut device, ctrl_log, led_log) = keyboard(VULCAN_II);
        let colors = vec![Rgb::new(1, 2, 3); device.info.led_count()];
        let modes = device.modes();
        let direct = modes[0].settings(&ModeChoice::new("Direct"));
        device.set_mode(0, &direct, &colors).unwrap();
        assert!(device.set_mode(4, &direct, &colors).is_err());
        assert!(device.set_mode(1, &direct, &colors[1..]).is_err());

        let ctrl_log = ctrl_log.lock().unwrap();
        assert_eq!(ctrl_log[0], ('s', SWITCH_NEW.to_vec()));
        assert_eq!(ctrl_log.len(), 2);
        assert_eq!(led_log.lock().unwrap().len(), 7);
    }
}
