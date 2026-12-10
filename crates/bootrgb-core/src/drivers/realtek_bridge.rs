// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Realtek USB-to-SSD bridge controllers (RTL9220, RTL9201, RTL9210) with an
//! addressable LED strip, driven through the bridge's HID-to-SCSI interface.
//!
//! Ported from OpenRGB release 1.1 `Controllers/RealtekBridgeController`
//! (Jerry Fan, JerryFan0612).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_PU`: vendor 0x0BDA, product 0x9220
//! ("RTL9220"), 0x9201 ("RTL9201") or 0x9210 ("RTL9210"), usage page 0xFF00,
//! usage 1 (any interface).
//!
//! Every exchange is a mass-storage-like command (a 31 byte `VSBC` block
//! sent as a feature report, a data feature report on one of five channels
//! chosen by length, and a 13 byte `XSBS` status report read back). Detection
//! sends read commands only, in OpenRGB's order:
//!
//! 1. the "write unlock" read (`E2 92`, address 0xAC004000, 96 bytes), which
//!    OpenRGB sends first,
//! 2. the control header read (`E2 CC 02`, 64 bytes): LED count at byte 24
//!    (i32), brightness at byte 28 (u16, high byte is the percent value),
//! 3. the "supports OpenRGB sync" read (`E2 CC 04 06`, 1 byte). Like OpenRGB
//!    the byte read is the first byte of the data report, i.e. the report id
//!    the device answers with; a failed exchange means "not supported".
//!
//! OpenRGB's constructor additionally reads the 3220 byte control data and
//! sends the "app control on" write (`E3 4C 01 01`) before the support check;
//! this port does neither during detection (the control data is only needed
//! for hardware effects and the app control write is part of the first
//! `set_colors`). A device that does not support OpenRGB sync, or reports no
//! LEDs, is left untouched. Detection is identical in a dry run because it
//! only reads.
//!
//! # Writing (OpenRGB "Direct" mode)
//!
//! Every `set_colors` sends "app control on" (`E3 4C 01 01`, one data byte)
//! and the colours (`E3 4C 03 06`, LED count as i32 at byte 23, `R G B` per
//! LED as data). The first data byte travels in the block's tag field (byte
//! 4) because the report id takes its place in the data report, exactly like
//! OpenRGB.
//!
//! Differences from OpenRGB, all on the safe side:
//! - `set_colors` does not write the brightness (OpenRGB rewrites the control
//!   header with the brightness it just read, which changes nothing), so the
//!   strip keeps the brightness it has. The one exception is a device on
//!   which `set_mode` changed the brightness: the next `set_colors` writes
//!   the header back with the brightness read during detection;
//! - "app control off" (`E3 4C 01 00`) is not sent when closing the device:
//!   it would hand the strip back to the firmware effect as soon as the
//!   program ends (it is sent after a hardware effect, see below);
//! - a failing step ends the exchange (OpenRGB only checks the last one).
//!
//! # Lighting modes
//!
//! The eleven modes of OpenRGB's `RGBController_RealtekBridge`: Direct,
//! Static, Blink, Breathing, Spectrum, Scroll, Rainbow Scroll, Running
//! Water, Sliding, Newton Cradle and Meteor. Every one has a brightness
//! (0..=255, initially the one the control header reported during
//! detection); all but Direct and Static have a speed (1..=100, normal 50);
//! Static, Blink, Breathing, Scroll, Running Water and Meteor take one colour
//! of their own.
//!
//! A hardware effect is set like `set_argb_effect` does:
//!
//! 1. when the brightness differs from the one in the control header, the
//!    header is written back with the new brightness in the high byte of
//!    the u16 at byte 28 (`E3 4C 02`, 64 bytes; OpenRGB compares with a
//!    static variable that starts out different, so it always writes the
//!    first time);
//! 2. the 3220 byte effect table is written (`E3 4C 02`, offset 64 at byte
//!    0x17): one entry of 161 bytes per LED (kind, row count, cycle time,
//!    style, then `R G B` rows). The cycle time is OpenRGB's interpolation
//!    of the speed between 10000 ms and 200 ms. Newton Cradle needs more
//!    than three LEDs; with fewer OpenRGB writes no table and only changes
//!    the brightness;
//! 3. "app control off" (`E3 4C 01 00`), which hands the strip to the
//!    firmware to run the table.
//!
//! The effect table has room for 20 LEDs (`REALTEK_BRIDGE_MAX_ARGB_NUM`);
//! OpenRGB writes past its buffer for longer strips. A strip with more LEDs
//! only gets the Direct mode here.
//!
//! The Direct mode is `set_colors`, plus the brightness header write when
//! the Direct brightness differs from the strip's current one. OpenRGB's
//! `set_argb_direct` does the same (it always writes the first time).
//!
//! Whether the firmware keeps the written control header and effect table
//! across a power cycle is not known (OpenRGB sends no separate save
//! command, and neither does this port).
//!
//! Not ported: the firmware version read.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use std::io;

const DRIVER_NAME: &str = "realtek_bridge";

const REALTEK_VID: u16 = 0x0BDA;
/// OpenRGB detector names by product id.
const PRODUCTS: [(u16, &str); 3] = [
    (0x9220, "RTL9220"),
    (0x9201, "RTL9201"),
    (0x9210, "RTL9210"),
];
const USAGE_PAGE: u16 = 0xFF00;
const USAGE: u16 = 0x0001;

/// `REALTEK_BRIDGE_SYNC_METHOD_OPENRGB`.
const SYNC_METHOD_OPENRGB: u8 = 6;
const COLOR_DEPTH: usize = 3;
const HEADER_SIZE: usize = 64;
/// Sanity limit for the LED count read from the device (OpenRGB has none;
/// the longest data report is 4096 bytes).
const MAX_LEDS: usize = 1024;
/// `REALTEK_BRIDGE_MAX_ARGB_NUM`: LEDs the effect table has room for.
const MAX_EFFECT_LEDS: usize = 20;
/// `REALTEK_BRIDGE_CTL_DATA_SIZE`: the effect table.
const CTL_DATA_SIZE: usize = 3220;
/// Where the effect table sits behind the control header.
const CTL_DATA_OFFSET: u32 = HEADER_SIZE as u32;
/// `REALTEK_BRIDGE_MAX_APPCTL_ROW`: colour rows per LED entry.
const MAX_ROWS: usize = 43;
/// Bytes of one LED's entry in the effect table: 32 bytes of settings and
/// [`MAX_ROWS`] colour rows.
const ENTRY_SIZE: usize = MAX_ROWS * COLOR_DEPTH + 32;
/// Offset of the brightness (u16, high byte is the percent value) in the
/// control header.
const BRIGHTNESS_OFFSET: usize = 28;

/// `REALTEK_BRIDGE_LED_EFF_*`.
const EFFECT_NONE: u32 = 0;
const EFFECT_ALWAYS: u32 = 1;
const EFFECT_BLINK: u32 = 2;
const EFFECT_BREATHE: u32 = 3;
const EFFECT_SPECTRUM: u32 = 4;
const EFFECT_SCROLL: u32 = 5;
const EFFECT_RAINBOW_SCROLL: u32 = 6;
const EFFECT_RUNNING_WATER: u32 = 7;
const EFFECT_SLIDING: u32 = 8;
const EFFECT_NEWTON_CRADLE: u32 = 9;
const EFFECT_METEOR: u32 = 10;

/// `REALTEK_BRIDGE_SPEED_*`.
const SPEED_MIN: u32 = 1;
const SPEED_NORMAL: u32 = 50;
const SPEED_MAX: u32 = 100;
/// `REALTEK_BRIDGE_CYCLE_MIN` and `REALTEK_BRIDGE_CYCLE_MAX`, milliseconds.
const CYCLE_MIN: f64 = 200.0;
const CYCLE_MAX: f64 = 10000.0;

const CBW_LEN: usize = 31;
const END_LEN: usize = 13;

/// `hid_get_packet`: a read command block.
const GET_PACKET: [u8; CBW_LEN] = [
    0x56, 0x53, 0x42, 0x43, 0x78, 0x56, 0x34, 0x12, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x10, 0xE2,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];
/// `hid_set_packet`: a write command block.
const SET_PACKET: [u8; CBW_LEN] = [
    0x56, 0x53, 0x42, 0x43, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0xE3,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];
/// `hid_end_packet`: the status report read after every exchange.
const END_PACKET: [u8; END_LEN] = [
    0x58, 0x53, 0x42, 0x53, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];

/// Byte of the command block that selects the command group.
const CMD_GROUP: usize = 0x13;
/// Bytes of the command block after the group.
const CMD_ARG0: usize = 0x14;
const CMD_ARG1: usize = 0x15;
const CMD_VALUE: usize = 0x17;
/// Group of the memory read that OpenRGB calls `set_write_unlock`.
const GROUP_UNLOCK: u8 = 0x92;
const UNLOCK_ADDRESS: u32 = 0xAC00_4000;
const UNLOCK_LEN: usize = 96;
/// Control group for reads (`E2 CC`) and writes (`E3 4C`).
const GROUP_CONTROL_GET: u8 = 0xCC;
const GROUP_CONTROL_SET: u8 = 0x4C;
const CONTROL_HEADER: u8 = 0x02;
const CONTROL_SUPPORT: u8 = 0x04;
const CONTROL_APP: u8 = 0x01;
const CONTROL_DIRECT: u8 = 0x03;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(RealtekBridge)]
}

/// The feature report channel for `data_len` bytes: `(report id, report
/// length)` (OpenRGB `usb_hid_get_report`).
pub fn data_channel(data_len: usize) -> (u8, usize) {
    match data_len {
        0..=64 => (0x59, 64),
        65..=512 => (0x5A, 512),
        513..=1200 => (0x5B, 1200),
        1201..=2048 => (0x5C, 2048),
        _ => (0x57, 4096),
    }
}

/// What the protocol needs from a hidraw node; a trait so tests can script
/// a device.
trait FeatureIo: Send {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize>;
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
}

impl FeatureIo for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
        self.send_feature_report(data)
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Transfer {
    /// Read from the device (`E2` blocks).
    In,
    /// Write to the device (`E3` blocks).
    Out,
}

/// The fields of the control header that matter here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Number of LEDs of the strip (i32 at byte 24).
    pub led_count: i32,
    /// Raw brightness (u16 at byte 28); the percent value is the high byte.
    pub brightness: u16,
    /// The header as read; writing the brightness sends it back with only
    /// that field changed.
    raw: [u8; HEADER_SIZE],
}

impl Header {
    pub fn parse(bytes: &[u8; HEADER_SIZE]) -> Header {
        Header {
            led_count: i32::from_le_bytes([bytes[24], bytes[25], bytes[26], bytes[27]]),
            brightness: u16::from_le_bytes([
                bytes[BRIGHTNESS_OFFSET],
                bytes[BRIGHTNESS_OFFSET + 1],
            ]),
            raw: *bytes,
        }
    }
}

/// Builds a command block from a template: group, two arguments, and an
/// optional 32 bit value at byte 0x17.
fn command(
    template: &[u8; CBW_LEN],
    group: u8,
    args: [u8; 2],
    value: Option<u32>,
) -> [u8; CBW_LEN] {
    let mut block = *template;
    block[CMD_GROUP] = group;
    block[CMD_ARG0] = args[0];
    block[CMD_ARG1] = args[1];

    if let Some(value) = value {
        block[CMD_VALUE..CMD_VALUE + 4].copy_from_slice(&value.to_le_bytes());
    }

    block
}

struct Bridge<T: FeatureIo> {
    io: T,
}

impl<T: FeatureIo> Bridge<T> {
    /// OpenRGB `usb_hid_ioctl`: command block, data report, status report.
    fn transfer(
        &mut self,
        mut block: [u8; CBW_LEN],
        data: &mut [u8],
        direction: Transfer,
    ) -> io::Result<()> {
        let data_len = data.len();
        let (id, report_len) = data_channel(data_len);

        if data_len > report_len {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("{data_len} data bytes do not fit a report"),
            ));
        }

        // The report id replaces the first data byte, which travels in the
        // tag field of a write
        if direction == Transfer::Out && data_len > 0 {
            block[0x04] = data[0];
        }

        let length = (data_len as i32).to_le_bytes();
        block[0x08..0x0C].copy_from_slice(&length);
        block[0x1B..0x1F].copy_from_slice(&length);
        self.io.send_feature(&block)?;

        let mut report = vec![0u8; report_len];
        report[..data_len].copy_from_slice(data);
        report[0] = id;

        match direction {
            Transfer::In => {
                self.io.get_feature(&mut report)?;
                data.copy_from_slice(&report[..data_len]);
            }
            Transfer::Out => {
                self.io.send_feature(&report)?;
            }
        }

        let mut status = END_PACKET;
        self.io.get_feature(&mut status)?;
        Ok(())
    }

    /// OpenRGB `set_write_unlock`.
    fn unlock(&mut self) -> io::Result<()> {
        let block = command(&GET_PACKET, GROUP_UNLOCK, [0, 0], Some(UNLOCK_ADDRESS));
        self.transfer(block, &mut [0u8; UNLOCK_LEN], Transfer::In)
    }

    /// OpenRGB `get_brctl_hdr`.
    fn header(&mut self) -> io::Result<Header> {
        let block = command(&GET_PACKET, GROUP_CONTROL_GET, [CONTROL_HEADER, 0], None);
        let mut bytes = [0u8; HEADER_SIZE];
        self.transfer(block, &mut bytes, Transfer::In)?;
        Ok(Header::parse(&bytes))
    }

    /// OpenRGB `get_support_openrgb`: false when the exchange fails or the
    /// byte read is zero.
    fn supports_openrgb(&mut self) -> bool {
        let block = command(
            &GET_PACKET,
            GROUP_CONTROL_GET,
            [CONTROL_SUPPORT, SYNC_METHOD_OPENRGB],
            None,
        );
        let mut byte = [0u8; 1];

        self.transfer(block, &mut byte, Transfer::In).is_ok() && byte[0] != 0
    }

    /// OpenRGB `set_appctl`.
    fn set_app_control(&mut self, on: bool) -> io::Result<()> {
        let block = command(
            &SET_PACKET,
            GROUP_CONTROL_SET,
            [CONTROL_APP, on as u8],
            None,
        );
        self.transfer(block, &mut [on as u8], Transfer::Out)
    }

    /// OpenRGB `set_brctl_hdr`.
    fn write_header(&mut self, header: &[u8; HEADER_SIZE]) -> io::Result<()> {
        let block = command(&SET_PACKET, GROUP_CONTROL_SET, [CONTROL_HEADER, 0], None);
        self.transfer(block, &mut { *header }, Transfer::Out)
    }

    /// OpenRGB `set_brctl_data`: the effect table behind the header.
    fn write_effect_table(&mut self, table: &[u8]) -> io::Result<()> {
        let block = command(
            &SET_PACKET,
            GROUP_CONTROL_SET,
            [CONTROL_HEADER, 0],
            Some(CTL_DATA_OFFSET),
        );
        self.transfer(block, &mut table.to_vec(), Transfer::Out)
    }

    /// OpenRGB `set_direct`.
    fn set_direct(&mut self, colors: &[Rgb]) -> io::Result<()> {
        let block = command(
            &SET_PACKET,
            GROUP_CONTROL_SET,
            [CONTROL_DIRECT, SYNC_METHOD_OPENRGB],
            Some(colors.len() as u32),
        );
        let mut data: Vec<u8> = colors
            .iter()
            .flat_map(|color| [color.r, color.g, color.b])
            .collect();

        debug_assert_eq!(data.len(), colors.len() * COLOR_DEPTH);
        self.transfer(block, &mut data, Transfer::Out)
    }
}

struct BridgeDevice<T: FeatureIo> {
    info: DeviceInfo,
    bridge: Bridge<T>,
    /// The control header as the device has it (updated by brightness
    /// writes).
    header: [u8; HEADER_SIZE],
    /// The brightness percent the header held during detection: the initial
    /// brightness of every mode.
    initial_brightness: u8,
}

impl<T: FeatureIo> BridgeDevice<T> {
    fn new(info: DeviceInfo, bridge: Bridge<T>, header: &Header) -> BridgeDevice<T> {
        BridgeDevice {
            info,
            bridge,
            header: header.raw,
            initial_brightness: (header.brightness >> 8) as u8,
        }
    }

    fn check_colors(&self, colors: &[Rgb]) -> Result<(), Error> {
        let leds = self.info.led_count();

        if colors.len() == leds {
            Ok(())
        } else {
            Err(Error::config(format!(
                "{} takes {leds} colours, got {}",
                self.info.name,
                colors.len()
            )))
        }
    }

    /// OpenRGB's `set_argb_direct`: claims the strip, writes the brightness
    /// when `brightness` is given and differs from the current one, and sends
    /// the colours.
    fn write_direct(&mut self, colors: &[Rgb], brightness: Option<u8>) -> Result<(), Error> {
        self.check_colors(colors)?;

        let name = self.info.name.clone();

        // Claimed every time, like OpenRGB: another program may have
        // handed the strip back to the firmware
        self.bridge
            .set_app_control(true)
            .map_err(|err| Error::io(format!("taking control of {name}"), err))?;

        if let Some(brightness) = brightness {
            self.write_brightness(brightness)?;
        }

        self.bridge
            .set_direct(colors)
            .map_err(|err| Error::io(format!("writing colours to {name}"), err))
    }

    /// OpenRGB `set_argb_brightness`: the control header with `percent` in
    /// the high byte of the brightness field. Skipped when the header
    /// already holds that brightness.
    fn write_brightness(&mut self, percent: u8) -> Result<(), Error> {
        if self.header[BRIGHTNESS_OFFSET + 1] == percent {
            return Ok(());
        }

        let mut header = self.header;
        header[BRIGHTNESS_OFFSET..BRIGHTNESS_OFFSET + 2]
            .copy_from_slice(&(u16::from(percent) << 8).to_le_bytes());
        self.bridge.write_header(&header).map_err(|err| {
            Error::io(format!("writing the brightness of {}", self.info.name), err)
        })?;
        self.header = header;
        Ok(())
    }

    /// OpenRGB's `set_argb_effect`: brightness, effect table, then the strip
    /// goes back to the firmware.
    fn write_effect(
        &mut self,
        effect: u32,
        color: Rgb,
        speed: u32,
        brightness: u8,
    ) -> Result<(), Error> {
        let name = self.info.name.clone();
        let cycle = cycle_ms(speed);

        self.write_brightness(brightness)?;

        if let Some(table) = effect_table(effect, self.info.led_count(), cycle, color) {
            self.bridge
                .write_effect_table(&table)
                .map_err(|err| Error::io(format!("writing the effect of {name}"), err))?;
        }

        self.bridge
            .set_app_control(false)
            .map_err(|err| Error::io(format!("starting the effect of {name}"), err))
    }
}

impl<T: FeatureIo> Device for BridgeDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        // A mode of this instance may have changed the brightness; the
        // colours show at the one the strip had at detection
        let changed = self.header[BRIGHTNESS_OFFSET + 1] != self.initial_brightness;

        self.write_direct(colors, changed.then_some(self.initial_brightness))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        bridge_modes(self.initial_brightness, self.info.led_count())
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode =
            self.modes().get(index).cloned().ok_or_else(|| {
                Error::unsupported(format!("{} has no mode {index}", self.info.name))
            })?;
        let brightness = if mode.has_brightness() {
            u8::try_from(settings.brightness).unwrap_or(u8::MAX)
        } else {
            u8::MAX
        };

        if mode.value == EFFECT_NONE {
            return self.write_direct(colors, Some(brightness));
        }

        let speed = if mode.has_speed() {
            settings.speed
        } else {
            SPEED_NORMAL
        };
        // Only the effects with a colour of their own look at it
        let color = if settings.color_mode == ColorMode::ModeSpecific {
            settings.colors.first().copied().unwrap_or(Rgb::BLACK)
        } else {
            Rgb::BLACK
        };

        self.write_effect(mode.value, color, speed, brightness)
    }
}

/// The modes of `RGBController_RealtekBridge::SetupModes`, with `brightness`
/// (the percent the control header held) as the initial brightness. Only
/// the Direct mode when the strip is longer than the effect table.
fn bridge_modes(brightness: u8, leds: usize) -> Vec<ModeInfo> {
    let brightness = u32::from(brightness);
    let dim = |mode: ModeInfo| mode.with_brightness(0, 255, brightness);
    let speed = |mode: ModeInfo| mode.with_speed(SPEED_MIN, SPEED_MAX, SPEED_NORMAL);
    let colored = |mode: ModeInfo| mode.with_mode_colors(1, 1, &[Rgb::BLACK]);

    let mut modes = vec![dim(
        ModeInfo::new("Direct", EFFECT_NONE).with_per_led_colors()
    )];

    if leds > MAX_EFFECT_LEDS {
        return modes;
    }

    modes.extend([
        dim(colored(ModeInfo::new("Static", EFFECT_ALWAYS))),
        dim(speed(colored(ModeInfo::new("Blink", EFFECT_BLINK)))),
        dim(speed(colored(ModeInfo::new("Breathing", EFFECT_BREATHE)))),
        dim(speed(ModeInfo::new("Spectrum", EFFECT_SPECTRUM))),
        dim(speed(colored(ModeInfo::new("Scroll", EFFECT_SCROLL)))),
        dim(speed(ModeInfo::new(
            "Rainbow Scroll",
            EFFECT_RAINBOW_SCROLL,
        ))),
        dim(speed(colored(ModeInfo::new(
            "Running Water",
            EFFECT_RUNNING_WATER,
        )))),
        dim(speed(ModeInfo::new("Sliding", EFFECT_SLIDING))),
        dim(speed(ModeInfo::new("Newton Cradle", EFFECT_NEWTON_CRADLE))),
        dim(speed(colored(ModeInfo::new("Meteor", EFFECT_METEOR)))),
    ]);
    modes
}

/// `MathUtils::IntInterpolate(CYCLE_MAX, CYCLE_MIN, 0, SPEED_MAX, speed)`:
/// the cycle time in milliseconds for a speed.
fn cycle_ms(speed: u32) -> i32 {
    let t = f64::from(speed) / f64::from(SPEED_MAX);

    (CYCLE_MAX * (1.0 - t) + CYCLE_MIN * t).round() as i32
}

/// OpenRGB's integer HSV colour (`qt/hsv.h`, MIT-licensed code by Martin
/// Mitas): hue in degrees (`u32::MAX` for grey, OpenRGB stores -1 in the
/// unsigned field), saturation and value 0..=255.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Hsv {
    pub hue: u32,
    pub saturation: u32,
    pub value: u32,
}

/// OpenRGB `rgb2hsv`.
pub(crate) fn rgb_to_hsv(color: Rgb) -> Hsv {
    let (r, g, b) = (i32::from(color.r), i32::from(color.g), i32::from(color.b));
    let max = r.max(g).max(b);
    let delta = max - r.min(g).min(b);

    if delta == 0 {
        return Hsv {
            hue: u32::MAX,
            saturation: 0,
            value: max as u32,
        };
    }

    let mut hue = if r == max {
        ((g - b) * 60) / delta
    } else if g == max {
        ((b - r) * 60) / delta + 120
    } else {
        ((r - g) * 60) / delta + 240
    };

    if hue < 0 {
        hue += 360;
    }

    Hsv {
        hue: hue as u32,
        saturation: ((256 * delta - 8) / max) as u32,
        value: max as u32,
    }
}

/// OpenRGB `hsv2rgb`.
pub(crate) fn hsv_to_rgb(hsv: Hsv) -> Rgb {
    let v = hsv.value as i32;

    if hsv.saturation == 0 {
        return Rgb::new(v as u8, v as u8, v as u8);
    }

    let h = (hsv.hue % 360) as i32;
    let s = hsv.saturation as i32;
    let i = h / 60;
    let p = (256 * v - s * v) / 256;
    let (r, g, b) = if i & 1 == 1 {
        let q = (256 * 60 * v - h * s * v + 60 * s * v * i) / (256 * 60);
        match i {
            1 => (q, v, p),
            3 => (p, q, v),
            _ => (v, p, q),
        }
    } else {
        let t = (256 * 60 * v + h * s * v - 60 * s * v * (i + 1)) / (256 * 60);
        match i {
            0 => (v, t, p),
            2 => (p, v, t),
            _ => (t, p, v),
        }
    };

    Rgb::new(r as u8, g as u8, b as u8)
}

/// A colour from OpenRGB's `RGBColor` literal (`0x00BBGGRR`).
const fn bgr(value: u32) -> Rgb {
    Rgb::new(value as u8, (value >> 8) as u8, (value >> 16) as u8)
}

/// The effect table the `eff_set_*` functions of OpenRGB build for `leds`
/// LEDs, or `None` for an effect that writes no table (Newton Cradle on a
/// strip of three LEDs or fewer). `leds` must not exceed
/// [`MAX_EFFECT_LEDS`].
fn effect_table(effect: u32, leds: usize, cycle: i32, color: Rgb) -> Option<Vec<u8>> {
    debug_assert!(leds <= MAX_EFFECT_LEDS);

    // The colour sequence of Spectrum, in OpenRGB's `rainbow_table`
    const RAINBOW: [Rgb; 6] = [
        bgr(0x0000FF),
        bgr(0x0050FF),
        bgr(0x0080FF),
        bgr(0x00FF00),
        bgr(0xFF0000),
        bgr(0xFF0080),
    ];
    // Newton Cradle's balls
    const BALLS: [Rgb; 4] = [bgr(0x0080FF), bgr(0x0000FF), bgr(0x00FF00), bgr(0xFF0000)];
    const BALL_COUNT: usize = 3;

    let mut table = vec![0u8; CTL_DATA_SIZE];
    // One colour per LED around the colour wheel (`slide_table`)
    let hues: Vec<Rgb> = (0..leds)
        .map(|led| {
            hsv_to_rgb(Hsv {
                hue: (led * (360 / leds.max(1))) as u32,
                saturation: 255,
                value: 255,
            })
        })
        .collect();

    // `[kind, rows, cycle (2 bytes), .., style]` of one entry
    let entry = |table: &mut Vec<u8>, led: usize, kind: u8, rows: usize, cycle: i32, style: u8| {
        let base = led * ENTRY_SIZE;

        table[base] = kind;
        table[base + 1] = rows as u8;
        table[base + 2..base + 4].copy_from_slice(&cycle.to_le_bytes()[..2]);
        table[base + 8] = style;
    };
    let put = |table: &mut Vec<u8>, led: usize, row: usize, color: Rgb| {
        let at = led * ENTRY_SIZE + row * COLOR_DEPTH + 32;

        table[at..at + COLOR_DEPTH].copy_from_slice(&[color.r, color.g, color.b]);
    };

    match effect {
        EFFECT_ALWAYS => {
            for led in 0..leds {
                entry(&mut table, led, 1, 1, 0, 0);
                put(&mut table, led, 0, color);
            }
        }
        EFFECT_BLINK | EFFECT_BREATHE => {
            let (kind, style) = if effect == EFFECT_BLINK {
                (2, 1)
            } else {
                (4, 2)
            };

            for led in 0..leds {
                entry(&mut table, led, kind, 2, cycle, style);
                put(&mut table, led, 0, color);
            }
        }
        EFFECT_SPECTRUM => {
            for led in 0..leds {
                entry(&mut table, led, 4, RAINBOW.len(), cycle, 3);

                for (row, &color) in RAINBOW.iter().enumerate() {
                    put(&mut table, led, row, color);
                }
            }
        }
        EFFECT_SCROLL | EFFECT_RAINBOW_SCROLL => {
            let rows = (leds * 2).saturating_sub(2);
            let style = if effect == EFFECT_SCROLL { 4 } else { 0x85 };

            for (led, &wheel) in hues.iter().enumerate() {
                let color = if effect == EFFECT_SCROLL {
                    color
                } else {
                    wheel
                };

                entry(&mut table, led, 2, rows, cycle, style);
                put(&mut table, led, led, color);

                if led != 0 {
                    put(&mut table, led, rows - led, color);
                }
            }
        }
        EFFECT_RUNNING_WATER => {
            let rows = leds * 2;

            for led in 0..leds {
                entry(&mut table, led, 2, rows, cycle, 5);

                for row in led..rows / 2 {
                    put(&mut table, led, row, color);
                }
            }
        }
        EFFECT_SLIDING => {
            for led in 0..leds {
                entry(&mut table, led, 4, leds, cycle, 0x83);

                for row in 0..leds {
                    put(&mut table, led, row, hues[(led + row) % leds]);
                }
            }
        }
        EFFECT_NEWTON_CRADLE => {
            if leds <= BALL_COUNT {
                return None;
            }

            let rows = ((leds - BALL_COUNT) * 2) as i32;
            let mid = (leds >> 1) as i32;
            let balls = BALL_COUNT as i32;

            for led in 0..leds {
                entry(&mut table, led, 2, rows as usize, cycle, 0x84);

                let led = led as i32;

                for row in 0..rows {
                    let color = if led > mid - 2 && led < mid + 2 {
                        // The three balls in the middle; they shift by one
                        // ball colour at the ends of the swing
                        let shifted = row < mid - 1 || row > rows - mid;
                        let ball = if led == mid - 1 {
                            0
                        } else if led == mid {
                            1
                        } else {
                            2
                        };

                        BALLS[ball + usize::from(shifted)]
                    } else if led < mid {
                        if led == row || led + row == rows - 1 {
                            BALLS[0]
                        } else {
                            Rgb::BLACK
                        }
                    } else if led > mid + 1 && (led - row == balls || led + row == rows - 1 + balls)
                    {
                        BALLS[3]
                    } else {
                        Rgb::BLACK
                    };

                    put(&mut table, led as usize, row as usize, color);
                }
            }
        }
        EFFECT_METEOR => {
            let stable_ms = cycle / 2;
            let latency = stable_ms / leds.max(1) as i32;

            for led in 0..leds {
                let base = led * ENTRY_SIZE;

                entry(&mut table, led, 4, 2, 0, 6);
                table[base + 6] = (stable_ms / 100) as u8;
                table[base + 7] = (stable_ms / 100) as u8;
                table[base + 9..base + 11].copy_from_slice(&latency.to_le_bytes()[..2]);
                put(&mut table, led, 0, color);
            }
        }
        _ => return None,
    }

    Some(table)
}

fn product_name(product_id: u16) -> Option<&'static str> {
    PRODUCTS
        .iter()
        .find(|(id, _)| *id == product_id)
        .map(|(_, name)| *name)
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.vendor_id == REALTEK_VID
        && product_name(node.product_id).is_some()
        && node.has_usage(USAGE_PAGE, USAGE)
}

fn build_info(node: &HidDeviceInfo, led_count: usize) -> DeviceInfo {
    let detector_name = product_name(node.product_id).unwrap_or("Realtek bridge");
    let name = if node.product.trim().is_empty() {
        detector_name.to_string()
    } else {
        node.product.trim().to_string()
    };
    let vendor = if node.manufacturer.trim().is_empty() {
        "Realtek".to_string()
    } else {
        node.manufacturer.trim().to_string()
    };

    DeviceInfo {
        id: node.stable_id(),
        name,
        vendor,
        kind: DeviceKind::Other,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("strip", led_count)],
    }
}

/// The LED count of a header, or why the device is skipped.
fn led_count(header: &Header) -> Result<usize, String> {
    match usize::try_from(header.led_count) {
        Ok(0) => Err("the strip has no LEDs".to_string()),
        Ok(count) if count <= MAX_LEDS => Ok(count),
        _ => Err(format!("implausible LED count {}", header.led_count)),
    }
}

struct RealtekBridge;

impl Driver for RealtekBridge {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_candidate(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };
            let mut bridge = Bridge { io };

            let header = match bridge.unlock().and_then(|()| bridge.header()) {
                Ok(header) => header,
                Err(err) => {
                    ctx.log(format!("{path}: no answer to the control header: {err}"));
                    continue;
                }
            };

            if !bridge.supports_openrgb() {
                ctx.log(format!("{path}: no OpenRGB sync support"));
                continue;
            }

            match led_count(&header) {
                Ok(count) => {
                    ctx.log(format!(
                        "{path}: {count} LEDs, brightness {}",
                        header.brightness >> 8
                    ));
                    devices.push(Box::new(BridgeDevice::new(
                        build_info(&node, count),
                        bridge,
                        &header,
                    )));
                }
                Err(message) => ctx.log(format!("{path}: {message}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB Realtek bridge controller (description `<vendor>Storage
/// Device`) to the id of the node its location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if !controller.description.ends_with("Storage Device") {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::check_modes;
    use std::collections::VecDeque;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    type Sent = Arc<Mutex<Vec<Vec<u8>>>>;

    /// A scripted bridge: records feature reports and answers data reads
    /// from a queue (status reads are answered with the report as is).
    struct Fake {
        sent: Sent,
        answers: VecDeque<Vec<u8>>,
        fail_status: bool,
    }

    impl Fake {
        fn new(answers: Vec<Vec<u8>>) -> (Fake, Sent) {
            let sent: Sent = Arc::default();
            let fake = Fake {
                sent: sent.clone(),
                answers: answers.into(),
                fail_status: false,
            };
            (fake, sent)
        }
    }

    impl FeatureIo for Fake {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
            self.sent.lock().unwrap().push(data.to_vec());
            Ok(data.len())
        }

        fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            if buffer[0] == END_PACKET[0] {
                return if self.fail_status {
                    Err(io::Error::from(io::ErrorKind::BrokenPipe))
                } else {
                    Ok(buffer.len())
                };
            }

            let answer = self.answers.pop_front().unwrap_or_default();
            let len = answer.len().min(buffer.len());
            buffer[..len].copy_from_slice(&answer[..len]);
            Ok(buffer.len())
        }
    }

    fn header_report(leds: i32, brightness: u16) -> Vec<u8> {
        let mut report = vec![0u8; 64];
        report[0] = 0x59;
        report[24..28].copy_from_slice(&leds.to_le_bytes());
        report[28..30].copy_from_slice(&brightness.to_le_bytes());
        report
    }

    fn header_of(leds: i32, brightness: u16) -> Header {
        let report = header_report(leds, brightness);

        Header::parse(report.as_slice().try_into().unwrap())
    }

    fn node(product_id: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw7"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: REALTEK_VID,
            product_id,
            interface_number: Some(0),
            serial: "0123456789AB".to_string(),
            name: String::new(),
            manufacturer: "Acme".to_string(),
            product: "RGB Enclosure".to_string(),
            physical_path: "usb-0000:00:14.0-5/input0".to_string(),
            usages: vec![HidUsage {
                page: USAGE_PAGE,
                usage: USAGE,
            }],
        }
    }

    #[test]
    fn channels_follow_data_length() {
        assert_eq!(data_channel(1), (0x59, 64));
        assert_eq!(data_channel(64), (0x59, 64));
        assert_eq!(data_channel(65), (0x5A, 512));
        assert_eq!(data_channel(96), (0x5A, 512));
        assert_eq!(data_channel(512), (0x5A, 512));
        assert_eq!(data_channel(513), (0x5B, 1200));
        assert_eq!(data_channel(1200), (0x5B, 1200));
        assert_eq!(data_channel(1201), (0x5C, 2048));
        assert_eq!(data_channel(2048), (0x5C, 2048));
        assert_eq!(data_channel(2049), (0x57, 4096));
        assert_eq!(data_channel(3220), (0x57, 4096));
    }

    #[test]
    fn header_fields() {
        let mut bytes = [0u8; HEADER_SIZE];
        bytes[24..28].copy_from_slice(&12i32.to_le_bytes());
        bytes[28] = 0x00;
        bytes[29] = 0x80;

        let header = Header::parse(&bytes);
        assert_eq!(header.led_count, 12);
        assert_eq!(header.brightness, 0x8000);
        assert_eq!(led_count(&header), Ok(12));
        assert!(led_count(&header_of(0, 0)).is_err());
        assert!(led_count(&header_of(-1, 0)).is_err());
        assert!(led_count(&header_of(5000, 0)).is_err());
    }

    #[test]
    fn read_exchange_layout() {
        let (fake, sent) = Fake::new(vec![header_report(7, 0xFF00)]);
        let mut bridge = Bridge { io: fake };
        let header = bridge.header().unwrap();
        let sent = sent.lock().unwrap();

        assert_eq!(header.led_count, 7);
        assert_eq!(header.brightness, 0xFF00);

        // One command block: read group 0xCC, control 2, 64 bytes
        assert_eq!(sent.len(), 1);
        let block = &sent[0];
        assert_eq!(block.len(), 31);
        assert_eq!(&block[..4], b"VSBC");
        assert_eq!(&block[4..8], &[0x78, 0x56, 0x34, 0x12]);
        assert_eq!(&block[8..12], &64i32.to_le_bytes());
        assert_eq!(block[12], 0x80);
        assert_eq!(block[14], 0x10);
        assert_eq!(block[15], 0xE2);
        assert_eq!(block[0x13], 0xCC);
        assert_eq!(block[0x14], 0x02);
        assert_eq!(&block[0x1B..0x1F], &64i32.to_le_bytes());
    }

    #[test]
    fn unlock_reads_the_magic_address() {
        let (fake, sent) = Fake::new(vec![]);
        let mut bridge = Bridge { io: fake };

        bridge.unlock().unwrap();

        let block = sent.lock().unwrap()[0].clone();
        assert_eq!(block[15], 0xE2);
        assert_eq!(block[0x13], 0x92);
        assert_eq!(&block[0x17..0x1B], &0xAC00_4000u32.to_le_bytes());
        assert_eq!(&block[8..12], &96i32.to_le_bytes());
    }

    #[test]
    fn support_check() {
        let (fake, sent) = Fake::new(vec![vec![0x59]]);
        let mut bridge = Bridge { io: fake };

        assert!(bridge.supports_openrgb());
        let block = sent.lock().unwrap()[0].clone();
        assert_eq!(&block[0x13..0x16], &[0xCC, 0x04, 0x06]);
        assert_eq!(&block[8..12], &1i32.to_le_bytes());

        let (fake, _) = Fake::new(vec![vec![0x00]]);
        assert!(!Bridge { io: fake }.supports_openrgb());

        let (mut fake, _) = Fake::new(vec![vec![0x59]]);
        fake.fail_status = true;
        assert!(!Bridge { io: fake }.supports_openrgb());
    }

    #[test]
    fn app_control_exchange() {
        let (fake, sent) = Fake::new(vec![]);
        let mut bridge = Bridge { io: fake };

        bridge.set_app_control(true).unwrap();

        let sent = sent.lock().unwrap();
        // Block, data report (id only) and nothing else
        assert_eq!(sent.len(), 2);
        assert_eq!(sent[0][15], 0xE3);
        assert_eq!(&sent[0][0x13..0x16], &[0x4C, 0x01, 0x01]);
        assert_eq!(sent[0][4], 1);
        assert_eq!(&sent[0][8..12], &1i32.to_le_bytes());
        assert_eq!(sent[1].len(), 64);
        assert_eq!(sent[1][0], 0x59);
        assert!(sent[1][1..].iter().all(|&b| b == 0));
    }

    #[test]
    fn direct_exchange_moves_the_first_byte_into_the_tag() {
        let (fake, sent) = Fake::new(vec![]);
        let mut bridge = Bridge { io: fake };
        let colors = [Rgb::new(0x11, 0x22, 0x33), Rgb::new(0x44, 0x55, 0x66)];

        bridge.set_direct(&colors).unwrap();

        let sent = sent.lock().unwrap();
        assert_eq!(sent.len(), 2);

        let block = &sent[0];
        assert_eq!(block[15], 0xE3);
        assert_eq!(&block[0x13..0x16], &[0x4C, 0x03, 0x06]);
        assert_eq!(&block[0x17..0x1B], &2u32.to_le_bytes());
        assert_eq!(&block[8..12], &6i32.to_le_bytes());
        assert_eq!(&block[0x1B..0x1F], &6i32.to_le_bytes());
        assert_eq!(block[4], 0x11);

        let report = &sent[1];
        assert_eq!(report.len(), 64);
        assert_eq!(&report[..6], &[0x59, 0x22, 0x33, 0x44, 0x55, 0x66]);
    }

    #[test]
    fn long_strips_use_a_bigger_channel() {
        let (fake, sent) = Fake::new(vec![]);
        let mut bridge = Bridge { io: fake };

        bridge.set_direct(&[Rgb::WHITE; 30]).unwrap();

        let sent = sent.lock().unwrap();
        assert_eq!(sent[1].len(), 512);
        assert_eq!(sent[1][0], 0x5A);
        assert_eq!(&sent[0][8..12], &90i32.to_le_bytes());
    }

    #[test]
    fn device_claims_control_then_writes() {
        let (fake, sent) = Fake::new(vec![]);
        let mut device = BridgeDevice::new(
            build_info(&node(0x9210), 3),
            Bridge { io: fake },
            &header_of(3, 0x8000),
        );

        assert!(device.set_colors(&[Rgb::BLACK; 2]).is_err());
        assert!(sent.lock().unwrap().is_empty());

        device.set_colors(&[Rgb::new(1, 2, 3); 3]).unwrap();

        let sent = sent.lock().unwrap();
        assert_eq!(sent.len(), 4);
        assert_eq!(&sent[0][0x13..0x16], &[0x4C, 0x01, 0x01]);
        assert_eq!(&sent[2][0x13..0x16], &[0x4C, 0x03, 0x06]);
    }

    #[test]
    fn failing_status_report_fails_the_write() {
        let (mut fake, _) = Fake::new(vec![]);
        fake.fail_status = true;
        let mut device = BridgeDevice::new(
            build_info(&node(0x9210), 1),
            Bridge { io: fake },
            &header_of(1, 0x8000),
        );

        assert!(device.set_colors(&[Rgb::WHITE]).is_err());
    }

    #[test]
    fn detection_filter_and_info() {
        for pid in [0x9220, 0x9201, 0x9210] {
            assert!(is_candidate(&node(pid)));
        }

        assert!(!is_candidate(&node(0x9211)));

        let mut other_usage = node(0x9210);
        other_usage.usages = vec![HidUsage {
            page: 0xFF00,
            usage: 2,
        }];
        assert!(!is_candidate(&other_usage));

        let mut other_vendor = node(0x9210);
        other_vendor.vendor_id = 0x0BDB;
        assert!(!is_candidate(&other_vendor));

        let info = build_info(&node(0x9201), 8);
        assert_eq!(info.name, "RGB Enclosure");
        assert_eq!(info.vendor, "Acme");
        assert_eq!(info.kind, DeviceKind::Other);
        assert_eq!(info.id, "hid:0bda:9201:0123456789AB");
        assert_eq!(info.led_count(), 8);

        let mut unnamed = node(0x9220);
        unnamed.product.clear();
        unnamed.manufacturer.clear();
        let info = build_info(&unnamed, 1);
        assert_eq!(info.name, "RTL9220");
        assert_eq!(info.vendor, "Realtek");
    }

    /// A device with `leds` LEDs whose header says `percent` brightness.
    fn mode_device(leds: usize, percent: u8) -> (BridgeDevice<Fake>, Sent) {
        let (fake, sent) = Fake::new(vec![]);
        let header = header_of(leds as i32, u16::from(percent) << 8);
        let device = BridgeDevice::new(
            build_info(&node(0x9210), leds),
            Bridge { io: fake },
            &header,
        );

        (device, sent)
    }

    fn mode_index(device: &BridgeDevice<Fake>, name: &str) -> usize {
        crate::mode::find_mode(&device.modes(), name).unwrap()
    }

    /// The settings the mode starts with, with a colour and a speed.
    fn settings_of(device: &BridgeDevice<Fake>, name: &str) -> ModeSettings {
        let mode = &device.modes()[mode_index(device, name)];
        let mut settings = mode.defaults.clone();

        if mode.has_mode_colors() {
            settings.colors = vec![Rgb::new(1, 2, 3)];
        }

        settings
    }

    #[test]
    fn mode_lists_match_openrgb() {
        let (device, _) = mode_device(8, 200);
        let modes = device.modes();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert_eq!(
            names,
            [
                "Direct",
                "Static",
                "Blink",
                "Breathing",
                "Spectrum",
                "Scroll",
                "Rainbow Scroll",
                "Running Water",
                "Sliding",
                "Newton Cradle",
                "Meteor"
            ]
        );
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            (0..=10).collect::<Vec<u32>>()
        );
        assert!(check_modes(&modes).is_empty());

        for mode in &modes {
            assert!(mode.has_brightness());
            assert_eq!((mode.brightness_min, mode.brightness_max), (0, 255));
            // The brightness the header reported
            assert_eq!(mode.defaults.brightness, 200);
        }

        let direct = &modes[0];
        assert!(!direct.has_speed());
        assert_eq!(direct.defaults.color_mode, ColorMode::PerLed);

        let static_mode = &modes[1];
        assert!(!static_mode.has_speed());
        assert_eq!(static_mode.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!((static_mode.colors_min, static_mode.colors_max), (1, 1));
        assert_eq!(static_mode.defaults.colors, [Rgb::BLACK]);

        for name in ["Blink", "Breathing", "Scroll", "Running Water", "Meteor"] {
            let mode = &modes[mode_index(&device, name)];
            assert!(mode.has_mode_colors(), "{name}");
            assert_eq!((mode.speed_min, mode.speed_max), (1, 100));
            assert_eq!(mode.defaults.speed, 50);
        }

        for name in ["Spectrum", "Rainbow Scroll", "Sliding", "Newton Cradle"] {
            let mode = &modes[mode_index(&device, name)];
            assert!(!mode.has_mode_colors(), "{name}");
            assert!(mode.has_speed());
            assert_eq!(mode.defaults.color_mode, ColorMode::None);
        }
    }

    #[test]
    fn long_strips_only_get_direct() {
        for leds in [21, 100] {
            let (device, _) = mode_device(leds, 100);
            let modes = device.modes();

            assert_eq!(modes.len(), 1);
            assert_eq!(modes[0].name, "Direct");
            assert!(check_modes(&modes).is_empty());
        }

        let (device, _) = mode_device(20, 100);
        assert_eq!(device.modes().len(), 11);
    }

    #[test]
    fn cycle_follows_the_speed() {
        assert_eq!(cycle_ms(1), 9902);
        assert_eq!(cycle_ms(50), 5100);
        assert_eq!(cycle_ms(100), 200);
    }

    #[test]
    fn static_effect_writes_table_then_hands_over() {
        let (mut device, sent) = mode_device(3, 100);
        let settings = settings_of(&device, "Static");
        let index = mode_index(&device, "Static");

        device.set_mode(index, &settings, &[Rgb::BLACK; 3]).unwrap();

        let sent = sent.lock().unwrap();
        // The brightness is the one of the header: no header write
        assert_eq!(sent.len(), 4);

        let block = &sent[0];
        assert_eq!(block[15], 0xE3);
        assert_eq!(&block[0x13..0x16], &[0x4C, 0x02, 0x00]);
        assert_eq!(&block[0x17..0x1B], &64u32.to_le_bytes());
        assert_eq!(&block[8..12], &3220i32.to_le_bytes());
        // The first table byte (kind 1) travels in the tag
        assert_eq!(block[4], 1);

        let table = &sent[1];
        assert_eq!(table.len(), 4096);
        assert_eq!(table[0], 0x57);
        for led in 0..3 {
            let base = led * 161;

            if led > 0 {
                assert_eq!(&table[base..base + 2], &[1, 1]);
            }
            assert_eq!(&table[base + 32..base + 35], &[1, 2, 3]);
            assert_eq!(&table[base + 35..base + 38], &[0, 0, 0]);
        }
        assert_eq!(table[3 * 161], 0);

        // Back to the firmware
        assert_eq!(&sent[2][0x13..0x16], &[0x4C, 0x01, 0x00]);
        assert_eq!(sent[2][4], 0);
        assert_eq!(sent[3].len(), 64);
        assert_eq!(sent[3][0], 0x59);
    }

    #[test]
    fn brightness_rewrites_the_header_once() {
        let (mut device, sent) = mode_device(3, 100);
        let mut settings = settings_of(&device, "Blink");
        let index = mode_index(&device, "Blink");

        settings.brightness = 200;
        settings.speed = 100;
        device.set_mode(index, &settings, &[Rgb::BLACK; 3]).unwrap();

        {
            let sent = sent.lock().unwrap();
            assert_eq!(sent.len(), 6);

            // The header: group 4C 02 without an offset, 64 bytes
            let block = &sent[0];
            assert_eq!(&block[0x13..0x16], &[0x4C, 0x02, 0x00]);
            assert_eq!(&block[0x17..0x1B], &[0, 0, 0, 0]);
            assert_eq!(&block[8..12], &64i32.to_le_bytes());
            // Led count and the rest of the header stay, the brightness
            // is 200 in the high byte
            let header = &sent[1];
            assert_eq!(header.len(), 64);
            assert_eq!(header[0], 0x59);
            assert_eq!(&header[24..28], &3i32.to_le_bytes());
            assert_eq!(&header[28..30], &[0x00, 200]);

            // The table: kind 2, two rows, cycle 200 ms, style 1
            let table = &sent[3];
            assert_eq!(&table[1..9], &[2, 200, 0, 0, 0, 0, 0, 1]);
            assert_eq!(table[0], 0x57);
            assert_eq!(sent[2][4], 2);
            assert_eq!(&table[32..35], &[1, 2, 3]);
            assert_eq!(&table[35..38], &[0, 0, 0]);
        }

        // The same brightness again: only the table and the hand-over
        device.set_mode(index, &settings, &[Rgb::BLACK; 3]).unwrap();
        assert_eq!(sent.lock().unwrap().len(), 10);
    }

    #[test]
    fn direct_mode_is_set_colors_plus_brightness() {
        let (mut device, sent) = mode_device(2, 100);
        let colors = [Rgb::new(9, 8, 7), Rgb::new(6, 5, 4)];
        let mut settings = settings_of(&device, "Direct");

        device.set_mode(0, &settings, &colors).unwrap();
        assert_eq!(sent.lock().unwrap().len(), 4);

        settings.brightness = 40;
        device.set_mode(0, &settings, &colors).unwrap();

        let sent = sent.lock().unwrap();
        assert_eq!(sent.len(), 4 + 6);
        // App control, header with the brightness, colours
        assert_eq!(&sent[4][0x13..0x16], &[0x4C, 0x01, 0x01]);
        assert_eq!(&sent[6][0x13..0x16], &[0x4C, 0x02, 0x00]);
        assert_eq!(&sent[7][28..30], &[0x00, 40]);
        assert_eq!(&sent[8][0x13..0x16], &[0x4C, 0x03, 0x06]);
        assert_eq!(&sent[9][..6], &[0x59, 8, 7, 6, 5, 4]);
        assert_eq!(sent[8][4], 9);
    }

    #[test]
    fn set_colors_after_mode_claims_the_strip_at_the_detected_brightness() {
        let colors = [Rgb::new(9, 8, 7), Rgb::new(6, 5, 4)];

        let (mut fresh, fresh_sent) = mode_device(2, 100);
        fresh.set_colors(&colors).unwrap();
        let expected = std::mem::take(&mut *fresh_sent.lock().unwrap());
        // App control on, then the colours
        assert_eq!(expected.len(), 4);

        let modes = fresh.modes();
        let (mut device, sent) = mode_device(2, 100);

        for mode in &modes {
            // A dim mode (Direct included), then the colours
            let mut settings = settings_of(&device, &mode.name);
            settings.brightness = 40;
            let index = mode_index(&device, &mode.name);
            device.set_mode(index, &settings, &colors).unwrap();
            sent.lock().unwrap().clear();

            device.set_colors(&colors).unwrap();
            let sent_now = std::mem::take(&mut *sent.lock().unwrap());

            // App control on (ends the effect), the header with the
            // detected brightness, then the colours
            assert_eq!(
                &sent_now[0][0x13..0x16],
                &[0x4C, 0x01, 0x01],
                "{}",
                mode.name
            );
            assert_eq!(
                &sent_now[2][0x13..0x16],
                &[0x4C, 0x02, 0x00],
                "{}",
                mode.name
            );
            assert_eq!(&sent_now[3][28..30], &[0x00, 100], "{}", mode.name);
            assert_eq!(sent_now[4..], expected[2..], "{}", mode.name);
            assert_eq!(sent_now[..2], expected[..2], "{}", mode.name);

            // Now the strip is at the detected brightness: nothing to restore
            device.set_colors(&colors).unwrap();
            assert_eq!(std::mem::take(&mut *sent.lock().unwrap()), expected);
        }
    }

    #[test]
    fn wrong_colour_count_and_index_are_errors() {
        let (mut device, sent) = mode_device(2, 100);
        let settings = settings_of(&device, "Direct");

        assert!(device.set_mode(0, &settings, &[Rgb::BLACK]).is_err());
        assert!(device.set_mode(11, &settings, &[Rgb::BLACK; 2]).is_err());
        assert!(sent.lock().unwrap().is_empty());
    }

    #[test]
    fn spectrum_rows_follow_the_rainbow_table() {
        let table = effect_table(EFFECT_SPECTRUM, 2, 5100, Rgb::BLACK).unwrap();

        assert_eq!(table.len(), CTL_DATA_SIZE);
        assert_eq!(&table[..9], &[4, 6, 0xEC, 0x13, 0, 0, 0, 0, 3]);
        assert_eq!(&table[32..35], &[255, 0, 0]);
        assert_eq!(&table[35..38], &[255, 0x50, 0]);
        assert_eq!(&table[38..41], &[255, 0x80, 0]);
        assert_eq!(&table[41..44], &[0, 255, 0]);
        assert_eq!(&table[44..47], &[0, 0, 255]);
        assert_eq!(&table[47..50], &[0x80, 0, 255]);
        assert_eq!(&table[50..53], &[0, 0, 0]);
        assert_eq!(&table[161..170], &table[..9]);
    }

    #[test]
    fn scroll_mirrors_the_colour_around_the_strip() {
        let color = Rgb::new(10, 20, 30);
        let table = effect_table(EFFECT_SCROLL, 4, 1000, color).unwrap();

        // Six rows; LED 0 lights row 0, LED 1 rows 1 and 5, LED 3 row 3
        assert_eq!(&table[..9], &[2, 6, 0xE8, 0x03, 0, 0, 0, 0, 4]);

        let at = |led: usize, row: usize| led * 161 + row * 3 + 32;
        for (led, rows) in [(0, vec![0]), (1, vec![1, 5]), (2, vec![2, 4]), (3, vec![3])] {
            for row in 0..6 {
                let lit = table[at(led, row)..at(led, row) + 3] == [10, 20, 30];
                assert_eq!(lit, rows.contains(&row), "led {led} row {row}");
            }
        }
    }

    #[test]
    fn rainbow_effects_use_the_colour_wheel() {
        let wheel = |led: usize| {
            hsv_to_rgb(Hsv {
                hue: led as u32 * 90,
                saturation: 255,
                value: 255,
            })
        };

        assert_eq!(wheel(0), Rgb::new(255, 0, 0));
        assert_eq!(wheel(1), Rgb::new(127, 255, 0));

        let at = |led: usize, row: usize| led * 161 + row * 3 + 32;
        let sliding = effect_table(EFFECT_SLIDING, 4, 1000, Rgb::BLACK).unwrap();

        assert_eq!(&sliding[..9], &[4, 4, 0xE8, 0x03, 0, 0, 0, 0, 0x83]);
        for led in 0..4 {
            for row in 0..4 {
                let color = wheel((led + row) % 4);
                let start = at(led, row);

                assert_eq!(&sliding[start..start + 3], &[color.r, color.g, color.b]);
            }
        }

        let scroll = effect_table(EFFECT_RAINBOW_SCROLL, 4, 1000, Rgb::BLACK).unwrap();

        assert_eq!(scroll[8], 0x85);
        assert_eq!(scroll[1], 6);
        // LED 1 shows its own colour in rows 1 and 5
        let color = wheel(1);
        for row in [1, 5] {
            let start = at(1, row);

            assert_eq!(&scroll[start..start + 3], &[color.r, color.g, color.b]);
        }
    }

    #[test]
    fn running_water_and_meteor_tables() {
        let color = Rgb::new(7, 8, 9);
        let water = effect_table(EFFECT_RUNNING_WATER, 3, 2000, color).unwrap();
        let at = |led: usize, row: usize| led * 161 + row * 3 + 32;

        // Six rows, the colour from the LED's own row up to the third
        assert_eq!(&water[..2], &[2, 6]);
        assert_eq!(water[8], 5);
        assert_eq!(&water[161..163], &[2, 6]);
        for led in 0..3 {
            for row in 0..6 {
                let lit = water[at(led, row)..at(led, row) + 3] == [7, 8, 9];
                assert_eq!(lit, row >= led && row < 3, "led {led} row {row}");
            }
        }

        let meteor = effect_table(EFFECT_METEOR, 3, 5100, color).unwrap();

        // Stable time 2550 ms (25 in units of 100 ms), latency 850 ms
        assert_eq!(&meteor[..2], &[4, 2]);
        assert_eq!(&meteor[2..6], &[0, 0, 0, 0]);
        assert_eq!(&meteor[6..9], &[25, 25, 6]);
        assert_eq!(&meteor[9..11], &850u16.to_le_bytes());
        assert_eq!(&meteor[32..35], &[7, 8, 9]);
        assert_eq!(&meteor[161 + 6..161 + 9], &[25, 25, 6]);
        assert_eq!(&meteor[2 * 161 + 32..2 * 161 + 35], &[7, 8, 9]);
    }

    #[test]
    fn newton_cradle_needs_more_than_three_leds() {
        assert!(effect_table(EFFECT_NEWTON_CRADLE, 3, 1000, Rgb::BLACK).is_none());

        let (mut device, sent) = mode_device(3, 100);
        let index = mode_index(&device, "Newton Cradle");
        let settings = settings_of(&device, "Newton Cradle");

        // OpenRGB writes no table, only the hand-over
        device.set_mode(index, &settings, &[Rgb::BLACK; 3]).unwrap();
        assert_eq!(sent.lock().unwrap().len(), 2);
        assert_eq!(&sent.lock().unwrap()[0][0x13..0x16], &[0x4C, 0x01, 0x00]);

        let table = effect_table(EFFECT_NEWTON_CRADLE, 8, 1000, Rgb::BLACK).unwrap();
        let at = |led: usize, row: usize| led * 161 + row * 3 + 32;
        let color = |led: usize, row: usize| table[at(led, row)..at(led, row) + 3].to_vec();

        // Ten rows, mid LED 4
        assert_eq!(&table[..2], &[2, 10]);
        assert_eq!(table[8], 0x84);
        // The three balls in the middle
        assert_eq!(color(3, 0), [255, 0, 0]);
        assert_eq!(color(3, 3), [255, 0x80, 0]);
        assert_eq!(color(4, 0), [0, 255, 0]);
        assert_eq!(color(4, 3), [255, 0, 0]);
        assert_eq!(color(5, 7), [0, 0, 255]);
        assert_eq!(color(5, 3), [0, 255, 0]);
        // The ball that swings in from the first LEDs and the one from the
        // last ones
        assert_eq!(color(0, 0), [255, 0x80, 0]);
        assert_eq!(color(0, 9), [255, 0x80, 0]);
        assert_eq!(color(0, 1), [0, 0, 0]);
        assert_eq!(color(7, 4), [0, 0, 255]);
        assert_eq!(color(7, 5), [0, 0, 255]);
        assert_eq!(color(7, 6), [0, 0, 0]);
    }

    #[test]
    fn hsv_matches_openrgb() {
        let grey = rgb_to_hsv(Rgb::new(100, 100, 100));
        assert_eq!(grey.saturation, 0);
        assert_eq!(grey.value, 100);
        assert_eq!(hsv_to_rgb(grey), Rgb::new(100, 100, 100));

        let red = rgb_to_hsv(Rgb::new(255, 0, 0));
        assert_eq!((red.hue, red.saturation, red.value), (0, 255, 255));

        let blue = rgb_to_hsv(Rgb::new(0, 0, 255));
        assert_eq!((blue.hue, blue.saturation, blue.value), (240, 255, 255));
        assert_eq!(hsv_to_rgb(blue), Rgb::new(0, 0, 255));

        let magenta = rgb_to_hsv(Rgb::new(255, 0, 128));
        assert_eq!(magenta.hue, 330);

        assert_eq!(
            hsv_to_rgb(Hsv {
                hue: 180,
                saturation: 255,
                value: 255
            }),
            Rgb::new(0, 255, 255)
        );
    }

    #[test]
    fn driver_name() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        assert_eq!(names, ["realtek_bridge"]);
    }
}
