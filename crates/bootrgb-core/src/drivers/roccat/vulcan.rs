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

use std::time::Duration;

use super::vulcan_layouts::{self, LayoutTable};
use super::{io_error, wait_until_ready, Io, Registration, DRIVER_NAME, VENDOR};
use crate::detect::DetectContext;
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;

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
            wait_until_ready(
                self.ctrl.as_mut(),
                self.params.ready_len,
                Duration::from_millis(25),
            );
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
}

#[cfg(test)]
mod tests {
    use super::super::tests::{node, FakeIo, Log};
    use super::super::{registration_for, ROCCAT_VID, TURTLE_BEACH_VID};
    use super::*;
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
            ctrl: Box::new(FakeIo {
                log: ctrl_log.clone(),
            }),
            led: Box::new(FakeIo {
                log: led_log.clone(),
            }),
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
}
