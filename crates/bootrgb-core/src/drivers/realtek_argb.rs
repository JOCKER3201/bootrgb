// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Realtek USB ARGB controllers (RTL9209 "HID to SCSI" bridge, USB
//! `0BDA:9209`) that drive up to five addressable RGB groups, found on
//! several vendors' ARGB hubs and cases.
//!
//! Ported from OpenRGB 1.1 `Controllers/RealtekARGBController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! feature-report transport `usb_hid_ioctl`, the vendor commands, the zone
//! discovery from the device's configuration block and the Direct and
//! Static colour paths.
//!
//! Detector, as `REGISTER_HID_DETECTOR_PU("RTL9209", ..., 0x0BDA, 0x9209,
//! 0xFF00, 0x0001)`: vendor/product id and a collection with usage page
//! 0xFF00, usage 1 (no interface number check). One detector.
//!
//! # Protocol
//!
//! Every transfer is a SCSI-like tunnel made of feature reports: a 31 byte
//! command block (report id 0x56, `VSBC`), the data stage in a report whose
//! id and size depend on the payload length (0x59/64, 0x5A/512, 0x5B/1200,
//! 0x5C/2048, else 0x57/4096) and a 13 byte status report (id 0x58). The
//! first payload byte travels in the command block (offset 4) because the
//! data report's first byte is its id. Colours are sent as R, G, B bytes.
//! Group `n`'s zone is "ARGB Strip n" in the order of the enabled groups.
//!
//! # Detection
//!
//! Detection only reads: the "write unlock" request (a flash *read* at
//! 0xAC004000, as in OpenRGB), the 80 byte control header, the five 96 byte
//! group blocks, then the "supports OpenRGB sync" query (command 0xCC 0x04).
//! The device is only used when the last one answers non-zero. The
//! configuration block (group enable/fixed masks, product name flag) and the
//! firmware version are read afterwards.
//!
//! # Differences from OpenRGB (all on the safe side)
//!
//! - OpenRGB's constructor also sends `set_appctl(group, firmware)` for all
//!   five groups before it asks whether the device is supported. bootrgb
//!   sends nothing that writes during detection; control is claimed per
//!   group when colours are written.
//! - Dropping the device does *not* hand the groups back to the firmware
//!   (OpenRGB's destructor does), so the colours stay after the process
//!   exits. A uniform zone is therefore shown with the firmware's Static
//!   effect (effect 1, "Always on": group block + header written to RAM,
//!   firmware control), which the controller keeps by itself; only a zone
//!   with different colours uses the Direct (software control) path, which
//!   may fall back to the firmware's own effect when the host goes away.
//! - Direct brightness is 255 like OpenRGB's default, written to the
//!   control header (RAM) only.
//! - Resizing a group (`set_argb_num`) writes the configuration to the
//!   controller's flash and reboots it; this is never done. Zones report
//!   the LED count stored in the device. OpenRGB lists unconfigured groups
//!   with 0 LEDs on the first run; here they show what the device stores.
//!
//! Skipped: the keepalive/rescan thread and `device_reboot` (both only
//! belong to the flash resize path).
//!
//! # Modes
//!
//! The 17 modes of `RGBController_RealtekARGB::SetupModes` (Direct, Static,
//! Blink, Breathing, Spectrum, Scroll, Rainbow Scroll, Running Water,
//! Sliding, Wide Sliding, Rainbow Sliding, Rainbow Fade Sliding, Newton
//! Cradle, Meteor, ZigZag, Starry Night, Stack), all with a brightness of
//! 0-255. Their initial brightness is the one the device reported for group 0
//! during detection (`argbctl_hdr` byte 43), and the effect colours start
//! black as in OpenRGB. An effect is `set_argb_effect` for every zone with
//! LEDs: the colours, the effect id, the cycle time (speed 1-100 mapped to
//! 10000-200 ms), ramp and stable time 0, the sub command (1 with the
//! "right" direction or random colours), then the header with the
//! brightness, the group block and the hand-over to the firmware. All of it
//! goes to the controller's RAM; nothing is saved. Direct is the colour
//! path of [`Device::set_colors`] at the mode's brightness (OpenRGB has no
//! automatic-save flag on any mode). OpenRGB's `DeviceUpdateMode` sends
//! nothing for Direct either; the colours follow.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VID: u16 = 0x0BDA;
const PID: u16 = 0x9209;
const USAGE_PAGE: u16 = 0xFF00;
const USAGE: u16 = 0x0001;

const GROUPS: usize = 5;
const SYNC_METHOD_OPENRGB: u8 = 6;
const COLOR_DEPTH: usize = 3;

const HEADER_LEN: usize = 80;
const GROUP_LEN: usize = 96;
const CUSTOM_LEN: usize = 16;

const CMD_LEN: usize = 31;
const END_LEN: usize = 13;
const MAX_DATA_LEN: usize = 4096;

/// Command block of a write (`hid_set_packet`).
const SET_PACKET: [u8; CMD_LEN] = [
    0x56, 0x53, 0x42, 0x43, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0xE3,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];
/// Command block of a read (`hid_get_packet`).
const GET_PACKET: [u8; CMD_LEN] = [
    0x56, 0x53, 0x42, 0x43, 0x78, 0x56, 0x34, 0x12, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x10, 0xE2,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];
/// Status report requested after every transfer (`hid_end_packet`).
const END_PACKET: [u8; END_LEN] = [
    0x58, 0x53, 0x42, 0x53, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];

/// Offsets inside the command block.
const CMD_OPCODE: usize = 0x13;
const CMD_SUB: usize = 0x14;
const CMD_ARG0: usize = 0x15;
const CMD_ARG1: usize = 0x16;
const CMD_ARG_U32: usize = 0x17;

const OP_READ_FLASH: u8 = 0x92;
const OP_FIRMWARE: u8 = 0xA5;
const OP_UUID: u8 = 0xC3;
const OP_GET_ARGB: u8 = 0xCC;
const OP_SET_ARGB: u8 = 0x4C;

const SUB_CONTROL: u8 = 0x01;
const SUB_BLOCK: u8 = 0x02;
const SUB_DIRECT: u8 = 0x03;
const SUB_SUPPORT: u8 = 0x04;

/// Flash address of the configuration block.
const CONFIG_ADDR: u32 = 0xAC00_4000;
/// The configuration block is read through a 2 KiB window.
const CONFIG_READ_LEN: usize = MAX_DATA_LEN;
const CONFIG_READ_OFFSET: usize = 0x800;
/// Position of the 16 byte custom LED record inside the configuration read.
const CONFIG_CUSTOM_AT: usize = 70;

const CTL_FW: u8 = 0;
const CTL_APP: u8 = 1;

const EFFECT_NULL: u16 = 0;
const EFFECT_ALWAYS_ON: u16 = 1;
const EFFECT_BLINK: u16 = 2;
const EFFECT_BREATH: u16 = 3;
const EFFECT_SPECTRUM: u16 = 4;
const EFFECT_SCROLL: u16 = 5;
const EFFECT_RAINBOW_SCROLL: u16 = 6;
const EFFECT_RUNNING_WATER: u16 = 7;
const EFFECT_SLIDING: u16 = 8;
const EFFECT_NEWTON_CRADLE: u16 = 9;
const EFFECT_METEOR: u16 = 10;
const EFFECT_RAINBOW_SLIDING: u16 = 11;
const EFFECT_RAINBOW_FADE_SLIDING: u16 = 12;
const EFFECT_WIDE_SLIDING: u16 = 13;
const EFFECT_ZIGZAG: u16 = 16;
const EFFECT_STARRY_NIGHT: u16 = 17;
const EFFECT_STACK: u16 = 18;

const SPEED_MIN: u32 = 1;
const SPEED_NORMAL: u32 = 50;
const SPEED_MAX: u32 = 100;
const CYCLE_MIN_MS: u32 = 200;
const CYCLE_MAX_MS: u32 = 10000;

/// Header: LED count of group `n` at `32 + 2n`, brightness at `42 + 2n`
/// (little-endian u16, the brightness in the high byte).
const HEADER_COUNT_AT: usize = 32;
const HEADER_BRIGHTNESS_AT: usize = 42;
const FULL_BRIGHTNESS_BYTE: u8 = 0xFF;

/// Product-name flag value that makes the name "<manufacturer><IC uuid>".
const CUSTOM_NAME_MANUFACTURER_UUID: u8 = 1;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(RealtekArgb)]
}

/// Feature report I/O, so the protocol can be tested without hardware.
trait Feature: Send {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize>;
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
}

impl Feature for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
        self.send_feature_report(data)
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }
}

/// Report id and size of the data stage for a payload of `data_len` bytes
/// (`usb_hid_get_report`).
fn data_report(data_len: usize) -> (u8, usize) {
    match data_len {
        0..=64 => (0x59, 64),
        65..=512 => (0x5A, 512),
        513..=1200 => (0x5B, 1200),
        1201..=2048 => (0x5C, 2048),
        _ => (0x57, 4096),
    }
}

fn command(base: &[u8; CMD_LEN], opcode: u8, sub: u8) -> [u8; CMD_LEN] {
    let mut packet = *base;
    packet[CMD_OPCODE] = opcode;
    packet[CMD_SUB] = sub;
    packet
}

fn put_u32(packet: &mut [u8; CMD_LEN], at: usize, value: u32) {
    packet[at..at + 4].copy_from_slice(&value.to_le_bytes());
}

fn io_error(what: &str, source: io::Error) -> Error {
    Error::io(format!("Realtek ARGB {what}"), source)
}

struct Link {
    io: Box<dyn Feature>,
}

impl Link {
    /// One tunnelled transfer (`usb_hid_ioctl`). For a read `data` receives
    /// `data.len()` bytes starting at `offset` of the data report; for a
    /// write `data` is the payload.
    fn transfer(
        &mut self,
        mut packet: [u8; CMD_LEN],
        data: &mut [u8],
        offset: usize,
        input: bool,
        what: &str,
    ) -> Result<(), Error> {
        let data_len = data.len();

        if data_len > MAX_DATA_LEN {
            return Err(Error::protocol(format!(
                "Realtek ARGB {what}: {data_len} bytes do not fit a report"
            )));
        }

        let (report_id, report_len) = data_report(data_len);

        if !input && data_len > 0 {
            packet[0x04] = data[0];
        }

        let length = (data_len as i32).to_le_bytes();
        packet[0x08..0x0C].copy_from_slice(&length);
        packet[0x1B..0x1F].copy_from_slice(&length);

        self.io
            .send_feature(&packet)
            .map_err(|err| io_error(what, err))?;

        let mut report = vec![0u8; report_len + offset];

        if !input {
            report[..data_len].copy_from_slice(data);
        }

        report[0] = report_id;

        if input {
            self.io
                .get_feature(&mut report[..report_len])
                .map_err(|err| io_error(what, err))?;

            for (index, byte) in data.iter_mut().enumerate() {
                *byte = report.get(offset + index).copied().unwrap_or(0);
            }
        } else {
            self.io
                .send_feature(&report[..report_len])
                .map_err(|err| io_error(what, err))?;
        }

        let mut status = END_PACKET;
        self.io
            .get_feature(&mut status)
            .map_err(|err| io_error(what, err))?;
        Ok(())
    }

    fn read(&mut self, packet: [u8; CMD_LEN], data: &mut [u8], what: &str) -> Result<(), Error> {
        self.transfer(packet, data, 0, true, what)
    }

    fn write(&mut self, packet: [u8; CMD_LEN], data: &mut [u8], what: &str) -> Result<(), Error> {
        self.transfer(packet, data, 0, false, what)
    }

    /// `set_write_unlock`: a read of the configuration block's flash page.
    fn unlock(&mut self) -> Result<(), Error> {
        let mut packet = command(&GET_PACKET, OP_READ_FLASH, 0);
        put_u32(&mut packet, CMD_ARG_U32, CONFIG_ADDR);
        self.read(packet, &mut [0u8; GROUP_LEN], "unlock")
    }

    /// `get_support_openrgb`: non-zero when the firmware offers the OpenRGB
    /// sync method.
    fn supported(&mut self) -> Result<bool, Error> {
        let mut packet = command(&GET_PACKET, OP_GET_ARGB, SUB_SUPPORT);
        packet[CMD_ARG0] = SYNC_METHOD_OPENRGB;
        let mut answer = [0u8; 1];
        self.read(packet, &mut answer, "support query")?;
        Ok(answer[0] != 0)
    }

    fn read_header(&mut self) -> Result<[u8; HEADER_LEN], Error> {
        let packet = command(&GET_PACKET, OP_GET_ARGB, SUB_BLOCK);
        let mut header = [0u8; HEADER_LEN];
        self.read(packet, &mut header, "header read")?;
        Ok(header)
    }

    fn read_group(&mut self, group: usize) -> Result<[u8; GROUP_LEN], Error> {
        let mut packet = command(&GET_PACKET, OP_GET_ARGB, SUB_BLOCK);
        put_u32(&mut packet, CMD_ARG_U32, group_offset(group));
        let mut block = [0u8; GROUP_LEN];
        self.read(packet, &mut block, "group read")?;
        Ok(block)
    }

    /// `get_custled`: the 16 byte record at offset 70 of the configuration
    /// read (byte 4 = groups with a fixed size, byte 5 = enabled groups,
    /// byte 6 = product name flag).
    fn read_custom(&mut self) -> Result<[u8; CUSTOM_LEN], Error> {
        let mut packet = command(&GET_PACKET, OP_READ_FLASH, 0);
        put_u32(&mut packet, CMD_ARG_U32, CONFIG_ADDR);
        let mut data = vec![0u8; CONFIG_READ_LEN];
        self.transfer(
            packet,
            &mut data,
            CONFIG_READ_OFFSET,
            true,
            "configuration read",
        )?;

        let mut custom = [0u8; CUSTOM_LEN];
        custom.copy_from_slice(&data[CONFIG_CUSTOM_AT..CONFIG_CUSTOM_AT + CUSTOM_LEN]);
        Ok(custom)
    }

    fn read_u32s<const N: usize>(&mut self, opcode: u8, what: &str) -> Result<[u32; N], Error> {
        let packet = command(&GET_PACKET, opcode, 0);
        let mut data = vec![0u8; N * 4];
        self.read(packet, &mut data, what)?;

        let mut values = [0u32; N];

        for (index, value) in values.iter_mut().enumerate() {
            let at = index * 4;
            *value = u32::from_le_bytes([data[at], data[at + 1], data[at + 2], data[at + 3]]);
        }

        Ok(values)
    }

    fn write_header(&mut self, header: &[u8; HEADER_LEN]) -> Result<(), Error> {
        let packet = command(&SET_PACKET, OP_SET_ARGB, SUB_BLOCK);
        let mut data = *header;
        self.write(packet, &mut data, "header write")
    }

    fn write_group(&mut self, group: usize, block: &[u8; GROUP_LEN]) -> Result<(), Error> {
        let mut packet = command(&SET_PACKET, OP_SET_ARGB, SUB_BLOCK);
        put_u32(&mut packet, CMD_ARG_U32, group_offset(group));
        let mut data = *block;
        self.write(packet, &mut data, "group write")
    }

    /// `set_appctl`: who controls a group, the firmware or the host.
    fn set_control(&mut self, group: usize, state: u8) -> Result<(), Error> {
        let mut packet = command(&SET_PACKET, OP_SET_ARGB, SUB_CONTROL);
        packet[CMD_ARG0] = state;
        packet[CMD_ARG1] = group as u8;
        self.write(packet, &mut [state], "control write")
    }

    /// `set_direct`: one R, G, B triple per LED of a group.
    fn write_direct(&mut self, group: usize, colors: &[Rgb]) -> Result<(), Error> {
        let mut packet = command(&SET_PACKET, OP_SET_ARGB, SUB_DIRECT);
        packet[CMD_ARG0] = SYNC_METHOD_OPENRGB;
        packet[CMD_ARG1] = group as u8;
        put_u32(&mut packet, CMD_ARG_U32, colors.len() as u32);

        let mut data = direct_payload(colors);
        self.write(packet, &mut data, "colour write")
    }
}

/// Offset of a group block in the control area.
fn group_offset(group: usize) -> u32 {
    (HEADER_LEN + GROUP_LEN * group) as u32
}

fn direct_payload(colors: &[Rgb]) -> Vec<u8> {
    let mut data = Vec::with_capacity(colors.len() * COLOR_DEPTH);

    for color in colors {
        data.extend_from_slice(&[color.r, color.g, color.b]);
    }

    data
}

/// The modes of `RGBController_RealtekARGB::SetupModes`, in OpenRGB's order,
/// all with `brightness` as the initial brightness.
fn mode_list(brightness: u8) -> Vec<ModeInfo> {
    let brightness = u32::from(brightness);
    let black = Rgb::BLACK;
    let base = |name: &str, effect: u16| {
        ModeInfo::new(name, u32::from(effect)).with_brightness(0, 255, brightness)
    };
    let timed =
        |name: &str, effect: u16| base(name, effect).with_speed(SPEED_MIN, SPEED_MAX, SPEED_NORMAL);
    let direction = |mode: ModeInfo| mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Left);

    vec![
        ModeInfo::new("Direct", u32::from(EFFECT_NULL))
            .with_per_led_colors()
            .with_brightness(0, 255, brightness),
        base("Static", EFFECT_ALWAYS_ON).with_mode_colors(1, 1, &[black]),
        timed("Blink", EFFECT_BLINK).with_mode_colors(1, 2, &[black; 2]),
        timed("Breathing", EFFECT_BREATH).with_mode_colors(1, 2, &[black; 2]),
        timed("Spectrum", EFFECT_SPECTRUM),
        timed("Scroll", EFFECT_SCROLL).with_mode_colors(1, 2, &[black; 2]),
        timed("Rainbow Scroll", EFFECT_RAINBOW_SCROLL),
        timed("Running Water", EFFECT_RUNNING_WATER).with_mode_colors(1, 2, &[black; 2]),
        direction(timed("Sliding", EFFECT_SLIDING).with_mode_colors(1, 2, &[black; 2])),
        direction(timed("Wide Sliding", EFFECT_WIDE_SLIDING).with_mode_colors(1, 2, &[black; 2])),
        direction(timed("Rainbow Sliding", EFFECT_RAINBOW_SLIDING)),
        timed("Rainbow Fade Sliding", EFFECT_RAINBOW_FADE_SLIDING),
        timed("Newton Cradle", EFFECT_NEWTON_CRADLE).with_mode_colors(1, 2, &[black; 2]),
        timed("Meteor", EFFECT_METEOR).with_mode_colors(1, 2, &[black; 2]),
        timed("ZigZag", EFFECT_ZIGZAG)
            .with_mode_colors(1, 2, &[black; 2])
            .with_random_colors(),
        timed("Starry Night", EFFECT_STARRY_NIGHT)
            .with_mode_colors(1, 1, &[black])
            .with_random_colors(),
        base("Stack", EFFECT_STACK).with_mode_colors(1, 2, &[black; 2]),
    ]
}

/// `MathUtils::IntInterpolate(10000, 200, 0, 100, speed)`: the effect's
/// cycle time in milliseconds.
fn cycle_ms(speed: u32) -> u16 {
    let fraction = f64::from(speed) / f64::from(SPEED_MAX);
    let cycle = f64::from(CYCLE_MAX_MS) * (1.0 - fraction) + f64::from(CYCLE_MIN_MS) * fraction;
    cycle.round() as u16
}

fn led_count(header: &[u8; HEADER_LEN], group: usize) -> usize {
    let at = HEADER_COUNT_AT + group * 2;
    usize::from(u16::from_le_bytes([header[at], header[at + 1]]))
}

struct RealtekDevice {
    info: DeviceInfo,
    link: Link,
    header: [u8; HEADER_LEN],
    blocks: [[u8; GROUP_LEN]; GROUPS],
    control: [u8; GROUPS],
    brightness: [u16; GROUPS],
    /// Group of each zone.
    groups: Vec<usize>,
    firmware: String,
    /// Brightness (high byte) of group 0 as detected: the modes' initial
    /// brightness.
    detected_brightness: u8,
}

impl RealtekDevice {
    /// Reads the device and returns it when it supports OpenRGB sync and has
    /// at least one enabled group.
    fn probe(
        io: Box<dyn Feature>,
        node: &HidDeviceInfo,
        driver: &str,
    ) -> Result<Option<RealtekDevice>, Error> {
        let mut link = Link { io };

        link.unlock()?;
        let header = link.read_header()?;
        let mut blocks = [[0u8; GROUP_LEN]; GROUPS];

        for (group, block) in blocks.iter_mut().enumerate() {
            *block = link.read_group(group)?;
        }

        if !link.supported()? {
            return Ok(None);
        }

        let custom = link.read_custom()?;
        let enabled = custom[5];
        let groups: Vec<usize> = (0..GROUPS)
            .filter(|group| enabled & (1 << group) != 0)
            .collect();

        if groups.is_empty() {
            return Ok(None);
        }

        let firmware = link
            .read_u32s::<5>(OP_FIRMWARE, "firmware read")
            .map(|v| format!("{}.{}.{}.{}", v[0], v[1], v[2], v[4]))
            .unwrap_or_default();

        let manufacturer = if node.manufacturer.is_empty() {
            "Realtek".to_string()
        } else {
            node.manufacturer.clone()
        };
        let name = if custom[6] == CUSTOM_NAME_MANUFACTURER_UUID {
            let [uuid] = link.read_u32s::<1>(OP_UUID, "IC uuid read")?;
            format!("{manufacturer}{uuid:X}")
        } else {
            node.product.clone()
        };

        let zones = groups
            .iter()
            .enumerate()
            .map(|(zone, group)| {
                ZoneInfo::fixed(
                    format!("ARGB Strip {}", zone + 1),
                    led_count(&header, *group),
                )
            })
            .collect();

        Ok(Some(RealtekDevice {
            info: DeviceInfo {
                id: node.stable_id(),
                name,
                vendor: manufacturer,
                kind: DeviceKind::LedStrip,
                location: node.location(),
                driver: driver.to_string(),
                zones,
            },
            link,
            header,
            blocks,
            control: [CTL_FW; GROUPS],
            brightness: [0xFFFF; GROUPS],
            groups,
            firmware,
            detected_brightness: header[HEADER_BRIGHTNESS_AT + 1],
        }))
    }

    /// Writes the control header with `brightness` for `group` (RAM only).
    fn set_brightness(&mut self, group: usize, brightness: u8) -> Result<(), Error> {
        let at = HEADER_BRIGHTNESS_AT + group * 2;
        self.header[at..at + 2].copy_from_slice(&(u16::from(brightness) << 8).to_le_bytes());
        self.brightness[group] = u16::from(brightness);
        self.link.write_header(&self.header)
    }

    fn take_control(&mut self, group: usize, state: u8) -> Result<(), Error> {
        if self.control[group] != state {
            self.link.set_control(group, state)?;
            self.control[group] = state;
        }

        Ok(())
    }

    /// Per-LED colours under host control (`set_argb_direct`).
    fn show_direct(&mut self, group: usize, colors: &[Rgb], brightness: u8) -> Result<(), Error> {
        self.take_control(group, CTL_APP)?;

        if self.brightness[group] != u16::from(brightness) {
            self.set_brightness(group, brightness)?;
        }

        self.link.write_direct(group, colors)
    }

    /// The firmware's "Always on" effect (`set_argb_effect`).
    fn show_static(&mut self, group: usize, color: Rgb, brightness: u8) -> Result<(), Error> {
        let effect = Effect {
            id: EFFECT_ALWAYS_ON,
            cycle: 0,
            sub_command: 0,
            brightness,
        };
        self.show_effect(group, &effect, &[color])
    }

    /// `set_argb_effect`: the effect block in RAM (primary and secondary
    /// colour only when given), the header with the brightness, the group
    /// block, then the hand-over to the firmware.
    fn show_effect(&mut self, group: usize, effect: &Effect, colors: &[Rgb]) -> Result<(), Error> {
        let block = &mut self.blocks[group];

        for (index, color) in colors.iter().take(2).enumerate() {
            let at = 8 + index * 4;
            block[at..at + 4].copy_from_slice(&[color.r, color.g, color.b, 0]);
        }

        block[0..2].copy_from_slice(&effect.id.to_le_bytes());
        block[2..4].copy_from_slice(&effect.cycle.to_le_bytes());
        // Ramp and stable time are 0
        block[4..8].fill(0);
        block[16..20].copy_from_slice(&effect.sub_command.to_le_bytes());

        self.set_brightness(group, effect.brightness)?;
        let block = self.blocks[group];
        self.link.write_group(group, &block)?;

        // `set_argb_effect` hands the group to the firmware
        self.link.set_control(group, CTL_FW)?;
        self.control[group] = CTL_FW;
        Ok(())
    }

    /// Shows the colours of every zone with LEDs: the firmware's Static
    /// effect for a uniform zone, the Direct path otherwise.
    fn show_colors(&mut self, colors: &[Rgb], brightness: u8) -> Result<(), Error> {
        let mut start = 0;

        for zone in 0..self.groups.len() {
            let count = self.info.zones[zone].led_count;
            let group = self.groups[zone];
            let end = (start + count).min(colors.len());
            let part = &colors[start.min(end)..end];
            start += count;

            let Some(first) = part.first().copied() else {
                continue;
            };

            if part.iter().all(|color| *color == first) {
                self.show_static(group, first, brightness)?;
            } else {
                self.show_direct(group, part, brightness)?;
            }
        }

        Ok(())
    }
}

/// What `set_argb_effect` writes besides the colours.
struct Effect {
    id: u16,
    /// Cycle time in milliseconds.
    cycle: u16,
    /// 1 with the "right" direction or random colours.
    sub_command: u32,
    brightness: u8,
}

impl Device for RealtekDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.show_colors(colors, FULL_BRIGHTNESS_BYTE)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list(self.detected_brightness)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_list(self.detected_brightness)
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("Realtek ARGB: no mode {index}")))?;

        if mode.value == u32::from(EFFECT_NULL) {
            return self.show_colors(colors, settings.brightness.min(255) as u8);
        }

        let brightness = if mode.has_brightness() {
            settings.brightness.min(255) as u8
        } else {
            FULL_BRIGHTNESS_BYTE
        };
        let speed = if mode.has_speed() {
            settings.speed
        } else {
            SPEED_NORMAL
        };
        let right = mode.has(ModeFlags::DIRECTION_LR) && settings.direction == Direction::Right;
        let random = mode.has(ModeFlags::RANDOM_COLOR) && settings.color_mode == ColorMode::Random;
        let id = mode.value as u16;
        let effect = Effect {
            id,
            cycle: if id == EFFECT_ALWAYS_ON || id == EFFECT_STACK {
                0
            } else {
                cycle_ms(speed)
            },
            sub_command: u32::from(right || random),
            brightness,
        };
        // Per-LED colour modes do not exist besides Direct; "none" sends no
        // colours and keeps the ones in the block
        let mode_colors: &[Rgb] = match settings.color_mode {
            ColorMode::None => &[],
            _ => &settings.colors,
        };

        for zone in 0..self.groups.len() {
            if self.info.zones[zone].led_count > 0 {
                self.show_effect(self.groups[zone], &effect, mode_colors)?;
            }
        }

        Ok(())
    }
}

fn is_candidate(info: &HidDeviceInfo) -> bool {
    info.matches(VID, PID) && info.has_usage(USAGE_PAGE, USAGE)
}

struct RealtekArgb;

impl Driver for RealtekArgb {
    fn name(&self) -> &'static str {
        "realtek_argb"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_candidate(info))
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

            match RealtekDevice::probe(Box::new(io), &node, self.name()) {
                Ok(Some(mut device)) => {
                    let base = device.info.id.clone();
                    let taken = devices
                        .iter()
                        .filter(|found| {
                            let id = &found.info().id;
                            *id == base || id.starts_with(&format!("{base}#"))
                        })
                        .count();

                    if taken > 0 {
                        device.info.id = format!("{base}#{}", taken + 1);
                    }

                    ctx.log(format!(
                        "{path}: {} with {} group(s), firmware {}",
                        device.info.name,
                        device.groups.len(),
                        device.firmware
                    ));
                    devices.push(Box::new(device));
                }
                Ok(None) => ctx.log(format!("{path}: no OpenRGB sync support, skipped")),
                Err(err) => ctx.log(format!("{path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// OpenRGB names the description "<manufacturer>ARGB Device" (no space).
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.description != format!("{}ARGB Device", controller.vendor) {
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
    use crate::mode::{check_modes, ModeChoice};
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    type Sent = Arc<Mutex<Vec<Vec<u8>>>>;

    /// A controller with a configuration block, answering reads from its
    /// state and recording every report sent.
    struct Fake {
        sent: Sent,
        header: [u8; HEADER_LEN],
        blocks: [[u8; GROUP_LEN]; GROUPS],
        custom: [u8; CUSTOM_LEN],
        support: u8,
        last: Vec<u8>,
    }

    impl Feature for Fake {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
            self.sent.lock().unwrap().push(data.to_vec());

            if data[0] == 0x56 {
                self.last = data.to_vec();
            }

            Ok(data.len())
        }

        fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            if buffer[0] == 0x58 {
                return Ok(buffer.len());
            }

            let opcode = self.last[CMD_OPCODE];
            let sub = self.last[CMD_SUB];
            let length = u32::from_le_bytes(self.last[8..12].try_into().unwrap()) as usize;
            let arg = u32::from_le_bytes(self.last[0x17..0x1B].try_into().unwrap()) as usize;

            let (at, payload): (usize, Vec<u8>) = match (opcode, sub) {
                (OP_GET_ARGB, SUB_SUPPORT) => (0, vec![self.support]),
                (OP_GET_ARGB, SUB_BLOCK) if arg == 0 => (0, self.header.to_vec()),
                (OP_GET_ARGB, SUB_BLOCK) => {
                    (0, self.blocks[(arg - HEADER_LEN) / GROUP_LEN].to_vec())
                }
                (OP_READ_FLASH, _) if length == CONFIG_READ_LEN => {
                    (CONFIG_READ_OFFSET + CONFIG_CUSTOM_AT, self.custom.to_vec())
                }
                (OP_FIRMWARE, _) => {
                    let mut data = Vec::new();

                    for value in [2u32, 1, 0, 7, 20260313] {
                        data.extend_from_slice(&value.to_le_bytes());
                    }

                    (0, data)
                }
                (OP_UUID, _) => (0, 0xAB12u32.to_le_bytes().to_vec()),
                _ => (0, Vec::new()),
            };

            for (index, byte) in payload.iter().enumerate() {
                if at + index < buffer.len() {
                    buffer[at + index] = *byte;
                }
            }

            Ok(buffer.len())
        }
    }

    fn node() -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw9"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VID,
            product_id: PID,
            interface_number: Some(1),
            serial: "0001".into(),
            name: "Vendor ARGB".into(),
            manufacturer: "Vendor".into(),
            product: "ARGB Hub".into(),
            physical_path: "usb-0000:01:00.0-3/input1".into(),
            usages: vec![hid::HidUsage {
                page: USAGE_PAGE,
                usage: USAGE,
            }],
        }
    }

    fn fake(support: u8, enabled: u8, name_flag: u8) -> (Fake, Sent) {
        let sent: Sent = Arc::default();
        let mut header = [0u8; HEADER_LEN];
        // Groups 0 and 2 hold 12 and 30 LEDs
        header[32..34].copy_from_slice(&12u16.to_le_bytes());
        header[36..38].copy_from_slice(&30u16.to_le_bytes());
        // Group 0 brightness 0xC8
        header[42..44].copy_from_slice(&0xC800u16.to_le_bytes());
        let mut blocks = [[0u8; GROUP_LEN]; GROUPS];
        blocks[0][12..16].copy_from_slice(&[9, 9, 9, 9]);
        let mut custom = [0u8; CUSTOM_LEN];
        custom[4] = 0b00101;
        custom[5] = enabled;
        custom[6] = name_flag;

        (
            Fake {
                sent: sent.clone(),
                header,
                blocks,
                custom,
                support,
                last: Vec::new(),
            },
            sent,
        )
    }

    fn probe(fake: Fake) -> Option<RealtekDevice> {
        RealtekDevice::probe(Box::new(fake), &node(), "realtek_argb").unwrap()
    }

    #[test]
    fn data_report_sizes() {
        assert_eq!(data_report(1), (0x59, 64));
        assert_eq!(data_report(64), (0x59, 64));
        assert_eq!(data_report(80), (0x5A, 512));
        assert_eq!(data_report(513), (0x5B, 1200));
        assert_eq!(data_report(1200), (0x5B, 1200));
        assert_eq!(data_report(2048), (0x5C, 2048));
        assert_eq!(data_report(4096), (0x57, 4096));
    }

    #[test]
    fn command_blocks() {
        let packet = command(&GET_PACKET, OP_GET_ARGB, SUB_SUPPORT);
        assert_eq!(&packet[..4], b"VSBC");
        assert_eq!(packet[15], 0xE2);
        assert_eq!(packet[CMD_OPCODE], 0xCC);
        assert_eq!(packet[CMD_SUB], 0x04);
        assert_eq!(SET_PACKET[15], 0xE3);
        assert_eq!(group_offset(0), 80);
        assert_eq!(group_offset(2), 80 + 192);
    }

    #[test]
    fn write_transfer_frames_the_payload() {
        let (fake, sent) = fake(1, 0b101, 0);
        let mut link = Link { io: Box::new(fake) };

        link.set_control(3, CTL_APP).unwrap();

        let sent = sent.lock().unwrap();
        assert_eq!(sent.len(), 2);

        let packet = &sent[0];
        assert_eq!(packet.len(), CMD_LEN);
        assert_eq!(packet[0], 0x56);
        // The first payload byte rides in the command block
        assert_eq!(packet[4], CTL_APP);
        assert_eq!(&packet[8..12], &1i32.to_le_bytes());
        assert_eq!(&packet[0x1B..0x1F], &1i32.to_le_bytes());
        assert_eq!(
            &packet[CMD_OPCODE..CMD_OPCODE + 4],
            &[0x4C, 0x01, CTL_APP, 3]
        );

        let report = &sent[1];
        assert_eq!(report.len(), 64);
        assert_eq!(report[0], 0x59);
        assert!(report[1..].iter().all(|byte| *byte == 0));
    }

    #[test]
    fn probe_builds_zones_from_the_device() {
        let (fake, sent) = fake(1, 0b101, 0);
        let device = probe(fake).unwrap();

        assert_eq!(device.info.name, "ARGB Hub");
        assert_eq!(device.info.vendor, "Vendor");
        assert_eq!(device.info.kind, DeviceKind::LedStrip);
        assert_eq!(device.info.id, "hid:0bda:9209:0001");
        assert_eq!(
            device.info.zones,
            vec![
                ZoneInfo::fixed("ARGB Strip 1", 12),
                ZoneInfo::fixed("ARGB Strip 2", 30)
            ]
        );
        assert_eq!(device.groups, vec![0, 2]);
        assert_eq!(device.firmware, "2.1.0.20260313");

        // Detection only sent read commands (get packets)
        for report in sent.lock().unwrap().iter().filter(|r| r[0] == 0x56) {
            assert_eq!(report[14..16], [0x10, 0xE2], "write during detection");
        }
    }

    #[test]
    fn probe_rejects_unsupported_and_empty() {
        let (fake_off, _) = fake(0, 0b101, 0);
        assert!(probe(fake_off).is_none());

        let (fake_empty, _) = fake(1, 0, 0);
        assert!(probe(fake_empty).is_none());
    }

    #[test]
    fn manufacturer_uuid_name() {
        let (fake, _) = fake(1, 0b1, CUSTOM_NAME_MANUFACTURER_UUID);
        assert_eq!(probe(fake).unwrap().info.name, "VendorAB12");
    }

    #[test]
    fn uniform_zone_uses_the_static_effect() {
        let (fake, sent) = fake(1, 0b101, 0);
        let mut device = probe(fake).unwrap();
        sent.lock().unwrap().clear();

        let mut colors = vec![Rgb::new(1, 2, 3); 12];
        colors.extend(vec![Rgb::new(4, 5, 6); 30]);
        device.set_colors(&colors).unwrap();

        let sent = sent.lock().unwrap();
        let commands: Vec<&Vec<u8>> = sent.iter().filter(|r| r[0] == 0x56).collect();
        // Per group: header write, block write, control write
        assert_eq!(commands.len(), 6);
        assert_eq!(commands[0][CMD_OPCODE..CMD_OPCODE + 2], [0x4C, 0x02]);
        assert_eq!(commands[0][8], HEADER_LEN as u8);
        assert_eq!(commands[1][CMD_OPCODE..CMD_OPCODE + 2], [0x4C, 0x02]);
        assert_eq!(commands[1][0x17..0x1B], 80u32.to_le_bytes());
        assert_eq!(
            commands[2][CMD_OPCODE..CMD_OPCODE + 4],
            [0x4C, 0x01, CTL_FW, 0]
        );
        assert_eq!(commands[4][0x17..0x1B], (80u32 + 192).to_le_bytes());

        // The block report: id 0x5A; the first byte (effect id low byte)
        // is only in the command block
        let reports: Vec<&Vec<u8>> = sent.iter().filter(|r| r[0] == 0x5A).collect();
        assert_eq!(reports.len(), 4);
        // header report: brightness of group 0 at 42, high byte 0xFF
        assert_eq!(&reports[0][42..44], &[0x00, 0xFF]);
        // block report: effect id 1 (byte 0 replaced by the report id)
        assert_eq!(commands[1][4], 1);
        assert_eq!(reports[1][1], 0);
        assert_eq!(&reports[1][8..12], &[1, 2, 3, 0]);
        // untouched secondary colour survives
        assert_eq!(&reports[1][12..16], &[9, 9, 9, 9]);
    }

    #[test]
    fn mixed_zone_uses_direct() {
        let (fake, sent) = fake(1, 0b1, 0);
        let mut device = probe(fake).unwrap();
        sent.lock().unwrap().clear();

        let mut colors = vec![Rgb::new(1, 2, 3); 12];
        colors[5] = Rgb::new(250, 251, 252);
        device.set_colors(&colors).unwrap();
        device.set_colors(&colors).unwrap();

        let sent = sent.lock().unwrap();
        let commands: Vec<&Vec<u8>> = sent.iter().filter(|r| r[0] == 0x56).collect();
        // First call: control, brightness header, direct. Second: direct only
        assert_eq!(commands.len(), 4);
        assert_eq!(
            commands[0][CMD_OPCODE..CMD_OPCODE + 4],
            [0x4C, 0x01, CTL_APP, 0]
        );
        assert_eq!(commands[1][CMD_OPCODE..CMD_OPCODE + 2], [0x4C, 0x02]);
        assert_eq!(commands[2][CMD_OPCODE..CMD_OPCODE + 4], [0x4C, 0x03, 6, 0]);
        assert_eq!(commands[2][0x17..0x1B], 12u32.to_le_bytes());
        assert_eq!(commands[2][8..12], 36i32.to_le_bytes());
        assert_eq!(commands[3][CMD_OPCODE..CMD_OPCODE + 2], [0x4C, 0x03]);

        // 36 bytes: data report 0x59; the first byte is in the command block
        assert_eq!(commands[2][4], 1);
        let at = sent.iter().position(|r| r == commands[2]).unwrap();
        let report = &sent[at + 1];
        assert_eq!(report.len(), 64);
        assert_eq!(report[0], 0x59);
        assert_eq!(&report[1..4], &[2, 3, 1]);
        assert_eq!(&report[15..18], &[250, 251, 252]);
    }

    fn mode_index(device: &RealtekDevice, name: &str) -> usize {
        crate::mode::find_mode(&device.modes(), name).unwrap()
    }

    fn settings_for(device: &RealtekDevice, choice: ModeChoice) -> (usize, ModeSettings) {
        let index = mode_index(device, &choice.name);
        (index, device.modes()[index].settings(&choice))
    }

    /// The (command, data report) pairs sent since the last clear.
    fn writes(sent: &Sent) -> Vec<(Vec<u8>, Vec<u8>)> {
        let sent = sent.lock().unwrap();
        let mut pairs = Vec::new();

        for (index, report) in sent.iter().enumerate() {
            if report[0] == 0x56 {
                pairs.push((report.clone(), sent[index + 1].clone()));
            }
        }

        pairs
    }

    #[test]
    fn modes_follow_openrgb() {
        let (fake, _) = fake(1, 0b101, 0);
        let device = probe(fake).unwrap();
        let modes = device.modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 17);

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
                "Wide Sliding",
                "Rainbow Sliding",
                "Rainbow Fade Sliding",
                "Newton Cradle",
                "Meteor",
                "ZigZag",
                "Starry Night",
                "Stack",
            ]
        );
        // Effect ids; 14 and 15 are the dot matrix effects OpenRGB leaves out
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(
            values,
            [0, 1, 2, 3, 4, 5, 6, 7, 8, 13, 11, 12, 9, 10, 16, 17, 18]
        );

        // The detected brightness of group 0 is the initial one everywhere
        assert!(modes.iter().all(|mode| mode.defaults.brightness == 0xC8
            && (mode.brightness_min, mode.brightness_max) == (0, 255)));
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));

        let direct = &modes[0];
        assert_eq!(direct.defaults.color_mode, ColorMode::PerLed);
        assert!(!direct.has_speed());

        let blink = &modes[2];
        assert_eq!(
            (blink.speed_min, blink.speed_max, blink.defaults.speed),
            (1, 100, 50)
        );
        assert_eq!((blink.colors_min, blink.colors_max), (1, 2));
        assert_eq!(blink.defaults.colors, vec![Rgb::BLACK; 2]);
        assert_eq!(blink.defaults.color_mode, ColorMode::ModeSpecific);

        assert!(modes[4].color_modes() == [ColorMode::None]);
        assert!(!modes[16].has_speed());
        assert_eq!(modes[15].colors_max, 1);
        assert!(modes[14].color_modes().contains(&ColorMode::Random));
        assert!(modes[8].directions() == [Direction::Left, Direction::Right]);
        assert!(modes[10].directions() == [Direction::Left, Direction::Right]);
        assert!(modes[1].directions().is_empty());

        assert!(device.zone_modes(0).is_empty());
    }

    #[test]
    fn cycle_time_follows_the_speed() {
        assert_eq!(cycle_ms(1), 9902);
        assert_eq!(cycle_ms(50), 5100);
        assert_eq!(cycle_ms(100), 200);
    }

    #[test]
    fn blink_sends_the_effect_with_speed_and_colors() {
        let (fake, sent) = fake(1, 0b101, 0);
        let mut device = probe(fake).unwrap();
        sent.lock().unwrap().clear();

        let (index, settings) = settings_for(
            &device,
            ModeChoice {
                name: "Blink".into(),
                speed: Some(100),
                brightness: Some(0x40),
                colors: Some(vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]),
                ..ModeChoice::default()
            },
        );
        device.set_mode(index, &settings, &[]).unwrap();

        let pairs = writes(&sent);
        // Per group: header (brightness), group block, control
        assert_eq!(pairs.len(), 6);

        let (header_cmd, header) = &pairs[0];
        assert_eq!(header_cmd[CMD_OPCODE..CMD_OPCODE + 2], [0x4C, 0x02]);
        assert_eq!(&header[42..44], &[0x00, 0x40]);

        let (block_cmd, block) = &pairs[1];
        assert_eq!(block_cmd[0x17..0x1B], 80u32.to_le_bytes());
        // Effect id 2 rides in the command block, the cycle is 200 ms
        assert_eq!(block_cmd[4], 2);
        assert_eq!(&block[2..4], &200u16.to_le_bytes());
        assert_eq!(&block[4..8], &[0; 4]);
        assert_eq!(&block[8..16], &[1, 2, 3, 0, 4, 5, 6, 0]);
        assert_eq!(&block[16..20], &[0; 4]);

        let (control, _) = &pairs[2];
        assert_eq!(control[CMD_OPCODE..CMD_OPCODE + 4], [0x4C, 0x01, CTL_FW, 0]);

        // The second zone is group 2
        assert_eq!(pairs[4].0[0x17..0x1B], (80u32 + 192).to_le_bytes());
        assert_eq!(pairs[5].0[CMD_OPCODE + 3], 2);
    }

    #[test]
    fn direction_and_random_set_the_sub_command() {
        let (fake, sent) = fake(1, 0b1, 0);
        let mut device = probe(fake).unwrap();

        let (index, right) = settings_for(
            &device,
            ModeChoice {
                direction: Some(Direction::Right),
                ..ModeChoice::new("Sliding")
            },
        );
        sent.lock().unwrap().clear();
        device.set_mode(index, &right, &[]).unwrap();
        let pairs = writes(&sent);
        // The sub command is the int at 16 of the group block; the report's
        // first byte is its id
        assert_eq!(&pairs[1].1[16..20], &[1, 0, 0, 0]);
        // The brightness is the detected one, the speed the normal one
        assert_eq!(&pairs[0].1[42..44], &[0x00, 0xC8]);
        assert_eq!(&pairs[1].1[2..4], &5100u16.to_le_bytes());

        let (index, left) = settings_for(&device, ModeChoice::new("Sliding"));
        sent.lock().unwrap().clear();
        device.set_mode(index, &left, &[]).unwrap();
        assert_eq!(&writes(&sent)[1].1[16..20], &[0; 4]);

        let (index, random) = settings_for(
            &device,
            ModeChoice {
                color_mode: Some(ColorMode::Random),
                ..ModeChoice::new("ZigZag")
            },
        );
        sent.lock().unwrap().clear();
        device.set_mode(index, &random, &[]).unwrap();
        let pairs = writes(&sent);
        assert_eq!(pairs[1].0[4], 16);
        assert_eq!(&pairs[1].1[16..20], &[1, 0, 0, 0]);

        // A mode colour choice keeps the colours
        let (index, mode_colors) = settings_for(&device, ModeChoice::new("ZigZag"));
        sent.lock().unwrap().clear();
        device.set_mode(index, &mode_colors, &[]).unwrap();
        assert_eq!(&writes(&sent)[1].1[16..20], &[0; 4]);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let mut mixed = vec![Rgb::new(1, 2, 3); 12];
        mixed[5] = Rgb::new(250, 251, 252);
        let uniform = vec![Rgb::new(1, 2, 3); 12];

        // The first colours of a fresh device (all effect modes below end
        // with the same traffic, apart from the brightness header that the
        // device may already hold)
        let (fresh_fake, fresh_sent) = fake(1, 0b1, 0);
        let mut fresh = probe(fresh_fake).unwrap();
        fresh_sent.lock().unwrap().clear();
        fresh.set_colors(&uniform).unwrap();
        let fresh_uniform = writes(&fresh_sent);

        for name in ["Static", "Blink", "Spectrum", "Stack"] {
            let (mock, sent) = fake(1, 0b1, 0);
            let mut device = probe(mock).unwrap();
            let (index, settings) = settings_for(&device, ModeChoice::new(name));
            device.set_mode(index, &settings, &uniform).unwrap();

            // Per-LED colours: the group is taken from the firmware's effect
            // again (control state "application"), then the colours follow
            sent.lock().unwrap().clear();
            device.set_colors(&mixed).unwrap();
            let pairs = writes(&sent);
            assert_eq!(
                pairs[0].0[CMD_OPCODE..CMD_OPCODE + 4],
                [OP_SET_ARGB, SUB_CONTROL, CTL_APP, 0],
                "{name}"
            );
            let direct = pairs.last().unwrap();
            assert_eq!(
                direct.0[CMD_OPCODE..CMD_OPCODE + 2],
                [OP_SET_ARGB, SUB_DIRECT]
            );
            assert_eq!(&direct.1[15..18], &[250, 251, 252], "{name}");
            // and at full brightness, like on a fresh device
            assert_eq!(device.brightness[0], 0xFF, "{name}");
            assert_eq!(&device.header[42..44], &[0x00, 0xFF], "{name}");
            assert_eq!(device.control[0], CTL_APP, "{name}");

            // One colour: the firmware's static effect, written in full
            let (mock, sent) = fake(1, 0b1, 0);
            let mut device = probe(mock).unwrap();
            device.set_mode(index, &settings, &uniform).unwrap();
            sent.lock().unwrap().clear();
            device.set_colors(&uniform).unwrap();
            let pairs = writes(&sent);
            assert_eq!(pairs.len(), fresh_uniform.len(), "{name}");
            for (pair, expected) in pairs.iter().zip(&fresh_uniform) {
                assert_eq!(pair.0, expected.0, "{name}");
            }
            // block: static effect, no cycle, the colour, no sub command
            let block = &pairs[1].1;
            assert_eq!(&block[1..4], &[0, 0, 0], "{name}");
            assert_eq!(&block[8..12], &[1, 2, 3, 0], "{name}");
            assert_eq!(&block[16..20], &[0; 4], "{name}");
            assert_eq!(pairs[1].0[4], 1, "{name}");
        }
    }

    #[test]
    fn colorless_effects_keep_the_block_colors() {
        let (fake, sent) = fake(1, 0b1, 0);
        let mut device = probe(fake).unwrap();
        sent.lock().unwrap().clear();

        let (index, settings) = settings_for(&device, ModeChoice::new("Spectrum"));
        device.set_mode(index, &settings, &[]).unwrap();

        let pairs = writes(&sent);
        assert_eq!(pairs[1].0[4], 4);
        // The 9, 9, 9, 9 secondary colour of the fake group survives
        assert_eq!(&pairs[1].1[12..16], &[9, 9, 9, 9]);
        assert_eq!(&pairs[1].1[8..12], &[0; 4]);
    }

    #[test]
    fn static_and_stack_have_no_cycle() {
        let (fake, sent) = fake(1, 0b1, 0);
        let mut device = probe(fake).unwrap();

        for (name, id) in [("Static", 1), ("Stack", 18)] {
            let (index, settings) = settings_for(
                &device,
                ModeChoice {
                    colors: Some(vec![Rgb::new(7, 8, 9)]),
                    ..ModeChoice::new(name)
                },
            );
            sent.lock().unwrap().clear();
            device.set_mode(index, &settings, &[]).unwrap();

            let pairs = writes(&sent);
            assert_eq!(pairs[1].0[4], id, "{name}");
            assert_eq!(&pairs[1].1[2..4], &[0, 0], "{name}");
            assert_eq!(&pairs[1].1[8..12], &[7, 8, 9, 0], "{name}");
        }
    }

    #[test]
    fn empty_zones_get_no_effect() {
        let (fake, sent) = fake(1, 0b101, 0);
        let mut device = probe(fake).unwrap();
        device.info.zones[0].led_count = 0;
        sent.lock().unwrap().clear();

        let (index, settings) = settings_for(&device, ModeChoice::new("Spectrum"));
        device.set_mode(index, &settings, &[]).unwrap();

        let pairs = writes(&sent);
        assert_eq!(pairs.len(), 3);
        assert_eq!(pairs[2].0[CMD_OPCODE + 3], 2);
    }

    #[test]
    fn direct_mode_follows_set_colors_at_its_brightness() {
        let (fake, sent) = fake(1, 0b1, 0);
        let mut device = probe(fake).unwrap();
        let mut colors = vec![Rgb::new(1, 2, 3); 12];
        colors[5] = Rgb::new(250, 251, 252);

        let (index, settings) = settings_for(
            &device,
            ModeChoice {
                brightness: Some(0x80),
                ..ModeChoice::new("Direct")
            },
        );
        sent.lock().unwrap().clear();
        device.set_mode(index, &settings, &colors).unwrap();

        let pairs = writes(&sent);
        assert_eq!(pairs.len(), 3);
        assert_eq!(
            pairs[0].0[CMD_OPCODE..CMD_OPCODE + 4],
            [0x4C, 0x01, CTL_APP, 0]
        );
        assert_eq!(&pairs[1].1[42..44], &[0x00, 0x80]);
        assert_eq!(pairs[2].0[CMD_OPCODE..CMD_OPCODE + 4], [0x4C, 0x03, 6, 0]);

        // A uniform colour shows the firmware's Static effect
        sent.lock().unwrap().clear();
        device
            .set_mode(index, &settings, &[Rgb::new(9, 8, 7); 12])
            .unwrap();
        let pairs = writes(&sent);
        assert_eq!(pairs[1].0[4], 1);
        assert_eq!(&pairs[0].1[42..44], &[0x00, 0x80]);
        assert_eq!(&pairs[1].1[8..12], &[9, 8, 7, 0]);

        assert!(device.set_mode(17, &settings, &colors).is_err());
    }

    #[test]
    fn no_mode_path_writes_flash() {
        // Flash reads/writes use opcodes 0x92, 0x10 and 0x11; effects must
        // only use 0x4C (RAM)
        let (fake, sent) = fake(1, 0b101, 0);
        let mut device = probe(fake).unwrap();
        sent.lock().unwrap().clear();

        for index in 0..device.modes().len() {
            let mode = device.modes()[index].clone();
            let settings = mode.settings(&ModeChoice::new(mode.name.clone()));
            device
                .set_mode(index, &settings, &[Rgb::new(1, 2, 3); 42])
                .unwrap();
        }

        for report in sent.lock().unwrap().iter().filter(|r| r[0] == 0x56) {
            assert_eq!(report[CMD_OPCODE], OP_SET_ARGB);
        }
    }

    #[test]
    fn candidate_matching() {
        assert!(is_candidate(&node()));

        let mut other = node();
        other.usages = vec![hid::HidUsage {
            page: 0x01,
            usage: 0x06,
        }];
        assert!(!is_candidate(&other));

        let mut other = node();
        other.product_id = 0x9210;
        assert!(!is_candidate(&other));
    }

    #[test]
    fn imports_openrgb_controller() {
        let controller = OpenRgbController {
            name: "ARGB Hub".into(),
            vendor: "Vendor".into(),
            description: "VendorARGB Device".into(),
            location: "HID: /dev/hidraw9".into(),
            colors: vec![Rgb::new(1, 2, 3); 4],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &[node()]).unwrap();

        assert_eq!(config.id, "hid:0bda:9209:0001");
        assert_eq!(config.colors.len(), 4);

        let mut foreign = controller.clone();
        foreign.description = "Other".into();
        assert!(import_with(&foreign, &[node()]).is_none());
    }
}
