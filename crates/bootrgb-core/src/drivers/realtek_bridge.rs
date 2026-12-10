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
//! - the brightness is never written (OpenRGB rewrites the control header
//!   with the brightness it just read, which changes nothing), so the
//!   strip keeps the brightness it has;
//! - "app control off" (`E3 4C 01 00`), which OpenRGB sends when it closes
//!   the device, is not sent: it would hand the strip back to the firmware
//!   effect as soon as the program ends;
//! - a failing step ends the exchange (OpenRGB only checks the last one).
//!
//! Not ported: the hardware effects (blink, breathing, spectrum, scroll,
//! rainbow scroll, running water, sliding, Newton cradle, meteor), which
//! rewrite the 3220 byte control data, and the firmware version read.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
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
enum Direction {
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
}

impl Header {
    pub fn parse(bytes: &[u8; HEADER_SIZE]) -> Header {
        Header {
            led_count: i32::from_le_bytes([bytes[24], bytes[25], bytes[26], bytes[27]]),
            brightness: u16::from_le_bytes([bytes[28], bytes[29]]),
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
        direction: Direction,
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
        if direction == Direction::Out && data_len > 0 {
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
            Direction::In => {
                self.io.get_feature(&mut report)?;
                data.copy_from_slice(&report[..data_len]);
            }
            Direction::Out => {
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
        self.transfer(block, &mut [0u8; UNLOCK_LEN], Direction::In)
    }

    /// OpenRGB `get_brctl_hdr`.
    fn header(&mut self) -> io::Result<Header> {
        let block = command(&GET_PACKET, GROUP_CONTROL_GET, [CONTROL_HEADER, 0], None);
        let mut bytes = [0u8; HEADER_SIZE];
        self.transfer(block, &mut bytes, Direction::In)?;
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

        self.transfer(block, &mut byte, Direction::In).is_ok() && byte[0] != 0
    }

    /// OpenRGB `set_appctl`.
    fn set_app_control(&mut self, on: bool) -> io::Result<()> {
        let block = command(
            &SET_PACKET,
            GROUP_CONTROL_SET,
            [CONTROL_APP, on as u8],
            None,
        );
        self.transfer(block, &mut [on as u8], Direction::Out)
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
        self.transfer(block, &mut data, Direction::Out)
    }
}

struct BridgeDevice<T: FeatureIo> {
    info: DeviceInfo,
    bridge: Bridge<T>,
}

impl<T: FeatureIo> Device for BridgeDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let leds = self.info.led_count();

        if colors.len() != leds {
            return Err(Error::config(format!(
                "{} takes {leds} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let name = self.info.name.clone();

        // Claimed every time, like OpenRGB: another program may have
        // handed the strip back to the firmware
        self.bridge
            .set_app_control(true)
            .map_err(|err| Error::io(format!("taking control of {name}"), err))?;
        self.bridge
            .set_direct(colors)
            .map_err(|err| Error::io(format!("writing colours to {name}"), err))
    }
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
                    devices.push(Box::new(BridgeDevice {
                        info: build_info(&node, count),
                        bridge,
                    }));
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
        assert!(led_count(&Header {
            led_count: 0,
            brightness: 0
        })
        .is_err());
        assert!(led_count(&Header {
            led_count: -1,
            brightness: 0
        })
        .is_err());
        assert!(led_count(&Header {
            led_count: 5000,
            brightness: 0
        })
        .is_err());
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
        let mut device = BridgeDevice {
            info: build_info(&node(0x9210), 3),
            bridge: Bridge { io: fake },
        };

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
        let mut device = BridgeDevice {
            info: build_info(&node(0x9210), 1),
            bridge: Bridge { io: fake },
        };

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

    #[test]
    fn driver_name() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        assert_eq!(names, ["realtek_bridge"]);
    }
}
