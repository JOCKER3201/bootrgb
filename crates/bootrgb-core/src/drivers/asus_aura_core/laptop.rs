// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS ROG laptops with the per-key "Aura Core Laptop" protocol (report id
//! 0x5D, 64-byte feature reports).
//!
//! Ported from OpenRGB 1.1 `AsusAuraCoreLaptopController` and
//! `RGBController_AsusAuraCoreLaptop` (Chris M, Dr_No).
//!
//! # Detection
//!
//! `REGISTER_HID_DETECTOR_PU` for vendor 0x0B05, products 0x19B6 and 0x1866,
//! usage page 0xFF31, usage 0x79. The laptop model comes from the DMI board
//! name (`G814JV`, ...; see `laptop_devices.rs`). A board that is not in
//! the table is skipped with a log line (OpenRGB logs an error and builds a
//! broken controller). The node is opened and one query is made, the one
//! OpenRGB's `GetKeyboardLayout()` makes: pending input reports are read
//! away, feature report `5D 05 20 31 00 10 ...` is sent and feature report
//! 0x5D read back; byte 12 of the answer is the keyboard layout (2 = ISO,
//! anything else ANSI). It is a request for information, so it also runs
//! in a dry run; it changes nothing on the keyboard.
//!
//! # Writing colours (OpenRGB "Direct" mode)
//!
//! With the first [`Device::set_colors`] call: `5D BA C5 C4 03` (brightness
//! 3, the maximum, like OpenRGB's Direct mode) and `5D BC 00 ...` (start
//! direct control). Every call then sends 12 feature reports
//! `5D BC 00 01 01 01 <first LED> <count> 00 <R G B>...`: eleven for the
//! LEDs 0 to 166, 16 per report, and one with `04 00 00 00` in place of the
//! LED range for the lid, lightbar and keystone LEDs from index 167 on. The
//! colours are indexed by each key's value from the device table, not by
//! position. Nothing is stored in the laptop.
//!
//! Not sent, unlike OpenRGB: the power-state configuration (`5D BD`, see the
//! module notes in `asus_aura_core.rs`), and no hardware effect or "off"
//! mode report.

use std::collections::HashSet;
use std::io;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDeviceInfo, BUS_USB};
use crate::openrgb::OpenRgbController;

use super::laptop_devices::{buffer_len, build_zones, find_model, BuiltZone, Model};
use super::{FeatureIo, ASUS_VID};

const DRIVER_NAME: &str = "asus_aura_core_laptop";

/// SCAR 15 (0x19B6) and SCAR 17 (0x1866).
const PRODUCT_IDS: [u16; 2] = [0x19B6, 0x1866];
const USAGE_PAGE: u16 = 0xFF31;
const USAGE: u16 = 0x79;

const PACKET_SIZE: usize = 64;
const REPORT_ID: u8 = 0x5D;
const CMD_BRIGHTNESS: u8 = 0xBA;
const CMD_DIRECT: u8 = 0xBC;
const CMD_LAYOUT: u8 = 0x05;

const BRIGHTNESS_MAX: u8 = 3;
/// First LED index of the final direct report.
const KEY_SET: usize = 167;
const LEDS_PER_PACKET: usize = 16;
const DATA_OFFSET: usize = 9;
const LAYOUT_ISO: u8 = 2;
/// Position of the layout byte in the layout answer.
const LAYOUT_BYTE: usize = 12;

/// Longest run of stale input reports read away before the layout query.
const DRAIN_LIMIT: usize = 64;
const DRAIN_TIMEOUT: Duration = Duration::from_millis(10);

type Packet = [u8; PACKET_SIZE];

fn blank(command: u8) -> Packet {
    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = command;
    packet
}

/// `SendBrightness`.
fn brightness_packet(brightness: u8) -> Packet {
    let mut packet = blank(CMD_BRIGHTNESS);
    packet[2] = 0xC5;
    packet[3] = 0xC4;
    packet[4] = brightness;
    packet
}

/// `SendInitDirectMode`.
fn init_direct_packet() -> Packet {
    blank(CMD_DIRECT)
}

/// The layout request of `GetKeyboardLayout`.
fn layout_query_packet() -> Packet {
    let mut packet = blank(CMD_LAYOUT);
    packet[2..6].copy_from_slice(&[0x20, 0x31, 0x00, 0x10]);
    packet
}

/// The feature reports of `SetLedsDirect` for a colour buffer indexed by
/// key value. Indices past the end of `buffer` are black.
fn direct_packets(buffer: &[Rgb]) -> Vec<Packet> {
    let color = |index: usize| buffer.get(index).copied().unwrap_or(Rgb::BLACK);
    let header = |packet: &mut Packet| {
        packet[0] = REPORT_ID;
        packet[1] = CMD_DIRECT;
        packet[2] = 0x00;
        packet[3] = 0x01;
        packet[4] = 0x01;
        packet[5] = 0x01;
    };
    let mut packets = Vec::new();

    for first in (0..KEY_SET).step_by(LEDS_PER_PACKET) {
        let count = (KEY_SET - first).min(LEDS_PER_PACKET);
        let mut packet = [0u8; PACKET_SIZE];
        header(&mut packet);
        packet[6] = first as u8;
        packet[7] = count as u8;

        for led in 0..count {
            let rgb = color(first + led);
            let at = DATA_OFFSET + led * 3;
            packet[at..at + 3].copy_from_slice(&[rgb.r, rgb.g, rgb.b]);
        }

        packets.push(packet);
    }

    // The remaining LEDs (lid, lightbar, keystone) in one report; the data
    // area holds 18 LEDs
    let mut packet = [0u8; PACKET_SIZE];
    header(&mut packet);
    packet[4] = 0x04;
    packet[5] = 0x00;

    let room = (PACKET_SIZE - DATA_OFFSET) / 3;

    for led in 0..buffer.len().saturating_sub(KEY_SET).min(room) {
        let rgb = color(KEY_SET + led);
        let at = DATA_OFFSET + led * 3;
        packet[at..at + 3].copy_from_slice(&[rgb.r, rgb.g, rgb.b]);
    }

    packets.push(packet);
    packets
}

/// `GetKeyboardLayout`: true for an ISO keyboard. Any failure means ANSI,
/// OpenRGB's default.
fn read_layout(io: &mut dyn FeatureIo) -> bool {
    let mut stale = [0u8; PACKET_SIZE];

    for _ in 0..DRAIN_LIMIT {
        match io.read_input(&mut stale, DRAIN_TIMEOUT) {
            Ok(read) if read > 0 => continue,
            _ => break,
        }
    }

    if io.send_feature_report(&layout_query_packet()).is_err() {
        return false;
    }

    let mut answer = [0u8; PACKET_SIZE];
    answer[0] = REPORT_ID;

    match io.get_feature_report(&mut answer) {
        Ok(read) if read > 0 => answer[LAYOUT_BYTE] == LAYOUT_ISO,
        _ => false,
    }
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.bus_type == BUS_USB
        && node.vendor_id == ASUS_VID
        && PRODUCT_IDS.contains(&node.product_id)
        && node.has_usage(USAGE_PAGE, USAGE)
}

fn device_name(model: &Model) -> String {
    format!("ASUS {} ({})", model.product, model.dmi_name)
}

fn build_info(node: &HidDeviceInfo, model: &Model, zones: &[BuiltZone]) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: device_name(model),
        vendor: "ASUS".to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: zones
            .iter()
            .map(|zone| ZoneInfo::fixed(zone.name, zone.leds.len()))
            .collect(),
    }
}

struct AuraLaptop {
    info: DeviceInfo,
    io: Box<dyn FeatureIo>,
    zones: Vec<BuiltZone>,
    /// Length of the colour buffer (OpenRGB `buffer_map`).
    buffer_len: usize,
    /// Brightness and direct mode have been set up.
    started: bool,
}

impl AuraLaptop {
    fn new(info: DeviceInfo, io: Box<dyn FeatureIo>, zones: Vec<BuiltZone>) -> AuraLaptop {
        AuraLaptop {
            buffer_len: buffer_len(&zones),
            info,
            io,
            zones,
            started: false,
        }
    }

    fn send(&mut self, packet: &Packet, what: &str) -> Result<(), Error> {
        self.io
            .send_feature_report(packet)
            .map(|_| ())
            .map_err(|err| Error::io(format!("{what} on {}", self.info.name), err))
    }

    /// The colours by buffer index; an LED listed twice is won by the last.
    fn color_buffer(&self, colors: &[Rgb]) -> Vec<Rgb> {
        let mut buffer = vec![Rgb::BLACK; self.buffer_len];
        let mut next = 0;

        for zone in &self.zones {
            for led in &zone.leds {
                buffer[led.value] = colors[next];
                next += 1;
            }
        }

        buffer
    }
}

impl Device for AuraLaptop {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        let buffer = self.color_buffer(colors);

        if !self.started {
            self.send(&brightness_packet(BRIGHTNESS_MAX), "setting the brightness")?;
            self.send(&init_direct_packet(), "starting direct mode")?;
            self.started = true;
        }

        for packet in direct_packets(&buffer) {
            self.send(&packet, "sending colours")?;
        }

        Ok(())
    }
}

pub(super) struct AsusAuraCoreLaptop;

/// Opens a node; replaced in tests.
type Opener<'a> = &'a dyn Fn(&HidDeviceInfo) -> io::Result<Box<dyn FeatureIo>>;

fn detect_nodes(
    ctx: &mut DetectContext,
    nodes: Vec<HidDeviceInfo>,
    open: Opener<'_>,
) -> Vec<Box<dyn Device>> {
    let mut devices: Vec<Box<dyn Device>> = Vec::new();

    if nodes.is_empty() {
        return devices;
    }

    let board = ctx.dmi().board_name.clone();

    let Some(model) = find_model(&board) else {
        ctx.log(format!(
            "board `{board}` is not a known Aura Core laptop, skipping the keyboard"
        ));
        return devices;
    };

    let mut found = HashSet::new();

    for node in nodes {
        let path = node.path.display().to_string();

        if !ctx.claim(path.clone()) {
            continue;
        }

        let mut io = match open(&node) {
            Ok(io) => io,
            Err(err) => {
                ctx.log(format!("cannot open {path}: {err}"));
                continue;
            }
        };

        let iso = read_layout(io.as_mut());
        let zones = build_zones(model, iso);
        let info = build_info(&node, model, &zones);

        if !found.insert(info.id.clone()) {
            continue;
        }

        ctx.log(format!(
            "{path}: {} with {} LEDs ({} layout)",
            info.name,
            info.led_count(),
            if iso { "ISO" } else { "ANSI" }
        ));
        devices.push(Box::new(AuraLaptop::new(info, io, zones)));
    }

    devices
}

impl Driver for AsusAuraCoreLaptop {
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

        detect_nodes(ctx, nodes, &|node| {
            node.open().map(|io| Box::new(io) as Box<dyn FeatureIo>)
        })
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// OpenRGB names the controller after the DMI board name.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if !controller.vendor.eq_ignore_ascii_case("asus") {
        return None;
    }

    let model = find_model(&controller.name)?;
    let colors = controller.effective_colors();
    let count = |iso: bool| {
        build_zones(model, iso)
            .iter()
            .map(|zone| zone.leds.len())
            .sum::<usize>()
    };

    if colors.len() != count(false) && colors.len() != count(true) {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;

    Some(DeviceConfig::new(
        node.stable_id(),
        device_name(model),
        colors,
    ))
}

#[cfg(test)]
mod tests {
    use super::super::laptop_devices::build_zones;
    use super::super::testing::{laptop_node, FakeIo};
    use super::*;
    use crate::dmi::DmiInfo;
    use crate::openrgb::OpenRgbMode;

    fn iso_answer() -> Vec<u8> {
        let mut answer = vec![0u8; PACKET_SIZE];
        answer[0] = REPORT_ID;
        answer[LAYOUT_BYTE] = LAYOUT_ISO;
        answer
    }

    #[test]
    fn small_reports() {
        assert_eq!(
            &brightness_packet(3)[..6],
            &[0x5D, 0xBA, 0xC5, 0xC4, 0x03, 0x00]
        );
        assert_eq!(&init_direct_packet()[..4], &[0x5D, 0xBC, 0x00, 0x00]);
        assert_eq!(
            &layout_query_packet()[..7],
            &[0x5D, 0x05, 0x20, 0x31, 0x00, 0x10, 0x00]
        );
    }

    #[test]
    fn direct_reports_follow_openrgb() {
        let buffer: Vec<Rgb> = (0..180u32)
            .map(|index| Rgb::new(index as u8, index as u8 + 1, index as u8 + 2))
            .collect();
        let packets = direct_packets(&buffer);

        assert_eq!(packets.len(), 12);
        assert!(packets.iter().all(|packet| packet.len() == 64));

        assert_eq!(
            &packets[0][..9],
            &[0x5D, 0xBC, 0x00, 0x01, 0x01, 0x01, 0, 16, 0]
        );
        assert_eq!(&packets[0][9..12], &[0, 1, 2]);
        assert_eq!(&packets[0][54..57], &[15, 16, 17]);
        assert_eq!(packets[1][6], 16);
        assert_eq!(&packets[1][9..12], &[16, 17, 18]);

        // The eleventh report: LEDs 160..166
        assert_eq!(packets[10][6], 160);
        assert_eq!(packets[10][7], 7);
        assert_eq!(&packets[10][9..12], &[160, 161, 162]);
        assert_eq!(&packets[10][27..30], &[166, 167, 168]);
        assert!(packets[10][30..].iter().all(|&byte| byte == 0));

        // The last: lid, lightbar and keystone from index 167
        assert_eq!(
            &packets[11][..9],
            &[0x5D, 0xBC, 0x00, 0x01, 0x04, 0x00, 0, 0, 0]
        );
        assert_eq!(&packets[11][9..12], &[167, 168, 169]);
        assert_eq!(&packets[11][9 + 12 * 3..9 + 13 * 3], &[179, 180, 181]);
        assert!(packets[11][9 + 13 * 3..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn short_buffers_are_padded_with_black() {
        let packets = direct_packets(&[Rgb::WHITE; 100]);

        assert_eq!(packets.len(), 12);
        assert_eq!(&packets[6][9..12], &[255, 255, 255]); // LED 96
        assert_eq!(&packets[6][9 + 4 * 3..9 + 5 * 3], &[0, 0, 0]); // LED 100
        assert!(packets[11][9..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn tail_never_exceeds_the_report() {
        // 20 LEDs past 167: only the 18 that fit are sent
        let packets = direct_packets(&[Rgb::WHITE; 187]);
        assert_eq!(&packets[11][9 + 17 * 3..9 + 18 * 3], &[255, 255, 255]);
        assert_eq!(packets[11].len(), 64);
    }

    #[test]
    fn layout_is_read_after_draining_input() {
        let mut io = FakeIo::new();
        io.queue_input(vec![1, 2, 3]);
        io.queue_input(vec![4, 5, 6]);
        io.answer_feature(Ok(iso_answer()));
        let sent = io.sent_handle();

        assert!(read_layout(&mut io));
        assert_eq!(io.pending_input(), 0);
        assert_eq!(sent.lock().unwrap().len(), 1);
        assert_eq!(
            &sent.lock().unwrap()[0][..6],
            &[0x5D, 5, 0x20, 0x31, 0, 0x10]
        );

        // ANSI, an unknown value and a failed read all mean ANSI
        let mut io = FakeIo::new();
        let mut answer = iso_answer();
        answer[LAYOUT_BYTE] = 1;
        io.answer_feature(Ok(answer));
        assert!(!read_layout(&mut io));

        let mut io = FakeIo::new();
        let mut answer = iso_answer();
        answer[LAYOUT_BYTE] = 3;
        io.answer_feature(Ok(answer));
        assert!(!read_layout(&mut io));

        let mut io = FakeIo::new();
        io.answer_feature(Err(io::Error::other("failed")));
        assert!(!read_layout(&mut io));
    }

    fn laptop(model: &str, io: FakeIo) -> AuraLaptop {
        let model = find_model(model).unwrap();
        let zones = build_zones(model, false);
        let node = laptop_node("/dev/hidraw5", 0x1866, "LAP1");
        AuraLaptop::new(build_info(&node, model, &zones), Box::new(io), zones)
    }

    #[test]
    fn colours_are_placed_by_key_value() {
        let io = FakeIo::new();
        let sent = io.sent_handle();
        let mut device = laptop("G814JV", io);

        // Make every LED a distinct red level
        let colors: Vec<Rgb> = (0..device.info.led_count())
            .map(|led| Rgb::new(led as u8 + 1, 0, 0))
            .collect();
        device.set_colors(&colors).unwrap();

        let sent = sent.lock().unwrap();
        // brightness, init direct, 12 colour reports
        assert_eq!(sent.len(), 14);
        assert_eq!(&sent[0][..5], &[0x5D, 0xBA, 0xC5, 0xC4, 0x03]);
        assert_eq!(&sent[1][..3], &[0x5D, 0xBC, 0x00]);

        // Escape is value 21: report 1 (LEDs 16..31), position 5
        let escape = device.zones[0]
            .leds
            .iter()
            .position(|led| led.name == "Key: Escape")
            .unwrap();
        assert_eq!(sent[2 + 1][9 + 5 * 3], escape as u8 + 1);

        // Lightbar L1 is value 173: the last report, position 6
        let lightbar = device.zones[1].leds[0].value;
        assert_eq!(lightbar, 173);
        let first = device.zones[0].leds.len() as u8 + 1;
        assert_eq!(sent[13][9 + 6 * 3], first);
    }

    #[test]
    fn brightness_and_direct_start_are_sent_once() {
        let io = FakeIo::new();
        let sent = io.sent_handle();
        let mut device = laptop("G533ZM", io);
        let colors = vec![Rgb::WHITE; device.info.led_count()];

        device.set_colors(&colors).unwrap();
        assert_eq!(sent.lock().unwrap().len(), 14);
        device.set_colors(&colors).unwrap();
        assert_eq!(sent.lock().unwrap().len(), 26);

        let err = device.set_colors(&colors[1..]).unwrap_err();
        assert!(err.to_string().contains("colours"));
    }

    #[test]
    fn candidates_need_the_usage_pair() {
        let node = laptop_node("/dev/hidraw5", 0x19B6, "X");
        assert!(is_candidate(&node));

        let mut other = node.clone();
        other.usages.clear();
        assert!(!is_candidate(&other));

        let mut other = node.clone();
        other.product_id = 0x1854;
        assert!(!is_candidate(&other));
    }

    #[test]
    fn detection_needs_a_known_board() {
        let nodes = vec![laptop_node("/dev/hidraw5", 0x1866, "LAP1")];
        let open = |_: &HidDeviceInfo| -> io::Result<Box<dyn FeatureIo>> {
            let mut io = FakeIo::new();
            io.answer_feature(Ok(iso_answer()));
            Ok(Box::new(io))
        };

        let unknown = DmiInfo {
            board_vendor: "ASUSTeK COMPUTER INC.".to_string(),
            board_name: "G999XX".to_string(),
            ..DmiInfo::default()
        };
        let mut ctx = DetectContext::with_parts(Vec::new(), nodes.clone(), unknown, true);
        assert!(detect_nodes(&mut ctx, nodes.clone(), &open).is_empty());
        assert!(ctx.messages()[0].contains("G999XX"));

        let known = DmiInfo {
            board_vendor: "ASUSTeK COMPUTER INC.".to_string(),
            board_name: "G814JV".to_string(),
            ..DmiInfo::default()
        };
        let mut ctx = DetectContext::with_parts(Vec::new(), nodes.clone(), known, true);
        let devices = detect_nodes(&mut ctx, nodes, &open);

        assert_eq!(devices.len(), 1);
        let info = devices[0].info();
        assert_eq!(info.id, "hid:0b05:1866:LAP1");
        assert_eq!(info.name, "ASUS ROG Strix G18 (G814JV)");
        assert_eq!(info.kind, DeviceKind::Keyboard);
        assert_eq!(info.driver, "asus_aura_core_laptop");
        assert_eq!(info.zones.len(), 2);
        assert_eq!(info.zones[1].name, "Lightbar");
        assert_eq!(info.zones[1].led_count, 4);

        // The ISO answer produced the ISO layout
        let ansi: usize = build_zones(find_model("G814JV").unwrap(), false)
            .iter()
            .map(|zone| zone.leds.len())
            .sum();
        assert_ne!(info.led_count(), ansi);
    }

    #[test]
    fn claimed_nodes_are_left_alone() {
        let nodes = vec![laptop_node("/dev/hidraw5", 0x1866, "LAP1")];
        let board = DmiInfo {
            board_vendor: String::new(),
            board_name: "G814JV".to_string(),
            ..DmiInfo::default()
        };
        let mut ctx = DetectContext::with_parts(Vec::new(), nodes.clone(), board, true);
        assert!(ctx.claim("/dev/hidraw5"));

        let devices = detect_nodes(&mut ctx, nodes, &|_| panic!("must not open a claimed node"));
        assert!(devices.is_empty());
    }

    #[test]
    fn imports_openrgb_controllers_by_board_name() {
        let nodes = vec![laptop_node("/dev/hidraw5", 0x1866, "LAP1")];
        let model = find_model("G814JV").unwrap();
        let count: usize = build_zones(model, false)
            .iter()
            .map(|zone| zone.leds.len())
            .sum();
        let controller = OpenRgbController {
            name: "G814JV".to_string(),
            vendor: "Asus".to_string(),
            location: "HID: /dev/hidraw5".to_string(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: "Direct".to_string(),
                colors: Vec::new(),
            }],
            colors: vec![Rgb::new(9, 9, 9); count],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:0b05:1866:LAP1");
        assert_eq!(config.name, "ASUS ROG Strix G18 (G814JV)");
        assert_eq!(config.colors.len(), count);

        let mut wrong = controller.clone();
        wrong.colors.pop();
        assert!(import_with(&wrong, &nodes).is_none());

        let mut wrong = controller.clone();
        wrong.name = "G999XX".to_string();
        assert!(import_with(&wrong, &nodes).is_none());

        let mut wrong = controller;
        wrong.location = "HID: /dev/hidraw9".to_string();
        assert!(import_with(&wrong, &nodes).is_none());
    }
}
