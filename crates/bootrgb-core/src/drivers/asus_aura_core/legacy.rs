// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The older ASUS Aura Core devices: four-zone keyboards (report id 0x5D,
//! 17-byte feature reports) and the GA15DH desktop LED strip (report id
//! 0x5E, 64-byte feature reports, 20 LEDs).
//!
//! Ported from OpenRGB 1.1 `AsusAuraCoreController` and
//! `RGBController_AsusAuraCore`.
//!
//! # Detection
//!
//! Every hidraw node of vendor 0x0B05 and product 0x1854, 0x1866 or 0x1869
//! (any interface, like `REGISTER_HID_DETECTOR`) is opened and identified
//! with feature-report reads only:
//!
//! 1. get feature report 0x5D: an answer means a four-zone keyboard;
//! 2. when that fails, get feature report 0x5E: an answer means a GA15DH.
//!
//! A node that answers neither is not a device. Nodes already claimed by
//! the laptop driver are skipped. OpenRGB's constructor also performs the
//! GA15DH handshake (the id string `ASUS Tech.Inc.` and a query report);
//! here it is sent with the first [`Device::set_colors`] call, so detection
//! writes nothing, also outside a dry run.
//!
//! # Writing colours
//!
//! - GA15DH ("Direct" mode): once per device `5E BC D0 ...` followed by one
//!   `5E BC D0 01 02 00 <n> <count> 00` header per 16 LEDs, then per 16 LEDs
//!   `5E BC D0 01 02 00 <n> <count> 00 <R G B>...`. The strip's LEDs are
//!   streamed, nothing is stored.
//! - Four-zone keyboard (no direct mode, OpenRGB "Static"): per zone `5D B3
//!   <zone + 1> 00 <R G B> FF 00`, followed by `5D B5` (set) and `5D B4`
//!   (apply), exactly as OpenRGB sends them for every colour change. ASUS'
//!   own tooling documents no separate save command for these; whether the
//!   apply report also stores the colour in the keyboard is not known (see
//!   the module notes in `asus_aura_core.rs`).

use std::collections::HashSet;
use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDeviceInfo, BUS_USB};
use crate::openrgb::OpenRgbController;

use super::{FeatureIo, ASUS_VID};

const DRIVER_NAME: &str = "asus_aura_core";

/// `REGISTER_HID_DETECTOR("ASUS Aura Core", ..., 0x0B05, pid)`.
const PRODUCT_IDS: [u16; 3] = [0x1854, 0x1866, 0x1869];

const MESSAGE_SIZE: usize = 64;

const REPORT_KEYBOARD: u8 = 0x5D;
const REPORT_GA15DH: u8 = 0x5E;

const COMMAND_UPDATE: u8 = 0xB3;
const COMMAND_APPLY: u8 = 0xB4;
const COMMAND_SET: u8 = 0xB5;
const COMMAND_DIRECT: u8 = 0xBC;

const MODE_STATIC: u8 = 0;
/// The speed OpenRGB sends for modes without a speed.
const SPEED_NONE: u8 = 0xFF;

const ID_STRING: &[u8; 15] = b"ASUS Tech.Inc.\0";

/// OpenRGB controller names this driver replaces.
const OPENRGB_KEYBOARD: &str = "ASUS Aura Keyboard";
const OPENRGB_GA15DH: &str = "ASUS Aura GA15DH";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Keyboard,
    Ga15dh,
}

/// `AuraDeviceDescriptor`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Descriptor {
    kind: Kind,
    /// Length of the feature reports sent.
    buffer_size: usize,
    report_id: u8,
    num_leds: usize,
    max_leds_per_message: usize,
    supports_direct: bool,
}

impl Kind {
    fn descriptor(self) -> Descriptor {
        match self {
            Kind::Keyboard => Descriptor {
                kind: self,
                buffer_size: 17,
                report_id: REPORT_KEYBOARD,
                num_leds: 4,
                max_leds_per_message: 0,
                supports_direct: false,
            },
            Kind::Ga15dh => Descriptor {
                kind: self,
                buffer_size: 64,
                report_id: REPORT_GA15DH,
                num_leds: 20,
                max_leds_per_message: 16,
                supports_direct: true,
            },
        }
    }

    fn device_name(self) -> &'static str {
        match self {
            Kind::Keyboard => OPENRGB_KEYBOARD,
            Kind::Ga15dh => OPENRGB_GA15DH,
        }
    }

    fn zone_name(self) -> &'static str {
        match self {
            Kind::Keyboard => "Keyboard",
            Kind::Ga15dh => "GA15DH",
        }
    }

    fn device_kind(self) -> DeviceKind {
        match self {
            Kind::Keyboard => DeviceKind::Keyboard,
            Kind::Ga15dh => DeviceKind::LedStrip,
        }
    }
}

type Packet = [u8; MESSAGE_SIZE];

fn blank(report_id: u8, command: u8) -> Packet {
    let mut packet = [0u8; MESSAGE_SIZE];
    packet[0] = report_id;
    packet[1] = command;
    packet
}

/// `SendUpdate`: sets one zone to a mode and colour.
fn update_packet(desc: &Descriptor, zone: u8, mode: u8, speed: u8, dir: u8, color: Rgb) -> Packet {
    let mut packet = blank(desc.report_id, COMMAND_UPDATE);

    // Keyboards count their zones from 1
    packet[2] = if desc.kind == Kind::Keyboard {
        zone + 1
    } else {
        zone
    };
    packet[3] = mode;
    packet[4] = color.r;
    packet[5] = color.g;
    packet[6] = color.b;
    packet[7] = speed;
    packet[8] = dir;
    packet
}

fn set_packet(desc: &Descriptor) -> Packet {
    blank(desc.report_id, COMMAND_SET)
}

fn apply_packet(desc: &Descriptor) -> Packet {
    blank(desc.report_id, COMMAND_APPLY)
}

/// The header of one direct-mode message: `5E BC D0 01 02 00 <n> <count> 00`.
fn direct_header(desc: &Descriptor, message: u8, count: usize) -> Packet {
    let mut packet = blank(desc.report_id, COMMAND_DIRECT);
    packet[2] = 0xD0;
    packet[3] = 0x01;
    packet[4] = 0x02;
    packet[5] = 0x00;
    packet[6] = message;
    packet[7] = count as u8;
    packet[8] = 0x00;
    packet
}

/// `InitDirectMode`: the `D0` announcement, then one header per chunk.
fn direct_init_packets(desc: &Descriptor) -> Vec<Packet> {
    if !desc.supports_direct {
        return Vec::new();
    }

    let mut first = blank(desc.report_id, COMMAND_DIRECT);
    first[2] = 0xD0;
    let mut packets = vec![first];

    let mut remaining = desc.num_leds;
    let mut message = 0u8;

    while remaining > 0 {
        packets.push(direct_header(
            desc,
            message,
            remaining.min(desc.max_leds_per_message),
        ));
        message += 1;
        remaining = remaining.saturating_sub(desc.max_leds_per_message);
    }

    packets
}

/// `UpdateDirect`: the colours, 16 LEDs per message; missing colours are
/// black.
fn direct_update_packets(desc: &Descriptor, colors: &[Rgb]) -> Vec<Packet> {
    if !desc.supports_direct {
        return Vec::new();
    }

    let mut packets = Vec::new();
    let mut message = 0u8;
    let mut next = 0usize;

    while next < desc.num_leds {
        let count = (desc.num_leds - next).min(desc.max_leds_per_message);
        let mut packet = direct_header(desc, message, count);

        for led in 0..count {
            let color = colors.get(next + led).copied().unwrap_or(Rgb::BLACK);
            let at = 9 + led * 3;
            packet[at] = color.r;
            packet[at + 1] = color.g;
            packet[at + 2] = color.b;
        }

        packets.push(packet);
        message += 1;
        next += count;
    }

    packets
}

/// `SendIdString`.
fn id_string_packet(desc: &Descriptor) -> Packet {
    let mut packet = [0u8; MESSAGE_SIZE];
    packet[0] = desc.report_id;
    packet[1..1 + ID_STRING.len()].copy_from_slice(ID_STRING);
    packet
}

/// `SendQuery`.
fn query_packet(desc: &Descriptor) -> Packet {
    let mut packet = [0u8; MESSAGE_SIZE];
    packet[..6].copy_from_slice(&[desc.report_id, 0x05, 0x20, 0x31, 0x00, 0x10]);
    packet
}

/// `IdentifyDevice`: asks for feature report 0x5D, then 0x5E.
fn identify(io: &mut dyn FeatureIo) -> Option<Kind> {
    let mut buffer = [0u8; MESSAGE_SIZE];
    buffer[0] = REPORT_KEYBOARD;

    match io.get_feature_report(&mut buffer) {
        Ok(read) if read > 0 => Some(Kind::Keyboard),
        Ok(_) => None,
        Err(_) => {
            buffer = [0u8; MESSAGE_SIZE];
            buffer[0] = REPORT_GA15DH;

            match io.get_feature_report(&mut buffer) {
                Ok(read) if read > 0 => Some(Kind::Ga15dh),
                _ => None,
            }
        }
    }
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.bus_type == BUS_USB && node.vendor_id == ASUS_VID && PRODUCT_IDS.contains(&node.product_id)
}

fn build_info(node: &HidDeviceInfo, kind: Kind) -> DeviceInfo {
    let desc = kind.descriptor();

    DeviceInfo {
        id: node.stable_id(),
        name: kind.device_name().to_string(),
        vendor: "ASUS".to_string(),
        kind: kind.device_kind(),
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed(kind.zone_name(), desc.num_leds)],
    }
}

struct AuraCore {
    info: DeviceInfo,
    desc: Descriptor,
    io: Box<dyn FeatureIo>,
    /// The GA15DH handshake has been sent.
    handshake_done: bool,
    /// Direct mode has been announced.
    direct_started: bool,
}

impl AuraCore {
    fn send(&mut self, packet: &Packet, what: &str) -> Result<(), Error> {
        self.io
            .send_feature_report(&packet[..self.desc.buffer_size])
            .map(|_| ())
            .map_err(|err| Error::io(format!("{what} on {}", self.info.name), err))
    }

    /// `Handshake()`: GA15DH only.
    fn handshake(&mut self) -> Result<(), Error> {
        let id = id_string_packet(&self.desc);
        self.send(&id, "sending the id string")?;
        self.read_answer();

        let query = query_packet(&self.desc);
        self.send(&query, "sending the query")?;
        self.read_answer();
        Ok(())
    }

    /// OpenRGB reads and ignores the answers.
    fn read_answer(&mut self) {
        let mut buffer = [0u8; MESSAGE_SIZE];
        buffer[0] = self.desc.report_id;
        let _ = self.io.get_feature_report(&mut buffer);
    }
}

impl Device for AuraCore {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.desc.num_leds {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.desc.num_leds,
                colors.len()
            )));
        }

        match self.desc.kind {
            Kind::Keyboard => {
                for (zone, &color) in colors.iter().enumerate() {
                    let update =
                        update_packet(&self.desc, zone as u8, MODE_STATIC, SPEED_NONE, 0, color);
                    self.send(&update, "setting a zone")?;
                    let set = set_packet(&self.desc);
                    self.send(&set, "sending set")?;
                    let apply = apply_packet(&self.desc);
                    self.send(&apply, "sending apply")?;
                }
            }
            Kind::Ga15dh => {
                if !self.handshake_done {
                    self.handshake()?;
                    self.handshake_done = true;
                }

                if !self.direct_started {
                    for packet in direct_init_packets(&self.desc) {
                        self.send(&packet, "starting direct mode")?;
                    }

                    self.direct_started = true;
                }

                for packet in direct_update_packets(&self.desc, colors) {
                    self.send(&packet, "sending colours")?;
                }
            }
        }

        Ok(())
    }
}

pub(super) struct AsusAuraCore;

/// Opens a node; replaced in tests.
type Opener<'a> = &'a dyn Fn(&HidDeviceInfo) -> io::Result<Box<dyn FeatureIo>>;

fn detect_nodes(
    ctx: &mut DetectContext,
    nodes: Vec<HidDeviceInfo>,
    open: Opener<'_>,
) -> Vec<Box<dyn Device>> {
    let mut devices: Vec<Box<dyn Device>> = Vec::new();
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

        let Some(kind) = identify(io.as_mut()) else {
            continue;
        };

        let info = build_info(&node, kind);

        if !found.insert(info.id.clone()) {
            continue;
        }

        ctx.log(format!("{path}: {}", info.name));
        devices.push(Box::new(AuraCore {
            info,
            desc: kind.descriptor(),
            io,
            handshake_done: false,
            direct_started: false,
        }));
    }

    devices
}

impl Driver for AsusAuraCore {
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

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    let kind = match controller.name.as_str() {
        OPENRGB_KEYBOARD => Kind::Keyboard,
        OPENRGB_GA15DH => Kind::Ga15dh,
        _ => return None,
    };

    let colors = controller.effective_colors();

    if colors.len() != kind.descriptor().num_leds {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;

    Some(DeviceConfig::new(
        node.stable_id(),
        kind.device_name(),
        colors,
    ))
}

#[cfg(test)]
mod tests {
    use super::super::testing::{node, FakeIo};
    use super::*;
    use crate::dmi::DmiInfo;
    use crate::openrgb::OpenRgbMode;

    fn keyboard() -> Descriptor {
        Kind::Keyboard.descriptor()
    }

    fn strip() -> Descriptor {
        Kind::Ga15dh.descriptor()
    }

    #[test]
    fn keyboard_update_counts_zones_from_one() {
        let packet = update_packet(
            &keyboard(),
            0,
            MODE_STATIC,
            SPEED_NONE,
            0,
            Rgb::new(1, 2, 3),
        );
        assert_eq!(&packet[..9], &[0x5D, 0xB3, 0x01, 0x00, 1, 2, 3, 0xFF, 0x00]);
        assert!(packet[9..].iter().all(|&byte| byte == 0));

        let packet = update_packet(&keyboard(), 3, MODE_STATIC, SPEED_NONE, 0, Rgb::WHITE);
        assert_eq!(packet[2], 0x04);
    }

    #[test]
    fn set_and_apply_reports() {
        assert_eq!(&set_packet(&keyboard())[..3], &[0x5D, 0xB5, 0x00]);
        assert_eq!(&apply_packet(&keyboard())[..3], &[0x5D, 0xB4, 0x00]);
    }

    #[test]
    fn ga15dh_direct_init_matches_openrgb() {
        let packets = direct_init_packets(&strip());

        assert_eq!(packets.len(), 3);
        assert_eq!(&packets[0][..4], &[0x5E, 0xBC, 0xD0, 0x00]);
        assert_eq!(
            &packets[1][..9],
            &[0x5E, 0xBC, 0xD0, 0x01, 0x02, 0x00, 0x00, 16, 0x00]
        );
        assert_eq!(
            &packets[2][..9],
            &[0x5E, 0xBC, 0xD0, 0x01, 0x02, 0x00, 0x01, 4, 0x00]
        );
        assert!(direct_init_packets(&keyboard()).is_empty());
    }

    #[test]
    fn ga15dh_direct_update_splits_in_sixteens() {
        let colors: Vec<Rgb> = (0..20).map(|led| Rgb::new(led, led + 1, led + 2)).collect();
        let packets = direct_update_packets(&strip(), &colors);

        assert_eq!(packets.len(), 2);
        assert_eq!(packets[0][6], 0);
        assert_eq!(packets[0][7], 16);
        assert_eq!(&packets[0][9..12], &[0, 1, 2]);
        assert_eq!(&packets[0][54..57], &[15, 16, 17]);
        assert!(packets[0][57..].iter().all(|&byte| byte == 0));
        assert_eq!(packets[1][6], 1);
        assert_eq!(packets[1][7], 4);
        assert_eq!(&packets[1][9..12], &[16, 17, 18]);
        assert_eq!(&packets[1][18..21], &[19, 20, 21]);
        assert!(packets[1][21..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn short_colour_lists_are_padded_with_black() {
        let packets = direct_update_packets(&strip(), &[Rgb::WHITE]);
        assert_eq!(&packets[0][9..12], &[255, 255, 255]);
        assert_eq!(&packets[0][12..15], &[0, 0, 0]);
    }

    #[test]
    fn handshake_reports() {
        let id = id_string_packet(&strip());
        assert_eq!(id[0], 0x5E);
        assert_eq!(&id[1..16], b"ASUS Tech.Inc.\0");
        assert!(id[16..].iter().all(|&byte| byte == 0));

        assert_eq!(
            &query_packet(&strip())[..7],
            &[0x5E, 0x05, 0x20, 0x31, 0x00, 0x10, 0x00]
        );
    }

    #[test]
    fn identification_tries_the_keyboard_report_first() {
        let mut io = FakeIo::new();
        io.answer_feature(Ok(vec![0x5D; 17]));
        assert_eq!(identify(&mut io), Some(Kind::Keyboard));
        assert_eq!(io.sent().len(), 0, "identification only reads");

        let mut io = FakeIo::new();
        io.answer_feature(Err(io::Error::other("no such report")));
        io.answer_feature(Ok(vec![0x5E; 64]));
        assert_eq!(identify(&mut io), Some(Kind::Ga15dh));

        let mut io = FakeIo::new();
        io.answer_feature(Err(io::Error::other("no such report")));
        io.answer_feature(Err(io::Error::other("no such report")));
        assert_eq!(identify(&mut io), None);

        // A zero-length answer is neither
        let mut io = FakeIo::new();
        io.answer_feature(Ok(Vec::new()));
        assert_eq!(identify(&mut io), None);
    }

    fn device(kind: Kind, io: FakeIo) -> AuraCore {
        let n = node("/dev/hidraw3", 0x1866, "SER1", None);
        AuraCore {
            info: build_info(&n, kind),
            desc: kind.descriptor(),
            io: Box::new(io),
            handshake_done: false,
            direct_started: false,
        }
    }

    #[test]
    fn keyboard_writes_update_set_apply_per_zone() {
        let io = FakeIo::new();
        let sent = io.sent_handle();
        let mut device = device(Kind::Keyboard, io);

        let colors = [
            Rgb::new(1, 0, 0),
            Rgb::new(0, 2, 0),
            Rgb::new(0, 0, 3),
            Rgb::WHITE,
        ];
        device.set_colors(&colors).unwrap();

        let sent = sent.lock().unwrap();
        assert_eq!(sent.len(), 12);
        assert!(sent.iter().all(|packet| packet.len() == 17));
        assert_eq!(&sent[0][..7], &[0x5D, 0xB3, 1, 0, 1, 0, 0]);
        assert_eq!(&sent[1][..2], &[0x5D, 0xB5]);
        assert_eq!(&sent[2][..2], &[0x5D, 0xB4]);
        assert_eq!(&sent[9][..7], &[0x5D, 0xB3, 4, 0, 255, 255, 255]);
    }

    #[test]
    fn wrong_colour_count_is_refused() {
        let mut device = device(Kind::Ga15dh, FakeIo::new());
        let err = device.set_colors(&[Rgb::WHITE; 3]).unwrap_err();
        assert!(err.to_string().contains("takes 20 colours"));
    }

    #[test]
    fn ga15dh_handshakes_and_announces_direct_mode_once() {
        let io = FakeIo::new();
        let sent = io.sent_handle();
        let mut device = device(Kind::Ga15dh, io);
        let colors = [Rgb::new(9, 8, 7); 20];

        device.set_colors(&colors).unwrap();
        // id string, query, 3 direct init reports, 2 colour reports
        assert_eq!(sent.lock().unwrap().len(), 7);
        assert!(sent.lock().unwrap().iter().all(|packet| packet.len() == 64));
        assert_eq!(&sent.lock().unwrap()[0][1..5], b"ASUS");
        assert_eq!(
            &sent.lock().unwrap()[1][..6],
            &[0x5E, 5, 0x20, 0x31, 0, 0x10]
        );

        device.set_colors(&colors).unwrap();
        // The second call only streams the colours
        assert_eq!(sent.lock().unwrap().len(), 9);
        assert_eq!(&sent.lock().unwrap()[7][9..12], &[9, 8, 7]);
    }

    #[test]
    fn a_failed_write_is_reported_and_retried_from_the_start() {
        let mut io = FakeIo::new();
        io.fail_sends_after(1);
        let sent = io.sent_handle();
        let mut device = device(Kind::Ga15dh, io);

        assert!(device.set_colors(&[Rgb::BLACK; 20]).is_err());
        assert!(!device.handshake_done);
        assert!(!device.direct_started);
        assert_eq!(sent.lock().unwrap().len(), 1);
    }

    #[test]
    fn candidates_are_the_three_usb_product_ids() {
        for pid in [0x1854, 0x1866, 0x1869] {
            assert!(is_candidate(&node("/dev/hidraw1", pid, "", None)));
        }

        assert!(!is_candidate(&node("/dev/hidraw1", 0x19B6, "", None)));
        let mut other = node("/dev/hidraw1", 0x1866, "", None);
        other.vendor_id = 0x046D;
        assert!(!is_candidate(&other));
        other.vendor_id = ASUS_VID;
        other.bus_type = hid::BUS_BLUETOOTH;
        assert!(!is_candidate(&other));
    }

    #[test]
    fn detection_identifies_claims_and_skips_claimed_nodes() {
        let nodes = vec![
            node("/dev/hidraw1", 0x1866, "SER1", Some(0)),
            node("/dev/hidraw2", 0x1866, "SER1", Some(1)),
            node("/dev/hidraw3", 0x1869, "SER2", Some(0)),
        ];
        let mut ctx =
            DetectContext::with_parts(Vec::new(), nodes.clone(), DmiInfo::default(), true);
        // The laptop driver took hidraw3
        assert!(ctx.claim("/dev/hidraw3"));

        let opened = std::cell::RefCell::new(Vec::new());
        let devices = detect_nodes(&mut ctx, nodes, &|node| {
            opened.borrow_mut().push(node.path.display().to_string());
            let mut io = FakeIo::new();

            if node.path.ends_with("hidraw1") {
                io.answer_feature(Ok(vec![0x5D; 17]));
            } else {
                io.answer_feature(Err(io::Error::other("no")));
                io.answer_feature(Err(io::Error::other("no")));
            }

            Ok(Box::new(io) as Box<dyn FeatureIo>)
        });

        assert_eq!(*opened.borrow(), ["/dev/hidraw1", "/dev/hidraw2"]);
        assert_eq!(devices.len(), 1);

        let info = devices[0].info();
        assert_eq!(info.id, "hid:0b05:1866:SER1");
        assert_eq!(info.name, "ASUS Aura Keyboard");
        assert_eq!(info.kind, DeviceKind::Keyboard);
        assert_eq!(info.led_count(), 4);
        assert_eq!(info.driver, "asus_aura_core");
        assert_eq!(info.location, "HID: /dev/hidraw1");
    }

    fn controller(name: &str, location: &str, leds: usize) -> OpenRgbController {
        OpenRgbController {
            name: name.to_string(),
            vendor: "ASUS".to_string(),
            location: location.to_string(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: "Static".to_string(),
                colors: Vec::new(),
            }],
            colors: vec![Rgb::new(1, 2, 3); leds],
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_openrgb_controllers() {
        let nodes = vec![node("/dev/hidraw4", 0x1869, "ABC", Some(0))];

        let config = import_with(
            &controller("ASUS Aura GA15DH", "HID: /dev/hidraw4", 20),
            &nodes,
        )
        .unwrap();
        assert_eq!(config.id, "hid:0b05:1869:ABC");
        assert_eq!(config.name, "ASUS Aura GA15DH");
        assert_eq!(config.colors.len(), 20);

        // Wrong LED count, unknown node, unknown name
        for wrong in [
            controller("ASUS Aura GA15DH", "HID: /dev/hidraw4", 4),
            controller("ASUS Aura GA15DH", "HID: /dev/hidraw9", 20),
            controller("Other", "HID: /dev/hidraw4", 20),
        ] {
            assert!(import_with(&wrong, &nodes).is_none());
        }
    }
}
