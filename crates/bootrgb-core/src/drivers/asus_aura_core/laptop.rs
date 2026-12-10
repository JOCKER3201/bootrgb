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
//! module notes in `asus_aura_core.rs`).
//!
//! # Lighting modes
//!
//! The fifteen modes of `RGBController_AsusAuraCoreLaptop`, the same for
//! every model (see [`laptop_modes`]). "Direct" sends the brightness of its
//! settings, `5D BC 00 ...` and the colours, like the colour path. Every
//! other mode is `DeviceUpdateMode`: `AsusAuraCoreLaptopController::SetMode`
//! sends the update report `5D B3 00 <mode> <R1 G1 B1> <speed> <direction>
//! <random> <R2 G2 B2>`, the apply report `5D B4` and the brightness report
//! `5D BA C5 C4 <brightness>`. Speed and brightness are sent also for modes
//! that do not offer them (OpenRGB's initial values: Static still sends the
//! normal speed, Off sends zero speed and brightness). The direction byte is
//! OpenRGB's direction number (left 0, right 1, up 2, down 3); the random
//! byte is `0xFF` for random colours. None of these reports is a save
//! command. After any mode other than "Direct" at full brightness, the next
//! [`Device::set_colors`] sends the brightness and `5D BC 00` again.

use std::collections::HashSet;
use std::io;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDeviceInfo, BUS_USB};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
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
const CMD_UPDATE: u8 = 0xB3;
const CMD_APPLY: u8 = 0xB4;
const CMD_LAYOUT: u8 = 0x05;

const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u8 = 3;
/// `ASUSAURACORELAPTOP_MODE_DIRECT`.
const MODE_DIRECT: u32 = 0xFF;
const SPEED_SLOWEST: u32 = 0xE1;
const SPEED_NORMAL: u32 = 0xEB;
const SPEED_FASTEST: u32 = 0xF5;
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

/// A mode with brightness, the shape of every laptop mode but Off.
fn lit(name: &str, value: u32) -> ModeInfo {
    ModeInfo::new(name, value).with_brightness(
        BRIGHTNESS_MIN,
        u32::from(BRIGHTNESS_MAX),
        u32::from(BRIGHTNESS_MAX),
    )
}

/// A mode with the usual speed range.
fn quick(mode: ModeInfo) -> ModeInfo {
    mode.with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
}

/// The modes of every Aura Core laptop, in OpenRGB's order. The default
/// colour of each mode-specific colour is black, like OpenRGB's resized
/// colour vectors.
fn laptop_modes() -> Vec<ModeInfo> {
    let black = [Rgb::BLACK];

    // Static offers no speed but OpenRGB initialises one and sends it
    let mut static_mode = lit("Static", 0x00).with_mode_colors(1, 1, &black);
    static_mode.speed_min = SPEED_SLOWEST;
    static_mode.speed_max = SPEED_FASTEST;
    static_mode.defaults.speed = SPEED_NORMAL;

    vec![
        lit("Direct", MODE_DIRECT).with_per_led_colors(),
        static_mode,
        quick(lit("Breathing", 0x01))
            .with_mode_colors(1, 2, &black)
            .with_random_colors(),
        quick(lit("Flashing", 0x0A))
            .with_mode_colors(1, 1, &black)
            .with_random_colors(),
        quick(lit("Spectrum Cycle", 0x02)),
        quick(lit("Rainbow Wave", 0x03)).with_directions(
            ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD,
            Direction::Left,
        ),
        quick(lit("Starry Night", 0x04))
            .with_mode_colors(1, 2, &black)
            .with_random_colors(),
        quick(lit("Rain", 0x05)),
        quick(lit("Reactive - Fade", 0x06))
            .with_mode_colors(1, 1, &black)
            .with_random_colors(),
        quick(lit("Reactive - Laser", 0x07))
            .with_mode_colors(1, 1, &black)
            .with_random_colors(),
        quick(lit("Reactive - Ripple", 0x08))
            .with_mode_colors(1, 1, &black)
            .with_random_colors(),
        quick(lit("Comet", 0x0B))
            .with_mode_colors(1, 1, &black)
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        quick(lit("Flash N Dash", 0x0C))
            .with_mode_colors(1, 1, &black)
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        quick(lit("Keystone", 0x0D)).with_mode_colors(1, 1, &black),
        ModeInfo::new("Off", 0x00),
    ]
}

/// `SendUpdate`: zone 0 with the mode, its first colour, speed, direction,
/// the random flag and the second colour.
fn update_packet(
    mode: u8,
    speed: u8,
    direction: u8,
    random: u8,
    color1: Rgb,
    color2: Rgb,
) -> Packet {
    let mut packet = blank(CMD_UPDATE);
    packet[2] = 0;
    packet[3] = mode;
    packet[4..7].copy_from_slice(&[color1.r, color1.g, color1.b]);
    packet[7] = speed;
    packet[8] = direction;
    packet[9] = random;
    packet[10..13].copy_from_slice(&[color2.r, color2.g, color2.b]);
    packet
}

/// `SendApply`.
fn apply_packet() -> Packet {
    blank(CMD_APPLY)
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

impl AuraLaptop {
    /// The colour count check shared by the colour paths.
    fn check_colors(&self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() == self.info.led_count() {
            Ok(())
        } else {
            Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )))
        }
    }

    /// Brightness and `5D BC 00`: leaves the effect and starts direct
    /// control. `started` stays set only while the colour path's brightness
    /// (the maximum) is the one on the device, so the next `set_colors`
    /// restores it otherwise.
    fn start_direct(&mut self, brightness: u8) -> Result<(), Error> {
        self.started = false;
        self.send(&brightness_packet(brightness), "setting the brightness")?;
        self.send(&init_direct_packet(), "starting direct mode")?;
        self.started = brightness == BRIGHTNESS_MAX;
        Ok(())
    }

    fn send_direct(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let buffer = self.color_buffer(colors);

        for packet in direct_packets(&buffer) {
            self.send(&packet, "sending colours")?;
        }

        Ok(())
    }
}

impl Device for AuraLaptop {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.check_colors(colors)?;

        if !self.started {
            self.start_direct(BRIGHTNESS_MAX)?;
        }

        self.send_direct(colors)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        laptop_modes()
    }

    /// `DeviceUpdateMode` (`SetMode`), plus the colours for "Direct".
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = laptop_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        if mode.value == MODE_DIRECT {
            self.check_colors(colors)?;
            self.start_direct(settings.brightness as u8)?;
            return self.send_direct(colors);
        }

        // The next colour write has to leave the effect again, also when
        // this one fails half way
        self.started = false;

        let random = if settings.color_mode == ColorMode::Random {
            0xFF
        } else {
            0
        };
        let color = |at: usize| settings.colors.get(at).copied().unwrap_or(Rgb::BLACK);

        let update = update_packet(
            mode.value as u8,
            settings.speed as u8,
            settings.direction.openrgb_value() as u8,
            random,
            color(0),
            color(1),
        );
        self.send(&update, "setting the mode")?;
        self.send(&apply_packet(), "sending apply")?;
        self.send(
            &brightness_packet(settings.brightness as u8),
            "setting the brightness",
        )?;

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
    use crate::mode::{check_modes, find_mode, ModeChoice};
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

    fn mode_settings(name: &str, choice: ModeChoice) -> (usize, ModeSettings) {
        let modes = laptop_modes();
        let index = find_mode(&modes, name).unwrap();
        (index, modes[index].settings(&choice))
    }

    fn sent_by_mode(name: &str, choice: ModeChoice) -> Vec<Vec<u8>> {
        let io = FakeIo::new();
        let sent = io.sent_handle();
        let mut device = laptop("G814JV", io);
        let (index, settings) = mode_settings(name, choice);
        let colors = vec![Rgb::WHITE; device.info.led_count()];

        device.set_mode(index, &settings, &colors).unwrap();
        let sent = sent.lock().unwrap().clone();
        sent
    }

    #[test]
    fn mode_list_follows_openrgb() {
        let modes = laptop_modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 15);

        let listed: Vec<(&str, u32)> = modes
            .iter()
            .map(|mode| (mode.name.as_str(), mode.value))
            .collect();
        assert_eq!(
            listed,
            [
                ("Direct", 0xFF),
                ("Static", 0x00),
                ("Breathing", 0x01),
                ("Flashing", 0x0A),
                ("Spectrum Cycle", 0x02),
                ("Rainbow Wave", 0x03),
                ("Starry Night", 0x04),
                ("Rain", 0x05),
                ("Reactive - Fade", 0x06),
                ("Reactive - Laser", 0x07),
                ("Reactive - Ripple", 0x08),
                ("Comet", 0x0B),
                ("Flash N Dash", 0x0C),
                ("Keystone", 0x0D),
                ("Off", 0x00),
            ]
        );

        let direct = &modes[0];
        assert_eq!(
            direct.flags,
            ModeFlags::PER_LED_COLOR | ModeFlags::BRIGHTNESS
        );
        assert_eq!(
            (
                direct.brightness_min,
                direct.brightness_max,
                direct.defaults.brightness
            ),
            (0, 3, 3)
        );

        // Static: no speed flag, but the speed OpenRGB initialises
        let static_mode = &modes[1];
        assert!(!static_mode.has_speed());
        assert_eq!(static_mode.defaults.speed, 0xEB);
        assert_eq!((static_mode.colors_min, static_mode.colors_max), (1, 1));
        assert_eq!(static_mode.defaults.color_mode, ColorMode::ModeSpecific);

        let breathing = &modes[2];
        assert_eq!((breathing.colors_min, breathing.colors_max), (1, 2));
        assert_eq!(breathing.defaults.colors.len(), 1);
        assert_eq!(
            breathing.color_modes(),
            [ColorMode::ModeSpecific, ColorMode::Random]
        );
        assert_eq!(
            (
                breathing.speed_min,
                breathing.speed_max,
                breathing.defaults.speed
            ),
            (0xE1, 0xF5, 0xEB)
        );

        assert_eq!(
            modes[5].directions(),
            [
                Direction::Left,
                Direction::Right,
                Direction::Up,
                Direction::Down
            ]
        );
        assert_eq!(modes[11].directions(), [Direction::Left, Direction::Right]);
        assert!(modes[13].directions().is_empty());
        assert_eq!(modes[14].flags, ModeFlags::NONE);
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn every_model_has_the_same_modes() {
        let device = laptop("G533ZM", FakeIo::new());
        assert_eq!(device.modes(), laptop_modes());
        assert!(device.zone_modes(0).is_empty());
    }

    #[test]
    fn static_mode_sends_update_apply_brightness() {
        let sent = sent_by_mode(
            "Static",
            ModeChoice {
                colors: Some(vec![Rgb::new(1, 2, 3)]),
                ..ModeChoice::new("Static")
            },
        );

        assert_eq!(sent.len(), 3);
        assert!(sent.iter().all(|packet| packet.len() == 64));
        assert_eq!(
            &sent[0][..13],
            &[0x5D, 0xB3, 0, 0x00, 1, 2, 3, 0xEB, 0, 0, 0, 0, 0]
        );
        assert_eq!(&sent[1][..3], &[0x5D, 0xB4, 0]);
        assert_eq!(&sent[2][..6], &[0x5D, 0xBA, 0xC5, 0xC4, 3, 0]);
    }

    #[test]
    fn breathing_carries_speed_brightness_two_colours() {
        let sent = sent_by_mode(
            "Breathing",
            ModeChoice {
                speed: Some(0xF0),
                brightness: Some(2),
                colors: Some(vec![Rgb::new(10, 20, 30), Rgb::new(40, 50, 60)]),
                ..ModeChoice::new("Breathing")
            },
        );

        assert_eq!(
            &sent[0][..13],
            &[0x5D, 0xB3, 0, 0x01, 10, 20, 30, 0xF0, 0, 0, 40, 50, 60]
        );
        assert_eq!(sent[2][4], 2);
    }

    #[test]
    fn random_colours_set_the_random_byte() {
        let sent = sent_by_mode(
            "Flashing",
            ModeChoice {
                color_mode: Some(ColorMode::Random),
                ..ModeChoice::new("Flashing")
            },
        );

        // Default colour (black), normal speed, random flag
        assert_eq!(
            &sent[0][..13],
            &[0x5D, 0xB3, 0, 0x0A, 0, 0, 0, 0xEB, 0, 0xFF, 0, 0, 0]
        );
    }

    #[test]
    fn rainbow_wave_direction_is_openrgbs_number() {
        for (direction, byte) in [
            (Direction::Left, 0),
            (Direction::Right, 1),
            (Direction::Up, 2),
            (Direction::Down, 3),
        ] {
            let sent = sent_by_mode(
                "Rainbow Wave",
                ModeChoice {
                    direction: Some(direction),
                    speed: Some(0xE1),
                    ..ModeChoice::new("Rainbow Wave")
                },
            );

            assert_eq!(
                &sent[0][..13],
                &[0x5D, 0xB3, 0, 0x03, 0, 0, 0, 0xE1, byte, 0, 0, 0, 0]
            );
        }
    }

    #[test]
    fn comet_sends_one_colour_and_a_direction() {
        let sent = sent_by_mode(
            "Comet",
            ModeChoice {
                direction: Some(Direction::Right),
                colors: Some(vec![Rgb::new(7, 8, 9)]),
                ..ModeChoice::new("Comet")
            },
        );

        assert_eq!(
            &sent[0][..13],
            &[0x5D, 0xB3, 0, 0x0B, 7, 8, 9, 0xEB, 1, 0, 0, 0, 0]
        );
    }

    #[test]
    fn off_sends_zero_speed_and_brightness() {
        let sent = sent_by_mode("Off", ModeChoice::new("Off"));

        assert_eq!(sent.len(), 3);
        assert!(sent[0][2..13].iter().all(|&byte| byte == 0));
        assert_eq!(&sent[0][..2], &[0x5D, 0xB3]);
        assert_eq!(&sent[2][..5], &[0x5D, 0xBA, 0xC5, 0xC4, 0]);
    }

    #[test]
    fn direct_mode_uses_its_brightness_and_the_colour_path() {
        let io = FakeIo::new();
        let sent = io.sent_handle();
        let mut device = laptop("G814JV", io);
        let colors = vec![Rgb::new(5, 6, 7); device.info.led_count()];
        let (index, settings) = mode_settings(
            "Direct",
            ModeChoice {
                brightness: Some(1),
                ..ModeChoice::new("Direct")
            },
        );

        device.set_mode(index, &settings, &colors).unwrap();
        {
            let sent = sent.lock().unwrap();
            assert_eq!(sent.len(), 14);
            assert_eq!(&sent[0][..5], &[0x5D, 0xBA, 0xC5, 0xC4, 1]);
            assert_eq!(&sent[1][..3], &[0x5D, 0xBC, 0x00]);
        }

        // The colour path restores the full brightness the mode lowered
        device.set_colors(&colors).unwrap();
        {
            let sent = sent.lock().unwrap();
            assert_eq!(sent.len(), 28);
            assert_eq!(&sent[14][..5], &[0x5D, 0xBA, 0xC5, 0xC4, 3]);
            assert_eq!(&sent[15][..3], &[0x5D, 0xBC, 0x00]);
        }

        // At full brightness the colour path continues without a second start
        let (full, settings) = mode_settings("Direct", ModeChoice::new("Direct"));
        device.set_mode(full, &settings, &colors).unwrap();
        assert_eq!(sent.lock().unwrap().len(), 42);
        device.set_colors(&colors).unwrap();
        assert_eq!(sent.lock().unwrap().len(), 54);

        assert!(device.set_mode(index, &settings, &colors[1..]).is_err());
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let io = FakeIo::new();
        let reference = io.sent_handle();
        let mut fresh = laptop("G814JV", io);
        let colors: Vec<Rgb> = (0..fresh.info.led_count())
            .map(|led| Rgb::new(led as u8, 1, 2))
            .collect();
        fresh.set_colors(&colors).unwrap();
        let fresh = reference.lock().unwrap().clone();

        for index in 0..laptop_modes().len() {
            let io = FakeIo::new();
            let sent = io.sent_handle();
            let mut device = laptop("G814JV", io);
            let name = laptop_modes()[index].name.clone();
            let (_, settings) = mode_settings(&name, ModeChoice::new(&name));

            // Every mode, the direct one with a lowered brightness included
            let mut settings = settings;
            if name == "Direct" {
                settings.brightness = 1;
            }

            device.set_mode(index, &settings, &colors).unwrap();
            sent.lock().unwrap().clear();
            device.set_colors(&colors).unwrap();

            assert_eq!(*sent.lock().unwrap(), fresh, "after {name}");
        }
    }

    #[test]
    fn colours_after_an_effect_leave_it_again() {
        let io = FakeIo::new();
        let sent = io.sent_handle();
        let mut device = laptop("G814JV", io);
        let colors = vec![Rgb::WHITE; device.info.led_count()];

        device.set_colors(&colors).unwrap();
        let (index, settings) = mode_settings("Rain", ModeChoice::new("Rain"));
        device.set_mode(index, &settings, &colors).unwrap();
        assert_eq!(sent.lock().unwrap().len(), 14 + 3);

        device.set_colors(&colors).unwrap();
        let sent = sent.lock().unwrap();
        assert_eq!(sent.len(), 17 + 14);
        assert_eq!(&sent[17][..5], &[0x5D, 0xBA, 0xC5, 0xC4, 3]);
        assert_eq!(&sent[18][..3], &[0x5D, 0xBC, 0x00]);
        assert!(device.set_mode(99, &settings, &colors).is_err());
    }
}
