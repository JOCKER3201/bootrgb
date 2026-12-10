// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Robobloq monitor light strips (USB 1A86:FE07), the strip that sits on the
//! back of a monitor and sync-lights its surroundings.
//!
//! Ported from OpenRGB release 1.1, `Controllers/RobobloqLightStripController`
//! (`RobobloqLightStripController`, `RobobloqRangeMerger` and the "Static" and
//! "Direct" parts of `RGBController_RobobloqLightStrip`).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_PU(1A86, FE07, 0xFF00, 0x01)`: any
//! interface, usage page 0xFF00, usage 0x01. The node is opened and one
//! request is sent, the "read device info" command 0x82, which OpenRGB sends
//! as well. The reply carries the physical monitor size (inches), the LED
//! count, a UUID and the firmware version. A node that does not answer (or
//! reports zero LEDs) is skipped; OpenRGB would keep an LED-less device. The
//! request only reads, so a dry run behaves the same.
//!
//! Deviations from OpenRGB, on the safe side:
//!
//! - OpenRGB's `Initialize()` sends command 0x93 (`SET_OPEN_URL`, payload 0)
//!   at start-up, which by its own comment "tells the device (permanently)
//!   not to open a URL". That is a persistent setting and is never sent
//!   here. OpenRGB also uses it as a no-op to "unstick" a missing reply;
//!   this driver re-sends the read request instead.
//! - The dynamic speed (0x8A) written by `Initialize()` is not sent; only
//!   the static-colour path is exposed.
//!
//! # Writing colours
//!
//! OpenRGB's "Direct" mode. On the first call the brightness command 0x87
//! is sent with 255, the Direct mode's default (a value of 0 would be read as
//! maximum by the device). Then the colours go out as OpenRGB's `SetCustom`:
//! the per-LED colours are reduced by `MergeRobobloqRanges` to at most 34
//! `(start, end, R, G, B)` ranges (the official application does the same) and
//! sent with the multi-packet command 0x80 (`SET_SYNC_SCREEN`).
//!
//! Framing: single packets are `52 42 <len> <index> <command...> <checksum>`
//! padded to 64 bytes; multi packets are `53 43 <len hi> <len lo> <index>
//! <command> <payload...> <checksum>` padded to a multiple of 64 and sent in
//! 64-byte chunks. Every hidraw write carries report id 0. The checksum is
//! the low byte of the sum of all preceding bytes.
//!
//! Zones follow OpenRGB: a 34 inch monitor (15 LEDs per side) has "Right",
//! "Top" and "Left"; any other size has one "Light Strip" zone. The LED
//! count is read from the device, so zones are not resizable.

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x1A86;
const PRODUCT_ID: u16 = 0xFE07;
const USAGE_PAGE: u16 = 0xFF00;
const USAGE: u16 = 0x01;

const DEVICE_NAME: &str = "Robobloq Monitor Light Strip";
const VENDOR: &str = "Robobloq";

const CMD_SET_SYNC_SCREEN: u8 = 0x80;
const CMD_READ_DEVICE_INFO: u8 = 0x82;
const CMD_SET_BRIGHTNESS: u8 = 0x87;

/// `ROBOBLOQ_TUPLE_COUNT`: ranges per `SET_SYNC_SCREEN` update.
const TUPLE_COUNT: usize = 34;
/// Brightness of OpenRGB's Direct mode.
const DIRECT_BRIGHTNESS: u8 = 255;
/// Monitor size with a known per-side layout, and its LEDs per side.
const SIZE_WITH_SIDES: u8 = 34;
const LEDS_PER_SIDE: usize = 15;

/// Bytes of one hidraw report without the report id.
const REPORT_LEN: usize = 64;
/// Smallest valid answer to the device info request.
const INFO_REPLY_LEN: usize = 24;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(RobobloqLightStrip)]
}

/// The raw report transport; hidraw in production, a script in tests.
trait Port: Send {
    /// Writes one output report; `report[0]` is the report id.
    fn write_report(&mut self, report: &[u8]) -> io::Result<()>;

    /// Reads one input report; 0 means nothing arrived in time.
    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

impl Port for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<()> {
        self.write(report).map(|_| ())
    }

    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

/// What the device reports about itself (command 0x82).
#[derive(Clone, Debug, PartialEq, Eq)]
struct DeviceDetails {
    /// Monitor size in inches.
    physical_size: u8,
    led_count: u8,
    uuid: String,
    firmware: String,
}

/// Parses the answer to `CMD_READ_DEVICE_INFO`:
///
/// ```text
/// 52 42 19 02 82 00 05 01 | 22 01 00 47 cd ab c5 74 | 25 bc b7 dc e5 01 08 02
///                           |        |  uuid (8 bytes, from 12)  | fw (21..24)
///                           |        led count (71, byte 11)
///                           display size (34", byte 8)
/// ```
fn parse_details(reply: &[u8]) -> Option<DeviceDetails> {
    if reply.len() < INFO_REPLY_LEN {
        return None;
    }

    let uuid: String = reply[12..20]
        .iter()
        .map(|byte| format!("{byte:02x}"))
        .collect();

    Some(DeviceDetails {
        physical_size: reply[8],
        led_count: reply[11],
        uuid,
        firmware: format!("{}.{}.{}", reply[21], reply[22], reply[23]),
    })
}

fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0u8, |sum, byte| sum.wrapping_add(*byte))
}

/// `SendPacket`: `52 42 <len> <index> <command> <checksum>` padded to 64.
fn single_packet(index: u8, command: &[u8]) -> Result<[u8; REPORT_LEN], Error> {
    let length = command.len() + 5;

    if length > REPORT_LEN {
        return Err(Error::protocol(format!(
            "Robobloq command of {} bytes is too large",
            command.len()
        )));
    }

    let mut packet = [0u8; REPORT_LEN];
    packet[0] = 0x52;
    packet[1] = 0x42;
    packet[2] = length as u8;
    packet[3] = index;
    packet[4..4 + command.len()].copy_from_slice(command);
    packet[4 + command.len()] = checksum(&packet[..4 + command.len()]);
    Ok(packet)
}

/// `SendMultiPacket`: the whole message, padded to a multiple of 64 bytes.
fn multi_packet(index: u8, command: u8, payload: &[u8]) -> Vec<u8> {
    let length = (payload.len() + 7) as u16;
    let mut data = vec![
        0x53,
        0x43,
        (length >> 8) as u8,
        (length & 0xFF) as u8,
        index,
        command,
    ];
    data.extend_from_slice(payload);
    data.push(checksum(&data));

    let padded = data.len().div_ceil(REPORT_LEN) * REPORT_LEN;
    data.resize(padded, 0);
    data
}

/// A run of LEDs sent with one colour.
#[derive(Clone, Debug)]
struct LedRange {
    /// First LED, 1-based.
    start: usize,
    end: usize,
    count: usize,
    sum: [f64; 3],
    /// `(sum_r^2 + sum_g^2 + sum_b^2) / count`
    term: f64,
}

fn square_sum(sum: [f64; 3]) -> f64 {
    sum[0] * sum[0] + sum[1] * sum[1] + sum[2] * sum[2]
}

/// OpenRGB `MergeRobobloqRanges`: starts with one range per LED and
/// repeatedly merges the adjacent pair whose merge raises the squared error
/// least until `tuple_count` ranges remain. Returns `(start, R, G, B, end)`
/// tuples as flat bytes (LED numbers are 1-based).
fn merge_ranges(colors: &[Rgb], tuple_count: usize) -> Vec<u8> {
    if tuple_count == 0 {
        return Vec::new();
    }

    let mut ranges: Vec<LedRange> = colors
        .iter()
        .enumerate()
        .map(|(index, color)| {
            let sum = [f64::from(color.r), f64::from(color.g), f64::from(color.b)];
            LedRange {
                start: index + 1,
                end: index + 1,
                count: 1,
                sum,
                term: square_sum(sum),
            }
        })
        .collect();

    while ranges.len() > tuple_count {
        let mut best: Option<(usize, f64, f64)> = None;

        for index in 0..ranges.len() - 1 {
            let (left, right) = (&ranges[index], &ranges[index + 1]);
            let sum = [
                left.sum[0] + right.sum[0],
                left.sum[1] + right.sum[1],
                left.sum[2] + right.sum[2],
            ];
            let merged = square_sum(sum) / (left.count + right.count) as f64;
            let delta = left.term + right.term - merged;

            if best.is_none_or(|(_, best_delta, _)| delta < best_delta) {
                best = Some((index, delta, merged));
            }
        }

        let Some((index, _, merged)) = best else {
            break;
        };
        let right = ranges.remove(index + 1);
        let left = &mut ranges[index];

        left.end = right.end;
        left.count += right.count;
        for channel in 0..3 {
            left.sum[channel] += right.sum[channel];
        }
        left.term = merged;
    }

    let mut bytes = Vec::with_capacity(ranges.len() * 5);

    for range in &ranges {
        let average = |channel: usize| (range.sum[channel] / range.count as f64).round() as u8;

        bytes.push(range.start as u8);
        bytes.push(average(0));
        bytes.push(average(1));
        bytes.push(average(2));
        bytes.push(range.end as u8);
    }

    bytes
}

/// The OpenRGB zone layout for a strip.
fn zones_for(physical_size: u8, led_count: usize) -> Vec<ZoneInfo> {
    if physical_size == SIZE_WITH_SIDES && led_count >= LEDS_PER_SIDE * 2 {
        vec![
            ZoneInfo::fixed("Right", LEDS_PER_SIDE),
            ZoneInfo::fixed("Top", led_count - LEDS_PER_SIDE * 2),
            ZoneInfo::fixed("Left", LEDS_PER_SIDE),
        ]
    } else {
        vec![ZoneInfo::fixed("Light Strip", led_count)]
    }
}

/// The wire protocol over a [`Port`].
struct Protocol {
    port: Box<dyn Port>,
    packet_index: u8,
}

impl Protocol {
    fn new(port: Box<dyn Port>) -> Protocol {
        Protocol {
            port,
            packet_index: 0x02,
        }
    }

    fn write_report(&mut self, data: &[u8]) -> io::Result<()> {
        let mut report = Vec::with_capacity(REPORT_LEN + 1);
        report.push(0x00);
        report.extend_from_slice(data);
        self.port.write_report(&report)
    }

    fn drain(&mut self) -> io::Result<()> {
        let mut buffer = [0u8; REPORT_LEN];

        // The bound keeps a chattering device from stalling us.
        for _ in 0..64 {
            if self.port.read(&mut buffer, Duration::ZERO)? == 0 {
                break;
            }
        }

        Ok(())
    }

    fn send_packet(&mut self, command: &[u8], flush: bool) -> Result<(), Error> {
        let packet = single_packet(self.packet_index, command)?;

        self.write_report(&packet)
            .map_err(|source| Error::io("writing a Robobloq packet", source))?;
        self.packet_index = self.packet_index.wrapping_add(1);

        if flush {
            self.drain()
                .map_err(|source| Error::io("reading from the Robobloq strip", source))?;
        }

        Ok(())
    }

    /// `SendPacketWithReply`: waits up to three times a second for the
    /// answer carrying our packet index, re-sending the request in between.
    fn send_with_reply(&mut self, command: &[u8]) -> Option<Vec<u8>> {
        let mut expected = self.packet_index;
        self.send_packet(command, false).ok()?;

        for _ in 0..3 {
            let mut buffer = [0u8; REPORT_LEN];

            loop {
                self.port.pause(Duration::from_millis(10));

                match self.port.read(&mut buffer, Duration::from_millis(1000)) {
                    Ok(received) if received > 3 => {
                        if buffer[3] == expected {
                            return Some(buffer[..received].to_vec());
                        }
                    }
                    _ => break,
                }
            }

            expected = self.packet_index;
            self.send_packet(command, false).ok()?;
        }

        None
    }

    fn request_details(&mut self) -> Option<DeviceDetails> {
        parse_details(&self.send_with_reply(&[CMD_READ_DEVICE_INFO])?)
    }

    fn set_brightness(&mut self, brightness: u8) -> Result<(), Error> {
        // 0 would be read as maximum, as in OpenRGB.
        self.send_packet(&[CMD_SET_BRIGHTNESS, brightness.max(1)], true)
    }

    /// OpenRGB `SetCustom` + `SendSyncScreen` + `SendMultiPacket`.
    fn set_custom(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let ranges = merge_ranges(colors, TUPLE_COUNT);
        let message = multi_packet(self.packet_index, CMD_SET_SYNC_SCREEN, &ranges);

        for chunk in message.chunks(REPORT_LEN) {
            self.write_report(chunk)
                .map_err(|source| Error::io("writing Robobloq colours", source))?;
            self.port.pause(Duration::from_millis(1));
        }

        self.packet_index = self.packet_index.wrapping_add(1);
        Ok(())
    }
}

struct RobobloqLightStrip;

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID) && info.has_usage(USAGE_PAGE, USAGE)
}

impl Driver for RobobloqLightStrip {
    fn name(&self) -> &'static str {
        "robobloq_light_strip"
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

            let port = match info.open() {
                Ok(port) => port,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let mut protocol = Protocol::new(Box::new(port));
            let Some(details) = protocol.request_details() else {
                ctx.log(format!(
                    "{} did not answer the device info request",
                    info.path.display()
                ));
                continue;
            };

            if details.led_count == 0 {
                ctx.log(format!("{} reports no LEDs", info.path.display()));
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

            devices.push(Box::new(Strip::new(
                id,
                info.location(),
                self.name(),
                &details,
                protocol,
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.name != DEVICE_NAME {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_supported(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), DEVICE_NAME, colors))
}

struct Strip {
    info: DeviceInfo,
    protocol: Protocol,
    brightness_sent: bool,
}

impl Strip {
    fn new(
        id: String,
        location: String,
        driver: &str,
        details: &DeviceDetails,
        protocol: Protocol,
    ) -> Strip {
        let led_count = usize::from(details.led_count);

        Strip {
            info: DeviceInfo {
                id,
                name: DEVICE_NAME.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::LedStrip,
                location: format!(
                    "{location} ({}\", firmware {})",
                    details.physical_size, details.firmware
                ),
                driver: driver.to_string(),
                zones: zones_for(details.physical_size, led_count),
            },
            protocol,
            brightness_sent: false,
        }
    }
}

impl Device for Strip {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let expected = self.info.led_count();

        if colors.len() != expected {
            return Err(Error::protocol(format!(
                "expected {expected} colours, got {}",
                colors.len()
            )));
        }

        if !self.brightness_sent {
            self.protocol.set_brightness(DIRECT_BRIGHTNESS)?;
            self.brightness_sent = true;
        }

        self.protocol.set_custom(colors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;
    use std::sync::{Arc, Mutex};

    #[derive(Default)]
    struct Script {
        writes: Vec<Vec<u8>>,
        replies: VecDeque<Vec<u8>>,
    }

    struct MockPort(Arc<Mutex<Script>>);

    impl Port for MockPort {
        fn write_report(&mut self, report: &[u8]) -> io::Result<()> {
            self.0.lock().unwrap().writes.push(report.to_vec());
            Ok(())
        }

        fn read(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            match self.0.lock().unwrap().replies.pop_front() {
                Some(reply) => {
                    buffer[..reply.len()].copy_from_slice(&reply);
                    Ok(reply.len())
                }
                None => Ok(0),
            }
        }

        fn pause(&mut self, _duration: Duration) {}
    }

    fn protocol(script: &Arc<Mutex<Script>>) -> Protocol {
        Protocol::new(Box::new(MockPort(Arc::clone(script))))
    }

    /// The documented 34" answer, padded to a full report.
    fn info_reply() -> Vec<u8> {
        let mut reply = vec![
            0x52, 0x42, 0x19, 0x02, 0x82, 0x00, 0x05, 0x01, 0x22, 0x01, 0x00, 0x47, 0xcd, 0xab,
            0xc5, 0x74, 0x25, 0xbc, 0xb7, 0xdc, 0xe5, 0x01, 0x08, 0x02,
        ];
        reply.resize(64, 0);
        reply
    }

    #[test]
    fn single_packet_framing() {
        let packet = single_packet(0x02, &[CMD_READ_DEVICE_INFO]).unwrap();

        // 52 42 len idx cmd csum
        assert_eq!(&packet[..6], &[0x52, 0x42, 0x06, 0x02, 0x82, 0x1e]);
        assert!(packet[6..].iter().all(|&byte| byte == 0));
        assert_eq!(packet.len(), 64);
        assert!(single_packet(0, &[0u8; 60]).is_err());
    }

    #[test]
    fn multi_packet_framing() {
        let message = multi_packet(0x05, CMD_SET_SYNC_SCREEN, &[1, 2, 3]);

        assert_eq!(message.len(), 64);
        // len = payload + 7 = 10
        assert_eq!(&message[..6], &[0x53, 0x43, 0x00, 0x0a, 0x05, 0x80]);
        assert_eq!(&message[6..9], &[1, 2, 3]);
        let sum: u32 = message[..9].iter().map(|&byte| u32::from(byte)).sum();
        assert_eq!(u32::from(message[9]), sum & 0xFF);

        // 170 payload bytes -> 177 bytes -> 3 chunks
        assert_eq!(multi_packet(0, CMD_SET_SYNC_SCREEN, &[0; 170]).len(), 192);
    }

    #[test]
    fn parses_device_details() {
        let details = parse_details(&info_reply()).unwrap();

        assert_eq!(details.physical_size, 34);
        assert_eq!(details.led_count, 71);
        assert_eq!(details.uuid, "cdabc57425bcb7dc");
        assert_eq!(details.firmware, "1.8.2");
        assert!(parse_details(&[0u8; 23]).is_none());
    }

    #[test]
    fn zone_layout() {
        let zones = zones_for(34, 71);
        let sizes: Vec<usize> = zones.iter().map(|zone| zone.led_count).collect();

        assert_eq!(sizes, [15, 41, 15]);
        assert_eq!(zones[1].name, "Top");

        let other = zones_for(27, 50);
        assert_eq!(other.len(), 1);
        assert_eq!(other[0].name, "Light Strip");
        assert_eq!(other[0].led_count, 50);
    }

    #[test]
    fn merge_keeps_short_lists_and_reduces_long_ones() {
        let few = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];
        assert_eq!(merge_ranges(&few, 34), [1, 1, 2, 3, 1, 2, 4, 5, 6, 2]);

        // Uniform colour collapses into one range once the budget allows it.
        let uniform = vec![Rgb::new(10, 20, 30); 6];
        assert_eq!(merge_ranges(&uniform, 1), [1, 10, 20, 30, 6]);

        // The cheapest merges are the equal neighbours.
        let colors = [
            Rgb::new(255, 0, 0),
            Rgb::new(255, 0, 0),
            Rgb::new(0, 0, 255),
            Rgb::new(0, 0, 255),
        ];
        assert_eq!(merge_ranges(&colors, 2), [1, 255, 0, 0, 2, 3, 0, 0, 255, 4]);

        let long: Vec<Rgb> = (0..71).map(|i| Rgb::new(i as u8, 0, 0)).collect();
        let merged = merge_ranges(&long, TUPLE_COUNT);
        assert_eq!(merged.len(), TUPLE_COUNT * 5);
        // Ranges tile 1..=71 without gaps.
        let mut next = 1usize;
        for tuple in merged.chunks(5) {
            assert_eq!(usize::from(tuple[0]), next);
            next = usize::from(tuple[4]) + 1;
        }
        assert_eq!(next, 72);
    }

    #[test]
    fn requests_details_with_the_matching_packet_index() {
        let script = Arc::new(Mutex::new(Script::default()));
        script.lock().unwrap().replies.push_back(info_reply());

        let details = protocol(&script).request_details().unwrap();
        assert_eq!(details.led_count, 71);

        let script = script.lock().unwrap();
        assert_eq!(script.writes.len(), 1);
        // report id 0, then 52 42 06 02 82 csum
        assert_eq!(
            &script.writes[0][..7],
            &[0, 0x52, 0x42, 0x06, 0x02, 0x82, 0x1e]
        );
        assert_eq!(script.writes[0].len(), 65);
    }

    #[test]
    fn unanswered_request_retries_three_times() {
        let script = Arc::new(Mutex::new(Script::default()));

        assert!(protocol(&script).request_details().is_none());
        // the request and three retries
        assert_eq!(script.lock().unwrap().writes.len(), 4);
    }

    #[test]
    fn set_colors_sends_brightness_once_then_ranges() {
        let script = Arc::new(Mutex::new(Script::default()));
        let details = parse_details(&info_reply()).unwrap();
        let mut strip = Strip::new(
            "hid:1a86:fe07:test".into(),
            "HID: /dev/hidraw0".into(),
            "robobloq_light_strip",
            &details,
            protocol(&script),
        );

        assert_eq!(strip.info().led_count(), 71);
        assert!(strip.set_colors(&[Rgb::WHITE]).is_err());

        let colors = vec![Rgb::new(9, 8, 7); 71];
        strip.set_colors(&colors).unwrap();

        {
            let script = script.lock().unwrap();
            // brightness packet, then 3 chunks of the 0x80 message
            assert_eq!(script.writes.len(), 4);
            assert_eq!(&script.writes[0][1..6], &[0x52, 0x42, 0x07, 0x02, 0x87]);
            assert_eq!(script.writes[0][6], 255);
            // one range 1..=71 would need all LEDs equal: 71 -> 34 tuples
            assert_eq!(
                &script.writes[1][1..7],
                &[0x53, 0x43, 0x00, 0xb1, 0x03, 0x80]
            );
        }

        strip.set_colors(&colors).unwrap();
        // no second brightness packet, only 3 more chunks
        assert_eq!(script.lock().unwrap().writes.len(), 7);
    }

    #[test]
    fn import_resolves_the_node() {
        let controller = OpenRgbController {
            name: DEVICE_NAME.to_string(),
            vendor: VENDOR.to_string(),
            location: "HID: /dev/hidraw4".to_string(),
            colors: vec![Rgb::new(1, 1, 1); 3],
            ..OpenRgbController::default()
        };

        // No such node on the running system.
        assert!(import_with(&controller, &[]).is_none());
    }
}
