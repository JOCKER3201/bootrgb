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
//! # Lighting modes
//!
//! All eleven modes of OpenRGB's `RGBController_RobobloqLightStrip`, in its
//! order: Static (0xFFFE, one colour, brightness 1..=255), Direct (0xFFFF,
//! per-LED colours, brightness), the seven dynamic effects Rainbow Wave,
//! Breathing, Twist, Beat, Twirl, Lemon and Electric (0x00..=0x06, speed
//! 0..=100 default 50, brightness) and Off (0xFFFD). The rhythm effects
//! (0x07..) are not in OpenRGB's list either. `set_mode` follows
//! `DeviceUpdateMode()`:
//!
//! - Off: command 0x97 (turn off the device-side animation), then a black
//!   static colour (0x86).
//! - Direct: brightness (0x87), then the colours as in "Writing colours".
//! - Static: colour (0x86, `<1> R G B <leds> <leds + 1> 0 0 0 0xFE`), then
//!   brightness.
//! - Dynamic: the effect (0x85, category 0x02) only when the mode changed
//!   since the last mode command, then brightness, then speed (0x8A with
//!   `100 - speed`, as the device counts 0 = fast).
//!
//! Deviations from OpenRGB, on the safe side:
//!
//! - OpenRGB's `Initialize()` sends command 0x93 (`SET_OPEN_URL`, payload 0)
//!   at start-up, which by its own comment "tells the device (permanently)
//!   not to open a URL". That is a persistent setting and is never sent
//!   here. OpenRGB also uses it as a no-op to "unstick" a missing reply;
//!   this driver re-sends the read request instead.
//! - The brightness (0xF9) and dynamic speed (0x32) that `Initialize()`
//!   writes are not sent at detection; they only go out with a mode.
//!
//! # Writing colours
//!
//! OpenRGB's "Direct" mode. On the first call the brightness command 0x87
//! is sent with 255, the Direct mode's default (a value of 0 would be read as
//! maximum by the device). It is sent again on the first call after any mode
//! that changed the brightness (Static, the dynamic effects, Off, or Direct
//! with another brightness), so the colours after an effect always show at
//! the default brightness, as on a new instance. Then the colours go out as OpenRGB's `SetCustom`:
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
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x1A86;
const PRODUCT_ID: u16 = 0xFE07;
const USAGE_PAGE: u16 = 0xFF00;
const USAGE: u16 = 0x01;

const DEVICE_NAME: &str = "Robobloq Monitor Light Strip";
const VENDOR: &str = "Robobloq";

const CMD_SET_SYNC_SCREEN: u8 = 0x80;
const CMD_READ_DEVICE_INFO: u8 = 0x82;
const CMD_SET_EFFECT: u8 = 0x85;
const CMD_SET_COLOR: u8 = 0x86;
const CMD_SET_BRIGHTNESS: u8 = 0x87;
const CMD_SET_DYNAMIC_SPEED: u8 = 0x8A;
const CMD_TURN_OFF: u8 = 0x97;

/// `ROBOBLOQ_EFFECT_DYNAMIC`, the category of the dynamic effects.
const EFFECT_DYNAMIC: u8 = 0x02;
/// `ROBOBLOQ_DYNAMIC_SPEED_MAX`: the device counts 0 = fast, 0x64 = slow.
const DYNAMIC_SPEED_MAX: u8 = 0x64;

/// OpenRGB's virtual mode values (the dynamic effects use their protocol
/// numbers 0x00..=0x06).
const MODE_OFF: u32 = 0xFFFD;
const MODE_STATIC: u32 = 0xFFFE;
const MODE_DIRECT: u32 = 0xFFFF;
const DYNAMIC_EFFECTS: [(&str, u32); 7] = [
    ("Rainbow Wave", 0x00),
    ("Breathing", 0x01),
    ("Twist", 0x02),
    ("Beat", 0x03),
    ("Twirl", 0x04),
    ("Lemon", 0x05),
    ("Electric", 0x06),
];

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

/// OpenRGB's mode list, in its order.
fn mode_list() -> Vec<ModeInfo> {
    let mut modes = vec![
        ModeInfo::new("Static", MODE_STATIC)
            .with_mode_colors(1, 1, &[Rgb::BLACK])
            .with_brightness(1, 255, 255),
        ModeInfo::new("Direct", MODE_DIRECT)
            .with_per_led_colors()
            .with_brightness(1, 255, 255),
    ];

    for (name, value) in DYNAMIC_EFFECTS {
        modes.push(
            ModeInfo::new(name, value)
                .with_speed(0, 100, 50)
                .with_brightness(1, 255, 255),
        );
    }

    modes.push(ModeInfo::new("Off", MODE_OFF));
    modes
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

    /// OpenRGB `SetColor`: the whole strip in one colour (the trailing
    /// range matches the official application).
    fn set_color(&mut self, color: Rgb, led_count: u8) -> Result<(), Error> {
        self.send_packet(
            &[
                CMD_SET_COLOR,
                0x01,
                color.r,
                color.g,
                color.b,
                led_count,
                led_count.wrapping_add(1),
                0x00,
                0x00,
                0x00,
                0xFE,
            ],
            false,
        )
    }

    /// OpenRGB `SetDynamicEffect`.
    fn set_dynamic_effect(&mut self, effect: u8) -> Result<(), Error> {
        self.send_packet(&[CMD_SET_EFFECT, EFFECT_DYNAMIC, effect], true)
    }

    /// OpenRGB `SetDynamicSpeed`: 0 = fast on the wire, so it is inverted.
    fn set_dynamic_speed(&mut self, speed: u8) -> Result<(), Error> {
        self.send_packet(
            &[CMD_SET_DYNAMIC_SPEED, DYNAMIC_SPEED_MAX.wrapping_sub(speed)],
            true,
        )
    }

    /// OpenRGB `TurnOff`: stop the device-side animation, then black.
    fn turn_off(&mut self, led_count: u8) -> Result<(), Error> {
        self.send_packet(&[CMD_TURN_OFF], true)?;
        self.set_color(Rgb::BLACK, led_count)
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
    led_count: u8,
    brightness_sent: bool,
    /// The value of the last mode command, so a dynamic effect is only
    /// selected again after another mode was (OpenRGB's `cur_mode`).
    current_mode: Option<u32>,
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
            led_count: details.led_count,
            brightness_sent: false,
            current_mode: None,
        }
    }

    fn check_color_count(&self, colors: &[Rgb]) -> Result<(), Error> {
        let expected = self.info.led_count();

        if colors.len() != expected {
            return Err(Error::protocol(format!(
                "expected {expected} colours, got {}",
                colors.len()
            )));
        }

        Ok(())
    }
}

impl Device for Strip {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.check_color_count(colors)?;

        if !self.brightness_sent {
            self.protocol.set_brightness(DIRECT_BRIGHTNESS)?;
            self.brightness_sent = true;
        }

        self.current_mode = Some(MODE_DIRECT);
        self.protocol.set_custom(colors)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    /// OpenRGB `DeviceUpdateMode()` (with `DeviceUpdateLEDs()` for Direct).
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("no lighting mode {index}")))?;
        let changed = self.current_mode != Some(mode.value);
        let brightness = settings.brightness.min(255) as u8;

        match mode.value {
            MODE_DIRECT => {
                self.check_color_count(colors)?;
                self.current_mode = Some(MODE_DIRECT);
                // `set_colors` shows the colours at the Direct default; with
                // another brightness chosen here it has to send its own.
                // Cleared before the write, so that a failed or partial
                // write does not leave it set.
                self.brightness_sent = false;
                self.protocol.set_brightness(brightness)?;
                self.brightness_sent = brightness.max(1) == DIRECT_BRIGHTNESS;
                self.protocol.set_custom(colors)
            }
            MODE_OFF => {
                self.current_mode = Some(MODE_OFF);
                self.brightness_sent = false;
                self.protocol.turn_off(self.led_count)
            }
            MODE_STATIC => {
                let color = settings.colors.first().copied().unwrap_or(Rgb::BLACK);

                self.current_mode = Some(MODE_STATIC);
                self.brightness_sent = false;
                self.protocol.set_color(color, self.led_count)?;
                self.protocol.set_brightness(brightness)
            }
            effect => {
                self.current_mode = Some(effect);
                self.brightness_sent = false;

                if changed {
                    self.protocol.set_dynamic_effect(effect as u8)?;
                }

                self.protocol.set_brightness(brightness)?;
                self.protocol
                    .set_dynamic_speed(settings.speed.min(100) as u8)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeFlags};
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

    fn strip(script: &Arc<Mutex<Script>>) -> Strip {
        Strip::new(
            "hid:1a86:fe07:test".into(),
            "HID: /dev/hidraw0".into(),
            "robobloq_light_strip",
            &parse_details(&info_reply()).unwrap(),
            protocol(script),
        )
    }

    fn settings(strip: &Strip, name: &str) -> (usize, ModeSettings) {
        let modes = strip.modes();
        let index = crate::mode::find_mode(&modes, name).unwrap();
        (index, modes[index].settings(&Default::default()))
    }

    /// The 64 bytes after the report id of write `index`.
    fn written(script: &Arc<Mutex<Script>>, index: usize) -> Vec<u8> {
        script.lock().unwrap().writes[index][1..].to_vec()
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Static",
                "Direct",
                "Rainbow Wave",
                "Breathing",
                "Twist",
                "Beat",
                "Twirl",
                "Lemon",
                "Electric",
                "Off"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0xFFFE, 0xFFFF, 0, 1, 2, 3, 4, 5, 6, 0xFFFD]);

        let direct = &modes[1];
        assert_eq!(direct.defaults.color_mode, ColorMode::PerLed);
        assert_eq!((direct.brightness_min, direct.brightness_max), (1, 255));

        let fixed = &modes[0];
        assert_eq!(fixed.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!((fixed.colors_min, fixed.colors_max), (1, 1));
        assert_eq!(fixed.defaults.colors, [Rgb::BLACK]);

        let rainbow = &modes[2];
        assert_eq!(rainbow.defaults.color_mode, ColorMode::None);
        assert_eq!(
            (rainbow.speed_min, rainbow.speed_max, rainbow.defaults.speed),
            (0, 100, 50)
        );
        assert_eq!(rainbow.defaults.brightness, 255);

        let off = &modes[9];
        assert_eq!(off.flags, ModeFlags::NONE);
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn set_colors_after_mode_matches_a_fresh_device() {
        let colors = vec![Rgb::new(9, 8, 7); 71];
        let fresh_script = Arc::new(Mutex::new(Script::default()));
        let mut fresh = strip(&fresh_script);

        fresh.set_colors(&colors).unwrap();
        let fresh_writes = fresh_script.lock().unwrap().writes.clone();

        // Every kind of mode: static colour, dynamic effect, Off, and
        // Direct with a dimmed brightness
        let cases: [(&str, Option<u32>); 5] = [
            ("Static", None),
            ("Rainbow Wave", None),
            ("Breathing", None),
            ("Off", None),
            ("Direct", Some(100)),
        ];

        for (name, brightness) in cases {
            let script = Arc::new(Mutex::new(Script::default()));
            let mut strip = strip(&script);

            strip.set_colors(&colors).unwrap();

            let (index, mut settings) = settings(&strip, name);
            if let Some(brightness) = brightness {
                settings.brightness = brightness;
            }
            strip.set_mode(index, &settings, &colors).unwrap();

            let before = script.lock().unwrap().writes.len();
            // The packet counter is the only difference to a fresh strip
            strip.protocol.packet_index = 0x02;
            strip.set_colors(&colors).unwrap();

            let script = script.lock().unwrap();
            assert_eq!(
                script.writes[before..],
                fresh_writes[..],
                "{name} {brightness:?}"
            );
            // The brightness packet (0x87, 255) comes first
            assert_eq!(
                script.writes[before][5..7],
                [CMD_SET_BRIGHTNESS, 255],
                "{name} {brightness:?}"
            );
        }

        // Direct at the default brightness leaves nothing to send but the
        // colours
        let script = Arc::new(Mutex::new(Script::default()));
        let mut strip = strip(&script);
        let (index, settings) = settings(&strip, "Direct");

        strip.set_mode(index, &settings, &colors).unwrap();

        let before = script.lock().unwrap().writes.len();
        // The index the fresh strip's colours had after its brightness packet
        strip.protocol.packet_index = 0x03;
        strip.set_colors(&colors).unwrap();
        assert_eq!(script.lock().unwrap().writes[before..], fresh_writes[1..]);
    }

    #[test]
    fn off_stops_the_animation_then_goes_black() {
        let script = Arc::new(Mutex::new(Script::default()));
        let mut strip = strip(&script);
        let (index, settings) = settings(&strip, "Off");

        strip.set_mode(index, &settings, &[]).unwrap();

        assert_eq!(script.lock().unwrap().writes.len(), 2);
        // 52 42 len=6 index=2 97 checksum
        assert_eq!(
            &written(&script, 0)[..6],
            &[0x52, 0x42, 0x06, 0x02, 0x97, 0x33]
        );
        // 52 42 len=16 index=3 86 01 R G B 71 72 00 00 00 FE checksum
        assert_eq!(
            &written(&script, 1)[..16],
            &[0x52, 0x42, 0x10, 0x03, 0x86, 0x01, 0, 0, 0, 71, 72, 0, 0, 0, 0xFE, 0xbb]
        );
    }

    #[test]
    fn static_sends_the_colour_then_the_brightness() {
        let script = Arc::new(Mutex::new(Script::default()));
        let mut strip = strip(&script);
        let (index, mut settings) = settings(&strip, "Static");

        settings.colors = vec![Rgb::new(1, 2, 3)];
        settings.brightness = 100;
        strip.set_mode(index, &settings, &[]).unwrap();

        let color =
            single_packet(0x02, &[0x86, 0x01, 1, 2, 3, 71, 72, 0x00, 0x00, 0x00, 0xFE]).unwrap();
        let brightness = single_packet(0x03, &[0x87, 100]).unwrap();

        assert_eq!(script.lock().unwrap().writes.len(), 2);
        assert_eq!(written(&script, 0), color);
        assert_eq!(written(&script, 1), brightness);

        // A following set_colors sends its own brightness again.
        strip.set_colors(&vec![Rgb::WHITE; 71]).unwrap();
        assert_eq!(&written(&script, 2)[3..6], &[0x04, 0x87, 255]);
    }

    #[test]
    fn dynamic_effect_selects_once_then_sets_brightness_and_speed() {
        let script = Arc::new(Mutex::new(Script::default()));
        let mut strip = strip(&script);
        let (index, mut settings) = settings(&strip, "Twist");

        settings.speed = 30;
        settings.brightness = 7;
        strip.set_mode(index, &settings, &[]).unwrap();

        assert_eq!(script.lock().unwrap().writes.len(), 3);
        // effect: category 2, Twist = 2
        assert_eq!(
            &written(&script, 0)[..8],
            &[0x52, 0x42, 0x08, 0x02, 0x85, 0x02, 0x02, 0x27]
        );
        assert_eq!(
            written(&script, 1),
            single_packet(0x03, &[0x87, 7]).unwrap()
        );
        // the device counts 0 = fast: 100 - 30 = 70
        assert_eq!(
            written(&script, 2),
            single_packet(0x04, &[0x8A, 70]).unwrap()
        );

        // The same effect again (a speed change) skips the effect command.
        settings.speed = 100;
        strip.set_mode(index, &settings, &[]).unwrap();
        assert_eq!(script.lock().unwrap().writes.len(), 5);
        assert_eq!(&written(&script, 3)[3..6], &[0x05, 0x87, 7]);
        assert_eq!(&written(&script, 4)[3..6], &[0x06, 0x8A, 0]);

        // After colours were sent the effect has to be selected again.
        strip.set_colors(&vec![Rgb::BLACK; 71]).unwrap();
        let before = script.lock().unwrap().writes.len();
        strip.set_mode(index, &settings, &[]).unwrap();
        assert_eq!(script.lock().unwrap().writes.len(), before + 3);
    }

    #[test]
    fn direct_sets_the_brightness_then_the_ranges() {
        let script = Arc::new(Mutex::new(Script::default()));
        let mut strip = strip(&script);
        let (index, mut settings) = settings(&strip, "Direct");

        settings.brightness = 50;
        assert!(strip.set_mode(index, &settings, &[Rgb::WHITE]).is_err());
        assert!(script.lock().unwrap().writes.is_empty());

        let colors = vec![Rgb::new(9, 8, 7); 71];
        strip.set_mode(index, &settings, &colors).unwrap();

        // brightness packet, then 3 chunks of the 0x80 message
        assert_eq!(script.lock().unwrap().writes.len(), 4);
        assert_eq!(
            written(&script, 0),
            single_packet(0x02, &[0x87, 50]).unwrap()
        );
        assert_eq!(
            &written(&script, 1)[..6],
            &[0x53, 0x43, 0x00, 0xb1, 0x03, 0x80]
        );

        // `set_colors` shows its colours at the Direct default, not at the
        // brightness chosen with the mode: it sends its own first.
        strip.set_colors(&colors).unwrap();
        assert_eq!(script.lock().unwrap().writes.len(), 8);
        assert_eq!(&written(&script, 4)[4..6], &[CMD_SET_BRIGHTNESS, 255]);
        assert!(strip.set_mode(99, &settings, &colors).is_err());
        assert!(strip.zone_modes(0).is_empty());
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
