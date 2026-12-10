// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Cooler Master ARGB Gen 2 A1 / A1 V2 (three ports) and A1 Mini (one
//! port), OpenRGB `CMARGBGen2A1Controller`.
//!
//! Requests are `<page> <command> <operation> <payload>` (page 0x80, read
//! 0x01, write 0x02); answers start with `<page> <command> 03`. Before a
//! request that waits for an answer, queued input is drained.
//!
//! Detection (read requests only, also in a dry run): per port `80 0B 01
//! <mask>` (generation: 0x00 Gen2, 0x01 Gen1), then `80 06 01 <mask>`
//! (Gen1 geometry, the nominal LED count is the second factor, 6-60) or
//! `80 07 01 <mask>` (Gen2 topology: up to five sub-devices with mask and
//! LED count). Zones are built like OpenRGB `SetupZones()`: one fixed zone
//! per Gen2 sub-device, one resizable 6-60 LED zone per other port (ports
//! that did not answer included; they are never written).
//!
//! Colours use OpenRGB's per-LED "Custom" mode, which the controller holds
//! without a host stream. First call: `80 C0 01` (multilayer mode) and,
//! when it is not "global" (0), `80 C0 02 00`; then `80 03 02 FF FF C0 02
//! FF FF FF FF 00 00` (custom effect on all channels). Every call, per
//! zone with LEDs on an answering port: `<n|0x80 on the last> 08 02 <port
//! mask> <sub-device> <59 bytes RGB>`, each acknowledged by the controller.
//!
//! Resizing a Gen1 zone writes the geometry like OpenRGB's
//! `DeviceConfigureZone()`: `80 06 02 <mask> <a> <b>` with a = ceil(60 /
//! LEDs), b = 60 / a. Never sent: realtime streaming (`80 01`, `00/01/82
//! 09`), save (`80 B0`), reset (`80 B1`), refresh (`80 B2`), UID writes,
//! remapping, overlay and generation changes.

use std::time::{Duration, Instant};

use super::{check_color_count, resize_info, rgb_bytes, sleep_ms, Transport, PACKET_LEN};
use super::{PID_ARGB_GEN2_A1_MINI, VENDOR};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;

const PAGE: u8 = 0x80;
const READ: u8 = 0x01;
const WRITE: u8 = 0x02;
const RESPONSE: u8 = 0x03;

const CMD_EFFECT: u8 = 0x03;
const CMD_GEN1_GEOMETRY: u8 = 0x06;
const CMD_GEN2_TOPOLOGY: u8 = 0x07;
const CMD_CUSTOM_RGB: u8 = 0x08;
const CMD_GENERATION: u8 = 0x0B;
const CMD_MULTILAYER: u8 = 0xC0;

const GENERATION_GEN2: u8 = 0x00;
const GENERATION_GEN1: u8 = 0x01;

const MODE_CUSTOM: u8 = 0xC0;
const MULTILAYER_GLOBAL: u8 = 0x00;
const CHANNEL_ALL: u8 = 0xFF;
const SPEED_HALF: u8 = 0x02;

const CHANNEL_COUNT: usize = 3;
const SUBPORT_COUNT: usize = 5;
const MAX_LEDS: usize = 60;
const GEN1_MIN_LEDS: usize = 6;
const GEN1_SUBTARGET: u8 = 0x00;
const RGB_BYTES_PER_PACKET: usize = 59;

const RESPONSE_TIMEOUT: Duration = Duration::from_millis(150);
const SETTLE_MS: u64 = 5;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct PortInfo {
    pub valid: bool,
    pub generation: u8,
    pub gen1_leds_per_device: u8,
    /// (mask, LED count) of each Gen2 sub-device.
    pub gen2_devices: Vec<(u8, u8)>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ZoneTarget {
    port: usize,
    subtarget: u8,
    gen2: bool,
}

fn port_mask(port: usize) -> u8 {
    1 << port
}

/// A request report.
fn request(command: u8, operation: u8, payload: &[u8]) -> Vec<u8> {
    let mut buffer = vec![0u8; PACKET_LEN];
    buffer[1] = PAGE;
    buffer[2] = command;
    buffer[3] = operation;
    buffer[4..4 + payload.len()].copy_from_slice(payload);
    buffer
}

/// The 64-byte answer in `raw` to `command` with `prefix` after the
/// status byte: `Some(Ok)` for a positive answer, `Some(Err)` for a
/// negative one, `None` when the report is not an answer to it.
fn match_answer(raw: &[u8], page: u8, command: u8, prefix: &[u8]) -> Option<Result<Vec<u8>, ()>> {
    let offset = if raw.len() > 1 && raw[0] == 0x00 && raw[1] == page {
        1
    } else if raw.first() == Some(&page) {
        0
    } else {
        return None;
    };

    let candidate = &raw[offset..];
    if candidate.len() < 3 || candidate[1] != command {
        return None;
    }
    if candidate.len() < 3 + prefix.len() || &candidate[3..3 + prefix.len()] != prefix {
        return None;
    }
    if candidate[2] != RESPONSE {
        return Some(Err(()));
    }

    let mut answer = candidate.to_vec();
    answer.resize(PACKET_LEN - 1, 0);
    Some(Ok(answer))
}

/// Request/answer exchange (OpenRGB `SendCommandPage`).
struct Link {
    io: Box<dyn Transport>,
}

impl Link {
    fn drain(&mut self) {
        let mut buffer = [0u8; PACKET_LEN];
        for _ in 0..64 {
            match self.io.read_report(&mut buffer, Duration::from_millis(1)) {
                Ok(n) if n > 0 => continue,
                _ => break,
            }
        }
    }

    fn await_answer(&mut self, command: u8, prefix: &[u8]) -> Result<Vec<u8>, Error> {
        let deadline = Instant::now() + RESPONSE_TIMEOUT;
        let mut buffer = [0u8; PACKET_LEN];

        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Err(Error::protocol(format!(
                    "no answer to command 0x{command:02x}"
                )));
            }

            let len = self
                .io
                .read_report(&mut buffer, remaining.max(Duration::from_millis(1)))
                .map_err(|err| Error::io("reading HID report", err))?;
            if len == 0 {
                return Err(Error::protocol(format!(
                    "no answer to command 0x{command:02x}"
                )));
            }

            match match_answer(&buffer[..len], PAGE, command, prefix) {
                Some(Ok(answer)) => return Ok(answer),
                Some(Err(())) => {
                    return Err(Error::protocol(format!("command 0x{command:02x} refused")))
                }
                None => continue,
            }
        }
    }

    fn command(
        &mut self,
        command: u8,
        operation: u8,
        payload: &[u8],
        prefix: &[u8],
    ) -> Result<Vec<u8>, Error> {
        self.drain();
        self.io
            .write_report(&request(command, operation, payload))
            .map_err(|err| Error::io("writing HID report", err))?;
        self.await_answer(command, prefix)
    }

    /// OpenRGB `RefreshPort()`.
    fn read_port(&mut self, port: usize) -> PortInfo {
        let mask = port_mask(port);
        let mut info = PortInfo::default();

        let Ok(answer) = self.command(CMD_GENERATION, READ, &[mask], &[mask]) else {
            return info;
        };
        if answer[4] != GENERATION_GEN1 && answer[4] != GENERATION_GEN2 {
            return info;
        }
        info.valid = true;
        info.generation = answer[4];

        if info.generation == GENERATION_GEN1 {
            if let Ok(answer) = self.command(CMD_GEN1_GEOMETRY, READ, &[mask], &[mask]) {
                info.gen1_leds_per_device = answer[5];
            }
        } else if let Ok(answer) = self.command(CMD_GEN2_TOPOLOGY, READ, &[mask], &[mask]) {
            info.gen2_devices = parse_topology(&answer);
        }

        info
    }

    fn send_custom_colors(&mut self, mask: u8, subtarget: u8, colors: &[Rgb]) -> Result<(), Error> {
        let packets = custom_color_packets(mask, subtarget, colors);
        self.drain();

        for packet in packets {
            self.io
                .write_report(&packet)
                .map_err(|err| Error::io("writing HID report", err))?;
            self.await_answer(CMD_CUSTOM_RGB, &[mask, subtarget])?;
        }

        Ok(())
    }
}

/// The sub-devices of a Gen2 topology answer.
fn parse_topology(answer: &[u8]) -> Vec<(u8, u8)> {
    let count = usize::from(answer[4]).min(SUBPORT_COUNT);
    (0..count)
        .map(|index| (answer[5 + index * 2], answer[6 + index * 2]))
        .filter(|&(mask, leds)| mask != 0 && leds != 0)
        .collect()
}

/// `CMD 08` write packets for one target.
fn custom_color_packets(mask: u8, subtarget: u8, colors: &[Rgb]) -> Vec<Vec<u8>> {
    let rgb = rgb_bytes(&colors[..colors.len().min(MAX_LEDS)]);
    let chunks: Vec<&[u8]> = rgb.chunks(RGB_BYTES_PER_PACKET).collect();

    chunks
        .iter()
        .enumerate()
        .map(|(index, chunk)| {
            let mut buffer = vec![0u8; PACKET_LEN];
            buffer[1] = index as u8
                | if index + 1 == chunks.len() {
                    0x80
                } else {
                    0x00
                };
            buffer[2] = CMD_CUSTOM_RGB;
            buffer[3] = WRITE;
            buffer[4] = mask;
            buffer[5] = subtarget;
            buffer[6..6 + chunk.len()].copy_from_slice(chunk);
            buffer
        })
        .collect()
}

/// OpenRGB `EncodeGen1OtherLEDCount()`.
fn encode_gen1_count(leds: usize) -> Option<(u8, u8)> {
    if !(GEN1_MIN_LEDS..=MAX_LEDS).contains(&leds) {
        return None;
    }
    let a = MAX_LEDS.div_ceil(leds);
    let b = MAX_LEDS / a;
    Some((a as u8, b as u8))
}

/// Zones and their targets, like OpenRGB `SetupZones()`.
fn build_zones(ports: &[PortInfo]) -> (Vec<ZoneInfo>, Vec<ZoneTarget>) {
    let mut zones = Vec::new();
    let mut targets = Vec::new();

    for (port, info) in ports.iter().enumerate() {
        if info.valid && info.generation == GENERATION_GEN2 {
            for &(mask, leds) in &info.gen2_devices {
                let subport = 8 - mask.leading_zeros();
                zones.push(ZoneInfo::fixed(
                    format!("Port {}, Gen2 Subport {subport}", port + 1),
                    usize::from(leds).min(MAX_LEDS),
                ));
                targets.push(ZoneTarget {
                    port,
                    subtarget: mask,
                    gen2: true,
                });
            }
            continue;
        }

        let nominal = usize::from(info.gen1_leds_per_device).clamp(GEN1_MIN_LEDS, MAX_LEDS);
        zones.push(ZoneInfo::resizable(
            format!("Port {} (Gen1)", port + 1),
            nominal,
            GEN1_MIN_LEDS,
            MAX_LEDS,
        ));
        targets.push(ZoneTarget {
            port,
            subtarget: GEN1_SUBTARGET,
            gen2: false,
        });
    }

    (zones, targets)
}

pub(crate) struct Gen2A1Device {
    info: DeviceInfo,
    link: Link,
    ports: Vec<PortInfo>,
    targets: Vec<ZoneTarget>,
    custom_mode_set: bool,
}

/// Reads the topology and builds the device; the message is for the log.
pub(crate) fn detect_device(
    io: Box<dyn Transport>,
    node: &HidDeviceInfo,
    name: &str,
    id: String,
) -> (Gen2A1Device, String) {
    let port_count = if node.product_id == PID_ARGB_GEN2_A1_MINI {
        1
    } else {
        CHANNEL_COUNT
    };
    let mut link = Link { io };
    let ports: Vec<PortInfo> = (0..port_count).map(|port| link.read_port(port)).collect();
    let (zones, targets) = build_zones(&ports);
    let answered = ports.iter().filter(|port| port.valid).count();

    let device = Gen2A1Device {
        info: DeviceInfo {
            id,
            name: name.to_string(),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::LedStrip,
            location: node.location(),
            driver: "cooler_master_argb_gen2_a1".to_string(),
            zones,
        },
        link,
        ports,
        targets,
        custom_mode_set: false,
    };
    let message = format!("{answered} of {port_count} port(s) answered the topology query");
    (device, message)
}

impl Gen2A1Device {
    fn enter_custom_mode(&mut self) -> Result<(), Error> {
        let multilayer = self.link.command(CMD_MULTILAYER, READ, &[], &[])?;
        if multilayer[3] != MULTILAYER_GLOBAL {
            let answer = self
                .link
                .command(CMD_MULTILAYER, WRITE, &[MULTILAYER_GLOBAL], &[])?;
            if answer[3] != MULTILAYER_GLOBAL {
                return Err(Error::protocol("multilayer mode not accepted"));
            }
            sleep_ms(SETTLE_MS);
        }

        self.link.command(
            CMD_EFFECT,
            WRITE,
            &[
                CHANNEL_ALL,
                CHANNEL_ALL,
                MODE_CUSTOM,
                SPEED_HALF,
                0xFF,
                0xFF,
                0xFF,
                0xFF,
                0x00,
                0x00,
            ],
            &[],
        )?;
        sleep_ms(SETTLE_MS);
        Ok(())
    }
}

impl Device for Gen2A1Device {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors)?;

        if !self.custom_mode_set {
            self.enter_custom_mode()?;
            self.custom_mode_set = true;
        }

        let mut offset = 0;
        for (zone, target) in self.info.zones.iter().zip(&self.targets) {
            let zone_colors = &colors[offset..offset + zone.led_count];
            offset += zone.led_count;

            if !self.ports[target.port].valid || zone_colors.is_empty() {
                continue;
            }

            self.link
                .send_custom_colors(port_mask(target.port), target.subtarget, zone_colors)?;
        }

        Ok(())
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let target = *self
            .targets
            .get(zone)
            .ok_or_else(|| Error::NotFound(format!("zone {zone}")))?;
        let port = &self.ports[target.port];

        if target.gen2 {
            return Err(Error::unsupported("Gen2 sub-devices report their own size"));
        }
        if !port.valid || port.generation != GENERATION_GEN1 {
            return Err(Error::unsupported(format!(
                "port {} did not answer as a Gen1 port",
                target.port + 1
            )));
        }
        let (a, b) = encode_gen1_count(leds)
            .ok_or_else(|| Error::unsupported(format!("{leds} LEDs (allowed 6-60)")))?;

        let mask = port_mask(target.port);
        self.link
            .command(CMD_GEN1_GEOMETRY, WRITE, &[mask, a, b], &[mask, a, b])?;
        self.ports[target.port].gen1_leds_per_device = b;
        resize_info(&mut self.info, zone, leds)
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::{node, Recorder};
    use super::super::PID_ARGB_GEN2_A1;
    use super::*;

    fn answer(bytes: &[u8]) -> Vec<u8> {
        let mut raw = bytes.to_vec();
        raw.resize(64, 0);
        raw
    }

    #[test]
    fn answers_are_matched_like_openrgb() {
        let raw = answer(&[0x80, 0x0B, 0x03, 0x01, 0x00]);
        assert_eq!(
            match_answer(&raw, PAGE, 0x0B, &[0x01]).unwrap().unwrap()[4],
            0x00
        );
        // leading report id 0 is skipped
        let mut with_id = vec![0x00];
        with_id.extend(&raw);
        assert!(match_answer(&with_id, PAGE, 0x0B, &[0x01]).unwrap().is_ok());
        // other port, other command
        assert!(match_answer(&raw, PAGE, 0x0B, &[0x02]).is_none());
        assert!(match_answer(&raw, PAGE, 0x07, &[0x01]).is_none());
        // refused
        assert!(
            match_answer(&answer(&[0x80, 0x0B, 0x04, 0x01]), PAGE, 0x0B, &[0x01])
                .unwrap()
                .is_err()
        );
    }

    #[test]
    fn topology_and_zones() {
        let topology = answer(&[0x80, 0x07, 0x03, 0x01, 0x03, 0x01, 24, 0x02, 0, 0x04, 90]);
        assert_eq!(parse_topology(&topology), vec![(0x01, 24), (0x04, 90)]);

        let ports = vec![
            PortInfo {
                valid: true,
                generation: GENERATION_GEN2,
                gen2_devices: vec![(0x01, 24), (0x04, 90)],
                ..PortInfo::default()
            },
            PortInfo {
                valid: true,
                generation: GENERATION_GEN1,
                gen1_leds_per_device: 3,
                ..PortInfo::default()
            },
            PortInfo::default(),
        ];
        let (zones, targets) = build_zones(&ports);
        assert_eq!(zones.len(), 4);
        assert_eq!(zones[0].name, "Port 1, Gen2 Subport 1");
        assert_eq!(zones[1].name, "Port 1, Gen2 Subport 3");
        assert_eq!(zones[1].led_count, 60);
        assert_eq!(zones[2].name, "Port 2 (Gen1)");
        assert_eq!(zones[2].led_count, 6);
        assert_eq!(zones[2].resizable, Some((6, 60)));
        assert_eq!(
            targets[3],
            ZoneTarget {
                port: 2,
                subtarget: 0,
                gen2: false
            }
        );
    }

    #[test]
    fn gen1_count_encoding() {
        assert_eq!(encode_gen1_count(60), Some((1, 60)));
        assert_eq!(encode_gen1_count(24), Some((3, 20)));
        assert_eq!(encode_gen1_count(6), Some((10, 6)));
        assert_eq!(encode_gen1_count(5), None);
        assert_eq!(encode_gen1_count(61), None);
    }

    #[test]
    fn custom_colour_packets() {
        let colors = vec![Rgb::new(1, 2, 3); 30];
        let packets = custom_color_packets(0x02, 0x00, &colors);
        assert_eq!(packets.len(), 2);
        assert_eq!(
            &packets[0][..9],
            &[0, 0x00, 0x08, 0x02, 0x02, 0x00, 1, 2, 3]
        );
        assert_eq!(&packets[1][..6], &[0, 0x81, 0x08, 0x02, 0x02, 0x00]);
        // 90 bytes: 59 + 31
        assert_eq!(packets[1][6 + 30], 3);
        assert_eq!(packets[1][6 + 31], 0);
    }

    #[test]
    fn detection_and_colours_with_a_scripted_controller() {
        let recorder = Recorder::default();
        {
            let mut replies = recorder.replies.lock().unwrap();
            // port 1: Gen1 with geometry 1 x 12
            replies.push(answer(&[0x80, 0x0B, 0x03, 0x01, 0x01]));
            replies.push(answer(&[0x80, 0x06, 0x03, 0x01, 0x01, 12]));
        }
        let info = node(PID_ARGB_GEN2_A1, Some(1), (0xFF01, 1), "");
        let (mut device, message) = detect_device(
            Box::new(recorder.clone()),
            &info,
            "Cooler Master ARGB Gen 2 A1",
            "id".into(),
        );
        assert!(message.starts_with("1 of 3"));
        assert_eq!(device.info().zones.len(), 3);
        assert_eq!(device.info().zones[0].led_count, 12);
        {
            let writes = recorder.writes.lock().unwrap();
            // generation + geometry for port 1, generation for ports 2 and 3
            assert_eq!(writes.len(), 4);
            assert_eq!(&writes[0][..5], &[0, 0x80, 0x0B, 0x01, 0x01]);
            assert_eq!(&writes[1][..5], &[0, 0x80, 0x06, 0x01, 0x01]);
            assert!(writes.iter().all(|w| w[3] == READ));
        }

        {
            let mut replies = recorder.replies.lock().unwrap();
            replies.push(answer(&[0x80, 0xC0, 0x03, 0x00]));
            replies.push(answer(&[0x80, 0x03, 0x03, 0xFF, 0xFF]));
            replies.push(answer(&[0x80, 0x08, 0x03, 0x01, 0x00]));
        }
        recorder.writes.lock().unwrap().clear();
        let colors = vec![Rgb::new(9, 9, 9); device.info().led_count()];
        device.set_colors(&colors).unwrap();
        let writes = recorder.writes.lock().unwrap();
        assert_eq!(writes.len(), 3);
        assert_eq!(&writes[0][..4], &[0, 0x80, 0xC0, 0x01]);
        assert_eq!(
            &writes[1][..14],
            &[0, 0x80, 0x03, 0x02, 0xFF, 0xFF, 0xC0, 0x02, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0]
        );
        assert_eq!(&writes[2][..7], &[0, 0x80, 0x08, 0x02, 0x01, 0x00, 9]);
        assert!(!writes.iter().any(|w| w[2] == 0xB0), "no save");
    }
}
