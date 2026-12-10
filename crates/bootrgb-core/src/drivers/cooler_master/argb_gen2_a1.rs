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
//! remapping, overlay table and generation changes.
//!
//! # Modes
//!
//! OpenRGB's 13 modes (every one but "Direct" marked `MODE_FLAG_MANUAL_SAVE`
//! there, which only offers OpenRGB's flash save; that save is not ported)
//! and, per zone, the ten effects up to "Off" as zone modes. OpenRGB reads
//! the overlay gate (`80 11 01`) and the multilayer mode (`80 C0 01`) at
//! start; here they are read the first time a mode needs them.
//!
//! - "Direct" is the direct path above ("Custom" colours; OpenRGB's
//!   realtime stream is not ported).
//! - "Custom": multilayer "global" (`80 C0 02 00` when not already), `80
//!   03 02 FF FF C0 02 FF FF FF FF 00 00`, the custom colours of every
//!   zone, then the overlay gate as read (`80 11 02 <on> <interval>`).
//! - Effects: overlay gate off (`80 11 02 00 <interval>`), multilayer
//!   global, `80 03 02 FF FF <mode> <speed> <brightness> R G B <random> 00`
//!   (white unless the mode has its own colour).
//! - "Multilayer": overlay gate off, multilayer "independent" (`80 C0 02
//!   01`), then per zone `80 03 02 <port mask> <sub-device> ...` with the
//!   zone's mode (the last one set, else the last global effect, else
//!   "Static"). Zone modes only run while "Multilayer" is the device mode,
//!   as in OpenRGB.
//!
//! Every command waits for the controller's answer.

use std::time::{Duration, Instant};

use super::{byte, check_color_count, resize_info, rgb_bytes, sleep_ms, Transport, PACKET_LEN};
use super::{PID_ARGB_GEN2_A1_MINI, VENDOR};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::mode::{ColorMode, ModeFlags, ModeInfo, ModeSettings};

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
const CMD_OVERLAY_MODE: u8 = 0x11;

const GENERATION_GEN2: u8 = 0x00;
const GENERATION_GEN1: u8 = 0x01;

const MODE_CUSTOM: u8 = 0xC0;
const MULTILAYER_GLOBAL: u8 = 0x00;
const MULTILAYER_INDEPENDENT: u8 = 0x01;
const OVERLAY_INTERVAL_DEFAULT: u8 = 0x32;

// `CM_ARGB_GEN2_A1_*_MODE`.
const MODE_VALUE_DIRECT: u32 = 0xFF;
const MODE_VALUE_SPECTRUM: u32 = 0x00;
const MODE_VALUE_STATIC: u32 = 0x01;
const MODE_VALUE_RELOAD: u32 = 0x02;
const MODE_VALUE_RECOIL: u32 = 0x03;
const MODE_VALUE_BREATHING: u32 = 0x04;
const MODE_VALUE_REFILL: u32 = 0x05;
const MODE_VALUE_DEMO: u32 = 0x06;
const MODE_VALUE_FILL_FLOW: u32 = 0x07;
const MODE_VALUE_RAINBOW: u32 = 0x08;
const MODE_VALUE_OFF: u32 = 0x09;
const MODE_VALUE_CUSTOM: u32 = MODE_CUSTOM as u32;
const MODE_VALUE_MULTILAYER: u32 = 0xFE;
const SPEED_MIN: u32 = 0x00;
const SPEED_MAX: u32 = 0x04;
const BRIGHTNESS_MAX: u32 = 0xFF;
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

/// The device modes, like the OpenRGB constructor (without
/// `MODE_FLAG_MANUAL_SAVE`).
fn device_modes() -> Vec<ModeInfo> {
    let whole = ModeFlags::REQUIRES_ENTIRE_DEVICE;
    let effect = |name: &str, value: u32| {
        ModeInfo::new(name, value)
            .with_brightness(0, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
            .with_speed(SPEED_MIN, SPEED_MAX, u32::from(SPEED_HALF))
            .with_flags(whole)
    };
    let coloured = |name: &str, value: u32| {
        effect(name, value)
            .with_mode_colors(1, 1, &[Rgb::BLACK])
            .with_random_colors()
    };

    vec![
        ModeInfo::new("Direct", MODE_VALUE_DIRECT)
            .with_per_led_colors()
            .with_flags(whole),
        effect("Spectrum", MODE_VALUE_SPECTRUM),
        ModeInfo::new("Static", MODE_VALUE_STATIC)
            .with_brightness(0, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
            .with_mode_colors(1, 1, &[Rgb::BLACK])
            .with_flags(whole),
        coloured("Reload", MODE_VALUE_RELOAD),
        coloured("Recoil", MODE_VALUE_RECOIL),
        coloured("Breathing", MODE_VALUE_BREATHING),
        coloured("Refill", MODE_VALUE_REFILL),
        effect("Demo", MODE_VALUE_DEMO),
        effect("Fill Flow", MODE_VALUE_FILL_FLOW),
        effect("Rainbow", MODE_VALUE_RAINBOW),
        ModeInfo::new("Custom", MODE_VALUE_CUSTOM)
            .with_per_led_colors()
            .with_flags(whole),
        ModeInfo::new("Off", MODE_VALUE_OFF).with_flags(whole),
        ModeInfo::new("Multilayer", MODE_VALUE_MULTILAYER),
    ]
}

/// The zone modes: the effects up to "Off", without
/// `MODE_FLAG_REQUIRES_ENTIRE_DEVICE`.
fn zone_mode_list() -> Vec<ModeInfo> {
    device_modes()
        .into_iter()
        .filter(|mode| mode.value <= MODE_VALUE_OFF)
        .map(|mut mode| {
            let flags = mode.flags;
            mode.flags = ModeFlags::NONE;
            for flag in [
                ModeFlags::SPEED,
                ModeFlags::BRIGHTNESS,
                ModeFlags::PER_LED_COLOR,
                ModeFlags::MODE_SPECIFIC_COLOR,
                ModeFlags::RANDOM_COLOR,
            ] {
                if flags.contains(flag) {
                    mode.flags |= flag;
                }
            }
            mode
        })
        .collect()
}

/// The effect colour OpenRGB sends: the mode colour in mode-specific
/// colour mode, white otherwise.
fn effect_color(settings: &ModeSettings) -> Rgb {
    match settings.colors.first() {
        Some(&color) if settings.color_mode == ColorMode::ModeSpecific => color,
        _ => Rgb::WHITE,
    }
}

pub(crate) struct Gen2A1Device {
    info: DeviceInfo,
    link: Link,
    ports: Vec<PortInfo>,
    targets: Vec<ZoneTarget>,
    custom_mode_set: bool,
    /// The controller's multilayer mode, once known.
    multilayer: Option<u8>,
    /// The overlay gate (enabled, interval), once read.
    overlay: Option<(bool, u8)>,
    /// The value of the device mode last set.
    active_mode: Option<u32>,
    /// OpenRGB's `last_global_effect_value`.
    last_global_effect: u32,
    /// The zone modes last set (value and settings), per zone.
    zone_settings: Vec<Option<(u32, ModeSettings)>>,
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
        multilayer: None,
        overlay: None,
        active_mode: None,
        last_global_effect: MODE_VALUE_STATIC,
        zone_settings: Vec::new(),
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
        self.multilayer = Some(MULTILAYER_GLOBAL);
        Ok(())
    }

    /// `CMARGBGen2A1controller::SetEffect()`.
    #[allow(clippy::too_many_arguments)]
    fn set_effect(
        &mut self,
        mask: u8,
        subtarget: u8,
        mode: u32,
        speed: u32,
        brightness: u32,
        color: Rgb,
        random: bool,
    ) -> Result<(), Error> {
        self.link.command(
            CMD_EFFECT,
            WRITE,
            &[
                mask,
                subtarget,
                byte(mode),
                byte(speed),
                byte(brightness),
                color.r,
                color.g,
                color.b,
                u8::from(random),
                0x00,
            ],
            &[],
        )?;
        sleep_ms(SETTLE_MS);
        Ok(())
    }

    /// OpenRGB's `EnsureMultilayerMode()`; the mode OpenRGB reads at start
    /// is read on first use.
    fn ensure_multilayer(&mut self, requested: u8) -> Result<(), Error> {
        let current = match self.multilayer {
            Some(mode) => mode,
            None => match self.link.command(CMD_MULTILAYER, READ, &[], &[]) {
                Ok(answer) if answer[3] <= MULTILAYER_INDEPENDENT => answer[3],
                _ => 0xFF,
            },
        };
        self.multilayer = Some(current);
        if current == requested {
            return Ok(());
        }

        let answer = self
            .link
            .command(CMD_MULTILAYER, WRITE, &[requested], &[])?;
        if answer[3] != requested {
            return Err(Error::protocol("multilayer mode not accepted"));
        }
        sleep_ms(SETTLE_MS);
        self.multilayer = Some(requested);
        Ok(())
    }

    /// The overlay gate as OpenRGB's `InitDeviceSpecificConfiguration()`
    /// reads it (disabled, default interval when the read fails).
    fn overlay(&mut self) -> (bool, u8) {
        if let Some(overlay) = self.overlay {
            return overlay;
        }
        let overlay = match self.link.command(CMD_OVERLAY_MODE, READ, &[], &[]) {
            Ok(answer) if answer[3] <= 1 => (answer[3] != 0, answer[4]),
            _ => (false, OVERLAY_INTERVAL_DEFAULT),
        };
        self.overlay = Some(overlay);
        overlay
    }

    /// OpenRGB's `ApplyOverlayGate()`.
    fn apply_overlay_gate(&mut self, enabled: bool, interval: u8) -> Result<(), Error> {
        let mode = u8::from(enabled);
        let answer = self
            .link
            .command(CMD_OVERLAY_MODE, WRITE, &[mode, interval], &[])?;
        if answer[3] != mode {
            return Err(Error::protocol("overlay mode not accepted"));
        }
        Ok(())
    }

    /// Sends the custom colours of every zone with LEDs on an answering
    /// port.
    fn send_zone_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let mut offset = 0;
        for (zone, target) in self.info.zones.iter().zip(&self.targets) {
            let end = (offset + zone.led_count).min(colors.len());
            let zone_colors = &colors[offset.min(end)..end];
            offset += zone.led_count;

            if !self.ports[target.port].valid || zone_colors.is_empty() {
                continue;
            }

            self.link
                .send_custom_colors(port_mask(target.port), target.subtarget, zone_colors)?;
        }
        Ok(())
    }

    /// OpenRGB's `ApplyModeToZone()`.
    fn apply_zone_mode(
        &mut self,
        zone: usize,
        value: u32,
        settings: &ModeSettings,
    ) -> Result<(), Error> {
        let Some(&target) = self.targets.get(zone) else {
            return Ok(());
        };
        if !self.ports[target.port].valid {
            return Ok(());
        }
        self.set_effect(
            port_mask(target.port),
            target.subtarget,
            value,
            settings.speed,
            settings.brightness,
            effect_color(settings),
            settings.color_mode == ColorMode::Random,
        )
    }

    /// OpenRGB's `PrepareMultilayerModes()` and `ApplyMultilayerModes()`.
    fn apply_multilayer(&mut self) -> Result<(), Error> {
        let zone_modes = zone_mode_list();
        self.zone_settings.resize(self.info.zones.len(), None);

        for zone in 0..self.info.zones.len() {
            let (value, settings) = match &self.zone_settings[zone] {
                Some(remembered) => remembered.clone(),
                None => {
                    let mode = zone_modes
                        .iter()
                        .find(|mode| mode.value == self.last_global_effect)
                        .or_else(|| zone_modes.iter().find(|m| m.value == MODE_VALUE_STATIC))
                        .cloned()
                        .ok_or_else(|| Error::protocol("no static zone mode"))?;
                    (mode.value, mode.defaults.clone())
                }
            };
            self.zone_settings[zone] = Some((value, settings.clone()));
            self.apply_zone_mode(zone, value, &settings)?;
        }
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

    fn modes(&self) -> Vec<ModeInfo> {
        device_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = device_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("no lighting mode {index}")))?;
        if settings.color_mode == ColorMode::PerLed {
            check_color_count(&self.info, colors)?;
        }
        self.active_mode = None;

        match mode.value {
            MODE_VALUE_DIRECT => {
                self.custom_mode_set = false;
                self.set_colors(colors)?;
            }
            MODE_VALUE_CUSTOM => {
                self.custom_mode_set = false;
                self.ensure_multilayer(MULTILAYER_GLOBAL)?;
                self.set_effect(
                    CHANNEL_ALL,
                    CHANNEL_ALL,
                    MODE_VALUE_CUSTOM,
                    u32::from(SPEED_HALF),
                    BRIGHTNESS_MAX,
                    Rgb::WHITE,
                    false,
                )?;
                self.send_zone_colors(colors)?;
                let (enabled, interval) = self.overlay();
                self.apply_overlay_gate(enabled, interval)?;
                self.custom_mode_set = true;
            }
            value => {
                self.custom_mode_set = false;
                let (_, interval) = self.overlay();
                self.apply_overlay_gate(false, interval)?;

                if value == MODE_VALUE_MULTILAYER {
                    self.ensure_multilayer(MULTILAYER_INDEPENDENT)?;
                    self.apply_multilayer()?;
                } else {
                    self.ensure_multilayer(MULTILAYER_GLOBAL)?;
                    self.set_effect(
                        CHANNEL_ALL,
                        CHANNEL_ALL,
                        value,
                        settings.speed,
                        settings.brightness,
                        effect_color(settings),
                        settings.color_mode == ColorMode::Random,
                    )?;
                    if value <= MODE_VALUE_OFF {
                        self.last_global_effect = value;
                    }
                }
            }
        }

        self.active_mode = Some(mode.value);
        Ok(())
    }

    fn zone_modes(&self, zone: usize) -> Vec<ModeInfo> {
        if zone < self.info.zones.len() {
            zone_mode_list()
        } else {
            Vec::new()
        }
    }

    fn set_zone_mode(
        &mut self,
        zone: usize,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = self
            .zone_modes(zone)
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("no lighting mode {index}")))?;

        // OpenRGB applies zone modes only while "Multilayer" runs
        if self.active_mode != Some(MODE_VALUE_MULTILAYER) {
            return Ok(());
        }

        self.ensure_multilayer(MULTILAYER_INDEPENDENT)?;
        self.zone_settings.resize(self.info.zones.len(), None);
        self.zone_settings[zone] = Some((mode.value, settings.clone()));
        self.apply_zone_mode(zone, mode.value, settings)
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

    fn scripted_device(recorder: &Recorder) -> Gen2A1Device {
        {
            let mut replies = recorder.replies.lock().unwrap();
            // port 1: Gen1 with geometry 1 x 12
            replies.push(answer(&[0x80, 0x0B, 0x03, 0x01, 0x01]));
            replies.push(answer(&[0x80, 0x06, 0x03, 0x01, 0x01, 12]));
        }
        let info = node(PID_ARGB_GEN2_A1, Some(1), (0xFF01, 1), "");
        let (device, _) = detect_device(Box::new(recorder.clone()), &info, "A1", "id".into());
        recorder.writes.lock().unwrap().clear();
        device
    }

    fn mode_settings(modes: &[ModeInfo], name: &str) -> (usize, ModeSettings) {
        let index = crate::mode::find_mode(modes, name).unwrap();
        let mode = &modes[index];
        (index, mode.settings(&crate::mode::ModeChoice::new(name)))
    }

    #[test]
    fn mode_lists_are_consistent() {
        let modes = device_modes();
        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 13);
        let zone_modes = zone_mode_list();
        assert!(crate::mode::check_modes(&zone_modes).is_empty());
        assert_eq!(zone_modes.len(), 10);
        assert!(zone_modes
            .iter()
            .all(|m| !m.requires_entire_device() && !m.saves_automatically()));
        assert!(zone_modes[3].has(ModeFlags::RANDOM_COLOR));
    }

    #[test]
    fn global_effect_packets() {
        let recorder = Recorder::default();
        let mut device = scripted_device(&recorder);
        {
            let mut replies = recorder.replies.lock().unwrap();
            replies.push(answer(&[0x80, 0x11, 0x03, 0x00, 0x14]));
            replies.push(answer(&[0x80, 0x11, 0x03, 0x00]));
            replies.push(answer(&[0x80, 0xC0, 0x03, 0x00]));
            replies.push(answer(&[0x80, 0x03, 0x03]));
        }
        let modes = device.modes();
        let (index, mut settings) = mode_settings(&modes, "Breathing");
        settings.speed = 4;
        settings.brightness = 0x80;
        settings.colors = vec![Rgb::new(1, 2, 3)];
        device.set_mode(index, &settings, &[]).unwrap();

        let writes = recorder.writes.lock().unwrap();
        assert_eq!(writes.len(), 4);
        assert_eq!(&writes[0][..4], &[0, 0x80, 0x11, 0x01]);
        assert_eq!(&writes[1][..6], &[0, 0x80, 0x11, 0x02, 0x00, 0x14]);
        assert_eq!(&writes[2][..4], &[0, 0x80, 0xC0, 0x01]);
        assert_eq!(
            &writes[3][..14],
            &[0, 0x80, 0x03, 0x02, 0xFF, 0xFF, 0x04, 4, 0x80, 1, 2, 3, 0, 0]
        );
        assert!(!writes.iter().any(|w| w[2] == 0xB0), "no save");
    }

    #[test]
    fn random_colours_and_multilayer_zone_modes() {
        let recorder = Recorder::default();
        let mut device = scripted_device(&recorder);
        {
            let mut replies = recorder.replies.lock().unwrap();
            // Reload with random colours: overlay read and write, multilayer
            // read, effect
            replies.push(answer(&[0x80, 0x11, 0x03, 0x01, 0x32]));
            replies.push(answer(&[0x80, 0x11, 0x03, 0x00]));
            replies.push(answer(&[0x80, 0xC0, 0x03, 0x00]));
            replies.push(answer(&[0x80, 0x03, 0x03]));
        }
        let modes = device.modes();
        let (index, mut settings) = mode_settings(&modes, "Reload");
        settings.color_mode = ColorMode::Random;
        device.set_mode(index, &settings, &[]).unwrap();
        {
            let writes = recorder.writes.lock().unwrap();
            assert_eq!(&writes[1][..6], &[0, 0x80, 0x11, 0x02, 0x00, 0x32]);
            // white, random flag set
            assert_eq!(
                &writes[3][..14],
                &[0, 0x80, 0x03, 0x02, 0xFF, 0xFF, 0x02, 2, 0xFF, 0xFF, 0xFF, 0xFF, 1, 0]
            );
        }

        // Zone modes do nothing until "Multilayer" runs
        recorder.writes.lock().unwrap().clear();
        let zone_modes = device.zone_modes(0);
        let (zone_index, mut zone_settings) = mode_settings(&zone_modes, "Static");
        zone_settings.colors = vec![Rgb::new(7, 7, 7)];
        device
            .set_zone_mode(0, zone_index, &zone_settings, &[])
            .unwrap();
        assert!(recorder.writes.lock().unwrap().is_empty());

        {
            let mut replies = recorder.replies.lock().unwrap();
            replies.push(answer(&[0x80, 0x11, 0x03, 0x00]));
            replies.push(answer(&[0x80, 0xC0, 0x03, 0x01]));
            replies.push(answer(&[0x80, 0x03, 0x03]));
        }
        let (index, settings) = mode_settings(&modes, "Multilayer");
        device.set_mode(index, &settings, &[]).unwrap();
        {
            let writes = recorder.writes.lock().unwrap();
            // ports 2 and 3 did not answer: one zone effect
            assert_eq!(writes.len(), 3);
            assert_eq!(&writes[0][..6], &[0, 0x80, 0x11, 0x02, 0x00, 0x32]);
            assert_eq!(&writes[1][..5], &[0, 0x80, 0xC0, 0x02, 0x01]);
            // port 1 zone with the last global effect (Reload, defaults)
            assert_eq!(
                &writes[2][..14],
                &[0, 0x80, 0x03, 0x02, 0x01, 0x00, 0x02, 2, 0xFF, 0, 0, 0, 0, 0]
            );
        }

        recorder.writes.lock().unwrap().clear();
        recorder
            .replies
            .lock()
            .unwrap()
            .push(answer(&[0x80, 0x03, 0x03]));
        device
            .set_zone_mode(0, zone_index, &zone_settings, &[])
            .unwrap();
        let writes = recorder.writes.lock().unwrap();
        assert_eq!(writes.len(), 1);
        assert_eq!(
            &writes[0][..14],
            &[0, 0x80, 0x03, 0x02, 0x01, 0x00, 0x01, 0, 0xFF, 7, 7, 7, 0, 0]
        );
    }

    /// The controller's answers to the first `set_colors` of a device.
    fn push_custom_mode_answers(recorder: &Recorder, multilayer: u8, colour_packets: usize) {
        let mut replies = recorder.replies.lock().unwrap();
        replies.push(answer(&[0x80, 0xC0, 0x03, multilayer]));
        if multilayer != MULTILAYER_GLOBAL {
            replies.push(answer(&[0x80, 0xC0, 0x03, MULTILAYER_GLOBAL]));
        }
        replies.push(answer(&[0x80, 0x03, 0x03, 0xFF, 0xFF]));
        for _ in 0..colour_packets {
            replies.push(answer(&[0x80, 0x08, 0x03, 0x01, 0x00]));
        }
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = vec![Rgb::new(9, 8, 7); 24];

        let fresh_recorder = Recorder::default();
        let mut fresh = scripted_device(&fresh_recorder);
        push_custom_mode_answers(&fresh_recorder, MULTILAYER_GLOBAL, 1);
        fresh.set_colors(&colors).unwrap();
        let expected = fresh_recorder.writes.lock().unwrap().clone();
        assert_eq!(expected.len(), 3);

        let recorder = Recorder::default();
        let mut device = scripted_device(&recorder);
        let modes = device.modes();
        {
            let mut replies = recorder.replies.lock().unwrap();
            replies.push(answer(&[0x80, 0x11, 0x03, 0x00, 0x14]));
            replies.push(answer(&[0x80, 0x11, 0x03, 0x00]));
            replies.push(answer(&[0x80, 0xC0, 0x03, 0x00]));
            replies.push(answer(&[0x80, 0x03, 0x03]));
        }
        let (index, settings) = mode_settings(&modes, "Breathing");
        device.set_mode(index, &settings, &colors).unwrap();
        recorder.writes.lock().unwrap().clear();

        // The controller is told to run the custom effect again, then the
        // colours follow
        push_custom_mode_answers(&recorder, MULTILAYER_GLOBAL, 1);
        device.set_colors(&colors).unwrap();
        assert_eq!(*recorder.writes.lock().unwrap(), expected);
    }

    #[test]
    fn set_colors_after_zone_mode_leaves_the_multilayer_mode() {
        let colors = vec![Rgb::new(9, 8, 7); 24];
        let recorder = Recorder::default();
        let mut device = scripted_device(&recorder);
        let modes = device.modes();

        {
            let mut replies = recorder.replies.lock().unwrap();
            // overlay read and write, multilayer read and write, zone effect
            replies.push(answer(&[0x80, 0x11, 0x03, 0x00, 0x14]));
            replies.push(answer(&[0x80, 0x11, 0x03, 0x00]));
            replies.push(answer(&[0x80, 0xC0, 0x03, 0x00]));
            replies.push(answer(&[0x80, 0xC0, 0x03, 0x01]));
            replies.push(answer(&[0x80, 0x03, 0x03]));
        }
        let (index, settings) = mode_settings(&modes, "Multilayer");
        device.set_mode(index, &settings, &colors).unwrap();

        let zone_modes = device.zone_modes(0);
        let (zone_index, zone_settings) = mode_settings(&zone_modes, "Breathing");
        recorder
            .replies
            .lock()
            .unwrap()
            .push(answer(&[0x80, 0x03, 0x03]));
        device
            .set_zone_mode(0, zone_index, &zone_settings, &colors)
            .unwrap();
        recorder.writes.lock().unwrap().clear();

        // The controller still reports independent layers: the colour path
        // switches back to global, selects the custom effect on every
        // channel and sends the colours
        push_custom_mode_answers(&recorder, MULTILAYER_INDEPENDENT, 1);
        device.set_colors(&colors).unwrap();

        let writes = recorder.writes.lock().unwrap();
        assert_eq!(writes.len(), 4);
        assert_eq!(&writes[0][..4], &[0, 0x80, 0xC0, 0x01]);
        assert_eq!(&writes[1][..5], &[0, 0x80, 0xC0, 0x02, 0x00]);
        assert_eq!(
            &writes[2][..14],
            &[0, 0x80, 0x03, 0x02, 0xFF, 0xFF, 0xC0, 0x02, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0]
        );
        assert_eq!(&writes[3][..7], &[0, 0x80, 0x08, 0x02, 0x01, 0x00, 9]);
    }
}
