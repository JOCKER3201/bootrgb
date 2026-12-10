// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The QMK OpenRGB protocol (QMK-OpenRGB / SonixQMK firmware with
//! `OPENRGB_ENABLE = yes`), protocol revisions 9, B, C, D and E.
//!
//! Ported from OpenRGB 1.1 `QMKOpenRGBController/`: `QMKOpenRGBBaseController`,
//! `QMKOpenRGBRev{9,B,D}Controller` and the zone/LED/mode setup of
//! `RGBController_QMKOpenRGBRev{9,B,D,E}`.
//!
//! Packets are 65 bytes (report id 0 + 64), byte 1 is the command. Replies
//! are read with a 50 ms timeout; OpenRGB re-sends a request until a reply
//! arrives (forever), bootrgb gives up after [`MAX_ATTEMPTS`] tries.
//!
//! Detection ([`probe`]) is read-only. On revision 9 it sends one
//! `GET_ENABLED_MODES` request (`GET_IS_MODE_ENABLED`) for every mode id of
//! OpenRGB's revision 9 list, because that revision cannot report the list
//! in one reply and the lighting modes are fixed once the device is built;
//! revisions B and later send a single request. See
//! `rev9_probe_asks_for_every_mode_once`.
//!
//! Colours always start with `SET_MODE` to Direct (or Static when the
//! firmware has no Direct mode), so they end any running firmware effect;
//! nothing about the mode is remembered between calls.

use std::thread;
use std::time::Duration;

use super::hsv::{self, Hsv};
use super::keycodes;
use super::modes;
use super::{drain, RawHid};
use crate::device::Rgb;
use crate::mode::{ColorMode, ModeSettings};

pub const PACKET_SIZE: usize = 65;
pub const READ_TIMEOUT: Duration = Duration::from_millis(50);
/// Tries per request before a device counts as not answering.
pub const MAX_ATTEMPTS: usize = 20;

pub const CMD_GET_PROTOCOL_VERSION: u8 = 1;
pub const CMD_GET_DEVICE_INFO: u8 = 3;
pub const CMD_GET_LED_INFO: u8 = 5;
/// `GET_IS_MODE_ENABLED` (revision 9) and `GET_ENABLED_MODES` (B and later).
pub const CMD_GET_ENABLED_MODES: u8 = 6;
pub const CMD_SET_MODE: u8 = 7;
pub const CMD_DIRECT_MODE_SET_LEDS: u8 = 9;

const STATUS_FAILURE: u8 = 25;
const STATUS_SUCCESS: u8 = 50;
/// `QMK_OPENRGB_SPEED_NORMAL`, the speed OpenRGB sends for Direct/Static.
const SPEED_NORMAL: u8 = 0x7F;

/// LED flags of QMK's RGB matrix.
const FLAG_UNDERGLOW: u8 = 0x02;
const FLAG_INDICATOR: u8 = 0x08;

pub const MODE_DIRECT: u8 = 1;
pub const MODE_SOLID_COLOR: u8 = 2;

/// The protocol revisions OpenRGB 1.1 knows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Revision {
    Rev9,
    RevB,
    RevC,
    RevD,
    RevE,
}

impl Revision {
    pub fn from_version(version: u8) -> Option<Revision> {
        match version {
            0x09 => Some(Revision::Rev9),
            0x0B => Some(Revision::RevB),
            0x0C => Some(Revision::RevC),
            0x0D => Some(Revision::RevD),
            0x0E => Some(Revision::RevE),
            _ => None,
        }
    }

    pub fn version(self) -> u8 {
        match self {
            Revision::Rev9 => 0x09,
            Revision::RevB => 0x0B,
            Revision::RevC => 0x0C,
            Revision::RevD => 0x0D,
            Revision::RevE => 0x0E,
        }
    }

    /// `max_led_count` of the controller: LEDs per direct-mode packet.
    pub fn max_leds_per_update(self) -> usize {
        match self {
            Revision::Rev9 | Revision::RevB | Revision::RevC => 20,
            Revision::RevD | Revision::RevE => 15,
        }
    }

    /// Revisions D and E address LEDs by index and list underglow LEDs
    /// after the keys.
    pub fn is_indexed(self) -> bool {
        matches!(self, Revision::RevD | Revision::RevE)
    }
}

/// The text of OpenRGB's detection warnings for unsupported versions.
pub fn unsupported_version_message(version: u8) -> String {
    if version == 0 {
        "the keyboard does not have the OpenRGB protocol enabled (OPENRGB_ENABLE = yes)".to_string()
    } else if version < 0x09 {
        format!("outdated QMK OpenRGB protocol version {version}, update the firmware")
    } else {
        format!("QMK OpenRGB protocol version {version} is newer than OpenRGB 1.1 supports")
    }
}

/// A request packet: report id 0, the command, its arguments.
pub fn request(command: u8, args: &[u8]) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[1] = command;
    packet[2..2 + args.len()].copy_from_slice(args);
    packet
}

/// `SetMode(hsv, mode, speed, save = false)`. The save byte is always 0.
pub fn set_mode_packet(color: Hsv, mode: u8, speed: u8) -> [u8; PACKET_SIZE] {
    request(
        CMD_SET_MODE,
        &[
            hsv::hue_to_byte_255(color),
            color.saturation,
            color.value,
            mode,
            speed,
            0,
        ],
    )
}

/// Revision 9/B/C `DirectModeSetLEDs`: `[start, count, (R, G, B) x count]`
/// for hardware LEDs `0..count`; LED `i` gets `colors[i]` (black past the
/// end, where OpenRGB reads out of bounds).
pub fn direct_packets_sequential(
    colors: &[Rgb],
    count: usize,
    per_update: usize,
) -> Vec<[u8; PACKET_SIZE]> {
    let mut packets = Vec::new();
    let mut sent = 0;

    while sent < count {
        let chunk = per_update.min(count - sent);
        let mut packet = request(CMD_DIRECT_MODE_SET_LEDS, &[sent as u8, chunk as u8]);

        for led in 0..chunk {
            let color = colors.get(sent + led).copied().unwrap_or(Rgb::BLACK);
            packet[4 + led * 3] = color.r;
            packet[5 + led * 3] = color.g;
            packet[6 + led * 3] = color.b;
        }

        packets.push(packet);
        sent += chunk;
    }

    packets
}

/// Revision D/E `DirectModeSetLEDs`: `[count, (index, R, G, B) x count]`.
pub fn direct_packets_indexed(
    colors: &[Rgb],
    indices: &[u8],
    per_update: usize,
) -> Vec<[u8; PACKET_SIZE]> {
    let mut packets = Vec::new();
    let count = indices.len();
    let mut sent = 0;

    while sent < count {
        let chunk = per_update.min(count - sent);
        let mut packet = request(CMD_DIRECT_MODE_SET_LEDS, &[chunk as u8]);

        for led in 0..chunk {
            let color = colors.get(sent + led).copied().unwrap_or(Rgb::BLACK);
            packet[3 + led * 4] = indices[sent + led];
            packet[4 + led * 4] = color.r;
            packet[5 + led * 4] = color.g;
            packet[6 + led * 4] = color.b;
        }

        packets.push(packet);
        sent += chunk;
    }

    packets
}

/// A NUL-terminated string starting at `start`, and the index after its NUL.
fn c_string(reply: &[u8], start: usize) -> (String, usize) {
    let tail = reply.get(start..).unwrap_or(&[]);
    let len = tail.iter().position(|&b| b == 0).unwrap_or(tail.len());
    let text = String::from_utf8_lossy(&tail[..len]).trim().to_string();
    (text, start + len + 1)
}

/// The `GET_DEVICE_INFO` reply.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DeviceInfoReply {
    pub total_leds: usize,
    pub total_leds_with_empty_space: usize,
    pub name: String,
    pub vendor: String,
}

pub fn parse_device_info(reply: &[u8]) -> DeviceInfoReply {
    let (name, next) = c_string(reply, 3);
    let (vendor, _) = c_string(reply, next);

    DeviceInfoReply {
        total_leds: usize::from(reply.get(1).copied().unwrap_or(0)),
        total_leds_with_empty_space: usize::from(reply.get(2).copied().unwrap_or(0)),
        name,
        vendor,
    }
}

/// The `GET_ENABLED_MODES` reply: mode ids from byte 1 up to a 0.
pub fn parse_enabled_modes(reply: &[u8]) -> Vec<u8> {
    reply
        .iter()
        .skip(1)
        .take_while(|&&mode| mode != 0)
        .copied()
        .collect()
}

/// One LED of a `GET_LED_INFO` reply.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RawLed {
    /// The firmware reported a failure (OpenRGB skips the position, flags
    /// and colour, but still looks at the keycode and flags for the name).
    pub failed: bool,
    pub x: u8,
    pub y: u8,
    pub flags: u8,
    pub keycode: u8,
}

fn raw_led(reply: &[u8], offset: usize, failed: bool) -> RawLed {
    let byte = |index: usize| reply.get(offset + index).copied().unwrap_or(0);

    RawLed {
        failed,
        x: byte(1),
        y: byte(2),
        flags: byte(3),
        keycode: byte(7),
    }
}

/// Revision 9: one LED per reply, failure status in byte 62.
pub fn parse_led_rev9(reply: &[u8]) -> RawLed {
    let failed = reply.get(62) == Some(&STATUS_FAILURE);
    raw_led(reply, 0, failed)
}

/// Revisions B to E: `count` LEDs of 7 bytes `(x, y, flags, R, G, B,
/// keycode)` from byte 1; a flags byte of 25 marks a failure.
pub fn parse_led_batch(reply: &[u8], count: usize) -> Vec<RawLed> {
    (0..count)
        .map(|led| {
            let offset = led * 7;
            let flags = reply.get(offset + 3).copied().unwrap_or(0);
            raw_led(reply, offset, flags == STATUS_FAILURE)
        })
        .collect()
}

/// The LED name OpenRGB derives from a keycode byte.
fn keycode_name(keycode: u8) -> String {
    keycodes::key_name_or_empty(u16::from(keycode)).to_string()
}

/// OpenRGB's `CountKeyTypes`.
fn count_key_types(flags: &[u8], total: usize) -> (usize, usize) {
    let mut keys = 0;
    let mut underglow = 0;

    for &flag in flags.iter().take(total) {
        if flag & FLAG_UNDERGLOW != 0 {
            underglow += 1;
        } else if flag != 0 {
            keys += 1;
        }
    }

    (keys, underglow)
}

/// Zones, LED names and the direct-mode addressing of one keyboard.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Layout {
    pub key_leds: usize,
    pub underglow_leds: usize,
    /// One per LED where OpenRGB has one (may be shorter than the LED
    /// count; missing names are empty).
    pub names: Vec<String>,
    /// Hardware LEDs the direct mode writes: `0..count` in order
    /// (revisions 9/B/C).
    pub direct_count: usize,
    /// Revisions D/E: the hardware index of each LED, keys then underglow.
    pub indices: Option<Vec<u8>>,
}

impl Layout {
    pub fn led_count(&self) -> usize {
        self.key_leds + self.underglow_leds
    }

    pub fn led_name(&self, led: usize) -> &str {
        self.names.get(led).map_or("", String::as_str)
    }
}

/// `SetupZones` of revisions 9, B and C (with `GetLEDInfo` of the
/// controller): keys and underglow share the hardware order.
pub fn build_layout_sequential(leds: &[RawLed], total: usize) -> Layout {
    let flags: Vec<u8> = leds
        .iter()
        .filter(|led| !led.failed)
        .map(|led| led.flags)
        .collect();
    let mut names = Vec::new();

    for led in leds {
        if led.keycode != 0 {
            names.push(keycode_name(led.keycode));
        } else if led.flags & FLAG_INDICATOR != 0 {
            names.push("Indicator LED".to_string());
        }
    }

    let (key_leds, underglow_leds) = count_key_types(&flags, total);

    for index in 0..underglow_leds {
        names.push(format!("Underglow: {}", key_leds + index));
    }

    Layout {
        key_leds,
        underglow_leds,
        names,
        direct_count: total,
        indices: None,
    }
}

/// `SetupZones` of revisions D and E (with `QMKOpenRGBRevDController::
/// GetLEDInfo`): key LEDs first, underglow LEDs after them, each with the
/// index the direct mode addresses it by.
pub fn build_layout_indexed(leds: &[RawLed], total: usize) -> Layout {
    let mut key_flags = Vec::new();
    let mut key_values: Vec<u32> = Vec::new();
    let mut key_names = Vec::new();
    let mut underglow_flags = Vec::new();
    let mut underglow_values: Vec<u32> = Vec::new();
    let mut underglow_names = Vec::new();

    for led in leds {
        if !led.failed {
            let value = (key_values.len() + underglow_values.len()) as u32;

            if led.flags & FLAG_UNDERGLOW != 0 {
                underglow_flags.push(led.flags);
                underglow_values.push(value);
            } else {
                key_flags.push(led.flags);
                key_values.push(value);
            }
        }

        if led.keycode != 0 {
            key_names.push(keycode_name(led.keycode));
        } else if led.flags & FLAG_UNDERGLOW != 0 {
            let number = underglow_names.len() + key_names.len();
            underglow_names.push(format!("Underglow: {number}"));
        } else if led.flags & FLAG_INDICATOR != 0 {
            key_names.push("Indicator LED".to_string());
        }
    }

    key_flags.extend(underglow_flags);
    key_values.extend(underglow_values);
    key_names.extend(underglow_names);

    let (key_leds, underglow_leds) = count_key_types(&key_flags, total);
    let indices: Vec<u8> = key_values
        .iter()
        .take(total)
        .map(|&value| value as u8)
        .collect();

    Layout {
        key_leds,
        underglow_leds,
        names: key_names,
        direct_count: indices.len(),
        indices: Some(indices),
    }
}

/// The firmware modes the keyboard has enabled, as OpenRGB's constructors
/// ask for them: revision 9 asks for every mode of OpenRGB's list one by
/// one (`GET_IS_MODE_ENABLED`, a read), later revisions read the list in
/// one `GET_ENABLED_MODES` reply. The result holds the ids OpenRGB knows,
/// in OpenRGB's numbering order.
fn read_enabled_modes<T: RawHid>(io: &mut T, revision: Revision) -> Result<Vec<u8>, String> {
    if revision == Revision::Rev9 {
        let mut enabled = Vec::new();

        for mode in modes::openrgb_mode_ids(revision) {
            let reply = transact(io, &request(CMD_GET_ENABLED_MODES, &[mode]))?;

            if reply[1] == STATUS_SUCCESS {
                enabled.push(mode);
            }
        }

        return Ok(enabled);
    }

    let reply = transact(io, &request(CMD_GET_ENABLED_MODES, &[]))?;
    let reported = parse_enabled_modes(&reply);

    Ok(modes::openrgb_mode_ids(revision)
        .filter(|mode| reported.contains(mode))
        .collect())
}

/// Sends a request and returns the first reply, re-sending up to
/// [`MAX_ATTEMPTS`] times like OpenRGB's `do { write; read } while`.
pub fn transact<T: RawHid>(
    io: &mut T,
    packet: &[u8; PACKET_SIZE],
) -> Result<[u8; PACKET_SIZE], String> {
    drain(io);

    for _ in 0..MAX_ATTEMPTS {
        io.write(packet)
            .map_err(|err| format!("cannot write command {}: {err}", packet[1]))?;

        let mut reply = [0u8; PACKET_SIZE];
        let read = io
            .read_timeout(&mut reply, READ_TIMEOUT)
            .map_err(|err| format!("cannot read reply to command {}: {err}", packet[1]))?;

        if read > 0 {
            return Ok(reply);
        }
    }

    Err(format!("no reply to command {}", packet[1]))
}

/// What detection learnt about a QMK OpenRGB keyboard.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Probed {
    pub revision: Revision,
    pub name: String,
    pub vendor: String,
    pub total_leds: usize,
    pub layout: Layout,
    pub direct_mode: Option<u8>,
    pub static_mode: Option<u8>,
    /// The enabled firmware mode ids OpenRGB knows, in OpenRGB's numbering
    /// order; the lighting modes are built from them.
    pub enabled_modes: Vec<u8>,
}

/// Detection, read-only: protocol version, device info, enabled modes and
/// LED info, the requests OpenRGB's detector and controller constructors
/// send (minus the repeated version request, `GET_QMK_VERSION` and
/// `GET_MODE_INFO`, whose results bootrgb does not use).
pub fn probe<T: RawHid>(io: &mut T) -> Result<Probed, String> {
    let reply = transact(io, &request(CMD_GET_PROTOCOL_VERSION, &[]))?;
    let version = reply[1];
    let revision =
        Revision::from_version(version).ok_or_else(|| unsupported_version_message(version))?;

    let info = parse_device_info(&transact(io, &request(CMD_GET_DEVICE_INFO, &[]))?);

    let enabled_modes = read_enabled_modes(io, revision)?;
    let direct_mode = modes::openrgb_value(revision, &enabled_modes, MODE_DIRECT);
    let static_mode = modes::openrgb_value(revision, &enabled_modes, MODE_SOLID_COLOR);

    let count = info.total_leds.max(info.total_leds_with_empty_space);
    let mut leds = Vec::with_capacity(count);

    if revision == Revision::Rev9 {
        for led in 0..count {
            let reply = transact(io, &request(CMD_GET_LED_INFO, &[led as u8]))?;
            leds.push(parse_led_rev9(&reply));
        }
    } else {
        let mut sent = 0;

        while sent < count {
            let batch = (count - sent).min(8);
            let reply = transact(io, &request(CMD_GET_LED_INFO, &[sent as u8, batch as u8]))?;
            leds.extend(parse_led_batch(&reply, batch));
            sent += batch;
        }
    }

    let layout = if revision.is_indexed() {
        build_layout_indexed(&leds, info.total_leds)
    } else {
        build_layout_sequential(&leds, info.total_leds)
    };

    Ok(Probed {
        revision,
        name: info.name,
        vendor: info.vendor,
        total_leds: info.total_leds,
        layout,
        direct_mode,
        static_mode,
        enabled_modes,
    })
}

/// Shows `colors`: Direct mode plus per-LED packets, else Static with the
/// first colour. `SET_MODE` always carries save = 0.
pub fn write_colors<T: RawHid>(
    io: &mut T,
    probed: &Probed,
    colors: &[Rgb],
    leds_per_update: usize,
    delay: Duration,
) -> Result<(), String> {
    if let Some(direct) = probed.direct_mode {
        let white = Hsv {
            hue: Some(0),
            saturation: 255,
            value: 255,
        };
        set_mode(io, &set_mode_packet(white, direct, SPEED_NORMAL))?;

        let packets = match &probed.layout.indices {
            Some(indices) => direct_packets_indexed(colors, indices, leds_per_update),
            None => direct_packets_sequential(colors, probed.layout.direct_count, leds_per_update),
        };

        for packet in &packets {
            io.write(packet)
                .map_err(|err| format!("cannot write direct-mode colours: {err}"))?;

            if !delay.is_zero() {
                thread::sleep(delay);
            }
        }

        return Ok(());
    }

    if let Some(solid) = probed.static_mode {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);
        return set_mode(
            io,
            &set_mode_packet(hsv::rgb_to_hsv(color), solid, SPEED_NORMAL),
        );
    }

    Err("the keyboard has neither the Direct nor the Static mode enabled".to_string())
}

/// OpenRGB's `DeviceUpdateMode` for a mode that is not Direct: `SET_MODE`
/// with save = 0. Modes without colours send the plain `{0, 255, 255}`
/// colour and the chosen speed; modes with a colour of their own send its
/// HSV value and the speed only when the mode has one (else 127).
pub fn write_mode<T: RawHid>(
    io: &mut T,
    value: u8,
    has_speed: bool,
    settings: &ModeSettings,
) -> Result<(), String> {
    let plain = Hsv {
        hue: Some(0),
        saturation: 255,
        value: 255,
    };

    let packet = match settings.color_mode {
        ColorMode::ModeSpecific => {
            let color = settings.colors.first().copied().unwrap_or(Rgb::BLACK);
            let speed = if has_speed {
                settings.speed as u8
            } else {
                SPEED_NORMAL
            };
            set_mode_packet(hsv::rgb_to_hsv(color), value, speed)
        }
        ColorMode::PerLed => set_mode_packet(plain, value, SPEED_NORMAL),
        ColorMode::None | ColorMode::Random => set_mode_packet(plain, value, settings.speed as u8),
    };

    set_mode(io, &packet)
}

/// `SET_MODE`, then one read like OpenRGB (the reply is not checked).
fn set_mode<T: RawHid>(io: &mut T, packet: &[u8; PACKET_SIZE]) -> Result<(), String> {
    drain(io);
    io.write(packet)
        .map_err(|err| format!("cannot set the mode: {err}"))?;
    let mut reply = [0u8; PACKET_SIZE];
    let _ = io.read_timeout(&mut reply, READ_TIMEOUT);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn led(flags: u8, keycode: u8) -> RawLed {
        RawLed {
            failed: false,
            x: 0,
            y: 0,
            flags,
            keycode,
        }
    }

    #[test]
    fn revisions() {
        assert_eq!(Revision::from_version(0x0C), Some(Revision::RevC));
        assert_eq!(Revision::from_version(0x0A), None);
        assert_eq!(Revision::RevE.max_leds_per_update(), 15);
        assert!(!Revision::RevC.is_indexed());
        assert!(unsupported_version_message(0).contains("OPENRGB_ENABLE"));
        assert!(unsupported_version_message(5).contains("outdated"));
        assert!(unsupported_version_message(0x0F).contains("newer"));
    }

    #[test]
    fn parses_device_info_and_modes() {
        let mut reply = [0u8; 64];
        reply[0] = CMD_GET_DEVICE_INFO;
        reply[1] = 87;
        reply[2] = 92;
        reply[3..9].copy_from_slice(b"Planck");
        reply[10..14].copy_from_slice(b"OLKB");
        let info = parse_device_info(&reply);
        assert_eq!(info.total_leds, 87);
        assert_eq!(info.total_leds_with_empty_space, 92);
        assert_eq!(info.name, "Planck");
        assert_eq!(info.vendor, "OLKB");

        let modes = parse_enabled_modes(&[6, 2, 13, 1, 0, 9]);
        assert_eq!(modes, vec![2, 13, 1]);
    }

    #[test]
    fn numbers_modes_like_openrgb() {
        let value = |revision, enabled: &[u8], id| modes::openrgb_value(revision, enabled, id);

        // B: Static=1, Cycle All=2, Direct=3
        let enabled = [MODE_SOLID_COLOR, 13, MODE_DIRECT];
        let enabled = read_enabled_with(Revision::RevB, &enabled);
        assert_eq!(enabled, vec![2, 13, 1]);
        assert_eq!(value(Revision::RevB, &enabled, MODE_DIRECT), Some(3));
        assert_eq!(value(Revision::RevB, &enabled, MODE_SOLID_COLOR), Some(1));

        // E with Pixel Rain counts it before Direct
        let enabled = read_enabled_with(Revision::RevE, &[MODE_SOLID_COLOR, 43, MODE_DIRECT]);
        assert_eq!(value(Revision::RevE, &enabled, MODE_DIRECT), Some(3));
        assert_eq!(value(Revision::RevE, &enabled, MODE_SOLID_COLOR), Some(1));
        // ... and Rainbow Moving Chevron (18) before Cycle Out In (16)
        let enabled = read_enabled_with(Revision::RevE, &[16, 18]);
        assert_eq!(value(Revision::RevE, &enabled, 18), Some(1));
        assert_eq!(value(Revision::RevE, &enabled, 16), Some(2));

        // 9: Direct first, Static second
        let enabled = read_enabled_with(Revision::Rev9, &[MODE_SOLID_COLOR, MODE_DIRECT]);
        assert_eq!(value(Revision::Rev9, &enabled, MODE_DIRECT), Some(1));
        assert_eq!(value(Revision::Rev9, &enabled, MODE_SOLID_COLOR), Some(2));

        let enabled = read_enabled_with(Revision::RevD, &[30]);
        assert_eq!(value(Revision::RevD, &enabled, MODE_DIRECT), None);
        assert_eq!(value(Revision::RevD, &enabled, MODE_SOLID_COLOR), None);
    }

    /// A keyboard answering the enabled-modes requests for `enabled`.
    struct EnabledFake {
        revision: Revision,
        enabled: Vec<u8>,
        queue: Vec<[u8; 65]>,
        asked: Vec<u8>,
    }

    impl RawHid for EnabledFake {
        fn write(&mut self, data: &[u8]) -> std::io::Result<usize> {
            let mut reply = [0u8; 65];
            reply[0] = data[1];

            if self.revision == Revision::Rev9 {
                self.asked.push(data[2]);
                reply[1] = if self.enabled.contains(&data[2]) {
                    STATUS_SUCCESS
                } else {
                    STATUS_FAILURE
                };
            } else {
                for (index, mode) in self.enabled.iter().enumerate() {
                    reply[1 + index] = *mode;
                }
            }

            self.queue.push(reply);
            Ok(data.len())
        }

        fn read_timeout(&mut self, buffer: &mut [u8], _: Duration) -> std::io::Result<usize> {
            match self.queue.pop() {
                Some(reply) => {
                    buffer[..65].copy_from_slice(&reply);
                    Ok(65)
                }
                None => Ok(0),
            }
        }
    }

    fn read_enabled_with(revision: Revision, enabled: &[u8]) -> Vec<u8> {
        let mut fake = EnabledFake {
            revision,
            enabled: enabled.to_vec(),
            queue: Vec::new(),
            asked: Vec::new(),
        };
        let result = read_enabled_modes(&mut fake, revision).unwrap();

        if revision == Revision::Rev9 {
            // revision 9 asks for every mode, one request each
            assert_eq!(
                fake.asked,
                modes::openrgb_mode_ids(revision).collect::<Vec<_>>()
            );
        }

        result
    }

    #[test]
    fn parses_led_batches() {
        let mut reply = [0u8; 64];
        // LED 0: x 10, y 20, key flag 4, colour, keycode A
        reply[1..8].copy_from_slice(&[10, 20, 4, 1, 2, 3, 0x04]);
        // LED 1: failure
        reply[8..15].copy_from_slice(&[0, 0, STATUS_FAILURE, 0, 0, 0, 0]);
        let leds = parse_led_batch(&reply, 2);
        assert_eq!(
            leds[0],
            RawLed {
                failed: false,
                x: 10,
                y: 20,
                flags: 4,
                keycode: 4
            }
        );
        assert!(leds[1].failed);

        let mut rev9 = [0u8; 64];
        rev9[62] = STATUS_FAILURE;
        assert!(parse_led_rev9(&rev9).failed);
    }

    #[test]
    fn sequential_layout() {
        let leds = [led(4, 0x04), led(4, 0x29), led(8, 0), led(2, 0), led(2, 0)];
        let layout = build_layout_sequential(&leds, 5);
        assert_eq!((layout.key_leds, layout.underglow_leds), (3, 2));
        assert_eq!(
            layout.names,
            vec![
                "Key: A",
                "Key: Escape",
                "Indicator LED",
                "Underglow: 3",
                "Underglow: 4"
            ]
        );
        assert_eq!(layout.direct_count, 5);
        assert_eq!(layout.indices, None);
    }

    #[test]
    fn indexed_layout_moves_underglow_last() {
        let leds = [led(2, 0), led(4, 0x04), led(2, 0), led(4, 0x05)];
        let layout = build_layout_indexed(&leds, 4);
        assert_eq!((layout.key_leds, layout.underglow_leds), (2, 2));
        assert_eq!(layout.indices, Some(vec![1, 3, 0, 2]));
        assert_eq!(
            layout.names,
            vec!["Key: A", "Key: B", "Underglow: 0", "Underglow: 2"]
        );
        assert_eq!(layout.led_name(9), "");
    }

    #[test]
    fn builds_direct_packets() {
        let colors: Vec<Rgb> = (0..25u8).map(|i| Rgb::new(i, i + 1, i + 2)).collect();
        let packets = direct_packets_sequential(&colors, 26, 20);
        assert_eq!(packets.len(), 2);
        assert_eq!(&packets[0][..7], &[0, 9, 0, 20, 0, 1, 2]);
        assert_eq!(&packets[1][..10], &[0, 9, 20, 6, 20, 21, 22, 21, 22, 23]);
        // the 26th LED has no colour: black
        assert_eq!(&packets[1][19..22], &[0, 0, 0]);

        let indices = [5u8, 7, 9];
        let packets = direct_packets_indexed(&colors[..3], &indices, 2);
        assert_eq!(packets.len(), 2);
        assert_eq!(&packets[0][..11], &[0, 9, 2, 5, 0, 1, 2, 7, 1, 2, 3]);
        assert_eq!(&packets[1][..7], &[0, 9, 1, 9, 2, 3, 4]);
    }

    #[test]
    fn set_mode_never_saves() {
        let packet = set_mode_packet(hsv::rgb_to_hsv(Rgb::new(0, 0, 255)), 4, SPEED_NORMAL);
        assert_eq!(&packet[..8], &[0, CMD_SET_MODE, 170, 255, 255, 4, 0x7F, 0]);
    }

    /// A keyboard that answers a whole probe and counts the requests per
    /// command.
    struct ProbeFake {
        version: u8,
        requests: [usize; 16],
        queue: Vec<[u8; 65]>,
    }

    impl RawHid for ProbeFake {
        fn write(&mut self, data: &[u8]) -> std::io::Result<usize> {
            let command = data[1];
            let mut reply = [0u8; 65];
            reply[0] = command;
            self.requests[usize::from(command)] += 1;

            match command {
                CMD_GET_PROTOCOL_VERSION => reply[1] = self.version,
                CMD_GET_DEVICE_INFO => {
                    reply[1..4].copy_from_slice(&[3, 3, b'K']);
                    reply[4] = 0;
                }
                CMD_GET_ENABLED_MODES if self.version == 0x09 => {
                    // Direct and Static are enabled
                    let enabled = matches!(data[2], MODE_DIRECT | MODE_SOLID_COLOR);
                    reply[1] = if enabled {
                        STATUS_SUCCESS
                    } else {
                        STATUS_FAILURE
                    };
                }
                CMD_GET_ENABLED_MODES => {
                    reply[1..3].copy_from_slice(&[MODE_SOLID_COLOR, MODE_DIRECT])
                }
                _ => {}
            }

            self.queue.push(reply);
            Ok(data.len())
        }

        fn read_timeout(&mut self, buffer: &mut [u8], _: Duration) -> std::io::Result<usize> {
            match self.queue.pop() {
                Some(reply) => {
                    buffer[..65].copy_from_slice(&reply);
                    Ok(65)
                }
                None => Ok(0),
            }
        }
    }

    fn probe_requests(version: u8) -> [usize; 16] {
        let mut fake = ProbeFake {
            version,
            requests: [0; 16],
            queue: Vec::new(),
        };
        let probed = probe(&mut fake).unwrap();

        assert!(probed.direct_mode.is_some());
        assert!(probed.static_mode.is_some());
        fake.requests
    }

    #[test]
    fn rev9_probe_asks_for_every_mode_once() {
        // Detection-time traffic: one read-only GET_ENABLED_MODES request per
        // mode of OpenRGB's revision 9 list (OpenRGB 1.1 does the same), next
        // to one version, one device info and one LED info request per LED.
        let requests = probe_requests(0x09);

        assert_eq!(modes::openrgb_mode_ids(Revision::Rev9).count(), 42);
        assert_eq!(requests[usize::from(CMD_GET_ENABLED_MODES)], 42);
        assert_eq!(requests[usize::from(CMD_GET_PROTOCOL_VERSION)], 1);
        assert_eq!(requests[usize::from(CMD_GET_DEVICE_INFO)], 1);
        assert_eq!(requests[usize::from(CMD_GET_LED_INFO)], 3);
        assert_eq!(requests[usize::from(CMD_SET_MODE)], 0);
        assert_eq!(requests[usize::from(CMD_DIRECT_MODE_SET_LEDS)], 0);
    }

    #[test]
    fn later_revisions_read_the_mode_list_with_one_request() {
        for version in [0x0B, 0x0C, 0x0D, 0x0E] {
            let requests = probe_requests(version);

            assert_eq!(
                requests[usize::from(CMD_GET_ENABLED_MODES)],
                1,
                "{version:#x}"
            );
            assert_eq!(requests[usize::from(CMD_SET_MODE)], 0, "{version:#x}");
        }
    }
}
