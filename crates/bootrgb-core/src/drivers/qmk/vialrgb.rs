// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The VialRGB protocol (Vial firmware with `VIALRGB_ENABLE`), carried
//! in VIA's lighting get/set commands.
//!
//! Ported from OpenRGB 1.1 `QMKVialRGBController/` (`QMKVialRGBController`,
//! `RGBController_QMKVialRGB`), itself partly adapted from the Raspberry Pi
//! `rpi-keyboard-config` utility.
//!
//! Packets are 33 bytes (report id 0 + 32): `[0, command, subcommand,
//! data...]`. Replies (32 bytes, 1 s timeout) echo command and subcommand;
//! OpenRGB's `SendCheckCommand` returns the bytes from offset 2,
//! `SendCommand` from offset 0. Direct colours are sent as HSV.

use std::time::Duration;

use super::hsv;
use super::keycodes;
use super::{drain, RawHid};
use crate::device::Rgb;
use crate::mode::{ColorMode, ModeSettings};

pub const MSG_LEN: usize = 32;
pub const READ_TIMEOUT: Duration = Duration::from_millis(1000);

const CMD_GET_PROTOCOL_VERSION: u8 = 0x01;
const CMD_VIA_DYNAMIC_KEYMAP_GET_KEYCODE: u8 = 0x04;
const CMD_LIGHTING_SET_VALUE: u8 = 0x07;
const CMD_LIGHTING_GET_VALUE: u8 = 0x08;
const CMD_VIAL_COMMAND: u8 = 0xFE;

const VIAL_GET_KEYBOARD_ID: u8 = 0x00;
const VIALRGB_GET_INFO: u8 = 0x40;
const VIALRGB_GET_SUPPORTED: u8 = 0x42;
const VIALRGB_GET_NUMBER_LEDS: u8 = 0x43;
const VIALRGB_GET_LED_INFO: u8 = 0x44;
const VIALRGB_SET_MODE: u8 = 0x41;
const VIALRGB_DIRECT_FASTSET: u8 = 0x42;

pub const EFFECT_DIRECT: u16 = 1;
pub const EFFECT_SOLID_COLOR: u16 = 2;
const EFFECT_SKIP: u16 = 0xFFFF;

/// LEDs per `DIRECT_FASTSET` packet.
const LEDS_PER_PACKET: usize = 9;
/// Bound for the supported-effects loop, which OpenRGB runs until the
/// device answers 0xFFFF.
const MAX_EFFECT_PAGES: usize = 64;

/// OpenRGB's static registrations of VialRGB keyboards
/// (`REGISTER_HID_DETECTOR_PU`, usage page 0xFF60, usage 0x61).
pub const KNOWN_DEVICES: [(u16, u16, &str); 2] = [
    (0x2E8A, 0x0011, "Raspberry Pi 500+"),
    (0x20A0, 0x422D, "YMDK 84"),
];

/// `[0, command, subcommand, data...]`, 33 bytes.
pub fn request(command: u8, subcommand: u8, data: &[u8]) -> [u8; MSG_LEN + 1] {
    let mut packet = [0u8; MSG_LEN + 1];
    packet[1] = command;
    packet[2] = subcommand;
    packet[3..3 + data.len()].copy_from_slice(data);
    packet
}

/// Sends a request and reads one reply; `Ok(None)` when nothing arrived
/// within the timeout (OpenRGB then goes on with its request bytes still
/// in the buffer, which reads as zeros for every field it uses).
fn send<T: RawHid>(
    io: &mut T,
    command: u8,
    subcommand: u8,
    data: &[u8],
) -> Result<Option<[u8; MSG_LEN]>, String> {
    drain(io);
    io.write(&request(command, subcommand, data))
        .map_err(|err| format!("cannot write command 0x{command:02x}: {err}"))?;

    let mut reply = [0u8; MSG_LEN];
    let read = io
        .read_timeout(&mut reply, READ_TIMEOUT)
        .map_err(|err| format!("cannot read reply to command 0x{command:02x}: {err}"))?;

    Ok((read > 0).then_some(reply))
}

/// [`send`] for requests whose answer detection needs.
fn exchange<T: RawHid>(
    io: &mut T,
    command: u8,
    subcommand: u8,
    data: &[u8],
) -> Result<[u8; MSG_LEN], String> {
    send(io, command, subcommand, data)?
        .ok_or_else(|| format!("no reply to command 0x{command:02x}"))
}

/// One LED of `VIALRGB_GET_LED_INFO` (`qmk_rgb_matrix_led_info`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LedInfo {
    pub x: u8,
    pub y: u8,
    pub flags: u8,
    pub row: u8,
    pub col: u8,
}

pub fn parse_led_info(reply: &[u8; MSG_LEN]) -> LedInfo {
    LedInfo {
        x: reply[2],
        y: reply[3],
        flags: reply[4],
        row: reply[5],
        col: reply[6],
    }
}

/// The keycode OpenRGB reads from a `DYNAMIC_KEYMAP_GET_KEYCODE` reply
/// `[0x04, layer, row, col, hi, lo, ...]`: it copies two bytes from offset
/// 5 into a little-endian `unsigned short`, so it gets `lo | next << 8`
/// (for basic keycodes, whose high byte is 0, that is the keycode).
pub fn parse_keycode(reply: &[u8; MSG_LEN]) -> u16 {
    u16::from_le_bytes([reply[5], reply[6]])
}

/// One `VIALRGB_GET_SUPPORTED` page: up to 15 effect ids, `None` at the
/// 0xFFFF end marker.
pub fn parse_supported_page(reply: &[u8; MSG_LEN]) -> (Vec<u16>, bool) {
    let mut effects = Vec::new();

    for index in 0..15 {
        let effect = u16::from_le_bytes([reply[2 + index * 2], reply[3 + index * 2]]);

        if effect == EFFECT_SKIP {
            return (effects, true);
        }

        effects.push(effect);
    }

    (effects, false)
}

/// `VIALRGB_SET_MODE` data: `[mode lo, mode hi, speed, hue, sat, val]`.
pub fn set_mode_data(mode: u16, speed: u8, hue: u8, saturation: u8, value: u8) -> [u8; 6] {
    let mode = mode.to_le_bytes();
    [mode[0], mode[1], speed, hue, saturation, value]
}

/// `DIRECT_FASTSET` data packets: `[start lo, start hi, count, (H, S, V) x 9]`.
pub fn fastset_data(colors: &[Rgb]) -> Vec<[u8; 30]> {
    colors
        .chunks(LEDS_PER_PACKET)
        .enumerate()
        .map(|(chunk_index, chunk)| {
            let start = ((chunk_index * LEDS_PER_PACKET) as u16).to_le_bytes();
            let mut data = [0u8; 30];
            data[0] = start[0];
            data[1] = start[1];
            data[2] = chunk.len() as u8;

            for (led, &color) in chunk.iter().enumerate() {
                let hsv = hsv::rgb_to_hsv(color);
                data[3 + led * 3] = hsv::hue_to_byte_256(hsv);
                data[4 + led * 3] = hsv.saturation;
                data[5 + led * 3] = hsv.value;
            }

            data
        })
        .collect()
}

/// What detection learnt about a VialRGB keyboard.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Probed {
    pub via_protocol: u16,
    pub vial_protocol: u32,
    pub vialrgb_protocol: u16,
    pub maximum_brightness: u8,
    pub effects: Vec<u16>,
    pub led_names: Vec<String>,
}

impl Probed {
    pub fn has_effect(&self, effect: u16) -> bool {
        self.effects.contains(&effect)
    }
}

/// Detection, read-only, OpenRGB's constructor sequence: VIA protocol
/// version (>= 9), Vial keyboard id (Vial protocol >= 4 and the VialRGB
/// flag), VialRGB info, supported effects, LED count, then LED info and
/// the layer-0 keycode of every LED. `Ok(None)` = not a VialRGB keyboard.
pub fn probe<T: RawHid>(io: &mut T) -> Result<Option<Probed>, String> {
    let reply = exchange(io, CMD_GET_PROTOCOL_VERSION, 0, &[])?;
    // SendCheckCommand: bytes from offset 2 into an unsigned short
    let via_protocol = u16::from_le_bytes([reply[2], reply[3]]);

    if via_protocol < 9 {
        return Ok(None);
    }

    // SendCommand: bytes from offset 0
    let reply = exchange(io, CMD_VIAL_COMMAND, VIAL_GET_KEYBOARD_ID, &[])?;
    let vial_protocol = u32::from_le_bytes([reply[0], reply[1], reply[2], reply[3]]);
    let vialrgb_flag = reply[12];

    if vial_protocol < 4 || vialrgb_flag & 1 == 0 {
        return Ok(None);
    }

    let reply = exchange(io, CMD_LIGHTING_GET_VALUE, VIALRGB_GET_INFO, &[])?;
    let vialrgb_protocol = u16::from_le_bytes([reply[2], reply[3]]);
    let maximum_brightness = reply[4];

    let mut effects = vec![0u16];
    let mut max_effect = 0u16;

    for _ in 0..MAX_EFFECT_PAGES {
        let reply = exchange(
            io,
            CMD_LIGHTING_GET_VALUE,
            VIALRGB_GET_SUPPORTED,
            &max_effect.to_le_bytes(),
        )?;
        let (page, done) = parse_supported_page(&reply);

        if let Some(&last) = page.last() {
            max_effect = last;
        }

        effects.extend(page);

        if done || max_effect == EFFECT_SKIP {
            break;
        }
    }

    let reply = exchange(io, CMD_LIGHTING_GET_VALUE, VIALRGB_GET_NUMBER_LEDS, &[])?;
    let led_count = u16::from_le_bytes([reply[2], reply[3]]);
    let mut led_names = Vec::with_capacity(usize::from(led_count));

    for led in 0..led_count {
        let reply = exchange(
            io,
            CMD_LIGHTING_GET_VALUE,
            VIALRGB_GET_LED_INFO,
            &led.to_le_bytes(),
        )?;
        let info = parse_led_info(&reply);
        let reply = exchange(
            io,
            CMD_VIA_DYNAMIC_KEYMAP_GET_KEYCODE,
            0,
            &[info.row, info.col],
        )?;
        led_names.push(keycodes::key_name_or_empty(parse_keycode(&reply)).to_string());
    }

    Ok(Some(Probed {
        via_protocol,
        vial_protocol,
        vialrgb_protocol,
        maximum_brightness,
        effects,
        led_names,
    }))
}

/// Shows `colors`: the Direct effect plus `DIRECT_FASTSET` packets, else
/// the Solid Color effect with the first colour.
///
/// VialRGB's set-mode applies without writing EEPROM (Vial saves only on
/// VIA's separate save command, which bootrgb never sends).
pub fn write_colors<T: RawHid>(io: &mut T, probed: &Probed, colors: &[Rgb]) -> Result<(), String> {
    if probed.has_effect(EFFECT_DIRECT) {
        // OpenRGB's Direct mode has no speed and no colour: all zero
        set_mode(io, &set_mode_data(EFFECT_DIRECT, 0, 0, 0, 0))?;

        for data in fastset_data(colors) {
            send(io, CMD_LIGHTING_SET_VALUE, VIALRGB_DIRECT_FASTSET, &data)?;
        }

        return Ok(());
    }

    if probed.has_effect(EFFECT_SOLID_COLOR) {
        let hsv = hsv::rgb_to_hsv(colors.first().copied().unwrap_or(Rgb::BLACK));
        return set_mode(
            io,
            &set_mode_data(
                EFFECT_SOLID_COLOR,
                0,
                hsv::hue_to_byte_256(hsv),
                hsv.saturation,
                hsv.value,
            ),
        );
    }

    Err("the keyboard supports neither the Direct nor the Solid Color effect".to_string())
}

/// OpenRGB's `DeviceUpdateMode` for an effect that is not Direct:
/// `VIALRGB_SET_MODE` with the effect id, the speed (0 for effects without
/// one) and, for effects with a colour of their own, its HSV value (all
/// zero otherwise). VialRGB applies it without writing EEPROM.
pub fn write_mode<T: RawHid>(
    io: &mut T,
    effect: u16,
    settings: &ModeSettings,
) -> Result<(), String> {
    let (hue, saturation, value) = if settings.color_mode == ColorMode::ModeSpecific {
        let hsv = hsv::rgb_to_hsv(settings.colors.first().copied().unwrap_or(Rgb::BLACK));
        (hsv::hue_to_byte_256(hsv), hsv.saturation, hsv.value)
    } else {
        (0, 0, 0)
    };

    set_mode(
        io,
        &set_mode_data(effect, settings.speed as u8, hue, saturation, value),
    )
}

fn set_mode<T: RawHid>(io: &mut T, data: &[u8; 6]) -> Result<(), String> {
    send(io, CMD_LIGHTING_SET_VALUE, VIALRGB_SET_MODE, data).map(|_| ())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builds_requests() {
        let packet = request(CMD_LIGHTING_GET_VALUE, VIALRGB_GET_LED_INFO, &[0x34, 0x12]);
        assert_eq!(packet.len(), 33);
        assert_eq!(&packet[..6], &[0, 0x08, 0x44, 0x34, 0x12, 0]);
        assert_eq!(set_mode_data(0x0102, 3, 4, 5, 6), [2, 1, 3, 4, 5, 6]);
    }

    #[test]
    fn parses_replies() {
        let mut reply = [0u8; MSG_LEN];
        reply[..7].copy_from_slice(&[0x08, 0x44, 10, 20, 4, 3, 7]);
        assert_eq!(
            parse_led_info(&reply),
            LedInfo {
                x: 10,
                y: 20,
                flags: 4,
                row: 3,
                col: 7
            }
        );

        let mut reply = [0u8; MSG_LEN];
        reply[..6].copy_from_slice(&[0x04, 0, 3, 7, 0x00, 0x29]);
        assert_eq!(parse_keycode(&reply), 0x29);

        let mut reply = [0u8; MSG_LEN];
        reply[2..8].copy_from_slice(&[1, 0, 2, 0, 0xFF, 0xFF]);
        assert_eq!(parse_supported_page(&reply), (vec![1, 2], true));
    }

    #[test]
    fn fastset_packets_are_hsv() {
        let colors = vec![Rgb::new(0, 0, 255); 10];
        let packets = fastset_data(&colors);
        assert_eq!(packets.len(), 2);
        assert_eq!(&packets[0][..6], &[0, 0, 9, 170, 255, 255]);
        assert_eq!(&packets[1][..6], &[9, 0, 1, 170, 255, 255]);
        assert_eq!(packets[1][6], 0);
    }
}
