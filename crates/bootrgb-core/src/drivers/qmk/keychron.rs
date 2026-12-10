// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Keychron QMK/ZMK keyboards with Keychron's RGB extension of the VIA
//! protocol (`KC_KEYCHRON_RGB`, 0xA8).
//!
//! Ported from OpenRGB 1.1 `QMKKeychronController/` (`QMKKeychronController`,
//! `RGBController_QMKKeychron`, `QMKKeychronControllerDetect`).
//!
//! Packets are 33 bytes (report id 0 + 32): `[0, command, data...]` or
//! `[0, command, subcommand, data...]`; a reply (32 bytes, 1 s timeout)
//! counts only when it echoes the command (and subcommand). Direct colours
//! are HSV like VialRGB.
//!
//! Not ported: `QMKKeychronController_Devices.{h,cpp}`, the per-product
//! tables that move LEDs to other rows/columns of OpenRGB's matrix view.
//! They change neither the LED order, the LED names (keycodes are read at
//! the raw positions before the tables apply) nor any packet, and bootrgb
//! has no matrix view.

use std::time::Duration;

use super::hsv;
use super::keycodes;
use super::{drain, RawHid};
use crate::device::Rgb;
use crate::mode::{ColorMode, ModeSettings};

pub const KEYCHRON_VID: u16 = 0x3434;
pub const PACKET_SIZE: usize = 32;
pub const READ_TIMEOUT: Duration = Duration::from_millis(1000);

const QMK_VIA_CMD_GET_PROTOCOL_VERSION: u8 = 0x01;
const QMK_VIA_CMD_DYNAMIC_KEYMAP_GET_KEYCODE: u8 = 0x04;
const QMK_VIA_CMD_CUSTOM_SET_VALUE: u8 = 0x07;
const QMK_VIA_RGB_MATRIX_CHANNEL: u8 = 3;
const QMK_VIA_RGB_MATRIX_BRIGHTNESS: u8 = 1;
const QMK_VIA_RGB_MATRIX_EFFECT: u8 = 2;
const QMK_VIA_RGB_MATRIX_EFFECT_SPEED: u8 = 3;
const QMK_VIA_RGB_MATRIX_COLOR: u8 = 4;

const KC_GET_PROTOCOL_VERSION: u8 = 0xA0;
const KC_GET_FIRMWARE_VERSION: u8 = 0xA1;
const KC_GET_SUPPORT_FEATURE: u8 = 0xA2;
const KC_KEYCHRON_RGB: u8 = 0xA8;
const KC_WIRELESS_DEVICE_INFO: u8 = 0xB2;
const KC_WIRELESS_FIRMWARE_VERSION: u8 = 0xB3;

const KEYCHRON_RGB_PROTOCOL_VER: u8 = 0x01;
const KEYCHRON_RGB_LED_COUNT: u8 = 0x05;
const KEYCHRON_RGB_LED_IDX: u8 = 0x06;
const KEYCHRON_RGB_PER_KEY_SET_TYPE: u8 = 0x08;
const KEYCHRON_RGB_PER_KEY_SET_COLOR: u8 = 0x0A;

const KC_FEATURE_KEYCHRON_RGB: u16 = 1 << 7;
const KEYCHRON_PER_KEY_RGB_SOLID: u8 = 0;
/// `KEYCHRON_QHE_PER_KEY_RGB_EFFECT`: the RGB matrix effect id of
/// Keychron's per-key custom effect (Q1 HE firmware; OpenRGB notes it may
/// differ on other firmware).
const PER_KEY_RGB_EFFECT: u8 = 23;

const LEDS_PER_PACKET: usize = 9;
/// Rows OpenRGB asks `KEYCHRON_RGB_LED_IDX` for.
const MATRIX_ROWS: u8 = 32;

/// `[0, command, data...]`.
pub fn request(command: u8, data: &[u8]) -> [u8; PACKET_SIZE + 1] {
    let mut packet = [0u8; PACKET_SIZE + 1];
    packet[1] = command;
    packet[2..2 + data.len()].copy_from_slice(data);
    packet
}

/// `[0, command, subcommand, data...]`.
pub fn request_sub(command: u8, subcommand: u8, data: &[u8]) -> [u8; PACKET_SIZE + 1] {
    let mut packet = [0u8; PACKET_SIZE + 1];
    packet[1] = command;
    packet[2] = subcommand;
    packet[3..3 + data.len()].copy_from_slice(data);
    packet
}

/// Sends a packet, reads one reply. `None` when nothing arrived or the
/// reply does not echo `echo` (OpenRGB's -1).
fn send<T: RawHid>(
    io: &mut T,
    packet: &[u8; PACKET_SIZE + 1],
    echo: &[u8],
) -> Result<Option<([u8; PACKET_SIZE], usize)>, String> {
    drain(io);
    io.write(packet)
        .map_err(|err| format!("cannot write command 0x{:02x}: {err}", packet[1]))?;

    let mut reply = [0u8; PACKET_SIZE];
    let read = io
        .read_timeout(&mut reply, READ_TIMEOUT)
        .map_err(|err| format!("cannot read reply to command 0x{:02x}: {err}", packet[1]))?;

    if read == 0 || !reply.starts_with(echo) {
        return Ok(None);
    }

    Ok(Some((reply, read)))
}

/// `ViaSendCommand`: the reply data from offset 1 and its length.
fn via_command<T: RawHid>(
    io: &mut T,
    command: u8,
    data: &[u8],
) -> Result<Option<([u8; PACKET_SIZE], usize)>, String> {
    send(io, &request(command, data), &[command])
}

/// `ViaSendCommandSub`: the reply data from offset 2.
fn via_command_sub<T: RawHid>(
    io: &mut T,
    command: u8,
    subcommand: u8,
    data: &[u8],
) -> Result<Option<([u8; PACKET_SIZE], usize)>, String> {
    send(
        io,
        &request_sub(command, subcommand, data),
        &[command, subcommand],
    )
}

/// A NUL-terminated string of at most 29 bytes from offset 1.
fn firmware_string(reply: &[u8; PACKET_SIZE]) -> String {
    let field = &reply[1..30];
    let len = field.iter().position(|&b| b == 0).unwrap_or(field.len());
    String::from_utf8_lossy(&field[..len]).trim().to_string()
}

/// `CmdGetSupportFeature`: two layouts, depending on whether the first
/// data byte is 0.
pub fn parse_support_feature(reply: &[u8; PACKET_SIZE]) -> u16 {
    let data = &reply[1..4];

    if data[0] == 0 {
        u16::from(data[2]) << 8 | u16::from(data[1])
    } else {
        u16::from(data[1]) << 8 | u16::from(data[0])
    }
}

/// `CmdGetLEDIndexByRow`: the LED index of each column (0xFF = none), from
/// offset 3 up to the end of the reply.
pub fn parse_row_indices(reply: &[u8; PACKET_SIZE], read: usize) -> Vec<u8> {
    let end = read.min(PACKET_SIZE);

    if end <= 3 {
        return Vec::new();
    }

    reply[3..end].to_vec()
}

/// Row and column of every LED (`None` for LEDs no row lists), first match
/// wins like in OpenRGB.
pub fn place_leds(led_count: usize, rows: &[Vec<u8>]) -> Vec<Option<(u8, u8)>> {
    let mut positions = vec![None; led_count];

    for (row, indices) in rows.iter().enumerate() {
        for (col, &index) in indices.iter().enumerate() {
            let index = usize::from(index);

            if index != 0xFF && index < led_count && positions[index].is_none() {
                positions[index] = Some((row as u8, col as u8));
            }
        }
    }

    positions
}

/// `KEYCHRON_RGB_PER_KEY_SET_COLOR` data: `[start, count, (H, S, V) x 9]`.
pub fn per_key_color_data(colors: &[Rgb]) -> Vec<[u8; PACKET_SIZE - 2]> {
    colors
        .chunks(LEDS_PER_PACKET)
        .enumerate()
        .map(|(chunk_index, chunk)| {
            let mut data = [0u8; PACKET_SIZE - 2];
            data[0] = (chunk_index * LEDS_PER_PACKET) as u8;
            data[1] = chunk.len() as u8;

            for (led, &color) in chunk.iter().enumerate() {
                let hsv = hsv::rgb_to_hsv(color);
                data[2 + led * 3] = hsv::hue_to_byte_256(hsv);
                data[3 + led * 3] = hsv.saturation;
                data[4 + led * 3] = hsv.value;
            }

            data
        })
        .collect()
}

/// What detection learnt about a Keychron keyboard.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Probed {
    pub via_protocol: u16,
    pub keychron_protocol: u8,
    pub rgb_protocol: u16,
    pub firmware: String,
    pub dongle_firmware: Option<String>,
    pub features: u16,
    pub led_names: Vec<String>,
}

/// Detection, read-only, OpenRGB's constructor sequence: wireless device
/// info, VIA protocol, Keychron protocol, firmware version(s), supported
/// features, Keychron RGB protocol; supported when the RGB feature bit is
/// set or the RGB protocol version is not 0. Then LED count, the LED index
/// table of rows 0..32 and the layer-0 keycode of every placed LED.
pub fn probe<T: RawHid>(io: &mut T) -> Result<Option<Probed>, String> {
    let wireless = via_command(io, KC_WIRELESS_DEVICE_INFO, &[])?
        .filter(|(reply, _)| reply[1] == 0x01)
        .map(|(reply, _)| {
            (
                u16::from_le_bytes([reply[2], reply[3]]),
                u16::from_le_bytes([reply[4], reply[5]]),
            )
        })
        .filter(|&(vid, pid)| vid != 0 && pid != 0);

    let via_protocol = via_command(io, QMK_VIA_CMD_GET_PROTOCOL_VERSION, &[])?
        .map_or(0, |(reply, _)| u16::from_be_bytes([reply[1], reply[2]]));
    let keychron_protocol =
        via_command(io, KC_GET_PROTOCOL_VERSION, &[])?.map_or(0, |(reply, _)| reply[1]);
    let first_firmware = via_command(io, KC_GET_FIRMWARE_VERSION, &[])?
        .map(|(reply, _)| firmware_string(&reply))
        .unwrap_or_default();

    let (firmware, dongle_firmware) = if wireless.is_some() {
        let keyboard = via_command(io, KC_WIRELESS_FIRMWARE_VERSION, &[])?
            .map(|(reply, _)| firmware_string(&reply))
            .unwrap_or_default();
        (keyboard, Some(first_firmware))
    } else {
        (first_firmware, None)
    };

    let features = via_command(io, KC_GET_SUPPORT_FEATURE, &[])?
        .map_or(0, |(reply, _)| parse_support_feature(&reply));
    let rgb_protocol = via_command_sub(io, KC_KEYCHRON_RGB, KEYCHRON_RGB_PROTOCOL_VER, &[])?
        .map_or(0, |(reply, _)| u16::from_be_bytes([reply[2], reply[3]]));

    if features & KC_FEATURE_KEYCHRON_RGB == 0 && rgb_protocol == 0 {
        return Ok(None);
    }

    let led_count = via_command_sub(io, KC_KEYCHRON_RGB, KEYCHRON_RGB_LED_COUNT, &[])?
        .map_or(0, |(reply, _)| u16::from_be_bytes([reply[2], reply[3]]));
    let led_count = usize::from(led_count);

    let mut rows = Vec::with_capacity(usize::from(MATRIX_ROWS));

    for row in 0..MATRIX_ROWS {
        let indices = via_command_sub(
            io,
            KC_KEYCHRON_RGB,
            KEYCHRON_RGB_LED_IDX,
            &[row, 0xFF, 0xFF, 0xFF],
        )?
        .map(|(reply, read)| parse_row_indices(&reply, read))
        .unwrap_or_default();
        rows.push(indices);
    }

    let mut led_names = Vec::with_capacity(led_count);

    for position in place_leds(led_count, &rows) {
        let keycode = match position {
            Some((row, col)) => {
                via_command(io, QMK_VIA_CMD_DYNAMIC_KEYMAP_GET_KEYCODE, &[0, row, col])?
                    .map_or(0, |(reply, _)| u16::from_be_bytes([reply[4], reply[5]]))
            }
            None => 0,
        };
        led_names.push(keycodes::key_name_or_empty(keycode).to_string());
    }

    Ok(Some(Probed {
        via_protocol,
        keychron_protocol,
        rgb_protocol,
        firmware,
        dongle_firmware,
        features,
        led_names,
    }))
}

/// OpenRGB's Direct mode: the per-key RGB matrix effect, per-key type
/// Solid, then the colours. Both mode writes are VIA/Keychron "set value"
/// commands that apply without saving; Keychron's separate save command
/// (`KEYCHRON_RGB_SAVE`) is never sent.
pub fn write_colors<T: RawHid>(io: &mut T, colors: &[Rgb]) -> Result<(), String> {
    via_command(
        io,
        QMK_VIA_CMD_CUSTOM_SET_VALUE,
        &[
            QMK_VIA_RGB_MATRIX_CHANNEL,
            QMK_VIA_RGB_MATRIX_EFFECT,
            PER_KEY_RGB_EFFECT,
        ],
    )?;
    via_command_sub(
        io,
        KC_KEYCHRON_RGB,
        KEYCHRON_RGB_PER_KEY_SET_TYPE,
        &[KEYCHRON_PER_KEY_RGB_SOLID],
    )?;

    for data in per_key_color_data(colors) {
        via_command_sub(io, KC_KEYCHRON_RGB, KEYCHRON_RGB_PER_KEY_SET_COLOR, &data)?;
    }

    Ok(())
}

/// OpenRGB's `SetMode` for an effect that is not Direct, four VIA "set
/// value" commands that apply without saving: the RGB matrix effect, the
/// colour (hue and saturation), the brightness and the speed. Effects with
/// a colour of their own take hue, saturation and brightness from it; the
/// others send hue 0, saturation 255 and the mode's brightness. Effects
/// that have no brightness (`has_brightness` false, only "Digital Rain")
/// send the maximum, 255: OpenRGB sends 0 there, which would leave the
/// RGB matrix dark for the colours that follow, since [`write_colors`]
/// does not write the brightness. Keychron's save command
/// (`KEYCHRON_RGB_SAVE`) is never sent.
pub fn write_mode<T: RawHid>(
    io: &mut T,
    effect: u8,
    settings: &ModeSettings,
    has_brightness: bool,
) -> Result<(), String> {
    let (hue, saturation, value) = if settings.color_mode == ColorMode::ModeSpecific {
        let hsv = hsv::rgb_to_hsv(settings.colors.first().copied().unwrap_or(Rgb::BLACK));
        (hsv::hue_to_byte_256(hsv), hsv.saturation, hsv.value)
    } else if has_brightness {
        (0, 255, settings.brightness as u8)
    } else {
        (0, 255, u8::MAX)
    };

    let set_value =
        |io: &mut T, data: &[u8]| via_command(io, QMK_VIA_CMD_CUSTOM_SET_VALUE, data).map(|_| ());

    set_value(
        io,
        &[
            QMK_VIA_RGB_MATRIX_CHANNEL,
            QMK_VIA_RGB_MATRIX_EFFECT,
            effect,
        ],
    )?;
    set_value(
        io,
        &[
            QMK_VIA_RGB_MATRIX_CHANNEL,
            QMK_VIA_RGB_MATRIX_COLOR,
            hue,
            saturation,
        ],
    )?;
    set_value(
        io,
        &[
            QMK_VIA_RGB_MATRIX_CHANNEL,
            QMK_VIA_RGB_MATRIX_BRIGHTNESS,
            value,
        ],
    )?;
    set_value(
        io,
        &[
            QMK_VIA_RGB_MATRIX_CHANNEL,
            QMK_VIA_RGB_MATRIX_EFFECT_SPEED,
            settings.speed as u8,
        ],
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builds_requests() {
        let packet = request_sub(
            KC_KEYCHRON_RGB,
            KEYCHRON_RGB_LED_IDX,
            &[2, 0xFF, 0xFF, 0xFF],
        );
        assert_eq!(packet.len(), 33);
        assert_eq!(&packet[..8], &[0, 0xA8, 0x06, 2, 0xFF, 0xFF, 0xFF, 0]);
        assert_eq!(&request(0x07, &[3, 2, 23])[..5], &[0, 7, 3, 2, 23]);
    }

    #[test]
    fn parses_features() {
        let mut reply = [0u8; PACKET_SIZE];
        reply[..4].copy_from_slice(&[0xA2, 0x00, 0x80, 0x02]);
        assert_eq!(parse_support_feature(&reply), 0x0280);
        reply[..4].copy_from_slice(&[0xA2, 0x80, 0x02, 0x00]);
        assert_eq!(parse_support_feature(&reply), 0x0280);
    }

    #[test]
    fn places_leds_by_row() {
        let mut reply = [0xFFu8; PACKET_SIZE];
        reply[..6].copy_from_slice(&[0xA8, 0x06, 0, 0, 1, 0xFF]);
        let row0 = parse_row_indices(&reply, 32);
        assert_eq!(row0.len(), 29);
        assert_eq!(&row0[..3], &[0, 1, 0xFF]);

        let rows = vec![row0, vec![0xFF, 2, 1, 9]];
        let positions = place_leds(3, &rows);
        assert_eq!(positions, vec![Some((0, 0)), Some((0, 1)), Some((1, 1))]);
        assert_eq!(place_leds(4, &rows)[3], None);
    }

    #[test]
    fn per_key_packets_are_hsv() {
        let colors = vec![Rgb::new(255, 0, 0); 11];
        let data = per_key_color_data(&colors);
        assert_eq!(data.len(), 2);
        assert_eq!(&data[0][..5], &[0, 9, 0, 255, 255]);
        assert_eq!(&data[1][..8], &[9, 2, 0, 255, 255, 0, 255, 255]);
        assert_eq!(data[1][8], 0);
    }
}
