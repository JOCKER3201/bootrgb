// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The reports every SteelSeries family sends to show colours in its
//! Direct (or only) mode, byte for byte as OpenRGB 1.1 builds them. Report
//! buffers start with the report id, like hidapi's (0 for devices without
//! numbered reports), and have OpenRGB's lengths. The hardware effects live
//! in `effects.rs`, the mode tables in `modes.rs`.

use std::time::Duration;

use crate::device::Rgb;

use super::apex_keys::{APEX_KEY_CODES, APEX_M_NO_KEY, APEX_M_SLOTS};
use super::devices::{Family, WirelessModel};

/// One step of a colour update.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Op {
    /// An output report (`hid_write`).
    Write(Vec<u8>),
    /// A feature report (`hid_send_feature_report`).
    Feature(Vec<u8>),
    /// Reads one input report and drops it: the acknowledgement Aerox mice
    /// send in 2.4 GHz mode (`hid_read_timeout` after every write).
    ReadBack(Duration),
    /// A pause between reports.
    Sleep(Duration),
}

/// Apex protocol generation (OpenRGB `protocol_quirk`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum ApexQuirk {
    Gen1,
    Gen2,
    Gen3,
}

/// What a device remembers between colour and mode updates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Session {
    /// No update has been sent since the node was opened: send the
    /// one-time preparation OpenRGB sends from its constructor.
    pub first: bool,
    /// Apex generation, settled before the first update.
    pub apex_quirk: ApexQuirk,
    /// The brightness last sent through the family's separate brightness
    /// report, in the unit that report compares (OpenRGB's
    /// `current_brightness`); `None` until one was sent.
    pub brightness: Option<u8>,
    /// Apex: the "Onboard" mode switched the keyboard to its own lighting
    /// profile (OpenRGB's `active_mode == APEX_MODE_ONBOARD`).
    pub apex_onboard: bool,
    /// Rival 5: the "Reactive" mode left the reactive effect on.
    pub rival5_reactive: bool,
}

impl Session {
    /// The state of a node that was just opened.
    pub fn new(product_id: u16) -> Session {
        Session {
            first: true,
            apex_quirk: apex_quirk_for(product_id),
            brightness: None,
            apex_onboard: false,
            rival5_reactive: false,
        }
    }
}

/// The reports of one update and the session state once they were sent.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Update {
    pub ops: Vec<Op>,
    pub session: Session,
}

/// Read-back window of the Aerox 2.4 GHz acknowledgement
/// (`STEELSERIES_AEROX_WIRELESS_TIMEOUT`).
pub const AEROX_WIRELESS_TIMEOUT: Duration = Duration::from_millis(250);
/// Pause after every Aerox 5 report.
const AEROX5_DELAY: Duration = Duration::from_millis(2);

/// Direct-mode brightness of the mouse controllers
/// (`STEELSERIES_MOUSE_BRIGHTNESS_MAX`).
pub(super) const MOUSE_BRIGHTNESS: u8 = 0x64;
/// Direct-mode brightness of the Apex 3 (`STEELSERIES_TZ_BRIGHTNESS_MAX`).
pub(super) const APEX3_BRIGHTNESS: u8 = 0x64;
/// Direct-mode brightness of the Apex 3 TKL (`STEELSERIES_8Z_BRIGHTNESS_MAX`).
pub(super) const APEX3_TKL_BRIGHTNESS: u8 = 0x10;
/// Flag OR-ed into the command byte of Aerox reports in 2.4 GHz mode.
pub(super) const AEROX_WIRELESS_FLAG: u8 = 0x40;

const APEX_PACKET_LENGTH: usize = 643;
const APEX_9_PACKET_LENGTH: usize = 513;
pub(super) const APEX_SHORT_PACKET: usize = 65;
const APEX_M_PACKET_SIZE: usize = 513;
const APEX_PACKET_ID_FIRMWARE: u8 = 0x90;
const APEX_GEN1_PACKET_ID_DIRECT: u8 = 0x3A;
const APEX_2023_PACKET_ID_DIRECT: u8 = 0x40;
const APEX_2023_PACKET_ID_DIRECT_WIRELESS: u8 = 0x61;
pub(super) const APEX_2023_PACKET_ID_INIT: u8 = 0x4B;
/// Switch to the onboard lighting, Gen1 and Gen2 keyboards
/// (`APEX_GEN1_PACKET_ID_ONBOARD`).
pub(super) const APEX_GEN1_PACKET_ID_ONBOARD: u8 = 0x3B;
/// Switch to the onboard lighting, Gen3 keyboards
/// (`APEX_2023_PACKET_ID_ONBOARD`).
pub(super) const APEX_2023_PACKET_ID_ONBOARD: u8 = 0x41;

const PID_APEX_9_TKL: u16 = 0x1634;
const PID_APEX_9_MINI: u16 = 0x1620;
const PID_APEX_PRO_TKL: u16 = 0x1614;
const PID_APEX_PRO_TKL_2023: u16 = 0x1628;
const PID_APEX_PRO_TKL_2023_WL_1: u16 = 0x1630;
const PID_APEX_PRO_TKL_2023_WL_2: u16 = 0x1632;
const PID_APEX_PRO_TKL_GEN3: u16 = 0x1642;
const PID_APEX_PRO_TKL_GEN3_WL_1: u16 = 0x1644;
const PID_APEX_PRO_TKL_GEN3_WL_2: u16 = 0x1646;

/// A zero-filled report of `len` bytes starting with `head`.
pub(super) fn report(len: usize, head: &[u8]) -> Vec<u8> {
    let mut buffer = vec![0u8; len];
    buffer[..head.len()].copy_from_slice(head);
    buffer
}

/// OpenRGB's `send_usb_msg` of the Rival, Sensei and old Apex controllers:
/// report id 0, then `size` data bytes.
pub(super) fn usb_msg(size: usize, data: &[u8]) -> Vec<u8> {
    let mut buffer = vec![0u8; size + 1];
    buffer[1..=data.len()].copy_from_slice(data);
    buffer
}

pub(super) fn put_rgb(buffer: &mut [u8], offset: usize, color: Rgb) {
    buffer[offset] = color.r;
    buffer[offset + 1] = color.g;
    buffer[offset + 2] = color.b;
}

// ---------------------------------------------------------------------------
// Apex generation
// ---------------------------------------------------------------------------

/// The generation OpenRGB's `protocol_map` gives a product id.
pub fn apex_quirk_for(product_id: u16) -> ApexQuirk {
    match product_id {
        PID_APEX_9_TKL | PID_APEX_9_MINI | PID_APEX_PRO_TKL_2023 => ApexQuirk::Gen2,
        PID_APEX_PRO_TKL_2023_WL_1
        | PID_APEX_PRO_TKL_2023_WL_2
        | PID_APEX_PRO_TKL_GEN3
        | PID_APEX_PRO_TKL_GEN3_WL_1
        | PID_APEX_PRO_TKL_GEN3_WL_2 => ApexQuirk::Gen3,
        _ => ApexQuirk::Gen1,
    }
}

/// Products whose generation OpenRGB upgrades to Gen3 from the keyboard
/// firmware version (`SendInitialization`).
pub fn apex_needs_firmware_query(product_id: u16) -> bool {
    matches!(
        product_id,
        PID_APEX_PRO_TKL | PID_APEX_9_TKL | PID_APEX_9_MINI
    )
}

/// The "get firmware version" request (`APEX_PACKET_ID_FIRMWARE`, output
/// report of 65 bytes).
pub fn apex_firmware_query() -> Vec<u8> {
    report(APEX_SHORT_PACKET, &[0x00, APEX_PACKET_ID_FIRMWARE])
}

/// Whether a firmware reply means Gen3 (firmware 1.19.7 or newer), like
/// OpenRGB's `GetVersion` + `ExtractVersion` + `sscanf("%d.%d.%d")`.
pub fn apex_firmware_is_gen3(reply: &[u8]) -> bool {
    let Some((major, minor, patch)) = parse_apex_firmware(reply) else {
        return false;
    };

    major > 1 || (major == 1 && (minor > 19 || (minor == 19 && patch >= 7)))
}

/// The keyboard version in a firmware reply: NUL bytes dropped, a leading
/// 0x90 echo dropped, at least two dots, then `%d.%d.%d`.
pub fn parse_apex_firmware(reply: &[u8]) -> Option<(i64, i64, i64)> {
    let mut text: Vec<u8> = reply.iter().copied().filter(|&byte| byte != 0).collect();

    if reply.first() == Some(&APEX_PACKET_ID_FIRMWARE) && !text.is_empty() {
        text.remove(0);
    }

    // ExtractVersion returns "" unless there are two dots
    if text.iter().filter(|&&byte| byte == b'.').count() < 2 {
        return None;
    }

    let (major, rest) = scan_c_int(&text)?;
    let rest = rest.strip_prefix(b".")?;
    let (minor, rest) = scan_c_int(rest)?;
    let rest = rest.strip_prefix(b".")?;
    let (patch, _) = scan_c_int(rest)?;
    Some((major, minor, patch))
}

/// C `%d`: optional white space, optional sign, at least one digit.
fn scan_c_int(text: &[u8]) -> Option<(i64, &[u8])> {
    let start = text
        .iter()
        .position(|byte| !matches!(byte, b' ' | b'\t' | b'\n' | 0x0B | 0x0C | b'\r'))?;
    let mut rest = &text[start..];
    let negative = match rest.first() {
        Some(b'-') => {
            rest = &rest[1..];
            true
        }
        Some(b'+') => {
            rest = &rest[1..];
            false
        }
        _ => false,
    };
    let digits = rest.iter().take_while(|byte| byte.is_ascii_digit()).count();

    if digits == 0 {
        return None;
    }

    let value = rest[..digits].iter().fold(0i64, |value, &digit| {
        value
            .saturating_mul(10)
            .saturating_add(i64::from(digit - b'0'))
    });
    Some((if negative { -value } else { value }, &rest[digits..]))
}

fn apex_direct_length(product_id: u16) -> usize {
    match product_id {
        PID_APEX_9_TKL | PID_APEX_9_MINI => APEX_9_PACKET_LENGTH,
        _ => APEX_PACKET_LENGTH,
    }
}

/// `SteelSeriesApexController::SetLEDsDirect`.
pub fn apex_direct(product_id: u16, quirk: ApexQuirk, colors: &[Rgb]) -> Vec<u8> {
    let length = apex_direct_length(product_id);
    let packet_id = if quirk == ApexQuirk::Gen1 {
        APEX_GEN1_PACKET_ID_DIRECT
    } else if matches!(
        product_id,
        PID_APEX_PRO_TKL_GEN3_WL_1
            | PID_APEX_PRO_TKL_GEN3_WL_2
            | PID_APEX_PRO_TKL_2023_WL_1
            | PID_APEX_PRO_TKL_2023_WL_2
    ) {
        APEX_2023_PACKET_ID_DIRECT_WIRELESS
    } else {
        APEX_2023_PACKET_ID_DIRECT
    };
    let keys = APEX_KEY_CODES.len().min(colors.len()).min((length - 3) / 4);

    let mut buffer = report(length, &[0x00, packet_id, keys as u8]);

    for (index, (&key, &color)) in APEX_KEY_CODES.iter().zip(colors).take(keys).enumerate() {
        buffer[index * 4 + 3] = key;
        put_rgb(&mut buffer, index * 4 + 4, color);
    }

    buffer
}

/// `SteelSeriesApexMController::EnableLEDControl`: three feature reports
/// built in one reused buffer (the third keeps byte 7 = 0xFF).
pub fn apex_m_enable() -> [Vec<u8>; 3] {
    let first = report(APEX_M_PACKET_SIZE, &[0, 0, 0, 0, 0x01, 0x00, 0x85]);
    let second = report(APEX_M_PACKET_SIZE, &[0, 0, 0, 0, 0x03, 0x01, 0x00, 0xFF]);
    let third = report(APEX_M_PACKET_SIZE, &[0, 0, 0, 0, 0x01, 0x00, 0x85, 0xFF]);
    [first, second, third]
}

/// `SteelSeriesApexMController::SetLEDsDirect`.
pub fn apex_m_direct(colors: &[Rgb]) -> Vec<u8> {
    let mut buffer = report(
        APEX_M_PACKET_SIZE,
        &[0x00, 0x00, 0x00, 0x01, 0x8E, 0x01, 0x03, 0x06, 0x16],
    );

    for (slot, &led) in APEX_M_SLOTS.iter().enumerate() {
        let color = if led == APEX_M_NO_KEY {
            Rgb::new(0xFF, 0x32, 0x00)
        } else {
            colors.get(usize::from(led)).copied().unwrap_or(Rgb::BLACK)
        };
        put_rgb(&mut buffer, slot * 3 + 9, color);
    }

    buffer
}

// ---------------------------------------------------------------------------
// Mice
// ---------------------------------------------------------------------------

/// `SteelSeriesRivalController::SetRival650Color`: four 60-byte messages.
pub fn rival650_color(zone: u8, color: Rgb) -> [Vec<u8>; 4] {
    let mut first = [0u8; 60];
    first[0x00] = 0x03;
    first[0x04] = 0x30;
    first[0x06] = 0x10;
    first[0x07] = 0x27;
    first[0x16] = 0x01;
    first[0x1E] = 0x04;
    put_rgb(&mut first, 0x1F, color);
    first[0x22] = 0xFF;
    first[0x27] = 0xFF;
    first[0x29] = 0x54;
    first[0x2C] = 0xFF;
    first[0x2D] = 0x54;
    put_rgb(&mut first, 0x2E, color);
    first[0x31] = 0x56;

    [
        usb_msg(60, &first),
        usb_msg(60, &[0x03, 0x00, 0x30, 0x00, 0x2C]),
        usb_msg(60, &[0x05, 0x00, zone, 0xFF, 0, 0, 0, 0, 0x5C]),
        usb_msg(60, &[0x1C, 0x00, 0x55, 0x00, 0x46]),
    ]
}

/// `SteelSeriesRivalController::SetRival700Color`: a 578-byte feature
/// report.
pub fn rival700_color(zone: u8, color: Rgb) -> Vec<u8> {
    let mut data = [0u8; 13];
    data[0x00] = 0x05;
    data[0x02] = zone;
    put_rgb(&mut data, 0x03, color);
    data[0x0B] = zone;
    data[0x0C] = 0x01;
    usb_msg(578, &data)
}

/// `SteelSeriesSenseiController::SetColor` (static colour of one zone).
pub fn sensei_color(zone: u8, color: Rgb) -> Vec<u8> {
    let mut data = [0u8; 0x22];
    data[0x00] = 0x5B;
    data[0x02] = zone;
    data[0x13] = 0x01;
    data[0x1B] = 0x01;
    put_rgb(&mut data, 0x1C, color);
    put_rgb(&mut data, 0x1F, color);
    usb_msg(65, &data)
}

/// One colour report of a `SteelSeriesAeroxWirelessController`, flag
/// included.
pub fn aerox_wireless_color(model: WirelessModel, wireless: bool, zone: u8, color: Rgb) -> Vec<u8> {
    let mut buffer = vec![0u8; 64];

    if model == WirelessModel::Rival3 {
        buffer[1] = 0x13;
        buffer[2] = zone;
        put_rgb(&mut buffer, 3, color);
    } else {
        buffer[1] = 0x21;
        buffer[2] = 0x01;

        if zone == 3 && model == WirelessModel::Aerox9 {
            buffer[1] = 0x26;
            buffer[3] = 0x00;
        } else {
            buffer[3] = zone;
        }

        put_rgb(&mut buffer, 4, color);
    }

    if wireless {
        buffer[1] |= AEROX_WIRELESS_FLAG;
    }

    buffer
}

/// One colour report of `SteelSeriesAerox5Controller::SetColor`.
pub fn aerox5_color(zone: u8, color: Rgb) -> Option<Vec<u8>> {
    let mut buffer = report(65, &[0x00, 0x21, 0x01]);
    let offset = match zone {
        0 => 0x03,
        1 => {
            buffer[2] = 0x02;
            0x06
        }
        2 => {
            buffer[2] = 0x04;
            0x09
        }
        3 => {
            buffer[1] = 0x26;
            0x04
        }
        _ => return None,
    };
    put_rgb(&mut buffer, offset, color);
    Some(buffer)
}

/// `SteelSeriesQCKMatController::SetColors`: the 525-byte feature report.
pub fn qck_colors(bottom: Rgb, top: Rgb) -> Vec<u8> {
    let mut buffer = vec![0u8; 525];
    buffer[0x01] = 0x0E;
    buffer[0x03] = 0x02;
    buffer[0x08] = 0xFF;
    buffer[0x09] = 0x32;
    buffer[0x0A] = 0xC8;
    buffer[0x0E] = 0x01;
    buffer[0x14] = 0xFF;
    buffer[0x15] = 0x32;
    buffer[0x16] = 0xC8;
    buffer[0x19] = 0x01;
    buffer[0x1A] = 0x01;
    buffer[0x1C] = 0x01;
    put_rgb(&mut buffer, 0x05, bottom);
    put_rgb(&mut buffer, 0x11, top);
    buffer
}

/// `SteelSeriesArctis5Controller::SetColor`: six 37-byte reports with id 6.
pub fn arctis5_color(zone: u8, color: Rgb) -> [Vec<u8>; 6] {
    const LEN: usize = 37;
    let mut colour = report(
        LEN,
        &[
            0x06, 0x8A, 0x42, 0x00, 0x20, 0x41, 0x00, 0, 0, 0, 0xFF, 0x32, 0xC8, 0xC8,
        ],
    );
    put_rgb(&mut colour, 0x07, color);

    [
        report(LEN, &[0x06, 0x81, 0x43, 0x01, 0x22]),
        report(LEN, &[0x06, 0x81, 0x43, 0x01, 0x23]),
        colour,
        report(LEN, &[0x06, 0x8A, 0x42, 0x00, 0x20, 0x41, 0x08, zone, 0x01]),
        report(LEN, &[0x06, 0x8A, 0x42, 0x00, 0x20, 0x60, zone]),
        report(LEN, &[0x06, 0x8A, 0x42, 0x00, 0x20, 0x05]),
    ]
}

/// `SteelSeriesArctisNova3Controller::SetDirect`: effect (521 bytes),
/// select and apply (64 bytes each), all with report id 6.
pub fn arctis_nova3_direct(zone: u8, color: Rgb) -> [Vec<u8>; 3] {
    let mut effect = vec![0u8; 521];
    effect[0x00] = 0x06;
    effect[0x01] = 0xAA;
    effect[0x02] = if zone == 0 { 0x01 } else { 0x00 };
    effect[0x0D] = 0x98;
    effect[0x0E] = 0x3A;
    effect[0x15] = 0x55;
    effect[0x17] = 0x96;
    effect[0x1D] = 0x01;
    effect[0x25] = 0x02;
    put_rgb(&mut effect, 0x2D, color);
    effect[0x30] = 0xFF;

    let select = report(64, &[0x06, 0xA5, if zone == 0 { 0x02 } else { 0x01 }, 0x0A]);
    let apply = report(64, &[0x06, if zone == 0 { 0x09 } else { 0xA3 }]);
    [effect, select, apply]
}

/// `SteelSeriesSiberiaController::SetColor`: four 16-byte reports with id 1
/// (`01 00 <command> <length> <payload>`).
pub fn siberia_color(color: Rgb) -> [Vec<u8>; 4] {
    let message = |payload: &[u8]| {
        let mut buffer = report(16, &[0x01, 0x00, payload[0], (payload.len() - 1) as u8]);
        buffer[4..4 + payload.len() - 1].copy_from_slice(&payload[1..]);
        buffer
    };

    [
        message(&[0x95, 0x80, 0xBF]),
        message(&[0x80, 0x52, 0x20]),
        message(&[0x83, color.r, color.g, color.b]),
        message(&[0x93, 0x03, 0x80]),
    ]
}

/// `SteelSeriesOldApexController::SetColorDetailed` with the Direct
/// "alpha" 0x08 for all five zones.
pub fn apex_old_colors(colors: &[Rgb]) -> Vec<u8> {
    let mut data = [0u8; 32];
    data[0] = 0x07;
    data[1] = 0x00;

    for (zone, &color) in colors.iter().take(5).enumerate() {
        put_rgb(&mut data, 2 + zone * 4, color);
        data[5 + zone * 4] = 0x08;
    }

    usb_msg(32, &data)
}

// ---------------------------------------------------------------------------
// The colour update
// ---------------------------------------------------------------------------

/// The reports of one colour update in Direct mode (OpenRGB's
/// `DeviceUpdateLEDs`, plus the `DeviceUpdateMode` of the families whose
/// colour path starts with the mode). `values` are the LED values of the
/// layout (one per colour), `colors` one colour per LED.
///
/// `brightness` is the Direct mode's brightness setting; `None` uses the
/// family's maximum, which is what [`crate::Device::set_colors`] sends.
/// `from_mode` is set when the update stands for choosing the Direct mode,
/// not for a colour change inside it.
pub fn plan_direct(
    family: Family,
    product_id: u16,
    values: &[u8],
    colors: &[Rgb],
    session: &Session,
    brightness: Option<u8>,
    from_mode: bool,
) -> Update {
    let mut next = *session;
    next.first = false;
    next.apex_onboard = false;
    next.rival5_reactive = false;

    let ops = match family {
        Family::Rival100
        | Family::Rival300
        | Family::Rival600
        | Family::Rival650
        | Family::Rival700 => rival_colors(family, values, colors, RIVAL_EFFECT_DIRECT),
        Family::Sensei => {
            let mut ops = Vec::new();

            for (value, color) in values.iter().copied().zip(colors.iter().copied()) {
                ops.push(Op::Write(sensei_color(value, color)));
            }

            ops
        }
        Family::Rival3 => rival3_colors(
            values,
            colors,
            brightness.unwrap_or(MOUSE_BRIGHTNESS),
            RIVAL3_EFFECT_DIRECT,
        ),
        Family::Aerox3 => {
            let wanted = brightness.unwrap_or(MOUSE_BRIGHTNESS);
            let mut ops = Vec::new();

            for (index, (&value, &color)) in values.iter().zip(colors).enumerate() {
                let mut buffer = report(65, &[0x00, 0x21, 1 << (value & 0x07)]);
                put_rgb(&mut buffer, 3 + usize::from(value) * 3, color);
                ops.push(Op::Write(buffer));

                if index == 0 && next.brightness != Some(wanted) {
                    ops.push(Op::Write(report(65, &[0x00, 0x23, wanted])));
                    next.brightness = Some(wanted);
                }
            }

            ops
        }
        Family::Aerox5 => {
            let wanted = brightness.unwrap_or(MOUSE_BRIGHTNESS);
            let mut ops = Vec::new();

            for (index, (&value, &color)) in values.iter().zip(colors).enumerate() {
                let Some(buffer) = aerox5_color(value, color) else {
                    continue;
                };
                ops.push(Op::Write(buffer));
                ops.push(Op::Sleep(AEROX5_DELAY));

                if index == 0 && next.brightness != Some(wanted) {
                    ops.push(Op::Write(report(65, &[0x00, 0x23, wanted])));
                    ops.push(Op::Sleep(AEROX5_DELAY));
                    next.brightness = Some(wanted);
                }
            }

            ops
        }
        Family::AeroxWireless { model, wireless } => {
            // Only 10 steps of brightness
            let wanted = brightness.unwrap_or(MOUSE_BRIGHTNESS) / 10;
            let mut ops = Vec::new();

            for (index, (&value, &color)) in values.iter().zip(colors).enumerate() {
                aerox_wireless_push(
                    &mut ops,
                    aerox_wireless_color(model, wireless, value, color),
                    wireless,
                );

                if index == 0 && next.brightness != Some(wanted) {
                    aerox_wireless_push(&mut ops, report(64, &[0x00, 0x23, wanted]), wireless);
                    next.brightness = Some(wanted);
                }
            }

            ops
        }
        Family::Rival5 => {
            let wanted = brightness.unwrap_or(MOUSE_BRIGHTNESS);
            let mut ops = Vec::new();

            // Leaving the reactive effect: it is persistent in the mouse
            if session.first || session.rival5_reactive || from_mode {
                ops.push(Op::Feature(report(64, &[0x00, 0x26])));
            }

            if session.brightness != Some(wanted) {
                ops.push(Op::Feature(report(
                    64,
                    &[0x00, 0x23, rival5_brightness_step(wanted)],
                )));
                next.brightness = Some(wanted);
            }

            let mut buffer = report(64, &[0x00, 0x21, 0xFF, 0x03]);

            for (index, &color) in colors.iter().take(10).enumerate() {
                put_rgb(&mut buffer, 4 + index * 3, color);
            }

            ops.push(Op::Feature(buffer));
            ops
        }
        Family::Siberia => match colors.first() {
            Some(&color) => siberia_color(color).into_iter().map(Op::Write).collect(),
            None => Vec::new(),
        },
        Family::Arctis5 => {
            let mut ops = Vec::new();

            for (&value, &color) in values.iter().zip(colors) {
                ops.extend(arctis5_color(value, color).into_iter().map(Op::Write));
            }

            ops
        }
        Family::ArctisNova3 => {
            let mut ops = Vec::new();

            for (&value, &color) in values.iter().zip(colors) {
                ops.extend(arctis_nova3_direct(value, color).into_iter().map(Op::Write));
            }

            ops
        }
        Family::QckMat => match *colors {
            [bottom, top, ..] => vec![
                Op::Feature(qck_colors(bottom, top)),
                Op::Write(report(65, &[0x00, 0x0D])),
            ],
            _ => Vec::new(),
        },
        Family::Apex3 => {
            let mut ops = vec![Op::Write(report(
                33,
                &[0x00, 0x0A, 0x00, brightness.unwrap_or(APEX3_BRIGHTNESS)],
            ))];
            let mut buffer = report(33, &[0x00, 0x0B]);

            for (index, &color) in colors.iter().take(10).enumerate() {
                put_rgb(&mut buffer, 3 + index * 3, color);
            }

            ops.push(Op::Write(buffer));
            ops
        }
        Family::Apex3Tkl => {
            let wanted = brightness.unwrap_or(APEX3_TKL_BRIGHTNESS);
            let mut buffer = report(65, &[0x00, 0x21, 0xFF]);

            for (index, &color) in colors.iter().take(8).enumerate() {
                put_rgb(&mut buffer, 3 + index * 3, color);
            }

            let mut ops = vec![Op::Write(buffer)];
            apex3_tkl_brightness(&mut ops, &mut next, wanted);
            ops
        }
        Family::Apex => {
            let mut ops = Vec::new();

            if apex_needs_init(session) {
                ops.push(Op::Feature(apex_init()));
            }

            ops.push(Op::Feature(apex_direct(
                product_id,
                session.apex_quirk,
                colors,
            )));
            ops
        }
        Family::ApexM => {
            let mut ops = Vec::new();

            if session.first {
                ops.extend(apex_m_enable().into_iter().map(Op::Feature));
            }

            ops.push(Op::Feature(apex_m_direct(colors)));
            ops
        }
        Family::ApexOld => vec![Op::Write(apex_old_colors(colors))],
    };

    Update { ops, session: next }
}

/// The Apex 3 TKL's brightness report, sent when the brightness differs
/// from the last one (`SetColor`: `current_brightness != brightness`).
pub(super) fn apex3_tkl_brightness(ops: &mut Vec<Op>, next: &mut Session, wanted: u8) {
    if next.brightness != Some(wanted) {
        ops.push(Op::Write(report(65, &[0x00, 0x23, wanted])));
        next.brightness = Some(wanted);
    }
}

/// Whether an Apex colour update starts with the Gen3 init report: after
/// the node was opened, and when the keyboard comes back from the onboard
/// lighting (`SendInitialization`, which also runs in the constructor).
pub(super) fn apex_needs_init(session: &Session) -> bool {
    (session.first || session.apex_onboard) && session.apex_quirk >= ApexQuirk::Gen3
}

/// The Gen3 initialisation feature report (`APEX_2023_PACKET_ID_INIT`).
pub(super) fn apex_init() -> Vec<u8> {
    report(APEX_SHORT_PACKET, &[0x00, APEX_2023_PACKET_ID_INIT])
}

/// `SteelSeriesRivalController::SetLightEffectAll` value of the Direct
/// mode (`STEELSERIES_RIVAL_EFFECT_DIRECT`).
pub(super) const RIVAL_EFFECT_DIRECT: u8 = 0x01;

/// The Rival 3 effect byte of the Direct mode (`value - speed` with
/// `STEELSERIES_MOUSE_EFFECT_DIRECT`).
pub(super) const RIVAL3_EFFECT_DIRECT: u8 = 0x04;

/// `SteelSeriesRivalController`: `SetLightEffectAll(effect)` followed by one
/// colour report per LED. Only the Rival 100 and 300 act on the effect; for
/// the Rival 600 and 700 OpenRGB's `SetLightEffectAll` does nothing, and
/// for the Rival 650 it would send command 0x00 eight times, which is left
/// out.
pub(super) fn rival_colors(family: Family, values: &[u8], colors: &[Rgb], effect: u8) -> Vec<Op> {
    let mut ops = Vec::new();

    match family {
        Family::Rival100 => ops.push(Op::Write(usb_msg(9, &[0x07, 0x00, effect]))),
        Family::Rival300 => {
            for zone in 0..2u8 {
                ops.push(Op::Write(usb_msg(9, &[0x07, zone + 1, effect])));
            }
        }
        _ => {}
    }

    for (&value, &color) in values.iter().zip(colors) {
        match family {
            Family::Rival100 => ops.push(Op::Write(usb_msg(
                9,
                &[0x05, 0x00, color.r, color.g, color.b],
            ))),
            Family::Rival300 => ops.push(Op::Write(usb_msg(
                9,
                &[0x08, value + 1, color.r, color.g, color.b],
            ))),
            Family::Rival600 => ops.push(Op::Write(vec![
                0x1C,
                0x27,
                0x00,
                1 << (value & 0x07),
                color.r,
                color.g,
                color.b,
            ])),
            Family::Rival650 => ops.extend(rival650_color(value, color).into_iter().map(Op::Write)),
            _ => ops.push(Op::Feature(rival700_color(value, color))),
        }
    }

    ops
}

/// `SteelSeriesRival3Controller`: one colour report per LED with
/// `brightness`, then `SetLightEffectAll(effect)` (OpenRGB's
/// `DeviceUpdateLEDs`, which ends in `DeviceUpdateMode`).
pub(super) fn rival3_colors(values: &[u8], colors: &[Rgb], brightness: u8, effect: u8) -> Vec<Op> {
    let mut ops: Vec<Op> = values
        .iter()
        .zip(colors)
        .map(|(&value, &color)| {
            Op::Write(vec![
                0x00, 0x05, 0x00, value, color.r, color.g, color.b, brightness,
            ])
        })
        .collect();
    ops.push(Op::Write(rival3_effect(effect)));
    ops
}

/// `SteelSeriesRival3Controller::SetLightEffectAll`.
pub(super) fn rival3_effect(effect: u8) -> Vec<u8> {
    vec![0x00, 0x06, 0x00, effect]
}

/// Pushes an Aerox wireless report, followed by the acknowledgement read in
/// 2.4 GHz mode (`WriteBuffer`: the flag is already part of `buffer`).
pub(super) fn aerox_wireless_push(ops: &mut Vec<Op>, mut buffer: Vec<u8>, wireless: bool) {
    if wireless {
        buffer[1] |= AEROX_WIRELESS_FLAG;
    }

    ops.push(Op::Write(buffer));

    if wireless {
        ops.push(Op::ReadBack(AEROX_WIRELESS_TIMEOUT));
    }
}

/// `SteelSeriesRival5Controller::SetBrightness`: the byte the mouse is
/// given for a 0 to 100 brightness.
pub(super) fn rival5_brightness_step(brightness: u8) -> u8 {
    match brightness {
        88.. => 0x64,
        63..=87 => 0x32,
        38..=62 => 0x19,
        13..=37 => 0x0C,
        _ => 0x00,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RED: Rgb = Rgb::new(0x11, 0x22, 0x33);

    fn first(quirk: ApexQuirk) -> Session {
        Session {
            apex_quirk: quirk,
            ..Session::new(0)
        }
    }

    /// A node that already sent its colours and brightness.
    fn later() -> Session {
        Session {
            first: false,
            apex_quirk: ApexQuirk::Gen1,
            brightness: Some(0x64),
            apex_onboard: false,
            rival5_reactive: false,
        }
    }

    fn plan(
        family: Family,
        product_id: u16,
        values: &[u8],
        colors: &[Rgb],
        session: &Session,
    ) -> Vec<Op> {
        plan_direct(family, product_id, values, colors, session, None, false).ops
    }

    fn bytes(op: &Op) -> &[u8] {
        match op {
            Op::Write(bytes) | Op::Feature(bytes) => bytes,
            other => panic!("not a report: {other:?}"),
        }
    }

    #[test]
    fn rival_family_reports() {
        let ops = plan(
            Family::Rival100,
            0x1702,
            &[0],
            &[RED],
            &first(ApexQuirk::Gen1),
        );
        assert_eq!(
            ops,
            vec![
                Op::Write(vec![0, 0x07, 0x00, 0x01, 0, 0, 0, 0, 0, 0]),
                Op::Write(vec![0, 0x05, 0x00, 0x11, 0x22, 0x33, 0, 0, 0, 0]),
            ]
        );

        let ops = plan(
            Family::Rival300,
            0x1710,
            &[0, 1],
            &[RED, Rgb::WHITE],
            &later(),
        );
        assert_eq!(ops.len(), 4);
        assert_eq!(bytes(&ops[1])[..4], [0, 0x07, 0x02, 0x01]);
        assert_eq!(bytes(&ops[3])[..6], [0, 0x08, 0x02, 0xFF, 0xFF, 0xFF]);

        let ops = plan(Family::Rival600, 0x1724, &[0x07], &[RED], &later());
        assert_eq!(
            ops,
            vec![Op::Write(vec![0x1C, 0x27, 0x00, 0x80, 0x11, 0x22, 0x33])]
        );

        let ops = plan(Family::Rival650, 0x172B, &[0x11], &[RED], &later());
        assert_eq!(ops.len(), 4);
        let first_report = bytes(&ops[0]);
        assert_eq!(first_report.len(), 61);
        assert_eq!(first_report[1], 0x03);
        assert_eq!(first_report[0x20..0x23], [0x11, 0x22, 0x33]);
        assert_eq!(first_report[0x2F..0x32], [0x11, 0x22, 0x33]);
        assert_eq!(
            bytes(&ops[2])[..10],
            [0, 0x05, 0, 0x11, 0xFF, 0, 0, 0, 0, 0x5C]
        );
        assert_eq!(bytes(&ops[3])[..6], [0, 0x1C, 0, 0x55, 0, 0x46]);

        let ops = plan(Family::Rival700, 0x1700, &[1], &[RED], &later());
        let feature = bytes(&ops[0]);
        assert!(matches!(ops[0], Op::Feature(_)));
        assert_eq!(feature.len(), 579);
        assert_eq!(feature[..7], [0, 0x05, 0, 1, 0x11, 0x22, 0x33]);
        assert_eq!(feature[12..14], [1, 1]);
    }

    #[test]
    fn sensei_and_rival3_reports() {
        let ops = plan(Family::Sensei, 0x1832, &[0, 1], &[RED, RED], &later());
        let report = bytes(&ops[1]);
        assert_eq!(report.len(), 66);
        assert_eq!(report[..4], [0, 0x5B, 0, 1]);
        assert_eq!(report[0x14], 0x01);
        assert_eq!(report[0x1C], 0x01);
        assert_eq!(report[0x1D..0x23], [0x11, 0x22, 0x33, 0x11, 0x22, 0x33]);

        let ops = plan(Family::Rival3, 0x184C, &[1, 2, 3, 4], &[RED; 4], &later());
        assert_eq!(ops.len(), 5);
        assert_eq!(bytes(&ops[3]), [0, 0x05, 0, 4, 0x11, 0x22, 0x33, 0x64]);
        assert_eq!(bytes(&ops[4]), [0, 0x06, 0, 0x04]);
    }

    #[test]
    fn aerox_reports() {
        let ops = plan(
            Family::Aerox3,
            0x1836,
            &[0, 1, 2],
            &[RED; 3],
            &first(ApexQuirk::Gen1),
        );
        assert_eq!(ops.len(), 4);
        assert_eq!(bytes(&ops[0])[..6], [0, 0x21, 0x01, 0x11, 0x22, 0x33]);
        assert_eq!(bytes(&ops[1])[..3], [0, 0x23, 0x64]);
        assert_eq!(bytes(&ops[3])[..3], [0, 0x21, 0x04]);
        assert_eq!(bytes(&ops[3])[9..12], [0x11, 0x22, 0x33]);
        assert_eq!(bytes(&ops[3]).len(), 65);

        let ops = plan(Family::Aerox3, 0x1836, &[0, 1, 2], &[RED; 3], &later());
        assert_eq!(ops.len(), 3);

        let ops = plan(Family::Aerox5, 0x1850, &[0, 1, 2, 3], &[RED; 4], &later());
        assert_eq!(ops.len(), 8);
        assert_eq!(bytes(&ops[2])[..3], [0, 0x21, 0x02]);
        assert_eq!(bytes(&ops[2])[6..9], [0x11, 0x22, 0x33]);
        assert_eq!(bytes(&ops[6])[..7], [0, 0x26, 0x01, 0, 0x11, 0x22, 0x33]);
        assert_eq!(ops[7], Op::Sleep(AEROX5_DELAY));

        let wireless = Family::AeroxWireless {
            model: WirelessModel::Aerox9,
            wireless: true,
        };
        let ops = plan(
            wireless,
            0x1858,
            &[0, 1, 2, 3],
            &[RED; 4],
            &first(ApexQuirk::Gen1),
        );
        assert_eq!(ops.len(), 10);
        assert_eq!(bytes(&ops[0])[..7], [0, 0x61, 0x01, 0x00, 0x11, 0x22, 0x33]);
        assert_eq!(ops[1], Op::ReadBack(AEROX_WIRELESS_TIMEOUT));
        assert_eq!(bytes(&ops[2])[..3], [0, 0x63, 0x0A]);
        assert_eq!(bytes(&ops[8])[..7], [0, 0x66, 0x01, 0x00, 0x11, 0x22, 0x33]);
        assert_eq!(bytes(&ops[8]).len(), 64);

        let wired = Family::AeroxWireless {
            model: WirelessModel::Aerox3,
            wireless: false,
        };
        let brightness_sent = Session {
            brightness: Some(0x0A),
            ..later()
        };
        let ops = plan(wired, 0x183A, &[0, 1, 2], &[RED; 3], &brightness_sent);
        assert_eq!(ops.len(), 3);
        assert_eq!(bytes(&ops[2])[..7], [0, 0x21, 0x01, 0x02, 0x11, 0x22, 0x33]);

        let rival3 = Family::AeroxWireless {
            model: WirelessModel::Rival3,
            wireless: false,
        };
        let ops = plan(rival3, 0x1830, &[1], &[RED], &first(ApexQuirk::Gen1));
        assert_eq!(bytes(&ops[0])[..6], [0, 0x13, 0x01, 0x11, 0x22, 0x33]);
        assert_eq!(bytes(&ops[1])[..3], [0, 0x23, 0x0A]);
    }

    #[test]
    fn rival5_reports() {
        let colors: Vec<Rgb> = (0..10).map(|led| Rgb::new(led, 0, 0)).collect();
        let values: Vec<u8> = (0..10).collect();
        let ops = plan(
            Family::Rival5,
            0x183C,
            &values,
            &colors,
            &first(ApexQuirk::Gen1),
        );
        assert_eq!(ops.len(), 3);
        assert_eq!(bytes(&ops[0])[..3], [0, 0x26, 0]);
        assert_eq!(bytes(&ops[1])[..3], [0, 0x23, 0x64]);
        let direct = bytes(&ops[2]);
        assert_eq!(direct.len(), 64);
        assert_eq!(direct[..4], [0, 0x21, 0xFF, 0x03]);
        assert_eq!(direct[4 + 9 * 3], 9);
        assert!(ops.iter().all(|op| matches!(op, Op::Feature(_))));

        assert_eq!(
            plan(Family::Rival5, 0x183C, &values, &colors, &later()).len(),
            1
        );
    }

    #[test]
    fn headset_and_mat_reports() {
        let ops = plan(Family::Siberia, 0x1229, &[0], &[RED], &later());
        assert_eq!(ops.len(), 4);
        assert_eq!(bytes(&ops[0])[..6], [0x01, 0x00, 0x95, 0x02, 0x80, 0xBF]);
        assert_eq!(
            bytes(&ops[2])[..7],
            [0x01, 0x00, 0x83, 0x03, 0x11, 0x22, 0x33]
        );
        assert_eq!(bytes(&ops[3]).len(), 16);

        let ops = plan(Family::Arctis5, 0x1250, &[0, 1], &[RED, RED], &later());
        assert_eq!(ops.len(), 12);
        assert_eq!(
            bytes(&ops[8])[..14],
            [0x06, 0x8A, 0x42, 0x00, 0x20, 0x41, 0x00, 0x11, 0x22, 0x33, 0xFF, 0x32, 0xC8, 0xC8]
        );
        assert_eq!(
            bytes(&ops[9])[..9],
            [0x06, 0x8A, 0x42, 0, 0x20, 0x41, 0x08, 1, 1]
        );
        assert_eq!(bytes(&ops[10])[..7], [0x06, 0x8A, 0x42, 0, 0x20, 0x60, 1]);
        assert_eq!(bytes(&ops[11]).len(), 37);

        let ops = plan(Family::ArctisNova3, 0x12EC, &[0, 1], &[RED, RED], &later());
        assert_eq!(ops.len(), 6);
        let effect = bytes(&ops[0]);
        assert_eq!(effect.len(), 521);
        assert_eq!(effect[..3], [0x06, 0xAA, 0x01]);
        assert_eq!(effect[0x2D..0x31], [0x11, 0x22, 0x33, 0xFF]);
        assert_eq!(bytes(&ops[1])[..4], [0x06, 0xA5, 0x02, 0x0A]);
        assert_eq!(bytes(&ops[2])[..2], [0x06, 0x09]);
        assert_eq!(bytes(&ops[3])[2], 0x00);
        assert_eq!(bytes(&ops[4])[..4], [0x06, 0xA5, 0x01, 0x0A]);
        assert_eq!(bytes(&ops[5])[..2], [0x06, 0xA3]);

        let ops = plan(
            Family::QckMat,
            0x150D,
            &[0, 1],
            &[RED, Rgb::WHITE],
            &later(),
        );
        assert_eq!(ops.len(), 2);
        let feature = bytes(&ops[0]);
        assert_eq!(feature.len(), 525);
        assert_eq!(
            feature[..0x0B],
            [0, 0x0E, 0, 0x02, 0, 0x11, 0x22, 0x33, 0xFF, 0x32, 0xC8]
        );
        assert_eq!(feature[0x11..0x17], [0xFF, 0xFF, 0xFF, 0xFF, 0x32, 0xC8]);
        assert_eq!(bytes(&ops[1])[..2], [0, 0x0D]);
        assert_eq!(bytes(&ops[1]).len(), 65);
    }

    #[test]
    fn apex3_reports() {
        let colors: Vec<Rgb> = (1..=10).map(|led| Rgb::new(led, led, led)).collect();
        let ops = plan(Family::Apex3, 0x161A, &[0; 10], &colors, &later());
        assert_eq!(bytes(&ops[0])[..4], [0, 0x0A, 0, 0x64]);
        assert_eq!(bytes(&ops[1])[..4], [0, 0x0B, 0, 1]);
        assert_eq!(bytes(&ops[1])[30..33], [10, 10, 10]);
        assert_eq!(bytes(&ops[1]).len(), 33);

        let ops = plan(
            Family::Apex3Tkl,
            0x1622,
            &[0; 8],
            &colors[..8],
            &first(ApexQuirk::Gen1),
        );
        assert_eq!(bytes(&ops[0])[..6], [0, 0x21, 0xFF, 1, 1, 1]);
        assert_eq!(bytes(&ops[1])[..3], [0, 0x23, 0x10]);
    }

    #[test]
    fn apex_direct_reports() {
        let colors = vec![RED; 112];
        let ops = plan(
            Family::Apex,
            0x1612,
            &[0; 112],
            &colors,
            &first(ApexQuirk::Gen1),
        );
        assert_eq!(ops.len(), 1);
        let direct = bytes(&ops[0]);
        assert_eq!(direct.len(), 643);
        assert_eq!(direct[..7], [0, 0x3A, 112, 0x04, 0x11, 0x22, 0x33]);
        assert_eq!(direct[3 + 111 * 4], 0xFB);
        assert_eq!(direct[3 + 112 * 4], 0);

        let ops = plan(
            Family::Apex,
            0x1644,
            &[0; 112],
            &colors,
            &first(ApexQuirk::Gen3),
        );
        assert_eq!(ops.len(), 2);
        assert_eq!(bytes(&ops[0])[..2], [0, 0x4B]);
        assert_eq!(bytes(&ops[0]).len(), 65);
        assert_eq!(bytes(&ops[1])[1], 0x61);

        let direct = apex_direct(0x1634, ApexQuirk::Gen2, &colors);
        assert_eq!(direct.len(), 513);
        assert_eq!(direct[..3], [0, 0x40, 112]);
    }

    #[test]
    fn apex_m_and_old_apex_reports() {
        let enable = apex_m_enable();
        assert_eq!(enable[0][..8], [0, 0, 0, 0, 0x01, 0, 0x85, 0]);
        assert_eq!(enable[1][..8], [0, 0, 0, 0, 0x03, 0x01, 0, 0xFF]);
        assert_eq!(enable[2][..8], [0, 0, 0, 0, 0x01, 0, 0x85, 0xFF]);

        let colors: Vec<Rgb> = (0..112).map(|led| Rgb::new(led as u8, 0, 0)).collect();
        let direct = apex_m_direct(&colors);
        assert_eq!(direct.len(), 513);
        assert_eq!(direct[..9], [0, 0, 0, 0x01, 0x8E, 0x01, 0x03, 0x06, 0x16]);
        // Slot 0 is left control (LED 79), slot 3 has no key
        assert_eq!(direct[9..12], [79, 0, 0]);
        assert_eq!(direct[18..21], [0xFF, 0x32, 0x00]);

        let ops = plan(
            Family::ApexM,
            0x0616,
            &[0; 112],
            &colors,
            &first(ApexQuirk::Gen1),
        );
        assert_eq!(ops.len(), 4);

        let colors = [RED, Rgb::WHITE, RED, RED, Rgb::new(1, 2, 3)];
        let report = apex_old_colors(&colors);
        assert_eq!(report.len(), 33);
        assert_eq!(
            report[..11],
            [0, 0x07, 0, 0x11, 0x22, 0x33, 0x08, 0xFF, 0xFF, 0xFF, 0x08]
        );
        assert_eq!(report[19..23], [1, 2, 3, 0x08]);
    }

    #[test]
    fn apex_generation_from_firmware() {
        assert_eq!(apex_quirk_for(0x1612), ApexQuirk::Gen1);
        assert_eq!(apex_quirk_for(0x1634), ApexQuirk::Gen2);
        assert_eq!(apex_quirk_for(0x1630), ApexQuirk::Gen3);
        assert!(apex_needs_firmware_query(0x1614));
        assert!(!apex_needs_firmware_query(0x1612));
        assert_eq!(apex_firmware_query()[..3], [0, 0x90, 0]);
        assert_eq!(apex_firmware_query().len(), 65);

        let mut reply = vec![0x90];
        reply.extend_from_slice(b"1.19.7");
        reply.resize(64, 0);
        assert_eq!(parse_apex_firmware(&reply), Some((1, 19, 7)));
        assert!(apex_firmware_is_gen3(&reply));

        assert!(!apex_firmware_is_gen3(b"1.19.6\0\0"));
        assert!(apex_firmware_is_gen3(b"1.20.0"));
        assert!(apex_firmware_is_gen3(b"2.0.1"));
        assert!(!apex_firmware_is_gen3(b"0.99.99"));
        assert!(!apex_firmware_is_gen3(b"1.19"));
        assert!(!apex_firmware_is_gen3(b"v1.19.7"));
        assert!(!apex_firmware_is_gen3(&[]));
        assert_eq!(parse_apex_firmware(b" 3.4.5-beta"), Some((3, 4, 5)));
    }
}
