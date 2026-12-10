// SPDX-License-Identifier: GPL-2.0-or-later
//
//! HID++ 1.0 register access to Unifying and Lightspeed receivers, ported
//! from OpenRGB `LogitechProtocolCommon` (`getWirelessDevice`,
//! `getWirelessDeviceName`, `getWirelessDeviceSerial`): which devices are
//! paired, their wireless product ids, codenames and serials.

use std::time::Duration;

use super::hidpp::{Link, DIRECT_INDEX, REPORT_SHORT, SHORT_LEN};

/// OpenRGB `LOGITECH_PROTOCOL_TIMEOUT`.
const TIMEOUT: Duration = Duration::from_millis(300);

const SET_REGISTER: u8 = 0x80;
const GET_REGISTER: u8 = 0x81;
const GET_LONG_REGISTER: u8 = 0x83;

const REGISTER_NOTIFICATIONS: u8 = 0x00;
const REGISTER_CONNECTION_STATE: u8 = 0x02;
const REGISTER_PAIRING_INFO: u8 = 0xB5;

/// Reads answering one register request (OpenRGB reads at most 8).
const NAME_READS: usize = 8;

/// One paired device.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PairedDevice {
    /// Device index (slot) on the receiver, 1..=6.
    pub index: u8,
    /// Wireless product id.
    pub wireless_pid: u16,
    /// The link is up.
    pub online: bool,
}

/// A short HID++ 1.0 register request to the receiver.
pub fn register_request(kind: u8, register: u8, params: [u8; 3]) -> [u8; SHORT_LEN] {
    [
        REPORT_SHORT,
        DIRECT_INDEX,
        kind,
        register,
        params[0],
        params[1],
        params[2],
    ]
}

fn exchange<L: Link + ?Sized>(link: &mut L, request: &[u8]) -> Option<Vec<u8>> {
    link.write_report(request).ok()?;
    let mut buffer = [0u8; 64];
    let len = link.read_report(&mut buffer, TIMEOUT).ok()?;
    (len > 0).then(|| buffer[..len].to_vec())
}

fn byte(report: &[u8], index: usize) -> u8 {
    report.get(index).copied().unwrap_or(0)
}

/// Number of paired devices (connection state register), read-only.
pub fn paired_count<L: Link + ?Sized>(link: &mut L) -> Option<u8> {
    let answer = exchange(
        link,
        &register_request(GET_REGISTER, REGISTER_CONNECTION_STATE, [0; 3]),
    )?;

    (byte(&answer, 2) == GET_REGISTER && byte(&answer, 3) == REGISTER_CONNECTION_STATE)
        .then(|| byte(&answer, 5))
}

/// OpenRGB `getWirelessDevice`: enables wireless notifications when they
/// are off (register 0x00, bit 0 of the second byte) and asks the receiver
/// to replay the connection notifications of its paired devices (register
/// 0x02 = 0x02, "fake reconnect"), then collects one notification per
/// device. Both writes change volatile receiver state only.
pub fn enumerate_paired<L: Link + ?Sized>(link: &mut L, count: u8) -> Vec<PairedDevice> {
    if count == 0 {
        return Vec::new();
    }

    let notifications = exchange(
        link,
        &register_request(GET_REGISTER, REGISTER_NOTIFICATIONS, [0; 3]),
    );

    if notifications.is_some_and(|answer| byte(&answer, 5) & 0x01 == 0) {
        let _ = exchange(
            link,
            &register_request(SET_REGISTER, REGISTER_NOTIFICATIONS, [0x00, 0x01, 0x00]),
        );
    }

    if link
        .write_report(&register_request(
            SET_REGISTER,
            REGISTER_CONNECTION_STATE,
            [0x02, 0x00, 0x00],
        ))
        .is_err()
    {
        return Vec::new();
    }

    let mut devices: Vec<PairedDevice> = Vec::new();
    let mut buffer = [0u8; 64];

    // The receiver's own answer plus one notification per device
    for _ in 0..=count {
        let Ok(len) = link.read_report(&mut buffer, TIMEOUT) else {
            break;
        };

        if len == 0 {
            break;
        }

        if let Some(device) = parse_connection_notification(&buffer[..len]) {
            if !devices.iter().any(|known| known.index == device.index) {
                devices.push(device);
            }
        }
    }

    devices
}

/// A device connection notification: `[0x10, index, 0x41, protocol,
/// flags, wpid lo, wpid hi]`. OpenRGB takes every report that is not from
/// the receiver itself; the sub id is checked here as well.
pub fn parse_connection_notification(report: &[u8]) -> Option<PairedDevice> {
    if report.len() < 7 || report[1] == DIRECT_INDEX || report[1] == 0 || report[2] != 0x41 {
        return None;
    }

    Some(PairedDevice {
        index: report[1],
        wireless_pid: u16::from_le_bytes([report[5], report[6]]),
        online: report[4] & 0x40 == 0,
    })
}

fn pairing_info<L: Link + ?Sized>(link: &mut L, sub: u8) -> Option<Vec<u8>> {
    link.write_report(&register_request(
        GET_LONG_REGISTER,
        REGISTER_PAIRING_INFO,
        [sub, 0x00, 0x00],
    ))
    .ok()?;

    let mut buffer = [0u8; 64];

    for _ in 0..NAME_READS {
        let len = link.read_report(&mut buffer, TIMEOUT).ok()?;

        if len == 0 {
            return None;
        }

        let report = &buffer[..len];

        if byte(report, 2) == GET_LONG_REGISTER
            && byte(report, 3) == REGISTER_PAIRING_INFO
            && byte(report, 4) == sub
        {
            return Some(report.to_vec());
        }
    }

    None
}

/// OpenRGB `getWirelessDeviceName`: the codename the receiver stores
/// (register 0xB5, sub 0x40 + slot - 1).
pub fn device_name<L: Link + ?Sized>(link: &mut L, index: u8) -> Option<String> {
    if index == 0 {
        return None;
    }

    parse_device_name(&pairing_info(link, 0x40 + index - 1)?)
}

pub fn parse_device_name(report: &[u8]) -> Option<String> {
    let len = usize::from(byte(report, 5));

    if len == 0 || len > 14 || report.len() < 6 + len {
        return None;
    }

    let name: String = report[6..6 + len].iter().map(|&b| b as char).collect();
    let name = name.trim_end_matches(['\0', ' ']).to_string();

    (!name.is_empty() && name.bytes().all(|b| (0x20..=0x7E).contains(&b))).then_some(name)
}

/// OpenRGB `getWirelessDeviceSerial`: the serial the receiver stores
/// (register 0xB5, sub 0x30 + slot - 1), equal to the device's unit id.
pub fn device_serial<L: Link + ?Sized>(link: &mut L, index: u8) -> Option<String> {
    if index == 0 {
        return None;
    }

    parse_device_serial(&pairing_info(link, 0x30 + index - 1)?)
}

pub fn parse_device_serial(report: &[u8]) -> Option<String> {
    if report.len() < 9 {
        return None;
    }

    let serial = format!(
        "{:02X}{:02X}{:02X}{:02X}",
        report[5], report[6], report[7], report[8]
    );

    (serial != "00000000").then_some(serial)
}

/// OpenRGB `logitech_device::connected()` for a device index behind a
/// receiver: the connection state register answers with error 0x09
/// (resource error) while the device is not connected.
pub fn slot_connected<L: Link + ?Sized>(link: &mut L, index: u8) -> bool {
    match exchange(
        link,
        &[
            REPORT_SHORT,
            index,
            GET_REGISTER,
            REGISTER_CONNECTION_STATE,
            0,
            0,
            0,
        ],
    ) {
        Some(answer) => byte(&answer, 5) != 0x09,
        None => false,
    }
}

#[cfg(test)]
mod tests {
    use super::super::hidpp::fake::FakeLink;
    use super::*;

    fn receiver(request: &[u8]) -> Vec<Vec<u8>> {
        match (request[2], request[3], request[4]) {
            (GET_REGISTER, REGISTER_NOTIFICATIONS, _) => {
                vec![vec![0x10, 0xFF, 0x81, 0x00, 0x00, 0x01, 0x00]]
            }
            (GET_REGISTER, REGISTER_CONNECTION_STATE, _) => {
                vec![vec![0x10, 0xFF, 0x81, 0x02, 0x00, 0x02, 0x00]]
            }
            (SET_REGISTER, REGISTER_CONNECTION_STATE, 0x02) => vec![
                vec![0x10, 0xFF, 0x80, 0x02, 0x00, 0x00, 0x00],
                vec![0x10, 0x01, 0x41, 0x04, 0x01, 0x7F, 0x40],
                vec![0x10, 0x02, 0x41, 0x04, 0x41, 0xB4, 0x40],
            ],
            (GET_LONG_REGISTER, REGISTER_PAIRING_INFO, 0x40) => {
                let mut report = vec![0x11, 0xFF, 0x83, 0xB5, 0x40, 4];
                report.extend_from_slice(b"G502\0\0\0\0\0\0\0\0\0\0");
                vec![report]
            }
            (GET_LONG_REGISTER, REGISTER_PAIRING_INFO, 0x30) => {
                let mut report = vec![0x11, 0xFF, 0x83, 0xB5, 0x30, 0x12, 0x34, 0xAB, 0xCD];
                report.resize(20, 0);
                vec![report]
            }
            _ => Vec::new(),
        }
    }

    #[test]
    fn enumerates_paired_devices() {
        let mut link = FakeLink::new(Box::new(receiver));

        assert_eq!(paired_count(&mut link), Some(2));
        let devices = enumerate_paired(&mut link, 2);
        assert_eq!(
            devices,
            vec![
                PairedDevice {
                    index: 1,
                    wireless_pid: 0x407F,
                    online: true
                },
                PairedDevice {
                    index: 2,
                    wireless_pid: 0x40B4,
                    online: false
                },
            ]
        );

        // Notifications were on: no write to register 0x00
        let written = link.written.lock().unwrap();
        assert!(!written
            .iter()
            .any(|report| report[2] == SET_REGISTER && report[3] == REGISTER_NOTIFICATIONS));
    }

    #[test]
    fn reads_names_and_serials() {
        let mut link = FakeLink::new(Box::new(receiver));

        assert_eq!(device_name(&mut link, 1).as_deref(), Some("G502"));
        assert_eq!(device_serial(&mut link, 1).as_deref(), Some("1234ABCD"));
        assert_eq!(device_name(&mut link, 0), None);
        assert_eq!(
            parse_device_serial(&[0x11, 0xFF, 0x83, 0xB5, 0x30, 0, 0, 0, 0]),
            None
        );
    }
}
