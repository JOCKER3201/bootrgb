// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The Nollie device table (OpenRGB `NollieDevices.cpp` and the
//! `REGISTER_HID_DETECTOR*` lines of `NollieControllerDetect.cpp`).

pub const NOLLIERGBOS_2_VID: u16 = 0x16D5;
pub const NOLLIE32_VID: u16 = 0x3061;
pub const NOLLIE8_VID: u16 = 0x16D2;
pub const NOLLIE1_VID: u16 = 0x16D2;

pub const NOLLIE32_PID: u16 = 0x4714;
pub const NOLLIE16_PID: u16 = 0x4716;
pub const NOLLIE8_PID: u16 = 0x1F01;
pub const NOLLIE1_PID: u16 = 0x1F11;
pub const NOLLIE28_12_PID: u16 = 0x1616;
pub const NOLLIE28_L1_PID: u16 = 0x1617;
pub const NOLLIE28_L2_PID: u16 = 0x1618;
pub const NOLLIE1_OS2_1_PID: u16 = 0x2A01;
pub const NOLLIE8_OS2_1_PID: u16 = 0x2A08;
pub const PRISM8_OS2_1_PID: u16 = 0x2C08;
pub const NOLLIE16_OS2_1_PID: u16 = 0x2A16;
pub const NOLLIE32_OS2_1_PID: u16 = 0x2A32;

/// LEDs per channel of the high-speed (32/16 channel) controllers.
const HS_CH_LED_NUM: usize = 256;
/// LEDs per channel of the Nollie 28 L1/L2.
const FS_CH_LED_NUM: usize = 525;

/// Zone index to hardware channel maps (OpenRGB `dflt`, `ch32`, `ch16`,
/// `n16`).
const DFLT: [u8; 32] = [
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25,
    26, 27, 28, 29, 30, 31,
];
const CH32: [u8; 32] = [
    5, 4, 3, 2, 1, 0, 15, 14, 26, 27, 28, 29, 30, 31, 8, 9, 19, 18, 17, 16, 7, 6, 25, 24, 23, 22,
    21, 20, 13, 12, 11, 10,
];
const CH16: [u8; 32] = [
    19, 18, 17, 16, 24, 25, 26, 27, 20, 21, 22, 23, 31, 30, 29, 28, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9,
    10, 11, 12, 13, 14, 15,
];
const N16: [u8; 16] = [3, 2, 1, 0, 8, 9, 10, 11, 4, 5, 6, 7, 15, 14, 13, 12];

/// One supported controller.
#[derive(Clone, Copy, Debug)]
pub struct NollieDevice {
    /// The detector name OpenRGB registers it under; also the device name.
    pub name: &'static str,
    pub vid: u16,
    pub pid: u16,
    /// USB interface of the RGB HID node (`REGISTER_HID_DETECTOR_I`); `None`
    /// matches every node of the vendor/product id.
    pub interface: Option<u8>,
    pub channels: usize,
    pub leds_per_channel: usize,
    /// Hardware channel of each zone (at least `channels` entries; only
    /// the first `channels` are used).
    pub channel_index: &'static [u8],
}

const fn device(
    name: &'static str,
    vid: u16,
    pid: u16,
    interface: Option<u8>,
    channels: usize,
    leds_per_channel: usize,
    channel_index: &'static [u8],
) -> NollieDevice {
    NollieDevice {
        name,
        vid,
        pid,
        interface,
        channels,
        leds_per_channel,
        channel_index,
    }
}

/// In OpenRGB's registration order (31 detectors collapse to these 16
/// distinct vendor/product pairs).
pub const DEVICES: [NollieDevice; 16] = [
    device(
        "Nollie 32CH",
        NOLLIE32_VID,
        NOLLIE32_PID,
        None,
        32,
        HS_CH_LED_NUM,
        &CH32,
    ),
    device(
        "Nollie 16CH",
        NOLLIE32_VID,
        NOLLIE16_PID,
        None,
        16,
        HS_CH_LED_NUM,
        &CH16,
    ),
    device("Nollie 8CH", NOLLIE8_VID, NOLLIE8_PID, None, 8, 126, &DFLT),
    device("Nollie 1CH", NOLLIE1_VID, NOLLIE1_PID, None, 1, 630, &DFLT),
    device(
        "Nollie 28 12",
        NOLLIE8_VID,
        NOLLIE28_12_PID,
        None,
        1,
        42,
        &DFLT,
    ),
    device(
        "Nollie 28 L1",
        NOLLIE8_VID,
        NOLLIE28_L1_PID,
        None,
        8,
        FS_CH_LED_NUM,
        &DFLT,
    ),
    device(
        "Nollie 28 L2",
        NOLLIE8_VID,
        NOLLIE28_L2_PID,
        None,
        8,
        FS_CH_LED_NUM,
        &DFLT,
    ),
    // Nollie OS2 firmware
    device(
        "Nollie 32_OS2",
        NOLLIERGBOS_2_VID,
        NOLLIE32_PID,
        None,
        32,
        HS_CH_LED_NUM,
        &CH32,
    ),
    device(
        "Nollie 16_OS2",
        NOLLIERGBOS_2_VID,
        NOLLIE16_PID,
        None,
        16,
        HS_CH_LED_NUM,
        &N16,
    ),
    device(
        "Nollie 8_OS2",
        NOLLIERGBOS_2_VID,
        NOLLIE8_PID,
        None,
        8,
        126,
        &DFLT,
    ),
    device(
        "Nollie 1_OS2",
        NOLLIERGBOS_2_VID,
        NOLLIE1_PID,
        None,
        1,
        630,
        &DFLT,
    ),
    // OS2_1 composite devices: the RGB HID is on interface 2 (1/8 CH) or 0
    // (16/32 CH)
    device(
        "Nollie 32_OS2_1",
        NOLLIERGBOS_2_VID,
        NOLLIE32_OS2_1_PID,
        Some(0),
        32,
        HS_CH_LED_NUM,
        &CH32,
    ),
    device(
        "Nollie 16_OS2_1",
        NOLLIERGBOS_2_VID,
        NOLLIE16_OS2_1_PID,
        Some(0),
        16,
        HS_CH_LED_NUM,
        &N16,
    ),
    device(
        "Nollie 8_OS2_1",
        NOLLIERGBOS_2_VID,
        NOLLIE8_OS2_1_PID,
        Some(2),
        8,
        126,
        &DFLT,
    ),
    device(
        "Prism8 8_OS2_1",
        NOLLIERGBOS_2_VID,
        PRISM8_OS2_1_PID,
        Some(2),
        8,
        126,
        &DFLT,
    ),
    device(
        "Nollie 1_OS2_1",
        NOLLIERGBOS_2_VID,
        NOLLIE1_OS2_1_PID,
        Some(2),
        1,
        630,
        &DFLT,
    ),
];

/// The table entry for a vendor/product id pair.
pub fn find(vid: u16, pid: u16) -> Option<&'static NollieDevice> {
    DEVICES
        .iter()
        .find(|device| device.vid == vid && device.pid == pid)
}

impl NollieDevice {
    /// OpenRGB `GetChannelName` for zone index `zone`.
    pub fn zone_name(zone: usize) -> String {
        if zone > 27 {
            format!("Channel EXT {}", zone + 1 - 28)
        } else if zone > 21 {
            format!("Channel GPU {}", zone + 1 - 22)
        } else if zone > 15 {
            format!("Channel ATX {}", zone + 1 - 16)
        } else {
            format!("Channel {}", zone + 1)
        }
    }

    /// The high-speed controllers (32 and 16 channel): 1024-byte reports
    /// per channel, no update command (the decision is on the product id
    /// alone, like in OpenRGB).
    pub fn is_high_speed(&self) -> bool {
        matches!(
            self.pid,
            NOLLIE32_PID | NOLLIE16_PID | NOLLIE32_OS2_1_PID | NOLLIE16_OS2_1_PID
        )
    }

    /// Controllers that take green before red.
    pub fn swaps_red_green(&self) -> bool {
        matches!(
            self.pid,
            NOLLIE8_PID | NOLLIE1_PID | NOLLIE8_OS2_1_PID | NOLLIE1_OS2_1_PID | PRISM8_OS2_1_PID
        )
    }

    /// Packet ids reserved per channel on the full-speed controllers.
    pub fn packet_interval(&self) -> usize {
        match self.pid {
            NOLLIE28_12_PID => 2,
            NOLLIE8_PID | NOLLIE8_OS2_1_PID | PRISM8_OS2_1_PID => 6,
            NOLLIE1_PID | NOLLIE1_OS2_1_PID => 30,
            _ => 25,
        }
    }
}
