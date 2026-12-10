// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Board tables of the MSI Mystic Light controllers, from OpenRGB release
//! 1.1 `MSIMotherboardControllerDetect.cpp`, `MSIMotherboard162Controller.cpp`,
//! `MSIMotherboard185Controller.cpp` and `MSIMotherboard761Controller.cpp`.

use super::protocol::{
    ZONE_JAF, ZONE_JARGB_1, ZONE_JARGB_2, ZONE_JARGB_3, ZONE_J_CORSAIR, ZONE_J_PIPE_1,
    ZONE_J_PIPE_2, ZONE_J_RAINBOW_1, ZONE_J_RAINBOW_2, ZONE_J_RAINBOW_3, ZONE_J_RGB_1,
    ZONE_J_RGB_2, ZONE_ON_BOARD_LED_0,
};

/// USB vendor id of the MS-xxxx boards.
pub const MSI_VID: u16 = 0x1462;
/// Vendor and product id shared by a set of newer boards ("Common").
pub const COMMON_VID: u16 = 0x0DB0;
pub const COMMON_PID: u16 = 0x0076;

/// Product ids with an enabled `REGISTER_HID_DETECTOR_PU(..., 0x1462, pid,
/// 0x0001, 0x00)`. The boards OpenRGB lists under
/// `ENABLE_UNTESTED_MYSTIC_LIGHT` (0x3EA4, 0x4459, 0x7B10, 0x7B94, 0x7B96,
/// 0x7C42, 0x7C70, 0x7C85, 0x7C88, 0x7C89, 0x7C96, 0x7C99, 0x905D) are off
/// by default there because of a past bricking risk and are left out here.
pub const MSI_PIDS: [u16; 109] = [
    0x1720, 0x7B12, 0x7B16, 0x7B17, 0x7B18, 0x7B50, 0x7B85, 0x7B92, 0x7B93, 0x7C02, 0x7C34, 0x7C35,
    0x7C36, 0x7C37, 0x7C56, 0x7C59, 0x7C60, 0x7C67, 0x7C71, 0x7C73, 0x7C75, 0x7C76, 0x7C77, 0x7C79,
    0x7C80, 0x7C81, 0x7C82, 0x7C83, 0x7C84, 0x7C86, 0x7C87, 0x7C90, 0x7C91, 0x7C92, 0x7C94, 0x7C95,
    0x7C98, 0x7D03, 0x7D04, 0x7D06, 0x7D07, 0x7D08, 0x7D09, 0x7D13, 0x7D14, 0x7D15, 0x7D17, 0x7D18,
    0x7D19, 0x7D20, 0x7D25, 0x7D27, 0x7D28, 0x7D29, 0x7D30, 0x7D31, 0x7D32, 0x7D33, 0x7D36, 0x7D37,
    0x7D38, 0x7D40, 0x7D41, 0x7D42, 0x7D43, 0x7D46, 0x7D50, 0x7D51, 0x7D52, 0x7D53, 0x7D54, 0x7D59,
    0x7D67, 0x7D69, 0x7D70, 0x7D73, 0x7D74, 0x7D75, 0x7D76, 0x7D77, 0x7D78, 0x7D86, 0x7D88, 0x7D89,
    0x7D90, 0x7D91, 0x7D93, 0x7D96, 0x7D97, 0x7D98, 0x7D99, 0x7E01, 0x7E03, 0x7E06, 0x7E07, 0x7E09,
    0x7E10, 0x7E20, 0x7E30, 0x7E32, 0x7E34, 0x7E59, 0x7E66, 0x7E70, 0x7E76, 0x7E80, 0x7E81, 0x7E86,
    0xB926,
];

/// How a 185-byte board shows per-LED colours (OpenRGB `DIRECT_MODE`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DirectMode {
    /// No direct mode: colours go through the static effect.
    Disabled,
    /// Per-LED packets (report 0x53).
    PerLed,
    /// One colour per zone packet (report 0x52 without the save flag).
    ZoneBased,
}

/// `mystic_light_162_config`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Board162 {
    pub pid: u16,
    pub onboard_leds: usize,
    pub zones: &'static [u8],
}

const ZONES_162_SET_0: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RGB_2,
    ZONE_J_RAINBOW_1,
    ZONE_J_CORSAIR,
    ZONE_ON_BOARD_LED_0,
];
const ZONES_162_SET_1: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RGB_2,
    ZONE_J_RAINBOW_1,
    ZONE_ON_BOARD_LED_0,
];
const ZONES_162_SET_2: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RGB_2,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
    ZONE_ON_BOARD_LED_0,
];
const ZONES_162_SET_3: &[u8] = &[ZONE_J_RAINBOW_1, ZONE_ON_BOARD_LED_0];

const fn board162(pid: u16, onboard_leds: usize, zones: &'static [u8]) -> Board162 {
    Board162 {
        pid,
        onboard_leds,
        zones,
    }
}

pub const BOARDS_162: [Board162; 8] = [
    // MPG Z390 GAMING EDGE AC
    board162(0x1720, 10, ZONES_162_SET_0),
    // MEG Z390 ACE
    board162(0x7B12, 10, ZONES_162_SET_0),
    // MPG Z390 GAMING PRO CARBON
    board162(0x7B17, 10, ZONES_162_SET_0),
    // MAG Z390 TOMAHAWK
    board162(0x7B18, 6, ZONES_162_SET_1),
    // MPG Z390M GAMING EDGE AC
    board162(0x7B50, 6, ZONES_162_SET_2),
    // B450 GAMING PRO CARBON
    board162(0x7B85, 7, ZONES_162_SET_0),
    // MEG X399 CREATION
    board162(0x7B92, 10, ZONES_162_SET_0),
    // MPG B460 TRIDENT AS
    board162(0xB926, 3, ZONES_162_SET_3),
];

/// The 162-byte configuration of a product id; unknown boards get 10
/// onboard LEDs and zone set 0, like OpenRGB.
pub fn board_162(pid: u16) -> Board162 {
    BOARDS_162
        .iter()
        .find(|board| board.pid == pid)
        .copied()
        .unwrap_or(board162(pid, 10, ZONES_162_SET_0))
}

/// The 112-byte controller has one fixed layout.
pub const ZONES_112: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RAINBOW_1,
    ZONE_J_CORSAIR,
    ZONE_ON_BOARD_LED_0,
];
pub const ONBOARD_LEDS_112: usize = 7;

/// `mystic_light_185_config`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Board185 {
    pub pid: u16,
    pub onboard_leds: usize,
    pub pipe1_leds: usize,
    pub pipe2_leds: usize,
    pub jrgbs: usize,
    pub zones: &'static [u8],
    pub direct: DirectMode,
    /// Minimum APROM firmware version byte, 0 = any.
    pub minimum_firmware: u8,
}

const ALL_ZONES: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RGB_2,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
    ZONE_J_CORSAIR,
    ZONE_J_PIPE_1,
    ZONE_J_PIPE_2,
    ZONE_ON_BOARD_LED_0,
];
const ZONES_SET_0: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RGB_2,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
    ZONE_ON_BOARD_LED_0,
];
const ZONES_SET_1: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
    ZONE_J_CORSAIR,
];
const ZONES_SET_2: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
    ZONE_ON_BOARD_LED_0,
];
const ZONES_SET_3: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
    ZONE_J_CORSAIR,
    ZONE_J_PIPE_1,
    ZONE_ON_BOARD_LED_0,
];
const ZONES_SET_5: &[u8] = &[ZONE_J_RGB_1, ZONE_J_RAINBOW_1];
const ZONES_SET_6: &[u8] = &[ZONE_J_RAINBOW_1];
const ZONES_SET_7: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RGB_2,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
    ZONE_J_PIPE_1,
    ZONE_ON_BOARD_LED_0,
];
const ZONES_SET_8: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
    ZONE_J_CORSAIR,
    ZONE_J_PIPE_1,
    ZONE_J_PIPE_2,
];
const ZONES_SET_9: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
    ZONE_J_CORSAIR,
    ZONE_J_PIPE_1,
];
const ZONES_SET_10: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
    ZONE_J_RAINBOW_3,
];
const ZONES_SET_11: &[u8] = &[ZONE_J_RGB_1, ZONE_J_RAINBOW_1, ZONE_J_RAINBOW_2];
const ZONES_SET_12: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
    ZONE_J_RAINBOW_3,
    ZONE_J_PIPE_1,
    ZONE_ON_BOARD_LED_0,
];
const ZONES_SET_13: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RGB_2,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
];
const ZONES_SET_14: &[u8] = &[ZONE_J_RAINBOW_1, ZONE_J_RAINBOW_2];
const ZONES_SET_15: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
    ZONE_J_RAINBOW_3,
    ZONE_J_PIPE_1,
    ZONE_J_PIPE_2,
    ZONE_ON_BOARD_LED_0,
];
const ZONES_SET_16: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
    ZONE_J_RAINBOW_3,
    ZONE_J_PIPE_1,
    ZONE_J_PIPE_2,
];
const ZONES_SET_17: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RGB_2,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
    ZONE_J_PIPE_1,
];
const ZONES_SET_18: &[u8] = &[
    ZONE_J_RGB_1,
    ZONE_J_RAINBOW_1,
    ZONE_J_RAINBOW_2,
    ZONE_J_RAINBOW_3,
    ZONE_J_PIPE_1,
];
const ZONES_SET_19: &[u8] = &[ZONE_J_RAINBOW_1, ZONE_J_RAINBOW_2, ZONE_J_RAINBOW_3];
const ZONES_SET_20: &[u8] = &[ZONE_J_RGB_1];
const ZONES_SET_21: &[u8] = ALL_ZONES;

#[allow(clippy::too_many_arguments)]
const fn board(
    pid: u16,
    onboard_leds: usize,
    pipe1_leds: usize,
    pipe2_leds: usize,
    jrgbs: usize,
    zones: &'static [u8],
    direct: DirectMode,
    minimum_firmware: u8,
) -> Board185 {
    Board185 {
        pid,
        onboard_leds,
        pipe1_leds,
        pipe2_leds,
        jrgbs,
        zones,
        direct,
        minimum_firmware,
    }
}

/// OpenRGB `board_configs` of the 185-byte controller.
pub const BOARDS_185: [Board185; 96] = [
    // MPG X570 GAMING PRO CARBON WIFI
    board(0x7B93, 6, 1, 0, 1, ZONES_SET_3, DirectMode::ZoneBased, 0),
    // MEG X570 GODLIKE
    board(0x7C34, 0, 1, 1, 1, ZONES_SET_8, DirectMode::ZoneBased, 0),
    // MEG X570 ACE
    board(0x7C35, 0, 1, 0, 1, ZONES_SET_9, DirectMode::ZoneBased, 0),
    // PRESTIGE X570 CREATION
    board(0x7C36, 6, 1, 0, 1, ZONES_SET_3, DirectMode::ZoneBased, 0),
    // MPG X570 GAMING PLUS
    board(0x7C37, 6, 0, 0, 2, ZONES_SET_0, DirectMode::ZoneBased, 0),
    // MPG B550 GAMING PLUS
    board(0x7C56, 6, 0, 0, 1, ZONES_SET_2, DirectMode::PerLed, 6),
    // CREATOR TRX40
    board(0x7C59, 0, 8, 0, 1, ZONES_SET_9, DirectMode::Disabled, 0),
    // TRX40-A PRO
    board(0x7C60, 6, 0, 0, 1, ZONES_SET_1, DirectMode::PerLed, 0),
    // MAG B365M MORTAR
    board(0x7C67, 6, 0, 0, 1, ZONES_SET_5, DirectMode::PerLed, 0),
    // MEG Z490 ACE
    board(0x7C71, 6, 6, 0, 1, ZONES_SET_3, DirectMode::PerLed, 0),
    // MPG Z490 GAMING CARBON WIFI
    board(0x7C73, 6, 4, 0, 1, ZONES_SET_3, DirectMode::PerLed, 0),
    // MPG Z490 GAMING PLUS
    board(0x7C75, 6, 0, 0, 1, ZONES_SET_2, DirectMode::PerLed, 0),
    // MPG Z490M GAMING EDGE
    board(0x7C76, 6, 0, 0, 2, ZONES_SET_0, DirectMode::Disabled, 0),
    // MEG Z490I UNIFY
    board(0x7C77, 0, 0, 0, 0, ZONES_SET_14, DirectMode::PerLed, 0),
    // MPG Z490 GAMING EDGE WIFI
    board(0x7C79, 6, 0, 0, 2, ZONES_SET_0, DirectMode::PerLed, 0),
    // MAG Z490 TOMAHAWK
    board(0x7C80, 6, 0, 0, 2, ZONES_SET_0, DirectMode::PerLed, 0),
    // MAG B450 TOMAHAWK MAX
    board(0x7C02, 6, 0, 0, 2, ZONES_SET_0, DirectMode::PerLed, 0),
    // MAG B460 TOMAHAWK
    board(0x7C81, 6, 0, 0, 2, ZONES_SET_0, DirectMode::PerLed, 0),
    // MAG B460M MORTAR WIFI
    board(0x7C82, 6, 0, 0, 1, ZONES_SET_5, DirectMode::PerLed, 0),
    // B460M PRO-VDH WIFI
    board(0x7C83, 6, 0, 0, 1, ZONES_SET_5, DirectMode::Disabled, 0),
    // MAG X570 TOMAHAWK WIFI
    board(0x7C84, 6, 0, 0, 2, ZONES_SET_0, DirectMode::ZoneBased, 0),
    // MPG B460I GAMING EDGE
    board(0x7C86, 6, 0, 0, 1, ZONES_SET_5, DirectMode::Disabled, 0),
    // B450M BAZOOKA MAX WIFI
    board(0x7C87, 6, 0, 0, 2, ZONES_SET_13, DirectMode::PerLed, 0),
    // MPG B550 GAMING CARBON WIFI
    board(0x7C90, 6, 4, 0, 1, ZONES_SET_3, DirectMode::PerLed, 0),
    // MAG B550 TOMAHAWK
    board(0x7C91, 6, 0, 0, 2, ZONES_SET_0, DirectMode::PerLed, 0),
    // MPG B550I GAMING EDGE WIFI
    board(0x7C92, 6, 0, 0, 0, ZONES_SET_6, DirectMode::PerLed, 0),
    // MAG B550M MORTAR
    board(0x7C94, 6, 0, 0, 1, ZONES_SET_11, DirectMode::PerLed, 0),
    // B550M PRO-VDH WIFI
    board(0x7C95, 6, 0, 0, 2, ZONES_SET_0, DirectMode::PerLed, 0),
    // Z490 PLUS
    board(0x7C98, 6, 0, 0, 1, ZONES_SET_5, DirectMode::PerLed, 0),
    // MPG Z590 GODLIKE
    board(0x7D03, 0, 15, 18, 1, ZONES_SET_8, DirectMode::PerLed, 0),
    // MPG Z590 GAMING FORCE
    board(0x7D06, 4, 4, 0, 1, ZONES_SET_3, DirectMode::PerLed, 0),
    // MPG Z590 GAMING EDGE WIFI
    board(0x7D07, 4, 5, 0, 2, ZONES_SET_7, DirectMode::PerLed, 0),
    // MAG Z590 TOMAHAWK
    board(0x7D08, 6, 0, 0, 2, ZONES_SET_0, DirectMode::PerLed, 0),
    // Z590-A PRO WIFI
    board(0x7D09, 6, 0, 0, 2, ZONES_SET_11, DirectMode::PerLed, 0),
    // MEG B550 UNIFY
    board(0x7D13, 6, 0, 0, 1, ZONES_SET_1, DirectMode::PerLed, 0),
    // A520M PRO
    board(0x7D14, 6, 0, 0, 1, ZONES_SET_5, DirectMode::PerLed, 0),
    // MAG B560 TOMAHAWK WIFI
    board(0x7D15, 6, 0, 0, 2, ZONES_SET_0, DirectMode::PerLed, 0),
    // MAG B560M MORTAR
    board(0x7D17, 6, 0, 0, 2, ZONES_SET_11, DirectMode::PerLed, 0),
    // MAG B560M PRO-VDH
    board(0x7D18, 6, 0, 0, 2, ZONES_SET_5, DirectMode::PerLed, 0),
    // MPG B560I GAMIING EDGE WIFI
    board(0x7D19, 6, 0, 0, 2, ZONES_SET_5, DirectMode::PerLed, 0),
    // MAG B560M PRO
    board(0x7D20, 6, 0, 0, 2, ZONES_SET_5, DirectMode::PerLed, 0),
    // PRO Z690-A WIFI DDR4
    board(0x7D25, 6, 0, 0, 2, ZONES_SET_11, DirectMode::PerLed, 0),
    // MEG Z690 ACE
    board(0x7D27, 6, 0, 0, 2, ZONES_SET_1, DirectMode::PerLed, 0),
    // MEG Z690 UNIFY-X
    board(0x7D28, 6, 0, 0, 1, ZONES_SET_1, DirectMode::PerLed, 0),
    // MEG Z690I UNIFY
    board(0x7D29, 6, 0, 0, 0, ZONES_SET_6, DirectMode::PerLed, 0),
    // MPG Z690 CARBON WIFI
    board(0x7D30, 6, 6, 0, 2, ZONES_SET_3, DirectMode::PerLed, 0),
    // MPG EDGE WIFI DDR4
    board(0x7D31, 4, 8, 0, 2, ZONES_SET_12, DirectMode::PerLed, 0),
    // MAG Z690 TOMAHAWK WIFI DDR4
    board(0x7D32, 1, 0, 0, 1, ZONES_SET_10, DirectMode::PerLed, 0),
    // PRO Z790-VC WIFI
    board(0x7D33, 6, 0, 0, 2, ZONES_SET_5, DirectMode::PerLed, 0),
    // PRO Z690-P DDR4
    board(0x7D36, 6, 0, 0, 2, ZONES_SET_5, DirectMode::PerLed, 0),
    // PRO B760M-VC WIFI (MS-7D37) - fans on JRAINBOW2
    board(0x7D37, 6, 0, 0, 2, ZONES_SET_11, DirectMode::PerLed, 0),
    // MEG Z590 UNIFY-X
    board(0x7D38, 0, 0, 0, 1, ZONES_SET_1, DirectMode::PerLed, 0),
    // MPG B760i EDGE WIFI DDR4
    board(0x7D40, 0, 0, 0, 1, ZONES_SET_5, DirectMode::PerLed, 0),
    // MAG B660M TOMAHAWK WIFI DDR4
    board(0x7D41, 6, 0, 0, 2, ZONES_SET_13, DirectMode::PerLed, 0),
    // MAG B660 MORTAR WIFI DDR4
    board(0x7D42, 6, 0, 0, 2, ZONES_SET_11, DirectMode::PerLed, 0),
    // PRO B660M-A WIFI DDR4
    board(0x7D43, 0, 0, 0, 2, ZONES_SET_11, DirectMode::PerLed, 0),
    // PRO H610M-G DDR4
    board(0x7D46, 0, 1, 1, 0, ZONES_SET_11, DirectMode::PerLed, 0),
    // MEG X570S ACE MAX
    board(0x7D50, 6, 12, 0, 1, ZONES_SET_3, DirectMode::PerLed, 0),
    // MEG X570S UNIFY-X MAX
    board(0x7D51, 6, 0, 0, 2, ZONES_SET_1, DirectMode::PerLed, 0),
    // MPG X570S CARBON EK X
    board(0x7D52, 6, 14, 0, 1, ZONES_SET_3, DirectMode::PerLed, 0),
    // MPG X570S EDGE MAX WIFI
    board(0x7D53, 6, 0, 0, 2, ZONES_SET_0, DirectMode::PerLed, 0),
    // MAG X570S TOMAHAWK MAX WIFI
    board(0x7D54, 6, 0, 0, 2, ZONES_SET_0, DirectMode::PerLed, 0),
    // PRO B660-A DDR4
    board(0x7D59, 0, 0, 0, 2, ZONES_SET_11, DirectMode::PerLed, 0),
    // PRO X670-P WIFI
    board(0x7D67, 0, 0, 0, 1, ZONES_SET_11, DirectMode::PerLed, 0),
    // MEG X670E ACE
    board(0x7D69, 9, 2, 4, 1, ZONES_SET_15, DirectMode::PerLed, 0),
    // MPG X670E Carbon WIFI
    board(0x7D70, 0, 6, 0, 1, ZONES_SET_9, DirectMode::PerLed, 0),
    // MPG B650I EDGE WIFI
    board(0x7D73, 1, 0, 0, 0, ZONES_SET_6, DirectMode::PerLed, 0),
    // MPG B650 CARBON WIFI
    board(0x7D74, 0, 6, 0, 1, ZONES_SET_18, DirectMode::PerLed, 0),
    // MAG B650 TOMAHAWK WIFI
    board(0x7D75, 0, 0, 0, 2, ZONES_SET_13, DirectMode::PerLed, 0),
    // MAG B650M MORTAR WIFI
    board(0x7D76, 0, 0, 0, 2, ZONES_SET_13, DirectMode::PerLed, 0),
    // PRO B650M-A WIFI
    board(0x7D77, 0, 0, 0, 2, ZONES_SET_13, DirectMode::PerLed, 0),
    // PRO B650-P WIFI
    board(0x7D78, 0, 0, 0, 2, ZONES_SET_13, DirectMode::PerLed, 0),
    // MEG Z790 ACE
    board(0x7D86, 0, 18, 4, 1, ZONES_SET_16, DirectMode::PerLed, 0),
    // MPG Z790-S WIFI
    board(0x7D88, 0, 0, 0, 1, ZONES_SET_20, DirectMode::PerLed, 0),
    // MPG Z790 CARBON WIFI
    board(0x7D89, 0, 6, 0, 1, ZONES_SET_18, DirectMode::PerLed, 0),
    // B760M BOMBER DDR4
    board(0x7D90, 0, 0, 0, 1, ZONES_SET_11, DirectMode::PerLed, 0),
    // MAG Z790 TOMAHAWK WIFI
    board(0x7D91, 1, 0, 0, 1, ZONES_SET_10, DirectMode::PerLed, 0),
    // Z790 GAMING PRO WIFI
    board(0x7D93, 6, 0, 0, 1, ZONES_SET_2, DirectMode::PerLed, 0),
    // MAG B760 TOMAHAWK WIFI DDR5
    board(0x7D96, 0, 0, 0, 2, ZONES_SET_13, DirectMode::PerLed, 0),
    // MAG B660 MORTAR MAX WIFI DDR4
    board(0x7D97, 6, 0, 0, 2, ZONES_SET_11, DirectMode::PerLed, 0),
    // PRO B760-P WIFI DDR4
    board(0x7D98, 0, 0, 0, 1, ZONES_SET_11, DirectMode::PerLed, 0),
    // PRO B760M-A WIFI DDR4
    board(0x7D99, 6, 0, 0, 1, ZONES_SET_11, DirectMode::PerLed, 0),
    // MAG B760M MORTAR MAX
    board(0x7E01, 0, 0, 0, 1, ZONES_SET_11, DirectMode::PerLed, 0),
    // MPG Z790I EDGE WIFI
    board(0x7E03, 6, 0, 0, 0, ZONES_SET_6, DirectMode::PerLed, 0),
    // PRO Z790-P WIFI DDR4
    board(0x7E06, 0, 0, 0, 2, ZONES_SET_11, DirectMode::PerLed, 0),
    // PRO Z790-A WIFI DDR4
    board(0x7E07, 0, 0, 0, 2, ZONES_SET_10, DirectMode::PerLed, 0),
    // B650M PROJECT ZERO
    board(0x7E09, 0, 0, 0, 0, ZONES_SET_19, DirectMode::PerLed, 0),
    // MPG B650 EDGE WIFI
    board(0x7E10, 0, 6, 0, 2, ZONES_SET_17, DirectMode::PerLed, 0),
    // MAG X670E TOMAHAWK WIFI
    board(0x7E12, 0, 0, 0, 2, ZONES_SET_13, DirectMode::PerLed, 0),
    // MAG X670E TOMAHAWK WIFI (Common PID)
    board(0x0076, 0, 0, 0, 2, ZONES_SET_13, DirectMode::PerLed, 0),
    // X670E GAMING PLUS WIFI
    board(0x7E16, 0, 0, 0, 2, ZONES_SET_13, DirectMode::PerLed, 0),
    // B650M GAMING PLUS WIFI
    board(0x7E24, 0, 0, 0, 2, ZONES_SET_13, DirectMode::PerLed, 0),
    // B650 GAMING PLUS WIFI
    board(0x7E26, 0, 0, 0, 2, ZONES_SET_13, DirectMode::PerLed, 0),
    // PRO B650M-P
    board(0x7E27, 0, 0, 0, 2, ZONES_SET_13, DirectMode::PerLed, 0),
    // MSI PRO A620M-B (MS-7E28)
    board(0x7E28, 6, 0, 0, 2, ZONES_SET_21, DirectMode::ZoneBased, 0),
    // B650M GAMING WIFI (MS-7E30)
    board(0x7E30, 0, 0, 0, 2, ZONES_SET_13, DirectMode::PerLed, 0),
];

/// The 185-byte configuration of a product id. Unknown boards get OpenRGB's
/// defaults: 6 onboard LEDs, one LED per pipe, two JRGB headers, every zone
/// and no direct mode.
pub fn board_185(pid: u16) -> Option<Board185> {
    BOARDS_185.iter().find(|board| board.pid == pid).copied()
}

pub const DEFAULT_185: Board185 = board(0, 6, 1, 1, 2, ALL_ZONES, DirectMode::Disabled, 0);

/// `mystic_light_761_config`, matched by "MSI " + the DMI board name.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Board761 {
    pub name: &'static str,
    pub pipe1_leds: usize,
    pub zones: &'static [u8],
}

pub const ZONES_761_SET_1: &[u8] = &[ZONE_JAF, ZONE_JARGB_1, ZONE_JARGB_2, ZONE_JARGB_3];
pub const ZONES_761_SET_2: &[u8] = &[
    ZONE_JAF,
    ZONE_JARGB_1,
    ZONE_JARGB_2,
    ZONE_JARGB_3,
    ZONE_J_PIPE_1,
];

const fn board761(name: &'static str) -> Board761 {
    Board761 {
        name,
        pipe1_leds: 0,
        zones: ZONES_761_SET_1,
    }
}

/// OpenRGB `board_configs` of the 761-byte controller. Every entry is
/// zone set 1 without pipe LEDs except the MPG X870E EDGE TI WIFI (10 IO
/// shield LEDs). OpenRGB's per-entry direct mode field is not used there.
pub const BOARDS_761: [Board761; 35] = [
    board761("MSI MAG X870 TOMAHAWK WIFI (MS-7E51)"),
    board761("MSI MAG B850M MORTAR WIFI (MS-7E61)"),
    board761("MSI MPG B850I EDGE TI WIFI (MS-7E79)"),
    board761("MSI X870 GAMING PLUS WIFI (MS-7E47)"),
    board761("MSI B850 GAMING PLUS WIFI6E (MS-7E80)"),
    board761("MSI B850M GAMING PLUS WIFI6E (MS-7E81)"),
    board761("MSI MPG X870E CARBON WIFI (MS-7E49)"),
    board761("MSI Z890 GAMING PLUS WIFI (MS-7E34)"),
    board761("MSI X870E GAMING PLUS WIFI (MS-7E70)"),
    board761("MSI MAG X870E TOMAHAWK WIFI (MS-7E59)"),
    board761("MSI PRO B850-P WIFI (MS-7E56)"),
    board761("MSI B850M GAMING PLUS WIFI (MS-7E66)"),
    board761("MSI PRO X870E-P WIFI (MS-7E70)"),
    board761("MSI MPG X870I EDGE TI EVO WIFI (MS-7E50)"),
    board761("MSI B850 GAMING PLUS WIFI (MS-7E56)"),
    board761("MSI PRO X870-P WIFI (MS-7E47)"),
    Board761 {
        name: "MSI MPG X870E EDGE TI WIFI (MS-7E59)",
        pipe1_leds: 10,
        zones: ZONES_761_SET_2,
    },
    board761("MSI MAG B850 TOMAHAWK MAX WIFI (MS-7E62)"),
    board761("MSI PRO B850M-P WIFI (MS-7E71)"),
    board761("MSI MAG Z890 TOMAHAWK WIFI (MS-7E32)"),
    board761("MSI MPG B850 EDGE TI WIFI (MS-7E62)"),
    board761("MSI PRO B850M-VC WIFI6E (MS-7E71)"),
    board761("MSI MAG B850 TOMAHAWK WIFI (MS-7E53)"),
    board761("MSI MEG Z890 UNIFY-X (MS-7E20)"),
    board761("MSI PRO X870E-S EVO WIFI (MS-7E86)"),
    board761("MSI MAG X870E GAMING MAX WIFI (MS-7E86)"),
    board761("MSI PRO Z890-P WIFI (MS-7E34)"),
    board761("MSI B850 GAMING PLUS WIFI PZ (MS-7E75)"),
    board761("MSI MAG X870E TOMAHAWK MAX WIFI PZ (MS-7E84)"),
    board761("MSI PRO B850M-A WIFI PZ (MS-7E78)"),
    board761("MSI B850MPOWER (MS-7E83)"),
    board761("MSI B840M GAMING WIFI6E (MS-7E76)"),
    board761("MSI PRO B850M-A WIFI (MS-7E66)"),
    board761("MSI PRO B850-S WIFI6E (MS-7E80)"),
    board761("MSI B850M GAMING WIFI (MS-7E82)"),
];

/// The 761-byte configuration of a board name (`"MSI " + DMI board_name`).
pub fn board_761(name: &str) -> Option<Board761> {
    BOARDS_761.iter().find(|board| board.name == name).copied()
}
