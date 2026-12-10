// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The SteelSeries detector registrations of OpenRGB 1.1
//! (`SteelSeriesControllerDetect.cpp`, ids from `SteelSeriesDevices.h`) and
//! the zone/LED layouts of the RGB controllers they create.

use crate::device::{DeviceKind, ZoneInfo};

use super::apex_keys::APEX_LED_NAMES;

pub const STEELSERIES_VID: u16 = 0x1038;

/// The vendor-defined usage page of the `_IPU` registrations.
const PAGE_VENDOR: u16 = 0xFFC0;

/// The protocol variant a product speaks; one per OpenRGB controller class
/// (and per `steelseries_type` where the class behaves differently).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Family {
    /// `SteelSeriesRivalController`, `RIVAL_100`.
    Rival100,
    /// `SteelSeriesRivalController`, `RIVAL_300`.
    Rival300,
    /// `SteelSeriesRivalController`, `RIVAL_600`.
    Rival600,
    /// `SteelSeriesRivalController`, `RIVAL_650`.
    Rival650,
    /// `SteelSeriesRivalController`, `RIVAL_700`.
    Rival700,
    /// `SteelSeriesSenseiController` (Sensei TEN/310, Rival 310).
    Sensei,
    /// `SteelSeriesRival3Controller` (wired Rival 3).
    Rival3,
    /// `SteelSeriesAerox3Controller` (wired-only Aerox 3).
    Aerox3,
    /// `SteelSeriesAerox5Controller` (wired-only Aerox 5).
    Aerox5,
    /// `SteelSeriesAeroxWirelessController`; `wireless` is OpenRGB's
    /// `IsWireless()` (2.4 GHz dongle: command flag 0x40 and a read-back).
    AeroxWireless {
        model: WirelessModel,
        wireless: bool,
    },
    /// `SteelSeriesRival5Controller`.
    Rival5,
    /// `SteelSeriesSiberiaController` (Siberia 350).
    Siberia,
    /// `SteelSeriesArctis5Controller`.
    Arctis5,
    /// `SteelSeriesArctisNova3Controller`.
    ArctisNova3,
    /// `SteelSeriesQCKMatController` (QCK Prism Cloth).
    QckMat,
    /// `SteelSeriesApexTZoneController` (Apex 3, 10 zones).
    Apex3,
    /// `SteelSeriesApex8ZoneController` (Apex 3 TKL, 8 zones).
    Apex3Tkl,
    /// `SteelSeriesApexController` (per-key Apex 5/7/9/Pro).
    Apex,
    /// `SteelSeriesApexMController` (Apex M750).
    ApexM,
    /// `SteelSeriesOldApexController` (Apex OG/Fnatic, Apex 350).
    ApexOld,
}

/// LED layout of a `SteelSeriesAeroxWirelessController` (`GetMouse()`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WirelessModel {
    /// `aerox_3_wireless`: Aerox 3 and Aerox 5 wireless variants.
    Aerox3,
    /// `aerox_9`: front, middle, rear and the reactive LED.
    Aerox9,
    /// `rival_3_wireless`: the scroll wheel only.
    Rival3,
}

/// One OpenRGB `REGISTER_HID_DETECTOR_I` / `_IPU` line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Registration {
    pub name: &'static str,
    pub product_id: u16,
    pub interface: u8,
    /// `Some((page, usage))` for `_IPU`, `None` for `_I`.
    pub usage: Option<(u16, u16)>,
    pub family: Family,
}

const fn i(name: &'static str, product_id: u16, interface: u8, family: Family) -> Registration {
    Registration {
        name,
        product_id,
        interface,
        usage: None,
        family,
    }
}

const fn ipu(name: &'static str, product_id: u16, interface: u8, family: Family) -> Registration {
    Registration {
        name,
        product_id,
        interface,
        usage: Some((PAGE_VENDOR, 0x0001)),
        family,
    }
}

const fn aerox(model: WirelessModel, wireless: bool) -> Family {
    Family::AeroxWireless { model, wireless }
}

use Family::*;
use WirelessModel as W;

/// Every SteelSeries registration of OpenRGB 1.1, in its order. The first
/// match wins (Rival 300 and Rival 300 Black Ops share 0x1710).
pub const REGISTRATIONS: [Registration; 76] = [
    // Mice
    ipu(
        "SteelSeries Aerox 3 Wireless",
        0x1838,
        3,
        aerox(W::Aerox3, true),
    ),
    ipu(
        "SteelSeries Aerox 3 Wireless Wired",
        0x183A,
        3,
        aerox(W::Aerox3, false),
    ),
    ipu(
        "SteelSeries Aerox 3 CS2 Dragon Lore Edition Wireless",
        0x1878,
        3,
        aerox(W::Aerox3, true),
    ),
    ipu(
        "SteelSeries Aerox 3 CS2 Dragon Lore Edition Wireless Wired",
        0x187A,
        3,
        aerox(W::Aerox3, false),
    ),
    ipu(
        "SteelSeries Aerox 3 Wireless Gen 2",
        0x1890,
        3,
        aerox(W::Aerox3, true),
    ),
    ipu("SteelSeries Aerox 3 Wired", 0x1836, 3, Aerox3),
    ipu(
        "SteelSeries Aerox 5 Wireless",
        0x1852,
        3,
        aerox(W::Aerox3, true),
    ),
    ipu(
        "SteelSeries Aerox 5 Wireless Wired",
        0x1854,
        3,
        aerox(W::Aerox3, false),
    ),
    ipu(
        "SteelSeries Aerox 5 Destiny 2 Edition Wireless",
        0x185C,
        3,
        aerox(W::Aerox3, true),
    ),
    ipu(
        "SteelSeries Aerox 5 Destiny 2 Edition Wireless Wired",
        0x185E,
        3,
        aerox(W::Aerox3, false),
    ),
    ipu(
        "SteelSeries Aerox 5 Diablo IV Edition Wireless",
        0x1860,
        3,
        aerox(W::Aerox3, true),
    ),
    ipu(
        "SteelSeries Aerox 5 Diablo IV Edition Wireless Wired",
        0x1862,
        3,
        aerox(W::Aerox3, false),
    ),
    ipu("SteelSeries Aerox 5 Wired", 0x1850, 3, Aerox5),
    ipu(
        "SteelSeries Aerox 9 Wireless",
        0x1858,
        3,
        aerox(W::Aerox9, true),
    ),
    ipu(
        "SteelSeries Aerox 9 Wireless Wired",
        0x185A,
        3,
        aerox(W::Aerox9, false),
    ),
    i("SteelSeries Rival 100", 0x1702, 0, Rival100),
    i("SteelSeries Rival 100 DotA 2 Edition", 0x170C, 0, Rival100),
    i("SteelSeries Rival 105", 0x1814, 0, Rival100),
    i("SteelSeries Rival 106", 0x1816, 0, Rival100),
    i("SteelSeries Rival 110", 0x1729, 0, Rival100),
    i("SteelSeries Rival 300", 0x1710, 0, Rival300),
    i(
        "Acer Predator Gaming Mouse (Rival 300)",
        0x1714,
        0,
        Rival300,
    ),
    i(
        "SteelSeries Rival 300 CS:GO Fade Edition",
        0x1394,
        0,
        Rival300,
    ),
    i(
        "SteelSeries Rival 300 CS:GO Fade Edition (stm32)",
        0x1716,
        0,
        Rival300,
    ),
    i(
        "SteelSeries Rival 300 CS:GO Hyperbeast Edition",
        0x171A,
        0,
        Rival300,
    ),
    i("SteelSeries Rival 300 Dota 2 Edition", 0x1392, 0, Rival300),
    i("SteelSeries Rival 300 HP Omen Edition", 0x1718, 0, Rival300),
    i(
        "SteelSeries Rival 300 Black Ops Edition",
        0x1710,
        0,
        Rival300,
    ),
    i("SteelSeries Rival 310", 0x1720, 0, Sensei),
    i(
        "SteelSeries Rival 310 CS:GO Howl Edition",
        0x171E,
        0,
        Sensei,
    ),
    i("SteelSeries Rival 310 PUBG Edition", 0x1736, 0, Sensei),
    i("SteelSeries Rival 600", 0x1724, 0, Rival600),
    i("SteelSeries Rival 600 Dota 2 Edition", 0x172E, 0, Rival600),
    i("SteelSeries Rival 650", 0x172B, 0, Rival650),
    i("SteelSeries Rival 650 Wireless", 0x1726, 0, Rival650),
    i("SteelSeries Rival 700", 0x1700, 0, Rival700),
    i("SteelSeries Rival 710", 0x1730, 0, Rival700),
    i("SteelSeries Rival 3 (Old Firmware)", 0x1824, 3, Rival3),
    i("SteelSeries Rival 3", 0x184C, 3, Rival3),
    ipu(
        "SteelSeries Rival 3 Wireless",
        0x1830,
        3,
        aerox(W::Rival3, false),
    ),
    ipu("SteelSeries Rival 5", 0x183C, 0, Rival5),
    i("SteelSeries Sensei TEN", 0x1832, 0, Sensei),
    i(
        "SteelSeries Sensei TEN CS:GO Neon Rider Edition",
        0x1834,
        0,
        Sensei,
    ),
    i("SteelSeries Sensei 310", 0x1722, 0, Sensei),
    // Headsets
    i("SteelSeries Siberia 350", 0x1229, 3, Siberia),
    ipu("SteelSeries Arctis Nova 3", 0x12EC, 4, ArctisNova3),
    i("SteelSeries Arctis 5", 0x1250, 5, Arctis5),
    i("SteelSeries Arctis 5", 0x12AA, 5, Arctis5),
    // Mousemats
    i("SteelSeries QCK Prism Cloth Medium", 0x150A, 0, QckMat),
    i("SteelSeries QCK Prism Cloth XL", 0x150D, 0, QckMat),
    i(
        "SteelSeries QCK Prism Cloth XL Destiny Ed.",
        0x151E,
        0,
        QckMat,
    ),
    i(
        "SteelSeries QCK Prism Cloth XL Destiny 2 Lightfall Ed.",
        0x1520,
        0,
        QckMat,
    ),
    i(
        "SteelSeries QCK Prism Cloth XL CS:GO Neon Rider Ed.",
        0x1514,
        0,
        QckMat,
    ),
    i(
        "SteelSeries QCK Prism Cloth XL CS:GO Neo Noir Ed.",
        0x151C,
        0,
        QckMat,
    ),
    i("SteelSeries QCK Prism Cloth 3XL", 0x1516, 0, QckMat),
    i("SteelSeries QCK Prism Cloth 4XL", 0x1518, 0, QckMat),
    i("SteelSeries QCK Prism Cloth 5XL", 0x151A, 0, QckMat),
    // Keyboards
    i("SteelSeries Apex 3", 0x161A, 3, Apex3),
    ipu("SteelSeries Apex 3 TKL", 0x1622, 1, Apex3Tkl),
    i("SteelSeries Apex 5", 0x161C, 1, Apex),
    i("SteelSeries Apex 7", 0x1612, 1, Apex),
    i("SteelSeries Apex 7 TKL", 0x1618, 1, Apex),
    i("SteelSeries Apex 9 TKL", 0x1634, 1, Apex),
    i("SteelSeries Apex 9 Mini", 0x1620, 1, Apex),
    i("SteelSeries Apex Pro", 0x1610, 1, Apex),
    i("SteelSeries Apex Pro TKL", 0x1614, 1, Apex),
    i("SteelSeries Apex Pro TKL 2023 Wired", 0x1628, 1, Apex),
    ipu("SteelSeries Apex Pro TKL 2023 Wireless", 0x1630, 3, Apex),
    ipu("SteelSeries Apex Pro TKL 2023 Wireless", 0x1632, 3, Apex),
    i("SteelSeries Apex Pro TKL Gen 3 Wired", 0x1642, 1, Apex),
    ipu("SteelSeries Apex Pro TKL Gen 3 Wireless", 0x1644, 3, Apex),
    ipu("SteelSeries Apex Pro TKL Gen 3 Wireless", 0x1646, 3, Apex),
    i("SteelSeries Apex M750", 0x0616, 2, ApexM),
    i("SteelSeries Apex (OG)/Apex Fnatic", 0x1202, 0, ApexOld),
    i("SteelSeries Apex 350", 0x1206, 0, ApexOld),
    i("SteelSeries Apex Pro 3", 0x1640, 1, Apex),
];

/// One zone of a device: its name and its LEDs as (name, protocol value).
/// The value is OpenRGB's `led.value`: the zone/LED id the protocol uses.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ZoneLayout {
    pub name: &'static str,
    pub leds: Vec<(&'static str, u8)>,
}

fn single(name: &'static str, value: u8) -> ZoneLayout {
    ZoneLayout {
        name,
        leds: vec![(name, value)],
    }
}

fn linear(name: &'static str, leds: &[(&'static str, u8)]) -> ZoneLayout {
    ZoneLayout {
        name,
        leds: leds.to_vec(),
    }
}

/// Single-LED zones named like their LED (OpenRGB `steelseries_mouse` led
/// tables shown through `RGBController_SteelSeriesRival3`).
fn singles(leds: &[(&'static str, u8)]) -> Vec<ZoneLayout> {
    leds.iter()
        .map(|&(name, value)| single(name, value))
        .collect()
}

/// The zones of `RGBController_SteelSeries*` for a family, in OpenRGB order.
pub fn layout(family: Family) -> Vec<ZoneLayout> {
    match family {
        Rival100 => vec![single("Logo", 0)],
        Rival300 | Rival700 => vec![single("Logo", 0), single("Scroll Wheel", 1)],
        Rival650 => vec![
            single("Logo", 0x11),
            single("Scroll Wheel", 0x10),
            linear(
                "Mouse",
                &[
                    ("Left 1", 0x12),
                    ("Left 2", 0x14),
                    ("Left 3", 0x16),
                    ("Right 1", 0x13),
                    ("Right 2", 0x15),
                    ("Right 3", 0x17),
                ],
            ),
        ],
        Rival600 => vec![
            single("Logo", 0x01),
            single("Scroll Wheel", 0x00),
            linear(
                "Mouse",
                &[
                    ("Left top", 0x02),
                    ("Left mid", 0x04),
                    ("Left bottom", 0x06),
                    ("Right top", 0x03),
                    ("Right mid", 0x05),
                    ("Right bottom", 0x07),
                ],
            ),
        ],
        Sensei => vec![single("Logo", 0), single("Scroll Wheel", 1)],
        Rival3 => singles(&[("Front", 1), ("Middle", 2), ("Rear", 3), ("Logo", 4)]),
        Aerox3
        | AeroxWireless {
            model: WirelessModel::Aerox3,
            ..
        } => singles(&[("Front", 0), ("Middle", 1), ("Rear", 2)]),
        Aerox5
        | AeroxWireless {
            model: WirelessModel::Aerox9,
            ..
        } => singles(&[("Front", 0), ("Middle", 1), ("Rear", 2), ("Reactive", 3)]),
        AeroxWireless {
            model: WirelessModel::Rival3,
            ..
        } => vec![single("Scroll Wheel", 1)],
        Rival5 => vec![linear(
            "Whole Mouse",
            &[
                ("Scroll Wheel", 0),
                ("Body Left 1", 1),
                ("Body Right 1", 2),
                ("Body Left 2", 3),
                ("Body Right 2", 4),
                ("Body Left 3", 5),
                ("Body Right 3", 6),
                ("Body Left 4", 7),
                ("Body Right 4", 8),
                ("Logo", 9),
            ],
        )],
        Siberia => vec![ZoneLayout {
            name: "Headset",
            leds: vec![("Headset LED", 0)],
        }],
        Arctis5 => vec![single("Left", 0), single("Right", 1)],
        ArctisNova3 => vec![linear("Nova 3", &[("Right", 0), ("Left", 1)])],
        QckMat => vec![linear(
            "Mousemat",
            &[("Mat Bottom LED", 0), ("Mat Top LED", 1)],
        )],
        Apex3 => vec![numbered("Keyboard", 10)],
        Apex3Tkl => vec![numbered("Keyboard", 8)],
        Apex | ApexM => vec![ZoneLayout {
            name: "Keyboard",
            leds: APEX_LED_NAMES
                .iter()
                .enumerate()
                .map(|(index, &name)| (name, index as u8))
                .collect(),
        }],
        ApexOld => vec![
            single("QWERTY", 0),
            single("TenKey", 1),
            single("FunctionKeys", 2),
            single("MXKeys", 3),
            single("Logo", 4),
        ],
    }
}

/// `RGBController_SteelSeriesApex3` names its LEDs "LED 0", "LED 1", ...
fn numbered(name: &'static str, count: u8) -> ZoneLayout {
    const NAMES: [&str; 10] = [
        "LED 0", "LED 1", "LED 2", "LED 3", "LED 4", "LED 5", "LED 6", "LED 7", "LED 8", "LED 9",
    ];
    ZoneLayout {
        name,
        leds: (0..count)
            .map(|led| (NAMES[usize::from(led)], led))
            .collect(),
    }
}

/// The bootrgb zones of a layout (all fixed size).
pub fn zone_infos(zones: &[ZoneLayout]) -> Vec<ZoneInfo> {
    zones
        .iter()
        .map(|zone| ZoneInfo::fixed(zone.name, zone.leds.len()))
        .collect()
}

pub fn device_kind(family: Family) -> DeviceKind {
    match family {
        Siberia | Arctis5 | ArctisNova3 => DeviceKind::Headset,
        QckMat => DeviceKind::Other,
        Apex3 | Apex3Tkl | Apex | ApexM | ApexOld => DeviceKind::Keyboard,
        _ => DeviceKind::Mouse,
    }
}

/// OpenRGB's `description` of the RGB controller a family is shown with.
pub fn openrgb_description(family: Family) -> &'static str {
    match family {
        Rival100 | Rival300 | Rival600 | Rival650 | Rival700 => "SteelSeries Rival Device",
        Sensei => "SteelSeries Sensei Device",
        Rival3 | Aerox3 | Aerox5 | AeroxWireless { .. } | Rival5 => "SteelSeries Mouse Device",
        Siberia => "SteelSeries Siberia Device",
        Arctis5 => "SteelSeries Arctis 5 Headset Device",
        ArctisNova3 => "SteelSeries Arctis Nova 3 Headset Device",
        QckMat => "SteelSeries QCK Mat Device",
        Apex3 | Apex3Tkl => "SteelSeries Apex 3 Device",
        Apex | ApexM => "SteelSeries Apex RGB Device",
        ApexOld => "SteelSeries Old Apex Device",
    }
}
