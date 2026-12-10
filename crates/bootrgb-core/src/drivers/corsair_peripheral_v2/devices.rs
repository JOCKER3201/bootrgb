// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The device table of the Corsair V2 protocol: the USB registrations
//! (OpenRGB `CorsairPeripheralV2ControllerDetect.cpp`) and the product
//! descriptions (`CorsairPeripheralV2Devices.cpp`).

use super::layout::{KeyLayout, KeyboardLayout, LayoutId};
use crate::device::DeviceKind;

/// Which controller class OpenRGB registers a product with. They differ
/// only in how a lighting endpoint 1 device is sent its colours: the
/// "hardware" controller can use both colour layouts, the "software" one
/// always the planar one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Flavor {
    Software,
    Hardware,
}

/// One `REGISTER_HID_DETECTOR_IP` line (interface 1, usage page 0xFF42).
pub struct Registration {
    pub name: &'static str,
    pub pid: u16,
    pub flavor: Flavor,
}

const fn reg(name: &'static str, pid: u16, flavor: Flavor) -> Registration {
    Registration { name, pid, flavor }
}

use Flavor::{Hardware as HW, Software as SW};

/// All registrations, in OpenRGB's order. Names are the controller names
/// OpenRGB shows. Receivers and wired-wireless mice are registered under
/// the product id of the USB device, the product behind it is told apart
/// by its own id (see [`find_spec`]).
pub const REGISTRATIONS: [Registration; 38] = [
    // Keyboards
    reg("Corsair K55 RGB PRO", 0x1BA4, SW),
    reg("Corsair K57 RGB (Wired)", 0x1B6E, SW),
    reg("Corsair K60 RGB PRO", 0x1BA0, SW),
    reg("Corsair K60 RGB PRO SE", 0x1B8D, SW),
    reg("Corsair K60 RGB PRO Low Profile", 0x1BAD, SW),
    reg("Corsair K60 RGB PRO TKL Black", 0x1BC7, HW),
    reg("Corsair K60 RGB PRO TKL White", 0x1BED, HW),
    reg("Corsair K70 Core RGB", 0x1BFD, HW),
    reg("Corsair K70 Core RGB TKL", 0x2B01, HW),
    reg("Corsair K70 RGB PRO", 0x1BC4, HW),
    reg("Corsair K70 RGB PRO V2", 0x1BB3, HW),
    reg("Corsair K70 RGB TKL", 0x1B73, HW),
    reg("Corsair K70 RGB TKL Champion Series", 0x1BB9, HW),
    reg("Corsair K95 RGB PLATINUM XT", 0x1B89, HW),
    reg("Corsair K100 RGB Optical", 0x1B7C, HW),
    reg("Corsair K100 RGB Optical", 0x1BC5, HW),
    reg("Corsair K100 MX Red", 0x1B7D, HW),
    // Mice
    reg("Corsair Dark Core RGB SE (Wired)", 0x1B4B, HW),
    reg("Corsair Dark Core RGB Pro SE (Wired)", 0x1B7E, HW),
    reg("Corsair Harpoon Wireless (Wired)", 0x1B5E, SW),
    reg("Corsair Ironclaw Wireless (Wired)", 0x1B4C, SW),
    reg("Corsair Ironclaw Wireless SE (Wired)", 0x2B32, SW),
    reg("Corsair Ironclaw Wireless SE", 0x2B00, SW),
    reg("Corsair Katar Pro", 0x1B93, HW),
    reg("Corsair Katar Pro V2", 0x1BBA, HW),
    reg("Corsair Katar Pro XT", 0x1BAC, HW),
    reg("Corsair M55 RGB PRO", 0x1B70, SW),
    reg("Corsair M65 RGB Ultra Wired", 0x1B9E, SW),
    reg("Corsair M65 RGB Ultra Wireless (Wired)", 0x1BB5, HW),
    reg("Corsair M75 Gaming Mouse", 0x1BF0, HW),
    reg("Corsair M75 Wireless", 0x1BDC, HW),
    reg("Corsair M75 Wireless (Wired)", 0x1BF1, HW),
    reg("Corsair Scimitar Elite RGB", 0x1BE3, HW),
    reg("Corsair Slipstream Wireless Receiver HW", 0x1BA6, HW),
    reg("Corsair Slipstream Wireless Receiver SW", 0x1B65, SW),
    reg("Corsair Slipstream Wireless Receiver HW", 0x1B66, SW),
    // Mousemats
    reg("Corsair MM700", 0x1B9B, SW),
    reg("Corsair MM700 3XL", 0x1BC9, SW),
];

/// Product ids of USB devices that are wireless receivers (or behave like
/// one): the paired device's own id is asked with the wireless write
/// command (OpenRGB constructor switch).
pub const RECEIVER_PIDS: [u32; 5] = [0x1BA6, 0x1B66, 0x1B65, 0x1BDC, 0x2B00];

/// The K57 wired keyboard: a different write command, no read-backs and
/// lighting endpoint 1 (OpenRGB constructor switch).
pub const K57_WIRED_PID: u32 = 0x1B6E;

/// The K100 keyboards answer both lighting endpoints, but only render
/// through endpoint 2, so the endpoint probe is skipped.
pub const K100_PIDS: [u32; 3] = [0x1B7C, 0x1BC5, 0x1B7D];

/// Shape of one zone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shape {
    /// One LED.
    Single,
    /// A row of `n` LEDs.
    Linear(usize),
    /// The keys of a keyboard (`rows` x `cols` is the device's matrix);
    /// the key map decides the number of LEDs.
    Matrix { rows: u8, cols: u8 },
}

pub struct ZoneSpec {
    pub name: &'static str,
    pub shape: Shape,
}

const fn zone(name: &'static str, shape: Shape) -> ZoneSpec {
    ZoneSpec { name, shape }
}

/// A product the protocol knows (OpenRGB `corsair_v2_device`).
pub struct DeviceSpec {
    pub pid: u16,
    pub kind: DeviceKind,
    pub zones: &'static [ZoneSpec],
    /// The key map overlay of a keyboard with a matrix zone.
    pub layout: Option<LayoutId>,
}

const fn spec(
    pid: u16,
    kind: DeviceKind,
    zones: &'static [ZoneSpec],
    layout: Option<LayoutId>,
) -> DeviceSpec {
    DeviceSpec {
        pid,
        kind,
        zones,
        layout,
    }
}

use DeviceKind::{Keyboard as KB, Mouse as MOUSE, Other as MAT};
use Shape::{Linear, Matrix, Single};

const KEYBOARD: &str = "Keyboard";

const DARK_CORE: &[ZoneSpec] = &[
    zone("Scroll Wheel", Single),
    zone("Side Buttons", Linear(4)),
    zone("Rear Left", Single),
    zone("Logo", Single),
    zone("Rear Right", Single),
    zone("DPI & Indicator Zone", Linear(4)),
];
const HARPOON: &[ZoneSpec] = &[zone("Indicator", Single), zone("Logo", Single)];
const IRONCLAW: &[ZoneSpec] = &[
    zone("Logo", Single),
    zone("Scroll Wheel", Single),
    zone("Buttons", Single),
    zone("Side Zone", Linear(3)),
];
const KATAR: &[ZoneSpec] = &[zone("Scroll Wheel", Single), zone("DPI", Single)];
const K55: &[ZoneSpec] = &[zone(KEYBOARD, Linear(6))];
const M55: &[ZoneSpec] = &[zone("Middle Button", Single), zone("Logo", Single)];
const M65_WIRED: &[ZoneSpec] = &[
    zone("Logo", Single),
    zone("Scroll Wheel", Single),
    zone("Indicator", Single),
];
const M65_WIRELESS: &[ZoneSpec] = &[zone("Logo", Single), zone("DPI", Single)];
const M75: &[ZoneSpec] = &[zone("Logo", Single), zone("Scroll Wheel", Single)];
const M75_WIRELESS: &[ZoneSpec] = &[zone("Logo", Single), zone("Bottom", Single)];
const SCIMITAR: &[ZoneSpec] = &[
    zone("Logo", Single),
    zone("Scroll Wheel", Single),
    zone("Front Right", Single),
    zone("Side Buttons", Single),
    zone("Front Left", Single),
];
const MM700: &[ZoneSpec] = &[
    zone("Left", Single),
    zone("Right", Single),
    zone("Logo", Single),
];
const KB_7X22: &[ZoneSpec] = &[zone(KEYBOARD, Matrix { rows: 7, cols: 22 })];
const KB_6X21: &[ZoneSpec] = &[zone(KEYBOARD, Matrix { rows: 6, cols: 21 })];
const KB_6X17: &[ZoneSpec] = &[zone(KEYBOARD, Matrix { rows: 6, cols: 17 })];
const KB_7X17: &[ZoneSpec] = &[zone(KEYBOARD, Matrix { rows: 7, cols: 17 })];
const KB_7X21: &[ZoneSpec] = &[zone(KEYBOARD, Matrix { rows: 7, cols: 21 })];
const KB_8X22: &[ZoneSpec] = &[zone(KEYBOARD, Matrix { rows: 8, cols: 22 })];
const KB_12X24: &[ZoneSpec] = &[zone(KEYBOARD, Matrix { rows: 12, cols: 24 })];

/// The device list, `corsair_v2_device_list`.
const SPECS: [DeviceSpec; 33] = [
    spec(0x1BA4, KB, K55, None),
    spec(0x1B6E, KB, KB_7X22, Some(LayoutId::K57)),
    spec(0x1BA0, KB, KB_6X21, Some(LayoutId::K60)),
    spec(0x1B8D, KB, KB_6X21, Some(LayoutId::K60)),
    spec(0x1BAD, KB, KB_6X21, Some(LayoutId::K60)),
    spec(0x1BC7, KB, KB_6X21, Some(LayoutId::K60Tkl)),
    spec(0x1BED, KB, KB_6X21, Some(LayoutId::K60Tkl)),
    spec(0x1BFD, KB, KB_6X21, Some(LayoutId::K70)),
    spec(0x2B01, KB, KB_6X17, Some(LayoutId::K70CoreTkl)),
    spec(0x1BC4, KB, KB_7X21, Some(LayoutId::K70Pro)),
    spec(0x1BB3, KB, KB_7X21, Some(LayoutId::K70Pro)),
    spec(0x1B73, KB, KB_7X17, Some(LayoutId::K70TklCs)),
    spec(0x1BB9, KB, KB_7X17, Some(LayoutId::K70TklCs)),
    spec(0x1B89, KB, KB_8X22, Some(LayoutId::K95)),
    spec(0x1B7D, KB, KB_12X24, Some(LayoutId::K100)),
    spec(0x1B7C, KB, KB_12X24, Some(LayoutId::K100)),
    spec(0x1BC5, KB, KB_12X24, Some(LayoutId::K100)),
    spec(0x1B4B, MOUSE, DARK_CORE, None),
    spec(0x1B7E, MOUSE, DARK_CORE, None),
    spec(0x1B5E, MOUSE, HARPOON, None),
    spec(0x1B4C, MOUSE, IRONCLAW, None),
    spec(0x2B32, MOUSE, IRONCLAW, None),
    spec(0x1B93, MOUSE, KATAR, None),
    spec(0x1BBA, MOUSE, KATAR, None),
    spec(0x1BAC, MOUSE, KATAR, None),
    spec(0x1B70, MOUSE, M55, None),
    spec(0x1B9E, MOUSE, M65_WIRED, None),
    spec(0x1BB5, MOUSE, M65_WIRELESS, None),
    spec(0x1BF0, MOUSE, M75, None),
    spec(0x1BF1, MOUSE, M75_WIRELESS, None),
    spec(0x1BE3, MOUSE, SCIMITAR, None),
    spec(0x1B9B, MAT, MM700, None),
    spec(0x1BC9, MAT, MM700, None),
];

/// The registration of a USB product id.
pub fn registration(pid: u16) -> Option<&'static Registration> {
    REGISTRATIONS
        .iter()
        .find(|registration| registration.pid == pid)
}

/// The product with the id the device reports about itself (query 0x12).
pub fn find_spec(pid: u32) -> Option<&'static DeviceSpec> {
    SPECS.iter().find(|spec| u32::from(spec.pid) == pid)
}

/// One LED of a device.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Led {
    pub name: String,
    /// Index of the LED's colour in the data sent to the device.
    pub value: u32,
}

/// One zone of a device with its LEDs.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ZoneLeds {
    pub name: &'static str,
    pub leds: Vec<Led>,
}

/// The LEDs of a product, zone by zone, in OpenRGB's order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Leds {
    pub zones: Vec<ZoneLeds>,
    /// Number of colours the device is sent (OpenRGB `buffer_map` size);
    /// positions without an LED stay black.
    pub data_len: usize,
}

impl Leds {
    pub fn count(&self) -> usize {
        self.zones.iter().map(|zone| zone.leds.len()).sum()
    }
}

/// Whether the product has a keyboard matrix and so needs the regional
/// layout query.
pub fn has_matrix(spec: &DeviceSpec) -> bool {
    spec.zones
        .iter()
        .any(|zone| matches!(zone.shape, Shape::Matrix { .. }))
}

/// Builds the LED list of `spec` (OpenRGB `SetupZones`). Linear and single
/// zones number their LEDs consecutively over the whole device; matrix
/// zones take the key values of the key map.
pub fn build_leds(spec: &DeviceSpec, regional: KeyboardLayout) -> Leds {
    let mut zones = Vec::new();
    let mut total = 0usize;
    let mut data_len = 0usize;

    for zone_spec in spec.zones {
        let mut leds = Vec::new();

        match zone_spec.shape {
            Shape::Matrix { .. } => {
                if let Some(layout) = spec.layout {
                    let map = KeyLayout::build(layout, regional);

                    data_len = data_len.max(map.data_len());
                    leds.extend(map.keys.into_iter().map(|key| Led {
                        name: key.name,
                        value: key.value,
                    }));
                }
            }
            Shape::Single | Shape::Linear(_) => {
                let count = match zone_spec.shape {
                    Shape::Linear(count) => count,
                    _ => 1,
                };

                for index in 0..count {
                    leds.push(Led {
                        name: format!("{} {index}", zone_spec.name),
                        value: (total + index) as u32,
                    });
                }

                data_len = data_len.max(total + count);
            }
        }

        total += leds.len();
        zones.push(ZoneLeds {
            name: zone_spec.name,
            leds,
        });
    }

    Leds { zones, data_len }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn registrations_are_unique_and_complete() {
        assert_eq!(REGISTRATIONS.len(), 38);

        let pids: HashSet<u16> = REGISTRATIONS.iter().map(|r| r.pid).collect();
        assert_eq!(pids.len(), REGISTRATIONS.len());

        for registration in &REGISTRATIONS {
            let is_receiver = RECEIVER_PIDS.contains(&u32::from(registration.pid));
            let known = find_spec(u32::from(registration.pid)).is_some();

            // Receivers are told apart by the product behind them
            assert_eq!(known, !is_receiver, "{}", registration.name);
        }
    }

    #[test]
    fn specs_are_unique() {
        let pids: HashSet<u16> = SPECS.iter().map(|spec| spec.pid).collect();
        assert_eq!(pids.len(), SPECS.len());

        for spec in &SPECS {
            assert_eq!(has_matrix(spec), spec.layout.is_some());
        }
    }

    #[test]
    fn mouse_leds_are_numbered_over_the_device() {
        let dark_core = build_leds(find_spec(0x1B4B).unwrap(), KeyboardLayout::Ansi);
        let counts: Vec<usize> = dark_core.zones.iter().map(|z| z.leds.len()).collect();

        assert_eq!(counts, [1, 4, 1, 1, 1, 4]);
        assert_eq!(dark_core.count(), 12);
        assert_eq!(dark_core.data_len, 12);

        let values: Vec<u32> = dark_core
            .zones
            .iter()
            .flat_map(|zone| zone.leds.iter().map(|led| led.value))
            .collect();
        assert_eq!(values, (0..12).collect::<Vec<u32>>());
        assert_eq!(dark_core.zones[1].leds[2].name, "Side Buttons 2");
    }

    #[test]
    fn k55_is_a_row_of_six() {
        let k55 = build_leds(find_spec(0x1BA4).unwrap(), KeyboardLayout::Ansi);

        assert_eq!(k55.zones.len(), 1);
        assert_eq!(k55.zones[0].name, "Keyboard");
        assert_eq!(k55.count(), 6);
        assert_eq!(k55.data_len, 6);
    }

    #[test]
    fn keyboards_take_their_values_from_the_key_map() {
        let k70 = build_leds(find_spec(0x1BFD).unwrap(), KeyboardLayout::Ansi);

        assert_eq!(k70.count(), 104);
        assert_eq!(k70.data_len, 123);
        assert_eq!(k70.zones[0].leds[0].name, "Key: Escape");
        assert_eq!(k70.zones[0].leds[0].value, 41);

        let k100 = build_leds(find_spec(0x1BC5).unwrap(), KeyboardLayout::Iso);
        assert_eq!(k100.count(), 174);
        assert_eq!(k100.data_len, 193);
    }

    #[test]
    fn products_have_the_documented_zone_counts() {
        let count = |pid| build_leds(find_spec(pid).unwrap(), KeyboardLayout::Ansi).count();

        assert_eq!(count(0x1B7E), 12);
        assert_eq!(count(0x1B5E), 2);
        assert_eq!(count(0x1B4C), 6);
        assert_eq!(count(0x1B70), 2);
        assert_eq!(count(0x1B9E), 3);
        assert_eq!(count(0x1BE3), 5);
        assert_eq!(count(0x1B9B), 3);
        assert_eq!(count(0x1BC9), 3);
    }
}
