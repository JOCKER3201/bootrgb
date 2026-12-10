// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The user-configured QMK keyboards.
//!
//! OpenRGB matches QMK OpenRGB and VialRGB keyboards only by the USB ids the
//! user lists in its settings (`QMKOpenRGBDevices`, `QMKVialRGBDevices`),
//! because the QMK raw HID interface (usage page 0xFF60, usage 0x61) is the
//! same on every QMK keyboard. bootrgb reads the same sections, with the
//! same shape, from its own configuration file:
//!
//! ```json
//! {
//!   "version": 1,
//!   "devices": [],
//!   "qmk_openrgb_devices": {
//!     "devices": [ { "name": "Planck", "usb_vid": "03A8", "usb_pid": "A4F9" } ],
//!     "leds_per_update": 20,
//!     "delay": 0
//!   },
//!   "qmk_vialrgb_devices": {
//!     "devices": [ { "name": "My Vial board", "usb_vid": "FEED", "usb_pid": "1234" } ]
//!   }
//! }
//! ```
//!
//! `usb_vid`/`usb_pid` are hexadecimal strings (an optional `0x` prefix is
//! accepted, like `std::stoi(.., 16)`), `name` is required like in OpenRGB.
//! `leds_per_update` (clamped to 1..=the protocol maximum) and `delay`
//! (milliseconds after each direct-mode packet) apply to QMK OpenRGB only.
//!
//! Until the core passes the parsed configuration to drivers, [`load`]
//! reads the system configuration and the current user's configuration
//! and merges both lists.

use std::fs;
use std::path::Path;

use crate::config;
use crate::json::{self, Value};

/// Key of the QMK OpenRGB section in the bootrgb configuration
/// (OpenRGB: `QMKOpenRGBDevices`).
pub const OPENRGB_SECTION: &str = "qmk_openrgb_devices";
/// Key of the VialRGB section in the bootrgb configuration
/// (OpenRGB: `QMKVialRGBDevices`).
pub const VIALRGB_SECTION: &str = "qmk_vialrgb_devices";
/// OpenRGB's own section names, accepted as well so an OpenRGB settings
/// object can be pasted as it is.
const OPENRGB_SECTION_OPENRGB: &str = "QMKOpenRGBDevices";
const VIALRGB_SECTION_OPENRGB: &str = "QMKVialRGBDevices";

/// One `devices` entry: a keyboard the user enabled.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ConfiguredDevice {
    pub name: String,
    pub vendor_id: u16,
    pub product_id: u16,
}

/// Everything the QMK drivers take from the configuration.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct QmkSettings {
    pub openrgb_devices: Vec<ConfiguredDevice>,
    pub vialrgb_devices: Vec<ConfiguredDevice>,
    /// `leds_per_update`, before clamping to the protocol maximum.
    pub leds_per_update: Option<i64>,
    /// `delay` in milliseconds.
    pub delay_ms: u64,
}

impl QmkSettings {
    /// The settings in one configuration document.
    pub fn from_value(root: &Value) -> QmkSettings {
        let openrgb = root
            .get(OPENRGB_SECTION)
            .or_else(|| root.get(OPENRGB_SECTION_OPENRGB));
        let vialrgb = root
            .get(VIALRGB_SECTION)
            .or_else(|| root.get(VIALRGB_SECTION_OPENRGB));

        QmkSettings {
            openrgb_devices: openrgb.map(parse_devices).unwrap_or_default(),
            vialrgb_devices: vialrgb.map(parse_devices).unwrap_or_default(),
            leds_per_update: openrgb
                .and_then(|section| section.get("leds_per_update"))
                .and_then(Value::as_f64)
                .map(|value| value as i64),
            delay_ms: openrgb
                .and_then(|section| section.get("delay"))
                .and_then(Value::as_f64)
                .filter(|value| *value > 0.0)
                .map_or(0, |value| value as u64),
        }
    }

    /// Adds the entries of `other` that are not listed yet; scalar
    /// settings already present win.
    pub fn merge(&mut self, other: QmkSettings) {
        for device in other.openrgb_devices {
            if !self
                .openrgb_devices
                .iter()
                .any(|known| same_ids(known, &device))
            {
                self.openrgb_devices.push(device);
            }
        }

        for device in other.vialrgb_devices {
            if !self
                .vialrgb_devices
                .iter()
                .any(|known| same_ids(known, &device))
            {
                self.vialrgb_devices.push(device);
            }
        }

        if self.leds_per_update.is_none() {
            self.leds_per_update = other.leds_per_update;
        }

        if self.delay_ms == 0 {
            self.delay_ms = other.delay_ms;
        }
    }

    /// The QMK OpenRGB entry for a USB id, if the user listed it.
    pub fn openrgb_device(&self, vendor_id: u16, product_id: u16) -> Option<&ConfiguredDevice> {
        self.openrgb_devices
            .iter()
            .find(|device| device.vendor_id == vendor_id && device.product_id == product_id)
    }

    /// The VialRGB entry for a USB id, if the user listed it.
    pub fn vialrgb_device(&self, vendor_id: u16, product_id: u16) -> Option<&ConfiguredDevice> {
        self.vialrgb_devices
            .iter()
            .find(|device| device.vendor_id == vendor_id && device.product_id == product_id)
    }

    /// OpenRGB's `leds_per_update` handling: the setting clamped to
    /// `1..=max`, else `max`.
    pub fn leds_per_update(&self, max: usize) -> usize {
        match self.leds_per_update {
            Some(value) if value > max as i64 => max,
            Some(value) if value < 1 => 1,
            Some(value) => value as usize,
            None => max,
        }
    }
}

fn same_ids(a: &ConfiguredDevice, b: &ConfiguredDevice) -> bool {
    a.vendor_id == b.vendor_id && a.product_id == b.product_id
}

/// The `devices` array of a section; entries without `usb_vid`, `usb_pid`
/// and `name` are skipped like in OpenRGB.
fn parse_devices(section: &Value) -> Vec<ConfiguredDevice> {
    let Some(entries) = section.get("devices").and_then(Value::as_array) else {
        return Vec::new();
    };

    entries
        .iter()
        .filter_map(|entry| {
            Some(ConfiguredDevice {
                name: entry.get("name")?.as_str()?.to_string(),
                vendor_id: parse_hex_id(entry.get("usb_vid")?.as_str()?)?,
                product_id: parse_hex_id(entry.get("usb_pid")?.as_str()?)?,
            })
        })
        .collect()
}

/// A 16-bit hexadecimal id with an optional `0x` prefix.
pub fn parse_hex_id(text: &str) -> Option<u16> {
    let text = text.trim();
    let digits = text
        .strip_prefix("0x")
        .or_else(|| text.strip_prefix("0X"))
        .unwrap_or(text);

    if digits.is_empty() || digits.len() > 4 {
        return None;
    }

    u16::from_str_radix(digits, 16).ok()
}

/// The settings of one configuration file; missing or broken files give
/// empty settings.
pub fn load_file(path: &Path) -> QmkSettings {
    fs::read_to_string(path)
        .ok()
        .and_then(|text| json::parse(&text).ok())
        .map(|root| QmkSettings::from_value(&root))
        .unwrap_or_default()
}

/// The system configuration merged with the current user's configuration.
pub fn load() -> QmkSettings {
    let mut settings = load_file(&config::system_config_path());

    if let Some(path) = config::user_config_path() {
        settings.merge(load_file(&path));
    }

    settings
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_sections() {
        let root = json::parse(
            r#"{
                "version": 1,
                "qmk_openrgb_devices": {
                    "devices": [
                        { "name": "Planck", "usb_vid": "03A8", "usb_pid": "0xa4f9" },
                        { "name": "No pid", "usb_vid": "03A8" },
                        { "name": "Bad", "usb_vid": "xyz", "usb_pid": "1" }
                    ],
                    "leds_per_update": 40,
                    "delay": 3
                },
                "QMKVialRGBDevices": {
                    "devices": [ { "name": "Vial", "usb_vid": "feed", "usb_pid": "1234" } ]
                }
            }"#,
        )
        .unwrap();
        let settings = QmkSettings::from_value(&root);

        assert_eq!(
            settings.openrgb_devices,
            vec![ConfiguredDevice {
                name: "Planck".into(),
                vendor_id: 0x03A8,
                product_id: 0xA4F9
            }]
        );
        assert_eq!(
            settings.vialrgb_device(0xFEED, 0x1234).unwrap().name,
            "Vial"
        );
        assert!(settings.openrgb_device(0xFEED, 0x1234).is_none());
        assert_eq!(settings.leds_per_update(20), 20);
        assert_eq!(settings.leds_per_update(15), 15);
        assert_eq!(settings.delay_ms, 3);
    }

    #[test]
    fn clamps_leds_per_update() {
        let mut settings = QmkSettings::default();
        assert_eq!(settings.leds_per_update(20), 20);
        settings.leds_per_update = Some(0);
        assert_eq!(settings.leds_per_update(20), 1);
        settings.leds_per_update = Some(7);
        assert_eq!(settings.leds_per_update(15), 7);
    }

    #[test]
    fn merges_without_duplicates() {
        let device = |pid| ConfiguredDevice {
            name: "x".into(),
            vendor_id: 1,
            product_id: pid,
        };
        let mut first = QmkSettings {
            openrgb_devices: vec![device(1)],
            ..QmkSettings::default()
        };
        first.merge(QmkSettings {
            openrgb_devices: vec![device(1), device(2)],
            vialrgb_devices: vec![device(3)],
            leds_per_update: Some(5),
            delay_ms: 2,
        });

        assert_eq!(first.openrgb_devices, vec![device(1), device(2)]);
        assert_eq!(first.vialrgb_devices, vec![device(3)]);
        assert_eq!(first.leds_per_update, Some(5));
        assert_eq!(first.delay_ms, 2);
    }

    #[test]
    fn hex_ids() {
        assert_eq!(parse_hex_id("3434"), Some(0x3434));
        assert_eq!(parse_hex_id("0X2e8a"), Some(0x2E8A));
        assert_eq!(parse_hex_id(""), None);
        assert_eq!(parse_hex_id("12345"), None);
    }
}
