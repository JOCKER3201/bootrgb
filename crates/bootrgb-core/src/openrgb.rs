// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Import from OpenRGB 1.x profiles (`~/.config/OpenRGB/profiles/*.json`).
//!
//! The profile is parsed into [`OpenRgbController`]s; each driver maps the
//! controllers it knows through [`crate::Driver::import_openrgb`], so new
//! mappings live in the driver modules, not here.

use crate::config::{Config, DeviceConfig};
use crate::detect::Driver;
use crate::device::Rgb;
use crate::error::Error;
use crate::json::{self, Value};

/// One mode of a controller.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct OpenRgbMode {
    pub name: String,
    /// Mode-specific colours (for example a static mode's colour).
    pub colors: Vec<Rgb>,
}

/// One zone of a controller.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct OpenRgbZone {
    pub name: String,
    pub leds_count: usize,
    pub leds_min: usize,
    pub leds_max: usize,
}

/// One controller of a profile, with colours already converted to RGB.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct OpenRgbController {
    pub name: String,
    pub vendor: String,
    pub description: String,
    pub version: String,
    pub serial: String,
    /// e.g. `I2C: SMBus PIIX4 adapter port 0 at 0b00 (/dev/i2c-0), address 0x71`
    /// or `HID: /dev/hidraw7`.
    pub location: String,
    /// OpenRGB `device_type` number.
    pub device_type: i64,
    pub active_mode: Option<usize>,
    pub modes: Vec<OpenRgbMode>,
    pub zones: Vec<OpenRgbZone>,
    /// Per-LED colours, zones concatenated.
    pub colors: Vec<Rgb>,
}

impl OpenRgbController {
    pub fn active_mode_name(&self) -> Option<&str> {
        self.modes
            .get(self.active_mode?)
            .map(|mode| mode.name.as_str())
    }

    /// The per-LED colours, all black when the active mode is "Off".
    pub fn effective_colors(&self) -> Vec<Rgb> {
        if self.active_mode_name() == Some("Off") {
            vec![Rgb::BLACK; self.colors.len()]
        } else {
            self.colors.clone()
        }
    }

    /// `(adapter name, address)` of an `I2C: <adapter> (/dev/i2c-N), address
    /// 0xNN` location. Whitespace in the adapter name is normalised (OpenRGB
    /// sometimes keeps a newline from sysfs in it).
    pub fn i2c_location(&self) -> Option<(String, u8)> {
        let rest = self.location.strip_prefix("I2C: ")?;
        let end = rest.find(" (/dev/")?;
        let adapter = rest[..end]
            .split_whitespace()
            .collect::<Vec<&str>>()
            .join(" ");

        const MARKER: &str = "address 0x";
        let start = rest.rfind(MARKER)? + MARKER.len();
        let hex: String = rest[start..]
            .chars()
            .take_while(char::is_ascii_hexdigit)
            .collect();
        Some((adapter, u8::from_str_radix(&hex, 16).ok()?))
    }

    /// `/dev/hidrawN` of a `HID: /dev/hidrawN` location. The node number
    /// can change between boots; resolve it on the running system.
    pub fn hid_path(&self) -> Option<&str> {
        self.location.strip_prefix("HID: ").map(str::trim)
    }

    /// The zone sizes, for resizable zones' configuration.
    pub fn zone_sizes(&self) -> Vec<usize> {
        self.zones.iter().map(|zone| zone.leds_count).collect()
    }
}

/// OpenRGB stores colours as 0x00BBGGRR.
pub fn openrgb_color(value: f64) -> Rgb {
    let raw = value as u32;
    Rgb::new(raw as u8, (raw >> 8) as u8, (raw >> 16) as u8)
}

fn string_of(value: &Value, key: &str) -> String {
    value
        .get(key)
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string()
}

fn colors_of(value: &Value) -> Vec<Rgb> {
    value
        .get("colors")
        .and_then(Value::as_array)
        .unwrap_or(&[])
        .iter()
        .filter_map(Value::as_f64)
        .map(openrgb_color)
        .collect()
}

fn count_of(value: &Value, key: &str) -> usize {
    value
        .get(key)
        .and_then(Value::as_f64)
        .filter(|n| *n >= 0.0)
        .unwrap_or(0.0) as usize
}

fn controller_from(value: &Value) -> OpenRgbController {
    let active_mode = value
        .get("active_mode")
        .and_then(Value::as_f64)
        .filter(|index| *index >= 0.0)
        .map(|index| index as usize);

    OpenRgbController {
        name: string_of(value, "name"),
        vendor: string_of(value, "vendor"),
        description: string_of(value, "description"),
        version: string_of(value, "version"),
        serial: string_of(value, "serial"),
        location: string_of(value, "location"),
        device_type: value.get("type").and_then(Value::as_f64).unwrap_or(-1.0) as i64,
        active_mode,
        modes: value
            .get("modes")
            .and_then(Value::as_array)
            .unwrap_or(&[])
            .iter()
            .map(|mode| OpenRgbMode {
                name: string_of(mode, "name"),
                colors: colors_of(mode),
            })
            .collect(),
        zones: value
            .get("zones")
            .and_then(Value::as_array)
            .unwrap_or(&[])
            .iter()
            .map(|zone| OpenRgbZone {
                name: string_of(zone, "name"),
                leds_count: count_of(zone, "leds_count"),
                leds_min: count_of(zone, "leds_min"),
                leds_max: count_of(zone, "leds_max"),
            })
            .collect(),
        colors: colors_of(value),
    }
}

/// Parses the controllers of a profile.
pub fn parse_profile(text: &str) -> Result<Vec<OpenRgbController>, Error> {
    let root = json::parse(text).map_err(Error::Config)?;
    let controllers = root
        .get("controllers")
        .and_then(Value::as_array)
        .ok_or_else(|| Error::config("the profile has no `controllers` list"))?;

    Ok(controllers.iter().map(controller_from).collect())
}

/// Result of [`import`].
#[derive(Debug, Default)]
pub struct Import {
    pub config: Config,
    /// `name (location)` of controllers no driver could map.
    pub skipped: Vec<String>,
}

/// Builds a configuration from a profile: each controller goes to the
/// first driver that maps it; later controllers with an id already taken
/// are skipped.
pub fn import(profile: &str, drivers: &[Box<dyn Driver>]) -> Result<Import, Error> {
    let mut result = Import::default();

    for controller in parse_profile(profile)? {
        let mapped: Option<DeviceConfig> = drivers
            .iter()
            .find_map(|driver| driver.import_openrgb(&controller));

        match mapped {
            Some(device) if result.config.device(&device.id).is_none() => {
                result.config.devices.push(device)
            }
            _ => result.skipped.push(format!(
                "{} ({})",
                controller.name,
                controller
                    .location
                    .split_whitespace()
                    .collect::<Vec<&str>>()
                    .join(" ")
            )),
        }
    }

    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    const PROFILE: &str = r#"{
        "controllers": [
            {"name": "X870 AORUS ELITE WIFI7", "location": "HID: /dev/hidraw12", "colors": [1, 2],
             "zones": [{"name": "ARGB_V2_1", "leds_count": 99, "leds_min": 0, "leds_max": 256}]},
            {"name": "ENE DRAM", "active_mode": 1, "modes": [{"name": "Direct"}, {"name": "Off"}],
             "location": "I2C: NVIDIA i2c adapter 1 at 1:00.0\n (/dev/i2c-5), address 0x4B",
             "colors": [65280]}
        ],
        "profile_name": "main", "profile_version": 6
    }"#;

    #[test]
    fn parses_controllers() {
        let controllers = parse_profile(PROFILE).unwrap();
        assert_eq!(controllers.len(), 2);
        assert_eq!(controllers[0].hid_path(), Some("/dev/hidraw12"));
        assert_eq!(controllers[0].zone_sizes(), vec![99]);
        assert_eq!(controllers[0].zones[0].leds_max, 256);
        assert_eq!(
            controllers[0].colors,
            vec![Rgb::new(1, 0, 0), Rgb::new(2, 0, 0)]
        );
        assert_eq!(
            controllers[1].i2c_location(),
            Some(("NVIDIA i2c adapter 1 at 1:00.0".to_string(), 0x4B))
        );
        assert_eq!(controllers[1].colors, vec![Rgb::new(0, 255, 0)]);
        assert_eq!(controllers[1].effective_colors(), vec![Rgb::BLACK]);
        assert!(parse_profile(r#"{"profile_name": "x"}"#).is_err());
    }
}
