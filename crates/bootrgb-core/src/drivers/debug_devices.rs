// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Virtual debug devices for development and tests of front ends. They talk
//! to no hardware: colours are kept in memory only.
//!
//! Ported from OpenRGB 1.1 `Controllers/DebugController` (Adam Honse,
//! GPL-2.0-or-later). OpenRGB reads the `DebugDevices` settings; this driver
//! reads the `debug_devices` key of the bootrgb configuration file (the
//! system configuration `/etc/bootrgb/config.json` first, then the user
//! configuration; the first file that has the key wins). Without the key the
//! driver finds nothing.
//!
//! ```json
//! {
//!   "version": 1,
//!   "devices": [],
//!   "debug_devices": {
//!     "devices": [
//!       { "type": "keyboard", "keyboard": true, "size": 15 },
//!       { "type": "argb", "name": "Test strip", "single": false,
//!         "linear": false, "resizable": true, "underglow": true }
//!     ],
//!     "CustomDevices": [
//!       {
//!         "DeviceName": "My fan", "DeviceType": "cooler",
//!         "DeviceDescription": "", "DeviceLocation": "bench",
//!         "DeviceVersion": "1", "DeviceSerial": "0001",
//!         "DeviceZones": [
//!           { "name": "Ring", "type": "linear",
//!             "leds_min": 12, "leds_max": 12, "leds_count": 12 }
//!         ]
//!       }
//!     ]
//!   }
//! }
//! ```
//!
//! # Standard devices (`devices`)
//!
//! `type` is `motherboard`, `dram`, `gpu`, `keyboard` (the default), `mouse`
//! or `argb` and gives the default name (`Debug Keyboard`, ...); `name`
//! overrides it. Zones are created in this order when enabled: `single`
//! (default true, "Single Zone", 1 LED), `linear` (default true, "Linear
//! Zone", 10 LEDs), `keyboard` (default false, "Keyboard Zone"), `underglow`
//! (default false, "Underglow Zone", 30 LEDs) and `resizable` (default false,
//! "Resizable Zone", 0-100 LEDs, 0 at first). `size` is OpenRGB's keyboard
//! size bit field (1 main block, 2 function row, 4 extra block, 8 number pad;
//! default 15, the full 105 key default layout).
//!
//! # Custom devices (`CustomDevices`)
//!
//! An entry needs `DeviceName`, `DeviceType`, `DeviceDescription`,
//! `DeviceLocation`, `DeviceVersion`, `DeviceSerial` and `DeviceZones`, or it
//! is skipped like in OpenRGB. A zone needs `name`, `type` (`linear`,
//! `matrix` or `single`), `leds_min`, `leds_max` and `leds_count`; matrix
//! zones also `matrix_width`, `matrix_height` and a `matrix_map` with
//! `matrix_width` rows of `matrix_height` entries (OpenRGB's naming), or the
//! zone is skipped. A zone with `leds_min < leds_max` is resizable.
//!
//! Device ids are `debug:device:<n>` and `debug:custom:<n>` (position in the
//! list). Not ported: regional keyboard layouts (`layout`) and `change_keys`,
//! which only reshuffle key names; matrix maps and custom LED labels, which
//! have no place in bootrgb's plain zones (a matrix zone is a plain zone);
//! the device-specific test configuration values and the "Off" behaviour of
//! the C++ class (it has no hardware).
//!
//! # Modes
//!
//! Every debug device has OpenRGB's single mode, "Direct" (value 0, per-LED
//! colours); `DeviceUpdateMode()` does nothing there, the colours are only
//! remembered, exactly as `set_colors` does. No hardware is involved. There
//! are no zone modes.

mod keyboard;

use std::fs;
use std::io::ErrorKind;

use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::json::{self, Value};
use crate::mode::{ModeInfo, ModeSettings};

/// Value of OpenRGB's "Direct" mode.
const MODE_DIRECT: u32 = 0;

const DRIVER_NAME: &str = "debug_devices";
const VENDOR: &str = "Debug";
const KEYBOARD_SIZE_FULL: u32 = 15;
const KEYBOARD_SIZE_SIXTY: u32 = 1;

/// The key names of OpenRGB's default layout for a size bit field.
fn keyboard_keys(size: u32) -> Vec<&'static str> {
    let mut keys: Vec<keyboard::Key> = Vec::new();

    if size & 1 != 0 {
        keys.extend(keyboard::MAIN);
    }

    if size & 2 != 0 {
        keys.extend(keyboard::FN_ROW);
    }

    if size & 4 != 0 {
        keys.extend(keyboard::EXTRA);
    }

    if size & 8 != 0 {
        keys.extend(keyboard::NUMPAD);
    }

    if size == KEYBOARD_SIZE_SIXTY {
        // OpenRGB removes the empty function row and swaps Escape in
        keys.insert(0, keyboard::FN_ROW[0]);
    }

    keys.sort_by_key(|&(row, col, _)| (row, col));
    keys.into_iter().map(|(_, _, name)| name).collect()
}

fn get_bool(settings: &Value, key: &str, default: bool) -> bool {
    settings
        .get(key)
        .and_then(Value::as_bool)
        .unwrap_or(default)
}

fn get_int(settings: &Value, key: &str) -> Option<i64> {
    settings
        .get(key)
        .and_then(Value::as_f64)
        .map(|number| number as i64)
}

fn get_str<'a>(settings: &'a Value, key: &str) -> Option<&'a str> {
    settings.get(key).and_then(Value::as_str)
}

/// A zone with the given limits: resizable unless `min >= max`.
fn zone_with_limits(name: &str, count: usize, min: usize, max: usize) -> ZoneInfo {
    if min < max {
        ZoneInfo::resizable(name, count, min, max)
    } else {
        ZoneInfo::fixed(name, count)
    }
}

/// The zones of a standard device, OpenRGB `SetupZones` (not custom).
fn standard_zones(settings: &Value) -> Vec<ZoneInfo> {
    let mut zones = Vec::new();

    if get_bool(settings, "single", true) {
        zones.push(ZoneInfo::fixed("Single Zone", 1));
    }

    if get_bool(settings, "linear", true) {
        zones.push(ZoneInfo::fixed("Linear Zone", 10));
    }

    if get_bool(settings, "keyboard", false) {
        let size = get_int(settings, "size").map_or(KEYBOARD_SIZE_FULL, |size| size as u32);
        zones.push(ZoneInfo::fixed("Keyboard Zone", keyboard_keys(size).len()));
    }

    if get_bool(settings, "underglow", false) {
        zones.push(ZoneInfo::fixed("Underglow Zone", 30));
    }

    if get_bool(settings, "resizable", false) {
        zones.push(ZoneInfo::resizable("Resizable Zone", 0, 0, 100));
    }

    zones
}

fn standard_kind_and_name(type_setting: &str) -> (DeviceKind, &'static str) {
    match type_setting {
        "motherboard" => (DeviceKind::Motherboard, "Debug Motherboard"),
        "dram" => (DeviceKind::Dram, "Debug DRAM"),
        "gpu" => (DeviceKind::Gpu, "Debug GPU"),
        "keyboard" => (DeviceKind::Keyboard, "Debug Keyboard"),
        "mouse" => (DeviceKind::Mouse, "Debug Mouse"),
        "argb" => (DeviceKind::LedStrip, "Debug ARGB Controller"),
        _ => (DeviceKind::Other, "Debug Device"),
    }
}

fn custom_kind(type_setting: &str) -> DeviceKind {
    match type_setting {
        "motherboard" => DeviceKind::Motherboard,
        "dram" => DeviceKind::Dram,
        "gpu" => DeviceKind::Gpu,
        "cooler" => DeviceKind::Cooler,
        "led_strip" => DeviceKind::LedStrip,
        "keyboard" => DeviceKind::Keyboard,
        "mouse" => DeviceKind::Mouse,
        "headset" => DeviceKind::Headset,
        _ => DeviceKind::Other,
    }
}

/// One zone of a custom device; `None` when OpenRGB would skip it.
fn custom_zone(zone: &Value) -> Option<ZoneInfo> {
    let name = get_str(zone, "name")?;
    let kind = get_str(zone, "type")?;
    let min = get_int(zone, "leds_min")?.max(0) as usize;
    let max = get_int(zone, "leds_max")?.max(0) as usize;
    let count = get_int(zone, "leds_count")?.max(0) as usize;

    match kind {
        "linear" | "single" => {}
        "matrix" => {
            // OpenRGB's naming: `matrix_width` is the number of rows
            let rows = get_int(zone, "matrix_width")?.max(0) as usize;
            let columns = get_int(zone, "matrix_height")?.max(0) as usize;
            let map = zone.get("matrix_map")?.as_array()?;

            if map.len() != rows
                || map
                    .iter()
                    .any(|row| row.as_array().map(<[Value]>::len) != Some(columns))
            {
                return None;
            }
        }
        _ => return None,
    }

    Some(zone_with_limits(name, count, min, max))
}

/// Builds one virtual device from a standard entry.
fn standard_device(index: usize, settings: &Value) -> VirtualDevice {
    let (kind, default_name) =
        standard_kind_and_name(get_str(settings, "type").unwrap_or("keyboard"));
    let name = get_str(settings, "name")
        .filter(|name| !name.is_empty())
        .unwrap_or(default_name);

    VirtualDevice::new(DeviceInfo {
        id: format!("debug:device:{index}"),
        name: name.to_string(),
        vendor: VENDOR.to_string(),
        kind,
        location: format!("{default_name} Location String"),
        driver: DRIVER_NAME.to_string(),
        zones: standard_zones(settings),
    })
}

/// Builds one virtual device from a custom entry; `None` when a required
/// attribute is missing.
fn custom_device(index: usize, settings: &Value) -> Option<VirtualDevice> {
    for key in [
        "DeviceName",
        "DeviceType",
        "DeviceDescription",
        "DeviceLocation",
        "DeviceVersion",
        "DeviceSerial",
        "DeviceZones",
    ] {
        settings.get(key)?;
    }

    let zones = settings
        .get("DeviceZones")?
        .as_array()
        .unwrap_or(&[])
        .iter()
        .filter_map(custom_zone)
        .collect();

    Some(VirtualDevice::new(DeviceInfo {
        id: format!("debug:custom:{index}"),
        name: get_str(settings, "DeviceName")
            .unwrap_or("Custom Device")
            .to_string(),
        vendor: VENDOR.to_string(),
        kind: custom_kind(get_str(settings, "DeviceType").unwrap_or("keyboard")),
        location: get_str(settings, "DeviceLocation")
            .unwrap_or_default()
            .to_string(),
        driver: DRIVER_NAME.to_string(),
        zones,
    }))
}

/// The virtual devices described by a `debug_devices` settings object.
fn devices_from_settings(settings: &Value) -> Vec<VirtualDevice> {
    let mut devices = Vec::new();

    if let Some(list) = settings.get("devices").and_then(Value::as_array) {
        for (index, entry) in list.iter().enumerate() {
            devices.push(standard_device(index, entry));
        }
    }

    let custom = settings
        .get("CustomDevices")
        .or_else(|| settings.get("custom_devices"))
        .and_then(Value::as_array);

    if let Some(list) = custom {
        for (index, entry) in list.iter().enumerate() {
            devices.extend(custom_device(index, entry));
        }
    }

    devices
}

/// A device that only remembers its colours.
struct VirtualDevice {
    info: DeviceInfo,
    colors: Vec<Rgb>,
}

impl VirtualDevice {
    fn new(info: DeviceInfo) -> VirtualDevice {
        let colors = vec![Rgb::BLACK; info.led_count()];
        VirtualDevice { info, colors }
    }
}

impl Device for VirtualDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let needed = self.info.led_count();

        if colors.len() < needed {
            return Err(Error::protocol(format!(
                "{} needs {needed} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        self.colors = colors[..needed].to_vec();
        Ok(())
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let Some(info) = self.info.zones.get(zone) else {
            return Err(Error::unsupported(format!("no zone {zone}")));
        };
        let Some((min, max)) = info.resizable else {
            return Err(Error::unsupported(format!(
                "{} cannot be resized",
                info.name
            )));
        };

        if !(min..=max).contains(&leds) {
            return Err(Error::unsupported(format!(
                "{} takes {min} to {max} LEDs, not {leds}",
                info.name
            )));
        }

        self.info.zones[zone].led_count = leds;
        self.colors.resize(self.info.led_count(), Rgb::BLACK);
        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        vec![ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()]
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match self.modes().get(index).map(|mode| mode.value) {
            Some(MODE_DIRECT) => self.set_colors(colors),
            _ => Err(Error::unsupported(format!("no mode {index}"))),
        }
    }
}

/// The `debug_devices` object of the first configuration file that has one,
/// system configuration before the user's. Problems go to `problems`.
fn load_settings(problems: &mut Vec<String>) -> Option<Value> {
    let paths = [crate::config::system_config_path()]
        .into_iter()
        .chain(crate::config::user_config_path());

    for path in paths {
        let text = match fs::read_to_string(&path) {
            Ok(text) => text,
            Err(err) if err.kind() == ErrorKind::NotFound => continue,
            Err(err) => {
                problems.push(format!("cannot read {}: {err}", path.display()));
                continue;
            }
        };

        match json::parse(&text) {
            Ok(root) => {
                if let Some(settings) = root.get("debug_devices") {
                    return Some(settings.clone());
                }
            }
            Err(err) => problems.push(format!("{}: {err}", path.display())),
        }
    }

    None
}

struct DebugDriver;

impl Driver for DebugDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut problems = Vec::new();
        let settings = load_settings(&mut problems);

        for problem in problems {
            ctx.log(problem);
        }

        let Some(settings) = settings else {
            return Vec::new();
        };

        devices_from_settings(&settings)
            .into_iter()
            .map(|device| Box::new(device) as Box<dyn Device>)
            .collect()
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(DebugDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(text: &str) -> Value {
        json::parse(text).unwrap()
    }

    #[test]
    fn default_layout_has_openrgb_key_counts() {
        assert_eq!(keyboard_keys(15).len(), 105);
        assert_eq!(keyboard_keys(7).len(), 88);
        assert_eq!(keyboard_keys(3).len(), 75);
        assert_eq!(keyboard_keys(0).len(), 0);

        // Sixty percent: Escape and the main block
        let sixty = keyboard_keys(1);
        assert_eq!(sixty.len(), 63);
        assert_eq!(sixty[0], "Key: Escape");
        assert_eq!(sixty[1], "Key: `");

        // Keys are ordered row by row
        let full = keyboard_keys(15);
        assert_eq!(full[0], "Key: Escape");
        assert!(full.contains(&"Key: Number Pad 0"));
    }

    #[test]
    fn direct_is_the_only_mode() {
        use crate::mode::{check_modes, ColorMode};

        let mut devices = devices_from_settings(&parse(r#"{"devices":[{}]}"#));
        let device = &mut devices[0];
        let modes = device.modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert!(device.zone_modes(0).is_empty());

        let colors = vec![Rgb::new(1, 2, 3); device.info().led_count()];
        device.set_mode(0, &modes[0].defaults, &colors).unwrap();
        assert_eq!(device.colors, colors);
        assert!(device
            .set_mode(0, &modes[0].defaults, &colors[..2])
            .is_err());
        assert!(device.set_mode(1, &modes[0].defaults, &colors).is_err());
    }

    #[test]
    fn standard_device_defaults() {
        let devices = devices_from_settings(&parse(r#"{"devices":[{}]}"#));

        assert_eq!(devices.len(), 1);
        let info = devices[0].info();
        assert_eq!(info.name, "Debug Keyboard");
        assert_eq!(info.kind, DeviceKind::Keyboard);
        assert_eq!(info.id, "debug:device:0");
        assert_eq!(info.led_count(), 11);
        assert_eq!(info.zones[0].name, "Single Zone");
        assert_eq!(info.zones[1].name, "Linear Zone");
    }

    #[test]
    fn standard_device_zones_and_types() {
        let devices = devices_from_settings(&parse(
            r#"{"devices":[
                {"type":"argb","name":"Strip","single":false,"linear":false,
                 "keyboard":true,"size":3,"underglow":true,"resizable":true},
                {"type":"dram"},
                {"type":"nonsense"}
            ]}"#,
        ));

        let strip = devices[0].info();
        assert_eq!(strip.name, "Strip");
        assert_eq!(strip.kind, DeviceKind::LedStrip);
        assert_eq!(strip.zones.len(), 3);
        assert_eq!(strip.zones[0], ZoneInfo::fixed("Keyboard Zone", 75));
        assert_eq!(strip.zones[1], ZoneInfo::fixed("Underglow Zone", 30));
        assert_eq!(
            strip.zones[2],
            ZoneInfo::resizable("Resizable Zone", 0, 0, 100)
        );

        assert_eq!(devices[1].info().name, "Debug DRAM");
        assert_eq!(devices[2].info().kind, DeviceKind::Other);
    }

    #[test]
    fn custom_devices_need_every_attribute() {
        let settings = parse(
            r#"{"CustomDevices":[
                {"DeviceName":"Complete","DeviceType":"cooler","DeviceDescription":"d",
                 "DeviceLocation":"here","DeviceVersion":"1","DeviceSerial":"s",
                 "DeviceZones":[
                   {"name":"Ring","type":"linear","leds_min":12,"leds_max":12,"leds_count":12},
                   {"name":"Header","type":"linear","leds_min":0,"leds_max":60,"leds_count":5},
                   {"name":"Dot","type":"single","leds_min":1,"leds_max":1,"leds_count":1},
                   {"name":"Grid","type":"matrix","leds_min":4,"leds_max":4,"leds_count":4,
                    "matrix_width":2,"matrix_height":2,"matrix_map":[[0,1],[2,3]]},
                   {"name":"Bad grid","type":"matrix","leds_min":4,"leds_max":4,"leds_count":4,
                    "matrix_width":2,"matrix_height":2,"matrix_map":[[0,1],[2]]},
                   {"name":"No map","type":"matrix","leds_min":4,"leds_max":4,"leds_count":4},
                   {"name":"Odd","type":"blob","leds_min":1,"leds_max":1,"leds_count":1},
                   {"name":"Incomplete","type":"linear"}
                 ]},
                {"DeviceName":"Missing zones","DeviceType":"gpu"}
            ]}"#,
        );
        let devices = devices_from_settings(&settings);

        assert_eq!(devices.len(), 1);
        let info = devices[0].info();
        assert_eq!(info.id, "debug:custom:0");
        assert_eq!(info.kind, DeviceKind::Cooler);
        assert_eq!(info.location, "here");

        let names: Vec<&str> = info.zones.iter().map(|zone| zone.name.as_str()).collect();
        assert_eq!(names, ["Ring", "Header", "Dot", "Grid"]);
        assert_eq!(info.zones[1], ZoneInfo::resizable("Header", 5, 0, 60));
        assert_eq!(info.led_count(), 12 + 5 + 1 + 4);
    }

    #[test]
    fn virtual_devices_keep_colours_and_resize() {
        let mut device = devices_from_settings(&parse(
            r#"{"devices":[{"single":false,"linear":false,"resizable":true}]}"#,
        ))
        .remove(0);

        assert_eq!(device.info().led_count(), 0);
        device.resize_zone(0, 3).unwrap();
        assert_eq!(device.info().led_count(), 3);
        assert!(device.resize_zone(0, 101).is_err());
        assert!(device.resize_zone(1, 1).is_err());

        let colors = [Rgb::new(1, 2, 3); 3];
        device.set_colors(&colors).unwrap();
        assert_eq!(device.colors, colors);
        assert!(device.set_colors(&colors[..2]).is_err());

        let mut fixed = devices_from_settings(&parse(r#"{"devices":[{}]}"#)).remove(0);
        assert!(fixed.resize_zone(0, 2).is_err());
    }

    #[test]
    fn no_settings_means_no_devices() {
        assert!(devices_from_settings(&parse("{}")).is_empty());
    }
}
