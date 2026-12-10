// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The configuration file (JSON, schema version 1) and applying it.
//!
//! ```json
//! {
//!   "version": 1,
//!   "devices": [
//!     {
//!       "id": "smbus:SMBus PIIX4 adapter port 0 at 0b00:0x71",
//!       "name": "ENE DRAM",
//!       "enabled": true,
//!       "colors": ["00ff00", "00ff00"],
//!       "zone_sizes": []
//!     },
//!     {
//!       "id": "i2c-pci:10de:2b85:19da:1761:0x4b",
//!       "name": "ZOTAC GAMING GeForce RTX 5090 SOLID OC",
//!       "enabled": true,
//!       "colors": ["ff0000"],
//!       "zone_sizes": [],
//!       "options": { "lighting_source": "card" },
//!       "mode": { "name": "Breathing", "speed": 2, "color_mode": "per-led" }
//!     },
//!     {
//!       "id": "hid:048d:5711:usb-0000:0d:00.0-6",
//!       "name": "X870 AORUS ELITE WIFI7",
//!       "enabled": true,
//!       "colors": ["0000ff"],
//!       "zone_sizes": [],
//!       "mode": { "name": "Color Cycle", "speed": 1 },
//!       "zone_modes": [null, { "name": "Static", "colors": ["ffffff"] }]
//!     }
//!   ],
//!   "disabled_drivers": ["wooting"],
//!   "enabled_drivers": [],
//!   "endpoints": {
//!     "nanoleaf": [{ "ip": "192.168.1.50", "port": 16021, "auth_token": "..." }]
//!   },
//!   "settings": {
//!     "qmk": { "devices": [] }
//!   }
//! }
//! ```
//!
//! `colors` holds one colour per LED, zones concatenated; when there are
//! fewer colours than LEDs the last one repeats, extra ones are ignored.
//! `zone_sizes` is empty (keep the device's sizes) or holds one LED count
//! per zone; entries for zones that cannot be resized are ignored.
//! `options` (left out when empty) holds wanted values of the device's
//! [`crate::DeviceOption`]s; [`apply`] writes one only when the device
//! reports a different value, and sends no colours while the device's LEDs
//! follow another controller ([`crate::Device::external_control`]).
//! `mode` (left out when unset) picks one of the device's lighting modes by
//! its OpenRGB name ([`crate::Device::modes`]) and the parameters the user
//! set (`speed`, `brightness`, `direction`, `color_mode`, `colors`, all
//! optional; the mode's own defaults fill the gaps, see
//! [`crate::mode::ModeInfo::settings`]). Without `mode` the colours are shown
//! as before ([`crate::Device::set_colors`]). `zone_modes` (left out when
//! empty) holds one entry per zone for devices with zone-specific modes,
//! `null` for zones that follow the device. [`apply_modes`] runs the device
//! mode with the per-LED `colors`, then the zone modes; a mode name the
//! device does not have is reported and the colours are shown instead. A
//! mode with colours of its own takes them from the entry's `colors` when
//! its `colors` are not set ([`crate::mode::ModeInfo::seed_choice`]).
//! Parameters outside what the mode offers are clamped or ignored and
//! reported as warnings ([`mode_warnings`]); members of a `mode` object or a
//! `zone_modes` entry that this version does not know are kept on load,
//! written back on save ([`ModeExtras`]) and reported as warnings too.
//! `disabled_drivers` lists drivers that are not run. Drivers in
//! [`crate::drivers::DEFAULT_DISABLED`] (Wooting, which users drive with
//! Wootility) are off unless listed in `enabled_drivers`.
//! `endpoints` holds, per driver name, a list of devices the driver cannot
//! discover by itself (network lamps, serial LED strips); `settings` holds
//! one free-form value per driver name. Drivers read both through
//! [`crate::DetectContext::endpoints`] and [`crate::DetectContext::settings`].
//! Unknown top-level keys are kept on load and written back on save, so
//! older versions do not drop sections that newer ones added.

use std::env;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::thread::sleep;
use std::time::{Duration, Instant};

use crate::device::{Device, Rgb};
use crate::error::Error;
use crate::hid;
use crate::id::{self, DeviceId};
use crate::json::{self, Value};
use crate::mode::{find_mode, ColorMode, Direction, ModeChoice, ModeInfo};
use crate::serial;
use crate::smbus;
use crate::usb;

pub const CONFIG_VERSION: u32 = 1;

/// Read by the boot service.
pub const SYSTEM_CONFIG_PATH: &str = "/etc/bootrgb/config.json";

/// Settings of `bootrgb sync` (shell-style `KEY=value`).
pub const SYNC_SETTINGS_PATH: &str = "/etc/default/bootrgb";

/// The boot configuration, `/etc/bootrgb/config.json`.
pub fn system_config_path() -> PathBuf {
    PathBuf::from(SYSTEM_CONFIG_PATH)
}

/// The current user's configuration (edited by the GUI):
/// `$XDG_CONFIG_HOME/bootrgb/config.json`, else
/// `~/.config/bootrgb/config.json`.
pub fn user_config_path() -> Option<PathBuf> {
    if let Some(dir) = env::var_os("XDG_CONFIG_HOME").map(PathBuf::from) {
        if dir.is_absolute() {
            return Some(dir.join("bootrgb/config.json"));
        }
    }

    env::var_os("HOME")
        .map(PathBuf::from)
        .filter(|home| home.is_absolute())
        .map(|home| user_config_path_in(&home))
}

/// `<home>/.config/bootrgb/config.json`, for `bootrgb sync`.
pub fn user_config_path_in(home: &Path) -> PathBuf {
    home.join(".config/bootrgb/config.json")
}

/// Settings for one device.
#[derive(Clone, Debug, PartialEq)]
pub struct DeviceConfig {
    pub id: String,
    /// Name at the time of saving, so the file is readable by humans.
    pub name: String,
    pub enabled: bool,
    pub colors: Vec<Rgb>,
    pub zone_sizes: Vec<usize>,
    /// Wanted option values (`lighting_source` = `card`), see
    /// [`crate::DeviceOption`].
    pub options: Vec<(String, String)>,
    /// The lighting mode of the whole device ([`crate::Device::modes`]);
    /// `None` shows `colors` the way it always did
    /// ([`crate::Device::set_colors`]).
    pub mode: Option<ModeChoice>,
    /// One entry per zone for devices with zone-specific modes
    /// ([`crate::Device::zone_modes`]); `None` (or a missing entry) means
    /// the zone follows the device. Empty for most devices.
    pub zone_modes: Vec<Option<ModeChoice>>,
    /// Members of `mode` and of the `zone_modes` entries this version does
    /// not know, written back unchanged.
    pub mode_extras: ModeExtras,
}

/// Members of a device entry's `mode` object and `zone_modes` entries that
/// this version does not know. Like unknown top-level keys they are kept on
/// load and written back on save (next to their mode, so they go when it
/// goes), and [`apply_modes`] warns about them.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ModeExtras {
    /// Unknown members of `mode`.
    pub mode: Vec<(String, Value)>,
    /// Per zone, the unknown members of its `zone_modes` entry; no trailing
    /// empty entries.
    pub zones: Vec<Vec<(String, Value)>>,
}

impl ModeExtras {
    pub fn is_empty(&self) -> bool {
        self.mode.is_empty() && self.zones.is_empty()
    }

    /// The unknown members of zone `zone`'s entry.
    pub fn zone(&self, zone: usize) -> &[(String, Value)] {
        self.zones.get(zone).map_or(&[], Vec::as_slice)
    }

    /// Replaces the unknown members of zone `zone`'s entry.
    pub fn set_zone(&mut self, zone: usize, members: Vec<(String, Value)>) {
        if self.zones.len() <= zone {
            self.zones.resize(zone + 1, Vec::new());
        }
        self.zones[zone] = members;
        while self.zones.last().is_some_and(Vec::is_empty) {
            self.zones.pop();
        }
    }
}

impl DeviceConfig {
    pub fn new(id: impl Into<String>, name: impl Into<String>, colors: Vec<Rgb>) -> DeviceConfig {
        DeviceConfig {
            id: id.into(),
            name: name.into(),
            enabled: true,
            colors,
            zone_sizes: Vec::new(),
            options: Vec::new(),
            mode: None,
            zone_modes: Vec::new(),
            mode_extras: ModeExtras::default(),
        }
    }

    /// The mode configured for zone `zone`, `None` when it follows the
    /// device.
    pub fn zone_mode(&self, zone: usize) -> Option<&ModeChoice> {
        self.zone_modes.get(zone).and_then(Option::as_ref)
    }

    /// Sets (or with `None` clears) the mode of zone `zone`; the list grows
    /// as needed and loses trailing empty entries. Clearing it drops the
    /// unknown members of its entry too.
    pub fn set_zone_mode(&mut self, zone: usize, mode: Option<ModeChoice>) {
        if mode.is_none() {
            self.mode_extras.set_zone(zone, Vec::new());
        }
        if self.zone_modes.len() <= zone {
            self.zone_modes.resize(zone + 1, None);
        }
        self.zone_modes[zone] = mode;
        while self.zone_modes.last().is_some_and(Option::is_none) {
            self.zone_modes.pop();
        }
    }

    /// The wanted value of option `key`.
    pub fn option(&self, key: &str) -> Option<&str> {
        self.options
            .iter()
            .find(|(known, _)| known == key)
            .map(|(_, value)| value.as_str())
    }

    /// Sets the wanted value of option `key`, keeping the order of the others.
    pub fn set_option(&mut self, key: &str, value: &str) {
        match self.options.iter_mut().find(|(known, _)| known == key) {
            Some((_, known)) => *known = value.to_string(),
            None => self.options.push((key.to_string(), value.to_string())),
        }
    }

    /// Exactly `led_count` colours: the last colour repeats, extra ones are
    /// dropped; empty when no colours are configured.
    pub fn colors_for(&self, led_count: usize) -> Vec<Rgb> {
        match self.colors.last() {
            None => Vec::new(),
            Some(&last) => (0..led_count)
                .map(|led| self.colors.get(led).copied().unwrap_or(last))
                .collect(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Config {
    pub devices: Vec<DeviceConfig>,
    /// [`crate::Driver::name`]s that are not run at all.
    pub disabled_drivers: Vec<String>,
    /// Drivers of [`crate::drivers::DEFAULT_DISABLED`] the user switched on.
    pub enabled_drivers: Vec<String>,
    /// Per driver name, the JSON list of configured endpoints.
    pub endpoints: Vec<(String, Value)>,
    /// Per driver name, a free-form JSON value.
    pub settings: Vec<(String, Value)>,
    /// Unknown top-level members, written back unchanged.
    pub extra: Vec<(String, Value)>,
}

impl Default for Config {
    /// An empty configuration with the default-disabled drivers listed in
    /// `disabled_drivers`, so front ends show them switched off.
    fn default() -> Config {
        Config {
            devices: Vec::new(),
            disabled_drivers: crate::drivers::DEFAULT_DISABLED
                .iter()
                .map(|name| name.to_string())
                .collect(),
            enabled_drivers: Vec::new(),
            endpoints: Vec::new(),
            settings: Vec::new(),
            extra: Vec::new(),
        }
    }
}

/// The top-level members [`Config`] parses itself.
const KNOWN_KEYS: [&str; 6] = [
    "version",
    "devices",
    "disabled_drivers",
    "enabled_drivers",
    "endpoints",
    "settings",
];

fn driver_map(value: Option<&Value>, what: &str) -> Result<Vec<(String, Value)>, Error> {
    match value {
        None => Ok(Vec::new()),
        Some(value) => value
            .as_object()
            .map(<[(String, Value)]>::to_vec)
            .ok_or_else(|| Error::config(format!("`{what}` must be an object"))),
    }
}

fn string_list(value: Option<&Value>, what: &str) -> Result<Vec<String>, Error> {
    let Some(value) = value else {
        return Ok(Vec::new());
    };

    value
        .as_array()
        .ok_or_else(|| Error::config(format!("`{what}` must be a list")))?
        .iter()
        .map(|item| {
            item.as_str()
                .map(str::to_string)
                .ok_or_else(|| Error::config(format!("`{what}` must hold strings")))
        })
        .collect()
}

fn parse_device(value: &Value) -> Result<DeviceConfig, Error> {
    let id = value
        .get("id")
        .and_then(Value::as_str)
        .filter(|id| !id.is_empty())
        .ok_or_else(|| Error::config("a device has no `id`"))?
        .to_string();

    let enabled = match value.get("enabled") {
        None => true,
        Some(flag) => flag
            .as_bool()
            .ok_or_else(|| Error::config(format!("{id}: `enabled` must be true or false")))?,
    };

    let colors = string_list(value.get("colors"), "colors")?
        .iter()
        .map(|text| {
            Rgb::parse(text)
                .ok_or_else(|| Error::config(format!("{id}: `{text}` is not an RRGGBB colour")))
        })
        .collect::<Result<Vec<Rgb>, Error>>()?;

    let zone_sizes = match value.get("zone_sizes") {
        None => Vec::new(),
        Some(list) => list
            .as_array()
            .ok_or_else(|| Error::config(format!("{id}: `zone_sizes` must be a list")))?
            .iter()
            .map(|item| match item.as_f64() {
                Some(size) if size >= 0.0 && size.fract() == 0.0 && size <= 65_535.0 => {
                    Ok(size as usize)
                }
                _ => Err(Error::config(format!(
                    "{id}: zone sizes must be whole numbers"
                ))),
            })
            .collect::<Result<Vec<usize>, Error>>()?,
    };

    let options = match value.get("options") {
        None => Vec::new(),
        Some(map) => map
            .as_object()
            .ok_or_else(|| Error::config(format!("{id}: `options` must be an object")))?
            .iter()
            .map(|(key, value)| {
                value
                    .as_str()
                    .map(|value| (key.clone(), value.to_string()))
                    .ok_or_else(|| Error::config(format!("{id}: option `{key}` must be a string")))
            })
            .collect::<Result<Vec<(String, String)>, Error>>()?,
    };

    let (mode, zone_modes, mode_extras) = read_modes(value, &id)?;

    Ok(DeviceConfig {
        name: value
            .get("name")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string(),
        id,
        enabled,
        colors,
        zone_sizes,
        options,
        mode,
        zone_modes,
        mode_extras,
    })
}

/// A device entry's `mode`, its `zone_modes` and the members of their
/// objects this version does not know, as [`read_modes`] returns them.
pub type EntryModes = (Option<ModeChoice>, Vec<Option<ModeChoice>>, ModeExtras);

/// The `mode` and `zone_modes` members of the device object `object`, read
/// the way a configuration entry stores them, with the members of the mode
/// objects this version does not know. `owner` names the entry in error
/// messages. For front ends that keep modes in files of their own.
pub fn read_modes(object: &Value, owner: &str) -> Result<EntryModes, Error> {
    let mut extras = ModeExtras::default();

    let mode = match object.get("mode") {
        None | Some(Value::Null) => None,
        Some(mode) => {
            let (choice, unknown) = parse_mode(mode, owner, "mode")?;
            extras.mode = unknown;
            Some(choice)
        }
    };

    let mut zone_modes = Vec::new();
    if let Some(list) = object
        .get("zone_modes")
        .filter(|list| **list != Value::Null)
    {
        let list = list
            .as_array()
            .ok_or_else(|| Error::config(format!("{owner}: `zone_modes` must be a list")))?;

        for (zone, item) in list.iter().enumerate() {
            zone_modes.push(match item {
                Value::Null => None,
                item => {
                    let (choice, unknown) =
                        parse_mode(item, owner, &format!("zone_modes[{zone}]"))?;
                    extras.set_zone(zone, unknown);
                    Some(choice)
                }
            });
        }
    }

    Ok((mode, zone_modes, extras))
}

/// Appends `mode` and `zone_modes` to the members of a device object the
/// way [`Config::to_value`] writes them (each left out when empty), with the
/// unknown members of `extras` next to their mode. The inverse of
/// [`read_modes`].
pub fn write_modes(
    members: &mut Vec<(String, Value)>,
    mode: Option<&ModeChoice>,
    zone_modes: &[Option<ModeChoice>],
    extras: &ModeExtras,
) {
    if let Some(mode) = mode {
        members.push(("mode".into(), mode_to_value(mode, &extras.mode)));
    }

    if zone_modes.iter().any(Option::is_some) {
        members.push((
            "zone_modes".into(),
            Value::Array(
                zone_modes
                    .iter()
                    .enumerate()
                    .map(|(zone, mode)| {
                        mode.as_ref()
                            .map_or(Value::Null, |mode| mode_to_value(mode, extras.zone(zone)))
                    })
                    .collect(),
            ),
        ));
    }
}

/// The members of a mode object that [`parse_mode`] reads.
const MODE_KEYS: [&str; 6] = [
    "name",
    "speed",
    "brightness",
    "direction",
    "color_mode",
    "colors",
];

/// `{"name": "Breathing", "speed": 2, "brightness": 100, "direction":
/// "right", "color_mode": "per-led", "colors": ["ff0000"]}`; everything but
/// `name` is optional. The members it does not know come back as well.
fn parse_mode(
    value: &Value,
    id: &str,
    what: &str,
) -> Result<(ModeChoice, Vec<(String, Value)>), Error> {
    let problem = |message: String| Error::config(format!("{id}: `{what}` {message}"));

    let Some(members) = value.as_object() else {
        return Err(problem("must be an object".into()));
    };
    let unknown = members
        .iter()
        .filter(|(key, _)| !MODE_KEYS.contains(&key.as_str()))
        .cloned()
        .collect();

    let name = value
        .get("name")
        .and_then(Value::as_str)
        .filter(|name| !name.trim().is_empty())
        .ok_or_else(|| problem("needs a `name`".into()))?
        .to_string();

    let number = |key: &str| match value.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(item) => match item.as_f64() {
            Some(number) if number >= 0.0 && number.fract() == 0.0 && number <= u32::MAX as f64 => {
                Ok(Some(number as u32))
            }
            _ => Err(problem(format!("`{key}` must be a whole number"))),
        },
    };

    let direction = match value.get("direction") {
        None | Some(Value::Null) => None,
        Some(item) => Some(
            item.as_str()
                .and_then(Direction::parse)
                .ok_or_else(|| problem("has an unknown `direction`".into()))?,
        ),
    };

    let color_mode = match value.get("color_mode") {
        None | Some(Value::Null) => None,
        Some(item) => Some(
            item.as_str()
                .and_then(ColorMode::parse)
                .ok_or_else(|| problem("has an unknown `color_mode`".into()))?,
        ),
    };

    let colors = match value.get("colors") {
        None | Some(Value::Null) => None,
        Some(list) => Some(
            list.as_array()
                .ok_or_else(|| problem("`colors` must be a list".into()))?
                .iter()
                .map(|item| {
                    item.as_str()
                        .and_then(Rgb::parse)
                        .ok_or_else(|| problem("`colors` must hold RRGGBB colours".into()))
                })
                .collect::<Result<Vec<Rgb>, Error>>()?,
        ),
    };

    let choice = ModeChoice {
        name,
        speed: number("speed")?,
        brightness: number("brightness")?,
        direction,
        color_mode,
        colors,
    };

    Ok((choice, unknown))
}

/// The JSON form of `choice` followed by the unknown members `extra`;
/// parameters left to the mode's defaults are left out.
fn mode_to_value(choice: &ModeChoice, extra: &[(String, Value)]) -> Value {
    let mut members = vec![("name".into(), Value::String(choice.name.clone()))];

    if let Some(speed) = choice.speed {
        members.push(("speed".into(), Value::Number(f64::from(speed))));
    }
    if let Some(brightness) = choice.brightness {
        members.push(("brightness".into(), Value::Number(f64::from(brightness))));
    }
    if let Some(direction) = choice.direction {
        members.push(("direction".into(), Value::String(direction.as_str().into())));
    }
    if let Some(color_mode) = choice.color_mode {
        members.push((
            "color_mode".into(),
            Value::String(color_mode.as_str().into()),
        ));
    }
    if let Some(colors) = &choice.colors {
        members.push((
            "colors".into(),
            Value::Array(
                colors
                    .iter()
                    .map(|color| Value::String(color.to_hex()))
                    .collect(),
            ),
        ));
    }
    members.extend(
        extra
            .iter()
            .filter(|(key, _)| !MODE_KEYS.contains(&key.as_str()))
            .cloned(),
    );

    Value::Object(members)
}

impl Config {
    pub fn parse(text: &str) -> Result<Config, Error> {
        let root = json::parse(text).map_err(Error::Config)?;

        let version = root
            .get("version")
            .and_then(Value::as_f64)
            .ok_or_else(|| Error::config("no `version` number"))?;

        if version != f64::from(CONFIG_VERSION) {
            return Err(Error::config(format!(
                "configuration version {version} is not supported (expected {CONFIG_VERSION})"
            )));
        }

        let mut devices: Vec<DeviceConfig> = Vec::new();

        if let Some(list) = root.get("devices") {
            for item in list
                .as_array()
                .ok_or_else(|| Error::config("`devices` must be a list"))?
            {
                let device = parse_device(item)?;

                if devices.iter().any(|known| known.id == device.id) {
                    return Err(Error::config(format!(
                        "device `{}` is listed twice",
                        device.id
                    )));
                }

                devices.push(device);
            }
        }

        let disabled_drivers = match root.get("disabled_drivers") {
            None => Config::default().disabled_drivers,
            some => string_list(some, "disabled_drivers")?,
        };

        // `endpoints` and `settings` only matter to some drivers; a section
        // in the wrong shape must not stop the boot colours. It is kept
        // verbatim (with the unknown keys) and the drivers see nothing. A
        // driver entry that is not a list is kept too; the drivers and the
        // GUI ignore it.
        let mut kept_raw: Vec<&str> = Vec::new();
        let mut lenient_map = |key: &'static str| match driver_map(root.get(key), key) {
            Ok(map) => map,
            Err(_) => {
                kept_raw.push(key);
                Vec::new()
            }
        };
        let endpoints = lenient_map("endpoints");
        let settings = lenient_map("settings");

        let extra = root
            .as_object()
            .unwrap_or(&[])
            .iter()
            .filter(|(key, _)| {
                !KNOWN_KEYS.contains(&key.as_str()) || kept_raw.contains(&key.as_str())
            })
            .cloned()
            .collect();

        Ok(Config {
            devices,
            disabled_drivers,
            enabled_drivers: string_list(root.get("enabled_drivers"), "enabled_drivers")?,
            endpoints,
            settings,
            extra,
        })
    }

    pub fn to_value(&self) -> Value {
        let devices = self
            .devices
            .iter()
            .map(|device| {
                let mut members = vec![
                    ("id".into(), Value::String(device.id.clone())),
                    ("name".into(), Value::String(device.name.clone())),
                    ("enabled".into(), Value::Bool(device.enabled)),
                    (
                        "colors".into(),
                        Value::Array(
                            device
                                .colors
                                .iter()
                                .map(|color| Value::String(color.to_hex()))
                                .collect(),
                        ),
                    ),
                    (
                        "zone_sizes".into(),
                        Value::Array(
                            device
                                .zone_sizes
                                .iter()
                                .map(|&size| Value::Number(size as f64))
                                .collect(),
                        ),
                    ),
                ];

                if !device.options.is_empty() {
                    members.push((
                        "options".into(),
                        Value::Object(
                            device
                                .options
                                .iter()
                                .map(|(key, value)| (key.clone(), Value::String(value.clone())))
                                .collect(),
                        ),
                    ));
                }

                write_modes(
                    &mut members,
                    device.mode.as_ref(),
                    &device.zone_modes,
                    &device.mode_extras,
                );

                Value::Object(members)
            })
            .collect();

        let strings =
            |list: &[String]| Value::Array(list.iter().cloned().map(Value::String).collect());
        let mut members = vec![
            ("version".into(), Value::Number(f64::from(CONFIG_VERSION))),
            ("devices".into(), Value::Array(devices)),
            ("disabled_drivers".into(), strings(&self.disabled_drivers)),
        ];

        if !self.enabled_drivers.is_empty() {
            members.push(("enabled_drivers".into(), strings(&self.enabled_drivers)));
        }
        if !self.endpoints.is_empty() {
            members.push(("endpoints".into(), Value::Object(self.endpoints.clone())));
        }
        if !self.settings.is_empty() {
            members.push(("settings".into(), Value::Object(self.settings.clone())));
        }

        // A malformed section kept verbatim yields to new parsed content
        members.extend(
            self.extra
                .iter()
                .filter(|(key, _)| !members.iter().any(|(known, _)| known == key))
                .cloned()
                .collect::<Vec<_>>(),
        );
        Value::Object(members)
    }

    /// Pretty-printed JSON text.
    pub fn to_json(&self) -> String {
        self.to_value().to_json_pretty()
    }

    pub fn load(path: &Path) -> Result<Config, Error> {
        let text = fs::read_to_string(path)
            .map_err(|err| Error::io(format!("cannot read {}", path.display()), err))?;
        Config::parse(&text).map_err(|err| Error::config(format!("{}: {err}", path.display())))
    }

    /// Writes the file atomically (temporary file, fsync, rename), creating
    /// the parent directory if needed.
    pub fn save(&self, path: &Path) -> Result<(), Error> {
        write_atomically(path, &self.to_json())
    }

    pub fn device(&self, id: &str) -> Option<&DeviceConfig> {
        self.devices.iter().find(|device| device.id == id)
    }

    pub fn device_mut(&mut self, id: &str) -> Option<&mut DeviceConfig> {
        self.devices.iter_mut().find(|device| device.id == id)
    }

    /// Replaces the entry with the same id, or appends a new one.
    pub fn set_device(&mut self, device: DeviceConfig) {
        match self.device_mut(&device.id) {
            Some(known) => *known = device,
            None => self.devices.push(device),
        }
    }

    /// Whether driver `name` is not run: listed in `disabled_drivers`, or
    /// disabled by default and not listed in `enabled_drivers`.
    pub fn is_driver_disabled(&self, name: &str) -> bool {
        self.disabled_drivers
            .iter()
            .any(|disabled| disabled == name)
            || (crate::drivers::DEFAULT_DISABLED.contains(&name)
                && !self.enabled_drivers.iter().any(|enabled| enabled == name))
    }

    /// Switches driver `name` on or off, keeping `disabled_drivers` and
    /// `enabled_drivers` consistent.
    pub fn set_driver_enabled(&mut self, name: &str, enabled: bool) {
        self.disabled_drivers.retain(|known| known != name);
        self.enabled_drivers.retain(|known| known != name);

        if !enabled {
            self.disabled_drivers.push(name.to_string());
        } else if crate::drivers::DEFAULT_DISABLED.contains(&name) {
            self.enabled_drivers.push(name.to_string());
        }
    }

    /// Every driver name that is not run: `disabled_drivers` plus the
    /// default-disabled drivers that were not switched on.
    pub fn effective_disabled_drivers(&self) -> Vec<String> {
        let mut disabled = self.disabled_drivers.clone();

        for &name in crate::drivers::DEFAULT_DISABLED {
            if self.is_driver_disabled(name) && !disabled.iter().any(|known| known == name) {
                disabled.push(name.to_string());
            }
        }

        disabled
    }

    /// The configured endpoints of `driver` (empty when there are none).
    pub fn endpoints(&self, driver: &str) -> &[Value] {
        self.endpoints
            .iter()
            .find(|(name, _)| name == driver)
            .and_then(|(_, list)| list.as_array())
            .unwrap_or(&[])
    }

    /// The settings value of `driver`.
    pub fn settings(&self, driver: &str) -> Option<&Value> {
        self.settings
            .iter()
            .find(|(name, _)| name == driver)
            .map(|(_, value)| value)
    }
}

/// Writes `text` to `path` atomically, creating the parent directory.
pub fn write_atomically(path: &Path, text: &str) -> Result<(), Error> {
    if let Some(parent) = path
        .parent()
        .filter(|parent| !parent.as_os_str().is_empty())
    {
        fs::create_dir_all(parent)
            .map_err(|err| Error::io(format!("cannot create {}", parent.display()), err))?;
    }

    let mut temporary = path.as_os_str().to_owned();
    temporary.push(format!(".tmp{}", std::process::id()));
    let temporary = PathBuf::from(temporary);

    let result = (|| -> std::io::Result<()> {
        let mut file = fs::File::create(&temporary)?;
        file.write_all(text.as_bytes())?;
        file.sync_all()?;
        fs::rename(&temporary, path)
    })();

    result.map_err(|err| {
        let _ = fs::remove_file(&temporary);
        Error::io(format!("cannot write {}", path.display()), err)
    })
}

/// What [`apply`] did.
#[derive(Debug, Default)]
pub struct ApplyReport {
    /// Devices whose colours or lighting modes were set.
    pub applied: Vec<String>,
    /// Configured devices that are disabled.
    pub disabled: Vec<String>,
    /// Enabled configured devices that were not detected.
    pub missing: Vec<String>,
    /// Detected devices without an entry in the configuration.
    pub unconfigured: Vec<String>,
    /// Devices where resizing, setting an option, colours or a mode failed,
    /// or whose configured mode the device does not have (one entry per
    /// problem).
    pub failed: Vec<(String, Error)>,
    /// Options written, as `<id>: <key> = <value>`.
    pub options_set: Vec<String>,
    /// Devices whose colours were not sent, with the reason (their LEDs
    /// follow another controller).
    pub skipped: Vec<(String, String)>,
    /// Lighting modes set, as `<id>: mode = <name>` for the device mode and
    /// `<id> zone <n>: mode = <name>` for a zone mode.
    pub modes_set: Vec<String>,
    /// Configured modes that were not sent, with the reason: as
    /// (`<id> zone <n>`, reason) when the device mode covers the whole
    /// device, and as (`<id>`, reason) for an entry left alone because the
    /// firmware keeps its modes itself ([`apply_found`] without
    /// `resend_saved`).
    pub modes_skipped: Vec<(String, String)>,
    /// Configured mode parameters that were clamped or ignored, and unknown
    /// members of mode objects ([`mode_warnings`]), as (`<id>`, warning).
    /// They do not make the apply fail.
    pub warnings: Vec<(String, String)>,
}

impl ApplyReport {
    pub fn is_success(&self) -> bool {
        self.failed.is_empty() && self.missing.is_empty()
    }
}

/// Applies the configuration to detected devices: for every enabled device
/// entry, first resizes zones, then writes the options whose value differs
/// from what the device reports, then sets the colours or the configured
/// lighting modes ([`apply_modes`]). Disabled devices and devices without
/// colours or modes are left alone, and so are the colours and modes of a
/// device whose LEDs follow another controller.
pub fn apply(config: &Config, devices: &mut [Box<dyn Device>]) -> ApplyReport {
    apply_entries(config, devices, true, true)
}

/// [`apply`] for a part of the detected devices (one driver's, during
/// detection), as the boot service runs it: entries whose device is not
/// among `devices` are left out of the report instead of being counted as
/// missing.
///
/// Without `resend_saved`, an entry with a configured mode that the
/// firmware stores itself on every change
/// ([`crate::mode::ModeFlags::AUTOMATIC_SAVE`], see [`saved_modes`]) is
/// left alone and reported in [`ApplyReport::modes_skipped`]: the device
/// already shows that mode after a restart, and sending it again would
/// rewrite its flash or onboard profile at every boot. Its colours are
/// not sent either, since they would replace the stored mode.
pub fn apply_found(
    config: &Config,
    devices: &mut [Box<dyn Device>],
    resend_saved: bool,
) -> ApplyReport {
    apply_entries(config, devices, false, resend_saved)
}

fn apply_entries(
    config: &Config,
    devices: &mut [Box<dyn Device>],
    report_missing: bool,
    resend_saved: bool,
) -> ApplyReport {
    let mut report = ApplyReport::default();

    for device in devices.iter() {
        if config.device(&device.info().id).is_none() {
            report.unconfigured.push(device.info().id.clone());
        }
    }

    for entry in &config.devices {
        let Some(device) = devices
            .iter_mut()
            .find(|device| device.info().id == entry.id)
        else {
            if !report_missing {
                continue;
            }

            if entry.enabled {
                report.missing.push(entry.id.clone());
            } else {
                report.disabled.push(entry.id.clone());
            }
            continue;
        };

        if !entry.enabled {
            report.disabled.push(entry.id.clone());
            continue;
        }

        if let Err(err) = resize_zones(&mut **device, &entry.zone_sizes) {
            report.failed.push((entry.id.clone(), err));
            continue;
        }

        // A failed option is reported; the colours are still tried.
        for (key, value) in &entry.options {
            match apply_option(&mut **device, key, value) {
                Ok(true) => report
                    .options_set
                    .push(format!("{}: {key} = {value}", entry.id)),
                Ok(false) => {}
                Err(err) => report.failed.push((entry.id.clone(), err)),
            }
        }

        if let Some(reason) = device.external_control() {
            report.skipped.push((entry.id.clone(), reason));
            continue;
        }

        if !resend_saved {
            let saved = saved_modes(&**device, entry);
            if !saved.is_empty() {
                report.modes_skipped.push((
                    entry.id.clone(),
                    format!(
                        "nothing sent: the firmware keeps {} itself (`bootrgb apply --force` \
                         sends it again)",
                        saved.join(", ")
                    ),
                ));
                continue;
            }
        }

        let lighting = apply_modes(&mut **device, entry);

        if lighting.sent {
            report.applied.push(entry.id.clone());
        }
        if let Some(mode) = &lighting.mode {
            report
                .modes_set
                .push(format!("{}: mode = {mode}", entry.id));
        }
        for (zone, mode) in &lighting.zone_modes {
            report
                .modes_set
                .push(format!("{} zone {zone}: mode = {mode}", entry.id));
        }
        for (zone, reason) in lighting.skipped {
            report
                .modes_skipped
                .push((format!("{} zone {zone}", entry.id), reason));
        }
        report.failed.extend(
            lighting
                .errors
                .into_iter()
                .map(|err| (entry.id.clone(), err)),
        );
        report.warnings.extend(
            lighting
                .warnings
                .into_iter()
                .map(|warning| (entry.id.clone(), warning)),
        );
    }

    report
}

/// Resizes the resizable zones of `device` to `sizes` (one LED count per
/// zone, as [`DeviceConfig::zone_sizes`] holds them); fixed zones,
/// unchanged sizes and entries past the last zone are skipped. Stops at the
/// first error.
pub fn resize_zones(device: &mut dyn Device, sizes: &[usize]) -> Result<(), Error> {
    for (zone, &size) in sizes.iter().enumerate() {
        let Some(info) = device.info().zones.get(zone) else {
            break;
        };

        if info.resizable.is_none() || info.led_count == size {
            continue;
        }

        guarded("resizing a zone", || device.resize_zone(zone, size))?;
    }

    Ok(())
}

/// What is wrong with `entry`'s configured modes on `device` that does not
/// stop them, one message per problem: parameters that
/// [`ModeInfo::settings`] clamps or ignores ([`ModeInfo::check_choice`]) and
/// members of the mode objects this version does not know
/// ([`DeviceConfig::mode_extras`]). Mode names the device does not have are
/// left to [`apply_modes`], which reports them as errors. No I/O.
pub fn mode_warnings(device: &dyn Device, entry: &DeviceConfig) -> Vec<String> {
    let mut warnings = Vec::new();
    let mut check =
        |prefix: &str, modes: &[ModeInfo], choice: &ModeChoice, extra: &[(String, Value)]| {
            if let Some(index) = find_mode(modes, &choice.name) {
                for problem in modes[index].check_choice(choice) {
                    warnings.push(format!("{prefix}: {problem}"));
                }
            }
            for (key, _) in extra {
                warnings.push(format!(
                    "{prefix}: unknown key `{key}` (ignored, kept in the file)"
                ));
            }
        };

    if let Some(choice) = &entry.mode {
        check("mode", &device.modes(), choice, &entry.mode_extras.mode);
    }

    for (zone, choice) in entry.zone_modes.iter().enumerate() {
        let Some(choice) = choice else {
            continue;
        };
        let (prefix, modes) = match device.info().zones.get(zone) {
            Some(info) => (
                format!("zone {zone} ({}) mode", info.name),
                device.zone_modes(zone),
            ),
            None => (format!("zone {zone} mode"), Vec::new()),
        };
        check(&prefix, &modes, choice, entry.mode_extras.zone(zone));
    }

    warnings
}

/// The configured modes of `entry` (device mode and zone modes) that the
/// firmware stores itself on every change
/// ([`crate::mode::ModeFlags::AUTOMATIC_SAVE`]), as `` `name` `` and
/// `` `name` (zone n) ``. Modes the device does not have are left out.
pub fn saved_modes(device: &dyn Device, entry: &DeviceConfig) -> Vec<String> {
    let mut saved = Vec::new();

    if let Some(choice) = &entry.mode {
        let modes = device.modes();
        if let Some(index) = find_mode(&modes, &choice.name) {
            if modes[index].saves_automatically() {
                saved.push(format!("`{}`", modes[index].name));
            }
        }
    }
    for (zone, choice) in entry.zone_modes.iter().enumerate() {
        let Some(choice) = choice else {
            continue;
        };
        let modes = device.zone_modes(zone);
        if let Some(index) = find_mode(&modes, &choice.name) {
            if modes[index].saves_automatically() {
                saved.push(format!("`{}` (zone {zone})", modes[index].name));
            }
        }
    }

    saved
}

/// What [`apply_modes`] did to one device.
#[derive(Debug, Default)]
pub struct ModesReport {
    /// Whether colours or a mode reached the device.
    pub sent: bool,
    /// The name of the device mode that was set; `None` when the colours
    /// went through [`Device::set_colors`] or nothing was sent.
    pub mode: Option<String>,
    /// Zone modes that were set: (zone index, mode name).
    pub zone_modes: Vec<(usize, String)>,
    /// Configured zone modes that were not sent: (zone index, reason).
    pub skipped: Vec<(usize, String)>,
    /// What went wrong: unknown modes or zones, driver errors.
    pub errors: Vec<Error>,
    /// What was clamped, ignored or not understood ([`mode_warnings`]).
    pub warnings: Vec<String>,
}

/// Shows one device entry's lighting, after options and zone sizes: with
/// `mode` set, runs that mode of [`Device::modes`] with the entry's
/// parameters ([`ModeInfo::settings`]) and per-LED colours; without it (or
/// when the device has no mode of that name, which is reported as an
/// error) shows the colours with [`Device::set_colors`], as long as there
/// are any. Then runs every configured zone mode with that zone's colours,
/// unless the device mode has [`crate::mode::ModeFlags::REQUIRES_ENTIRE_DEVICE`].
/// Modes get white for every LED when the entry has no colours. A mode with
/// colours of its own whose choice sets none takes them from the entry's
/// colours ([`ModeInfo::seed_choice`]). Parameters that do not fit are
/// clamped and reported in [`ModesReport::warnings`]. Does not look at
/// [`Device::external_control`] or at `enabled`; [`apply`] does.
pub fn apply_modes(device: &mut dyn Device, entry: &DeviceConfig) -> ModesReport {
    let mut report = ModesReport {
        warnings: mode_warnings(&*device, entry),
        ..ModesReport::default()
    };
    let led_count = device.info().led_count();
    let colors = entry.colors_for(led_count);
    let led_colors = if colors.is_empty() {
        vec![Rgb::WHITE; led_count]
    } else {
        colors.clone()
    };
    let mut device_mode: Option<ModeInfo> = None;

    let show_colors = match &entry.mode {
        None => true,
        Some(choice) => {
            let modes = device.modes();

            match find_mode(&modes, &choice.name) {
                Some(index) => {
                    let mode = &modes[index];
                    let settings = mode.settings(&mode.seed_choice(choice, &colors));

                    match guarded("setting a mode", || {
                        device.set_mode(index, &settings, &led_colors)
                    }) {
                        Ok(()) => {
                            report.sent = true;
                            report.mode = Some(mode.name.clone());
                        }
                        Err(err) => report.errors.push(err),
                    }
                    device_mode = Some(mode.clone());
                    false
                }
                None => {
                    report
                        .errors
                        .push(unknown_mode(&device.info().name, &choice.name, &modes));
                    true
                }
            }
        }
    };

    if show_colors && !colors.is_empty() {
        match guarded("setting colours", || device.set_colors(&colors)) {
            Ok(()) => report.sent = true,
            Err(err) => report.errors.push(err),
        }
    }

    for (zone, choice) in entry.zone_modes.iter().enumerate() {
        let Some(choice) = choice else {
            continue;
        };
        let name = device.info().name.clone();

        let Some(info) = device.info().zones.get(zone) else {
            report.errors.push(Error::config(format!(
                "{name}: zone {zone} has a mode, but the device has {} zone(s)",
                device.info().zones.len()
            )));
            continue;
        };

        if let Some(mode) = device_mode
            .as_ref()
            .filter(|mode| mode.requires_entire_device())
        {
            report.skipped.push((
                zone,
                format!(
                    "`{}` not sent: the device mode `{}` covers the whole device",
                    choice.name, mode.name
                ),
            ));
            continue;
        }

        let zone_name = info.name.clone();
        let offset = device.info().zone_offset(zone);
        let leds = offset..offset + info.led_count;
        let zone_colors = led_colors[leds.clone()].to_vec();
        let configured = colors.get(leds).unwrap_or(&[]).to_vec();
        let modes = device.zone_modes(zone);

        let Some(index) = find_mode(&modes, &choice.name) else {
            report.errors.push(unknown_mode(
                &format!("{name} zone {zone} ({zone_name})"),
                &choice.name,
                &modes,
            ));
            continue;
        };
        let mode = &modes[index];
        let settings = mode.settings(&mode.seed_choice(choice, &configured));

        match guarded("setting a zone mode", || {
            device.set_zone_mode(zone, index, &settings, &zone_colors)
        }) {
            Ok(()) => {
                report.sent = true;
                report.zone_modes.push((zone, mode.name.clone()));
            }
            Err(err) => report.errors.push(err),
        }
    }

    report
}

/// The error for a configured mode name `wanted` that `modes` lacks.
fn unknown_mode(what: &str, wanted: &str, modes: &[ModeInfo]) -> Error {
    if modes.is_empty() {
        return Error::config(format!(
            "{what}: unknown mode `{wanted}`; it has no lighting modes"
        ));
    }

    let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
    Error::config(format!(
        "{what}: unknown mode `{wanted}`; modes: {}",
        names.join(", ")
    ))
}

/// Runs a driver call; a panicking driver must not cost the other devices
/// their colours.
fn guarded(what: &str, action: impl FnOnce() -> Result<(), Error>) -> Result<(), Error> {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(action))
        .unwrap_or_else(|_| Err(Error::protocol(format!("the driver panicked while {what}"))))
}

/// The compact JSON text of `choice` as the configuration stores it under
/// `mode` or in `zone_modes`, for front ends that tell users what to
/// write.
pub fn mode_json(choice: &ModeChoice) -> String {
    mode_to_value(choice, &[]).to_json()
}

/// Writes option `key` = `value` unless the device already reports that
/// value. Returns whether anything was written.
pub fn apply_option(device: &mut dyn Device, key: &str, value: &str) -> Result<bool, Error> {
    let name = device.info().name.clone();
    let option = device
        .options()
        .into_iter()
        .find(|option| option.key == key)
        .ok_or_else(|| Error::config(format!("{name} has no option `{key}`")))?;

    if option.choice(value).is_none() {
        let values: Vec<&str> = option
            .choices
            .iter()
            .map(|choice| choice.value.as_str())
            .collect();
        return Err(Error::config(format!(
            "{name}: `{value}` is not a value of option `{key}` (use {})",
            values.join(", ")
        )));
    }

    if option.current.as_deref() == Some(value) {
        return Ok(false);
    }

    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        device.set_option(key, value)
    }))
    .unwrap_or_else(|_| {
        Err(Error::protocol(
            "the driver panicked while setting an option",
        ))
    })?;

    Ok(true)
}

/// What [`id_present`] looks at.
struct Present {
    adapters: Vec<smbus::AdapterInfo>,
    hid: Vec<hid::HidDeviceInfo>,
    usb: Vec<usb::UsbDeviceInfo>,
    serial: Vec<serial::UsbSerialPort>,
}

fn id_present(id: &str, present: &Present) -> bool {
    let adapters = &present.adapters;
    let hid = &present.hid;

    match id::parse(id) {
        DeviceId::Smbus { adapter, .. } => adapters
            .iter()
            .any(|info| info.name == adapter && info.dev_path.exists()),
        DeviceId::I2cPci {
            vendor,
            device,
            subsystem_vendor,
            subsystem_device,
            ..
        } => adapters.iter().any(|info| {
            info.matches_pci(vendor, device, subsystem_vendor, subsystem_device)
                && info.dev_path.exists()
        }),
        DeviceId::Hid {
            vendor_id,
            product_id,
            ..
        } => hid
            .iter()
            .any(|info| info.matches(vendor_id, product_id) && info.path.exists()),
        DeviceId::Usb {
            vendor_id,
            product_id,
            ..
        } => present
            .usb
            .iter()
            .any(|info| info.matches(vendor_id, product_id) && info.dev_path.exists()),
        DeviceId::Serial {
            vendor_id,
            product_id,
            ..
        } => present.serial.iter().any(|port| {
            port.vendor_id == vendor_id && port.product_id == product_id && port.path.exists()
        }),
        // Network devices and Super I/O chips have nothing to wait for.
        DeviceId::Net { .. } | DeviceId::SuperIo { .. } | DeviceId::Other(_) => true,
    }
}

/// Waits until the buses and hidraw nodes the enabled devices need exist
/// (drivers and udev may still be starting during early boot). Returns the
/// ids still missing when `timeout` ran out.
pub fn wait_for_devices(config: &Config, timeout: Duration) -> Vec<String> {
    let deadline = Instant::now() + timeout;

    loop {
        let present = Present {
            adapters: smbus::enumerate_adapters(),
            hid: hid::enumerate(),
            usb: usb::enumerate(),
            serial: serial::enumerate_usb_serial_ports(),
        };
        let missing: Vec<String> = config
            .devices
            .iter()
            .filter(|device| device.enabled && !id_present(&device.id, &present))
            .map(|device| device.id.clone())
            .collect();

        if missing.is_empty() || Instant::now() >= deadline {
            return missing;
        }

        sleep(Duration::from_millis(100));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::{DeviceInfo, DeviceKind, ZoneInfo};

    fn sample() -> Config {
        Config {
            devices: vec![
                DeviceConfig {
                    id: "smbus:SMBus PIIX4 adapter port 0 at 0b00:0x71".into(),
                    name: "ENE \"DRAM\"".into(),
                    enabled: true,
                    colors: vec![Rgb::new(0, 255, 0), Rgb::new(1, 2, 3)],
                    zone_sizes: vec![],
                    options: vec![],
                    mode: Some(ModeChoice {
                        speed: Some(2),
                        direction: Some(Direction::Right),
                        color_mode: Some(ColorMode::ModeSpecific),
                        colors: Some(vec![Rgb::new(0, 0, 255)]),
                        ..ModeChoice::new("Breathing")
                    }),
                    zone_modes: vec![],
                    mode_extras: ModeExtras::default(),
                },
                DeviceConfig {
                    id: "hid:048d:5711:usb-0000:0d:00.0-6".into(),
                    name: "X870 AORUS ELITE WIFI7".into(),
                    enabled: false,
                    colors: vec![Rgb::new(255, 0, 0)],
                    zone_sizes: vec![0, 30],
                    options: vec![("lighting_source".into(), "card".into())],
                    mode: None,
                    zone_modes: vec![
                        None,
                        Some(ModeChoice {
                            brightness: Some(50),
                            ..ModeChoice::new("Spectrum Cycle")
                        }),
                    ],
                    mode_extras: ModeExtras::default(),
                },
            ],
            disabled_drivers: vec!["logitech_hidpp20".into()],
            endpoints: vec![(
                "nanoleaf".into(),
                Value::Array(vec![Value::Object(vec![(
                    "ip".into(),
                    Value::String("192.168.1.50".into()),
                )])]),
            )],
            extra: vec![("future_section".into(), Value::Bool(true))],
            ..Config::default()
        }
    }

    #[test]
    fn round_trip() {
        let config = sample();
        let text = config.to_json();
        assert!(text.contains("\"version\": 1"));
        assert!(text.contains("\"colors\": [\"00ff00\", \"010203\"]"));
        assert_eq!(Config::parse(&text).unwrap(), config);
        assert!(config.is_driver_disabled("logitech_hidpp20"));
        assert!(text.contains("\"future_section\": true"));
        assert_eq!(config.endpoints("nanoleaf").len(), 1);
        assert!(config.endpoints("govee").is_empty());

        // `options` is written only for devices that have some
        assert_eq!(text.matches("\"options\"").count(), 1);
        assert!(text.contains("\"lighting_source\": \"card\""));
        assert_eq!(config.devices[1].option("lighting_source"), Some("card"));
        assert_eq!(config.devices[0].option("lighting_source"), None);
    }

    #[test]
    fn device_option_values() {
        let mut entry = DeviceConfig::new("x", "", Vec::new());
        entry.set_option("lighting_source", "card");
        entry.set_option("other", "1");
        entry.set_option("lighting_source", "motherboard");
        assert_eq!(
            entry.options,
            [
                ("lighting_source".to_string(), "motherboard".to_string()),
                ("other".to_string(), "1".to_string())
            ]
        );
    }

    #[test]
    fn malformed_optional_sections_do_not_stop_the_devices() {
        let text = r#"{"version": 1,
            "devices": [{"id": "a", "colors": ["ff0000"]}],
            "endpoints": [{"driver": "govee", "address": "192.168.1.50"}],
            "settings": "oops"}"#;
        let config = Config::parse(text).unwrap();

        assert_eq!(config.devices.len(), 1);
        assert!(config.endpoints.is_empty());
        assert!(config.settings.is_empty());

        // Kept verbatim, once, on save
        let saved = config.to_json();
        assert_eq!(saved.matches("\"endpoints\"").count(), 1);
        assert!(saved.contains("192.168.1.50"));
        assert_eq!(Config::parse(&saved).unwrap(), config);

        // An entry that is not a list is kept, drivers see nothing
        let config = Config::parse(r#"{"version": 1, "endpoints": {"nanoleaf": "oops"}}"#).unwrap();
        assert!(config.endpoints("nanoleaf").is_empty());
        assert!(config.to_json().contains("oops"));
    }

    #[test]
    fn default_disabled_drivers() {
        let mut config = Config::parse(r#"{"version": 1, "disabled_drivers": []}"#).unwrap();
        assert!(config.is_driver_disabled("wooting"));
        assert_eq!(
            config.effective_disabled_drivers(),
            crate::drivers::DEFAULT_DISABLED
        );

        config.set_driver_enabled("wooting", true);
        assert!(!config.is_driver_disabled("wooting"));
        assert_eq!(config.enabled_drivers, ["wooting"]);
        assert!(Config::parse(&config.to_json()).unwrap().enabled_drivers == ["wooting"]);

        config.set_driver_enabled("wooting", false);
        config.set_driver_enabled("ene", false);
        assert!(config.enabled_drivers.is_empty());
        assert_eq!(config.disabled_drivers, ["wooting", "ene"]);

        let fresh = Config::parse(r#"{"version": 1}"#).unwrap();
        assert_eq!(fresh.disabled_drivers, crate::drivers::DEFAULT_DISABLED);
        assert_eq!(
            Config::default().disabled_drivers,
            crate::drivers::DEFAULT_DISABLED
        );
    }

    #[test]
    fn defaults_and_errors() {
        let config =
            Config::parse(r#"{"version": 1, "devices": [{"id": "x"}], "future": 3}"#).unwrap();
        assert!(config.devices[0].enabled);
        assert!(config.devices[0].colors.is_empty());
        assert_eq!(config.disabled_drivers, crate::drivers::DEFAULT_DISABLED);
        assert_eq!(config.extra.len(), 1);

        for text in [
            r#"{"devices": []}"#,
            r#"{"version": 2}"#,
            r#"{"version": 1, "devices": [{"name": "no id"}]}"#,
            r#"{"version": 1, "devices": [{"id": "a", "colors": ["00ff0"]}]}"#,
            r#"{"version": 1, "devices": [{"id": "a"}, {"id": "a"}]}"#,
            r#"{"version": 1, "devices": [{"id": "a", "zone_sizes": [1.5]}]}"#,
            r#"{"version": 1, "devices": [{"id": "a", "enabled": "yes"}]}"#,
            r#"{"version": 1, "devices": [{"id": "a", "options": ["card"]}]}"#,
            r#"{"version": 1, "devices": [{"id": "a", "options": {"lighting_source": 2}}]}"#,
        ] {
            assert!(Config::parse(text).is_err(), "accepted {text}");
        }
    }

    #[test]
    fn save_and_load() {
        let dir = std::env::temp_dir().join(format!("bootrgb-config-test-{}", std::process::id()));
        let path = dir.join("sub/config.json");
        let config = sample();

        config.save(&path).unwrap();
        assert_eq!(Config::load(&path).unwrap(), config);
        fs::remove_dir_all(&dir).unwrap();
    }

    struct Recorder {
        info: DeviceInfo,
        colors: Vec<Rgb>,
        calls: Vec<String>,
    }

    impl Device for Recorder {
        fn info(&self) -> &DeviceInfo {
            &self.info
        }

        fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
            self.calls.push("colors".into());
            self.colors = colors.to_vec();
            Ok(())
        }

        fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
            self.calls.push(format!("resize {zone} {leds}"));
            self.info.zones[zone].led_count = leds;
            Ok(())
        }
    }

    #[test]
    fn applies_resize_then_colors() {
        let device = Recorder {
            info: DeviceInfo {
                id: "dev".into(),
                name: "Dev".into(),
                vendor: String::new(),
                kind: DeviceKind::LedStrip,
                location: String::new(),
                driver: "test".into(),
                zones: vec![
                    ZoneInfo::fixed("fixed", 2),
                    ZoneInfo::resizable("strip", 0, 0, 10),
                ],
            },
            colors: Vec::new(),
            calls: Vec::new(),
        };
        let mut devices: Vec<Box<dyn Device>> = vec![Box::new(device)];

        let mut entry = DeviceConfig::new("dev", "Dev", vec![Rgb::new(1, 1, 1), Rgb::new(2, 2, 2)]);
        entry.zone_sizes = vec![5, 3];
        let mut disabled = DeviceConfig::new("other", "Other", vec![Rgb::WHITE]);
        disabled.enabled = false;
        let config = Config {
            devices: vec![
                entry,
                disabled,
                DeviceConfig::new("gone", "Gone", vec![Rgb::WHITE]),
            ],
            ..Config::default()
        };

        let report = apply(&config, &mut devices);
        assert_eq!(report.applied, ["dev"]);
        assert_eq!(report.disabled, ["other"]);
        assert_eq!(report.missing, ["gone"]);
        assert!(report.failed.is_empty());
        assert!(!report.is_success());
        assert_eq!(devices[0].info().led_count(), 5);
    }

    /// A device with one two-way option whose second value hands the LEDs
    /// to another controller.
    struct Switchable {
        info: DeviceInfo,
        source: Option<&'static str>,
        fail_option: bool,
        calls: Calls,
    }

    type Calls = std::sync::Arc<std::sync::Mutex<Vec<String>>>;

    impl Switchable {
        fn boxed(source: Option<&'static str>, fail_option: bool) -> (Box<dyn Device>, Calls) {
            let calls = Calls::default();
            let device = Box::new(Switchable {
                info: DeviceInfo {
                    id: "gpu".into(),
                    name: "GPU".into(),
                    vendor: String::new(),
                    kind: DeviceKind::Gpu,
                    location: String::new(),
                    driver: "test".into(),
                    zones: vec![ZoneInfo::fixed("logo", 1)],
                },
                source,
                fail_option,
                calls: calls.clone(),
            });
            (device, calls)
        }
    }

    fn recorded(calls: &Calls) -> Vec<String> {
        calls.lock().unwrap().clone()
    }

    impl Device for Switchable {
        fn info(&self) -> &DeviceInfo {
            &self.info
        }

        fn set_colors(&mut self, _: &[Rgb]) -> Result<(), Error> {
            self.calls.lock().unwrap().push("colors".into());
            Ok(())
        }

        fn options(&self) -> Vec<crate::DeviceOption> {
            vec![crate::DeviceOption {
                key: "lighting_source".into(),
                label: "Lighting source".into(),
                description: String::new(),
                choices: vec![
                    crate::OptionChoice::new("card", "Card"),
                    crate::OptionChoice::new("motherboard", "Motherboard"),
                ],
                current: self.source.map(str::to_string),
            }]
        }

        fn set_option(&mut self, key: &str, value: &str) -> Result<(), Error> {
            self.calls.lock().unwrap().push(format!("{key}={value}"));

            if self.fail_option {
                return Err(Error::protocol("no ack"));
            }

            self.source = Some(if value == "card" {
                "card"
            } else {
                "motherboard"
            });
            Ok(())
        }

        fn external_control(&self) -> Option<String> {
            (self.source == Some("motherboard")).then(|| "follows the board".to_string())
        }
    }

    fn gpu_config(option: Option<&str>) -> Config {
        let mut entry = DeviceConfig::new("gpu", "GPU", vec![Rgb::WHITE]);

        if let Some(value) = option {
            entry.set_option("lighting_source", value);
        }

        Config {
            devices: vec![entry],
            ..Config::default()
        }
    }

    #[test]
    fn writes_an_option_only_when_it_differs() {
        // Motherboard -> card: written, then the colours follow
        let (device, calls) = Switchable::boxed(Some("motherboard"), false);
        let report = apply(&gpu_config(Some("card")), &mut [device]);
        assert_eq!(report.options_set, ["gpu: lighting_source = card"]);
        assert_eq!(report.applied, ["gpu"]);
        assert!(report.is_success());
        assert_eq!(recorded(&calls), ["lighting_source=card", "colors"]);

        // Already the wanted value: nothing written
        let (device, calls) = Switchable::boxed(Some("card"), false);
        let report = apply(&gpu_config(Some("card")), &mut [device]);
        assert!(report.options_set.is_empty());
        assert_eq!(recorded(&calls), ["colors"]);

        // Unknown current value: written
        let (device, _) = Switchable::boxed(None, false);
        let report = apply(&gpu_config(Some("card")), &mut [device]);
        assert_eq!(report.options_set.len(), 1);
    }

    #[test]
    fn no_colours_while_another_controller_drives_the_leds() {
        // No option configured, the device follows the board
        let (device, calls) = Switchable::boxed(Some("motherboard"), false);
        let report = apply(&gpu_config(None), &mut [device]);
        assert!(report.applied.is_empty());
        assert_eq!(
            report.skipped,
            [("gpu".to_string(), "follows the board".to_string())]
        );
        assert!(report.is_success());
        assert!(recorded(&calls).is_empty());

        // Switching to the board on purpose
        let (device, calls) = Switchable::boxed(Some("card"), false);
        let report = apply(&gpu_config(Some("motherboard")), &mut [device]);
        assert_eq!(report.options_set.len(), 1);
        assert_eq!(report.skipped.len(), 1);
        assert_eq!(recorded(&calls), ["lighting_source=motherboard"]);
    }

    #[test]
    fn option_errors_are_reported_and_colours_still_tried() {
        let (device, _) = Switchable::boxed(Some("card"), true);
        let report = apply(&gpu_config(Some("motherboard")), &mut [device]);
        assert_eq!(report.failed.len(), 1);
        assert_eq!(report.applied, ["gpu"]);
        assert!(!report.is_success());

        // Unknown key or value: nothing is written to the device
        for (key, value) in [("speed", "1"), ("lighting_source", "both")] {
            let (device, calls) = Switchable::boxed(Some("card"), false);
            let mut config = gpu_config(None);
            config.devices[0].set_option(key, value);
            let report = apply(&config, &mut [device]);
            assert_eq!(report.failed.len(), 1, "{key}={value}");
            assert_eq!(recorded(&calls), ["colors"]);
        }

        // A device without options rejects any option
        let mut plain: Vec<Box<dyn Device>> = vec![Box::new(Recorder {
            info: DeviceInfo {
                id: "gpu".into(),
                name: "GPU".into(),
                vendor: String::new(),
                kind: DeviceKind::Gpu,
                location: String::new(),
                driver: "test".into(),
                zones: vec![ZoneInfo::fixed("logo", 1)],
            },
            colors: Vec::new(),
            calls: Vec::new(),
        })];
        let report = apply(&gpu_config(Some("card")), &mut plain);
        assert_eq!(report.failed.len(), 1);
        assert_eq!(report.applied, ["gpu"]);
    }

    #[test]
    fn colour_padding() {
        let entry = DeviceConfig::new("x", "", vec![Rgb::new(1, 0, 0), Rgb::new(2, 0, 0)]);
        assert_eq!(
            entry.colors_for(3),
            vec![Rgb::new(1, 0, 0), Rgb::new(2, 0, 0), Rgb::new(2, 0, 0)]
        );
        assert_eq!(entry.colors_for(1), vec![Rgb::new(1, 0, 0)]);
        assert!(DeviceConfig::new("y", "", Vec::new())
            .colors_for(4)
            .is_empty());
    }

    #[test]
    fn modes_in_the_file() {
        let text = r#"{"version": 1, "devices": [{"id": "a",
            "mode": {"name": "Breathing", "speed": 3, "color_mode": "random"},
            "zone_modes": [null, {"name": "Static", "colors": ["00ff00"]}]}]}"#;
        let config = Config::parse(text).unwrap();
        let device = &config.devices[0];
        assert_eq!(
            device.mode,
            Some(ModeChoice {
                speed: Some(3),
                color_mode: Some(ColorMode::Random),
                ..ModeChoice::new("Breathing")
            })
        );
        assert_eq!(device.zone_mode(0), None);
        assert_eq!(device.zone_mode(1).unwrap().name, "Static");
        assert_eq!(device.zone_mode(7), None);
        assert_eq!(Config::parse(&config.to_json()).unwrap(), config);

        let plain = DeviceConfig::new("b", "", vec![Rgb::WHITE]);
        let json = Config {
            devices: vec![plain],
            ..Config::default()
        }
        .to_json();
        assert!(!json.contains("\"mode\"") && !json.contains("zone_modes"));

        for bad in [
            r#"{"version": 1, "devices": [{"id": "a", "mode": "Static"}]}"#,
            r#"{"version": 1, "devices": [{"id": "a", "mode": {"speed": 1}}]}"#,
            r#"{"version": 1, "devices": [{"id": "a", "mode": {"name": "X", "speed": -1}}]}"#,
            r#"{"version": 1, "devices": [{"id": "a", "mode": {"name": "X", "direction": "in"}}]}"#,
            r#"{"version": 1, "devices": [{"id": "a", "mode": {"name": "X", "colors": ["red"]}}]}"#,
            r#"{"version": 1, "devices": [{"id": "a", "zone_modes": {"0": {"name": "X"}}}]}"#,
        ] {
            assert!(Config::parse(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn zone_mode_list_stays_short() {
        let mut device = DeviceConfig::new("a", "", Vec::new());
        device.set_zone_mode(2, Some(ModeChoice::new("Static")));
        assert_eq!(device.zone_modes.len(), 3);
        device.set_zone_mode(0, Some(ModeChoice::new("Wave")));
        device.set_zone_mode(2, None);
        assert_eq!(device.zone_modes, [Some(ModeChoice::new("Wave"))]);
        device.set_zone_mode(0, None);
        assert!(device.zone_modes.is_empty());
    }

    /// A device with device modes and zone modes that records every call.
    struct Moody {
        info: DeviceInfo,
        external: bool,
        calls: Calls,
    }

    fn moody(external: bool) -> (Box<dyn Device>, Calls) {
        let calls = Calls::default();
        let device = Box::new(Moody {
            info: DeviceInfo {
                id: "board".into(),
                name: "Board".into(),
                vendor: String::new(),
                kind: DeviceKind::Motherboard,
                location: String::new(),
                driver: "test".into(),
                zones: vec![ZoneInfo::fixed("logo", 2), ZoneInfo::fixed("header", 3)],
            },
            external,
            calls: calls.clone(),
        });
        (device, calls)
    }

    fn hex(colors: &[Rgb]) -> String {
        colors
            .iter()
            .map(|color| color.to_hex())
            .collect::<Vec<_>>()
            .join(" ")
    }

    impl Device for Moody {
        fn info(&self) -> &DeviceInfo {
            &self.info
        }

        fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
            self.calls
                .lock()
                .unwrap()
                .push(format!("colors {}", hex(colors)));
            Ok(())
        }

        fn external_control(&self) -> Option<String> {
            self.external.then(|| "follows the board".to_string())
        }

        fn modes(&self) -> Vec<ModeInfo> {
            vec![
                ModeInfo::new("Direct", 0).with_per_led_colors(),
                ModeInfo::new("Breathing", 2)
                    .with_speed(4, 0, 2)
                    .with_per_led_colors()
                    .with_random_colors(),
                ModeInfo::new("Wave", 5)
                    .with_speed(0, 10, 5)
                    .with_directions(crate::mode::ModeFlags::DIRECTION_LR, Direction::Right)
                    .with_flags(crate::mode::ModeFlags::REQUIRES_ENTIRE_DEVICE),
                ModeInfo::new("Stored", 7).with_flags(crate::mode::ModeFlags::AUTOMATIC_SAVE),
                // Like Fusion 2 USB "Static": mode colours, black by default
                ModeInfo::new("Glow", 8).with_mode_colors(1, 2, &[Rgb::BLACK]),
            ]
        }

        fn set_mode(
            &mut self,
            index: usize,
            settings: &crate::mode::ModeSettings,
            colors: &[Rgb],
        ) -> Result<(), Error> {
            let own = if settings.colors.is_empty() {
                String::new()
            } else {
                format!(" [{}]", hex(&settings.colors))
            };
            self.calls.lock().unwrap().push(format!(
                "mode {index} speed {} {} {}{own} {}",
                settings.speed,
                settings.direction,
                settings.color_mode,
                hex(colors)
            ));
            Ok(())
        }

        fn zone_modes(&self, zone: usize) -> Vec<ModeInfo> {
            if zone == 1 {
                vec![
                    ModeInfo::new("Static", 1).with_per_led_colors(),
                    ModeInfo::new("Flashing", 3).with_mode_colors(1, 2, &[Rgb::WHITE]),
                ]
            } else {
                Vec::new()
            }
        }

        fn set_zone_mode(
            &mut self,
            zone: usize,
            index: usize,
            settings: &crate::mode::ModeSettings,
            colors: &[Rgb],
        ) -> Result<(), Error> {
            self.calls.lock().unwrap().push(format!(
                "zone {zone} mode {index} [{}] {}",
                hex(&settings.colors),
                hex(colors)
            ));
            Ok(())
        }
    }

    fn board_config(mode: Option<ModeChoice>, zone_modes: Vec<Option<ModeChoice>>) -> Config {
        let mut entry = DeviceConfig::new(
            "board",
            "Board",
            vec![Rgb::new(1, 0, 0), Rgb::new(2, 0, 0), Rgb::new(3, 0, 0)],
        );
        entry.mode = mode;
        entry.zone_modes = zone_modes;
        Config {
            devices: vec![entry],
            ..Config::default()
        }
    }

    #[test]
    fn applies_the_device_mode_with_settings_and_colours() {
        let (device, calls) = moody(false);
        let mode = ModeChoice {
            speed: Some(9),
            color_mode: Some(ColorMode::Random),
            ..ModeChoice::new("breathing")
        };
        let report = apply(&board_config(Some(mode), vec![]), &mut [device]);
        assert!(report.is_success(), "{:?}", report.failed);
        assert_eq!(report.applied, ["board"]);
        assert_eq!(report.modes_set, ["board: mode = Breathing"]);
        // Speed clamped into 4 (slowest) .. 0 (fastest); colours padded to 5 LEDs
        assert_eq!(
            recorded(&calls),
            ["mode 1 speed 4 left random 010000 020000 030000 030000 030000"]
        );

        // Without a mode the colours go out as before
        let (device, calls) = moody(false);
        let report = apply(&board_config(None, vec![]), &mut [device]);
        assert!(report.modes_set.is_empty());
        assert_eq!(report.applied, ["board"]);
        assert_eq!(
            recorded(&calls),
            ["colors 010000 020000 030000 030000 030000"]
        );
    }

    #[test]
    fn unknown_modes_are_reported_and_the_colours_shown() {
        let (device, calls) = moody(false);
        let report = apply(
            &board_config(Some(ModeChoice::new("Rainbow")), vec![]),
            &mut [device],
        );
        assert!(!report.is_success());
        assert_eq!(report.applied, ["board"]);
        assert!(report.modes_set.is_empty());
        let message = report.failed[0].1.to_string();
        assert!(
            message.contains("unknown mode `Rainbow`; modes: Direct, Breathing, Wave"),
            "{message}"
        );
        assert_eq!(
            recorded(&calls),
            ["colors 010000 020000 030000 030000 030000"]
        );

        // A device without modes, and an unknown zone mode
        let (device, calls) = Switchable::boxed(Some("card"), false);
        let mut config = gpu_config(None);
        config.devices[0].mode = Some(ModeChoice::new("Static"));
        let report = apply(&config, &mut [device]);
        assert!(report.failed[0].1.to_string().contains("no lighting modes"));
        assert_eq!(recorded(&calls), ["colors"]);

        let (device, calls) = moody(false);
        let report = apply(
            &board_config(None, vec![None, Some(ModeChoice::new("Wave"))]),
            &mut [device],
        );
        let message = report.failed[0].1.to_string();
        assert!(
            message.contains("zone 1 (header): unknown mode `Wave`; modes: Static, Flashing"),
            "{message}"
        );
        assert_eq!(recorded(&calls).len(), 1);
    }

    #[test]
    fn zone_modes_follow_the_device_mode() {
        let (device, calls) = moody(false);
        let flashing = ModeChoice {
            colors: Some(vec![Rgb::new(9, 9, 9)]),
            ..ModeChoice::new("Flashing")
        };
        let report = apply(
            &board_config(Some(ModeChoice::new("Direct")), vec![None, Some(flashing)]),
            &mut [device],
        );
        assert!(report.is_success(), "{:?}", report.failed);
        assert_eq!(
            report.modes_set,
            ["board: mode = Direct", "board zone 1: mode = Flashing"]
        );
        assert_eq!(
            recorded(&calls),
            [
                "mode 0 speed 0 left per-led 010000 020000 030000 030000 030000",
                "zone 1 mode 1 [090909] 030000 030000 030000",
            ]
        );

        // Zone modes without a device mode: colours first
        let (device, calls) = moody(false);
        let report = apply(
            &board_config(None, vec![None, Some(ModeChoice::new("Static"))]),
            &mut [device],
        );
        assert_eq!(report.modes_set, ["board zone 1: mode = Static"]);
        assert_eq!(
            recorded(&calls),
            [
                "colors 010000 020000 030000 030000 030000",
                "zone 1 mode 0 [] 030000 030000 030000",
            ]
        );

        // A zone that does not exist
        let (device, _) = moody(false);
        let mut zone_modes = vec![None; 4];
        zone_modes[3] = Some(ModeChoice::new("Static"));
        let report = apply(&board_config(None, zone_modes), &mut [device]);
        assert_eq!(report.failed.len(), 1);
        assert_eq!(report.applied, ["board"]);
    }

    #[test]
    fn boot_leaves_modes_the_firmware_stores_alone() {
        let stored = || board_config(Some(ModeChoice::new("Stored")), vec![]);

        let (device, calls) = moody(false);
        let report = apply_found(&stored(), &mut [device], false);
        assert!(report.is_success());
        assert!(report.applied.is_empty());
        assert!(report.modes_set.is_empty());
        assert_eq!(report.modes_skipped.len(), 1);
        assert_eq!(report.modes_skipped[0].0, "board");
        assert!(report.modes_skipped[0].1.contains("`Stored`"));
        assert!(recorded(&calls).is_empty());

        // `--force` and the interactive paths send it
        let (device, calls) = moody(false);
        let report = apply_found(&stored(), &mut [device], true);
        assert_eq!(report.modes_set, ["board: mode = Stored"]);
        assert_eq!(recorded(&calls).len(), 1);

        let (device, calls) = moody(false);
        let report = apply(&stored(), &mut [device]);
        assert_eq!(report.modes_set, ["board: mode = Stored"]);
        assert_eq!(recorded(&calls).len(), 1);

        // Other modes and plain colours still go out at boot
        let (device, calls) = moody(false);
        let report = apply_found(&board_config(None, vec![]), &mut [device], false);
        assert_eq!(report.applied, ["board"]);
        assert_eq!(recorded(&calls).len(), 1);
    }

    #[test]
    fn whole_device_modes_skip_zone_modes() {
        let (device, calls) = moody(false);
        let wave = ModeChoice {
            direction: Some(Direction::Left),
            ..ModeChoice::new("Wave")
        };
        let report = apply(
            &board_config(Some(wave), vec![None, Some(ModeChoice::new("Static"))]),
            &mut [device],
        );
        assert!(report.is_success());
        assert_eq!(report.modes_set, ["board: mode = Wave"]);
        assert_eq!(report.modes_skipped.len(), 1);
        assert_eq!(report.modes_skipped[0].0, "board zone 1");
        assert!(report.modes_skipped[0]
            .1
            .contains("covers the whole device"));
        assert_eq!(recorded(&calls).len(), 1);
        assert!(recorded(&calls)[0].starts_with("mode 2 speed 5 left none"));
    }

    #[test]
    fn modes_without_colours_and_under_external_control() {
        // No colours configured: the mode still runs, with white LEDs
        let (device, calls) = moody(false);
        let mut config = board_config(Some(ModeChoice::new("Breathing")), vec![]);
        config.devices[0].colors.clear();
        let report = apply(&config, &mut [device]);
        assert_eq!(report.applied, ["board"]);
        assert_eq!(
            recorded(&calls),
            ["mode 1 speed 2 left per-led ffffff ffffff ffffff ffffff ffffff"]
        );

        // Another controller drives the LEDs: no mode, no zone mode
        let (device, calls) = moody(true);
        let report = apply(
            &board_config(
                Some(ModeChoice::new("Breathing")),
                vec![None, Some(ModeChoice::new("Static"))],
            ),
            &mut [device],
        );
        assert!(report.applied.is_empty() && report.modes_set.is_empty());
        assert_eq!(report.skipped.len(), 1);
        assert!(recorded(&calls).is_empty());
    }

    #[test]
    fn mode_colours_come_from_the_configured_colours() {
        // Device colours 01, 02, 03, 03, 03: each once, at most two
        let (device, calls) = moody(false);
        let report = apply(
            &board_config(
                Some(ModeChoice::new("Glow")),
                vec![None, Some(ModeChoice::new("Flashing"))],
            ),
            &mut [device],
        );
        assert!(report.is_success(), "{:?}", report.failed);
        assert_eq!(
            recorded(&calls),
            [
                "mode 4 speed 0 left mode-specific [010000 020000] \
                 010000 020000 030000 030000 030000",
                "zone 1 mode 1 [030000] 030000 030000 030000",
            ]
        );

        // No colours configured: the mode's black becomes white, other
        // initial colours stay
        let (device, calls) = moody(false);
        let mut config = board_config(
            Some(ModeChoice::new("Glow")),
            vec![None, Some(ModeChoice::new("Flashing"))],
        );
        config.devices[0].colors.clear();
        apply(&config, &mut [device]);
        assert_eq!(
            recorded(&calls),
            [
                "mode 4 speed 0 left mode-specific [ffffff] \
                 ffffff ffffff ffffff ffffff ffffff",
                "zone 1 mode 1 [ffffff] ffffff ffffff ffffff",
            ]
        );

        // Colours the choice sets win
        let (device, calls) = moody(false);
        let glow = ModeChoice {
            colors: Some(vec![Rgb::new(9, 9, 9)]),
            ..ModeChoice::new("Glow")
        };
        apply(&board_config(Some(glow), vec![]), &mut [device]);
        assert!(recorded(&calls)[0].contains("[090909]"));
    }

    #[test]
    fn parameters_that_do_not_fit_are_warnings() {
        let (device, calls) = moody(false);
        let breathing = ModeChoice {
            speed: Some(9),
            direction: Some(Direction::Up),
            ..ModeChoice::new("Breathing")
        };
        let flashing = ModeChoice {
            colors: Some(vec![Rgb::WHITE; 3]),
            ..ModeChoice::new("Flashing")
        };
        let report = apply(
            &board_config(Some(breathing), vec![None, Some(flashing)]),
            &mut [device],
        );
        assert!(report.is_success(), "{:?}", report.failed);
        assert_eq!(
            report.warnings,
            [
                (
                    "board".to_string(),
                    "mode: speed 9 is outside 4 (slow) to 0 (fast)".to_string()
                ),
                (
                    "board".to_string(),
                    "mode: `Breathing` has no direction".to_string()
                ),
                (
                    "board".to_string(),
                    "zone 1 (header) mode: `Flashing` takes 1 to 2 colours, not 3".to_string()
                ),
            ]
        );
        // Clamped and sent all the same
        assert_eq!(recorded(&calls).len(), 2);

        // A choice that fits has none
        let (device, _) = moody(false);
        let report = apply(
            &board_config(Some(ModeChoice::new("Breathing")), vec![]),
            &mut [device],
        );
        assert!(report.warnings.is_empty());
    }

    #[test]
    fn unknown_mode_members_are_kept_and_reported() {
        let text = r#"{"version": 1, "devices": [{"id": "board",
            "colors": ["010000"],
            "mode": {"name": "Breathing", "speed": 3, "fade": {"in": 2}},
            "zone_modes": [null, {"name": "Static", "layer": 1}]}]}"#;
        let config = Config::parse(text).unwrap();
        let entry = &config.devices[0];
        assert_eq!(
            entry.mode_extras.mode,
            [(
                "fade".to_string(),
                Value::Object(vec![("in".into(), Value::Number(2.0))])
            )]
        );
        assert!(entry.mode_extras.zone(0).is_empty());
        assert_eq!(entry.mode_extras.zone(1)[0].0, "layer");

        // Written back next to their modes
        let saved = config.to_json();
        assert!(saved.contains("\"fade\": {"), "{saved}");
        assert!(saved.contains("\"layer\": 1"), "{saved}");
        assert_eq!(Config::parse(&saved).unwrap(), config);

        let (device, _) = moody(false);
        let report = apply(&config, &mut [device]);
        assert!(report.is_success(), "{:?}", report.failed);
        let warnings: Vec<&str> = report.warnings.iter().map(|(_, w)| w.as_str()).collect();
        assert_eq!(
            warnings,
            [
                "mode: unknown key `fade` (ignored, kept in the file)",
                "zone 1 (header) mode: unknown key `layer` (ignored, kept in the file)",
            ]
        );

        // Dropping a zone mode drops its unknown members
        let mut entry = entry.clone();
        entry.set_zone_mode(1, None);
        assert!(entry.mode_extras.zones.is_empty());
        assert_eq!(entry.mode_extras.mode.len(), 1);
        let mut members = Vec::new();
        write_modes(&mut members, None, &entry.zone_modes, &entry.mode_extras);
        assert!(members.is_empty(), "no mode, no extras");
    }

    #[test]
    fn modes_read_and_written_on_their_own() {
        let object = json::parse(
            r#"{"mode": {"name": "Wave", "x": true}, "zone_modes": [{"name": "Static"}]}"#,
        )
        .unwrap();
        let (mode, zone_modes, extras) = read_modes(&object, "state").unwrap();
        assert_eq!(mode, Some(ModeChoice::new("Wave")));
        assert_eq!(zone_modes, [Some(ModeChoice::new("Static"))]);
        let mut members = Vec::new();
        write_modes(&mut members, mode.as_ref(), &zone_modes, &extras);
        assert_eq!(Value::Object(members), object);

        let broken = json::parse(r#"{"zone_modes": 3}"#).unwrap();
        assert!(read_modes(&broken, "state").is_err());
    }

    #[test]
    fn the_example_configuration_loads() {
        let config = Config::parse(include_str!("../../../config.example.json")).unwrap();
        assert!(config.devices.iter().any(|device| device.mode.is_some()));
        assert!(config
            .devices
            .iter()
            .any(|device| device.zone_modes.iter().any(Option::is_some)));
        assert!(config
            .devices
            .iter()
            .all(|device| device.mode_extras.is_empty()));
    }

    #[test]
    fn mode_json_is_the_file_form() {
        let choice = ModeChoice {
            speed: Some(2),
            colors: Some(vec![Rgb::new(255, 0, 0)]),
            ..ModeChoice::new("Breathing")
        };
        assert_eq!(
            mode_json(&choice),
            r#"{"name":"Breathing","speed":2,"colors":["ff0000"]}"#
        );
    }
}
