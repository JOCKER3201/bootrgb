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
//!       "options": { "lighting_source": "card" }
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
#[derive(Clone, Debug, PartialEq, Eq)]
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
    })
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
    /// Devices whose colours were set.
    pub applied: Vec<String>,
    /// Configured devices that are disabled.
    pub disabled: Vec<String>,
    /// Enabled configured devices that were not detected.
    pub missing: Vec<String>,
    /// Detected devices without an entry in the configuration.
    pub unconfigured: Vec<String>,
    /// Devices where resizing, setting an option or setting colours failed.
    pub failed: Vec<(String, Error)>,
    /// Options written, as `<id>: <key> = <value>`.
    pub options_set: Vec<String>,
    /// Devices whose colours were not sent, with the reason (their LEDs
    /// follow another controller).
    pub skipped: Vec<(String, String)>,
}

impl ApplyReport {
    pub fn is_success(&self) -> bool {
        self.failed.is_empty() && self.missing.is_empty()
    }
}

/// Applies the configuration to detected devices: for every enabled device
/// entry, first resizes zones, then writes the options whose value differs
/// from what the device reports, then sets the colours. Disabled devices and
/// devices without colours are left alone, and so are the colours of a
/// device whose LEDs follow another controller.
pub fn apply(config: &Config, devices: &mut [Box<dyn Device>]) -> ApplyReport {
    apply_entries(config, devices, true)
}

/// [`apply`] for a part of the detected devices (one driver's, during
/// detection): entries whose device is not among `devices` are left out
/// of the report instead of being counted as missing.
pub fn apply_found(config: &Config, devices: &mut [Box<dyn Device>]) -> ApplyReport {
    apply_entries(config, devices, false)
}

fn apply_entries(
    config: &Config,
    devices: &mut [Box<dyn Device>],
    report_missing: bool,
) -> ApplyReport {
    let mut report = ApplyReport::default();

    for device in devices.iter() {
        if config.device(&device.info().id).is_none() {
            report.unconfigured.push(device.info().id.clone());
        }
    }

    'entries: for entry in &config.devices {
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

        for (zone, &size) in entry.zone_sizes.iter().enumerate() {
            let Some(info) = device.info().zones.get(zone) else {
                break;
            };

            if info.resizable.is_none() || info.led_count == size {
                continue;
            }

            if let Err(err) = device.resize_zone(zone, size) {
                report.failed.push((entry.id.clone(), err));
                continue 'entries;
            }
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

        let colors = entry.colors_for(device.info().led_count());

        if colors.is_empty() {
            continue;
        }

        // A panicking driver must not cost the other devices their colours
        let result =
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| device.set_colors(&colors)))
                .unwrap_or_else(|_| {
                    Err(Error::protocol("the driver panicked while setting colours"))
                });

        match result {
            Ok(()) => report.applied.push(entry.id.clone()),
            Err(err) => report.failed.push((entry.id.clone(), err)),
        }
    }

    report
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
                },
                DeviceConfig {
                    id: "hid:048d:5711:usb-0000:0d:00.0-6".into(),
                    name: "X870 AORUS ELITE WIFI7".into(),
                    enabled: false,
                    colors: vec![Rgb::new(255, 0, 0)],
                    zone_sizes: vec![0, 30],
                    options: vec![("lighting_source".into(), "card".into())],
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
}
