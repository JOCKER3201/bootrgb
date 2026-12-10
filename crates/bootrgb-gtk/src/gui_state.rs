// SPDX-License-Identifier: GPL-2.0-or-later
//
//! GUI-only settings that the boot configuration cannot express: the colours
//! before brightness scaling, the brightness, the on/off switch, the
//! lighting modes of a device that is switched off and the "All devices"
//! membership. Stored next to the user configuration in `gtk-state.json`;
//! the boot path never reads it.

use std::path::{Path, PathBuf};

use bootrgb_core::config::{read_modes, write_atomically, write_modes, ModeExtras};
use bootrgb_core::json::{self, Value};
use bootrgb_core::{Error, ModeChoice, Rgb};

pub const STATE_VERSION: u32 = 1;
pub const STATE_FILE_NAME: &str = "gtk-state.json";

/// GUI settings of one device.
#[derive(Clone, Debug, PartialEq)]
pub struct DeviceExtra {
    pub id: String,
    /// Percent, 0 to 100.
    pub brightness: u8,
    pub on: bool,
    pub include_in_all: bool,
    /// Colours before brightness scaling; the last one repeats.
    pub base: Vec<Rgb>,
    /// The modes of a device that is switched off (its configuration entry
    /// holds black without them), in the configuration's format; empty
    /// while it is on.
    pub mode: Option<ModeChoice>,
    pub zone_modes: Vec<Option<ModeChoice>>,
    pub mode_extras: ModeExtras,
}

impl DeviceExtra {
    /// Full brightness, on, in "All devices", no colours and no modes.
    pub fn new(id: impl Into<String>) -> DeviceExtra {
        DeviceExtra {
            id: id.into(),
            brightness: 100,
            on: true,
            include_in_all: true,
            base: Vec::new(),
            mode: None,
            zone_modes: Vec::new(),
            mode_extras: ModeExtras::default(),
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct GuiState {
    pub devices: Vec<DeviceExtra>,
}

impl GuiState {
    pub fn device(&self, id: &str) -> Option<&DeviceExtra> {
        self.devices.iter().find(|device| device.id == id)
    }

    /// Replaces the entry with the same id, or appends a new one.
    pub fn set_device(&mut self, extra: DeviceExtra) {
        match self.devices.iter_mut().find(|known| known.id == extra.id) {
            Some(known) => *known = extra,
            None => self.devices.push(extra),
        }
    }

    pub fn remove_device(&mut self, id: &str) {
        self.devices.retain(|device| device.id != id);
    }

    /// Parses the state file. Unknown or malformed entries are skipped: the
    /// file is a convenience and must never stop the GUI from starting.
    pub fn parse(text: &str) -> Result<GuiState, Error> {
        let root = json::parse(text).map_err(Error::Config)?;

        if root.get("version").and_then(Value::as_f64) != Some(f64::from(STATE_VERSION)) {
            return Err(Error::config("unsupported GUI state version"));
        }

        let mut state = GuiState::default();

        for item in root
            .get("devices")
            .and_then(Value::as_array)
            .unwrap_or_default()
        {
            if let Some(extra) = parse_device(item) {
                state.set_device(extra);
            }
        }

        Ok(state)
    }

    pub fn to_json(&self) -> String {
        let devices = self
            .devices
            .iter()
            .map(|device| {
                let mut members = vec![
                    ("id".into(), Value::String(device.id.clone())),
                    (
                        "brightness".into(),
                        Value::Number(f64::from(device.brightness)),
                    ),
                    ("on".into(), Value::Bool(device.on)),
                    ("include_in_all".into(), Value::Bool(device.include_in_all)),
                    (
                        "base".into(),
                        Value::Array(
                            device
                                .base
                                .iter()
                                .map(|color| Value::String(color.to_hex()))
                                .collect(),
                        ),
                    ),
                ];
                write_modes(
                    &mut members,
                    device.mode.as_ref(),
                    &device.zone_modes,
                    &device.mode_extras,
                );
                Value::Object(members)
            })
            .collect();

        Value::Object(vec![
            ("version".into(), Value::Number(f64::from(STATE_VERSION))),
            ("devices".into(), Value::Array(devices)),
        ])
        .to_json_pretty()
    }

    /// A missing file is an empty state.
    pub fn load(path: &Path) -> Result<GuiState, Error> {
        match std::fs::read_to_string(path) {
            Ok(text) => GuiState::parse(&text),
            Err(err) if err.kind() == std::io::ErrorKind::NotFound => Ok(GuiState::default()),
            Err(err) => Err(Error::io(format!("cannot read {}", path.display()), err)),
        }
    }

    pub fn save(&self, path: &Path) -> Result<(), Error> {
        write_atomically(path, &self.to_json())
    }
}

fn parse_device(item: &Value) -> Option<DeviceExtra> {
    let id = item.get("id")?.as_str()?.to_string();
    let brightness = item
        .get("brightness")
        .and_then(Value::as_f64)
        .filter(|value| (0.0..=100.0).contains(value))
        .map_or(100, |value| value.round() as u8);
    let base = item
        .get("base")
        .and_then(Value::as_array)
        .unwrap_or_default()
        .iter()
        .filter_map(|value| value.as_str().and_then(Rgb::parse))
        .collect();
    // Modes that do not parse are dropped like other malformed values.
    let (mode, zone_modes, mode_extras) = read_modes(item, &id).unwrap_or_default();

    Some(DeviceExtra {
        brightness,
        on: item.get("on").and_then(Value::as_bool).unwrap_or(true),
        include_in_all: item
            .get("include_in_all")
            .and_then(Value::as_bool)
            .unwrap_or(true),
        base,
        mode,
        zone_modes,
        mode_extras,
        id,
    })
}

/// `gtk-state.json` next to the given user configuration file.
pub fn path_next_to(config_path: &Path) -> PathBuf {
    config_path.with_file_name(STATE_FILE_NAME)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip() {
        let state = GuiState {
            devices: vec![
                DeviceExtra {
                    brightness: 40,
                    on: false,
                    base: vec![Rgb::new(255, 0, 0), Rgb::new(0, 0, 255)],
                    mode: Some(ModeChoice {
                        speed: Some(2),
                        ..ModeChoice::new("Breathing")
                    }),
                    zone_modes: vec![None, Some(ModeChoice::new("Static"))],
                    mode_extras: ModeExtras {
                        mode: vec![("fade".into(), Value::Bool(true))],
                        zones: Vec::new(),
                    },
                    ..DeviceExtra::new("hid:046d:c08b:1")
                },
                DeviceExtra {
                    include_in_all: false,
                    ..DeviceExtra::new("smbus:x:0x71")
                },
            ],
        };

        assert_eq!(GuiState::parse(&state.to_json()).unwrap(), state);

        // Files without modes, and modes that do not parse, load without them
        let old = GuiState::parse(
            r#"{"version": 1, "devices": [{"id": "a", "on": false},
                {"id": "b", "on": false, "mode": {"speed": 1}}]}"#,
        )
        .unwrap();
        assert!(old.devices.iter().all(|device| device.mode.is_none()));
        assert_eq!(old.devices.len(), 2);
    }

    #[test]
    fn tolerates_bad_entries() {
        let state = GuiState::parse(
            r#"{"version": 1, "devices": [
                {"brightness": 5},
                {"id": "a", "brightness": 400, "base": ["zz", "00ff00"]}
            ]}"#,
        )
        .unwrap();

        assert_eq!(state.devices.len(), 1);
        assert_eq!(state.devices[0].brightness, 100);
        assert_eq!(state.devices[0].base, vec![Rgb::new(0, 255, 0)]);
        assert!(state.devices[0].on);
        assert!(GuiState::parse(r#"{"version": 2}"#).is_err());
    }

    #[test]
    fn file_location() {
        assert_eq!(
            path_next_to(Path::new("/home/u/.config/bootrgb/config.json")),
            PathBuf::from("/home/u/.config/bootrgb/gtk-state.json")
        );
    }
}
