// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Named profiles: saved copies of a whole configuration, kept by BootRGB in
//! the user's configuration folder (`~/.config/bootrgb/profiles/<name>.json`,
//! the same format as `config.json`). They belong to BootRGB alone: nothing
//! here reads or writes OpenRGB's profiles.
//!
//! The active configuration stays `config.json`; loading a profile copies
//! it there (the CLI) or into the window's unsaved state (the GUI).

use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use crate::config::Config;
use crate::error::Error;

/// Longest profile name, in characters.
pub const MAX_NAME_LEN: usize = 64;

const EXTENSION: &str = "json";

/// The profile folder next to the user's configuration file `config`.
pub fn profiles_dir(config: &Path) -> PathBuf {
    config
        .parent()
        .map_or_else(|| PathBuf::from("profiles"), |dir| dir.join("profiles"))
}

/// Accepts 1 to [`MAX_NAME_LEN`] characters without path separators,
/// control characters or surrounding spaces, not starting with a dot.
pub fn check_name(name: &str) -> Result<(), Error> {
    let problem = if name.trim().is_empty() {
        Some("a profile needs a name")
    } else if name.chars().count() > MAX_NAME_LEN {
        Some("a profile name is at most 64 characters long")
    } else if name.trim() != name {
        Some("a profile name cannot start or end with a space")
    } else if name.starts_with('.') {
        Some("a profile name cannot start with a dot")
    } else if name
        .chars()
        .any(|ch| ch == '/' || ch == '\\' || ch.is_control())
    {
        Some("a profile name cannot contain slashes or control characters")
    } else {
        None
    };

    match problem {
        Some(message) => Err(Error::config(format!("`{name}`: {message}"))),
        None => Ok(()),
    }
}

/// The file of profile `name` in `dir`.
pub fn profile_path(dir: &Path, name: &str) -> Result<PathBuf, Error> {
    check_name(name)?;
    Ok(dir.join(format!("{name}.{EXTENSION}")))
}

/// The names of the profiles in `dir`, sorted case-insensitively; an
/// absent folder has none.
pub fn list(dir: &Path) -> Vec<String> {
    let Ok(entries) = fs::read_dir(dir) else {
        return Vec::new();
    };

    let mut names: Vec<String> = entries
        .flatten()
        .filter(|entry| entry.file_type().is_ok_and(|kind| kind.is_file()))
        .filter_map(|entry| {
            let path = entry.path();
            (path.extension()? == EXTENSION)
                .then(|| path.file_stem()?.to_str().map(str::to_string))
                .flatten()
        })
        .filter(|name| check_name(name).is_ok())
        .collect();

    names.sort_by_key(|name| name.to_lowercase());
    names
}

pub fn exists(dir: &Path, name: &str) -> bool {
    profile_path(dir, name).is_ok_and(|path| path.is_file())
}

pub fn load(dir: &Path, name: &str) -> Result<Config, Error> {
    let path = profile_path(dir, name)?;

    if !path.is_file() {
        return Err(Error::NotFound(format!("profile `{name}`")));
    }

    Config::load(&path)
}

/// Writes profile `name` atomically, creating the folder; an existing
/// profile of that name is replaced.
pub fn save(dir: &Path, name: &str, config: &Config) -> Result<(), Error> {
    config.save(&profile_path(dir, name)?)
}

pub fn delete(dir: &Path, name: &str) -> Result<(), Error> {
    let path = profile_path(dir, name)?;

    fs::remove_file(&path).map_err(|err| match err.kind() {
        io::ErrorKind::NotFound => Error::NotFound(format!("profile `{name}`")),
        _ => Error::io(format!("cannot delete {}", path.display()), err),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{DeviceConfig, Rgb};

    fn temp_dir(tag: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("bootrgb-profiles-{tag}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        dir
    }

    #[test]
    fn profile_names() {
        for good in ["main", "Night 2", "gra – czerwony", "a.b"] {
            assert!(check_name(good).is_ok(), "{good}");
        }
        for bad in ["", "  ", " x", "x ", ".hidden", "a/b", "a\\b", "a\nb"] {
            assert!(check_name(bad).is_err(), "{bad:?}");
        }
        assert!(check_name(&"x".repeat(64)).is_ok());
        assert!(check_name(&"x".repeat(65)).is_err());
        assert_eq!(
            profile_path(Path::new("/p"), "night").unwrap(),
            Path::new("/p/night.json")
        );
        assert_eq!(
            profiles_dir(Path::new("/home/u/.config/bootrgb/config.json")),
            Path::new("/home/u/.config/bootrgb/profiles")
        );
    }

    #[test]
    fn save_list_load_delete() {
        let dir = temp_dir("roundtrip");
        assert!(list(&dir).is_empty());
        assert!(matches!(load(&dir, "night"), Err(Error::NotFound(_))));

        let mut config = Config::default();
        config
            .devices
            .push(DeviceConfig::new("dev", "Dev", vec![Rgb::new(1, 2, 3)]));

        save(&dir, "night", &config).unwrap();
        save(&dir, "Day", &Config::default()).unwrap();
        fs::write(dir.join("notes.txt"), "x").unwrap();
        fs::write(dir.join(".hidden.json"), "{}").unwrap();

        assert_eq!(list(&dir), ["Day", "night"]);
        assert!(exists(&dir, "night"));
        assert_eq!(load(&dir, "night").unwrap(), config);

        delete(&dir, "night").unwrap();
        assert_eq!(list(&dir), ["Day"]);
        assert!(matches!(delete(&dir, "night"), Err(Error::NotFound(_))));
        assert!(save(&dir, "../escape", &config).is_err());

        fs::remove_dir_all(&dir).unwrap();
    }
}
