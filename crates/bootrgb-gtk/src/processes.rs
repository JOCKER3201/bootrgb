// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Finds a running OpenRGB, which would fight with BootRGB over the devices.

use std::fs;

/// `comm` is cut to 15 bytes by the kernel, so `openrgb` and AppImage or
/// development builds named `OpenRGB…` all match by prefix.
pub fn is_openrgb(comm: &str) -> bool {
    comm.trim().to_ascii_lowercase().starts_with("openrgb")
}

pub fn openrgb_running() -> bool {
    let Ok(entries) = fs::read_dir("/proc") else {
        return false;
    };

    entries
        .flatten()
        .filter(|entry| {
            entry
                .file_name()
                .to_str()
                .is_some_and(|name| name.bytes().all(|byte| byte.is_ascii_digit()))
        })
        .filter_map(|entry| fs::read_to_string(entry.path().join("comm")).ok())
        .any(|comm| is_openrgb(&comm))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_openrgb_names() {
        assert!(is_openrgb("openrgb\n"));
        assert!(is_openrgb("OpenRGB"));
        assert!(!is_openrgb("bootrgb-gtk"));
        assert!(!is_openrgb("open"));
    }

    #[test]
    fn scanning_does_not_fail() {
        let _ = openrgb_running();
    }
}
