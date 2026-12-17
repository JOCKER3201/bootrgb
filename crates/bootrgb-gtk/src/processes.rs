// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Finds other programs that drive the devices: a running OpenRGB, which
//! would fight with BootRGB over them, and a running `bootrgb apply` (the
//! boot service, also restarted after waking from sleep).

use std::fs;
use std::path::PathBuf;

/// `comm` is cut to 15 bytes by the kernel, so `openrgb` and AppImage or
/// development builds named `OpenRGB…` all match by prefix.
pub fn is_openrgb(comm: &str) -> bool {
    comm.trim().to_ascii_lowercase().starts_with("openrgb")
}

/// Whether a `/proc/<pid>/cmdline` (arguments separated by NUL bytes) is
/// `bootrgb apply`, with or without options.
pub fn is_bootrgb_apply(cmdline: &[u8]) -> bool {
    let mut args = cmdline.split(|&byte| byte == 0);
    let program_is_bootrgb = args
        .next()
        .is_some_and(|program| program.rsplit(|&byte| byte == b'/').next() == Some(b"bootrgb"));
    program_is_bootrgb && args.any(|arg| arg == b"apply")
}

/// The `/proc/<pid>` directories of all processes.
fn processes() -> impl Iterator<Item = PathBuf> {
    fs::read_dir("/proc")
        .into_iter()
        .flatten()
        .flatten()
        .filter(|entry| {
            entry
                .file_name()
                .to_str()
                .is_some_and(|name| name.bytes().all(|byte| byte.is_ascii_digit()))
        })
        .map(|entry| entry.path())
}

pub fn openrgb_running() -> bool {
    processes()
        .filter_map(|process| fs::read_to_string(process.join("comm")).ok())
        .any(|comm| is_openrgb(&comm))
}

pub fn bootrgb_apply_running() -> bool {
    processes()
        .filter_map(|process| fs::read(process.join("cmdline")).ok())
        .any(|cmdline| is_bootrgb_apply(&cmdline))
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
    fn matches_the_boot_service() {
        assert!(is_bootrgb_apply(b"/usr/bin/bootrgb\0apply\0"));
        assert!(is_bootrgb_apply(b"bootrgb\0-w\05\0apply\0"));
        assert!(!is_bootrgb_apply(b"/usr/bin/bootrgb\0list\0"));
        assert!(!is_bootrgb_apply(b"/usr/bin/bootrgb-gtk\0"));
        assert!(!is_bootrgb_apply(b"/usr/bin/vim\0apply\0"));
        assert!(!is_bootrgb_apply(b""));
    }

    #[test]
    fn scanning_does_not_fail() {
        let _ = openrgb_running();
        let _ = bootrgb_apply_running();
    }
}
