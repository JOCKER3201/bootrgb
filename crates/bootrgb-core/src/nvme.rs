// SPDX-License-Identifier: GPL-2.0-or-later
//
//! NVMe controller character devices (`/dev/nvmeN`): enumeration through
//! sysfs and the admin command pass-through (`NVME_IOCTL_ADMIN_CMD`) that
//! OpenRGB's XPG Spectrix S40G interface takes from libnvme.

use std::fs::{self, File, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};

use crate::sys::{ioc, ioctl, IoctlRequest, IOC_READ, IOC_WRITE};

const NVME_CLASS_DIR: &str = "/sys/class/nvme";

/// `struct nvme_passthru_cmd` from <linux/nvme_ioctl.h>.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct AdminCommand {
    pub opcode: u8,
    pub flags: u8,
    pub rsvd1: u16,
    pub nsid: u32,
    pub cdw2: u32,
    pub cdw3: u32,
    pub metadata: u64,
    pub addr: u64,
    pub metadata_len: u32,
    pub data_len: u32,
    pub cdw10: u32,
    pub cdw11: u32,
    pub cdw12: u32,
    pub cdw13: u32,
    pub cdw14: u32,
    pub cdw15: u32,
    pub timeout_ms: u32,
    pub result: u32,
}

/// `NVME_IOCTL_ADMIN_CMD`, `_IOWR('N', 0x41, struct nvme_passthru_cmd)`.
const NVME_IOCTL_ADMIN_CMD: u32 = ioc(
    IOC_READ | IOC_WRITE,
    b'N',
    0x41,
    std::mem::size_of::<AdminCommand>(),
);

/// One NVMe controller, as listed by sysfs.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NvmeInfo {
    /// `/dev/nvmeN`.
    pub path: PathBuf,
    /// The `model` attribute as the kernel reports it (padded, with the
    /// trailing newline removed).
    pub model: String,
    /// The `serial` attribute, trimmed; empty when missing.
    pub serial: String,
}

/// Lists the NVMe controllers in controller-number order.
pub fn enumerate() -> Vec<NvmeInfo> {
    enumerate_in(Path::new(NVME_CLASS_DIR), Path::new("/dev"))
}

fn enumerate_in(class_dir: &Path, dev_dir: &Path) -> Vec<NvmeInfo> {
    let Ok(entries) = fs::read_dir(class_dir) else {
        return Vec::new();
    };

    let mut found: Vec<(u32, NvmeInfo)> = Vec::new();

    for entry in entries.flatten() {
        let name = entry.file_name().to_string_lossy().into_owned();
        let Some(number) = name
            .strip_prefix("nvme")
            .and_then(|digits| digits.parse::<u32>().ok())
        else {
            continue;
        };

        let Ok(model) = fs::read_to_string(entry.path().join("model")) else {
            continue;
        };

        let serial = fs::read_to_string(entry.path().join("serial")).unwrap_or_default();

        found.push((
            number,
            NvmeInfo {
                path: dev_dir.join(&name),
                model: model.trim_end_matches(['\r', '\n']).to_string(),
                serial: serial.trim().to_string(),
            },
        ));
    }

    found.sort_by_key(|(number, _)| *number);
    found.into_iter().map(|(_, info)| info).collect()
}

/// An open NVMe controller node.
pub struct NvmeDevice {
    file: File,
}

impl NvmeDevice {
    pub fn open(path: &Path) -> io::Result<NvmeDevice> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        Ok(NvmeDevice { file })
    }

    /// Submits an admin command. `data` is the command's data buffer (read
    /// or written depending on the opcode); the command's `addr` and
    /// `data_len` are set from it. Returns the completion's result dword.
    pub fn admin_passthru(&mut self, command: &AdminCommand, data: &mut [u8]) -> io::Result<u32> {
        let mut command = *command;
        command.addr = data.as_mut_ptr() as usize as u64;
        command.data_len = u32::try_from(data.len())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "data too long"))?;

        // SAFETY: `command` is a plain `repr(C)` struct of the size the
        // ioctl number encodes, and `addr`/`data_len` describe `data`, which
        // outlives the call.
        let ret = unsafe {
            ioctl(
                self.file.as_raw_fd(),
                NVME_IOCTL_ADMIN_CMD as IoctlRequest,
                &mut command as *mut AdminCommand,
            )
        };

        if ret < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(command.result)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_layout() {
        assert_eq!(std::mem::size_of::<AdminCommand>(), 72);
        assert_eq!(NVME_IOCTL_ADMIN_CMD, 0xC048_4E41);
    }

    #[test]
    fn enumerates_sysfs_nodes() {
        let root = std::env::temp_dir().join(format!("bootrgb-nvme-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);

        for (node, model, serial) in [
            ("nvme1", "XPG SPECTRIX S40G  ", "ABC123"),
            ("nvme0", "Other", "Z"),
        ] {
            let dir = root.join(node);
            fs::create_dir_all(&dir).unwrap();
            fs::write(dir.join("model"), format!("{model}\n")).unwrap();
            fs::write(dir.join("serial"), format!("{serial}   \n")).unwrap();
        }
        fs::create_dir_all(root.join("nvme-subsys0")).unwrap();

        let found = enumerate_in(&root, Path::new("/dev"));
        let _ = fs::remove_dir_all(&root);

        assert_eq!(found.len(), 2);
        assert_eq!(found[0].path, Path::new("/dev/nvme0"));
        assert_eq!(found[1].path, Path::new("/dev/nvme1"));
        assert_eq!(found[1].model, "XPG SPECTRIX S40G  ");
        assert_eq!(found[1].serial, "ABC123");
    }
}
