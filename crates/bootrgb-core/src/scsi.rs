// SPDX-License-Identifier: GPL-2.0-or-later
//
//! SCSI generic (`/dev/sgN`) access: enumeration through sysfs and the
//! `SG_IO` pass-through OpenRGB's `scsiapi_linux.c` uses. Only the write
//! direction (data to the device) is implemented.

use std::ffi::{c_int, c_uchar, c_uint, c_ushort, c_void};
use std::fs::{self, File, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};

use crate::sys::{ioctl, IoctlRequest};

const SCSI_GENERIC_DIR: &str = "/sys/class/scsi_generic";

/// `SG_IO` from <scsi/sg.h>.
const SG_IO: c_int = 0x2285;
/// `SG_DXFER_TO_DEV`.
const SG_DXFER_TO_DEV: c_int = -2;
/// Milliseconds, as in OpenRGB.
const TIMEOUT_MS: c_uint = 20_000;

/// `struct sg_io_hdr` from <scsi/sg.h>.
#[repr(C)]
struct SgIoHdr {
    interface_id: c_int,
    dxfer_direction: c_int,
    cmd_len: c_uchar,
    mx_sb_len: c_uchar,
    iovec_count: c_ushort,
    dxfer_len: c_uint,
    dxferp: *mut c_void,
    cmdp: *mut c_uchar,
    sbp: *mut c_uchar,
    timeout: c_uint,
    flags: c_uint,
    pack_id: c_int,
    usr_ptr: *mut c_void,
    status: c_uchar,
    masked_status: c_uchar,
    msg_status: c_uchar,
    sb_len_wr: c_uchar,
    host_status: c_ushort,
    driver_status: c_ushort,
    resid: c_int,
    duration: c_uint,
    info: c_uint,
}

/// One SCSI generic node, as listed by sysfs.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ScsiInfo {
    /// `/dev/sgN`.
    pub path: PathBuf,
    /// The `device/vendor` attribute, without the trailing newline (SCSI
    /// pads it with spaces).
    pub vendor: String,
    /// The `device/model` attribute, without the trailing newline.
    pub model: String,
    /// `device/wwid` when the kernel exposes one.
    pub wwid: Option<String>,
}

/// Lists the SCSI generic nodes in node-number order.
pub fn enumerate() -> Vec<ScsiInfo> {
    enumerate_in(Path::new(SCSI_GENERIC_DIR), Path::new("/dev"))
}

fn enumerate_in(class_dir: &Path, dev_dir: &Path) -> Vec<ScsiInfo> {
    let Ok(entries) = fs::read_dir(class_dir) else {
        return Vec::new();
    };

    let mut found: Vec<(u32, ScsiInfo)> = Vec::new();

    for entry in entries.flatten() {
        let name = entry.file_name().to_string_lossy().into_owned();
        let Some(number) = name
            .strip_prefix("sg")
            .and_then(|digits| digits.parse::<u32>().ok())
        else {
            continue;
        };

        let device = entry.path().join("device");
        let (Some(vendor), Some(model)) = (
            read_first_line(&device.join("vendor")),
            read_first_line(&device.join("model")),
        ) else {
            continue;
        };

        found.push((
            number,
            ScsiInfo {
                path: dev_dir.join(&name),
                vendor,
                model,
                wwid: read_first_line(&device.join("wwid")).filter(|wwid| !wwid.is_empty()),
            },
        ));
    }

    found.sort_by_key(|(number, _)| *number);
    found.into_iter().map(|(_, info)| info).collect()
}

/// The text up to the first CR or LF, like OpenRGB's enumeration.
fn read_first_line(path: &Path) -> Option<String> {
    let text = fs::read_to_string(path).ok()?;
    let end = text.find(['\r', '\n']).unwrap_or(text.len());
    Some(text[..end].to_string())
}

/// An open SCSI generic node.
pub struct ScsiDevice {
    file: File,
}

impl ScsiDevice {
    pub fn open(path: &Path) -> io::Result<ScsiDevice> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        Ok(ScsiDevice { file })
    }

    /// Sends `cdb` with `data` going to the device (`SG_DXFER_TO_DEV`).
    /// The sense data is collected but not interpreted, like OpenRGB; an
    /// error is returned only when the ioctl itself fails.
    pub fn write(&mut self, data: &[u8], cdb: &[u8]) -> io::Result<()> {
        let mut data = data.to_vec();
        let mut cdb = cdb.to_vec();
        let mut sense = [0u8; 32];

        let mut header = SgIoHdr {
            interface_id: c_int::from(b'S'),
            dxfer_direction: SG_DXFER_TO_DEV,
            cmd_len: u8::try_from(cdb.len())
                .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "CDB too long"))?,
            mx_sb_len: sense.len() as c_uchar,
            iovec_count: 0,
            dxfer_len: c_uint::try_from(data.len())
                .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "data too long"))?,
            dxferp: data.as_mut_ptr().cast(),
            cmdp: cdb.as_mut_ptr(),
            sbp: sense.as_mut_ptr(),
            timeout: TIMEOUT_MS,
            flags: 0,
            pack_id: 0,
            usr_ptr: std::ptr::null_mut(),
            status: 0,
            masked_status: 0,
            msg_status: 0,
            sb_len_wr: 0,
            host_status: 0,
            driver_status: 0,
            resid: 0,
            duration: 0,
            info: 0,
        };

        // SAFETY: `header` and the buffers it points to live until the call
        // returns; the kernel reads `dxfer_len` bytes of `data` and `cmd_len`
        // bytes of `cdb` and writes at most `mx_sb_len` bytes of `sense`.
        let ret = unsafe {
            ioctl(
                self.file.as_raw_fd(),
                SG_IO as IoctlRequest,
                &mut header as *mut SgIoHdr,
            )
        };

        if ret < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_matches_the_kernel_layout() {
        let pointer = std::mem::size_of::<usize>();
        // 4 ints and chars up to dxferp, 3 pointers, then the trailer
        let expected = if pointer == 8 { 88 } else { 64 };
        assert_eq!(std::mem::size_of::<SgIoHdr>(), expected);
    }

    #[test]
    fn enumerates_sysfs_nodes() {
        let root = std::env::temp_dir().join(format!("bootrgb-scsi-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);

        for (node, vendor, model) in [
            ("sg2", "ROG     ", "ESD-S1C        "),
            ("sg10", "ATA     ", "Disk"),
        ] {
            let device = root.join(node).join("device");
            fs::create_dir_all(&device).unwrap();
            fs::write(device.join("vendor"), format!("{vendor}\n")).unwrap();
            fs::write(device.join("model"), format!("{model}\n")).unwrap();
        }
        fs::create_dir_all(root.join("sgx")).unwrap();
        fs::write(
            root.join("sg2").join("device").join("wwid"),
            "t10.ROG 123\n",
        )
        .unwrap();

        let found = enumerate_in(&root, Path::new("/dev"));
        let _ = fs::remove_dir_all(&root);

        assert_eq!(found.len(), 2);
        assert_eq!(found[0].path, Path::new("/dev/sg2"));
        assert!(found[0].vendor.starts_with("ROG"));
        assert!(found[0].model.starts_with("ESD-S1C"));
        assert_eq!(found[0].wwid.as_deref(), Some("t10.ROG 123"));
        assert_eq!(found[1].path, Path::new("/dev/sg10"));
        assert_eq!(found[1].wwid, None);
    }
}
