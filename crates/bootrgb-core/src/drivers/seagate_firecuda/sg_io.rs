// SPDX-License-Identifier: GPL-2.0-or-later
//
//! SCSI generic (`/dev/sgN`) command pass-through with the `SG_IO` ioctl,
//! the part of OpenRGB's `scsiapi` the Seagate driver uses (`scsi_write`).
//!
//! This is the only `unsafe` of the Seagate driver and the only place it
//! calls the kernel, in the same way [`crate::hid`] and [`crate::smbus`] do
//! for their buses. It should move into the core crate next to them when
//! the layers are consolidated.

use std::ffi::{c_int, c_uint, c_ushort, c_void};
use std::fs::{File, OpenOptions};
use std::io;
use std::os::unix::io::AsRawFd;
use std::path::Path;

use crate::sys::{ioctl, IoctlRequest};

/// `SG_IO` from <scsi/sg.h>.
const SG_IO: u32 = 0x2285;
/// `'S'`, the interface id of `struct sg_io_hdr`.
const SG_INTERFACE_ID: c_int = b'S' as c_int;
/// `SG_DXFER_TO_DEV`: the command sends data to the device.
const SG_DXFER_TO_DEV: c_int = -2;

/// OpenRGB's timeout for `scsi_write`, in milliseconds.
const TIMEOUT_MS: c_uint = 20_000;
const SENSE_LENGTH: usize = 32;

/// `struct sg_io_hdr` from <scsi/sg.h>.
#[repr(C)]
struct SgIoHeader {
    interface_id: c_int,
    dxfer_direction: c_int,
    cmd_len: u8,
    mx_sb_len: u8,
    iovec_count: c_ushort,
    dxfer_len: c_uint,
    dxferp: *mut c_void,
    cmdp: *mut u8,
    sbp: *mut u8,
    timeout: c_uint,
    flags: c_uint,
    pack_id: c_int,
    usr_ptr: *mut c_void,
    status: u8,
    masked_status: u8,
    msg_status: u8,
    sb_len_wr: u8,
    host_status: c_ushort,
    driver_status: c_ushort,
    resid: c_int,
    duration: c_uint,
    info: c_uint,
}

/// How a command ended, from the SCSI status fields of the header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Completion {
    /// SCSI status byte (0 = GOOD, 2 = CHECK CONDITION).
    pub status: u8,
    /// Host adapter status (0 = OK).
    pub host_status: u16,
    /// Driver status; the low nibble is the driver's verdict, bit 3
    /// (0x08) means sense data was returned.
    pub driver_status: u16,
}

impl Completion {
    /// True when the device accepted the command.
    pub fn is_good(&self) -> bool {
        self.status == 0 && self.host_status == 0
    }
}

/// An open `/dev/sgN` node.
pub struct ScsiDevice {
    file: File,
}

impl ScsiDevice {
    /// Opens the node read/write (needs permission, the boot service runs
    /// as root).
    pub fn open(path: &Path) -> io::Result<ScsiDevice> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        Ok(ScsiDevice { file })
    }

    /// Sends `cdb` with `data` as the data-out phase (OpenRGB
    /// `scsi_write`).
    pub fn write(&self, cdb: &[u8], data: &[u8]) -> io::Result<Completion> {
        let cmd_len = u8::try_from(cdb.len())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "CDB too long"))?;
        let dxfer_len = c_uint::try_from(data.len())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "data too long"))?;

        // The kernel treats these buffers as input only for a data-out
        // command, but the header wants mutable pointers: use copies.
        let mut cdb = cdb.to_vec();
        let mut data = data.to_vec();
        let mut sense = [0u8; SENSE_LENGTH];

        let mut header = SgIoHeader {
            interface_id: SG_INTERFACE_ID,
            dxfer_direction: SG_DXFER_TO_DEV,
            cmd_len,
            mx_sb_len: SENSE_LENGTH as u8,
            iovec_count: 0,
            dxfer_len,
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

        // SAFETY: `header` is a valid `sg_io_hdr`; the pointers in it refer
        // to `cdb`, `data` and `sense`, which outlive the call and have the
        // lengths the header states. SG_IO completes the command before it
        // returns, so the kernel keeps no reference afterwards.
        let ret = unsafe {
            ioctl(
                self.file.as_raw_fd(),
                SG_IO as IoctlRequest,
                &mut header as *mut SgIoHeader,
            )
        };

        if ret < 0 {
            return Err(io::Error::last_os_error());
        }

        Ok(Completion {
            status: header.status,
            host_status: header.host_status,
            driver_status: header.driver_status,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_matches_the_kernel_layout() {
        #[cfg(target_pointer_width = "64")]
        assert_eq!(std::mem::size_of::<SgIoHeader>(), 88);

        assert_eq!(SG_IO, 0x2285);
        assert_eq!(SG_INTERFACE_ID, 83);
    }

    #[test]
    fn good_status() {
        let good = Completion {
            status: 0,
            host_status: 0,
            driver_status: 0x08,
        };
        assert!(good.is_good());
        assert!(!Completion { status: 2, ..good }.is_good());
        assert!(!Completion {
            host_status: 3,
            ..good
        }
        .is_good());
    }
}
