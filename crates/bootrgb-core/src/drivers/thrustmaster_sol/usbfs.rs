// SPDX-License-Identifier: GPL-2.0-or-later
//
//! A minimal usbfs layer: enumerate USB devices from sysfs and exchange
//! interrupt transfers with one claimed interface through `/dev/bus/usb`.
//!
//! OpenRGB uses libusb for the Thrustmaster Sol, whose LED interface is
//! vendor specific (class 255) and therefore has no hidraw node. This file
//! is the only code in the driver that needs `unsafe` (usbfs ioctls). It
//! has no dependency on the driver and is meant to move into the core as a
//! `usb` module next to `hid` and `smbus` when more non-HID USB devices are
//! ported.
//!
//! The interface is claimed with `USBDEVFS_CLAIMINTERFACE`, which fails
//! with `EBUSY` when a kernel driver is bound; unlike libusb's
//! auto-detach that driver is never unbound.

use std::ffi::c_int;
use std::fs::{self, File, OpenOptions};
use std::io;
use std::mem::size_of;
use std::os::unix::io::AsRawFd;
use std::path::Path;
use std::ptr;
use std::time::Duration;

use crate::sys::{self, ioc, ioctl, IoctlRequest, PollFd, IOC_READ, IOC_WRITE};
use crate::sysfs;

const POLLOUT: i16 = 0x004;
const URB_TYPE_INTERRUPT: u8 = 1;

/// `struct usbdevfs_urb` without the trailing iso frame descriptors.
#[repr(C)]
struct Urb {
    kind: u8,
    endpoint: u8,
    status: i32,
    flags: u32,
    buffer: *mut u8,
    buffer_length: i32,
    actual_length: i32,
    start_frame: i32,
    number_of_packets: i32,
    error_count: i32,
    signr: u32,
    usercontext: *mut u8,
}

const SUBMIT_URB: u32 = ioc(IOC_READ, b'U', 10, size_of::<Urb>());
const DISCARD_URB: u32 = ioc(0, b'U', 11, 0);
const REAP_URB: u32 = ioc(IOC_WRITE, b'U', 12, size_of::<*mut Urb>());
const REAP_URB_NDELAY: u32 = ioc(IOC_WRITE, b'U', 13, size_of::<*mut Urb>());
const CLAIM_INTERFACE: u32 = ioc(IOC_READ, b'U', 15, size_of::<u32>());
const RELEASE_INTERFACE: u32 = ioc(IOC_READ, b'U', 16, size_of::<u32>());

/// A USB device as sysfs describes it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UsbDeviceInfo {
    /// Name of the sysfs directory, e.g. `1-2.3` (bus and port path).
    pub sysfs_name: String,
    pub vendor_id: u16,
    pub product_id: u16,
    pub bus: u32,
    pub address: u32,
    pub serial: String,
}

impl UsbDeviceInfo {
    /// `/dev/bus/usb/<bus>/<address>`.
    pub fn dev_path(&self) -> String {
        format!("/dev/bus/usb/{:03}/{:03}", self.bus, self.address)
    }

    /// The location string OpenRGB uses, `<bus>-<address>`.
    pub fn location(&self) -> String {
        format!("USB: {}-{}", self.bus, self.address)
    }
}

/// Lists the USB devices (not their interfaces) known to sysfs.
pub fn enumerate() -> Vec<UsbDeviceInfo> {
    let Ok(entries) = fs::read_dir("/sys/bus/usb/devices") else {
        return Vec::new();
    };

    let mut devices: Vec<UsbDeviceInfo> = entries
        .flatten()
        .filter_map(|entry| read_device(&entry.path(), entry.file_name().to_str()?))
        .collect();

    devices.sort_by_key(|device| (device.bus, device.address));
    devices
}

fn read_device(dir: &Path, name: &str) -> Option<UsbDeviceInfo> {
    // Interfaces are `<device>:<config>.<interface>`; the root hubs
    // `usbN` have no port path and are not interesting
    if name.contains(':') || name.starts_with("usb") {
        return None;
    }

    Some(UsbDeviceInfo {
        sysfs_name: name.to_string(),
        vendor_id: sysfs::read_hex_u16(dir.join("idVendor"))?,
        product_id: sysfs::read_hex_u16(dir.join("idProduct"))?,
        bus: sysfs::read_string(dir.join("busnum"))?
            .trim()
            .parse()
            .ok()?,
        address: sysfs::read_string(dir.join("devnum"))?
            .trim()
            .parse()
            .ok()?,
        serial: sysfs::read_string(dir.join("serial")).unwrap_or_default(),
    })
}

/// An open usbfs node with one claimed interface.
pub struct UsbInterface {
    file: File,
    interface: u32,
}

impl UsbInterface {
    /// Opens the device node and claims `interface`.
    pub fn open(device: &UsbDeviceInfo, interface: u8) -> io::Result<UsbInterface> {
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .open(device.dev_path())?;
        let mut number = u32::from(interface);

        // SAFETY: CLAIMINTERFACE reads one `unsigned int` from the pointer.
        let ret = unsafe {
            ioctl(
                file.as_raw_fd(),
                CLAIM_INTERFACE as IoctlRequest,
                ptr::addr_of_mut!(number),
            )
        };

        if ret < 0 {
            return Err(io::Error::last_os_error());
        }

        Ok(UsbInterface {
            file,
            interface: number,
        })
    }

    /// Sends `data` to interrupt OUT endpoint `endpoint` (address with the
    /// direction bit clear). Returns the bytes transferred.
    pub fn interrupt_out(
        &mut self,
        endpoint: u8,
        data: &[u8],
        timeout: Duration,
    ) -> io::Result<usize> {
        let mut buffer = data.to_vec();
        self.transfer(endpoint & 0x7F, &mut buffer, timeout)
    }

    /// Submits one interrupt URB, waits for it and reaps it. The URB is
    /// always reaped before this returns, so the kernel never keeps a
    /// pointer to a dead buffer.
    fn transfer(
        &mut self,
        endpoint: u8,
        buffer: &mut [u8],
        timeout: Duration,
    ) -> io::Result<usize> {
        let fd = self.file.as_raw_fd();
        let length = c_int::try_from(buffer.len())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "transfer too large"))?;
        let mut urb = Urb {
            kind: URB_TYPE_INTERRUPT,
            endpoint,
            status: 0,
            flags: 0,
            buffer: buffer.as_mut_ptr(),
            buffer_length: length,
            actual_length: 0,
            start_frame: 0,
            number_of_packets: 0,
            error_count: 0,
            signr: 0,
            usercontext: ptr::null_mut(),
        };
        let urb_ptr: *mut Urb = &mut urb;

        // SAFETY: `urb_ptr` and `buffer` stay valid until the URB is reaped
        // below; the kernel only touches them between submit and reap.
        if unsafe { ioctl(fd, SUBMIT_URB as IoctlRequest, urb_ptr) } < 0 {
            return Err(io::Error::last_os_error());
        }

        let completed = wait_completed(fd, timeout);
        let mut reaped: *mut Urb = ptr::null_mut();

        if !matches!(completed, Ok(true)) {
            // Timed out or failed to wait: cancel; a URB that finished in
            // the meantime makes DISCARDURB fail with EINVAL, which is fine
            // SAFETY: DISCARDURB takes the pointer given to SUBMITURB.
            unsafe { ioctl(fd, DISCARD_URB as IoctlRequest, urb_ptr) };
        }

        // After a discard REAPURB returns promptly with -ENOENT status
        let request = if matches!(completed, Ok(true)) {
            REAP_URB_NDELAY
        } else {
            REAP_URB
        };

        // SAFETY: REAPURB writes one pointer into `reaped`.
        if unsafe { ioctl(fd, request as IoctlRequest, ptr::addr_of_mut!(reaped)) } < 0 {
            // Only possible when the device node itself is gone
            return Err(io::Error::last_os_error());
        }

        // SAFETY: the kernel finished with the URB; reading through the raw
        // pointer sees what REAPURB wrote.
        let (status, actual) = unsafe {
            (
                ptr::read_volatile(ptr::addr_of!((*urb_ptr).status)),
                ptr::read_volatile(ptr::addr_of!((*urb_ptr).actual_length)),
            )
        };

        match completed {
            Err(err) => Err(err),
            Ok(false) => Err(io::Error::from(io::ErrorKind::TimedOut)),
            Ok(true) if status == 0 => Ok(usize::try_from(actual).unwrap_or(0)),
            Ok(true) => Err(io::Error::from_raw_os_error(-status)),
        }
    }
}

/// Waits until a completed URB can be reaped (`POLLOUT` on usbfs).
fn wait_completed(fd: c_int, timeout: Duration) -> io::Result<bool> {
    let millis = c_int::try_from(timeout.as_millis()).unwrap_or(c_int::MAX);
    let mut fds = PollFd {
        fd,
        events: POLLOUT,
        revents: 0,
    };

    loop {
        // SAFETY: one valid pollfd structure.
        let ret = unsafe { sys::poll(&mut fds, 1, millis) };

        if ret >= 0 {
            return Ok(ret > 0);
        }

        let err = io::Error::last_os_error();

        if err.kind() != io::ErrorKind::Interrupted {
            return Err(err);
        }
    }
}

impl Drop for UsbInterface {
    fn drop(&mut self) {
        // SAFETY: RELEASEINTERFACE reads one `unsigned int`.
        unsafe {
            ioctl(
                self.file.as_raw_fd(),
                RELEASE_INTERFACE as IoctlRequest,
                ptr::addr_of_mut!(self.interface),
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(target_pointer_width = "64")]
    #[test]
    fn ioctl_numbers_match_the_kernel_headers() {
        assert_eq!(size_of::<Urb>(), 56);
        assert_eq!(SUBMIT_URB, 0x8038_550A);
        assert_eq!(DISCARD_URB, 0x0000_550B);
        assert_eq!(REAP_URB, 0x4008_550C);
        assert_eq!(REAP_URB_NDELAY, 0x4008_550D);
        assert_eq!(CLAIM_INTERFACE, 0x8004_550F);
        assert_eq!(RELEASE_INTERFACE, 0x8004_5510);
    }

    #[test]
    fn formats_paths() {
        let device = UsbDeviceInfo {
            sysfs_name: "1-5".to_string(),
            vendor_id: 0x044F,
            product_id: 0x0422,
            bus: 1,
            address: 7,
            serial: String::new(),
        };

        assert_eq!(device.dev_path(), "/dev/bus/usb/001/007");
        assert_eq!(device.location(), "USB: 1-7");
    }
}
