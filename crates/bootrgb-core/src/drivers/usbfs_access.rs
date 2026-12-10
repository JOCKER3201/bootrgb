// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Raw USB access through usbfs (`/dev/bus/usb/BBB/DDD`), the part of
//! libusb that OpenRGB's non-HID USB drivers use: enumeration with vendor
//! and product ids, detaching the kernel driver, claiming an interface,
//! resetting the device, control transfers, and bulk/interrupt transfers.
//!
//! This is a support module for the `philips_ambx` and `corsair_hydro2`
//! drivers, not a driver. It is the only place of those drivers that calls
//! the kernel (`unsafe` ioctls on the usbfs node), in the same way
//! [`crate::hid`] and [`crate::smbus`] do for their buses. It should move
//! into the core crate next to them when the layers are consolidated.
//!
//! Nothing in here opens a device during enumeration: [`enumerate`] only
//! reads sysfs attributes. Opening, detaching a kernel driver and claiming
//! an interface are separate, explicit calls so drivers can keep detection
//! read-only.
//!
//! Transfers use asynchronous URBs (`USBDEVFS_SUBMITURB` + a poll with a
//! timeout), because the synchronous `USBDEVFS_BULK` ioctl cannot drive
//! interrupt endpoints. A URB that does not complete in time is discarded
//! and reaped before the call returns, so the kernel never writes into
//! memory that is gone.

use std::ffi::{c_int, c_short, c_uint, c_void};
use std::fs::{self, File, OpenOptions};
use std::io;
use std::mem::size_of;
use std::os::unix::io::AsRawFd;
use std::path::{Path, PathBuf};
use std::ptr;
use std::time::Duration;

use crate::sys::{self, ioc, ioctl, IoctlRequest, PollFd, IOC_READ, IOC_WRITE};
use crate::sysfs;

/// `usbfs` URB type of an interrupt transfer (`USBDEVFS_URB_TYPE_INTERRUPT`).
const URB_TYPE_INTERRUPT: u8 = 1;
/// `usbfs` URB type of a bulk transfer (`USBDEVFS_URB_TYPE_BULK`).
const URB_TYPE_BULK: u8 = 3;

/// `ENODATA`: no kernel driver is bound to the interface.
const ENODATA: i32 = 61;
/// `POLLOUT`: a URB has completed and can be reaped.
const POLLOUT: c_short = 0x004;

/// `struct usbdevfs_ctrltransfer`.
#[repr(C)]
struct CtrlTransfer {
    request_type: u8,
    request: u8,
    value: u16,
    index: u16,
    length: u16,
    timeout: u32,
    data: *mut c_void,
}

/// `struct usbdevfs_ioctl`.
#[repr(C)]
struct DriverIoctl {
    interface: c_int,
    code: c_int,
    data: *mut c_void,
}

/// `struct usbdevfs_urb` without the isochronous packet descriptors.
#[repr(C)]
struct Urb {
    kind: u8,
    endpoint: u8,
    status: c_int,
    flags: c_uint,
    buffer: *mut c_void,
    buffer_length: c_int,
    actual_length: c_int,
    start_frame: c_int,
    number_of_packets: c_int,
    error_count: c_int,
    signr: c_uint,
    usercontext: *mut c_void,
}

const USBDEVFS_CONTROL: u32 = ioc(IOC_READ | IOC_WRITE, b'U', 0, size_of::<CtrlTransfer>());
const USBDEVFS_SUBMITURB: u32 = ioc(IOC_READ, b'U', 10, size_of::<Urb>());
const USBDEVFS_DISCARDURB: u32 = ioc(0, b'U', 11, 0);
const USBDEVFS_REAPURBNDELAY: u32 = ioc(IOC_WRITE, b'U', 13, size_of::<*mut c_void>());
const USBDEVFS_CLAIMINTERFACE: u32 = ioc(IOC_READ, b'U', 15, size_of::<c_uint>());
const USBDEVFS_IOCTL: u32 = ioc(IOC_READ | IOC_WRITE, b'U', 18, size_of::<DriverIoctl>());
const USBDEVFS_RESET: u32 = ioc(0, b'U', 20, 0);
/// The sub-request of `USBDEVFS_IOCTL` that unbinds a kernel driver.
const USBDEVFS_DISCONNECT: c_int = ioc(0, b'U', 22, 0) as c_int;

/// The kind of a USB transfer on a non-control endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TransferKind {
    Bulk,
    Interrupt,
}

impl TransferKind {
    fn urb_type(self) -> u8 {
        match self {
            TransferKind::Bulk => URB_TYPE_BULK,
            TransferKind::Interrupt => URB_TYPE_INTERRUPT,
        }
    }
}

/// One USB device as sysfs describes it. Nothing is opened to get this.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UsbDeviceInfo {
    /// The sysfs name, `<bus>-<port path>` (for example `1-5.2`); stable
    /// across boots as long as the device stays in the same port.
    pub name: String,
    /// `/dev/bus/usb/<bus>/<address>`.
    pub path: PathBuf,
    pub vendor_id: u16,
    pub product_id: u16,
    /// USB bus number.
    pub bus: u32,
    /// Device address on the bus (libusb `libusb_get_device_address`).
    pub address: u32,
    /// The `serial` string descriptor, empty when the device has none.
    pub serial: String,
    pub manufacturer: String,
    pub product: String,
}

impl UsbDeviceInfo {
    /// Builds the description from sysfs attribute values: `read(name)`
    /// returns the trimmed content of the attribute `name` (`idVendor`,
    /// `idProduct`, `busnum`, `devnum`, `serial`, ...) or `None`. Returns
    /// `None` when a mandatory attribute is missing (interfaces and other
    /// non-device entries).
    pub fn from_attributes(
        name: &str,
        read: impl Fn(&str) -> Option<String>,
    ) -> Option<UsbDeviceInfo> {
        let vendor_id = sysfs::parse_hex_u16(&read("idVendor")?)?;
        let product_id = sysfs::parse_hex_u16(&read("idProduct")?)?;
        let bus: u32 = read("busnum")?.trim().parse().ok()?;
        let address: u32 = read("devnum")?.trim().parse().ok()?;

        Some(UsbDeviceInfo {
            name: name.to_string(),
            path: PathBuf::from(format!("/dev/bus/usb/{bus:03}/{address:03}")),
            vendor_id,
            product_id,
            bus,
            address,
            serial: read("serial").unwrap_or_default(),
            manufacturer: read("manufacturer").unwrap_or_default(),
            product: read("product").unwrap_or_default(),
        })
    }

    pub fn matches(&self, vendor_id: u16, product_id: u16) -> bool {
        self.vendor_id == vendor_id && self.product_id == product_id
    }

    /// True when the serial number carries information (not empty, not all
    /// zeros).
    pub fn has_serial(&self) -> bool {
        self.serial.chars().any(|c| c != '0' && !c.is_whitespace())
    }

    /// `usb:<vid>:<pid>:<serial>` or, without a usable serial,
    /// `usb:<vid>:<pid>:<sysfs name>`: the id scheme for devices reached
    /// through usbfs.
    pub fn stable_id(&self) -> String {
        let suffix = if self.has_serial() {
            self.serial.as_str()
        } else {
            self.name.as_str()
        };

        format!(
            "usb:{:04x}:{:04x}:{}",
            self.vendor_id, self.product_id, suffix
        )
    }

    /// `<bus>-<address>`, the path string libusb based OpenRGB drivers use
    /// in their location (`USB: 1-5`).
    pub fn libusb_path(&self) -> String {
        format!("{}-{}", self.bus, self.address)
    }

    pub fn open(&self) -> io::Result<UsbDevice> {
        UsbDevice::open(&self.path)
    }
}

/// Lists the USB devices of `/sys/bus/usb/devices`, sorted by bus number
/// and address. Root hubs are included. Nothing is opened.
pub fn enumerate() -> Vec<UsbDeviceInfo> {
    enumerate_in(Path::new("/sys/bus/usb/devices"))
}

fn enumerate_in(root: &Path) -> Vec<UsbDeviceInfo> {
    let Ok(entries) = fs::read_dir(root) else {
        return Vec::new();
    };

    let mut devices: Vec<UsbDeviceInfo> = entries
        .flatten()
        .filter_map(|entry| {
            let name = entry.file_name().into_string().ok()?;
            let dir = entry.path();

            UsbDeviceInfo::from_attributes(&name, |attribute| {
                sysfs::read_string(dir.join(attribute))
            })
        })
        .collect();

    devices.sort_by_key(|device| (device.bus, device.address));
    devices
}

/// An open usbfs node. Interfaces claimed through it are released when it
/// is dropped.
pub struct UsbDevice {
    file: File,
}

/// How a URB wait ended.
enum Completion {
    /// The URB completed and was reaped.
    Done,
    /// The URB did not complete in time; it was discarded and reaped.
    TimedOut,
    /// The kernel may still own the URB.
    Lost,
}

impl UsbDevice {
    /// Opens a usbfs node read/write. Needs permission on the node (the
    /// boot service runs as root).
    pub fn open(path: &Path) -> io::Result<UsbDevice> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        Ok(UsbDevice { file })
    }

    /// Issues `request` with a pointer argument and maps failure to the OS
    /// error.
    fn call<T>(&self, request: u32, argument: *mut T) -> io::Result<c_int> {
        // SAFETY: every caller passes a pointer to a live value of the type
        // the request reads or writes (or null for requests without data);
        // the descriptor stays open for the duration of the call.
        let ret = unsafe { ioctl(self.file.as_raw_fd(), request as IoctlRequest, argument) };

        if ret < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(ret)
        }
    }

    /// Unbinds the kernel driver of `interface` (libusb
    /// `libusb_detach_kernel_driver`). Returns `Ok(false)` when no driver
    /// was bound.
    pub fn detach_kernel_driver(&self, interface: u8) -> io::Result<bool> {
        let mut command = DriverIoctl {
            interface: c_int::from(interface),
            code: USBDEVFS_DISCONNECT,
            data: ptr::null_mut(),
        };

        match self.call(USBDEVFS_IOCTL, &mut command) {
            Ok(_) => Ok(true),
            Err(err) if err.raw_os_error() == Some(ENODATA) => Ok(false),
            Err(err) => Err(err),
        }
    }

    /// Claims `interface` for this process (`libusb_claim_interface`).
    pub fn claim_interface(&self, interface: u8) -> io::Result<()> {
        let mut number = c_uint::from(interface);
        self.call(USBDEVFS_CLAIMINTERFACE, &mut number).map(|_| ())
    }

    /// Resets the device (`libusb_reset_device`). Claimed interfaces stay
    /// bound to this node.
    pub fn reset(&self) -> io::Result<()> {
        self.call::<c_void>(USBDEVFS_RESET, ptr::null_mut())
            .map(|_| ())
    }

    /// A control transfer to the device with a host-to-device
    /// `request_type` (for example 0x40, vendor request to the device).
    /// Returns the number of bytes sent.
    pub fn control_out(
        &self,
        request_type: u8,
        request: u8,
        value: u16,
        index: u16,
        data: &[u8],
        timeout: Duration,
    ) -> io::Result<usize> {
        let length = u16::try_from(data.len())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "control data too long"))?;
        let mut buffer = data.to_vec();
        let mut transfer = CtrlTransfer {
            request_type,
            request,
            value,
            index,
            length,
            timeout: millis(timeout),
            data: if buffer.is_empty() {
                ptr::null_mut()
            } else {
                buffer.as_mut_ptr().cast()
            },
        };

        self.call(USBDEVFS_CONTROL, &mut transfer)
            .map(|sent| sent as usize)
    }

    /// One bulk or interrupt transfer on `endpoint` (bit 7 = device to
    /// host). For an OUT endpoint `data` is sent; for an IN endpoint it is
    /// the receive buffer. Returns the number of bytes transferred. A
    /// transfer that does not finish within `timeout` is cancelled and
    /// reported as [`io::ErrorKind::TimedOut`].
    pub fn transfer(
        &self,
        kind: TransferKind,
        endpoint: u8,
        data: &mut [u8],
        timeout: Duration,
    ) -> io::Result<usize> {
        let length = c_int::try_from(data.len())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "transfer too long"))?;
        let mut buffer = data.to_vec();
        let mut urb = Box::new(Urb {
            kind: kind.urb_type(),
            endpoint,
            status: 0,
            flags: 0,
            buffer: buffer.as_mut_ptr().cast(),
            buffer_length: length,
            actual_length: 0,
            start_frame: 0,
            number_of_packets: 0,
            error_count: 0,
            signr: 0,
            usercontext: ptr::null_mut(),
        });
        let urb_ptr: *mut Urb = &mut *urb;

        self.call(USBDEVFS_SUBMITURB, urb_ptr)?;

        match self.wait_for_urb(urb_ptr, timeout) {
            Completion::Done => {
                if urb.status < 0 {
                    return Err(io::Error::from_raw_os_error(-urb.status));
                }

                let received = usize::try_from(urb.actual_length)
                    .unwrap_or(0)
                    .min(buffer.len());
                data[..received].copy_from_slice(&buffer[..received]);
                Ok(received)
            }
            Completion::TimedOut => Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "USB transfer timed out",
            )),
            Completion::Lost => {
                // The kernel may still write to the URB and its buffer;
                // leaking them is the only safe thing left to do.
                std::mem::forget(urb);
                std::mem::forget(buffer);
                Err(io::Error::other("USB transfer could not be cancelled"))
            }
        }
    }

    fn wait_for_urb(&self, urb: *mut Urb, timeout: Duration) -> Completion {
        if self.completed(timeout) {
            return if self.reap() == Some(urb) {
                Completion::Done
            } else {
                Completion::Lost
            };
        }

        // Timed out (or polling failed): cancel and collect the URB. The
        // discard fails harmlessly when the URB has just completed.
        let _ = self.call(USBDEVFS_DISCARDURB, urb);

        if self.completed(Duration::from_secs(1)) && self.reap() == Some(urb) {
            Completion::TimedOut
        } else {
            Completion::Lost
        }
    }

    /// Waits until a URB of this node has completed.
    fn completed(&self, timeout: Duration) -> bool {
        let mut fds = PollFd {
            fd: self.file.as_raw_fd(),
            events: POLLOUT,
            revents: 0,
        };
        let millis = c_int::try_from(timeout.as_millis()).unwrap_or(c_int::MAX);

        // SAFETY: one valid pollfd structure.
        let ret = unsafe { sys::poll(&mut fds, 1, millis) };
        ret > 0 && fds.revents & POLLOUT != 0
    }

    /// Takes one completed URB off the node's queue.
    fn reap(&self) -> Option<*mut Urb> {
        let mut reaped: *mut Urb = ptr::null_mut();
        self.call(USBDEVFS_REAPURBNDELAY, &mut reaped).ok()?;
        Some(reaped)
    }
}

fn millis(timeout: Duration) -> u32 {
    u32::try_from(timeout.as_millis()).unwrap_or(u32::MAX)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    fn attributes(pairs: &[(&str, &str)]) -> impl Fn(&str) -> Option<String> {
        let map: HashMap<String, String> = pairs
            .iter()
            .map(|(key, value)| (key.to_string(), value.to_string()))
            .collect();
        move |name| map.get(name).cloned()
    }

    #[test]
    fn parses_sysfs_attributes() {
        let read = attributes(&[
            ("idVendor", "1b1c"),
            ("idProduct", "0c09"),
            ("busnum", "1"),
            ("devnum", "7"),
            ("serial", "0000"),
            ("manufacturer", "Corsair"),
            ("product", "H100i"),
        ]);
        let info = UsbDeviceInfo::from_attributes("1-5.2", read).unwrap();

        assert!(info.matches(0x1B1C, 0x0C09));
        assert_eq!(info.path, PathBuf::from("/dev/bus/usb/001/007"));
        assert_eq!(info.libusb_path(), "1-7");
        assert!(!info.has_serial());
        assert_eq!(info.stable_id(), "usb:1b1c:0c09:1-5.2");

        let with_serial = UsbDeviceInfo {
            serial: "A1B2".to_string(),
            ..info
        };
        assert_eq!(with_serial.stable_id(), "usb:1b1c:0c09:A1B2");
    }

    #[test]
    fn skips_entries_that_are_not_devices() {
        // An interface directory has no idVendor
        let read = attributes(&[("bInterfaceNumber", "00")]);
        assert_eq!(UsbDeviceInfo::from_attributes("1-5:1.0", read), None);

        let missing_bus = attributes(&[("idVendor", "0471"), ("idProduct", "083f")]);
        assert_eq!(UsbDeviceInfo::from_attributes("1-1", missing_bus), None);
    }

    #[test]
    fn ioctl_numbers_match_the_kernel_headers() {
        // Values of <linux/usbdevice_fs.h> on 64-bit Linux
        #[cfg(target_pointer_width = "64")]
        {
            assert_eq!(size_of::<CtrlTransfer>(), 24);
            assert_eq!(size_of::<Urb>(), 56);
            assert_eq!(size_of::<DriverIoctl>(), 16);
            assert_eq!(USBDEVFS_CONTROL, 0xC018_5500);
            assert_eq!(USBDEVFS_SUBMITURB, 0x8038_550A);
            assert_eq!(USBDEVFS_REAPURBNDELAY, 0x4008_550D);
            assert_eq!(USBDEVFS_IOCTL, 0xC010_5512);
        }

        assert_eq!(USBDEVFS_DISCARDURB, 0x0000_550B);
        assert_eq!(USBDEVFS_CLAIMINTERFACE, 0x8004_550F);
        assert_eq!(USBDEVFS_RESET, 0x0000_5514);
        assert_eq!(USBDEVFS_DISCONNECT, 0x5516);
    }

    #[test]
    fn transfer_kinds_map_to_urb_types() {
        assert_eq!(TransferKind::Interrupt.urb_type(), 1);
        assert_eq!(TransferKind::Bulk.urb_type(), 3);
    }
}
