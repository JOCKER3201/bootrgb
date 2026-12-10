// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Raw USB access through usbfs (`/dev/bus/usb/BBB/DDD`) for devices that
//! OpenRGB drives with libusb instead of hidapi: enumeration from sysfs
//! (nothing is opened), vendor control transfers, bulk and interrupt
//! transfers and interface claiming.
//!
//! Control transfers whose recipient is the device (`bmRequestType` 0x40 /
//! 0xC0) need no claimed interface, exactly like libusb on Linux, so they do
//! not disturb a kernel driver bound to one of the interfaces. Bulk
//! transfers need the interface claimed; [`UsbDevice::detach_kernel_driver`]
//! unbinds a kernel driver first (libusb `libusb_detach_kernel_driver`) and
//! the driver is bound again when the [`UsbDevice`] is dropped.

use std::ffi::{c_int, c_uint, c_void};
use std::fs::{self, File, OpenOptions};
use std::io;
use std::os::unix::io::AsRawFd;
use std::path::{Path, PathBuf};
use std::ptr;
use std::time::Duration;

use crate::sys::{self, ioctl, IoctlRequest, IOC_READ, IOC_WRITE};
use crate::sysfs;

/// One USB device (not interface) as sysfs describes it.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct UsbDeviceInfo {
    /// `/sys/devices/.../1-6.2`.
    pub sysfs_path: PathBuf,
    /// `/dev/bus/usb/001/005`.
    pub dev_path: PathBuf,
    pub bus_number: u16,
    pub device_number: u16,
    pub vendor_id: u16,
    pub product_id: u16,
    pub serial: String,
    pub manufacturer: String,
    pub product: String,
    /// Port numbers from the root hub (`libusb_get_port_numbers`), `[6, 2]`
    /// for `1-6.2`.
    pub ports: Vec<u8>,
    /// `usb-<host controller>-<devpath>`, the same form as a HID device's
    /// `HID_PHYS` without `/inputN`, e.g. `usb-0000:0d:00.0-6.2`.
    pub port_path: String,
}

impl UsbDeviceInfo {
    pub fn matches(&self, vendor_id: u16, product_id: u16) -> bool {
        self.vendor_id == vendor_id && self.product_id == product_id
    }

    /// True when the serial number carries information (not empty, not all
    /// zeros).
    pub fn has_serial(&self) -> bool {
        self.serial.chars().any(|c| c != '0' && !c.is_whitespace())
    }

    /// The device id scheme for raw USB devices:
    /// `usb:<vid>:<pid>:<serial>` or, without a usable serial,
    /// `usb:<vid>:<pid>:<port path>`.
    pub fn stable_id(&self) -> String {
        let suffix = if self.has_serial() {
            self.serial.as_str()
        } else {
            self.port_path.as_str()
        };

        format!(
            "usb:{:04x}:{:04x}:{}",
            self.vendor_id, self.product_id, suffix
        )
    }

    /// `USB: 6:2`, the location string OpenRGB builds from the port numbers.
    pub fn location(&self) -> String {
        let ports: Vec<String> = self.ports.iter().map(u8::to_string).collect();
        format!("USB: {}", ports.join(":"))
    }

    pub fn open(&self) -> io::Result<UsbDevice> {
        UsbDevice::open(&self.dev_path)
    }
}

/// Parses a sysfs `devpath` (`6.2`) into port numbers.
pub fn parse_ports(devpath: &str) -> Vec<u8> {
    devpath
        .split('.')
        .filter_map(|port| port.parse::<u8>().ok())
        .collect()
}

/// Reads one USB device directory (`/sys/bus/usb/devices/1-6.2`); `None`
/// for interfaces, root hubs without ids and unreadable entries.
pub fn read_device_info(dir: &Path) -> Option<UsbDeviceInfo> {
    let sysfs_path = fs::canonicalize(dir).ok()?;
    let vendor_id = sysfs::read_hex_u16(sysfs_path.join("idVendor"))?;
    let product_id = sysfs::read_hex_u16(sysfs_path.join("idProduct"))?;
    let bus_number = sysfs::read_string(sysfs_path.join("busnum"))?
        .trim()
        .parse()
        .ok()?;
    let device_number = sysfs::read_string(sysfs_path.join("devnum"))?
        .trim()
        .parse()
        .ok()?;
    let devpath = sysfs::read_string(sysfs_path.join("devpath")).unwrap_or_default();

    // The host controller is the parent of the `usbN` root hub directory.
    let controller = sysfs_path
        .ancestors()
        .find(|path| {
            path.file_name()
                .and_then(|name| name.to_str())
                .and_then(|name| name.strip_prefix("usb"))
                .is_some_and(|number| {
                    !number.is_empty() && number.bytes().all(|b| b.is_ascii_digit())
                })
        })
        .and_then(Path::parent)
        .and_then(Path::file_name)
        .and_then(|name| name.to_str())
        .unwrap_or("")
        .to_string();

    Some(UsbDeviceInfo {
        dev_path: PathBuf::from(format!("/dev/bus/usb/{bus_number:03}/{device_number:03}")),
        bus_number,
        device_number,
        vendor_id,
        product_id,
        serial: sysfs::read_string(sysfs_path.join("serial")).unwrap_or_default(),
        manufacturer: sysfs::read_string(sysfs_path.join("manufacturer")).unwrap_or_default(),
        product: sysfs::read_string(sysfs_path.join("product")).unwrap_or_default(),
        ports: parse_ports(&devpath),
        port_path: format!("usb-{controller}-{devpath}"),
        sysfs_path,
    })
}

/// Lists all USB devices (interfaces excluded), sorted by bus and device
/// number. Nothing is opened.
pub fn enumerate() -> Vec<UsbDeviceInfo> {
    let Ok(entries) = fs::read_dir("/sys/bus/usb/devices") else {
        return Vec::new();
    };

    let mut devices: Vec<UsbDeviceInfo> = entries
        .flatten()
        .filter(|entry| !entry.file_name().to_string_lossy().contains(':'))
        .filter_map(|entry| read_device_info(&entry.path()))
        .collect();

    devices.sort_by_key(|info| (info.bus_number, info.device_number));
    devices
}

/// `struct usbdevfs_ctrltransfer` from <linux/usbdevice_fs.h>.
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

/// `struct usbdevfs_bulktransfer`.
#[repr(C)]
struct BulkTransfer {
    endpoint: c_uint,
    length: c_uint,
    timeout: c_uint,
    data: *mut c_void,
}

/// `struct usbdevfs_ioctl`.
#[repr(C)]
struct UsbIoctl {
    interface: c_int,
    ioctl_code: c_int,
    data: *mut c_void,
}

const USBDEVFS_CONTROL: u32 = sys::ioc(
    IOC_READ | IOC_WRITE,
    b'U',
    0,
    std::mem::size_of::<CtrlTransfer>(),
);
const USBDEVFS_BULK: u32 = sys::ioc(
    IOC_READ | IOC_WRITE,
    b'U',
    2,
    std::mem::size_of::<BulkTransfer>(),
);
const USBDEVFS_CLAIMINTERFACE: u32 = sys::ioc(IOC_READ, b'U', 15, std::mem::size_of::<c_uint>());
const USBDEVFS_RELEASEINTERFACE: u32 = sys::ioc(IOC_READ, b'U', 16, std::mem::size_of::<c_uint>());
const USBDEVFS_IOCTL: u32 = sys::ioc(
    IOC_READ | IOC_WRITE,
    b'U',
    18,
    std::mem::size_of::<UsbIoctl>(),
);
const USBDEVFS_DISCONNECT: u32 = sys::ioc(0, b'U', 22, 0);
const USBDEVFS_CONNECT: u32 = sys::ioc(0, b'U', 23, 0);

fn timeout_millis(timeout: Duration) -> u32 {
    u32::try_from(timeout.as_millis()).unwrap_or(u32::MAX)
}

fn check(ret: c_int) -> io::Result<usize> {
    if ret < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(ret as usize)
    }
}

/// An open usbfs node.
pub struct UsbDevice {
    file: File,
    claimed: Vec<u32>,
    detached: Vec<u32>,
}

impl UsbDevice {
    pub fn open(path: &Path) -> io::Result<UsbDevice> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        Ok(UsbDevice {
            file,
            claimed: Vec::new(),
            detached: Vec::new(),
        })
    }

    /// `libusb_control_transfer`: the direction comes from bit 7 of
    /// `request_type`; `data` is sent (OUT) or filled (IN). Returns the
    /// number of bytes transferred.
    pub fn control_transfer(
        &mut self,
        request_type: u8,
        request: u8,
        value: u16,
        index: u16,
        data: &mut [u8],
        timeout: Duration,
    ) -> io::Result<usize> {
        let length = u16::try_from(data.len()).map_err(|_| {
            io::Error::new(io::ErrorKind::InvalidInput, "control transfer too long")
        })?;
        let mut transfer = CtrlTransfer {
            request_type,
            request,
            value,
            index,
            length,
            timeout: timeout_millis(timeout),
            data: if data.is_empty() {
                ptr::null_mut()
            } else {
                data.as_mut_ptr().cast()
            },
        };

        // SAFETY: `transfer` is a valid usbdevfs_ctrltransfer whose data
        // pointer covers `length` bytes for the duration of the call.
        let ret = unsafe {
            ioctl(
                self.file.as_raw_fd(),
                USBDEVFS_CONTROL as IoctlRequest,
                &mut transfer as *mut CtrlTransfer,
            )
        };
        check(ret)
    }

    /// `libusb_bulk_transfer` on `endpoint` (bit 7 set = IN). The interface
    /// owning the endpoint must be claimed. Returns the bytes transferred.
    pub fn bulk_transfer(
        &mut self,
        endpoint: u8,
        data: &mut [u8],
        timeout: Duration,
    ) -> io::Result<usize> {
        let length = c_uint::try_from(data.len())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "bulk transfer too long"))?;
        let mut transfer = BulkTransfer {
            endpoint: c_uint::from(endpoint),
            length,
            timeout: timeout_millis(timeout),
            data: data.as_mut_ptr().cast(),
        };

        // SAFETY: `transfer` is a valid usbdevfs_bulktransfer whose data
        // pointer covers `length` bytes for the duration of the call.
        let ret = unsafe {
            ioctl(
                self.file.as_raw_fd(),
                USBDEVFS_BULK as IoctlRequest,
                &mut transfer as *mut BulkTransfer,
            )
        };
        check(ret)
    }

    /// Unbinds the kernel driver of `interface` (`USBDEVFS_DISCONNECT`); it
    /// is bound again when this handle is dropped. `ENODATA` (no driver
    /// bound) counts as success.
    pub fn detach_kernel_driver(&mut self, interface: u32) -> io::Result<()> {
        let mut command = UsbIoctl {
            interface: interface as c_int,
            ioctl_code: USBDEVFS_DISCONNECT as c_int,
            data: ptr::null_mut(),
        };

        // SAFETY: `command` is a valid usbdevfs_ioctl without payload.
        let ret = unsafe {
            ioctl(
                self.file.as_raw_fd(),
                USBDEVFS_IOCTL as IoctlRequest,
                &mut command as *mut UsbIoctl,
            )
        };

        match check(ret) {
            Ok(_) => {
                self.detached.push(interface);
                Ok(())
            }
            Err(err) if err.raw_os_error() == Some(61) => Ok(()), // ENODATA
            Err(err) => Err(err),
        }
    }

    /// `libusb_claim_interface`; released when this handle is dropped.
    pub fn claim_interface(&mut self, interface: u32) -> io::Result<()> {
        if self.claimed.contains(&interface) {
            return Ok(());
        }

        let mut number: c_uint = interface;
        // SAFETY: the kernel reads one unsigned int.
        let ret = unsafe {
            ioctl(
                self.file.as_raw_fd(),
                USBDEVFS_CLAIMINTERFACE as IoctlRequest,
                &mut number as *mut c_uint,
            )
        };
        check(ret)?;
        self.claimed.push(interface);
        Ok(())
    }

    /// `libusb_release_interface`.
    pub fn release_interface(&mut self, interface: u32) -> io::Result<()> {
        let mut number: c_uint = interface;
        // SAFETY: the kernel reads one unsigned int.
        let ret = unsafe {
            ioctl(
                self.file.as_raw_fd(),
                USBDEVFS_RELEASEINTERFACE as IoctlRequest,
                &mut number as *mut c_uint,
            )
        };
        self.claimed.retain(|&claimed| claimed != interface);
        check(ret).map(|_| ())
    }

    /// `libusb_interrupt_transfer` on `endpoint` (bit 7 set = IN). usbfs
    /// sends `USBDEVFS_BULK` requests to interrupt endpoints as interrupt
    /// URBs, so this is the same request as [`Self::bulk_transfer`].
    pub fn interrupt_transfer(
        &mut self,
        endpoint: u8,
        data: &mut [u8],
        timeout: Duration,
    ) -> io::Result<usize> {
        self.bulk_transfer(endpoint, data, timeout)
    }

    /// Host-to-device vendor control transfer to the device without data
    /// (`bmRequestType` 0x40).
    pub fn control_out(
        &mut self,
        request: u8,
        value: u16,
        index: u16,
        timeout: Duration,
    ) -> io::Result<()> {
        self.control_transfer(0x40, request, value, index, &mut [], timeout)
            .map(|_| ())
    }

    /// Bulk OUT of `data` to `endpoint` (0x01, ...).
    pub fn bulk_write(
        &mut self,
        endpoint: u8,
        data: &[u8],
        timeout: Duration,
    ) -> io::Result<usize> {
        // The kernel only reads from an OUT buffer, but the ioctl takes a
        // mutable pointer.
        let mut copy = data.to_vec();
        self.bulk_transfer(endpoint & 0x7F, &mut copy, timeout)
    }

    /// Bulk IN from `endpoint` (0x81, ...).
    pub fn bulk_read(
        &mut self,
        endpoint: u8,
        buffer: &mut [u8],
        timeout: Duration,
    ) -> io::Result<usize> {
        self.bulk_transfer(endpoint | 0x80, buffer, timeout)
    }

    /// Interrupt OUT of `data` to `endpoint` (0x01, ...).
    pub fn interrupt_write(
        &mut self,
        endpoint: u8,
        data: &[u8],
        timeout: Duration,
    ) -> io::Result<usize> {
        let mut copy = data.to_vec();
        self.interrupt_transfer(endpoint & 0x7F, &mut copy, timeout)
    }

    /// Interrupt IN from `endpoint` (0x81, ...).
    pub fn interrupt_read(
        &mut self,
        endpoint: u8,
        buffer: &mut [u8],
        timeout: Duration,
    ) -> io::Result<usize> {
        self.interrupt_transfer(endpoint | 0x80, buffer, timeout)
    }
}

impl Drop for UsbDevice {
    fn drop(&mut self) {
        for interface in std::mem::take(&mut self.claimed) {
            let _ = self.release_interface(interface);
        }

        for interface in std::mem::take(&mut self.detached) {
            let mut command = UsbIoctl {
                interface: interface as c_int,
                ioctl_code: USBDEVFS_CONNECT as c_int,
                data: ptr::null_mut(),
            };

            // SAFETY: `command` is a valid usbdevfs_ioctl without payload.
            let _ = unsafe {
                ioctl(
                    self.file.as_raw_fd(),
                    USBDEVFS_IOCTL as IoctlRequest,
                    &mut command as *mut UsbIoctl,
                )
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn request_numbers_match_linux() {
        // Values from <linux/usbdevice_fs.h> on 64-bit targets.
        if std::mem::size_of::<usize>() == 8 {
            assert_eq!(USBDEVFS_CONTROL, 0xC018_5500);
            assert_eq!(USBDEVFS_BULK, 0xC018_5502);
            assert_eq!(USBDEVFS_IOCTL, 0xC010_5512);
        }
        assert_eq!(USBDEVFS_CLAIMINTERFACE, 0x8004_550F);
        assert_eq!(USBDEVFS_RELEASEINTERFACE, 0x8004_5510);
        assert_eq!(USBDEVFS_DISCONNECT, 0x5516);
        assert_eq!(USBDEVFS_CONNECT, 0x5517);
    }

    #[test]
    fn ids_and_locations() {
        let mut info = UsbDeviceInfo {
            vendor_id: 0x0CF2,
            product_id: 0x7750,
            ports: parse_ports("6.2"),
            port_path: "usb-0000:0d:00.0-6.2".into(),
            serial: "0000".into(),
            ..UsbDeviceInfo::default()
        };

        assert_eq!(info.ports, [6, 2]);
        assert_eq!(info.location(), "USB: 6:2");
        assert_eq!(info.stable_id(), "usb:0cf2:7750:usb-0000:0d:00.0-6.2");

        info.serial = "ABC123".into();
        assert_eq!(info.stable_id(), "usb:0cf2:7750:ABC123");
        assert!(parse_ports("").is_empty());
    }
}
