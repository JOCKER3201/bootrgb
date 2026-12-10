// SPDX-License-Identifier: GPL-2.0-or-later
//
//! A pure-Rust hidraw layer: enumeration with the same matching data
//! hidapi gives OpenRGB (vendor/product id, USB interface number, usage page
//! and usage of the report descriptor's collections), and report I/O.

use std::ffi::c_ulong;
use std::fs::{self, File, OpenOptions};
use std::io::{self, Read, Write};
use std::os::unix::io::AsRawFd;
use std::path::{Path, PathBuf};
use std::time::Duration;

use crate::sys::{self, ioctl, IoctlRequest, PollFd, IOC_READ, IOC_WRITE, POLLIN};
use crate::sysfs;

pub const BUS_USB: u16 = 0x03;
pub const BUS_BLUETOOTH: u16 = 0x05;
pub const BUS_I2C: u16 = 0x18;

/// A usage page / usage pair of a report descriptor collection.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct HidUsage {
    pub page: u16,
    pub usage: u16,
}

/// One hidraw node, with what hidapi's `hid_device_info` would report.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HidDeviceInfo {
    /// `/dev/hidrawN`.
    pub path: PathBuf,
    /// The HID device directory in sysfs.
    pub sysfs_path: PathBuf,
    /// `BUS_USB`, `BUS_BLUETOOTH`, ...
    pub bus_type: u16,
    pub vendor_id: u16,
    pub product_id: u16,
    /// `bInterfaceNumber` for USB devices, `None` otherwise (hidapi: -1).
    pub interface_number: Option<u8>,
    /// `HID_UNIQ`; may be empty or all zeros.
    pub serial: String,
    /// `HID_NAME`, usually "Manufacturer Product".
    pub name: String,
    /// USB `manufacturer` string, empty when unknown.
    pub manufacturer: String,
    /// USB `product` string, else `HID_NAME`.
    pub product: String,
    /// `HID_PHYS`, e.g. `usb-0000:73:00.4-2.1.2/input1`.
    pub physical_path: String,
    /// Usage pairs in the order hidapi enumerates them; the first one is
    /// what a single-usage hidapi build reports.
    pub usages: Vec<HidUsage>,
}

impl HidDeviceInfo {
    pub fn matches(&self, vendor_id: u16, product_id: u16) -> bool {
        self.vendor_id == vendor_id && self.product_id == product_id
    }

    pub fn has_usage(&self, page: u16, usage: u16) -> bool {
        self.usages.contains(&HidUsage { page, usage })
    }

    pub fn has_usage_page(&self, page: u16) -> bool {
        self.usages.iter().any(|item| item.page == page)
    }

    /// True when the serial number carries information (not empty, not all
    /// zeros).
    pub fn has_serial(&self) -> bool {
        self.serial.chars().any(|c| c != '0' && !c.is_whitespace())
    }

    /// The physical path without the `/inputN` interface suffix, so all
    /// interfaces of one device share it.
    pub fn port_path(&self) -> &str {
        match self.physical_path.rsplit_once("/input") {
            Some((port, interface)) if interface.bytes().all(|b| b.is_ascii_digit()) => port,
            _ => &self.physical_path,
        }
    }

    /// The device id scheme for HID devices:
    /// `hid:<vid>:<pid>:<serial>` or, without a usable serial,
    /// `hid:<vid>:<pid>:<port path>`.
    pub fn stable_id(&self) -> String {
        let suffix = if self.has_serial() {
            self.serial.as_str()
        } else {
            self.port_path()
        };

        format!(
            "hid:{:04x}:{:04x}:{}",
            self.vendor_id, self.product_id, suffix
        )
    }

    /// `HID: /dev/hidrawN`, the location string OpenRGB uses.
    pub fn location(&self) -> String {
        format!("HID: {}", self.path.display())
    }

    pub fn open(&self) -> io::Result<HidDevice> {
        HidDevice::open(&self.path)
    }
}

fn hid_item_size(descriptor: &[u8], pos: usize) -> Option<(usize, usize)> {
    let key = descriptor[pos];

    // Long item: the next byte holds the data length
    if key & 0xF0 == 0xF0 {
        return descriptor
            .get(pos + 1)
            .map(|&length| (usize::from(length), 3));
    }

    match key & 0x03 {
        3 => Some((4, 1)),
        size => Some((usize::from(size), 1)),
    }
}

fn hid_item_value(descriptor: &[u8], length: usize, pos: usize) -> u32 {
    if pos + length >= descriptor.len() {
        return 0;
    }

    match length {
        1 => u32::from(descriptor[pos + 1]),
        2 => u32::from(u16::from_le_bytes([
            descriptor[pos + 1],
            descriptor[pos + 2],
        ])),
        4 => u32::from_le_bytes([
            descriptor[pos + 1],
            descriptor[pos + 2],
            descriptor[pos + 3],
            descriptor[pos + 4],
        ]),
        _ => 0,
    }
}

/// Extracts the usage page / usage pairs of a report descriptor the way
/// hidapi's Linux backend does (`get_next_hid_usage`): every Collection
/// item preceded by a Usage item yields the current pair. If the
/// descriptor has no collection, the last usage is returned on its own.
/// A malformed descriptor ends the list at the malformed item.
pub fn parse_usages(descriptor: &[u8]) -> Vec<HidUsage> {
    let mut usages = Vec::new();
    let mut pos = 0;
    let mut page: u16 = 0;
    let mut usage: u16 = 0;
    let mut usage_found = false;

    while pos < descriptor.len() {
        let Some((length, key_size)) = hid_item_size(descriptor, pos) else {
            return usages;
        };

        match descriptor[pos] & 0xFC {
            // Usage Page (global)
            0x04 => page = hid_item_value(descriptor, length, pos) as u16,
            // Usage (local); a 4-byte usage carries its own page
            0x08 => {
                let value = hid_item_value(descriptor, length, pos);

                if length == 4 {
                    page = (value >> 16) as u16;
                }

                usage = value as u16;
                usage_found = true;
            }
            // Collection (main)
            0xA0 => {
                if usage_found {
                    usages.push(HidUsage { page, usage });
                }
                usage_found = false;
            }
            // Input, Output, Feature, End Collection (main)
            0x80 | 0x90 | 0xB0 | 0xC0 => usage_found = false,
            _ => {}
        }

        pos += length + key_size;
    }

    if usages.is_empty() && usage_found {
        usages.push(HidUsage { page, usage });
    }

    usages
}

fn parse_hid_id(value: &str) -> Option<(u16, u16, u16)> {
    let mut parts = value.split(':');
    let bus = u16::from_str_radix(parts.next()?, 16).ok()?;
    let vendor = u32::from_str_radix(parts.next()?, 16).ok()?;
    let product = u32::from_str_radix(parts.next()?, 16).ok()?;
    Some((bus, vendor as u16, product as u16))
}

/// Reads one hidraw node's information from sysfs; `None` if the node has
/// no HID parent.
pub fn read_device_info(hidraw_class_dir: &Path, dev_path: PathBuf) -> Option<HidDeviceInfo> {
    let hid_dir = fs::canonicalize(hidraw_class_dir.join("device")).ok()?;
    let uevent = fs::read_to_string(hid_dir.join("uevent")).ok()?;
    let (bus_type, vendor_id, product_id) = parse_hid_id(sysfs::uevent_value(&uevent, "HID_ID")?)?;
    let name = sysfs::uevent_value(&uevent, "HID_NAME")
        .unwrap_or("")
        .to_string();

    let mut interface_number = None;
    let mut manufacturer = String::new();
    let mut product = name.clone();

    if bus_type == BUS_USB {
        if let Some(interface_dir) = hid_dir.parent() {
            interface_number = sysfs::read_string(interface_dir.join("bInterfaceNumber"))
                .and_then(|text| u8::from_str_radix(text.trim(), 16).ok());

            if let Some(usb_dir) = interface_dir.parent() {
                manufacturer = sysfs::read_string(usb_dir.join("manufacturer")).unwrap_or_default();
                if let Some(text) = sysfs::read_string(usb_dir.join("product")) {
                    product = text;
                }
            }
        }
    }

    let descriptor = fs::read(hid_dir.join("report_descriptor")).unwrap_or_default();

    Some(HidDeviceInfo {
        path: dev_path,
        bus_type,
        vendor_id,
        product_id,
        interface_number,
        serial: sysfs::uevent_value(&uevent, "HID_UNIQ")
            .unwrap_or("")
            .to_string(),
        name,
        manufacturer,
        product,
        physical_path: sysfs::uevent_value(&uevent, "HID_PHYS")
            .unwrap_or("")
            .to_string(),
        usages: parse_usages(&descriptor),
        sysfs_path: hid_dir,
    })
}

/// Lists all hidraw nodes, sorted by node number. Nothing is opened.
pub fn enumerate() -> Vec<HidDeviceInfo> {
    let Ok(entries) = fs::read_dir("/sys/class/hidraw") else {
        return Vec::new();
    };

    let mut devices: Vec<(u32, HidDeviceInfo)> = entries
        .flatten()
        .filter_map(|entry| {
            let file_name = entry.file_name();
            let name = file_name.to_str()?;
            let number = name.strip_prefix("hidraw")?.parse::<u32>().ok()?;
            let info = read_device_info(&entry.path(), PathBuf::from(format!("/dev/{name}")))?;
            Some((number, info))
        })
        .collect();

    devices.sort_by_key(|(number, _)| *number);
    devices.into_iter().map(|(_, info)| info).collect()
}

const fn hid_ioc(nr: u8, len: usize) -> u32 {
    sys::ioc(IOC_READ | IOC_WRITE, b'H', nr, len)
}

const HID_SFEATURE: u8 = 0x06;
const HID_GFEATURE: u8 = 0x07;
const HID_GINPUT: u8 = 0x0A;

/// An open hidraw node.
pub struct HidDevice {
    file: File,
}

impl HidDevice {
    pub fn open(path: &Path) -> io::Result<HidDevice> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        Ok(HidDevice { file })
    }

    /// Sends an output report; `data[0]` is the report id (0 if the device
    /// uses none). Returns the number of bytes written.
    pub fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        self.file.write(data)
    }

    /// Reads one input report into `buffer` (with the report id first when
    /// the device uses numbered reports). Returns 0 when nothing arrived
    /// within `timeout`.
    pub fn read_timeout(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        let mut fds = PollFd {
            fd: self.file.as_raw_fd(),
            events: POLLIN,
            revents: 0,
        };
        let millis = i32::try_from(timeout.as_millis()).unwrap_or(i32::MAX);

        // SAFETY: one valid pollfd structure.
        let ret = unsafe { sys::poll(&mut fds, 1 as c_ulong, millis) };

        if ret < 0 {
            return Err(io::Error::last_os_error());
        }

        if ret == 0 {
            return Ok(0);
        }

        self.file.read(buffer)
    }

    fn report_ioctl(&mut self, nr: u8, buffer: *mut u8, len: usize) -> io::Result<usize> {
        let request = hid_ioc(nr, len);

        // SAFETY: the kernel reads/writes at most `len` bytes of `buffer`,
        // which is valid for that length.
        let ret = unsafe { ioctl(self.file.as_raw_fd(), request as IoctlRequest, buffer) };

        if ret < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(ret as usize)
        }
    }

    /// Sends a feature report; `data[0]` is the report id.
    pub fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
        let mut buffer = data.to_vec();
        self.report_ioctl(HID_SFEATURE, buffer.as_mut_ptr(), buffer.len())
    }

    /// Reads a feature report; set `buffer[0]` to the report id first. The
    /// result includes the report id byte.
    pub fn get_feature_report(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.report_ioctl(HID_GFEATURE, buffer.as_mut_ptr(), buffer.len())
    }

    /// Reads an input report through the control endpoint; set `buffer[0]`
    /// to the report id first.
    pub fn get_input_report(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.report_ioctl(HID_GINPUT, buffer.as_mut_ptr(), buffer.len())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_mouse_descriptor() {
        // Generic desktop mouse with a vendor collection afterwards
        let descriptor = [
            0x05, 0x01, // Usage Page (Generic Desktop)
            0x09, 0x02, // Usage (Mouse)
            0xA1, 0x01, // Collection (Application)
            0x09, 0x01, //   Usage (Pointer)
            0xA1, 0x00, //   Collection (Physical)
            0x05, 0x09, //     Usage Page (Button)
            0x19, 0x01, //     Usage Minimum
            0x29, 0x03, //     Usage Maximum
            0x81, 0x02, //     Input
            0xC0, //       End Collection
            0xC0, //     End Collection
            0x06, 0x00, 0xFF, // Usage Page (Vendor 0xFF00)
            0x09, 0x02, // Usage (2)
            0xA1, 0x01, // Collection (Application)
            0x85, 0x11, //   Report ID
            0x09, 0x02, //   Usage
            0x81, 0x00, //   Input
            0xC0, // End Collection
        ];

        assert_eq!(
            parse_usages(&descriptor),
            vec![
                HidUsage {
                    page: 0x01,
                    usage: 0x02
                },
                HidUsage {
                    page: 0x01,
                    usage: 0x01
                },
                HidUsage {
                    page: 0xFF00,
                    usage: 0x02
                },
            ]
        );
    }

    #[test]
    fn parses_extended_usage_and_lamp_array() {
        // Usage with a 4-byte value carries its own page (0x59 LampArray)
        let descriptor = [0x0B, 0x01, 0x00, 0x59, 0x00, 0xA1, 0x01, 0xC0];
        assert_eq!(
            parse_usages(&descriptor),
            vec![HidUsage {
                page: 0x59,
                usage: 0x01
            }]
        );

        // Gigabyte RGB Fusion 2 USB: vendor page 0xFF89, usage 0xCC
        let descriptor = [0x06, 0x89, 0xFF, 0x09, 0xCC, 0xA1, 0x01, 0xC0];
        assert_eq!(
            parse_usages(&descriptor),
            vec![HidUsage {
                page: 0xFF89,
                usage: 0xCC
            }]
        );
    }

    #[test]
    fn handles_missing_collection_and_truncation() {
        // No collection: the last usage pair is reported
        assert_eq!(
            parse_usages(&[0x05, 0x0C, 0x09, 0x01]),
            vec![HidUsage {
                page: 0x0C,
                usage: 0x01
            }]
        );
        // Truncated items yield nothing instead of reading out of bounds
        assert!(parse_usages(&[0x06, 0x00]).is_empty());
        assert!(parse_usages(&[0xFE]).is_empty());
        assert!(parse_usages(&[]).is_empty());
    }

    /// Prints the hidraw nodes of the machine the test runs on (sysfs reads
    /// only):
    /// `cargo test -p bootrgb-core -- --ignored --nocapture print_system_devices`
    #[test]
    #[ignore]
    fn print_system_devices() {
        for info in enumerate() {
            println!(
                "{} {:04x}:{:04x} if={:?} {:?} {} usages={:x?}",
                info.path.display(),
                info.vendor_id,
                info.product_id,
                info.interface_number,
                info.name,
                info.stable_id(),
                info.usages
            );
        }
    }

    #[test]
    fn ids_and_paths() {
        let mut info = HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw7"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: 0x046D,
            product_id: 0xC08B,
            interface_number: Some(1),
            serial: "A1B2C3D4E5F6".into(),
            name: "Logitech G502 HERO Gaming Mouse".into(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:73:00.4-2.1.2/input1".into(),
            usages: vec![HidUsage {
                page: 0xFF00,
                usage: 2,
            }],
        };

        assert_eq!(info.stable_id(), "hid:046d:c08b:A1B2C3D4E5F6");
        assert!(info.has_usage(0xFF00, 2));

        info.serial = "0000000000000000".into();
        assert_eq!(info.port_path(), "usb-0000:73:00.4-2.1.2");
        assert_eq!(info.stable_id(), "hid:046d:c08b:usb-0000:73:00.4-2.1.2");
        assert_eq!(
            parse_hid_id("0003:0000048D:00005711"),
            Some((3, 0x048D, 0x5711))
        );
    }
}
