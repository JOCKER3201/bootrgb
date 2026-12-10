// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Device id schemes. Ids are the configuration keys, so they must stay the
//! same across boots and must not depend on enumeration order.
//!
//! - `smbus:<adapter name>:0x<address>` for devices on a chipset/board
//!   SMBus, e.g. `smbus:SMBus PIIX4 adapter port 0 at 0b00:0x71`. The
//!   adapter name may contain `:`; the address is after the last one.
//! - `i2c-pci:<vendor>:<device>:<subvendor>:<subdevice>:0x<address>` for
//!   devices found through the PCI ids of their adapter (graphics cards),
//!   e.g. `i2c-pci:10de:2b85:19da:1761:0x4b`.
//! - `hid:<vid>:<pid>:<serial or port path>`, see
//!   [`crate::hid::HidDeviceInfo::stable_id`].
//! - `usb:<vid>:<pid>:<serial or port path>` for raw USB (usbfs) devices,
//!   see [`crate::usb::UsbDeviceInfo::stable_id`].
//! - `serial:<vid>:<pid>:<serial or bus id>` for USB serial devices, see
//!   [`crate::serial::UsbSerialPort::stable_id`].
//! - `net:<driver>:<address>` for network devices configured by address,
//!   e.g. `net:govee:192.168.1.50` or `net:espurna:192.168.1.9:80`.
//! - `superio:0x<port>` for Super I/O chips, e.g. `superio:0x2e`.
//!
//! A driver that finds two devices that would share an id appends `#2`,
//! `#3`, ... in detection order.

use crate::smbus::AdapterInfo;

/// `smbus:<adapter name>:0x<address>`.
pub fn smbus(adapter: &AdapterInfo, address: u8) -> String {
    format!("smbus:{}:0x{address:02x}", adapter.name)
}

/// `i2c-pci:<ven>:<dev>:<subven>:<subdev>:0x<address>`.
pub fn i2c_pci(adapter: &AdapterInfo, address: u8) -> String {
    format!("i2c-pci:{}:0x{address:02x}", adapter.pci_ids())
}

/// `usb:<vid>:<pid>:<suffix>`.
pub fn usb(vendor_id: u16, product_id: u16, suffix: &str) -> String {
    format!("usb:{vendor_id:04x}:{product_id:04x}:{suffix}")
}

/// `serial:<vid>:<pid>:<suffix>`.
pub fn serial(vendor_id: u16, product_id: u16, suffix: &str) -> String {
    format!("serial:{vendor_id:04x}:{product_id:04x}:{suffix}")
}

/// `net:<driver>:<address>`.
pub fn net(driver: &str, address: &str) -> String {
    format!("net:{driver}:{address}")
}

/// `superio:0x<port>`.
pub fn superio(port: u16) -> String {
    format!("superio:0x{port:02x}")
}

/// A parsed device id.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum DeviceId<'a> {
    Smbus {
        adapter: &'a str,
        address: u8,
    },
    I2cPci {
        vendor: u16,
        device: u16,
        subsystem_vendor: u16,
        subsystem_device: u16,
        address: u8,
    },
    Hid {
        vendor_id: u16,
        product_id: u16,
        suffix: &'a str,
    },
    Usb {
        vendor_id: u16,
        product_id: u16,
        suffix: &'a str,
    },
    Serial {
        vendor_id: u16,
        product_id: u16,
        suffix: &'a str,
    },
    Net {
        driver: &'a str,
        address: &'a str,
    },
    SuperIo {
        port: u16,
    },
    /// A scheme this version does not know.
    Other(&'a str),
}

fn parse_address(text: &str) -> Option<u8> {
    let hex = text.strip_prefix("0x")?;
    u8::from_str_radix(hex.split('#').next()?, 16).ok()
}

fn hex16(text: &str) -> Option<u16> {
    u16::from_str_radix(text, 16).ok()
}

/// `<vid>:<pid>[:<suffix>]`.
fn vid_pid_suffix(rest: &str) -> Option<(u16, u16, &str)> {
    let mut parts = rest.splitn(3, ':');
    Some((
        hex16(parts.next()?)?,
        hex16(parts.next()?)?,
        parts.next().unwrap_or(""),
    ))
}

/// Parses an id; anything unrecognised is [`DeviceId::Other`].
pub fn parse(id: &str) -> DeviceId<'_> {
    let parsed = if let Some(rest) = id.strip_prefix("smbus:") {
        rest.rsplit_once(':').and_then(|(adapter, address)| {
            Some(DeviceId::Smbus {
                adapter,
                address: parse_address(address)?,
            })
        })
    } else if let Some(rest) = id.strip_prefix("i2c-pci:") {
        let parts: Vec<&str> = rest.split(':').collect();
        if parts.len() == 5 {
            (|| {
                Some(DeviceId::I2cPci {
                    vendor: hex16(parts[0])?,
                    device: hex16(parts[1])?,
                    subsystem_vendor: hex16(parts[2])?,
                    subsystem_device: hex16(parts[3])?,
                    address: parse_address(parts[4])?,
                })
            })()
        } else {
            None
        }
    } else if let Some(rest) = id.strip_prefix("hid:") {
        vid_pid_suffix(rest).map(|(vendor_id, product_id, suffix)| DeviceId::Hid {
            vendor_id,
            product_id,
            suffix,
        })
    } else if let Some(rest) = id.strip_prefix("usb:") {
        vid_pid_suffix(rest).map(|(vendor_id, product_id, suffix)| DeviceId::Usb {
            vendor_id,
            product_id,
            suffix,
        })
    } else if let Some(rest) = id.strip_prefix("serial:") {
        vid_pid_suffix(rest).map(|(vendor_id, product_id, suffix)| DeviceId::Serial {
            vendor_id,
            product_id,
            suffix,
        })
    } else if let Some(rest) = id.strip_prefix("net:") {
        rest.split_once(':')
            .filter(|(driver, address)| !driver.is_empty() && !address.is_empty())
            .map(|(driver, address)| DeviceId::Net { driver, address })
    } else if let Some(rest) = id.strip_prefix("superio:0x") {
        u16::from_str_radix(rest.split('#').next().unwrap_or(""), 16)
            .ok()
            .map(|port| DeviceId::SuperIo { port })
    } else {
        None
    };

    parsed.unwrap_or(DeviceId::Other(id))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_ids() {
        assert_eq!(
            parse("smbus:NVIDIA i2c adapter 1 at 1:00.0:0x4b"),
            DeviceId::Smbus {
                adapter: "NVIDIA i2c adapter 1 at 1:00.0",
                address: 0x4B
            }
        );
        assert_eq!(
            parse("i2c-pci:10de:2b85:19da:1761:0x4b"),
            DeviceId::I2cPci {
                vendor: 0x10DE,
                device: 0x2B85,
                subsystem_vendor: 0x19DA,
                subsystem_device: 0x1761,
                address: 0x4B
            }
        );
        assert_eq!(
            parse("hid:046d:c08b:usb-0000:73:00.4-2.1.2"),
            DeviceId::Hid {
                vendor_id: 0x046D,
                product_id: 0xC08B,
                suffix: "usb-0000:73:00.4-2.1.2"
            }
        );
        assert_eq!(
            parse("smbus:x:0x71#2"),
            DeviceId::Smbus {
                adapter: "x",
                address: 0x71
            }
        );
        assert_eq!(parse("smbus:nothing"), DeviceId::Other("smbus:nothing"));
        assert_eq!(parse("usbx:1:2"), DeviceId::Other("usbx:1:2"));
        assert_eq!(
            parse(&usb(0x0CF2, 0x7750, "usb-0000:0d:00.0-6.2")),
            DeviceId::Usb {
                vendor_id: 0x0CF2,
                product_id: 0x7750,
                suffix: "usb-0000:0d:00.0-6.2"
            }
        );
        assert_eq!(
            parse(&serial(0x04D8, 0x00DF, "1-2")),
            DeviceId::Serial {
                vendor_id: 0x04D8,
                product_id: 0x00DF,
                suffix: "1-2"
            }
        );
        assert_eq!(
            parse(&net("espurna", "192.168.1.9:80")),
            DeviceId::Net {
                driver: "espurna",
                address: "192.168.1.9:80"
            }
        );
        assert_eq!(parse(&superio(0x2E)), DeviceId::SuperIo { port: 0x2E });
        assert_eq!(parse("net:"), DeviceId::Other("net:"));
    }
}
