// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS Aura Core USB lighting: the ROG laptop keyboards and the GA15DH
//! desktop, all vendor id 0x0B05, over hidraw feature reports.
//!
//! Ported from OpenRGB release 1.1, `Controllers/AsusAuraCoreController`
//! (Adam Honse, Chris M "Dr_No"). Two drivers live here:
//!
//! - `asus_aura_core_laptop` (`laptop.rs`, `laptop_devices.rs`,
//!   `keymap.rs`): the per-key "Aura Core Laptop" protocol for the ROG
//!   Strix SCAR / G-series laptops G533ZM, G533ZW, G614JZ, G713RW, G733QR,
//!   G814JV and G814JIR, matched by DMI board name.
//! - `asus_aura_core` (`legacy.rs`): the older four-zone Aura Core
//!   keyboards and the GA15DH LED strip.
//!
//! Detection (all by vendor 0x0B05, USB):
//!
//! | OpenRGB detector | Driver |
//! |---|---|
//! | `ASUS Aura Core` 0x1854, 0x1866, 0x1869 (any interface) | `asus_aura_core` |
//! | `ASUS ROG Strix SCAR 15` 0x19B6, usage page 0xFF31 usage 0x79 | `asus_aura_core_laptop` |
//! | `ASUS ROG Strix SCAR 17` 0x1866, usage page 0xFF31 usage 0x79 | `asus_aura_core_laptop` |
//!
//! The laptop driver runs first and claims the hidraw nodes it takes, so
//! the generic 0x1866 detector of the older driver does not open the same
//! node a second time (OpenRGB would create two controllers for it).
//!
//! Lighting modes (hardware effects) are ported for both drivers: three
//! modes on the four-zone keyboards, nine on the GA15DH and fifteen on the
//! laptops (see `legacy.rs` and `laptop.rs`). None of them sends a save
//! command; OpenRGB has none for these controllers either.
//!
//! What is not ported, on purpose:
//!
//! - The laptop's power-state configuration (`SendPowerConfig`, report
//!   `5D BD`): it changes what the lights do while booting, sleeping and
//!   off, which the firmware keeps; bootrgb never writes such settings.
//!   OpenRGB also stores a `PowerConfig` section in its settings file.
//! - Keyboard brightness is not touched by the older driver (OpenRGB does
//!   not either).
//!
//! # What may persist
//!
//! The laptop protocol and the GA15DH are written in their direct (stream)
//! modes, which store nothing; the hardware effects use the same update and
//! apply reports as OpenRGB (and, on the laptop, a brightness report), and
//! no save report exists in OpenRGB's code for them. The laptop path does
//! set the keyboard brightness to its maximum (OpenRGB's Direct mode does
//! the same). The four-zone keyboards have no direct mode: their zones are
//! set through the static-mode reports `B3`, `B5` (set) and `B4` (apply)
//! like OpenRGB does.
//! The `asusctl` project says these keyboards keep a colour only once the
//! apply report arrived, so for this one device class the colour set by
//! bootrgb may also survive a power cycle; no separate save report is sent.

use std::io;
use std::time::Duration;

use crate::detect::Driver;
use crate::hid::HidDevice;

mod keymap;
mod laptop;
mod laptop_devices;
mod legacy;

/// ASUS vendor id.
const ASUS_VID: u16 = 0x0B05;

/// Report I/O of a hidraw node; a trait so the protocol code can be tested
/// without hardware.
trait FeatureIo: Send {
    /// `hid_send_feature_report`: `data[0]` is the report id.
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize>;

    /// `hid_get_feature_report`: `buffer[0]` is the report id to ask for.
    fn get_feature_report(&mut self, buffer: &mut [u8]) -> io::Result<usize>;

    /// `hid_read_timeout`: 0 when nothing arrived.
    fn read_input(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl FeatureIo for HidDevice {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::send_feature_report(self, data)
    }

    fn get_feature_report(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        HidDevice::get_feature_report(self, buffer)
    }

    fn read_input(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

/// The drivers of this module, in detection order (the laptop driver
/// first).
pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        Box::new(laptop::AsusAuraCoreLaptop),
        Box::new(legacy::AsusAuraCore),
    ]
}

#[cfg(test)]
mod testing {
    use std::collections::VecDeque;
    use std::io;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};
    use std::time::Duration;

    use super::FeatureIo;
    use crate::hid::{HidDeviceInfo, HidUsage, BUS_USB};

    pub type Sent = Arc<Mutex<Vec<Vec<u8>>>>;

    /// A scripted hidraw node: records every feature report sent and
    /// answers feature reads and input reads from queues.
    pub struct FakeIo {
        sent: Sent,
        features: VecDeque<io::Result<Vec<u8>>>,
        input: VecDeque<Vec<u8>>,
        fail_after: Option<usize>,
    }

    impl FakeIo {
        pub fn new() -> FakeIo {
            FakeIo {
                sent: Arc::new(Mutex::new(Vec::new())),
                features: VecDeque::new(),
                input: VecDeque::new(),
                fail_after: None,
            }
        }

        pub fn sent_handle(&self) -> Sent {
            Arc::clone(&self.sent)
        }

        pub fn sent(&self) -> Vec<Vec<u8>> {
            self.sent.lock().unwrap().clone()
        }

        pub fn answer_feature(&mut self, answer: io::Result<Vec<u8>>) {
            self.features.push_back(answer);
        }

        pub fn queue_input(&mut self, report: Vec<u8>) {
            self.input.push_back(report);
        }

        pub fn pending_input(&self) -> usize {
            self.input.len()
        }

        /// Sends fail once `count` reports have been sent.
        pub fn fail_sends_after(&mut self, count: usize) {
            self.fail_after = Some(count);
        }
    }

    impl FeatureIo for FakeIo {
        fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
            let mut sent = self.sent.lock().unwrap();

            if self.fail_after.is_some_and(|limit| sent.len() >= limit) {
                return Err(io::Error::other("write failed"));
            }

            sent.push(data.to_vec());
            Ok(data.len())
        }

        fn get_feature_report(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            match self.features.pop_front() {
                Some(Ok(answer)) => {
                    let len = answer.len().min(buffer.len());
                    buffer[..len].copy_from_slice(&answer[..len]);
                    Ok(len)
                }
                Some(Err(err)) => Err(err),
                None => Ok(buffer.len()),
            }
        }

        fn read_input(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            match self.input.pop_front() {
                Some(report) => {
                    buffer[..report.len()].copy_from_slice(&report);
                    Ok(report.len())
                }
                None => Ok(0),
            }
        }
    }

    /// A USB hidraw node of the ASUS vendor id.
    pub fn node(path: &str, product_id: u16, serial: &str, interface: Option<u8>) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: super::ASUS_VID,
            product_id,
            interface_number: interface,
            serial: serial.to_string(),
            name: "ASUSTeK Computer Inc. N-KEY Device".to_string(),
            manufacturer: "ASUSTeK Computer Inc.".to_string(),
            product: "N-KEY Device".to_string(),
            physical_path: format!("usb-0000:00:14.0-3/input{}", interface.unwrap_or(0)),
            usages: Vec::new(),
        }
    }

    /// The laptop's vendor collection (usage page 0xFF31, usage 0x79).
    pub fn laptop_node(path: &str, product_id: u16, serial: &str) -> HidDeviceInfo {
        let mut info = node(path, product_id, serial, Some(2));
        info.usages = vec![HidUsage {
            page: 0xFF31,
            usage: 0x79,
        }];
        info
    }
}
