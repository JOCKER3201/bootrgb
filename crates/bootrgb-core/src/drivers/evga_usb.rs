// SPDX-License-Identifier: GPL-2.0-or-later
//
//! EVGA USB peripherals over hidraw: the Z15 and Z20 keyboards, the X20
//! mouse (wired and through its USB receiver) and the X12 mouse.
//!
//! Ported from OpenRGB release 1.1, `Controllers/EVGAUSBController`
//! (`EVGAKeyboardController`, `EVGAMouseController`, `EVGAX12Controller`;
//! Chris M (Dr_No), Cooper Knaak, QuickMythril). Each family is a driver of
//! its own, so users can disable them separately:
//!
//! | Driver | Module | Devices |
//! |---|---|---|
//! | `evga_usb_keyboard` | [`keyboard`] | Z15 (ISO/ANSI), Z20 (ANSI/UK) |
//! | `evga_usb_mouse` | [`mouse`] | X20 wired, X20 USB receiver |
//! | `evga_usb_x12` | [`x12`] | X12 |
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU` (vendor 0x3842, product, interface,
//! usage page, usage), seven registrations:
//!
//! | Product | Name | Interface | Usage page / usage |
//! |---|---|---|---|
//! | 0x260E | EVGA Z15 Keyboard (ISO) | 1 | 0x0008 / 0x4B |
//! | 0x2608 | EVGA Z15 Keyboard (ANSI) | 1 | 0x0008 / 0x4B |
//! | 0x260A | EVGA Z20 Keyboard (ANSI) | 1 | 0x0008 / 0x4B |
//! | 0x2610 | EVGA Z20 Keyboard (UK) | 1 | 0x0008 / 0x4B |
//! | 0x2420 | EVGA X20 Gaming Mouse | 2 | 0xFFFF / 0 |
//! | 0x2402 | EVGA X20 USB Receiver | 2 | 0xFFFF / 0 |
//! | 0x2422 | EVGA X12 Gaming Mouse | 1 | 0x0008 / 0x4B |
//!
//! OpenRGB only opens the node (`hid_open_path`); the identification is the
//! id/interface/usage match. The per-family modules say which read-only
//! requests are sent on top of that.
//!
//! # Safety
//!
//! Nothing sent here is a save, flash or reset command. The X20 firmware
//! applies every lighting change to its onboard profile on its own
//! (OpenRGB flags that controller `MODE_FLAG_AUTOMATIC_SAVE`); there is no
//! volatile path for it in the protocol, see [`mouse`]. The keyboards and
//! the X12 are volatile.
//!
//! # Lighting modes
//!
//! All three families port OpenRGB's mode lists (keyboard: Direct and nine
//! hardware effects; X20: five effects, all `AUTOMATIC_SAVE`; X12: Direct and
//! Off); the per-family module documents the packets. No family has zone
//! modes, and `MODE_FLAG_MANUAL_SAVE` and the keyboard's "save mode" report
//! are not ported.

pub mod keyboard;
pub mod mouse;
pub mod x12;

use std::io;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, Rgb};
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

/// The brand shown for every device and checked when importing profiles.
pub const VENDOR: &str = "EVGA";

/// EVGA USB vendor id.
pub const EVGA_VID: u16 = 0x3842;

/// Feature report access to one hidraw node. [`HidDevice`] is the real
/// implementation; the unit tests use recorders.
pub trait Transport: Send {
    /// Sends a feature report; `data[0]` is the report id (0 for none).
    /// Returns the number of bytes accepted.
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize>;

    /// Reads a feature report into `buffer` (`buffer[0]` is the report id).
    /// Returns the number of bytes read, including the report id.
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize>;

    /// Waits between packets.
    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

impl Transport for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
        self.send_feature_report(data)
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }
}

/// One `REGISTER_HID_DETECTOR_IPU` registration.
#[derive(Clone, Copy, Debug)]
pub struct Registration {
    pub name: &'static str,
    pub product_id: u16,
    pub interface: u8,
    pub usage_page: u16,
    pub usage: u16,
}

impl Registration {
    pub fn matches(&self, info: &HidDeviceInfo) -> bool {
        info.matches(EVGA_VID, self.product_id)
            && info.interface_number == Some(self.interface)
            && info.has_usage(self.usage_page, self.usage)
    }
}

/// The first registration that matches `info`.
pub fn find_registration<'a>(
    table: &'a [Registration],
    info: &HidDeviceInfo,
) -> Option<&'a Registration> {
    table.iter().find(|registration| registration.matches(info))
}

/// The id for a device found at `info`: `hid:...`, with `#2`, `#3`, ... when
/// the driver already produced devices with the same base id.
pub fn unique_id(devices: &[Box<dyn Device>], info: &HidDeviceInfo) -> String {
    let base_id = info.stable_id();
    let taken = devices
        .iter()
        .filter(|device| {
            device.info().id == base_id || device.info().id.starts_with(&format!("{base_id}#"))
        })
        .count();

    if taken == 0 {
        base_id
    } else {
        format!("{base_id}#{}", taken + 1)
    }
}

/// Runs `probe` for every claimed node that `is_supported`.
pub fn detect_hid(
    ctx: &mut DetectContext,
    is_supported: impl Fn(&HidDeviceInfo) -> bool,
    probe: impl Fn(&mut DetectContext, &HidDeviceInfo, String) -> Option<Box<dyn Device>>,
) -> Vec<Box<dyn Device>> {
    let candidates: Vec<HidDeviceInfo> = ctx
        .hid_devices()
        .iter()
        .filter(|info| is_supported(info))
        .cloned()
        .collect();
    let mut devices: Vec<Box<dyn Device>> = Vec::new();

    for info in &candidates {
        if !ctx.claim(info.path.display().to_string()) {
            continue;
        }

        let id = unique_id(&devices, info);

        if let Some(device) = probe(ctx, info, id) {
            devices.push(device);
        }
    }

    devices
}

/// Resolves the hidraw node of an OpenRGB controller on the running system
/// and checks that `is_supported` accepts it.
pub fn resolve_import(
    controller: &OpenRgbController,
    is_supported: impl Fn(&HidDeviceInfo) -> bool,
) -> Option<HidDeviceInfo> {
    if controller.vendor != VENDOR {
        return None;
    }

    // The hidraw number is only valid in the boot the profile was saved in
    let path = controller.hid_path()?;
    let node = Path::new(path).file_name()?.to_str()?;
    let info = hid::read_device_info(
        &Path::new("/sys/class/hidraw").join(node),
        PathBuf::from(path),
    )?;

    is_supported(&info).then_some(info)
}

/// The per-LED colours of `controller` as a configuration entry.
pub fn import_config(
    info: &HidDeviceInfo,
    controller: &OpenRgbController,
    colors: Vec<Rgb>,
) -> Option<DeviceConfig> {
    (!colors.is_empty()).then(|| DeviceConfig {
        zone_sizes: controller.zone_sizes(),
        ..DeviceConfig::new(info.stable_id(), controller.name.clone(), colors)
    })
}

/// Every driver of the family.
pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        Box::new(keyboard::KeyboardDriver),
        Box::new(mouse::MouseDriver),
        Box::new(x12::X12Driver),
    ]
}

/// Test doubles shared by the three families.
#[cfg(test)]
pub mod test_support {
    use super::Transport;
    use std::collections::VecDeque;
    use std::io;
    use std::time::Duration;

    /// Records every feature report and answers reads from a queue.
    #[derive(Default)]
    pub struct Recorder {
        pub sent: Vec<Vec<u8>>,
        pub replies: VecDeque<Vec<u8>>,
        pub pauses: Vec<Duration>,
        pub fail_sends: bool,
    }

    impl Transport for Recorder {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
            if self.fail_sends {
                return Err(io::Error::from(io::ErrorKind::BrokenPipe));
            }

            self.sent.push(data.to_vec());
            Ok(data.len())
        }

        fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            match self.replies.pop_front() {
                Some(reply) => {
                    let len = reply.len().min(buffer.len());
                    buffer[..len].copy_from_slice(&reply[..len]);
                    Ok(len)
                }
                None => Ok(0),
            }
        }

        fn pause(&mut self, duration: Duration) {
            self.pauses.push(duration);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;

    fn node(pid: u16, interface: Option<u8>, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: EVGA_VID,
            product_id: pid,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input1".to_string(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    const TABLE: [Registration; 1] = [Registration {
        name: "test",
        product_id: 0x2422,
        interface: 1,
        usage_page: 0x08,
        usage: 0x4B,
    }];

    #[test]
    fn registration_needs_interface_and_usage() {
        assert!(TABLE[0].matches(&node(0x2422, Some(1), 0x08, 0x4B)));
        assert!(!TABLE[0].matches(&node(0x2422, Some(0), 0x08, 0x4B)));
        assert!(!TABLE[0].matches(&node(0x2422, None, 0x08, 0x4B)));
        assert!(!TABLE[0].matches(&node(0x2422, Some(1), 0x08, 0x4C)));
        assert!(!TABLE[0].matches(&node(0x2423, Some(1), 0x08, 0x4B)));
        assert!(find_registration(&TABLE, &node(0x2422, Some(1), 0x08, 0x4B)).is_some());
    }

    #[test]
    fn drivers_have_distinct_names() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        assert_eq!(
            names,
            ["evga_usb_keyboard", "evga_usb_mouse", "evga_usb_x12"]
        );
    }
}
