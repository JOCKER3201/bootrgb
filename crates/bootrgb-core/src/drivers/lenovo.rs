// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Lenovo lighting: the Legion laptop keyboards with the ITE 0x048D
//! controller (Y740 up to Legion 7 Gen 10), the 4-zone Legion 5 / IdeaPad
//! keyboards, and the Legion K500 and K510 keyboards and the M300 mouse.
//!
//! Ported from OpenRGB 1.1 `Controllers/LenovoControllers`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB). Every
//! OpenRGB controller class is one driver here:
//!
//! | Driver | OpenRGB class | Submodule |
//! |---|---|---|
//! | `lenovo_legion` | `LenovoUSBController` | [`legion`] |
//! | `lenovo_legion_gen7_8` | `LenovoGen7And8USBController` | [`legion_gen7_8`] |
//! | `lenovo_4zone` | `Lenovo4ZoneUSBController` | [`four_zone`] |
//! | `lenovo_k500` | `LenovoK500Controller` | [`k500`] |
//! | `lenovo_k510` | `LenovoK510Controller` | [`k510`] |
//! | `lenovo_m300` | `LenovoM300Controller` | [`m300`] |
//!
//! Each submodule documents its detection traffic, the reports `set_colors`
//! and `set_mode` send and where they deviate from OpenRGB. Common to all of them: the
//! hidraw node is opened shared, the device id is
//! [`HidDeviceInfo::stable_id`], and nothing is ever sent on drop (OpenRGB
//! hands the old Legion keyboards back to the firmware with 0xB1 when it
//! exits; bootrgb leaves its colours in place).

mod four_zone;
mod k500;
mod k510;
mod legion;
mod legion_gen7_8;
mod m300;
mod tables;

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{DeviceInfo, DeviceKind, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::ModeInfo;
use crate::openrgb::OpenRgbController;

/// ITE Tech, the keyboard controller of the Legion and IdeaPad laptops.
const ITE_VID: u16 = 0x048D;
/// Lenovo, the K500, K510 and M300 peripherals.
const LENOVO_VID: u16 = 0x17EF;
/// OpenRGB's vendor string for every controller of this family.
const VENDOR: &str = "Lenovo";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        Box::new(legion::LenovoLegion),
        Box::new(legion_gen7_8::LenovoLegionGen78),
        Box::new(four_zone::Lenovo4Zone),
        Box::new(k500::LenovoK500),
        Box::new(k510::LenovoK510),
        Box::new(m300::LenovoM300),
    ]
}

/// The report operations the Lenovo protocols use; a trait so tests can
/// record what a device would receive.
trait HidIo: Send {
    /// `hid_send_feature_report`: `data[0]` is the report id.
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize>;
    /// `hid_get_feature_report`: `buffer[0]` holds the report id on entry.
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
    /// `hid_write`: `data[0]` is the report id (0 = unnumbered).
    fn write_output(&mut self, data: &[u8]) -> io::Result<usize>;
}

impl HidIo for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
        self.send_feature_report(data)
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }

    fn write_output(&mut self, data: &[u8]) -> io::Result<usize> {
        self.write(data)
    }
}

/// One OpenRGB `REGISTER_HID_DETECTOR*` entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Registration {
    /// The OpenRGB detector name, which is also the device name.
    name: &'static str,
    vendor_id: u16,
    product_id: u16,
    /// `Some` for the `_I` and `_IPU` variants.
    interface: Option<u8>,
    /// `Some((page, usage))` for the `_PU` and `_IPU` variants.
    usage: Option<(u16, u16)>,
}

impl Registration {
    fn matches(&self, info: &HidDeviceInfo) -> bool {
        info.matches(self.vendor_id, self.product_id)
            && self
                .interface
                .is_none_or(|interface| info.interface_number == Some(interface))
            && self
                .usage
                .is_none_or(|(page, usage)| info.has_usage(page, usage))
    }
}

/// The first registration that matches `info` (OpenRGB tries them in
/// registration order).
fn registration_for(
    registrations: &'static [Registration],
    info: &HidDeviceInfo,
) -> Option<&'static Registration> {
    registrations.iter().find(|entry| entry.matches(info))
}

/// The matching nodes, each claimed and opened; nodes that are already
/// claimed or cannot be opened are skipped (the latter with a message).
fn open_matching(
    ctx: &mut DetectContext,
    registrations: &'static [Registration],
) -> Vec<(HidDeviceInfo, &'static Registration, HidDevice)> {
    let nodes: Vec<(HidDeviceInfo, &'static Registration)> = ctx
        .hid_devices()
        .iter()
        .filter_map(|info| registration_for(registrations, info).map(|entry| (info.clone(), entry)))
        .collect();
    let mut opened = Vec::new();

    for (node, entry) in nodes {
        let path = node.path.display().to_string();

        if !ctx.claim(path.clone()) {
            continue;
        }

        match node.open() {
            Ok(device) => opened.push((node, entry, device)),
            Err(err) => ctx.log(format!("cannot open {path} ({}): {err}", entry.name)),
        }
    }

    opened
}

fn device_info(
    node: &HidDeviceInfo,
    name: &str,
    kind: DeviceKind,
    driver: &'static str,
    zones: Vec<ZoneInfo>,
) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: name.to_string(),
        vendor: VENDOR.to_string(),
        kind,
        location: node.location(),
        driver: driver.to_string(),
        zones,
    }
}

/// Maps an OpenRGB controller of this family to a configuration: the
/// controller must carry one of the registration names and its hidraw node
/// must still match a registration on the running system.
fn import_hid(
    controller: &OpenRgbController,
    registrations: &'static [Registration],
) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR
        || !registrations
            .iter()
            .any(|entry| entry.name == controller.name)
    {
        return None;
    }

    let path = controller.hid_path()?;
    let node = Path::new(path).file_name()?.to_str()?;
    let info = hid::read_device_info(
        &Path::new("/sys/class/hidraw").join(node),
        PathBuf::from(path),
    )?;

    registration_for(registrations, &info)?;

    Some(DeviceConfig::new(
        info.stable_id(),
        controller.name.clone(),
        controller.effective_colors(),
    ))
}

/// Sends one feature report and fails on a short write.
fn send_feature(io: &mut dyn HidIo, data: &[u8], what: &str) -> Result<(), Error> {
    let written = io
        .send_feature(data)
        .map_err(|err| Error::io(format!("sending {what}"), err))?;

    if written < data.len() {
        return Err(Error::protocol(format!(
            "{what}: only {written} of {} bytes sent",
            data.len()
        )));
    }

    Ok(())
}

/// Writes one output report and fails on a short write.
fn write_output(io: &mut dyn HidIo, data: &[u8], what: &str) -> Result<(), Error> {
    let written = io
        .write_output(data)
        .map_err(|err| Error::io(format!("writing {what}"), err))?;

    if written < data.len() {
        return Err(Error::protocol(format!(
            "{what}: only {written} of {} bytes written",
            data.len()
        )));
    }

    Ok(())
}

/// Mode `index` of `modes`, or an error naming the device.
fn mode_at(info: &DeviceInfo, modes: Vec<ModeInfo>, index: usize) -> Result<ModeInfo, Error> {
    modes
        .into_iter()
        .nth(index)
        .ok_or_else(|| Error::unsupported(format!("{}: no mode {index}", info.name)))
}

/// The colour count check every `set_colors` starts with.
fn check_color_count(info: &DeviceInfo, count: usize) -> Result<(), Error> {
    let expected = info.led_count();

    if count != expected {
        return Err(Error::protocol(format!(
            "{}: expected {expected} colours, got {count}",
            info.name
        )));
    }

    Ok(())
}

#[cfg(test)]
mod test_support {
    use std::collections::VecDeque;
    use std::io;
    use std::sync::{Arc, Mutex};

    use super::HidIo;

    /// What a recorded device received, in order.
    #[derive(Clone, Debug, PartialEq, Eq)]
    pub enum Sent {
        Feature(Vec<u8>),
        GetFeature(u8),
        Output(Vec<u8>),
    }

    #[derive(Default)]
    pub struct Record {
        pub sent: Vec<Sent>,
        pub feature_replies: VecDeque<Vec<u8>>,
    }

    /// A scripted device: records every report and answers feature report
    /// reads from `feature_replies` (nothing when it runs out).
    #[derive(Clone, Default)]
    pub struct MockIo {
        pub record: Arc<Mutex<Record>>,
    }

    impl MockIo {
        pub fn with_replies(replies: Vec<Vec<u8>>) -> MockIo {
            let mock = MockIo::default();
            mock.record.lock().unwrap().feature_replies = replies.into();
            mock
        }

        pub fn sent(&self) -> Vec<Sent> {
            self.record.lock().unwrap().sent.clone()
        }
    }

    impl HidIo for MockIo {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
            self.record
                .lock()
                .unwrap()
                .sent
                .push(Sent::Feature(data.to_vec()));
            Ok(data.len())
        }

        fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            let mut record = self.record.lock().unwrap();
            record.sent.push(Sent::GetFeature(buffer[0]));

            match record.feature_replies.pop_front() {
                Some(reply) => {
                    let len = reply.len().min(buffer.len());
                    buffer[..len].copy_from_slice(&reply[..len]);
                    Ok(len)
                }
                None => Ok(0),
            }
        }

        fn write_output(&mut self, data: &[u8]) -> io::Result<usize> {
            self.record
                .lock()
                .unwrap()
                .sent
                .push(Sent::Output(data.to_vec()));
            Ok(data.len())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use std::collections::HashSet;

    pub(super) fn node(
        vid: u16,
        pid: u16,
        interface: Option<u8>,
        usages: &[(u16, u16)],
    ) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw7"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: vid,
            product_id: pid,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-3/input0".to_string(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn driver_names_are_unique() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        let unique: HashSet<&str> = names.iter().copied().collect();

        assert_eq!(names.len(), 6);
        assert_eq!(unique.len(), names.len());
        assert!(names.iter().all(|name| name.starts_with("lenovo_")));
    }

    #[test]
    fn registration_variants_match_like_openrgb() {
        const PU: Registration = Registration {
            name: "pu",
            vendor_id: 0x048D,
            product_id: 0xC968,
            interface: None,
            usage: Some((0xFF89, 0x07)),
        };
        const I: Registration = Registration {
            name: "i",
            vendor_id: 0x17EF,
            product_id: 0x60D5,
            interface: Some(3),
            usage: None,
        };

        assert!(PU.matches(&node(0x048D, 0xC968, Some(0), &[(0xFF89, 0x07)])));
        assert!(!PU.matches(&node(0x048D, 0xC968, Some(0), &[(0xFF89, 0xCC)])));
        assert!(!PU.matches(&node(0x048D, 0xC969, Some(0), &[(0xFF89, 0x07)])));
        assert!(I.matches(&node(0x17EF, 0x60D5, Some(3), &[])));
        assert!(!I.matches(&node(0x17EF, 0x60D5, Some(2), &[(0x01, 0x06)])));
    }

    #[test]
    fn every_registration_list_is_well_formed() {
        let lists: [&[Registration]; 6] = [
            legion::REGISTRATIONS,
            legion_gen7_8::REGISTRATIONS,
            four_zone::REGISTRATIONS,
            k500::REGISTRATIONS,
            k510::REGISTRATIONS,
            m300::REGISTRATIONS,
        ];
        let total: usize = lists.iter().map(|list| list.len()).sum();

        // 5 + 8 + 8 + 1 + 1 + 1 OpenRGB registrations in this family
        assert_eq!(total, 24);

        for entry in lists.iter().flat_map(|list| list.iter()) {
            assert!(entry.name.starts_with("Lenovo"));
            assert!(entry.vendor_id == ITE_VID || entry.vendor_id == LENOVO_VID);
        }
    }
}
