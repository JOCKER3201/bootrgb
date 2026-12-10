// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS Aura USB devices (vendor id 0x0B05): motherboard and AURA Terminal
//! controllers, ROG Strix LC / Ryuo / Ryujin coolers, keyboards, mice,
//! mousemats, monitors, headset stands and the ROG Ally.
//!
//! Ported from OpenRGB 1.1 `Controllers/AsusAuraUSBController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB), with all
//! 100 `REGISTER_HID_DETECTOR*` entries of `AsusAuraUSBControllerDetect.cpp`.
//! Every family is its own driver so users can disable one:
//!
//! | Driver | OpenRGB controller | Submodule |
//! |---|---|---|
//! | `asus_aura_usb_mainboard` | `AuraMainboardController`, `AuraAddressableController` | `mainboard` |
//! | `asus_aura_usb_keyboard` | `AuraKeyboardController` (Strix Scope TKL family) | `keyboard` |
//! | `asus_aura_usb_tuf_keyboard` | `AuraTUFKeyboardController` | `tuf_keyboard` |
//! | `asus_aura_usb_mouse` | `AuraMouseController` | `mouse` |
//! | `asus_aura_usb_mouse_gen1` | `AsusAuraMouseGen1Controller` (Strix Evolve, Spatha) | `mouse_gen1` |
//! | `asus_aura_usb_mousemat` | `AuraMousematController` | `mousemat` |
//! | `asus_aura_usb_monitor` | `AuraMonitorController` | `monitor` |
//! | `asus_aura_usb_headset_stand` | `AuraHeadsetStandController` | `headset_stand` |
//! | `asus_aura_usb_cooler` | `AsusROGStrixLCController`, `AsusAuraRyuoAIOController` | `cooler` |
//! | `asus_aura_usb_ally` | `ROGAllyController` | `ally` |
//!
//! Each submodule documents its protocol, the detection traffic and where
//! it deviates from OpenRGB. In general bootrgb is stricter: requests that
//! OpenRGB sends only to fill in version or serial strings are not sent,
//! initialisation writes OpenRGB sends while constructing a controller
//! (mainboard `SetGen1`, Ally handshake, Claymore remote control) are sent
//! right before the first colour write instead of during detection, and no
//! save/commit/profile command is ever sent.

use std::io;
use std::path::{Path, PathBuf};
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, ZoneInfo};
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::ModeInfo;
use crate::openrgb::OpenRgbController;

mod ally;
mod cooler;
mod headset_stand;
mod keyboard;
mod mainboard;
mod monitor;
mod mouse;
mod mouse_devices;
mod mouse_gen1;
mod mousemat;
mod scope_tkl;
mod tuf_keyboard;
mod tuf_layouts;

/// ASUS USB vendor id (OpenRGB `AURA_USB_VID`).
const ASUS_VID: u16 = 0x0B05;
const VENDOR: &str = "ASUS";

/// How long a detection request waits for its answer. OpenRGB's `hid_read`
/// blocks without a limit.
const DETECT_READ_TIMEOUT: Duration = Duration::from_millis(500);

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        mainboard::driver(),
        keyboard::driver(),
        tuf_keyboard::driver(),
        mouse::driver(),
        mouse_gen1::driver(),
        mousemat::driver(),
        monitor::driver(),
        headset_stand::driver(),
        cooler::driver(),
        ally::driver(),
    ]
}

// ---------------------------------------------------------------------------
// Detector table entries
// ---------------------------------------------------------------------------

/// One OpenRGB `REGISTER_HID_DETECTOR*` line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Entry {
    /// The name OpenRGB registers (and shows).
    name: &'static str,
    pid: u16,
    interface: Option<u8>,
    usage_page: Option<u16>,
    usage: Option<u16>,
}

/// `REGISTER_HID_DETECTOR(name, fn, vid, pid)`.
const fn any(name: &'static str, pid: u16) -> Entry {
    Entry {
        name,
        pid,
        interface: None,
        usage_page: None,
        usage: None,
    }
}

/// `REGISTER_HID_DETECTOR_I(name, fn, vid, pid, interface)`.
const fn i(name: &'static str, pid: u16, interface: u8) -> Entry {
    Entry {
        interface: Some(interface),
        ..any(name, pid)
    }
}

/// `REGISTER_HID_DETECTOR_IP(name, fn, vid, pid, interface, page)`.
const fn ip(name: &'static str, pid: u16, interface: u8, page: u16) -> Entry {
    Entry {
        interface: Some(interface),
        usage_page: Some(page),
        ..any(name, pid)
    }
}

/// `REGISTER_HID_DETECTOR_PU(name, fn, vid, pid, page, usage)`.
const fn pu(name: &'static str, pid: u16, page: u16, usage: u16) -> Entry {
    Entry {
        usage_page: Some(page),
        usage: Some(usage),
        ..any(name, pid)
    }
}

/// `REGISTER_HID_DETECTOR_IPU(name, fn, vid, pid, interface, page, usage)`.
const fn ipu(name: &'static str, pid: u16, interface: u8, page: u16, usage: u16) -> Entry {
    Entry {
        interface: Some(interface),
        usage_page: Some(page),
        usage: Some(usage),
        ..any(name, pid)
    }
}

impl Entry {
    fn matches(&self, info: &HidDeviceInfo) -> bool {
        if !info.matches(ASUS_VID, self.pid) {
            return false;
        }

        if self.interface.is_some() && info.interface_number != self.interface {
            return false;
        }

        match (self.usage_page, self.usage) {
            (Some(page), Some(usage)) => info.has_usage(page, usage),
            (Some(page), None) => info.has_usage_page(page),
            _ => true,
        }
    }
}

/// Every hidraw node with the entries it matches, in node order. A node can
/// match more than one entry (OpenRGB registers the Spatha X 2.4 GHz
/// receiver twice, once as the mouse and once as its dock).
fn candidates(ctx: &DetectContext, entries: &[Entry]) -> Vec<(HidDeviceInfo, Vec<Entry>)> {
    ctx.hid_devices()
        .iter()
        .filter_map(|info| {
            let matched: Vec<Entry> = entries
                .iter()
                .filter(|entry| entry.matches(info))
                .copied()
                .collect();
            (!matched.is_empty()).then(|| (info.clone(), matched))
        })
        .collect()
}

/// `base` or, when a device found earlier already uses it, `base#N`.
fn unique_id(base: String, taken: &[String]) -> String {
    let used = taken
        .iter()
        .filter(|id| **id == base || id.starts_with(&format!("{base}#")))
        .count();

    if used == 0 {
        base
    } else {
        format!("{base}#{}", used + 1)
    }
}

/// The common detection loop: claims every matching node once and asks
/// `probe` for one device per matched entry.
fn detect_nodes<F>(ctx: &mut DetectContext, entries: &[Entry], mut probe: F) -> Vec<Box<dyn Device>>
where
    F: FnMut(&mut DetectContext, &HidDeviceInfo, &Entry, String) -> Option<Box<dyn Device>>,
{
    let mut devices: Vec<Box<dyn Device>> = Vec::new();
    let mut ids: Vec<String> = Vec::new();

    for (info, matched) in candidates(ctx, entries) {
        if !ctx.claim(info.path.display().to_string()) {
            continue;
        }

        for entry in &matched {
            let id = unique_id(info.stable_id(), &ids);

            if let Some(device) = probe(ctx, &info, entry, id.clone()) {
                ids.push(id);
                devices.push(device);
            }
        }
    }

    devices
}

/// Opens a node for a device, logging failures.
fn open(ctx: &mut DetectContext, info: &HidDeviceInfo) -> Option<HidDevice> {
    match info.open() {
        Ok(device) => Some(device),
        Err(err) => {
            ctx.log(format!("cannot open {}: {err}", info.path.display()));
            None
        }
    }
}

fn device_info(
    info: &HidDeviceInfo,
    id: String,
    name: impl Into<String>,
    kind: DeviceKind,
    driver: &'static str,
    zones: Vec<ZoneInfo>,
) -> DeviceInfo {
    DeviceInfo {
        id,
        name: name.into(),
        vendor: VENDOR.to_string(),
        kind,
        location: info.location(),
        driver: driver.to_string(),
        zones,
    }
}

/// Maps an OpenRGB controller of one of `entries` to a configuration. The
/// LED order of every family equals OpenRGB's, so the colours carry over.
fn import_hid(controller: &OpenRgbController, entries: &[Entry]) -> Option<DeviceConfig> {
    if !controller.vendor.eq_ignore_ascii_case(VENDOR) {
        return None;
    }

    let path = controller.hid_path()?;
    let node = Path::new(path).file_name()?.to_str()?;
    let info = hid::read_device_info(
        &Path::new("/sys/class/hidraw").join(node),
        PathBuf::from(path),
    )?;
    let matched: Vec<&Entry> = entries
        .iter()
        .filter(|entry| entry.matches(&info))
        .collect();

    if matched.is_empty() {
        return None;
    }

    // A second device on the same node (the Spatha X dock) gets `#2`, as
    // in `detect()`.
    let index = matched
        .iter()
        .position(|entry| entry.name == controller.name)
        .unwrap_or(0);
    let id = if index == 0 {
        info.stable_id()
    } else {
        format!("{}#{}", info.stable_id(), index + 1)
    };

    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig {
        zone_sizes: controller.zone_sizes(),
        ..DeviceConfig::new(id, controller.name.clone(), colors)
    })
}

// ---------------------------------------------------------------------------
// Transport
// ---------------------------------------------------------------------------

/// The hidraw operations the protocols use; a trait so tests can record.
trait Transport: Send {
    /// `hid_write`: `data[0]` is the report id (0 for unnumbered reports).
    fn write(&mut self, data: &[u8]) -> io::Result<usize>;
    /// `hid_read_timeout`; 0 when nothing arrived.
    fn read_timeout(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize>;
    fn get_feature_report(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
}

impl Transport for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::write(self, data)
    }

    fn read_timeout(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        HidDevice::read_timeout(self, buffer, timeout)
    }

    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::send_feature_report(self, data)
    }

    fn get_feature_report(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        HidDevice::get_feature_report(self, buffer)
    }
}

/// Drops queued input reports (OpenRGB `ClearResponses`).
fn drain(io: &mut dyn Transport) {
    let mut buffer = [0u8; 65];

    for _ in 0..64 {
        match io.read_timeout(&mut buffer, Duration::ZERO) {
            Ok(n) if n > 0 => continue,
            _ => break,
        }
    }
}

/// The only mode of controllers whose OpenRGB `DeviceUpdateMode` does
/// nothing: "Direct" with per-LED colours and protocol value `value`.
fn direct_only_modes(value: u32) -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", value).with_per_led_colors()]
}

/// The error for a mode index past the end of a device's mode list.
fn no_such_mode(index: usize) -> crate::error::Error {
    crate::error::Error::unsupported(format!("no mode {index}"))
}

/// Writes one report, mapping errors to [`crate::error::Error`].
fn write(io: &mut dyn Transport, data: &[u8], what: &str) -> Result<(), crate::error::Error> {
    io.write(data)
        .map(|_| ())
        .map_err(|err| crate::error::Error::io(what.to_string(), err))
}

/// Sends one feature report, mapping errors.
fn send_feature(
    io: &mut dyn Transport,
    data: &[u8],
    what: &str,
) -> Result<(), crate::error::Error> {
    io.send_feature_report(data)
        .map(|_| ())
        .map_err(|err| crate::error::Error::io(what.to_string(), err))
}

/// Writes a request and reads one answer (detection queries).
fn query(io: &mut dyn Transport, request: &[u8]) -> io::Result<Option<[u8; 65]>> {
    io.write(request)?;
    let mut answer = [0u8; 65];
    let len = io.read_timeout(&mut answer, DETECT_READ_TIMEOUT)?;
    Ok((len > 0).then_some(answer))
}

#[cfg(test)]
mod testing {
    use super::*;
    use std::collections::VecDeque;
    use std::sync::{Arc, Mutex};

    /// What a scripted device saw.
    #[derive(Debug, Default)]
    pub struct Log {
        pub writes: Vec<Vec<u8>>,
        pub features: Vec<Vec<u8>>,
        pub replies: VecDeque<Vec<u8>>,
    }

    /// A transport that records and answers reads from `replies`.
    #[derive(Clone, Default)]
    pub struct Recorder(pub Arc<Mutex<Log>>);

    impl Recorder {
        pub fn with_replies(replies: Vec<Vec<u8>>) -> Recorder {
            let recorder = Recorder::default();
            recorder.0.lock().unwrap().replies = replies.into();
            recorder
        }

        pub fn writes(&self) -> Vec<Vec<u8>> {
            self.0.lock().unwrap().writes.clone()
        }

        pub fn features(&self) -> Vec<Vec<u8>> {
            self.0.lock().unwrap().features.clone()
        }
    }

    impl Transport for Recorder {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            self.0.lock().unwrap().writes.push(data.to_vec());
            Ok(data.len())
        }

        fn read_timeout(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
            // Zero-timeout reads are drains; they never consume answers.
            if timeout.is_zero() {
                return Ok(0);
            }

            match self.0.lock().unwrap().replies.pop_front() {
                Some(reply) => {
                    let len = reply.len().min(buffer.len());
                    buffer[..len].copy_from_slice(&reply[..len]);
                    Ok(len)
                }
                None => Ok(0),
            }
        }

        fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
            self.0.lock().unwrap().features.push(data.to_vec());
            Ok(data.len())
        }

        fn get_feature_report(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            Ok(buffer.len())
        }
    }

    pub fn hid_info(pid: u16, interface: Option<u8>, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw9"),
            sysfs_path: PathBuf::from("/sys/class/hidraw/hidraw9/device"),
            bus_type: hid::BUS_USB,
            vendor_id: ASUS_VID,
            product_id: pid,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-3/input1".to_string(),
            usages: usages
                .iter()
                .map(|&(page, usage)| hid::HidUsage { page, usage })
                .collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::testing::hid_info;
    use super::*;

    #[test]
    fn entry_matching_follows_the_register_macros() {
        let node = hid_info(0x1A83, Some(1), &[(0xFF00, 0x0001)]);

        assert!(ip("x", 0x1A83, 1, 0xFF00).matches(&node));
        assert!(!ip("x", 0x1A83, 2, 0xFF00).matches(&node));
        assert!(!ip("x", 0x1A83, 1, 0xFF01).matches(&node));
        assert!(pu("x", 0x1A83, 0xFF00, 1).matches(&node));
        assert!(!pu("x", 0x1A83, 0xFF00, 2).matches(&node));
        assert!(ipu("x", 0x1A83, 1, 0xFF00, 1).matches(&node));
        assert!(i("x", 0x1A83, 1).matches(&node));
        assert!(any("x", 0x1A83).matches(&node));
        assert!(!any("x", 0x1A84).matches(&node));
    }

    #[test]
    fn ids_get_a_suffix_when_taken() {
        let taken = vec!["hid:0b05:1979:x".to_string()];

        assert_eq!(
            unique_id("hid:0b05:1979:y".into(), &taken),
            "hid:0b05:1979:y"
        );
        assert_eq!(
            unique_id("hid:0b05:1979:x".into(), &taken),
            "hid:0b05:1979:x#2"
        );
    }

    #[test]
    fn direct_only_modes_are_consistent() {
        let modes = direct_only_modes(0);
        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(modes[0].name, "Direct");
    }

    #[test]
    fn every_openrgb_detector_is_registered() {
        let total = mainboard::ENTRIES.len()
            + keyboard::ENTRIES.len()
            + tuf_keyboard::ENTRIES.len()
            + mouse::ENTRIES.len()
            + mouse_gen1::ENTRIES.len()
            + mousemat::ENTRIES.len()
            + monitor::ENTRIES.len()
            + headset_stand::ENTRIES.len()
            + cooler::ENTRIES.len()
            + ally::ENTRIES.len();

        assert_eq!(total, 100);
        assert_eq!(drivers().len(), 10);
    }
}
