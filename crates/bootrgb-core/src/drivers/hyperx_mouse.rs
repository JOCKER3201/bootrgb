// SPDX-License-Identifier: GPL-2.0-or-later
//
//! HyperX Pulsefire mice (Surge, FPS Pro, Core, Dart, Raid, Haste) over
//! hidraw.
//!
//! Ported from OpenRGB release 1.1 `Controllers/HyperXMouseController`
//! (Adam Honse and contributors, GPL-2.0-or-later): the detector table of
//! `HyperXMouseControllerDetect.cpp` and the five controllers
//! `HyperXPulsefire{Surge,FPSPro,Haste,Dart,Raid}Controller`.
//!
//! # Detection
//!
//! The 13 Linux registrations of OpenRGB, matched on vendor id (0x0951
//! Kingston or 0x03F0 HP), product id, USB interface number and the usage
//! page (and usage where OpenRGB gives one) of the node's report
//! descriptor. The node is only opened; nothing is written or read during
//! detection, in a dry run or not.
//!
//! One physical mouse can match several registrations on different
//! interfaces (the HP Haste does). OpenRGB then lists the mouse once per
//! node; here the first match in OpenRGB's registration order wins and the
//! remaining nodes of the same device id are left alone.
//!
//! Not ported: the Windows-only registration of the Haste (0951:1727,
//! interface 3, usage page 0xFF90).
//!
//! # Protocols (`set_colors`, OpenRGB "Direct" mode, RGB byte order)
//!
//! | Model | Zones | Report |
//! |---|---|---|
//! | Surge | `LED Strip` (32 LEDs), `Logo` | feature report `07 14 00 A0`, R/G/B planes of the strip at 0x08/0x28/0x48, logo RGB at 0x6C, 264 bytes |
//! | FPS Pro, Core | `Logo` | feature report `07 0A R G B 00 00 00 A0`, 264 bytes |
//! | Haste | `Logo` | feature report `00 04 F2 .. 02` (direct setup), then `00 81 R G B 00 00 00 02`, 65 bytes each |
//! | Dart | `Scroll Wheel`, `Logo` | output reports `00 D2 <led> 00 08 R G B R G B 64 00`, 65 bytes, LED 0x10 scroll, 0x00 logo, 2 ms apart |
//! | Raid | `Scroll Wheel`, `Logo` | feature report `07 0A R G B R G B A0`, 264 bytes, 10 ms after |
//!
//! Never sent: the Dart's save packet (`00 DE FF`), the Surge's profile
//! selection and brightness packets (OpenRGB's controller has them, but its
//! RGB controller does not use them), and any profile or brightness write.
//!
//! OpenRGB re-sends the colours from a keepalive thread (every 50 ms for
//! Surge, FPS Pro and Haste, every second for the Raid, which "will reset
//! to default (flash)" otherwise). The boot service writes once; a mouse
//! that falls back to its own lighting after some seconds shows the boot
//! colour only until then.

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "hyperx_mouse";

/// Kingston Technology.
const VID_HYPERX: u16 = 0x0951;
/// HP, Hewlett-Packard Company.
const VID_HP: u16 = 0x03F0;

/// Length of the Surge, FPS Pro and Raid feature reports.
const LONG_REPORT_LEN: usize = 264;
/// Report id of those reports.
const LONG_REPORT_ID: u8 = 0x07;
/// Length of the Haste feature reports and the Dart output reports (report
/// id 0 plus 64 bytes).
const SHORT_REPORT_LEN: usize = 65;

const SURGE_PACKET_DIRECT: u8 = 0x14;
const SURGE_STRIP_LEDS: usize = 32;
const FPS_PRO_PACKET_DIRECT: u8 = 0x0A;
const RAID_PACKET_DIRECT: u8 = 0x0A;
const RAID_PACKET_END: u8 = 0xA0;
const HASTE_PACKET_SETUP: u8 = 0x04;
const HASTE_PACKET_COLOR: u8 = 0x81;
const DART_PACKET_DIRECT: u8 = 0xD2;
const DART_MODE_STATIC: u8 = 0x00;
const DART_BRIGHTNESS_MAX: u8 = 0x64;
const DART_SPEED_NONE: u8 = 0x00;
const DART_LED_LOGO: u8 = 0x00;
const DART_LED_SCROLL: u8 = 0x10;

const DART_PAUSE: Duration = Duration::from_millis(2);
const RAID_PAUSE: Duration = Duration::from_millis(10);

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(HyperxMouse)]
}

/// The protocol family of a mouse.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Model {
    Surge,
    /// FPS Pro and Core share the controller.
    FpsPro,
    Haste,
    Dart,
    Raid,
}

impl Model {
    fn zones(self) -> Vec<ZoneInfo> {
        match self {
            Model::Surge => vec![
                ZoneInfo::fixed("LED Strip", SURGE_STRIP_LEDS),
                ZoneInfo::fixed("Logo", 1),
            ],
            Model::FpsPro | Model::Haste => vec![ZoneInfo::fixed("Logo", 1)],
            Model::Dart | Model::Raid => vec![
                ZoneInfo::fixed("Scroll Wheel", 1),
                ZoneInfo::fixed("Logo", 1),
            ],
        }
    }

    fn led_count(self) -> usize {
        match self {
            Model::Surge => SURGE_STRIP_LEDS + 1,
            Model::FpsPro | Model::Haste => 1,
            Model::Dart | Model::Raid => 2,
        }
    }
}

/// One OpenRGB `REGISTER_HID_DETECTOR_IP`/`_IPU`/`_PU` registration.
#[derive(Debug)]
struct Entry {
    name: &'static str,
    vendor_id: u16,
    product_id: u16,
    /// `None`: any interface.
    interface: Option<u8>,
    page: u16,
    /// `None`: any usage on the page.
    usage: Option<u16>,
    model: Model,
}

impl Entry {
    const fn new(
        name: &'static str,
        vendor_id: u16,
        product_id: u16,
        interface: Option<u8>,
        page: u16,
        usage: Option<u16>,
        model: Model,
    ) -> Entry {
        Entry {
            name,
            vendor_id,
            product_id,
            interface,
            page,
            usage,
            model,
        }
    }

    fn matches(&self, node: &HidDeviceInfo) -> bool {
        node.matches(self.vendor_id, self.product_id)
            && self
                .interface
                .is_none_or(|number| node.interface_number == Some(number))
            && match self.usage {
                Some(usage) => node.has_usage(self.page, usage),
                None => node.has_usage_page(self.page),
            }
    }
}

/// The registrations of `HyperXMouseControllerDetect.cpp` that apply to
/// Linux, in OpenRGB's order.
const ENTRIES: [Entry; 13] = [
    Entry::new(
        "HyperX Pulsefire Surge",
        VID_HYPERX,
        0x16D3,
        Some(1),
        0xFF01,
        None,
        Model::Surge,
    ),
    Entry::new(
        "HyperX Pulsefire Surge (HP)",
        VID_HP,
        0x0490,
        Some(1),
        0xFF01,
        None,
        Model::Surge,
    ),
    Entry::new(
        "HyperX Pulsefire FPS Pro",
        VID_HYPERX,
        0x16D7,
        Some(1),
        0xFF01,
        None,
        Model::FpsPro,
    ),
    Entry::new(
        "HyperX Pulsefire Core",
        VID_HYPERX,
        0x16DE,
        Some(1),
        0xFF01,
        None,
        Model::FpsPro,
    ),
    Entry::new(
        "HyperX Pulsefire Core (HP)",
        VID_HP,
        0x0D8F,
        Some(1),
        0xFF01,
        None,
        Model::FpsPro,
    ),
    Entry::new(
        "HyperX Pulsefire Dart (Wireless)",
        VID_HYPERX,
        0x16E1,
        Some(2),
        0xFF00,
        None,
        Model::Dart,
    ),
    Entry::new(
        "HyperX Pulsefire Dart (Wireless)",
        VID_HP,
        0x068E,
        Some(2),
        0xFF00,
        None,
        Model::Dart,
    ),
    Entry::new(
        "HyperX Pulsefire Dart (Wired)",
        VID_HYPERX,
        0x16E2,
        Some(1),
        0xFF13,
        None,
        Model::Dart,
    ),
    Entry::new(
        "HyperX Pulsefire Dart (Wired)",
        VID_HP,
        0x088E,
        Some(1),
        0xFF13,
        None,
        Model::Dart,
    ),
    Entry::new(
        "HyperX Pulsefire Raid",
        VID_HYPERX,
        0x16E4,
        Some(1),
        0xFF01,
        Some(0x01),
        Model::Raid,
    ),
    Entry::new(
        "HyperX Pulsefire Haste",
        VID_HP,
        0x0F8F,
        Some(3),
        0xFF90,
        None,
        Model::Haste,
    ),
    Entry::new(
        "HyperX Pulsefire Haste",
        VID_HP,
        0x0F8F,
        Some(0),
        0x0001,
        Some(0x01),
        Model::Haste,
    ),
    Entry::new(
        "HyperX Pulsefire Haste",
        VID_HYPERX,
        0x1727,
        None,
        0x0001,
        Some(0x02),
        Model::Haste,
    ),
];

// ---------------------------------------------------------------------------
// Packets
// ---------------------------------------------------------------------------

/// How a packet reaches the mouse.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Channel {
    /// HID feature report (`hid_send_feature_report`).
    Feature,
    /// HID output report (`hid_write`).
    Output,
}

/// One report to send and the pause after it.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Packet {
    channel: Channel,
    data: Vec<u8>,
    pause: Duration,
}

/// Surge direct packet: 32 strip LEDs as colour planes, then the logo.
/// `colors` is the strip followed by the logo (33 colours).
fn surge_report(colors: &[Rgb]) -> Vec<u8> {
    let mut buf = vec![0u8; LONG_REPORT_LEN];
    buf[0x00] = LONG_REPORT_ID;
    buf[0x01] = SURGE_PACKET_DIRECT;
    buf[0x03] = 0xA0;

    for (index, color) in colors[..SURGE_STRIP_LEDS].iter().enumerate() {
        buf[0x08 + index] = color.r;
        buf[0x28 + index] = color.g;
        buf[0x48 + index] = color.b;
    }

    let logo = colors[SURGE_STRIP_LEDS];
    buf[0x6C] = logo.r;
    buf[0x6D] = logo.g;
    buf[0x6E] = logo.b;
    buf
}

/// FPS Pro / Core direct packet: one colour.
fn fps_pro_report(color: Rgb) -> Vec<u8> {
    let mut buf = vec![0u8; LONG_REPORT_LEN];
    buf[0x00] = LONG_REPORT_ID;
    buf[0x01] = FPS_PRO_PACKET_DIRECT;
    buf[0x02] = color.r;
    buf[0x03] = color.g;
    buf[0x04] = color.b;
    buf[0x08] = 0xA0;
    buf
}

/// Haste direct setup packet.
fn haste_setup_report() -> Vec<u8> {
    let mut buf = vec![0u8; SHORT_REPORT_LEN];
    buf[0x01] = HASTE_PACKET_SETUP;
    buf[0x02] = 0xF2;
    buf[0x08] = 0x02;
    buf
}

/// Haste direct colour packet.
fn haste_color_report(color: Rgb) -> Vec<u8> {
    let mut buf = vec![0u8; SHORT_REPORT_LEN];
    buf[0x01] = HASTE_PACKET_COLOR;
    buf[0x02] = color.r;
    buf[0x03] = color.g;
    buf[0x04] = color.b;
    buf[0x08] = 0x02;
    buf
}

/// Dart direct packet for one LED (static mode, full brightness).
fn dart_report(led: u8, color: Rgb) -> Vec<u8> {
    let mut buf = vec![0u8; SHORT_REPORT_LEN];
    buf[0x01] = DART_PACKET_DIRECT;
    buf[0x02] = led;
    buf[0x03] = DART_MODE_STATIC;
    buf[0x04] = 0x08; // 8 bytes follow
    buf[0x05] = color.r;
    buf[0x06] = color.g;
    buf[0x07] = color.b;
    buf[0x08] = color.r;
    buf[0x09] = color.g;
    buf[0x0A] = color.b;
    buf[0x0B] = DART_BRIGHTNESS_MAX;
    buf[0x0C] = DART_SPEED_NONE;
    buf
}

/// Raid direct packet: scroll wheel and logo.
fn raid_report(scroll: Rgb, logo: Rgb) -> Vec<u8> {
    let mut buf = vec![0u8; LONG_REPORT_LEN];
    buf[0x00] = LONG_REPORT_ID;
    buf[0x01] = RAID_PACKET_DIRECT;

    for (index, color) in [scroll, logo].iter().enumerate() {
        buf[3 * index + 2] = color.r;
        buf[3 * index + 3] = color.g;
        buf[3 * index + 4] = color.b;
    }

    buf[0x08] = RAID_PACKET_END;
    buf
}

/// The packets that show `colors` (one per LED of the model's zones).
fn packets(model: Model, colors: &[Rgb]) -> Vec<Packet> {
    let feature = |data: Vec<u8>, pause: Duration| Packet {
        channel: Channel::Feature,
        data,
        pause,
    };

    match model {
        Model::Surge => vec![feature(surge_report(colors), Duration::ZERO)],
        Model::FpsPro => vec![feature(fps_pro_report(colors[0]), Duration::ZERO)],
        Model::Haste => vec![
            feature(haste_setup_report(), Duration::ZERO),
            feature(haste_color_report(colors[0]), Duration::ZERO),
        ],
        Model::Dart => [(DART_LED_SCROLL, colors[0]), (DART_LED_LOGO, colors[1])]
            .iter()
            .map(|&(led, color)| Packet {
                channel: Channel::Output,
                data: dart_report(led, color),
                pause: DART_PAUSE,
            })
            .collect(),
        Model::Raid => vec![feature(raid_report(colors[0], colors[1]), RAID_PAUSE)],
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

/// The two ways of reaching the node, a trait so tests can record them.
trait Transport: Send {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize>;
    fn write_output(&mut self, data: &[u8]) -> io::Result<usize>;
}

impl Transport for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
        self.send_feature_report(data)
    }

    fn write_output(&mut self, data: &[u8]) -> io::Result<usize> {
        self.write(data)
    }
}

struct HyperxDevice<T: Transport> {
    info: DeviceInfo,
    io: T,
    model: Model,
}

impl<T: Transport> Device for HyperxDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.model.led_count() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.model.led_count(),
                colors.len()
            )));
        }

        for packet in packets(self.model, colors) {
            let result = match packet.channel {
                Channel::Feature => self.io.send_feature(&packet.data),
                Channel::Output => self.io.write_output(&packet.data),
            };

            result.map_err(|err| Error::io(format!("writing to {}", self.info.name), err))?;

            if !packet.pause.is_zero() {
                thread::sleep(packet.pause);
            }
        }

        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

/// Every (registration, node) pair, registrations in OpenRGB's order, nodes
/// in hidraw order.
fn candidates(nodes: &[HidDeviceInfo]) -> Vec<(&'static Entry, &HidDeviceInfo)> {
    ENTRIES
        .iter()
        .flat_map(|entry| {
            nodes
                .iter()
                .filter(|node| entry.matches(node))
                .map(move |node| (entry, node))
        })
        .collect()
}

fn build_info(entry: &Entry, node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: entry
            .name
            .strip_prefix("HyperX ")
            .unwrap_or(entry.name)
            .to_string(),
        vendor: "HyperX".to_string(),
        kind: DeviceKind::Mouse,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: entry.model.zones(),
    }
}

struct HyperxMouse;

impl Driver for HyperxMouse {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes = ctx.hid_devices().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut found_ids: Vec<String> = Vec::new();

        for (entry, node) in candidates(&nodes) {
            let id = node.stable_id();

            // One mouse can show up on several interfaces
            if found_ids.contains(&id) {
                continue;
            }

            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            let info = build_info(entry, node);
            ctx.log(format!("{path}: {}", entry.name));
            found_ids.push(id);
            devices.push(Box::new(HyperxDevice {
                info,
                io,
                model: entry.model,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// OpenRGB's descriptions of the five RGB controllers.
const OPENRGB_DESCRIPTIONS: [&str; 5] = [
    "HyperX Pulsefire Surge Device",
    "HyperX Pulsefire FPS Pro Device",
    "HyperX Pulsefire Haste Device",
    "HyperX Pulsefire Dart Device",
    "HyperX Pulsefire Raid Device",
];

/// Maps an OpenRGB HyperX mouse controller to the id of the node its
/// location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != "HyperX"
        || !OPENRGB_DESCRIPTIONS.contains(&controller.description.as_str())
    {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| {
        node.path.as_os_str() == path && ENTRIES.iter().any(|entry| entry.matches(node))
    })?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    let name = controller
        .name
        .strip_prefix("HyperX ")
        .unwrap_or(&controller.name);

    Some(DeviceConfig::new(node.stable_id(), name, colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::openrgb;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    fn node(
        path: &str,
        vendor_id: u16,
        product_id: u16,
        interface: Option<u8>,
        usages: &[(u16, u16)],
    ) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: crate::hid::BUS_USB,
            vendor_id,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: format!("usb-0000:0d:00.0-6/input{}", interface.unwrap_or(0)),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    type Sent = Arc<Mutex<Vec<(Channel, Vec<u8>)>>>;

    struct Recorder(Sent);

    impl Transport for Recorder {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
            self.0
                .lock()
                .unwrap()
                .push((Channel::Feature, data.to_vec()));
            Ok(data.len())
        }

        fn write_output(&mut self, data: &[u8]) -> io::Result<usize> {
            self.0
                .lock()
                .unwrap()
                .push((Channel::Output, data.to_vec()));
            Ok(data.len())
        }
    }

    fn device(model: Model) -> (HyperxDevice<Recorder>, Sent) {
        let sent = Sent::default();
        let entry = ENTRIES.iter().find(|entry| entry.model == model).unwrap();
        let info = build_info(entry, &node("/dev/hidraw3", 1, 2, Some(1), &[]));
        (
            HyperxDevice {
                info,
                io: Recorder(sent.clone()),
                model,
            },
            sent,
        )
    }

    const RED: Rgb = Rgb::new(0xFF, 0, 0);
    const GREEN: Rgb = Rgb::new(0, 0xFF, 0);
    const BLUE: Rgb = Rgb::new(0, 0, 0xFF);

    #[test]
    fn table_has_thirteen_linux_registrations() {
        assert_eq!(ENTRIES.len(), 13);
        assert_eq!(
            ENTRIES
                .iter()
                .filter(|entry| entry.vendor_id == VID_HP)
                .count(),
            6
        );
        assert_eq!(
            ENTRIES
                .iter()
                .filter(|entry| entry.model == Model::Dart)
                .count(),
            4
        );
    }

    #[test]
    fn matches_interface_page_and_usage() {
        let surge = node(
            "/dev/hidraw1",
            VID_HYPERX,
            0x16D3,
            Some(1),
            &[(0xFF01, 0x01)],
        );
        assert_eq!(candidates(std::slice::from_ref(&surge)).len(), 1);

        // Wrong interface, wrong page, wrong vendor
        let mut other = surge.clone();
        other.interface_number = Some(0);
        assert!(candidates(&[other]).is_empty());
        let other = node(
            "/dev/hidraw1",
            VID_HYPERX,
            0x16D3,
            Some(1),
            &[(0x0001, 0x02)],
        );
        assert!(candidates(&[other]).is_empty());
        let other = node("/dev/hidraw1", VID_HP, 0x16D3, Some(1), &[(0xFF01, 0x01)]);
        assert!(candidates(&[other]).is_empty());

        // Raid needs usage 1 on page 0xFF01
        let raid = node(
            "/dev/hidraw2",
            VID_HYPERX,
            0x16E4,
            Some(1),
            &[(0xFF01, 0x02)],
        );
        assert!(candidates(&[raid]).is_empty());
        let raid = node(
            "/dev/hidraw2",
            VID_HYPERX,
            0x16E4,
            Some(1),
            &[(0xFF01, 0x01)],
        );
        let nodes = [raid];
        let found = candidates(&nodes);
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].0.model, Model::Raid);

        // Dart: wireless on interface 2 / 0xFF00, wired on 1 / 0xFF13
        let wireless = node("/dev/hidraw3", VID_HP, 0x068E, Some(2), &[(0xFF00, 0x01)]);
        let wired = node(
            "/dev/hidraw4",
            VID_HYPERX,
            0x16E2,
            Some(1),
            &[(0xFF13, 0x01)],
        );
        let nodes = [wireless, wired];
        let found = candidates(&nodes);
        assert_eq!(found.len(), 2);
        assert!(found.iter().all(|(entry, _)| entry.model == Model::Dart));
    }

    #[test]
    fn haste_takes_any_interface_on_the_mouse_page() {
        // 0951:1727: usage page 1, usage 2 on any interface
        let haste = node(
            "/dev/hidraw5",
            VID_HYPERX,
            0x1727,
            Some(1),
            &[(0x0001, 0x02)],
        );
        assert_eq!(candidates(std::slice::from_ref(&haste)).len(), 1);
        let mut other = haste;
        other.interface_number = Some(2);
        assert_eq!(candidates(&[other]).len(), 1);

        // The Windows-only registration (interface 3, page 0xFF90) is not used
        let windows = node(
            "/dev/hidraw6",
            VID_HYPERX,
            0x1727,
            Some(3),
            &[(0xFF90, 0x01)],
        );
        assert!(candidates(&[windows]).is_empty());
    }

    #[test]
    fn one_mouse_on_two_nodes_is_listed_in_registration_order() {
        let control = node("/dev/hidraw7", VID_HP, 0x0F8F, Some(3), &[(0xFF90, 0x01)]);
        let pointer = node("/dev/hidraw5", VID_HP, 0x0F8F, Some(0), &[(0x0001, 0x01)]);
        let nodes = [pointer, control];
        let found = candidates(&nodes);

        // Interface 3 / 0xFF90 is registered before interface 0 / 0x0001
        assert_eq!(found.len(), 2);
        assert_eq!(found[0].1.path, PathBuf::from("/dev/hidraw7"));
        assert_eq!(found[1].1.path, PathBuf::from("/dev/hidraw5"));
    }

    #[test]
    fn zones_per_model() {
        let names = |model: Model| -> Vec<String> {
            model.zones().into_iter().map(|zone| zone.name).collect()
        };
        assert_eq!(names(Model::Surge), ["LED Strip", "Logo"]);
        assert_eq!(names(Model::FpsPro), ["Logo"]);
        assert_eq!(names(Model::Haste), ["Logo"]);
        assert_eq!(names(Model::Dart), ["Scroll Wheel", "Logo"]);
        assert_eq!(names(Model::Raid), ["Scroll Wheel", "Logo"]);

        for model in [
            Model::Surge,
            Model::FpsPro,
            Model::Haste,
            Model::Dart,
            Model::Raid,
        ] {
            let leds: usize = model.zones().iter().map(|zone| zone.led_count).sum();
            assert_eq!(leds, model.led_count());
        }
    }

    #[test]
    fn surge_packet_layout() {
        let mut colors = vec![Rgb::BLACK; 33];
        colors[0] = Rgb::new(1, 2, 3);
        colors[31] = Rgb::new(4, 5, 6);
        colors[32] = Rgb::new(7, 8, 9);
        let buf = surge_report(&colors);

        assert_eq!(buf.len(), 264);
        assert_eq!(&buf[..4], [0x07, 0x14, 0x00, 0xA0]);
        assert_eq!([buf[0x08], buf[0x28], buf[0x48]], [1, 2, 3]);
        assert_eq!([buf[0x08 + 31], buf[0x28 + 31], buf[0x48 + 31]], [4, 5, 6]);
        assert_eq!(&buf[0x6C..0x6F], [7, 8, 9]);
        assert!(buf[0x6F..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn fps_pro_packet_layout() {
        let buf = fps_pro_report(Rgb::new(0x11, 0x22, 0x33));
        assert_eq!(buf.len(), 264);
        assert_eq!(&buf[..9], [0x07, 0x0A, 0x11, 0x22, 0x33, 0, 0, 0, 0xA0]);
    }

    #[test]
    fn haste_packet_layout() {
        let setup = haste_setup_report();
        assert_eq!(setup.len(), 65);
        assert_eq!(&setup[..9], [0x00, 0x04, 0xF2, 0, 0, 0, 0, 0, 0x02]);

        let color = haste_color_report(Rgb::new(0x11, 0x22, 0x33));
        assert_eq!(color.len(), 65);
        assert_eq!(&color[..9], [0x00, 0x81, 0x11, 0x22, 0x33, 0, 0, 0, 0x02]);
    }

    #[test]
    fn dart_packet_layout() {
        let buf = dart_report(DART_LED_SCROLL, Rgb::new(0x11, 0x22, 0x33));
        assert_eq!(buf.len(), 65);
        assert_eq!(
            &buf[..14],
            [0x00, 0xD2, 0x10, 0x00, 0x08, 0x11, 0x22, 0x33, 0x11, 0x22, 0x33, 0x64, 0x00, 0x00]
        );
    }

    #[test]
    fn raid_packet_layout() {
        let buf = raid_report(Rgb::new(1, 2, 3), Rgb::new(4, 5, 6));
        assert_eq!(buf.len(), 264);
        assert_eq!(&buf[..9], [0x07, 0x0A, 1, 2, 3, 4, 5, 6, 0xA0]);
    }

    #[test]
    fn writes_packets_in_order() {
        // Haste: setup, then colour, both feature reports
        let (mut haste, sent) = device(Model::Haste);
        haste.set_colors(&[GREEN]).unwrap();
        let sent = sent.lock().unwrap();
        assert_eq!(sent.len(), 2);
        assert_eq!(sent[0], (Channel::Feature, haste_setup_report()));
        assert_eq!(sent[1], (Channel::Feature, haste_color_report(GREEN)));
        drop(sent);

        // Dart: scroll wheel first, then logo, output reports
        let (mut dart, sent) = device(Model::Dart);
        dart.set_colors(&[RED, BLUE]).unwrap();
        let sent = sent.lock().unwrap();
        assert_eq!(sent.len(), 2);
        assert_eq!(
            sent[0],
            (Channel::Output, dart_report(DART_LED_SCROLL, RED))
        );
        assert_eq!(sent[1], (Channel::Output, dart_report(DART_LED_LOGO, BLUE)));
        drop(sent);

        // Raid: one feature report with both colours
        let (mut raid, sent) = device(Model::Raid);
        raid.set_colors(&[RED, BLUE]).unwrap();
        assert_eq!(
            sent.lock().unwrap()[0],
            (Channel::Feature, raid_report(RED, BLUE))
        );

        // Surge: 33 colours, one report
        let (mut surge, sent) = device(Model::Surge);
        surge.set_colors(&[GREEN; 33]).unwrap();
        assert_eq!(sent.lock().unwrap().len(), 1);
    }

    #[test]
    fn rejects_wrong_colour_count() {
        let (mut surge, sent) = device(Model::Surge);
        assert!(surge.set_colors(&[RED]).is_err());
        assert!(sent.lock().unwrap().is_empty());
    }

    #[test]
    fn never_sends_save_or_profile_packets() {
        for (model, colors) in [
            (Model::Surge, vec![RED; 33]),
            (Model::FpsPro, vec![RED]),
            (Model::Haste, vec![RED]),
            (Model::Dart, vec![RED; 2]),
            (Model::Raid, vec![RED; 2]),
        ] {
            for packet in packets(model, &colors) {
                // Dart save is `00 DE FF`; Surge profile/brightness are 07 01/03/07
                match model {
                    Model::Dart => assert_eq!(packet.data[1], DART_PACKET_DIRECT),
                    Model::Surge => assert_eq!(packet.data[1], SURGE_PACKET_DIRECT),
                    _ => {}
                }
            }
        }
    }

    #[test]
    fn info_is_stable_and_named() {
        let node = node("/dev/hidraw3", VID_HP, 0x0D8F, Some(1), &[(0xFF01, 0x01)]);
        let found = candidates(std::slice::from_ref(&node));
        let info = build_info(found[0].0, found[0].1);

        assert_eq!(info.id, "hid:03f0:0d8f:usb-0000:0d:00.0-6");
        assert_eq!(info.name, "Pulsefire Core (HP)");
        assert_eq!(info.vendor, "HyperX");
        assert_eq!(info.kind, DeviceKind::Mouse);
        assert_eq!(info.driver, "hyperx_mouse");
        assert_eq!(info.location, "HID: /dev/hidraw3");
    }

    #[test]
    fn imports_openrgb_controllers() {
        let profile = r#"{"controllers": [{
            "name": "HyperX Pulsefire Dart (Wired)", "vendor": "HyperX",
            "description": "HyperX Pulsefire Dart Device", "location": "HID: /dev/hidraw4",
            "active_mode": 0, "modes": [{"name": "Direct"}, {"name": "Off"}],
            "zones": [{"name": "Scroll Wheel", "leds_count": 1}, {"name": "Logo", "leds_count": 1}],
            "colors": [255, 16711680]}]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let nodes = [node(
            "/dev/hidraw4",
            VID_HYPERX,
            0x16E2,
            Some(1),
            &[(0xFF13, 0x01)],
        )];

        let config = import_with(&controllers[0], &nodes).unwrap();
        assert_eq!(config.id, "hid:0951:16e2:usb-0000:0d:00.0-6");
        assert_eq!(config.name, "Pulsefire Dart (Wired)");
        assert_eq!(config.colors, vec![RED, BLUE]);

        assert!(import_with(&controllers[0], &[]).is_none());

        let mut other = controllers[0].clone();
        other.vendor = "Logitech".to_string();
        assert!(import_with(&other, &nodes).is_none());
    }

    #[test]
    fn driver_name_is_registered_form() {
        let drivers = drivers();
        assert_eq!(drivers.len(), 1);
        assert_eq!(drivers[0].name(), "hyperx_mouse");
    }
}
