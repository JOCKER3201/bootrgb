// SPDX-License-Identifier: GPL-2.0-or-later
//
//! HyperX QuadCast S and DuoCast microphones (top and bottom ring).
//!
//! Ported from OpenRGB release 1.1 `Controllers/HyperXMicrophoneController`
//! (Matt Silva, GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_WRAPPED_DETECTOR_I(..., vendor, product, 0)`, USB
//! interface 0:
//!
//! | Name | Vendor | Product ids |
//! |---|---|---|
//! | HyperX Quadcast S | 0x0951 | 0x171F |
//! | HyperX Quadcast S | 0x03F0 | 0x0F8B, 0x068C, 0x0294, 0x028C, 0x048C, 0x0D8B |
//! | HyperX DuoCast | 0x03F0 | 0x098C |
//!
//! The nodes are opened and nothing is written. Detection is identical in a
//! dry run.
//!
//! # The Linux problem
//!
//! The microphones' HID interface 0 has no interrupt IN endpoint, so the
//! kernel's `usbhid` driver refuses it and no hidraw node exists (OpenRGB
//! works around this by loading hidapi's libusb backend with `dlopen`).
//! This driver only talks to hidraw nodes, so it finds the microphone only
//! on systems where the node exists (for example with a HID quirk or a
//! kernel that binds the interface). When the microphone is present on the
//! USB bus without a hidraw node, detection logs that. The report writing is
//! behind [`FeatureSink`], so a USB control transfer backend (SET_REPORT
//! `0x09`, `wValue = 0x0300`, `wIndex = 0` through usbfs) only needs a new
//! implementation of that trait once the core offers one.
//!
//! # Writes
//!
//! `set_colors` sends OpenRGB's `SendDirect`: a 65-byte feature report (id 0)
//! `00 81 R1 G1 B1 81 R2 G2 B2 ...` with the top then the bottom colour, 15 ms
//! pause, the apply register `00 04 F2 ... [8]=00 [9]=01`, 15 ms pause.
//!
//! The microphone only keeps this colour while it is refreshed: OpenRGB
//! resends it from a keep-alive thread whenever 50 ms pass without an
//! update. Without that the microphone may fall back to its stored lighting
//! after a while.
//!
//! Never sent: `SaveColors` (registers 0x53, 0x02, 0x23 and the end of
//! transmission frame, "Save to device").
//!
//! # Modes
//!
//! One mode, "Direct" (per-LED colours), exactly as in OpenRGB's
//! `RGBController_HyperXMicrophone`, whose `DeviceUpdateMode()` sends the
//! colours like `set_colors`. OpenRGB's `MODE_FLAG_MANUAL_SAVE` on it (the
//! "Save to device" button) has no counterpart here. There are no zone
//! modes.

use std::fs;
use std::io;
use std::path::Path;
use std::thread::sleep;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::sysfs;

const DRIVER_NAME: &str = "hyperx_microphone";
const VENDOR: &str = "HyperX";

const HYPERX_VID: u16 = 0x0951;
const HYPERX_HP_VID: u16 = 0x03F0;

const INTERFACE: u8 = 0;
const PACKET_SIZE: usize = 65;
const STEP_DELAY: Duration = Duration::from_millis(15);

/// `(name, vendor id, product id)` of OpenRGB's eight registrations.
const MODELS: [(&str, u16, u16); 8] = [
    ("HyperX Quadcast S", HYPERX_VID, 0x171F),
    ("HyperX Quadcast S", HYPERX_HP_VID, 0x0F8B),
    ("HyperX Quadcast S", HYPERX_HP_VID, 0x068C),
    ("HyperX Quadcast S", HYPERX_HP_VID, 0x0294),
    ("HyperX Quadcast S", HYPERX_HP_VID, 0x028C),
    ("HyperX Quadcast S", HYPERX_HP_VID, 0x048C),
    ("HyperX Quadcast S", HYPERX_HP_VID, 0x0D8B),
    ("HyperX DuoCast", HYPERX_HP_VID, 0x098C),
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(HyperxMicrophone)]
}

/// Where feature reports go: a hidraw node, or in future a USB control
/// transfer backend.
pub trait FeatureSink: Send {
    /// Sends a feature report; `data[0]` is the report id.
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize>;
}

impl FeatureSink for HidDevice {
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::send_feature_report(self, data)
    }
}

/// The direct colour packet (OpenRGB `SendDirect`).
pub fn color_packet(top: Rgb, bottom: Rgb) -> [u8; PACKET_SIZE] {
    let mut buffer = [0u8; PACKET_SIZE];

    buffer[0x01] = 0x81;
    buffer[0x02] = top.r;
    buffer[0x03] = top.g;
    buffer[0x04] = top.b;
    buffer[0x05] = 0x81;
    buffer[0x06] = bottom.r;
    buffer[0x07] = bottom.g;
    buffer[0x08] = bottom.b;

    buffer
}

/// A register packet (OpenRGB `SendToRegister`).
pub fn register_packet(register: u8, param1: u8, param2: u8) -> [u8; PACKET_SIZE] {
    let mut buffer = [0u8; PACKET_SIZE];

    buffer[0x01] = 0x04;
    buffer[0x02] = register;
    buffer[0x08] = param1;
    buffer[0x09] = param2;

    buffer
}

/// Sends the colours and applies them.
fn send_direct(
    sink: &mut dyn FeatureSink,
    top: Rgb,
    bottom: Rgb,
    delay: Duration,
) -> Result<(), Error> {
    let fail = |err| Error::io("HyperX microphone: sending a feature report", err);

    sink.send_feature_report(&color_packet(top, bottom))
        .map_err(fail)?;
    sleep(delay);
    sink.send_feature_report(&register_packet(0xF2, 0, 1))
        .map_err(fail)?;
    sleep(delay);

    Ok(())
}

fn model_name(info: &HidDeviceInfo) -> Option<&'static str> {
    if info.interface_number != Some(INTERFACE) {
        return None;
    }

    MODELS
        .iter()
        .find(|(_, vendor, product)| info.matches(*vendor, *product))
        .map(|(name, _, _)| *name)
}

/// Supported microphones that are on the USB bus (`/sys/bus/usb/devices`),
/// whether or not they have a hidraw node.
fn usb_models(root: &Path) -> Vec<&'static str> {
    let Ok(entries) = fs::read_dir(root) else {
        return Vec::new();
    };

    entries
        .flatten()
        .filter_map(|entry| {
            let vendor = sysfs::read_hex_u16(entry.path().join("idVendor"))?;
            let product = sysfs::read_hex_u16(entry.path().join("idProduct"))?;

            MODELS
                .iter()
                .find(|(_, v, p)| *v == vendor && *p == product)
                .map(|(name, _, _)| *name)
        })
        .collect()
}

struct HyperxMicrophone;

impl Driver for HyperxMicrophone {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<(HidDeviceInfo, &'static str)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|info| model_name(info).map(|name| (info.clone(), name)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids: Vec<String> = Vec::new();

        for (info, name) in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let handle = match info.open() {
                Ok(handle) => handle,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let id = unique_id(&mut ids, info.stable_id());
            devices.push(Box::new(MicrophoneDevice::new(
                Box::new(handle),
                name,
                info.location(),
                id,
            )));
        }

        if devices.is_empty() {
            let on_bus = usb_models(Path::new("/sys/bus/usb/devices"));

            if let Some(name) = on_bus.first() {
                ctx.log(format!(
                    "{name} is on the USB bus but has no hidraw node (its HID interface has no \
                     interrupt endpoint); it needs a USB control transfer backend"
                ));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// `base`, or `base#2`, `base#3`, ... when the id is already taken.
fn unique_id(taken: &mut Vec<String>, base: String) -> String {
    let count = taken
        .iter()
        .filter(|id| **id == base || id.starts_with(&format!("{base}#")))
        .count();
    let id = if count == 0 {
        base
    } else {
        format!("{base}#{}", count + 1)
    };

    taken.push(id.clone());
    id
}

/// OpenRGB's location for this controller is a libusb path, not a hidraw
/// node, so the node is found by product: the one microphone of that name
/// on the system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR {
        return None;
    }

    let mut matching = nodes
        .iter()
        .filter(|node| model_name(node) == Some(controller.name.as_str()));
    let node = matching.next()?;

    if matching.next().is_some() {
        return None;
    }

    let colors = controller.effective_colors();

    (colors.len() == 2)
        .then(|| DeviceConfig::new(node.stable_id(), controller.name.clone(), colors))
}

struct MicrophoneDevice {
    info: DeviceInfo,
    sink: Box<dyn FeatureSink>,
    delay: Duration,
}

impl MicrophoneDevice {
    fn new(
        sink: Box<dyn FeatureSink>,
        name: &str,
        location: String,
        id: String,
    ) -> MicrophoneDevice {
        MicrophoneDevice {
            info: DeviceInfo {
                id,
                name: name.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Other,
                location,
                driver: DRIVER_NAME.to_string(),
                zones: vec![ZoneInfo::fixed("Microphone", 2)],
            },
            sink,
            delay: STEP_DELAY,
        }
    }
}

impl Device for MicrophoneDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [top, bottom] = colors else {
            return Err(Error::config(format!(
                "{} takes 2 colours, got {}",
                self.info.name,
                colors.len()
            )));
        };

        send_direct(self.sink.as_mut(), *top, *bottom, self.delay)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            // Direct: OpenRGB's DeviceUpdateMode() is DeviceUpdateLEDs()
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported("HyperX microphone: no such mode")),
        }
    }
}

/// OpenRGB's mode list: "Direct" only (value 0, per-LED colours).
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ModeChoice};
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    fn node(vendor_id: u16, product_id: u16, interface: Option<u8>) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-2/input0".into(),
            usages: vec![HidUsage {
                page: 0xFF90,
                usage: 0xFF00,
            }],
        }
    }

    #[derive(Clone, Default)]
    struct Recorder(Arc<Mutex<Vec<Vec<u8>>>>);

    impl FeatureSink for Recorder {
        fn send_feature_report(&mut self, data: &[u8]) -> io::Result<usize> {
            self.0.lock().unwrap().push(data.to_vec());
            Ok(data.len())
        }
    }

    #[test]
    fn all_registrations_match_on_interface_zero() {
        assert_eq!(MODELS.len(), 8);

        for (name, vendor, product) in MODELS {
            assert_eq!(model_name(&node(vendor, product, Some(0))), Some(name));
            assert_eq!(model_name(&node(vendor, product, Some(1))), None);
            assert_eq!(model_name(&node(vendor, product, None)), None);
        }

        assert_eq!(
            model_name(&node(0x03F0, 0x098C, Some(0))),
            Some("HyperX DuoCast")
        );
        assert_eq!(model_name(&node(0x0951, 0x098C, Some(0))), None);
    }

    #[test]
    fn packets() {
        let packet = color_packet(Rgb::new(1, 2, 3), Rgb::new(4, 5, 6));
        assert_eq!(packet.len(), 65);
        assert_eq!(&packet[..10], &[0, 0x81, 1, 2, 3, 0x81, 4, 5, 6, 0]);
        assert!(packet[10..].iter().all(|byte| *byte == 0));

        let register = register_packet(0xF2, 0, 1);
        assert_eq!(&register[..3], &[0, 0x04, 0xF2]);
        assert_eq!(register[8], 0);
        assert_eq!(register[9], 1);
        assert_eq!(register.iter().filter(|byte| **byte != 0).count(), 3);
    }

    #[test]
    fn set_colors_sends_colour_then_apply_and_never_saves() {
        let recorder = Recorder::default();
        let mut device = MicrophoneDevice::new(
            Box::new(recorder.clone()),
            "HyperX Quadcast S",
            "HID: /dev/hidraw3".into(),
            "hid:0951:171f:x".into(),
        );
        device.delay = Duration::ZERO;

        device
            .set_colors(&[Rgb::new(255, 0, 0), Rgb::new(0, 0, 255)])
            .unwrap();
        assert!(device.set_colors(&[Rgb::BLACK]).is_err());

        let sent = recorder.0.lock().unwrap();
        assert_eq!(sent.len(), 2);
        assert_eq!(
            sent[0],
            color_packet(Rgb::new(255, 0, 0), Rgb::new(0, 0, 255)).to_vec()
        );
        assert_eq!(sent[1], register_packet(0xF2, 0, 1).to_vec());
        // No save registers
        assert!(sent.iter().all(|report| ![0x53, 0x23].contains(&report[2])));
    }

    #[test]
    fn direct_mode_sends_the_colours() {
        let modes = mode_list();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].flags, crate::mode::ModeFlags::PER_LED_COLOR);

        let recorder = Recorder::default();
        let mut device = MicrophoneDevice::new(
            Box::new(recorder.clone()),
            "HyperX DuoCast",
            "HID: /dev/hidraw3".into(),
            "hid:03f0:098c:x".into(),
        );
        device.delay = Duration::ZERO;
        assert_eq!(device.modes(), modes);

        let settings = modes[0].settings(&ModeChoice::new("Direct"));
        let colors = [Rgb::new(9, 8, 7), Rgb::new(6, 5, 4)];
        device.set_mode(0, &settings, &colors).unwrap();
        assert!(device.set_mode(1, &settings, &colors).is_err());

        let sent = recorder.0.lock().unwrap();
        assert_eq!(sent.len(), 2);
        assert_eq!(sent[0], color_packet(colors[0], colors[1]).to_vec());
        assert_eq!(sent[1], register_packet(0xF2, 0, 1).to_vec());
    }

    #[test]
    fn imports_when_the_product_is_unambiguous() {
        let controller = OpenRgbController {
            name: "HyperX DuoCast".into(),
            vendor: "HyperX".into(),
            location: "HID: 3-2:1.0".into(),
            colors: vec![Rgb::new(0, 255, 0), Rgb::new(0, 0, 255)],
            ..Default::default()
        };
        let nodes = [node(0x03F0, 0x098C, Some(0)), node(0x0951, 0x171F, Some(0))];
        let config = import_with(&controller, &nodes).unwrap();

        assert_eq!(config.id, "hid:03f0:098c:usb-0000:00:14.0-2");
        assert_eq!(config.colors.len(), 2);

        let twice = [node(0x03F0, 0x098C, Some(0)), node(0x03F0, 0x098C, Some(0))];
        assert!(import_with(&controller, &twice).is_none());
        assert!(import_with(&controller, &[]).is_none());
    }

    #[test]
    fn ids_are_made_unique() {
        let mut taken = Vec::new();
        assert_eq!(unique_id(&mut taken, "hid:a".into()), "hid:a");
        assert_eq!(unique_id(&mut taken, "hid:a".into()), "hid:a#2");
    }
}
