//! NZXT Kraken X2 series (X42/X52/X62/X72, vendor id 0x1E71, product id
//! 0x170E) and Kraken M2 (0x1715) AIO coolers: the logo and the 8-LED ring.
//!
//! Ported from OpenRGB 1.1 `Controllers/NZXTKrakenController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `NZXTKrakenController::UpdateEffect`/`SendEffect` and the Direct mode of
//! `RGBController_NZXTKraken`.
//!
//! Matching is OpenRGB's `REGISTER_HID_DETECTOR` for both product ids (vendor
//! and product id only, any hidraw node).
//!
//! Layout: zone `Logo` (1 LED) and zone `Ring` (8 LEDs). `set_colors` sends
//! OpenRGB's Direct ("Fixed") update, one 64-byte output report on the Sync
//! channel carrying all nine colours:
//!
//! ```text
//! 02 4c <channel 00> <mode 00 fixed> <speed 02> <9 x RGB>
//! ```
//!
//! The logo LED is wired with red and green swapped, so its colour goes out
//! as G, R, B (OpenRGB `ToLogoColor`).
//!
//! Detection only opens the node and sends nothing. OpenRGB's constructor
//! additionally reads one status report to show the firmware version; that
//! read is skipped (it blocks until the cooler's next report and nothing in
//! bootrgb shows the version). The effect modes (fading, marquee, ...) are
//! not ported; the cooler does not store the Fixed colours.

use std::io;
use std::path::Path;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const NZXT_VID: u16 = 0x1E71;
const KRAKEN_X2_PID: u16 = 0x170E;
const KRAKEN_M2_PID: u16 = 0x1715;

const DRIVER_NAME: &str = "nzxt_kraken";
const VENDOR: &str = "NZXT";

const PACKET_LEN: usize = 64;
const LOGO_LEDS: usize = 1;
const RING_LEDS: usize = 8;
const TOTAL_LEDS: usize = LOGO_LEDS + RING_LEDS;

/// `NZXT_KRAKEN_CHANNEL_SYNC`: logo and ring together.
const CHANNEL_SYNC: u8 = 0x00;
/// `NZXT_KRAKEN_MODE_FIXED`.
const MODE_FIXED: u8 = 0x00;
/// `NZXT_KRAKEN_SPEED_NORMAL`, what OpenRGB sends for modes without speed.
const SPEED_NORMAL: u8 = 0x02;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(NzxtKraken)]
}

/// The registered detector name of a product id.
fn product_name(product_id: u16) -> Option<&'static str> {
    match product_id {
        KRAKEN_X2_PID => Some("NZXT Kraken X2"),
        KRAKEN_M2_PID => Some("NZXT Kraken M2"),
        _ => None,
    }
}

fn is_kraken(info: &HidDeviceInfo) -> bool {
    info.vendor_id == NZXT_VID && product_name(info.product_id).is_some()
}

/// Where packets go; the hidraw node, or a recorder in tests.
trait Output: Send {
    fn send(&mut self, packet: &[u8]) -> io::Result<usize>;
}

impl Output for HidDevice {
    fn send(&mut self, packet: &[u8]) -> io::Result<usize> {
        self.write(packet)
    }
}

/// OpenRGB `SendEffect` for the Fixed mode on the Sync channel. `colors`
/// are in LED order (logo first); missing ones stay black, extra ones are
/// ignored.
fn fixed_packet(colors: &[Rgb]) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];

    packet[0x00] = 0x02;
    packet[0x01] = 0x4C;
    packet[0x02] = CHANNEL_SYNC;
    packet[0x03] = MODE_FIXED;
    packet[0x04] = SPEED_NORMAL;

    for (index, color) in colors.iter().take(TOTAL_LEDS).enumerate() {
        let offset = 0x05 + index * 3;
        let (first, second) = if index == 0 {
            // The logo LED has red and green swapped
            (color.g, color.r)
        } else {
            (color.r, color.g)
        };

        packet[offset] = first;
        packet[offset + 1] = second;
        packet[offset + 2] = color.b;
    }

    packet
}

/// One id per node; a second node with the same base id gets `#2`, ...
fn assign_ids<'a>(nodes: &[&'a HidDeviceInfo]) -> Vec<(&'a HidDeviceInfo, String)> {
    let mut result: Vec<(&HidDeviceInfo, String)> = Vec::new();

    for node in nodes {
        let base = node.stable_id();
        let prefix = format!("{base}#");
        let taken = result
            .iter()
            .filter(|(_, id)| *id == base || id.starts_with(&prefix))
            .count();
        let id = if taken == 0 {
            base
        } else {
            format!("{base}#{}", taken + 1)
        };

        result.push((node, id));
    }

    result
}

fn make_info(id: String, name: &str, node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id,
        name: name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Cooler,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![
            ZoneInfo::fixed("Logo", LOGO_LEDS),
            ZoneInfo::fixed("Ring", RING_LEDS),
        ],
    }
}

struct Kraken<T: Output> {
    info: DeviceInfo,
    output: T,
}

impl<T: Output> Device for Kraken<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let packet = fixed_packet(colors);
        let written = self
            .output
            .send(&packet)
            .map_err(|err| Error::io("NZXT Kraken write", err))?;

        if written == PACKET_LEN {
            Ok(())
        } else {
            Err(Error::protocol(format!(
                "short write to the NZXT Kraken ({written}/{PACKET_LEN} bytes)"
            )))
        }
    }
}

struct NzxtKraken;

impl Driver for NzxtKraken {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_kraken(info))
            .cloned()
            .collect();
        let refs: Vec<&HidDeviceInfo> = candidates.iter().collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, id) in assign_ids(&refs) {
            let path = node.path.display().to_string();
            let Some(name) = product_name(node.product_id) else {
                continue;
            };

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(output) => {
                    ctx.log(format!("{name} at {path}"));
                    devices.push(Box::new(Kraken {
                        info: make_info(id, name, node),
                        output,
                    }));
                }
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.description != "NZXT Kraken X42/X52/X62/X72/M22" {
        return None;
    }

    let path = Path::new(controller.hid_path()?);
    let candidates: Vec<&HidDeviceInfo> = nodes.iter().filter(|node| is_kraken(node)).collect();
    let (_, id) = assign_ids(&candidates)
        .into_iter()
        .find(|(node, _)| node.path == path)?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(id, controller.name.clone(), colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::BUS_USB;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    #[derive(Clone, Default)]
    struct Recorder {
        sent: Arc<Mutex<Vec<Vec<u8>>>>,
    }

    impl Output for Recorder {
        fn send(&mut self, packet: &[u8]) -> io::Result<usize> {
            self.sent.lock().unwrap().push(packet.to_vec());
            Ok(packet.len())
        }
    }

    fn node(path: &str, product_id: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: NZXT_VID,
            product_id,
            interface_number: Some(0),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-2/input0".into(),
            usages: Vec::new(),
        }
    }

    #[test]
    fn fixed_packet_layout_and_logo_swap() {
        let mut colors = vec![Rgb::new(0x11, 0x22, 0x33)];
        colors.extend((1..=8).map(|i| Rgb::new(i, 0x80 + i, 0xF0 + i)));
        let packet = fixed_packet(&colors);

        assert_eq!(&packet[..5], &[0x02, 0x4C, 0x00, 0x00, 0x02]);
        // Logo: red and green swapped
        assert_eq!(&packet[5..8], &[0x22, 0x11, 0x33]);
        // Ring: plain RGB
        assert_eq!(&packet[8..11], &[1, 0x81, 0xF1]);
        assert_eq!(&packet[29..32], &[8, 0x88, 0xF8]);
        assert!(packet[32..].iter().all(|&b| b == 0));
    }

    #[test]
    fn short_and_long_color_lists_are_safe() {
        let packet = fixed_packet(&[Rgb::new(1, 2, 3)]);
        assert_eq!(&packet[5..8], &[2, 1, 3]);
        assert!(packet[8..].iter().all(|&b| b == 0));

        let long = vec![Rgb::WHITE; 20];
        let packet = fixed_packet(&long);
        assert!(packet[32..].iter().all(|&b| b == 0));
        assert_eq!(packet.len(), PACKET_LEN);
    }

    #[test]
    fn detects_both_products() {
        assert!(is_kraken(&node("/dev/hidraw1", KRAKEN_X2_PID)));
        assert!(is_kraken(&node("/dev/hidraw1", KRAKEN_M2_PID)));
        assert!(!is_kraken(&node("/dev/hidraw1", 0x170F)));
        assert_eq!(product_name(KRAKEN_X2_PID), Some("NZXT Kraken X2"));
        assert_eq!(product_name(KRAKEN_M2_PID), Some("NZXT Kraken M2"));

        let mut other_vendor = node("/dev/hidraw1", KRAKEN_X2_PID);
        other_vendor.vendor_id = 0x1E70;
        assert!(!is_kraken(&other_vendor));
    }

    #[test]
    fn device_sends_one_packet() {
        let recorder = Recorder::default();
        let sent = Arc::clone(&recorder.sent);
        let info = make_info(
            "x".into(),
            "NZXT Kraken X2",
            &node("/dev/hidraw1", KRAKEN_X2_PID),
        );
        let mut kraken = Kraken {
            info,
            output: recorder,
        };

        assert_eq!(kraken.info().led_count(), TOTAL_LEDS);
        kraken.set_colors(&[Rgb::new(1, 2, 3); TOTAL_LEDS]).unwrap();

        let sent = sent.lock().unwrap();
        assert_eq!(sent.len(), 1);
        assert_eq!(sent[0].len(), PACKET_LEN);
    }

    #[test]
    fn import_resolves_the_node() {
        let nodes = vec![node("/dev/hidraw1", KRAKEN_X2_PID)];
        let controller = OpenRgbController {
            name: "NZXT Kraken X2".into(),
            vendor: "NZXT".into(),
            description: "NZXT Kraken X42/X52/X62/X72/M22".into(),
            location: "HID: /dev/hidraw1".into(),
            colors: vec![Rgb::new(1, 2, 3); TOTAL_LEDS],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &nodes).unwrap();

        assert_eq!(config.id, "hid:1e71:170e:usb-0000:0d:00.0-2");
        assert_eq!(config.colors.len(), TOTAL_LEDS);

        let elsewhere = OpenRgbController {
            location: "HID: /dev/hidraw9".into(),
            ..controller
        };
        assert!(import_with(&elsewhere, &nodes).is_none());
    }
}
