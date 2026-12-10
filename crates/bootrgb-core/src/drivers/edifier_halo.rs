//! Edifier Halo PixelBar speaker (USB, vendor id 0x2D99, product id 0xA106):
//! the ambient light bar and the pixel display colour.
//!
//! Ported from OpenRGB 1.1 `Controllers/EdifierHaloController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `EdifierHaloController` (packet framing) and the two RGB controllers
//! `RGBController_EdifierHaloPixelbarAmbient` and
//! `RGBController_EdifierHaloPixelbarScreen`.
//!
//! Matching is OpenRGB's `REGISTER_HID_DETECTOR_IPU("Edifier Halo Pixelbar",
//! ..., 0x2D99, 0xA106, 4, 0xFF14, 0x01)`: USB interface 4, usage page
//! 0xFF14, usage 1.
//!
//! The one hidraw node yields two devices, like OpenRGB's two controllers:
//!
//! - `Edifier Halo Pixelbar - Light Effects` (id `hid:...`), one LED: the
//!   ambient light in its Static effect at full brightness.
//! - `Edifier Halo Pixelbar - Pixel Display` (id `hid:...#screen`), one LED:
//!   the colour of the pixel display (OpenRGB's `SetPixelScreenColor`).
//!
//! Every packet is 64 bytes: `2e aa ec <command> <len hi> <len lo>
//! <payload...> <checksum>`; the checksum is the sum of bytes 1.. up to the
//! end of the payload, modulo 256. The first byte doubles as the HID report
//! id. Colour bytes are plain RGB.
//!
//! Detection only opens the node; it sends nothing. OpenRGB ignores the
//! first colour and mode update after start-up so the device keeps its own
//! state; bootrgb exists to apply colours, so every `set_colors` sends.
//!
//! Not avoidable: the speaker stores the ambient setting itself (OpenRGB
//! marks these controllers "automatic save"); the protocol has no separate
//! volatile mode.
//!
//! Differences from OpenRGB: only the Static ambient effect and the plain
//! pixel colour are used (the effect modes, the clock styles and the scene
//! presets are not exposed), and the ambient speed is the clamped minimum
//! (1), which OpenRGB also sends for the Static mode.

use std::io;
use std::path::Path;
use std::sync::{Arc, Mutex, MutexGuard};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const EDIFIER_VID: u16 = 0x2D99;
const PIXELBAR_PID: u16 = 0xA106;
const PIXELBAR_INTERFACE: u8 = 4;
const PIXELBAR_USAGE_PAGE: u16 = 0xFF14;
const PIXELBAR_USAGE: u16 = 0x01;

const DRIVER_NAME: &str = "edifier_halo";
const VENDOR: &str = "Edifier";
const AMBIENT_NAME: &str = "Edifier Halo Pixelbar - Light Effects";
const SCREEN_NAME: &str = "Edifier Halo Pixelbar - Pixel Display";
const SCREEN_ID_SUFFIX: &str = "#screen";

const PACKET_LEN: usize = 64;
const COMMAND_AMBIENT: u8 = 0x6B;
const COMMAND_SCREEN: u8 = 0xEF;

/// `EDIFIER_HALO_AMBIENT_MODE_STATIC`.
const AMBIENT_MODE_STATIC: u8 = 0x03;
/// Raw value of the highest brightness step (3).
const AMBIENT_BRIGHTNESS_HIGHEST: u8 = 0x3C;
/// OpenRGB clamps the (unused) speed of the Static mode to 1.
const AMBIENT_SPEED_SLOWEST: u8 = 1;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(EdifierHalo)]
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

/// A 64-byte packet around `payload` (at most 57 bytes).
fn build_packet(command: u8, payload: &[u8]) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    let size = payload.len().min(PACKET_LEN - 7);

    packet[0] = 0x2E;
    packet[1] = 0xAA;
    packet[2] = 0xEC;
    packet[3] = command;
    packet[4] = (size >> 8) as u8;
    packet[5] = size as u8;
    packet[6..6 + size].copy_from_slice(&payload[..size]);

    let sum = packet[1..6 + size]
        .iter()
        .fold(0u8, |sum, &byte| sum.wrapping_add(byte));
    packet[6 + size] = sum;
    packet
}

/// `SetAmbientLightPower`.
fn ambient_power_packet(enabled: bool) -> [u8; PACKET_LEN] {
    build_packet(
        COMMAND_AMBIENT,
        &[0x00, 0x00, 0x00, 0x00, u8::from(enabled), 0xFF, 0xFF],
    )
}

/// `SetAmbientLight` with the Static effect at the highest brightness.
fn ambient_static_packet(color: Rgb) -> [u8; PACKET_LEN] {
    build_packet(
        COMMAND_AMBIENT,
        &[
            0x13,
            AMBIENT_MODE_STATIC,
            color.r,
            color.g,
            color.b,
            AMBIENT_BRIGHTNESS_HIGHEST,
            AMBIENT_SPEED_SLOWEST,
        ],
    )
}

/// `SetPixelScreenColor`.
fn screen_color_packet(color: Rgb) -> [u8; PACKET_LEN] {
    build_packet(COMMAND_SCREEN, &[0x03, color.r, color.g, color.b])
}

fn is_pixelbar(info: &HidDeviceInfo) -> bool {
    info.matches(EDIFIER_VID, PIXELBAR_PID)
        && info.interface_number == Some(PIXELBAR_INTERFACE)
        && info.has_usage(PIXELBAR_USAGE_PAGE, PIXELBAR_USAGE)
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

fn make_info(id: String, name: &str, zone: &str, node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id,
        name: name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Other,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed(zone, 1)],
    }
}

type SharedOutput<T> = Arc<Mutex<T>>;

fn lock<T>(output: &Mutex<T>) -> MutexGuard<'_, T> {
    output
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn send_packet<T: Output>(output: &Mutex<T>, packet: &[u8; PACKET_LEN]) -> Result<(), Error> {
    let written = lock(output)
        .send(packet)
        .map_err(|err| Error::io("Edifier Halo write", err))?;

    if written == PACKET_LEN {
        Ok(())
    } else {
        Err(Error::protocol(format!(
            "short write to the Edifier Halo ({written}/{PACKET_LEN} bytes)"
        )))
    }
}

struct AmbientLight<T: Output> {
    info: DeviceInfo,
    output: SharedOutput<T>,
}

impl<T: Output> Device for AmbientLight<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);

        send_packet(&self.output, &ambient_power_packet(true))?;
        send_packet(&self.output, &ambient_static_packet(color))
    }
}

struct PixelDisplay<T: Output> {
    info: DeviceInfo,
    output: SharedOutput<T>,
}

impl<T: Output> Device for PixelDisplay<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::WHITE);

        send_packet(&self.output, &screen_color_packet(color))
    }
}

struct EdifierHalo;

impl Driver for EdifierHalo {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_pixelbar(info))
            .cloned()
            .collect();
        let refs: Vec<&HidDeviceInfo> = candidates.iter().collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, id) in assign_ids(&refs) {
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
            let output: SharedOutput<HidDevice> = Arc::new(Mutex::new(io));

            devices.push(Box::new(AmbientLight {
                info: make_info(id.clone(), AMBIENT_NAME, "Light Effects", node),
                output: Arc::clone(&output),
            }));
            devices.push(Box::new(PixelDisplay {
                info: make_info(
                    format!("{id}{SCREEN_ID_SUFFIX}"),
                    SCREEN_NAME,
                    "Screen Color",
                    node,
                ),
                output,
            }));
            ctx.log(format!("Edifier Halo PixelBar at {path}"));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    let screen = match controller.name.as_str() {
        AMBIENT_NAME => false,
        SCREEN_NAME => true,
        _ => return None,
    };
    let path = Path::new(controller.hid_path()?);
    let candidates: Vec<&HidDeviceInfo> = nodes.iter().filter(|node| is_pixelbar(node)).collect();
    let (_, id) = assign_ids(&candidates)
        .into_iter()
        .find(|(node, _)| node.path == path)?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    let id = if screen {
        format!("{id}{SCREEN_ID_SUFFIX}")
    } else {
        id
    };

    Some(DeviceConfig::new(id, controller.name.clone(), colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use std::path::PathBuf;

    #[derive(Default)]
    struct Recorder {
        sent: Vec<Vec<u8>>,
    }

    impl Output for Recorder {
        fn send(&mut self, packet: &[u8]) -> io::Result<usize> {
            self.sent.push(packet.to_vec());
            Ok(packet.len())
        }
    }

    fn node(path: &str, interface: Option<u8>, page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: EDIFIER_VID,
            product_id: PIXELBAR_PID,
            interface_number: interface,
            serial: "ABC123".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: vec![HidUsage { page, usage: 1 }],
        }
    }

    #[test]
    fn packet_framing_and_checksum() {
        let packet = screen_color_packet(Rgb::new(1, 2, 3));

        // 0xAA + 0xEC + 0xEF + 0x00 + 0x04 + 0x03 + 1 + 2 + 3 = 0x292
        assert_eq!(
            &packet[..11],
            &[0x2E, 0xAA, 0xEC, 0xEF, 0x00, 0x04, 0x03, 1, 2, 3, 0x92]
        );
        assert!(packet[11..].iter().all(|&b| b == 0));
    }

    /// Sum of bytes 1..end, modulo 256.
    fn checksum(packet: &[u8], end: usize) -> u8 {
        packet[1..end].iter().fold(0u8, |s, &b| s.wrapping_add(b))
    }

    #[test]
    fn ambient_packets() {
        let power = ambient_power_packet(true);
        assert_eq!(
            &power[..14],
            &[
                0x2E,
                0xAA,
                0xEC,
                0x6B,
                0x00,
                0x07,
                0x00,
                0x00,
                0x00,
                0x00,
                0x01,
                0xFF,
                0xFF,
                checksum(&power, 13)
            ]
        );
        assert_eq!(ambient_power_packet(false)[10], 0x00);

        let light = ambient_static_packet(Rgb::new(0x10, 0x20, 0x30));
        assert_eq!(
            &light[..14],
            &[
                0x2E,
                0xAA,
                0xEC,
                0x6B,
                0x00,
                0x07,
                0x13,
                0x03,
                0x10,
                0x20,
                0x30,
                0x3C,
                0x01,
                checksum(&light, 13)
            ]
        );
    }

    #[test]
    fn checksum_wraps() {
        let packet = build_packet(0xEF, &[0xFF; 10]);
        let expected = (0xAAu32 + 0xEC + 0xEF + 10 + 10 * 0xFF) as u8;
        assert_eq!(packet[16], expected);
    }

    #[test]
    fn detector_matches_interface_and_usage() {
        assert!(is_pixelbar(&node("/dev/hidraw3", Some(4), 0xFF14)));
        assert!(!is_pixelbar(&node("/dev/hidraw3", Some(3), 0xFF14)));
        assert!(!is_pixelbar(&node("/dev/hidraw3", Some(4), 0xFF00)));
        assert!(!is_pixelbar(&node("/dev/hidraw3", None, 0xFF14)));

        let mut other = node("/dev/hidraw3", Some(4), 0xFF14);
        other.product_id = 0xA107;
        assert!(!is_pixelbar(&other));
    }

    #[test]
    fn devices_write_expected_packets() {
        let output = Arc::new(Mutex::new(Recorder::default()));
        let info = node("/dev/hidraw3", Some(4), 0xFF14);
        let mut ambient = AmbientLight {
            info: make_info("a".into(), AMBIENT_NAME, "Light Effects", &info),
            output: Arc::clone(&output),
        };
        let mut screen = PixelDisplay {
            info: make_info("a#screen".into(), SCREEN_NAME, "Screen Color", &info),
            output: Arc::clone(&output),
        };

        ambient.set_colors(&[Rgb::new(9, 8, 7)]).unwrap();
        screen.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();

        let sent = &output.lock().unwrap().sent;
        assert_eq!(sent.len(), 3);
        assert_eq!(sent[0], ambient_power_packet(true).to_vec());
        assert_eq!(sent[1], ambient_static_packet(Rgb::new(9, 8, 7)).to_vec());
        assert_eq!(sent[2], screen_color_packet(Rgb::new(1, 2, 3)).to_vec());
        assert_eq!(
            ambient.info().zones,
            vec![ZoneInfo::fixed("Light Effects", 1)]
        );
        assert_eq!(screen.info().led_count(), 1);
    }

    #[test]
    fn short_writes_are_errors() {
        struct Short;

        impl Output for Short {
            fn send(&mut self, packet: &[u8]) -> io::Result<usize> {
                Ok(packet.len() - 1)
            }
        }

        let output = Mutex::new(Short);
        assert!(send_packet(&output, &screen_color_packet(Rgb::BLACK)).is_err());
    }

    #[test]
    fn ids_and_import() {
        let nodes = vec![
            node("/dev/hidraw3", Some(4), 0xFF14),
            node("/dev/hidraw4", Some(3), 0xFF14),
        ];
        let controller = OpenRgbController {
            name: SCREEN_NAME.to_string(),
            location: "HID: /dev/hidraw3".to_string(),
            colors: vec![Rgb::new(5, 6, 7)],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &nodes).unwrap();

        assert_eq!(config.id, "hid:2d99:a106:ABC123#screen");
        assert_eq!(config.colors, vec![Rgb::new(5, 6, 7)]);

        let ambient = OpenRgbController {
            name: AMBIENT_NAME.to_string(),
            ..controller.clone()
        };
        assert_eq!(
            import_with(&ambient, &nodes).unwrap().id,
            "hid:2d99:a106:ABC123"
        );

        let wrong_node = OpenRgbController {
            location: "HID: /dev/hidraw4".to_string(),
            ..controller.clone()
        };
        assert!(import_with(&wrong_node, &nodes).is_none());

        let other = OpenRgbController {
            name: "Something else".to_string(),
            ..controller
        };
        assert!(import_with(&other, &nodes).is_none());
    }
}
