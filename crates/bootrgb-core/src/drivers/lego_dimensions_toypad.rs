//! LEGO Dimensions Toypad base (Logic3, USB), three lit pads.
//!
//! Ported from OpenRGB's `LegoDimensionsToypadBaseController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! activation frame, the direct colour frame and the pad layout.
//!
//! Matching (OpenRGB `REGISTER_HID_DETECTOR`): vendor id 0x0E6F (Logic3),
//! product id 0x0241, any interface and usage. Detection only opens the
//! hidraw node; one device is made per physical base even if the base
//! exposes several nodes.
//!
//! The base must be activated before it lights up: OpenRGB writes the
//! activation frame (command 0xB0 with the "(c) LEGO 2014" key) when it
//! creates the controller. Here it is written with the first colour write
//! instead, so detection stays read-only.
//!
//! [`Device::set_colors`] sends one 32-byte frame per pad in OpenRGB's
//! Direct mode: report id 0, 0x55, length 6, command 0xC0, 0x02, pad
//! number (1 centre, 2 left, 3 right), R, G, B and the 8-bit sum of
//! bytes 1 to 8 as checksum. The flash (0xC3) and fade (0xC2) effects of
//! OpenRGB are not used. Nothing is stored in the base.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x0E6F;
const PRODUCT_ID: u16 = 0x0241;

const NAME: &str = "Lego Dimensions Toypad Base";
const PADS: [&str; 3] = ["Center", "Left", "Right"];

const PACKET_LENGTH: usize = 32;
const REPORT_ID: u8 = 0x55;

const ACTIVATE_COMMAND: u8 = 0xB0;
const DIRECT_COMMAND: u8 = 0xC0;

/// "(c) LEGO 2014", the key the base wants for activation.
const ACTIVATION_KEY: &[u8; 13] = b"(c) LEGO 2014";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(LegoDimensionsToypad)]
}

/// OpenRGB `Activate`.
fn activate_packet() -> [u8; PACKET_LENGTH] {
    let mut packet = [0u8; PACKET_LENGTH];
    packet[1] = REPORT_ID;
    packet[2] = 0x0F; // command length
    packet[3] = ACTIVATE_COMMAND;
    packet[4] = 0x01;
    packet[5..5 + ACTIVATION_KEY.len()].copy_from_slice(ACTIVATION_KEY);
    packet[18] = checksum(&packet[1..18]);
    packet
}

/// OpenRGB `SetDirect`: `pad` is 1 (centre), 2 (left) or 3 (right).
fn direct_packet(pad: u8, color: Rgb) -> [u8; PACKET_LENGTH] {
    let mut packet = [0u8; PACKET_LENGTH];
    packet[1] = REPORT_ID;
    packet[2] = 0x06; // command length
    packet[3] = DIRECT_COMMAND;
    packet[4] = 0x02; // constant value
    packet[5] = pad;
    packet[6] = color.r;
    packet[7] = color.g;
    packet[8] = color.b;
    packet[9] = checksum(&packet[1..9]);
    packet
}

fn checksum(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0, |sum, byte| sum.wrapping_add(*byte))
}

/// Where packets go, so the protocol can be tested without hardware.
trait Sink {
    fn write(&mut self, packet: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn write(&mut self, packet: &[u8]) -> io::Result<()> {
        HidDevice::write(self, packet).map(|_| ())
    }
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID)
}

struct LegoDimensionsToypad;

impl Driver for LegoDimensionsToypad {
    fn name(&self) -> &'static str {
        "lego_dimensions_toypad"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_candidate(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids: Vec<String> = Vec::new();

        for node in nodes {
            let id = node.stable_id();

            // One base, several nodes
            if ids.contains(&id) || !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            let handle = match node.open() {
                Ok(handle) => handle,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", node.path.display()));
                    continue;
                }
            };

            ids.push(id.clone());
            devices.push(Box::new(Toypad {
                info: DeviceInfo {
                    id,
                    name: NAME.to_string(),
                    vendor: "Logic3".to_string(),
                    kind: DeviceKind::LedStrip,
                    location: node.location(),
                    driver: self.name().to_string(),
                    zones: PADS.iter().map(|pad| ZoneInfo::fixed(*pad, 1)).collect(),
                },
                sink: handle,
                active: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB controller to the id of the node its location names.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != NAME || controller.vendor != "Logic3" {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

struct Toypad<S: Sink> {
    info: DeviceInfo,
    sink: S,
    /// The activation frame has been sent.
    active: bool,
}

impl<S: Sink + Send> Device for Toypad<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != PADS.len() {
            return Err(Error::protocol(format!(
                "{NAME} takes {} colours, got {}",
                PADS.len(),
                colors.len()
            )));
        }

        let context = |err| Error::io(format!("{NAME}: cannot write a packet"), err);

        if !self.active {
            self.sink.write(&activate_packet()).map_err(context)?;
            self.active = true;
        }

        for (index, color) in colors.iter().enumerate() {
            self.sink
                .write(&direct_packet(index as u8 + 1, *color))
                .map_err(context)?;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Recorder(Vec<Vec<u8>>);

    impl Sink for Recorder {
        fn write(&mut self, packet: &[u8]) -> io::Result<()> {
            self.0.push(packet.to_vec());
            Ok(())
        }
    }

    fn toypad() -> Toypad<Recorder> {
        Toypad {
            info: DeviceInfo {
                id: "hid:0e6f:0241:x".into(),
                name: NAME.into(),
                vendor: "Logic3".into(),
                kind: DeviceKind::LedStrip,
                location: String::new(),
                driver: "lego_dimensions_toypad".into(),
                zones: PADS.iter().map(|pad| ZoneInfo::fixed(*pad, 1)).collect(),
            },
            sink: Recorder::default(),
            active: false,
        }
    }

    #[test]
    fn activation_frame_is_openrgbs() {
        let packet = activate_packet();

        assert_eq!(packet.len(), 32);
        assert_eq!(
            &packet[..19],
            [
                0x00, 0x55, 0x0F, 0xB0, 0x01, 0x28, 0x63, 0x29, 0x20, 0x4C, 0x45, 0x47, 0x4F, 0x20,
                0x32, 0x30, 0x31, 0x34, 0xF7
            ]
        );
        assert!(packet[19..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn direct_frame_layout_and_checksum() {
        let packet = direct_packet(2, Rgb::new(0x10, 0x20, 0x30));

        assert_eq!(
            &packet[..10],
            [0x00, 0x55, 0x06, 0xC0, 0x02, 0x02, 0x10, 0x20, 0x30, 0x7F]
        );
        assert!(packet[10..].iter().all(|&byte| byte == 0));

        // The checksum wraps
        let packet = direct_packet(3, Rgb::WHITE);
        assert_eq!(packet[9], 0x1D);
    }

    #[test]
    fn activates_once_then_sets_three_pads() {
        let mut toypad = toypad();
        toypad
            .set_colors(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)])
            .unwrap();
        toypad.set_colors(&[Rgb::BLACK; 3]).unwrap();

        let writes = &toypad.sink.0;
        assert_eq!(writes.len(), 1 + 3 + 3);
        assert_eq!(writes[0][3], ACTIVATE_COMMAND);
        assert_eq!(writes[1][5], 1);
        assert_eq!(&writes[1][6..9], [1, 2, 3]);
        assert_eq!(writes[2][5], 2);
        assert_eq!(&writes[3][5..9], [3, 7, 8, 9]);
        assert_eq!(writes[4][3], DIRECT_COMMAND);
        assert!(writes.iter().all(|packet| packet.len() == 32));
    }

    #[test]
    fn rejects_a_wrong_colour_count() {
        let mut toypad = toypad();
        assert!(toypad.set_colors(&[Rgb::WHITE; 2]).is_err());
        assert!(toypad.sink.0.is_empty());
    }

    fn node(path: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: path.into(),
            sysfs_path: Default::default(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: Some(0),
            serial: "ABCD1234".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: Vec::new(),
        }
    }

    #[test]
    fn imports_by_hid_path() {
        let nodes = vec![node("/dev/hidraw5")];
        let controller = OpenRgbController {
            name: NAME.into(),
            vendor: "Logic3".into(),
            location: "HID: /dev/hidraw5".into(),
            colors: vec![Rgb::new(1, 1, 1); 3],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &nodes).expect("import");

        assert_eq!(config.id, "hid:0e6f:0241:ABCD1234");
        assert!(import_with(&controller, &[]).is_none());
    }
}
