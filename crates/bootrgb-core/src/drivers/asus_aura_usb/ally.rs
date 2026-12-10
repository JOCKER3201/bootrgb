//! ASUS ROG Ally and Ally X joystick rings (OpenRGB `ROGAllyController`,
//! `RGBController_AsusROGAlly`).
//!
//! Zones "Left Stick" and "Right Stick", 2 LEDs each. 64-byte feature
//! reports.
//!
//! Detection sends nothing. OpenRGB sends the initialisation `[0x5D,
//! 0xB9]` and `[0x5D, "ASUS Tech.Inc."]` while constructing the
//! controller; bootrgb sends them before the first colour write.
//!
//! Colours (OpenRGB Direct): the brightness `[0x5A, 0xBA, 0xC5, 0xC4, 3]`
//! (Direct's default and maximum) and `[0x5A, 0xD1, 0x08, 0x0C, R, G, B x
//! 4]`. Never sent: `SaveMode` `[0x5A, 0xB4]`.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::openrgb::OpenRgbController;

use super::{detect_nodes, device_info, import_hid, ipu, open, send_feature, Entry, Transport};

const NAME: &str = "asus_aura_usb_ally";
const PACKET_LEN: usize = 64;
const LEDS: usize = 4;
const DIRECT_BRIGHTNESS: u8 = 3;

pub(super) const ENTRIES: [Entry; 2] = [
    ipu("ASUS ROG Ally", 0x1ABE, 2, 0xFF31, 0x0076),
    ipu("ASUS ROG Ally X", 0x1B4C, 2, 0xFF31, 0x0076),
];

fn report(header: &[u8]) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[..header.len()].copy_from_slice(header);
    packet
}

/// OpenRGB `SendInitialization`.
fn init_reports() -> [[u8; PACKET_LEN]; 2] {
    let mut identify = vec![0x5D];
    identify.extend_from_slice(b"ASUS Tech.Inc.");
    [report(&[0x5D, 0xB9]), report(&identify)]
}

/// OpenRGB `UpdateLeds`.
fn leds_report(colors: &[Rgb]) -> [u8; PACKET_LEN] {
    let mut packet = report(&[0x5A, 0xD1, 0x08, 0x0C]);

    for (index, color) in colors.iter().take(LEDS).enumerate() {
        packet[4 + index * 3] = color.r;
        packet[5 + index * 3] = color.g;
        packet[6 + index * 3] = color.b;
    }

    packet
}

struct Ally<T: Transport> {
    info: DeviceInfo,
    io: T,
    initialized: bool,
}

impl<T: Transport> Device for Ally<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() < LEDS {
            return Err(Error::protocol(format!(
                "{}: too few colours",
                self.info.name
            )));
        }

        if !self.initialized {
            for packet in init_reports() {
                send_feature(&mut self.io, &packet, "ROG Ally: initialisation")?;
            }

            self.initialized = true;
        }

        let brightness = report(&[0x5A, 0xBA, 0xC5, 0xC4, DIRECT_BRIGHTNESS]);
        send_feature(&mut self.io, &brightness, "ROG Ally: brightness")?;
        send_feature(&mut self.io, &leds_report(colors), "ROG Ally: direct")
    }
}

fn build<T: Transport>(io: T, node: &HidDeviceInfo, id: String, name: &str) -> Ally<T> {
    let zones = vec![
        ZoneInfo::fixed("Left Stick", 2),
        ZoneInfo::fixed("Right Stick", 2),
    ];

    Ally {
        info: device_info(node, id, name, DeviceKind::Other, NAME, zones),
        io,
        initialized: false,
    }
}

struct AsusRogAlly;

impl Driver for AsusRogAlly {
    fn name(&self) -> &'static str {
        NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_nodes(ctx, &ENTRIES, |ctx, node, entry, id| {
            let io = open(ctx, node)?;
            Some(Box::new(build(io, node, id, entry.name)) as Box<dyn Device>)
        })
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, &ENTRIES)
    }
}

pub(super) fn driver() -> Box<dyn Driver> {
    Box::new(AsusRogAlly)
}

#[cfg(test)]
mod tests {
    use super::super::testing::{hid_info, Recorder};
    use super::*;

    #[test]
    fn initialises_once_then_streams() {
        let io = Recorder::default();
        let node = hid_info(0x1ABE, Some(2), &[(0xFF31, 0x76)]);
        let mut device = build(io.clone(), &node, "id".into(), "ASUS ROG Ally");

        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::WHITE, Rgb::BLACK];
        device.set_colors(&colors).unwrap();
        device.set_colors(&colors).unwrap();
        let features = io.features();

        assert_eq!(features.len(), 6);
        assert_eq!(features[0][..2], [0x5D, 0xB9]);
        assert_eq!(&features[1][1..15], b"ASUS Tech.Inc.");
        assert_eq!(features[2][..5], [0x5A, 0xBA, 0xC5, 0xC4, 3]);
        assert_eq!(
            features[3][..10],
            [0x5A, 0xD1, 0x08, 0x0C, 1, 2, 3, 4, 5, 6]
        );
        assert!(features
            .iter()
            .all(|packet| packet.len() == 64 && packet[1] != 0xB4));
    }
}
