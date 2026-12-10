//! ASUS ROG Throne headset stands (OpenRGB `AuraHeadsetStandController`,
//! `RGBController_AuraHeadsetStand`): Throne, Throne Qi, Throne Qi GUNDAM.
//!
//! Zones "Underglow" (17 LEDs) and "Logo" (1). Detection sends nothing
//! (OpenRGB's version query only fills in the version string). Colours
//! (OpenRGB Direct): two 65-byte reports `[0x00, 0xC0, 0x81, part, 0x00,
//! (0x00, R, G, B) x n]`, part 0 with LEDs 0-14 and part 1 with LEDs 15-17.
//! Never sent: `SaveMode` `[0x00, 0x50, 0x55]`.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::openrgb::OpenRgbController;

use super::{detect_nodes, device_info, i, import_hid, open, write, Entry, Transport};

const NAME: &str = "asus_aura_usb_headset_stand";
const LEDS: usize = 18;

pub(super) const ENTRIES: [Entry; 3] = [
    i("ASUS ROG Throne", 0x18D9, 0),
    i("ASUS ROG Throne QI", 0x18C5, 0),
    i("ASUS ROG Throne QI GUNDAM", 0x1994, 0),
];

/// OpenRGB `UpdateLeds`.
fn leds_packets(colors: &[Rgb]) -> [[u8; 65]; 2] {
    let mut packets = [[0u8; 65]; 2];

    for (part, (packet, range)) in packets.iter_mut().zip([0..15, 15..18]).enumerate() {
        packet[0] = 0x00;
        packet[1] = 0xC0;
        packet[2] = 0x81;
        packet[3] = part as u8;
        packet[4] = 0x00;

        for (index, color) in colors[range].iter().enumerate() {
            packet[5 + index * 4] = 0x00;
            packet[6 + index * 4] = color.r;
            packet[7 + index * 4] = color.g;
            packet[8 + index * 4] = color.b;
        }
    }

    packets
}

struct HeadsetStand<T: Transport> {
    info: DeviceInfo,
    io: T,
}

impl<T: Transport> Device for HeadsetStand<T> {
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

        for packet in leds_packets(colors) {
            write(&mut self.io, &packet, "ASUS headset stand: direct")?;
        }

        Ok(())
    }
}

fn build<T: Transport>(io: T, node: &HidDeviceInfo, id: String, name: &str) -> HeadsetStand<T> {
    let zones = vec![ZoneInfo::fixed("Underglow", 17), ZoneInfo::fixed("Logo", 1)];

    HeadsetStand {
        info: device_info(node, id, name, DeviceKind::Headset, NAME, zones),
        io,
    }
}

struct AsusAuraHeadsetStand;

impl Driver for AsusAuraHeadsetStand {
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
    Box::new(AsusAuraHeadsetStand)
}

#[cfg(test)]
mod tests {
    use super::super::testing::{hid_info, Recorder};
    use super::*;

    #[test]
    fn two_reports() {
        let io = Recorder::default();
        let node = hid_info(0x18D9, Some(0), &[]);
        let mut device = build(io.clone(), &node, "id".into(), "ASUS ROG Throne");
        assert_eq!(device.info().led_count(), 18);

        let colors: Vec<Rgb> = (0..18).map(|i| Rgb::new(i, 1, 2)).collect();
        device.set_colors(&colors).unwrap();
        let writes = io.writes();
        assert_eq!(writes.len(), 2);
        assert_eq!(writes[0][..9], [0x00, 0xC0, 0x81, 0, 0, 0, 0, 1, 2]);
        assert_eq!(writes[1][..9], [0x00, 0xC0, 0x81, 1, 0, 0, 15, 1, 2]);
        assert_eq!(writes[1][13..17], [0, 17, 1, 2]);
        assert_eq!(writes[1][17], 0);
    }
}
