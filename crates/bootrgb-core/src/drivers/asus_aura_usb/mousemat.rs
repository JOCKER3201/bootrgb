//! ASUS ROG Balteus and Balteus Qi mousemats (OpenRGB
//! `AuraMousematController`, `RGBController_AuraMousemat`).
//!
//! One "Mousemat" zone of 15 LEDs. Detection sends nothing (OpenRGB's
//! version query only fills in the version string). Colours (OpenRGB
//! Direct): one 65-byte report `[0xEE, 0xC0, 0x81, 0x00, 0x00, (0x00, R, G,
//! B) x 15]`. Never sent: `SaveMode` `[0xEE, 0x50, 0x03]`.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::openrgb::OpenRgbController;

use super::{detect_nodes, device_info, import_hid, open, pu, write, Entry, Transport};

const NAME: &str = "asus_aura_usb_mousemat";
const LEDS: usize = 15;

pub(super) const ENTRIES: [Entry; 2] = [
    pu("ASUS ROG Balteus", 0x1891, 0xFF06, 1),
    pu("ASUS ROG Balteus Qi", 0x1890, 0xFF06, 1),
];

/// OpenRGB `UpdateLeds`.
fn leds_packet(colors: &[Rgb]) -> [u8; 65] {
    let mut packet = [0u8; 65];
    packet[0] = 0xEE;
    packet[1] = 0xC0;
    packet[2] = 0x81;

    for (index, color) in colors.iter().take(LEDS).enumerate() {
        packet[5 + index * 4] = 0x00;
        packet[6 + index * 4] = color.r;
        packet[7 + index * 4] = color.g;
        packet[8 + index * 4] = color.b;
    }

    packet
}

struct Mousemat<T: Transport> {
    info: DeviceInfo,
    io: T,
}

impl<T: Transport> Device for Mousemat<T> {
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

        write(&mut self.io, &leds_packet(colors), "ASUS mousemat: direct")
    }
}

fn build<T: Transport>(io: T, node: &HidDeviceInfo, id: String, name: &str) -> Mousemat<T> {
    let zones = vec![ZoneInfo::fixed("Mousemat", LEDS)];

    Mousemat {
        info: device_info(node, id, name, DeviceKind::Other, NAME, zones),
        io,
    }
}

struct AsusAuraMousemat;

impl Driver for AsusAuraMousemat {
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
    Box::new(AsusAuraMousemat)
}

#[cfg(test)]
mod tests {
    use super::super::testing::{hid_info, Recorder};
    use super::*;

    #[test]
    fn one_report_with_fifteen_leds() {
        let io = Recorder::default();
        let node = hid_info(0x1891, None, &[(0xFF06, 1)]);
        let mut device = build(io.clone(), &node, "id".into(), "ASUS ROG Balteus");

        let colors: Vec<Rgb> = (0..15).map(|i| Rgb::new(i, 0, 0)).collect();
        device.set_colors(&colors).unwrap();
        let writes = io.writes();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0][..9], [0xEE, 0xC0, 0x81, 0, 0, 0, 0, 0, 0]);
        assert_eq!(writes[0][61..65], [0, 14, 0, 0]);
    }
}
