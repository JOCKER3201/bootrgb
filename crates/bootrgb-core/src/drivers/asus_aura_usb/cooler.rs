//! ASUS ROG Strix LC (120/240/360) and ROG Ryuo / Ryujin AIO coolers
//! (OpenRGB `AsusROGStrixLCController`, `AsusAuraRyuoAIOController` and
//! their RGB controllers). The Strix LC III uses the mainboard protocol
//! (see `mainboard`).
//!
//! One zone "<name> Zone 0": 4 LEDs on the Strix LC, 5 on the Ryujin, 12
//! on the Ryuo. Reports are 65 bytes with report id 0xEC.
//!
//! Detection sends nothing. OpenRGB's controllers derive from
//! `AuraUSBController` and therefore send its firmware version and
//! configuration table requests, whose answers they do not use; bootrgb
//! leaves them out.
//!
//! Colours: on the first write the Direct effect is selected, as OpenRGB's
//! `SetMode(0xFF, speed 0, direction 0, colour 0)` does:
//! Strix LC `[0xEC, 0x3B, 0x00, 0xFF, 0, 0, 0, 0, 0]`, Ryuo/Ryujin `[0xEC,
//! 0x3B, 0x00, 0x22, 0xFF, 0, 0, 0, 0, 0]`. Then one report per update:
//! Strix LC `[0xEC, 0x40, 0x00, 0xFF, n, R, G, B ..., 0x77, 0x10, 0xF3]`,
//! Ryuo/Ryujin `[0xEC, 0x40, 0x80, 0x00, n, R, G, B ...]`.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::openrgb::OpenRgbController;

use super::{detect_nodes, device_info, import_hid, open, pu, write, Entry, Transport};

const NAME: &str = "asus_aura_usb_cooler";
const PACKET_LEN: usize = 65;
const MODE_DIRECT: u8 = 0xFF;

const PID_STRIX_LC: u16 = 0x879E;

pub(super) const ENTRIES: [Entry; 3] = [
    pu("ASUS ROG Strix LC", PID_STRIX_LC, 0x00FF, 1),
    pu("ASUS ROG Ryuo AIO", 0x1887, 0xFF72, 0x00A1),
    pu("ASUS ROG Ryujin AIO", 0x18AE, 0xFF72, 0x00A1),
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Model {
    StrixLc,
    Ryuo { leds: u8 },
}

impl Model {
    fn for_entry(entry: &Entry) -> Model {
        if entry.pid == PID_STRIX_LC {
            Model::StrixLc
        } else if entry.name.contains("Ryujin") {
            Model::Ryuo { leds: 5 }
        } else {
            Model::Ryuo { leds: 12 }
        }
    }

    fn leds(self) -> usize {
        match self {
            Model::StrixLc => 4,
            Model::Ryuo { leds } => usize::from(leds),
        }
    }

    /// `SetMode(MODE_DIRECT, 0, 0, 0)` / `SendUpdate`.
    fn direct_mode_packet(self) -> [u8; PACKET_LEN] {
        let mut packet = [0u8; PACKET_LEN];
        packet[0] = 0xEC;
        packet[1] = 0x3B;
        packet[2] = 0x00;

        match self {
            Model::StrixLc => packet[3] = MODE_DIRECT,
            Model::Ryuo { .. } => {
                packet[3] = 0x22;
                packet[4] = MODE_DIRECT;
            }
        }

        packet
    }

    /// `SetLedsDirect`.
    fn direct_packet(self, colors: &[Rgb]) -> [u8; PACKET_LEN] {
        let mut packet = [0u8; PACKET_LEN];
        let count = colors.len();
        packet[0] = 0xEC;
        packet[1] = 0x40;

        match self {
            Model::StrixLc => {
                packet[2] = 0x00;
                packet[3] = 0xFF;
            }
            Model::Ryuo { .. } => {
                packet[2] = 0x80;
                packet[3] = 0x00;
            }
        }

        packet[4] = count as u8;

        for (index, color) in colors.iter().enumerate() {
            packet[5 + index * 3] = color.r;
            packet[6 + index * 3] = color.g;
            packet[7 + index * 3] = color.b;
        }

        if self == Model::StrixLc {
            let trailer = 5 + count * 3;
            packet[trailer..trailer + 3].copy_from_slice(&[0x77, 0x10, 0xF3]);
        }

        packet
    }
}

struct Cooler<T: Transport> {
    info: DeviceInfo,
    io: T,
    model: Model,
    initialized: bool,
}

impl<T: Transport> Device for Cooler<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let leds = self.model.leds();

        if colors.len() < leds {
            return Err(Error::protocol(format!(
                "{}: too few colours",
                self.info.name
            )));
        }

        if !self.initialized {
            let packet = self.model.direct_mode_packet();
            write(&mut self.io, &packet, "ASUS cooler: direct mode")?;
            self.initialized = true;
        }

        let packet = self.model.direct_packet(&colors[..leds]);
        write(&mut self.io, &packet, "ASUS cooler: direct")
    }
}

fn build<T: Transport>(io: T, node: &HidDeviceInfo, id: String, entry: &Entry) -> Cooler<T> {
    let model = Model::for_entry(entry);
    let zones = vec![ZoneInfo::fixed(
        format!("{} Zone 0", entry.name),
        model.leds(),
    )];

    Cooler {
        info: device_info(node, id, entry.name, DeviceKind::Cooler, NAME, zones),
        io,
        model,
        initialized: false,
    }
}

struct AsusAuraCooler;

impl Driver for AsusAuraCooler {
    fn name(&self) -> &'static str {
        NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_nodes(ctx, &ENTRIES, |ctx, node, entry, id| {
            let io = open(ctx, node)?;
            Some(Box::new(build(io, node, id, entry)) as Box<dyn Device>)
        })
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, &ENTRIES)
    }
}

pub(super) fn driver() -> Box<dyn Driver> {
    Box::new(AsusAuraCooler)
}

#[cfg(test)]
mod tests {
    use super::super::testing::{hid_info, Recorder};
    use super::*;

    #[test]
    fn models() {
        assert_eq!(Model::for_entry(&ENTRIES[0]).leds(), 4);
        assert_eq!(Model::for_entry(&ENTRIES[1]).leds(), 12);
        assert_eq!(Model::for_entry(&ENTRIES[2]).leds(), 5);
    }

    #[test]
    fn strix_lc_packets() {
        let io = Recorder::default();
        let node = hid_info(PID_STRIX_LC, None, &[(0x00FF, 1)]);
        let mut device = build(io.clone(), &node, "id".into(), &ENTRIES[0]);
        assert_eq!(device.info().zones[0].name, "ASUS ROG Strix LC Zone 0");

        let colors = [Rgb::new(1, 2, 3); 4];
        device.set_colors(&colors).unwrap();
        device.set_colors(&colors).unwrap();
        let writes = io.writes();
        assert_eq!(writes.len(), 3);
        assert_eq!(writes[0][..5], [0xEC, 0x3B, 0x00, 0xFF, 0x00]);
        assert_eq!(writes[1][..8], [0xEC, 0x40, 0x00, 0xFF, 4, 1, 2, 3]);
        assert_eq!(writes[1][17..20], [0x77, 0x10, 0xF3]);
    }

    #[test]
    fn ryuo_packets() {
        let model = Model::for_entry(&ENTRIES[1]);
        assert_eq!(
            model.direct_mode_packet()[..5],
            [0xEC, 0x3B, 0x00, 0x22, 0xFF]
        );

        let packet = model.direct_packet(&[Rgb::new(1, 2, 3); 12]);
        assert_eq!(packet[..8], [0xEC, 0x40, 0x80, 0x00, 12, 1, 2, 3]);
        assert_eq!(packet[38..41], [1, 2, 3]);
        assert_eq!(packet[41], 0);
    }
}
