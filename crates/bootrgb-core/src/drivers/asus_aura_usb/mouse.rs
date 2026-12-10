//! ASUS ROG / TUF mice (OpenRGB `AuraMouseController`,
//! `RGBController_AuraMouse`, `AsusAuraMouseDevices.h`): Gladius II/III,
//! Chakram, Spatha X (and its dock), Pugio, Strix Impact, Keris, TUF M3/M5.
//!
//! Reports are 65 bytes without report id. Every zone (logo, scroll wheel,
//! underglow, dock) is one LED, as in OpenRGB.
//!
//! Detection sends nothing (OpenRGB's version query only fills in the
//! version string).
//!
//! Colours:
//! - mice with a native direct mode (`direct` in the device table): the
//!   zone colours are spread over the physical LEDs with OpenRGB's LED map
//!   and sent as `[0x00, 0x51, 0x29, n, 0x00, offset, R, G, B, ...]`, five
//!   LEDs per report;
//! - all others use OpenRGB's "Direct" (which is the Static effect, mode
//!   value = position of Static in the model's mode list): per zone
//!   `[0x00, 0x51, 0x28, zone, 0x00, mode, brightness, R, G, B, 0, 0, 0]`
//!   (the Gladius II Origin PNK LTD has its own layout) at full brightness,
//!   with OpenRGB's input drain before and 10 ms read after each report.
//!   The Spatha X dock has no Direct in OpenRGB; its Static effect is used.
//!
//! Never sent: `SaveMode` `[0x00, 0x50, 0x03]`.

use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::openrgb::OpenRgbController;

use super::mouse_devices::{LedMap, MouseType, LED_MAPS, MOUSE_TYPES};
use super::{detect_nodes, device_info, drain, import_hid, ip, open, write, Entry, Transport};

const NAME: &str = "asus_aura_usb_mouse";

const PACKET_LEN: usize = 65;
const LEDS_PER_DIRECT_PACKET: usize = 5;
const READ_TIMEOUT: Duration = Duration::from_millis(10);

const MODE_STATIC: u8 = 0;
const PID_GLADIUS_II_ORIGIN_PNK_LTD: u16 = 0x18CD;
/// OpenRGB `AURA_ROG_SPATHA_X_DOCK_FAKE_PID`.
const PID_SPATHA_X_DOCK_FAKE: u16 = 0xFFFF;
const SPATHA_X_DOCK: &str = "Asus ROG Spatha X Dock";

const ZONE_NAMES: [&str; 5] = ["Logo", "Scroll Wheel", "Underglow", "All", "Dock"];

pub(super) const ENTRIES: [Entry; 42] = [
    ip("ASUS ROG Gladius II Core", 0x18DD, 0, 0xFF01),
    ip("ASUS ROG Gladius II", 0x1845, 2, 0xFF01),
    ip("ASUS ROG Gladius II Origin", 0x1877, 2, 0xFF01),
    ip("ASUS ROG Gladius II Origin PNK LTD", 0x18CD, 2, 0xFF01),
    ip("ASUS ROG Gladius II Origin COD", 0x18B1, 2, 0xFF01),
    ip("ASUS ROG Gladius II Wireless", 0x189E, 1, 0xFF13),
    ip("ASUS ROG Gladius II Wireless", 0x18A0, 2, 0xFF01),
    ip("ASUS ROG Gladius III", 0x197B, 0, 0xFF01),
    ip("ASUS ROG Gladius III Core", 0x1C8D, 0, 0xFF01),
    ip("ASUS ROG Gladius III Wireless USB", 0x197D, 0, 0xFF01),
    ip("ASUS ROG Gladius III Wireless 2.4Ghz", 0x197F, 0, 0xFF01),
    ip("ASUS ROG Gladius III Wireless Bluetooth", 0x1981, 0, 0xFF01),
    ip(
        "ASUS ROG Gladius III Wireless AimPoint USB",
        0x1A70,
        0,
        0xFF01,
    ),
    ip(
        "ASUS ROG Gladius III Wireless AimPoint 2.4Ghz",
        0x1A72,
        0,
        0xFF01,
    ),
    ip("ASUS ROG Chakram (Wireless)", 0x18E5, 0, 0xFF01),
    ip("Asus ROG Chakram (Wired)", 0x18E3, 0, 0xFF01),
    ip("Asus ROG Chakram Core", 0x1958, 0, 0xFF01),
    ip("Asus ROG Chakram X USB", 0x1A18, 0, 0xFF01),
    ip("Asus ROG Chakram X 2.4GHz", 0x1A1A, 0, 0xFF01),
    ip("Asus ROG Spatha X USB", 0x1977, 0, 0xFF01),
    ip("Asus ROG Spatha X 2.4GHz", 0x1979, 0, 0xFF01),
    ip(SPATHA_X_DOCK, 0x1979, 0, 0xFF01),
    ip("ASUS ROG Pugio", 0x1846, 2, 0xFF01),
    ip("ASUS ROG Pugio II (Wired)", 0x1906, 0, 0xFF01),
    ip("ASUS ROG Pugio II (Wireless)", 0x1908, 0, 0xFF01),
    ip("ASUS ROG Strix Impact", 0x1847, 2, 0xFF01),
    ip("ASUS ROG Strix Impact II", 0x18E1, 0, 0xFF01),
    ip("ASUS ROG Strix Impact II Gundam", 0x189E, 0, 0xFF01),
    ip("ASUS ROG Strix Impact II Electro Punk", 0x1956, 0, 0xFF01),
    ip(
        "ASUS ROG Strix Impact II Moonlight White",
        0x19D2,
        0,
        0xFF01,
    ),
    ip("ASUS ROG Strix Impact II Wireless USB", 0x1947, 0, 0xFF01),
    ip(
        "ASUS ROG Strix Impact II Wireless 2.4 Ghz",
        0x1949,
        0,
        0xFF01,
    ),
    ip("ASUS ROG Strix Impact III", 0x1A88, 0, 0xFF01),
    ip("ASUS ROG Keris", 0x195C, 0, 0xFF01),
    ip("ASUS ROG Keris Wireless USB", 0x195E, 0, 0xFF01),
    ip("ASUS ROG Keris Wireless 2.4Ghz", 0x1960, 0, 0xFF01),
    ip("ASUS ROG Keris Wireless Bluetooth", 0x1962, 0, 0xFF01),
    ip("ASUS ROG Keris Wireless AimPoint USB", 0x1A66, 0, 0xFF01),
    ip("ASUS ROG Keris Wireless AimPoint 2.4Ghz", 0x1A68, 0, 0xFF01),
    ip("ASUS TUF Gaming M3", 0x1910, 1, 0xFF01),
    ip("ASUS TUF Gaming M3 Gen II", 0x1A9B, 2, 0xFF01),
    ip("ASUS TUF Gaming M5", 0x1898, 2, 0xFF01),
];

/// The table key OpenRGB uses for a registration.
fn table_pid(entry: &Entry) -> u16 {
    if entry.name == SPATHA_X_DOCK {
        PID_SPATHA_X_DOCK_FAKE
    } else {
        entry.pid
    }
}

fn mouse_type(pid: u16) -> Option<&'static MouseType> {
    MOUSE_TYPES.iter().find(|mouse| mouse.pid == pid)
}

fn led_map(pid: u16) -> Option<&'static LedMap> {
    LED_MAPS.iter().find(|map| map.pid == pid)
}

/// OpenRGB `SendDirect`.
fn direct_packets(map: &LedMap, zone_colors: &[Rgb]) -> Vec<[u8; PACKET_LEN]> {
    let amount = usize::from(map.led_amount);
    let mut colors = vec![Rgb::BLACK; amount];

    for (zone, color) in zone_colors.iter().enumerate() {
        let leds = map
            .zones
            .iter()
            .find(|&&(id, _)| usize::from(id) == zone)
            .map(|&(_, leds)| leds)
            .unwrap_or(&[]);

        for &led in leds {
            if let Some(slot) = colors.get_mut(usize::from(led)) {
                *slot = *color;
            }
        }
    }

    colors
        .chunks(LEDS_PER_DIRECT_PACKET)
        .enumerate()
        .map(|(index, chunk)| {
            let mut packet = [0u8; PACKET_LEN];
            packet[1] = 0x51;
            packet[2] = 0x29;
            packet[3] = chunk.len() as u8;
            packet[4] = 0x00;
            packet[5] = (index * LEDS_PER_DIRECT_PACKET) as u8;

            for (led, color) in chunk.iter().enumerate() {
                packet[6 + led * 3] = color.r;
                packet[7 + led * 3] = color.g;
                packet[8 + led * 3] = color.b;
            }

            packet
        })
        .collect()
}

/// OpenRGB `SendUpdate` with direction 0, no random colour and speed 0.
fn update_packet(pid: u16, zone: u8, mode: u8, color: Rgb, brightness: u8) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[1] = 0x51;
    packet[2] = 0x28;
    packet[3] = zone;
    packet[4] = 0x00;
    packet[5] = mode;
    packet[6] = brightness;

    if pid == PID_GLADIUS_II_ORIGIN_PNK_LTD {
        packet[7] = 0x00;
        packet[8] = color.r;
        packet[9] = color.g;
        packet[10] = color.b;
    } else {
        packet[7] = color.r;
        packet[8] = color.g;
        packet[9] = color.b;
    }

    packet
}

enum Method {
    Direct(&'static LedMap),
    Static { mode: u8, brightness: u8 },
}

struct AuraMouse<T: Transport> {
    info: DeviceInfo,
    io: T,
    pid: u16,
    zones: Vec<u8>,
    method: Method,
}

impl<T: Transport> Device for AuraMouse<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() < self.zones.len() {
            return Err(Error::protocol(format!(
                "{}: too few colours",
                self.info.name
            )));
        }

        match self.method {
            Method::Direct(map) => {
                for packet in direct_packets(map, &colors[..self.zones.len()]) {
                    write(&mut self.io, &packet, "ASUS mouse: direct")?;
                }
            }
            Method::Static { mode, brightness } => {
                for (&zone, &color) in self.zones.iter().zip(colors) {
                    drain(&mut self.io);
                    let packet = update_packet(self.pid, zone, mode, color, brightness);
                    write(&mut self.io, &packet, "ASUS mouse: static")?;
                    let mut answer = [0u8; PACKET_LEN];
                    let _ = self.io.read_timeout(&mut answer, READ_TIMEOUT);
                }
            }
        }

        Ok(())
    }
}

fn build<T: Transport>(
    io: T,
    node: &HidDeviceInfo,
    id: String,
    entry: &Entry,
) -> Result<AuraMouse<T>, String> {
    let pid = table_pid(entry);
    let mouse = mouse_type(pid).ok_or_else(|| format!("no table entry for {pid:04x}"))?;

    let method = if mouse.direct {
        Method::Direct(led_map(pid).ok_or_else(|| format!("no LED map for {pid:04x}"))?)
    } else {
        let mode = mouse
            .modes
            .iter()
            .position(|&mode| mode == MODE_STATIC)
            .ok_or_else(|| format!("{pid:04x} has no static mode"))?;
        Method::Static {
            mode: mode as u8,
            brightness: mouse.brightness_max,
        }
    };

    let zones = mouse
        .zones
        .iter()
        .map(|&zone| ZoneInfo::fixed(ZONE_NAMES[usize::from(zone)], 1))
        .collect();

    Ok(AuraMouse {
        info: device_info(node, id, entry.name, DeviceKind::Mouse, NAME, zones),
        io,
        pid: entry.pid,
        zones: mouse.zones.to_vec(),
        method,
    })
}

struct AsusAuraMouse;

impl Driver for AsusAuraMouse {
    fn name(&self) -> &'static str {
        NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_nodes(ctx, &ENTRIES, |ctx, node, entry, id| {
            let io = open(ctx, node)?;

            match build(io, node, id, entry) {
                Ok(device) => Some(Box::new(device) as Box<dyn Device>),
                Err(message) => {
                    ctx.log(format!("{}: {message}", node.path.display()));
                    None
                }
            }
        })
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, &ENTRIES)
    }
}

pub(super) fn driver() -> Box<dyn Driver> {
    Box::new(AsusAuraMouse)
}

#[cfg(test)]
mod tests {
    use super::super::testing::{hid_info, Recorder};
    use super::*;

    #[test]
    fn every_registration_has_a_table_entry() {
        for entry in &ENTRIES {
            let pid = table_pid(entry);
            let mouse = mouse_type(pid).unwrap_or_else(|| panic!("{}", entry.name));
            assert!(!mouse.zones.is_empty());
            assert!(mouse
                .zones
                .iter()
                .all(|&zone| usize::from(zone) < ZONE_NAMES.len()));

            if mouse.direct {
                let map = led_map(pid).unwrap();
                assert!(map
                    .zones
                    .iter()
                    .all(|(_, leds)| leds.iter().all(|&led| led < map.led_amount)));
            } else {
                assert!(mouse.modes.contains(&MODE_STATIC));
            }
        }
    }

    #[test]
    fn direct_maps_zones_to_leds() {
        let map = led_map(0x1A18).unwrap();
        let colors = [Rgb::new(1, 1, 1), Rgb::new(2, 2, 2), Rgb::new(3, 3, 3)];
        let packets = direct_packets(map, &colors);

        assert_eq!(packets.len(), 2);
        assert_eq!(packets[0][..9], [0x00, 0x51, 0x29, 5, 0x00, 0, 3, 3, 3]);
        assert_eq!(packets[1][..6], [0x00, 0x51, 0x29, 4, 0x00, 5]);
        // LED 7 is the logo, LED 8 the scroll wheel.
        assert_eq!(packets[1][12..18], [1, 1, 1, 2, 2, 2]);
    }

    #[test]
    fn static_fallback_per_zone() {
        let io = Recorder::default();
        let node = hid_info(0x1877, Some(2), &[(0xFF01, 1)]);
        let mut device = build(io.clone(), &node, "id".into(), &ENTRIES[2]).unwrap();

        assert_eq!(device.info().zones.len(), 3);
        device.set_colors(&[Rgb::new(9, 8, 7); 3]).unwrap();
        let writes = io.writes();
        assert_eq!(writes.len(), 3);
        assert_eq!(writes[2][..10], [0x00, 0x51, 0x28, 2, 0x00, 0, 4, 9, 8, 7]);

        let pnk = update_packet(PID_GLADIUS_II_ORIGIN_PNK_LTD, 1, 0, Rgb::new(9, 8, 7), 4);
        assert_eq!(pnk[5..11], [0, 4, 0, 9, 8, 7]);
    }

    #[test]
    fn spatha_x_receiver_gives_mouse_and_dock() {
        let node = hid_info(0x1979, Some(0), &[(0xFF01, 1)]);
        let matched: Vec<&Entry> = ENTRIES
            .iter()
            .filter(|entry| entry.matches(&node))
            .collect();
        assert_eq!(matched.len(), 2);

        let dock = build(Recorder::default(), &node, "id#2".into(), matched[1]).unwrap();
        assert_eq!(dock.info().zones, vec![ZoneInfo::fixed("Dock", 1)]);
        assert!(matches!(
            dock.method,
            Method::Static {
                mode: 0,
                brightness: 100
            }
        ));
    }
}
