// SPDX-License-Identifier: GPL-2.0-or-later
//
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
//! Modes (OpenRGB `RGBController_AuraMouse`, built from the model's mode
//! list; the mode value is the position in that list): "Direct" (value
//! 254) on mice with a native direct mode, then Static (named "Direct" on
//! the others, except the Spatha X dock), Breathing, Spectrum Cycle,
//! Rainbow Wave, Reactive, Comet and Battery as the model has them.
//! `DeviceUpdateMode`: Direct (254) sends the colours as above; per-LED
//! modes send the per-zone report with the mode's value and brightness;
//! the others send one report `[0x00, 0x51, 0x28, zone, 0x00, mode,
//! brightness, R, G, B, direction, random, speed]` for zone All (3), the
//! dock (4) on the Spatha X dock or the logo (0) on the Strix Impact.
//!
//! OpenRGB marks every mode but its native Direct `MODE_FLAG_MANUAL_SAVE`;
//! that flag and its `SaveMode` `[0x00, 0x50, 0x03]` are never ported.

use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::mouse_devices::{LedMap, MouseType, LED_MAPS, MOUSE_TYPES};
use super::{
    detect_nodes, device_info, drain, import_hid, ip, no_such_mode, open, write, Entry, Transport,
};

const NAME: &str = "asus_aura_usb_mouse";

const PACKET_LEN: usize = 65;
const LEDS_PER_DIRECT_PACKET: usize = 5;
const READ_TIMEOUT: Duration = Duration::from_millis(10);

// OpenRGB `AURA_MOUSE_MODE_*`: the ids in the model's mode list.
const MODE_STATIC: u8 = 0;
const MODE_BREATHING: u8 = 1;
const MODE_SPECTRUM: u8 = 2;
const MODE_WAVE: u8 = 3;
const MODE_REACTIVE: u8 = 4;
const MODE_COMET: u8 = 5;
const MODE_BATTERY: u8 = 6;
/// The value of the native "Direct" mode.
const MODE_DIRECT: u32 = 254;

// OpenRGB `AURA_MOUSE_ZONE_*` used by effects.
const ZONE_LOGO: u8 = 0;
const ZONE_ALL: u8 = 3;
const ZONE_DOCK: u8 = 4;
const PID_STRIX_IMPACT: u16 = 0x1847;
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

/// The modes of `RGBController_AuraMouse` for a model (`table_pid` is the
/// table key, the fake PID for the Spatha X dock).
fn mouse_modes(mouse: &MouseType, table_pid: u16) -> Vec<ModeInfo> {
    let brightness = |mode: ModeInfo| {
        mode.with_brightness(
            u32::from(mouse.brightness_min),
            u32::from(mouse.brightness_max),
            u32::from(mouse.brightness_max),
        )
    };
    let mut modes = Vec::new();

    if mouse.direct {
        modes.push(ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors());
    }

    for (value, &id) in mouse.modes.iter().enumerate() {
        let value = value as u32;
        let mode = match id {
            MODE_STATIC => {
                let name = if mouse.direct || table_pid == PID_SPATHA_X_DOCK_FAKE {
                    "Static"
                } else {
                    "Direct"
                };
                ModeInfo::new(name, value).with_per_led_colors()
            }
            MODE_BREATHING => ModeInfo::new("Breathing", value).with_per_led_colors(),
            MODE_SPECTRUM => ModeInfo::new("Spectrum Cycle", value),
            MODE_WAVE => {
                let (min, max) = (u32::from(mouse.speed_min), u32::from(mouse.speed_max));
                ModeInfo::new("Rainbow Wave", value)
                    .with_speed(min, max, (min + max) / 2)
                    .with_directions(ModeFlags::DIRECTION_LR, Direction::Left)
            }
            MODE_REACTIVE => ModeInfo::new("Reactive", value).with_per_led_colors(),
            MODE_COMET => ModeInfo::new("Comet", value)
                .with_mode_colors(1, 1, &[Rgb::BLACK])
                .with_random_colors()
                .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
            MODE_BATTERY => ModeInfo::new("Battery", value),
            _ => continue,
        };
        modes.push(brightness(mode));
    }

    modes
}

/// OpenRGB `SendUpdate`.
#[allow(clippy::too_many_arguments)]
fn update_packet(
    pid: u16,
    zone: u8,
    mode: u8,
    color: Rgb,
    direction: u8,
    random: bool,
    speed: u8,
    brightness: u8,
) -> [u8; PACKET_LEN] {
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
        packet[14] = direction;
        packet[15] = u8::from(random);
        packet[16] = speed;
    } else {
        packet[7] = color.r;
        packet[8] = color.g;
        packet[9] = color.b;
        packet[10] = direction;
        packet[11] = u8::from(random);
        packet[12] = speed;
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
    /// The model's table entry and its key (the fake PID for the dock).
    mouse: &'static MouseType,
    table_pid: u16,
    zones: Vec<u8>,
    method: Method,
}

impl<T: Transport> AuraMouse<T> {
    /// OpenRGB `SendUpdate` with its input drain and 10 ms read.
    fn send_update(&mut self, packet: &[u8; PACKET_LEN], what: &str) -> Result<(), Error> {
        drain(&mut self.io);
        write(&mut self.io, packet, what)?;
        let mut answer = [0u8; PACKET_LEN];
        let _ = self.io.read_timeout(&mut answer, READ_TIMEOUT);
        Ok(())
    }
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
                for (zone, &color) in self.zones.clone().into_iter().zip(colors) {
                    let packet =
                        update_packet(self.pid, zone, mode, color, 0, false, 0, brightness);
                    self.send_update(&packet, "ASUS mouse: static")?;
                }
            }
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mouse_modes(self.mouse, self.table_pid)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = self
            .modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| no_such_mode(index))?;

        if mode.value == MODE_DIRECT {
            return self.set_colors(colors);
        }

        let value = mode.value as u8;
        let brightness = settings.brightness as u8;

        if settings.color_mode == ColorMode::PerLed {
            // DeviceUpdateLEDs: DeviceUpdateSingleLED for every zone.
            if colors.len() < self.zones.len() {
                return Err(Error::protocol(format!(
                    "{}: too few colours",
                    self.info.name
                )));
            }

            for (zone, &color) in self.zones.clone().into_iter().zip(colors) {
                let packet = update_packet(self.pid, zone, value, color, 0, false, 0, brightness);
                self.send_update(&packet, "ASUS mouse: mode")?;
            }

            return Ok(());
        }

        let color = match settings.color_mode {
            ColorMode::ModeSpecific => settings.colors.first().copied().unwrap_or(Rgb::BLACK),
            _ => Rgb::BLACK,
        };
        let zone = if self.table_pid == PID_SPATHA_X_DOCK_FAKE {
            ZONE_DOCK
        } else if self.pid == PID_STRIX_IMPACT {
            // The Strix Impact does not accept zone All.
            ZONE_LOGO
        } else {
            ZONE_ALL
        };
        let packet = update_packet(
            self.pid,
            zone,
            value,
            color,
            settings.direction.openrgb_value() as u8,
            settings.color_mode == ColorMode::Random,
            settings.speed as u8,
            brightness,
        );
        self.send_update(&packet, "ASUS mouse: mode")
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
        mouse,
        table_pid: pid,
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
    use crate::mode::{check_modes, find_mode, ModeChoice};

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

        let pnk = update_packet(
            PID_GLADIUS_II_ORIGIN_PNK_LTD,
            1,
            0,
            Rgb::new(9, 8, 7),
            0,
            false,
            0,
            4,
        );
        assert_eq!(pnk[5..11], [0, 4, 0, 9, 8, 7]);
    }

    #[test]
    fn every_mode_list_is_consistent() {
        for entry in &ENTRIES {
            let pid = table_pid(entry);
            let modes = mouse_modes(mouse_type(pid).unwrap(), pid);
            assert!(check_modes(&modes).is_empty(), "{}", entry.name);
            assert!(find_mode(&modes, "Direct").is_some() || pid == PID_SPATHA_X_DOCK_FAKE);
        }
    }

    #[test]
    fn mode_lists_follow_openrgb() {
        // Gladius II Origin: Static doubles as Direct.
        let gladius = mouse_modes(mouse_type(0x1877).unwrap(), 0x1877);
        let names: Vec<&str> = gladius.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "Breathing",
                "Spectrum Cycle",
                "Rainbow Wave",
                "Reactive",
                "Comet"
            ]
        );
        assert_eq!(gladius[3].speed_min, 255);
        assert_eq!(gladius[3].speed_max, 1);
        assert_eq!(gladius[3].defaults.speed, 128);
        assert_eq!(gladius[5].defaults.color_mode, ColorMode::ModeSpecific);

        // Chakram X: native Direct, the gaps keep their values.
        let chakram = mouse_modes(mouse_type(0x1A18).unwrap(), 0x1A18);
        assert_eq!(chakram[0].value, MODE_DIRECT);
        assert_eq!(chakram[1].name, "Static");
        assert_eq!(chakram.len(), 8);

        // Gladius II Wireless: values 0, 1, 2, 4, 6.
        let wireless = mouse_modes(mouse_type(0x189E).unwrap(), 0x189E);
        let values: Vec<u32> = wireless.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0, 1, 2, 4, 6]);
        assert_eq!(wireless[4].name, "Battery");

        // The dock keeps "Static".
        let dock = mouse_modes(
            mouse_type(PID_SPATHA_X_DOCK_FAKE).unwrap(),
            PID_SPATHA_X_DOCK_FAKE,
        );
        assert_eq!(dock[0].name, "Static");
    }

    #[test]
    fn effect_reports() {
        let io = Recorder::default();
        let node = hid_info(0x1877, Some(2), &[(0xFF01, 1)]);
        let mut device = build(io.clone(), &node, "id".into(), &ENTRIES[2]).unwrap();
        let modes = device.modes();
        let leds = [Rgb::new(9, 8, 7), Rgb::new(6, 5, 4), Rgb::new(3, 2, 1)];

        // Rainbow Wave to the right, speed 10, brightness 2.
        let choice = ModeChoice {
            speed: Some(10),
            brightness: Some(2),
            direction: Some(Direction::Right),
            ..ModeChoice::default()
        };
        device
            .set_mode(3, &modes[3].settings(&choice), &leds)
            .unwrap();
        // Comet with random colours.
        let choice = ModeChoice {
            color_mode: Some(ColorMode::Random),
            ..ModeChoice::default()
        };
        device
            .set_mode(5, &modes[5].settings(&choice), &leds)
            .unwrap();
        // Comet with its own colour.
        let choice = ModeChoice {
            colors: Some(vec![Rgb::new(1, 2, 3)]),
            ..ModeChoice::default()
        };
        device
            .set_mode(5, &modes[5].settings(&choice), &leds)
            .unwrap();
        // Breathing: per-LED, one report per zone.
        let choice = ModeChoice {
            brightness: Some(1),
            ..ModeChoice::default()
        };
        device
            .set_mode(1, &modes[1].settings(&choice), &leds)
            .unwrap();

        let writes = io.writes();
        assert_eq!(writes.len(), 6);
        assert_eq!(
            writes[0][..13],
            [0x00, 0x51, 0x28, 3, 0x00, 3, 2, 0, 0, 0, 1, 0, 10]
        );
        assert_eq!(
            writes[1][..13],
            [0x00, 0x51, 0x28, 3, 0x00, 5, 4, 0, 0, 0, 0, 1, 0]
        );
        assert_eq!(
            writes[2][..13],
            [0x00, 0x51, 0x28, 3, 0x00, 5, 4, 1, 2, 3, 0, 0, 0]
        );
        assert_eq!(writes[3][..10], [0x00, 0x51, 0x28, 0, 0x00, 1, 1, 9, 8, 7]);
        assert_eq!(writes[5][..10], [0x00, 0x51, 0x28, 2, 0x00, 1, 1, 3, 2, 1]);
        assert!(writes.iter().all(|packet| packet[1] != 0x50));

        // "Direct" (Static) equals the colour path at full brightness.
        let direct = Recorder::default();
        let mut device = build(direct.clone(), &node, "id".into(), &ENTRIES[2]).unwrap();
        device
            .set_mode(0, &modes[0].settings(&ModeChoice::default()), &leds)
            .unwrap();
        let colours = Recorder::default();
        let mut other = build(colours.clone(), &node, "id".into(), &ENTRIES[2]).unwrap();
        other.set_colors(&leds).unwrap();
        assert_eq!(direct.writes(), colours.writes());
    }

    #[test]
    fn effect_zones_for_impact_and_dock() {
        let io = Recorder::default();
        let node = hid_info(0x1847, Some(2), &[(0xFF01, 1)]);
        let entry = ENTRIES.iter().find(|entry| entry.pid == 0x1847).unwrap();
        let mut device = build(io.clone(), &node, "id".into(), entry).unwrap();
        let modes = device.modes();
        device
            .set_mode(2, &modes[2].settings(&ModeChoice::default()), &[Rgb::BLACK])
            .unwrap();
        assert_eq!(io.writes()[0][3..6], [ZONE_LOGO, 0x00, 2]);

        let io = Recorder::default();
        let node = hid_info(0x1979, Some(0), &[(0xFF01, 1)]);
        let entry = ENTRIES
            .iter()
            .find(|entry| entry.name == SPATHA_X_DOCK)
            .unwrap();
        let mut dock = build(io.clone(), &node, "id".into(), entry).unwrap();
        let modes = dock.modes();
        // Battery is the fifth mode, value 6.
        dock.set_mode(4, &modes[4].settings(&ModeChoice::default()), &[Rgb::BLACK])
            .unwrap();
        assert_eq!(io.writes()[0][3..7], [ZONE_DOCK, 0x00, 6, 100]);

        // PNK LTD layout: direction, random and speed at 0x0E..0x10.
        let packet = update_packet(
            PID_GLADIUS_II_ORIGIN_PNK_LTD,
            ZONE_ALL,
            3,
            Rgb::BLACK,
            1,
            true,
            20,
            4,
        );
        assert_eq!(packet[14..17], [1, 1, 20]);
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

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // The Gladius II Origin colours through its Static effect, the
        // Chakram X through the native direct report.
        for pid in [0x1877, 0x1A18] {
            let entry = ENTRIES.iter().find(|entry| entry.pid == pid).unwrap();
            let node = hid_info(pid, Some(2), &[(0xFF01, 1)]);
            let fresh_io = Recorder::default();
            let mut fresh = build(fresh_io.clone(), &node, "id".into(), entry).unwrap();
            let leds = vec![Rgb::new(9, 8, 7); fresh.info().led_count()];
            fresh.set_colors(&leds).unwrap();

            let io = Recorder::default();
            let mut device = build(io.clone(), &node, "id".into(), entry).unwrap();
            let modes = device.modes();
            let index = find_mode(&modes, "Breathing").unwrap();
            device
                .set_mode(index, &modes[index].settings(&ModeChoice::default()), &leds)
                .unwrap();
            let after_mode = io.writes().len();
            device.set_colors(&leds).unwrap();
            assert_eq!(io.writes()[after_mode..], fresh_io.writes(), "{pid:04x}");
        }
    }
}
