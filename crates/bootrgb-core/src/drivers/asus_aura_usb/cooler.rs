// SPDX-License-Identifier: GPL-2.0-or-later
//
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
//!
//! Modes (OpenRGB `RGBController_AsusROGStrixLC` and
//! `RGBController_AsusAuraRyuoAIO`, the same seven): `DeviceUpdateMode`
//! calls `SetMode(mode, speed, direction, colour)`, which sends the effect
//! report only when one of them differs from the last one sent: Strix LC
//! `[0xEC, 0x3B, 0x00, mode, R, G, B, direction, speed]`, Ryuo/Ryujin
//! `[0xEC, 0x3B, 0x00, 0x22, mode, R, G, B, direction, speed]`. Direct then
//! sends the colours. Neither controller has a save command.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::{
    detect_nodes, device_info, import_hid, no_such_mode, open, pu, write, Entry, Transport,
};

const NAME: &str = "asus_aura_usb_cooler";
const PACKET_LEN: usize = 65;
const MODE_DIRECT: u8 = 0xFF;
const MODE_STATIC: u32 = 0x01;
const MODE_BREATHING: u32 = 0x02;
const MODE_FLASHING: u32 = 0x03;
const MODE_SPECTRUM: u32 = 0x04;
const MODE_RAINBOW: u32 = 0x05;
const MODE_FLASH_AND_DASH: u32 = 0x0A;
const SPEED_SLOWEST: u32 = 0x04;
const SPEED_NORMAL: u32 = 0x02;
const SPEED_FASTEST: u32 = 0x00;

const PID_STRIX_LC: u16 = 0x879E;

pub(super) const ENTRIES: [Entry; 3] = [
    pu("ASUS ROG Strix LC", PID_STRIX_LC, 0x00FF, 1),
    pu("ASUS ROG Ryuo AIO", 0x1887, 0xFF72, 0x00A1),
    pu("ASUS ROG Ryujin AIO", 0x18AE, 0xFF72, 0x00A1),
];

/// The modes of both coolers. OpenRGB also fills in a brightness range
/// for some of them without `MODE_FLAG_HAS_BRIGHTNESS`; it is never sent.
fn cooler_modes() -> Vec<ModeInfo> {
    let speed = |mode: ModeInfo| mode.with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL);
    let black = [Rgb::BLACK];

    vec![
        ModeInfo::new("Direct", u32::from(MODE_DIRECT)).with_per_led_colors(),
        ModeInfo::new("Static", MODE_STATIC).with_mode_colors(1, 1, &black),
        speed(ModeInfo::new("Breathing", MODE_BREATHING).with_mode_colors(1, 1, &black)),
        speed(ModeInfo::new("Flashing", MODE_FLASHING).with_mode_colors(1, 1, &black)),
        speed(ModeInfo::new("Spectrum", MODE_SPECTRUM)),
        speed(ModeInfo::new("Rainbow", MODE_RAINBOW))
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        speed(ModeInfo::new("Flash and Dash", MODE_FLASH_AND_DASH))
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
    ]
}

/// The arguments of OpenRGB's `SetMode(mode, speed, direction, colour)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Effect {
    mode: u8,
    speed: u8,
    direction: u8,
    color: Rgb,
}

/// `SetMode(MODE_DIRECT, 0, 0, 0)`.
const DIRECT_EFFECT: Effect = Effect {
    mode: MODE_DIRECT,
    speed: 0,
    direction: 0,
    color: Rgb::BLACK,
};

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
    #[cfg(test)]
    fn direct_mode_packet(self) -> [u8; PACKET_LEN] {
        self.effect_packet(&DIRECT_EFFECT)
    }

    /// `SendUpdate`: the effect report.
    fn effect_packet(self, effect: &Effect) -> [u8; PACKET_LEN] {
        let mut packet = [0u8; PACKET_LEN];
        packet[0] = 0xEC;
        packet[1] = 0x3B;
        packet[2] = 0x00;

        // Strix LC: mode at byte 3; Ryuo: program id 0x22, mode at byte 4.
        let at = match self {
            Model::StrixLc => 3,
            Model::Ryuo { .. } => {
                packet[3] = 0x22;
                4
            }
        };
        packet[at] = effect.mode;
        packet[at + 1] = effect.color.r;
        packet[at + 2] = effect.color.g;
        packet[at + 3] = effect.color.b;
        packet[at + 4] = effect.direction;
        packet[at + 5] = effect.speed;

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
    /// The last effect sent (OpenRGB's `current_*`).
    current: Option<Effect>,
}

impl<T: Transport> Cooler<T> {
    /// OpenRGB `SetMode`: sends the effect unless it is the current one.
    fn set_effect(&mut self, effect: Effect) -> Result<(), Error> {
        if self.current != Some(effect) {
            let packet = self.model.effect_packet(&effect);
            write(&mut self.io, &packet, "ASUS cooler: mode")?;
            self.current = Some(effect);
        }

        Ok(())
    }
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

        self.set_effect(DIRECT_EFFECT)?;

        let packet = self.model.direct_packet(&colors[..leds]);
        write(&mut self.io, &packet, "ASUS cooler: direct")
    }

    fn modes(&self) -> Vec<ModeInfo> {
        cooler_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = cooler_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| no_such_mode(index))?;

        if mode.value == u32::from(MODE_DIRECT) {
            return self.set_colors(colors);
        }

        let color = match settings.color_mode {
            ColorMode::ModeSpecific => settings.colors.first().copied().unwrap_or(Rgb::BLACK),
            _ => Rgb::BLACK,
        };
        self.set_effect(Effect {
            mode: mode.value as u8,
            speed: settings.speed as u8,
            direction: settings.direction.openrgb_value() as u8,
            color,
        })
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
        current: None,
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
    use crate::mode::{check_modes, ModeChoice};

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
    fn modes_follow_openrgb() {
        let modes = cooler_modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 7);
        assert_eq!(modes[6].value, 0x0A);
        assert!(!modes[2].has_brightness());
    }

    #[test]
    fn effects_are_sent_when_they_change() {
        let io = Recorder::default();
        let node = hid_info(PID_STRIX_LC, None, &[(0x00FF, 1)]);
        let mut device = build(io.clone(), &node, "id".into(), &ENTRIES[0]);
        let modes = device.modes();
        let leds = [Rgb::WHITE; 4];

        // Breathing, red, speed 1.
        let choice = ModeChoice {
            speed: Some(1),
            colors: Some(vec![Rgb::new(255, 0, 0)]),
            ..ModeChoice::default()
        };
        let settings = modes[2].settings(&choice);
        device.set_mode(2, &settings, &leds).unwrap();
        device.set_mode(2, &settings, &leds).unwrap();
        // Rainbow to the right at the default speed.
        let choice = ModeChoice {
            direction: Some(Direction::Right),
            ..ModeChoice::default()
        };
        device
            .set_mode(5, &modes[5].settings(&choice), &leds)
            .unwrap();
        // Direct: the direct effect, then the colours.
        device
            .set_mode(0, &modes[0].settings(&ModeChoice::default()), &leds)
            .unwrap();

        let writes = io.writes();
        assert_eq!(writes.len(), 4);
        assert_eq!(
            writes[0][..10],
            [0xEC, 0x3B, 0x00, 0x02, 255, 0, 0, 0, 1, 0]
        );
        assert_eq!(writes[1][..9], [0xEC, 0x3B, 0x00, 0x05, 0, 0, 0, 1, 2]);
        assert_eq!(writes[2][..9], [0xEC, 0x3B, 0x00, 0xFF, 0, 0, 0, 0, 0]);
        assert_eq!(writes[3][..5], [0xEC, 0x40, 0x00, 0xFF, 4]);

        // Ryuo: program id 0x22 before the mode.
        let ryuo = Model::for_entry(&ENTRIES[1]);
        let packet = ryuo.effect_packet(&Effect {
            mode: 0x03,
            speed: 4,
            direction: 0,
            color: Rgb::new(1, 2, 3),
        });
        assert_eq!(
            packet[..11],
            [0xEC, 0x3B, 0x00, 0x22, 0x03, 1, 2, 3, 0, 4, 0]
        );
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

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        for (entry, pid) in [(&ENTRIES[0], PID_STRIX_LC), (&ENTRIES[1], 0x1887)] {
            let node = hid_info(pid, None, &[(0x00FF, 1)]);
            let leds = vec![Rgb::new(1, 2, 3); Model::for_entry(entry).leds()];

            let fresh_io = Recorder::default();
            let mut fresh = build(fresh_io.clone(), &node, "id".into(), entry);
            fresh.set_colors(&leds).unwrap();

            // The effect replaces the cached "current" effect, so the Direct
            // effect is sent again before the colours.
            let io = Recorder::default();
            let mut device = build(io.clone(), &node, "id".into(), entry);
            let modes = device.modes();
            device
                .set_mode(2, &modes[2].settings(&ModeChoice::default()), &leds)
                .unwrap();
            let after_mode = io.writes().len();
            device.set_colors(&leds).unwrap();
            assert_eq!(io.writes()[after_mode..], fresh_io.writes());
            assert_eq!(io.writes()[after_mode][1], 0x3B);
        }
    }
}
