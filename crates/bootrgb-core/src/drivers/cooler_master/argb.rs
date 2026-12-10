// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Cooler Master ARGB (0x1011) and Small ARGB (0x1000) LED controllers,
//! OpenRGB `CMARGBController` and `CMSmallARGBController`.
//!
//! ARGB: four addressable headers (0-48 LEDs each) and one 12 V RGB
//! header. First call, OpenRGB's Direct mode (`SetPortMode(0xFE)` for each
//! ARGB port): `80 01 01 02` four times. Every call:
//! - per ARGB header with LEDs, `SetPortLEDsDirect`: packets `<n> 07 <port
//!   index> <LED count> RGB...` (first packet, data from byte 5) and `<n>
//!   RGB...` (data from byte 2), with 0x80 added to the packet number of
//!   the last one;
//! - the RGB header gets a static colour, as OpenRGB does in Direct mode:
//!   `80 01 03` then `80 04 05 10 00 FF R G B`.
//!
//! Small ARGB: one addressable header (0-48 LEDs). First call, OpenRGB's
//! `SetMode(0xFE)`: `80 10 01 00 02` (write) and `80 0B 02 01 FE 00 10 FF
//! 00 00 00` (write+read). Every call: `<n> 10 02 FF <LED count> RGB...`
//! (data from byte 6) and `<n> RGB...`, last packet number + 0x80.
//!
//! OpenRGB writes the LED count of a header (`80 0D 02 ...`) when the user
//! resizes a zone; bootrgb only keeps the size locally because the
//! firmware may keep it across power cycles. The count is part of every
//! direct packet anyway.
//!
//! # Modes
//!
//! ARGB (`RGBController_CMARGBController`): 12 device modes ("Direct", or
//! "Custom" on firmware older than `A202105291658`, "Passthrough", "Off",
//! "Reload", "Recoil", "Breathing", "Refill", "Demo", "Rainbow Wave", "Fill
//! Flow", "Rainbow", "Static"), the ten effect modes again as zone modes of
//! each addressable header, and five zone modes of the RGB header ("Off",
//! "Mirage", "Flash", "Breathing", "Static"). `SetPortMode()` per header:
//! `80 01 <function>` (01 ARGB effect, 02 ARGB passthrough, 03 RGB effect,
//! 04 RGB passthrough), then `80 0B 02 <port id> <mode> <10, 00 random>
//! <speed> <brightness> R G B` on an addressable header or `80 <04, 01
//! passthrough> <mode> <10|00> <speed> <brightness> R G B` on the RGB
//! header; all write only. A device mode runs on all five headers, the RGB
//! header getting OpenRGB's equivalent RGB mode. OpenRGB keeps the
//! "Passthrough" value as `0xFF | MODE_FLAG_REQUIRES_ENTIRE_DEVICE` (its
//! flags are 0), which sends 0xFF to the addressable headers and "Off" to
//! the RGB header; that is ported as it is.
//!
//! Small ARGB (`RGBController_CMSmallARGBController`): 9 modes; `SetMode()`
//! sends `80 <10 direct, 01> <01, 02 passthrough> 00 <02, 00 passthrough>`
//! (write) and `80 0B 02 01 <mode> <speed> <10|00> <brightness> R G B`
//! (write+read).

use super::{
    byte, mode_color, report, rgb_bytes, zone_colors, ModePlan, ModeState, Protocol, Step,
    PACKET_LEN,
};
use crate::device::{Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ColorMode, ModeFlags, ModeInfo, ModeSettings};

pub(crate) const ARGB_FW0023: &str = "A202011171238";
pub(crate) const ARGB_FW0028: &str = "A202105291658";
pub(crate) const SMALL_ARGB_FW0012: &str = "A202104052336";

const ARGB_PORTS: usize = 4;
const MAX_LEDS: usize = 48;

const ARGB_MODE_DIRECT_FUNCTION: [u8; 4] = [0x80, 0x01, 0x01, 0x02];

/// `cm_argb_port_index_to_id`.
const PORT_IDS: [u8; 5] = [0x01, 0x02, 0x04, 0x08, PORT_RGB];
const PORT_RGB: u8 = 0xFE;

// ARGB header modes (`CM_ARGB_MODE_*`).
const ARGB_MODE_SPECTRUM: u32 = 0x01;
const ARGB_MODE_RELOAD: u32 = 0x02;
const ARGB_MODE_RECOIL: u32 = 0x03;
const ARGB_MODE_BREATHING: u32 = 0x04;
const ARGB_MODE_REFILL: u32 = 0x05;
const ARGB_MODE_DEMO: u32 = 0x06;
const ARGB_MODE_FILLFLOW: u32 = 0x08;
const ARGB_MODE_RAINBOW: u32 = 0x09;
const ARGB_MODE_STATIC: u32 = 0x0A;
const ARGB_MODE_OFF: u32 = 0x0B;
const ARGB_MODE_DIRECT: u32 = 0xFE;
const ARGB_MODE_PASSTHRU: u32 = 0xFF;

// RGB header modes (`CM_RGB_MODE_*`).
const RGB_MODE_MIRAGE: u32 = 0x01;
const RGB_MODE_FLASH: u32 = 0x02;
const RGB_MODE_BREATHING: u32 = 0x03;
const RGB_MODE_STATIC: u8 = 0x05;
const RGB_MODE_OFF: u32 = 0x06;
const RGB_MODE_PASSTHRU: u32 = 0xFF;

const SPEED_SLOWEST: u32 = 0x00;
const SPEED_NORMAL: u32 = 0x02;
const SPEED_FASTEST: u32 = 0x04;
const BRIGHTNESS_MAX: u32 = 0xFF;

/// Small ARGB modes (`CM_SMALL_ARGB_MODE_*`).
const SMALL_MODE_SPECTRUM: u32 = 0x01;
const SMALL_MODE_RELOAD: u32 = 0x02;
const SMALL_MODE_RECOIL: u32 = 0x03;
const SMALL_MODE_BREATHING: u32 = 0x04;
const SMALL_MODE_REFILL: u32 = 0x05;
const SMALL_MODE_DEMO: u32 = 0x06;
const SMALL_MODE_OFF: u32 = 0x09;
const SMALL_MODE_DIRECT: u32 = 0xFE;
const SMALL_MODE_PASSTHRU: u32 = 0xFF;

/// An effect with speed, brightness, one mode colour and random colours.
fn colour_effect(name: &str, value: u32) -> ModeInfo {
    ModeInfo::new(name, value)
        .with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
        .with_mode_colors(1, 1, &[Rgb::BLACK])
        .with_random_colors()
        .with_brightness(0, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
}

/// An effect with speed and brightness only.
fn plain_effect(name: &str, value: u32) -> ModeInfo {
    ModeInfo::new(name, value)
        .with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
        .with_brightness(0, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
}

/// The ARGB modes the addressable headers also have as zone modes.
fn argb_header_modes() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Off", ARGB_MODE_OFF),
        colour_effect("Reload", ARGB_MODE_RELOAD),
        colour_effect("Recoil", ARGB_MODE_RECOIL),
        colour_effect("Breathing", ARGB_MODE_BREATHING),
        colour_effect("Refill", ARGB_MODE_REFILL),
        plain_effect("Demo", ARGB_MODE_DEMO),
        plain_effect("Rainbow Wave", ARGB_MODE_SPECTRUM),
        plain_effect("Fill Flow", ARGB_MODE_FILLFLOW),
        plain_effect("Rainbow", ARGB_MODE_RAINBOW),
        ModeInfo::new("Static", ARGB_MODE_STATIC)
            .with_mode_colors(1, 1, &[Rgb::BLACK])
            .with_brightness(0, BRIGHTNESS_MAX, BRIGHTNESS_MAX),
    ]
}

/// The zone modes of the RGB header.
fn rgb_header_modes() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Off", RGB_MODE_OFF),
        colour_effect("Mirage", RGB_MODE_MIRAGE),
        colour_effect("Flash", RGB_MODE_FLASH),
        colour_effect("Breathing", RGB_MODE_BREATHING),
        ModeInfo::new("Static", u32::from(RGB_MODE_STATIC))
            .with_mode_colors(1, 1, &[Rgb::BLACK])
            .with_brightness(0, BRIGHTNESS_MAX, BRIGHTNESS_MAX),
    ]
}

/// `CMARGBController::SetPortMode()`.
fn set_port_mode(
    port: usize,
    mode: u8,
    speed: u8,
    brightness: u8,
    random: bool,
    color: Rgb,
) -> Vec<Step> {
    let id = PORT_IDS[port];
    let argb = id != PORT_RGB;
    let passthru = u32::from(mode) == ARGB_MODE_PASSTHRU || u32::from(mode) == RGB_MODE_PASSTHRU;
    let mut buffer = report(&[0x80, 0x01]);

    if u32::from(mode) == ARGB_MODE_DIRECT {
        buffer[3] = 0x01;
        buffer[4] = 0x02;
        return vec![Step::Write(buffer)];
    }

    buffer[3] = match (passthru, argb) {
        (true, true) => 0x02,
        (true, false) => 0x04,
        (false, true) => 0x01,
        (false, false) => 0x03,
    };
    let mut steps = vec![Step::Write(buffer.clone())];
    let index = if random { 0x00 } else { 0x10 };

    if argb {
        buffer[2] = 0x0B;
        buffer[3] = 0x02;
        buffer[4] = id;
        buffer[5..12].copy_from_slice(&[mode, index, speed, brightness, color.r, color.g, color.b]);
    } else {
        buffer[2] = if passthru { 0x01 } else { 0x04 };
        buffer[3..10].copy_from_slice(&[mode, index, speed, brightness, color.r, color.g, color.b]);
    }

    steps.push(Step::Write(buffer));
    steps
}

/// `SetPortMode()` with a mode's settings.
fn port_mode_steps(port: usize, value: u32, settings: &ModeSettings, random: bool) -> Vec<Step> {
    set_port_mode(
        port,
        byte(value),
        byte(settings.speed),
        byte(settings.brightness),
        random,
        mode_color(settings, 0),
    )
}

pub(crate) fn argb_zones() -> Vec<ZoneInfo> {
    let mut zones: Vec<ZoneInfo> = (1..=ARGB_PORTS)
        .map(|port| ZoneInfo::resizable(format!("Addressable RGB Header {port}"), 0, 0, MAX_LEDS))
        .collect();
    zones.push(ZoneInfo::fixed("RGB Header", 1));
    zones
}

pub(crate) fn small_argb_zones() -> Vec<ZoneInfo> {
    vec![ZoneInfo::resizable(
        "Addressable RGB Header 1",
        0,
        0,
        MAX_LEDS,
    )]
}

/// Splits `data` into direct packets: `first_header` goes to byte 1 of the
/// first packet (byte 1 becomes the packet number), data follows it; later
/// packets carry data from byte 2.
fn direct_packets(first_header: &[u8], data: &[u8]) -> Vec<Step> {
    let mut steps = Vec::new();
    let mut remaining = data;
    let mut packet = 0u8;

    while !remaining.is_empty() {
        let mut buffer = vec![0u8; PACKET_LEN];
        let start = if packet == 0 {
            buffer[1..1 + first_header.len()].copy_from_slice(first_header);
            1 + first_header.len()
        } else {
            2
        };
        let len = remaining.len().min(PACKET_LEN - start);
        buffer[start..start + len].copy_from_slice(&remaining[..len]);
        remaining = &remaining[len..];
        buffer[1] = packet + if remaining.is_empty() { 0x80 } else { 0x00 };
        steps.push(Step::Write(buffer));
        packet = packet.wrapping_add(1);
    }

    steps
}

pub(crate) struct ArgbProtocol {
    /// Firmware `A202105291658` or newer, where OpenRGB calls the direct
    /// mode "Direct" instead of "Custom".
    direct_named: bool,
}

impl ArgbProtocol {
    /// `serial` is the firmware date OpenRGB compares (`serial >=
    /// CM_ARGB_FW0028`).
    pub(crate) fn new(serial: &str) -> ArgbProtocol {
        ArgbProtocol {
            direct_named: serial >= ARGB_FW0028,
        }
    }
}

impl Protocol for ArgbProtocol {
    fn plan(&self, zones: &[ZoneInfo], colors: &[Rgb], first: bool) -> Vec<Step> {
        let mut steps = Vec::new();

        if first {
            for _ in 0..ARGB_PORTS {
                steps.push(Step::Write(report(&ARGB_MODE_DIRECT_FUNCTION)));
            }
        }

        for port in 0..ARGB_PORTS.min(zones.len()) {
            let port_colors = zone_colors(zones, colors, port);
            // led_count is at most 48, so it fits a byte
            let header = [0x00, 0x07, port as u8, port_colors.len() as u8];
            steps.extend(direct_packets(&header, &rgb_bytes(port_colors)));
        }

        if zones.len() > ARGB_PORTS {
            let c = zone_colors(zones, colors, ARGB_PORTS)
                .first()
                .copied()
                .unwrap_or_default();
            steps.push(Step::Write(report(&[0x80, 0x01, 0x03])));
            steps.push(Step::Write(report(&[
                0x80,
                0x04,
                RGB_MODE_STATIC,
                0x10,
                0x00,
                0xFF,
                c.r,
                c.g,
                c.b,
            ])));
        }

        steps
    }

    fn resize(&mut self, _zone: usize, _leds: usize) -> Result<(), Error> {
        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        let direct = if self.direct_named {
            "Direct"
        } else {
            "Custom"
        };
        let mut modes = vec![
            ModeInfo::new(direct, ARGB_MODE_DIRECT)
                .with_per_led_colors()
                .with_flags(ModeFlags::REQUIRES_ENTIRE_DEVICE),
            // OpenRGB puts the flag into the value, not into the flags
            ModeInfo::new(
                "Passthrough",
                ARGB_MODE_PASSTHRU | ModeFlags::REQUIRES_ENTIRE_DEVICE.bits(),
            ),
        ];
        modes.extend(argb_header_modes());
        modes
    }

    fn mode_plan(
        &self,
        zones: &[ZoneInfo],
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
        _state: ModeState,
    ) -> ModePlan {
        if mode.value == ARGB_MODE_DIRECT {
            return ModePlan::direct(self.plan(zones, colors, true));
        }

        let random = settings.color_mode == ColorMode::Random;
        let mut steps = Vec::new();

        for port in 0..ARGB_PORTS {
            steps.extend(port_mode_steps(port, mode.value, settings, random));
        }

        // The RGB header gets the equivalent RGB mode
        let (rgb_mode, rgb_random) = match mode.value {
            ARGB_MODE_SPECTRUM | ARGB_MODE_FILLFLOW | ARGB_MODE_RAINBOW => (RGB_MODE_MIRAGE, true),
            ARGB_MODE_RELOAD | ARGB_MODE_RECOIL => (RGB_MODE_FLASH, random),
            ARGB_MODE_BREATHING => (RGB_MODE_BREATHING, random),
            ARGB_MODE_REFILL | ARGB_MODE_STATIC => (u32::from(RGB_MODE_STATIC), random),
            ARGB_MODE_DEMO => (RGB_MODE_FLASH, true),
            ARGB_MODE_PASSTHRU => (RGB_MODE_PASSTHRU, random),
            _ => (RGB_MODE_OFF, random),
        };
        steps.extend(port_mode_steps(ARGB_PORTS, rgb_mode, settings, rgb_random));

        ModePlan::effect(steps)
    }

    fn zone_modes(&self, zone: usize) -> Vec<ModeInfo> {
        match zone {
            0..ARGB_PORTS => argb_header_modes(),
            ARGB_PORTS => rgb_header_modes(),
            _ => Vec::new(),
        }
    }

    fn zone_mode_plan(&self, zone: usize, mode: &ModeInfo, settings: &ModeSettings) -> Vec<Step> {
        if zone > ARGB_PORTS {
            return Vec::new();
        }
        let random = settings.color_mode == ColorMode::Random;
        port_mode_steps(zone, mode.value, settings, random)
    }
}

/// `CMSmallARGBController::SetMode()` / `SendUpdate()`.
fn small_set_mode(mode: u8, speed: u8, brightness: u8, color: Rgb, random: bool) -> Vec<Step> {
    let passthru = u32::from(mode) == SMALL_MODE_PASSTHRU;
    let direct = u32::from(mode) == SMALL_MODE_DIRECT;
    let command = if direct { 0x10 } else { 0x01 };
    let function = if direct || !passthru { 0x01 } else { 0x02 };
    let mode_byte = if passthru { 0x00 } else { 0x02 };
    let index = if random { 0x00 } else { 0x10 };

    vec![
        Step::Write(report(&[0x80, command, function, 0x00, mode_byte])),
        Step::WriteRead(report(&[
            0x80, 0x0B, 0x02, 0x01, mode, speed, index, brightness, color.r, color.g, color.b,
        ])),
    ]
}

fn small_colour_effect(name: &str, value: u32) -> ModeInfo {
    colour_effect(name, value).with_color_mode(ColorMode::Random)
}

pub(crate) struct SmallArgbProtocol;

impl Protocol for SmallArgbProtocol {
    fn plan(&self, zones: &[ZoneInfo], colors: &[Rgb], first: bool) -> Vec<Step> {
        let mut steps = Vec::new();

        if first {
            steps.push(Step::Write(report(&[0x80, 0x10, 0x01, 0x00, 0x02])));
            steps.push(Step::WriteRead(report(&[
                0x80, 0x0B, 0x02, 0x01, 0xFE, 0x00, 0x10, 0xFF, 0x00, 0x00, 0x00,
            ])));
        }

        if !zones.is_empty() {
            let zone = zone_colors(zones, colors, 0);
            let header = [0x00, 0x10, 0x02, 0xFF, zone.len() as u8];
            steps.extend(direct_packets(&header, &rgb_bytes(zone)));
        }

        steps
    }

    fn resize(&mut self, _zone: usize, _leds: usize) -> Result<(), Error> {
        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        vec![
            ModeInfo::new("Direct", SMALL_MODE_DIRECT)
                .with_per_led_colors()
                .with_brightness(0, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
                .with_flags(ModeFlags::REQUIRES_ENTIRE_DEVICE),
            ModeInfo::new("Turn Off", SMALL_MODE_OFF),
            small_colour_effect("Reload", SMALL_MODE_RELOAD),
            small_colour_effect("Recoil", SMALL_MODE_RECOIL),
            small_colour_effect("Breathing", SMALL_MODE_BREATHING),
            small_colour_effect("Refill", SMALL_MODE_REFILL),
            plain_effect("Demo", SMALL_MODE_DEMO),
            plain_effect("Spectrum", SMALL_MODE_SPECTRUM),
            ModeInfo::new("Pass Thru", SMALL_MODE_PASSTHRU)
                .with_flags(ModeFlags::REQUIRES_ENTIRE_DEVICE),
        ]
    }

    fn mode_plan(
        &self,
        zones: &[ZoneInfo],
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
        _state: ModeState,
    ) -> ModePlan {
        let mut steps = small_set_mode(
            byte(mode.value),
            byte(settings.speed),
            byte(settings.brightness),
            mode_color(settings, 0),
            settings.color_mode == ColorMode::Random,
        );

        if mode.value == SMALL_MODE_DIRECT {
            // DeviceUpdateLEDs()
            steps.extend(self.plan(zones, colors, false));
            return ModePlan::direct(steps);
        }

        ModePlan::effect(steps)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ModeChoice};

    fn reports(steps: &[Step]) -> Vec<Vec<u8>> {
        steps.iter().map(|s| s.report().to_vec()).collect()
    }

    #[test]
    fn argb_direct_packets() {
        let mut zones = argb_zones();
        zones[1].led_count = 20;
        let mut colors: Vec<Rgb> = (0..20u8).map(|i| Rgb::new(i, i + 100, 200)).collect();
        colors.push(Rgb::new(9, 8, 7));

        let r = reports(&ArgbProtocol::new(ARGB_FW0028).plan(&zones, &colors, true));
        // 4 mode packets, 1 data packet for port 1, 2 RGB header packets
        assert_eq!(r.len(), 7);
        assert!(r[..4].iter().all(|p| p[..5] == [0, 0x80, 0x01, 0x01, 0x02]));
        assert_eq!(&r[4][2..8], &[0x07, 0x01, 20, 0, 100, 200]);
        // 60 data bytes (20 LEDs) fit the first packet, so it is the last
        assert_eq!(r[4][1], 0x80);
        assert_eq!(&r[5][..4], &[0, 0x80, 0x01, 0x03]);
        assert_eq!(
            &r[6][..10],
            &[0, 0x80, 0x04, 0x05, 0x10, 0x00, 0xFF, 9, 8, 7]
        );
    }

    #[test]
    fn argb_multi_packet_header() {
        let mut zones = argb_zones();
        zones[0].led_count = 48;
        let mut colors = vec![Rgb::new(1, 2, 3); 48];
        colors.push(Rgb::BLACK);

        let r = reports(&ArgbProtocol::new(ARGB_FW0028).plan(&zones, &colors, false));
        // 144 bytes: 60 + 63 + 21
        assert_eq!(r[0][1], 0x00);
        assert_eq!(&r[0][2..5], &[0x07, 0x00, 48]);
        assert_eq!(r[1][1], 0x01);
        assert_eq!(&r[1][2..5], &[1, 2, 3]);
        assert_eq!(r[2][1], 0x82);
        assert_eq!(r.len(), 3 + 2);
    }

    #[test]
    fn small_argb_packets() {
        let mut zones = small_argb_zones();
        zones[0].led_count = 2;
        let r =
            reports(&SmallArgbProtocol.plan(&zones, &[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)], true));
        assert_eq!(r.len(), 3);
        assert_eq!(&r[0][..6], &[0, 0x80, 0x10, 0x01, 0x00, 0x02]);
        assert_eq!(
            &r[1][..12],
            &[0, 0x80, 0x0B, 0x02, 0x01, 0xFE, 0x00, 0x10, 0xFF, 0, 0, 0]
        );
        assert_eq!(
            &r[2][..12],
            &[0, 0x80, 0x10, 0x02, 0xFF, 2, 1, 2, 3, 4, 5, 6]
        );

        zones[0].led_count = 0;
        assert!(SmallArgbProtocol.plan(&zones, &[], false).is_empty());
    }

    fn settings(mode: &ModeInfo) -> ModeSettings {
        mode.settings(&ModeChoice::new(mode.name.clone()))
    }

    #[test]
    fn argb_mode_lists_are_consistent() {
        for serial in [ARGB_FW0023, ARGB_FW0028] {
            let protocol = ArgbProtocol::new(serial);
            let modes = protocol.modes();
            assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
            assert_eq!(modes.len(), 12);
            for zone in 0..5 {
                let zone_modes = protocol.zone_modes(zone);
                assert!(check_modes(&zone_modes).is_empty());
            }
            assert_eq!(protocol.zone_modes(0).len(), 10);
            assert_eq!(protocol.zone_modes(4).len(), 5);
            assert!(protocol.zone_modes(5).is_empty());
        }
        assert_eq!(ArgbProtocol::new(ARGB_FW0023).modes()[0].name, "Custom");
        assert_eq!(ArgbProtocol::new(ARGB_FW0028).modes()[0].name, "Direct");
        assert_eq!(
            ArgbProtocol::new(ARGB_FW0028).modes()[1].value,
            0xFF | (1 << 10)
        );
        let modes = SmallArgbProtocol.modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 9);
        assert_eq!(modes[2].defaults.color_mode, ColorMode::Random);
    }

    #[test]
    fn argb_breathing_on_every_header() {
        let protocol = ArgbProtocol::new(ARGB_FW0028);
        let modes = protocol.modes();
        let mode = &modes[find_mode(&modes, "Breathing").unwrap()];
        let mut s = settings(mode);
        s.speed = 3;
        s.brightness = 0x80;
        s.colors = vec![Rgb::new(1, 2, 3)];

        let plan = protocol.mode_plan(&argb_zones(), mode, &s, &[], ModeState::default());
        assert!(!plan.direct);
        let r = reports(&plan.steps);
        assert_eq!(r.len(), 10);
        assert_eq!(&r[0][..4], &[0, 0x80, 0x01, 0x01]);
        assert_eq!(
            &r[1][..12],
            &[0, 0x80, 0x0B, 0x02, 0x01, 0x04, 0x10, 3, 0x80, 1, 2, 3]
        );
        assert_eq!(r[7][4], 0x08);
        // RGB header: breathing 0x03
        assert_eq!(&r[8][..4], &[0, 0x80, 0x01, 0x03]);
        assert_eq!(&r[9][..10], &[0, 0x80, 0x04, 0x03, 0x10, 3, 0x80, 1, 2, 3]);

        // random colours and the spectrum mapping of the RGB header
        s.color_mode = ColorMode::Random;
        let rainbow = &modes[find_mode(&modes, "Rainbow").unwrap()];
        let r = reports(
            &protocol
                .mode_plan(
                    &argb_zones(),
                    rainbow,
                    &settings(rainbow),
                    &[],
                    ModeState::default(),
                )
                .steps,
        );
        assert_eq!(&r[1][5..9], &[0x09, 0x10, 0x02, 0xFF]);
        assert_eq!(&r[9][..7], &[0, 0x80, 0x04, 0x01, 0x00, 0x02, 0xFF]);
        let r = reports(
            &protocol
                .mode_plan(&argb_zones(), mode, &s, &[], ModeState::default())
                .steps,
        );
        assert_eq!(r[1][6], 0x00);
        assert_eq!(r[9][4], 0x00);
    }

    #[test]
    fn argb_passthrough_and_direct() {
        let protocol = ArgbProtocol::new(ARGB_FW0028);
        let modes = protocol.modes();
        let pass = &modes[1];
        let r = reports(
            &protocol
                .mode_plan(
                    &argb_zones(),
                    pass,
                    &settings(pass),
                    &[],
                    ModeState::default(),
                )
                .steps,
        );
        assert_eq!(&r[0][..4], &[0, 0x80, 0x01, 0x02]);
        assert_eq!(&r[1][..7], &[0, 0x80, 0x0B, 0x02, 0x01, 0xFF, 0x10]);
        // the RGB header falls back to Off, as in OpenRGB
        assert_eq!(&r[8][..4], &[0, 0x80, 0x01, 0x03]);
        assert_eq!(&r[9][..4], &[0, 0x80, 0x04, 0x06]);

        let mut zones = argb_zones();
        zones[0].led_count = 1;
        let colors = [Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];
        let direct = &modes[0];
        let plan = protocol.mode_plan(
            &zones,
            direct,
            &settings(direct),
            &colors,
            ModeState::default(),
        );
        assert!(plan.direct);
        assert_eq!(plan.steps, protocol.plan(&zones, &colors, true));
    }

    #[test]
    fn argb_zone_modes() {
        let protocol = ArgbProtocol::new(ARGB_FW0028);
        let modes = protocol.zone_modes(2);
        let stat = &modes[find_mode(&modes, "Static").unwrap()];
        let mut s = settings(stat);
        s.colors = vec![Rgb::new(9, 8, 7)];
        let r = reports(&protocol.zone_mode_plan(2, stat, &s));
        assert_eq!(r.len(), 2);
        assert_eq!(&r[0][..4], &[0, 0x80, 0x01, 0x01]);
        assert_eq!(
            &r[1][..12],
            &[0, 0x80, 0x0B, 0x02, 0x04, 0x0A, 0x10, 0x00, 0xFF, 9, 8, 7]
        );

        let modes = protocol.zone_modes(4);
        let flash = &modes[find_mode(&modes, "Flash").unwrap()];
        let r = reports(&protocol.zone_mode_plan(4, flash, &settings(flash)));
        assert_eq!(&r[0][..4], &[0, 0x80, 0x01, 0x03]);
        assert_eq!(
            &r[1][..10],
            &[0, 0x80, 0x04, 0x02, 0x10, 0x02, 0xFF, 0, 0, 0]
        );
    }

    #[test]
    fn small_argb_modes() {
        let modes = SmallArgbProtocol.modes();
        let mut zones = small_argb_zones();
        zones[0].led_count = 1;
        let reload = &modes[find_mode(&modes, "Reload").unwrap()];
        let mut s = settings(reload);
        s.speed = 4;
        s.brightness = 0x40;
        let r = reports(
            &SmallArgbProtocol
                .mode_plan(&zones, reload, &s, &[], ModeState::default())
                .steps,
        );
        assert_eq!(&r[0][..6], &[0, 0x80, 0x01, 0x01, 0x00, 0x02]);
        assert_eq!(
            &r[1][..12],
            &[0, 0x80, 0x0B, 0x02, 0x01, 0x02, 0x04, 0x00, 0x40, 0, 0, 0]
        );

        let pass = &modes[8];
        let r = reports(
            &SmallArgbProtocol
                .mode_plan(&zones, pass, &settings(pass), &[], ModeState::default())
                .steps,
        );
        assert_eq!(&r[0][..6], &[0, 0x80, 0x01, 0x02, 0x00, 0x00]);

        // Direct at full brightness is exactly the first direct update
        let direct = &modes[0];
        let colors = [Rgb::new(1, 2, 3)];
        let plan = SmallArgbProtocol.mode_plan(
            &zones,
            direct,
            &settings(direct),
            &colors,
            ModeState::default(),
        );
        assert!(plan.direct);
        assert_eq!(plan.steps, SmallArgbProtocol.plan(&zones, &colors, true));
    }
}
