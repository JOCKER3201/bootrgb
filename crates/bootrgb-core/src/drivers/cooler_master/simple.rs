// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The fixed-layout Cooler Master devices: MP750 mouse pads, MasterMouse
//! (MM530/MM720/MM730), MM711, MM712, Radeon RX 6000 GPUs, the RGB LED
//! controller, the ARGB monitors and the GD160 desk.
//!
//! All reports are 65 bytes, report id 0. "Write" means `hid_write` only,
//! "write+read" `hid_write` followed by one read whose data is unused, as
//! in OpenRGB. Packets below omit the leading report id.
//!
//! - MP750 (`CMMP750Controller`, no direct mode): every call writes the
//!   Static mode `01 04 R G B 80` (speed byte "normal").
//! - MasterMouse (`CMMMController`, "Direct" = custom mode 0xB0), first
//!   call: `41 80` (init), `51 30 00 00` (using zones), `51 <2C|2B> 00 00
//!   B0 00 20 FF FF FF 00..` with 0xFF from byte 17 on, `51 28 00 00 B0`;
//!   every call: `51 A8 00 00 ...` with the LED colours at the positions
//!   OpenRGB uses (MM530: buttons 5-7, logo 8-10, wheel 11-13; MM7xx:
//!   wheel 5-7, logo 8-10). All write+read.
//! - MM711 (`CMMM711Controller`): first call `41 80`; every call `51 A8 00
//!   00 wR wG wB lR lG lB`. Write+read.
//! - MM712 (`CMMM712Controller`): first call `5A 81 02` (direct state);
//!   every call `5A 81 03 R G B`. Write only (the direct state answers
//!   nothing).
//! - Radeon RX 6000 (`CMR6000Controller`, Direct = mode 0x00, speed 0xFF,
//!   brightness 0xFF): `41 80` (w+r), RX 6900 only `51 9C 01 00 R G B 00 00
//!   00` (w+r), `51 2C 01 00 00 FF 00 FF FF FF R G B 00 00 00` + 0xFF
//!   (write), `51 A0 01 00 00 03 00 00 05 06` + mode bytes (w+r), `51 28 00
//!   00 E0` (w+r), every call.
//! - RGB controller (`CMRGBController`, 4 LEDs, "Custom" = mode 0x04):
//!   `41 80`, `51 30`, `51 A8 00 00 <4 x RGB>`, `51 28 00 00 04`, `51 30`,
//!   `51 2C 00 00 04 00 00 FF FF FF R G B 00 00 00` + 0xFF, `41 00`, all
//!   write+read, every call. OpenRGB's `50 55` before `41 00` is left out
//!   (it is the save command of the vendor's other protocols).
//! - Monitors (`CMMonitorController`, 47 LEDs): first call `80 07 02 02 00
//!   01` (software mode); every call 7 packets `00 07 02 02 01 80 <58
//!   bytes>`, `01..05 <63 bytes>`, `86 <63 bytes>` of RGB data. Write only.
//! - GD160 (`CMGD160Controller`, 2 x 96 LEDs): first call `80 07 02 <side>
//!   00 01` for sides 1 and 2; every call per side the 7 packets `00 07 02
//!   <side> 01 FF <58 bytes>`, `01..05 <63>`, `86 <63>`. Write only.

use super::{
    report, report_filled, rgb_bytes, zone_colors, Protocol, Step, PACKET_LEN, PID_MM530, PID_MM531,
};
use crate::device::{Rgb, ZoneInfo};

pub(crate) const RGB_LED_COUNT: usize = 4;
pub(crate) const MONITOR_LEDS: usize = 47;
pub(crate) const GD160_LEDS_PER_SIDE: usize = 96;

/// Bytes of colour data per monitor/desk side (7 packets).
const SIDE_DATA_LEN: usize = 436;
const FIRST_PACKET_DATA: usize = PACKET_LEN - 7;
const PACKET_DATA: usize = PACKET_LEN - 2;

// ---------------------------------------------------------------------------
// MP750
// ---------------------------------------------------------------------------

/// `speed_mode_data[MP750_SPEED_NORMAL]`.
const MP750_SPEED_NORMAL: u8 = 0x80;

pub(crate) struct Mp750Protocol;

impl Protocol for Mp750Protocol {
    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], _first: bool) -> Vec<Step> {
        let c = colors.first().copied().unwrap_or_default();
        vec![Step::Write(report(&[
            0x01,
            0x04,
            c.r,
            c.g,
            c.b,
            MP750_SPEED_NORMAL,
        ]))]
    }
}

// ---------------------------------------------------------------------------
// MasterMouse
// ---------------------------------------------------------------------------

const MM_MODE_CUSTOM: u8 = 0xB0;
const MM5XX_COMMAND: u8 = 0x2C;
const MM7XX_COMMAND: u8 = 0x2B;

pub(crate) struct MasterMouseProtocol {
    mm5xx: bool,
}

impl MasterMouseProtocol {
    pub(crate) fn new(product_id: u16) -> MasterMouseProtocol {
        MasterMouseProtocol {
            mm5xx: product_id == PID_MM530 || product_id == PID_MM531,
        }
    }

    /// Wheel, (buttons on MM530), logo.
    pub(crate) fn led_count(&self) -> usize {
        if self.mm5xx {
            3
        } else {
            2
        }
    }

    fn command(&self) -> u8 {
        if self.mm5xx {
            MM5XX_COMMAND
        } else {
            MM7XX_COMMAND
        }
    }

    fn direct_packet(&self, colors: &[Rgb]) -> Vec<u8> {
        let get = |index: usize| colors.get(index).copied().unwrap_or_default();
        let wheel = get(0);
        let (buttons, logo) = if self.mm5xx {
            (get(1), get(2))
        } else {
            (Rgb::BLACK, get(1))
        };
        let (buttons_at, wheel_at) = if self.mm5xx { (5, 11) } else { (11, 5) };

        let mut buffer = report(&[0x51, 0xA8, 0x00, 0x00]);
        buffer[buttons_at..buttons_at + 3].copy_from_slice(&[buttons.r, buttons.g, buttons.b]);
        buffer[8..11].copy_from_slice(&[logo.r, logo.g, logo.b]);
        buffer[wheel_at..wheel_at + 3].copy_from_slice(&[wheel.r, wheel.g, wheel.b]);
        buffer
    }
}

impl Protocol for MasterMouseProtocol {
    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], first: bool) -> Vec<Step> {
        let mut steps = Vec::new();

        if first {
            // SendInitPacket(), then SendUpdate(CUSTOM, speed 0, black, 0xFF)
            steps.push(Step::WriteRead(report(&[0x41, 0x80])));
            steps.push(Step::WriteRead(report(&[0x51, 0x30, 0x00, 0x00])));

            let mut mode = report_filled(&[0x51, self.command(), 0x00, 0x00], 0x00);
            mode[5] = MM_MODE_CUSTOM;
            mode[6] = 0x00;
            mode[7] = 0x20;
            mode[8] = 0xFF;
            mode[9] = 0xFF;
            mode[10] = 0xFF;
            for byte in &mut mode[17..] {
                *byte = 0xFF;
            }
            steps.push(Step::WriteRead(mode));
            steps.push(Step::WriteRead(report(&[
                0x51,
                0x28,
                0x00,
                0x00,
                MM_MODE_CUSTOM,
            ])));
        }

        steps.push(Step::WriteRead(self.direct_packet(colors)));
        steps
    }
}

// ---------------------------------------------------------------------------
// MM711 and MM712
// ---------------------------------------------------------------------------

pub(crate) struct Mm711Protocol;

impl Protocol for Mm711Protocol {
    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], first: bool) -> Vec<Step> {
        let wheel = colors.first().copied().unwrap_or_default();
        let logo = colors.get(1).copied().unwrap_or_default();
        let mut steps = Vec::new();

        if first {
            steps.push(Step::WriteRead(report(&[0x41, 0x80])));
        }

        steps.push(Step::WriteRead(report(&[
            0x51, 0xA8, 0x00, 0x00, wheel.r, wheel.g, wheel.b, logo.r, logo.g, logo.b,
        ])));
        steps
    }
}

pub(crate) struct Mm712Protocol;

impl Protocol for Mm712Protocol {
    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], first: bool) -> Vec<Step> {
        let c = colors.first().copied().unwrap_or_default();
        let mut steps = Vec::new();

        if first {
            steps.push(Step::Write(report(&[0x5A, 0x81, 0x02])));
        }

        steps.push(Step::Write(report(&[0x5A, 0x81, 0x03, c.r, c.g, c.b])));
        steps
    }
}

// ---------------------------------------------------------------------------
// Radeon RX 6000
// ---------------------------------------------------------------------------

const R6000_MODE_DIRECT: u8 = 0x00;

pub(crate) struct GpuProtocol {
    pub rx6900: bool,
}

impl Protocol for GpuProtocol {
    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], _first: bool) -> Vec<Step> {
        let c = colors.first().copied().unwrap_or_default();
        let mode = R6000_MODE_DIRECT;
        let mut steps = vec![Step::WriteRead(report(&[0x41, 0x80]))];

        if self.rx6900 {
            // Second colour of Direct is black
            steps.push(Step::WriteRead(report(&[
                0x51, 0x9C, 0x01, 0x00, c.r, c.g, c.b, 0x00, 0x00, 0x00,
            ])));
        }

        let mut main = report_filled(&[], 0xFF);
        main[1..8].copy_from_slice(&[0x51, 0x2C, 0x01, 0x00, mode, 0xFF, 0x00]);
        main[0x08] = 0xFF;
        main[0x0A] = 0xFF;
        main[0x0B..0x0E].copy_from_slice(&[c.r, c.g, c.b]);
        main[0x0E..0x11].copy_from_slice(&[0x00, 0x00, 0x00]);
        steps.push(Step::Write(main));

        let mut config = report(&[0x51, 0xA0, 0x01, 0x00, 0x00, 0x03, 0x00, 0x00, 0x05, 0x06]);
        for byte in &mut config[0x0B..0x1A] {
            *byte = mode;
        }
        steps.push(Step::WriteRead(config));
        steps.push(Step::WriteRead(report(&[0x51, 0x28, 0x00, 0x00, 0xE0])));
        steps
    }
}

// ---------------------------------------------------------------------------
// RGB LED controller
// ---------------------------------------------------------------------------

const RGBC_MODE_MULTIPLE: u8 = 0x04;

pub(crate) struct RgbControllerProtocol;

impl Protocol for RgbControllerProtocol {
    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], _first: bool) -> Vec<Step> {
        let get = |index: usize| colors.get(index).copied().unwrap_or_default();
        let custom_start = report(&[0x51, 0x30]);

        let mut custom = report(&[0x51, 0xA8]);
        for led in 0..RGB_LED_COUNT {
            let c = get(led);
            let at = 5 + led * 3;
            custom[at..at + 3].copy_from_slice(&[c.r, c.g, c.b]);
        }

        // SendSetConfig(MULTIPLE, speed 0, brightness 0xFF, colour 1, black)
        let first = get(0);
        let mut config = report_filled(&[0x51, 0x2C, 0x00], 0x00);
        config[5] = RGBC_MODE_MULTIPLE;
        config[6] = 0x00;
        config[7] = 0x00;
        config[8] = 0xFF;
        config[9] = 0xFF;
        config[10] = 0xFF;
        config[11..14].copy_from_slice(&[first.r, first.g, first.b]);
        config[14..17].copy_from_slice(&[0x00, 0x00, 0x00]);
        for byte in &mut config[17..] {
            *byte = 0xFF;
        }

        vec![
            Step::WriteRead(report(&[0x41, 0x80])),
            Step::WriteRead(custom_start.clone()),
            Step::WriteRead(custom),
            Step::WriteRead(report(&[0x51, 0x28, 0x00, 0x00, RGBC_MODE_MULTIPLE])),
            Step::WriteRead(custom_start),
            Step::WriteRead(config),
            Step::WriteRead(report(&[0x41, 0x00])),
        ]
    }
}

// ---------------------------------------------------------------------------
// Monitors and the GD160 desk
// ---------------------------------------------------------------------------

/// The 7 packets of one side: header bytes, then the colour data.
fn side_packets(header: [u8; 5], data: &[u8]) -> Vec<Step> {
    let mut padded = data.to_vec();
    padded.resize(SIDE_DATA_LEN, 0x00);
    let mut steps = Vec::with_capacity(7);
    let mut offset = 0;

    for packet in 0..7u8 {
        let mut buffer = vec![0u8; PACKET_LEN];
        buffer[1] = if packet < 6 { packet } else { 0x86 };

        if packet == 0 {
            buffer[2..7].copy_from_slice(&header);
            buffer[7..].copy_from_slice(&padded[..FIRST_PACKET_DATA]);
            offset += FIRST_PACKET_DATA;
        } else {
            buffer[2..].copy_from_slice(&padded[offset..offset + PACKET_DATA]);
            offset += PACKET_DATA;
        }

        steps.push(Step::Write(buffer));
    }

    steps
}

pub(crate) struct MonitorProtocol;

impl Protocol for MonitorProtocol {
    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], first: bool) -> Vec<Step> {
        let mut steps = Vec::new();

        if first {
            steps.push(Step::Write(report(&[0x80, 0x07, 0x02, 0x02, 0x00, 0x01])));
        }

        steps.extend(side_packets(
            [0x07, 0x02, 0x02, 0x01, 0x80],
            &rgb_bytes(colors),
        ));
        steps
    }
}

pub(crate) struct Gd160Protocol;

impl Protocol for Gd160Protocol {
    fn plan(&self, zones: &[ZoneInfo], colors: &[Rgb], first: bool) -> Vec<Step> {
        let mut steps = Vec::new();

        if first {
            for side in 1..=2u8 {
                steps.push(Step::Write(report(&[0x80, 0x07, 0x02, side, 0x00, 0x01])));
            }
        }

        for side in 1..=2u8 {
            let data = rgb_bytes(zone_colors(zones, colors, usize::from(side - 1)));
            steps.extend(side_packets([0x07, 0x02, side, 0x01, 0xFF], &data));
        }

        steps
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn reports(steps: &[Step]) -> Vec<Vec<u8>> {
        steps.iter().map(|s| s.report().to_vec()).collect()
    }

    const RED: Rgb = Rgb::new(0x11, 0x22, 0x33);
    const BLUE: Rgb = Rgb::new(0x44, 0x55, 0x66);
    const GREEN: Rgb = Rgb::new(0x77, 0x88, 0x99);

    #[test]
    fn mp750_static_packet() {
        let steps = Mp750Protocol.plan(&[], &[RED], true);
        assert_eq!(steps.len(), 1);
        assert_eq!(
            &steps[0].report()[..8],
            &[0, 0x01, 0x04, 0x11, 0x22, 0x33, 0x80, 0]
        );
        assert!(matches!(steps[0], Step::Write(_)));
    }

    #[test]
    fn master_mouse_layouts() {
        let mm530 = MasterMouseProtocol::new(PID_MM530);
        assert_eq!(mm530.led_count(), 3);
        let r = reports(&mm530.plan(&[], &[RED, BLUE, GREEN], false));
        assert_eq!(r.len(), 1);
        // wheel at 11-13, buttons at 5-7, logo at 8-10
        assert_eq!(
            &r[0][..14],
            &[0, 0x51, 0xA8, 0, 0, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0x11, 0x22, 0x33]
        );

        let mm720 = MasterMouseProtocol::new(super::super::PID_MM720);
        assert_eq!(mm720.led_count(), 2);
        let r = reports(&mm720.plan(&[], &[RED, BLUE], true));
        assert_eq!(r.len(), 5);
        assert_eq!(&r[0][..3], &[0, 0x41, 0x80]);
        assert_eq!(&r[1][..5], &[0, 0x51, 0x30, 0, 0]);
        assert_eq!(
            &r[2][..12],
            &[0, 0x51, 0x2B, 0, 0, 0xB0, 0x00, 0x20, 0xFF, 0xFF, 0xFF, 0]
        );
        assert!(r[2][17..].iter().all(|&b| b == 0xFF));
        assert_eq!(&r[3][..6], &[0, 0x51, 0x28, 0, 0, 0xB0]);
        // wheel at 5-7, logo at 8-10, buttons (black) at 11-13
        assert_eq!(
            &r[4][..14],
            &[0, 0x51, 0xA8, 0, 0, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0, 0, 0]
        );
    }

    #[test]
    fn mm711_packets() {
        let r = reports(&Mm711Protocol.plan(&[], &[RED, BLUE], true));
        assert_eq!(&r[0][..3], &[0, 0x41, 0x80]);
        assert_eq!(
            &r[1][..11],
            &[0, 0x51, 0xA8, 0, 0, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66]
        );
    }

    #[test]
    fn gpu_packets() {
        let r = reports(&GpuProtocol { rx6900: true }.plan(&[], &[RED], false));
        assert_eq!(r.len(), 5);
        assert_eq!(&r[0][..3], &[0, 0x41, 0x80]);
        assert_eq!(
            &r[1][..11],
            &[0, 0x51, 0x9C, 0x01, 0, 0x11, 0x22, 0x33, 0, 0, 0]
        );
        assert_eq!(
            &r[2][..0x12],
            &[
                0, 0x51, 0x2C, 0x01, 0, 0x00, 0xFF, 0x00, 0xFF, 0xFF, 0xFF, 0x11, 0x22, 0x33, 0, 0,
                0, 0xFF
            ]
        );
        assert_eq!(
            &r[3][..0x0B],
            &[0, 0x51, 0xA0, 0x01, 0, 0, 0x03, 0, 0, 0x05, 0x06]
        );
        assert!(r[3][0x0B..0x1A].iter().all(|&b| b == 0));
        assert_eq!(&r[4][..6], &[0, 0x51, 0x28, 0, 0, 0xE0]);

        let r = reports(&GpuProtocol { rx6900: false }.plan(&[], &[RED], false));
        assert_eq!(r.len(), 4);
    }

    #[test]
    fn rgb_controller_packets() {
        let r = reports(&RgbControllerProtocol.plan(&[], &[RED, BLUE, GREEN, Rgb::WHITE], false));
        assert_eq!(r.len(), 7);
        assert_eq!(
            &r[2][..17],
            &[
                0, 0x51, 0xA8, 0, 0, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xFF,
                0xFF, 0xFF
            ]
        );
        assert_eq!(&r[3][..6], &[0, 0x51, 0x28, 0, 0, 0x04]);
        assert_eq!(
            &r[5][..17],
            &[0, 0x51, 0x2C, 0, 0, 0x04, 0, 0, 0xFF, 0xFF, 0xFF, 0x11, 0x22, 0x33, 0, 0, 0]
        );
        assert!(r[5][17..].iter().all(|&b| b == 0xFF));
        assert_eq!(&r[6][..3], &[0, 0x41, 0x00]);
        assert!(!r.iter().any(|p| p[1] == 0x50), "no save packet");
    }

    #[test]
    fn monitor_packets() {
        let colors: Vec<Rgb> = (0..MONITOR_LEDS as u8).map(|i| Rgb::new(i, i, i)).collect();
        let r = reports(&MonitorProtocol.plan(&[], &colors, true));
        assert_eq!(r.len(), 8);
        assert_eq!(&r[0][..7], &[0, 0x80, 0x07, 0x02, 0x02, 0x00, 0x01]);
        assert_eq!(
            &r[1][..10],
            &[0, 0x00, 0x07, 0x02, 0x02, 0x01, 0x80, 0, 0, 0]
        );
        // LED 19 starts at data byte 57: first packet holds 58 bytes
        assert_eq!(r[1][7 + 57], 19);
        assert_eq!(&r[2][..5], &[0, 0x01, 19, 19, 20]);
        assert_eq!(r[7][1], 0x86);
    }

    #[test]
    fn gd160_packets() {
        let zones = [
            ZoneInfo::fixed("Front Desk", GD160_LEDS_PER_SIDE),
            ZoneInfo::fixed("Back Desk", GD160_LEDS_PER_SIDE),
        ];
        let mut colors = vec![RED; GD160_LEDS_PER_SIDE];
        colors.extend(vec![BLUE; GD160_LEDS_PER_SIDE]);
        let r = reports(&Gd160Protocol.plan(&zones, &colors, true));
        assert_eq!(r.len(), 2 + 14);
        assert_eq!(&r[1][..7], &[0, 0x80, 0x07, 0x02, 0x02, 0x00, 0x01]);
        assert_eq!(
            &r[2][..10],
            &[0, 0x00, 0x07, 0x02, 0x01, 0x01, 0xFF, 0x11, 0x22, 0x33]
        );
        assert_eq!(
            &r[9][..10],
            &[0, 0x00, 0x07, 0x02, 0x02, 0x01, 0xFF, 0x44, 0x55, 0x66]
        );
        assert_eq!(r[15][1], 0x86);
    }
}
