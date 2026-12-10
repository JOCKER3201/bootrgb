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

use super::{report, rgb_bytes, zone_colors, Protocol, Step, PACKET_LEN};
use crate::device::{Rgb, ZoneInfo};
use crate::error::Error;

pub(crate) const ARGB_FW0023: &str = "A202011171238";
pub(crate) const ARGB_FW0028: &str = "A202105291658";
pub(crate) const SMALL_ARGB_FW0012: &str = "A202104052336";

const ARGB_PORTS: usize = 4;
const MAX_LEDS: usize = 48;

const ARGB_MODE_DIRECT_FUNCTION: [u8; 4] = [0x80, 0x01, 0x01, 0x02];
const RGB_MODE_STATIC: u8 = 0x05;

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

pub(crate) struct ArgbProtocol;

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
}

#[cfg(test)]
mod tests {
    use super::*;

    fn reports(steps: &[Step]) -> Vec<Vec<u8>> {
        steps.iter().map(|s| s.report().to_vec()).collect()
    }

    #[test]
    fn argb_direct_packets() {
        let mut zones = argb_zones();
        zones[1].led_count = 20;
        let mut colors: Vec<Rgb> = (0..20u8).map(|i| Rgb::new(i, i + 100, 200)).collect();
        colors.push(Rgb::new(9, 8, 7));

        let r = reports(&ArgbProtocol.plan(&zones, &colors, true));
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

        let r = reports(&ArgbProtocol.plan(&zones, &colors, false));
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
}
