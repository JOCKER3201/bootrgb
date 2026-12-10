//! Wireless Glorious Model O / D, over the dongle or the cable (OpenRGB
//! `SinowealthGMOWController`, `RGBController_GMOW`).
//!
//! OpenRGB gives these mice no LEDs, only modes with their own colours.
//! bootrgb shows one LED and uses the "Static" mode (4) for it, or "Off"
//! (0) for black (OpenRGB's Static turns pure black into 01 00 00). Every
//! change sends three 65-byte feature reports with report id 0, 50 ms
//! apart, exactly like `SetMode`:
//!
//! - the mode packet: byte 3 = 0x02, byte 4 = length (5), byte 5 = 0x02,
//!   byte 7 = 0x01, byte 8 = 0xFF, byte 9 = mode, byte 11 = rate (9 for
//!   Static and Off), bytes 12..14 = R, G, B;
//! - the wired brightness packet: bytes 3..6 = 0x02, byte 7 = 0x01, byte 8
//!   = brightness;
//! - the wireless brightness packet: the same with byte 7 = 0x00.
//!
//! bootrgb sends brightness 0xFF (OpenRGB's default is 0x7F).

use std::thread;
use std::time::Duration;

use super::FeatureIo;
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::hid::HidDevice;

/// `GMOW_PACKET_SIZE`: report id 0 plus 64 bytes.
const PACKET_SIZE: usize = 65;
const MODE_OFF: u8 = 0x00;
const MODE_STATIC: u8 = 0x04;
/// `GMOW_BRIGHTNESS_MAX`.
const BRIGHTNESS_MAX: u8 = 0xFF;
const PACKET_DELAY: Duration = Duration::from_millis(50);

/// The mode packet for a static colour (black selects "Off").
pub(super) fn mode_packet(color: Rgb) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[0x03] = 0x02;
    packet[0x05] = 0x02;
    packet[0x07] = 0x01;
    packet[0x08] = 0xFF;
    packet[0x04] = 0x05;
    packet[0x0B] = 0x09;

    if color == Rgb::BLACK {
        packet[0x09] = MODE_OFF;
    } else {
        packet[0x09] = MODE_STATIC;
        packet[0x0C] = color.r;
        packet[0x0D] = color.g;
        packet[0x0E] = color.b;
    }

    packet
}

/// The wired (`wired == true`) or wireless brightness packet.
pub(super) fn brightness_packet(wired: bool, brightness: u8) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[0x03] = 0x02;
    packet[0x04] = 0x02;
    packet[0x05] = 0x02;
    packet[0x06] = 0x02;
    packet[0x07] = u8::from(wired);
    packet[0x08] = brightness;
    packet
}

/// OpenRGB `SetMode` for Static/Off.
pub(super) fn write_static<I: FeatureIo>(
    io: &mut I,
    color: Rgb,
    delay: Duration,
) -> Result<(), Error> {
    let packets = [
        mode_packet(color),
        brightness_packet(true, BRIGHTNESS_MAX),
        brightness_packet(false, BRIGHTNESS_MAX),
    ];

    for packet in packets {
        thread::sleep(delay);
        io.send_feature(&packet)
            .map_err(|err| Error::io("Glorious wireless mouse", err))?;
    }

    Ok(())
}

pub(super) struct WirelessMouse {
    info: DeviceInfo,
    io: HidDevice,
}

impl WirelessMouse {
    pub(super) fn new(info: DeviceInfo, io: HidDevice) -> Self {
        WirelessMouse { info, io }
    }
}

impl Device for WirelessMouse {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);
        write_static(&mut self.io, color, PACKET_DELAY)
    }
}

#[cfg(test)]
mod tests {
    use super::super::fake::FakeIo;
    use super::*;

    #[test]
    fn static_and_off_packets() {
        let packet = mode_packet(Rgb::new(0x10, 0x20, 0x30));
        assert_eq!(
            &packet[..15],
            &[0, 0, 0, 0x02, 0x05, 0x02, 0, 0x01, 0xFF, 0x04, 0, 0x09, 0x10, 0x20, 0x30]
        );

        let off = mode_packet(Rgb::BLACK);
        assert_eq!(off[0x09], 0x00);
        assert_eq!(off[0x0B], 0x09);
        assert_eq!(&off[0x0C..0x0F], &[0, 0, 0]);
    }

    #[test]
    fn sends_mode_then_both_brightness_packets() {
        let mut io = FakeIo::default();
        write_static(&mut io, Rgb::WHITE, Duration::ZERO).unwrap();

        assert_eq!(io.sent.len(), 3);
        assert!(io
            .sent
            .iter()
            .all(|packet| packet.len() == 65 && packet[0] == 0));
        assert_eq!(&io.sent[1][3..9], &[2, 2, 2, 2, 1, 0xFF]);
        assert_eq!(&io.sent[2][3..9], &[2, 2, 2, 2, 0, 0xFF]);
    }
}
