//! ZET Fury Pro (OpenRGB `SinowealthController1007`,
//! `RGBController_Sinowealth1007`).
//!
//! Seven LEDs around the mouse. The state lives in feature report 4
//! (59 bytes); OpenRGB's `SendPacket` reads it, sets byte 21 to the mode
//! plus speed, byte 22 to the direction and bytes 23..43 to seven RGB
//! colours, and sends it back. bootrgb uses OpenRGB's per-LED "Custom" mode
//! with its defaults: mode 0x60 + speed 2 = 0x62, direction 0x00.

use super::FeatureIo;
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::hid::HidDevice;

pub(super) const STATE_REPORT_ID: u8 = 0x04;
/// `ZET_FURY_PRO_STATE_BUFFER_LENGTH`.
pub(super) const STATE_LENGTH: usize = 59;
const MODE_OFFSET: usize = 21;
const DIRECTION_OFFSET: usize = 22;
const COLORS_OFFSET: usize = 23;
/// `ZET_FURY_PRO_MODE_CUSTOM + ZET_FURY_PRO_SPEED_DEF`.
const MODE_CUSTOM_DEFAULT_SPEED: u8 = 0x60 + 2;
/// `ZET_FURY_PRO_DIR_RIGHT`.
const DIRECTION_RIGHT: u8 = 0x00;

/// OpenRGB's LED names, in colour order.
pub(super) const LED_NAMES: [&str; 7] = [
    "Top Left",
    "Middle Left",
    "Bottom Left",
    "Bottom Middle",
    "Bottom Right",
    "Middle Right",
    "Top Right",
];

/// The state report with `colors` in the per-LED mode.
pub(super) fn custom_state(state: &[u8], colors: &[Rgb]) -> Vec<u8> {
    let mut packet = vec![0u8; STATE_LENGTH];
    let length = state.len().min(STATE_LENGTH);
    packet[..length].copy_from_slice(&state[..length]);
    packet[0] = STATE_REPORT_ID;

    for (led, chunk) in packet[COLORS_OFFSET..COLORS_OFFSET + 3 * LED_NAMES.len()]
        .as_chunks_mut::<3>()
        .0
        .iter_mut()
        .enumerate()
    {
        let color = colors.get(led).copied().unwrap_or(Rgb::BLACK);
        chunk.copy_from_slice(&[color.r, color.g, color.b]);
    }

    packet[MODE_OFFSET] = MODE_CUSTOM_DEFAULT_SPEED;
    packet[DIRECTION_OFFSET] = DIRECTION_RIGHT;
    packet
}

/// OpenRGB `GetProfile` + `SendPacket`.
pub(super) fn write_custom<I: FeatureIo>(io: &mut I, colors: &[Rgb]) -> Result<(), Error> {
    let mut state = vec![0u8; STATE_LENGTH];
    state[0] = STATE_REPORT_ID;
    io.get_feature(&mut state)
        .map_err(|err| Error::io("ZET Fury Pro: reading the state", err))?;
    io.send_feature(&custom_state(&state, colors))
        .map_err(|err| Error::io("ZET Fury Pro: writing the state", err))?;
    Ok(())
}

pub(super) struct ZetFuryPro {
    info: DeviceInfo,
    io: HidDevice,
}

impl ZetFuryPro {
    pub(super) fn new(info: DeviceInfo, io: HidDevice) -> Self {
        ZetFuryPro { info, io }
    }
}

impl Device for ZetFuryPro {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        write_custom(&mut self.io, colors)
    }
}

#[cfg(test)]
mod tests {
    use super::super::fake::FakeIo;
    use super::*;

    #[test]
    fn custom_state_layout() {
        let state = vec![0xEE; STATE_LENGTH];
        let colors: Vec<Rgb> = (0..7).map(|i| Rgb::new(i, 0x10 + i, 0x20 + i)).collect();
        let packet = custom_state(&state, &colors);

        assert_eq!(packet.len(), 59);
        assert_eq!(packet[0], 0x04);
        assert_eq!(packet[20], 0xEE);
        assert_eq!(packet[21], 0x62);
        assert_eq!(packet[22], 0x00);
        assert_eq!(&packet[23..26], &[0, 0x10, 0x20]);
        assert_eq!(&packet[41..44], &[6, 0x16, 0x26]);
        assert_eq!(packet[44], 0xEE);
    }

    #[test]
    fn reads_then_writes() {
        let mut io = FakeIo::answering(0x04, vec![0x04; STATE_LENGTH]);
        write_custom(&mut io, &[Rgb::WHITE; 7]).unwrap();

        assert_eq!(io.reads, 1);
        assert_eq!(io.sent.len(), 1);
        assert_eq!(io.sent[0][23], 0xFF);
    }
}
