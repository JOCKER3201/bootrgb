//! Genesis Xenon 200 (OpenRGB `GenesisXenon200Controller`,
//! `RGBController_GenesisXenon200`).
//!
//! OpenRGB gives this mouse no LEDs, only modes with a colour; bootrgb
//! shows one LED. Every change is OpenRGB's `SaveMode`: read feature
//! report 4 (154 bytes) from the data node, set byte 0x5D to the mode,
//! byte 0x60 to the mode value and bytes 0x61..0x63 to R, G, B, send it
//! back, then read feature report 8 (9 bytes) from the command node and
//! send the same bytes back to it (the device applies the new
//! configuration on that echo; it keeps the configuration itself, OpenRGB
//! marks every mode "automatic save").
//!
//! bootrgb uses "Static" (0x18) with the highest brightness value 0xA1
//! (OpenRGB's default is 0x51), and "Off" (0x11, value 0, colour 0) for
//! black. Stricter than OpenRGB: a failed read stops the write instead of
//! sending a buffer that was never filled.

use super::FeatureIo;
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::hid::HidDevice;

pub(super) const CONFIG_REPORT_ID: u8 = 0x04;
pub(super) const CONFIG_REPORT_SIZE: usize = 154;
pub(super) const APPLY_REPORT_ID: u8 = 0x08;
pub(super) const APPLY_REPORT_SIZE: usize = 9;

const MODE_STATIC: u8 = 0x18;
const MODE_OFF: u8 = 0x11;
/// `GENESIS_XENON_200_STATIC_BRIGHTESS_VALUES[2]`.
const STATIC_BRIGHTNESS_MAX: u8 = 0xA1;

/// The configuration with `color` in Static mode (black selects Off).
pub(super) fn static_config(config: &[u8], color: Rgb) -> Vec<u8> {
    let mut packet = vec![0u8; CONFIG_REPORT_SIZE];
    let length = config.len().min(CONFIG_REPORT_SIZE);
    packet[..length].copy_from_slice(&config[..length]);
    packet[0] = CONFIG_REPORT_ID;

    let (mode, value, color) = if color == Rgb::BLACK {
        (MODE_OFF, 0, Rgb::BLACK)
    } else {
        (MODE_STATIC, STATIC_BRIGHTNESS_MAX, color)
    };

    packet[0x5D] = mode;
    packet[0x60] = value;
    packet[0x61] = color.r;
    packet[0x62] = color.g;
    packet[0x63] = color.b;
    packet
}

/// OpenRGB `SaveMode`. `command` is `None` when both reports live on the
/// data node.
pub(super) fn write_static<I: FeatureIo>(
    data: &mut I,
    command: Option<&mut I>,
    color: Rgb,
) -> Result<(), Error> {
    let mut config = vec![0u8; CONFIG_REPORT_SIZE];
    config[0] = CONFIG_REPORT_ID;
    data.get_feature(&mut config)
        .map_err(|err| Error::io("Genesis Xenon 200: reading the configuration", err))?;
    data.send_feature(&static_config(&config, color))
        .map_err(|err| Error::io("Genesis Xenon 200: writing the configuration", err))?;

    let command = match command {
        Some(command) => command,
        None => data,
    };
    let mut apply = [0u8; APPLY_REPORT_SIZE];
    apply[0] = APPLY_REPORT_ID;
    command
        .get_feature(&mut apply)
        .map_err(|err| Error::io("Genesis Xenon 200: reading report 8", err))?;
    command
        .send_feature(&apply)
        .map_err(|err| Error::io("Genesis Xenon 200: writing report 8", err))?;
    Ok(())
}

pub(super) struct GenesisXenon200 {
    info: DeviceInfo,
    data: HidDevice,
    command: Option<HidDevice>,
}

impl GenesisXenon200 {
    pub(super) fn new(info: DeviceInfo, data: HidDevice, command: Option<HidDevice>) -> Self {
        GenesisXenon200 {
            info,
            data,
            command,
        }
    }
}

impl Device for GenesisXenon200 {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);
        write_static(&mut self.data, self.command.as_mut(), color)
    }
}

#[cfg(test)]
mod tests {
    use super::super::fake::FakeIo;
    use super::*;

    #[test]
    fn static_and_off_layout() {
        let config = vec![0x55; CONFIG_REPORT_SIZE];
        let packet = static_config(&config, Rgb::new(1, 2, 3));

        assert_eq!(packet.len(), 154);
        assert_eq!(packet[0], 0x04);
        assert_eq!(packet[0x5D], 0x18);
        assert_eq!(packet[0x5E], 0x55);
        assert_eq!(&packet[0x60..0x64], &[0xA1, 1, 2, 3]);

        let off = static_config(&config, Rgb::BLACK);
        assert_eq!(off[0x5D], 0x11);
        assert_eq!(&off[0x60..0x64], &[0, 0, 0, 0]);
    }

    #[test]
    fn echoes_report_8_on_the_command_node() {
        let mut data = FakeIo::answering(0x04, vec![0x04; 154]);
        let mut command = FakeIo::answering(0x08, vec![0x08, 1, 2, 3, 4, 5, 6, 7, 8]);
        write_static(&mut data, Some(&mut command), Rgb::WHITE).unwrap();

        assert_eq!(data.sent.len(), 1);
        assert_eq!(command.sent, [vec![0x08, 1, 2, 3, 4, 5, 6, 7, 8]]);
    }
}
