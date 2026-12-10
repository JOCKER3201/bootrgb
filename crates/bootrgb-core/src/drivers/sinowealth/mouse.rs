//! Wired Glorious Model O / D and Everest GT-100 (OpenRGB
//! `SinowealthController`, `RGBController_Sinowealth`).
//!
//! The mouse keeps its whole configuration (DPI, polling rate, lighting) in
//! feature report 4. Every change is read-modify-write, exactly like
//! OpenRGB's `SetMode`:
//!
//! 1. send `05 11 00 00 00 00` (feature report 5, "read configuration") on
//!    the command node; it must accept all 6 bytes;
//! 2. read feature report 4 (520 bytes) from the data node; at least 131
//!    bytes must come back;
//! 3. take the first 167 bytes of it, set byte 3 to 0x7B ("write"), byte 6
//!    to 0, byte 0x35 to the mode and the mode's parameters, and send the
//!    520-byte feature report 4 back on the data node;
//! 4. wait 50 ms (the configuration reads back as zeros from 0x2C onward
//!    right after a write).
//!
//! bootrgb uses OpenRGB's "Custom" mode (value 0x02): byte 0x38 is the
//! brightness in the high nibble (bootrgb: 4, the highest level; OpenRGB
//! defaults to 2) and bytes 0x39..0x3B are the colour as R, B, G. OpenRGB
//! leaves bytes 167..519 of its stack buffer uninitialised; bootrgb sends
//! zeros there.

use std::thread;
use std::time::Duration;

use super::FeatureIo;
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::hid::HidDevice;

pub(super) const CONFIG_REPORT_ID: u8 = 0x04;
/// `SINOWEALTH_CONFIG_REPORT_SIZE`.
pub(super) const CONFIG_REPORT_SIZE: usize = 520;
/// `SINOWEALTH_CONFIG_SIZE`: the part of the configuration written back.
const CONFIG_SIZE: usize = 167;
/// `SINOWEALTH_CONFIG_SIZE_MIN`.
const CONFIG_SIZE_MIN: usize = 131;
/// The "read configuration" request (`GetProfile`).
pub(super) const CONFIG_REQUEST: [u8; 6] = [0x05, 0x11, 0x00, 0x00, 0x00, 0x00];

/// `GLORIOUS_MODE_STATIC`, OpenRGB's "Custom" mode.
const MODE_STATIC: u8 = 0x02;
/// `GLORIOUS_BRIGHTNESS_HIGH`.
const BRIGHTNESS_HIGH: u8 = 0x04;
const SETTLE_TIME: Duration = Duration::from_millis(50);

/// Builds the configuration write for a static colour from the
/// configuration read back from the mouse.
pub(super) fn static_config(config: &[u8], color: Rgb) -> Vec<u8> {
    let mut packet = vec![0u8; CONFIG_REPORT_SIZE];
    let length = config.len().min(CONFIG_SIZE);
    packet[..length].copy_from_slice(&config[..length]);

    packet[0x00] = CONFIG_REPORT_ID;
    packet[0x03] = 0x7B;
    packet[0x06] = 0x00;
    packet[0x35] = MODE_STATIC;
    packet[0x38] = (BRIGHTNESS_HIGH & 0x0F) << 4;
    packet[0x39] = color.r;
    packet[0x3A] = color.b;
    packet[0x3B] = color.g;
    packet
}

/// Reads the configuration and writes it back with `color` (OpenRGB
/// `GetProfile` + `SetMode`). `command` is `None` when the command and data
/// collections are the same node.
pub(super) fn write_static<I: FeatureIo>(
    data: &mut I,
    command: Option<&mut I>,
    color: Rgb,
) -> Result<(), Error> {
    let sent = match command {
        Some(command) => command.send_feature(&CONFIG_REQUEST),
        None => data.send_feature(&CONFIG_REQUEST),
    }
    .map_err(|err| Error::io("Sinowealth mouse: configuration request", err))?;

    if sent != CONFIG_REQUEST.len() {
        return Err(Error::protocol(format!(
            "Sinowealth mouse: configuration request took {sent} of 6 bytes"
        )));
    }

    let mut config = vec![0u8; CONFIG_REPORT_SIZE];
    config[0] = CONFIG_REPORT_ID;
    let length = data
        .get_feature(&mut config)
        .map_err(|err| Error::io("Sinowealth mouse: reading the configuration", err))?;

    if length < CONFIG_SIZE_MIN {
        return Err(Error::protocol(format!(
            "Sinowealth mouse: configuration has {length} bytes, expected at least {CONFIG_SIZE_MIN}"
        )));
    }

    data.send_feature(&static_config(&config, color))
        .map_err(|err| Error::io("Sinowealth mouse: writing the configuration", err))?;
    thread::sleep(SETTLE_TIME);
    Ok(())
}

pub(super) struct SinowealthMouse {
    info: DeviceInfo,
    data: HidDevice,
    command: Option<HidDevice>,
}

impl SinowealthMouse {
    pub(super) fn new(info: DeviceInfo, data: HidDevice, command: Option<HidDevice>) -> Self {
        SinowealthMouse {
            info,
            data,
            command,
        }
    }
}

impl Device for SinowealthMouse {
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

    fn stored_config() -> Vec<u8> {
        (0..CONFIG_REPORT_SIZE).map(|i| (i % 251) as u8).collect()
    }

    #[test]
    fn static_packet_layout() {
        let packet = static_config(&stored_config(), Rgb::new(0x11, 0x22, 0x33));

        assert_eq!(packet.len(), 520);
        assert_eq!(packet[0], 0x04);
        assert_eq!(packet[3], 0x7B);
        assert_eq!(packet[6], 0x00);
        assert_eq!(packet[0x35], 0x02);
        assert_eq!(packet[0x38], 0x40);
        // R, B, G
        assert_eq!(&packet[0x39..0x3C], &[0x11, 0x33, 0x22]);
        // Untouched configuration bytes are kept up to 167, zero after
        assert_eq!(packet[0x10], 0x10);
        assert_eq!(packet[166], 166);
        assert!(packet[167..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn read_modify_write_sequence() {
        let mut data = FakeIo::answering(0x04, stored_config());
        let mut command = FakeIo::default();
        write_static(&mut data, Some(&mut command), Rgb::new(1, 2, 3)).unwrap();

        assert_eq!(command.sent, [CONFIG_REQUEST.to_vec()]);
        assert_eq!(data.reads, 1);
        assert_eq!(data.sent.len(), 1);
        assert_eq!(&data.sent[0][0x39..0x3C], &[1, 3, 2]);
    }

    #[test]
    fn short_configuration_is_not_written_back() {
        let mut data = FakeIo::answering(0x04, vec![0x04; 64]);
        assert!(write_static(&mut data, None, Rgb::WHITE).is_err());
        // Only the request went out
        assert_eq!(data.sent, [CONFIG_REQUEST.to_vec()]);
    }
}
