// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Lian Li Universal Screen LED ring (0416:8050), OpenRGB
//! `LianLiUniversalScreenController`: 60 LEDs around the screen (the screen
//! itself is not touched), sent as 64-byte bulk packets
//! `11 <first LED> 00 00 <20 x R G B>` to OUT endpoint 1 of interface 0.
//!
//! OpenRGB offers a single "Direct" mode; [`Device::set_mode`] sends the
//! colours like [`Device::set_colors`].

use std::io;
use std::time::Duration;

use super::{find_usb_device, import_colors, io_error, NUVOTON_VID, VENDOR};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::usb::{self, UsbDevice};

/// OpenRGB `UNIVERSAL_SCREEN_LED_PID`.
const SCREEN_PID: u16 = 0x8050;
const NAME: &str = "Lian Li Universal Screen";

const LEDS: usize = 60;
const LEDS_PER_PACKET: usize = 20;
const PACKET_SIZE: usize = 64;
const INTERFACE: u32 = 0;
const ENDPOINT_OUT: u8 = 0x01;
const BULK_TIMEOUT: Duration = Duration::from_millis(25);

/// The RGBController's only mode.
fn screen_modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

/// `SetLedColors()`: packets of 20 LEDs.
pub(super) fn packets(colors: &[Rgb]) -> Vec<[u8; PACKET_SIZE]> {
    colors
        .chunks(LEDS_PER_PACKET)
        .enumerate()
        .map(|(index, chunk)| {
            let mut packet = [0u8; PACKET_SIZE];
            packet[0] = 0x11;
            packet[1] = (index * LEDS_PER_PACKET) as u8;
            for (slot, color) in packet[4..].as_chunks_mut::<3>().0.iter_mut().zip(chunk) {
                slot.copy_from_slice(&[color.r, color.g, color.b]);
            }
            packet
        })
        .collect()
}

struct UniversalScreen {
    info: DeviceInfo,
    device: UsbDevice,
    claimed: bool,
}

impl UniversalScreen {
    /// OpenRGB's detector: `libusb_detach_kernel_driver(dev, 0)` (result
    /// ignored), then `libusb_claim_interface(dev, 0)`.
    fn claim(&mut self) -> Result<(), Error> {
        if self.claimed {
            return Ok(());
        }

        let _ = self.device.detach_kernel_driver(INTERFACE);
        self.device
            .claim_interface(INTERFACE)
            .map_err(|err| io_error(&self.info.name, "claim interface 0", err))?;
        self.claimed = true;
        Ok(())
    }
}

impl Device for UniversalScreen {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.claim()?;

        for mut packet in packets(&colors[..colors.len().min(LEDS)]) {
            match self
                .device
                .bulk_transfer(ENDPOINT_OUT, &mut packet, BULK_TIMEOUT)
            {
                Ok(_) => {}
                // OpenRGB ignores the result; a slow screen may time out.
                Err(err) if err.kind() == io::ErrorKind::TimedOut => {}
                Err(err) => return Err(io_error(&self.info.name, "bulk write", err)),
            }
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        screen_modes()
    }

    /// `DeviceUpdateMode()` is `DeviceUpdateLEDs()`.
    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        if index >= screen_modes().len() {
            return Err(Error::unsupported(format!(
                "{}: no mode {index}",
                self.info.name
            )));
        }

        self.set_colors(colors)
    }
}

/// OpenRGB `DetectLianLiUniversalScreen`.
pub(super) struct UniversalScreenDriver;

impl Driver for UniversalScreenDriver {
    fn name(&self) -> &'static str {
        "lian_li_universal_screen"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in usb::enumerate() {
            if !info.matches(NUVOTON_VID, SCREEN_PID)
                || !ctx.claim(info.dev_path.display().to_string())
            {
                continue;
            }

            let device = match info.open() {
                Ok(device) => device,
                Err(err) => {
                    ctx.log(format!(
                        "cannot open {} ({NAME}): {err}",
                        info.dev_path.display()
                    ));
                    continue;
                }
            };

            devices.push(Box::new(UniversalScreen {
                info: DeviceInfo {
                    id: info.stable_id(),
                    name: NAME.into(),
                    vendor: VENDOR.into(),
                    kind: DeviceKind::Other,
                    location: format!("USB: {:04x}:{:04x}", info.vendor_id, info.product_id),
                    driver: self.name().into(),
                    zones: vec![ZoneInfo::fixed("Screen Lighting", LEDS)],
                },
                device,
                claimed: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.name != NAME {
            return None;
        }

        // OpenRGB opens the first 0416:8050 device; its location carries no
        // port numbers.
        let info = find_usb_device(NUVOTON_VID, SCREEN_PID, None)?;
        Some(DeviceConfig::new(
            info.stable_id(),
            controller.name.clone(),
            import_colors(controller),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::check_modes;

    #[test]
    fn direct_mode_only() {
        let modes = screen_modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].color_modes(), [crate::mode::ColorMode::PerLed]);
    }

    #[test]
    fn bulk_packets() {
        let mut colors = vec![Rgb::BLACK; LEDS];
        colors[0] = Rgb::new(1, 2, 3);
        colors[59] = Rgb::new(4, 5, 6);
        let packets = packets(&colors);

        assert_eq!(packets.len(), 3);
        assert_eq!(&packets[0][..7], &[0x11, 0, 0, 0, 1, 2, 3]);
        assert_eq!(&packets[1][..4], &[0x11, 20, 0, 0]);
        assert_eq!(&packets[2][..2], &[0x11, 40]);
        assert_eq!(&packets[2][4 + 19 * 3..4 + 20 * 3], &[4, 5, 6]);
    }
}
