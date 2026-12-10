// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Lian Li Strimer L Connect (0cf2:a200), OpenRGB
//! `LianLiStrimerLConnectController`: six 20-LED strips of the 24-pin ATX
//! cable and six 27-LED strips of the 8-pin GPU cable. Every packet is a
//! 255-byte output report with id 0xE0; colours are in R, B, G order.

use super::{import_hid, is_hub_interface, open_hid, write_reports, zone_colors, ENE_VID, VENDOR};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const STRIMER_PID: u16 = 0xA200;
const NAME: &str = "Lian Li Strimer L Connect";

const PACKET_SIZE: usize = 255;
const REPORT_ID: u8 = 0xE0;
const MODE_COMMAND: u8 = 0x10;
const COLOUR_COMMAND: u8 = 0x30;
const MODE_DIRECT: u8 = 0x01;
/// `speed_data[0]`: OpenRGB's Direct mode keeps speed 0.
const SPEED_DIRECT: u8 = 0x02;
/// Direction byte for OpenRGB direction 0.
const DIRECTION_DIRECT: u8 = 0x01;
/// `brightness_data[4]`, 100 % (see the module header of `lian_li`).
const BRIGHTNESS_100: u8 = 0x00;

const STRIPS: usize = 12;
const ATX_STRIP_LEDS: usize = 20;
const GPU_STRIP_LEDS: usize = 27;

/// OpenRGB `Init_Controller()`: `24 Pin ATX Strip 0..5`, `8 Pin GPU Strip
/// 0..5`.
fn zones() -> Vec<ZoneInfo> {
    let split = STRIPS / 2;
    (0..split)
        .map(|index| ZoneInfo::fixed(format!("24 Pin ATX Strip {index}"), ATX_STRIP_LEDS))
        .chain(
            (0..split)
                .map(|index| ZoneInfo::fixed(format!("8 Pin GPU Strip {index}"), GPU_STRIP_LEDS)),
        )
        .collect()
}

fn packet(head: &[u8]) -> Vec<u8> {
    let mut packet = vec![0u8; PACKET_SIZE];
    packet[..head.len()].copy_from_slice(head);
    packet
}

/// `DeviceUpdateLEDs()` in Direct mode: per strip `SetLedsDirect()` and
/// `SetMode()`, then `SendApply()`.
pub(super) fn reports(strips: &[Vec<Rgb>]) -> Vec<Vec<u8>> {
    let mut reports = Vec::new();

    for (zone, leds) in strips.iter().take(STRIPS).enumerate() {
        let mut colours = packet(&[REPORT_ID, COLOUR_COMMAND | zone as u8]);
        for (slot, color) in colours[2..].as_chunks_mut::<3>().0.iter_mut().zip(leds) {
            slot.copy_from_slice(&[color.r, color.b, color.g]);
        }
        reports.push(colours);
        reports.push(packet(&[
            REPORT_ID,
            MODE_COMMAND | zone as u8,
            MODE_DIRECT,
            SPEED_DIRECT,
            DIRECTION_DIRECT,
            BRIGHTNESS_100,
        ]));
    }

    reports.push(packet(&[REPORT_ID, 0x2C, 0x0F, 0xFF]));
    reports
}

struct StrimerLConnect {
    info: DeviceInfo,
    device: HidDevice,
}

impl Device for StrimerLConnect {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let reports = reports(&zone_colors(&self.info, colors));
        write_reports(&mut self.device, &self.info.name, &reports, None)
    }
}

/// OpenRGB `DetectLianLiStrimerControllers`.
pub(super) struct StrimerLConnectDriver;

impl Driver for StrimerLConnectDriver {
    fn name(&self) -> &'static str {
        "lian_li_strimer_l_connect"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_hub_interface(info, STRIMER_PID))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in nodes {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let Some(device) = open_hid(ctx, &info, NAME) else {
                continue;
            };

            devices.push(Box::new(StrimerLConnect {
                info: DeviceInfo {
                    id: info.stable_id(),
                    name: NAME.into(),
                    vendor: VENDOR.into(),
                    kind: DeviceKind::LedStrip,
                    location: info.location(),
                    driver: self.name().into(),
                    zones: zones(),
                },
                device,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, &[NAME], &[(ENE_VID, STRIMER_PID)], false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zone_layout() {
        let zones = zones();
        assert_eq!(zones.len(), 12);
        assert_eq!(zones[0], ZoneInfo::fixed("24 Pin ATX Strip 0", 20));
        assert_eq!(zones[6], ZoneInfo::fixed("8 Pin GPU Strip 0", 27));
        assert_eq!(zones[11].name, "8 Pin GPU Strip 5");
        assert_eq!(zones.iter().map(|zone| zone.led_count).sum::<usize>(), 282);
    }

    #[test]
    fn direct_reports() {
        let mut strips: Vec<Vec<Rgb>> = zones()
            .iter()
            .map(|zone| vec![Rgb::BLACK; zone.led_count])
            .collect();
        strips[7][26] = Rgb::new(1, 2, 3);
        let reports = reports(&strips);

        assert_eq!(reports.len(), 25);
        assert!(reports.iter().all(|report| report.len() == 255));
        assert_eq!(&reports[14][..2], &[0xE0, 0x37]);
        assert_eq!(&reports[14][2 + 26 * 3..2 + 27 * 3], &[1, 3, 2]);
        assert_eq!(&reports[15][..6], &[0xE0, 0x17, 0x01, 0x02, 0x01, 0x00]);
        assert_eq!(&reports[24][..5], &[0xE0, 0x2C, 0x0F, 0xFF, 0x00]);
    }
}
