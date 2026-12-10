// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Lian Li Galahad II Trinity AIO pump cap (0416:7373, Performance
//! 0416:7371, interface 2), OpenRGB `LianLiGAIITrinityController`: an inner
//! and an outer ring, each with one colour in OpenRGB's Direct mode (the
//! static colour effect for both rings). 64-byte output reports with id
//! 0x01; colours in R, G, B order.

use super::{import_hid, open_hid, write_reports, NUVOTON_VID, VENDOR};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

/// OpenRGB `GAII_USB_PID` and `GAII_Perf_USB_PID`.
const PRODUCT_IDS: [u16; 2] = [0x7373, 0x7371];
const INTERFACE: u8 = 0x02;
/// The RGBController name of both models.
const NAME: &str = "Lian Li GAII Trinity";

const PACKET_SIZE: usize = 64;
const REPORT_ID: u8 = 0x01;
const PT_RGB_CONTROL: u8 = 0x83;
const RING_BOTH: u8 = 0x02;
const MODE_STATIC_COLOR: u8 = 0x03;
/// OpenRGB's Direct mode default brightness `B_50`.
const BRIGHTNESS_DIRECT: u8 = 0x02;

const BA_PACKET_TYPE: usize = 0x01;
const BA_RING: usize = 0x06;
const BA_MODE: usize = 0x07;
const BA_BRIGHTNESS: usize = 0x08;
const BA_R0: usize = 0x0A;
const BA_R1: usize = 0x0D;

/// `SetMode_StaticColor(brightness, inner, outer)`.
pub(super) fn static_color_report(brightness: u8, inner: Rgb, outer: Rgb) -> Vec<u8> {
    let mut report = vec![0u8; PACKET_SIZE];
    report[0] = REPORT_ID;
    report[BA_PACKET_TYPE] = PT_RGB_CONTROL;
    report[0x05] = 0x13;
    report[BA_RING] = RING_BOTH;
    report[BA_MODE] = MODE_STATIC_COLOR;
    report[BA_BRIGHTNESS] = brightness;
    report[BA_R0..BA_R0 + 3].copy_from_slice(&[inner.r, inner.g, inner.b]);
    report[BA_R1..BA_R1 + 3].copy_from_slice(&[outer.r, outer.g, outer.b]);
    report
}

fn is_trinity(info: &HidDeviceInfo) -> bool {
    PRODUCT_IDS
        .iter()
        .any(|&product_id| info.matches(NUVOTON_VID, product_id))
        && info.interface_number == Some(INTERFACE)
}

struct Ga2Trinity {
    info: DeviceInfo,
    device: HidDevice,
}

impl Device for Ga2Trinity {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let inner = colors.first().copied().unwrap_or(Rgb::BLACK);
        let outer = colors.get(1).copied().unwrap_or(inner);
        let report = static_color_report(BRIGHTNESS_DIRECT, inner, outer);
        write_reports(&mut self.device, &self.info.name, &[report], None)
    }
}

/// OpenRGB `DetectLianLiGAIITrinity` ("Lian Li GA II Trinity" and
/// "... Performance").
pub(super) struct Ga2TrinityDriver;

impl Driver for Ga2TrinityDriver {
    fn name(&self) -> &'static str {
        "lian_li_ga2_trinity"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_trinity(info))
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

            devices.push(Box::new(Ga2Trinity {
                info: DeviceInfo {
                    id: info.stable_id(),
                    name: NAME.into(),
                    vendor: VENDOR.into(),
                    kind: DeviceKind::Cooler,
                    location: info.location(),
                    driver: self.name().into(),
                    zones: vec![ZoneInfo::fixed("GAII Trinity", 2)],
                },
                device,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let ids = PRODUCT_IDS.map(|product_id| (NUVOTON_VID, product_id));
        import_hid(controller, &[NAME], &ids, false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn static_colour_packet() {
        let report = static_color_report(
            BRIGHTNESS_DIRECT,
            Rgb::new(0x10, 0x20, 0x30),
            Rgb::new(0x40, 0x50, 0x60),
        );

        assert_eq!(report.len(), 64);
        assert_eq!(
            &report[..0x10],
            &[
                0x01, 0x83, 0x00, 0x00, 0x00, 0x13, 0x02, 0x03, 0x02, 0x00, 0x10, 0x20, 0x30, 0x40,
                0x50, 0x60
            ]
        );
        assert!(report[0x10..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn matching() {
        let info = |product_id, interface| {
            super::super::tests::hid_info(0x0416, product_id, Some(interface), &[], "")
        };

        assert!(is_trinity(&info(0x7373, 2)));
        assert!(is_trinity(&info(0x7371, 2)));
        assert!(!is_trinity(&info(0x7371, 0)));
        assert!(!is_trinity(&info(0x8050, 2)));
    }
}
