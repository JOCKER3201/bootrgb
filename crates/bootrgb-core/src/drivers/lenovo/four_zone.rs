//! Legion 5 (2020-2023) and IdeaPad 4-zone keyboards: OpenRGB
//! `Lenovo4ZoneUSBController` and `RGBController_Lenovo4ZoneUSB`.
//!
//! Matching: ITE 0x048D, usage page 0xFF89 usage 0xCC (OpenRGB
//! `REGISTER_HID_DETECTOR_PU`) with product ids 0xC963 (IdeaPad 3-15ach6,
//! also registered as "Lenovo 5 2021 Ideapad"), 0xC985, 0xC984, 0xC975,
//! 0xC973, 0xC965 and 0xC955. OpenRGB registers 0xC963 twice and so lists
//! such a keyboard twice; bootrgb creates one device, named after the first
//! registration.
//!
//! Detection sends nothing (as in OpenRGB).
//!
//! `set_colors` sends OpenRGB's Direct mode state, one 33-byte feature
//! report: `[0xCC, 0x16, effect 0x01 (static), speed 0x01, brightness,
//! zone 0..3 R G B, 0x00, wave LTR 0, wave RTL 0, 0 ...]`. OpenRGB takes the
//! brightness (1 low, 2 high) from its mode settings, which start at 0;
//! bootrgb always sends 2 (high).

use super::{
    check_color_count, device_info, import_hid, open_matching, send_feature, HidIo, Registration,
    ITE_VID,
};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "lenovo_4zone";

const LENOVO_PAGE: u16 = 0xFF89;
const LENOVO_USAGE: u16 = 0xCC;

const fn registration(name: &'static str, product_id: u16) -> Registration {
    Registration {
        name,
        vendor_id: ITE_VID,
        product_id,
        interface: None,
        usage: Some((LENOVO_PAGE, LENOVO_USAGE)),
    }
}

/// OpenRGB `Lenovo4ZoneUSBControllerDetect.cpp`.
pub(super) const REGISTRATIONS: &[Registration] = &[
    registration("Lenovo Ideapad 3-15ach6", 0xC963),
    registration("Lenovo 5 2023", 0xC985),
    registration("Lenovo 5 2023 Ideapad", 0xC984),
    registration("Lenovo 5 2022", 0xC975),
    registration("Lenovo 5 2022 Ideapad", 0xC973),
    registration("Lenovo 5 2021", 0xC965),
    registration("Lenovo 5 2021 Ideapad", 0xC963),
    registration("Lenovo 5 2020", 0xC955),
];

pub const PACKET_SIZE: usize = 33;
const EFFECT_STATIC: u8 = 1;
const SPEED_SLOWEST: u8 = 1;
const BRIGHTNESS_HIGH: u8 = 2;

/// OpenRGB `lenovo_4_zone_leds`.
const LED_NAMES: [&str; 4] = ["Left side", "Left center", "Right center", "Right side"];

/// OpenRGB `Lenovo4ZoneUSBController::setMode` for the static effect.
pub fn static_report(colors: &[Rgb; 4], brightness: u8) -> [u8; PACKET_SIZE] {
    let mut report = [0u8; PACKET_SIZE];
    report[0] = 0xCC;
    report[1] = 0x16;
    report[2] = EFFECT_STATIC;
    report[3] = SPEED_SLOWEST;
    report[4] = brightness;

    for (index, color) in colors.iter().enumerate() {
        let offset = 5 + index * 3;
        report[offset..offset + 3].copy_from_slice(&[color.r, color.g, color.b]);
    }

    report
}

pub(super) struct Lenovo4Zone;

impl Driver for Lenovo4Zone {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, entry, hid) in open_matching(ctx, REGISTRATIONS) {
            let zones = vec![ZoneInfo::fixed("Keyboard", LED_NAMES.len())];
            ctx.log(format!("{}: {}", node.path.display(), entry.name));
            devices.push(Box::new(FourZoneDevice {
                info: device_info(&node, entry.name, DeviceKind::Keyboard, DRIVER_NAME, zones),
                io: Box::new(hid),
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, REGISTRATIONS)
    }
}

struct FourZoneDevice {
    info: DeviceInfo,
    io: Box<dyn HidIo>,
}

impl Device for FourZoneDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors.len())?;

        let zones = [colors[0], colors[1], colors[2], colors[3]];
        send_feature(
            self.io.as_mut(),
            &static_report(&zones, BRIGHTNESS_HIGH),
            "4-zone colours",
        )
    }
}

#[cfg(test)]
mod tests {
    use super::super::test_support::{MockIo, Sent};
    use super::*;

    #[test]
    fn static_report_layout() {
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
        ];
        let report = static_report(&colors, 2);

        assert_eq!(
            &report[..20],
            &[0xCC, 0x16, 1, 1, 2, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 0, 0, 0]
        );
        assert!(report[20..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn duplicate_product_id_resolves_to_the_first_name() {
        let node = super::super::tests::node(ITE_VID, 0xC963, Some(0), &[(0xFF89, 0xCC)]);
        let entry = super::super::registration_for(REGISTRATIONS, &node).unwrap();

        assert_eq!(entry.name, "Lenovo Ideapad 3-15ach6");
        assert_eq!(REGISTRATIONS.len(), 8);
    }

    #[test]
    fn set_colors_sends_one_feature_report() {
        let mock = MockIo::default();
        let node = super::super::tests::node(ITE_VID, 0xC965, Some(0), &[(0xFF89, 0xCC)]);
        let mut device = FourZoneDevice {
            info: device_info(
                &node,
                "Lenovo 5 2021",
                DeviceKind::Keyboard,
                DRIVER_NAME,
                vec![ZoneInfo::fixed("Keyboard", 4)],
            ),
            io: Box::new(mock.clone()),
        };

        assert!(device.set_colors(&[Rgb::WHITE; 3]).is_err());
        device.set_colors(&[Rgb::WHITE; 4]).unwrap();
        assert_eq!(
            mock.sent(),
            vec![Sent::Feature(static_report(&[Rgb::WHITE; 4], 2).to_vec())]
        );
    }
}
