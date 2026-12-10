//! Lenovo Legion K510 Mini Pro keyboard: OpenRGB `LenovoK510Controller` and
//! `RGBController_LenovoK510`.
//!
//! Matching: Lenovo 0x17EF, product 0x619A, interface 1, usage page 0xFF1C
//! usage 0x92 (OpenRGB `REGISTER_HID_DETECTOR_IPU`).
//!
//! Detection sends nothing. OpenRGB's constructor reads the current state
//! (output report `[0x04, 0, 0, 0x05, 0x38, ...]` and an input report); it
//! only fills OpenRGB's mode widgets, so bootrgb leaves it out.
//!
//! The keyboard has one zone with one colour and no direct mode;
//! `set_colors` selects OpenRGB's "Static" mode (0x06) with a mode-specific
//! colour: a 64-byte output report `[0x04, 0, 0, 0x06, 0x38, 0 x4, 0x06,
//! brightness 2, speed 2, 0x01, 0x00, R, G, B, 0 ...]`. Byte 0x0C is 0x01
//! because OpenRGB's Static mode keeps the default direction (left), which
//! it encodes as 0x01.
//!
//! OpenRGB marks every K510 mode "automatic save": the keyboard keeps the
//! last mode itself. No separate save command exists or is sent.

use super::{
    check_color_count, device_info, import_hid, open_matching, write_output, HidIo, Registration,
    LENOVO_VID,
};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "lenovo_k510";

/// OpenRGB `LenovoK510ControllerDetect.cpp`.
pub(super) const REGISTRATIONS: &[Registration] = &[Registration {
    name: "Lenovo Legion K510 Mini Pro",
    vendor_id: LENOVO_VID,
    product_id: 0x619A,
    interface: Some(0x01),
    usage: Some((0xFF1C, 0x0092)),
}];

pub const DATA_SIZE: usize = 64;
const MODE_NORMAL: u8 = 0x06;
const BRIGHTNESS_DEFAULT: u8 = 2;
const SPEED_DEFAULT: u8 = 2;

/// OpenRGB `LenovoK510Controller::SetMode` for Static with a mode-specific
/// colour.
pub fn static_report(color: Rgb) -> [u8; DATA_SIZE] {
    let mut report = [0u8; DATA_SIZE];
    report[0x00] = 0x04;
    report[0x03] = 0x06;
    report[0x04] = 0x38;
    report[0x09] = MODE_NORMAL;
    report[0x0A] = BRIGHTNESS_DEFAULT;
    report[0x0B] = SPEED_DEFAULT;
    report[0x0C] = 0x01;
    report[0x0D] = 0x00;
    report[0x0E] = color.r;
    report[0x0F] = color.g;
    report[0x10] = color.b;
    report
}

pub(super) struct LenovoK510;

impl Driver for LenovoK510 {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, entry, hid) in open_matching(ctx, REGISTRATIONS) {
            let zones = vec![ZoneInfo::fixed("Keyboard", 1)];
            ctx.log(format!("{}: {}", node.path.display(), entry.name));
            devices.push(Box::new(K510Device {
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

struct K510Device {
    info: DeviceInfo,
    io: Box<dyn HidIo>,
}

impl Device for K510Device {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors.len())?;
        write_output(self.io.as_mut(), &static_report(colors[0]), "K510 mode")
    }
}

#[cfg(test)]
mod tests {
    use super::super::test_support::{MockIo, Sent};
    use super::*;

    #[test]
    fn static_report_layout() {
        let report = static_report(Rgb::new(0x11, 0x22, 0x33));

        assert_eq!(
            &report[..0x12],
            &[0x04, 0, 0, 0x06, 0x38, 0, 0, 0, 0, 0x06, 2, 2, 1, 0, 0x11, 0x22, 0x33, 0]
        );
        assert!(report[0x11..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn matching_needs_interface_and_usage() {
        let entry = &REGISTRATIONS[0];

        assert!(entry.matches(&super::super::tests::node(
            LENOVO_VID,
            0x619A,
            Some(1),
            &[(0xFF1C, 0x92)]
        )));
        assert!(!entry.matches(&super::super::tests::node(
            LENOVO_VID,
            0x619A,
            Some(0),
            &[(0xFF1C, 0x92)]
        )));
    }

    #[test]
    fn set_colors_writes_one_report() {
        let mock = MockIo::default();
        let node = super::super::tests::node(LENOVO_VID, 0x619A, Some(1), &[(0xFF1C, 0x92)]);
        let mut device = K510Device {
            info: device_info(
                &node,
                "Lenovo Legion K510 Mini Pro",
                DeviceKind::Keyboard,
                DRIVER_NAME,
                vec![ZoneInfo::fixed("Keyboard", 1)],
            ),
            io: Box::new(mock.clone()),
        };

        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        assert_eq!(
            mock.sent(),
            vec![Sent::Output(static_report(Rgb::new(1, 2, 3)).to_vec())]
        );
    }
}
