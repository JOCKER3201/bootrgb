//! Lenovo Legion K500 keyboard: OpenRGB `LenovoK500Controller` and
//! `RGBController_LenovoK500`.
//!
//! Matching: Lenovo 0x17EF, product 0x60D5, interface 3 (OpenRGB
//! `REGISTER_HID_DETECTOR_I`). Detection sends nothing (as in OpenRGB).
//!
//! The K500 has no direct mode and no per-key colours. OpenRGB offers
//! "Static" (one colour) and "Custom", a key mask with a single colour for
//! all lit keys. `set_colors` uses, per OpenRGB's `SetMode`:
//! - Static (0x01) when all 104 colours are equal;
//! - Custom (0x06) otherwise: the first non-black colour lights every key
//!   whose colour is not black, black keys stay dark. Keys with other
//!   colours show that first colour (a hardware limit OpenRGB shares).
//!
//! Each update is the feature report `[0x00, 0x14, 0x00, 0x5A, 0 x5]`
//! followed by a 65-byte output report `[0x00, 0x01, mode, brightness 2,
//! speed 3, 0 ..., palette at 0x11, key mask at 0x31]`.
//!
//! OpenRGB marks every K500 mode "automatic save": the keyboard keeps the
//! last mode itself. There is no separate save command and none is sent,
//! but every update is retained by the keyboard firmware.

use super::tables::K500_KEY_NAMES;
use super::{
    check_color_count, device_info, import_hid, open_matching, send_feature, write_output, HidIo,
    Registration, LENOVO_VID,
};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "lenovo_k500";

/// OpenRGB `LenovoK500ControllerDetect.cpp`.
pub(super) const REGISTRATIONS: &[Registration] = &[Registration {
    name: "Lenovo Legion K500",
    vendor_id: LENOVO_VID,
    product_id: 0x60D5,
    interface: Some(3),
    usage: None,
}];

const LED_COUNT: usize = K500_KEY_NAMES.len();
pub const DATA_SIZE: usize = 64;
const MODE_STATIC: u8 = 0x01;
const MODE_CUSTOMIZE: u8 = 0x06;
const BRIGHTNESS_DEFAULT: u8 = 2;
const SPEED_DEFAULT: u8 = 3;
const PALETTE_OFFSET: usize = 0x11;
const MASK_OFFSET: usize = 0x31;

/// OpenRGB `default_palette`, copied to byte 0x11 of every mode report.
const DEFAULT_PALETTE: [u8; 30] = [
    0xff, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0x00, 0x00, 0xff, 0x00, 0x00, 0x00, 0x00, 0xff, 0x00,
    0xff, 0x00, 0xff, 0x00, 0xff, 0x00, 0xff, 0xff, 0x00, 0x00, 0x00, 0xff, 0xff, 0x00,
];

/// OpenRGB `k500_matrix`: (mask byte, bit) of every key in LED order.
#[rustfmt::skip]
const KEY_BITS: [(u8, u8); LED_COUNT] = [
    (0, 0), (0, 1), (0, 2), (0, 3), (0, 4), (0, 5), (0, 6), (0, 7),
    (1, 0), (1, 1), (1, 2), (1, 3), (1, 4), (1, 5), (1, 6), (1, 7),
    (2, 0), (2, 1), (2, 2), (2, 3), (2, 4), (2, 5), (2, 6), (2, 7),
    (3, 0), (3, 1), (3, 2), (3, 3), (3, 4), (3, 5), (3, 6), (3, 7),
    (7, 6), (12, 0), (12, 5), (13, 1), (14, 0),
    (4, 0), (4, 1), (4, 2), (4, 3), (4, 4), (4, 5), (4, 6), (4, 7),
    (5, 0), (5, 1), (5, 2), (5, 3), (5, 4), (5, 5), (5, 6), (5, 7),
    (7, 7), (12, 1), (12, 6), (13, 2), (14, 1),
    (6, 0), (6, 1), (6, 2), (6, 3), (6, 4), (6, 5), (6, 6), (6, 7),
    (7, 0), (7, 1), (7, 2), (7, 3), (7, 4), (12, 2), (12, 7), (13, 3),
    (8, 0), (8, 1), (8, 2), (8, 3), (8, 4), (8, 5), (8, 6), (8, 7),
    (9, 0), (9, 1), (9, 2), (9, 3), (9, 6), (12, 3), (13, 0), (13, 4), (14, 3),
    (10, 0), (10, 1), (10, 2), (10, 5), (11, 0), (11, 1), (11, 2), (11, 3),
    (11, 6), (11, 7), (9, 7), (12, 4), (13, 5),
];

/// The feature report OpenRGB sends before every mode report.
pub fn prepare_report() -> [u8; 9] {
    [0x00, 0x14, 0x00, 0x5A, 0, 0, 0, 0, 0]
}

/// OpenRGB `LenovoK500Controller::SetMode` for Static and Custom.
pub fn mode_report(colors: &[Rgb]) -> [u8; DATA_SIZE + 1] {
    let mut report = [0u8; DATA_SIZE + 1];
    report[1] = 0x01;
    report[3] = BRIGHTNESS_DEFAULT;
    report[4] = SPEED_DEFAULT;
    report[PALETTE_OFFSET..PALETTE_OFFSET + DEFAULT_PALETTE.len()]
        .copy_from_slice(&DEFAULT_PALETTE);

    let first = colors.first().copied().unwrap_or(Rgb::BLACK);
    let color = if colors.iter().all(|&color| color == first) {
        report[2] = MODE_STATIC;
        first
    } else {
        report[2] = MODE_CUSTOMIZE;

        for (&color, &(byte, bit)) in colors.iter().zip(KEY_BITS.iter()) {
            if color != Rgb::BLACK {
                report[MASK_OFFSET + usize::from(byte)] |= 1 << bit;
            }
        }

        colors
            .iter()
            .copied()
            .find(|&color| color != Rgb::BLACK)
            .unwrap_or(Rgb::BLACK)
    };

    report[PALETTE_OFFSET..PALETTE_OFFSET + 3].copy_from_slice(&[color.r, color.g, color.b]);
    report
}

pub(super) struct LenovoK500;

impl Driver for LenovoK500 {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, entry, hid) in open_matching(ctx, REGISTRATIONS) {
            let zones = vec![ZoneInfo::fixed("Keyboard", LED_COUNT)];
            ctx.log(format!("{}: {}", node.path.display(), entry.name));
            devices.push(Box::new(K500Device {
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

struct K500Device {
    info: DeviceInfo,
    io: Box<dyn HidIo>,
}

impl Device for K500Device {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors.len())?;
        send_feature(self.io.as_mut(), &prepare_report(), "K500 prepare report")?;
        write_output(self.io.as_mut(), &mode_report(colors), "K500 mode")
    }
}

#[cfg(test)]
mod tests {
    use super::super::test_support::{MockIo, Sent};
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn key_bits_are_unique() {
        let unique: HashSet<(u8, u8)> = KEY_BITS.iter().copied().collect();

        assert_eq!(unique.len(), LED_COUNT);
        assert!(KEY_BITS.iter().all(|&(byte, bit)| byte < 16 && bit < 8));
        assert_eq!(K500_KEY_NAMES[0], "Key: Escape");
        assert_eq!(K500_KEY_NAMES[LED_COUNT - 1], "Key: Number Pad .");
    }

    #[test]
    fn uniform_colours_use_static() {
        let report = mode_report(&[Rgb::new(10, 20, 30); LED_COUNT]);

        assert_eq!(&report[..5], &[0x00, 0x01, MODE_STATIC, 2, 3]);
        assert_eq!(&report[0x11..0x14], &[10, 20, 30]);
        assert_eq!(&report[0x14..0x2F], &DEFAULT_PALETTE[3..]);
        assert!(report[MASK_OFFSET..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn mixed_colours_use_the_custom_mask() {
        let mut colors = vec![Rgb::BLACK; LED_COUNT];
        colors[0] = Rgb::new(1, 2, 3); // Escape: byte 0 bit 0
        colors[32] = Rgb::new(9, 9, 9); // Page Up: byte 7 bit 6
        colors[103] = Rgb::new(1, 2, 3); // Number pad period: byte 13 bit 5
        let report = mode_report(&colors);

        assert_eq!(report[2], MODE_CUSTOMIZE);
        assert_eq!(&report[0x11..0x14], &[1, 2, 3]);
        assert_eq!(report[MASK_OFFSET], 0x01);
        assert_eq!(report[MASK_OFFSET + 7], 0x40);
        assert_eq!(report[MASK_OFFSET + 13], 0x20);
        assert_eq!(report.len(), 65);
    }

    #[test]
    fn set_colors_sends_prepare_then_mode() {
        let mock = MockIo::default();
        let node = super::super::tests::node(LENOVO_VID, 0x60D5, Some(3), &[]);
        let mut device = K500Device {
            info: device_info(
                &node,
                "Lenovo Legion K500",
                DeviceKind::Keyboard,
                DRIVER_NAME,
                vec![ZoneInfo::fixed("Keyboard", LED_COUNT)],
            ),
            io: Box::new(mock.clone()),
        };
        let colors = vec![Rgb::WHITE; LED_COUNT];

        device.set_colors(&colors).unwrap();
        assert_eq!(
            mock.sent(),
            vec![
                Sent::Feature(prepare_report().to_vec()),
                Sent::Output(mode_report(&colors).to_vec())
            ]
        );
    }
}
