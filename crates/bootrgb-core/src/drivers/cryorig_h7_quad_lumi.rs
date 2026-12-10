//! CRYORIG H7 Quad Lumi CPU cooler (NZXT vendor id 0x1E71, product 0x1712).
//!
//! Ported from OpenRGB 1.1 `Controllers/CryorigH7QuadLumiController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `CryorigH7QuadLumiControllerDetect.cpp`, `CryorigH7QuadLumiController`
//! and `RGBController_CryorigH7QuadLumi`.
//!
//! Matching, as `REGISTER_HID_DETECTOR("CRYORIG H7 Quad Lumi", ..., 0x1E71,
//! 0x1712)`: vendor and product id only.
//!
//! Two zones of five LEDs each: "Logo" (channel 0) and "Underglow"
//! (channel 1). Colours are sent per channel in the Fixed mode (OpenRGB's
//! "Direct" mode): a 65-byte report `02 4C <channel + 1> 00 00` followed by
//! the channel's five colours at byte `5 + channel * 15`, each as G, R, B.
//! `set_colors` sends one report per channel.
//!
//! Detection sends nothing. OpenRGB's constructor asks the cooler for its
//! firmware version (report `02 5C`, then reads until a 17-byte answer
//! arrives, which never ends when the cooler is silent); bootrgb does not
//! need the version and skips that request, so detection is read-only.
//!
//! The effect modes of OpenRGB (Fading, Rainbow Wave, Marquee, Cover
//! Marquee, Alternating, Pulsing, Breathing) are not used, because bootrgb
//! only sets plain colours. The cooler has no save request.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "cryorig_h7_quad_lumi";
const NAME: &str = "CRYORIG H7 Quad Lumi";
const VENDOR: &str = "CRYORIG";
const OPENRGB_DESCRIPTION: &str = "CRYORIG H7 Quad Lumi Device";
const NZXT_VID: u16 = 0x1E71;
const CRYORIG_H7_QUAD_LUMI_PID: u16 = 0x1712;

pub const REPORT_LEN: usize = 65;
pub const LEDS_PER_ZONE: usize = 5;
pub const ZONE_NAMES: [&str; 2] = ["Logo", "Underglow"];

/// Fixed colours mode, OpenRGB `CRYORIG_H7_QUAD_LUMI_MODE_FIXED`.
pub const MODE_FIXED: u8 = 0x00;

/// Builds one RGB report (OpenRGB `SendPacket`). `color_data` holds the
/// colours as G, R, B and is copied to `5 + channel * 15`; at most the bytes
/// that fit in the report are used.
pub fn build_packet(
    channel: u8,
    mode: u8,
    direction: bool,
    color_idx: u8,
    speed: u8,
    color_data: &[u8],
) -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];

    report[0x00] = 0x02;
    report[0x01] = 0x4C;
    report[0x02] = (channel + 1) | if direction { 1 << 4 } else { 0 };
    report[0x03] = mode;
    report[0x04] = (color_idx << 5) | speed;

    let start = 0x05 + usize::from(channel) * 15;
    let length = color_data.len().min(REPORT_LEN - start);
    report[start..start + length].copy_from_slice(&color_data[..length]);

    report
}

/// OpenRGB `SetChannelLEDs`: the colours of one channel in the Fixed mode.
pub fn channel_leds_packet(channel: u8, colors: &[Rgb]) -> [u8; REPORT_LEN] {
    let data: Vec<u8> = colors
        .iter()
        .flat_map(|color| [color.g, color.r, color.b])
        .collect();

    build_packet(channel, MODE_FIXED, false, 0, 0, &data)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CryorigH7QuadLumi)]
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(NZXT_VID, CRYORIG_H7_QUAD_LUMI_PID)
}

struct CryorigH7QuadLumi;

impl Driver for CryorigH7QuadLumi {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_candidate(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(io) => {
                    ctx.log(format!("{path}: {NAME}"));
                    devices.push(Box::new(Cooler {
                        info: build_info(&node),
                        io,
                    }));
                }
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Cooler,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: ZONE_NAMES
            .iter()
            .map(|name| ZoneInfo::fixed(*name, LEDS_PER_ZONE))
            .collect(),
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.description != OPENRGB_DESCRIPTION {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

struct Cooler {
    info: DeviceInfo,
    io: HidDevice,
}

impl Cooler {
    fn write(&mut self, report: &[u8; REPORT_LEN]) -> Result<(), Error> {
        match self.io.write(report) {
            Ok(written) if written >= REPORT_LEN => Ok(()),
            Ok(written) => Err(Error::io(
                "writing the RGB report",
                io::Error::new(
                    io::ErrorKind::WriteZero,
                    format!("{written} of {REPORT_LEN} bytes written"),
                ),
            )),
            Err(err) => Err(Error::io("writing the RGB report", err)),
        }
    }
}

impl Device for Cooler {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        for channel in 0..ZONE_NAMES.len() {
            let start = channel * LEDS_PER_ZONE;
            let mut zone = [Rgb::BLACK; LEDS_PER_ZONE];

            for (led, slot) in zone.iter_mut().enumerate() {
                if let Some(color) = colors.get(start + led) {
                    *slot = *color;
                }
            }

            let report = channel_leds_packet(channel as u8, &zone);
            self.write(&report)?;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use std::path::PathBuf;

    fn node(vendor_id: u16, product_id: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id,
            product_id,
            interface_number: Some(0),
            serial: "ABC123".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-2/input0".into(),
            usages: vec![HidUsage {
                page: 0xFF00,
                usage: 1,
            }],
        }
    }

    #[test]
    fn matching_is_by_vendor_and_product() {
        assert!(is_candidate(&node(0x1E71, 0x1712)));
        assert!(!is_candidate(&node(0x1E71, 0x1711)));
        assert!(!is_candidate(&node(0x1E70, 0x1712)));
    }

    #[test]
    fn logo_channel_packet() {
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
            Rgb::new(13, 14, 15),
        ];
        let report = channel_leds_packet(0, &colors);

        assert_eq!(&report[..5], &[0x02, 0x4C, 0x01, 0x00, 0x00]);
        // G, R, B order
        assert_eq!(&report[5..11], &[2, 1, 3, 5, 4, 6]);
        assert_eq!(&report[11..20], &[8, 7, 9, 11, 10, 12, 14, 13, 15]);
        assert!(report[20..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn underglow_channel_packet() {
        let colors = [Rgb::new(0xAA, 0xBB, 0xCC); 5];
        let report = channel_leds_packet(1, &colors);

        assert_eq!(&report[..5], &[0x02, 0x4C, 0x02, 0x00, 0x00]);
        assert!(report[5..20].iter().all(|&byte| byte == 0));
        assert_eq!(&report[20..23], &[0xBB, 0xAA, 0xCC]);
        assert_eq!(&report[32..35], &[0xBB, 0xAA, 0xCC]);
        assert!(report[35..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn effect_header_bits() {
        // Direction bit, colour index and speed share their bytes
        let report = build_packet(1, 0x03, true, 2, 4, &[]);

        assert_eq!(report[2], 0x02 | 0x10);
        assert_eq!(report[3], 0x03);
        assert_eq!(report[4], (2 << 5) | 4);
    }

    #[test]
    fn info_and_import() {
        let node = node(0x1E71, 0x1712);
        let info = build_info(&node);

        assert_eq!(info.kind, DeviceKind::Cooler);
        assert_eq!(info.id, "hid:1e71:1712:ABC123");
        assert_eq!(info.zones.len(), 2);
        assert_eq!(info.zones[1].name, "Underglow");
        assert_eq!(info.led_count(), 10);

        let controller = OpenRgbController {
            name: NAME.into(),
            description: OPENRGB_DESCRIPTION.into(),
            location: "HID: /dev/hidraw5".into(),
            colors: vec![Rgb::new(1, 1, 1); 10],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &[node]).unwrap();

        assert_eq!(config.id, "hid:1e71:1712:ABC123");
        assert_eq!(config.colors.len(), 10);
    }
}
