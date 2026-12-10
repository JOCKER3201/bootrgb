// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Legion 7 / 7S Gen 7 and Gen 8, Legion 7 Gen 9 and Gen 10 and Legion 5
//! Gen 10 keyboards: OpenRGB `LenovoGen7And8USBController` and
//! `LenovoRGBController_Gen7_8`.
//!
//! Matching: ITE 0x048D, usage page 0xFF89 usage 0x07 (OpenRGB
//! `REGISTER_HID_DETECTOR_PU`) with product ids 0xC977 (7S Gen 7), 0xC978
//! (7 Gen 7), 0xC988 (7 Gen 8), 0xC987 (7S Gen 8), 0xC997 and 0xC998
//! (7 Gen 9), 0xC197 (7 Gen 10) and 0xC195 (5 Gen 10).
//!
//! Detection sends nothing. OpenRGB's constructor reads the brightness
//! (0xCD), the active profile (0xCA) and the profile settings (0xCC); none
//! of that is needed to build the zones, and the profile id is read right
//! before each colour update instead.
//!
//! `set_colors` uses OpenRGB's Direct mode. All reports are 960-byte
//! feature reports with report id 0x07; bytes 2-3 are `C0 03`, except on
//! Gen 10 (0xC197, 0xC195) where they carry the little-endian payload
//! length:
//! 1. GET_ACTIVE_PROFILE `[07, CA, C0 03]` and a feature report read; the
//!    profile is byte 4 of the answer (1 when there is none);
//! 2. SET_DIRECT_MODE on `[07, D0, C0 03, 01, profile]`, on Gen 10 before
//!    every update (OpenRGB: "Gen10 may ignore A1 updates unless D0 is
//!    reasserted"), otherwise once and again after a profile change;
//! 3. DIRECT `[07, A1, C0 03, (led id lo, led id hi, R, G, B) x n]`, with
//!    the led id `zone << 8 | led number`.
//!
//! Differences from OpenRGB, all on the safe side:
//! - When the OpenRGB GUI switches to Direct on Gen 7-9 it also writes the
//!   profile (SAVE_PROFILE 0xCB) with one Direct group per colour; bootrgb
//!   never sends 0xCB. If a keyboard only honours 0xA1 after that profile
//!   write, the user has to select Direct once in OpenRGB or Lenovo
//!   Vantage.
//! - The Legion 5 Gen 10 (0xC195) has no Direct mode in OpenRGB; its only
//!   colour path is the profile write 0xCB, so it is detected and reported
//!   but no device is created for it.
//! - Brightness (0xCE) and profile switching (0xC8) are never sent.
//!
//! Modes: of OpenRGB's 13 modes only "Direct" (value 0x0D, per-LED colours)
//! is offered, and `set_mode` for it is `set_colors`. OpenRGB sets every
//! hardware mode (Screw Rainbow, Rainbow Wave, Color Change, Color Pulse,
//! Color Wave, Smooth, Rain, Ripple, Audio Bounce Lighting, Audio Ripple
//! Lighting, Static, Type Lighting) by writing the keyboard profile with
//! SAVE_PROFILE (0xCB), an onboard-profile write bootrgb never sends, so
//! they are left out. OpenRGB's Direct also has a brightness (0-9, read
//! from the keyboard in its constructor and written with 0xCE); detection
//! reads nothing and 0xCE is never sent, so Direct has no brightness here.

use super::tables::*;
use super::{
    check_color_count, device_info, import_hid, mode_at, open_matching, send_feature, HidIo,
    Registration, ITE_VID,
};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::legion::ZoneDef;

const DRIVER_NAME: &str = "lenovo_legion_gen7_8";

pub const LEGION_S7GEN7: u16 = 0xC977;
pub const LEGION_7GEN7: u16 = 0xC978;
pub const LEGION_7GEN8: u16 = 0xC988;
pub const LEGION_S7GEN8: u16 = 0xC987;
pub const LEGION_7GEN9: u16 = 0xC997;
pub const LEGION_7GEN9_H: u16 = 0xC998;
pub const LEGION_7GEN10: u16 = 0xC197;
pub const LEGION_5GEN10: u16 = 0xC195;

const LENOVO_PAGE: u16 = 0xFF89;
const LENOVO_USAGE: u16 = 0x07;

const fn registration(name: &'static str, product_id: u16) -> Registration {
    Registration {
        name,
        vendor_id: ITE_VID,
        product_id,
        interface: None,
        usage: Some((LENOVO_PAGE, LENOVO_USAGE)),
    }
}

/// OpenRGB `LenovoUSBControllerDetect.cpp`, the
/// `DetectLenovoLegionUSBControllersGen7And8` entries.
pub(super) const REGISTRATIONS: &[Registration] = &[
    registration("Lenovo Legion 7S Gen 7", LEGION_S7GEN7),
    registration("Lenovo Legion 7 Gen 7", LEGION_7GEN7),
    registration("Lenovo Legion 7 Gen 8", LEGION_7GEN8),
    registration("Lenovo Legion 7S Gen 8", LEGION_S7GEN8),
    registration("Lenovo Legion 7 Gen 9", LEGION_7GEN9),
    registration("Lenovo Legion 7 Gen 9", LEGION_7GEN9_H),
    registration("Lenovo Legion 7 Gen 10", LEGION_7GEN10),
    registration("Lenovo Legion 5 Gen 10", LEGION_5GEN10),
];

pub const PACKET_SIZE: usize = 960;
const REPORT_ID: u8 = 0x07;
const DIRECT_MODE: u8 = 0xA1;
const GET_ACTIVE_PROFILE: u8 = 0xCA;
const SET_DIRECT_MODE: u8 = 0xD0;
/// OpenRGB `LENOVO_LEGION_GEN7_8_MODE_DIRECT`.
const MODE_DIRECT: u32 = 0x0D;
/// Bytes per LED in a DIRECT report.
const DIRECT_LED_SIZE: usize = 5;

const KEYBOARD: ZoneDef = zone("Keyboard", 0, LEGION7_GEN7AND8_ANSI_LEDS, 0, 100);
const LOGO: ZoneDef = zone("Logo", 5, LEGION_7GEN7_LOGO_LEDS, 0, 0);
const VENTS_GEN7: ZoneDef = zone("Vents", 3, LEGION_7GEN7_VENTS_LEDS, 0, 7);
const VENTS_GEN10: ZoneDef = zone("Vents", 3, LEGION_7GEN10_VENTS_LEDS, 0, 17);
const NEON: ZoneDef = zone("Neon", 1, LEGION7_GEN7AND8_NEON_LEDS, 0, 9);

const fn zone(
    name: &'static str,
    id: u8,
    leds: &'static [(u8, &'static str)],
    start: usize,
    end: usize,
) -> ZoneDef {
    ZoneDef {
        name,
        id,
        leds,
        start,
        end,
    }
}

fn uses_gen10_format(product_id: u16) -> bool {
    product_id == LEGION_7GEN10 || product_id == LEGION_5GEN10
}

/// OpenRGB `LenovoRGBController_Gen7_8::SetupZones` for every product id
/// with a Direct mode (all but the Legion 5 Gen 10).
pub fn zones_for(product_id: u16) -> Vec<ZoneDef> {
    let mut zones = vec![KEYBOARD, NEON];

    match product_id {
        LEGION_7GEN7 => zones.extend([LOGO, VENTS_GEN7]),
        LEGION_7GEN10 => zones.extend([LOGO, VENTS_GEN10]),
        _ => {}
    }

    zones
}

fn header(command: u8, gen10: bool, payload_length: u16) -> [u8; PACKET_SIZE] {
    let mut report = [0u8; PACKET_SIZE];
    report[0] = REPORT_ID;
    report[1] = command;

    if gen10 {
        report[2..4].copy_from_slice(&payload_length.to_le_bytes());
    } else {
        report[2] = 0xC0;
        report[3] = 0x03;
    }

    report
}

/// OpenRGB `getCurrentProfileId`'s request.
pub fn active_profile_request(gen10: bool) -> [u8; PACKET_SIZE] {
    header(GET_ACTIVE_PROFILE, gen10, 1)
}

/// OpenRGB `setLedsDirectOn`.
pub fn direct_on_request(gen10: bool, profile: u8) -> [u8; PACKET_SIZE] {
    let mut report = header(SET_DIRECT_MODE, gen10, 2);
    report[4] = 0x01;
    report[5] = profile;
    report
}

/// OpenRGB `setLedsDirect`: as many LEDs as fit in one report.
pub fn direct_report(gen10: bool, led_values: &[u16], colors: &[Rgb]) -> [u8; PACKET_SIZE] {
    let capacity = (PACKET_SIZE - 4) / DIRECT_LED_SIZE;
    let count = led_values.len().min(colors.len()).min(capacity);
    // Gen 10: OpenRGB stores the payload length in bytes 2-3 once the LEDs
    // are in; `header` writes the same final value up front
    let mut report = header(DIRECT_MODE, gen10, (count * DIRECT_LED_SIZE) as u16);

    for (index, (&value, &color)) in led_values.iter().zip(colors).take(count).enumerate() {
        let offset = 4 + index * DIRECT_LED_SIZE;
        report[offset..offset + DIRECT_LED_SIZE].copy_from_slice(&[
            value as u8,
            (value >> 8) as u8,
            color.r,
            color.g,
            color.b,
        ]);
    }

    report
}

/// Byte 4 of the GET_ACTIVE_PROFILE answer, 1 without one (OpenRGB).
pub fn parse_profile(response: &[u8]) -> u8 {
    response.get(4).copied().unwrap_or(0x01)
}

pub(super) struct LenovoLegionGen78;

impl Driver for LenovoLegionGen78 {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, entry, hid) in open_matching(ctx, REGISTRATIONS) {
            if node.product_id == LEGION_5GEN10 {
                ctx.log(format!(
                    "{}: {} found; its colours can only be set by writing a keyboard profile \
                     (SAVE_PROFILE), which bootrgb never does",
                    node.path.display(),
                    entry.name
                ));
                continue;
            }

            let zones = zones_for(node.product_id);
            let info = device_info(
                &node,
                entry.name,
                DeviceKind::Keyboard,
                DRIVER_NAME,
                Vec::new(),
            );
            ctx.log(format!("{}: {}", node.path.display(), entry.name));
            devices.push(Box::new(Gen78Device::new(
                info,
                &zones,
                uses_gen10_format(node.product_id),
                Box::new(hid),
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name == "Lenovo Legion 5 Gen 10" {
            return None;
        }

        import_hid(controller, REGISTRATIONS)
    }
}

struct Gen78Device {
    info: DeviceInfo,
    led_values: Vec<u16>,
    gen10: bool,
    io: Box<dyn HidIo>,
    /// The profile Direct mode was last enabled for.
    direct_profile: Option<u8>,
}

impl Gen78Device {
    fn new(
        mut info: DeviceInfo,
        zones: &[ZoneDef],
        gen10: bool,
        io: Box<dyn HidIo>,
    ) -> Gen78Device {
        info.zones = zones
            .iter()
            .map(|zone| ZoneInfo::fixed(zone.name, zone.led_count()))
            .collect();

        Gen78Device {
            info,
            led_values: zones.iter().flat_map(ZoneDef::led_values).collect(),
            gen10,
            io,
            direct_profile: None,
        }
    }

    fn active_profile(&mut self) -> Result<u8, Error> {
        send_feature(
            self.io.as_mut(),
            &active_profile_request(self.gen10),
            "active profile request",
        )?;

        let mut buffer = [0u8; PACKET_SIZE];
        buffer[0] = REPORT_ID;
        let len = self
            .io
            .get_feature(&mut buffer)
            .map_err(|err| Error::io("reading the active profile", err))?;

        Ok(parse_profile(&buffer[..len.min(PACKET_SIZE)]))
    }
}

impl Device for Gen78Device {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_color_count(&self.info, colors.len())?;

        let profile = self.active_profile()?;

        if self.gen10 || self.direct_profile != Some(profile) {
            send_feature(
                self.io.as_mut(),
                &direct_on_request(self.gen10, profile),
                "direct mode",
            )?;
            self.direct_profile = Some(profile);
        }

        let report = direct_report(self.gen10, &self.led_values, colors);
        send_feature(self.io.as_mut(), &report, "LED colours")
    }

    /// OpenRGB's Direct mode, without its brightness (see the module
    /// documentation for the modes left out).
    fn modes(&self) -> Vec<ModeInfo> {
        vec![ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors()]
    }

    /// Direct: `set_colors`.
    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        mode_at(&self.info, self.modes(), index)?;
        self.set_colors(colors)
    }
}

#[cfg(test)]
mod tests {
    use super::super::test_support::{MockIo, Sent};
    use super::*;
    use crate::mode::{check_modes, ModeChoice};

    #[test]
    fn zones_match_openrgb() {
        let count = |pid| zones_for(pid).iter().map(ZoneDef::led_count).sum::<usize>();

        assert_eq!(count(LEGION_S7GEN7), 101 + 10);
        assert_eq!(count(LEGION_7GEN8), 101 + 10);
        assert_eq!(count(LEGION_7GEN7), 101 + 10 + 1 + 8);
        assert_eq!(count(LEGION_7GEN10), 101 + 10 + 1 + 18);

        for pid in [LEGION_7GEN7, LEGION_7GEN10] {
            for zone in zones_for(pid) {
                assert!(zone.end < zone.leds.len());
            }
        }
    }

    #[test]
    fn led_ids_carry_the_zone() {
        let values: Vec<u16> = zones_for(LEGION_7GEN7)
            .iter()
            .flat_map(ZoneDef::led_values)
            .collect();

        assert!(values[..101].iter().all(|&value| value >> 8 == 0));
        assert_eq!(values[101], 0x01F5); // Neon group 1
        assert_eq!(values[111], 0x05DD); // Logo
        assert_eq!(values[112], 0x03E9); // Vent group 1
    }

    #[test]
    fn headers_follow_the_generation() {
        assert_eq!(
            &active_profile_request(false)[..5],
            &[0x07, 0xCA, 0xC0, 0x03, 0]
        );
        assert_eq!(
            &active_profile_request(true)[..5],
            &[0x07, 0xCA, 0x01, 0x00, 0]
        );
        assert_eq!(
            &direct_on_request(false, 3)[..7],
            &[0x07, 0xD0, 0xC0, 0x03, 1, 3, 0]
        );
        assert_eq!(
            &direct_on_request(true, 3)[..7],
            &[0x07, 0xD0, 0x02, 0x00, 1, 3, 0]
        );
    }

    #[test]
    fn direct_reports_pack_five_bytes_per_led() {
        let values = [0x0012, 0x01F5];
        let colors = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)];

        let report = direct_report(false, &values, &colors);
        assert_eq!(
            &report[..14],
            &[0x07, 0xA1, 0xC0, 0x03, 0x12, 0, 1, 2, 3, 0xF5, 0x01, 4, 5, 6]
        );
        assert!(report[14..].iter().all(|&byte| byte == 0));

        let report = direct_report(true, &values, &colors);
        assert_eq!(&report[..4], &[0x07, 0xA1, 10, 0]);

        // Never more LEDs than fit
        let many = vec![0u16; 500];
        let black = vec![Rgb::BLACK; 500];
        assert_eq!(
            direct_report(true, &many, &black)[2..4],
            ((191 * 5) as u16).to_le_bytes()
        );
    }

    #[test]
    fn profile_parsing_defaults_to_one() {
        assert_eq!(parse_profile(&[]), 1);
        assert_eq!(parse_profile(&[0x07, 0xCA, 0, 0, 2]), 2);
    }

    fn device(pid: u16, mock: &MockIo) -> Gen78Device {
        let node = super::super::tests::node(ITE_VID, pid, Some(0), &[(0xFF89, 0x07)]);
        let info = device_info(
            &node,
            "Lenovo Legion",
            DeviceKind::Keyboard,
            DRIVER_NAME,
            Vec::new(),
        );
        Gen78Device::new(
            info,
            &zones_for(pid),
            uses_gen10_format(pid),
            Box::new(mock.clone()),
        )
    }

    #[test]
    fn direct_mode_is_enabled_once_per_profile_before_gen10() {
        let mock = MockIo::with_replies(vec![
            vec![0x07, 0xCA, 0, 0, 1],
            vec![0x07, 0xCA, 0, 0, 1],
            vec![0x07, 0xCA, 0, 0, 2],
        ]);
        let mut device = device(LEGION_7GEN8, &mock);
        let colors = vec![Rgb::new(1, 1, 1); device.info().led_count()];

        for _ in 0..3 {
            device.set_colors(&colors).unwrap();
        }

        let sent = mock.sent();
        let direct_on: Vec<&Sent> = sent
            .iter()
            .filter(|item| matches!(item, Sent::Feature(data) if data[1] == SET_DIRECT_MODE))
            .collect();
        assert_eq!(direct_on.len(), 2);
        assert_eq!(
            *direct_on[1],
            Sent::Feature(direct_on_request(false, 2).to_vec())
        );
        assert!(sent.iter().all(|item| match item {
            Sent::Feature(data) => data.len() == PACKET_SIZE && data[1] != 0xCB,
            Sent::GetFeature(id) => *id == REPORT_ID,
            Sent::Output(_) => false,
        }));
    }

    #[test]
    fn gen10_reasserts_direct_mode() {
        let mock = MockIo::default();
        let mut device = device(LEGION_7GEN10, &mock);
        let colors = vec![Rgb::new(1, 1, 1); device.info().led_count()];

        device.set_colors(&colors).unwrap();
        device.set_colors(&colors).unwrap();

        let sent = mock.sent();
        assert_eq!(sent.len(), 8);
        assert_eq!(sent[2], Sent::Feature(direct_on_request(true, 1).to_vec()));
        assert_eq!(sent[6], Sent::Feature(direct_on_request(true, 1).to_vec()));
    }

    #[test]
    fn direct_mode_is_set_colors_and_never_saves() {
        for pid in [LEGION_7GEN7, LEGION_7GEN8, LEGION_7GEN10] {
            let mode_mock = MockIo::default();
            let mut keyboard = device(pid, &mode_mock);
            let modes = keyboard.modes();
            let colors = vec![Rgb::new(3, 2, 1); keyboard.info().led_count()];

            assert!(check_modes(&modes).is_empty());
            assert_eq!(modes.len(), 1);
            assert_eq!((modes[0].name.as_str(), modes[0].value), ("Direct", 0x0D));

            let settings = modes[0].settings(&ModeChoice::new("Direct"));
            keyboard.set_mode(0, &settings, &colors).unwrap();
            assert!(keyboard.set_mode(1, &settings, &colors).is_err());

            let colors_mock = MockIo::default();
            device(pid, &colors_mock).set_colors(&colors).unwrap();
            let sent = mode_mock.sent();
            assert_eq!(sent, colors_mock.sent());
            assert!(sent.iter().all(|item| match item {
                Sent::Feature(data) => data[1] != 0xCB && data[1] != 0xCE,
                _ => true,
            }));
        }
    }
}
