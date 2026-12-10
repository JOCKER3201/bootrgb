// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS ROG Strix Claw mouse (195d:1016), OpenRGB `AsusStrixClawController`.
//!
//! The mouse has two single-colour LEDs and no colour control: the scroll
//! wheel LED is on or off and the logo LED has a brightness (OpenRGB's "On"
//! mode sets 255, "Off" mode 0). Both are 9-byte feature reports with report
//! id 7:
//!
//! - scroll wheel: `07 07 01 <0|1>`;
//! - logo: `07 0A 01 00 <brightness>`.
//!
//! `set_colors` maps the LEDs to those controls: the scroll wheel is on when
//! its colour is not black, the logo brightness is the largest channel of
//! its colour (white gives OpenRGB's "On"). The firmware version request
//! OpenRGB sends in its constructor (`07 80`, then a feature report read) is
//! only informational and is not sent.
//!
//! Lighting modes: OpenRGB's two colourless modes "Off" (scroll wheel off,
//! logo brightness 0) and "On" (scroll wheel on, logo brightness 255), both
//! `AUTOMATIC_SAVE`: the mouse keeps what it is sent. They send the same two
//! reports in the same order as `set_colors` does for black and white.

use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDevice;
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::{send_feature, wrong_color_count, Spec, ASUS_LEGACY_USB_VID};

const PACKET_LEN: usize = 9;
const REPORT_ID: u8 = 0x07;

/// Wire values of OpenRGB's two modes.
const MODE_OFF: u32 = 0;
const MODE_ON: u32 = 1;

pub(super) static SPEC: Spec = Spec {
    driver: "asus_legacy_usb_strix_claw",
    name: "ASUS ROG Strix Claw",
    kind: DeviceKind::Mouse,
    vendor_id: ASUS_LEGACY_USB_VID,
    product_id: 0x1016,
    interface: 0,
    usage_page: 0xFF01,
    usage: 1,
    zones,
    build,
    import_colors,
};

fn zones() -> Vec<ZoneInfo> {
    vec![
        ZoneInfo::fixed("Scroll Wheel", 1),
        ZoneInfo::fixed("Logo", 1),
    ]
}

fn build(info: DeviceInfo, io: HidDevice) -> Box<dyn Device> {
    Box::new(StrixClaw { info, io })
}

/// OpenRGB has only the "Off" and "On" modes and no colours: "On" lights
/// both LEDs fully.
fn import_colors(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    let color = match controller.active_mode_name()? {
        "On" => Rgb::WHITE,
        "Off" => Rgb::BLACK,
        _ => return None,
    };

    Some(vec![color; 2])
}

/// `SetScrollWheelLED`.
fn scroll_wheel_packet(on: bool) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0] = REPORT_ID;
    packet[1] = 0x07;
    packet[2] = 0x01;
    packet[3] = u8::from(on);
    packet
}

/// `SetLogoLED`.
fn logo_packet(brightness: u8) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0] = REPORT_ID;
    packet[1] = 0x0A;
    packet[2] = 0x01;
    packet[4] = brightness;
    packet
}

/// OpenRGB's `modes` list: "Off" and "On".
fn mode_list() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Off", MODE_OFF).with_flags(ModeFlags::AUTOMATIC_SAVE),
        ModeInfo::new("On", MODE_ON).with_flags(ModeFlags::AUTOMATIC_SAVE),
    ]
}

/// The two reports of `DeviceUpdateMode` for the mode with wire value
/// `value`; none for a value OpenRGB does not handle.
fn mode_packets(value: u32) -> Vec<[u8; PACKET_LEN]> {
    match value {
        MODE_OFF => vec![scroll_wheel_packet(false), logo_packet(0)],
        MODE_ON => vec![scroll_wheel_packet(true), logo_packet(255)],
        _ => Vec::new(),
    }
}

fn brightness_of(color: Rgb) -> u8 {
    color.r.max(color.g).max(color.b)
}

/// The two reports `set_colors` sends: the scroll wheel switch, then the
/// logo brightness. Both are written every time, so they replace whatever an
/// "On" or "Off" mode set.
fn color_packets(scroll: Rgb, logo: Rgb) -> [[u8; PACKET_LEN]; 2] {
    [
        scroll_wheel_packet(brightness_of(scroll) != 0),
        logo_packet(brightness_of(logo)),
    ]
}

struct StrixClaw {
    info: DeviceInfo,
    io: HidDevice,
}

impl Device for StrixClaw {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [scroll, logo] = colors else {
            return Err(wrong_color_count(&self.info.name, colors.len(), 2));
        };

        for packet in color_packets(*scroll, *logo) {
            send_feature(&mut self.io, &self.info.name, &packet)?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{}: no such mode", self.info.name)))?;

        for packet in mode_packets(mode.value) {
            send_feature(&mut self.io, &self.info.name, &packet)?;
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode};

    #[test]
    fn packets_match_the_protocol() {
        assert_eq!(scroll_wheel_packet(true), [7, 7, 1, 1, 0, 0, 0, 0, 0]);
        assert_eq!(scroll_wheel_packet(false), [7, 7, 1, 0, 0, 0, 0, 0, 0]);
        assert_eq!(logo_packet(255), [7, 0x0A, 1, 0, 255, 0, 0, 0, 0]);
        assert_eq!(logo_packet(0), [7, 0x0A, 1, 0, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn brightness_is_the_largest_channel() {
        assert_eq!(brightness_of(Rgb::WHITE), 255);
        assert_eq!(brightness_of(Rgb::BLACK), 0);
        assert_eq!(brightness_of(Rgb::new(10, 200, 30)), 200);
    }

    #[test]
    fn modes_match_openrgb() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(
            modes
                .iter()
                .map(|mode| mode.name.as_str())
                .collect::<Vec<_>>(),
            ["Off", "On"]
        );
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0, 1]
        );
        for mode in &modes {
            assert!(mode.saves_automatically());
            assert_eq!(mode.color_modes(), vec![ColorMode::None]);
            assert!(!mode.has_speed() && !mode.has_brightness());
        }
    }

    #[test]
    fn mode_reports_match_openrgb() {
        assert_eq!(
            mode_packets(MODE_OFF),
            vec![scroll_wheel_packet(false), logo_packet(0)]
        );
        assert_eq!(
            mode_packets(MODE_ON),
            vec![
                [7, 7, 1, 1, 0, 0, 0, 0, 0],
                [7, 0x0A, 1, 0, 255, 0, 0, 0, 0],
            ]
        );
        assert!(mode_packets(2).is_empty());
    }

    /// "On" and "Off" are the only modes and both are plain colour states:
    /// `set_colors` writes both LEDs again, so it replaces either mode. `StrixClaw`
    /// wraps a hidraw node, so the packet builders it uses are tested.
    #[test]
    fn set_colors_after_mode_matches_the_mode_reports() {
        assert_eq!(
            color_packets(Rgb::WHITE, Rgb::WHITE).to_vec(),
            mode_packets(MODE_ON)
        );
        assert_eq!(
            color_packets(Rgb::BLACK, Rgb::BLACK).to_vec(),
            mode_packets(MODE_OFF)
        );

        // Any colour overwrites the state the last mode left
        let packets = color_packets(Rgb::new(0, 0, 5), Rgb::new(0, 90, 0));
        assert_eq!(packets[0], scroll_wheel_packet(true));
        assert_eq!(packets[1], logo_packet(90));
    }

    #[test]
    fn zones_are_scroll_wheel_and_logo() {
        let zones = zones();
        assert_eq!(zones.len(), 2);
        assert_eq!(zones[0].name, "Scroll Wheel");
        assert_eq!(zones[1].name, "Logo");
    }
}
