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

use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDevice;
use crate::openrgb::OpenRgbController;

use super::{send_feature, wrong_color_count, Spec, ASUS_LEGACY_USB_VID};

const PACKET_LEN: usize = 9;
const REPORT_ID: u8 = 0x07;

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

fn brightness_of(color: Rgb) -> u8 {
    color.r.max(color.g).max(color.b)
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

        let on = brightness_of(*scroll) != 0;
        send_feature(&mut self.io, &self.info.name, &scroll_wheel_packet(on))?;
        send_feature(
            &mut self.io,
            &self.info.name,
            &logo_packet(brightness_of(*logo)),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
    fn zones_are_scroll_wheel_and_logo() {
        let zones = zones();
        assert_eq!(zones.len(), 2);
        assert_eq!(zones[0].name, "Scroll Wheel");
        assert_eq!(zones[1].name, "Logo");
    }
}
