//! First-generation ASUS ROG mice (OpenRGB `AsusAuraMouseGen1Controller`,
//! `RGBController_AsusROGStrixEvolve`, `RGBController_AsusROGSpatha`):
//! ROG Strix Evolve, ROG Spatha (wired and wireless).
//!
//! Feature reports with report id 0x0C (9 bytes) or 0x10 (33 bytes).
//! Detection sends nothing (OpenRGB's version query only fills in the
//! version string).
//!
//! Colours:
//! - Strix Evolve, one "Underglow" LED: OpenRGB's Direct mode is effect
//!   0x01, so `SendUpdate(0x19, 0x01)` (mode), `SendUpdate(0x1A, 255)`
//!   (brightness) and `SendUpdate(0x1C..0x1E, R/G/B)`, where `SendUpdate`
//!   is `[0x0C, 0xC4, 0x0F, 0x00, key, value, 0, 0, 0]`, a feature read and
//!   a 15 ms pause;
//! - Spatha, zones Side / Scroll Wheel / Logo: `[0x10, 0x00, 0xF0, 0x00,
//!   R, G, B x 3]` (33 bytes).
//!
//! Never sent: the profile writes `[0x0C, 0xDE, ...]`, the active-profile
//! query and `ResetToSavedLighting`, which OpenRGB only uses on "Save to
//! device" or when leaving Direct.

use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::openrgb::OpenRgbController;

use super::{detect_nodes, device_info, import_hid, ip, open, send_feature, Entry, Transport};

const NAME: &str = "asus_aura_usb_mouse_gen1";

const PID_STRIX_EVOLVE: u16 = 0x185B;
const EVOLVE_MODE_DIRECT: u8 = 0x01;
const EVOLVE_BRIGHTNESS: u8 = 255;
const UPDATE_PAUSE: Duration = Duration::from_millis(15);

pub(super) const ENTRIES: [Entry; 3] = [
    ip("ASUS ROG Strix Evolve", PID_STRIX_EVOLVE, 1, 0x0008),
    ip("ASUS ROG Spatha Wired", 0x181C, 1, 0x0008),
    ip("ASUS ROG Spatha Wireless", 0x1824, 1, 0x0008),
];

/// `SendUpdate(key, value)`.
fn update_packet(key: u8, value: u8) -> [u8; 9] {
    [0x0C, 0xC4, 0x0F, 0x00, key, value, 0x00, 0x00, 0x00]
}

/// `SendDirectSpatha`.
fn spatha_packet(colors: &[Rgb]) -> [u8; 33] {
    let mut packet = [0u8; 33];
    packet[0] = 0x10;
    packet[1] = 0x00;
    packet[2] = 0xF0;
    packet[3] = 0x00;

    for (index, color) in colors.iter().take(3).enumerate() {
        packet[4 + index * 3] = color.r;
        packet[5 + index * 3] = color.g;
        packet[6 + index * 3] = color.b;
    }

    packet
}

/// The Strix Evolve sequence: `(key, value)` pairs.
fn evolve_updates(color: Rgb) -> [(u8, u8); 5] {
    [
        (0x19, EVOLVE_MODE_DIRECT),
        (0x1A, EVOLVE_BRIGHTNESS),
        (0x1C, color.r),
        (0x1D, color.g),
        (0x1E, color.b),
    ]
}

struct Gen1Mouse<T: Transport> {
    info: DeviceInfo,
    io: T,
    evolve: bool,
    pause: Duration,
}

impl<T: Transport> Device for Gen1Mouse<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let needed = self.info.led_count();

        if colors.len() < needed {
            return Err(Error::protocol(format!(
                "{}: too few colours",
                self.info.name
            )));
        }

        if self.evolve {
            for (key, value) in evolve_updates(colors[0]) {
                send_feature(
                    &mut self.io,
                    &update_packet(key, value),
                    "ASUS mouse: update",
                )?;
                let mut answer = [0u8; 9];
                answer[0] = 0x0C;
                let _ = self.io.get_feature_report(&mut answer);
                thread::sleep(self.pause);
            }
        } else {
            send_feature(&mut self.io, &spatha_packet(colors), "ASUS mouse: direct")?;
        }

        Ok(())
    }
}

fn build<T: Transport>(io: T, node: &HidDeviceInfo, id: String, entry: &Entry) -> Gen1Mouse<T> {
    let evolve = entry.pid == PID_STRIX_EVOLVE;
    let zones = if evolve {
        vec![ZoneInfo::fixed("Underglow", 1)]
    } else {
        ["Side", "Scroll Wheel", "Logo"]
            .into_iter()
            .map(|zone| ZoneInfo::fixed(zone, 1))
            .collect()
    };

    Gen1Mouse {
        info: device_info(node, id, entry.name, DeviceKind::Mouse, NAME, zones),
        io,
        evolve,
        pause: UPDATE_PAUSE,
    }
}

struct AsusAuraMouseGen1;

impl Driver for AsusAuraMouseGen1 {
    fn name(&self) -> &'static str {
        NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_nodes(ctx, &ENTRIES, |ctx, node, entry, id| {
            let io = open(ctx, node)?;
            Some(Box::new(build(io, node, id, entry)) as Box<dyn Device>)
        })
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_hid(controller, &ENTRIES)
    }
}

pub(super) fn driver() -> Box<dyn Driver> {
    Box::new(AsusAuraMouseGen1)
}

#[cfg(test)]
mod tests {
    use super::super::testing::{hid_info, Recorder};
    use super::*;

    #[test]
    fn evolve_sends_mode_brightness_and_colour() {
        let io = Recorder::default();
        let node = hid_info(PID_STRIX_EVOLVE, Some(1), &[(0x0008, 1)]);
        let mut device = build(io.clone(), &node, "id".into(), &ENTRIES[0]);
        device.pause = Duration::ZERO;

        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        let features = io.features();
        assert_eq!(features.len(), 5);
        assert_eq!(features[0], [0x0C, 0xC4, 0x0F, 0x00, 0x19, 0x01, 0, 0, 0]);
        assert_eq!(features[1][4..6], [0x1A, 255]);
        assert_eq!(features[4][4..6], [0x1E, 3]);
    }

    #[test]
    fn spatha_direct_report() {
        let packet = spatha_packet(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)]);
        assert_eq!(
            packet[..13],
            [0x10, 0x00, 0xF0, 0x00, 1, 2, 3, 4, 5, 6, 7, 8, 9]
        );
        assert_eq!(packet.len(), 33);
    }
}
