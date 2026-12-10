// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Logitech devices outside `logitech_hidpp20`, ported from OpenRGB 1.1
//! `Controllers/LogitechController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Drivers, in detection order (all before `logitech_hidpp20`, which
//! claims every candidate node it probes):
//!
//! | Driver | OpenRGB | Devices |
//! |---|---|---|
//! | `logitech_g213` | `LogitechG213Controller` | G213 (046d:c336) |
//! | `logitech_g815` | `LogitechG815Controller` | G813 (c232), G815 (c33f) |
//! | `logitech_g915` | `LogitechG915Controller` | G915 / G915 TKL wired and wireless (c33e, c343, c541, c545, c547) |
//! | `logitech_glightsync` | `LogitechGLightsyncController` | G203 Prodigy (c084), G303 (c080), G403 HERO (c08f), G Pro (c085), G Pro HERO (c08c) |
//! | `logitech_g203l` | `LogitechG203LController` | G203 Lightsync (c092, c09d) |
//! | `logitech_g600` | `LogitechG600Controller` | G600 (c24a) |
//! | `logitech_g933` | `LogitechG933Controller` | G933 (0a5b) |
//! | `logitech_x56` | `LogitechX56Controller` | X56 HOTAS (0738:2221, 0738:a221) |
//! | `logitech_lightspeed` | `logitech_device` via `DetectLogitechWireless` | hid-logitech-dj nodes of G403/G502/G703/G900/G903/G Pro wireless and POWERPLAY |
//! | `logitech_hidpp20_wireless` | `LogitechHIDPP20Controller` via `DetectLogitechHIDPP20` | receiver slots, Bluetooth, Centurion (G522, PRO X 2), per-key 0x8081 keyboards |
//!
//! Detection writes (all volatile, none in a dry run unless noted):
//! - `logitech_g915` on 0xC547 sends OpenRGB's two HID++ name reads to
//!   device 1 (also in a dry run; reads only).
//! - `logitech_hidpp20_wireless`: IRoot/feature reads everywhere; the
//!   Centurion transport probe (a 0x51 ping, then up to 256 addressed 0x50
//!   pings, reads); on receivers the HID++ 1.0 pairing read of OpenRGB
//!   `getWirelessDevice` (notification flags on when off, "fake reconnect"
//!   0x02 to register 0x02), skipped in a dry run; on 0x0620 headsets the
//!   host-mode on/restore pair around GetRGBZoneInfo, skipped in a dry run.
//! - `logitech_lightspeed`: connection-state and feature reads; OpenRGB's
//!   `set8071Effects(5)` during detection is moved to `set_colors`.
//!
//! Colour writes never store anything: every SetEffect carries persistence
//! 0 (OpenRGB writes 1 on 0x8071 and in the G815/G915 direct init), no
//! save/profile/power-config commands are sent, the X56 `Save()` is never
//! used.
//!
//! Lighting modes are OpenRGB's, with every effect write volatile as well
//! (see `legacy`, `keyboards` and `unified` for the differences); the
//! HID++ 2.0 wireless and Lightspeed devices offer only the modes their
//! detection data supports (Direct, Off, Static).
//!
//! Not ported: `RGBController_LogitechGPowerPlay` (never instantiated by
//! OpenRGB 1.1), the Windows/macOS receiver detector
//! (`DetectLogitechLightspeedReceiver`, `#if defined(_WIN32) ||
//! defined(__APPLE__)`), the effect modes of HID++ 2.0 wireless and
//! Lightspeed devices besides Static, power management, idle dimming and
//! receiver hot-plug watchers.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::Device;
use crate::hid;
use crate::openrgb::OpenRgbController;

pub mod hidpp;
pub mod keyboards;
pub mod keys;
pub mod legacy;
pub mod receiver;
pub mod unified;

pub const LOGITECH_VID: u16 = 0x046D;

/// hid-logitech-dj virtual product ids of the devices OpenRGB drives with
/// the legacy Lightspeed controller (`hidpp20_legacy_wireless_pids`); the
/// unified path leaves these receiver slots alone.
pub const LEGACY_WIRELESS_PIDS: [(u16, &str); 9] = [
    (0x4053, "Logitech G900 Wireless Gaming Mouse"),
    (0x405D, "Logitech G403 Wireless Gaming Mouse"),
    (0x405F, "Logitech Powerplay Mat"),
    (0x4067, "Logitech G903 Wireless Gaming Mouse"),
    (0x4070, "Logitech G703 Wireless Gaming Mouse"),
    (0x4079, "Logitech G Pro Wireless Gaming Mouse"),
    (0x407F, "Logitech G502 Wireless Gaming Mouse"),
    (0x4086, "Logitech G703 HERO Wireless Gaming Mouse"),
    (0x4087, "Logitech G903 HERO Wireless Gaming Mouse"),
];

/// Product ids of OpenRGB's `DetectLogitechWired` registrations. They are
/// all candidates of `logitech_hidpp20` (same 0x8070/0x8071 protocol), so
/// this module does not detect them.
pub const WIRED_PIDS_LEFT_TO_HIDPP20: [u16; 17] = [
    0xC08D, 0xC332, 0xC08B, 0xC083, 0xC082, 0xC087, 0xC090, 0xC081, 0xC086, 0xC091, 0xC088, 0x0A5C,
    0x0A89, 0x0AB5, 0x0AFE, 0x0B1F, 0x0A87,
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        Box::new(legacy::LegacyDriver {
            name: legacy::DRIVER_G213,
        }),
        Box::new(keyboards::KeyboardDriver { g915: false }),
        Box::new(keyboards::KeyboardDriver { g915: true }),
        Box::new(legacy::LegacyDriver {
            name: legacy::DRIVER_GLIGHTSYNC,
        }),
        Box::new(legacy::LegacyDriver {
            name: legacy::DRIVER_G203L,
        }),
        Box::new(legacy::LegacyDriver {
            name: legacy::DRIVER_G600,
        }),
        Box::new(legacy::LegacyDriver {
            name: legacy::DRIVER_G933,
        }),
        Box::new(legacy::LegacyDriver {
            name: legacy::DRIVER_X56,
        }),
        Box::new(Lightspeed),
        Box::new(Unified),
    ]
}

struct Lightspeed;

impl Driver for Lightspeed {
    fn name(&self) -> &'static str {
        unified::DRIVER_LIGHTSPEED
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        unified::detect_lightspeed(ctx)
    }
}

struct Unified;

impl Driver for Unified {
    fn name(&self) -> &'static str {
        unified::DRIVER_UNIFIED
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        unified::detect_unified(ctx)
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        unified::import_unified(controller, &hid::enumerate())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn driver_names_are_unique() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        let unique: HashSet<&&str> = names.iter().collect();

        assert_eq!(names.len(), 10);
        assert_eq!(unique.len(), names.len());
        assert!(names.iter().all(|name| name.starts_with("logitech_")));
    }

    #[test]
    fn leaves_wired_pids_to_hidpp20() {
        for pid in WIRED_PIDS_LEFT_TO_HIDPP20 {
            assert!(!legacy::REGISTRATIONS
                .iter()
                .any(|registration| registration.product_id == pid));
        }
    }

    #[test]
    fn detects_nothing_without_nodes() {
        let mut ctx = DetectContext::with_parts(Vec::new(), Vec::new(), Default::default(), true);
        let devices = crate::detect::detect(&mut ctx, &drivers());
        assert!(devices.is_empty());
    }
}
