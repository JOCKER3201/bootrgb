// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Lian Li fan hubs, cable strips, the Galahad II Trinity AIO and the
//! Universal Screen.
//!
//! Ported from OpenRGB release 1.1, `Controllers/LianLiController` (Luca
//! Lovisa, Oliver P, Will Kennedy, Chris M, and others). Every OpenRGB
//! detector of the family is here, one bootrgb driver per OpenRGB
//! controller class:
//!
//! | Driver | OpenRGB detector | Ids | Transport |
//! |---|---|---|---|
//! | `lian_li_uni_hub` | `REGISTER_DETECTOR` "Lian Li Uni Hub" | 0cf2:7750 | usbfs vendor control transfers |
//! | `lian_li_universal_screen` | `REGISTER_DETECTOR` "Lian Li Universal Screen" | 0416:8050 | usbfs bulk OUT endpoint 1 |
//! | `lian_li_uni_hub_sl` | `_IPU` "Lian Li Uni Hub - SL" | 0cf2:a100, if 1, 0xFF72/0xA1 | hidraw |
//! | `lian_li_uni_hub_al` | `_IPU` "Lian Li Uni Hub - AL" | 0cf2:a101, if 1, 0xFF72/0xA1 | hidraw (firmware v1.7), usbfs (v1.0) |
//! | `lian_li_uni_hub_sl_v2` | `_IPU` "... SL V2", "... AL V2", "... SL V2 v0.5" | 0cf2:a103, a104, a105 | hidraw |
//! | `lian_li_uni_hub_sl_infinity` | `_IPU` "Lian Li Uni Hub - SL Infinity" | 0cf2:a102 | hidraw |
//! | `lian_li_strimer_l_connect` | `_IPU` "Lian Li Strimer L Connect" | 0cf2:a200, if 1, 0xFF72/0xA1 | hidraw |
//! | `lian_li_ga2_trinity` | `_I` "Lian Li GA II Trinity" (+ "Performance") | 0416:7373, 0416:7371, if 2 | hidraw |
//!
//! # Detection (read-only everywhere)
//!
//! - HID families match exactly OpenRGB's vendor/product id, interface and
//!   usage page/usage. The nodes are opened (plain `open`), nothing is
//!   sent.
//! - Uni Hub SL: accepted only when the USB product string ends in `-v1.8`
//!   (OpenRGB `ReadVersion() == "v1.8"`). The string comes from sysfs, the
//!   same value hidapi's `hid_get_product_string` returns.
//! - Uni Hub AL: the four characters after the last `-` of the product
//!   string decide like OpenRGB: `v1.7` is the HID protocol, `v1.0` the old
//!   control-transfer protocol (OpenRGB then registers its libusb
//!   `DetectLianLiUniHub_AL10` detector, which takes every 0cf2:a101 device;
//!   here only the USB device that owns the matching hidraw node is taken),
//!   anything else is skipped.
//! - Uni Hub (0cf2:7750) and Universal Screen (0416:8050) are found in
//!   `/sys/bus/usb/devices` and their usbfs node is opened. OpenRGB reads
//!   the Uni Hub firmware version with a control IN request in its
//!   constructor; that read is not needed and not done.
//! - GA II Trinity: OpenRGB's constructor sends a "firmware info" request
//!   (`01 86`) and reads two replies to show the version; bootrgb does not
//!   send it.
//!
//! # Writes (`set_colors`)
//!
//! Every family is driven in OpenRGB's per-LED mode ("Custom"/"Direct")
//! with OpenRGB's default mode parameters, so the hardware shows what
//! OpenRGB shows right after start. No family has a save command in
//! OpenRGB, and none is sent. Per family (details in the submodules):
//!
//! - Uni Hub: vendor control writes `40 80 0000 <wIndex>` of the fan count,
//!   192 colour bytes (RBG) per channel, static mode 0x01, speed, direction,
//!   brightness and the commits OpenRGB's `Synchronize()` sends; RGB header
//!   pass-through and sync mode off.
//! - Uni Hub AL v1.0: OpenRGB `LianLiUniHub_AL10Controller::Synchronize()`.
//! - Uni Hub SL: OpenRGB's "Static" mode path (activate, merge off, colours,
//!   mode). OpenRGB's "Custom" mode returns early and sends nothing.
//! - Uni Hub AL v1.7, SL V2, SL Infinity: OpenRGB `SetChannelLEDs()` (start
//!   action, colour data, commit with static effect) per channel in use,
//!   with OpenRGB's white limiters and the default "Custom" brightness
//!   (AL 37/50, SL V2 50/50, SL Infinity 37/50).
//! - Strimer L Connect: colours and Direct mode per strip, then "apply".
//! - GA II Trinity: one static-colour packet for both rings.
//! - Universal Screen: three bulk packets with 20 LEDs each.
//!
//! # Deviations from OpenRGB (all deliberate)
//!
//! - Uni Hub SL sends the full 194-byte colour report; OpenRGB passes
//!   `sizeof(pointer)` (8 bytes) to `hid_write`, which looks like a bug.
//! - Uninitialised parts of OpenRGB's colour buffers (AL v1.7, SL V2, SL
//!   Infinity: the LEDs after the last configured one of the last fan) are
//!   sent as zeros.
//! - Strimer L Connect: Direct mode is sent with brightness 100 % (0x00);
//!   OpenRGB's Direct mode leaves `brightness` at 0, which maps to the 0 %
//!   code 0x08.
//! - Universal Screen: the interface is detached/claimed at the first
//!   `set_colors` instead of during detection, and the kernel driver is
//!   bound again when the device is dropped.
//!
//! # Lighting modes
//!
//! Every controller has OpenRGB's modes with the same names, order, values,
//! flags, ranges and initial settings (Universal Screen 1, GA II Trinity
//! 15, Strimer L Connect 26, Uni Hub 15, Uni Hub AL v1.0 15, Uni Hub SL 16,
//! Uni Hub AL v1.7 19, SL V2 and SL Infinity 18 each); the submodules list
//! the details and the few deliberate differences. No mode saves anything:
//! OpenRGB has no save command and no `MODE_FLAG_AUTOMATIC_SAVE` in this
//! family, and there are no zone-specific modes.
//!
//! Not ported: the modes OpenRGB comments out (AL v1.0 "Rainbow Morph",
//! "Runway", "Meteor", "Stack", "RGB Header") and fan speed control
//! (commented out in OpenRGB). Nothing in the family is Windows- or
//! macOS-only.

mod ga2_trinity;
mod strimer;
mod uni_hub_hid;
mod uni_hub_usb;
mod universal_screen;

use std::io;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::device::{DeviceInfo, Rgb, ZoneInfo};
use crate::drivers::DriverList;
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;
use crate::usb::{self, UsbDeviceInfo};

const VENDOR: &str = "Lian Li";

/// OpenRGB `ENE_USB_VID`.
const ENE_VID: u16 = 0x0CF2;
/// OpenRGB `NUVOTON_USB_VID`.
const NUVOTON_VID: u16 = 0x0416;

/// Interface, usage page and usage of every `REGISTER_HID_DETECTOR_IPU` of
/// the family.
const HUB_INTERFACE: u8 = 0x01;
const HUB_USAGE_PAGE: u16 = 0xFF72;
const HUB_USAGE: u16 = 0xA1;

/// The pause OpenRGB makes after most packets.
const PACKET_PAUSE: Duration = Duration::from_millis(5);

pub fn drivers() -> DriverList {
    vec![
        Box::new(uni_hub_usb::UniHubDriver),
        Box::new(universal_screen::UniversalScreenDriver),
        Box::new(uni_hub_hid::UniHubSlDriver),
        Box::new(uni_hub_hid::UniHubAlDriver),
        Box::new(uni_hub_hid::UniHubSlV2Driver),
        Box::new(uni_hub_hid::UniHubSlInfinityDriver),
        Box::new(strimer::StrimerLConnectDriver),
        Box::new(ga2_trinity::Ga2TrinityDriver),
    ]
}

/// True when `info` is the vendor interface of a Lian Li hub or the
/// Strimer (`REGISTER_HID_DETECTOR_IPU(..., 0x01, 0xFF72, 0xA1)`).
fn is_hub_interface(info: &HidDeviceInfo, product_id: u16) -> bool {
    info.matches(ENE_VID, product_id)
        && info.interface_number == Some(HUB_INTERFACE)
        && info.has_usage(HUB_USAGE_PAGE, HUB_USAGE)
}

/// `count` zones `Channel 1` ... with 0 LEDs that can be resized up to
/// `max` (OpenRGB starts every hub channel empty).
fn channel_zones(count: usize, max: usize) -> Vec<ZoneInfo> {
    (1..=count)
        .map(|channel| ZoneInfo::resizable(format!("Channel {channel}"), 0, 0, max))
        .collect()
}

/// Shared `resize_zone` for the hub channels: only the zone size changes;
/// the hubs get the fan count with every colour update.
fn resize(info: &mut DeviceInfo, zone: usize, leds: usize) -> Result<(), Error> {
    let name = info.name.clone();
    let Some(zone_info) = info.zones.get_mut(zone) else {
        return Err(Error::config(format!("{name}: no zone {zone}")));
    };

    match zone_info.resizable {
        Some((min, max)) if (min..=max).contains(&leds) => {
            zone_info.led_count = leds;
            Ok(())
        }
        Some((min, max)) => Err(Error::config(format!(
            "{name}: {} takes {min} to {max} LEDs, not {leds}",
            zone_info.name
        ))),
        None => Err(Error::unsupported(format!(
            "{name}: {} cannot be resized",
            zone_info.name
        ))),
    }
}

/// Splits the concatenated colours into one list per zone, padding missing
/// colours with black.
fn zone_colors(info: &DeviceInfo, colors: &[Rgb]) -> Vec<Vec<Rgb>> {
    let mut offset = 0;

    info.zones
        .iter()
        .map(|zone| {
            let zone_colors = (offset..offset + zone.led_count)
                .map(|index| colors.get(index).copied().unwrap_or(Rgb::BLACK))
                .collect();
            offset += zone.led_count;
            zone_colors
        })
        .collect()
}

/// Writes HID output reports, pausing after each one when `pause` is set.
fn write_reports(
    device: &mut HidDevice,
    name: &str,
    reports: &[Vec<u8>],
    pause: Option<Duration>,
) -> Result<(), Error> {
    for report in reports {
        device
            .write(report)
            .map_err(|err| Error::io(format!("{name}: HID write"), err))?;

        if let Some(pause) = pause {
            thread::sleep(pause);
        }
    }

    Ok(())
}

/// `colour * scale` truncated, the float arithmetic OpenRGB uses for its
/// brightness factors.
fn scale(value: u8, factor: f32) -> u8 {
    (f32::from(value) * factor) as u8
}

/// Opens a matched hidraw node, logging failures.
fn open_hid(
    ctx: &mut crate::detect::DetectContext,
    info: &HidDeviceInfo,
    name: &str,
) -> Option<HidDevice> {
    match info.open() {
        Ok(device) => Some(device),
        Err(err) => {
            ctx.log(format!(
                "cannot open {} ({name}): {err}",
                info.path.display()
            ));
            None
        }
    }
}

/// The USB device a hidraw node belongs to (`.../1-6/1-6:1.1/0003:...`).
fn usb_device_of(info: &HidDeviceInfo) -> Option<UsbDeviceInfo> {
    let usb_dir = info.sysfs_path.parent()?.parent()?;
    usb::read_device_info(usb_dir)
}

/// The colours to import from an OpenRGB controller: per-LED colours, or
/// the first mode colour on every LED when a "Static" mode with a colour is
/// active.
fn import_colors(controller: &OpenRgbController) -> Vec<Rgb> {
    let leds: usize = controller.zones.iter().map(|zone| zone.leds_count).sum();
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    match mode {
        Some(mode) if mode.name == "Static" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; leds]
        }
        _ => controller.effective_colors(),
    }
}

/// The hidraw node behind an OpenRGB `HID: /dev/hidrawN` location, if it
/// still has one of the given ids.
fn import_hid_node(controller: &OpenRgbController, ids: &[(u16, u16)]) -> Option<HidDeviceInfo> {
    let path = controller.hid_path()?;
    let node = Path::new(path).file_name()?.to_str()?;
    let info = hid::read_device_info(
        &Path::new("/sys/class/hidraw").join(node),
        PathBuf::from(path),
    )?;

    ids.iter()
        .any(|&(vendor_id, product_id)| info.matches(vendor_id, product_id))
        .then_some(info)
}

/// Maps a HID controller of the family: name in `names`, node with one of
/// the vendor/product `ids`.
fn import_hid(
    controller: &OpenRgbController,
    names: &[&str],
    ids: &[(u16, u16)],
    resizable: bool,
) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || !names.contains(&controller.name.as_str()) {
        return None;
    }

    let info = import_hid_node(controller, ids)?;
    let mut config = DeviceConfig::new(
        info.stable_id(),
        controller.name.clone(),
        import_colors(controller),
    );

    if resizable {
        config.zone_sizes = controller.zone_sizes();
    }

    Some(config)
}

/// Parses OpenRGB's libusb location `USB: 6:2` into port numbers.
fn parse_usb_location(location: &str) -> Option<Vec<u8>> {
    let ports = location.strip_prefix("USB: ")?;
    ports
        .split(':')
        .map(|port| port.trim().parse::<u8>().ok())
        .collect()
}

/// Finds a raw USB device by ids and, when OpenRGB recorded them, port
/// numbers.
fn find_usb_device(vendor_id: u16, product_id: u16, ports: Option<&[u8]>) -> Option<UsbDeviceInfo> {
    usb::enumerate().into_iter().find(|info| {
        info.matches(vendor_id, product_id) && ports.is_none_or(|ports| info.ports == ports)
    })
}

fn io_error(name: &str, what: &str, err: io::Error) -> Error {
    Error::io(format!("{name}: {what}"), err)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::DeviceKind;
    use crate::hid::HidUsage;
    use crate::openrgb::{OpenRgbMode, OpenRgbZone};

    pub(super) fn hid_info(
        vendor_id: u16,
        product_id: u16,
        interface: Option<u8>,
        usages: &[(u16, u16)],
        product: &str,
    ) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: product.to_string(),
            physical_path: "usb-0000:0d:00.0-6/input1".into(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    pub(super) fn hub_info(zones: Vec<ZoneInfo>) -> DeviceInfo {
        DeviceInfo {
            id: "hid:0cf2:a100:x".into(),
            name: "Hub".into(),
            vendor: VENDOR.into(),
            kind: DeviceKind::Cooler,
            location: String::new(),
            driver: "test".into(),
            zones,
        }
    }

    #[test]
    fn registers_one_driver_per_controller_class() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        assert_eq!(
            names,
            [
                "lian_li_uni_hub",
                "lian_li_universal_screen",
                "lian_li_uni_hub_sl",
                "lian_li_uni_hub_al",
                "lian_li_uni_hub_sl_v2",
                "lian_li_uni_hub_sl_infinity",
                "lian_li_strimer_l_connect",
                "lian_li_ga2_trinity",
            ]
        );
    }

    #[test]
    fn hub_interface_matching() {
        let usage = [(0xFF72, 0xA1)];
        assert!(is_hub_interface(
            &hid_info(0x0CF2, 0xA100, Some(1), &usage, ""),
            0xA100
        ));
        assert!(!is_hub_interface(
            &hid_info(0x0CF2, 0xA100, Some(0), &usage, ""),
            0xA100
        ));
        assert!(!is_hub_interface(
            &hid_info(0x0CF2, 0xA100, Some(1), &[(0xFF72, 0xA2)], ""),
            0xA100
        ));
        assert!(!is_hub_interface(
            &hid_info(0x0CF3, 0xA100, Some(1), &usage, ""),
            0xA100
        ));
    }

    #[test]
    fn zones_split_resize_and_pad() {
        let mut info = hub_info(channel_zones(2, 64));
        assert_eq!(info.zones[1].name, "Channel 2");
        assert_eq!(info.led_count(), 0);

        resize(&mut info, 1, 3).unwrap();
        assert!(resize(&mut info, 0, 65).is_err());
        assert!(resize(&mut info, 2, 1).is_err());
        assert_eq!(info.led_count(), 3);

        let red = Rgb::new(255, 0, 0);
        let zones = zone_colors(&info, &[red, red]);
        assert_eq!(zones, [vec![], vec![red, red, Rgb::BLACK]]);
    }

    #[test]
    fn float_scaling_truncates() {
        let factor = 37.0f32 / 50.0;
        assert_eq!(scale(255, factor), 188);
        assert_eq!(scale(100, 1.0), 100);
        assert_eq!(scale(0, factor), 0);
    }

    #[test]
    fn usb_locations() {
        assert_eq!(parse_usb_location("USB: 6:2"), Some(vec![6, 2]));
        assert_eq!(parse_usb_location("USB: 3"), Some(vec![3]));
        assert_eq!(parse_usb_location("USB: 0416:8050"), None);
        assert_eq!(parse_usb_location("HID: /dev/hidraw1"), None);
    }

    #[test]
    fn import_colors_prefer_static_mode_colour() {
        let blue = Rgb::new(0, 0, 255);
        let mut controller = OpenRgbController {
            name: "Lian Li Uni Hub - SL V2".into(),
            vendor: VENDOR.into(),
            active_mode: Some(1),
            modes: vec![
                OpenRgbMode {
                    name: "Custom".into(),
                    colors: vec![],
                },
                OpenRgbMode {
                    name: "Static".into(),
                    colors: vec![blue],
                },
            ],
            zones: vec![OpenRgbZone {
                name: "Channel 1".into(),
                leds_count: 2,
                leds_min: 0,
                leds_max: 96,
            }],
            colors: vec![Rgb::WHITE; 2],
            ..OpenRgbController::default()
        };

        assert_eq!(import_colors(&controller), [blue, blue]);
        controller.active_mode = Some(0);
        assert_eq!(import_colors(&controller), [Rgb::WHITE, Rgb::WHITE]);
    }

    #[test]
    fn foreign_controllers_are_not_imported() {
        let controller = OpenRgbController {
            name: "Lian Li Uni Hub - SL".into(),
            vendor: "Someone else".into(),
            location: "HID: /dev/hidraw0".into(),
            ..OpenRgbController::default()
        };

        for driver in drivers() {
            assert!(driver.import_openrgb(&controller).is_none());
        }
    }
}
