// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Philips amBX gaming lights (two lights and a three-part wall washer)
//! over raw USB.
//!
//! Ported from OpenRGB release 1.1, `Controllers/AMBXController`
//! (GPL-2.0-or-later). OpenRGB uses libusb; this driver reaches the device
//! through usbfs ([`super::usbfs_access`]).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_DETECTOR`: every USB device 0471:083F. Detection only
//! lists devices through sysfs and opens nothing, so it is the same in a
//! dry run. OpenRGB's constructor then opens the device, unbinds a kernel
//! driver from interface 0 and claims it; that happens here at the first
//! [`Device::set_colors`], not during detection.
//!
//! # Protocol
//!
//! One 6-byte interrupt transfer per light on endpoint 0x02 (100 ms
//! timeout), 2 ms apart: `A1 <light> 03 <r> <g> <b>`. The lights are Left
//! (0x0B), Right (0x1B), Wall Left (0x2B), Wall Center (0x3B) and Wall
//! Right (0x4B). Colours are plain R, G, B.
//!
//! # Modes
//!
//! OpenRGB has a single "Direct" mode (value 0, per-LED colours). Its
//! `DeviceUpdateMode` sends the colours, so [`Device::set_mode`] does what
//! [`Device::set_colors`] does. No hardware effects, no zone modes.
//!
//! Differences from OpenRGB: the lights are not switched off when the
//! device is closed (OpenRGB does that on exit), so the colours stay.
//! Failed transfers are reported as errors after all lights were tried.

use std::io;
use std::thread::sleep;
use std::time::Duration;

use super::usbfs_access::{self as usb, TransferKind, UsbDevice, UsbDeviceInfo};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x0471;
const PRODUCT_ID: u16 = 0x083F;

const NAME: &str = "Philips amBX";

const ENDPOINT_OUT: u8 = 0x02;
const PACKET_HEADER: u8 = 0xA1;
const SET_COLOR: u8 = 0x03;
const TRANSFER_TIMEOUT: Duration = Duration::from_millis(100);
const LIGHT_DELAY: Duration = Duration::from_millis(2);
const INTERFACE: u8 = 0;

const LIGHT_LEFT: u8 = 0x0B;
const LIGHT_RIGHT: u8 = 0x1B;
const LIGHT_WALL_LEFT: u8 = 0x2B;
const LIGHT_WALL_CENTER: u8 = 0x3B;
const LIGHT_WALL_RIGHT: u8 = 0x4B;

/// The zones, with the light ids of their LEDs, in OpenRGB's order.
const ZONES: [(&str, &[u8]); 2] = [
    ("Side Lights", &[LIGHT_LEFT, LIGHT_RIGHT]),
    (
        "Wallwasher",
        &[LIGHT_WALL_LEFT, LIGHT_WALL_CENTER, LIGHT_WALL_RIGHT],
    ),
];

fn light_ids() -> Vec<u8> {
    ZONES
        .iter()
        .flat_map(|(_, ids)| ids.iter().copied())
        .collect()
}

/// OpenRGB `SetLEDColor`.
fn color_packet(light: u8, color: Rgb) -> [u8; 6] {
    [PACKET_HEADER, light, SET_COLOR, color.r, color.g, color.b]
}

/// What the driver needs of the USB device.
trait Usb {
    /// Unbinds the kernel driver and claims the interface.
    fn open_interface(&mut self) -> io::Result<()>;
    /// Sends an interrupt-out packet to the lights endpoint.
    fn send(&mut self, packet: &[u8]) -> io::Result<()>;
    fn pause(&mut self, duration: Duration);
}

struct Port {
    device: UsbDevice,
}

impl Usb for Port {
    fn open_interface(&mut self) -> io::Result<()> {
        self.device.detach_kernel_driver(INTERFACE)?;
        self.device.claim_interface(INTERFACE)
    }

    fn send(&mut self, packet: &[u8]) -> io::Result<()> {
        let mut data = packet.to_vec();
        self.device
            .transfer(
                TransferKind::Interrupt,
                ENDPOINT_OUT,
                &mut data,
                TRANSFER_TIMEOUT,
            )
            .map(|_| ())
    }

    fn pause(&mut self, duration: Duration) {
        sleep(duration);
    }
}

/// OpenRGB `SetLEDColors` for all lights; every light is tried and the
/// first failure is returned afterwards.
fn write_lights(usb: &mut dyn Usb, colors: &[Rgb]) -> io::Result<()> {
    let mut first_error: Option<io::Error> = None;

    for (&light, &color) in light_ids().iter().zip(colors) {
        if let Err(err) = usb.send(&color_packet(light, color)) {
            first_error.get_or_insert(err);
        }

        usb.pause(LIGHT_DELAY);
    }

    first_error.map_or(Ok(()), Err)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(PhilipsAmbx)]
}

struct PhilipsAmbx;

impl Driver for PhilipsAmbx {
    fn name(&self) -> &'static str {
        "philips_ambx"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in usb::enumerate()
            .into_iter()
            .filter(|node| node.matches(VENDOR_ID, PRODUCT_ID))
        {
            let path = node.path.display().to_string();

            if !ctx.claim(path) {
                continue;
            }

            let mut info = build_info(&node, self.name());
            let same = devices
                .iter()
                .filter(|device| device.info().id == info.id)
                .count();

            if same > 0 {
                info.id = format!("{}#{}", info.id, same + 1);
            }

            devices.push(Box::new(Ambx {
                info,
                path: node,
                port: None,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &usb::enumerate())
    }
}

fn build_info(node: &UsbDeviceInfo, driver: &str) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: NAME.to_string(),
        vendor: "Philips".to_string(),
        kind: DeviceKind::Other,
        location: format!("USB: {} ({})", node.libusb_path(), node.path.display()),
        driver: driver.to_string(),
        zones: ZONES
            .iter()
            .map(|(name, ids)| ZoneInfo::fixed(*name, ids.len()))
            .collect(),
    }
}

/// OpenRGB's location is `USB: <bus>-<address>`.
fn import_with(controller: &OpenRgbController, nodes: &[UsbDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != NAME {
        return None;
    }

    let path = controller.location.strip_prefix("USB: ")?.trim();
    let node = nodes
        .iter()
        .find(|node| node.matches(VENDOR_ID, PRODUCT_ID) && node.libusb_path() == path)?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

struct Ambx {
    info: DeviceInfo,
    path: UsbDeviceInfo,
    /// The device, opened and claimed at the first colour write.
    port: Option<Port>,
}

impl Ambx {
    fn port(&mut self) -> Result<&mut Port, Error> {
        if self.port.is_none() {
            let device = self
                .path
                .open()
                .map_err(|err| Error::io(format!("opening {}", self.path.path.display()), err))?;
            let mut port = Port { device };
            port.open_interface()
                .map_err(|err| Error::io("claiming the amBX interface", err))?;
            self.port = Some(port);
        }

        self.port
            .as_mut()
            .ok_or_else(|| Error::protocol("the amBX device is not open"))
    }
}

impl Device for Ambx {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{NAME} takes {} colours, got {}",
                self.info.led_count(),
                colors.len()
            )));
        }

        let port = self.port()?;
        write_lights(port, colors).map_err(|err| Error::io("writing the amBX lights", err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!("{NAME} has no mode {index}"))),
        }
    }
}

/// OpenRGB's constructor list: "Direct" only.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeFlags};
    use crate::openrgb;
    use std::path::PathBuf;

    #[test]
    fn direct_is_the_only_mode() {
        let modes = mode_list();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
    }

    #[derive(Default)]
    struct Fake {
        sent: Vec<Vec<u8>>,
        pauses: usize,
        fail_at: Option<usize>,
    }

    impl Usb for Fake {
        fn open_interface(&mut self) -> io::Result<()> {
            Ok(())
        }

        fn send(&mut self, packet: &[u8]) -> io::Result<()> {
            let index = self.sent.len();
            self.sent.push(packet.to_vec());

            if self.fail_at == Some(index) {
                Err(io::Error::other("stall"))
            } else {
                Ok(())
            }
        }

        fn pause(&mut self, _duration: Duration) {
            self.pauses += 1;
        }
    }

    fn node(bus: u32, address: u32, name: &str) -> UsbDeviceInfo {
        UsbDeviceInfo {
            name: name.to_string(),
            path: PathBuf::from(format!("/dev/bus/usb/{bus:03}/{address:03}")),
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            bus,
            address,
            serial: String::new(),
            manufacturer: String::new(),
            product: String::new(),
        }
    }

    #[test]
    fn packet_layout() {
        assert_eq!(
            color_packet(LIGHT_WALL_CENTER, Rgb::new(1, 2, 3)),
            [0xA1, 0x3B, 0x03, 1, 2, 3]
        );
    }

    #[test]
    fn five_lights_in_openrgb_order() {
        assert_eq!(light_ids(), [0x0B, 0x1B, 0x2B, 0x3B, 0x4B]);

        let mut fake = Fake::default();
        let colors: Vec<Rgb> = (1..=5).map(|i| Rgb::new(i, i, i)).collect();
        write_lights(&mut fake, &colors).unwrap();

        assert_eq!(fake.sent.len(), 5);
        assert_eq!(fake.pauses, 5);
        assert_eq!(fake.sent[0], [0xA1, 0x0B, 0x03, 1, 1, 1]);
        assert_eq!(fake.sent[4], [0xA1, 0x4B, 0x03, 5, 5, 5]);
    }

    #[test]
    fn failures_do_not_stop_the_sequence() {
        let mut fake = Fake {
            fail_at: Some(1),
            ..Fake::default()
        };

        assert!(write_lights(&mut fake, &[Rgb::WHITE; 5]).is_err());
        assert_eq!(fake.sent.len(), 5);
    }

    #[test]
    fn info_and_ids() {
        let info = build_info(&node(1, 7, "1-5.2"), "philips_ambx");

        assert_eq!(info.id, "usb:0471:083f:1-5.2");
        assert_eq!(info.led_count(), 5);
        assert_eq!(info.zones[0].name, "Side Lights");
        assert_eq!(info.zones[1].led_count, 3);
        assert_eq!(info.location, "USB: 1-7 (/dev/bus/usb/001/007)");
    }

    #[test]
    fn imports_by_bus_and_address() {
        let profile = r#"{"controllers":[{"name":"Philips amBX","location":"USB: 1-7",
            "active_mode":0,"modes":[{"name":"Direct"}],"colors":[1,2,3,4,5]}]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();

        let config =
            import_with(&controllers[0], &[node(1, 6, "1-4"), node(1, 7, "1-5.2")]).unwrap();
        assert_eq!(config.id, "usb:0471:083f:1-5.2");
        assert_eq!(config.colors.len(), 5);

        assert!(import_with(&controllers[0], &[node(1, 6, "1-4")]).is_none());
    }
}
