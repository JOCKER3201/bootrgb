// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Thrustmaster Sol-R, Sol F16 and Sol F18 joysticks (USB 044F).
//!
//! Ported from OpenRGB 1.1 `Controllers/ThrustmasterSolController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `ThrustmasterSolControllerDetect.cpp`, `ThrustmasterSolController` and
//! `RGBController_ThrustmasterSol` (Direct mode). Written by Ken Sanislo for
//! OpenRGB; only the Sol-R was tested there, the F16/F18 entries share its
//! protocol.
//!
//! The LEDs are driven through USB interface 1, a vendor specific class
//! 255 interface without a hidraw node. OpenRGB uses libusb; this driver
//! uses usbfs (see `usbfs.rs`, the only part with `unsafe`).
//!
//! Matching, as the six product ids of OpenRGB's `device_list`: vendor
//! 0x044F with product 0x0422 (Sol-R Right), 0x042A (Sol-R Left), 0x0420
//! (F16 Right), 0x0421 (F18 Right), 0x0428 (F16 Left), 0x0429 (F18 Left).
//! Detection opens the device node and claims interface 1 (no data is
//! written; the claim fails when a kernel driver is bound, and that driver
//! is not detached, unlike libusb's auto-detach in OpenRGB). Device id:
//! `usb:<vid>:<pid>:<serial or sysfs port path>`.
//!
//! Layout: 21 LEDs in the zones `Thumbstick` (1), `TM Logo` (4), `Left
//! Buttons` (4), `Base Ring` (8) and `Right Buttons` (4), all for every
//! variant, as OpenRGB.
//!
//! Protocol: 64-byte interrupt reports to endpoint 0x02, 2 ms apart.
//! - base LEDs: `01 08 <count> FF` then `<led> R G B` per LED, 15 per report;
//! - the thumbstick (grip LED 0x00, which shares its id with the top right
//!   logo LED) has its own report `01 88 01 FF 00 R G B`.
//!
//! The count byte's top bit selects persistence (0x80 = saved to the
//! joystick's EEPROM). This driver always sends 0x00, volatile; OpenRGB's
//! "Save to device" is not ported, and neither is the colour read-back OpenRGB
//! does when it creates the controller (queries `02 00` and `02 80`).
//!
//! Lighting modes: the only mode is OpenRGB's `Direct` (value 0, per-LED
//! colours). OpenRGB marks it `MODE_FLAG_MANUAL_SAVE`, which has no
//! counterpart here (nothing is saved to the EEPROM). Its
//! `DeviceUpdateMode()` sends the LED colours, which is what `set_colors`
//! does.

mod usbfs;

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use usbfs::{UsbDeviceInfo, UsbInterface};

const VENDOR_ID: u16 = 0x044F;
const INTERFACE: u8 = 1;
const ENDPOINT_OUT: u8 = 0x02;
const PACKET_LEN: usize = 64;
const MAX_ENTRIES: usize = 15;
const TRANSFER_TIMEOUT: Duration = Duration::from_millis(1000);
const PACKET_DELAY: Duration = Duration::from_millis(2);

/// Report type bytes of base (logo, ring, buttons) and grip (thumbstick)
/// LED reports.
const REPORT_BASE: [u8; 2] = [0x01, 0x08];
const REPORT_GRIP: [u8; 2] = [0x01, 0x88];
const MARKER: u8 = 0xFF;
/// Marks the grip's LED 0x00, which shares its number with a logo LED.
pub const GRIP_FLAG: u16 = 0x100;

const DRIVER_NAME: &str = "thrustmaster_sol";

/// `(product id, name)`, OpenRGB's `device_list`.
const DEVICES: [(u16, &str); 6] = [
    (0x0422, "Thrustmaster Sol-R Right"),
    (0x042A, "Thrustmaster Sol-R Left"),
    (0x0420, "Thrustmaster Sol F16 Right"),
    (0x0421, "Thrustmaster Sol F18 Right"),
    (0x0428, "Thrustmaster Sol F16 Left"),
    (0x0429, "Thrustmaster Sol F18 Left"),
];

/// One LED: its name and its number in the reports.
pub struct Led {
    pub name: &'static str,
    pub value: u16,
}

const fn led(name: &'static str, value: u16) -> Led {
    Led { name, value }
}

/// A zone with its LEDs.
pub struct Zone {
    pub name: &'static str,
    pub leds: &'static [Led],
}

/// OpenRGB's zones and LEDs, in its order.
pub const ZONES: [Zone; 5] = [
    Zone {
        name: "Thumbstick",
        leds: &[led("Thumbstick", GRIP_FLAG)],
    },
    Zone {
        name: "TM Logo",
        leds: &[
            led("TM Logo Top Left", 0x01),
            led("TM Logo Bottom Left", 0x02),
            led("TM Logo Bottom Right", 0x03),
            led("TM Logo Top Right", 0x00),
        ],
    },
    Zone {
        name: "Left Buttons",
        leds: &[
            led("Button 5", 0x11),
            led("Button 6", 0x10),
            led("Button 7", 0x12),
            led("Button 8", 0x13),
        ],
    },
    Zone {
        name: "Base Ring",
        leds: &[
            led("Upper", 0x04),
            led("Upper Right", 0x05),
            led("Right", 0x06),
            led("Bottom Right", 0x0B),
            led("Bottom", 0x0C),
            led("Bottom Left", 0x0D),
            led("Left", 0x0E),
            led("Upper Left", 0x0F),
        ],
    },
    Zone {
        name: "Right Buttons",
        leds: &[
            led("Button 17", 0x07),
            led("Button 16", 0x08),
            led("Button 19", 0x0A),
            led("Button 18", 0x09),
        ],
    },
];

const LED_COUNT: usize = 21;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ThrustmasterSol)]
}

// ---------------------------------------------------------------------------
// Packets
// ---------------------------------------------------------------------------

type Packet = [u8; PACKET_LEN];

/// OpenRGB `BuildAndSendPackets` with the volatile flag: first one report
/// per grip LED in order, then the base LEDs in batches of 15.
pub fn build_packets(leds: &[(u16, Rgb)]) -> Vec<Packet> {
    let mut packets = Vec::new();
    let mut base = Vec::new();

    for &(value, color) in leds {
        if value & GRIP_FLAG != 0 {
            let mut packet = [0u8; PACKET_LEN];
            packet[0..2].copy_from_slice(&REPORT_GRIP);
            packet[2] = 0x01;
            packet[3] = MARKER;
            packet[4] = (value & 0xFF) as u8;
            packet[5] = color.r;
            packet[6] = color.g;
            packet[7] = color.b;
            packets.push(packet);
        } else {
            base.push(((value & 0xFF) as u8, color));
        }
    }

    for batch in base.chunks(MAX_ENTRIES) {
        let mut packet = [0u8; PACKET_LEN];
        packet[0..2].copy_from_slice(&REPORT_BASE);
        packet[2] = batch.len() as u8;
        packet[3] = MARKER;

        for (index, &(value, color)) in batch.iter().enumerate() {
            let offset = 4 + index * 4;
            packet[offset] = value;
            packet[offset + 1] = color.r;
            packet[offset + 2] = color.g;
            packet[offset + 3] = color.b;
        }

        packets.push(packet);
    }

    packets
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

/// The interrupt OUT endpoint; a trait so tests can record the reports.
trait Link: Send {
    fn send(&mut self, packet: &Packet) -> io::Result<()>;
}

impl Link for UsbInterface {
    fn send(&mut self, packet: &Packet) -> io::Result<()> {
        let written = self.interrupt_out(ENDPOINT_OUT, packet, TRANSFER_TIMEOUT)?;

        if written == PACKET_LEN {
            Ok(())
        } else {
            Err(io::Error::new(
                io::ErrorKind::WriteZero,
                format!("short transfer: {written} of {PACKET_LEN} bytes"),
            ))
        }
    }
}

struct Joystick<L: Link> {
    info: DeviceInfo,
    link: L,
    /// Pause between reports (zero in tests).
    delay: Duration,
}

impl<L: Link> Device for Joystick<L> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let leds: Vec<(u16, Rgb)> = ZONES
            .iter()
            .flat_map(|zone| zone.leds)
            .map(|led| led.value)
            .zip(colors.iter().copied())
            .collect();

        for packet in build_packets(&leds) {
            self.link
                .send(&packet)
                .map_err(|err| Error::io(self.info.name.clone(), err))?;
            thread::sleep(self.delay);
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported("no such mode")),
        }
    }
}

/// OpenRGB's mode list: `Direct` only (without `MODE_FLAG_MANUAL_SAVE`).
fn modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

fn product_name(product_id: u16) -> Option<&'static str> {
    DEVICES
        .iter()
        .find(|(pid, _)| *pid == product_id)
        .map(|&(_, name)| name)
}

fn has_serial(serial: &str) -> bool {
    serial.chars().any(|c| c != '0' && !c.is_whitespace())
}

fn device_id(device: &UsbDeviceInfo) -> String {
    let suffix = if has_serial(&device.serial) {
        device.serial.as_str()
    } else {
        device.sysfs_name.as_str()
    };

    format!(
        "usb:{:04x}:{:04x}:{suffix}",
        device.vendor_id, device.product_id
    )
}

/// The devices of `all` that are Sol joysticks, with their names.
fn candidates(all: &[UsbDeviceInfo]) -> Vec<(&UsbDeviceInfo, &'static str)> {
    all.iter()
        .filter(|device| device.vendor_id == VENDOR_ID)
        .filter_map(|device| Some((device, product_name(device.product_id)?)))
        .collect()
}

fn build_info(device: &UsbDeviceInfo, name: &str) -> DeviceInfo {
    DeviceInfo {
        id: device_id(device),
        name: name.to_string(),
        vendor: "Thrustmaster".to_string(),
        kind: DeviceKind::Other,
        location: device.location(),
        driver: DRIVER_NAME.to_string(),
        zones: ZONES
            .iter()
            .map(|zone| ZoneInfo::fixed(zone.name, zone.leds.len()))
            .collect(),
    }
}

struct ThrustmasterSol;

impl Driver for ThrustmasterSol {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let all = usbfs::enumerate();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (device, name) in candidates(&all) {
            if !ctx.claim(format!("usb:{}", device.sysfs_name)) {
                continue;
            }

            match UsbInterface::open(device, INTERFACE) {
                Ok(link) => {
                    ctx.log(format!("{name} at {}", device.dev_path()));
                    devices.push(Box::new(Joystick {
                        info: build_info(device, name),
                        link,
                        delay: PACKET_DELAY,
                    }));
                }
                Err(err) => ctx.log(format!(
                    "cannot claim interface {INTERFACE} of {name} at {}: {err}",
                    device.dev_path()
                )),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &usbfs::enumerate())
    }
}

/// Finds the joystick of an OpenRGB controller: by serial number when the
/// profile has one, else by OpenRGB's `USB: <bus>-<address>` location.
fn import_with(controller: &OpenRgbController, all: &[UsbDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != "Thrustmaster"
        || controller.description != "Thrustmaster Sol Series Joystick"
    {
        return None;
    }

    let same_model: Vec<&UsbDeviceInfo> = candidates(all)
        .into_iter()
        .filter(|(_, name)| *name == controller.name)
        .map(|(device, _)| device)
        .collect();
    let by_serial = || {
        let mut matching = same_model
            .iter()
            .filter(|device| device.serial == controller.serial);
        let first = matching.next()?;
        matching.next().is_none().then_some(*first)
    };
    let by_location = || {
        same_model
            .iter()
            .find(|device| device.location() == controller.location)
            .copied()
    };
    let device = if has_serial(&controller.serial) {
        by_serial().or_else(by_location)?
    } else {
        by_location().or_else(|| (same_model.len() == 1).then(|| same_model[0]))?
    };
    let colors = controller.effective_colors();

    if colors.len() != LED_COUNT {
        return None;
    }

    Some(DeviceConfig::new(
        device_id(device),
        controller.name.clone(),
        colors,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeFlags};
    use std::sync::{Arc, Mutex};

    struct Recorder(Arc<Mutex<Vec<Packet>>>);

    impl Link for Recorder {
        fn send(&mut self, packet: &Packet) -> io::Result<()> {
            self.0.lock().unwrap().push(*packet);
            Ok(())
        }
    }

    fn usb(product_id: u16, bus: u32, address: u32, serial: &str) -> UsbDeviceInfo {
        UsbDeviceInfo {
            sysfs_name: format!("{bus}-{address}.1"),
            vendor_id: VENDOR_ID,
            product_id,
            bus,
            address,
            serial: serial.to_string(),
        }
    }

    #[test]
    fn layout_has_21_leds_with_unique_values() {
        let values: Vec<u16> = ZONES
            .iter()
            .flat_map(|zone| zone.leds)
            .map(|led| led.value)
            .collect();

        assert_eq!(values.len(), LED_COUNT);
        let mut sorted = values.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted.len(), LED_COUNT);
        // 0x00..=0x13 for the base, the grip flag for the thumbstick
        assert_eq!(sorted.last(), Some(&GRIP_FLAG));
        assert_eq!(sorted[0], 0x00);
        assert_eq!(sorted[LED_COUNT - 2], 0x13);

        let sizes: Vec<usize> = ZONES.iter().map(|zone| zone.leds.len()).collect();
        assert_eq!(sizes, [1, 4, 4, 8, 4]);
    }

    #[test]
    fn matches_the_six_product_ids() {
        let all = vec![
            usb(0x0422, 1, 4, "A"),
            usb(0x042A, 1, 5, "B"),
            usb(0x0420, 1, 6, "C"),
            usb(0x0421, 1, 7, "D"),
            usb(0x0428, 1, 8, "E"),
            usb(0x0429, 1, 9, "F"),
            usb(0x0423, 1, 10, "G"),
            UsbDeviceInfo {
                vendor_id: 0x045E,
                ..usb(0x0422, 1, 11, "H")
            },
        ];
        let found = candidates(&all);

        assert_eq!(found.len(), 6);
        assert_eq!(found[0].1, "Thrustmaster Sol-R Right");
        assert_eq!(found[1].1, "Thrustmaster Sol-R Left");
        assert_eq!(found[2].1, "Thrustmaster Sol F16 Right");
        assert_eq!(found[3].1, "Thrustmaster Sol F18 Right");
        assert_eq!(found[4].1, "Thrustmaster Sol F16 Left");
        assert_eq!(found[5].1, "Thrustmaster Sol F18 Left");
    }

    #[test]
    fn builds_ids_and_info() {
        let with_serial = usb(0x0422, 1, 4, "SN123");
        assert_eq!(device_id(&with_serial), "usb:044f:0422:SN123");

        let without = usb(0x0422, 1, 4, "0000");
        assert_eq!(device_id(&without), "usb:044f:0422:1-4.1");

        let info = build_info(&with_serial, "Thrustmaster Sol-R Right");
        assert_eq!(info.led_count(), LED_COUNT);
        assert_eq!(info.zones.len(), 5);
        assert_eq!(info.location, "USB: 1-4");
        assert_eq!(info.zone_offset(3), 9);
    }

    #[test]
    fn builds_grip_and_base_reports() {
        let packets = build_packets(&[
            (GRIP_FLAG, Rgb::new(1, 2, 3)),
            (0x00, Rgb::new(4, 5, 6)),
            (0x0F, Rgb::new(7, 8, 9)),
        ]);

        assert_eq!(packets.len(), 2);
        assert_eq!(
            &packets[0][..9],
            &[0x01, 0x88, 0x01, 0xFF, 0x00, 1, 2, 3, 0]
        );
        assert_eq!(
            &packets[1][..14],
            &[0x01, 0x08, 0x02, 0xFF, 0x00, 4, 5, 6, 0x0F, 7, 8, 9, 0, 0]
        );
        assert!(packets.iter().all(|packet| packet.len() == 64));
    }

    #[test]
    fn batches_base_leds_in_fifteens() {
        let leds: Vec<(u16, Rgb)> = (0..20u16).map(|value| (value, Rgb::WHITE)).collect();
        let packets = build_packets(&leds);

        assert_eq!(packets.len(), 2);
        assert_eq!(packets[0][2], 15);
        assert_eq!(packets[1][2], 5);
        // The last LED of the first report fills bytes 60..64
        assert_eq!(&packets[0][60..64], &[14, 255, 255, 255]);
        // Never the persistence bit
        assert!(packets.iter().all(|packet| packet[2] & 0x80 == 0));
        assert!(build_packets(&[]).is_empty());
    }

    #[test]
    fn sends_every_led_once() {
        let sent = Arc::new(Mutex::new(Vec::new()));
        let mut device = Joystick {
            info: build_info(&usb(0x0422, 1, 4, "SN"), "Thrustmaster Sol-R Right"),
            link: Recorder(Arc::clone(&sent)),
            delay: Duration::ZERO,
        };
        let colors: Vec<Rgb> = (0..LED_COUNT as u8)
            .map(|index| Rgb::new(index, 0, 0))
            .collect();

        device.set_colors(&colors).unwrap();

        let packets = sent.lock().unwrap();
        // One grip report and 20 base LEDs in two reports
        assert_eq!(packets.len(), 3);
        assert_eq!(&packets[0][..8], &[0x01, 0x88, 0x01, 0xFF, 0x00, 0, 0, 0]);
        assert_eq!(packets[1][2], 15);
        assert_eq!(packets[2][2], 5);
        // Logo top left (colour index 1) is LED 0x01 and is sent first
        assert_eq!(&packets[1][4..8], &[0x01, 1, 0, 0]);
        // Logo top right (index 4) is LED 0x00 and sits in the fourth entry
        assert_eq!(&packets[1][16..20], &[0x00, 4, 0, 0]);

        assert!(device.set_colors(&colors[..4]).is_err());
        drop(packets);
        assert_eq!(sent.lock().unwrap().len(), 3);
    }

    #[test]
    fn direct_is_the_only_mode() {
        let sent = Arc::new(Mutex::new(Vec::new()));
        let mut device = Joystick {
            info: build_info(&usb(0x0422, 1, 4, "SN"), "Thrustmaster Sol-R Right"),
            link: Recorder(Arc::clone(&sent)),
            delay: Duration::ZERO,
        };
        let modes = device.modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);

        let colors = vec![Rgb::new(7, 8, 9); LED_COUNT];
        device.set_mode(0, &modes[0].defaults, &colors).unwrap();

        let packets = sent.lock().unwrap();
        assert_eq!(packets.len(), 3);
        assert_eq!(&packets[0][..8], &[0x01, 0x88, 0x01, 0xFF, 0x00, 7, 8, 9]);
        // Still never the persistence bit
        assert!(packets.iter().all(|packet| packet[2] & 0x80 == 0));
        drop(packets);

        assert!(device.set_mode(1, &modes[0].defaults, &colors).is_err());
        assert_eq!(sent.lock().unwrap().len(), 3);
    }

    #[test]
    fn imports_by_serial_or_location() {
        let all = vec![usb(0x0422, 1, 4, "AAA"), usb(0x0422, 1, 5, "BBB")];
        let controller = OpenRgbController {
            name: "Thrustmaster Sol-R Right".to_string(),
            vendor: "Thrustmaster".to_string(),
            description: "Thrustmaster Sol Series Joystick".to_string(),
            serial: "BBB".to_string(),
            location: "USB: 1-4".to_string(),
            colors: vec![Rgb::new(9, 9, 9); LED_COUNT],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &all).unwrap();
        assert_eq!(config.id, "usb:044f:0422:BBB");

        // Without a serial the location decides; two identical joysticks
        // without a matching location are ambiguous
        let no_serial = OpenRgbController {
            serial: String::new(),
            ..controller.clone()
        };
        assert_eq!(
            import_with(&no_serial, &all).unwrap().id,
            "usb:044f:0422:AAA"
        );
        let moved = OpenRgbController {
            location: "USB: 3-9".to_string(),
            ..no_serial
        };
        assert!(import_with(&moved, &all).is_none());
        assert!(import_with(&moved, &all[..1]).is_some());

        let wrong = OpenRgbController {
            colors: vec![Rgb::BLACK; 3],
            ..controller
        };
        assert!(import_with(&wrong, &all).is_none());
    }
}
