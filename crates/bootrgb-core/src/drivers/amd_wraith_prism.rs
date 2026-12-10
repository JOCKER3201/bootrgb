//! AMD Wraith Prism cooler (USB 2516:0051, the RGB-controlling USB cable).
//!
//! Ported from OpenRGB 1.1 `Controllers/AMDWraithPrismController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `AMDWraithPrismControllerDetect.cpp`, `AMDWraithPrismController` and
//! `RGBController_AMDWraithPrism` (Direct mode).
//!
//! Matching, as `REGISTER_HID_DETECTOR_IP("AMD Wraith Prism", ..., 0x2516,
//! 0x0051, 1, 0xFF00)`: vendor 0x2516, product 0x0051, USB interface 1,
//! usage page 0xFF00.
//!
//! Zones, in OpenRGB's order: `Logo` (1 LED, id 0x00), `Fan` (1 LED, id
//! 0x01) and `Ring` (15 LEDs, ids 0x08 down to 0x02, then 0x10 down to
//! 0x09). The colour byte order is R, G, B.
//!
//! Every report is 65 bytes (report id 0 plus 64 bytes) and the device
//! answers each one with a 64-byte report, which is read and discarded
//! like OpenRGB does. `set_colors` is OpenRGB's Direct mode:
//! 1. once per device: "enable direct control" (`41 80 03`) and "apply"
//!    (`51 28 .. E0`);
//! 2. a direct packet (`C0 01 <count>`, then `<led id> R G B` per LED) with
//!    the logo and fan LEDs;
//! 3. a second direct packet with the 15 ring LEDs.
//!
//! Detection sends nothing (OpenRGB opens the node and only later reads the
//! firmware version with `12 20`; that query is skipped here because the
//! version is not shown anywhere). Not ported: the hardware effect modes
//! (Breathing, Spectrum Cycle, Rainbow Wave, Bounce, Chase, Swirl) and the
//! ring-channel remap they need; OpenRGB does not write to the device's
//! flash, and neither does this driver.

use std::io;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x2516;
const PRODUCT_ID: u16 = 0x0051;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF00;

/// Report id 0 plus 64 data bytes.
const PACKET_LEN: usize = 65;
/// Reply size read after every write.
const REPLY_LEN: usize = 64;
const REPLY_TIMEOUT: Duration = Duration::from_millis(250);

/// LED id of the logo.
const LOGO_LED: u8 = 0x00;
/// LED id of the fan.
const FAN_LED: u8 = 0x01;
/// LED ids of the ring, in OpenRGB's zone order.
const RING_LEDS: [u8; 15] = [
    0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x10, 0x0F, 0x0E, 0x0D, 0x0C, 0x0B, 0x0A, 0x09,
];
const LED_COUNT: usize = 2 + RING_LEDS.len();
/// Most LEDs one direct packet can carry: 4 bytes each after a 5 byte header.
const MAX_DIRECT_LEDS: usize = (PACKET_LEN - 5) / 4;

const DRIVER_NAME: &str = "amd_wraith_prism";
const OPENRGB_NAME: &str = "AMD Wraith Prism";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AmdWraithPrism)]
}

// ---------------------------------------------------------------------------
// Packets
// ---------------------------------------------------------------------------

type Packet = [u8; PACKET_LEN];

/// OpenRGB `SendEnableCommand`: `41 80 03` takes direct control.
pub fn enable_packet(direct: bool) -> Packet {
    let mut packet = [0u8; PACKET_LEN];
    packet[1] = 0x41;
    packet[2] = 0x80;

    if direct {
        packet[3] = 0x03;
    }

    packet
}

/// OpenRGB `SendApplyCommand`.
pub fn apply_packet() -> Packet {
    let mut packet = [0u8; PACKET_LEN];
    packet[1] = 0x51;
    packet[2] = 0x28;
    packet[5] = 0xE0;
    packet
}

/// OpenRGB `SendDirectPacket`: `C0 01 <count> 00` and `<id> R G B` per LED
/// from byte 5. At most 15 LEDs fit; more are ignored.
pub fn direct_packet(leds: &[(u8, Rgb)]) -> Packet {
    let leds = &leds[..leds.len().min(MAX_DIRECT_LEDS)];
    let mut packet = [0u8; PACKET_LEN];
    packet[1] = 0xC0;
    packet[2] = 0x01;
    packet[3] = leds.len() as u8;

    for (index, &(id, color)) in leds.iter().enumerate() {
        let offset = 5 + index * 4;
        packet[offset] = id;
        packet[offset + 1] = color.r;
        packet[offset + 2] = color.g;
        packet[offset + 3] = color.b;
    }

    packet
}

/// The two direct packets for `colors` (logo, fan, 15 ring LEDs).
pub fn color_packets(colors: &[Rgb; LED_COUNT]) -> [Packet; 2] {
    let first = [(LOGO_LED, colors[0]), (FAN_LED, colors[1])];
    let ring: Vec<(u8, Rgb)> = RING_LEDS
        .iter()
        .zip(&colors[2..])
        .map(|(&id, &color)| (id, color))
        .collect();

    [direct_packet(&first), direct_packet(&ring)]
}

// ---------------------------------------------------------------------------
// Transport and device
// ---------------------------------------------------------------------------

/// One request/answer exchange; a trait so tests can record the traffic.
trait Port: Send {
    fn exchange(&mut self, packet: &Packet) -> io::Result<()>;
}

impl Port for HidDevice {
    fn exchange(&mut self, packet: &Packet) -> io::Result<()> {
        self.write(packet)?;

        // The answer carries nothing we need; reading it keeps the queue
        // of input reports empty like OpenRGB's hid_read.
        let mut reply = [0u8; REPLY_LEN];
        self.read_timeout(&mut reply, REPLY_TIMEOUT)?;
        Ok(())
    }
}

struct WraithPrism<P: Port> {
    info: DeviceInfo,
    port: P,
    direct: bool,
}

impl<P: Port> Device for WraithPrism<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let colors: &[Rgb; LED_COUNT] = colors.try_into().map_err(|_| {
            Error::config(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            ))
        })?;

        let io_error = |err| Error::io("AMD Wraith Prism", err);

        if !self.direct {
            self.port.exchange(&enable_packet(true)).map_err(io_error)?;
            self.port.exchange(&apply_packet()).map_err(io_error)?;
            self.direct = true;
        }

        for packet in color_packets(colors) {
            self.port.exchange(&packet).map_err(io_error)?;
        }

        Ok(())
    }
}

fn zones() -> Vec<ZoneInfo> {
    vec![
        ZoneInfo::fixed("Logo", 1),
        ZoneInfo::fixed("Fan", 1),
        ZoneInfo::fixed("Ring", RING_LEDS.len()),
    ]
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID)
        && node.interface_number == Some(INTERFACE)
        && node.has_usage_page(USAGE_PAGE)
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: OPENRGB_NAME.to_string(),
        vendor: "Cooler Master".to_string(),
        kind: DeviceKind::Cooler,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: zones(),
    }
}

struct AmdWraithPrism;

impl Driver for AmdWraithPrism {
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
                Ok(port) => {
                    ctx.log(format!("{OPENRGB_NAME} on {path}"));
                    devices.push(Box::new(WraithPrism {
                        info: build_info(&node),
                        port,
                        direct: false,
                    }));
                }
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &crate::hid::enumerate())
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != OPENRGB_NAME {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

    if colors.len() != LED_COUNT {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), OPENRGB_NAME, colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    struct Recorder(Arc<Mutex<Vec<Packet>>>);

    impl Port for Recorder {
        fn exchange(&mut self, packet: &Packet) -> io::Result<()> {
            self.0.lock().unwrap().push(*packet);
            Ok(())
        }
    }

    fn node(interface: Option<u8>, page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: String::new(),
            name: "Wraith Prism".to_string(),
            manufacturer: String::new(),
            product: "Wraith Prism".to_string(),
            physical_path: "usb-0000:0a:00.3-2/input1".to_string(),
            usages: vec![HidUsage { page, usage: 1 }],
        }
    }

    #[test]
    fn matches_interface_and_usage_page() {
        assert!(is_candidate(&node(Some(1), 0xFF00)));
        assert!(!is_candidate(&node(Some(0), 0xFF00)));
        assert!(!is_candidate(&node(None, 0xFF00)));
        assert!(!is_candidate(&node(Some(1), 0x0001)));

        let mut other = node(Some(1), 0xFF00);
        other.product_id = 0x0052;
        assert!(!is_candidate(&other));
    }

    #[test]
    fn builds_control_packets() {
        let enable = enable_packet(true);
        assert_eq!(enable.len(), 65);
        assert_eq!(&enable[..5], &[0x00, 0x41, 0x80, 0x03, 0x00]);
        assert!(enable[5..].iter().all(|&byte| byte == 0));
        assert_eq!(enable_packet(false)[3], 0x00);

        let apply = apply_packet();
        assert_eq!(&apply[..6], &[0x00, 0x51, 0x28, 0x00, 0x00, 0xE0]);
        assert!(apply[6..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn builds_direct_packets() {
        let packet = direct_packet(&[(0x00, Rgb::new(1, 2, 3)), (0x01, Rgb::new(4, 5, 6))]);
        assert_eq!(
            &packet[..14],
            &[0x00, 0xC0, 0x01, 0x02, 0x00, 0x00, 1, 2, 3, 0x01, 4, 5, 6, 0x00]
        );

        // Fifteen LEDs fill the packet exactly
        let ring: Vec<(u8, Rgb)> = (0..15).map(|id| (id, Rgb::new(id, 0, 255 - id))).collect();
        let packet = direct_packet(&ring);
        assert_eq!(packet[3], 15);
        assert_eq!(&packet[61..65], &[14, 14, 0, 241]);

        // Surplus LEDs are dropped instead of overflowing
        let many: Vec<(u8, Rgb)> = (0..20).map(|id| (id, Rgb::WHITE)).collect();
        assert_eq!(direct_packet(&many)[3], 15);
    }

    #[test]
    fn splits_colors_into_logo_fan_and_ring() {
        let mut colors = [Rgb::BLACK; LED_COUNT];

        for (index, color) in colors.iter_mut().enumerate() {
            *color = Rgb::new(index as u8, 0, 0);
        }

        let [first, second] = color_packets(&colors);
        assert_eq!(first[3], 2);
        assert_eq!(&first[5..13], &[0x00, 0, 0, 0, 0x01, 1, 0, 0]);
        assert_eq!(second[3], 15);
        // Ring LED 0 (colour index 2) is wired as id 0x08, the last as 0x09
        assert_eq!(&second[5..9], &[0x08, 2, 0, 0]);
        assert_eq!(&second[61..65], &[0x09, 16, 0, 0]);
    }

    #[test]
    fn enables_direct_mode_once() {
        let packets = Arc::new(Mutex::new(Vec::new()));
        let node = node(Some(1), 0xFF00);
        let mut device = WraithPrism {
            info: build_info(&node),
            port: Recorder(Arc::clone(&packets)),
            direct: false,
        };

        assert_eq!(device.info().led_count(), LED_COUNT);
        assert_eq!(device.info().zones.len(), 3);
        assert_eq!(device.info().kind, DeviceKind::Cooler);

        let colors = [Rgb::new(10, 20, 30); LED_COUNT];
        device.set_colors(&colors).unwrap();
        assert_eq!(packets.lock().unwrap().len(), 4);
        assert_eq!(packets.lock().unwrap()[0][1..4], [0x41, 0x80, 0x03]);
        assert_eq!(packets.lock().unwrap()[1][1..3], [0x51, 0x28]);
        assert_eq!(packets.lock().unwrap()[2][1..3], [0xC0, 0x01]);

        device.set_colors(&colors).unwrap();
        assert_eq!(packets.lock().unwrap().len(), 6);

        assert!(device.set_colors(&colors[..3]).is_err());
        assert_eq!(packets.lock().unwrap().len(), 6);
    }

    #[test]
    fn imports_openrgb_controller() {
        let controller = OpenRgbController {
            name: "AMD Wraith Prism".to_string(),
            location: "HID: /dev/hidraw4".to_string(),
            colors: vec![Rgb::new(1, 2, 3); LED_COUNT],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &[node(Some(1), 0xFF00)]).unwrap();
        assert_eq!(config.id, "hid:2516:0051:usb-0000:0a:00.3-2");
        assert_eq!(config.colors.len(), LED_COUNT);

        assert!(import_with(&controller, &[]).is_none());
        assert!(import_with(&controller, &[node(Some(0), 0xFF00)]).is_none());
    }
}
