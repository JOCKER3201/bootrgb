// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Corsair Hydro PRO RGB liquid coolers (Asetek, USB 1b1c: H100i PRO RGB
//! 0c15, H115i PRO RGB 0c13, H150i PRO RGB 0c12): the pump head's RGB LED.
//!
//! Ported from OpenRGB release 1.1, `Controllers/CorsairHydroController`
//! (Adam Honse). Not to be confused with the Hydro Platinum / PRO XT family
//! (`CorsairHydroPlatinumController`, a different protocol).
//!
//! # Transport
//!
//! OpenRGB talks to the cooler with libusb: bulk endpoints 0x01 (out) and
//! 0x81 (in) of interface 0 plus two vendor control transfers. bootrgb
//! does the same through the core's `usb` module (usbfs control and bulk
//! transfers); this driver only needs the small [`UsbLink`] trait, which
//! `usb::UsbDevice` implements here. Interface 0 is claimed with the kernel
//! driver detached, exactly what OpenRGB's detector does.
//!
//! # Detection
//!
//! The three product ids above under vendor 0x1B1C, found in
//! `/sys/bus/usb/devices` (read only). OpenRGB opens each of them with
//! libusb, detaches the kernel driver from interface 0, claims it, sends the
//! init control transfers and a firmware request. Here detection touches
//! nothing: the device is opened, the kernel driver detached and the init
//! sent at the first [`Device::set_colors`]. The firmware request (version
//! string only) is not sent.
//!
//! # Writing colours
//!
//! OpenRGB "Direct" is the firmware's "fixed" mode, a colour shift between
//! two identical colours:
//!
//! 1. once: control transfers `0x40 0x00 0xFFFF 0` and `0x40 0x02 0x0002 0`
//!    (UART enable and configuration; OpenRGB passes an infinite timeout,
//!    here it is 1 s),
//! 2. bulk write `56 02 R G B R G B` (the colour list; a single colour is
//!    sent twice because the controller needs two to update), read 3 bytes,
//! 3. bulk write `55 01` (apply "shift"), read 3 bytes.
//!
//! The firmware effects of OpenRGB's other modes (Blinking, Color Shift,
//! Pulsing) are available as [`effect_commands`], but the device interface
//! only carries colours.

use std::fs;
use std::io;
use std::path::PathBuf;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::openrgb::OpenRgbController;
use crate::sysfs;

pub const VENDOR_ID: u16 = 0x1B1C;

/// OpenRGB's `device_list`: product id and name.
pub const MODELS: [(u16, &str); 3] = [
    (0x0C15, "Corsair H100i PRO RGB"),
    (0x0C13, "Corsair H115i PRO RGB"),
    (0x0C12, "Corsair H150i PRO RGB"),
];

const VENDOR: &str = "Corsair";
const DRIVER: &str = "corsair_hydro_pro";

const INTERFACE: u8 = 0;
const ENDPOINT_OUT: u8 = 0x01;
const ENDPOINT_IN: u8 = 0x81;
const TIMEOUT: Duration = Duration::from_millis(1000);
/// Bytes of an acknowledgement.
const ACK_LEN: usize = 3;

const CMD_COLORS: u8 = 0x56;
const CMD_SPEED: u8 = 0x53;
const CMD_APPLY_SHIFT: u8 = 0x55;
const CMD_APPLY_PULSE: u8 = 0x52;
const CMD_APPLY_BLINK: u8 = 0x58;
/// The controller takes at most seven colours (OpenRGB's 23-byte buffer).
const MAX_COLORS: usize = 7;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CorsairHydroPro)]
}

/// What the driver needs from a USB device: the vendor control transfer
/// and bulk transfers on the cooler's interface.
pub trait UsbLink: Send {
    /// Control transfer, host to device, type vendor (`bmRequestType` 0x40).
    fn control_out(
        &mut self,
        request: u8,
        value: u16,
        index: u16,
        timeout: Duration,
    ) -> io::Result<()>;

    fn bulk_write(&mut self, endpoint: u8, data: &[u8], timeout: Duration) -> io::Result<usize>;

    fn bulk_read(
        &mut self,
        endpoint: u8,
        buffer: &mut [u8],
        timeout: Duration,
    ) -> io::Result<usize>;
}

/// Opens the cooler: detaches the kernel driver from interface 0 and claims
/// it, like OpenRGB's detector.
///
/// This build has no USB layer; see the module documentation.
fn open_link(node: &UsbNode, interface: u8) -> io::Result<Box<dyn UsbLink>> {
    let mut device = crate::usb::UsbDevice::open(&node.dev_path())?;

    device.detach_kernel_driver(u32::from(interface))?;
    device.claim_interface(u32::from(interface))?;
    Ok(Box::new(device))
}

impl UsbLink for crate::usb::UsbDevice {
    fn control_out(
        &mut self,
        request: u8,
        value: u16,
        index: u16,
        timeout: Duration,
    ) -> io::Result<()> {
        crate::usb::UsbDevice::control_out(self, request, value, index, timeout)
    }

    fn bulk_write(&mut self, endpoint: u8, data: &[u8], timeout: Duration) -> io::Result<usize> {
        crate::usb::UsbDevice::bulk_write(self, endpoint, data, timeout)
    }

    fn bulk_read(
        &mut self,
        endpoint: u8,
        buffer: &mut [u8],
        timeout: Duration,
    ) -> io::Result<usize> {
        crate::usb::UsbDevice::bulk_read(self, endpoint, buffer, timeout)
    }
}

/// Whether [`open_link`] can work at all, so that detection does not list
/// devices that can never be driven.
fn link_available() -> bool {
    true
}

/// A USB device as sysfs describes it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UsbNode {
    /// Name of the sysfs directory, e.g. `1-2.3` (bus and port path).
    pub sysfs_name: String,
    pub vendor_id: u16,
    pub product_id: u16,
    pub bus: u32,
    pub address: u32,
    /// The `serial` attribute, empty when the device has none.
    pub serial: String,
}

impl UsbNode {
    /// `/dev/bus/usb/<bus>/<address>`.
    pub fn dev_path(&self) -> PathBuf {
        PathBuf::from(format!("/dev/bus/usb/{:03}/{:03}", self.bus, self.address))
    }

    /// `usb:<vid>:<pid>:<serial or sysfs name>`, like the other USB drivers.
    fn id(&self) -> String {
        let suffix = if self.serial.is_empty() {
            &self.sysfs_name
        } else {
            &self.serial
        };

        format!(
            "usb:{:04x}:{:04x}:{suffix}",
            self.vendor_id, self.product_id
        )
    }
}

/// Lists the USB devices (not interfaces) in sysfs, sorted by name.
fn enumerate() -> Vec<UsbNode> {
    let Ok(entries) = fs::read_dir("/sys/bus/usb/devices") else {
        return Vec::new();
    };

    let mut nodes: Vec<UsbNode> = entries
        .flatten()
        .filter_map(|entry| {
            let dir = entry.path();

            Some(UsbNode {
                sysfs_name: entry.file_name().to_str()?.to_string(),
                vendor_id: sysfs::read_hex_u16(dir.join("idVendor"))?,
                product_id: sysfs::read_hex_u16(dir.join("idProduct"))?,
                bus: sysfs::read_string(dir.join("busnum"))?.parse().ok()?,
                address: sysfs::read_string(dir.join("devnum"))?.parse().ok()?,
                serial: sysfs::read_string(dir.join("serial")).unwrap_or_default(),
            })
        })
        .collect();

    nodes.sort_by(|a, b| a.sysfs_name.cmp(&b.sysfs_name));
    nodes
}

fn model_name(product_id: u16) -> Option<&'static str> {
    MODELS
        .iter()
        .find(|(pid, _)| *pid == product_id)
        .map(|(_, name)| *name)
}

/// `56 <n> R G B ...` for up to seven colours; a single colour is sent
/// twice (OpenRGB `SendColors`).
fn colors_packet(colors: &[Rgb]) -> Vec<u8> {
    let mut list: Vec<Rgb> = colors.iter().copied().take(MAX_COLORS).collect();

    if list.len() == 1 {
        list.push(list[0]);
    }

    let mut packet = vec![CMD_COLORS, list.len() as u8];

    for color in &list {
        packet.extend_from_slice(&[color.r, color.g, color.b]);
    }

    packet
}

/// OpenRGB's firmware effects.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Effect {
    /// Two identical colours shifted: a fixed colour (OpenRGB "Direct").
    Fixed,
    Blinking,
    ColorShift,
    Pulsing,
}

impl Effect {
    /// OpenRGB's default speed value of the mode (not a range check:
    /// OpenRGB's speed scale runs from the slow value to the fast one,
    /// Blinking 0x0F-0x05, Color Shift 0x46-0x0F, Pulsing 0x50-0x1E).
    pub fn default_speed(self) -> Option<u8> {
        match self {
            Effect::Fixed => None,
            Effect::Blinking => Some(0x0A),
            Effect::ColorShift => Some(0x28),
            Effect::Pulsing => Some(0x37),
        }
    }
}

/// The bulk writes of an effect: colours, speed (except for Fixed) and the
/// apply command. Each one is followed by a 3-byte acknowledgement read.
pub fn effect_commands(effect: Effect, colors: &[Rgb], speed: u8) -> Vec<Vec<u8>> {
    let mut commands = vec![colors_packet(colors)];

    if effect != Effect::Fixed {
        commands.push(vec![CMD_SPEED, speed]);
    }

    let apply = match effect {
        Effect::Fixed | Effect::ColorShift => CMD_APPLY_SHIFT,
        Effect::Pulsing => CMD_APPLY_PULSE,
        Effect::Blinking => CMD_APPLY_BLINK,
    };

    commands.push(vec![apply, 0x01]);
    commands
}

/// Runs the commands: write, then read the acknowledgement. A failed
/// write is an error; a missing acknowledgement is not (OpenRGB ignores
/// all transfer results).
fn run_commands(link: &mut dyn UsbLink, commands: &[Vec<u8>]) -> io::Result<()> {
    let mut ack = [0u8; ACK_LEN];

    for command in commands {
        link.bulk_write(ENDPOINT_OUT, command, TIMEOUT)?;
        let _ = link.bulk_read(ENDPOINT_IN, &mut ack, TIMEOUT);
    }

    Ok(())
}

/// OpenRGB `SendInit`.
fn init_link(link: &mut dyn UsbLink) -> io::Result<()> {
    link.control_out(0x00, 0xFFFF, 0x0000, TIMEOUT)?;
    link.control_out(0x02, 0x0002, 0x0000, TIMEOUT)
}

struct CorsairHydroPro;

impl Driver for CorsairHydroPro {
    fn name(&self) -> &'static str {
        DRIVER
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<UsbNode> = enumerate()
            .into_iter()
            .filter(|node| node.vendor_id == VENDOR_ID && model_name(node.product_id).is_some())
            .collect();

        if nodes.is_empty() {
            return Vec::new();
        }

        if !link_available() {
            ctx.log(format!(
                "{} cooler(s) found, but there is no USB transfer layer in this build",
                nodes.len()
            ));
            return Vec::new();
        }

        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            if !ctx.claim(format!("usb:{}", node.sysfs_name)) {
                continue;
            }

            let Some(name) = model_name(node.product_id) else {
                continue;
            };

            devices.push(Box::new(HydroPro {
                info: DeviceInfo {
                    id: node.id(),
                    name: name.to_string(),
                    vendor: VENDOR.to_string(),
                    kind: DeviceKind::Cooler,
                    location: format!(
                        "USB: {:04x}:{:04x} ({})",
                        node.vendor_id, node.product_id, node.sysfs_name
                    ),
                    driver: DRIVER.to_string(),
                    zones: vec![ZoneInfo::fixed("Pump Zone", 1)],
                },
                node,
                link: None,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let (product_id, _) = MODELS.iter().find(|(_, name)| *name == controller.name)?;
        let location = format!("USB: {VENDOR_ID:04x}:{product_id:04x}");

        if !controller.location.eq_ignore_ascii_case(&location) {
            return None;
        }

        let node = enumerate()
            .into_iter()
            .find(|node| node.vendor_id == VENDOR_ID && node.product_id == *product_id)?;

        // Direct shows the LED colour; the effect modes keep their first
        // colour, the closest fixed equivalent
        let mode = controller
            .active_mode
            .and_then(|index| controller.modes.get(index));
        let color = match mode {
            Some(mode) if mode.name != "Direct" => mode.colors.first().copied(),
            _ => controller.effective_colors().first().copied(),
        }?;

        Some(DeviceConfig::new(
            node.id(),
            controller.name.clone(),
            vec![color],
        ))
    }
}

struct HydroPro {
    info: DeviceInfo,
    node: UsbNode,
    /// Opened and initialised at the first `set_colors`.
    link: Option<Box<dyn UsbLink>>,
}

impl Device for HydroPro {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{} takes one colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        if self.link.is_none() {
            let mut link = open_link(&self.node, INTERFACE).map_err(|err| {
                Error::io(format!("opening {}", self.node.dev_path().display()), err)
            })?;

            init_link(link.as_mut()).map_err(|err| Error::io("initialising the cooler", err))?;
            self.link = Some(link);
        }

        let Some(link) = self.link.as_mut() else {
            return Err(Error::protocol("USB link is not open"));
        };

        let commands = effect_commands(Effect::Fixed, &[*color], 0);

        run_commands(link.as_mut(), &commands).map_err(|err| Error::io("sending the colour", err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct FakeLink {
        log: Vec<String>,
        fail_reads: bool,
    }

    impl UsbLink for FakeLink {
        fn control_out(
            &mut self,
            request: u8,
            value: u16,
            index: u16,
            _: Duration,
        ) -> io::Result<()> {
            self.log
                .push(format!("ctl {request:02x} {value:04x} {index:04x}"));
            Ok(())
        }

        fn bulk_write(&mut self, endpoint: u8, data: &[u8], _: Duration) -> io::Result<usize> {
            let hex: Vec<String> = data.iter().map(|b| format!("{b:02x}")).collect();
            self.log
                .push(format!("out {endpoint:02x} {}", hex.join(" ")));
            Ok(data.len())
        }

        fn bulk_read(&mut self, endpoint: u8, buffer: &mut [u8], _: Duration) -> io::Result<usize> {
            self.log.push(format!("in {endpoint:02x} {}", buffer.len()));

            if self.fail_reads {
                Err(io::Error::from(io::ErrorKind::TimedOut))
            } else {
                Ok(buffer.len())
            }
        }
    }

    #[test]
    fn single_color_is_sent_twice() {
        assert_eq!(
            colors_packet(&[Rgb::new(1, 2, 3)]),
            [0x56, 2, 1, 2, 3, 1, 2, 3]
        );
    }

    #[test]
    fn two_colors_and_limit() {
        assert_eq!(
            colors_packet(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]),
            [0x56, 2, 1, 2, 3, 4, 5, 6]
        );
        assert_eq!(colors_packet(&[Rgb::WHITE; 9]).len(), 2 + 7 * 3);
    }

    #[test]
    fn fixed_sequence() {
        let mut link = FakeLink::default();
        init_link(&mut link).unwrap();
        run_commands(
            &mut link,
            &effect_commands(Effect::Fixed, &[Rgb::new(9, 8, 7)], 0),
        )
        .unwrap();

        assert_eq!(
            link.log,
            [
                "ctl 00 ffff 0000",
                "ctl 02 0002 0000",
                "out 01 56 02 09 08 07 09 08 07",
                "in 81 3",
                "out 01 55 01",
                "in 81 3",
            ]
        );
    }

    #[test]
    fn effects_apply_commands() {
        let colors = [Rgb::BLACK, Rgb::WHITE];

        let blink = effect_commands(Effect::Blinking, &colors, 0x0A);
        assert_eq!(blink[1], [0x53, 0x0A]);
        assert_eq!(blink[2], [0x58, 0x01]);

        let pulse = effect_commands(Effect::Pulsing, &colors, 0x37);
        assert_eq!(pulse[2], [0x52, 0x01]);

        let shift = effect_commands(Effect::ColorShift, &colors, 0x28);
        assert_eq!(shift[2], [0x55, 0x01]);
        assert_eq!(Effect::ColorShift.default_speed(), Some(0x28));
        assert_eq!(Effect::Fixed.default_speed(), None);
    }

    #[test]
    fn missing_acknowledgement_is_not_an_error() {
        let mut link = FakeLink {
            fail_reads: true,
            ..FakeLink::default()
        };

        assert!(run_commands(&mut link, &effect_commands(Effect::Fixed, &[Rgb::BLACK], 0)).is_ok());
        assert_eq!(
            link.log
                .iter()
                .filter(|line| line.starts_with("out"))
                .count(),
            2
        );
    }

    #[test]
    fn models_and_ids() {
        assert_eq!(model_name(0x0C13), Some("Corsair H115i PRO RGB"));
        assert_eq!(model_name(0x0C18), None);

        let node = UsbNode {
            sysfs_name: "1-2.3".into(),
            vendor_id: VENDOR_ID,
            product_id: 0x0C15,
            bus: 1,
            address: 7,
            serial: String::new(),
        };

        assert_eq!(node.id(), "usb:1b1c:0c15:1-2.3");
        let with_serial = UsbNode {
            serial: "ABC123".into(),
            ..node.clone()
        };
        assert_eq!(with_serial.id(), "usb:1b1c:0c15:ABC123");
        assert_eq!(node.dev_path(), PathBuf::from("/dev/bus/usb/001/007"));
    }
}
