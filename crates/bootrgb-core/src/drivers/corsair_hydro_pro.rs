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
//! # Modes
//!
//! OpenRGB's four modes: Direct (0), Blinking (1), Color Shift (2) and
//! Pulsing (3). The three effects take two mode colours and a speed (a
//! delay: the "slowest" value is the larger one, Blinking 0x0F-0x05, Color
//! Shift 0x46-0x0F, Pulsing 0x50-0x1E) and send, like `SetBlink`,
//! `SetShift` and `SetPulse`, the colour list `56 02 ..`, the speed
//! `53 <speed>` and the apply command (`58 01`, `55 01`, `52 01`), each
//! followed by a 3-byte read. The firmware keeps running the effect after
//! the host disconnects. Nothing is saved.

use std::fs;
use std::io;
use std::path::PathBuf;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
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

/// OpenRGB's mode list (`RGBController_CorsairHydro`): Direct and the three
/// effects with their delay ranges and two mode colours each.
fn mode_list() -> Vec<ModeInfo> {
    let effect = |name: &str, value: u32, slowest: u32, fastest: u32, default: u32| {
        ModeInfo::new(name, value)
            .with_speed(slowest, fastest, default)
            .with_mode_colors(2, 2, &[Rgb::BLACK; 2])
    };

    vec![
        ModeInfo::new("Direct", 0).with_per_led_colors(),
        effect("Blinking", 1, 0x0F, 0x05, 0x0A),
        effect("Color Shift", 2, 0x46, 0x0F, 0x28),
        effect("Pulsing", 3, 0x50, 0x1E, 0x37),
    ]
}

/// The effect behind mode `value` of [`mode_list`].
fn effect_of(value: u32) -> Option<Effect> {
    match value {
        0 => Some(Effect::Fixed),
        1 => Some(Effect::Blinking),
        2 => Some(Effect::ColorShift),
        3 => Some(Effect::Pulsing),
        _ => None,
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

impl HydroPro {
    /// Opens and initialises the USB link on first use.
    fn link(&mut self) -> Result<&mut dyn UsbLink, Error> {
        if self.link.is_none() {
            let mut link = open_link(&self.node, INTERFACE).map_err(|err| {
                Error::io(format!("opening {}", self.node.dev_path().display()), err)
            })?;

            init_link(link.as_mut()).map_err(|err| Error::io("initialising the cooler", err))?;
            self.link = Some(link);
        }

        match self.link.as_mut() {
            Some(link) => Ok(link.as_mut()),
            None => Err(Error::protocol("USB link is not open")),
        }
    }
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

        let link = self.link()?;
        let commands = effect_commands(Effect::Fixed, &[*color], 0);

        run_commands(link, &commands).map_err(|err| Error::io("sending the colour", err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;
        let effect = effect_of(mode.value)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        if effect == Effect::Fixed {
            return self.set_colors(colors);
        }

        let commands = effect_commands(effect, &settings.colors, settings.speed as u8);
        let link = self.link()?;

        run_commands(link, &commands).map_err(|err| Error::io("sending the effect", err))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice};
    use std::sync::{Arc, Mutex};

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

    /// A link whose log outlives the device that owns it.
    struct SharedLink(Arc<Mutex<Vec<String>>>);

    impl UsbLink for SharedLink {
        fn control_out(
            &mut self,
            request: u8,
            value: u16,
            index: u16,
            _: Duration,
        ) -> io::Result<()> {
            self.0
                .lock()
                .unwrap()
                .push(format!("ctl {request:02x} {value:04x} {index:04x}"));
            Ok(())
        }

        fn bulk_write(&mut self, endpoint: u8, data: &[u8], _: Duration) -> io::Result<usize> {
            let hex: Vec<String> = data.iter().map(|b| format!("{b:02x}")).collect();
            self.0
                .lock()
                .unwrap()
                .push(format!("out {endpoint:02x} {}", hex.join(" ")));
            Ok(data.len())
        }

        fn bulk_read(&mut self, endpoint: u8, buffer: &mut [u8], _: Duration) -> io::Result<usize> {
            self.0
                .lock()
                .unwrap()
                .push(format!("in {endpoint:02x} {}", buffer.len()));
            Ok(buffer.len())
        }
    }

    fn device_with_log() -> (HydroPro, Arc<Mutex<Vec<String>>>) {
        let log = Arc::new(Mutex::new(Vec::new()));
        let device = HydroPro {
            info: DeviceInfo {
                id: "usb:1b1c:0c15:test".into(),
                name: "Corsair H100i PRO RGB".into(),
                vendor: VENDOR.into(),
                kind: DeviceKind::Cooler,
                location: String::new(),
                driver: DRIVER.into(),
                zones: vec![ZoneInfo::fixed("Pump Zone", 1)],
            },
            node: UsbNode {
                sysfs_name: "1-1".into(),
                vendor_id: VENDOR_ID,
                product_id: 0x0C15,
                bus: 1,
                address: 2,
                serial: String::new(),
            },
            link: Some(Box::new(SharedLink(Arc::clone(&log)))),
        };

        (device, log)
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(names, ["Direct", "Blinking", "Color Shift", "Pulsing"]);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);

        let ranges: Vec<(u32, u32, u32)> = modes[1..]
            .iter()
            .map(|mode| (mode.speed_min, mode.speed_max, mode.defaults.speed))
            .collect();

        assert_eq!(
            ranges,
            [(0x0F, 0x05, 0x0A), (0x46, 0x0F, 0x28), (0x50, 0x1E, 0x37)]
        );

        for mode in &modes[1..] {
            assert_eq!((mode.colors_min, mode.colors_max), (2, 2));
            assert_eq!(mode.defaults.colors, [Rgb::BLACK; 2]);
            assert_eq!(mode.defaults.color_mode, ColorMode::ModeSpecific);
        }

        // Every default speed equals the one effect_commands documents
        assert_eq!(effect_of(1).unwrap().default_speed(), Some(0x0A));
        assert_eq!(effect_of(2).unwrap().default_speed(), Some(0x28));
        assert_eq!(effect_of(3).unwrap().default_speed(), Some(0x37));
    }

    #[test]
    fn color_shift_mode_sends_colors_speed_and_apply() {
        let (mut device, log) = device_with_log();
        let modes = device.modes();
        let settings = modes[2].settings(&ModeChoice {
            name: "Color Shift".into(),
            speed: Some(0x20),
            colors: Some(vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]),
            ..ModeChoice::default()
        });

        device.set_mode(2, &settings, &[Rgb::WHITE]).unwrap();

        assert_eq!(
            *log.lock().unwrap(),
            [
                "out 01 56 02 01 02 03 04 05 06",
                "in 81 3",
                "out 01 53 20",
                "in 81 3",
                "out 01 55 01",
                "in 81 3",
            ]
        );
    }

    #[test]
    fn blinking_and_pulsing_use_their_apply_commands() {
        let (mut device, log) = device_with_log();
        let modes = device.modes();

        for (index, speed, apply) in [(1, "0a", "58"), (3, "37", "52")] {
            log.lock().unwrap().clear();

            let settings = modes[index].settings(&ModeChoice::new(modes[index].name.clone()));

            device.set_mode(index, &settings, &[Rgb::WHITE]).unwrap();

            let log = log.lock().unwrap();

            assert_eq!(log[0], "out 01 56 02 00 00 00 00 00 00");
            assert_eq!(log[2], format!("out 01 53 {speed}"));
            assert_eq!(log[4], format!("out 01 {apply} 01"));
        }
    }

    #[test]
    fn direct_mode_is_the_fixed_colour() {
        let (mut device, log) = device_with_log();
        let settings = device.modes()[0].settings(&ModeChoice::new("Direct"));

        device.set_mode(0, &settings, &[Rgb::new(9, 8, 7)]).unwrap();

        assert_eq!(
            *log.lock().unwrap(),
            [
                "out 01 56 02 09 08 07 09 08 07",
                "in 81 3",
                "out 01 55 01",
                "in 81 3",
            ]
        );
        assert!(device.set_mode(4, &settings, &[Rgb::BLACK]).is_err());
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = [Rgb::new(9, 8, 7)];
        let (mut fresh, fresh_log) = device_with_log();

        fresh.set_colors(&color).unwrap();
        let expected = fresh_log.lock().unwrap().clone();

        // The fixed colour is the shift apply command (`55 01`), which
        // replaces a blink or pulse effect
        assert!(expected.contains(&"out 01 55 01".to_string()));

        for index in 1..mode_list().len() {
            let (mut device, log) = device_with_log();
            let settings = device.modes()[index].defaults.clone();

            device.set_mode(index, &settings, &color).unwrap();
            log.lock().unwrap().clear();
            device.set_colors(&color).unwrap();

            assert_eq!(*log.lock().unwrap(), expected, "after mode {index}");
        }
    }
}
