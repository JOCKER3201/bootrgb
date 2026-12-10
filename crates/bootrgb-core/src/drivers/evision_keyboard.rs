// SPDX-License-Identifier: GPL-2.0-or-later
//
//! EVision "V1" RGB keyboards (Redragon, Glorious, Ajazz, Tecware and many
//! other brands built on the Sonix 0C45 and EVision 320F controllers) over
//! hidraw.
//!
//! Ported from OpenRGB release 1.1, `Controllers/EVisionKeyboardController/
//! EVisionKeyboardController` (Adam Honse, GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IP` (interface 1, usage page 0xFF1C) for
//! 13 vendor/product pairs: `0C45:5004`, `5104`, `5204`, `652F`, `7672`,
//! `7698`, `8520` and `320F:5000`, `502A`, `505B`, `5078`, `5064`, `5084`.
//! A matching node is only opened; detection sends nothing (OpenRGB's
//! detector does not either), so a dry run is identical to a normal one.
//!
//! # Protocol
//!
//! Every packet is a 64-byte output report with report id 4:
//!
//! | byte | meaning |
//! |---|---|
//! | 0 | report id `0x04` |
//! | 1, 2 | checksum, little endian: the sum of bytes 3..64 |
//! | 3 | command |
//! | 4 | payload size |
//! | 5, 6 | parameter id (command `0x06`) or data offset (command `0x11`) |
//! | 8.. | payload |
//!
//! After each packet one input report (the acknowledgement) is read and
//! dropped, exactly like OpenRGB.
//!
//! The keyboard has no direct mode. [`Device::set_colors`] therefore does
//! what OpenRGB's "Custom" mode does: it selects the Custom hardware mode
//! (command `0x06`, parameter 0, `[0x14, brightness 4, speed 0, direction
//! 0, random 0, r 0, g 0, b 0]`, once per device object) and then writes the
//! 126 per-LED colours as seven `0x11` packets of 54 bytes (`r, g, b` per
//! LED in LED order, data offset 0, 54, 108, ...).
//!
//! # Persistence
//!
//! The keyboard stores its mode and its custom colours itself; OpenRGB marks
//! all of its modes as "automatic save" and offers no volatile path for this
//! family. There is no save/flash command in this driver (OpenRGB's
//! `SendKeyboardBegin`/`SendKeyboardEnd`, which its RGB controller never
//! calls, are not ported), but the Custom mode and its colours survive a
//! power cycle on the device side, which is the only way to colour this
//! family.
//!
//! # Differences from OpenRGB
//!
//! - The checksum is summed over unsigned bytes. OpenRGB sums `char`s, which
//!   are signed on x86 and so differ from the unsigned sum for every byte
//!   at or above 0x80; the V2 protocol of the same vendor, which verifies
//!   its checksums, uses the unsigned sum.
//! - Acknowledgements are read with a 250 ms timeout instead of blocking
//!   forever.
//! - The Custom mode is selected once per device object, not on every
//!   update.
//! - The 6x23 matrix of the UI is not ported; the keyboard is one zone of
//!   126 LEDs named `Keyboard LED <n>` like in OpenRGB.
//!
//! # Lighting modes
//!
//! The 17 modes of OpenRGB's `RGBController_EVisionKeyboard` are ported in
//! its order with its names, values, flags and ranges: "Custom" (per-LED
//! colours, the path of [`Device::set_colors`]) and the hardware effects
//! (colour waves, breathing, reactive, ...). Choosing a mode sends what
//! OpenRGB's `DeviceUpdateMode` sends: one `SendKeyboardModeEx` block
//! `[mode, brightness, speed, direction, random flag, r, g, b]` (the first
//! mode colour, black when the mode has none), followed for "Custom" by the
//! per-LED colours of `DeviceUpdateLEDs`. Every mode carries OpenRGB's
//! `MODE_FLAG_AUTOMATIC_SAVE`: the keyboard stores its mode itself, see
//! "Persistence" above. A hardware effect, or a Custom mode with other
//! parameters than [`Device::set_colors`] selects (brightness below the
//! highest), makes the next [`Device::set_colors`] select the Custom mode
//! again.
//! The initial brightness is the highest and the initial speed the normal
//! one, exactly like OpenRGB's constructor.

use std::collections::HashSet;
use std::io;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "evision_keyboard";
const VENDOR: &str = "EVision";

const SONIX_VID: u16 = 0x0C45;
const EVISION_VID: u16 = 0x320F;
/// OpenRGB `EVISION_KEYBOARD_USAGE_PAGE`.
const USAGE_PAGE: u16 = 0xFF1C;
/// The interface of every OpenRGB registration.
const INTERFACE: u8 = 1;

/// Vendor and product ids of OpenRGB's 13 registrations, in its order.
pub const PRODUCTS: [(u16, u16); 13] = [
    (SONIX_VID, 0x5004),
    (SONIX_VID, 0x5104),
    (SONIX_VID, 0x5204),
    (SONIX_VID, 0x652F),
    (SONIX_VID, 0x7672),
    (SONIX_VID, 0x7698),
    (SONIX_VID, 0x8520),
    (EVISION_VID, 0x5000),
    (EVISION_VID, 0x502A),
    (EVISION_VID, 0x505B),
    (EVISION_VID, 0x5078),
    (EVISION_VID, 0x5064),
    (EVISION_VID, 0x5084),
];

const REPORT_ID: u8 = 0x04;
const PACKET_LEN: usize = 64;
/// Offset of the payload in a packet.
const PAYLOAD_OFFSET: usize = 8;
/// OpenRGB `EVISION_KB_MAX_PACKET_SIZE`: colour bytes per packet.
const MAX_COLOR_BYTES: usize = 0x36;

const COMMAND_SET_PARAMETER: u8 = 0x06;
const COMMAND_WRITE_CUSTOM_COLORS: u8 = 0x11;

/// The parameter that selects mode, brightness, speed, direction, random
/// flag and mode colour in one 8-byte block.
const PARAMETER_MODE_BLOCK: u8 = 0x00;
const BRIGHTNESS_LOWEST: u8 = 0x00;
const BRIGHTNESS_HIGHEST: u8 = 0x04;
const SPEED_SLOWEST: u8 = 0x05;
const SPEED_NORMAL: u8 = 0x03;
const SPEED_FASTEST: u8 = 0x00;

// Hardware modes (OpenRGB `EVISION_KB_MODE_*`)
const MODE_COLOR_WAVE_SHORT: u8 = 0x01;
const MODE_COLOR_WAVE_LONG: u8 = 0x02;
const MODE_COLOR_WHEEL: u8 = 0x03;
const MODE_SPECTRUM_CYCLE: u8 = 0x04;
const MODE_BREATHING: u8 = 0x05;
const MODE_STATIC: u8 = 0x06;
const MODE_REACTIVE: u8 = 0x07;
const MODE_REACTIVE_RIPPLE: u8 = 0x08;
const MODE_REACTIVE_LINE: u8 = 0x09;
const MODE_STARLIGHT_FAST: u8 = 0x0A;
const MODE_BLOOMING: u8 = 0x0B;
const MODE_RAINBOW_WAVE_VERTICAL: u8 = 0x0C;
const MODE_HURRICANE: u8 = 0x0D;
const MODE_ACCUMULATE: u8 = 0x0E;
const MODE_VISOR: u8 = 0x10;
const MODE_RAINBOW_WAVE_CIRCLE: u8 = 0x12;
const MODE_CUSTOM: u8 = 0x14;

/// LEDs of the keyboard zone (OpenRGB `SetupZones`).
pub const LED_COUNT: usize = 126;

/// How long one acknowledgement is waited for.
const ACK_TIMEOUT: Duration = Duration::from_millis(250);

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(EvisionKeyboard)]
}

// ---------------------------------------------------------------------------
// Packets
// ---------------------------------------------------------------------------

/// Stores the checksum of bytes 3.. in bytes 1 and 2.
fn seal(packet: &mut [u8; PACKET_LEN]) {
    let checksum = packet[3..]
        .iter()
        .fold(0u16, |sum, &byte| sum.wrapping_add(u16::from(byte)));

    packet[1] = checksum as u8;
    packet[2] = (checksum >> 8) as u8;
}

/// OpenRGB `SendKeyboardData`: a custom colour data packet carrying up to
/// 54 bytes at `offset`.
pub fn color_packet(data: &[u8], offset: u16) -> [u8; PACKET_LEN] {
    let size = data.len().min(MAX_COLOR_BYTES);
    let mut packet = [0u8; PACKET_LEN];

    packet[0] = REPORT_ID;
    packet[3] = COMMAND_WRITE_CUSTOM_COLORS;
    packet[4] = size as u8;
    packet[5] = offset as u8;
    packet[6] = (offset >> 8) as u8;
    packet[PAYLOAD_OFFSET..PAYLOAD_OFFSET + size].copy_from_slice(&data[..size]);
    seal(&mut packet);
    packet
}

/// OpenRGB `SendKeyboardParameter`: a set-parameter packet.
pub fn parameter_packet(parameter: u8, data: &[u8]) -> [u8; PACKET_LEN] {
    let size = data.len().min(PACKET_LEN - PAYLOAD_OFFSET);
    let mut packet = [0u8; PACKET_LEN];

    packet[0] = REPORT_ID;
    packet[3] = COMMAND_SET_PARAMETER;
    packet[4] = size as u8;
    packet[5] = parameter;
    packet[PAYLOAD_OFFSET..PAYLOAD_OFFSET + size].copy_from_slice(&data[..size]);
    seal(&mut packet);
    packet
}

/// OpenRGB `SendKeyboardModeEx`: the mode block with every parameter.
fn mode_packet(
    mode: u8,
    brightness: u8,
    speed: u8,
    direction: u8,
    random: bool,
    color: Rgb,
) -> [u8; PACKET_LEN] {
    parameter_packet(
        PARAMETER_MODE_BLOCK,
        &[
            mode,
            brightness,
            speed,
            direction,
            u8::from(random),
            color.r,
            color.g,
            color.b,
        ],
    )
}

/// OpenRGB `SendKeyboardModeEx` with the values its Custom mode sends.
pub fn custom_mode_packet() -> [u8; PACKET_LEN] {
    mode_packet(MODE_CUSTOM, BRIGHTNESS_HIGHEST, 0, 0, false, Rgb::BLACK)
}

/// The packet that `DeviceUpdateMode` sends for the mode `mode` with
/// `settings`: the first mode colour (black when there is none) and the
/// random flag of the colour mode.
fn settings_packet(mode: &ModeInfo, settings: &ModeSettings) -> [u8; PACKET_LEN] {
    mode_packet(
        mode.value as u8,
        settings.brightness as u8,
        settings.speed as u8,
        settings.direction.openrgb_value() as u8,
        settings.color_mode == ColorMode::Random,
        settings.colors.first().copied().unwrap_or(Rgb::BLACK),
    )
}

// ---------------------------------------------------------------------------
// Modes
// ---------------------------------------------------------------------------

/// Brightness range and initial value shared by every mode.
fn with_brightness(mode: ModeInfo) -> ModeInfo {
    mode.with_brightness(
        u32::from(BRIGHTNESS_LOWEST),
        u32::from(BRIGHTNESS_HIGHEST),
        u32::from(BRIGHTNESS_HIGHEST),
    )
}

fn with_speed(mode: ModeInfo) -> ModeInfo {
    mode.with_speed(
        u32::from(SPEED_SLOWEST),
        u32::from(SPEED_FASTEST),
        u32::from(SPEED_NORMAL),
    )
}

/// One (black) mode colour plus random colours, starting in `initial`.
fn with_one_color(mode: ModeInfo, initial: ColorMode) -> ModeInfo {
    mode.with_mode_colors(1, 1, &[Rgb::BLACK])
        .with_random_colors()
        .with_color_mode(initial)
}

/// An effect with speed, brightness, one mode colour and random colours,
/// saved by the keyboard.
fn colored_effect(name: &str, value: u8) -> ModeInfo {
    with_one_color(
        with_brightness(with_speed(ModeInfo::new(name, u32::from(value)))),
        ColorMode::ModeSpecific,
    )
    .with_flags(ModeFlags::AUTOMATIC_SAVE)
}

/// The modes of OpenRGB's `RGBController_EVisionKeyboard`, in its order.
fn keyboard_modes() -> Vec<ModeInfo> {
    let save = ModeFlags::AUTOMATIC_SAVE;
    let wave = |name: &str, value: u8| {
        colored_effect(name, value).with_directions(ModeFlags::DIRECTION_LR, Direction::Left)
    };

    vec![
        with_brightness(ModeInfo::new("Custom", u32::from(MODE_CUSTOM)))
            .with_per_led_colors()
            .with_flags(save),
        wave("Color Wave", MODE_COLOR_WAVE_LONG),
        wave("Color Wave (Short)", MODE_COLOR_WAVE_SHORT),
        wave("Color Wheel", MODE_COLOR_WHEEL),
        with_brightness(with_speed(ModeInfo::new(
            "Spectrum Cycle",
            u32::from(MODE_SPECTRUM_CYCLE),
        )))
        .with_flags(save),
        colored_effect("Breathing", MODE_BREATHING),
        colored_effect("Hurricane", MODE_HURRICANE),
        colored_effect("Accumulate", MODE_ACCUMULATE),
        colored_effect("Starlight", MODE_STARLIGHT_FAST),
        with_one_color(
            with_brightness(ModeInfo::new("Visor", u32::from(MODE_VISOR))),
            ColorMode::ModeSpecific,
        )
        .with_flags(save),
        with_one_color(
            with_brightness(ModeInfo::new("Static", u32::from(MODE_STATIC))),
            ColorMode::ModeSpecific,
        )
        .with_flags(save),
        with_brightness(ModeInfo::new(
            "Rainbow Circle",
            u32::from(MODE_RAINBOW_WAVE_CIRCLE),
        ))
        .with_random_colors()
        .with_flags(save),
        colored_effect("Vertical Rainbow", MODE_RAINBOW_WAVE_VERTICAL)
            .with_directions(ModeFlags::DIRECTION_UD, Direction::Up),
        // OpenRGB offers mode-specific colours here but gives the mode
        // none, so the colour list stays empty
        with_brightness(with_speed(ModeInfo::new(
            "Blooming",
            u32::from(MODE_BLOOMING),
        )))
        .with_mode_colors(0, 0, &[])
        .with_random_colors()
        .with_color_mode(ColorMode::Random)
        .with_flags(save),
        colored_effect("Reactive", MODE_REACTIVE),
        colored_effect("Reactive Ripple", MODE_REACTIVE_RIPPLE),
        colored_effect("Reactive Line", MODE_REACTIVE_LINE),
    ]
}

/// The packets that write `colors` (one per LED): the colour bytes in LED
/// order, cut into 54-byte pieces with the running data offset.
pub fn color_packets(colors: &[Rgb]) -> Vec<[u8; PACKET_LEN]> {
    let bytes: Vec<u8> = colors
        .iter()
        .flat_map(|color| [color.r, color.g, color.b])
        .collect();

    bytes
        .chunks(MAX_COLOR_BYTES)
        .enumerate()
        .map(|(index, chunk)| color_packet(chunk, (index * MAX_COLOR_BYTES) as u16))
        .collect()
}

// ---------------------------------------------------------------------------
// Transport and device
// ---------------------------------------------------------------------------

/// The two operations the protocol needs from a hidraw node; a trait so
/// tests can script a device.
trait Transport: Send {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize>;
    /// Reads one report; 0 when nothing arrived within `timeout`.
    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Transport for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
        self.write(report)
    }

    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

struct Keyboard<T: Transport> {
    info: DeviceInfo,
    io: T,
    custom_mode_selected: bool,
}

impl<T: Transport> Keyboard<T> {
    fn new(info: DeviceInfo, io: T) -> Keyboard<T> {
        Keyboard {
            info,
            io,
            custom_mode_selected: false,
        }
    }

    /// Writes one packet and drops its acknowledgement.
    fn send(&mut self, packet: &[u8; PACKET_LEN]) -> Result<(), Error> {
        self.io
            .write_report(packet)
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))?;

        let mut ack = [0u8; PACKET_LEN];
        // OpenRGB ignores the answer
        let _ = self.io.read_report(&mut ack, ACK_TIMEOUT);
        Ok(())
    }
}

impl<T: Transport> Device for Keyboard<T> {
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

        if !self.custom_mode_selected {
            self.send(&custom_mode_packet())?;
            self.custom_mode_selected = true;
        }

        for packet in color_packets(colors) {
            self.send(&packet)?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        keyboard_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = keyboard_modes();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;
        let per_led = settings.color_mode == ColorMode::PerLed;

        if per_led && colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        // DeviceUpdateMode, then DeviceUpdateLEDs
        let packet = settings_packet(mode, settings);
        // `set_colors` skips the mode packet only while the keyboard runs
        // exactly the Custom mode it would select: a dimmed Custom mode or
        // an effect has to be replaced. Cleared before the write, so that a
        // failed send does not leave it set.
        self.custom_mode_selected = false;
        self.send(&packet)?;
        self.custom_mode_selected = packet == custom_mode_packet();

        if per_led {
            for packet in color_packets(colors) {
                self.send(&packet)?;
            }
        }

        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

/// OpenRGB's registrations: a listed vendor/product pair on interface 1
/// with usage page 0xFF1C.
fn is_candidate(info: &HidDeviceInfo) -> bool {
    PRODUCTS
        .iter()
        .any(|&(vendor, product)| info.matches(vendor, product))
        && info.interface_number == Some(INTERFACE)
        && info.has_usage_page(USAGE_PAGE)
}

/// OpenRGB's detector name, which becomes the controller name.
fn product_name(vendor_id: u16, product_id: u16) -> String {
    format!("EVision Keyboard {vendor_id:04X}:{product_id:04X}")
}

fn build_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: product_name(node.vendor_id, node.product_id),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", LED_COUNT)],
    }
}

struct EvisionKeyboard;

impl Driver for EvisionKeyboard {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_candidate(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut found_ids = HashSet::new();

        for node in nodes {
            let id = node.stable_id();

            if found_ids.contains(&id) {
                continue;
            }

            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(io) => {
                    let info = build_info(&node);
                    ctx.log(format!("{path}: {}", info.name));
                    found_ids.insert(id);
                    devices.push(Box::new(Keyboard::new(info, io)));
                }
                Err(err) => ctx.log(format!("cannot open {path}: {err}")),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

// ---------------------------------------------------------------------------
// OpenRGB import
// ---------------------------------------------------------------------------

/// The ids of an OpenRGB name `EVision Keyboard VVVV:PPPP`.
fn parse_product_name(name: &str) -> Option<(u16, u16)> {
    let ids = name.strip_prefix("EVision Keyboard ")?;
    let (vendor, product) = ids.split_once(':')?;
    let pair = (
        u16::from_str_radix(vendor, 16).ok()?,
        u16::from_str_radix(product, 16).ok()?,
    );

    PRODUCTS.contains(&pair).then_some(pair)
}

/// The colours OpenRGB shows: per-LED colours in Custom mode, the mode
/// colour on every LED in Static mode, otherwise the stored per-LED colours
/// as the closest static equivalent.
fn import_colors(controller: &OpenRgbController) -> Vec<Rgb> {
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    match mode {
        Some(mode) if mode.name == "Static" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; LED_COUNT]
        }
        _ => controller.effective_colors(),
    }
}

/// Maps an OpenRGB "EVision Keyboard" controller to the id of the node its
/// location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR {
        return None;
    }

    let (vendor_id, product_id) = parse_product_name(&controller.name)?;
    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| {
        node.path.as_os_str() == path && node.matches(vendor_id, product_id) && is_candidate(node)
    })?;
    let colors = import_colors(controller);

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        controller.name.clone(),
        colors,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ModeChoice};
    use crate::openrgb::OpenRgbMode;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    type Written = Arc<Mutex<Vec<Vec<u8>>>>;

    /// Records every packet written and answers nothing.
    struct FakeNode {
        written: Written,
    }

    impl Transport for FakeNode {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.written.lock().unwrap().push(report.to_vec());
            Ok(report.len())
        }

        fn read_report(&mut self, _buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            Ok(0)
        }
    }

    fn node(vendor_id: u16, product_id: u16, interface: Option<u8>, page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: "Keyboard".to_string(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input1".to_string(),
            usages: vec![hid::HidUsage { page, usage: 1 }],
        }
    }

    fn keyboard() -> (Keyboard<FakeNode>, Written) {
        let written = Arc::new(Mutex::new(Vec::new()));
        let io = FakeNode {
            written: Arc::clone(&written),
        };
        let info = build_info(&node(0x0C45, 0x652F, Some(1), USAGE_PAGE));
        (Keyboard::new(info, io), written)
    }

    #[test]
    fn registers_thirteen_products() {
        assert_eq!(PRODUCTS.len(), 13);

        for &(vendor, product) in &PRODUCTS {
            assert!(is_candidate(&node(vendor, product, Some(1), USAGE_PAGE)));
        }

        // Wrong interface, usage page or product
        assert!(!is_candidate(&node(0x0C45, 0x5004, Some(0), USAGE_PAGE)));
        assert!(!is_candidate(&node(0x0C45, 0x5004, None, USAGE_PAGE)));
        assert!(!is_candidate(&node(0x0C45, 0x5004, Some(1), 0xFF00)));
        assert!(!is_candidate(&node(0x0C45, 0x5041, Some(1), USAGE_PAGE)));
        assert!(!is_candidate(&node(0x320F, 0x5041, Some(1), USAGE_PAGE)));
    }

    #[test]
    fn names_follow_openrgb() {
        assert_eq!(product_name(0x0C45, 0x652F), "EVision Keyboard 0C45:652F");
        assert_eq!(product_name(0x320F, 0x502A), "EVision Keyboard 320F:502A");
        assert_eq!(
            parse_product_name("EVision Keyboard 320F:502A"),
            Some((0x320F, 0x502A))
        );
        assert_eq!(parse_product_name("EVision Keyboard 320F:5041"), None);
        assert_eq!(parse_product_name("EVision Keyboard"), None);
    }

    #[test]
    fn builds_the_custom_mode_packet() {
        let packet = custom_mode_packet();

        assert_eq!(
            &packet[..8],
            &[0x04, 0x26, 0x00, 0x06, 0x08, 0x00, 0x00, 0x00]
        );
        assert_eq!(
            &packet[8..16],
            &[0x14, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
        );
        let sum: u16 = packet[3..].iter().map(|&b| u16::from(b)).sum();
        assert_eq!(u16::from(packet[1]) | u16::from(packet[2]) << 8, sum);
        assert_eq!(sum, 0x06 + 0x08 + 0x14 + 0x04);
    }

    #[test]
    fn checksums_unsigned_bytes() {
        let packet = color_packet(&[0xFF, 0x80, 0x01], 0x0136);

        assert_eq!(packet[0], 0x04);
        assert_eq!(packet[3], 0x11);
        assert_eq!(packet[4], 3);
        assert_eq!((packet[5], packet[6]), (0x36, 0x01));
        assert_eq!(&packet[8..11], &[0xFF, 0x80, 0x01]);

        let sum = 0x11 + 3 + 0x36 + 0x01 + 0xFF + 0x80 + 0x01;
        assert_eq!(packet[1], (sum & 0xFF) as u8);
        assert_eq!(packet[2], (sum >> 8) as u8);
    }

    #[test]
    fn splits_126_colors_into_seven_packets() {
        let colors: Vec<Rgb> = (0..LED_COUNT as u8).map(|i| Rgb::new(i, i, i)).collect();
        let packets = color_packets(&colors);

        assert_eq!(packets.len(), 7);

        for (index, packet) in packets.iter().enumerate() {
            assert_eq!(packet[4], 0x36);
            let offset = usize::from(packet[5]) | usize::from(packet[6]) << 8;
            assert_eq!(offset, index * 0x36);
            // 18 LEDs per packet, LED order
            assert_eq!(packet[8], (index * 18) as u8);
            assert_eq!(packet[8 + 3 * 17 + 2], (index * 18 + 17) as u8);
        }
    }

    #[test]
    fn sets_the_mode_once_then_colors() {
        let (mut device, written) = keyboard();
        let colors = vec![Rgb::new(1, 2, 3); LED_COUNT];

        device.set_colors(&colors).unwrap();
        device.set_colors(&colors).unwrap();

        let written = written.lock().unwrap();
        // One mode packet and seven colour packets per call, mode only first
        assert_eq!(written.len(), 1 + 7 + 7);
        assert_eq!(written[0][3], COMMAND_SET_PARAMETER);
        assert!(written[1..]
            .iter()
            .all(|p| p[3] == COMMAND_WRITE_CUSTOM_COLORS));
        assert!(written.iter().all(|p| p.len() == PACKET_LEN && p[0] == 4));
        assert_eq!(&written[1][8..11], &[1, 2, 3]);
    }

    #[test]
    fn rejects_a_wrong_color_count() {
        let (mut device, written) = keyboard();

        assert!(device.set_colors(&[Rgb::WHITE; 10]).is_err());
        assert!(written.lock().unwrap().is_empty());
    }

    #[test]
    fn describes_the_device() {
        let (device, _) = keyboard();
        let info = device.info();

        assert_eq!(info.id, "hid:0c45:652f:usb-0000:0d:00.0-6");
        assert_eq!(info.name, "EVision Keyboard 0C45:652F");
        assert_eq!(info.kind, DeviceKind::Keyboard);
        assert_eq!(info.led_count(), 126);
        assert_eq!(info.zones.len(), 1);
    }

    fn controller(mode: &str, colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: "EVision Keyboard 0C45:652F".to_string(),
            vendor: "EVision".to_string(),
            location: "HID: /dev/hidraw4".to_string(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: mode.to_string(),
                colors: vec![Rgb::new(9, 8, 7)],
            }],
            colors,
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_custom_and_static_colors() {
        let nodes = [node(0x0C45, 0x652F, Some(1), USAGE_PAGE)];
        let per_led = vec![Rgb::new(1, 2, 3); LED_COUNT];

        let custom = import_with(&controller("Custom", per_led.clone()), &nodes).unwrap();
        assert_eq!(custom.id, "hid:0c45:652f:usb-0000:0d:00.0-6");
        assert_eq!(custom.colors, per_led);

        let fixed = import_with(&controller("Static", per_led), &nodes).unwrap();
        assert_eq!(fixed.colors, vec![Rgb::new(9, 8, 7); LED_COUNT]);
    }

    #[test]
    fn import_ignores_foreign_controllers() {
        let nodes = [node(0x0C45, 0x652F, Some(1), USAGE_PAGE)];
        let colors = vec![Rgb::WHITE; LED_COUNT];

        let mut other = controller("Custom", colors.clone());
        other.vendor = "Corsair".to_string();
        assert!(import_with(&other, &nodes).is_none());

        let mut moved = controller("Custom", colors.clone());
        moved.location = "HID: /dev/hidraw9".to_string();
        assert!(import_with(&moved, &nodes).is_none());

        let mut unlisted = controller("Custom", colors);
        unlisted.name = "EVision Keyboard 0C45:9999".to_string();
        assert!(import_with(&unlisted, &nodes).is_none());

        assert!(import_with(&controller("Custom", Vec::new()), &nodes).is_none());
    }

    fn mode_named(name: &str) -> (usize, ModeInfo) {
        let modes = keyboard_modes();
        let index = find_mode(&modes, name).unwrap();
        (index, modes[index].clone())
    }

    #[test]
    fn mode_list_follows_openrgb() {
        let modes = keyboard_modes();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert_eq!(
            names,
            [
                "Custom",
                "Color Wave",
                "Color Wave (Short)",
                "Color Wheel",
                "Spectrum Cycle",
                "Breathing",
                "Hurricane",
                "Accumulate",
                "Starlight",
                "Visor",
                "Static",
                "Rainbow Circle",
                "Vertical Rainbow",
                "Blooming",
                "Reactive",
                "Reactive Ripple",
                "Reactive Line",
            ]
        );
        assert!(modes.iter().all(ModeInfo::saves_automatically));
        assert!(modes.iter().all(ModeInfo::has_brightness));

        let (_, wave) = mode_named("Color Wave");
        assert_eq!(wave.value, 0x02);
        assert_eq!((wave.speed_min, wave.speed_max), (5, 0));
        assert_eq!(wave.defaults.speed, 3);
        assert_eq!(wave.defaults.brightness, 4);
        assert_eq!(wave.defaults.direction, Direction::Left);
        assert_eq!(wave.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(wave.defaults.colors, vec![Rgb::BLACK]);
        assert_eq!(mode_named("Color Wave (Short)").1.value, 0x01);
        assert_eq!(
            mode_named("Vertical Rainbow").1.defaults.direction,
            Direction::Up
        );
        assert_eq!(
            mode_named("Rainbow Circle").1.defaults.color_mode,
            ColorMode::Random
        );
        assert!(mode_named("Visor")
            .1
            .flags
            .contains(ModeFlags::MODE_SPECIFIC_COLOR));
        assert!(!mode_named("Visor").1.has_speed());
        assert!(mode_named("Spectrum Cycle").1.color_modes() == [ColorMode::None]);

        // Blooming offers mode colours but has none of its own
        let (_, blooming) = mode_named("Blooming");
        assert_eq!(blooming.defaults.color_mode, ColorMode::Random);
        assert!(blooming.defaults.colors.is_empty());
        assert_eq!((blooming.colors_min, blooming.colors_max), (0, 0));
    }

    #[test]
    fn sends_speed_brightness_direction_and_color() {
        let (mut device, written) = keyboard();
        let (index, mode) = mode_named("Color Wave");
        let settings = mode.settings(&ModeChoice {
            name: mode.name.clone(),
            speed: Some(0),
            brightness: Some(2),
            direction: Some(Direction::Right),
            color_mode: None,
            colors: Some(vec![Rgb::new(0x11, 0x22, 0x33)]),
        });

        device.set_mode(index, &settings, &[]).unwrap();

        let written = written.lock().unwrap();
        assert_eq!(written.len(), 1);
        assert_eq!(&written[0][..1], &[0x04]);
        assert_eq!(&written[0][3..5], &[COMMAND_SET_PARAMETER, 8]);
        // mode 0x02, brightness 2, speed 0, direction 1, random 0, colour
        assert_eq!(&written[0][8..16], &[0x02, 2, 0, 1, 0, 0x11, 0x22, 0x33]);
        let sum: u16 = written[0][3..].iter().map(|&b| u16::from(b)).sum();
        assert_eq!(
            u16::from(written[0][1]) | u16::from(written[0][2]) << 8,
            sum
        );
        assert_eq!(sum, 0x06 + 0x08 + 0x02 + 2 + 1 + 0x11 + 0x22 + 0x33);
    }

    #[test]
    fn sends_the_random_flag_and_vertical_direction() {
        let (mut device, written) = keyboard();
        let (index, mode) = mode_named("Vertical Rainbow");
        let settings = mode.settings(&ModeChoice {
            name: mode.name.clone(),
            direction: Some(Direction::Down),
            color_mode: Some(ColorMode::Random),
            colors: Some(vec![Rgb::new(9, 9, 9)]),
            ..ModeChoice::default()
        });

        device.set_mode(index, &settings, &[]).unwrap();

        let written = written.lock().unwrap();
        // mode 0x0C, brightness 4, speed 3, direction Down = 3, random 1,
        // the colour is sent although the keyboard picks its own
        assert_eq!(&written[0][8..16], &[0x0C, 4, 3, 3, 1, 9, 9, 9]);
    }

    #[test]
    fn modes_without_parameters_send_zeros() {
        let (mut device, written) = keyboard();
        let (index, mode) = mode_named("Spectrum Cycle");

        device
            .set_mode(
                index,
                &mode.settings(&ModeChoice::new("Spectrum Cycle")),
                &[],
            )
            .unwrap();

        // No colour mode: black colour, random 0, direction 0
        assert_eq!(
            &written.lock().unwrap()[0][8..16],
            &[0x04, 4, 3, 0, 0, 0, 0, 0]
        );

        let (index, mode) = mode_named("Blooming");
        device
            .set_mode(index, &mode.settings(&ModeChoice::new("Blooming")), &[])
            .unwrap();

        // Blooming starts in random colours and has no colour of its own
        assert_eq!(
            &written.lock().unwrap()[1][8..16],
            &[0x0B, 4, 3, 0, 1, 0, 0, 0]
        );
    }

    #[test]
    fn custom_mode_sends_the_mode_then_the_led_colors() {
        let (mut device, written) = keyboard();
        let (index, mode) = mode_named("Custom");
        let settings = mode.settings(&ModeChoice {
            name: mode.name.clone(),
            brightness: Some(1),
            ..ModeChoice::default()
        });
        let colors = vec![Rgb::new(1, 2, 3); LED_COUNT];

        assert_eq!(settings.color_mode, ColorMode::PerLed);
        device.set_mode(index, &settings, &colors).unwrap();

        {
            let written = written.lock().unwrap();
            assert_eq!(written.len(), 1 + 7);
            assert_eq!(&written[0][8..16], &[0x14, 1, 0, 0, 0, 0, 0, 0]);
            assert!(written[1..]
                .iter()
                .all(|p| p[3] == COMMAND_WRITE_CUSTOM_COLORS));
            assert_eq!(&written[1][8..11], &[1, 2, 3]);
        }

        // The dimmed Custom mode is not what set_colors selects, so it
        // sends the mode block again
        written.lock().unwrap().clear();
        device.set_colors(&colors).unwrap();
        assert_eq!(written.lock().unwrap().len(), 1 + 7);

        // With the initial parameters the Custom mode is already selected
        let initial = mode.settings(&ModeChoice::new("Custom"));
        device.set_mode(index, &initial, &colors).unwrap();
        written.lock().unwrap().clear();
        device.set_colors(&colors).unwrap();
        assert_eq!(written.lock().unwrap().len(), 7);

        assert!(device.set_mode(index, &settings, &colors[..5]).is_err());
    }

    #[test]
    fn an_effect_makes_set_colors_select_custom_again() {
        let (mut device, written) = keyboard();
        let colors = vec![Rgb::new(1, 2, 3); LED_COUNT];
        let (index, mode) = mode_named("Breathing");

        device.set_colors(&colors).unwrap();
        device
            .set_mode(index, &mode.settings(&ModeChoice::new("Breathing")), &[])
            .unwrap();
        written.lock().unwrap().clear();
        device.set_colors(&colors).unwrap();

        let written = written.lock().unwrap();
        assert_eq!(written.len(), 1 + 7);
        assert_eq!(&written[0][8..11], &[0x14, 4, 0]);
    }

    #[test]
    fn set_colors_after_mode_selects_custom_with_the_set_colors_packets() {
        let colors = vec![Rgb::new(1, 2, 3); LED_COUNT];
        let (mut fresh, fresh_written) = keyboard();
        fresh.set_colors(&colors).unwrap();
        let expected = fresh_written.lock().unwrap().clone();

        for name in [
            "Breathing",
            "Static",
            "Spectrum Cycle",
            "Blooming",
            "Custom",
        ] {
            let (index, mode) = mode_named(name);
            let (mut device, written) = keyboard();
            let mut settings = mode.settings(&ModeChoice::new(name));
            // A dimmed mode must not leave the colours dim
            settings.brightness = 1;

            device.set_mode(index, &settings, &colors).unwrap();
            written.lock().unwrap().clear();
            device.set_colors(&colors).unwrap();

            assert_eq!(*written.lock().unwrap(), expected, "{name}");
        }
    }

    #[test]
    fn rejects_unknown_modes() {
        let (mut device, written) = keyboard();

        assert!(device.set_mode(99, &ModeSettings::default(), &[]).is_err());
        assert!(written.lock().unwrap().is_empty());
        assert_eq!(device.modes().len(), 17);
        assert!(device.zone_modes(0).is_empty());
    }
}
