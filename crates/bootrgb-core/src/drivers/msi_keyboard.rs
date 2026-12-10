// SPDX-License-Identifier: GPL-2.0-or-later
//
//! MSI Mystic Light keyboards over hidraw: the MS-1565 keyboard (four
//! lighting zones) and the 64-byte "Mystic Light 64" keyboards MS-1562,
//! MS-1563 and MS-1564 (one lighting zone, for example the GL66 laptop).
//!
//! Ported from OpenRGB release 1.1 `Controllers/MSIKeyboardController`
//! (`MSIKeyboard1565Controller` and `MSIMysticLight64Controller`,
//! GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_PU` with vendor 0x1462 and usage page
//! 0x00FF, usage 0x01 (any interface) for:
//!
//! | Product | Driver | OpenRGB name |
//! |---|---|---|
//! | 0x1601 | `msi_keyboard_1565` | MSI Keyboard MS_1565 |
//! | 0x1562 | `msi_keyboard_mystic_light_64` | MSI Mystic Light MS_1562 |
//! | 0x1563 | `msi_keyboard_mystic_light_64` | MSI Mystic Light MS_1563 |
//! | 0x1564 | `msi_keyboard_mystic_light_64` | MSI Mystic Light MS_1564 |
//!
//! Detection only opens the node (as OpenRGB does) and sends nothing.
//! The device name is the USB manufacturer and product string, like
//! OpenRGB's `GetDeviceName()`.
//!
//! # MS-1565 (feature reports of 64 bytes, report id 0x02)
//!
//! The keyboard has four zones and the "device" pseudo zone that addresses
//! all of them. For every zone that is written, OpenRGB `SetMode()` sends:
//!
//! 1. the zone selection `02 01 <zone>`, zone byte 1, 2, 4, 8 for zones 1
//!    to 4 and 15 for the whole device;
//! 2. the effect packet `02 02 <mode> <speed lo> <speed hi> 00 00 0F 01
//!    <wave direction> <10 x (time, R, G, B) key frames>`.
//!
//! The static mode (mode 1) is used: key frames 0 and 1 hold the colour at
//! times 0 and 100, the speed is OpenRGB's 12.00 s default (1200 = 0x04B0)
//! and the brightness 100 %. When all four colours are equal one write to
//! the whole device is sent, otherwise one write per zone.
//!
//! # MS-1562/3/4 (feature report of 64 bytes, report id 0x02)
//!
//! `02 00 <mode> <speed> <brightness> <colour count> <7 x RGB>`; the steady
//! mode (1) with brightness level 10 (100 %), speed 0 and one colour.
//!
//! # Lighting modes
//!
//! MS-1565: OpenRGB builds five effects ("Off", "Static", "Breathing",
//! "Color Cycle", "Wave") for the whole device and again for each of the
//! four zones ("Static zone 2", ...), 25 modes in all, in that order. The
//! zone variants are ordinary device modes that select one zone, so
//! [`Device::zone_modes`] stays empty. `set_mode` sends what
//! `DeviceUpdateLEDs()` sends: the zone selection and the effect packet.
//! The speed is `1200 - 9 * speed` (1/100 s per cycle), the mode colours
//! become key frames scaled by the brightness, and a last key frame at time
//! 100 repeats the first colour. The device has no "Direct" mode.
//!
//! MS-1562/3/4: "Off", "Static", "Breathing", "Flashing", "Double
//! Flashing", "Spectrum Cycle" and "Smooth Spectrum Cycle" (7 modes), sent
//! as `02 00 <mode> <speed> <brightness> <colour count> <7 x RGB>`. OpenRGB
//! fills every mode with the seven rainbow colours; the modes without a
//! speed ("Static") only take one colour, so their initial colour list is
//! cut to that one, as the mode contract requires.
//!
//! Nothing is ever saved to the devices: neither OpenRGB controller has a
//! save command, and none is sent here.

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR: &str = "MSI";
const MSI_USB_VID: u16 = 0x1462;
const USAGE_PAGE: u16 = 0x00FF;
const USAGE: u16 = 0x01;

const PID_MS_1565: u16 = 0x1601;
const PIDS_MYSTIC_LIGHT_64: [u16; 3] = [0x1562, 0x1563, 0x1564];

const REPORT_ID: u8 = 0x02;
const PACKET_SIZE: usize = 64;

const DRIVER_1565: &str = "msi_keyboard_1565";
const DRIVER_64: &str = "msi_keyboard_mystic_light_64";

const DESCRIPTION_1565: &str = "MSI Mystic Light MS-1565 Keyboard Device";
const DESCRIPTION_64: &str = "MSI Mystic Light Device (64-byte)";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Ms1565Driver), Box::new(MysticLight64Driver)]
}

/// Feature-report output, so the write sequences can be tested.
trait Transport: Send {
    fn send_feature(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()>;
}

impl Transport for HidDevice {
    fn send_feature(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()> {
        self.send_feature_report(packet).map(|_| ())
    }
}

fn check_len(name: &str, colors: &[Rgb], expected: usize) -> Result<(), Error> {
    if colors.len() == expected {
        Ok(())
    } else {
        Err(Error::config(format!(
            "{name}: expected {expected} colours, got {}",
            colors.len()
        )))
    }
}

/// OpenRGB `GetDeviceName()`: manufacturer string, a space, product string.
fn device_name(info: &HidDeviceInfo, fallback: &str) -> String {
    let name = format!("{} {}", info.manufacturer.trim(), info.product.trim());
    let name = name.trim();

    if name.is_empty() {
        fallback.to_string()
    } else {
        name.to_string()
    }
}

/// `base`, or `base#2`, `base#3`, ... when earlier devices took it.
fn unique_id(taken: &[String], base: String) -> String {
    let count = taken
        .iter()
        .filter(|id| **id == base || id.starts_with(&format!("{base}#")))
        .count();

    if count == 0 {
        base
    } else {
        format!("{base}#{}", count + 1)
    }
}

/// Opens every accepted node and builds a device from it.
fn detect_nodes(
    ctx: &mut DetectContext,
    accepts: fn(&HidDeviceInfo) -> bool,
    build: fn(String, &HidDeviceInfo, HidDevice) -> Box<dyn Device>,
) -> Vec<Box<dyn Device>> {
    let candidates: Vec<HidDeviceInfo> = ctx
        .hid_devices()
        .iter()
        .filter(|info| accepts(info))
        .cloned()
        .collect();
    let mut devices: Vec<Box<dyn Device>> = Vec::new();
    let mut ids: Vec<String> = Vec::new();

    for info in &candidates {
        let path = info.path.display().to_string();

        if !ctx.claim(path.clone()) {
            continue;
        }

        let hid = match info.open() {
            Ok(hid) => hid,
            Err(err) => {
                ctx.log(format!("{path}: cannot open: {err}"));
                continue;
            }
        };

        let id = unique_id(&ids, info.stable_id());
        ids.push(id.clone());
        devices.push(build(id, info, hid));
    }

    devices
}

/// Resolves the `HID: /dev/hidrawN` location of an OpenRGB controller on
/// the running system; the node must still be one of our devices.
fn resolve_node(
    controller: &OpenRgbController,
    accepts: fn(&HidDeviceInfo) -> bool,
) -> Option<HidDeviceInfo> {
    let path = controller.hid_path()?;
    let node = Path::new(path).file_name()?.to_str()?;
    let info = hid::read_device_info(
        &Path::new("/sys/class/hidraw").join(node),
        PathBuf::from(path),
    )?;

    accepts(&info).then_some(info)
}

fn msi_node(info: &HidDeviceInfo) -> bool {
    info.vendor_id == MSI_USB_VID && info.has_usage(USAGE_PAGE, USAGE)
}

fn mode_color(controller: &OpenRgbController) -> Option<Rgb> {
    let index = controller.active_mode?;
    controller.modes.get(index)?.colors.first().copied()
}

// ---------------------------------------------------------------------------
// MS-1565
// ---------------------------------------------------------------------------

const ZONE_COUNT: usize = 4;
/// `zone_map` of `MSIKeyboard1565Controller.cpp`: zones 1 to 4, then the
/// whole device (`MS_1565_ZONE_DEVICE`).
const ZONE_BYTES: [u8; ZONE_COUNT] = [1, 2, 4, 8];
const ZONE_DEVICE_BYTE: u8 = 15;
const MODE_1565_OFF: u8 = 0;
const MODE_1565_STEADY: u8 = 1;
const MODE_1565_BREATHING: u8 = 2;
const MODE_1565_CYCLE: u8 = 3;
const MODE_1565_WAVE: u8 = 4;
const KEY_FRAMES: usize = 10;
/// Cycle duration in 1/100 s of mode speed 0 (`1200 - 9 * speed`).
const STATIC_SPEED: u16 = 1200;
/// Modes of a zone group: the whole device, then the four zones.
const MODES_PER_GROUP: usize = ZONE_COUNT + 1;

/// The zone selection packet (`02 01 <zone>`).
fn select_packet(zone_byte: u8) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = 0x01;
    packet[2] = zone_byte;
    packet
}

/// `FeaturePacket_MS1565`: `frames` are the (time, colour) key frames, at
/// most [`KEY_FRAMES`].
fn effect_packet(
    mode: u8,
    cycle: u16,
    wave_direction: u8,
    frames: &[(u8, Rgb)],
) -> [u8; PACKET_SIZE] {
    debug_assert!(frames.len() <= KEY_FRAMES);

    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = 0x02;
    packet[2] = mode;
    // speed2 is the low byte, speed1 the high byte (little endian)
    packet[3] = (cycle & 0xFF) as u8;
    packet[4] = (cycle >> 8) as u8;
    // unused, unused2, unused3, unused4
    packet[7] = 0x0F;
    packet[8] = 0x01;
    packet[9] = wave_direction;

    for (index, (time, color)) in frames.iter().take(KEY_FRAMES).enumerate() {
        let base = 10 + index * 4;
        packet[base] = *time;
        packet[base + 1] = color.r;
        packet[base + 2] = color.g;
        packet[base + 3] = color.b;
    }

    packet
}

/// The effect packet in the steady mode with one colour.
fn steady_packet(color: Rgb) -> [u8; PACKET_SIZE] {
    effect_packet(
        MODE_1565_STEADY,
        STATIC_SPEED,
        0,
        &[(0, color), (100, color)],
    )
}

/// The packets that show `colors` (one per zone): one write to the whole
/// device when all zones agree, otherwise one write per zone.
fn frames_1565(colors: &[Rgb; ZONE_COUNT]) -> Vec<[u8; PACKET_SIZE]> {
    if colors.iter().all(|color| *color == colors[0]) {
        return vec![select_packet(ZONE_DEVICE_BYTE), steady_packet(colors[0])];
    }

    colors
        .iter()
        .zip(ZONE_BYTES)
        .flat_map(|(color, zone)| [select_packet(zone), steady_packet(*color)])
        .collect()
}

/// One effect of OpenRGB's `SetupModes()`: `zone_group` is the effect, the
/// zone variants follow it in [`modes_1565`].
fn effect_1565(name: &str, value: u8, zone_group: Option<usize>) -> ModeInfo {
    let name = match zone_group {
        Some(zone) => format!("{name} zone {zone}"),
        None => name.to_string(),
    };

    if value == MODE_1565_OFF {
        // colour mode none; OpenRGB still resizes the colour list to one
        let mut mode = ModeInfo::new(name, u32::from(value));
        mode.defaults.colors = vec![Rgb::BLACK];
        return mode;
    }

    // SetupMode(): every other effect has mode colours (one for the steady
    // mode, nine key frames otherwise, all black) and brightness 0 to 100
    let colors = if value == MODE_1565_STEADY {
        1
    } else {
        KEY_FRAMES - 1
    };
    let mut mode = ModeInfo::new(name, u32::from(value))
        .with_mode_colors(1, colors, &vec![Rgb::BLACK; colors])
        .with_brightness(0, 100, 100);

    if value != MODE_1565_STEADY {
        mode = mode.with_speed(0, 100, 50);
    }
    if value == MODE_1565_WAVE {
        mode = mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Left);
    }

    mode
}

/// The 25 modes of the MS-1565 in OpenRGB's order.
fn modes_1565() -> Vec<ModeInfo> {
    let effects = [
        ("Off", MODE_1565_OFF),
        ("Static", MODE_1565_STEADY),
        ("Breathing", MODE_1565_BREATHING),
        ("Color Cycle", MODE_1565_CYCLE),
        ("Wave", MODE_1565_WAVE),
    ];
    let mut modes = Vec::with_capacity(effects.len() * MODES_PER_GROUP);

    for (name, value) in effects {
        modes.push(effect_1565(name, value, None));
        modes.extend((1..=ZONE_COUNT).map(|zone| effect_1565(name, value, Some(zone))));
    }

    modes
}

/// The zone byte of mode `index` (`mode_zones[active_mode]`).
fn mode_zone_byte(index: usize) -> u8 {
    match index % MODES_PER_GROUP {
        0 => ZONE_DEVICE_BYTE,
        zone => ZONE_BYTES[zone - 1],
    }
}

/// `DeviceUpdateLEDs()`: the zone selection and the effect packet of a
/// mode.
fn mode_packets_1565(
    mode: &ModeInfo,
    zone_byte: u8,
    settings: &ModeSettings,
) -> [[u8; PACKET_SIZE]; 2] {
    // 1/100 s per cycle: 12.00 s at speed 0, 3.00 s at speed 100
    let cycle = 1200u32.saturating_sub(9 * settings.speed) as u16;
    let brightness = settings.brightness.min(100);
    let scale = |channel: u8| (u32::from(channel) * brightness / 100) as u8;
    let scaled = |color: Rgb| Rgb::new(scale(color.r), scale(color.g), scale(color.b));

    let colors: Vec<Rgb> = if settings.colors.is_empty() {
        vec![Rgb::BLACK]
    } else {
        settings
            .colors
            .iter()
            .copied()
            .take(KEY_FRAMES - 1)
            .collect()
    };
    let mut frames: Vec<(u8, Rgb)> = colors
        .iter()
        .enumerate()
        .map(|(index, color)| ((index * 100 / colors.len()) as u8, scaled(*color)))
        .collect();
    // the last key frame repeats the first colour
    frames.push((100, scaled(colors[0])));

    [
        select_packet(zone_byte),
        effect_packet(
            mode.value as u8,
            cycle,
            settings.direction.openrgb_value() as u8,
            &frames,
        ),
    ]
}

struct Ms1565<T: Transport> {
    info: DeviceInfo,
    io: T,
}

impl<T: Transport> Device for Ms1565<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_len(&self.info.name, colors, ZONE_COUNT)?;
        let colors: [Rgb; ZONE_COUNT] = [colors[0], colors[1], colors[2], colors[3]];

        for packet in frames_1565(&colors) {
            self.io.send_feature(&packet).map_err(|err| {
                Error::io(format!("writing the colours of {}", self.info.name), err)
            })?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        modes_1565()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = modes_1565();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("{}: no mode {index}", self.info.name)))?;

        for packet in mode_packets_1565(mode, mode_zone_byte(index), settings) {
            self.io.send_feature(&packet).map_err(|err| {
                Error::io(
                    format!("writing mode {} of {}", mode.name, self.info.name),
                    err,
                )
            })?;
        }

        Ok(())
    }
}

fn is_1565(info: &HidDeviceInfo) -> bool {
    msi_node(info) && info.product_id == PID_MS_1565
}

fn build_1565(id: String, info: &HidDeviceInfo, hid: HidDevice) -> Box<dyn Device> {
    Box::new(Ms1565 {
        info: DeviceInfo {
            id,
            name: device_name(info, "MSI Mystic Light MS-1565 Keyboard"),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Keyboard,
            location: info.location(),
            driver: DRIVER_1565.to_string(),
            zones: (1..=ZONE_COUNT)
                .map(|zone| ZoneInfo::fixed(format!("Zone {zone}"), 1))
                .collect(),
        },
        io: hid,
    })
}

struct Ms1565Driver;

impl Driver for Ms1565Driver {
    fn name(&self) -> &'static str {
        DRIVER_1565
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_nodes(ctx, is_1565, build_1565)
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.description != DESCRIPTION_1565 {
            return None;
        }

        let colors = import_colors_1565(controller)?;
        let info = resolve_node(controller, is_1565)?;
        Some(DeviceConfig::new(
            info.stable_id(),
            controller.name.clone(),
            colors,
        ))
    }
}

/// The OpenRGB device-wide "Static" and "Off" modes; the per-zone modes
/// ("Static zone 2", ...) cannot be told apart from a four-colour state.
fn import_colors_1565(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    match controller.active_mode_name()? {
        "Off" => Some(vec![Rgb::BLACK; ZONE_COUNT]),
        "Static" => Some(vec![mode_color(controller)?; ZONE_COUNT]),
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// MS-1562/3/4
// ---------------------------------------------------------------------------

const MODE_64_OFF: u8 = 0;
const MODE_64_STEADY: u8 = 1;
const MODE_64_BREATHING: u8 = 2;
const MODE_64_PULSE: u8 = 3;
const MODE_64_DOUBLE_PULSE: u8 = 4;
const MODE_64_CYCLE: u8 = 5;
const MODE_64_SMOOTH_CYCLE: u8 = 6;
const BRIGHTNESS_64_MIN: u32 = 1;
const BRIGHTNESS_64_MAX: u8 = 10;
const SPEED_64_LOW: u32 = 0;
const SPEED_64_HIGH: u32 = 2;
/// Colour slots of the packet; the driver uses the first.
const MAX_COLORS_64: usize = 7;
const _: () = assert!(6 + MAX_COLORS_64 * 3 <= PACKET_SIZE);

/// `FeaturePacket_64` in the steady mode with one colour.
fn steady_packet_64(color: Rgb) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = REPORT_ID;
    // packet[1] is the constant 0
    packet[2] = MODE_64_STEADY;
    packet[3] = 0; // speed: low
    packet[4] = BRIGHTNESS_64_MAX;
    packet[5] = 1; // colour count
    packet[6] = color.r;
    packet[7] = color.g;
    packet[8] = color.b;
    packet
}

/// The seven rainbow colours OpenRGB puts into every mode
/// (`0x000000FF` ... `0x00FF00FF` as `0x00BBGGRR`).
const RAINBOW_64: [Rgb; MAX_COLORS_64] = [
    Rgb::new(0xFF, 0x00, 0x00),
    Rgb::new(0xFF, 0x50, 0x00),
    Rgb::new(0xFF, 0xFF, 0x00),
    Rgb::new(0x00, 0xFF, 0x00),
    Rgb::new(0x00, 0x00, 0xFF),
    Rgb::new(0x96, 0x00, 0xFF),
    Rgb::new(0xFF, 0x00, 0xFF),
];

/// `SetupModes()`: `transition` modes have a speed and up to seven colours.
fn effect_64(name: &str, value: u8, transition: bool) -> ModeInfo {
    if value == MODE_64_OFF {
        return ModeInfo::new(name, u32::from(value));
    }

    let mut mode = ModeInfo::new(name, u32::from(value)).with_brightness(
        BRIGHTNESS_64_MIN,
        u32::from(BRIGHTNESS_64_MAX),
        u32::from(BRIGHTNESS_64_MAX),
    );
    // OpenRGB pushes all seven colours even where colors_max is 1
    let colors = if transition { MAX_COLORS_64 } else { 1 };

    if transition {
        mode = mode.with_speed(SPEED_64_LOW, SPEED_64_HIGH, SPEED_64_LOW);
    }

    mode.with_mode_colors(1, colors, &RAINBOW_64[..colors])
}

/// The seven modes of the MS-1562/3/4 in OpenRGB's order.
fn modes_64() -> Vec<ModeInfo> {
    vec![
        effect_64("Off", MODE_64_OFF, false),
        effect_64("Static", MODE_64_STEADY, false),
        effect_64("Breathing", MODE_64_BREATHING, true),
        effect_64("Flashing", MODE_64_PULSE, true),
        effect_64("Double Flashing", MODE_64_DOUBLE_PULSE, true),
        effect_64("Spectrum Cycle", MODE_64_CYCLE, true),
        effect_64("Smooth Spectrum Cycle", MODE_64_SMOOTH_CYCLE, true),
    ]
}

/// `FeaturePacket_64` for a mode: the colour list only goes along when the
/// mode has mode colours.
fn mode_packet_64(mode: &ModeInfo, settings: &ModeSettings) -> [u8; PACKET_SIZE] {
    let colors: &[Rgb] = if mode.has_mode_colors() {
        &settings.colors[..settings.colors.len().min(MAX_COLORS_64)]
    } else {
        &[]
    };
    let mut packet = [0u8; PACKET_SIZE];
    packet[0] = REPORT_ID;
    // packet[1] is the constant 0
    packet[2] = mode.value as u8;
    packet[3] = settings.speed as u8;
    packet[4] = settings.brightness as u8;
    packet[5] = colors.len() as u8;

    for (index, color) in colors.iter().enumerate() {
        packet[6 + index * 3] = color.r;
        packet[7 + index * 3] = color.g;
        packet[8 + index * 3] = color.b;
    }

    packet
}

struct MysticLight64<T: Transport> {
    info: DeviceInfo,
    io: T,
}

impl<T: Transport> Device for MysticLight64<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        check_len(&self.info.name, colors, 1)?;

        self.io
            .send_feature(&steady_packet_64(colors[0]))
            .map_err(|err| Error::io(format!("writing the colour of {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        modes_64()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = modes_64();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("{}: no mode {index}", self.info.name)))?;

        self.io
            .send_feature(&mode_packet_64(mode, settings))
            .map_err(|err| {
                Error::io(
                    format!("writing mode {} of {}", mode.name, self.info.name),
                    err,
                )
            })
    }
}

fn is_mystic_light_64(info: &HidDeviceInfo) -> bool {
    msi_node(info) && PIDS_MYSTIC_LIGHT_64.contains(&info.product_id)
}

fn build_mystic_light_64(id: String, info: &HidDeviceInfo, hid: HidDevice) -> Box<dyn Device> {
    Box::new(MysticLight64 {
        info: DeviceInfo {
            id,
            name: device_name(info, "MSI Mystic Light Keyboard"),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Keyboard,
            location: info.location(),
            driver: DRIVER_64.to_string(),
            zones: vec![ZoneInfo::fixed("MSI Zone", 1)],
        },
        io: hid,
    })
}

struct MysticLight64Driver;

impl Driver for MysticLight64Driver {
    fn name(&self) -> &'static str {
        DRIVER_64
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_nodes(ctx, is_mystic_light_64, build_mystic_light_64)
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.description != DESCRIPTION_64 {
            return None;
        }

        let colors = import_colors_64(controller)?;
        let info = resolve_node(controller, is_mystic_light_64)?;
        Some(DeviceConfig::new(
            info.stable_id(),
            controller.name.clone(),
            colors,
        ))
    }
}

/// Modes with a colour map to that colour; the two spectrum cycles have no
/// colour of their own, "Off" is black.
fn import_colors_64(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    match controller.active_mode_name()? {
        "Off" => Some(vec![Rgb::BLACK]),
        "Spectrum Cycle" | "Smooth Spectrum Cycle" => None,
        _ => mode_color(controller).map(|color| vec![color]),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice};
    use crate::openrgb::OpenRgbMode;

    #[derive(Default)]
    struct Mock {
        sent: Vec<[u8; PACKET_SIZE]>,
    }

    impl Transport for Mock {
        fn send_feature(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()> {
            self.sent.push(*packet);
            Ok(())
        }
    }

    fn node(vendor: u16, product: u16, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: vendor,
            product_id: product,
            interface_number: Some(1),
            serial: String::new(),
            name: String::new(),
            manufacturer: "MSI".to_string(),
            product: "GL66 Keyboard".to_string(),
            physical_path: "usb-0000:00:14.0-3/input1".to_string(),
            usages: usages
                .iter()
                .map(|&(page, usage)| hid::HidUsage { page, usage })
                .collect(),
        }
    }

    fn device_1565() -> Ms1565<Mock> {
        Ms1565 {
            info: DeviceInfo {
                id: "hid:1462:1601:x".to_string(),
                name: "MSI keyboard".to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: DRIVER_1565.to_string(),
                zones: (1..=ZONE_COUNT)
                    .map(|zone| ZoneInfo::fixed(format!("Zone {zone}"), 1))
                    .collect(),
            },
            io: Mock::default(),
        }
    }

    #[test]
    fn select_packet_layout() {
        let packet = select_packet(4);
        assert_eq!(&packet[..4], &[0x02, 0x01, 4, 0]);
        assert!(packet[4..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn steady_packet_layout() {
        let packet = steady_packet(Rgb::new(0x11, 0x22, 0x33));

        assert_eq!(
            &packet[..10],
            &[0x02, 0x02, 0x01, 0xB0, 0x04, 0, 0, 0x0F, 0x01, 0]
        );
        // key frame 0 at time 0, key frame 1 at time 100
        assert_eq!(&packet[10..14], &[0, 0x11, 0x22, 0x33]);
        assert_eq!(&packet[14..18], &[100, 0x11, 0x22, 0x33]);
        // the other eight key frames and the padding stay zero
        assert!(packet[18..].iter().all(|&byte| byte == 0));
        assert_eq!(packet.len(), 64);
    }

    #[test]
    fn equal_colours_use_the_device_zone() {
        let color = Rgb::new(1, 2, 3);
        let frames = frames_1565(&[color; 4]);

        assert_eq!(frames.len(), 2);
        assert_eq!(frames[0], select_packet(15));
        assert_eq!(frames[1], steady_packet(color));
    }

    #[test]
    fn different_colours_use_one_write_per_zone() {
        let colors = [
            Rgb::new(1, 0, 0),
            Rgb::new(0, 1, 0),
            Rgb::new(0, 0, 1),
            Rgb::new(1, 1, 1),
        ];
        let frames = frames_1565(&colors);

        assert_eq!(frames.len(), 8);
        for (index, zone) in [1u8, 2, 4, 8].into_iter().enumerate() {
            assert_eq!(frames[index * 2], select_packet(zone));
            assert_eq!(frames[index * 2 + 1], steady_packet(colors[index]));
        }
    }

    #[test]
    fn ms1565_device_writes_and_checks_length() {
        let mut device = device_1565();

        assert!(device.set_colors(&[Rgb::WHITE]).is_err());
        assert!(device.io.sent.is_empty());

        device.set_colors(&[Rgb::new(9, 8, 7); 4]).unwrap();
        assert_eq!(device.io.sent.len(), 2);
        assert_eq!(device.io.sent[0][2], 15);
    }

    #[test]
    fn mystic_light_64_packet_layout() {
        let packet = steady_packet_64(Rgb::new(0xAA, 0xBB, 0xCC));

        assert_eq!(&packet[..9], &[0x02, 0, 1, 0, 10, 1, 0xAA, 0xBB, 0xCC]);
        assert!(packet[9..].iter().all(|&byte| byte == 0));
        assert_eq!(packet.len(), 64);
    }

    #[test]
    fn mystic_light_64_device_writes_one_packet() {
        let mut device = MysticLight64 {
            info: DeviceInfo {
                id: "hid:1462:1562:x".to_string(),
                name: "MSI".to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: DRIVER_64.to_string(),
                zones: vec![ZoneInfo::fixed("MSI Zone", 1)],
            },
            io: Mock::default(),
        };

        assert!(device.set_colors(&[]).is_err());
        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();
        assert_eq!(device.io.sent, vec![steady_packet_64(Rgb::new(1, 2, 3))]);
    }

    #[test]
    fn detector_matches_openrgb_registrations() {
        let page = (0x00FF, 0x01);

        assert!(is_1565(&node(0x1462, 0x1601, &[page])));
        assert!(!is_1565(&node(0x1462, 0x1601, &[(0x00FF, 0x02)])));
        assert!(!is_1565(&node(0x1462, 0x1562, &[page])));
        assert!(!is_1565(&node(0x1463, 0x1601, &[page])));

        for product in [0x1562, 0x1563, 0x1564] {
            assert!(is_mystic_light_64(&node(0x1462, product, &[page])));
        }
        assert!(!is_mystic_light_64(&node(0x1462, 0x1565, &[page])));
        assert!(!is_mystic_light_64(&node(
            0x1462,
            0x1562,
            &[(0xFF00, 0x01)]
        )));
        // any interface matches (REGISTER_HID_DETECTOR_PU)
        let mut other_interface = node(0x1462, 0x1563, &[page]);
        other_interface.interface_number = Some(3);
        assert!(is_mystic_light_64(&other_interface));
    }

    #[test]
    fn device_name_follows_openrgb() {
        let info = node(0x1462, 0x1601, &[]);
        assert_eq!(device_name(&info, "x"), "MSI GL66 Keyboard");

        let mut bare = info;
        bare.manufacturer.clear();
        bare.product.clear();
        assert_eq!(device_name(&bare, "fallback"), "fallback");
    }

    #[test]
    fn unique_ids_get_a_suffix() {
        let mut taken = Vec::new();
        for expected in ["hid:a", "hid:a#2", "hid:a#3"] {
            let id = unique_id(&taken, "hid:a".to_string());
            assert_eq!(id, expected);
            taken.push(id);
        }
    }

    fn controller(mode: &str, colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            vendor: VENDOR.to_string(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: mode.to_string(),
                colors,
            }],
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn import_of_the_1565_modes() {
        let red = Rgb::new(255, 0, 0);

        assert_eq!(
            import_colors_1565(&controller("Static", vec![red])),
            Some(vec![red; 4])
        );
        assert_eq!(
            import_colors_1565(&controller("Off", vec![])),
            Some(vec![Rgb::BLACK; 4])
        );
        assert_eq!(
            import_colors_1565(&controller("Static zone 2", vec![red])),
            None
        );
        assert_eq!(import_colors_1565(&controller("Wave", vec![red])), None);
    }

    #[test]
    fn import_of_the_mystic_light_64_modes() {
        let blue = Rgb::new(0, 0, 255);

        assert_eq!(
            import_colors_64(&controller("Static", vec![blue])),
            Some(vec![blue])
        );
        assert_eq!(
            import_colors_64(&controller("Breathing", vec![blue, Rgb::WHITE])),
            Some(vec![blue])
        );
        assert_eq!(
            import_colors_64(&controller("Off", vec![])),
            Some(vec![Rgb::BLACK])
        );
        assert_eq!(
            import_colors_64(&controller("Spectrum Cycle", vec![blue])),
            None
        );
    }

    #[test]
    fn foreign_controllers_are_not_imported() {
        let mut other = controller("Static", vec![Rgb::WHITE]);
        other.description = "Something else".to_string();

        assert!(Ms1565Driver.import_openrgb(&other).is_none());
        assert!(MysticLight64Driver.import_openrgb(&other).is_none());
    }

    fn device_64() -> MysticLight64<Mock> {
        MysticLight64 {
            info: DeviceInfo {
                id: "hid:1462:1562:x".to_string(),
                name: "MSI".to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: DRIVER_64.to_string(),
                zones: vec![ZoneInfo::fixed("MSI Zone", 1)],
            },
            io: Mock::default(),
        }
    }

    fn settings_of(mode: &ModeInfo, choice: ModeChoice) -> ModeSettings {
        mode.settings(&ModeChoice {
            name: mode.name.clone(),
            ..choice
        })
    }

    #[test]
    fn mode_lists_are_consistent() {
        assert_eq!(check_modes(&modes_1565()), Vec::<String>::new());
        assert_eq!(check_modes(&modes_64()), Vec::<String>::new());
        assert_eq!(device_1565().modes().len(), 25);
        assert_eq!(device_64().modes().len(), 7);
        assert!(device_1565().zone_modes(0).is_empty());
    }

    #[test]
    fn mode_1565_names_order_and_values() {
        let modes = modes_1565();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert_eq!(
            &names[..7],
            &[
                "Off",
                "Off zone 1",
                "Off zone 2",
                "Off zone 3",
                "Off zone 4",
                "Static",
                "Static zone 1"
            ]
        );
        assert_eq!(names[24], "Wave zone 4");

        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values[0], 0);
        assert_eq!(values[5], 1);
        assert_eq!(values[10], 2);
        assert_eq!(values[15], 3);
        assert_eq!(values[24], 4);

        // Off: nothing to set
        assert_eq!(modes[0].flags, ModeFlags::NONE);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::None);
        // Static: one colour and brightness
        let steady = &modes[5];
        assert!(steady.has_brightness() && !steady.has_speed());
        assert_eq!((steady.colors_min, steady.colors_max), (1, 1));
        assert_eq!(steady.defaults.brightness, 100);
        // Breathing: nine colours, speed 0 to 100, initial 50
        let breathing = &modes[10];
        assert_eq!((breathing.colors_min, breathing.colors_max), (1, 9));
        assert_eq!(breathing.defaults.colors.len(), 9);
        assert_eq!(
            (
                breathing.speed_min,
                breathing.speed_max,
                breathing.defaults.speed
            ),
            (0, 100, 50)
        );
        // only Wave has a direction
        assert!(modes[20].has(ModeFlags::DIRECTION_LR));
        assert!(
            modes
                .iter()
                .filter(|mode| mode.has(ModeFlags::DIRECTION_LR))
                .count()
                == 5
        );
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn mode_zone_bytes() {
        assert_eq!(mode_zone_byte(0), 15);
        assert_eq!(mode_zone_byte(1), 1);
        assert_eq!(mode_zone_byte(4), 8);
        assert_eq!(mode_zone_byte(20), 15);
        assert_eq!(mode_zone_byte(23), 4);
    }

    #[test]
    fn wave_zone_mode_packets() {
        let mut device = device_1565();
        let modes = device.modes();
        // "Wave zone 3"
        let index = find_mode_index(&modes, "Wave zone 3");
        let settings = settings_of(
            &modes[index],
            ModeChoice {
                speed: Some(100),
                brightness: Some(50),
                direction: Some(Direction::Right),
                colors: Some(vec![Rgb::new(255, 0, 0), Rgb::new(0, 255, 0)]),
                ..ModeChoice::default()
            },
        );

        device.set_mode(index, &settings, &[Rgb::WHITE; 4]).unwrap();

        assert_eq!(device.io.sent.len(), 2);
        assert_eq!(device.io.sent[0], select_packet(4));
        let packet = &device.io.sent[1];
        // mode 4, 3.00 s = 300 = 0x012C, wave direction left to right
        assert_eq!(
            &packet[..10],
            &[0x02, 0x02, 0x04, 0x2C, 0x01, 0, 0, 0x0F, 0x01, 1]
        );
        // two colours at half brightness, then the first again at 100
        assert_eq!(&packet[10..14], &[0, 127, 0, 0]);
        assert_eq!(&packet[14..18], &[50, 0, 127, 0]);
        assert_eq!(&packet[18..22], &[100, 127, 0, 0]);
        assert!(packet[22..].iter().all(|&byte| byte == 0));
    }

    fn find_mode_index(modes: &[ModeInfo], name: &str) -> usize {
        crate::mode::find_mode(modes, name).unwrap()
    }

    #[test]
    fn steady_mode_matches_the_direct_packet_with_openrgb_speed() {
        let mut device = device_1565();
        let modes = device.modes();
        let index = find_mode_index(&modes, "Static");
        let settings = settings_of(
            &modes[index],
            ModeChoice {
                colors: Some(vec![Rgb::new(10, 20, 30)]),
                ..ModeChoice::default()
            },
        );

        device.set_mode(index, &settings, &[]).unwrap();

        // the whole device, speed 0 = 12.00 s like `steady_packet`
        assert_eq!(device.io.sent[0], select_packet(15));
        assert_eq!(device.io.sent[1], steady_packet(Rgb::new(10, 20, 30)));
    }

    #[test]
    fn breathing_speed_and_default_brightness() {
        let mut device = device_1565();
        let modes = device.modes();
        let index = find_mode_index(&modes, "Breathing zone 1");
        let settings = settings_of(
            &modes[index],
            ModeChoice {
                colors: Some(vec![Rgb::new(100, 100, 100)]),
                ..ModeChoice::default()
            },
        );

        device.set_mode(index, &settings, &[]).unwrap();

        assert_eq!(device.io.sent[0], select_packet(1));
        // speed 50: 1200 - 450 = 750 = 0x02EE; brightness 100 keeps colours
        let packet = &device.io.sent[1];
        assert_eq!(&packet[2..5], &[2, 0xEE, 0x02]);
        assert_eq!(&packet[10..18], &[0, 100, 100, 100, 100, 100, 100, 100]);
    }

    #[test]
    fn off_mode_sends_black_key_frames() {
        let mut device = device_1565();
        let modes = device.modes();
        let index = find_mode_index(&modes, "Off zone 4");
        let settings = modes[index].settings(&ModeChoice::new("Off zone 4"));

        device.set_mode(index, &settings, &[]).unwrap();

        assert_eq!(device.io.sent[0], select_packet(8));
        assert_eq!(
            device.io.sent[1],
            effect_packet(0, 1200, 0, &[(0, Rgb::BLACK), (100, Rgb::BLACK)])
        );
    }

    #[test]
    fn ms1565_set_mode_rejects_an_unknown_index() {
        let mut device = device_1565();
        let settings = ModeSettings::default();

        assert!(device.set_mode(25, &settings, &[]).is_err());
        assert!(device.io.sent.is_empty());
    }

    #[test]
    fn mystic_light_64_modes() {
        let modes = modes_64();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert_eq!(
            names,
            [
                "Off",
                "Static",
                "Breathing",
                "Flashing",
                "Double Flashing",
                "Spectrum Cycle",
                "Smooth Spectrum Cycle"
            ]
        );
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0, 1, 2, 3, 4, 5, 6]
        );
        assert_eq!(modes[0].flags, ModeFlags::NONE);
        // Static: brightness 1 to 10, one colour, no speed
        assert_eq!((modes[1].brightness_min, modes[1].brightness_max), (1, 10));
        assert!(!modes[1].has_speed());
        assert_eq!((modes[1].colors_min, modes[1].colors_max), (1, 1));
        // transitions: speed 0 to 2, up to seven colours, rainbow start
        assert_eq!((modes[2].speed_min, modes[2].speed_max), (0, 2));
        assert_eq!(modes[2].defaults.colors, RAINBOW_64.to_vec());
        assert_eq!(modes[2].defaults.colors[1], Rgb::new(0xFF, 0x50, 0));
        assert_eq!(modes[2].defaults.colors[5], Rgb::new(0x96, 0, 0xFF));
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn mystic_light_64_transition_packet() {
        let mut device = device_64();
        let modes = device.modes();
        let index = find_mode_index(&modes, "Double Flashing");
        let settings = settings_of(
            &modes[index],
            ModeChoice {
                speed: Some(2),
                brightness: Some(5),
                colors: Some(vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]),
                ..ModeChoice::default()
            },
        );

        device.set_mode(index, &settings, &[Rgb::WHITE]).unwrap();

        let packet = &device.io.sent[0];
        assert_eq!(&packet[..12], &[2, 0, 4, 2, 5, 2, 1, 2, 3, 4, 5, 6]);
        assert!(packet[12..].iter().all(|&byte| byte == 0));
        assert_eq!(device.io.sent.len(), 1);
    }

    #[test]
    fn mystic_light_64_static_and_off_packets() {
        let mut device = device_64();
        let modes = device.modes();

        let steady = find_mode_index(&modes, "Static");
        let settings = settings_of(
            &modes[steady],
            ModeChoice {
                colors: Some(vec![Rgb::new(9, 8, 7)]),
                ..ModeChoice::default()
            },
        );
        device.set_mode(steady, &settings, &[]).unwrap();
        // the same bytes as the colour path
        assert_eq!(device.io.sent[0], steady_packet_64(Rgb::new(9, 8, 7)));

        let off = find_mode_index(&modes, "Off");
        let settings = modes[off].settings(&ModeChoice::new("Off"));
        device.set_mode(off, &settings, &[]).unwrap();
        assert!(device.io.sent[1].iter().skip(3).all(|&byte| byte == 0));
        assert_eq!(device.io.sent[1][2], 0);

        assert!(device.set_mode(7, &settings, &[]).is_err());
    }

    #[test]
    fn mystic_light_64_defaults_follow_the_contract() {
        let modes = modes_64();
        // OpenRGB's initial seven colours are cut to colors_max for Static
        let settings = modes[1].settings(&ModeChoice::new("Static"));
        assert_eq!(settings.colors, vec![Rgb::new(0xFF, 0, 0)]);
        assert_eq!(settings.brightness, 10);
        assert_eq!(settings.color_mode, ColorMode::ModeSpecific);
    }

    #[test]
    fn ms1565_set_colors_after_mode_ends_the_effect() {
        let uniform = [Rgb::new(1, 2, 3); ZONE_COUNT];
        let mixed = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
        ];

        for colors in [uniform, mixed] {
            let mut fresh = device_1565();
            fresh.set_colors(&colors).unwrap();

            // Every zone ends up in the steady mode, whichever zone group
            // the effect ran on
            let steady: Vec<u8> = fresh
                .io
                .sent
                .iter()
                .filter(|packet| packet[1] == 0x02)
                .map(|packet| packet[2])
                .collect();
            assert!(!steady.is_empty());
            assert!(steady.iter().all(|&mode| mode == MODE_1565_STEADY));

            for (index, mode) in modes_1565().iter().enumerate() {
                let mut device = device_1565();

                device.set_mode(index, &mode.defaults, &colors).unwrap();
                device.io.sent.clear();
                device.set_colors(&colors).unwrap();

                assert_eq!(device.io.sent, fresh.io.sent, "after {}", mode.name);
            }
        }
    }

    #[test]
    fn mystic_light_64_set_colors_after_mode_ends_the_effect() {
        let colors = [Rgb::new(1, 2, 3)];
        let mut fresh = device_64();

        fresh.set_colors(&colors).unwrap();
        assert_eq!(fresh.io.sent, [steady_packet_64(colors[0])]);

        for (index, mode) in modes_64().iter().enumerate() {
            let mut device = device_64();

            device.set_mode(index, &mode.defaults, &colors).unwrap();
            device.io.sent.clear();
            device.set_colors(&colors).unwrap();

            assert_eq!(device.io.sent, fresh.io.sent, "after {}", mode.name);
        }
    }

    #[test]
    fn driver_names() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();
        assert_eq!(names, ["msi_keyboard_1565", "msi_keyboard_mystic_light_64"]);
    }
}
