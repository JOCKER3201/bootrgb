// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Winbond gaming keyboards (USB 0416:B23C): the Pulsar PCMK barebones, the
//! KT108/KT87 boards sold under many names, and the Hator Rockfall and
//! Skyfall.
//!
//! Ported from OpenRGB 1.1 `Controllers/WinbondGamingKeyboardController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `WinbondGamingKeyboardController` and its RGB controller. The one
//! `REGISTER_HID_DETECTOR_PU` entry is covered: vendor 0x0416, product
//! 0xB23C, usage page 0xFF1B, usage 0x91 (any interface).
//!
//! Identification: the product string decides vendor and size. "PCMK" is a
//! Pulsar (with "TKL": tenkeyless with a logo light; with "60": 60 %);
//! "Rockfall" or "Skyfall" is a Hator (ANSI by default, "TKL" for
//! tenkeyless); everything else is a full-size "Winbond" board. Detection
//! sends one request that only reads: `01 0D 00 ...` (64 bytes), which the
//! keyboard answers with a version string such as
//! `2NUC,01,KB,FL,K221UKCVRGB,V1.05.03`. The two letters before `CVRGB`
//! announce the layout (`UK` ISO, `JP` JIS, anything else ANSI); without
//! an answer the default (ISO, or ANSI for Hator) stays. The request is the
//! same in a dry run because it does not change the keyboard.
//!
//! Zones: "Keyboard" with one LED per key (names and order as in OpenRGB,
//! see [`layout`]) and, on the Pulsar TKL, "Logo Light" with one LED
//! (three physical LEDs that only take one colour).
//!
//! Colours (`set_colors`) use the keyboard's "Custom" mode (effect 10, the
//! per-key mode):
//! 1. once per device object: the mode packet `01 07 00 00 00 0E 0A
//!    <brightness> 02 <blue/black default colours> 00 01` (and the logo
//!    variant `01 08 ... 0D 00 <brightness> 00 ...` on the logo keyboard);
//! 2. every time: eight packets `01 09 00 00 <n> <len> <RGB ...>` with 18
//!    triplets each (12 in the last one); the channel values are scaled
//!    from 0-255 to 0-193 (0xC1) as the keyboard expects; then, on the
//!    logo keyboard, a static logo packet with the logo colour.
//!
//! Lighting modes: OpenRGB's ten (Custom, Static, Neon, Breathing, Wave,
//! Snake and the keypress effects Aurora, Ripple and Reactive), all flagged
//! "automatic save" because the firmware stores the mode itself. `set_mode`
//! sends what `SetMode` does: the key mode packet `01 07 00 00 00 0E
//! <effect> <brightness> <speed> <colour 1> <colour 2> <direction> <random>`
//! and, on the logo keyboard, the logo packet `01 08 ...` with the nearest
//! logo effect (Neon becomes logo neon, Snake becomes Wave, the keypress
//! effects and Custom become static). Custom then sends the eight colour
//! packets (`SetLEDsData`) with the chosen brightness for the logo. The
//! brightness range is 0-4; Custom and Static send OpenRGB's fixed speed 2.
//! The logo's own mode is not selectable separately, as in OpenRGB.
//!
//! Differences from OpenRGB:
//! - The mode packet carries the maximum brightness 4 (OpenRGB's default
//!   is 1) so the configured colour is shown as configured. The
//!   configuration has no brightness setting.
//! - The packets are limited to what the protocol defines: LED slots that
//!   fall outside a 64-byte packet are ignored.
//!
//! Persistence: the firmware stores the last mode and colours itself (it is
//! why OpenRGB flags these modes "automatic save"); there is no separate
//! save command and none is sent. Colours written here therefore also
//! survive a power cycle of the keyboard.

pub mod layout;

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

use layout::{Layout, Led, Size, LOGO_MESSAGE};

const WINBOND_VID: u16 = 0x0416;
const WINBOND_GAMING_KEYBOARD_PID: u16 = 0xB23C;
const USAGE_PAGE: u16 = 0xFF1B;
const USAGE: u16 = 0x91;

/// Length of every report, report id included.
const REPORT_LEN: usize = 64;
const REPORT_ID: u8 = 1;
const VERSION_RETRIES: usize = 10;
const VERSION_TIMEOUT: Duration = Duration::from_millis(150);

const CMD_KEY_MODE: u8 = 7;
const CMD_LOGO_MODE: u8 = 8;
const CMD_COLORS: u8 = 9;
const CMD_VERSION: u8 = 0x0D;

const EFFECT_STATIC: u8 = 0;
const EFFECT_BREATHE: u8 = 1;
const EFFECT_WAVE: u8 = 2;
const EFFECT_NEON: u8 = 3;
/// Logo-only neon.
const EFFECT_LOGO_NEON: u8 = 4;
const EFFECT_SNAKE: u8 = 5;
const EFFECT_REACTIVE: u8 = 6;
const EFFECT_AURORA: u8 = 7;
const EFFECT_RIPPLE: u8 = 8;
const EFFECT_CUSTOM: u8 = 10;
/// Highest brightness the keyboard knows (0-4).
const BRIGHTNESS: u8 = 4;
/// Custom mode speed (OpenRGB's default of 2).
const CUSTOM_SPEED: u8 = 2;
/// Speed byte of the logo's static packet.
const LOGO_STATIC_SPEED: u8 = 3;
/// Colour channel maximum the keyboard accepts.
const CHANNEL_MAX: u32 = 0xC1;

/// Detector name OpenRGB falls back to when the product string is empty.
const FALLBACK_NAME: &str = "Winbond Gaming Keyboard";

const DRIVER_NAME: &str = "winbond_gaming_keyboard";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(WinbondDriver)]
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(WINBOND_VID, WINBOND_GAMING_KEYBOARD_PID) && node.has_usage(USAGE_PAGE, USAGE)
}

/// Transport abstraction so the packets can be tested.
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

/// What the product string says about the keyboard.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Profile {
    name: String,
    vendor: &'static str,
    size: Size,
    has_logo: bool,
    default_layout: Layout,
}

impl Profile {
    fn from_product(product: &str) -> Profile {
        let name = if product.is_empty() {
            FALLBACK_NAME.to_string()
        } else {
            product.to_string()
        };

        let mut profile = Profile {
            vendor: "Winbond",
            size: Size::Full,
            has_logo: false,
            // ISO by default so most keys can be configured
            default_layout: Layout::Iso,
            name,
        };

        if profile.name.contains("PCMK") {
            profile.vendor = "Pulsar";

            if profile.name.contains("TKL") {
                profile.size = Size::Tkl;
                profile.has_logo = true;
            } else if profile.name.contains("60") {
                profile.size = Size::Sixty;
            }
        } else if profile.name.contains("Rockfall") || profile.name.contains("Skyfall") {
            profile.vendor = "Hator";
            profile.default_layout = Layout::Ansi;

            if profile.name.contains("TKL") {
                profile.size = Size::Tkl;
            }
        }

        profile
    }

    fn is_hator(&self) -> bool {
        self.vendor == "Hator"
    }
}

/// What the version reply tells.
#[derive(Clone, Debug, PartialEq, Eq)]
struct VersionInfo {
    version: String,
    layout: Option<Layout>,
}

/// `ParseVersionString`: the text from the last `V`, and the layout from
/// the two characters before `CVRGB`.
fn parse_version_string(text: &[u8]) -> VersionInfo {
    let version = text
        .iter()
        .rposition(|&byte| byte == b'V')
        .map(|start| String::from_utf8_lossy(&text[start..]).into_owned())
        .unwrap_or_else(|| "???".to_string());

    let layout = text
        .windows(5)
        .position(|window| window == b"CVRGB")
        .filter(|&start| start > 2)
        .map(|start| match &text[start - 2..start] {
            b"UK" => Layout::Iso,
            b"JP" => Layout::Jis,
            _ => Layout::Ansi,
        });

    VersionInfo { version, layout }
}

/// Reads the version out of one input report, or `None` when the report is
/// not the answer (or the string is empty).
fn parse_version_reply(reply: &[u8; REPORT_LEN + 1]) -> Option<VersionInfo> {
    if reply[0] != REPORT_ID || reply[1] != CMD_VERSION || reply[4] != 0 {
        return None;
    }

    // Skip leading blanks, NULs and non-printable (or non-ASCII) bytes
    let mut start = 2;

    for _ in 0..REPORT_LEN - 2 {
        if (reply[start] as i8) > b' ' as i8 {
            break;
        }

        start += 1;
    }

    let text = &reply[start..];
    let end = text
        .iter()
        .position(|&byte| byte == 0)
        .unwrap_or(text.len());

    if end == 0 {
        None
    } else {
        Some(parse_version_string(&text[..end]))
    }
}

/// The version request; up to ten reads of 150 ms for the answer.
fn query_version<T: Transport>(io: &mut T) -> Option<VersionInfo> {
    let mut request = [0u8; REPORT_LEN];
    request[0] = REPORT_ID;
    request[1] = CMD_VERSION;
    io.write_report(&request).ok()?;

    for _ in 0..VERSION_RETRIES {
        let mut reply = [0u8; REPORT_LEN + 1];

        if io
            .read_report(&mut reply[..REPORT_LEN], VERSION_TIMEOUT)
            .is_err()
        {
            continue;
        }

        if let Some(info) = parse_version_reply(&reply) {
            return Some(info);
        }
    }

    None
}

/// OpenRGB `setModeImpl`.
fn mode_packet(
    logo: bool,
    effect: u8,
    colors: [[u8; 3]; 2],
    full_color: bool,
    direction: u8,
    speed: u8,
    brightness: u8,
) -> [u8; REPORT_LEN] {
    let mut packet = [0u8; REPORT_LEN];
    packet[0] = REPORT_ID;
    packet[1] = if logo { CMD_LOGO_MODE } else { CMD_KEY_MODE };
    packet[5] = if logo { 0x0D } else { 0x0E };
    packet[6] = effect;
    packet[7] = brightness;
    packet[8] = speed;
    packet[9..12].copy_from_slice(&colors[0]);
    packet[12..15].copy_from_slice(&colors[1]);
    packet[15] = direction;
    packet[16] = full_color as u8;
    packet
}

/// The packets that select the Custom (per-key) mode: the key packet and,
/// with a logo light, the logo packet that goes with it.
fn custom_mode_packets(has_logo: bool) -> Vec<[u8; REPORT_LEN]> {
    // The Custom mode has no colours of its own: OpenRGB's defaults
    let colors = [[0, 0, 255], [0, 0, 0]];
    let mut packets = vec![mode_packet(
        false,
        EFFECT_CUSTOM,
        colors,
        true,
        0,
        CUSTOM_SPEED,
        BRIGHTNESS,
    )];

    if has_logo {
        // Effects above Snake have no logo equivalent: static, no speed
        packets.push(mode_packet(
            true,
            EFFECT_STATIC,
            colors,
            true,
            0,
            0,
            BRIGHTNESS,
        ));
    }

    packets
}

/// Scales a channel from 0-255 to 0-193.
fn scale(channel: u8) -> u8 {
    (u32::from(channel) * CHANNEL_MAX / 0xFF) as u8
}

/// The eight colour packets and the logo colour for `colors` (one colour
/// per LED, in `leds` order).
fn colour_packets(leds: &[Led], colors: &[Rgb]) -> ([[u8; REPORT_LEN]; 8], Rgb) {
    let mut packets = [[0u8; REPORT_LEN]; 8];

    for (index, packet) in packets.iter_mut().enumerate() {
        packet[0] = REPORT_ID;
        packet[1] = CMD_COLORS;
        packet[4] = index as u8;
        // 18 triplets, 6 in the last message
        packet[5] = if index == 7 { 0x12 } else { 0x36 };
    }

    // Grey unless a logo LED overrides it
    let mut logo = Rgb::new(128, 128, 128);

    for (led, color) in leds.iter().zip(colors) {
        let Some((message, index)) = led.slot() else {
            continue;
        };

        if message == LOGO_MESSAGE {
            logo = *color;
            continue;
        }

        let offset = usize::from(index) * 3 + 6;

        if let Some(bytes) = packets[usize::from(message & 7)].get_mut(offset..offset + 3) {
            bytes.copy_from_slice(&[scale(color.r), scale(color.g), scale(color.b)]);
        }
    }

    (packets, logo)
}

/// OpenRGB's `WINBOND_GK_MODE_*` modes in the order `RGBController` lists
/// them. All of them are saved by the firmware itself.
fn winbond_modes() -> Vec<ModeInfo> {
    let red_black = [Rgb::new(255, 0, 0), Rgb::BLACK];
    let brightness = |mode: ModeInfo| mode.with_brightness(0, 4, 1);
    let effect = |name: &str, value: u8| {
        brightness(
            ModeInfo::new(name, u32::from(value))
                .with_speed(0, 4, 2)
                .with_mode_colors(0, 2, &red_black)
                .with_random_colors()
                .with_color_mode(ColorMode::Random),
        )
        .with_flags(ModeFlags::AUTOMATIC_SAVE)
    };

    // Custom and Static have no speed control, but their packet carries
    // OpenRGB's initial speed 2
    let mut custom = brightness(ModeInfo::new("Custom", u32::from(EFFECT_CUSTOM)))
        .with_per_led_colors()
        .with_flags(ModeFlags::AUTOMATIC_SAVE);
    let mut fixed = brightness(
        ModeInfo::new("Static", u32::from(EFFECT_STATIC)).with_mode_colors(1, 1, &[Rgb::WHITE]),
    )
    .with_flags(ModeFlags::AUTOMATIC_SAVE);

    for mode in [&mut custom, &mut fixed] {
        mode.speed_min = 0;
        mode.speed_max = 4;
        mode.defaults.speed = 2;
    }

    vec![
        custom,
        fixed,
        effect("Neon", EFFECT_NEON),
        effect("Breathing", EFFECT_BREATHE),
        effect("Wave", EFFECT_WAVE).with_directions(
            ModeFlags::DIRECTION_LR | ModeFlags::DIRECTION_UD | ModeFlags::DIRECTION_HV,
            Direction::Right,
        ),
        effect("Snake", EFFECT_SNAKE).with_directions(ModeFlags::DIRECTION_UD, Direction::Down),
        // The following modes only show an effect while a key is pressed
        effect("Aurora (on keypress)", EFFECT_AURORA)
            .with_directions(ModeFlags::DIRECTION_HV, Direction::Horizontal),
        effect("Ripple (on keypress)", EFFECT_RIPPLE),
        effect("Reactive (on keypress)", EFFECT_REACTIVE),
    ]
}

/// OpenRGB `getDirection`: the keyboard's direction byte (0 right, 1 left,
/// 2 up, 3 down, 4 to outside, 5 to inside, 6 clockwise, 7 counter-
/// clockwise) for a mode direction.
fn direction_byte(direction: Direction, effect: u8) -> u8 {
    match effect {
        EFFECT_WAVE => match direction {
            Direction::Left => 1,
            Direction::Right => 0,
            Direction::Up => 2,
            Direction::Down => 3,
            Direction::Horizontal => 4,
            Direction::Vertical => 5,
            _ => 0,
        },
        EFFECT_SNAKE => {
            if direction == Direction::Down {
                6
            } else {
                7
            }
        }
        EFFECT_AURORA => {
            if direction == Direction::Horizontal {
                4
            } else {
                5
            }
        }
        _ => 0,
    }
}

/// The packets of OpenRGB's `SetMode`: the key mode and, with a logo light,
/// the logo mode that matches it.
fn effect_packets(has_logo: bool, effect: u8, settings: &ModeSettings) -> Vec<[u8; REPORT_LEN]> {
    // Blue and black unless the mode brings colours
    let mut colors = [[0, 0, 255], [0, 0, 0]];

    for (slot, color) in colors.iter_mut().zip(&settings.colors) {
        *slot = [color.r, color.g, color.b];
    }

    let direction = direction_byte(settings.direction, effect);
    let full_color = settings.color_mode == ColorMode::Random || effect == EFFECT_CUSTOM;
    let speed = settings.speed as u8;
    let brightness = settings.brightness as u8;
    let mut packets = vec![mode_packet(
        false, effect, colors, full_color, direction, speed, brightness,
    )];

    if has_logo {
        // The logo knows static, neon, breathing and wave; pick the one
        // that fits the key effect
        let mut logo_effect = effect;
        let mut logo_direction = direction;
        let mut logo_speed = speed;

        if effect == EFFECT_NEON {
            logo_effect = EFFECT_LOGO_NEON;
        } else if effect == EFFECT_SNAKE {
            logo_effect = EFFECT_WAVE;
            logo_direction = u8::from(direction == 6);
        } else if effect > EFFECT_SNAKE {
            // Keypress effects and Custom: no equivalent, use static
            logo_effect = EFFECT_STATIC;
            logo_direction = 0;
            logo_speed = 0;
        }

        packets.push(mode_packet(
            true,
            logo_effect,
            colors,
            full_color,
            logo_direction,
            logo_speed,
            brightness,
        ));
    }

    packets
}

struct Winbond<T: Transport> {
    info: DeviceInfo,
    io: T,
    leds: Vec<Led>,
    has_logo: bool,
    mode_sent: bool,
}

impl<T: Transport> Winbond<T> {
    fn new(info: DeviceInfo, io: T, leds: Vec<Led>, has_logo: bool) -> Winbond<T> {
        Winbond {
            info,
            io,
            leds,
            has_logo,
            mode_sent: false,
        }
    }

    fn write(&mut self, packet: &[u8]) -> Result<(), Error> {
        self.io
            .write_report(packet)
            .map(|_| ())
            .map_err(|err| Error::io("writing to the Winbond keyboard", err))
    }

    /// `SetLEDsData`: the eight colour packets and, with a logo light, the
    /// static logo packet with the logo colour at `brightness`.
    fn write_colours(&mut self, colors: &[Rgb], brightness: u8) -> Result<(), Error> {
        let (packets, logo) = colour_packets(&self.leds, colors);

        for packet in &packets {
            self.write(packet)?;
        }

        if self.has_logo {
            let colors = [[logo.r, logo.g, logo.b], [0, 0, 0]];
            let packet = mode_packet(
                true,
                EFFECT_STATIC,
                colors,
                false,
                0,
                LOGO_STATIC_SPEED,
                brightness,
            );
            self.write(&packet)?;
        }

        Ok(())
    }
}

impl<T: Transport> Device for Winbond<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.leds.len() {
            return Err(Error::config(format!(
                "{}: expected {} colours, got {}",
                self.info.name,
                self.leds.len(),
                colors.len()
            )));
        }

        if !self.mode_sent {
            for packet in custom_mode_packets(self.has_logo) {
                self.write(&packet)?;
            }

            self.mode_sent = true;
        }

        self.write_colours(colors, BRIGHTNESS)?;

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        winbond_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = winbond_modes()
            .get(index)
            .cloned()
            .ok_or_else(|| Error::unsupported("no such lighting mode"))?;

        if colors.len() != self.leds.len() {
            return Err(Error::config(format!(
                "{}: expected {} colours, got {}",
                self.info.name,
                self.leds.len(),
                colors.len()
            )));
        }

        // `set_colors` has to send the Custom mode packet again, even when a
        // write below fails half way through
        self.mode_sent = false;

        // `DeviceUpdateMode`
        for packet in effect_packets(self.has_logo, mode.value as u8, settings) {
            self.write(&packet)?;
        }

        // `DeviceUpdateLEDs`, for the per-key Custom mode
        if mode.value == u32::from(EFFECT_CUSTOM) {
            self.write_colours(colors, settings.brightness as u8)?;
        }

        Ok(())
    }
}

/// The key LEDs and, with a logo light, the logo LED.
fn leds_for(profile: &Profile, layout: Layout) -> Vec<Led> {
    let mut leds = layout::build(layout, profile.size, profile.is_hator());

    if profile.has_logo {
        leds.push(Led {
            name: "Logo LEDs",
            value: layout::kv(u32::from(LOGO_MESSAGE), 0),
        });
    }

    leds
}

fn build_info(
    node: &HidDeviceInfo,
    profile: &Profile,
    version: &str,
    key_leds: usize,
) -> DeviceInfo {
    let mut zones = vec![ZoneInfo::fixed("Keyboard", key_leds)];

    if profile.has_logo {
        zones.push(ZoneInfo::fixed("Logo Light", 1));
    }

    DeviceInfo {
        id: node.stable_id(),
        name: profile.name.clone(),
        vendor: profile.vendor.to_string(),
        kind: DeviceKind::Keyboard,
        location: format!("{}, firmware {version}", node.location()),
        driver: DRIVER_NAME.to_string(),
        zones,
    }
}

struct WinbondDriver;

impl Driver for WinbondDriver {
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
        let mut found = HashSet::new();

        for node in nodes {
            if found.contains(&node.stable_id()) {
                continue;
            }

            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let mut io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            let profile = Profile::from_product(&node.product);
            let answer = query_version(&mut io);
            let version = answer
                .as_ref()
                .map_or_else(|| "???".to_string(), |info| info.version.clone());
            let layout = answer
                .and_then(|info| info.layout)
                .unwrap_or(profile.default_layout);

            let leds = leds_for(&profile, layout);
            let key_leds = leds.len() - usize::from(profile.has_logo);
            let info = build_info(&node, &profile, &version, key_leds);

            ctx.log(format!(
                "{path}: {} {} ({layout:?}, {:?}, {} LEDs, firmware {version})",
                profile.vendor,
                profile.name,
                profile.size,
                leds.len()
            ));
            found.insert(node.stable_id());
            devices.push(Box::new(Winbond::new(info, io, leds, profile.has_logo)));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if !["Winbond", "Pulsar", "Hator"].contains(&controller.vendor.as_str()) {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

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
    use crate::openrgb;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    type Writes = Arc<Mutex<Vec<Vec<u8>>>>;

    struct Fake {
        writes: Writes,
        reply: Option<Vec<u8>>,
    }

    impl Transport for Fake {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.writes.lock().unwrap().push(report.to_vec());
            Ok(report.len())
        }

        fn read_report(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            match &self.reply {
                Some(reply) => {
                    buffer[..reply.len()].copy_from_slice(reply);
                    Ok(reply.len())
                }
                None => Ok(0),
            }
        }
    }

    fn fake(reply: Option<Vec<u8>>) -> (Fake, Writes) {
        let writes: Writes = Arc::new(Mutex::new(Vec::new()));
        (
            Fake {
                writes: Arc::clone(&writes),
                reply,
            },
            writes,
        )
    }

    fn node() -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw6"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: WINBOND_VID,
            product_id: WINBOND_GAMING_KEYBOARD_PID,
            interface_number: Some(1),
            serial: String::new(),
            name: "PCMK TKL".to_string(),
            manufacturer: String::new(),
            product: "PCMK TKL".to_string(),
            physical_path: "usb-0000:0d:00.0-3/input1".to_string(),
            usages: vec![hid::HidUsage {
                page: USAGE_PAGE,
                usage: USAGE,
            }],
        }
    }

    fn version_reply(text: &str) -> Vec<u8> {
        let mut reply = vec![1, 0x0D, 0, 0, 0];
        reply.extend_from_slice(text.as_bytes());
        reply.resize(REPORT_LEN, 0);
        reply
    }

    #[test]
    fn matches_the_openrgb_detector() {
        let mut node = node();
        assert!(is_candidate(&node));
        node.usages[0].usage = 0x92;
        assert!(!is_candidate(&node));
        node.usages[0].usage = USAGE;
        node.product_id = 0xB23D;
        assert!(!is_candidate(&node));
    }

    #[test]
    fn classifies_by_product_string() {
        let tkl = Profile::from_product("PCMK TKL");
        assert_eq!(tkl.vendor, "Pulsar");
        assert_eq!(tkl.size, Size::Tkl);
        assert!(tkl.has_logo);
        assert_eq!(tkl.default_layout, Layout::Iso);

        let sixty = Profile::from_product("PCMK 60%");
        assert_eq!(
            (sixty.vendor, sixty.size, sixty.has_logo),
            ("Pulsar", Size::Sixty, false)
        );
        assert_eq!(Profile::from_product("PCMK").size, Size::Full);

        let hator = Profile::from_product("Rockfall TKL");
        assert_eq!((hator.vendor, hator.size), ("Hator", Size::Tkl));
        assert_eq!(hator.default_layout, Layout::Ansi);
        assert_eq!(Profile::from_product("Skyfall").size, Size::Full);

        let other = Profile::from_product("");
        assert_eq!(other.name, "Winbond Gaming Keyboard");
        assert_eq!((other.vendor, other.size), ("Winbond", Size::Full));
        assert_eq!(Profile::from_product("KT108 keyboard").vendor, "Winbond");
    }

    #[test]
    fn parses_version_strings() {
        let iso = parse_version_string(b"2NUC,01,KB,FL,K221UKCVRGB,V1.05.03");
        assert_eq!(iso.version, "V1.05.03");
        assert_eq!(iso.layout, Some(Layout::Iso));

        let jis = parse_version_string(b"X,K221JPCVRGB,V1.05.03");
        assert_eq!(jis.layout, Some(Layout::Jis));

        let ansi = parse_version_string(b"X,K221CVRGB,V1.05.07");
        assert_eq!(ansi.layout, Some(Layout::Ansi));

        let none = parse_version_string(b"nothing useful");
        assert_eq!(none.version, "???");
        assert_eq!(none.layout, None);

        // CVRGB too close to the start: no layout
        assert_eq!(parse_version_string(b"xCVRGB,V1").layout, None);
    }

    #[test]
    fn reads_the_version_reply() {
        let (mut io, writes) = fake(Some(version_reply("2NUC,01,KB,FL,K221UKCVRGB,V1.05.03")));
        let info = query_version(&mut io).unwrap();
        assert_eq!(info.version, "V1.05.03");
        assert_eq!(info.layout, Some(Layout::Iso));

        let writes = writes.lock().unwrap();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0].len(), 64);
        assert_eq!(&writes[0][..3], &[1, 0x0D, 0]);

        // Foreign reports and silence give nothing
        let (mut silent, _) = fake(None);
        assert!(query_version(&mut silent).is_none());
        let (mut foreign, _) = fake(Some(vec![1, 0x07, 0, 0, 0, b'V']));
        assert!(query_version(&mut foreign).is_none());
        let mut blank = version_reply("");
        blank[2] = 0;
        let (mut empty, _) = fake(Some(blank));
        assert!(query_version(&mut empty).is_none());
    }

    #[test]
    fn mode_packets() {
        let packets = custom_mode_packets(true);
        assert_eq!(packets.len(), 2);
        assert_eq!(
            &packets[0][..17],
            &[1, 7, 0, 0, 0, 0x0E, 10, 4, 2, 0, 0, 255, 0, 0, 0, 0, 1]
        );
        assert!(packets[0][17..].iter().all(|&byte| byte == 0));
        assert_eq!(
            &packets[1][..17],
            &[1, 8, 0, 0, 0, 0x0D, 0, 4, 0, 0, 0, 255, 0, 0, 0, 0, 1]
        );
        assert_eq!(custom_mode_packets(false).len(), 1);
    }

    #[test]
    fn colour_packets_follow_the_slots() {
        let profile = Profile::from_product("PCMK TKL");
        let leds = leds_for(&profile, Layout::Iso);
        assert_eq!(leds.len(), 89);

        let mut colors = vec![Rgb::BLACK; leds.len()];
        colors[0] = Rgb::new(255, 128, 1); // Escape: message 0, index 0
        let pause = leds
            .iter()
            .position(|led| led.name == "Key: Pause/Break")
            .unwrap();
        colors[pause] = Rgb::new(10, 20, 30); // message 0, index 17
        let right = leds
            .iter()
            .position(|led| led.name == "Key: Right Arrow")
            .unwrap();
        colors[right] = Rgb::WHITE; // message 7, index 1
        *colors.last_mut().unwrap() = Rgb::new(1, 2, 3);

        let (packets, logo) = colour_packets(&leds, &colors);
        assert_eq!(logo, Rgb::new(1, 2, 3));
        assert_eq!(&packets[0][..6], &[1, 9, 0, 0, 0, 0x36]);
        assert_eq!(packets[0][6], 193);
        assert_eq!(packets[0][7], 96);
        assert_eq!(packets[0][8], 0);
        assert_eq!(&packets[0][57..60], &[7, 15, 22]);
        assert_eq!(&packets[7][..6], &[1, 9, 0, 0, 7, 0x12]);
        assert_eq!(&packets[7][9..12], &[193, 193, 193]);
        assert_eq!(packets[3][4], 3);

        // Without a logo LED the logo defaults to grey
        let (_, grey) = colour_packets(&leds[..88], &colors[..88]);
        assert_eq!(grey, Rgb::new(128, 128, 128));
    }

    #[test]
    fn set_colors_writes_mode_once_then_colours() {
        let profile = Profile::from_product("PCMK TKL");
        let leds = leds_for(&profile, Layout::Iso);
        let info = build_info(&node(), &profile, "V1.05.03", leds.len() - 1);
        assert_eq!(info.zones.len(), 2);
        assert_eq!(info.led_count(), 89);
        assert_eq!(info.zones[1].name, "Logo Light");
        assert_eq!(info.vendor, "Pulsar");
        assert!(info.id.starts_with("hid:0416:b23c:"));

        let (io, writes) = fake(None);
        let mut device = Winbond::new(info, io, leds, true);
        let colors = vec![Rgb::new(255, 0, 0); 89];
        device.set_colors(&colors).unwrap();
        assert!(device.set_colors(&colors[..88]).is_err());

        {
            let writes = writes.lock().unwrap();
            // key mode, logo mode, 8 colour packets, logo colour
            assert_eq!(writes.len(), 2 + 8 + 1);
            assert!(writes.iter().all(|packet| packet.len() == 64));
            assert_eq!(&writes[0][..2], &[1, 7]);
            assert_eq!(&writes[1][..2], &[1, 8]);
            assert_eq!(&writes[2][..6], &[1, 9, 0, 0, 0, 0x36]);
            assert_eq!(
                &writes[10][..13],
                &[1, 8, 0, 0, 0, 0x0D, 0, 4, 3, 255, 0, 0, 0]
            );
            assert_eq!(writes[10][16], 0);
        }

        device.set_colors(&colors).unwrap();
        assert_eq!(writes.lock().unwrap().len(), 11 + 9);
    }

    fn tkl_device() -> (Winbond<Fake>, Writes) {
        let profile = Profile::from_product("PCMK TKL");
        let leds = leds_for(&profile, Layout::Iso);
        let info = build_info(&node(), &profile, "V1.05.03", leds.len() - 1);
        let (io, writes) = fake(None);
        (Winbond::new(info, io, leds, true), writes)
    }

    fn settings_of(modes: &[ModeInfo], name: &str, choice: ModeChoice) -> (usize, ModeSettings) {
        let index = find_mode(modes, name).unwrap();
        (index, modes[index].settings(&choice))
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = winbond_modes();
        assert!(check_modes(&modes).is_empty());
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Custom",
                "Static",
                "Neon",
                "Breathing",
                "Wave",
                "Snake",
                "Aurora (on keypress)",
                "Ripple (on keypress)",
                "Reactive (on keypress)"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [10, 0, 3, 1, 2, 5, 7, 8, 6]);
        assert!(modes.iter().all(|mode| mode.saves_automatically()));
        assert!(modes.iter().all(|mode| mode.has_brightness()));
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[1].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(modes[1].defaults.colors, vec![Rgb::WHITE]);
        assert_eq!((modes[1].colors_min, modes[1].colors_max), (1, 1));
        assert!(!modes[0].has_speed() && !modes[1].has_speed());
        assert_eq!(modes[0].defaults.speed, 2);

        let wave = &modes[4];
        assert_eq!(wave.defaults.color_mode, ColorMode::Random);
        assert_eq!((wave.colors_min, wave.colors_max), (0, 2));
        assert_eq!(wave.defaults.colors, vec![Rgb::new(255, 0, 0), Rgb::BLACK]);
        assert_eq!(wave.defaults.direction, Direction::Right);
        assert_eq!(
            wave.directions(),
            [
                Direction::Left,
                Direction::Right,
                Direction::Up,
                Direction::Down,
                Direction::Horizontal,
                Direction::Vertical
            ]
        );
        assert_eq!(modes[5].defaults.direction, Direction::Down);
        assert_eq!(modes[6].defaults.direction, Direction::Horizontal);
        assert_eq!((wave.brightness_min, wave.brightness_max), (0, 4));
        assert_eq!(
            (wave.speed_min, wave.speed_max, wave.defaults.speed),
            (0, 4, 2)
        );
    }

    #[test]
    fn static_mode_packets() {
        let (mut device, writes) = tkl_device();
        let modes = device.modes();
        let choice = ModeChoice {
            name: "Static".to_string(),
            brightness: Some(3),
            colors: Some(vec![Rgb::new(1, 2, 3)]),
            ..ModeChoice::default()
        };
        let (index, settings) = settings_of(&modes, "Static", choice);
        device
            .set_mode(index, &settings, &vec![Rgb::BLACK; 89])
            .unwrap();

        let writes = writes.lock().unwrap();
        // key mode and logo mode, no colour packets
        assert_eq!(writes.len(), 2);
        assert_eq!(
            &writes[0][..17],
            &[1, 7, 0, 0, 0, 0x0E, 0, 3, 2, 1, 2, 3, 0, 0, 0, 0, 0]
        );
        assert_eq!(
            &writes[1][..17],
            &[1, 8, 0, 0, 0, 0x0D, 0, 3, 2, 1, 2, 3, 0, 0, 0, 0, 0]
        );
    }

    #[test]
    fn random_colours_wave_and_direction() {
        let (mut device, writes) = tkl_device();
        let modes = device.modes();
        let choice = ModeChoice {
            name: "Wave".to_string(),
            speed: Some(4),
            brightness: Some(2),
            direction: Some(Direction::Vertical),
            ..ModeChoice::default()
        };
        let (index, settings) = settings_of(&modes, "Wave", choice);
        assert_eq!(settings.color_mode, ColorMode::Random);
        device
            .set_mode(index, &settings, &vec![Rgb::BLACK; 89])
            .unwrap();

        let writes = writes.lock().unwrap();
        assert_eq!(writes.len(), 2);
        // Wave, brightness 2, speed 4, red and black, vertical = to inside, random
        assert_eq!(
            &writes[0][..17],
            &[1, 7, 0, 0, 0, 0x0E, 2, 2, 4, 255, 0, 0, 0, 0, 0, 5, 1]
        );
        // The logo has Wave as well
        assert_eq!(
            &writes[1][..17],
            &[1, 8, 0, 0, 0, 0x0D, 2, 2, 4, 255, 0, 0, 0, 0, 0, 5, 1]
        );
    }

    #[test]
    fn mode_colours_without_random() {
        let (mut device, writes) = tkl_device();
        let modes = device.modes();
        let choice = ModeChoice {
            name: "Breathing".to_string(),
            color_mode: Some(ColorMode::ModeSpecific),
            colors: Some(vec![Rgb::new(9, 8, 7)]),
            ..ModeChoice::default()
        };
        let (index, settings) = settings_of(&modes, "Breathing", choice);
        device
            .set_mode(index, &settings, &vec![Rgb::BLACK; 89])
            .unwrap();

        let writes = writes.lock().unwrap();
        // One colour: the second keeps the default black; not random
        assert_eq!(
            &writes[0][..17],
            &[1, 7, 0, 0, 0, 0x0E, 1, 1, 2, 9, 8, 7, 0, 0, 0, 0, 0]
        );
        assert_eq!(writes[1][6], 1);
    }

    #[test]
    fn logo_follows_the_key_effect() {
        let modes = winbond_modes();
        let neon = modes[find_mode(&modes, "Neon").unwrap()].settings(&ModeChoice::new("Neon"));
        let packets = effect_packets(true, EFFECT_NEON, &neon);
        assert_eq!((packets[0][6], packets[1][6]), (3, 4));

        let snake = &modes[find_mode(&modes, "Snake").unwrap()];
        // Down = clockwise (6) -> logo wave to the left (1)
        let settings = snake.settings(&ModeChoice::new("Snake"));
        let packets = effect_packets(true, EFFECT_SNAKE, &settings);
        assert_eq!((packets[0][6], packets[0][15]), (5, 6));
        assert_eq!((packets[1][6], packets[1][15]), (2, 1));
        // Up = counter-clockwise (7) -> logo wave to the right (0)
        let up = snake.settings(&ModeChoice {
            name: "Snake".to_string(),
            direction: Some(Direction::Up),
            ..ModeChoice::default()
        });
        let packets = effect_packets(true, EFFECT_SNAKE, &up);
        assert_eq!((packets[0][15], packets[1][6], packets[1][15]), (7, 2, 0));

        // Keypress effects: static logo, no speed, no direction
        let aurora = modes[find_mode(&modes, "Aurora (on keypress)").unwrap()]
            .settings(&ModeChoice::new("Aurora (on keypress)"));
        let packets = effect_packets(true, EFFECT_AURORA, &aurora);
        assert_eq!((packets[0][6], packets[0][8], packets[0][15]), (7, 2, 4));
        assert_eq!((packets[1][6], packets[1][8], packets[1][15]), (0, 0, 0));

        // No logo light: key packet only
        assert_eq!(effect_packets(false, EFFECT_AURORA, &aurora).len(), 1);
    }

    #[test]
    fn custom_mode_sends_the_colours_with_its_brightness() {
        let (mut device, writes) = tkl_device();
        let modes = device.modes();
        let choice = ModeChoice {
            name: "Custom".to_string(),
            brightness: Some(3),
            ..ModeChoice::default()
        };
        let (index, settings) = settings_of(&modes, "Custom", choice);
        assert_eq!(settings.color_mode, ColorMode::PerLed);
        let mut colors = vec![Rgb::new(255, 0, 0); 89];
        colors[88] = Rgb::new(1, 2, 3);
        device.set_mode(index, &settings, &colors).unwrap();
        assert!(device.set_mode(index, &settings, &colors[..88]).is_err());

        {
            let writes = writes.lock().unwrap();
            // key mode, logo mode, eight colour packets, logo colour
            assert_eq!(writes.len(), 11);
            assert_eq!(
                &writes[0][..17],
                &[1, 7, 0, 0, 0, 0x0E, 10, 3, 2, 0, 0, 255, 0, 0, 0, 0, 1]
            );
            // Custom has no logo equivalent: static, speed 0
            assert_eq!(
                &writes[1][..17],
                &[1, 8, 0, 0, 0, 0x0D, 0, 3, 0, 0, 0, 255, 0, 0, 0, 0, 1]
            );
            assert_eq!(&writes[2][..6], &[1, 9, 0, 0, 0, 0x36]);
            assert_eq!(
                &writes[10][..13],
                &[1, 8, 0, 0, 0, 0x0D, 0, 3, 3, 1, 2, 3, 0]
            );
        }

        // After another mode, set_colors sends the Custom mode packet again
        let (neon, settings) = settings_of(&modes, "Neon", ModeChoice::new("Neon"));
        device.set_mode(neon, &settings, &colors).unwrap();
        let before = writes.lock().unwrap().len();
        device.set_colors(&colors).unwrap();
        assert_eq!(writes.lock().unwrap().len() - before, 11);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors: Vec<Rgb> = (0..89u8).map(|led| Rgb::new(led, 255 - led, 9)).collect();
        let (mut fresh, fresh_writes) = tkl_device();

        fresh.set_colors(&colors).unwrap();
        let expected = fresh_writes.lock().unwrap().clone();

        // A new instance (another process) starts with the Custom mode
        // packets: key mode 10, then the logo mode
        assert_eq!(expected[0][6], EFFECT_CUSTOM);
        assert_eq!(&expected[1][..2], &[1, 8]);

        for (index, mode) in winbond_modes().iter().enumerate() {
            let (mut device, writes) = tkl_device();

            // The mode is entered once, as `set_colors` does before it
            // shows the first colours
            device.set_colors(&colors).unwrap();
            device.set_mode(index, &mode.defaults, &colors).unwrap();
            writes.lock().unwrap().clear();
            device.set_colors(&colors).unwrap();

            assert_eq!(*writes.lock().unwrap(), expected, "after {}", mode.name);
        }
    }

    #[test]
    fn imports_openrgb_controllers() {
        let profile = r#"{"controllers": [{
            "name": "PCMK TKL", "vendor": "Pulsar",
            "description": "Pulsar PCMK TKL", "location": "HID: /dev/hidraw6",
            "active_mode": 0, "modes": [{"name": "Custom"}, {"name": "Off"}],
            "zones": [{"name": "Keyboard", "leds_count": 2}],
            "colors": [255, 16711680]}]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();

        let config = import_with(&controllers[0], &[node()]).unwrap();
        assert_eq!(
            config.colors,
            vec![Rgb::new(255, 0, 0), Rgb::new(0, 0, 255)]
        );
        assert!(config.id.starts_with("hid:0416:b23c:"));
        assert!(import_with(&controllers[0], &[]).is_none());

        let mut other = controllers[0].clone();
        other.vendor = "Logitech".to_string();
        assert!(import_with(&other, &[node()]).is_none());
    }
}
