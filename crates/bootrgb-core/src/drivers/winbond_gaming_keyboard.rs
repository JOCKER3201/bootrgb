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
                BRIGHTNESS,
            );
            self.write(&packet)?;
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
