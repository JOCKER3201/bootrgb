// SPDX-License-Identifier: GPL-2.0-or-later
//
//! NZXT Hue+ (USB CDC serial, VID 0x04D8 PID 0x00DF): two addressable RGB
//! channels of up to 40 LEDs each.
//!
//! Ported from OpenRGB 1.1 `Controllers/NZXTHuePlusController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! # Finding the device
//!
//! Like `find_usb_serial_port`, every entry of `/sys/class/tty` whose USB
//! parent device has the Hue+'s vendor and product id is a port (normally
//! `/dev/ttyACM0`). The USB device is taken from the link target by its
//! name (`1-2`, `1-2.3`), which also works behind hubs. The device id is
//! `serial:04d8:00df:<usb port path>` (for example
//! `serial:04d8:00df:1-2`), stable across boots.
//!
//! # Detection
//!
//! The port is opened raw (see [`crate::serial`]) and each channel is asked
//! for its LED count: `8D <channel>` (OpenRGB `GetLEDsOnChannel`, a read
//! request; it is sent in a dry run too). The two answers, five bytes each,
//! give the number of LEDs (`count * 8` for strips of type 1, else `count *
//! 10`, at most 40). A channel that does not answer has 0 LEDs; a device
//! where neither channel answers is still listed so the sizes can be set
//! from the configuration.
//!
//! # Writing colours (OpenRGB "Direct")
//!
//! Per zone with LEDs one 125-byte packet `4B <channel+1> 0E 00 00 G R B
//! ...` (mode 0x0E "direct", colours in green, red, blue order), followed by
//! 5 ms. OpenRGB also sends it for zones without LEDs; bootrgb does not.
//! Resizing a zone only changes the count used for later writes (OpenRGB
//! sends nothing for it either).
//!
//! # Lighting modes
//!
//! `modes()` lists OpenRGB's 12 modes (Direct, Fading, Rainbow Wave,
//! Marquee, Cover Marquee, Alternating, Pulsing, Breathing, Alert,
//! Candlelight, Wings, Wave). Direct is the colour path above and requires
//! the entire device. OpenRGB also gives every zone the same list without
//! Direct (`zone_modes()`). `set_mode` sends OpenRGB's `SetChannelEffect`
//! to both channels (also to channels without LEDs, as OpenRGB does):
//! without mode colours one packet, with up to eight mode colours one
//! packet per colour with the colour index in the top three bits of byte
//! 4, the colour repeated for 40 LEDs; each packet is followed by 5 ms.
//! The direction bit (byte 3, bit 4) is set when the mode's direction is
//! "left", which is also OpenRGB's value for modes without a direction.
//! OpenRGB's per-LED colour choice of Breathing and Wave sends no per-LED
//! colours either; the hardware effects are the only thing it writes. The
//! Hue+ has no save command and no automatic-save modes.
//!
//! # Deviations
//!
//! - The line speed is 230400 baud instead of OpenRGB's 256000, which has
//!   no termios constant. The Hue+ is a USB CDC device, which ignores the
//!   line coding.
//! - Reading uses a second non-blocking descriptor of the same port (the
//!   core's serial type only writes); the termios settings belong to the
//!   port, so both see raw mode.

use std::fs::{self, File, OpenOptions};
use std::io::{Read, Write};
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::serial::SerialPort;
use crate::sysfs;

const DRIVER_NAME: &str = "nzxt_hue_plus";
const DEVICE_NAME: &str = "NZXT Hue+";
const VENDOR: &str = "NZXT";

const VENDOR_ID: u16 = 0x04D8;
const PRODUCT_ID: u16 = 0x00DF;
/// OpenRGB uses 256000, which termios cannot express; see the module docs.
const BAUD: u32 = 230_400;

const CHANNELS: usize = 2;
const MAX_LEDS: usize = 40;
const PACKET_LEN: usize = 125;
const MODE_DIRECT: u8 = 0x0E;
const MODE_FADING: u8 = 0x01;
const MODE_SPECTRUM: u8 = 0x02;
const MODE_MARQUEE: u8 = 0x03;
const MODE_COVER_MARQUEE: u8 = 0x04;
const MODE_ALTERNATING: u8 = 0x05;
const MODE_PULSING: u8 = 0x06;
const MODE_BREATHING: u8 = 0x07;
const MODE_ALERT: u8 = 0x08;
const MODE_CANDLELIGHT: u8 = 0x09;
const MODE_WINGS: u8 = 0x0C;
const MODE_WAVE: u8 = 0x0D;
const SPEED_SLOWEST: u32 = 0x00;
const SPEED_NORMAL: u32 = 0x02;
const SPEED_FASTEST: u32 = 0x04;
/// LEDs per colour in an effect packet.
const EFFECT_LEDS: usize = 40;
const CMD_SET: u8 = 0x4B;
const CMD_GET_CHANNEL: u8 = 0x8D;
const REPLY_LEN: usize = 5;

const PACKET_PAUSE: Duration = Duration::from_millis(5);
/// OpenRGB waits 50 ms before reading the answer; the rest is slack for a
/// device that is slow right after enumeration.
const REPLY_DELAY: Duration = Duration::from_millis(50);
const REPLY_TIMEOUT: Duration = Duration::from_millis(300);

// <asm-generic/fcntl.h>; `SerialPort::open` has already refused any
// architecture where these differ.
const O_NOCTTY: i32 = 0o400;
const O_NONBLOCK: i32 = 0o4000;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(NzxtHuePlus)]
}

/// The USB device name (`1-2`, `2-1.4.2`) in the target of a
/// `/sys/class/tty/<tty>` link, or `None` when the tty does not hang off a
/// USB device.
fn usb_device_name(link_target: &str) -> Option<&str> {
    link_target
        .split('/')
        .rev()
        .find(|part| is_usb_device_name(part))
}

fn is_usb_device_name(part: &str) -> bool {
    let Some((bus, ports)) = part.split_once('-') else {
        return false;
    };

    !bus.is_empty()
        && bus.bytes().all(|b| b.is_ascii_digit())
        && ports
            .split('.')
            .all(|port| !port.is_empty() && port.bytes().all(|b| b.is_ascii_digit()))
}

fn device_id(usb: &str) -> String {
    format!("serial:{VENDOR_ID:04x}:{PRODUCT_ID:04x}:{usb}")
}

/// A tty whose USB device is a Hue+.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Port {
    /// `/dev/ttyACM0`.
    node: PathBuf,
    /// `1-2`.
    usb: String,
}

/// The USB device behind `/sys/class/tty/<name>`, if it has the Hue+'s ids.
fn port_of(tty_class_dir: &Path, name: &str) -> Option<Port> {
    let target = fs::read_link(tty_class_dir.join(name)).ok()?;
    let usb = usb_device_name(target.to_str()?)?.to_string();
    let usb_dir = Path::new("/sys/bus/usb/devices").join(&usb);

    if sysfs::read_hex_u16(usb_dir.join("idVendor"))? != VENDOR_ID
        || sysfs::read_hex_u16(usb_dir.join("idProduct"))? != PRODUCT_ID
    {
        return None;
    }

    Some(Port {
        node: Path::new("/dev").join(name),
        usb,
    })
}

/// All Hue+ ports, sorted by tty name.
fn find_ports() -> Vec<Port> {
    let dir = Path::new("/sys/class/tty");
    let Ok(entries) = fs::read_dir(dir) else {
        return Vec::new();
    };

    let mut names: Vec<String> = entries
        .flatten()
        .filter_map(|entry| entry.file_name().into_string().ok())
        .collect();
    names.sort();
    names.iter().filter_map(|name| port_of(dir, name)).collect()
}

/// `8D <channel>`, OpenRGB `GetLEDsOnChannel` (channel 1 or 2).
fn query_packet(channel: u8) -> [u8; 2] {
    [CMD_GET_CHANNEL, channel]
}

/// The LED count in a channel answer: `count * 8` for type 1 strips,
/// `count * 10` otherwise, limited to what the packet can carry.
fn leds_from_reply(reply: &[u8; REPLY_LEN]) -> usize {
    let count = usize::from(reply[4]);
    let leds = if reply[3] == 0x01 {
        count * 8
    } else {
        count * 10
    };
    leds.min(MAX_LEDS)
}

/// OpenRGB `SetChannelLEDs`/`SendPacket` in direct mode for zone `zone`
/// (0 or 1).
fn direct_packet(zone: usize, colors: &[Rgb]) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0] = CMD_SET;
    packet[1] = zone as u8 + 1;
    packet[2] = MODE_DIRECT;

    for (index, color) in colors.iter().take(MAX_LEDS).enumerate() {
        packet[5 + index * 3] = color.g;
        packet[6 + index * 3] = color.r;
        packet[7 + index * 3] = color.b;
    }

    packet
}

/// The direct-mode packets of `set_colors`: one per zone with LEDs, each
/// switching its channel to the direct mode (0x0E), so every call ends an
/// effect on the channels that carry LEDs.
fn direct_packets(zones: &[ZoneInfo], colors: &[Rgb]) -> Vec<[u8; PACKET_LEN]> {
    let mut offset = 0;
    let mut packets = Vec::new();

    for (zone, info) in zones.iter().enumerate() {
        let leds = info.led_count;
        let slice: Vec<Rgb> = (offset..offset + leds)
            .map(|index| colors.get(index).copied().unwrap_or(Rgb::BLACK))
            .collect();
        offset += leds;

        if leds > 0 {
            packets.push(direct_packet(zone, &slice));
        }
    }

    packets
}

/// The modes of the Hue+, in OpenRGB's order (Direct first).
fn hue_modes() -> Vec<ModeInfo> {
    let speed = |mode: ModeInfo| mode.with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL);
    let two = [Rgb::BLACK; 2];
    let one = [Rgb::BLACK; 1];

    vec![
        ModeInfo::new("Direct", u32::from(MODE_DIRECT))
            .with_per_led_colors()
            .with_flags(ModeFlags::REQUIRES_ENTIRE_DEVICE),
        speed(ModeInfo::new("Fading", u32::from(MODE_FADING))).with_mode_colors(1, 8, &two),
        speed(ModeInfo::new("Rainbow Wave", u32::from(MODE_SPECTRUM)))
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Right),
        speed(ModeInfo::new("Marquee", u32::from(MODE_MARQUEE)))
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Right)
            .with_mode_colors(1, 1, &one),
        speed(ModeInfo::new(
            "Cover Marquee",
            u32::from(MODE_COVER_MARQUEE),
        ))
        .with_directions(ModeFlags::DIRECTION_LR, Direction::Right)
        .with_mode_colors(1, 8, &two),
        speed(ModeInfo::new("Alternating", u32::from(MODE_ALTERNATING)))
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Right)
            .with_mode_colors(1, 2, &two),
        speed(ModeInfo::new("Pulsing", u32::from(MODE_PULSING))).with_mode_colors(1, 8, &two),
        speed(ModeInfo::new("Breathing", u32::from(MODE_BREATHING)))
            .with_mode_colors(1, 8, &two)
            .with_per_led_colors(),
        ModeInfo::new("Alert", u32::from(MODE_ALERT)),
        ModeInfo::new("Candlelight", u32::from(MODE_CANDLELIGHT)).with_mode_colors(1, 1, &one),
        speed(ModeInfo::new("Wings", u32::from(MODE_WINGS))).with_mode_colors(1, 1, &one),
        speed(ModeInfo::new("Wave", u32::from(MODE_WAVE))).with_per_led_colors(),
    ]
}

/// The modes of one zone: OpenRGB adds every mode but Direct.
fn zone_mode_list() -> Vec<ModeInfo> {
    hue_modes().into_iter().skip(1).collect()
}

/// OpenRGB `SendPacket` for an effect: `4B <channel+1> <mode> <direction
/// bit> <colour index << 5 | speed> <colour data>`.
fn effect_packet(
    channel: usize,
    mode: u8,
    left: bool,
    color_index: u8,
    speed: u8,
    color_data: &[u8],
) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0] = CMD_SET;
    packet[1] = channel as u8 + 1;
    packet[2] = mode;
    packet[3] = if left { 1 << 4 } else { 0 };
    packet[4] = (color_index << 5) | speed;
    let length = color_data.len().min(PACKET_LEN - 5);
    packet[5..5 + length].copy_from_slice(&color_data[..length]);
    packet
}

/// The packets of OpenRGB `SetChannelEffect` for `mode` on `channel`.
fn effect_packets(
    channel: usize,
    mode: &ModeInfo,
    settings: &ModeSettings,
) -> Vec<[u8; PACKET_LEN]> {
    let value = mode.value as u8;
    let speed = settings.speed as u8;
    let left = settings.direction == Direction::Left;
    let colors = &settings.colors;
    let grb = |color: &Rgb| [color.g, color.r, color.b];

    if colors.is_empty() {
        vec![effect_packet(channel, value, left, 0, speed, &[])]
    } else if colors.len() <= 8 {
        colors
            .iter()
            .enumerate()
            .map(|(index, color)| {
                let data: Vec<u8> = (0..EFFECT_LEDS).flat_map(|_| grb(color)).collect();
                effect_packet(channel, value, left, index as u8, speed, &data)
            })
            .collect()
    } else {
        let data: Vec<u8> = colors.iter().flat_map(grb).collect();
        vec![effect_packet(channel, value, left, 0, speed, &data)]
    }
}

/// The open port: raw writes through the core's serial type, reads through
/// a second non-blocking descriptor.
struct Link {
    writer: SerialPort,
    reader: File,
}

impl Link {
    fn open(node: &Path) -> Result<Link, Error> {
        let writer = SerialPort::open(node, BAUD)
            .map_err(|err| Error::io(format!("opening {}", node.display()), err))?;
        let reader = OpenOptions::new()
            .read(true)
            .custom_flags(O_NOCTTY | O_NONBLOCK)
            .open(node)
            .map_err(|err| Error::io(format!("opening {}", node.display()), err))?;

        Ok(Link { writer, reader })
    }

    /// Discards whatever the device sent earlier (OpenRGB
    /// `serial_flush_rx`).
    fn flush_input(&mut self) {
        let mut scratch = [0u8; 64];

        while matches!(self.reader.read(&mut scratch), Ok(count) if count > 0) {}
    }

    fn write(&mut self, data: &[u8]) -> Result<(), Error> {
        self.writer
            .write_all(data)
            .map_err(|err| Error::io("writing to the serial port", err))
    }

    /// Reads up to `buffer.len()` bytes, waiting at most `timeout`.
    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> usize {
        let deadline = Instant::now() + timeout;
        let mut filled = 0;

        while filled < buffer.len() && Instant::now() < deadline {
            match self.reader.read(&mut buffer[filled..]) {
                Ok(count) if count > 0 => filled += count,
                _ => thread::sleep(Duration::from_millis(5)),
            }
        }

        filled
    }

    /// OpenRGB `GetLEDsOnChannel`; 0 when the answer is incomplete.
    fn leds_on_channel(&mut self, channel: u8) -> usize {
        self.flush_input();

        if self.write(&query_packet(channel)).is_err() {
            return 0;
        }

        thread::sleep(REPLY_DELAY);

        let mut reply = [0u8; REPLY_LEN];

        if self.read(&mut reply, REPLY_TIMEOUT) == REPLY_LEN {
            leds_from_reply(&reply)
        } else {
            0
        }
    }
}

struct NzxtHuePlus;

impl Driver for NzxtHuePlus {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for port in find_ports() {
            let node = port.node.display().to_string();

            if !ctx.claim(node.clone()) {
                continue;
            }

            let mut link = match Link::open(&port.node) {
                Ok(link) => link,
                Err(err) => {
                    ctx.log(format!("cannot open {node}: {err}"));
                    continue;
                }
            };

            let leds: Vec<usize> = (1..=CHANNELS as u8)
                .map(|channel| link.leds_on_channel(channel))
                .collect();
            ctx.log(format!("{DEVICE_NAME} on {node}: {leds:?} LEDs"));

            devices.push(Box::new(HuePlusDevice {
                info: build_info(&port, &leds),
                link,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, |tty| {
            let name = Path::new(tty).file_name()?.to_str()?;
            port_of(Path::new("/sys/class/tty"), name)
        })
    }
}

fn build_info(port: &Port, leds: &[usize]) -> DeviceInfo {
    DeviceInfo {
        id: device_id(&port.usb),
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::LedStrip,
        location: format!("COM: {}", port.node.display()),
        driver: DRIVER_NAME.to_string(),
        zones: (0..CHANNELS)
            .map(|zone| {
                ZoneInfo::resizable(
                    format!("NZXT Hue+ RGB Header {}", zone + 1),
                    leds.get(zone).copied().unwrap_or(0),
                    0,
                    MAX_LEDS,
                )
            })
            .collect(),
    }
}

/// Maps an OpenRGB Hue+ controller (`location` `COM: /dev/ttyACM0`) to its
/// device id; `resolve` finds the port for a tty node.
fn import_with(
    controller: &OpenRgbController,
    resolve: impl Fn(&str) -> Option<Port>,
) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.name != DEVICE_NAME {
        return None;
    }

    let tty = controller.location.strip_prefix("COM: ")?.trim();
    let port = resolve(tty)?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig {
        zone_sizes: controller.zone_sizes(),
        ..DeviceConfig::new(device_id(&port.usb), DEVICE_NAME, colors)
    })
}

struct HuePlusDevice {
    info: DeviceInfo,
    link: Link,
}

impl Device for HuePlusDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        for packet in direct_packets(&self.info.zones, colors) {
            self.link.write(&packet)?;
            thread::sleep(PACKET_PAUSE);
        }

        Ok(())
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        if zone >= self.info.zones.len() || leds > MAX_LEDS {
            return Err(Error::unsupported(format!(
                "{DEVICE_NAME}: zone {zone} cannot hold {leds} LEDs (at most {MAX_LEDS})"
            )));
        }

        self.info.zones[zone].led_count = leds;
        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        hue_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = hue_modes()
            .get(index)
            .cloned()
            .ok_or_else(|| Error::unsupported("no such mode"))?;

        if mode.value == u32::from(MODE_DIRECT) {
            return self.set_colors(colors);
        }

        for channel in 0..CHANNELS {
            self.send_effect(channel, &mode, settings)?;
        }

        Ok(())
    }

    fn zone_modes(&self, zone: usize) -> Vec<ModeInfo> {
        if zone < CHANNELS {
            zone_mode_list()
        } else {
            Vec::new()
        }
    }

    fn set_zone_mode(
        &mut self,
        zone: usize,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = self
            .zone_modes(zone)
            .get(index)
            .cloned()
            .ok_or_else(|| Error::unsupported("no such zone mode"))?;

        self.send_effect(zone, &mode, settings)
    }
}

impl HuePlusDevice {
    fn send_effect(
        &mut self,
        channel: usize,
        mode: &ModeInfo,
        settings: &ModeSettings,
    ) -> Result<(), Error> {
        for packet in effect_packets(channel, mode, settings) {
            self.link.write(&packet)?;
            thread::sleep(PACKET_PAUSE);
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::check_modes;
    use crate::openrgb::OpenRgbZone;

    #[test]
    fn finds_the_usb_device_in_tty_links() {
        assert_eq!(
            usb_device_name("../../devices/pci0000:00/0000:00:14.0/usb1/1-2/1-2:1.0/tty/ttyACM0"),
            Some("1-2")
        );
        // Behind a hub, where OpenRGB's string handling gets lost
        assert_eq!(
            usb_device_name(
                "../../devices/pci0000:00/0000:00:14.0/usb1/1-2/1-2.3/1-2.3:1.0/tty/ttyACM1"
            ),
            Some("1-2.3")
        );
        // usb-serial bridges nest the tty one level deeper
        assert_eq!(
            usb_device_name(
                "../../devices/pci0000:00/0000:00:14.0/usb3/3-1/3-1.4.2/3-1.4.2:1.0/ttyUSB0/tty/ttyUSB0"
            ),
            Some("3-1.4.2")
        );
        // Built-in UARTs are not USB devices
        assert_eq!(
            usb_device_name("../../devices/platform/serial8250/tty/ttyS0"),
            None
        );
        assert_eq!(usb_device_name("../../devices/virtual/tty/tty1"), None);
        assert_eq!(usb_device_name("a-b/1-/-2/1-2:1.0"), None);
    }

    #[test]
    fn ids_name_the_usb_port() {
        assert_eq!(device_id("1-2.3"), "serial:04d8:00df:1-2.3");
    }

    #[test]
    fn query_and_reply() {
        assert_eq!(query_packet(1), [0x8D, 0x01]);
        assert_eq!(query_packet(2), [0x8D, 0x02]);

        // Type 1 strips count in units of 8 LEDs, others in units of 10
        assert_eq!(leds_from_reply(&[0x8D, 0x01, 0x00, 0x01, 0x03]), 24);
        assert_eq!(leds_from_reply(&[0x8D, 0x01, 0x00, 0x02, 0x03]), 30);
        assert_eq!(leds_from_reply(&[0x8D, 0x02, 0x00, 0x00, 0x00]), 0);
        // Never more than a packet can carry
        assert_eq!(leds_from_reply(&[0x8D, 0x01, 0x00, 0x01, 0xFF]), 40);
        assert_eq!(leds_from_reply(&[0x8D, 0x01, 0x00, 0x02, 0x09]), 40);
    }

    #[test]
    fn direct_packet_layout() {
        let packet = direct_packet(1, &[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);

        assert_eq!(packet.len(), 125);
        assert_eq!(&packet[..11], &[0x4B, 2, 0x0E, 0, 0, 2, 1, 3, 5, 4, 6]);
        assert!(packet[11..].iter().all(|&byte| byte == 0));

        let full = direct_packet(0, &[Rgb::WHITE; 40]);
        assert_eq!(&full[..3], &[0x4B, 1, 0x0E]);
        assert!(full[5..].iter().all(|&byte| byte == 255));

        // Extra colours are ignored instead of overflowing the packet
        assert_eq!(direct_packet(0, &[Rgb::WHITE; 50]), full);
    }

    /// `set_colors` keeps no mode state: it sends the direct mode (0x0E) to
    /// every channel with LEDs, so it ends a device-wide effect. `HuePlusDevice`
    /// owns a serial port, so the packet builders it uses are tested.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let zones = build_info(
            &Port {
                node: "/dev/ttyACM0".into(),
                usb: "1-2".into(),
            },
            &[3, 2],
        )
        .zones;
        let colors = [Rgb::new(1, 2, 3); 5];
        let packets = direct_packets(&zones, &colors);

        assert_eq!(packets.len(), 2);
        assert_eq!(packets[0][..3], [CMD_SET, 1, MODE_DIRECT]);
        assert_eq!(packets[1][..3], [CMD_SET, 2, MODE_DIRECT]);
        assert_eq!(packets[0], direct_packet(0, &colors[..3]));
        assert_eq!(packets[1], direct_packet(1, &colors[3..]));

        // Every effect the device mode starts runs on both channels in a mode
        // other than the direct one
        for mode in hue_modes().iter().skip(1) {
            for channel in 0..CHANNELS {
                let effect = effect_packets(channel, mode, &mode.defaults);

                assert!(!effect.is_empty(), "{}", mode.name);
                assert!(
                    effect
                        .iter()
                        .all(|packet| packet[2] == mode.value as u8 && packet[2] != MODE_DIRECT),
                    "{}",
                    mode.name
                );
            }
        }

        // A channel without LEDs has nothing to show
        let zones = build_info(
            &Port {
                node: "/dev/ttyACM0".into(),
                usb: "1-2".into(),
            },
            &[0, 2],
        )
        .zones;
        let packets = direct_packets(&zones, &colors[..2]);
        assert_eq!(packets.len(), 1);
        assert_eq!(packets[0], direct_packet(1, &colors[..2]));
    }

    /// A zone mode runs on one channel; `set_colors` sends that channel the
    /// direct mode again.
    #[test]
    fn set_colors_after_zone_mode_ends_the_effect() {
        let info = build_info(
            &Port {
                node: "/dev/ttyACM0".into(),
                usb: "1-2".into(),
            },
            &[4, 4],
        );
        let colors = [Rgb::new(9, 8, 7); 8];
        let packets = direct_packets(&info.zones, &colors);

        for (zone, direct) in packets.iter().enumerate() {
            for mode in zone_mode_list() {
                // `set_zone_mode` goes through `effect_packets` for its channel
                let effect = effect_packets(zone, &mode, &mode.defaults);
                assert!(effect.iter().all(|packet| packet[1] == zone as u8 + 1));
                assert_ne!(effect[0][2], MODE_DIRECT, "{}", mode.name);
            }

            assert_eq!(direct[1], zone as u8 + 1);
            assert_eq!(direct[2], MODE_DIRECT);
        }
    }

    #[test]
    fn device_info_uses_detected_counts() {
        let port = Port {
            node: PathBuf::from("/dev/ttyACM0"),
            usb: "1-2".into(),
        };
        let info = build_info(&port, &[12, 0]);

        assert_eq!(info.id, "serial:04d8:00df:1-2");
        assert_eq!(info.location, "COM: /dev/ttyACM0");
        assert_eq!(info.led_count(), 12);
        assert_eq!(info.zones[0].name, "NZXT Hue+ RGB Header 1");
        assert_eq!(info.zones[1].name, "NZXT Hue+ RGB Header 2");
        assert_eq!(info.zones[1].resizable, Some((0, 40)));
        assert_eq!(info.kind, DeviceKind::LedStrip);
    }

    fn profile_controller() -> OpenRgbController {
        OpenRgbController {
            name: "NZXT Hue+".into(),
            vendor: "NZXT".into(),
            description: "NZXT Hue+ Device".into(),
            location: "COM: /dev/ttyACM0".into(),
            zones: vec![
                OpenRgbZone {
                    name: "NZXT Hue+ RGB Header 1".into(),
                    leds_count: 2,
                    leds_min: 0,
                    leds_max: 40,
                },
                OpenRgbZone {
                    name: "NZXT Hue+ RGB Header 2".into(),
                    leds_count: 0,
                    leds_min: 0,
                    leds_max: 40,
                },
            ],
            colors: vec![Rgb::new(9, 8, 7); 2],
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_through_the_tty_node() {
        let resolve = |tty: &str| {
            (tty == "/dev/ttyACM0").then(|| Port {
                node: PathBuf::from(tty),
                usb: "1-4".into(),
            })
        };

        let config = import_with(&profile_controller(), resolve).unwrap();
        assert_eq!(config.id, "serial:04d8:00df:1-4");
        assert_eq!(config.zone_sizes, vec![2, 0]);
        assert_eq!(config.colors, vec![Rgb::new(9, 8, 7); 2]);

        let mut elsewhere = profile_controller();
        elsewhere.location = "COM: /dev/ttyACM5".into();
        assert!(import_with(&elsewhere, resolve).is_none());

        let mut other = profile_controller();
        other.vendor = "Corsair".into();
        assert!(import_with(&other, resolve).is_none());

        let mut hid = profile_controller();
        hid.location = "HID: /dev/hidraw1".into();
        assert!(import_with(&hid, resolve).is_none());
    }

    fn mode_named(name: &str) -> ModeInfo {
        let modes = hue_modes();
        let index = crate::mode::find_mode(&modes, name).unwrap();
        modes[index].clone()
    }

    #[test]
    fn mode_lists_are_consistent() {
        let modes = hue_modes();
        let zone = zone_mode_list();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert!(check_modes(&zone).is_empty(), "{:?}", check_modes(&zone));
        assert_eq!(modes.len(), 12);
        assert_eq!(zone.len(), 11);
        assert_eq!(modes[0].name, "Direct");
        assert!(modes[0].requires_entire_device());
        assert_eq!(zone[0].name, "Fading");
        assert!(zone.iter().all(|mode| mode.name != "Direct"));
        assert_eq!(&modes[1..], &zone[..]);
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn mode_values_and_defaults() {
        let values: Vec<u32> = hue_modes().iter().map(|mode| mode.value).collect();
        assert_eq!(
            values,
            [0x0E, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0C, 0x0D]
        );

        let fading = mode_named("Fading");
        assert_eq!(fading.defaults.colors.len(), 2);
        assert_eq!((fading.colors_min, fading.colors_max), (1, 8));
        assert_eq!(fading.defaults.speed, 2);

        let breathing = mode_named("Breathing");
        assert!(breathing.flags.contains(ModeFlags::PER_LED_COLOR));
        assert_eq!(
            breathing.defaults.color_mode,
            crate::mode::ColorMode::ModeSpecific
        );

        let wave = mode_named("Wave");
        assert_eq!(wave.defaults.color_mode, crate::mode::ColorMode::PerLed);
        assert!(wave.defaults.colors.is_empty());

        let wings = mode_named("Wings");
        assert_eq!((wings.colors_min, wings.colors_max), (1, 1));
    }

    #[test]
    fn rainbow_wave_sends_one_packet_without_colours() {
        let mode = mode_named("Rainbow Wave");
        let mut settings = mode.defaults.clone();
        settings.speed = 3;
        settings.direction = Direction::Right;
        let packets = effect_packets(1, &mode, &settings);

        assert_eq!(packets.len(), 1);
        assert_eq!(&packets[0][..6], &[0x4B, 2, 0x02, 0x00, 0x03, 0x00]);
        assert!(packets[0][5..].iter().all(|&byte| byte == 0));

        settings.direction = Direction::Left;
        let packets = effect_packets(0, &mode, &settings);
        assert_eq!(&packets[0][..5], &[0x4B, 1, 0x02, 0x10, 0x03]);
    }

    #[test]
    fn marquee_sends_colour_in_grb_order_for_40_leds() {
        let mode = mode_named("Marquee");
        let mut settings = mode.defaults.clone();
        settings.colors = vec![Rgb::new(1, 2, 3)];
        let packets = effect_packets(0, &mode, &settings);

        assert_eq!(packets.len(), 1);
        assert_eq!(&packets[0][..8], &[0x4B, 1, 0x03, 0x00, 0x02, 2, 1, 3]);
        assert_eq!(&packets[0][122..125], &[2, 1, 3]);
    }

    #[test]
    fn multi_colour_modes_send_one_packet_per_colour() {
        let mode = mode_named("Cover Marquee");
        let mut settings = mode.defaults.clone();
        settings.speed = 4;
        settings.direction = Direction::Left;
        settings.colors = vec![
            Rgb::new(10, 20, 30),
            Rgb::new(40, 50, 60),
            Rgb::new(7, 8, 9),
        ];
        let packets = effect_packets(1, &mode, &settings);

        assert_eq!(packets.len(), 3);
        // Byte 4: colour index << 5 | speed; byte 3: direction bit
        assert_eq!(&packets[0][..8], &[0x4B, 2, 0x04, 0x10, 0x04, 20, 10, 30]);
        assert_eq!(&packets[1][..8], &[0x4B, 2, 0x04, 0x10, 0x24, 50, 40, 60]);
        assert_eq!(&packets[2][..8], &[0x4B, 2, 0x04, 0x10, 0x44, 8, 7, 9]);
    }

    #[test]
    fn modes_without_direction_use_openrgbs_left_default() {
        let mode = mode_named("Fading");
        let settings = mode.defaults.clone();
        let packets = effect_packets(0, &mode, &settings);

        assert_eq!(settings.direction, Direction::Left);
        assert_eq!(packets.len(), 2);
        assert_eq!(&packets[0][..5], &[0x4B, 1, 0x01, 0x10, 0x02]);
        assert_eq!(packets[1][4], 0x22);
    }

    #[test]
    fn alert_and_wave_have_no_colours() {
        for (name, value) in [("Alert", 0x08), ("Wave", 0x0D)] {
            let mode = mode_named(name);
            let packets = effect_packets(0, &mode, &mode.defaults);

            assert_eq!(packets.len(), 1);
            assert_eq!(packets[0][2], value);
            assert!(packets[0][5..].iter().all(|&byte| byte == 0));
        }
    }
}
