// SPDX-License-Identifier: GPL-2.0-or-later
//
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
//! version is not shown anywhere).
//!
//! Lighting modes, as `RGBController_AMDWraithPrism`: Direct, Breathing,
//! Spectrum Cycle, Rainbow Wave, Bounce, Chase and Swirl (OpenRGB's Morse
//! Code and Mirage are not implemented there either). `set_mode` follows
//! `DeviceUpdateMode()`:
//! 1. "disable direct control" (`41 80 00`);
//! 2. the colours (`DeviceUpdateLEDs()`): for each of logo (channel 0x05),
//!    fan (0x06) and ring an effect-channel update (`51 2C 01 ..`) carrying
//!    speed, direction/random flag, mode, brightness and colour; the ring
//!    update is preceded by a channel remap (`51 A0 01 ..`) and followed by
//!    "apply". Modes without colours of their own and the random colour
//!    mode send black.
//!
//! Fan and logo run their own effect (static, colour cycle or breathing);
//! Rainbow Wave and Bounce halve the brightness of fan and logo. The mode
//! tables are OpenRGB's. Nothing is ever saved to the device's flash.

use std::io;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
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

/// Brightness limit of most effects (`AMD_WRAITH_PRISM_FAN_BRIGHTNESS_DEFAULT_MAX`).
const BRIGHTNESS_DEFAULT_MAX: u32 = 0xFF;
/// Brightness limit of Spectrum Cycle (`AMD_WRAITH_PRISM_FAN_BRIGHTNESS_CYCLE_MAX`).
const BRIGHTNESS_CYCLE_MAX: u32 = 0x7F;
/// `AMD_WRAITH_PRISM_SPEED_SLOWEST`, `_NORMAL` and `_FASTEST`.
const SPEED_SLOWEST: u32 = 0x00;
const SPEED_NORMAL: u32 = 0x02;
const SPEED_FASTEST: u32 = 0x04;

/// `AMD_WRAITH_PRISM_EFFECT_CHANNEL_*`: the ring's effect channels, also
/// the mode values.
const CHANNEL_BREATHING: u8 = 0x01;
const CHANNEL_COLOR_CYCLE: u8 = 0x02;
const CHANNEL_LOGO_LED: u8 = 0x05;
const CHANNEL_FAN_LED: u8 = 0x06;
const CHANNEL_RAINBOW: u8 = 0x07;
const CHANNEL_BOUNCE: u8 = 0x08;
const CHANNEL_CHASE: u8 = 0x09;
const CHANNEL_SWIRL: u8 = 0x0A;
const CHANNEL_DIRECT: u8 = 0xFF;

/// `AMD_WRAITH_PRISM_FAN_LOGO_MODE_*`.
const FAN_LOGO_STATIC: u8 = 0x01;
const FAN_LOGO_COLOR_CYCLE: u8 = 0x02;
const FAN_LOGO_BREATHING: u8 = 0x03;

/// OpenRGB's `speed_values_fan_logo[mode][speed]`, rows 1 to 3.
const SPEED_FAN_LOGO: [[u8; 5]; 4] = [
    [0x00; 5],
    [0xFF; 5],
    [0x96, 0x8C, 0x80, 0x6E, 0x68],
    [0x3C, 0x37, 0x31, 0x2C, 0x26],
];

/// OpenRGB's `speed_values_ring[channel][speed]`; the channels without an
/// entry are all zero.
const SPEED_RING: [[u8; 5]; 12] = [
    [0xFF; 5],
    [0x3C, 0x37, 0x31, 0x2C, 0x26],
    [0x96, 0x8C, 0x80, 0x6E, 0x68],
    [0x00; 5],
    [0x00; 5],
    [0x00; 5],
    [0x00; 5],
    [0x72, 0x68, 0x64, 0x62, 0x61],
    [0x00; 5],
    [0x77, 0x74, 0x6E, 0x6B, 0x67],
    [0x77, 0x74, 0x6E, 0x6B, 0x67],
    [0x00; 5],
];

/// OpenRGB's `mode_value_ring[channel]`: the mode byte of the ring update.
const MODE_VALUE_RING: [u8; 12] = [
    0xFF, 0x03, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x05, 0xFF, 0xC3, 0x4A, 0x05,
];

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

/// OpenRGB `SendEffectChannelUpdate`: `51 2C 01 00`, then channel, speed,
/// direction (bit 0) and random colour (bit 7), mode, brightness and
/// colour; the other bytes keep OpenRGB's template (`FF` from byte 17).
pub fn effect_channel_packet(
    channel: u8,
    speed: u8,
    direction: bool,
    random: bool,
    mode: u8,
    brightness: u8,
    color: Rgb,
) -> Packet {
    let mut packet = [0xFF; PACKET_LEN];
    packet[0] = 0x00;
    packet[1..5].copy_from_slice(&[0x51, 0x2C, 0x01, 0x00]);
    packet[14..17].fill(0x00);
    packet[5] = channel;
    packet[6] = speed;
    packet[7] = u8::from(direction) | if random { 0x80 } else { 0x00 };
    packet[8] = mode;
    packet[10] = brightness;
    packet[11] = color.r;
    packet[12] = color.g;
    packet[13] = color.b;
    packet
}

/// OpenRGB `SendChannelRemap`: `51 A0 01 00 00 03`, the logo and fan
/// channels at bytes 9 and 10 and the ring channel on the 15 ring LEDs
/// (bytes 11 to 25).
pub fn channel_remap_packet(ring: u8, logo: u8, fan: u8) -> Packet {
    let mut packet = [0u8; PACKET_LEN];
    packet[1..7].copy_from_slice(&[0x51, 0xA0, 0x01, 0x00, 0x00, 0x03]);
    packet[9] = logo;
    packet[10] = fan;
    packet[11..=25].fill(ring);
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

    fn modes(&self) -> Vec<ModeInfo> {
        modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported("no such mode"))?;

        if mode.value == u32::from(CHANNEL_DIRECT) {
            return self.set_colors(colors);
        }

        let packets = mode_packets(mode.value as u8, settings);
        let io_error = |err| Error::io("AMD Wraith Prism", err);

        // The next `set_colors` has to take direct control again, even when
        // a packet below fails half way through
        self.direct = false;

        for packet in &packets {
            self.port.exchange(packet).map_err(io_error)?;
        }

        Ok(())
    }
}

/// OpenRGB's mode list (`RGBController_AMDWraithPrism`). The effects with
/// their own colours have three, for logo, fan and ring (OpenRGB leaves
/// `colors_min` and `colors_max` unset and reads three colours).
fn modes() -> Vec<ModeInfo> {
    let effect = |name: &str, value: u8, brightness: u32| {
        ModeInfo::new(name, u32::from(value))
            .with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_NORMAL)
            .with_brightness(0, brightness, brightness)
    };
    let colors = [Rgb::BLACK; 3];

    vec![
        ModeInfo::new("Direct", u32::from(CHANNEL_DIRECT))
            .with_brightness(0, 0, 0)
            .with_per_led_colors(),
        effect("Breathing", CHANNEL_BREATHING, BRIGHTNESS_DEFAULT_MAX)
            .with_mode_colors(3, 3, &colors)
            .with_random_colors(),
        effect("Spectrum Cycle", CHANNEL_COLOR_CYCLE, BRIGHTNESS_CYCLE_MAX),
        effect("Rainbow Wave", CHANNEL_RAINBOW, BRIGHTNESS_DEFAULT_MAX),
        effect("Bounce", CHANNEL_BOUNCE, BRIGHTNESS_DEFAULT_MAX),
        effect("Chase", CHANNEL_CHASE, BRIGHTNESS_DEFAULT_MAX)
            .with_mode_colors(3, 3, &colors)
            .with_random_colors(),
        effect("Swirl", CHANNEL_SWIRL, BRIGHTNESS_DEFAULT_MAX)
            .with_mode_colors(3, 3, &colors)
            .with_random_colors(),
    ]
}

/// Fan and logo settings OpenRGB derives in `DeviceUpdateMode()`.
struct FanLogo {
    mode: u8,
    speed: u8,
    brightness: u8,
}

/// The packets of `DeviceUpdateMode()` for an effect channel other than
/// Direct: disable direct control, then logo, fan and ring colour updates.
fn mode_packets(channel: u8, settings: &ModeSettings) -> Vec<Packet> {
    let random = settings.color_mode == ColorMode::Random;
    let brightness = settings.brightness as u8;
    let speed = (settings.speed as usize).min(4);

    // `SetFanMode` and `SetLogoMode` get the same arguments
    let fan_logo_mode = match channel {
        CHANNEL_COLOR_CYCLE | CHANNEL_RAINBOW | CHANNEL_BOUNCE => FAN_LOGO_COLOR_CYCLE,
        CHANNEL_BREATHING => FAN_LOGO_BREATHING,
        _ if random => FAN_LOGO_COLOR_CYCLE,
        _ => FAN_LOGO_STATIC,
    };
    let fan_logo_brightness = match channel {
        CHANNEL_RAINBOW | CHANNEL_BOUNCE => brightness >> 1,
        _ => brightness,
    };
    let fan_logo = FanLogo {
        mode: fan_logo_mode,
        speed: SPEED_FAN_LOGO[usize::from(fan_logo_mode)][speed],
        brightness: fan_logo_brightness,
    };

    let ring_speed = SPEED_RING[usize::from(channel)][speed];
    let ring_mode = MODE_VALUE_RING[usize::from(channel)];
    let direction = settings.direction.openrgb_value() != 0;

    // `DeviceUpdateLEDs()`: mode colours, or black for everything else
    let color = |index: usize| {
        if settings.color_mode == ColorMode::ModeSpecific {
            settings.colors.get(index).copied().unwrap_or(Rgb::BLACK)
        } else {
            Rgb::BLACK
        }
    };
    let fan_logo_packet = |led: u8, color: Rgb| {
        effect_channel_packet(
            led,
            fan_logo.speed,
            false,
            random,
            fan_logo.mode,
            fan_logo.brightness,
            color,
        )
    };

    vec![
        enable_packet(false),
        fan_logo_packet(CHANNEL_LOGO_LED, color(0)),
        fan_logo_packet(CHANNEL_FAN_LED, color(1)),
        channel_remap_packet(channel, CHANNEL_LOGO_LED, CHANNEL_FAN_LED),
        effect_channel_packet(
            channel,
            ring_speed,
            direction,
            random,
            ring_mode,
            brightness,
            color(2),
        ),
        apply_packet(),
    ]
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
    use crate::mode::check_modes;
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

    fn device(packets: &Arc<Mutex<Vec<Packet>>>) -> WraithPrism<Recorder> {
        WraithPrism {
            info: build_info(&node(Some(1), 0xFF00)),
            port: Recorder(Arc::clone(packets)),
            direct: false,
        }
    }

    fn mode_index(name: &str) -> usize {
        modes().iter().position(|mode| mode.name == name).unwrap()
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = modes();
        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "Breathing",
                "Spectrum Cycle",
                "Rainbow Wave",
                "Bounce",
                "Chase",
                "Swirl"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0xFF, 1, 2, 7, 8, 9, 10]);

        let direct = &modes[0];
        assert!(direct.has_brightness() && !direct.has_speed());
        assert_eq!(direct.defaults.color_mode, ColorMode::PerLed);

        let breathing = &modes[1];
        assert_eq!(breathing.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(
            breathing.color_modes(),
            [ColorMode::ModeSpecific, ColorMode::Random]
        );
        assert_eq!((breathing.speed_min, breathing.speed_max), (0, 4));
        assert_eq!(breathing.defaults.speed, 2);
        assert_eq!(breathing.defaults.brightness, 0xFF);
        assert_eq!(modes[2].defaults.brightness, 0x7F);
        assert_eq!(modes[2].defaults.color_mode, ColorMode::None);
    }

    #[test]
    fn breathing_sends_colors_per_channel() {
        let packets = Arc::new(Mutex::new(Vec::new()));
        let mut device = device(&packets);
        let modes = modes();
        let index = mode_index("Breathing");
        let settings = ModeSettings {
            speed: 4,
            brightness: 0x80,
            colors: vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)],
            ..modes[index].defaults.clone()
        };
        device.direct = true;
        device.set_mode(index, &settings, &[]).unwrap();
        assert!(!device.direct);

        let sent = packets.lock().unwrap();
        assert_eq!(sent.len(), 6);
        assert_eq!(sent[0], enable_packet(false));

        // Logo: effect channel 0x05, fan/logo breathing speed 0x26, brightness as set
        assert_eq!(
            &sent[1][1..15],
            &[0x51, 0x2C, 0x01, 0x00, 0x05, 0x26, 0x00, 0x03, 0xFF, 0x80, 1, 2, 3, 0]
        );
        assert!(sent[1][17..].iter().all(|&byte| byte == 0xFF));
        // Fan: channel 0x06
        assert_eq!(
            &sent[2][5..14],
            &[0x06, 0x26, 0x00, 0x03, 0xFF, 0x80, 4, 5, 6]
        );
        // Ring: remap to channel 1, then the update with the ring tables, then apply
        assert_eq!(
            &sent[3][1..11],
            &[0x51, 0xA0, 0x01, 0x00, 0x00, 0x03, 0x00, 0x00, 0x05, 0x06]
        );
        assert!(sent[3][11..=25].iter().all(|&byte| byte == 0x01));
        assert!(sent[3][26..].iter().all(|&byte| byte == 0x00));
        assert_eq!(
            &sent[4][5..14],
            &[0x01, 0x26, 0x00, 0x03, 0xFF, 0x80, 7, 8, 9]
        );
        assert_eq!(sent[5], apply_packet());
    }

    #[test]
    fn rainbow_halves_fan_and_logo_brightness() {
        let packets = Arc::new(Mutex::new(Vec::new()));
        let mut device = device(&packets);
        let index = mode_index("Rainbow Wave");
        let mut settings = modes()[index].defaults.clone();
        settings.speed = 0;
        settings.brightness = 0xFF;
        settings.direction = crate::mode::Direction::Right;
        device.set_mode(index, &settings, &[]).unwrap();

        let sent = packets.lock().unwrap();
        // Fan and logo: colour cycle (mode 2), slowest speed 0x96, brightness 0x7F, black
        assert_eq!(
            &sent[1][5..14],
            &[0x05, 0x96, 0x00, 0x02, 0xFF, 0x7F, 0, 0, 0]
        );
        assert_eq!(
            &sent[2][5..14],
            &[0x06, 0x96, 0x00, 0x02, 0xFF, 0x7F, 0, 0, 0]
        );
        // Ring: channel 7, speed 0x72, direction bit set, mode byte 0x05, full brightness
        assert_eq!(
            &sent[4][5..14],
            &[0x07, 0x72, 0x01, 0x05, 0xFF, 0xFF, 0, 0, 0]
        );
    }

    #[test]
    fn random_chase_uses_colour_cycle_and_flag() {
        let packets = Arc::new(Mutex::new(Vec::new()));
        let mut device = device(&packets);
        let index = mode_index("Chase");
        let settings = ModeSettings {
            color_mode: ColorMode::Random,
            speed: 2,
            ..modes()[index].defaults.clone()
        };
        device.set_mode(index, &settings, &[]).unwrap();

        let sent = packets.lock().unwrap();
        assert_eq!(
            &sent[1][5..14],
            &[0x05, 0x80, 0x80, 0x02, 0xFF, 0xFF, 0, 0, 0]
        );
        assert_eq!(
            &sent[4][5..14],
            &[0x09, 0x6E, 0x80, 0xC3, 0xFF, 0xFF, 0, 0, 0]
        );

        // Chase with its own colours is a static fan and logo
        sent.len();
        drop(sent);
        packets.lock().unwrap().clear();
        let settings = ModeSettings {
            colors: vec![Rgb::WHITE; 3],
            ..modes()[index].defaults.clone()
        };
        device.set_mode(index, &settings, &[]).unwrap();
        let sent = packets.lock().unwrap();
        assert_eq!(
            &sent[1][5..14],
            &[0x05, 0xFF, 0x00, 0x01, 0xFF, 0xFF, 255, 255, 255]
        );
    }

    #[test]
    fn direct_mode_is_set_colors() {
        let packets = Arc::new(Mutex::new(Vec::new()));
        let mut device = device(&packets);
        let colors = [Rgb::new(9, 8, 7); LED_COUNT];
        let direct = modes()[0].defaults.clone();
        device.set_mode(0, &direct, &colors).unwrap();

        let sent = packets.lock().unwrap();
        assert_eq!(sent.len(), 4);
        assert_eq!(sent[0], enable_packet(true));
        assert_eq!(sent[1], apply_packet());
        assert_eq!(&sent[2][1..4], &[0xC0, 0x01, 0x02]);
        assert!(device.set_mode(99, &direct, &colors).is_err());
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors: Vec<Rgb> = (0..LED_COUNT as u8)
            .map(|led| Rgb::new(led, 2 * led, 3 * led))
            .collect();
        let packets = Arc::new(Mutex::new(Vec::new()));
        let mut fresh = device(&packets);

        fresh.set_colors(&colors).unwrap();
        let expected: Vec<Packet> = std::mem::take(&mut *packets.lock().unwrap());

        // A new instance (another process) enables direct control first
        assert_eq!(expected[0], enable_packet(true));
        assert_eq!(expected[1], apply_packet());

        let effects = modes()
            .into_iter()
            .enumerate()
            .filter(|(_, mode)| mode.value != u32::from(CHANNEL_DIRECT));

        for (index, mode) in effects {
            let packets = Arc::new(Mutex::new(Vec::new()));
            let mut device = device(&packets);

            // The same instance had direct control before the effect
            device.set_colors(&colors).unwrap();
            device.set_mode(index, &mode.defaults, &colors).unwrap();
            packets.lock().unwrap().clear();
            device.set_colors(&colors).unwrap();

            assert_eq!(*packets.lock().unwrap(), expected, "after {}", mode.name);
        }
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
