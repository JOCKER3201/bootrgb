// SPDX-License-Identifier: GPL-2.0-or-later
//
//! NZXT Kraken X2 series (X42/X52/X62/X72, vendor id 0x1E71, product id
//! 0x170E) and Kraken M2 (0x1715) AIO coolers: the logo and the 8-LED ring.
//!
//! Ported from OpenRGB 1.1 `Controllers/NZXTKrakenController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `NZXTKrakenController::UpdateEffect`/`SendEffect` and the Direct mode of
//! `RGBController_NZXTKraken`.
//!
//! Matching is OpenRGB's `REGISTER_HID_DETECTOR` for both product ids (vendor
//! and product id only, any hidraw node).
//!
//! Layout: zone `Logo` (1 LED) and zone `Ring` (8 LEDs). `set_colors` sends
//! OpenRGB's Direct ("Fixed") update, one 64-byte output report on the Sync
//! channel carrying all nine colours:
//!
//! ```text
//! 02 4c <channel 00> <mode 00 fixed> <speed 02> <9 x RGB>
//! ```
//!
//! The logo LED is wired with red and green swapped, so its colour goes out
//! as G, R, B (OpenRGB `ToLogoColor`).
//!
//! Lighting modes: the twelve modes of `RGBController_NZXTKraken` (`Direct`,
//! `Fading`, `Spectrum Cycle`, `Marquee`, `Cover Marquee`, `Alternating`,
//! `Pulse`, `Breathing`, `Thai Chi`, `Water Cooler`, `Loading`, `Wings`)
//! with OpenRGB's flags, ranges and initial settings (the initial mode
//! colours are black, as in OpenRGB). The device has no zone modes.
//! `set_mode` is `DeviceUpdateMode()` = `DeviceUpdateLEDs()`:
//!
//! - modes the logo LED can run (Fixed, Fading, Spectrum, Breathing, Pulse)
//!   go out on the Sync channel (`UpdateChannel(SYNC, -1, mode)`);
//! - every other mode goes out as two channels: the logo shows Direct (the
//!   Fixed effect with the logo's own colour, channel 1), the ring runs the
//!   mode (channel 2).
//!
//! Each channel update is one report per colour group: per-LED colour mode
//! sends one report with the LED colours, mode colours send one report per
//! colour (every LED of the channel carrying that colour, the colour index
//! in bits 5.. of byte 4), and modes without colours send one report
//! without colour data. The effect packet is
//!
//! ```text
//! 02 4c <channel | 0x10 if direction Left> <mode> <speed | colour index << 5> <9 x RGB>
//! ```
//!
//! and the logo LED's red and green stay swapped on every channel except
//! the ring. Speed is the mode's speed (0 slowest to 4 fastest) or 2 for
//! modes without one. Nothing is stored in the cooler (OpenRGB: no save).
//!
//! Detection only opens the node and sends nothing. OpenRGB's constructor
//! additionally reads one status report to show the firmware version; that
//! read is skipped (it blocks until the cooler's next report and nothing in
//! bootrgb shows the version). The cooler does not store the Fixed colours.

use std::io;
use std::path::Path;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const NZXT_VID: u16 = 0x1E71;
const KRAKEN_X2_PID: u16 = 0x170E;
const KRAKEN_M2_PID: u16 = 0x1715;

const DRIVER_NAME: &str = "nzxt_kraken";
const VENDOR: &str = "NZXT";

const PACKET_LEN: usize = 64;
const LOGO_LEDS: usize = 1;
const RING_LEDS: usize = 8;
const TOTAL_LEDS: usize = LOGO_LEDS + RING_LEDS;

/// `NZXT_KRAKEN_CHANNEL_SYNC`: logo and ring together.
const CHANNEL_SYNC: u8 = 0x00;
/// `NZXT_KRAKEN_CHANNEL_LOGO`.
const CHANNEL_LOGO: u8 = 0x01;
/// `NZXT_KRAKEN_CHANNEL_RING`.
const CHANNEL_RING: u8 = 0x02;

/// `NZXT_KRAKEN_MODE_*`.
const MODE_FIXED: u8 = 0x00;
const MODE_FADING: u8 = 0x01;
const MODE_SPECTRUM: u8 = 0x02;
const MODE_MARQUEE: u8 = 0x03;
const MODE_COVER_MARQUEE: u8 = 0x04;
const MODE_ALTERNATING: u8 = 0x05;
const MODE_BREATHING: u8 = 0x06;
const MODE_PULSE: u8 = 0x07;
const MODE_TAI_CHI: u8 = 0x08;
const MODE_WATER_COOLER: u8 = 0x09;
const MODE_LOADING: u8 = 0x0A;
const MODE_WINGS: u8 = 0x0C;

/// `NZXT_KRAKEN_SPEED_SLOWEST` and `NZXT_KRAKEN_SPEED_FASTEST`.
const SPEED_SLOWEST: u32 = 0x00;
const SPEED_FASTEST: u32 = 0x04;
/// `NZXT_KRAKEN_SPEED_NORMAL`, what OpenRGB sends for modes without speed.
const SPEED_NORMAL: u8 = 0x02;

/// `logo_modes`: the modes the logo LED can run itself.
const LOGO_MODES: [u8; 5] = [
    MODE_FIXED,
    MODE_FADING,
    MODE_SPECTRUM,
    MODE_BREATHING,
    MODE_PULSE,
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(NzxtKraken)]
}

/// The registered detector name of a product id.
fn product_name(product_id: u16) -> Option<&'static str> {
    match product_id {
        KRAKEN_X2_PID => Some("NZXT Kraken X2"),
        KRAKEN_M2_PID => Some("NZXT Kraken M2"),
        _ => None,
    }
}

fn is_kraken(info: &HidDeviceInfo) -> bool {
    info.vendor_id == NZXT_VID && product_name(info.product_id).is_some()
}

/// Where packets go; the hidraw node, or a recorder in tests.
trait Output: Send {
    fn send(&mut self, packet: &[u8]) -> io::Result<usize>;
}

impl Output for HidDevice {
    fn send(&mut self, packet: &[u8]) -> io::Result<usize> {
        self.write(packet)
    }
}

/// OpenRGB `UpdateEffect` + `SendEffect`: one effect report. `colors` are
/// in LED order of the channel (the first one is the logo LED on every
/// channel but the ring); missing ones stay black, extra ones are ignored.
/// `left` is the direction bit, `index` the colour index of `cis`.
fn effect_packet(
    channel: u8,
    mode: u8,
    left: bool,
    speed: u8,
    index: usize,
    colors: &[Rgb],
) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];

    packet[0x00] = 0x02;
    packet[0x01] = 0x4C;
    packet[0x02] = channel | if left { 1 << 4 } else { 0 };
    packet[0x03] = mode;
    packet[0x04] = speed | ((index as u8) << 5);

    for (led, color) in colors.iter().take(TOTAL_LEDS).enumerate() {
        let offset = 0x05 + led * 3;
        let (first, second) = if led == 0 && channel != CHANNEL_RING {
            // The logo LED has red and green swapped
            (color.g, color.r)
        } else {
            (color.r, color.g)
        };

        packet[offset] = first;
        packet[offset + 1] = second;
        packet[offset + 2] = color.b;
    }

    packet
}

/// OpenRGB `SendEffect` for the Fixed mode on the Sync channel. `colors`
/// are in LED order (logo first); missing ones stay black, extra ones are
/// ignored.
fn fixed_packet(colors: &[Rgb]) -> [u8; PACKET_LEN] {
    effect_packet(CHANNEL_SYNC, MODE_FIXED, false, SPEED_NORMAL, 0, colors)
}

/// The modes of `RGBController_NZXTKraken`, in its order.
fn kraken_modes() -> Vec<ModeInfo> {
    let speed =
        |mode: ModeInfo| mode.with_speed(SPEED_SLOWEST, SPEED_FASTEST, u32::from(SPEED_NORMAL));
    let black = |count: usize| vec![Rgb::BLACK; count];

    vec![
        ModeInfo::new("Direct", u32::from(MODE_FIXED)).with_per_led_colors(),
        speed(ModeInfo::new("Fading", u32::from(MODE_FADING))).with_mode_colors(2, 8, &black(2)),
        speed(ModeInfo::new("Spectrum Cycle", u32::from(MODE_SPECTRUM)))
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Right),
        speed(ModeInfo::new("Marquee", u32::from(MODE_MARQUEE)))
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Right)
            .with_mode_colors(1, 1, &black(1)),
        speed(ModeInfo::new(
            "Cover Marquee",
            u32::from(MODE_COVER_MARQUEE),
        ))
        .with_directions(ModeFlags::DIRECTION_LR, Direction::Right)
        .with_mode_colors(1, 8, &black(2)),
        speed(ModeInfo::new("Alternating", u32::from(MODE_ALTERNATING)))
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Right)
            .with_mode_colors(2, 2, &black(2)),
        speed(ModeInfo::new("Pulse", u32::from(MODE_PULSE))).with_mode_colors(1, 8, &black(1)),
        speed(ModeInfo::new("Breathing", u32::from(MODE_BREATHING)))
            .with_mode_colors(1, 8, &black(1))
            .with_per_led_colors()
            .with_color_mode(ColorMode::ModeSpecific),
        speed(ModeInfo::new("Thai Chi", u32::from(MODE_TAI_CHI))).with_mode_colors(2, 2, &black(2)),
        speed(ModeInfo::new("Water Cooler", u32::from(MODE_WATER_COOLER))),
        ModeInfo::new("Loading", u32::from(MODE_LOADING)).with_mode_colors(1, 1, &black(1)),
        speed(ModeInfo::new("Wings", u32::from(MODE_WINGS))).with_mode_colors(1, 1, &black(1)),
    ]
}

/// `UpdateChannel` of `RGBController_NZXTKraken`: the reports of one
/// channel running `mode`. `led_colors` are the per-LED colours of the
/// channel's zone (`GetColors`), `length` the number of LEDs on it.
fn channel_packets(
    channel: u8,
    length: usize,
    led_colors: &[Rgb],
    mode: &ModeInfo,
    settings: &ModeSettings,
) -> Vec<[u8; PACKET_LEN]> {
    let value = mode.value as u8;
    let left = mode.has(ModeFlags::DIRECTION_LR) && settings.direction == Direction::Left;
    let speed = if mode.has_speed() {
        settings.speed as u8
    } else {
        SPEED_NORMAL
    };
    let groups: Vec<Vec<Rgb>> = match settings.color_mode {
        ColorMode::None => vec![Vec::new()],
        ColorMode::PerLed => vec![led_colors.to_vec()],
        ColorMode::ModeSpecific => settings
            .colors
            .iter()
            .map(|color| vec![*color; length])
            .collect(),
        // OpenRGB's `GetColors` has no branch for random colours
        ColorMode::Random => Vec::new(),
    };

    groups
        .iter()
        .enumerate()
        .map(|(index, colors)| effect_packet(channel, value, left, speed, index, colors))
        .collect()
}

/// One id per node; a second node with the same base id gets `#2`, ...
fn assign_ids<'a>(nodes: &[&'a HidDeviceInfo]) -> Vec<(&'a HidDeviceInfo, String)> {
    let mut result: Vec<(&HidDeviceInfo, String)> = Vec::new();

    for node in nodes {
        let base = node.stable_id();
        let prefix = format!("{base}#");
        let taken = result
            .iter()
            .filter(|(_, id)| *id == base || id.starts_with(&prefix))
            .count();
        let id = if taken == 0 {
            base
        } else {
            format!("{base}#{}", taken + 1)
        };

        result.push((node, id));
    }

    result
}

fn make_info(id: String, name: &str, node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id,
        name: name.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Cooler,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![
            ZoneInfo::fixed("Logo", LOGO_LEDS),
            ZoneInfo::fixed("Ring", RING_LEDS),
        ],
    }
}

struct Kraken<T: Output> {
    info: DeviceInfo,
    output: T,
}

impl<T: Output> Kraken<T> {
    fn send_packet(&mut self, packet: &[u8; PACKET_LEN]) -> Result<(), Error> {
        let written = self
            .output
            .send(packet)
            .map_err(|err| Error::io("NZXT Kraken write", err))?;

        if written == PACKET_LEN {
            Ok(())
        } else {
            Err(Error::protocol(format!(
                "short write to the NZXT Kraken ({written}/{PACKET_LEN} bytes)"
            )))
        }
    }
}

impl<T: Output> Device for Kraken<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.send_packet(&fixed_packet(colors))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        kraken_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = kraken_modes();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported("no such mode"))?;

        if mode.value == u32::from(MODE_FIXED) {
            return self.set_colors(colors);
        }

        let logo = &colors[..colors.len().min(LOGO_LEDS)];
        let ring = colors.get(LOGO_LEDS..).unwrap_or(&[]);
        let ring = &ring[..ring.len().min(RING_LEDS)];
        let packets = if LOGO_MODES.contains(&(mode.value as u8)) {
            channel_packets(CHANNEL_SYNC, TOTAL_LEDS, colors, mode, settings)
        } else {
            // The logo keeps the Direct mode, the ring runs the effect
            let direct = &modes[0];
            let mut packets =
                channel_packets(CHANNEL_LOGO, LOGO_LEDS, logo, direct, &direct.defaults);

            packets.extend(channel_packets(
                CHANNEL_RING,
                RING_LEDS,
                ring,
                mode,
                settings,
            ));
            packets
        };

        for packet in &packets {
            self.send_packet(packet)?;
        }

        Ok(())
    }
}

struct NzxtKraken;

impl Driver for NzxtKraken {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_kraken(info))
            .cloned()
            .collect();
        let refs: Vec<&HidDeviceInfo> = candidates.iter().collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, id) in assign_ids(&refs) {
            let path = node.path.display().to_string();
            let Some(name) = product_name(node.product_id) else {
                continue;
            };

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(output) => {
                    ctx.log(format!("{name} at {path}"));
                    devices.push(Box::new(Kraken {
                        info: make_info(id, name, node),
                        output,
                    }));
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

fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.description != "NZXT Kraken X42/X52/X62/X72/M22" {
        return None;
    }

    let path = Path::new(controller.hid_path()?);
    let candidates: Vec<&HidDeviceInfo> = nodes.iter().filter(|node| is_kraken(node)).collect();
    let (_, id) = assign_ids(&candidates)
        .into_iter()
        .find(|(node, _)| node.path == path)?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(id, controller.name.clone(), colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::BUS_USB;
    use crate::mode::{check_modes, ModeChoice};
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    #[derive(Clone, Default)]
    struct Recorder {
        sent: Arc<Mutex<Vec<Vec<u8>>>>,
    }

    impl Output for Recorder {
        fn send(&mut self, packet: &[u8]) -> io::Result<usize> {
            self.sent.lock().unwrap().push(packet.to_vec());
            Ok(packet.len())
        }
    }

    fn node(path: &str, product_id: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: NZXT_VID,
            product_id,
            interface_number: Some(0),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-2/input0".into(),
            usages: Vec::new(),
        }
    }

    #[test]
    fn fixed_packet_layout_and_logo_swap() {
        let mut colors = vec![Rgb::new(0x11, 0x22, 0x33)];
        colors.extend((1..=8).map(|i| Rgb::new(i, 0x80 + i, 0xF0 + i)));
        let packet = fixed_packet(&colors);

        assert_eq!(&packet[..5], &[0x02, 0x4C, 0x00, 0x00, 0x02]);
        // Logo: red and green swapped
        assert_eq!(&packet[5..8], &[0x22, 0x11, 0x33]);
        // Ring: plain RGB
        assert_eq!(&packet[8..11], &[1, 0x81, 0xF1]);
        assert_eq!(&packet[29..32], &[8, 0x88, 0xF8]);
        assert!(packet[32..].iter().all(|&b| b == 0));
    }

    #[test]
    fn short_and_long_color_lists_are_safe() {
        let packet = fixed_packet(&[Rgb::new(1, 2, 3)]);
        assert_eq!(&packet[5..8], &[2, 1, 3]);
        assert!(packet[8..].iter().all(|&b| b == 0));

        let long = vec![Rgb::WHITE; 20];
        let packet = fixed_packet(&long);
        assert!(packet[32..].iter().all(|&b| b == 0));
        assert_eq!(packet.len(), PACKET_LEN);
    }

    #[test]
    fn detects_both_products() {
        assert!(is_kraken(&node("/dev/hidraw1", KRAKEN_X2_PID)));
        assert!(is_kraken(&node("/dev/hidraw1", KRAKEN_M2_PID)));
        assert!(!is_kraken(&node("/dev/hidraw1", 0x170F)));
        assert_eq!(product_name(KRAKEN_X2_PID), Some("NZXT Kraken X2"));
        assert_eq!(product_name(KRAKEN_M2_PID), Some("NZXT Kraken M2"));

        let mut other_vendor = node("/dev/hidraw1", KRAKEN_X2_PID);
        other_vendor.vendor_id = 0x1E70;
        assert!(!is_kraken(&other_vendor));
    }

    #[test]
    fn device_sends_one_packet() {
        let recorder = Recorder::default();
        let sent = Arc::clone(&recorder.sent);
        let info = make_info(
            "x".into(),
            "NZXT Kraken X2",
            &node("/dev/hidraw1", KRAKEN_X2_PID),
        );
        let mut kraken = Kraken {
            info,
            output: recorder,
        };

        assert_eq!(kraken.info().led_count(), TOTAL_LEDS);
        kraken.set_colors(&[Rgb::new(1, 2, 3); TOTAL_LEDS]).unwrap();

        let sent = sent.lock().unwrap();
        assert_eq!(sent.len(), 1);
        assert_eq!(sent[0].len(), PACKET_LEN);
    }

    type Sent = Arc<Mutex<Vec<Vec<u8>>>>;

    fn kraken() -> (Kraken<Recorder>, Sent) {
        let recorder = Recorder::default();
        let sent = Arc::clone(&recorder.sent);
        let info = make_info(
            "x".into(),
            "NZXT Kraken X2",
            &node("/dev/hidraw1", KRAKEN_X2_PID),
        );

        (
            Kraken {
                info,
                output: recorder,
            },
            sent,
        )
    }

    /// Nine colours: the logo is (0x11, 0x22, 0x33), ring LED `i` is
    /// (i, 0x40 + i, 0x80 + i).
    fn led_colors() -> Vec<Rgb> {
        let mut colors = vec![Rgb::new(0x11, 0x22, 0x33)];
        colors.extend((1..=8).map(|i| Rgb::new(i, 0x40 + i, 0x80 + i)));
        colors
    }

    fn run(index: usize, choice: &ModeChoice) -> Vec<Vec<u8>> {
        let (mut device, sent) = kraken();
        let modes = device.modes();
        let settings = modes[index].settings(choice);

        device.set_mode(index, &settings, &led_colors()).unwrap();
        let sent = sent.lock().unwrap().clone();
        sent
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let (mut fresh, fresh_sent) = kraken();
        fresh.set_colors(&led_colors()).unwrap();
        let fresh_sent = fresh_sent.lock().unwrap().clone();

        // A sync-channel mode and a logo-plus-ring mode
        for name in ["Breathing", "Thai Chi"] {
            let (mut device, sent) = kraken();
            let modes = device.modes();
            let index = modes.iter().position(|mode| mode.name == name).unwrap();
            let settings = modes[index].defaults.clone();

            device.set_mode(index, &settings, &led_colors()).unwrap();
            sent.lock().unwrap().clear();
            device.set_colors(&led_colors()).unwrap();

            // One Fixed report on the sync channel
            let sent = sent.lock().unwrap();
            assert_eq!(*sent, fresh_sent, "{name}");
            assert_eq!(&sent[0][..4], &[0x02, 0x4C, CHANNEL_SYNC, MODE_FIXED]);
        }
    }

    #[test]
    fn mode_list_follows_openrgb() {
        let modes = kraken_modes();
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(
            names,
            [
                "Direct",
                "Fading",
                "Spectrum Cycle",
                "Marquee",
                "Cover Marquee",
                "Alternating",
                "Pulse",
                "Breathing",
                "Thai Chi",
                "Water Cooler",
                "Loading",
                "Wings"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0, 1, 2, 3, 4, 5, 7, 6, 8, 9, 10, 12]);

        let direct = &modes[0];
        assert_eq!(direct.defaults.color_mode, ColorMode::PerLed);
        assert!(!direct.has_speed());

        let fading = &modes[1];
        assert_eq!((fading.speed_min, fading.speed_max), (0, 4));
        assert_eq!(fading.defaults.speed, 2);
        assert_eq!((fading.colors_min, fading.colors_max), (2, 8));
        assert_eq!(fading.defaults.colors, [Rgb::BLACK; 2]);
        assert_eq!(fading.defaults.color_mode, ColorMode::ModeSpecific);

        let spectrum = &modes[2];
        assert_eq!(spectrum.directions(), [Direction::Left, Direction::Right]);
        assert_eq!(spectrum.defaults.direction, Direction::Right);
        assert_eq!(spectrum.color_modes(), [ColorMode::None]);

        let breathing = &modes[7];
        assert_eq!(
            breathing.color_modes(),
            [ColorMode::PerLed, ColorMode::ModeSpecific]
        );
        assert_eq!(breathing.defaults.color_mode, ColorMode::ModeSpecific);

        let loading = &modes[10];
        assert!(!loading.has_speed());
        assert_eq!((loading.colors_min, loading.colors_max), (1, 1));
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn direct_mode_is_the_fixed_update() {
        let sent = run(0, &ModeChoice::new("Direct"));

        assert_eq!(sent, [fixed_packet(&led_colors()).to_vec()]);
    }

    #[test]
    fn spectrum_cycle_uses_the_sync_channel() {
        let sent = run(
            2,
            &ModeChoice {
                speed: Some(4),
                direction: Some(Direction::Left),
                ..ModeChoice::new("Spectrum Cycle")
            },
        );

        assert_eq!(sent.len(), 1);
        assert_eq!(&sent[0][..5], &[0x02, 0x4C, 0x10, 0x02, 0x04]);
        assert!(sent[0][5..].iter().all(|&b| b == 0));

        let right = run(2, &ModeChoice::new("Spectrum Cycle"));
        assert_eq!(&right[0][..5], &[0x02, 0x4C, 0x00, 0x02, 0x02]);
    }

    #[test]
    fn fading_sends_one_report_per_colour() {
        let sent = run(
            1,
            &ModeChoice {
                speed: Some(3),
                colors: Some(vec![
                    Rgb::new(0xFF, 0x00, 0x10),
                    Rgb::new(0x00, 0xFF, 0x20),
                    Rgb::new(0x00, 0x00, 0xFF),
                ]),
                ..ModeChoice::new("Fading")
            },
        );

        assert_eq!(sent.len(), 3);
        for (index, packet) in sent.iter().enumerate() {
            // Sync channel, mode 1, speed 3, colour index in bits 5..
            assert_eq!(&packet[..4], &[0x02, 0x4C, 0x00, 0x01]);
            assert_eq!(packet[4], 3 | ((index as u8) << 5));
        }
        // Logo LED: red and green swapped; the other eight: plain RGB
        assert_eq!(&sent[0][5..8], &[0x00, 0xFF, 0x10]);
        assert_eq!(&sent[0][8..11], &[0xFF, 0x00, 0x10]);
        assert_eq!(&sent[0][29..32], &[0xFF, 0x00, 0x10]);
        assert_eq!(&sent[1][5..8], &[0xFF, 0x00, 0x20]);
        assert_eq!(&sent[2][5..8], &[0x00, 0x00, 0xFF]);
        assert!(sent[0][32..].iter().all(|&b| b == 0));
    }

    #[test]
    fn marquee_splits_logo_and_ring() {
        let sent = run(
            3,
            &ModeChoice {
                speed: Some(1),
                direction: Some(Direction::Left),
                colors: Some(vec![Rgb::new(1, 2, 3)]),
                ..ModeChoice::new("Marquee")
            },
        );

        assert_eq!(sent.len(), 2);

        // Logo: Fixed with the logo LED's own colour, swapped
        assert_eq!(&sent[0][..5], &[0x02, 0x4C, 0x01, 0x00, 0x02]);
        assert_eq!(&sent[0][5..8], &[0x22, 0x11, 0x33]);
        assert!(sent[0][8..].iter().all(|&b| b == 0));

        // Ring: mode 3, direction bit, speed 1, eight copies, no swap
        assert_eq!(&sent[1][..5], &[0x02, 0x4C, 0x12, 0x03, 0x01]);
        for led in 0..8 {
            let offset = 5 + led * 3;
            assert_eq!(&sent[1][offset..offset + 3], &[1, 2, 3]);
        }
        assert!(sent[1][29..].iter().all(|&b| b == 0));
    }

    #[test]
    fn water_cooler_ring_has_no_colours() {
        let sent = run(9, &ModeChoice::new("Water Cooler"));

        assert_eq!(sent.len(), 2);
        assert_eq!(&sent[0][..5], &[0x02, 0x4C, 0x01, 0x00, 0x02]);
        assert_eq!(&sent[1][..5], &[0x02, 0x4C, 0x02, 0x09, 0x02]);
        assert!(sent[1][5..].iter().all(|&b| b == 0));
    }

    #[test]
    fn loading_without_speed_sends_the_normal_speed() {
        let sent = run(
            10,
            &ModeChoice {
                speed: Some(4),
                colors: Some(vec![Rgb::new(9, 8, 7)]),
                ..ModeChoice::new("Loading")
            },
        );

        assert_eq!(sent.len(), 2);
        assert_eq!(&sent[1][..5], &[0x02, 0x4C, 0x02, 0x0A, 0x02]);
        assert_eq!(&sent[1][5..8], &[9, 8, 7]);
    }

    #[test]
    fn breathing_per_led_sends_every_colour_on_sync() {
        let sent = run(
            7,
            &ModeChoice {
                color_mode: Some(ColorMode::PerLed),
                ..ModeChoice::new("Breathing")
            },
        );

        assert_eq!(sent.len(), 1);
        assert_eq!(&sent[0][..5], &[0x02, 0x4C, 0x00, 0x06, 0x02]);
        assert_eq!(&sent[0][5..8], &[0x22, 0x11, 0x33]);
        assert_eq!(&sent[0][8..11], &[1, 0x41, 0x81]);
        assert_eq!(&sent[0][29..32], &[8, 0x48, 0x88]);

        let specific = run(
            7,
            &ModeChoice {
                colors: Some(vec![Rgb::new(5, 6, 7), Rgb::new(8, 9, 10)]),
                ..ModeChoice::new("Breathing")
            },
        );
        assert_eq!(specific.len(), 2);
        assert_eq!(specific[1][4], 0x02 | (1 << 5));
        assert_eq!(&specific[1][5..8], &[9, 8, 10]);
    }

    #[test]
    fn invalid_mode_index_is_refused() {
        let (mut device, sent) = kraken();

        assert!(device
            .set_mode(99, &ModeSettings::default(), &led_colors())
            .is_err());
        assert!(sent.lock().unwrap().is_empty());
    }

    #[test]
    fn import_resolves_the_node() {
        let nodes = vec![node("/dev/hidraw1", KRAKEN_X2_PID)];
        let controller = OpenRgbController {
            name: "NZXT Kraken X2".into(),
            vendor: "NZXT".into(),
            description: "NZXT Kraken X42/X52/X62/X72/M22".into(),
            location: "HID: /dev/hidraw1".into(),
            colors: vec![Rgb::new(1, 2, 3); TOTAL_LEDS],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &nodes).unwrap();

        assert_eq!(config.id, "hid:1e71:170e:usb-0000:0d:00.0-2");
        assert_eq!(config.colors.len(), TOTAL_LEDS);

        let elsewhere = OpenRgbController {
            location: "HID: /dev/hidraw9".into(),
            ..controller
        };
        assert!(import_with(&elsewhere, &nodes).is_none());
    }
}
