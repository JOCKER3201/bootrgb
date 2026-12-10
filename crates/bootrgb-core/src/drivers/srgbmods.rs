// SPDX-License-Identifier: GPL-2.0-or-later
//
//! SRGBmods addressable LED controllers: the Raspberry Pi Pico LED
//! Controller (2 channels, up to 512 LEDs each) and the LED Controller v1
//! (1 channel, up to 800 LEDs).
//!
//! Ported from OpenRGB release 1.1, `Controllers/SRGBmodsController`
//! (`SRGBmodsControllerDetect`, `SRGBmodsPicoController`,
//! `SRGBmodsLEDControllerV1` and their RGB controllers). Two drivers:
//! `srgbmods_pico` and `srgbmods_led_controller_v1`.
//!
//! # Detection
//!
//! OpenRGB registers `REGISTER_HID_DETECTOR(16D0, 1123)` ("SRGBmods Pico LED
//! Controller") and `REGISTER_HID_DETECTOR(16D0, 1205)` ("SRGBMods LED
//! Controller v1"), any interface and usage. Both call one function that
//! opens the node and tells the controllers apart by the USB product string,
//! because the Pico id is reused by other Pico projects: `SRGBmods Pico LED
//! Controller` or `Pico LED Controller` is a Pico controller, `LED Controller
//! v1` is the v1 controller, anything else is ignored. The same is done
//! here, for either product id, using the product string of the hidraw
//! enumeration; no report is read or written during detection.
//!
//! # Zones
//!
//! The controllers do not report their strips. Every channel is a resizable
//! zone "Addressable RGB Header N" that starts with 0 LEDs; set the LED
//! counts in the configuration (`zone_sizes`) or with `resize_zone`.
//! Resizing writes nothing to the device.
//!
//! # Writing colours
//!
//! Colours go out as OpenRGB's Direct mode: 20 LEDs per 65-byte report
//! (report id 0), channels in order, channels without LEDs are skipped.
//!
//! - Pico: `00 <packet> <reset=0> <last packet> <channel + 1> R G B ...`.
//! - v1: `00 <packet> <last packet> <reset=0> AA R G B ...`; before the
//!   first colours a configuration packet `00 00 00 00 BB 00 ...` (all
//!   zeros: hardware lighting and colour compression off) selects Direct
//!   mode, followed by OpenRGB's 200 ms pause.
//!
//! # Lighting modes
//!
//! The Pico has only "Direct" (value 0xFFFF), exactly like OpenRGB. The v1
//! has OpenRGB's four modes, in its order: Direct (0xFF, per-LED colours),
//! Rainbow Wave (1, random colours, speed 0x0A..=0xFF default 0x7F,
//! brightness 0..=0xFF default 0xFF), Breathing (4, one colour or random,
//! same speed and brightness) and Static (3, one colour, brightness). The
//! three effects carry OpenRGB's `MODE_FLAG_AUTOMATIC_SAVE`: the firmware
//! keeps them across power cycles on its own. OpenRGB's `DeviceUpdateMode()`
//! sends, for an effect, one configuration packet (`00 00 00 00 BB
//! <enable = 1> 00 00 <mode> <speed> <brightness> R G B 00 00`, then the
//! 200 ms pause); the colour is the mode colour for Breathing and Static
//! and 0 otherwise, and Breathing with random colours uses mode 2
//! (`BREATHING_RANDOM`) instead of 4. Direct sends the all-zero
//! configuration packet again and then the colours.
//!
//! # Pico keepalive
//!
//! The Pico firmware falls back to its built-in lighting if it receives no
//! packet for about 10 seconds. OpenRGB runs a thread that sends an empty
//! packet for channel 2 (`00 00 00 00 02`) every 5 seconds when the last
//! packet is older than one second. This driver does the same, but only
//! after the first colours were sent, and only while the device object
//! lives. A one-shot `bootrgb apply` that exits therefore cannot keep the
//! colours on a Pico: they revert after the process ends. A long-running
//! front end (the GUI, a daemon) keeps them.

use std::io;
use std::sync::mpsc::{self, RecvTimeoutError};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x16D0;
const PRODUCT_ID_PICO: u16 = 0x1123;
const PRODUCT_ID_LED_CONTROLLER_V1: u16 = 0x1205;

const VENDOR: &str = "SRGBmods.net";

/// The Pico's one mode (OpenRGB gives it the value 0xFFFF).
const PICO_MODE_DIRECT: u32 = 0xFFFF;

/// `SRGBMODS_LED_CONTROLLER_V1_MODE_*`.
const V1_MODE_RAINBOW: u32 = 0x01;
const V1_MODE_BREATHING_RANDOM: u32 = 0x02;
const V1_MODE_STATIC: u32 = 0x03;
const V1_MODE_BREATHING_MODE_SPECIFIC: u32 = 0x04;
const V1_MODE_DIRECT: u32 = 0xFF;

/// LEDs per report.
const LEDS_PER_PACKET: usize = 20;
/// Output report length including the report id.
const REPORT_LEN: usize = 65;

/// OpenRGB's keepalive cadence and idle threshold.
const KEEPALIVE_INTERVAL: Duration = Duration::from_secs(5);
const KEEPALIVE_IDLE: Duration = Duration::from_secs(1);

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        Box::new(SrgbDriver {
            variant: Variant::Pico,
        }),
        Box::new(SrgbDriver {
            variant: Variant::LedControllerV1,
        }),
    ]
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Variant {
    Pico,
    LedControllerV1,
}

impl Variant {
    fn driver_name(self) -> &'static str {
        match self {
            Variant::Pico => "srgbmods_pico",
            Variant::LedControllerV1 => "srgbmods_led_controller_v1",
        }
    }

    /// The name OpenRGB's detector registration gives the controller.
    fn device_name(self) -> &'static str {
        match self {
            Variant::Pico => "SRGBmods Pico LED Controller",
            Variant::LedControllerV1 => "SRGBMods LED Controller v1",
        }
    }

    /// USB product strings of this controller.
    fn products(self) -> &'static [&'static str] {
        match self {
            Variant::Pico => &["SRGBmods Pico LED Controller", "Pico LED Controller"],
            Variant::LedControllerV1 => &["LED Controller v1"],
        }
    }

    fn channels(self) -> usize {
        match self {
            Variant::Pico => 2,
            Variant::LedControllerV1 => 1,
        }
    }

    /// Most LEDs per channel (srgbmods.net/picoled, srgbmods.net/lcv1).
    fn max_leds(self) -> usize {
        match self {
            Variant::Pico => 512,
            Variant::LedControllerV1 => 800,
        }
    }

    /// OpenRGB's mode list of the controller, in its order.
    fn mode_list(self) -> Vec<ModeInfo> {
        match self {
            Variant::Pico => vec![ModeInfo::new("Direct", PICO_MODE_DIRECT).with_per_led_colors()],
            Variant::LedControllerV1 => {
                let effect = |mode: ModeInfo| {
                    mode.with_speed(0x0A, 0xFF, 0x7F)
                        .with_brightness(0x00, 0xFF, 0xFF)
                        .with_flags(ModeFlags::AUTOMATIC_SAVE)
                };

                vec![
                    ModeInfo::new("Direct", V1_MODE_DIRECT).with_per_led_colors(),
                    effect(ModeInfo::new("Rainbow Wave", V1_MODE_RAINBOW).with_random_colors()),
                    effect(
                        ModeInfo::new("Breathing", V1_MODE_BREATHING_MODE_SPECIFIC)
                            .with_mode_colors(1, 1, &[Rgb::BLACK])
                            .with_random_colors(),
                    ),
                    ModeInfo::new("Static", V1_MODE_STATIC)
                        .with_mode_colors(1, 1, &[Rgb::BLACK])
                        .with_brightness(0x00, 0xFF, 0xFF)
                        .with_flags(ModeFlags::AUTOMATIC_SAVE),
                ]
            }
        }
    }

    fn zones(self) -> Vec<ZoneInfo> {
        (1..=self.channels())
            .map(|channel| {
                ZoneInfo::resizable(
                    format!("Addressable RGB Header {channel}"),
                    0,
                    0,
                    self.max_leds(),
                )
            })
            .collect()
    }
}

fn is_supported(info: &HidDeviceInfo, variant: Variant) -> bool {
    (info.matches(VENDOR_ID, PRODUCT_ID_PICO)
        || info.matches(VENDOR_ID, PRODUCT_ID_LED_CONTROLLER_V1))
        && variant.products().contains(&info.product.trim())
}

/// Colour bytes of one report, from offset 5.
fn put_colors(report: &mut [u8; REPORT_LEN], colors: &[Rgb]) {
    for (index, color) in colors.iter().enumerate() {
        report[5 + index * 3] = color.r;
        report[6 + index * 3] = color.g;
        report[7 + index * 3] = color.b;
    }
}

/// `SRGBmodsPicoController::SendPacket`.
fn pico_report(
    channel: u8,
    packet: u8,
    last_packet: u8,
    reset: bool,
    colors: &[Rgb],
) -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];

    report[1] = packet;
    report[2] = u8::from(reset);
    report[3] = last_packet;
    report[4] = channel.wrapping_add(1);
    put_colors(&mut report, colors);
    report
}

/// `SRGBmodsLEDControllerV1::SendPacket`.
fn v1_report(packet: u8, last_packet: u8, reset: bool, colors: &[Rgb]) -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];

    report[1] = packet;
    report[2] = last_packet;
    report[3] = u8::from(reset);
    report[4] = 0xAA;
    put_colors(&mut report, colors);
    report
}

/// `SRGBmodsLEDControllerV1::SendConfiguration`.
#[allow(clippy::too_many_arguments)]
fn v1_config_report(
    reset: bool,
    effect_enable: u8,
    effect_mode: u8,
    effect_speed: u8,
    effect_brightness: u8,
    effect_color: Rgb,
    status_led_enable: u8,
    color_compression_enable: u8,
) -> [u8; REPORT_LEN] {
    let mut report = [0u8; REPORT_LEN];

    report[3] = u8::from(reset);
    report[4] = 0xBB;
    report[5] = effect_enable;
    report[8] = effect_mode;
    report[9] = effect_speed;
    report[10] = effect_brightness;
    report[11] = effect_color.r;
    report[12] = effect_color.g;
    report[13] = effect_color.b;
    report[14] = status_led_enable;
    report[15] = color_compression_enable;
    report
}

/// `SetDirect()`: hardware lighting and colour compression off.
fn v1_direct_report() -> [u8; REPORT_LEN] {
    v1_config_report(false, 0, 0, 0, 0, Rgb::BLACK, 0, 0)
}

/// `SetConfiguration()`: a hardware effect of the v1 controller, with
/// hardware lighting enabled and colour compression and the status LED off.
fn v1_effect_report(mode: u8, speed: u8, brightness: u8, color: Rgb) -> [u8; REPORT_LEN] {
    v1_config_report(false, 1, mode, speed, brightness, color, 0, 0)
}

/// The reports that carry `colors` of one channel, in order.
fn color_reports(variant: Variant, channel: usize, colors: &[Rgb]) -> Vec<[u8; REPORT_LEN]> {
    let packets = colors.len().div_ceil(LEDS_PER_PACKET);

    colors
        .chunks(LEDS_PER_PACKET)
        .enumerate()
        .map(|(index, chunk)| {
            let (packet, last) = ((index + 1) as u8, packets as u8);

            match variant {
                Variant::Pico => pico_report(channel as u8, packet, last, false, chunk),
                Variant::LedControllerV1 => v1_report(packet, last, false, chunk),
            }
        })
        .collect()
}

/// Where reports go; hidraw in production, a script in tests.
trait Sink: Send {
    fn write_report(&mut self, report: &[u8]) -> io::Result<()>;

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

impl Sink for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<()> {
        self.write(report).map(|_| ())
    }
}

/// The open device, shared with the keepalive thread.
struct Link {
    sink: Box<dyn Sink>,
    last_commit: Instant,
}

impl Link {
    fn write(&mut self, report: &[u8]) -> Result<(), Error> {
        self.last_commit = Instant::now();
        self.sink
            .write_report(report)
            .map_err(|source| Error::io("writing an SRGBmods report", source))
    }
}

fn lock(link: &Mutex<Link>) -> MutexGuard<'_, Link> {
    link.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// The Pico keepalive thread; stops when dropped.
struct Keepalive {
    stop: Option<mpsc::Sender<()>>,
    handle: Option<JoinHandle<()>>,
}

impl Keepalive {
    fn start(link: Arc<Mutex<Link>>, interval: Duration, idle: Duration) -> Keepalive {
        let (stop, receiver) = mpsc::channel::<()>();
        let handle = thread::spawn(move || {
            while let Err(RecvTimeoutError::Timeout) = receiver.recv_timeout(interval) {
                let mut link = lock(&link);

                if link.last_commit.elapsed() > idle {
                    // OpenRGB: SendPacket(1, 0, 0, false, NULL, 0)
                    let _ = link.write(&pico_report(1, 0, 0, false, &[]));
                }
            }
        });

        Keepalive {
            stop: Some(stop),
            handle: Some(handle),
        }
    }
}

impl Drop for Keepalive {
    fn drop(&mut self) {
        drop(self.stop.take());

        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

struct SrgbDriver {
    variant: Variant,
}

impl Driver for SrgbDriver {
    fn name(&self) -> &'static str {
        self.variant.driver_name()
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_supported(info, self.variant))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let sink = match info.open() {
                Ok(sink) => sink,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let base_id = info.stable_id();
            let taken = devices
                .iter()
                .filter(|device| {
                    device.info().id == base_id
                        || device.info().id.starts_with(&format!("{base_id}#"))
                })
                .count();
            let id = if taken == 0 {
                base_id
            } else {
                format!("{base_id}#{}", taken + 1)
            };

            devices.push(Box::new(SrgbDevice::new(
                self.variant,
                id,
                info.location(),
                Box::new(sink),
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(self.variant, controller, &hid::enumerate())
    }
}

fn import_with(
    variant: Variant,
    controller: &OpenRgbController,
    nodes: &[HidDeviceInfo],
) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.name != variant.device_name() {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_supported(node, variant))?;
    let zone_sizes = controller.zone_sizes();
    let mut config = DeviceConfig::new(
        node.stable_id(),
        variant.device_name(),
        controller.effective_colors(),
    );

    if zone_sizes.len() == variant.channels() {
        config.zone_sizes = zone_sizes;
    }

    Some(config)
}

struct SrgbDevice {
    variant: Variant,
    info: DeviceInfo,
    link: Arc<Mutex<Link>>,
    direct_selected: bool,
    keepalive: Option<Keepalive>,
    keepalive_interval: Duration,
    keepalive_idle: Duration,
}

impl SrgbDevice {
    fn new(variant: Variant, id: String, location: String, sink: Box<dyn Sink>) -> SrgbDevice {
        SrgbDevice {
            variant,
            info: DeviceInfo {
                id,
                name: variant.device_name().to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::LedStrip,
                location,
                driver: variant.driver_name().to_string(),
                zones: variant.zones(),
            },
            link: Arc::new(Mutex::new(Link {
                sink,
                last_commit: Instant::now(),
            })),
            direct_selected: false,
            keepalive: None,
            keepalive_interval: KEEPALIVE_INTERVAL,
            keepalive_idle: KEEPALIVE_IDLE,
        }
    }
}

impl Device for SrgbDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let expected = self.info.led_count();

        if colors.len() != expected {
            return Err(Error::protocol(format!(
                "expected {expected} colours, got {}",
                colors.len()
            )));
        }

        if expected == 0 {
            // OpenRGB sends nothing for channels without LEDs.
            return Ok(());
        }

        let mut link = lock(&self.link);

        if self.variant == Variant::LedControllerV1 && !self.direct_selected {
            link.write(&v1_direct_report())?;
            link.sink.pause(Duration::from_millis(200));
            self.direct_selected = true;
        }

        for (channel, zone) in self.info.zones.iter().enumerate() {
            if zone.led_count == 0 {
                continue;
            }

            let offset = self.info.zone_offset(channel);

            for report in color_reports(
                self.variant,
                channel,
                &colors[offset..offset + zone.led_count],
            ) {
                link.write(&report)?;
            }
        }

        drop(link);

        if self.variant == Variant::Pico && self.keepalive.is_none() {
            self.keepalive = Some(Keepalive::start(
                Arc::clone(&self.link),
                self.keepalive_interval,
                self.keepalive_idle,
            ));
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        self.variant.mode_list()
    }

    /// OpenRGB's `DeviceUpdateMode()` (with `DeviceUpdateLEDs()` for Direct).
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = self
            .variant
            .mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("no lighting mode {index}")))?;

        if mode.value == V1_MODE_DIRECT {
            let expected = self.info.led_count();

            if colors.len() != expected {
                return Err(Error::protocol(format!(
                    "expected {expected} colours, got {}",
                    colors.len()
                )));
            }

            // `SetDirect()` first, even when Direct ran before: an effect
            // may have been selected since.
            {
                let mut link = lock(&self.link);

                link.write(&v1_direct_report())?;
                link.sink.pause(Duration::from_millis(200));
            }

            self.direct_selected = true;
            return self.set_colors(colors);
        }

        if mode.value == PICO_MODE_DIRECT {
            return self.set_colors(colors);
        }

        let mut value = mode.value;
        let mut color = Rgb::BLACK;

        if value == V1_MODE_BREATHING_MODE_SPECIFIC && settings.color_mode == ColorMode::Random {
            value = V1_MODE_BREATHING_RANDOM;
        }

        if settings.color_mode == ColorMode::ModeSpecific {
            color = settings.colors.first().copied().unwrap_or(Rgb::BLACK);
        }

        let report = v1_effect_report(
            value as u8,
            settings.speed as u8,
            settings.brightness as u8,
            color,
        );
        let mut link = lock(&self.link);

        link.write(&report)?;
        link.sink.pause(Duration::from_millis(200));
        drop(link);

        // The next colours have to select Direct again.
        self.direct_selected = false;
        Ok(())
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let max = self.variant.max_leds();
        let entry =
            self.info.zones.get_mut(zone).ok_or_else(|| {
                Error::unsupported(format!("{} has no zone {zone}", self.info.name))
            })?;

        if leds > max {
            return Err(Error::unsupported(format!(
                "{} supports at most {max} LEDs per channel",
                self.info.name
            )));
        }

        entry.led_count = leds;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::check_modes;
    use std::path::PathBuf;

    #[derive(Default)]
    struct Recorded {
        reports: Vec<Vec<u8>>,
        pauses: Vec<Duration>,
    }

    struct MockSink(Arc<Mutex<Recorded>>);

    impl Sink for MockSink {
        fn write_report(&mut self, report: &[u8]) -> io::Result<()> {
            self.0.lock().unwrap().reports.push(report.to_vec());
            Ok(())
        }

        fn pause(&mut self, duration: Duration) {
            self.0.lock().unwrap().pauses.push(duration);
        }
    }

    fn device(variant: Variant) -> (SrgbDevice, Arc<Mutex<Recorded>>) {
        let recorded = Arc::new(Mutex::new(Recorded::default()));
        let device = SrgbDevice::new(
            variant,
            "hid:16d0:1123:test".into(),
            "HID: /dev/hidraw9".into(),
            Box::new(MockSink(Arc::clone(&recorded))),
        );
        (device, recorded)
    }

    fn node(product_id: u16, product: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw9"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id,
            interface_number: Some(0),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: product.to_string(),
            physical_path: "usb-0000:0d:00.0-6/input0".into(),
            usages: Vec::new(),
        }
    }

    #[test]
    fn product_string_selects_the_controller() {
        let pico = node(PRODUCT_ID_PICO, "SRGBmods Pico LED Controller");
        let pico_short = node(PRODUCT_ID_PICO, "Pico LED Controller");
        let v1 = node(PRODUCT_ID_LED_CONTROLLER_V1, "LED Controller v1");
        let other = node(PRODUCT_ID_PICO, "Some other Pico project");

        assert!(is_supported(&pico, Variant::Pico));
        assert!(is_supported(&pico_short, Variant::Pico));
        assert!(!is_supported(&pico, Variant::LedControllerV1));
        assert!(is_supported(&v1, Variant::LedControllerV1));
        assert!(!is_supported(&v1, Variant::Pico));
        assert!(!is_supported(&other, Variant::Pico));
        assert!(!is_supported(&other, Variant::LedControllerV1));

        // Either product id may carry either controller, as in OpenRGB.
        let swapped = node(PRODUCT_ID_LED_CONTROLLER_V1, "Pico LED Controller");
        assert!(is_supported(&swapped, Variant::Pico));

        let mut wrong_vendor = pico;
        wrong_vendor.vendor_id = 0x1234;
        assert!(!is_supported(&wrong_vendor, Variant::Pico));
    }

    #[test]
    fn pico_report_layout() {
        let report = pico_report(1, 2, 3, false, &[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);

        assert_eq!(report.len(), 65);
        assert_eq!(&report[..11], &[0, 2, 0, 3, 2, 1, 2, 3, 4, 5, 6]);
        assert!(report[11..].iter().all(|&byte| byte == 0));

        // The keepalive: channel 2, no packet ids, no colours.
        assert_eq!(&pico_report(1, 0, 0, false, &[])[..6], &[0, 0, 0, 0, 2, 0]);
    }

    #[test]
    fn v1_report_layout() {
        let report = v1_report(1, 3, false, &[Rgb::new(9, 8, 7)]);

        assert_eq!(&report[..8], &[0, 1, 3, 0, 0xAA, 9, 8, 7]);
        assert_eq!(report.len(), 65);

        let config = v1_direct_report();
        assert_eq!(config[4], 0xBB);
        assert!(config[..4].iter().all(|&byte| byte == 0));
        assert!(config[5..].iter().all(|&byte| byte == 0));

        let effect = v1_config_report(false, 1, 3, 0x7F, 0xFF, Rgb::new(1, 2, 3), 0, 0);
        assert_eq!(
            &effect[4..16],
            &[0xBB, 1, 0, 0, 3, 0x7F, 0xFF, 1, 2, 3, 0, 0]
        );
    }

    #[test]
    fn colours_are_split_into_packets_of_twenty() {
        let colors = vec![Rgb::WHITE; 45];
        let reports = color_reports(Variant::Pico, 1, &colors);

        assert_eq!(reports.len(), 3);
        // packet, reset, last packet, channel + 1
        assert_eq!(&reports[0][1..5], &[1, 0, 3, 2]);
        assert_eq!(&reports[2][1..5], &[3, 0, 3, 2]);
        // 5 LEDs in the last report
        assert_eq!(reports[2][5 + 14], 255);
        assert_eq!(reports[2][5 + 15], 0);

        let v1 = color_reports(Variant::LedControllerV1, 0, &colors);
        assert_eq!(&v1[1][1..5], &[2, 3, 0, 0xAA]);
        assert!(color_reports(Variant::Pico, 0, &[]).is_empty());
    }

    #[test]
    fn zones_start_empty_and_resize() {
        let (mut pico, _) = device(Variant::Pico);

        assert_eq!(pico.info().zones.len(), 2);
        assert_eq!(pico.info().zones[0].name, "Addressable RGB Header 1");
        assert_eq!(pico.info().zones[1].resizable, Some((0, 512)));
        assert_eq!(pico.info().led_count(), 0);

        pico.resize_zone(1, 30).unwrap();
        assert_eq!(pico.info().led_count(), 30);
        assert!(pico.resize_zone(1, 513).is_err());
        assert!(pico.resize_zone(2, 1).is_err());

        let (v1, _) = device(Variant::LedControllerV1);
        assert_eq!(v1.info().zones.len(), 1);
        assert_eq!(v1.info().zones[0].resizable, Some((0, 800)));
    }

    #[test]
    fn v1_selects_direct_mode_once_then_sends_colours() {
        let (mut v1, recorded) = device(Variant::LedControllerV1);

        // No LEDs configured: nothing is sent.
        v1.set_colors(&[]).unwrap();
        assert!(recorded.lock().unwrap().reports.is_empty());

        v1.resize_zone(0, 25).unwrap();
        assert!(v1.set_colors(&[Rgb::WHITE]).is_err());

        let colors = vec![Rgb::new(1, 2, 3); 25];
        v1.set_colors(&colors).unwrap();

        {
            let recorded = recorded.lock().unwrap();
            assert_eq!(recorded.reports.len(), 3);
            assert_eq!(recorded.reports[0][4], 0xBB);
            assert_eq!(&recorded.reports[1][1..5], &[1, 2, 0, 0xAA]);
            assert_eq!(&recorded.reports[2][1..5], &[2, 2, 0, 0xAA]);
            assert_eq!(recorded.pauses, [Duration::from_millis(200)]);
        }

        v1.set_colors(&colors).unwrap();
        assert_eq!(recorded.lock().unwrap().reports.len(), 5);
    }

    #[test]
    fn pico_sends_each_channel_with_its_colours() {
        let (mut pico, recorded) = device(Variant::Pico);

        pico.resize_zone(0, 2).unwrap();
        pico.resize_zone(1, 1).unwrap();
        pico.set_colors(&[Rgb::new(1, 1, 1), Rgb::new(2, 2, 2), Rgb::new(3, 3, 3)])
            .unwrap();

        let recorded = recorded.lock().unwrap();
        assert_eq!(recorded.reports.len(), 2);
        assert_eq!(&recorded.reports[0][1..11], &[1, 0, 1, 1, 1, 1, 1, 2, 2, 2]);
        assert_eq!(&recorded.reports[1][1..8], &[1, 0, 1, 2, 3, 3, 3]);
    }

    #[test]
    fn pico_keepalive_starts_after_colours_and_stops_on_drop() {
        let (mut pico, recorded) = device(Variant::Pico);
        pico.keepalive_interval = Duration::from_millis(10);
        pico.keepalive_idle = Duration::from_millis(5);

        // Nothing to show yet: no thread, no packets.
        pico.set_colors(&[]).unwrap();
        assert!(pico.keepalive.is_none());

        pico.resize_zone(0, 1).unwrap();
        pico.set_colors(&[Rgb::WHITE]).unwrap();
        assert!(pico.keepalive.is_some());

        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            let seen = recorded
                .lock()
                .unwrap()
                .reports
                .iter()
                .any(|report| report[..6] == [0, 0, 0, 0, 2, 0]);

            if seen {
                break;
            }
            assert!(Instant::now() < deadline, "no keepalive packet arrived");
            thread::sleep(Duration::from_millis(5));
        }

        drop(pico);
        let count = recorded.lock().unwrap().reports.len();
        thread::sleep(Duration::from_millis(50));
        assert_eq!(recorded.lock().unwrap().reports.len(), count);
    }

    #[test]
    fn v1_has_no_keepalive() {
        let (mut v1, _) = device(Variant::LedControllerV1);

        v1.resize_zone(0, 1).unwrap();
        v1.set_colors(&[Rgb::WHITE]).unwrap();
        assert!(v1.keepalive.is_none());
    }

    fn named(device: &SrgbDevice, name: &str) -> (usize, ModeSettings) {
        let modes = device.modes();
        let index = crate::mode::find_mode(&modes, name).unwrap();
        (index, modes[index].settings(&Default::default()))
    }

    #[test]
    fn mode_lists_match_openrgb() {
        let pico = Variant::Pico.mode_list();
        assert!(check_modes(&pico).is_empty());
        assert_eq!(pico.len(), 1);
        assert_eq!((pico[0].name.as_str(), pico[0].value), ("Direct", 0xFFFF));
        assert_eq!(pico[0].defaults.color_mode, ColorMode::PerLed);

        let v1 = Variant::LedControllerV1.mode_list();
        assert!(check_modes(&v1).is_empty());

        let names: Vec<&str> = v1.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(names, ["Direct", "Rainbow Wave", "Breathing", "Static"]);
        let values: Vec<u32> = v1.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [0xFF, 0x01, 0x04, 0x03]);

        assert!(!v1[0].saves_automatically());
        assert!(v1[1..].iter().all(|mode| mode.saves_automatically()));
        assert!(v1[1].has_speed() && v1[2].has_speed() && !v1[3].has_speed());
        assert_eq!(
            (v1[1].speed_min, v1[1].speed_max, v1[1].defaults.speed),
            (0x0A, 0xFF, 0x7F)
        );
        assert!(v1[1..].iter().all(|mode| mode.has_brightness()));
        assert_eq!(v1[1].defaults.brightness, 0xFF);

        assert_eq!(v1[1].defaults.color_mode, ColorMode::Random);
        assert_eq!(
            v1[2].color_modes(),
            [ColorMode::ModeSpecific, ColorMode::Random]
        );
        assert_eq!(v1[2].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!((v1[2].colors_min, v1[2].colors_max), (1, 1));
        assert_eq!(v1[3].defaults.colors, [Rgb::BLACK]);
    }

    #[test]
    fn pico_direct_mode_sends_the_colours() {
        let (mut pico, recorded) = device(Variant::Pico);
        pico.resize_zone(0, 1).unwrap();

        let (index, settings) = named(&pico, "Direct");
        pico.set_mode(index, &settings, &[Rgb::new(1, 2, 3)])
            .unwrap();

        let recorded = recorded.lock().unwrap();
        assert_eq!(recorded.reports.len(), 1);
        assert_eq!(&recorded.reports[0][1..9], &[1, 0, 1, 1, 1, 2, 3, 0]);
        assert!(pico.zone_modes(0).is_empty());
        assert!(pico.set_mode(1, &settings, &[Rgb::WHITE]).is_err());
    }

    #[test]
    fn v1_effects_send_one_configuration_packet() {
        let (mut v1, recorded) = device(Variant::LedControllerV1);
        v1.resize_zone(0, 2).unwrap();
        let colors = [Rgb::new(9, 9, 9); 2];

        // Rainbow Wave: random colours, so the colour field stays 0.
        let (index, mut settings) = named(&v1, "Rainbow Wave");
        settings.speed = 0x20;
        settings.brightness = 0x80;
        v1.set_mode(index, &settings, &colors).unwrap();

        // Breathing with its own colour: mode 4.
        let (index, mut settings) = named(&v1, "Breathing");
        settings.colors = vec![Rgb::new(1, 2, 3)];
        v1.set_mode(index, &settings, &colors).unwrap();

        // Breathing with random colours: mode 2, colour 0.
        settings.color_mode = ColorMode::Random;
        v1.set_mode(index, &settings, &colors).unwrap();

        // Static: mode 3 with its colour; it has no speed, so the field is 0.
        let (index, mut settings) = named(&v1, "Static");
        settings.colors = vec![Rgb::new(4, 5, 6)];
        settings.brightness = 0x10;
        v1.set_mode(index, &settings, &colors).unwrap();

        let recorded = recorded.lock().unwrap();
        assert_eq!(recorded.reports.len(), 4);
        assert_eq!(recorded.pauses, [Duration::from_millis(200); 4]);

        // 00 00 00 reset BB enable 00 00 mode speed brightness R G B 00 00
        let layout = |report: &Vec<u8>| report[1..17].to_vec();
        assert_eq!(
            layout(&recorded.reports[0]),
            [0, 0, 0, 0xBB, 1, 0, 0, 0x01, 0x20, 0x80, 0, 0, 0, 0, 0, 0]
        );
        assert_eq!(
            layout(&recorded.reports[1]),
            [0, 0, 0, 0xBB, 1, 0, 0, 0x04, 0x7F, 0xFF, 1, 2, 3, 0, 0, 0]
        );
        assert_eq!(
            layout(&recorded.reports[2]),
            [0, 0, 0, 0xBB, 1, 0, 0, 0x02, 0x7F, 0xFF, 0, 0, 0, 0, 0, 0]
        );
        assert_eq!(
            layout(&recorded.reports[3]),
            [0, 0, 0, 0xBB, 1, 0, 0, 0x03, 0, 0x10, 4, 5, 6, 0, 0, 0]
        );
    }

    #[test]
    fn v1_direct_mode_selects_direct_again_after_an_effect() {
        let (mut v1, recorded) = device(Variant::LedControllerV1);
        v1.resize_zone(0, 1).unwrap();
        let colors = [Rgb::new(7, 8, 9)];

        let (direct, direct_settings) = named(&v1, "Direct");
        v1.set_mode(direct, &direct_settings, &colors).unwrap();
        {
            let recorded = recorded.lock().unwrap();
            // all-zero configuration, then the colours; one 200 ms pause
            assert_eq!(recorded.reports.len(), 2);
            assert_eq!(recorded.reports[0][4], 0xBB);
            assert!(recorded.reports[0][5..].iter().all(|&byte| byte == 0));
            assert_eq!(&recorded.reports[1][1..9], &[1, 1, 0, 0xAA, 7, 8, 9, 0]);
            assert_eq!(recorded.pauses, [Duration::from_millis(200)]);
        }

        let (rainbow, settings) = named(&v1, "Rainbow Wave");
        v1.set_mode(rainbow, &settings, &colors).unwrap();
        // Plain colours after an effect select Direct once more.
        v1.set_colors(&colors).unwrap();

        let recorded = recorded.lock().unwrap();
        assert_eq!(recorded.reports.len(), 5);
        assert_eq!(recorded.reports[2][5], 1);
        assert_eq!(recorded.reports[3][4], 0xBB);
        assert_eq!(recorded.reports[3][5], 0);
        assert_eq!(recorded.reports[4][4], 0xAA);
    }

    #[test]
    fn set_colors_after_mode_matches_a_fresh_device() {
        let colors = [Rgb::new(7, 8, 9); 25];
        let (mut fresh, fresh_recorded) = device(Variant::LedControllerV1);

        fresh.resize_zone(0, 25).unwrap();
        fresh.set_colors(&colors).unwrap();

        for name in ["Rainbow Wave", "Breathing", "Static"] {
            let (mut v1, recorded) = device(Variant::LedControllerV1);

            v1.resize_zone(0, 25).unwrap();
            v1.set_colors(&colors).unwrap();

            let (index, settings) = named(&v1, name);
            v1.set_mode(index, &settings, &colors).unwrap();

            let (reports, pauses) = {
                let recorded = recorded.lock().unwrap();
                (recorded.reports.len(), recorded.pauses.len())
            };
            v1.set_colors(&colors).unwrap();

            // The all-zero configuration packet (Direct, hardware lighting
            // off) comes back before the colours
            let recorded = recorded.lock().unwrap();
            let fresh_recorded = fresh_recorded.lock().unwrap();
            assert_eq!(
                recorded.reports[reports..],
                fresh_recorded.reports[..],
                "{name}"
            );
            assert_eq!(
                recorded.pauses[pauses..],
                fresh_recorded.pauses[..],
                "{name}"
            );
        }
    }

    #[test]
    fn v1_direct_mode_rejects_a_wrong_colour_count() {
        let (mut v1, recorded) = device(Variant::LedControllerV1);
        v1.resize_zone(0, 2).unwrap();

        let (index, settings) = named(&v1, "Direct");
        assert!(v1.set_mode(index, &settings, &[Rgb::WHITE]).is_err());
        assert!(recorded.lock().unwrap().reports.is_empty());
    }

    #[test]
    fn import_needs_the_node_and_the_name() {
        let controller = OpenRgbController {
            name: Variant::Pico.device_name().to_string(),
            vendor: VENDOR.to_string(),
            location: "HID: /dev/hidraw9".to_string(),
            ..OpenRgbController::default()
        };
        let nodes = [node(PRODUCT_ID_PICO, "Pico LED Controller")];

        let config = import_with(Variant::Pico, &controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:16d0:1123:usb-0000:0d:00.0-6");
        assert!(import_with(Variant::LedControllerV1, &controller, &nodes).is_none());
        assert!(import_with(Variant::Pico, &controller, &[]).is_none());
    }
}
