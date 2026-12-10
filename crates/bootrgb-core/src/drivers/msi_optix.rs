// SPDX-License-Identifier: GPL-2.0-or-later
//
//! MSI Optix MAG274QRF monitor back-side lighting (12 LEDs) over hidraw.
//!
//! Ported from OpenRGB release 1.1, `Controllers/MSIOptixController`
//! (Morgan Guimard, GPL-2.0-or-later).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU("MSI Optix controller", ...,
//! 0x1462, 0x3FA4, 0, 0xFF00, 1)`: vendor 0x1462, product 0x3FA4, USB
//! interface 0, usage page 0xFF00, usage 1. The node is only opened; the
//! driver sends nothing during detection (like OpenRGB), so a dry run
//! behaves exactly like a normal run.
//!
//! # Writing
//!
//! `set_colors` is OpenRGB's "Direct" mode (`SetDirect`): one 168-byte
//! feature report with report id 0x72 that holds two identical mode blocks
//! (mode 0x01, white, full brightness 0x64, the vendor's 0x80 flag) and the
//! 12 LED colours in R, G, B order starting at byte 95. The monitor has no
//! save command in this protocol and none is sent.
//!
//! # Lighting modes
//!
//! [`Device::modes`] lists OpenRGB's 21 modes (Direct, Static, Off,
//! Rainbow, Meteor, Stack, Breathing, Flashing, Double Flashing, Lightning,
//! Planetary, `Double_Meteor` (OpenRGB's spelling), Energy, Blink, Clock,
//! Color Pulse, Color Shift, Color Wave, Marquee, Rainbow Wave, Visor).
//! "Direct" is `SetDirect` with the mode's brightness. Every other mode is
//! `SetMode`: the same 168-byte report with the mode value, speed and
//! brightness in both blocks, the vendor flag 0x80 for the modes that
//! OpenRGB's `GetMysteriousFlag` lists, and either the 12 per-LED colours
//! (Breathing) or the mode colour repeated 48 times (the modes with a
//! colour of their own). The protocol has no save command and none is
//! sent. No mode carries `AUTOMATIC_SAVE`.

use std::io;
use std::path::Path;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "msi_optix";
/// The name OpenRGB registers the detector (and so the controller) under.
const DEVICE_NAME: &str = "MSI Optix controller";
const VENDOR: &str = "MSI";

/// `MSI_VID`, `MSI_OPTIX_MAG274QRF_PID`.
const VENDOR_ID: u16 = 0x1462;
const PRODUCT_ID: u16 = 0x3FA4;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0xFF00;
const USAGE: u16 = 1;

/// `MSI_OPTIX_REPORT_SIZE`, including the report id.
const REPORT_SIZE: usize = 168;
/// `MSI_OPTIC_REPORT_ID`.
const REPORT_ID: u8 = 0x72;
/// `MSI_OPTIX_NUMBER_OF_LEDS`.
const LED_COUNT: usize = 12;
/// `DIRECT_MODE_VALUE`.
const MODE_DIRECT: u8 = 0x01;
/// `MSI_OPTIX_MYSTERIOUS_FLAG`.
const MYSTERIOUS_FLAG: u8 = 0x80;
/// `MSI_OPTIX_BRIGHTNESS_MIN`.
const BRIGHTNESS_MIN: u32 = 0x00;
/// `MSI_OPTIX_BRIGHTNESS_MAX`, the Direct mode's default brightness.
const BRIGHTNESS_MAX: u8 = 0x64;
/// `MSI_OPTIX_SPEED_MIN` and `MSI_OPTIX_SPEED_MAX`.
const SPEED_MIN: u32 = 0x00;
const SPEED_MAX: u32 = 0x02;
/// `MSI_OPTIX_COLOR_PACKET_SIZE`: colour triples of a mode colour fill.
const COLOR_PACKET_SIZE: usize = 48;
/// `MSI_OPTIX_DEFAULT_MODE_COLOR`.
const DEFAULT_MODE_COLOR: Rgb = Rgb::new(255, 0, 0);
/// Length of one mode block (bytes 1..=11 and 12..=22).
const BLOCK_SIZE: usize = 0x0B;
/// Index of the byte before the first colour: `2 * BLOCK_SIZE` plus
/// `MSI_OPTIX_DIRECT_COLOR_OFFSET` (24 * 3).
const COLOR_BASE: usize = 2 * BLOCK_SIZE + 24 * 3;

/// The fields of one mode block (bytes 1..=11 and 12..=22).
struct Block {
    mode: u8,
    color: Rgb,
    speed: u8,
    brightness: u8,
    flag: u8,
}

/// Writes one mode block at `offset` (the index of the byte before it).
fn write_block(report: &mut [u8; REPORT_SIZE], offset: usize, block: &Block) {
    report[offset + 0x01] = block.mode;
    report[offset + 0x02] = block.color.r;
    report[offset + 0x03] = block.color.g;
    report[offset + 0x04] = block.color.b;
    report[offset + 0x05] = block.speed;
    report[offset + 0x06] = block.brightness;
    report[offset + 0x07] = 0x00;
    report[offset + 0x08] = 0xFF;
    report[offset + 0x09] = 0x00;
    report[offset + 0x0A] = block.flag;
    report[offset + 0x0B] = 0x00;
}

/// What follows the two mode blocks in the report.
enum Payload<'a> {
    /// No colour data (Off and the modes with built-in colours).
    None,
    /// One colour per LED, from byte 95 on.
    PerLed(&'a [Rgb]),
    /// The mode colour repeated `MSI_OPTIX_COLOR_PACKET_SIZE` times.
    Fill(Rgb),
}

/// The common layout of `SetDirect` and `SetMode`: report id, two
/// identical mode blocks, then the payload.
fn build_report(block: &Block, payload: Payload) -> [u8; REPORT_SIZE] {
    let mut report = [0u8; REPORT_SIZE];
    report[0] = REPORT_ID;

    write_block(&mut report, 0, block);
    write_block(&mut report, BLOCK_SIZE, block);

    match payload {
        Payload::None => {}
        Payload::PerLed(colors) => {
            for (index, color) in colors.iter().take(LED_COUNT).enumerate() {
                let at = COLOR_BASE + 1 + index * 3;
                report[at] = color.r;
                report[at + 1] = color.g;
                report[at + 2] = color.b;
            }
        }
        Payload::Fill(color) => {
            for index in 0..COLOR_PACKET_SIZE {
                let at = 2 * BLOCK_SIZE + 1 + index * 3;
                report[at] = color.r;
                report[at + 1] = color.g;
                report[at + 2] = color.b;
            }
        }
    }

    report
}

/// OpenRGB `MSIOptixController::SetDirect`.
fn direct_report(colors: &[Rgb], brightness: u8) -> [u8; REPORT_SIZE] {
    let block = Block {
        mode: MODE_DIRECT,
        color: Rgb::WHITE,
        speed: 0x00,
        brightness,
        flag: MYSTERIOUS_FLAG,
    };

    build_report(&block, Payload::PerLed(colors))
}

/// `GetMysteriousFlag`: the modes that carry the vendor's 0x80 flag.
fn mysterious_flag(mode_value: u8) -> u8 {
    match mode_value {
        // Static (= Direct), Breathing, Flashing, Double Flashing,
        // Lightning, Meteor, Stack, Marquee, Rainbow, Planetary,
        // Double_Meteor, Energy.
        0x01..=0x05 | 0x07 | 0x08 | 0x0F | 0x10 | 0x11 | 0x12 | 0x18 => MYSTERIOUS_FLAG,
        _ => 0x00,
    }
}

/// OpenRGB `MSIOptixController::SetMode` for `mode`.
fn mode_report(mode: &ModeInfo, settings: &ModeSettings, colors: &[Rgb]) -> [u8; REPORT_SIZE] {
    let value = mode.value as u8;
    let specific = mode.has(ModeFlags::MODE_SPECIFIC_COLOR);
    let color = match settings.colors.first() {
        Some(&color) if specific => color,
        _ => Rgb::WHITE,
    };
    let block = Block {
        mode: value,
        color,
        speed: settings.speed as u8,
        brightness: settings.brightness as u8,
        flag: mysterious_flag(value),
    };

    if mode.has(ModeFlags::PER_LED_COLOR) {
        build_report(&block, Payload::PerLed(colors))
    } else if specific {
        build_report(&block, Payload::Fill(color))
    } else {
        build_report(&block, Payload::None)
    }
}

/// A mode with speed and brightness, like most of OpenRGB's list.
fn animated(name: &str, value: u32) -> ModeInfo {
    ModeInfo::new(name, value)
        .with_speed(SPEED_MIN, SPEED_MAX, SPEED_MIN)
        .with_brightness(
            BRIGHTNESS_MIN,
            u32::from(BRIGHTNESS_MAX),
            u32::from(BRIGHTNESS_MAX),
        )
}

/// The mode list of `RGBController_MSIOptix`'s constructor.
fn optix_modes() -> Vec<ModeInfo> {
    let brightness = |mode: ModeInfo| {
        mode.with_brightness(
            BRIGHTNESS_MIN,
            u32::from(BRIGHTNESS_MAX),
            u32::from(BRIGHTNESS_MAX),
        )
    };
    let colored = |name: &str, value: u32| {
        animated(name, value).with_mode_colors(1, 1, &[DEFAULT_MODE_COLOR])
    };

    vec![
        brightness(ModeInfo::new("Direct", u32::from(MODE_DIRECT))).with_per_led_colors(),
        brightness(ModeInfo::new("Static", 0x01)).with_mode_colors(1, 1, &[DEFAULT_MODE_COLOR]),
        ModeInfo::new("Off", 0x00),
        animated("Rainbow", 0x0F),
        colored("Meteor", 0x07),
        colored("Stack", 0x08),
        animated("Breathing", 0x02).with_per_led_colors(),
        colored("Flashing", 0x03),
        colored("Double Flashing", 0x04),
        colored("Lightning", 0x05),
        animated("Planetary", 0x10),
        animated("Double_Meteor", 0x11),
        colored("Energy", 0x12),
        animated("Blink", 0x13),
        animated("Clock", 0x14),
        animated("Color Pulse", 0x15),
        animated("Color Shift", 0x16),
        animated("Color Wave", 0x17),
        colored("Marquee", 0x18),
        animated("Rainbow Wave", 0x1A),
        animated("Visor", 0x1B),
    ]
}

/// Feature-report output, so the packets can be tested.
trait Sink {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
        self.send_feature_report(data).map(|_| ())
    }
}

struct OptixDevice<S: Sink> {
    info: DeviceInfo,
    sink: S,
}

impl<S: Sink + Send> Device for OptixDevice<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{DEVICE_NAME}: expected {LED_COUNT} colours, got {}",
                colors.len()
            )));
        }

        self.sink
            .send_feature(&direct_report(colors, BRIGHTNESS_MAX))
            .map_err(|err| Error::io(format!("writing the colours of {DEVICE_NAME}"), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        optix_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = optix_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{DEVICE_NAME}: no mode {index}")))?;

        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{DEVICE_NAME}: expected {LED_COUNT} colours, got {}",
                colors.len()
            )));
        }

        let report = if mode.name == "Direct" {
            direct_report(colors, settings.brightness as u8)
        } else {
            mode_report(&mode, settings, colors)
        };

        self.sink
            .send_feature(&report)
            .map_err(|err| Error::io(format!("setting the mode of {DEVICE_NAME}"), err))
    }
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

fn device_info(id: String, location: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::LedStrip,
        location,
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Backside", LED_COUNT)],
    }
}

/// The names of the 12 LEDs (`LED 0` ... `LED 11`), in colour order.
pub fn led_names() -> Vec<String> {
    (0..LED_COUNT).map(|index| format!("LED {index}")).collect()
}

/// `base`, or `base#2`, `base#3`, ... when an earlier device took it.
fn unique_id(devices: &[Box<dyn Device>], base: String) -> String {
    let prefix = format!("{base}#");
    let taken = devices
        .iter()
        .filter(|device| device.info().id == base || device.info().id.starts_with(&prefix))
        .count();

    if taken == 0 {
        base
    } else {
        format!("{base}#{}", taken + 1)
    }
}

struct MsiOptixDriver;

impl Driver for MsiOptixDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_supported(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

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

            let id = unique_id(&devices, info.stable_id());
            devices.push(Box::new(OptixDevice {
                info: device_info(id, info.location()),
                sink: hid,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB "MSI Optix controller" to the node its location names
/// on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.name != DEVICE_NAME {
        return None;
    }

    let path = Path::new(controller.hid_path()?);
    let node = nodes
        .iter()
        .find(|node| node.path.as_path() == path && is_supported(node))?;
    let colors = import_colors(controller)?;

    Some(DeviceConfig::new(node.stable_id(), DEVICE_NAME, colors))
}

/// The colour of every LED as OpenRGB shows it: the stored per-LED colours
/// in Direct mode, the mode colour on every LED in Static mode, black when
/// the mode is Off.
fn import_colors(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    let colors = match mode {
        Some(mode) if mode.name == "Static" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; LED_COUNT]
        }
        _ => controller.effective_colors(),
    };

    (colors.len() == LED_COUNT).then_some(colors)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(MsiOptixDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dmi::DmiInfo;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, find_mode, ColorMode, ModeChoice};
    use crate::openrgb::OpenRgbMode;
    use std::path::PathBuf;

    fn node(path: &str, interface: Option<u8>, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: "SN1".to_string(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[derive(Default)]
    struct Recorder {
        reports: Vec<Vec<u8>>,
    }

    impl Sink for Recorder {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
            self.reports.push(data.to_vec());
            Ok(())
        }
    }

    #[test]
    fn matches_the_registered_detector_only() {
        assert!(is_supported(&node("/dev/hidraw3", Some(0), 0xFF00, 1)));
        assert!(!is_supported(&node("/dev/hidraw3", Some(1), 0xFF00, 1)));
        assert!(!is_supported(&node("/dev/hidraw3", Some(0), 0xFF00, 2)));
        assert!(!is_supported(&node("/dev/hidraw3", Some(0), 0xFF01, 1)));
        assert!(!is_supported(&node("/dev/hidraw3", None, 0xFF00, 1)));

        let mut other = node("/dev/hidraw3", Some(0), 0xFF00, 1);
        other.product_id = 0x3FA5;
        assert!(!is_supported(&other));
    }

    #[test]
    fn direct_report_layout() {
        let colors: Vec<Rgb> = (0..LED_COUNT as u8)
            .map(|i| Rgb::new(i + 1, 0x40 + i, 0x80 + i))
            .collect();
        let report = direct_report(&colors, BRIGHTNESS_MAX);

        assert_eq!(report.len(), 168);
        assert_eq!(report[0], 0x72);
        // First mode block.
        assert_eq!(
            report[1..=11],
            [0x01, 0xFF, 0xFF, 0xFF, 0x00, 0x64, 0x00, 0xFF, 0x00, 0x80, 0x00]
        );
        // Identical second block.
        assert_eq!(report[12..=22], report[1..=11]);
        // Nothing between the blocks and the colours.
        assert!(report[23..95].iter().all(|&byte| byte == 0));
        // Colours: R, G, B per LED from byte 95.
        assert_eq!(report[95..98], [1, 0x40, 0x80]);
        assert_eq!(report[128..131], [12, 0x4B, 0x8B]);
        assert!(report[131..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn set_colors_sends_one_feature_report() {
        let mut device = OptixDevice {
            info: device_info("hid:1462:3fa4:SN1".into(), "HID: /dev/hidraw3".into()),
            sink: Recorder::default(),
        };

        device.set_colors(&[Rgb::new(9, 8, 7); LED_COUNT]).unwrap();
        assert_eq!(device.sink.reports.len(), 1);
        assert_eq!(device.sink.reports[0].len(), REPORT_SIZE);
        assert_eq!(device.sink.reports[0][95..98], [9, 8, 7]);

        assert!(device.set_colors(&[Rgb::BLACK; 3]).is_err());
        assert_eq!(device.sink.reports.len(), 1);
    }

    fn optix_device() -> OptixDevice<Recorder> {
        OptixDevice {
            info: device_info("hid:1462:3fa4:SN1".into(), "HID: /dev/hidraw3".into()),
            sink: Recorder::default(),
        }
    }

    fn led_colors() -> Vec<Rgb> {
        (0..LED_COUNT as u8)
            .map(|i| Rgb::new(i + 1, 0x40 + i, 0x80 + i))
            .collect()
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = led_colors();
        let mut fresh = optix_device();
        fresh.set_colors(&colors).unwrap();

        let mut device = optix_device();
        let modes = device.modes();
        for name in ["Breathing", "Rainbow Wave", "Meteor", "Off", "Static"] {
            let index = find_mode(&modes, name).unwrap();
            let choice = ModeChoice::new(name);
            device
                .set_mode(index, &modes[index].settings(&choice), &colors)
                .unwrap();
            device.sink.reports.clear();

            // Every colour update is the full Direct report, which replaces
            // whatever effect the monitor was running.
            device.set_colors(&colors).unwrap();
            assert_eq!(device.sink.reports, fresh.sink.reports, "{name}");
            assert_eq!(device.sink.reports[0][1], MODE_DIRECT, "{name}");
        }
    }

    /// Sets the named mode with the initial settings plus `choice`'s changes
    /// and returns the one report that went out.
    fn send_mode(name: &str, tweak: impl FnOnce(&mut ModeChoice)) -> Vec<u8> {
        let mut device = optix_device();
        let modes = device.modes();
        let index = find_mode(&modes, name).unwrap();
        let mut choice = ModeChoice::new(name);
        tweak(&mut choice);

        device
            .set_mode(index, &modes[index].settings(&choice), &led_colors())
            .unwrap();
        assert_eq!(device.sink.reports.len(), 1);
        device.sink.reports.remove(0)
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = optix_modes();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert_eq!(modes.len(), 21);
        assert_eq!(optix_device().modes(), modes);

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names[..8],
            [
                "Direct",
                "Static",
                "Off",
                "Rainbow",
                "Meteor",
                "Stack",
                "Breathing",
                "Flashing"
            ]
        );
        assert_eq!(names[11], "Double_Meteor");
        assert_eq!(names[20], "Visor");

        let direct = &modes[0];
        assert_eq!(direct.value, 0x01);
        assert!(direct.has(ModeFlags::PER_LED_COLOR | ModeFlags::BRIGHTNESS));
        assert!(!direct.has_speed());
        assert_eq!(direct.defaults.color_mode, ColorMode::PerLed);
        assert_eq!(direct.defaults.brightness, 0x64);

        let meteor = &modes[4];
        assert_eq!(meteor.value, 0x07);
        assert_eq!((meteor.speed_min, meteor.speed_max), (0, 2));
        assert_eq!(meteor.defaults.speed, 0);
        assert_eq!((meteor.colors_min, meteor.colors_max), (1, 1));
        assert_eq!(meteor.defaults.colors, vec![Rgb::new(255, 0, 0)]);
        assert_eq!(meteor.defaults.color_mode, ColorMode::ModeSpecific);

        let off = &modes[2];
        assert_eq!(off.flags, ModeFlags::NONE);
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn direct_mode_is_set_colors_with_the_mode_brightness() {
        let report = send_mode("Direct", |_| {});
        assert_eq!(
            report,
            direct_report(&led_colors(), BRIGHTNESS_MAX).to_vec()
        );

        let report = send_mode("Direct", |choice| choice.brightness = Some(0x20));
        assert_eq!(report[6], 0x20);
        assert_eq!(report[17], 0x20);
        assert_eq!(report[95..98], [1, 0x40, 0x80]);
    }

    #[test]
    fn static_mode_fills_the_colour_packet() {
        let report = send_mode("Static", |choice| {
            choice.colors = Some(vec![Rgb::new(1, 2, 3)]);
            choice.brightness = Some(50);
        });

        assert_eq!(report.len(), 168);
        assert_eq!(report[0], 0x72);
        // Mode 1, colour, speed 0, brightness 50, 0xFF, flag 0x80.
        assert_eq!(
            report[1..=11],
            [0x01, 1, 2, 3, 0x00, 50, 0x00, 0xFF, 0x00, 0x80, 0x00]
        );
        assert_eq!(report[12..=22], report[1..=11]);
        // 48 colour triples straight after the blocks, nothing after them.
        for index in 0..48 {
            assert_eq!(report[23 + index * 3..26 + index * 3], [1, 2, 3]);
        }
        assert!(report[167..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn effect_with_speed_brightness_and_colour() {
        let report = send_mode("Meteor", |choice| {
            choice.speed = Some(2);
            choice.brightness = Some(0x30);
            choice.colors = Some(vec![Rgb::new(9, 8, 7)]);
        });

        assert_eq!(
            report[1..=11],
            [0x07, 9, 8, 7, 0x02, 0x30, 0x00, 0xFF, 0x00, 0x80, 0x00]
        );
        assert_eq!(report[12..=22], report[1..=11]);
        assert_eq!(report[23..26], [9, 8, 7]);
    }

    #[test]
    fn effects_with_built_in_colours_send_white_blocks_only() {
        let report = send_mode("Rainbow", |choice| choice.speed = Some(1));
        assert_eq!(
            report[1..=11],
            [0x0F, 0xFF, 0xFF, 0xFF, 0x01, 0x64, 0x00, 0xFF, 0x00, 0x80, 0x00]
        );
        assert!(report[23..].iter().all(|&byte| byte == 0));

        // Rainbow Wave is not on the 0x80 list.
        let report = send_mode("Rainbow Wave", |_| {});
        assert_eq!(report[1], 0x1A);
        assert_eq!(report[10], 0x00);
    }

    #[test]
    fn breathing_sends_the_per_led_colours() {
        let report = send_mode("Breathing", |choice| choice.speed = Some(1));

        assert_eq!(
            report[1..=11],
            [0x02, 0xFF, 0xFF, 0xFF, 0x01, 0x64, 0x00, 0xFF, 0x00, 0x80, 0x00]
        );
        assert_eq!(report[95..98], [1, 0x40, 0x80]);
        assert_eq!(report[128..131], [12, 0x4B, 0x8B]);
        assert!(report[23..95].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn off_mode_and_bad_requests() {
        let report = send_mode("Off", |_| {});
        assert_eq!(
            report[1..=11],
            [0, 0xFF, 0xFF, 0xFF, 0, 0, 0, 0xFF, 0, 0, 0]
        );

        let mut device = optix_device();
        let settings = ModeSettings::default();
        assert!(device.set_mode(99, &settings, &led_colors()).is_err());
        assert!(device.set_mode(0, &settings, &[Rgb::BLACK; 3]).is_err());
        assert!(device.sink.reports.is_empty());
    }

    #[test]
    fn device_model() {
        let info = device_info("id".into(), String::new());

        assert_eq!(info.kind, DeviceKind::LedStrip);
        assert_eq!(info.led_count(), 12);
        assert_eq!(info.zones[0].name, "Backside");
        assert_eq!(led_names().len(), 12);
        assert_eq!(led_names()[11], "LED 11");
    }

    #[test]
    fn unopenable_node_is_logged_not_fatal() {
        let mut ctx = DetectContext::with_parts(
            Vec::new(),
            vec![node("/nonexistent/hidraw99", Some(0), 0xFF00, 1)],
            DmiInfo::default(),
            true,
        );

        assert!(MsiOptixDriver.detect(&mut ctx).is_empty());
        assert!(ctx
            .messages()
            .iter()
            .any(|line| line.contains("cannot open")));
    }

    fn controller(mode: &str, colors: Vec<Rgb>, mode_colors: Vec<Rgb>) -> OpenRgbController {
        OpenRgbController {
            name: DEVICE_NAME.to_string(),
            vendor: VENDOR.to_string(),
            location: "HID: /dev/hidraw3".to_string(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: mode.to_string(),
                colors: mode_colors,
            }],
            colors,
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_direct_static_and_off_profiles() {
        let nodes = vec![node("/dev/hidraw3", Some(0), 0xFF00, 1)];
        let id = nodes[0].stable_id();
        let direct = vec![Rgb::new(1, 2, 3); LED_COUNT];

        let config = import_with(&controller("Direct", direct.clone(), vec![]), &nodes).unwrap();
        assert_eq!(config.id, id);
        assert_eq!(config.colors, direct);

        let green = Rgb::new(0, 255, 0);
        let config =
            import_with(&controller("Static", direct.clone(), vec![green]), &nodes).unwrap();
        assert_eq!(config.colors, vec![green; LED_COUNT]);

        let config = import_with(&controller("Off", direct, vec![]), &nodes).unwrap();
        assert_eq!(config.colors, vec![Rgb::BLACK; LED_COUNT]);

        // Wrong node, wrong name, wrong LED count.
        assert!(import_with(&controller("Direct", vec![Rgb::BLACK; 12], vec![]), &[]).is_none());
        assert!(import_with(&controller("Direct", vec![Rgb::BLACK; 5], vec![]), &nodes).is_none());
        let mut other = controller("Direct", vec![Rgb::BLACK; 12], vec![]);
        other.name = "Something else".to_string();
        assert!(import_with(&other, &nodes).is_none());
    }

    #[test]
    fn duplicate_ids_get_a_suffix() {
        let device = |id: &str| -> Box<dyn Device> {
            Box::new(OptixDevice {
                info: device_info(id.to_string(), String::new()),
                sink: Recorder::default(),
            })
        };
        let mut devices = vec![device("hid:a")];

        assert_eq!(unique_id(&devices, "hid:b".into()), "hid:b");
        assert_eq!(unique_id(&devices, "hid:a".into()), "hid:a#2");
        devices.push(device("hid:a#2"));
        assert_eq!(unique_id(&devices, "hid:a".into()), "hid:a#3");
    }
}
