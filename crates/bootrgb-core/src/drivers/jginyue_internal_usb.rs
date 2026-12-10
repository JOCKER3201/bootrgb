// SPDX-License-Identifier: GPL-2.0-or-later
//
//! JGINYUE motherboards with the internal USB ARGB controller (two
//! addressable RGB headers) over hidraw.
//!
//! Ported from OpenRGB release 1.1 `Controllers/JGINYUEInternalUSBController`
//! (Tong R, Liu ShiMeng, GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB). Not to be confused with the
//! newer `jginyue_usb_v2` driver.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR` (vendor and product id only, any
//! interface) for 0416:a125. OpenRGB creates one controller per matching
//! hidraw node; so does this driver (the first node gets the plain id,
//! further ones `#2`, `#3`, ...). Detection only opens the node. OpenRGB's
//! constructor additionally sends a firmware-version request
//! (`01 A0 ...`, 16 bytes) and reads the answer; the version is not used by
//! bootrgb, so this driver does not send it.
//!
//! The device is named `JGINYUE <board name>` after the DMI board name,
//! like OpenRGB.
//!
//! # Zones
//!
//! Two resizable linear zones, `Addressable RGB Header 1` and `... 2`,
//! 0 to 100 LEDs each. Both start at 0 LEDs (OpenRGB's default); set the
//! LED counts with `zone_sizes` in the configuration, or with
//! [`Device::resize_zone`]. Zones with 0 LEDs are not written.
//!
//! # Protocol
//!
//! All writes are 16 byte output reports (the first byte is the report id)
//! except the colour data. A resize sends the area configuration
//! `05 <area> <leds> <rg_swap> <direction> <direct_control>` (area 1 or 2,
//! `rg_swap` 1, direction 0, `direct_control` as currently set). Colours use
//! the Direct mode: the first colour write per area sends the area
//! configuration with `direct_control` 1, then every write is a 302 byte
//! feature report `04 <area> r g b r g b ...`. Nothing is saved.
//!
//! # Modes
//!
//! The nine modes of OpenRGB's `RGBController_JGINYUEInternalUSB` in its
//! order (Off, Static, Breathing, Strobe, Cycling, Random, Wave, Water,
//! Direct). OpenRGB's commented-out Spring and Rainbow modes are not
//! offered. A mode is written for both areas (even an empty one) as
//! `WriteZoneMode` does: the area configuration (with the direction and
//! direct control 0), a 20 ms pause, then the mode report
//! `06 <area> <mode> <r> <g> <b> <brightness> <speed>`. Parameters a mode
//! does not offer are sent as OpenRGB's defaults (speed 0x80, brightness
//! 0xFF, white, direction 0). The direction byte is OpenRGB's mode
//! direction (Left 0, Right 1); it stays in the area configuration, so
//! later resizes and Direct switches send it too, as OpenRGB does. After a
//! mode the next `set_colors` switches the areas back to Direct. The
//! controller has no save command.

use std::collections::HashMap;
use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "jginyue_internal_usb";
const VENDOR: &str = "JGINYUE";
const DESCRIPTION: &str = "JGINYUE USB ARGB Device";
const JGINYUE_VID: u16 = 0x0416;
const MOTHERBOARD_PID: u16 = 0xA125;

const ZONES: usize = 2;
const MAX_LEDS: usize = 100;

const CMD_PER_LED: u8 = 0x04;
const CMD_AREA_CONFIG: u8 = 0x05;
const CMD_MODE: u8 = 0x06;
const RG_DEFAULT: u8 = 0x01;
const DIRECTION_RIGHT: u8 = 0x00;

const MODE_OFF: u32 = 0x10;
const MODE_STATIC: u32 = 0x11;
const MODE_BREATHING: u32 = 0x12;
const MODE_STROBE: u32 = 0x13;
const MODE_CYCLING: u32 = 0x14;
const MODE_RANDOM: u32 = 0x15;
const MODE_WAVE: u32 = 0x17;
const MODE_WATER: u32 = 0x19;
/// Not a protocol value: OpenRGB's marker for the per-LED path.
const MODE_DIRECT: u32 = 0x20;

const SPEED_MAX: u32 = 0xFF;
const SPEED_MIN: u32 = 0x00;
const SPEED_DEFAULT: u32 = 0x80;
const BRIGHTNESS_MAX: u32 = 0xFF;
const BRIGHTNESS_MIN: u32 = 0x00;
const BRIGHTNESS_DEFAULT: u32 = 0xFF;
/// The colour sent for modes without colours of their own.
const DEFAULT_COLOR: Rgb = Rgb::WHITE;
/// OpenRGB pauses between the configuration and the mode report.
const MODE_PAUSE: Duration = Duration::from_millis(20);

const CONFIG_REPORT_LEN: usize = 16;
const COLOR_REPORT_LEN: usize = 302;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(JginyueInternalUsb)]
}

// ---------------------------------------------------------------------------
// Packets
// ---------------------------------------------------------------------------

/// The area configuration report; `area` is 1 or 2.
fn area_config_report(
    area: u8,
    leds: u8,
    direction: u8,
    direct_control: bool,
) -> [u8; CONFIG_REPORT_LEN] {
    let mut report = [0u8; CONFIG_REPORT_LEN];
    report[0] = CMD_AREA_CONFIG;
    report[1] = area;
    report[2] = leds;
    report[3] = RG_DEFAULT;
    report[4] = direction;
    report[5] = u8::from(direct_control);
    report
}

/// The mode report of `WriteZoneMode`.
fn mode_report(
    area: u8,
    mode: u8,
    color: Rgb,
    brightness: u8,
    speed: u8,
) -> [u8; CONFIG_REPORT_LEN] {
    let mut report = [0u8; CONFIG_REPORT_LEN];
    report[0] = CMD_MODE;
    report[1] = area;
    report[2] = mode;
    report[3] = color.r;
    report[4] = color.g;
    report[5] = color.b;
    report[6] = brightness;
    report[7] = speed;
    report
}

fn mode_list() -> Vec<ModeInfo> {
    let colors = |info: ModeInfo| info.with_mode_colors(1, 1, &[Rgb::BLACK]);
    let speed = |info: ModeInfo| info.with_speed(SPEED_MIN, SPEED_MAX, SPEED_DEFAULT);
    let brightness =
        |info: ModeInfo| info.with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_DEFAULT);

    vec![
        ModeInfo::new("Off", MODE_OFF),
        colors(ModeInfo::new("Static", MODE_STATIC)),
        brightness(speed(colors(ModeInfo::new("Breathing", MODE_BREATHING)))),
        brightness(speed(colors(ModeInfo::new("Strobe", MODE_STROBE)))),
        brightness(speed(ModeInfo::new("Cycling", MODE_CYCLING))),
        brightness(speed(ModeInfo::new("Random", MODE_RANDOM))),
        speed(ModeInfo::new("Wave", MODE_WAVE)),
        brightness(speed(ModeInfo::new("Water", MODE_WATER)))
            .with_directions(ModeFlags::DIRECTION_LR, Direction::Right),
        ModeInfo::new("Direct", MODE_DIRECT).with_per_led_colors(),
    ]
}

/// The Direct mode colour feature report; colours beyond 100 are dropped.
fn color_report(area: u8, colors: &[Rgb]) -> [u8; COLOR_REPORT_LEN] {
    let mut report = [0u8; COLOR_REPORT_LEN];
    report[0] = CMD_PER_LED;
    report[1] = area;

    for (index, color) in colors.iter().take(MAX_LEDS).enumerate() {
        report[2 + index * 3] = color.r;
        report[3 + index * 3] = color.g;
        report[4 + index * 3] = color.b;
    }

    report
}

// ---------------------------------------------------------------------------
// Transport
// ---------------------------------------------------------------------------

trait Port: Send {
    fn write(&mut self, data: &[u8]) -> io::Result<()>;
    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Port for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        HidDevice::write(self, data).map(|_| ())
    }

    fn send_feature_report(&mut self, data: &[u8]) -> io::Result<()> {
        HidDevice::send_feature_report(self, data).map(|_| ())
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

struct JginyueDevice<P: Port> {
    info: DeviceInfo,
    port: P,
    /// Whether the area was switched to the Direct mode (OpenRGB
    /// `Mode_active == DIRECT`).
    direct: [bool; ZONES],
    /// The direction byte of the area configuration (OpenRGB
    /// `device_config[].Direction`), set by the modes.
    direction: [u8; ZONES],
}

impl<P: Port> JginyueDevice<P> {
    fn new(info: DeviceInfo, port: P) -> JginyueDevice<P> {
        JginyueDevice {
            info,
            port,
            direct: [false; ZONES],
            direction: [DIRECTION_RIGHT; ZONES],
        }
    }

    fn leds(&self, zone: usize) -> usize {
        self.info.zones[zone].led_count
    }

    fn write_config(&mut self, zone: usize) -> Result<(), Error> {
        let report = area_config_report(
            zone as u8 + 1,
            self.leds(zone) as u8,
            self.direction[zone],
            self.direct[zone],
        );
        self.port
            .write(&report)
            .map_err(|err| Error::io("jginyue: area configuration write failed", err))
    }
}

impl<P: Port> Device for JginyueDevice<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let total = self.info.led_count();

        if colors.len() != total {
            return Err(Error::config(format!(
                "{}: expected {total} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        for zone in 0..ZONES {
            let leds = self.leds(zone);

            if leds == 0 {
                continue;
            }

            if !self.direct[zone] {
                self.direct[zone] = true;
                self.write_config(zone)?;
            }

            let offset = self.info.zone_offset(zone);
            let report = color_report(zone as u8 + 1, &colors[offset..offset + leds]);
            self.port
                .send_feature_report(&report)
                .map_err(|err| Error::io("jginyue: colour report failed", err))?;
        }

        Ok(())
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        if zone >= ZONES {
            return Err(Error::unsupported(format!(
                "{}: no zone {zone}",
                self.info.name
            )));
        }

        if leds > MAX_LEDS {
            return Err(Error::config(format!(
                "{}: a header takes at most {MAX_LEDS} LEDs, got {leds}",
                self.info.name
            )));
        }

        self.info.zones[zone].led_count = leds;
        self.write_config(zone)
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
            .ok_or_else(|| Error::unsupported(format!("{}: no such mode", self.info.name)))?;

        if mode.value == MODE_DIRECT {
            return self.set_colors(colors);
        }

        let direction = if mode.has(ModeFlags::DIRECTION_LR) {
            settings.direction.openrgb_value() as u8
        } else {
            DIRECTION_RIGHT
        };
        let speed = if mode.has_speed() {
            settings.speed as u8
        } else {
            SPEED_DEFAULT as u8
        };
        let brightness = if mode.has_brightness() {
            settings.brightness as u8
        } else {
            BRIGHTNESS_DEFAULT as u8
        };
        let color = if mode.has_mode_colors() && settings.color_mode == ColorMode::ModeSpecific {
            settings.colors.first().copied().unwrap_or(DEFAULT_COLOR)
        } else {
            DEFAULT_COLOR
        };

        for zone in 0..ZONES {
            self.direct[zone] = false;
            self.direction[zone] = direction;
            self.write_config(zone)?;
            thread::sleep(MODE_PAUSE);

            let report = mode_report(zone as u8 + 1, mode.value as u8, color, brightness, speed);
            self.port
                .write(&report)
                .map_err(|err| Error::io("jginyue: mode report failed", err))?;
        }

        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Detection
// ---------------------------------------------------------------------------

/// The ids of the controller nodes: the plain stable id for the first node of
/// a device, `#2`, `#3`, ... for the others.
fn candidates(nodes: &[HidDeviceInfo]) -> Vec<(&HidDeviceInfo, String)> {
    let mut seen: HashMap<String, usize> = HashMap::new();

    nodes
        .iter()
        .filter(|node| node.matches(JGINYUE_VID, MOTHERBOARD_PID))
        .map(|node| {
            let base = node.stable_id();
            let count = seen.entry(base.clone()).or_insert(0);
            *count += 1;
            let id = if *count == 1 {
                base
            } else {
                format!("{base}#{count}")
            };
            (node, id)
        })
        .collect()
}

fn device_info(node: &HidDeviceInfo, id: String, board_name: &str) -> DeviceInfo {
    DeviceInfo {
        id,
        name: format!("JGINYUE {board_name}"),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Motherboard,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: (1..=ZONES)
            .map(|number| {
                ZoneInfo::resizable(format!("Addressable RGB Header {number}"), 0, 0, MAX_LEDS)
            })
            .collect(),
    }
}

struct JginyueInternalUsb;

impl Driver for JginyueInternalUsb {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes = ctx.hid_devices().to_vec();
        let board_name = ctx.dmi().board_name.clone();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, id) in candidates(&nodes) {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            match node.open() {
                Ok(port) => {
                    let info = device_info(node, id, &board_name);
                    devices.push(Box::new(JginyueDevice::new(info, port)));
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
    if controller.vendor != VENDOR || controller.description != DESCRIPTION {
        return None;
    }

    let path = controller.hid_path()?;
    let (_, id) = candidates(nodes)
        .into_iter()
        .find(|(node, _)| node.path.as_os_str() == path)?;
    let colors = controller.effective_colors();

    Some(DeviceConfig {
        zone_sizes: controller.zone_sizes(),
        ..DeviceConfig::new(id, controller.name.clone(), colors)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ModeChoice};
    use std::path::PathBuf;

    #[derive(Default)]
    struct Mock {
        writes: Vec<Vec<u8>>,
        features: Vec<Vec<u8>>,
    }

    impl Port for Mock {
        fn write(&mut self, data: &[u8]) -> io::Result<()> {
            self.writes.push(data.to_vec());
            Ok(())
        }

        fn send_feature_report(&mut self, data: &[u8]) -> io::Result<()> {
            self.features.push(data.to_vec());
            Ok(())
        }
    }

    fn node(path: &str, phys: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: JGINYUE_VID,
            product_id: MOTHERBOARD_PID,
            interface_number: Some(0),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: phys.to_string(),
            usages: vec![HidUsage { page: 1, usage: 0 }],
        }
    }

    fn device() -> JginyueDevice<Mock> {
        let info = device_info(
            &node("/dev/hidraw2", "usb-0000:0d:00.0-3/input0"),
            "x".into(),
            "B650",
        );
        JginyueDevice::new(info, Mock::default())
    }

    fn run_mode(dev: &mut JginyueDevice<Mock>, choice: ModeChoice) {
        let modes = dev.modes();
        let index = crate::mode::find_mode(&modes, &choice.name).unwrap();
        let settings = modes[index].settings(&choice);
        let colors = vec![Rgb::BLACK; dev.info().led_count()];
        dev.set_mode(index, &settings, &colors).unwrap();
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = device().modes();
        assert!(check_modes(&modes).is_empty());
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Off",
                "Static",
                "Breathing",
                "Strobe",
                "Cycling",
                "Random",
                "Wave",
                "Water",
                "Direct"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(
            values,
            [0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x17, 0x19, 0x20]
        );
        assert!(!modes[1].has_speed() && modes[1].has_mode_colors());
        assert!(modes[6].has_speed() && !modes[6].has_brightness());
        assert_eq!(modes[7].defaults.direction, Direction::Right);
        assert_eq!(modes[2].defaults.speed, 0x80);
        assert_eq!(modes[2].defaults.brightness, 0xFF);
        assert_eq!(modes[8].defaults.color_mode, ColorMode::PerLed);
    }

    #[test]
    fn static_mode_sends_colour_for_both_areas() {
        let mut dev = device();
        dev.resize_zone(0, 4).unwrap();
        dev.port.writes.clear();
        let mut choice = ModeChoice::new("Static");
        choice.colors = Some(vec![Rgb::new(1, 2, 3)]);
        run_mode(&mut dev, choice);

        assert_eq!(dev.port.writes.len(), 4);
        assert_eq!(dev.port.writes[0][..6], [0x05, 1, 4, 1, 0, 0]);
        assert_eq!(
            dev.port.writes[1][..8],
            [0x06, 1, 0x11, 1, 2, 3, 0xFF, 0x80]
        );
        assert_eq!(dev.port.writes[2][..6], [0x05, 2, 0, 1, 0, 0]);
        assert_eq!(
            dev.port.writes[3][..8],
            [0x06, 2, 0x11, 1, 2, 3, 0xFF, 0x80]
        );
        assert!(dev.port.features.is_empty());
    }

    #[test]
    fn breathing_sends_speed_and_brightness() {
        let mut dev = device();
        let mut choice = ModeChoice::new("Breathing");
        choice.speed = Some(0x20);
        choice.brightness = Some(0x40);
        choice.colors = Some(vec![Rgb::new(9, 8, 7)]);
        run_mode(&mut dev, choice);
        assert_eq!(
            dev.port.writes[1][..8],
            [0x06, 1, 0x12, 9, 8, 7, 0x40, 0x20]
        );
    }

    #[test]
    fn colourless_modes_send_white_and_defaults() {
        let mut dev = device();
        run_mode(&mut dev, ModeChoice::new("Wave"));
        assert_eq!(
            dev.port.writes[1][..8],
            [0x06, 1, 0x17, 255, 255, 255, 0xFF, 0x80]
        );
        dev.port.writes.clear();
        run_mode(&mut dev, ModeChoice::new("Off"));
        assert_eq!(
            dev.port.writes[1][..8],
            [0x06, 1, 0x10, 255, 255, 255, 0xFF, 0x80]
        );
    }

    #[test]
    fn water_direction_stays_in_the_area_configuration() {
        let mut dev = device();
        let mut choice = ModeChoice::new("Water");
        choice.direction = Some(Direction::Right);
        run_mode(&mut dev, choice);
        assert_eq!(dev.port.writes[0][..6], [0x05, 1, 0, 1, 1, 0]);

        let mut choice = ModeChoice::new("Water");
        choice.direction = Some(Direction::Left);
        run_mode(&mut dev, choice);
        assert_eq!(dev.port.writes[4][4], 0);

        // a mode without a direction resets it, like OpenRGB's default
        run_mode(&mut dev, ModeChoice::new("Cycling"));
        assert_eq!(dev.port.writes[8][4], 0);
    }

    #[test]
    fn direct_mode_and_colours_after_a_mode() {
        let mut dev = device();
        dev.resize_zone(0, 1).unwrap();
        dev.set_colors(&[Rgb::WHITE]).unwrap();
        run_mode(&mut dev, ModeChoice::new("Cycling"));
        dev.port.writes.clear();
        dev.port.features.clear();

        // Direct goes through set_colors: the area is switched back first
        let modes = dev.modes();
        let settings = modes[8].settings(&ModeChoice::new("Direct"));
        dev.set_mode(8, &settings, &[Rgb::new(5, 5, 5)]).unwrap();
        assert_eq!(dev.port.writes.len(), 1);
        assert_eq!(dev.port.writes[0][..6], [0x05, 1, 1, 1, 0, 1]);
        assert_eq!(dev.port.features[0][..5], [0x04, 1, 5, 5, 5]);
        assert!(dev.set_mode(9, &settings, &[]).is_err());
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = [Rgb::new(1, 1, 1), Rgb::new(2, 2, 2), Rgb::new(3, 3, 3)];
        let mut fresh = device();
        fresh.resize_zone(0, 2).unwrap();
        fresh.resize_zone(1, 1).unwrap();
        fresh.port.writes.clear();
        fresh.set_colors(&colors).unwrap();
        assert_eq!(fresh.port.writes.len(), 2);

        // The direction byte (4) of the area configuration is the one the
        // last mode left there, as in OpenRGB; it does not matter to Direct
        let without_direction = |writes: &[Vec<u8>]| -> Vec<Vec<u8>> {
            writes
                .iter()
                .map(|write| {
                    let mut write = write.clone();
                    write[4] = 0;
                    write
                })
                .collect()
        };

        for name in ["Off", "Static", "Breathing", "Cycling", "Wave", "Water"] {
            let mut dev = device();
            dev.resize_zone(0, 2).unwrap();
            dev.resize_zone(1, 1).unwrap();
            dev.set_colors(&colors).unwrap();
            run_mode(&mut dev, ModeChoice::new(name));
            dev.port.writes.clear();
            dev.port.features.clear();

            dev.set_colors(&colors).unwrap();

            // Every area is switched back to Direct, then gets its colours
            assert_eq!(
                without_direction(&dev.port.writes),
                without_direction(&fresh.port.writes),
                "after {name}"
            );
            assert_eq!(dev.port.writes[0][5], 1);
            assert_eq!(dev.port.writes[1][5], 1);
            assert_eq!(dev.port.features, fresh.port.features, "after {name}");
        }
    }

    #[test]
    fn config_report_layout() {
        let report = area_config_report(2, 30, 0, true);
        assert_eq!(report[..7], [0x05, 2, 30, 1, 0, 1, 0]);
        assert_eq!(report.len(), 16);
        assert_eq!(area_config_report(1, 5, 0, false)[5], 0);
    }

    #[test]
    fn colour_report_layout() {
        let report = color_report(1, &[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);
        assert_eq!(report.len(), 302);
        assert_eq!(report[..8], [0x04, 1, 1, 2, 3, 4, 5, 6]);
        assert!(report[8..].iter().all(|&byte| byte == 0));

        let full = color_report(2, &[Rgb::new(9, 9, 9); 100]);
        assert_eq!(full[299..302], [9, 9, 9]);
        assert_eq!(color_report(2, &[Rgb::WHITE; 120])[301], 255);
    }

    #[test]
    fn zones_start_empty_and_resizable() {
        let dev = device();
        assert_eq!(dev.info().name, "JGINYUE B650");
        assert_eq!(dev.info().led_count(), 0);
        assert_eq!(dev.info().zones[1].name, "Addressable RGB Header 2");
        assert_eq!(dev.info().zones[0].resizable, Some((0, 100)));
    }

    #[test]
    fn resize_then_colours() {
        let mut dev = device();
        dev.resize_zone(0, 2).unwrap();
        dev.resize_zone(1, 1).unwrap();
        assert_eq!(dev.port.writes[0][..6], [0x05, 1, 2, 1, 0, 0]);
        assert_eq!(dev.port.writes[1][..6], [0x05, 2, 1, 1, 0, 0]);
        assert_eq!(dev.info().led_count(), 3);

        let colors = [Rgb::new(1, 1, 1), Rgb::new(2, 2, 2), Rgb::new(3, 3, 3)];
        dev.set_colors(&colors).unwrap();

        // Direct mode is switched on once per area, before its colours
        assert_eq!(dev.port.writes.len(), 4);
        assert_eq!(dev.port.writes[2][..6], [0x05, 1, 2, 1, 0, 1]);
        assert_eq!(dev.port.writes[3][..6], [0x05, 2, 1, 1, 0, 1]);
        assert_eq!(dev.port.features.len(), 2);
        assert_eq!(dev.port.features[0][..8], [0x04, 1, 1, 1, 1, 2, 2, 2]);
        assert_eq!(dev.port.features[1][..5], [0x04, 2, 3, 3, 3]);

        dev.set_colors(&colors).unwrap();
        assert_eq!(dev.port.writes.len(), 4);
        assert_eq!(dev.port.features.len(), 4);
    }

    #[test]
    fn empty_zones_are_not_written() {
        let mut dev = device();
        dev.resize_zone(1, 1).unwrap();
        dev.port.writes.clear();
        dev.set_colors(&[Rgb::WHITE]).unwrap();
        assert_eq!(dev.port.features.len(), 1);
        assert_eq!(dev.port.features[0][1], 2);
        assert_eq!(dev.port.writes.len(), 1);
    }

    #[test]
    fn rejects_bad_requests() {
        let mut dev = device();
        assert!(dev.resize_zone(0, 101).is_err());
        assert!(dev.resize_zone(2, 1).is_err());
        assert!(dev.set_colors(&[Rgb::WHITE]).is_err());
        assert!(dev.port.writes.is_empty());
    }

    #[test]
    fn duplicate_nodes_get_numbered_ids() {
        let nodes = vec![
            node("/dev/hidraw2", "usb-0000:0d:00.0-3/input0"),
            node("/dev/hidraw3", "usb-0000:0d:00.0-3/input1"),
        ];
        let found = candidates(&nodes);
        assert_eq!(found[0].1, "hid:0416:a125:usb-0000:0d:00.0-3");
        assert_eq!(found[1].1, "hid:0416:a125:usb-0000:0d:00.0-3#2");
    }

    #[test]
    fn imports_with_zone_sizes() {
        let nodes = vec![node("/dev/hidraw2", "usb-0000:0d:00.0-3/input0")];
        let controller = OpenRgbController {
            name: "JGINYUE B650".into(),
            vendor: "JGINYUE".into(),
            description: "JGINYUE USB ARGB Device".into(),
            location: "HID: /dev/hidraw2".into(),
            zones: vec![
                crate::openrgb::OpenRgbZone {
                    leds_count: 2,
                    ..Default::default()
                },
                crate::openrgb::OpenRgbZone::default(),
            ],
            colors: vec![Rgb::new(1, 2, 3); 2],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.zone_sizes, [2, 0]);
        assert_eq!(config.colors.len(), 2);
        assert!(config.id.starts_with("hid:0416:a125:"));
    }
}
