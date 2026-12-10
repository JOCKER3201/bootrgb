// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Wushi L50 / JSAUX RGB docking station.
//!
//! Ported from OpenRGB release 1.1 `Controllers/WushiController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `DetectWushiL50USBControllers`, `WushiL50USBController::setMode` and the
//! four "Dock Zone" LEDs of `RGBController_WushiL50USB`.
//!
//! Matching, as OpenRGB's `REGISTER_HID_WRAPPED_DETECTOR`: vendor 0x306F,
//! product 0x1234, any interface and usage. OpenRGB would create one
//! controller per usage pair of a node; here one hidraw node is one device.
//! Detection only opens the node; it writes nothing.
//!
//! `set_colors` sends OpenRGB's "Direct" mode: a 65 byte feature report
//! (report id 0x16 is the first byte on Linux) with the static effect (1),
//! the slowest speed (1), high brightness (2), four RGB colours at offsets
//! 4, 7, 10 and 13 and both wave direction bytes 0. The lighting modes are
//! those of `RGBController_WushiL50USB` (Direct, Breathing, Rainbow Wave,
//! Spectrum Cycle, Race Cycle, Stacking): `DeviceUpdateMode` resets the
//! state (static effect, slowest speed, low brightness, no wave direction),
//! sets the effect, and takes colours, direction, speed and brightness from
//! the mode where it has them. Like OpenRGB's `WushiL50State`, the four
//! zone colours survive between packets (white at the start), so an effect
//! without colours of its own repeats the last colours sent. Nothing is
//! stored; the device has no save command. The `0xCC` report id OpenRGB
//! prepends on Windows is not used.
//!
//! Device id: `hid:306f:1234:<serial or port path>`.

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "wushi_l50";
const DEVICE_NAME: &str = "JSAUX RGB Docking Station";
const VENDOR: &str = "Wushi";
const ZONE_NAME: &str = "Dock";

const VENDOR_ID: u16 = 0x306F;
const PRODUCT_ID: u16 = 0x1234;

const PACKET_LEN: usize = 65;
const LED_COUNT: usize = 4;
const REPORT_ID: u8 = 0x16;
/// `WUSHI_L50_EFFECT_*`.
const EFFECT_STATIC: u8 = 1;
const EFFECT_BREATH: u8 = 3;
const EFFECT_WAVE: u8 = 4;
const EFFECT_SMOOTH: u8 = 6;
const EFFECT_RACE: u8 = 8;
const EFFECT_STACK: u8 = 10;
/// `WUSHI_L50_SPEED_SLOWEST` and `WUSHI_L50_SPEED_FASTEST`.
const SPEED_SLOWEST: u8 = 1;
const SPEED_FASTEST: u8 = 4;
/// The initial speed of every mode with one (`WUSHI_L50_SPEED_FAST`).
const SPEED_FAST: u8 = 3;
/// `WUSHI_L50_BRIGHTNESS_LOW` and `WUSHI_L50_BRIGHTNESS_HIGH`.
const BRIGHTNESS_LOW: u8 = 1;
const BRIGHTNESS_HIGH: u8 = 2;

/// The LED names OpenRGB gives the four dock zones.
pub const LED_NAMES: [&str; LED_COUNT] =
    ["Dock Zone 1", "Dock Zone 2", "Dock Zone 3", "Dock Zone 4"];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(WushiL50Driver)]
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
}

/// `WushiL50USBController::setMode` with the Linux offset. `wave` holds the
/// `wave_ltr` and `wave_rtl` bytes.
fn packet(
    effect: u8,
    speed: u8,
    brightness: u8,
    colors: &[Rgb; LED_COUNT],
    wave: (u8, u8),
) -> [u8; PACKET_LEN] {
    let mut buffer = [0u8; PACKET_LEN];

    buffer[0x00] = REPORT_ID;
    buffer[0x01] = effect;
    buffer[0x02] = speed;
    buffer[0x03] = brightness;

    for (index, color) in colors.iter().enumerate() {
        let offset = 0x04 + index * 3;
        buffer[offset..offset + 3].copy_from_slice(&[color.r, color.g, color.b]);
    }

    buffer[0x11] = wave.0;
    buffer[0x12] = wave.1;
    buffer
}

/// The `RGBController_WushiL50USB` constructor.
fn mode_list() -> Vec<ModeInfo> {
    let speed = |mode: ModeInfo| {
        mode.with_speed(
            u32::from(SPEED_SLOWEST),
            u32::from(SPEED_FASTEST),
            u32::from(SPEED_FAST),
        )
    };
    let brightness = |mode: ModeInfo| {
        mode.with_brightness(
            u32::from(BRIGHTNESS_LOW),
            u32::from(BRIGHTNESS_HIGH),
            u32::from(BRIGHTNESS_HIGH),
        )
    };

    vec![
        brightness(ModeInfo::new("Direct", u32::from(EFFECT_STATIC)).with_per_led_colors()),
        speed(
            ModeInfo::new("Breathing", u32::from(EFFECT_BREATH)).with_mode_colors(
                1,
                1,
                &[Rgb::BLACK],
            ),
        ),
        speed(
            ModeInfo::new("Rainbow Wave", u32::from(EFFECT_WAVE))
                .with_random_colors()
                .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        ),
        speed(ModeInfo::new("Spectrum Cycle", u32::from(EFFECT_SMOOTH)).with_random_colors()),
        speed(
            ModeInfo::new("Race Cycle", u32::from(EFFECT_RACE))
                .with_random_colors()
                .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        ),
        brightness(speed(
            ModeInfo::new("Stacking", u32::from(EFFECT_STACK))
                .with_random_colors()
                .with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        )),
    ]
}

/// `RGBController_WushiL50USB::DeviceUpdateMode`: the packet for `mode`.
/// `zones` is the state's four zone colours; per-LED colours (`colors`) and
/// the mode's own colour replace them first, as in OpenRGB.
fn mode_packet(
    mode: &ModeInfo,
    settings: &ModeSettings,
    zones: &mut [Rgb; LED_COUNT],
    colors: &[Rgb; LED_COUNT],
) -> [u8; PACKET_LEN] {
    match settings.color_mode {
        ColorMode::PerLed => *zones = *colors,
        ColorMode::ModeSpecific => {
            if let Some(color) = settings.colors.first() {
                zones[0] = *color;
            }
        }
        ColorMode::None | ColorMode::Random => {}
    }

    let wave = if mode.has(ModeFlags::DIRECTION_LR) {
        if settings.direction == Direction::Left {
            (1, 0)
        } else {
            (0, 1)
        }
    } else {
        (0, 0)
    };
    let speed = if mode.has_speed() {
        settings.speed as u8
    } else {
        SPEED_SLOWEST
    };
    let brightness = if mode.has_brightness() {
        settings.brightness as u8
    } else {
        BRIGHTNESS_LOW
    };

    packet(mode.value as u8, speed, brightness, zones, wave)
}

/// Feature report output, so the write sequences can be tested.
trait Sink {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
        self.send_feature_report(data).map(|_| ())
    }
}

/// Every report carries the effect, speed, brightness, colours and wave
/// directions, so the next `set_colors` after an effect mode replaces the
/// effect; `zones` only feeds the effects that have no colours of their own.
struct WushiL50<S = HidDevice> {
    info: DeviceInfo,
    device: S,
    /// OpenRGB's `WushiL50State` zone colours: what the last packet carried.
    zones: [Rgb; LED_COUNT],
}

impl<S: Sink + Send> Device for WushiL50<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let colors: &[Rgb; LED_COUNT] = colors.try_into().map_err(|_| {
            Error::config(format!(
                "{}: expected {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            ))
        })?;

        self.zones = *colors;

        self.device
            .send_feature(&packet(
                EFFECT_STATIC,
                SPEED_SLOWEST,
                BRIGHTNESS_HIGH,
                colors,
                (0, 0),
            ))
            .map_err(|err| Error::io(format!("{}: sending the colours", self.info.name), err))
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
            .ok_or_else(|| Error::unsupported(format!("{}: no mode {index}", self.info.name)))?;
        let colors: &[Rgb; LED_COUNT] = colors.try_into().map_err(|_| {
            Error::config(format!(
                "{}: expected {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            ))
        })?;
        let packet = mode_packet(&mode, settings, &mut self.zones, colors);

        self.device
            .send_feature(&packet)
            .map_err(|err| Error::io(format!("{}: sending the mode", self.info.name), err))
    }
}

/// `base` for the first device with that id, then `base#2`, `base#3`, ...
fn unique_id(base: String, used: &mut Vec<String>) -> String {
    let count = used.iter().filter(|id| **id == base).count();
    used.push(base.clone());

    if count == 0 {
        base
    } else {
        format!("{base}#{}", count + 1)
    }
}

fn device_info(info: &HidDeviceInfo, id: String) -> DeviceInfo {
    DeviceInfo {
        id,
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Other,
        location: info.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed(ZONE_NAME, LED_COUNT)],
    }
}

/// The hidraw node a profile's `HID: /dev/hidrawN` location names, as it is
/// now.
fn resolve_node(controller: &OpenRgbController) -> Option<HidDeviceInfo> {
    let path = controller.hid_path()?;
    let node = Path::new(path).file_name()?.to_str()?;

    hid::read_device_info(
        &Path::new("/sys/class/hidraw").join(node),
        PathBuf::from(path),
    )
}

struct WushiL50Driver;

impl Driver for WushiL50Driver {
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
        let mut used = Vec::new();

        for info in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            match info.open() {
                Ok(device) => {
                    let id = unique_id(info.stable_id(), &mut used);

                    devices.push(Box::new(WushiL50 {
                        info: device_info(info, id),
                        device,
                        zones: [Rgb::WHITE; LED_COUNT],
                    }));
                }
                Err(err) => ctx.log(format!("cannot open {}: {err}", info.path.display())),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR {
            return None;
        }

        let info = resolve_node(controller).filter(is_supported)?;
        let colors = controller.effective_colors();

        (colors.len() == LED_COUNT)
            .then(|| DeviceConfig::new(info.stable_id(), controller.name.clone(), colors))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::mode::{check_modes, ModeChoice};

    fn node(product_id: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw8"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id,
            interface_number: Some(0),
            serial: "L50-0001".into(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-4/input0".into(),
            usages: vec![HidUsage {
                page: 0xFF00,
                usage: 1,
            }],
        }
    }

    #[test]
    fn matches_vendor_and_product_only() {
        assert!(is_supported(&node(0x1234)));
        assert!(!is_supported(&node(0x1235)));
    }

    #[test]
    fn packet_layout() {
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
        ];
        let packet = packet(
            EFFECT_STATIC,
            SPEED_SLOWEST,
            BRIGHTNESS_HIGH,
            &colors,
            (0, 0),
        );

        assert_eq!(packet.len(), 65);
        assert_eq!(
            &packet[..17],
            &[0x16, 1, 1, 2, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 0]
        );
        assert!(packet[16..].iter().all(|byte| *byte == 0));
    }

    #[test]
    fn mode_list_is_consistent() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(
            modes.iter().map(|m| m.name.as_str()).collect::<Vec<_>>(),
            [
                "Direct",
                "Breathing",
                "Rainbow Wave",
                "Spectrum Cycle",
                "Race Cycle",
                "Stacking"
            ]
        );
        assert_eq!(
            modes.iter().map(|m| m.value).collect::<Vec<_>>(),
            [1, 3, 4, 6, 8, 10]
        );
        assert_eq!((modes[0].brightness_min, modes[0].brightness_max), (1, 2));
        assert!(!modes[0].has_speed());
        assert_eq!(modes[1].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!((modes[1].colors_min, modes[1].colors_max), (1, 1));
        assert_eq!(modes[2].defaults.speed, 3);
        assert!(modes[5].has_brightness() && modes[5].has_speed());
        assert!(!modes[3].has(ModeFlags::DIRECTION_LR));
    }

    fn settings_of(mode: &ModeInfo) -> ModeSettings {
        mode.settings(&ModeChoice::new(mode.name.clone()))
    }

    #[test]
    fn direct_carries_the_four_colours_and_brightness() {
        let modes = mode_list();
        let mut zones = [Rgb::WHITE; LED_COUNT];
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
        ];
        let mut settings = settings_of(&modes[0]);
        settings.brightness = 1;
        let packet = mode_packet(&modes[0], &settings, &mut zones, &colors);

        assert_eq!(&packet[..4], &[0x16, 1, 1, 1]);
        assert_eq!(&packet[4..16], &[1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]);
        assert_eq!(&packet[0x11..0x13], &[0, 0]);
        assert_eq!(zones, colors);

        // At the default brightness it is what set_colors sends
        let settings = settings_of(&modes[0]);
        let direct = mode_packet(&modes[0], &settings, &mut zones, &colors);
        assert_eq!(
            direct,
            packet_for(&colors, EFFECT_STATIC, SPEED_SLOWEST, BRIGHTNESS_HIGH)
        );
    }

    fn packet_for(colors: &[Rgb; LED_COUNT], effect: u8, speed: u8, brightness: u8) -> [u8; 65] {
        packet(effect, speed, brightness, colors, (0, 0))
    }

    #[test]
    fn breathing_sets_zone_zero_and_keeps_the_other_colours() {
        let modes = mode_list();
        let old = [Rgb::new(1, 1, 1), Rgb::new(2, 2, 2), Rgb::WHITE, Rgb::BLACK];
        let mut zones = old;
        let mut settings = settings_of(&modes[1]);
        settings.colors = vec![Rgb::new(0xAA, 0xBB, 0xCC)];
        settings.speed = 2;
        let packet = mode_packet(&modes[1], &settings, &mut zones, &[Rgb::BLACK; 4]);

        // Effect 3, speed 2, brightness reset to low
        assert_eq!(&packet[..4], &[0x16, 3, 2, 1]);
        assert_eq!(&packet[4..7], &[0xAA, 0xBB, 0xCC]);
        assert_eq!(&packet[7..10], &[2, 2, 2]);
        assert_eq!(&packet[10..16], &[255, 255, 255, 0, 0, 0]);
    }

    #[test]
    fn wave_direction_sets_the_two_direction_bytes() {
        let modes = mode_list();
        let mut zones = [Rgb::WHITE; LED_COUNT];
        let mut settings = settings_of(&modes[2]);
        assert_eq!(settings.color_mode, ColorMode::Random);

        // Left (OpenRGB direction 0): ltr 1, rtl 0
        let packet = mode_packet(&modes[2], &settings, &mut zones, &[Rgb::BLACK; 4]);
        assert_eq!(&packet[..4], &[0x16, 4, 3, 1]);
        assert_eq!(&packet[0x11..0x13], &[1, 0]);
        // Random colours leave the zone state alone
        assert_eq!(&packet[4..16], &[255; 12]);

        settings.direction = Direction::Right;
        let packet = mode_packet(&modes[2], &settings, &mut zones, &[Rgb::BLACK; 4]);
        assert_eq!(&packet[0x11..0x13], &[0, 1]);

        // Spectrum Cycle has no direction
        let cycle = mode_packet(
            &modes[3],
            &settings_of(&modes[3]),
            &mut zones,
            &[Rgb::BLACK; 4],
        );
        assert_eq!(&cycle[..4], &[0x16, 6, 3, 1]);
        assert_eq!(&cycle[0x11..0x13], &[0, 0]);
    }

    #[test]
    fn stacking_takes_brightness_speed_and_direction() {
        let modes = mode_list();
        let mut zones = [Rgb::WHITE; LED_COUNT];
        let mut settings = settings_of(&modes[5]);
        settings.speed = 4;
        settings.brightness = 1;
        settings.direction = Direction::Right;
        let packet = mode_packet(&modes[5], &settings, &mut zones, &[Rgb::BLACK; 4]);

        assert_eq!(&packet[..4], &[0x16, 10, 4, 1]);
        assert_eq!(&packet[0x11..0x13], &[0, 1]);
    }

    #[derive(Default)]
    struct Recorder {
        sent: Vec<Vec<u8>>,
    }

    impl Sink for Recorder {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
            self.sent.push(data.to_vec());
            Ok(())
        }
    }

    fn dock() -> WushiL50<Recorder> {
        WushiL50 {
            info: device_info(&node(0x1234), "hid:test".into()),
            device: Recorder::default(),
            zones: [Rgb::WHITE; LED_COUNT],
        }
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = [
            Rgb::new(1, 2, 3),
            Rgb::new(4, 5, 6),
            Rgb::new(7, 8, 9),
            Rgb::new(10, 11, 12),
        ];
        let mut fresh = dock();
        fresh.set_colors(&colors).unwrap();
        assert_eq!(
            fresh.device.sent,
            [packet_for(&colors, EFFECT_STATIC, SPEED_SLOWEST, BRIGHTNESS_HIGH).to_vec()]
        );

        for index in 1..mode_list().len() {
            let mut wushi = dock();
            let modes = wushi.modes();
            let settings = settings_of(&modes[index]);

            wushi.set_mode(index, &settings, &[Rgb::WHITE; 4]).unwrap();
            assert_ne!(wushi.device.sent, fresh.device.sent);

            // The static effect, slowest speed, high brightness and no wave
            // direction come back with the colours
            wushi.device.sent.clear();
            wushi.set_colors(&colors).unwrap();
            assert_eq!(
                wushi.device.sent, fresh.device.sent,
                "after {}",
                modes[index].name
            );
        }
    }

    #[test]
    fn describes_the_device() {
        let info = node(0x1234);
        let described = device_info(&info, info.stable_id());

        assert_eq!(described.id, "hid:306f:1234:L50-0001");
        assert_eq!(described.name, "JSAUX RGB Docking Station");
        assert_eq!(described.vendor, "Wushi");
        assert_eq!(described.zones, vec![ZoneInfo::fixed("Dock", 4)]);
        assert_eq!(LED_NAMES[3], "Dock Zone 4");
    }

    #[test]
    fn numbers_duplicate_ids() {
        let mut used = Vec::new();

        assert_eq!(unique_id("hid:a".into(), &mut used), "hid:a");
        assert_eq!(unique_id("hid:a".into(), &mut used), "hid:a#2");
    }

    #[test]
    fn ignores_foreign_profiles() {
        let controller = OpenRgbController {
            vendor: "Other".into(),
            location: "HID: /dev/hidraw8".into(),
            colors: vec![Rgb::WHITE; 4],
            ..OpenRgbController::default()
        };

        assert!(WushiL50Driver.import_openrgb(&controller).is_none());
    }
}
