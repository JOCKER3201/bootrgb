// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Gigabyte Aorus M2 mouse (Holtek controller, USB feature reports).
//!
//! Ported from OpenRGB's `GigabyteAorusMouseController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! detector registration and the colour frames.
//!
//! Matching (OpenRGB `REGISTER_HID_DETECTOR_IPU`): vendor id 0x1044,
//! product id 0x7A40, USB interface 3, usage page 0xFF01, usage 1.
//! Detection only opens the hidraw node; it sends nothing.
//!
//! The mouse has one LED. [`Device::set_colors`] sends what OpenRGB sends
//! when its Direct mode is chosen and a colour is set, as two 8-byte
//! feature reports (the first byte is the report id):
//!
//! 1. `CC 01 64 R G B 00 00`: the hardware Static effect at full
//!    brightness (100) in the colour. OpenRGB's Direct mode cannot change
//!    the brightness through the direct frame, so it sets it this way.
//! 2. `CD 00 R G B 00 00 00`: the direct colour frame.
//!
//! OpenRGB lists none of its modes for this mouse as "save", and no frame
//! here is a save or flash command, but frame 1 is a hardware effect: the
//! mouse may keep showing it after a power cycle. See the risks reported
//! with the driver.
//!
//! Modes (OpenRGB `RGBController_GigabyteAorusMouse`): Direct, Static,
//! Breathing, Spectrum Cycle, Flashing, Double Flash and Off. All of them
//! send the `CC` effect report of `SetMode`; Direct sends it with the
//! chosen brightness and then the `CD` direct frame. Effects with one
//! colour of their own send it in the report, the others send black.
//! OpenRGB's "Off" is the Static effect value with brightness 0 and black.
//! None of the reports is a save command, but they are hardware effects
//! (see above).

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const HOLTEK_VID: u16 = 0x1044;
const AORUS_M2_PID: u16 = 0x7A40;
const INTERFACE: u8 = 3;
const USAGE_PAGE: u16 = 0xFF01;
const USAGE: u16 = 0x01;

const NAME: &str = "Gigabyte Aorus M2";

const REPORT_SIZE: usize = 8;
const DIRECT_CMD: u8 = 0xCD;
const HARDWARE_CMD: u8 = 0xCC;

const DIRECT_MODE_VALUE: u32 = 0x00;
const STATIC_MODE_VALUE: u8 = 0x01;
const PULSE_MODE_VALUE: u32 = 0x02;
const COLOR_CYCLE_MODE_VALUE: u32 = 0x03;
const FLASH_MODE_VALUE: u32 = 0x04;
const DOUBLE_FLASH_MODE_VALUE: u32 = 0x05;

/// OpenRGB's `speed_min` (slowest) and `speed_max` (fastest).
const SPEED_MIN: u32 = 0x16;
const SPEED_MAX: u32 = 0x00;
const BRIGHTNESS_MIN: u32 = 0x00;
const BRIGHTNESS_MAX: u32 = 0x64;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GigabyteAorusMouse)]
}

/// OpenRGB `SetMode`.
fn mode_report(color: Rgb, mode: u8, brightness: u8, speed: u8) -> [u8; REPORT_SIZE] {
    [
        HARDWARE_CMD,
        mode,
        brightness,
        color.r,
        color.g,
        color.b,
        speed,
        0x00,
    ]
}

/// OpenRGB `SendDirect`.
fn direct_report(color: Rgb) -> [u8; REPORT_SIZE] {
    [
        DIRECT_CMD, 0x00, color.r, color.g, color.b, 0x00, 0x00, 0x00,
    ]
}

/// Where reports go, so the protocol can be tested without hardware.
trait Sink {
    fn send_feature_report(&mut self, report: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send_feature_report(&mut self, report: &[u8]) -> io::Result<()> {
        HidDevice::send_feature_report(self, report).map(|_| ())
    }
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(HOLTEK_VID, AORUS_M2_PID)
        && node.interface_number == Some(INTERFACE)
        && node.has_usage(USAGE_PAGE, USAGE)
}

struct GigabyteAorusMouse;

impl Driver for GigabyteAorusMouse {
    fn name(&self) -> &'static str {
        "gigabyte_aorus_mouse"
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
            if !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            let handle = match node.open() {
                Ok(handle) => handle,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", node.path.display()));
                    continue;
                }
            };

            devices.push(Box::new(Mouse {
                info: DeviceInfo {
                    id: node.stable_id(),
                    name: NAME.to_string(),
                    vendor: "Gigabyte".to_string(),
                    kind: DeviceKind::Mouse,
                    location: node.location(),
                    driver: self.name().to_string(),
                    zones: vec![ZoneInfo::fixed("Mouse", 1)],
                },
                sink: handle,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB controller to the id of the node its location names.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != NAME || controller.vendor != "Gigabyte" {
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

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

struct Mouse<S: Sink> {
    info: DeviceInfo,
    sink: S,
}

/// The mode list of `RGBController_GigabyteAorusMouse`.
fn mouse_modes() -> Vec<ModeInfo> {
    let speed = (SPEED_MIN, SPEED_MAX, SPEED_MIN / 2);
    let brightness = (BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX);
    // OpenRGB resizes the mode's colour list to one (black) colour
    let colored = |name: &str, value: u32| {
        ModeInfo::new(name, value)
            .with_brightness(brightness.0, brightness.1, brightness.2)
            .with_mode_colors(1, 1, &[Rgb::BLACK])
    };
    let with_speed = |mode: ModeInfo| mode.with_speed(speed.0, speed.1, speed.2);

    vec![
        ModeInfo::new("Direct", DIRECT_MODE_VALUE)
            .with_brightness(brightness.0, brightness.1, brightness.2)
            .with_per_led_colors(),
        colored("Static", STATIC_MODE_VALUE as u32),
        with_speed(colored("Breathing", PULSE_MODE_VALUE)),
        with_speed(
            ModeInfo::new("Spectrum Cycle", COLOR_CYCLE_MODE_VALUE).with_brightness(
                brightness.0,
                brightness.1,
                brightness.2,
            ),
        ),
        with_speed(colored("Flashing", FLASH_MODE_VALUE)),
        with_speed(colored("Double Flash", DOUBLE_FLASH_MODE_VALUE)),
        // The Static effect value, in black, with the brightness of 0
        ModeInfo::new("Off", STATIC_MODE_VALUE as u32),
    ]
}

impl<S: Sink + Send> Device for Mouse<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{NAME} takes 1 colour, got {}",
                colors.len()
            )));
        };

        let context = |err| Error::io(format!("{NAME}: cannot send a feature report"), err);

        // OpenRGB sets the brightness with the effect frame when the
        // Direct mode is chosen, then streams the direct frame
        self.sink
            .send_feature_report(&mode_report(
                *color,
                STATIC_MODE_VALUE,
                BRIGHTNESS_MAX as u8,
                0,
            ))
            .map_err(context)?;
        self.sink
            .send_feature_report(&direct_report(*color))
            .map_err(context)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mouse_modes()
    }

    /// OpenRGB `DeviceUpdateMode` (and `DeviceUpdateLEDs` for Direct).
    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mouse_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{NAME} has no mode {index}")))?;
        let context = |err| Error::io(format!("{NAME}: cannot send a feature report"), err);
        let brightness = settings.brightness.min(BRIGHTNESS_MAX) as u8;
        let speed = settings.speed.min(SPEED_MIN) as u8;

        if mode.value == DIRECT_MODE_VALUE {
            let [color] = colors else {
                return Err(Error::protocol(format!(
                    "{NAME} takes 1 colour, got {}",
                    colors.len()
                )));
            };

            // Brightness cannot travel in the direct frame: the effect
            // report carries it, then the colour follows
            self.sink
                .send_feature_report(&mode_report(*color, STATIC_MODE_VALUE, brightness, 0))
                .map_err(context)?;

            return self
                .sink
                .send_feature_report(&direct_report(*color))
                .map_err(context);
        }

        let color = if settings.color_mode == ColorMode::ModeSpecific {
            settings.colors.first().copied().unwrap_or(Rgb::BLACK)
        } else {
            Rgb::BLACK
        };

        self.sink
            .send_feature_report(&mode_report(color, mode.value as u8, brightness, speed))
            .map_err(context)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;

    #[derive(Default)]
    struct Recorder(Vec<Vec<u8>>);

    impl Sink for Recorder {
        fn send_feature_report(&mut self, report: &[u8]) -> io::Result<()> {
            self.0.push(report.to_vec());
            Ok(())
        }
    }

    fn node(interface: Option<u8>, usage: (u16, u16)) -> HidDeviceInfo {
        HidDeviceInfo {
            path: "/dev/hidraw6".into(),
            sysfs_path: Default::default(),
            bus_type: hid::BUS_USB,
            vendor_id: HOLTEK_VID,
            product_id: AORUS_M2_PID,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-4/input3".into(),
            usages: vec![HidUsage {
                page: usage.0,
                usage: usage.1,
            }],
        }
    }

    fn mouse() -> Mouse<Recorder> {
        Mouse {
            info: DeviceInfo {
                id: "hid:1044:7a40:x".into(),
                name: NAME.into(),
                vendor: "Gigabyte".into(),
                kind: DeviceKind::Mouse,
                location: String::new(),
                driver: "gigabyte_aorus_mouse".into(),
                zones: vec![ZoneInfo::fixed("Mouse", 1)],
            },
            sink: Recorder::default(),
        }
    }

    #[test]
    fn matches_interface_three_with_the_vendor_usage() {
        assert!(is_candidate(&node(Some(3), (0xFF01, 0x01))));
        assert!(!is_candidate(&node(Some(2), (0xFF01, 0x01))));
        assert!(!is_candidate(&node(Some(3), (0xFF01, 0x02))));
        assert!(!is_candidate(&node(Some(3), (0xFF00, 0x01))));
        assert!(!is_candidate(&node(None, (0xFF01, 0x01))));
    }

    #[test]
    fn report_layouts_are_openrgbs() {
        assert_eq!(
            mode_report(Rgb::new(1, 2, 3), 0x01, 0x64, 0),
            [0xCC, 0x01, 0x64, 1, 2, 3, 0, 0]
        );
        assert_eq!(
            direct_report(Rgb::new(4, 5, 6)),
            [0xCD, 0x00, 4, 5, 6, 0, 0, 0]
        );
    }

    #[test]
    fn sends_the_effect_frame_then_the_direct_frame() {
        let mut mouse = mouse();
        mouse.set_colors(&[Rgb::new(10, 20, 30)]).unwrap();

        assert_eq!(mouse.sink.0.len(), 2);
        assert_eq!(mouse.sink.0[0], [0xCC, 0x01, 0x64, 10, 20, 30, 0, 0]);
        assert_eq!(mouse.sink.0[1], [0xCD, 0x00, 10, 20, 30, 0, 0, 0]);
    }

    fn mode_index(name: &str) -> usize {
        crate::mode::find_mode(&mouse_modes(), name).expect("mode")
    }

    fn settings_of(name: &str, tweak: impl FnOnce(&mut ModeSettings)) -> ModeSettings {
        let mut settings = mouse_modes()[mode_index(name)].defaults.clone();
        tweak(&mut settings);
        settings
    }

    #[test]
    fn lists_the_openrgb_modes() {
        let modes = mouse_modes();
        assert!(crate::mode::check_modes(&modes).is_empty());

        let listed: Vec<(&str, u32)> = modes
            .iter()
            .map(|mode| (mode.name.as_str(), mode.value))
            .collect();
        assert_eq!(
            listed,
            [
                ("Direct", 0),
                ("Static", 1),
                ("Breathing", 2),
                ("Spectrum Cycle", 3),
                ("Flashing", 4),
                ("Double Flash", 5),
                ("Off", 1),
            ]
        );

        let breathing = &modes[2];
        assert_eq!(
            (
                breathing.speed_min,
                breathing.speed_max,
                breathing.defaults.speed
            ),
            (0x16, 0, 0x0B)
        );
        assert_eq!(breathing.defaults.brightness, 0x64);
        assert_eq!(breathing.defaults.color_mode, ColorMode::ModeSpecific);
        assert!(!modes[1].has_speed());
        assert_eq!(modes[3].defaults.color_mode, ColorMode::None);
        assert!(!modes[6].has_brightness());
    }

    #[test]
    fn direct_mode_sends_brightness_then_the_colour() {
        let mut mouse = mouse();
        let settings = settings_of("Direct", |settings| settings.brightness = 40);
        mouse
            .set_mode(0, &settings, &[Rgb::new(10, 20, 30)])
            .unwrap();

        assert_eq!(
            mouse.sink.0,
            [
                [0xCC, 0x01, 40, 10, 20, 30, 0, 0],
                [0xCD, 0x00, 10, 20, 30, 0, 0, 0]
            ]
        );
    }

    #[test]
    fn effects_with_a_colour_send_it_with_speed_and_brightness() {
        let mut mouse = mouse();
        let settings = settings_of("Breathing", |settings| {
            settings.speed = 5;
            settings.brightness = 70;
            settings.colors = vec![Rgb::new(1, 2, 3)];
        });
        mouse
            .set_mode(mode_index("Breathing"), &settings, &[Rgb::WHITE])
            .unwrap();

        let settings = settings_of("Static", |settings| {
            settings.colors = vec![Rgb::new(9, 8, 7)]
        });
        mouse
            .set_mode(mode_index("Static"), &settings, &[Rgb::WHITE])
            .unwrap();

        assert_eq!(mouse.sink.0[0], [0xCC, 0x02, 70, 1, 2, 3, 5, 0]);
        assert_eq!(mouse.sink.0[1], [0xCC, 0x01, 0x64, 9, 8, 7, 0, 0]);
        assert_eq!(mouse.sink.0.len(), 2);
    }

    #[test]
    fn colourless_effects_and_off_send_black() {
        let mut mouse = mouse();
        let cycle = settings_of("Spectrum Cycle", |settings| settings.speed = 0x10);
        mouse
            .set_mode(mode_index("Spectrum Cycle"), &cycle, &[Rgb::WHITE])
            .unwrap();
        let off = settings_of("Off", |_| {});
        mouse
            .set_mode(mode_index("Off"), &off, &[Rgb::WHITE])
            .unwrap();

        assert_eq!(mouse.sink.0[0], [0xCC, 0x03, 0x64, 0, 0, 0, 0x10, 0]);
        assert_eq!(mouse.sink.0[1], [0xCC, 0x01, 0, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let color = [Rgb::new(10, 20, 30)];
        let mut fresh = mouse();
        fresh.set_colors(&color).unwrap();

        // The mouse keeps no host-side state: the colour path always sends
        // the Static effect frame (full brightness) before the direct one
        for name in [
            "Static",
            "Breathing",
            "Spectrum Cycle",
            "Flashing",
            "Double Flash",
            "Off",
        ] {
            let mut mouse = mouse();
            let settings = settings_of(name, |_| {});
            mouse
                .set_mode(mode_index(name), &settings, &[Rgb::WHITE])
                .unwrap();
            mouse.sink.0.clear();

            mouse.set_colors(&color).unwrap();
            assert_eq!(mouse.sink.0, fresh.sink.0, "after {name}");
        }
    }

    #[test]
    fn mode_errors_send_nothing() {
        let mut mouse = mouse();
        let settings = settings_of("Direct", |_| {});
        assert!(mouse.set_mode(99, &settings, &[Rgb::WHITE]).is_err());
        assert!(mouse.set_mode(0, &settings, &[]).is_err());
        assert!(mouse.sink.0.is_empty());
    }

    #[test]
    fn rejects_a_wrong_colour_count() {
        let mut mouse = mouse();
        assert!(mouse.set_colors(&[]).is_err());
        assert!(mouse.set_colors(&[Rgb::WHITE; 2]).is_err());
        assert!(mouse.sink.0.is_empty());
    }

    #[test]
    fn imports_by_hid_path() {
        let nodes = vec![node(Some(3), (0xFF01, 0x01))];
        let controller = OpenRgbController {
            name: NAME.into(),
            vendor: "Gigabyte".into(),
            location: "HID: /dev/hidraw6".into(),
            colors: vec![Rgb::new(1, 2, 3)],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &nodes).expect("import");

        assert_eq!(config.id, "hid:1044:7a40:usb-0000:0d:00.0-4");
        assert_eq!(config.colors, vec![Rgb::new(1, 2, 3)]);
        assert!(import_with(&controller, &[]).is_none());
    }
}
