// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Dygma Raise split keyboard over its USB serial port (Focus protocol);
//! port of OpenRGB's `DygmaRaiseController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection (OpenRGB `find_usb_serial_port(0x1209, 0x2201)`): every tty
//! whose USB parent has vendor 0x1209 and product 0x2201 (sysfs
//! `/sys/class/tty`, via [`crate::serial::find_usb_serial_ports`]). Nothing
//! is opened or written while detecting; the port is opened (raw mode, 8N1,
//! 115200 baud) when the first colours are set.
//!
//! The device id is `serial:1209:2201:<serial or USB port>`.
//!
//! All 132 LEDs are sent as one line, `led.theme R G B R G B ... \n`, with
//! decimal values: 69 keyboard LEDs (in the firmware's order, named in
//! [`KEYBOARD_LED_NAMES`]), 62 underglow LEDs and the neuron LED. OpenRGB
//! offers no save for this keyboard and no other command is sent. The
//! keyboard and underglow matrix layouts are not needed: each part is one
//! zone in wiring order.
//!
//! Lighting modes: OpenRGB has "Direct" only, which sends the same line as
//! `set_colors`.
//!
//! Talks to the keyboard through the core `serial` module.

use std::io::{self, Write};
use std::path::Path;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::serial::{self, SerialPort, UsbSerialPort};

const VENDOR_ID: u16 = 0x1209;
const PRODUCT_ID: u16 = 0x2201;
/// OpenRGB's `serial_port` default; USB CDC devices ignore the rate.
const BAUD_RATE: u32 = 115_200;

/// OpenRGB controller name and vendor.
const NAME: &str = "Raise";
const VENDOR: &str = "Dygma";

const KEYBOARD_LEDS: usize = 69;
const UNDERGLOW_LEDS: usize = 62;
const NEURON_LEDS: usize = 1;
const LED_COUNT: usize = KEYBOARD_LEDS + UNDERGLOW_LEDS + NEURON_LEDS;

/// The keyboard LEDs in the order the firmware numbers them.
pub const KEYBOARD_LED_NAMES: [&str; KEYBOARD_LEDS] = [
    "Key: Escape",
    "Key: 1",
    "Key: 2",
    "Key: 3",
    "Key: 4",
    "Key: 5",
    "Key: 6",
    "Key: Tab",
    "Key: Q",
    "Key: W",
    "Key: E",
    "Key: R",
    "Key: T",
    "Key: Caps Lock",
    "Key: A",
    "Key: S",
    "Key: D",
    "Key: F",
    "Key: G",
    "Key: Left Shift",
    "Key: \\ (ISO)",
    "Key: Z",
    "Key: X",
    "Key: C",
    "Key: V",
    "Key: B",
    "Key: Left Control",
    "Key: Left Windows",
    "Key: Left Alt",
    "Key: T1",
    "Key: T2",
    "Key: T3",
    "Key: T4",
    "Key: Backspace",
    "Key: =",
    "Key: -",
    "Key: 0",
    "Key: 9",
    "Key: 8",
    "Key: 7",
    "Key: Enter",
    "Key: ]",
    "Key: [",
    "Key: P",
    "Key: O",
    "Key: I",
    "Key: U",
    "Key: Y",
    "Key: #",
    "Key: '",
    "Key: ;",
    "Key: L",
    "Key: K",
    "Key: J",
    "Key: H",
    "Key: Right Shift",
    "Key: /",
    "Key: .",
    "Key: ,",
    "Key: M",
    "Key: N",
    "Key: Right Control",
    "Key: Right Windows",
    "Key: Right Fn",
    "Key: Right Alt",
    "Key: T6",
    "Key: T5",
    "Key: T8",
    "Key: T7",
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(DygmaRaise)]
}

/// OpenRGB's mode list: "Direct" only.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

/// `led.theme R G B ...\n` for the given colours.
fn theme_command(colors: &[Rgb]) -> Vec<u8> {
    let mut line = String::from("led.theme");

    for color in colors {
        line.push_str(&format!(" {} {} {}", color.r, color.g, color.b));
    }

    line.push('\n');
    line.into_bytes()
}

/// Where the command line goes: a raw serial port in production.
trait Link {
    fn send(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Link for SerialPort {
    fn send(&mut self, data: &[u8]) -> io::Result<()> {
        self.write_all(data)?;
        self.flush()
    }
}

fn build_info(port: &UsbSerialPort, driver: &str) -> DeviceInfo {
    DeviceInfo {
        id: port.stable_id(),
        name: format!("{VENDOR} {NAME}"),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location: format!("COM: {}", port.path.display()),
        driver: driver.to_string(),
        zones: vec![
            ZoneInfo::fixed("Keyboard", KEYBOARD_LEDS),
            ZoneInfo::fixed("Underglow", UNDERGLOW_LEDS),
            ZoneInfo::fixed("Neuron", NEURON_LEDS),
        ],
    }
}

struct DygmaRaise;

impl Driver for DygmaRaise {
    fn name(&self) -> &'static str {
        "dygma_raise"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for port in serial::find_usb_serial_ports(VENDOR_ID, PRODUCT_ID) {
            if !ctx.claim(port.path.display().to_string()) {
                continue;
            }

            devices.push(Box::new(DygmaDevice {
                info: build_info(&port, self.name()),
                path: port.path,
                port: None,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let ports = serial::find_usb_serial_ports(VENDOR_ID, PRODUCT_ID);

        import_with(controller, &ports)
    }
}

/// Maps an OpenRGB controller (`COM: /dev/ttyACMn`) to the id of that tty on
/// the running system.
fn import_with(controller: &OpenRgbController, ports: &[UsbSerialPort]) -> Option<DeviceConfig> {
    if controller.vendor != VENDOR || controller.name != NAME {
        return None;
    }

    let path = controller.location.strip_prefix("COM: ")?.trim();
    let port = ports.iter().find(|port| port.path.as_os_str() == path)?;
    let colors = controller.effective_colors();

    if colors.len() != LED_COUNT {
        return None;
    }

    Some(DeviceConfig::new(
        port.stable_id(),
        format!("{VENDOR} {NAME}"),
        colors,
    ))
}

struct DygmaDevice {
    info: DeviceInfo,
    path: std::path::PathBuf,
    /// Opened with the first colours.
    port: Option<SerialPort>,
}

impl DygmaDevice {
    fn link(&mut self) -> io::Result<&mut SerialPort> {
        if self.port.is_none() {
            self.port = Some(SerialPort::open(Path::new(&self.path), BAUD_RATE)?);
        }

        Ok(self.port.as_mut().expect("opened above"))
    }
}

impl Device for DygmaDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::protocol(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let command = theme_command(colors);
        let name = self.info.name.clone();

        self.link()
            .and_then(|link| Link::send(link, &command))
            .map_err(|err| Error::io(format!("writing the colours to {name}"), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            // OpenRGB's `DeviceUpdateMode` has nothing else to do for "Direct"
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            ))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeFlags};
    use crate::openrgb;
    use std::path::PathBuf;

    fn port(path: &str, serial: &str) -> UsbSerialPort {
        UsbSerialPort {
            path: PathBuf::from(path),
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            serial: serial.to_string(),
            bus_id: "1-2.3".to_string(),
        }
    }

    #[test]
    fn led_counts_match_openrgb() {
        assert_eq!(LED_COUNT, 132);
        assert_eq!(KEYBOARD_LED_NAMES.len(), 69);
        assert_eq!(KEYBOARD_LED_NAMES[0], "Key: Escape");
        assert_eq!(KEYBOARD_LED_NAMES[20], "Key: \\ (ISO)");
        assert_eq!(KEYBOARD_LED_NAMES[29], "Key: T1");
        assert_eq!(KEYBOARD_LED_NAMES[68], "Key: T7");

        let info = build_info(&port("/dev/ttyACM0", "S1"), "dygma_raise");
        assert_eq!(info.led_count(), LED_COUNT);
        assert_eq!(info.zones.len(), 3);
        assert_eq!(info.id, "serial:1209:2201:S1");
    }

    #[test]
    fn formats_the_theme_line() {
        let command = theme_command(&[Rgb::new(255, 0, 7), Rgb::new(10, 100, 1)]);

        assert_eq!(command, b"led.theme 255 0 7 10 100 1\n");
        assert_eq!(theme_command(&[]), b"led.theme\n");
    }

    #[test]
    fn a_full_white_frame_is_not_truncated() {
        // OpenRGB's buffer (MAX_LEN = 4 * 3 * 132 + 9) is one byte short for
        // this worst case and loses the newline; the line is built whole here
        let command = theme_command(&[Rgb::WHITE; LED_COUNT]);

        assert_eq!(command.len(), 9 + 132 * 12 + 1);
        assert!(command.starts_with(b"led.theme 255 255 255 "));
        assert!(command.ends_with(b"255\n"));
    }

    #[test]
    fn imports_by_tty_path() {
        let profile = r#"{"controllers": [
            {"name": "Raise", "vendor": "Dygma", "location": "COM: /dev/ttyACM1",
             "active_mode": 0, "modes": [{"name": "Direct"}], "colors": []}
        ]}"#;
        let mut controllers = openrgb::parse_profile(profile).unwrap();
        controllers[0].colors = vec![Rgb::new(1, 2, 3); LED_COUNT];

        let ports = [port("/dev/ttyACM0", "A"), port("/dev/ttyACM1", "")];
        let config = import_with(&controllers[0], &ports).unwrap();

        assert_eq!(config.id, "serial:1209:2201:1-2.3");
        assert_eq!(config.colors.len(), LED_COUNT);
        assert!(import_with(&controllers[0], &ports[..1]).is_none());

        controllers[0].colors.pop();
        assert!(import_with(&controllers[0], &ports).is_none());
    }

    #[test]
    fn has_only_the_direct_mode() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
    }
}
