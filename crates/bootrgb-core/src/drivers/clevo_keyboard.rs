// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Clevo laptop per-key RGB keyboards on ITE 8291 (048d:600b) and ITE 829x
//! (048d:8910) controllers, over hidraw.
//!
//! Ported from OpenRGB release 1.1, `Controllers/ClevoKeyboardController`
//! (Kyle Cascade, Valentin Lobstein, GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the two detectors, both wire
//! protocols and both layouts (`layouts.rs`).
//!
//! # Drivers and detection
//!
//! Two drivers, one per controller, like OpenRGB's two
//! `REGISTER_HID_DETECTOR_PU` entries. A node is matched by vendor 048d,
//! product id and usage page / usage (any interface), then only opened;
//! nothing is sent during detection.
//!
//! | Driver | Product | Usage page / usage | Reports |
//! |---|---|---|---|
//! | `clevo_keyboard_ite8291` | 600b | 0xFF03 / 0x01 | 8-byte feature reports and 65-byte output reports |
//! | `clevo_keyboard_ite829x` | 8910 | 0xFF89 / 0xCC | 6-byte feature reports with report id 0xCC |
//!
//! # Write sequence of `set_colors` (OpenRGB "Direct" mode)
//!
//! ITE 8291, at full brightness (0x32):
//!
//! 1. feature report `08 02 33 00 32 00 00 00` (power on, direct mode),
//! 2. for each of the 6 rows: feature report `16 00 <row> 00 00 00 00 00`,
//!    then the output report of 65 bytes (report id 0): 2 zero bytes, then
//!    the row's 21 blue values, 21 green values and 21 red values.
//!
//! ITE 829x, at full brightness (0x0A), speed 0:
//!
//! 1. feature report `CC 09 0A 00 00 00`,
//! 2. for each of the 6 x 20 grid cells: `CC 01 <id> <r> <g> <b>` with id
//!    `(row << 5) | column`; cells without a key are written black.
//!
//! Neither controller needs, and neither sequence contains, a save command.
//! OpenRGB's "Save" for the 829x (`CC 20 01`, store in the BIOS) is never
//! sent here, and neither are the animation commands.
//!
//! # Deviations from OpenRGB
//!
//! - OpenRGB maps the ITE 829x's four placeholder keys (Scroll Lock,
//!   Pause, `#`, ISO backslash) to LED id 0, so the Escape key shows the
//!   colour of the last of them. Here those keys have no LED and are
//!   ignored; the zone keeps all 105 entries so that OpenRGB profiles
//!   import position by position.
//! - The location does not show the firmware version (OpenRGB takes it from
//!   hidapi's `release_number`, which the hidraw layer does not provide).

mod layouts;

use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

pub use layouts::{Key, KEYS_8291, KEYS_829X, NO_LED};

const VENDOR: &str = "CLEVO Computers";
const NAME: &str = "CLEVO Keyboard";

/// ITE Tech vendor id.
const ITE_VID: u16 = 0x048D;

const ITE8291_PID: u16 = 0x600B;
const ITE8291_USAGE_PAGE: u16 = 0xFF03;
const ITE8291_USAGE: u16 = 0x01;
const ITE829X_PID: u16 = 0x8910;
const ITE829X_USAGE_PAGE: u16 = 0xFF89;
const ITE829X_USAGE: u16 = 0xCC;

const ITE8291_REPORT_SIZE: usize = 8;
const ITE8291_ROW_DATA_SIZE: usize = 65;
const ITE8291_ROWS: usize = 6;
const ITE8291_COLS: usize = 21;
const ITE8291_BRIGHTNESS_MAX: u8 = 0x32;
const ITE8291_CMD_MODE: u8 = 0x08;
const ITE8291_CMD_ROW: u8 = 0x16;
const ITE8291_POWER_ON: u8 = 0x02;
const ITE8291_MODE_DIRECT: u8 = 0x33;

const ITE829X_REPORT_ID: u8 = 0xCC;
const ITE829X_ROWS: usize = 6;
const ITE829X_COLS: usize = 20;
const ITE829X_BRIGHTNESS_MAX: u8 = 0x0A;
const ITE829X_CMD_SET_LED: u8 = 0x01;
const ITE829X_CMD_BRIGHTNESS: u8 = 0x09;

/// The two controllers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Ite8291,
    Ite829x,
}

impl Kind {
    fn driver_name(self) -> &'static str {
        match self {
            Kind::Ite8291 => "clevo_keyboard_ite8291",
            Kind::Ite829x => "clevo_keyboard_ite829x",
        }
    }

    fn keys(self) -> &'static [Key] {
        match self {
            Kind::Ite8291 => &KEYS_8291,
            Kind::Ite829x => &KEYS_829X,
        }
    }

    fn matches(self, info: &HidDeviceInfo) -> bool {
        match self {
            Kind::Ite8291 => {
                info.matches(ITE_VID, ITE8291_PID)
                    && info.has_usage(ITE8291_USAGE_PAGE, ITE8291_USAGE)
            }
            Kind::Ite829x => {
                info.matches(ITE_VID, ITE829X_PID)
                    && info.has_usage(ITE829X_USAGE_PAGE, ITE829X_USAGE)
            }
        }
    }
}

/// LED names of a controller in colour order (for front ends that label
/// keys).
pub fn led_names(ite829x: bool) -> Vec<&'static str> {
    let kind = if ite829x {
        Kind::Ite829x
    } else {
        Kind::Ite8291
    };

    kind.keys().iter().map(|key| key.name).collect()
}

/// The report layer: what the protocols need from a hidraw node.
trait Port {
    /// A feature report; `data[0]` is the report id (hidapi semantics).
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()>;
    /// An output report; `data[0]` is the report id.
    fn write(&mut self, data: &[u8]) -> io::Result<()>;
}

struct HidPort(HidDevice);

impl Port for HidPort {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
        self.0.send_feature_report(data).map(|_| ())
    }

    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        self.0.write(data).map(|_| ())
    }
}

/// Colours of the hardware grid, `rows * cols` cells of RGB, in row-major
/// order, from the LEDs in colour order. Cells without a key stay black.
///
/// `led_id(row, col)` maps a cell to the id the layout uses.
fn grid_colors(
    kind: Kind,
    colors: &[Rgb],
    rows: usize,
    cols: usize,
    led_id: impl Fn(usize, usize) -> usize,
) -> Vec<Rgb> {
    let mut by_id = vec![Rgb::BLACK; 256];

    for (key, &color) in kind.keys().iter().zip(colors) {
        if key.led != NO_LED {
            by_id[usize::from(key.led)] = color;
        }
    }

    (0..rows)
        .flat_map(|row| (0..cols).map(move |col| (row, col)))
        .map(|(row, col)| by_id[led_id(row, col)])
        .collect()
}

/// OpenRGB `SendColors` for the ITE 8291.
fn send_colors_8291(port: &mut dyn Port, colors: &[Rgb]) -> io::Result<()> {
    let grid = grid_colors(
        Kind::Ite8291,
        colors,
        ITE8291_ROWS,
        ITE8291_COLS,
        |row, col| row * ITE8291_COLS + col,
    );

    let mut control = [0u8; ITE8291_REPORT_SIZE];
    control[0] = ITE8291_CMD_MODE;
    control[1] = ITE8291_POWER_ON;
    control[2] = ITE8291_MODE_DIRECT;
    control[4] = ITE8291_BRIGHTNESS_MAX;
    port.send_feature(&control)?;

    for row in 0..ITE8291_ROWS {
        let mut select = [0u8; ITE8291_REPORT_SIZE];
        select[0] = ITE8291_CMD_ROW;
        select[2] = row as u8;
        port.send_feature(&select)?;

        let mut data = [0u8; ITE8291_ROW_DATA_SIZE];

        for col in 0..ITE8291_COLS {
            let color = grid[row * ITE8291_COLS + col];

            data[2 + col] = color.b;
            data[2 + ITE8291_COLS + col] = color.g;
            data[2 + ITE8291_COLS * 2 + col] = color.r;
        }

        port.write(&data)?;
    }

    Ok(())
}

/// `CLEVO_829X_LED_ID`.
fn led_id_829x(row: usize, col: usize) -> usize {
    ((row & 0x07) << 5) | (col & 0x1F)
}

/// OpenRGB `SendCommand829x`.
fn command_829x(port: &mut dyn Port, command: u8, data: [u8; 4]) -> io::Result<()> {
    port.send_feature(&[
        ITE829X_REPORT_ID,
        command,
        data[0],
        data[1],
        data[2],
        data[3],
    ])
}

/// OpenRGB `SendColors` for the ITE 829x.
fn send_colors_829x(port: &mut dyn Port, colors: &[Rgb]) -> io::Result<()> {
    let grid = grid_colors(
        Kind::Ite829x,
        colors,
        ITE829X_ROWS,
        ITE829X_COLS,
        led_id_829x,
    );

    command_829x(
        port,
        ITE829X_CMD_BRIGHTNESS,
        [ITE829X_BRIGHTNESS_MAX, 0, 0, 0],
    )?;

    for row in 0..ITE829X_ROWS {
        for col in 0..ITE829X_COLS {
            let color = grid[row * ITE829X_COLS + col];

            command_829x(
                port,
                ITE829X_CMD_SET_LED,
                [led_id_829x(row, col) as u8, color.r, color.g, color.b],
            )?;
        }
    }

    Ok(())
}

struct ClevoDriver(Kind);

impl Driver for ClevoDriver {
    fn name(&self) -> &'static str {
        self.0.driver_name()
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| self.0.matches(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in &candidates {
            let path = info.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let device = match info.open() {
                Ok(device) => device,
                Err(err) => {
                    ctx.log(format!("{path}: cannot open: {err}"));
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

            devices.push(Box::new(ClevoKeyboard {
                kind: self.0,
                info: DeviceInfo {
                    id,
                    name: NAME.to_string(),
                    vendor: VENDOR.to_string(),
                    kind: DeviceKind::Keyboard,
                    location: info.location(),
                    driver: self.name().to_string(),
                    zones: vec![ZoneInfo::fixed("Keyboard", self.0.keys().len())],
                },
                port: HidPort(device),
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.name != NAME {
            return None;
        }

        // The hidraw number is only valid in the boot the profile was saved
        // in; the node must still be one of our controllers.
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;
        let colors = controller.effective_colors();

        if !self.0.matches(&info) || colors.len() != self.0.keys().len() {
            return None;
        }

        Some(DeviceConfig::new(info.stable_id(), NAME, colors))
    }
}

struct ClevoKeyboard {
    kind: Kind,
    info: DeviceInfo,
    port: HidPort,
}

impl Device for ClevoKeyboard {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let expected = self.kind.keys().len();

        if colors.len() != expected {
            return Err(Error::protocol(format!(
                "{} takes {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        let result = match self.kind {
            Kind::Ite8291 => send_colors_8291(&mut self.port, colors),
            Kind::Ite829x => send_colors_829x(&mut self.port, colors),
        };

        result.map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![
        Box::new(ClevoDriver(Kind::Ite8291)),
        Box::new(ClevoDriver(Kind::Ite829x)),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use std::collections::HashSet;

    #[derive(Default)]
    struct Fake {
        features: Vec<Vec<u8>>,
        outputs: Vec<Vec<u8>>,
    }

    impl Port for Fake {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
            self.features.push(data.to_vec());
            Ok(())
        }

        fn write(&mut self, data: &[u8]) -> io::Result<()> {
            self.outputs.push(data.to_vec());
            Ok(())
        }
    }

    fn hid_info(product: u16, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: ITE_VID,
            product_id: product,
            interface_number: Some(1),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:00:14.0-8/input1".to_string(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    fn kind_of(info: &HidDeviceInfo) -> Option<Kind> {
        [Kind::Ite8291, Kind::Ite829x]
            .into_iter()
            .find(|kind| kind.matches(info))
    }

    fn named(name: &str, keys: &[Key]) -> usize {
        keys.iter().position(|key| key.name == name).unwrap()
    }

    #[test]
    fn layouts_match_the_openrgb_dump() {
        assert_eq!(KEYS_8291.len(), 102);
        assert_eq!(KEYS_829X.len(), 105);
        assert_eq!(led_names(false).len(), 102);
        assert_eq!(led_names(true).len(), 105);

        // 8291: ids are grid indices, all unique, all inside 6 x 21
        let ids: HashSet<u8> = KEYS_8291.iter().map(|key| key.led).collect();
        assert_eq!(ids.len(), 102);
        assert!(KEYS_8291
            .iter()
            .all(|key| usize::from(key.led) < ITE8291_ROWS * ITE8291_COLS));
        assert_eq!(KEYS_8291[named("Key: Escape", &KEYS_8291)].led, 105);
        assert_eq!(KEYS_8291[named("Key: Left Control", &KEYS_8291)].led, 0);
        assert_eq!(KEYS_8291[named("Key: Space", &KEYS_8291)].led, 7);
        assert_eq!(KEYS_8291[named("Key: Number Pad .", &KEYS_8291)].led, 17);

        // 829x: four keys without a LED, the others unique and on the grid
        let real: Vec<u8> = KEYS_829X
            .iter()
            .filter(|key| key.led != NO_LED)
            .map(|key| key.led)
            .collect();
        assert_eq!(real.len(), 101);
        assert_eq!(real.iter().collect::<HashSet<_>>().len(), 101);
        assert!(real.iter().all(|&led| {
            usize::from(led >> 5) < ITE829X_ROWS && usize::from(led & 0x1F) < ITE829X_COLS
        }));
        assert_eq!(KEYS_829X[named("Key: Escape", &KEYS_829X)].led, 0);
        assert_eq!(KEYS_829X[named("Key: Space", &KEYS_829X)].led, 0xA4);
        assert_eq!(KEYS_829X[named("Key: Right Arrow", &KEYS_829X)].led, 0xB0);
        for name in [
            "Key: Scroll Lock",
            "Key: Pause/Break",
            "Key: #",
            "Key: \\ (ISO)",
        ] {
            assert_eq!(KEYS_829X[named(name, &KEYS_829X)].led, NO_LED, "{name}");
        }
    }

    #[test]
    fn detectors_match_openrgb() {
        let ite8291 = hid_info(0x600B, 0xFF03, 0x01);
        let ite829x = hid_info(0x8910, 0xFF89, 0xCC);

        assert_eq!(kind_of(&ite8291), Some(Kind::Ite8291));
        assert_eq!(kind_of(&ite829x), Some(Kind::Ite829x));
        // Right product, wrong usage; right usage, wrong product
        assert_eq!(kind_of(&hid_info(0x600B, 0xFF89, 0xCC)), None);
        assert_eq!(kind_of(&hid_info(0x8910, 0xFF03, 0x01)), None);
        assert_eq!(kind_of(&hid_info(0x8911, 0xFF89, 0xCC)), None);

        let mut other_vendor = ite8291;
        other_vendor.vendor_id = 0x1234;
        assert_eq!(kind_of(&other_vendor), None);
    }

    #[test]
    fn ite8291_write_sequence() {
        let mut colors = vec![Rgb::BLACK; 102];
        colors[named("Key: Escape", &KEYS_8291)] = Rgb::new(0x11, 0x22, 0x33);
        colors[named("Key: Left Control", &KEYS_8291)] = Rgb::new(0x44, 0x55, 0x66);
        let mut port = Fake::default();

        send_colors_8291(&mut port, &colors).unwrap();

        assert_eq!(port.features.len(), 1 + 6);
        assert_eq!(port.features[0], [0x08, 0x02, 0x33, 0x00, 0x32, 0, 0, 0]);
        assert_eq!(port.outputs.len(), 6);

        for row in 0..6 {
            assert_eq!(
                port.features[1 + row],
                [0x16, 0x00, row as u8, 0, 0, 0, 0, 0]
            );
            assert_eq!(port.outputs[row].len(), 65);
            assert_eq!(port.outputs[row][..2], [0, 0]);
        }

        // Escape is id 105 = row 5, column 0: blue, green, red planes
        let row5 = &port.outputs[5];
        assert_eq!(row5[2], 0x33);
        assert_eq!(row5[2 + 21], 0x22);
        assert_eq!(row5[2 + 42], 0x11);
        // Left Control is id 0 = row 0, column 0
        let row0 = &port.outputs[0];
        assert_eq!(row0[2], 0x66);
        assert_eq!(row0[2 + 21], 0x55);
        assert_eq!(row0[2 + 42], 0x44);
        // Everything else stays black
        assert_eq!(row0[3..23].iter().map(|&b| u32::from(b)).sum::<u32>(), 0);
    }

    #[test]
    fn ite829x_write_sequence() {
        let mut colors = vec![Rgb::BLACK; 105];
        colors[named("Key: Escape", &KEYS_829X)] = Rgb::new(1, 2, 3);
        colors[named("Key: Space", &KEYS_829X)] = Rgb::new(4, 5, 6);
        // The placeholder keys must not leak into the Escape key
        colors[named("Key: \\ (ISO)", &KEYS_829X)] = Rgb::new(250, 250, 250);
        colors[named("Key: Scroll Lock", &KEYS_829X)] = Rgb::new(251, 251, 251);
        let mut port = Fake::default();

        send_colors_829x(&mut port, &colors).unwrap();

        assert!(port.outputs.is_empty());
        assert_eq!(port.features.len(), 1 + 120);
        assert_eq!(port.features[0], [0xCC, 0x09, 0x0A, 0x00, 0x00, 0x00]);
        assert!(port.features.iter().all(|report| report.len() == 6));

        let report = |id: u8| {
            port.features[1..]
                .iter()
                .find(|report| report[2] == id)
                .unwrap()
                .clone()
        };

        assert_eq!(report(0x00), [0xCC, 0x01, 0x00, 1, 2, 3]);
        assert_eq!(report(0xA4), [0xCC, 0x01, 0xA4, 4, 5, 6]);
        // Cells in order: row 0 first, id = (row << 5) | column
        assert_eq!(port.features[1][2], 0x00);
        assert_eq!(port.features[2][2], 0x01);
        assert_eq!(port.features[21][2], 0x20);
        assert_eq!(port.features[120][2], 0xB3);
        // Every cell is written exactly once
        let ids: HashSet<u8> = port.features[1..].iter().map(|report| report[2]).collect();
        assert_eq!(ids.len(), 120);
        // No white leaked anywhere
        assert!(port.features[1..]
            .iter()
            .all(|report| report[3..].iter().all(|&byte| byte < 200)));
    }

    #[test]
    fn imports_nothing_without_a_matching_node() {
        let controller = OpenRgbController {
            name: NAME.to_string(),
            vendor: VENDOR.to_string(),
            location: "HID: /dev/hidraw-none-such".to_string(),
            colors: vec![Rgb::BLACK; 102],
            ..OpenRgbController::default()
        };

        assert!(ClevoDriver(Kind::Ite8291)
            .import_openrgb(&controller)
            .is_none());

        let other = OpenRgbController {
            vendor: "Other".to_string(),
            ..controller
        };
        assert!(ClevoDriver(Kind::Ite829x).import_openrgb(&other).is_none());
    }

    #[test]
    fn driver_registration() {
        let names: Vec<&str> = drivers().iter().map(|driver| driver.name()).collect();

        assert_eq!(names, ["clevo_keyboard_ite8291", "clevo_keyboard_ite829x"]);
    }
}
