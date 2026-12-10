// SPDX-License-Identifier: GPL-2.0-or-later
//
//! MSI "MSI-RGB" motherboards: the single RGB header driven by the
//! Nuvoton NCT6795/NCT6797 Super-IO chip.
//!
//! Ported from OpenRGB release 1.1, `Controllers/MSIRGBController` (logic
//! from <https://github.com/nagisa/msi-rgb>) and `super_io/super_io.cpp`
//! (its Linux path: `/dev/port`). The Windows (PawnIO) and macOS port-I/O
//! backends are skipped.
//!
//! # Detection
//!
//! Only when the DMI board vendor is `Micro-Star International Co., Ltd.`,
//! `Micro-Star International Co., Ltd` or `MSI` (OpenRGB's check), for both
//! Super-IO index ports 0x2E and 0x4E:
//!
//! 1. write 0x87 twice to the index port (enter extended function mode),
//! 2. read the chip id from registers 0x20 and 0x21,
//! 3. accept `id & 0xFFF8` = 0xD350 (NCT6795) or 0xD450 (NCT6797),
//! 4. accept the board when the DMI board name contains one of the 50 MS-7xxx
//!    numbers of [`BOARDS`] (the first match decides the colour inversion),
//! 5. leave extended function mode again (write 0xAA).
//!
//! This is the only access during detection and it is identical in a dry
//! run (it is needed to read the chip id). OpenRGB's constructor
//! additionally configures the chip (see below); that happens here at the
//! first [`Device::set_colors`], so detection never changes the lighting.
//! Step 5 is not in OpenRGB, which leaves the chip in extended function
//! mode; leaving it keeps the kernel's `nct6775` hwmon driver and other
//! Super-IO users in a defined state.
//!
//! # Writing colours
//!
//! Once per device (OpenRGB constructor), in one extended-function session:
//! logical device 0x09 register 0x2C `(v & 0xF7) | 0x10` (needed for the
//! pulse hardware), logical device 0x12 (RGB), register 0xE0 set to 0xE0
//! when its top three bits are not all set, 0xE4 = 0x00 (lighting on, no
//! pulse), 0xFF = 0xE2 (0xFE on boards with inverted colours), 0xFD = 0x00.
//! Then, for every update, the 4-bit colour (`value >> 4`, duplicated into
//! both nibbles) goes to the 12 colour registers 0xF0-0xFB. The colours of
//! the header are volatile; nothing is stored.
//!
//! # Modes
//!
//! OpenRGB's `RGBController_MSIRGB` has the "Direct" mode only (value 0,
//! per-LED colours) and an empty `DeviceUpdateMode`; so has this port.
//! The chip's pulse and rainbow registers are not exposed by OpenRGB and
//! are therefore left out.
//!
//! `/dev/port` needs root and a kernel with `CONFIG_DEVPORT` and no
//! lockdown. The kernel's `nct6775` driver reaches the same chip; do not
//! run both at once on the same board while changing colours.

use std::fs::{File, OpenOptions};
use std::io::{self, Read, Seek, SeekFrom, Write};
use std::sync::Mutex;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR: &str = "MSI";
const DRIVER: &str = "msi_rgb";

/// Super-IO index ports OpenRGB probes.
const SIO_ADDRESSES: [u16; 2] = [0x2E, 0x4E];

const SIO_REG_LOGDEV: u8 = 0x07;
const SIO_REG_DEVID: u8 = 0x20;
const SIO_ID_MASK: u16 = 0xFFF8;
const SIO_NCT6795_ID: u16 = 0xD350;
const SIO_NCT6797_ID: u16 = 0xD450;
const SIO_ENTER_KEY: u8 = 0x87;
const SIO_EXIT_KEY: u8 = 0xAA;

const LOGDEV_RGB: u8 = 0x12;
const REG_ENABLE: u8 = 0xE0;
const REG_CFG_1: u8 = 0xE4;
const REG_RED_1_0: u8 = 0xF0;
const REG_GREEN_1_0: u8 = 0xF4;
const REG_BLUE_1_0: u8 = 0xF8;
const REG_CFG_3: u8 = 0xFF;
const ENABLE_MASK: u8 = 0xE0;

/// OpenRGB's list of supported boards (`MS-<number>`): DMI board name
/// substring and whether the colours are inverted.
pub const BOARDS: [(&str, bool); 50] = [
    ("7A40", false),
    ("7A34", false),
    ("7A39", false),
    ("7A38", false),
    ("7B79", false),
    ("7B73", false),
    ("7B61", false),
    ("7B54", false),
    ("7B49", false),
    ("7B48", false),
    ("7B45", false),
    ("7B44", false),
    ("7A59", false),
    ("7A57", false),
    ("7A68", false),
    ("7B40", false),
    ("7A94", false),
    ("7B06", false),
    ("7B08", false),
    ("7B09", false),
    ("7A58", false),
    ("7A62", false),
    ("7A69", false),
    ("7A70", false),
    ("7A72", false),
    ("7A78", false),
    ("7A79", false),
    ("7A37", false),
    ("7B89", true),
    ("7B90", true),
    ("7B19", true),
    ("7C02", true),
    ("7B75", true),
    ("7B22", true),
    ("7B23", true),
    ("7B24", true),
    ("7B27", true),
    ("7B30", true),
    ("7B31", true),
    ("7B51", true),
    ("7C04", true),
    ("7C00", true),
    ("7B98", true),
    ("7C22", true),
    ("7C24", true),
    ("7C01", true),
    ("7C39", true),
    ("7B86", true),
    ("7B87", true),
    ("7D95", false),
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(MsiRgb)]
}

/// Byte-wide access to I/O ports.
trait PortIo {
    fn write(&mut self, port: u16, value: u8) -> io::Result<()>;
    fn read(&mut self, port: u16) -> io::Result<u8>;
}

/// `/dev/port`, like OpenRGB's `super_io.cpp` on Linux.
struct DevPort(File);

impl DevPort {
    fn open() -> io::Result<DevPort> {
        OpenOptions::new()
            .read(true)
            .write(true)
            .open("/dev/port")
            .map(DevPort)
    }
}

impl PortIo for DevPort {
    fn write(&mut self, port: u16, value: u8) -> io::Result<()> {
        self.0.seek(SeekFrom::Start(u64::from(port)))?;
        self.0.write_all(&[value])
    }

    fn read(&mut self, port: u16) -> io::Result<u8> {
        let mut byte = [0u8];

        self.0.seek(SeekFrom::Start(u64::from(port)))?;
        self.0.read_exact(&mut byte)?;
        Ok(byte[0])
    }
}

/// Serialises Super-IO sessions of this process: enter/exit state is global
/// to the chip.
static SIO_LOCK: Mutex<()> = Mutex::new(());

/// One Super-IO register access path (index port `base`, data port
/// `base + 1`).
struct SuperIo<'a, P: PortIo> {
    io: &'a mut P,
    base: u16,
}

impl<P: PortIo> SuperIo<'_, P> {
    /// OpenRGB `superio_enter`.
    fn enter(&mut self) -> io::Result<()> {
        self.io.write(self.base, SIO_ENTER_KEY)?;
        self.io.write(self.base, SIO_ENTER_KEY)
    }

    fn exit(&mut self) -> io::Result<()> {
        self.io.write(self.base, SIO_EXIT_KEY)
    }

    /// OpenRGB `superio_outb`.
    fn outb(&mut self, register: u8, value: u8) -> io::Result<()> {
        self.io.write(self.base, register)?;
        self.io.write(self.base + 1, value)
    }

    /// OpenRGB `superio_inb`.
    fn inb(&mut self, register: u8) -> io::Result<u8> {
        self.io.write(self.base, register)?;
        self.io.read(self.base + 1)
    }

    /// The chip id registers 0x20/0x21 as one 16-bit value.
    fn chip_id(&mut self) -> io::Result<u16> {
        let high = self.inb(SIO_REG_DEVID)?;
        let low = self.inb(SIO_REG_DEVID + 1)?;
        Ok(u16::from(high) << 8 | u16::from(low))
    }
}

/// True for the NCT6795 and NCT6797 (`id & 0xFFF8`).
fn is_supported_chip(chip_id: u16) -> bool {
    matches!(chip_id & SIO_ID_MASK, SIO_NCT6795_ID | SIO_NCT6797_ID)
}

fn is_msi_vendor(vendor: &str) -> bool {
    matches!(
        vendor,
        "Micro-Star International Co., Ltd." | "Micro-Star International Co., Ltd" | "MSI"
    )
}

/// The first board of [`BOARDS`] whose number is part of the DMI board name:
/// `Some(invert)`.
fn board_inversion(board_name: &str) -> Option<bool> {
    BOARDS
        .iter()
        .find(|(number, _)| board_name.contains(number))
        .map(|(_, invert)| *invert)
}

/// The Super-IO colour register writes for a colour: `(register, value)`.
fn color_writes(color: Rgb) -> [(u8, u8); 12] {
    let mut writes = [(0u8, 0u8); 12];

    for (channel, (base, value)) in [
        (REG_RED_1_0, color.r),
        (REG_GREEN_1_0, color.g),
        (REG_BLUE_1_0, color.b),
    ]
    .into_iter()
    .enumerate()
    {
        // The controller has 4 bits per colour, in both nibbles
        let nibble = value >> 4;

        for pair in 0..4 {
            writes[channel * 4 + pair] = (base + pair as u8, nibble | (nibble << 4));
        }
    }

    writes
}

/// Value of the configuration register 0xFF: header on, pulse off, and the
/// colour inversion bits for boards that need them.
fn config_value(invert: bool) -> u8 {
    let value = 0b1110_0010;

    if invert {
        value | 0b0001_1100
    } else {
        value
    }
}

/// The one-time chip setup of OpenRGB's `MSIRGBController` constructor.
fn init<P: PortIo>(sio: &mut SuperIo<'_, P>, invert: bool) -> io::Result<()> {
    // Needed for pulsing to work at all
    sio.outb(SIO_REG_LOGDEV, 0x09)?;

    let mut value = sio.inb(0x2C)?;

    value &= 0b1111_0111;
    value |= 0b0001_0000;
    sio.outb(0x2C, value)?;

    sio.outb(SIO_REG_LOGDEV, LOGDEV_RGB)?;

    if sio.inb(REG_ENABLE)? & ENABLE_MASK != ENABLE_MASK {
        sio.outb(REG_ENABLE, 0xE0)?;
    }

    // Lighting enabled, no pulsing or blinking
    sio.outb(REG_CFG_1, 0x00)?;
    // Header on, pulse off, colours inverted depending on the board
    sio.outb(REG_CFG_3, config_value(invert))?;
    // Some rainbow mode, off
    sio.outb(0xFD, 0x00)
}

/// Writes a colour (selecting the RGB logical device first).
fn write_color<P: PortIo>(sio: &mut SuperIo<'_, P>, color: Rgb) -> io::Result<()> {
    sio.outb(SIO_REG_LOGDEV, LOGDEV_RGB)?;

    for (register, value) in color_writes(color) {
        sio.outb(register, value)?;
    }

    Ok(())
}

struct MsiRgb;

impl Driver for MsiRgb {
    fn name(&self) -> &'static str {
        DRIVER
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let board_name = ctx.dmi().board_name.clone();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        if !is_msi_vendor(&ctx.dmi().board_vendor) || ctx.shared_buses_excluded() {
            return devices;
        }

        // Cheap check first: do not touch the ports of a board OpenRGB
        // would not accept anyway
        let Some(invert) = board_inversion(&board_name) else {
            return devices;
        };

        let _session = SIO_LOCK
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        let mut port = match DevPort::open() {
            Ok(port) => port,
            Err(err) => {
                ctx.log(format!("cannot open /dev/port: {err}"));
                return devices;
            }
        };

        for base in SIO_ADDRESSES {
            let mut sio = SuperIo {
                io: &mut port,
                base,
            };
            let probed = sio.enter().and_then(|()| sio.chip_id());
            // Best effort, the chip may not be there
            let _ = sio.exit();

            let chip_id = match probed {
                Ok(chip_id) => chip_id,
                Err(err) => {
                    ctx.log(format!("Super-IO 0x{base:02X}: {err}"));
                    continue;
                }
            };

            if !is_supported_chip(chip_id) || !ctx.claim(format!("superio:0x{base:02x}")) {
                continue;
            }

            devices.push(Box::new(MsiRgbBoard {
                info: DeviceInfo {
                    id: device_id(base),
                    name: format!("MSI {board_name}"),
                    vendor: VENDOR.to_string(),
                    kind: DeviceKind::Motherboard,
                    location: format!("SIO: 0x{base:X}"),
                    driver: DRIVER.to_string(),
                    zones: vec![ZoneInfo::fixed("MSI Zone", 1)],
                },
                base,
                invert,
                initialised: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let base = SIO_ADDRESSES
            .into_iter()
            .find(|base| controller.location == format!("SIO: 0x{base:X}"))?;
        let color = controller.effective_colors().first().copied()?;

        Some(DeviceConfig::new(
            device_id(base),
            controller.name.clone(),
            vec![color],
        ))
    }
}

/// `superio:0x2e`, the id scheme for Super-IO devices.
fn device_id(base: u16) -> String {
    format!("superio:0x{base:02x}")
}

struct MsiRgbBoard {
    info: DeviceInfo,
    base: u16,
    invert: bool,
    initialised: bool,
}

impl Device for MsiRgbBoard {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{} takes one colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        let _session = SIO_LOCK
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        let mut port = DevPort::open().map_err(|err| Error::io("opening /dev/port", err))?;
        let mut sio = SuperIo {
            io: &mut port,
            base: self.base,
        };

        let result = sio.enter().and_then(|()| {
            if !self.initialised {
                init(&mut sio, self.invert)?;
            }

            write_color(&mut sio, *color)
        });
        let _ = sio.exit();

        result.map_err(|err| Error::io("writing the Super-IO RGB registers", err))?;
        self.initialised = true;
        Ok(())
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
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            ))),
        }
    }
}

/// OpenRGB's only mode, "Direct".
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode};
    use std::collections::HashMap;

    /// Records writes; reads come from a register map behind the index port.
    #[derive(Default)]
    struct FakePorts {
        writes: Vec<(u16, u8)>,
        /// `(register, value)` of every write to the data port.
        data: Vec<(u8, u8)>,
        index: u8,
        registers: HashMap<u8, u8>,
    }

    impl PortIo for FakePorts {
        fn write(&mut self, port: u16, value: u8) -> io::Result<()> {
            if port == 0x2E {
                self.index = value;
            } else if port == 0x2F {
                self.registers.insert(self.index, value);
                self.data.push((self.index, value));
            }

            self.writes.push((port, value));
            Ok(())
        }

        fn read(&mut self, _port: u16) -> io::Result<u8> {
            Ok(self.registers.get(&self.index).copied().unwrap_or(0))
        }
    }

    #[test]
    fn board_table() {
        assert_eq!(BOARDS.len(), 50);
        assert_eq!(board_inversion("MS-7B98"), Some(true));
        assert_eq!(board_inversion("MAG B550 TOMAHAWK (MS-7C91)"), None);
        assert_eq!(board_inversion("B350 KRAIT GAMING (MS-7B08)"), Some(false));
        assert_eq!(board_inversion("PRO Z790-A (MS-7D95)"), Some(false));
        assert_eq!(board_inversion(""), None);
    }

    #[test]
    fn vendor_and_chip_checks() {
        assert!(is_msi_vendor("Micro-Star International Co., Ltd."));
        assert!(is_msi_vendor("MSI"));
        assert!(!is_msi_vendor("Gigabyte Technology Co., Ltd."));
        // Revision bits in the low three bits are ignored
        assert!(is_supported_chip(0xD352));
        assert!(is_supported_chip(0xD450));
        assert!(!is_supported_chip(0xD428));
        assert!(!is_supported_chip(0xFFFF));
    }

    #[test]
    fn color_registers() {
        let writes = color_writes(Rgb::new(0xF0, 0x80, 0x1F));

        assert_eq!(writes[0], (0xF0, 0xFF));
        assert_eq!(writes[3], (0xF3, 0xFF));
        assert_eq!(writes[4], (0xF4, 0x88));
        assert_eq!(writes[7], (0xF7, 0x88));
        assert_eq!(writes[8], (0xF8, 0x11));
        assert_eq!(writes[11], (0xFB, 0x11));
    }

    #[test]
    fn config_register_value() {
        assert_eq!(config_value(false), 0xE2);
        assert_eq!(config_value(true), 0xFE);
    }

    #[test]
    fn chip_id_reads_high_byte_first() {
        let mut ports = FakePorts::default();
        let mut sio = SuperIo {
            io: &mut ports,
            base: 0x2E,
        };

        sio.enter().unwrap();
        assert_eq!(ports.writes, [(0x2E, 0x87), (0x2E, 0x87)]);

        // The fake returns the same register for every read, so only the
        // access pattern is checked here
        let mut sio = SuperIo {
            io: &mut ports,
            base: 0x2E,
        };
        sio.chip_id().unwrap();

        assert_eq!(
            &ports.writes[2..],
            [(0x2E, 0x20), (0x2E, 0x21)],
            "index writes for the two id registers"
        );
    }

    #[test]
    fn init_sequence() {
        let mut ports = FakePorts::default();
        ports.registers.insert(0x2C, 0b0000_1000);
        ports.registers.insert(REG_ENABLE, 0x00);

        let mut sio = SuperIo {
            io: &mut ports,
            base: 0x2E,
        };
        init(&mut sio, true).unwrap();

        assert_eq!(
            ports.data,
            [
                (0x07, 0x09),
                // bit 3 cleared, bit 4 set
                (0x2C, 0b0001_0000),
                (0x07, 0x12),
                // not enabled yet: enable
                (0xE0, 0xE0),
                (0xE4, 0x00),
                (0xFF, 0xFE),
                (0xFD, 0x00),
            ]
        );
    }

    #[test]
    fn enabled_chip_is_not_rewritten() {
        let mut ports = FakePorts::default();
        ports.registers.insert(0x2C, 0);
        ports.registers.insert(REG_ENABLE, 0xE3);

        let mut sio = SuperIo {
            io: &mut ports,
            base: 0x2E,
        };
        init(&mut sio, false).unwrap();

        assert!(!ports.data.contains(&(REG_ENABLE, 0xE0)));
    }

    #[test]
    fn write_color_selects_the_rgb_device_first() {
        let mut ports = FakePorts::default();
        let mut sio = SuperIo {
            io: &mut ports,
            base: 0x2E,
        };

        write_color(&mut sio, Rgb::new(0x10, 0x20, 0x30)).unwrap();

        assert_eq!(ports.data[0], (0x07, 0x12));
        assert_eq!(ports.data[1], (0xF0, 0x11));
        assert_eq!(ports.data.len(), 13);
    }

    #[test]
    fn direct_is_the_only_mode() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert!(!modes[0].has_speed() && !modes[0].has_brightness());
    }
}
