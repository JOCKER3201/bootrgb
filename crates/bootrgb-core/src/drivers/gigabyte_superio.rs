// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Gigabyte "Ambient LED" on ITE IT8620/IT8688 Super I/O chips, the boards
//! whose single RGB header is not driven by RGB Fusion over SMBus or USB.
//!
//! Ported from OpenRGB release 1.1, `Controllers/GigabyteSuperIORGBController`
//! (Ryan Frankcombe) and `super_io/super_io.cpp` (Linux `/dev/port` path).
//!
//! # Access
//!
//! The Super I/O index/data port pair (0x2E/0x2F or 0x4E/0x4F) is reached
//! through `/dev/port` with plain seek/read/write, like OpenRGB; that needs
//! root and `CONFIG_DEVPORT`. No `ioperm` or unsafe code is involved.
//!
//! # Detection
//!
//! OpenRGB runs for every board whose DMI `board_vendor` is
//! `Gigabyte Technology Co., Ltd.`, enters the ITE configuration mode on both
//! 0x2E and 0x4E, reads the chip id from registers 0x20/0x21 and accepts
//! `id & 0xFFF8` of 0x8620 (IT8620) or 0x8688 (IT8688) when the board name
//! contains `X570 UD` or `Z390 DESIGNARE-CF`. Stricter here: the port
//! pair is only touched when vendor **and** board name already match, so
//! no other board ever sees an access. Entering the configuration mode
//! (writes `87 87` to the index port, then the register selects `87 01 55
//! 55`, each followed by a data port read, as `GigabyteSuperIOEnter`) and
//! reading the id are the only writes of detection; they are done in dry
//! runs too because the id cannot be read otherwise. Afterwards the chip is
//! taken out of the configuration mode with register 0x02 = 0x02 ("wait for
//! key", what the kernel's it87 driver writes); OpenRGB leaves it open.
//!
//! # Colours
//!
//! One LED (`LED_C1`) in the zone `Gigabyte Zone`. [`Device::set_colors`] does
//! what OpenRGB's Direct mode does and, because the BIOS may have left an
//! effect running, selects the static effect first (OpenRGB's Direct mode
//! has the same value as its Static mode, 0, and writes these registers when
//! it is selected):
//!
//! 1. `ChipEntry`: the entry sequence above, then register 0x07 = 0x00
//!    (select logical device 0).
//! 2. Static effect: registers 0xB0, 0xB1, 0xB2, 0xC0, 0xC1, 0xC2 =
//!    `0F 00 20 0F 00 10`.
//! 3. `ChipExit`: register 0x02 = 0x01, the value OpenRGB writes. On ITE
//!    chips the datasheet describes bit 0 of this register as a
//!    logical-device reset; OpenRGB users run it on these boards without
//!    harm, but this is the one write in the module that bootrgb cannot
//!    vouch for; see [`CHIP_EXIT_VALUE`].
//! 4. A second `ChipEntry`, the colour registers 0xB3/0xB4/0xB5 and
//!    0xC3/0xC4/0xC5 = R, G, B (both banks), and `ChipExit`.
//!
//! # Modes
//!
//! The five OpenRGB modes: `Direct` and `Static` (both 0, the static effect
//! plus the colour, exactly [`Device::set_colors`]), `Rainbow` (1),
//! `Breathing` (2) and `Flashing` (3). `DeviceUpdateMode` is `SetMode`: the
//! chip entry, the effect's register writes (`GIGABYTE_SUPERIO_*_REGISTER_n`
//! / `_VALUE_n`) and the chip exit; all four modes have per-LED colours, so
//! the colour registers are written afterwards like `DeviceUpdateLEDs` does.
//! Nothing is persistent: the controller has no save command.

use std::fs::{File, OpenOptions};
use std::io::{self, Read, Seek, SeekFrom, Write};

use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};

const DRIVER_NAME: &str = "gigabyte_superio";
const VENDOR: &str = "Gigabyte";

/// DMI `board_vendor` of the boards OpenRGB checks.
const BOARD_VENDOR: &str = "Gigabyte Technology Co., Ltd.";
/// OpenRGB `compatible_devices`: substrings of the DMI board name.
const COMPATIBLE_BOARDS: [&str; 2] = ["X570 UD", "Z390 DESIGNARE-CF"];
/// OpenRGB `sio_addrs`.
const SIO_ADDRESSES: [u16; 2] = [0x2E, 0x4E];

/// `super_io.h`: id register, id mask and the accepted chips.
const REG_DEVID: u8 = 0x20;
const ID_MASK: u16 = 0xFFF8;
const ITE8620_ID: u16 = 0x8620;
const ITE8688_ID: u16 = 0x8688;

/// `GIGABYTE_SUPERIO_EXTENDED_FUNCTION_ENTRY_1..4`.
const ENTRY_KEYS: [u8; 4] = [0x87, 0x01, 0x55, 0x55];
/// `superio_enter` writes this twice to the index port first.
const ENTER_BYTE: u8 = 0x87;

const REG_LDN_SELECT: u8 = 0x07;
const LDN: u8 = 0x00;
const REG_CONFIG_CONTROL: u8 = 0x02;
/// OpenRGB `GIGABYTE_SUPERIO_CHIPEXIT_VALUE_1`. Bit 0 of the ITE
/// configuration control register is documented as "reset logical devices";
/// kept because OpenRGB's ambient LED support is proven with it.
pub const CHIP_EXIT_VALUE: u8 = 0x01;
/// "Return to wait-for-key state" only, used after identification.
const WAIT_FOR_KEY: u8 = 0x02;

const RED_REGISTERS: [u8; 2] = [0xB3, 0xC3];
const GREEN_REGISTERS: [u8; 2] = [0xB4, 0xC4];
const BLUE_REGISTERS: [u8; 2] = [0xB5, 0xC5];

/// `GIGABYTE_SUPERIO_STATIC_REGISTER_1..6` and their values.
const STATIC_EFFECT: [(u8, u8); 6] = [
    (0xB0, 0x0F),
    (0xB1, 0x00),
    (0xB2, 0x20),
    (0xC0, 0x0F),
    (0xC1, 0x00),
    (0xC2, 0x10),
];

/// `GIGABYTE_MODE1_*`: the mode values (and OpenRGB's `Direct` value).
const MODE_STATIC: u32 = 0x00;
const MODE_RAINBOW: u32 = 0x01;
const MODE_BREATHING: u32 = 0x02;
const MODE_FLASHING: u32 = 0x03;

/// `GIGABYTE_SUPERIO_RAINBOW_REGISTER_1..8` and their values (register 0xB0
/// and 0xC0 are written twice, as in OpenRGB).
const RAINBOW_EFFECT: [(u8, u8); 8] = [
    (0xB0, 0x00),
    (0xB1, 0x00),
    (0xB2, 0xA0),
    (0xB0, 0x7F),
    (0xC0, 0x00),
    (0xC1, 0x00),
    (0xC2, 0x90),
    (0xC0, 0x7F),
];

/// `GIGABYTE_SUPERIO_BREATHING_REGISTER_1..6` and their values.
const BREATHING_EFFECT: [(u8, u8); 6] = [
    (0xB0, 0x8F),
    (0xB1, 0x00),
    (0xB2, 0x20),
    (0xC0, 0x8F),
    (0xC1, 0x00),
    (0xC2, 0x10),
];

/// `GIGABYTE_SUPERIO_FLASHING_REGISTER_1..6` and their values.
const FLASHING_EFFECT: [(u8, u8); 6] = [
    (0xB0, 0x0F),
    (0xB1, 0x08),
    (0xB2, 0x20),
    (0xC0, 0x0F),
    (0xC1, 0x08),
    (0xC2, 0x10),
];

/// Byte access to I/O ports; `/dev/port` in production, a mock in tests.
trait PortIo: Send {
    fn outb(&mut self, port: u16, value: u8) -> io::Result<()>;
    fn inb(&mut self, port: u16) -> io::Result<u8>;
}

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
    fn outb(&mut self, port: u16, value: u8) -> io::Result<()> {
        self.0.seek(SeekFrom::Start(u64::from(port)))?;
        self.0.write_all(&[value])
    }

    fn inb(&mut self, port: u16) -> io::Result<u8> {
        let mut byte = [0u8; 1];

        self.0.seek(SeekFrom::Start(u64::from(port)))?;
        self.0.read_exact(&mut byte)?;
        Ok(byte[0])
    }
}

/// OpenRGB `superio_outb`: select `reg` on the index port, write `value`
/// to the data port.
fn superio_outb(io: &mut dyn PortIo, ioreg: u16, reg: u8, value: u8) -> io::Result<()> {
    io.outb(ioreg, reg)?;
    io.outb(ioreg + 1, value)
}

/// OpenRGB `superio_inb`.
fn superio_inb(io: &mut dyn PortIo, ioreg: u16, reg: u8) -> io::Result<u8> {
    io.outb(ioreg, reg)?;
    io.inb(ioreg + 1)
}

/// OpenRGB `superio_enter` followed by the four `superio_inb` calls of
/// `GigabyteSuperIOEnter`.
fn enter_configuration_mode(io: &mut dyn PortIo, ioreg: u16) -> io::Result<()> {
    io.outb(ioreg, ENTER_BYTE)?;
    io.outb(ioreg, ENTER_BYTE)?;

    for key in ENTRY_KEYS {
        superio_inb(io, ioreg, key)?;
    }

    Ok(())
}

/// The chip id after entering the configuration mode.
fn read_chip_id(io: &mut dyn PortIo, ioreg: u16) -> io::Result<u16> {
    let high = superio_inb(io, ioreg, REG_DEVID)?;
    let low = superio_inb(io, ioreg, REG_DEVID + 1)?;

    Ok(u16::from(high) << 8 | u16::from(low))
}

fn is_supported_chip(id: u16) -> bool {
    matches!(id & ID_MASK, ITE8620_ID | ITE8688_ID)
}

fn is_supported_board(vendor: &str, board_name: &str) -> bool {
    vendor == BOARD_VENDOR
        && COMPATIBLE_BOARDS
            .iter()
            .any(|compatible| board_name.contains(compatible))
}

/// OpenRGB `ChipEntry`.
fn chip_entry(io: &mut dyn PortIo, ioreg: u16) -> io::Result<()> {
    enter_configuration_mode(io, ioreg)?;
    superio_outb(io, ioreg, REG_LDN_SELECT, LDN)
}

/// OpenRGB `ChipExit`.
fn chip_exit(io: &mut dyn PortIo, ioreg: u16) -> io::Result<()> {
    superio_outb(io, ioreg, REG_CONFIG_CONTROL, CHIP_EXIT_VALUE)
}

/// OpenRGB `SetMode(value)`: the chip entry, the effect's registers and the
/// chip exit. Unknown mode values write nothing (OpenRGB's `switch` has no
/// default either).
fn select_effect(io: &mut dyn PortIo, ioreg: u16, mode: u32) -> io::Result<()> {
    let effect: &[(u8, u8)] = match mode {
        MODE_STATIC => &STATIC_EFFECT,
        MODE_RAINBOW => &RAINBOW_EFFECT,
        MODE_BREATHING => &BREATHING_EFFECT,
        MODE_FLASHING => &FLASHING_EFFECT,
        _ => &[],
    };

    chip_entry(io, ioreg)?;

    for &(register, value) in effect {
        superio_outb(io, ioreg, register, value)?;
    }

    chip_exit(io, ioreg)
}

/// OpenRGB `SetMode(GIGABYTE_MODE1_STATIC)`.
fn select_static_effect(io: &mut dyn PortIo, ioreg: u16) -> io::Result<()> {
    select_effect(io, ioreg, MODE_STATIC)
}

/// OpenRGB `SetColor`.
fn write_color(io: &mut dyn PortIo, ioreg: u16, color: Rgb) -> io::Result<()> {
    chip_entry(io, ioreg)?;

    for bank in 0..2 {
        superio_outb(io, ioreg, RED_REGISTERS[bank], color.r)?;
        superio_outb(io, ioreg, GREEN_REGISTERS[bank], color.g)?;
        superio_outb(io, ioreg, BLUE_REGISTERS[bank], color.b)?;
    }

    chip_exit(io, ioreg)
}

struct AmbientLed {
    info: DeviceInfo,
    ioreg: u16,
    port: Box<dyn PortIo>,
}

impl Device for AmbientLed {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = *colors
            .first()
            .ok_or_else(|| Error::protocol(format!("{}: no colour given", self.info.name)))?;
        let context = format!(
            "{}: writing the Super I/O at 0x{:X}",
            self.info.name, self.ioreg
        );

        select_static_effect(self.port.as_mut(), self.ioreg)
            .and_then(|()| write_color(self.port.as_mut(), self.ioreg, color))
            .map_err(|err| Error::io(context, err))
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
        let mode = mode_list().into_iter().nth(index).ok_or_else(|| {
            Error::unsupported(format!("{}: no lighting mode {index}", self.info.name))
        })?;

        if mode.name == "Direct" {
            return self.set_colors(colors);
        }

        let context = format!(
            "{}: writing the Super I/O at 0x{:X}",
            self.info.name, self.ioreg
        );

        let color =
            if settings.color_mode == ColorMode::PerLed {
                Some(*colors.first().ok_or_else(|| {
                    Error::protocol(format!("{}: no colour given", self.info.name))
                })?)
            } else {
                None
            };

        select_effect(self.port.as_mut(), self.ioreg, mode.value)
            .map_err(|err| Error::io(context.clone(), err))?;

        if let Some(color) = color {
            write_color(self.port.as_mut(), self.ioreg, color)
                .map_err(|err| Error::io(context, err))?;
        }

        Ok(())
    }
}

/// The modes of `RGBController_GigabyteSuperIORGB`.
fn mode_list() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Direct", MODE_STATIC).with_per_led_colors(),
        ModeInfo::new("Static", MODE_STATIC).with_per_led_colors(),
        ModeInfo::new("Rainbow", MODE_RAINBOW).with_per_led_colors(),
        ModeInfo::new("Breathing", MODE_BREATHING).with_per_led_colors(),
        ModeInfo::new("Flashing", MODE_FLASHING).with_per_led_colors(),
    ]
}

fn device_info(board_name: &str, ioreg: u16) -> DeviceInfo {
    DeviceInfo {
        id: crate::id::superio(ioreg),
        name: format!("Gigabyte {board_name}"),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Motherboard,
        location: format!("SIO: 0x{ioreg:X}"),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Gigabyte Zone", 1)],
    }
}

/// Chip ids of the ITE parts that must never enter or leave the
/// configuration mode (Linux it87 `FEAT_NOCONF`: IT8792E/IT8795E, early
/// IT87952E and IT8790E). On Gigabyte boards they sit at the second address
/// and a mode swap causes LPC bus errors and hangs; they are already in the
/// configuration mode, so their id reads without any key sequence.
const NO_CONFIG_SWAP_IDS: [u16; 3] = [0x8733, 0x8695, 0x8790];

/// Identifies the chip behind `ioreg`. Like the Linux it87 driver, the id
/// is first read WITHOUT the key sequence; a chip that must never swap
/// modes is reported as an error and is not touched any further.
/// Otherwise: enter, read the id, leave again.
fn identify(io: &mut dyn PortIo, ioreg: u16) -> io::Result<u16> {
    let resident = read_chip_id(io, ioreg)?;

    if NO_CONFIG_SWAP_IDS.contains(&resident) {
        return Err(io::Error::new(
            io::ErrorKind::Unsupported,
            format!("chip 0x{resident:04X} must not enter or leave the configuration mode"),
        ));
    }

    enter_configuration_mode(io, ioreg)?;

    let id = read_chip_id(io, ioreg);
    // Leave the configuration mode whatever the read did.
    let exit = superio_outb(io, ioreg, REG_CONFIG_CONTROL, WAIT_FOR_KEY);

    let id = id?;
    exit?;
    Ok(id)
}

struct GigabyteSuperIoDriver;

impl Driver for GigabyteSuperIoDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let dmi = ctx.dmi().clone();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        if !is_supported_board(&dmi.board_vendor, &dmi.board_name) || ctx.shared_buses_excluded() {
            return devices;
        }

        for ioreg in SIO_ADDRESSES {
            let mut port = match DevPort::open() {
                Ok(port) => port,
                Err(err) => {
                    ctx.log(format!("cannot open /dev/port: {err}"));
                    return devices;
                }
            };

            let chip = match identify(&mut port, ioreg) {
                Ok(chip) => chip,
                Err(err) => {
                    ctx.log(format!("cannot read the Super I/O at 0x{ioreg:X}: {err}"));
                    continue;
                }
            };

            if !is_supported_chip(chip) || !ctx.claim(crate::id::superio(ioreg)) {
                continue;
            }

            devices.push(Box::new(AmbientLed {
                info: device_info(&dmi.board_name, ioreg),
                ioreg,
                port: Box::new(port),
            }));

            // The RGB chip is the first one; the second address of these
            // boards holds a chip that must be left alone.
            break;
        }

        devices
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GigabyteSuperIoDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ModeFlags};
    use std::collections::HashMap;
    use std::sync::{Arc, Mutex};

    /// One port access: direction, port and value.
    type Access = (&'static str, u16, u8);

    /// Logs every port access; the data port of register 0x20/0x21 answers
    /// with a chip id.
    #[derive(Clone, Default)]
    struct MockPorts {
        log: Arc<Mutex<Vec<Access>>>,
        selected: Arc<Mutex<u8>>,
        id_registers: Arc<Mutex<HashMap<u8, u8>>>,
    }

    impl PortIo for MockPorts {
        fn outb(&mut self, port: u16, value: u8) -> io::Result<()> {
            if port & 1 == 0 {
                *self.selected.lock().unwrap() = value;
            }

            self.log.lock().unwrap().push(("out", port, value));
            Ok(())
        }

        fn inb(&mut self, port: u16) -> io::Result<u8> {
            let register = *self.selected.lock().unwrap();
            let value = self
                .id_registers
                .lock()
                .unwrap()
                .get(&register)
                .copied()
                .unwrap_or(0);

            self.log.lock().unwrap().push(("in", port, value));
            Ok(value)
        }
    }

    fn chip(id: u16) -> MockPorts {
        let ports = MockPorts::default();
        {
            let mut registers = ports.id_registers.lock().unwrap();
            registers.insert(0x20, (id >> 8) as u8);
            registers.insert(0x21, id as u8);
        }
        ports
    }

    /// The (register, value) pairs written to data port `ioreg + 1`.
    fn data_writes(ports: &MockPorts, ioreg: u16) -> Vec<(u8, u8)> {
        let log = ports.log.lock().unwrap();
        let mut pairs = Vec::new();
        let mut index = 0u8;

        for &(kind, port, value) in log.iter() {
            if kind == "out" && port == ioreg {
                index = value;
            } else if kind == "out" && port == ioreg + 1 {
                pairs.push((index, value));
            }
        }

        pairs
    }

    #[test]
    fn accepts_the_boards_and_chips_of_openrgb() {
        assert!(is_supported_board(BOARD_VENDOR, "X570 UD"));
        assert!(is_supported_board(BOARD_VENDOR, "Z390 DESIGNARE-CF"));
        assert!(!is_supported_board(BOARD_VENDOR, "X570 AORUS ELITE"));
        assert!(!is_supported_board("ASUSTeK COMPUTER INC.", "X570 UD"));

        assert!(is_supported_chip(0x8620));
        assert!(is_supported_chip(0x8627));
        assert!(is_supported_chip(0x8688));
        assert!(is_supported_chip(0x868F));
        assert!(!is_supported_chip(0x8628));
        assert!(!is_supported_chip(0x8728));
    }

    #[test]
    fn identification_enters_reads_and_leaves() {
        let mut ports = chip(0x8688);
        let id = identify(&mut ports, 0x2E).unwrap();

        assert_eq!(id, 0x8688);

        let full_log = ports.log.lock().unwrap();
        // The id is read first without any key sequence.
        assert_eq!(full_log[0], ("out", 0x2E, 0x20));
        assert_eq!(full_log[2], ("out", 0x2E, 0x21));
        let log = &full_log[4..];
        // superio_enter: 87 87 on the index port.
        assert_eq!(log[0], ("out", 0x2E, 0x87));
        assert_eq!(log[1], ("out", 0x2E, 0x87));
        // 87 01 55 55 as register selects, each followed by a data read.
        let keys: Vec<u8> = log[2..]
            .iter()
            .step_by(2)
            .take(4)
            .map(|entry| entry.2)
            .collect();
        assert_eq!(keys, [0x87, 0x01, 0x55, 0x55]);
        assert_eq!(log[3].0, "in");
        assert_eq!(log[3].1, 0x2F);
        drop(full_log);

        // Only the exit is written to the data port.
        assert_eq!(data_writes(&ports, 0x2E), [(0x02, 0x02)]);
    }

    #[test]
    fn chips_that_must_not_swap_modes_get_no_key_sequence_or_exit() {
        for id in NO_CONFIG_SWAP_IDS {
            let mut ports = chip(id);

            assert!(identify(&mut ports, 0x4E).is_err());

            let log = ports.log.lock().unwrap();
            // Only the two id register selects and their reads.
            assert_eq!(
                *log,
                [
                    ("out", 0x4E, 0x20),
                    ("in", 0x4F, (id >> 8) as u8),
                    ("out", 0x4E, 0x21),
                    ("in", 0x4F, id as u8),
                ]
            );
            drop(log);
            assert!(data_writes(&ports, 0x4E).is_empty());
        }
    }

    #[test]
    fn set_colors_selects_static_then_writes_both_banks() {
        let ports = chip(0x8620);
        let mut led = AmbientLed {
            info: device_info("X570 UD", 0x4E),
            ioreg: 0x4E,
            port: Box::new(ports.clone()),
        };

        led.set_colors(&[Rgb::new(0x12, 0x34, 0x56)]).unwrap();

        assert_eq!(
            data_writes(&ports, 0x4E),
            [
                // static effect
                (0x07, 0x00),
                (0xB0, 0x0F),
                (0xB1, 0x00),
                (0xB2, 0x20),
                (0xC0, 0x0F),
                (0xC1, 0x00),
                (0xC2, 0x10),
                (0x02, 0x01),
                // colour
                (0x07, 0x00),
                (0xB3, 0x12),
                (0xB4, 0x34),
                (0xB5, 0x56),
                (0xC3, 0x12),
                (0xC4, 0x34),
                (0xC5, 0x56),
                (0x02, 0x01),
            ]
        );
        assert!(led.set_colors(&[]).is_err());
    }

    fn ambient_led(ports: &MockPorts) -> AmbientLed {
        AmbientLed {
            info: device_info("X570 UD", 0x4E),
            ioreg: 0x4E,
            port: Box::new(ports.clone()),
        }
    }

    fn per_led_settings(led: &AmbientLed, name: &str) -> (usize, ModeSettings) {
        let modes = led.modes();
        let index = crate::mode::find_mode(&modes, name).unwrap();
        (index, modes[index].settings(&crate::ModeChoice::new(name)))
    }

    #[test]
    fn mode_list_is_consistent_and_matches_openrgb() {
        let ports = chip(0x8620);
        let led = ambient_led(&ports);
        let modes = led.modes();

        assert!(check_modes(&modes).is_empty());
        let listed: Vec<(&str, u32)> = modes.iter().map(|m| (m.name.as_str(), m.value)).collect();
        assert_eq!(
            listed,
            [
                ("Direct", 0),
                ("Static", 0),
                ("Rainbow", 1),
                ("Breathing", 2),
                ("Flashing", 3)
            ]
        );
        assert!(modes.iter().all(|m| m.flags == ModeFlags::PER_LED_COLOR));
        assert!(modes
            .iter()
            .all(|m| m.defaults.color_mode == ColorMode::PerLed));
    }

    #[test]
    fn direct_and_static_do_what_set_colors_does() {
        let colors = [Rgb::new(1, 2, 3)];
        let reference = chip(0x8620);
        ambient_led(&reference).set_colors(&colors).unwrap();

        for name in ["Direct", "Static"] {
            let ports = chip(0x8620);
            let mut led = ambient_led(&ports);
            let (index, settings) = per_led_settings(&led, name);

            led.set_mode(index, &settings, &colors).unwrap();
            assert_eq!(data_writes(&ports, 0x4E), data_writes(&reference, 0x4E));
        }
    }

    #[test]
    fn effects_write_their_registers_then_the_colour() {
        let cases: [(&str, Vec<(u8, u8)>); 3] = [
            (
                "Rainbow",
                vec![
                    (0xB0, 0x00),
                    (0xB1, 0x00),
                    (0xB2, 0xA0),
                    (0xB0, 0x7F),
                    (0xC0, 0x00),
                    (0xC1, 0x00),
                    (0xC2, 0x90),
                    (0xC0, 0x7F),
                ],
            ),
            (
                "Breathing",
                vec![
                    (0xB0, 0x8F),
                    (0xB1, 0x00),
                    (0xB2, 0x20),
                    (0xC0, 0x8F),
                    (0xC1, 0x00),
                    (0xC2, 0x10),
                ],
            ),
            (
                "Flashing",
                vec![
                    (0xB0, 0x0F),
                    (0xB1, 0x08),
                    (0xB2, 0x20),
                    (0xC0, 0x0F),
                    (0xC1, 0x08),
                    (0xC2, 0x10),
                ],
            ),
        ];

        for (name, registers) in cases {
            let ports = chip(0x8620);
            let mut led = ambient_led(&ports);
            let (index, settings) = per_led_settings(&led, name);

            led.set_mode(index, &settings, &[Rgb::new(0xAA, 0xBB, 0xCC)])
                .unwrap();

            let mut expected = vec![(0x07, 0x00)];
            expected.extend(registers);
            expected.extend([
                (0x02, 0x01),
                (0x07, 0x00),
                (0xB3, 0xAA),
                (0xB4, 0xBB),
                (0xB5, 0xCC),
                (0xC3, 0xAA),
                (0xC4, 0xBB),
                (0xC5, 0xCC),
                (0x02, 0x01),
            ]);
            assert_eq!(data_writes(&ports, 0x4E), expected, "{name}");
        }
    }

    #[test]
    fn rejects_a_missing_mode_or_colour() {
        let ports = chip(0x8620);
        let mut led = ambient_led(&ports);
        let (index, settings) = per_led_settings(&led, "Rainbow");

        assert!(led.set_mode(9, &settings, &[Rgb::BLACK]).is_err());
        assert!(led.set_mode(index, &settings, &[]).is_err());
    }

    #[test]
    fn device_description() {
        let info = device_info("X570 UD", 0x2E);

        assert_eq!(info.id, "superio:0x2e");
        assert_eq!(info.name, "Gigabyte X570 UD");
        assert_eq!(info.location, "SIO: 0x2E");
        assert_eq!(info.led_count(), 1);
        assert_eq!(info.kind, DeviceKind::Motherboard);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = [Rgb::new(1, 2, 3)];
        let reference = chip(0x8620);
        ambient_led(&reference).set_colors(&colors).unwrap();
        let fresh = data_writes(&reference, 0x4E);

        // Every call selects the static effect before the colour, which
        // replaces the registers of each effect.
        for name in ["Rainbow", "Breathing", "Flashing"] {
            let ports = chip(0x8620);
            let mut led = ambient_led(&ports);
            let (index, settings) = per_led_settings(&led, name);
            led.set_mode(index, &settings, &colors).unwrap();
            let after_mode = data_writes(&ports, 0x4E).len();
            led.set_colors(&colors).unwrap();
            assert_eq!(data_writes(&ports, 0x4E)[after_mode..], fresh, "{name}");
        }
    }
}
