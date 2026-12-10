// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Crucial Ballistix RGB DRAM over SMBus.
//!
//! Ported from OpenRGB 1.1 `Controllers/CrucialController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection, on every DRAM SMBus (`IF_DRAM_SMBUS`):
//!
//! 1. Modules that still sit on the power-up address 0x27 are moved to a
//!    free address of `0x39-0x3C, 0x20-0x23`, one slot at a time (see
//!    [`remap`]). This is the only write done by detection.
//! 2. Each of those eight addresses is tested: the device must answer a
//!    "receive byte", registers 0xA0-0xAF must read back 0-15 and the
//!    16-byte string at 0x1025 or at 0x1030 must be "Micron".
//!
//! Differences from OpenRGB, all on the safe side:
//! - The remapping writes to 0x27 only when the device there passes the
//!   same signature test as a finished module (OpenRGB only checks that
//!   0x27 answers, and would write the remap registers to any device).
//! - No remapping at all in a dry run; modules still waiting on 0x27 are
//!   only reported in the detection log.
//!
//! Colours use the controller's direct registers. The first
//! [`Device::set_colors`] switches the controller to its static effect and
//! loads the per-LED effect colours first, exactly like OpenRGB when it
//! activates its "Direct" mode, so the module stops animating; after that
//! only the direct colour registers are written. Nothing is saved to the
//! module.
//!
//! # Lighting modes
//!
//! The thirteen modes of OpenRGB's `RGBController_Crucial` ("Direct", then
//! "Shift" to "Static"), all with per-LED colours, no speed, brightness or
//! direction. `set_mode` ports `DeviceUpdateMode`: "Direct" does what
//! [`Device::set_colors`] does; every other mode loads the eight effect
//! colours (per-LED colour mode) and then selects the effect with the fixed
//! speed byte 0x10. OpenRGB's `DeviceUpdateLEDs` for the effect modes would
//! send the same effect colours again (and the static effect once more), so
//! it is not repeated. OpenRGB marks none of these modes as saved to the
//! module and sends no save command.

use std::io;
use std::thread::sleep;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, Adapter, Bus, SharedBus};

/// Addresses modules are moved to and scanned at, in OpenRGB's order.
const ADDRESSES: [u8; 8] = [0x39, 0x3A, 0x3B, 0x3C, 0x20, 0x21, 0x22, 0x23];

/// Address every Crucial module answers on after power-up.
const POWER_UP_ADDRESS: u8 = 0x27;

/// Number of DIMM slots OpenRGB tries to remap.
const SLOTS: u8 = 4;

const LED_COUNT: usize = 8;
const NAME: &str = "Crucial DRAM";

const REG_DEVICE_VERSION: u16 = 0x1000;
const REG_MICRON_CHECK_1: u16 = 0x1025;
const REG_MICRON_CHECK_2: u16 = 0x1030;

const REG_EFFECT_MODE: u16 = 0x820F;
const REG_EFFECT_LED_MASK: u16 = 0x82E9;
const REG_EFFECT_ARG_0: u16 = 0x82EA;
const REG_EFFECT_ARG_1: u16 = 0x82EB;
const REG_EFFECT_ARG_2: u16 = 0x82EC;
const REG_EFFECT_ARG_3: u16 = 0x82ED;
const REG_EFFECT_ARG_4: u16 = 0x82EE;
const REG_EFFECT_ARG_5: u16 = 0x82EF;
const REG_EFFECT_COMMIT: u16 = 0x82F0;

const REG_DIRECT_RED: u16 = 0x8300;
const REG_DIRECT_GREEN: u16 = 0x8340;
const REG_DIRECT_BLUE: u16 = 0x8380;

const MODE_STATIC: u8 = 0xCF;
/// OpenRGB's value of the "Direct" mode, which is no effect of the module.
const MODE_DIRECT: u32 = 0xFFFF;
const EFFECT_SPEED: u8 = 0x10;
const COMMIT_EFFECT_COLOR: u8 = 0x01;
const COMMIT_EFFECT_MODE: u8 = 0x84;
const COMMIT_REMAP: u8 = 0xF0;

/// The modes of OpenRGB's `RGBController_Crucial`, in its order: name and
/// value (`CRUCIAL_MODE_*`); all of them have per-LED colours.
const MODES: [(&str, u32); 13] = [
    ("Direct", MODE_DIRECT),
    ("Shift", 0x1F),
    ("Gradient Shift", 0x2F),
    ("Fill", 0x3F),
    ("Stack", 0x4F),
    ("Double Stack", 0x5F),
    ("Breathing", 0x6F),
    ("Motion Point", 0x7F),
    ("Inside Out", 0x8F),
    ("Color Step", 0x9F),
    ("Water Wave (Color Blending)", 0xAF),
    ("Flashing", 0xBF),
    ("Static", MODE_STATIC as u32),
];

fn mode_list() -> Vec<ModeInfo> {
    MODES
        .iter()
        .map(|&(name, value)| ModeInfo::new(name, value).with_per_led_colors())
        .collect()
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CrucialDram)]
}

/// The SMBus operations this driver needs, so the protocol code can be
/// exercised against a simulated module in the tests.
trait Port {
    fn read_byte(&mut self, address: u8) -> io::Result<u8>;
    fn read_byte_data(&mut self, address: u8, command: u8) -> io::Result<u8>;
    fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()>;
    fn write_word_data(&mut self, address: u8, command: u8, value: u16) -> io::Result<()>;
    fn write_block_data(&mut self, address: u8, command: u8, bytes: &[u8]) -> io::Result<()>;
}

impl Port for Bus {
    fn read_byte(&mut self, address: u8) -> io::Result<u8> {
        Bus::read_byte(self, address)
    }

    fn read_byte_data(&mut self, address: u8, command: u8) -> io::Result<u8> {
        Bus::read_byte_data(self, address, command)
    }

    fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()> {
        Bus::write_byte_data(self, address, command, value)
    }

    fn write_word_data(&mut self, address: u8, command: u8, value: u16) -> io::Result<()> {
        Bus::write_word_data(self, address, command, value)
    }

    fn write_block_data(&mut self, address: u8, command: u8, bytes: &[u8]) -> io::Result<()> {
        Bus::write_block_data(self, address, command, bytes)
    }
}

fn set_register(bus: &mut impl Port, address: u8, register: u16) -> io::Result<()> {
    bus.write_word_data(address, 0x00, register.swap_bytes())
}

fn read_register(bus: &mut impl Port, address: u8, register: u16) -> io::Result<u8> {
    set_register(bus, address, register)?;
    bus.read_byte_data(address, 0x81)
}

fn write_register(bus: &mut impl Port, address: u8, register: u16, value: u8) -> io::Result<()> {
    set_register(bus, address, register)?;
    bus.write_byte_data(address, 0x01, value)
}

fn write_register_block(
    bus: &mut impl Port,
    address: u8,
    register: u16,
    bytes: &[u8],
) -> io::Result<()> {
    set_register(bus, address, register)?;

    if bus.write_block_data(address, 0x03, bytes).is_ok() {
        return Ok(());
    }

    // Same fallback as OpenRGB: byte by byte through the data register
    for &byte in bytes {
        bus.write_byte_data(address, 0x01, byte)?;
    }

    Ok(())
}

fn read_bytes(bus: &mut impl Port, address: u8, register: u16, length: u16) -> io::Result<Vec<u8>> {
    (0..length)
        .map(|offset| read_register(bus, address, register + offset))
        .collect()
}

/// The bytes before the first NUL, like reading a C string; `None` when the
/// buffer holds no NUL at all.
fn c_string(bytes: &[u8]) -> Option<&[u8]> {
    bytes
        .iter()
        .position(|&byte| byte == 0)
        .map(|end| &bytes[..end])
}

fn is_micron(bus: &mut impl Port, address: u8, register: u16) -> bool {
    matches!(
        read_bytes(bus, address, register, 16),
        Ok(bytes) if c_string(&bytes) == Some(b"Micron")
    )
}

/// OpenRGB `TestForCrucialController`: the device answers, registers
/// 0xA0-0xAF read back 0-15 and one of the two Micron strings matches.
fn is_crucial(bus: &mut impl Port, address: u8) -> bool {
    if bus.read_byte(address).is_err() {
        return false;
    }

    let signature = (0xA0u8..0xB0).all(
        |register| matches!(bus.read_byte_data(address, register), Ok(value) if value == register - 0xA0),
    );

    signature
        && (is_micron(bus, address, REG_MICRON_CHECK_1)
            || is_micron(bus, address, REG_MICRON_CHECK_2))
}

/// Firmware date string of the module (16 bytes at 0x1000).
fn read_version(bus: &mut impl Port, address: u8) -> String {
    let bytes = read_bytes(bus, address, REG_DEVICE_VERSION, 16).unwrap_or_default();
    let text = c_string(&bytes).unwrap_or(&bytes);
    String::from_utf8_lossy(text).trim().to_string()
}

/// Result of [`remap`].
#[derive(Debug, PartialEq, Eq)]
enum Remap {
    /// Nothing answers on the power-up address.
    NotNeeded,
    /// Something answers on 0x27 that is not a Crucial module; left alone.
    Foreign,
    /// Dry run: modules are waiting on 0x27, nothing was written.
    Skipped,
    /// (slot, new address) for every slot that was assigned an address.
    Done(Vec<(u8, u8)>),
}

/// Moves modules still answering on 0x27 to their own addresses, the way
/// OpenRGB does: for slot n the next free address is written through 0x27
/// and only the module sitting in slot n takes it.
fn remap(bus: &mut impl Port, dry_run: bool) -> io::Result<Remap> {
    if bus.read_byte(POWER_UP_ADDRESS).is_err() {
        return Ok(Remap::NotNeeded);
    }

    if !is_crucial(bus, POWER_UP_ADDRESS) {
        return Ok(Remap::Foreign);
    }

    if dry_run {
        return Ok(Remap::Skipped);
    }

    let mut assigned = Vec::new();
    let mut next = 0;

    for slot in 0..SLOTS {
        if bus.read_byte(POWER_UP_ADDRESS).is_err() {
            break;
        }

        // The first address in the list that nothing answers on
        let mut target = None;

        while next < ADDRESSES.len() {
            let address = ADDRESSES[next];
            next += 1;

            if bus.read_byte(address).is_err() {
                target = Some(address);
                break;
            }
        }

        let Some(address) = target else {
            break;
        };

        write_register(bus, POWER_UP_ADDRESS, REG_EFFECT_ARG_4, slot)?;
        write_register(bus, POWER_UP_ADDRESS, REG_EFFECT_ARG_5, address << 1)?;
        write_register(bus, POWER_UP_ADDRESS, REG_EFFECT_COMMIT, COMMIT_REMAP)?;
        assigned.push((slot, address));

        sleep(Duration::from_millis(1));
    }

    Ok(Remap::Done(assigned))
}

/// Selects the static effect, as OpenRGB's `SetMode(CRUCIAL_MODE_STATIC)`.
fn send_static_mode(bus: &mut impl Port, address: u8) -> io::Result<()> {
    send_effect_mode(bus, address, MODE_STATIC)
}

/// Selects effect `mode` at the fixed speed (OpenRGB `SetMode`).
fn send_effect_mode(bus: &mut impl Port, address: u8, mode: u8) -> io::Result<()> {
    write_register(bus, address, REG_EFFECT_MODE, mode)?;
    write_register(bus, address, REG_EFFECT_ARG_4, 0x00)?;
    write_register(bus, address, REG_EFFECT_ARG_5, EFFECT_SPEED)?;
    write_register(bus, address, REG_EFFECT_COMMIT, COMMIT_EFFECT_MODE)
}

/// Loads the colour of one LED into the effect engine (OpenRGB
/// `SendEffectColor`).
fn send_effect_color(bus: &mut impl Port, address: u8, led: usize, color: Rgb) -> io::Result<()> {
    write_register(bus, address, REG_EFFECT_LED_MASK, 1 << led)?;
    write_register(bus, address, REG_EFFECT_ARG_0, 0x00)?;
    write_register(bus, address, REG_EFFECT_ARG_1, 0x00)?;
    write_register(bus, address, REG_EFFECT_ARG_2, 0x00)?;
    write_register(bus, address, REG_EFFECT_ARG_3, color.r)?;
    write_register(bus, address, REG_EFFECT_ARG_4, color.g)?;
    write_register(bus, address, REG_EFFECT_ARG_5, color.b)?;
    write_register(bus, address, REG_EFFECT_COMMIT, COMMIT_EFFECT_COLOR)
}

/// Loads the eight effect colours (OpenRGB `SetAllColorsEffect`).
fn send_effect_colors(
    bus: &mut impl Port,
    address: u8,
    colors: &[Rgb; LED_COUNT],
) -> io::Result<()> {
    for (led, &color) in colors.iter().enumerate() {
        send_effect_color(bus, address, led, color)?;
    }

    Ok(())
}

/// OpenRGB `DeviceUpdateMode` for an effect mode (not "Direct"): the effect
/// colours when the colour mode is per-LED, then the effect itself.
fn send_mode(
    bus: &mut impl Port,
    address: u8,
    mode: u8,
    per_led: bool,
    colors: &[Rgb; LED_COUNT],
) -> io::Result<()> {
    if per_led {
        send_effect_colors(bus, address, colors)?;
    }

    send_effect_mode(bus, address, mode)
}

/// Writes the three direct colour planes, eight bytes each (OpenRGB
/// `SendDirectColors`).
fn send_direct_colors(
    bus: &mut impl Port,
    address: u8,
    colors: &[Rgb; LED_COUNT],
) -> io::Result<()> {
    let planes = [
        (REG_DIRECT_RED, colors.map(|color| color.r)),
        (REG_DIRECT_GREEN, colors.map(|color| color.g)),
        (REG_DIRECT_BLUE, colors.map(|color| color.b)),
    ];

    for (register, plane) in planes {
        write_register_block(bus, address, register, &plane)?;
    }

    Ok(())
}

/// Exactly eight colours: the last given colour repeats.
fn padded(colors: &[Rgb]) -> [Rgb; LED_COUNT] {
    let mut result = [Rgb::BLACK; LED_COUNT];

    for (led, slot) in result.iter_mut().enumerate() {
        *slot = colors
            .get(led)
            .or(colors.last())
            .copied()
            .unwrap_or(Rgb::BLACK);
    }

    result
}

struct CrucialDram;

struct CrucialDramDevice {
    info: DeviceInfo,
    bus: SharedBus,
    address: u8,
    /// True once the static effect and the effect colours are loaded.
    in_static_mode: bool,
}

impl Device for CrucialDramDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let shared = self.bus.clone();
        let mut bus = smbus::lock(&shared);
        self.write_colors(&mut *bus, colors)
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
        let Some(&(_, value)) = MODES.get(index) else {
            return Err(Error::unsupported(format!("{NAME} has no mode {index}")));
        };

        if value == MODE_DIRECT {
            return self.set_colors(colors);
        }

        // Every effect value fits a byte
        let mode = u8::try_from(value).unwrap_or(MODE_STATIC);
        let shared = self.bus.clone();
        let mut bus = smbus::lock(&shared);
        self.write_mode(
            &mut *bus,
            mode,
            settings.color_mode == ColorMode::PerLed,
            colors,
        )
    }
}

impl CrucialDramDevice {
    /// The colour path of `set_colors`: the first time (and after any other
    /// effect) the static effect and the effect colours, then the direct
    /// colour registers.
    fn write_colors(&mut self, bus: &mut impl Port, colors: &[Rgb]) -> Result<(), Error> {
        let colors = padded(colors);
        let address = self.address;

        let result = (|| {
            if !self.in_static_mode {
                send_static_mode(bus, address)?;
                send_effect_colors(bus, address, &colors)?;
            }

            send_direct_colors(bus, address, &colors)
        })();

        result.map_err(|err| Error::io(format!("writing the colours to 0x{address:02x}"), err))?;

        self.in_static_mode = true;
        Ok(())
    }

    /// `DeviceUpdateMode` for an effect mode (not "Direct").
    fn write_mode(
        &mut self,
        bus: &mut impl Port,
        mode: u8,
        per_led: bool,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let colors = padded(colors);
        let address = self.address;

        // Whatever runs now, the module no longer shows the static effect
        // with the colours of the direct registers, unless that is the mode;
        // the next `set_colors` selects the static effect again
        self.in_static_mode = false;

        send_mode(bus, address, mode, per_led, &colors)
            .map_err(|err| Error::io(format!("setting the mode on 0x{address:02x}"), err))?;

        self.in_static_mode = mode == MODE_STATIC;
        Ok(())
    }
}

impl CrucialDram {
    fn detect_on(&self, ctx: &mut DetectContext, adapter: &Adapter) -> Vec<Box<dyn Device>> {
        let mut found = Vec::new();

        {
            let mut bus = smbus::lock(&adapter.bus);

            match remap(&mut *bus, ctx.dry_run) {
                Ok(Remap::NotNeeded) => {}
                Ok(Remap::Foreign) => ctx.log(format!(
                    "{}: a device answers on 0x27 without the Crucial signature, not remapping",
                    adapter.info.name
                )),
                Ok(Remap::Skipped) => ctx.log(format!(
                    "{}: dry run, modules are still on 0x27 and were not remapped",
                    adapter.info.name
                )),
                Ok(Remap::Done(assigned)) => {
                    for (slot, address) in assigned {
                        ctx.log(format!(
                            "{}: slot {slot} -> 0x{address:02x}",
                            adapter.info.name
                        ));
                    }
                }
                Err(err) => ctx.log(format!("{}: remapping failed: {err}", adapter.info.name)),
            }

            for address in ADDRESSES {
                if is_crucial(&mut *bus, address) {
                    found.push((address, read_version(&mut *bus, address)));
                }

                sleep(Duration::from_millis(1));
            }
        }

        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (address, version) in found {
            if !ctx.claim(format!("i2c-{}:0x{address:02x}", adapter.info.number)) {
                continue;
            }

            let mut location = format!(
                "{} ({}), address 0x{address:02x}",
                adapter.info.dev_path.display(),
                adapter.info.name
            );

            if !version.is_empty() {
                location.push_str(&format!(", firmware {version}"));
            }

            let info = DeviceInfo {
                id: id::smbus(&adapter.info, address),
                name: NAME.to_string(),
                vendor: "Crucial".to_string(),
                kind: DeviceKind::Dram,
                location,
                driver: self.name().to_string(),
                zones: vec![ZoneInfo::fixed("DRAM", LED_COUNT)],
            };

            devices.push(Box::new(CrucialDramDevice {
                info,
                bus: adapter.bus.clone(),
                address,
                in_static_mode: false,
            }));
        }

        devices
    }
}

impl Driver for CrucialDram {
    fn name(&self) -> &'static str {
        "crucial"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut devices = Vec::new();

        for adapter in &adapters {
            // OpenRGB IF_DRAM_SMBUS
            if adapter.info.is_dram_smbus() {
                devices.extend(self.detect_on(ctx, adapter));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != NAME {
            return None;
        }

        let (adapter, address) = controller.i2c_location()?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            format!("smbus:{adapter}:0x{address:02x}"),
            NAME,
            colors,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ModeFlags};
    use crate::openrgb;
    use std::collections::HashMap;

    /// A bus with simulated Crucial modules. Modules in `waiting` answer on
    /// 0x27 until they are assigned an address; modules in `present` are
    /// already on their address. Every write is recorded.
    #[derive(Default)]
    struct Sim {
        present: Vec<u8>,
        waiting: usize,
        pointer: HashMap<u8, u16>,
        staged: HashMap<u16, u8>,
        micron_at: u16,
        /// (address, register, bytes) for every register write, in order.
        writes: Vec<(u8, u16, Vec<u8>)>,
        block_fails: bool,
    }

    impl Sim {
        fn crucial(addresses: &[u8]) -> Sim {
            Sim {
                present: addresses.to_vec(),
                micron_at: REG_MICRON_CHECK_2,
                ..Sim::default()
            }
        }

        fn answers(&self, address: u8) -> bool {
            self.present.contains(&address) || (address == POWER_UP_ADDRESS && self.waiting > 0)
        }

        fn nak(&self) -> io::Error {
            io::Error::from_raw_os_error(6)
        }
    }

    impl Port for Sim {
        fn read_byte(&mut self, address: u8) -> io::Result<u8> {
            if self.answers(address) {
                Ok(0)
            } else {
                Err(self.nak())
            }
        }

        fn read_byte_data(&mut self, address: u8, command: u8) -> io::Result<u8> {
            if !self.answers(address) {
                return Err(self.nak());
            }

            if (0xA0..0xB0).contains(&command) {
                return Ok(command - 0xA0);
            }

            assert_eq!(command, 0x81);
            let register = self.pointer[&address];

            if register >= self.micron_at && register < self.micron_at + 6 {
                return Ok(b"Micron"[usize::from(register - self.micron_at)]);
            }

            if (REG_DEVICE_VERSION..REG_DEVICE_VERSION + 4).contains(&register) {
                return Ok(b"0415"[usize::from(register - REG_DEVICE_VERSION)]);
            }

            Ok(0)
        }

        fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()> {
            assert_eq!(command, 0x01);
            let register = self.pointer[&address];
            self.writes.push((address, register, vec![value]));

            if address == POWER_UP_ADDRESS {
                self.staged.insert(register, value);

                if register == REG_EFFECT_COMMIT && value == COMMIT_REMAP {
                    let new_address = self.staged[&REG_EFFECT_ARG_5] >> 1;
                    self.waiting -= 1;
                    self.present.push(new_address);
                }
            }

            Ok(())
        }

        fn write_word_data(&mut self, address: u8, command: u8, value: u16) -> io::Result<()> {
            assert_eq!(command, 0x00);
            self.pointer.insert(address, value.swap_bytes());
            Ok(())
        }

        fn write_block_data(&mut self, address: u8, command: u8, bytes: &[u8]) -> io::Result<()> {
            assert_eq!(command, 0x03);

            if self.block_fails {
                return Err(self.nak());
            }

            self.writes
                .push((address, self.pointer[&address], bytes.to_vec()));
            Ok(())
        }
    }

    fn color_planes(count: u8) -> [Rgb; LED_COUNT] {
        let mut colors = [Rgb::BLACK; LED_COUNT];

        for (led, color) in colors.iter_mut().enumerate() {
            let led = led as u8 * count;
            *color = Rgb::new(led, led + 1, led + 2);
        }

        colors
    }

    #[test]
    fn recognises_micron_signature_at_either_location() {
        for location in [REG_MICRON_CHECK_1, REG_MICRON_CHECK_2] {
            let mut sim = Sim::crucial(&[0x39]);
            sim.micron_at = location;
            assert!(is_crucial(&mut sim, 0x39));
            assert!(!is_crucial(&mut sim, 0x3A));
        }

        let mut other = Sim::crucial(&[0x39]);
        other.micron_at = 0x2000;
        assert!(!is_crucial(&mut other, 0x39));
    }

    #[test]
    fn reads_the_firmware_version() {
        let mut sim = Sim::crucial(&[0x20]);
        assert_eq!(read_version(&mut sim, 0x20), "0415");
    }

    #[test]
    fn c_strings_stop_at_nul() {
        assert_eq!(c_string(b"Micron\0xyz"), Some(&b"Micron"[..]));
        assert_eq!(c_string(b"Micron"), None);
        assert_eq!(c_string(b""), None);
    }

    #[test]
    fn remaps_modules_in_slot_order() {
        let mut sim = Sim::crucial(&[0x39]);
        sim.waiting = 3;

        // 0x39 is taken, so slots 0, 1 and 2 get 0x3A, 0x3B and 0x3C
        let result = remap(&mut sim, false).unwrap();
        assert_eq!(result, Remap::Done(vec![(0, 0x3A), (1, 0x3B), (2, 0x3C)]));
        assert_eq!(sim.waiting, 0);

        let slot_writes: Vec<(u16, u8)> = sim
            .writes
            .iter()
            .map(|(address, register, bytes)| {
                assert_eq!(*address, POWER_UP_ADDRESS);
                (*register, bytes[0])
            })
            .collect();

        assert_eq!(
            &slot_writes[..3],
            [
                (REG_EFFECT_ARG_4, 0),
                (REG_EFFECT_ARG_5, 0x3A << 1),
                (REG_EFFECT_COMMIT, 0xF0)
            ]
        );
        assert_eq!(slot_writes.len(), 9);
        assert_eq!(slot_writes[7], (REG_EFFECT_ARG_5, 0x3C << 1));

        // Every module is found at its new address
        for address in [0x39, 0x3A, 0x3B, 0x3C] {
            assert!(is_crucial(&mut sim, address));
        }
    }

    #[test]
    fn remapping_uses_the_second_address_group_when_the_first_is_full() {
        let mut sim = Sim::crucial(&[0x39, 0x3A, 0x3B, 0x3C]);
        sim.waiting = 2;

        let result = remap(&mut sim, false).unwrap();
        assert_eq!(result, Remap::Done(vec![(0, 0x20), (1, 0x21)]));
    }

    #[test]
    fn never_writes_to_foreign_devices_or_in_a_dry_run() {
        // Something answers on 0x27 but is not a Crucial module
        let mut foreign = Sim {
            waiting: 1,
            micron_at: 0x2000,
            ..Sim::default()
        };
        assert_eq!(remap(&mut foreign, false).unwrap(), Remap::Foreign);
        assert!(foreign.writes.is_empty());

        let mut dry = Sim::crucial(&[]);
        dry.waiting = 2;
        assert_eq!(remap(&mut dry, true).unwrap(), Remap::Skipped);
        assert!(dry.writes.is_empty());
        assert_eq!(dry.waiting, 2);

        let mut idle = Sim::crucial(&[0x39]);
        assert_eq!(remap(&mut idle, false).unwrap(), Remap::NotNeeded);
        assert!(idle.writes.is_empty());
    }

    #[test]
    fn static_mode_sequence() {
        let mut sim = Sim::crucial(&[0x39]);
        send_static_mode(&mut sim, 0x39).unwrap();

        let writes: Vec<(u16, u8)> = sim.writes.iter().map(|w| (w.1, w.2[0])).collect();
        assert_eq!(
            writes,
            [
                (0x820F, 0xCF),
                (0x82EE, 0x00),
                (0x82EF, 0x10),
                (0x82F0, 0x84)
            ]
        );
    }

    #[test]
    fn effect_color_sequence() {
        let mut sim = Sim::crucial(&[0x39]);
        send_effect_color(&mut sim, 0x39, 5, Rgb::new(1, 2, 3)).unwrap();

        let writes: Vec<(u16, u8)> = sim.writes.iter().map(|w| (w.1, w.2[0])).collect();
        assert_eq!(
            writes,
            [
                (0x82E9, 0x20),
                (0x82EA, 0),
                (0x82EB, 0),
                (0x82EC, 0),
                (0x82ED, 1),
                (0x82EE, 2),
                (0x82EF, 3),
                (0x82F0, 0x01)
            ]
        );
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 13);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0xFFFF);
        assert_eq!(modes[10].name, "Water Wave (Color Blending)");
        assert_eq!(modes[12].name, "Static");
        assert_eq!(modes[12].value, 0xCF);

        for mode in &modes {
            assert_eq!(mode.flags, ModeFlags::PER_LED_COLOR);
            assert_eq!(mode.defaults.color_mode, ColorMode::PerLed);
        }
    }

    #[test]
    fn effect_mode_loads_colours_then_selects_the_effect() {
        let colors = color_planes(3);
        let mut sim = Sim::crucial(&[0x39]);
        send_mode(&mut sim, 0x39, 0x6F, true, &colors).unwrap();

        let writes: Vec<(u16, u8)> = sim.writes.iter().map(|w| (w.1, w.2[0])).collect();

        // Eight effect colours of eight register writes each, then the mode
        assert_eq!(writes.len(), 8 * 8 + 4);
        assert_eq!(&writes[..8], &send_effect_writes(0, colors[0])[..]);
        assert_eq!(&writes[56..64], &send_effect_writes(7, colors[7])[..]);
        assert_eq!(
            &writes[64..],
            [
                (0x820F, 0x6F),
                (0x82EE, 0x00),
                (0x82EF, 0x10),
                (0x82F0, 0x84)
            ]
        );

        // Without per-LED colours only the effect is selected
        let mut sim = Sim::crucial(&[0x39]);
        send_mode(&mut sim, 0x39, 0x1F, false, &colors).unwrap();
        assert_eq!(sim.writes.len(), 4);
        assert_eq!((sim.writes[0].1, sim.writes[0].2[0]), (0x820F, 0x1F));
    }

    /// A device on a bus that is never used: the register traffic goes
    /// through a [`Sim`] instead.
    fn test_device() -> CrucialDramDevice {
        CrucialDramDevice {
            info: DeviceInfo {
                id: "test".into(),
                name: NAME.into(),
                vendor: "Crucial".into(),
                kind: DeviceKind::Dram,
                location: String::new(),
                driver: "crucial".into(),
                zones: vec![ZoneInfo::fixed("DRAM", LED_COUNT)],
            },
            bus: std::sync::Arc::new(std::sync::Mutex::new(
                Bus::open(std::path::Path::new("/dev/null"), false)
                    .expect("/dev/null opens for reading and writing"),
            )),
            address: 0x39,
            in_static_mode: false,
        }
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = [Rgb::new(1, 2, 3); LED_COUNT];

        let mut fresh = Sim::crucial(&[0x39]);
        test_device().write_colors(&mut fresh, &colors).unwrap();

        // The first colours select the static effect and load its colours
        assert_eq!(fresh.writes.len(), 4 + 8 * 8 + 3);

        for (index, &(name, value)) in MODES.iter().enumerate().skip(1) {
            let mut device = test_device();
            let mode = u8::try_from(value).unwrap();
            device
                .write_mode(&mut Sim::crucial(&[0x39]), mode, true, &colors)
                .unwrap();

            let mut after = Sim::crucial(&[0x39]);
            device.write_colors(&mut after, &colors).unwrap();

            if mode == MODE_STATIC {
                // The static effect is the colour path itself: only the
                // direct registers follow
                assert_eq!(
                    after.writes,
                    fresh.writes[fresh.writes.len() - 3..],
                    "{index}"
                );
            } else {
                assert_eq!(after.writes, fresh.writes, "{name}");
            }
        }
    }

    /// The register writes of one effect colour.
    fn send_effect_writes(led: usize, color: Rgb) -> [(u16, u8); 8] {
        [
            (0x82E9, 1 << led),
            (0x82EA, 0),
            (0x82EB, 0),
            (0x82EC, 0),
            (0x82ED, color.r),
            (0x82EE, color.g),
            (0x82EF, color.b),
            (0x82F0, 0x01),
        ]
    }

    #[test]
    fn direct_colors_are_three_planes() {
        let colors = color_planes(3);
        let mut sim = Sim::crucial(&[0x39]);
        send_direct_colors(&mut sim, 0x39, &colors).unwrap();

        assert_eq!(sim.writes.len(), 3);
        assert_eq!(sim.writes[0].1, 0x8300);
        assert_eq!(sim.writes[1].1, 0x8340);
        assert_eq!(sim.writes[2].1, 0x8380);
        assert_eq!(sim.writes[0].2, [0, 3, 6, 9, 12, 15, 18, 21]);
        assert_eq!(sim.writes[1].2, [1, 4, 7, 10, 13, 16, 19, 22]);
        assert_eq!(sim.writes[2].2, [2, 5, 8, 11, 14, 17, 20, 23]);
    }

    #[test]
    fn direct_colors_fall_back_to_single_bytes() {
        let colors = [Rgb::new(9, 8, 7); LED_COUNT];
        let mut sim = Sim::crucial(&[0x39]);
        sim.block_fails = true;
        send_direct_colors(&mut sim, 0x39, &colors).unwrap();

        // 24 single-byte writes into the data register
        assert_eq!(sim.writes.len(), 24);
        assert!(sim.writes.iter().all(|write| write.2.len() == 1));
    }

    #[test]
    fn pads_colours_with_the_last_one() {
        let padded_colors = padded(&[Rgb::new(1, 0, 0), Rgb::new(0, 2, 0)]);
        assert_eq!(padded_colors[0], Rgb::new(1, 0, 0));
        assert_eq!(padded_colors[1], Rgb::new(0, 2, 0));
        assert_eq!(padded_colors[7], Rgb::new(0, 2, 0));
        assert_eq!(padded(&[]), [Rgb::BLACK; LED_COUNT]);
    }

    #[test]
    fn imports_crucial_modules() {
        let profile = r#"{"controllers": [
            {"name": "Crucial DRAM", "active_mode": 0, "modes": [{"name": "Direct"}],
             "location": "I2C: SMBus PIIX4 adapter port 0 at 0b00 (/dev/i2c-0), address 0x39",
             "colors": [255, 65280]},
            {"name": "Crucial DRAM", "active_mode": 1, "modes": [{"name": "Direct"}, {"name": "Off"}],
             "location": "I2C: SMBus PIIX4 adapter port 0 at 0b00 (/dev/i2c-0), address 0x3a",
             "colors": [255]},
            {"name": "ENE DRAM", "location": "I2C: x (/dev/i2c-0), address 0x71", "colors": [1]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 2);
        assert_eq!(
            devices[0].id,
            "smbus:SMBus PIIX4 adapter port 0 at 0b00:0x39"
        );
        assert_eq!(
            devices[0].colors,
            vec![Rgb::new(255, 0, 0), Rgb::new(0, 255, 0)]
        );
        assert_eq!(devices[1].colors, vec![Rgb::BLACK]);
        assert_eq!(result.skipped.len(), 1);
    }
}
