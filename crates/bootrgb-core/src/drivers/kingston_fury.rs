//! Kingston Fury Beast / Renegade RGB DDR4 and DDR5 modules (SPD-matched)
//! over SMBus; port of OpenRGB's `KingstonFuryDRAMController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! The RGB controller of module slot n answers at 0x58 + n (DDR4) or
//! 0x60 + n (DDR5), n being the SPD slot (SPD address - 0x50). All modules
//! of a bus found this way form one device with ten (DDR4) or twelve (DDR5)
//! LEDs per module.
//!
//! Detection, as OpenRGB's `DetectKingstonFury*Controllers`:
//! - the adapter is a DRAM SMBus (`IF_DRAM_SMBUS`);
//! - DDR4 modules with JEDEC id Kingston or Kingston 2, or DDR5 modules
//!   with Kingston, Kingston 2 or Kingston 3 (the memory type of the last
//!   occupied slot decides, like in OpenRGB);
//! - for every module with such an id: write the "begin transfer" byte
//!   (0x53) to register 0x08 of its RGB address; a NACK means no controller
//!   (retried up to three times). DDR5 modules whose SPD manufacturer area
//!   carries a known variant/model pair (SPD bytes 0x243/0x244) are
//!   accepted from there; all other modules must answer "FURY" in
//!   registers 1-4 and a known model code in register 6 (DDR4: 0x21, 0x23;
//!   DDR5: 0x10, 0x11, 0x12, 0x15). The transfer is closed again with 0x44.
//!
//! These begin/end writes are part of OpenRGB's detection and are kept as
//! they are. In a dry run no write is done at all: a module is reported
//! only when its SPD identifies it (DDR5 variants above) and its address
//! acknowledges a plain SMBus read; DDR4 modules cannot be told apart
//! without the signature read and are skipped, which is logged. DDR5 is
//! identified through the SPD data of the kernel's `spd5118` driver only;
//! the SPD hub is never accessed raw.
//!
//! Direct-mode update, as OpenRGB's `DeviceUpdateMode` + `DeviceUpdateLEDs`
//! for mode "Direct" (register 0x09 = 0x10), all on every module:
//! 1. read register 0x09 of the first module; unless it is 0x10: begin
//!    (0x08=0x53), index 0x0B=0, apply (0x08=0x44), with 10 ms pauses;
//! 2. begin (0x08=0x53); 0x09=0x10;
//! 3. per LED of a module the registers 0x50+3n (red), 0x52+3n (blue) and
//!    0x51+3n (green), in this order, one SMBus write per module;
//! 4. brightness 0x20=100, module count 0x27=min(modules, 4);
//! 5. apply (0x08=0x44).
//!
//! Like OpenRGB, a register is not rewritten when the value last written
//! through this device is the same. Each write is retried up to five times.
//! Nothing is saved in the modules.
//!
//! Differences from OpenRGB: brightness is 100 (OpenRGB's default for the
//! Direct mode is 80), so a colour appears as specified, and failed writes
//! make `set_colors` return an error instead of being logged only.

use std::collections::HashMap;
use std::io;
use std::thread::sleep;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, Bus, SharedBus};
use crate::spd::{self, SpdSlot};

const BASE_ADDRESS_DDR4: u8 = 0x58;
const BASE_ADDRESS_DDR5: u8 = 0x60;
const LEDS_PER_DIMM_DDR4: usize = 10;
const LEDS_PER_DIMM_DDR5: usize = 12;

const DELAY: Duration = Duration::from_millis(10);
const WRITE_ATTEMPTS: u32 = 5;

const REG_MODEL: u8 = 0x06;
const REG_APPLY: u8 = 0x08;
const REG_MODE: u8 = 0x09;
const REG_INDEX: u8 = 0x0B;
const REG_BRIGHTNESS: u8 = 0x20;
const REG_NUM_SLOTS: u8 = 0x27;
const REG_BASE_RED: u8 = 0x50;
const REG_BASE_GREEN: u8 = 0x51;
const REG_BASE_BLUE: u8 = 0x52;

const BEGIN_TRANSFER: u8 = 0x53;
const END_TRANSFER: u8 = 0x44;

const MODE_DIRECT: u8 = 0x10;

/// Brightness register value in direct mode (0-100).
const BRIGHTNESS: u8 = 100;

const SIGNATURE: &[u8; 4] = b"FURY";

/// The most modules whose effects OpenRGB runs in sync.
const MAX_SYNC_SLOTS: usize = 4;

const NAME_DDR4: &str = "Kingston Fury DDR4 DRAM";
const NAME_DDR5: &str = "Kingston Fury DDR5 DRAM";

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(KingstonFury)]
}

/// The two module generations OpenRGB registers detectors for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Family {
    Ddr4,
    Ddr5,
}

impl Family {
    fn base_address(self) -> u8 {
        match self {
            Family::Ddr4 => BASE_ADDRESS_DDR4,
            Family::Ddr5 => BASE_ADDRESS_DDR5,
        }
    }

    fn leds_per_dimm(self) -> usize {
        match self {
            Family::Ddr4 => LEDS_PER_DIMM_DDR4,
            Family::Ddr5 => LEDS_PER_DIMM_DDR5,
        }
    }

    fn name(self) -> &'static str {
        match self {
            Family::Ddr4 => NAME_DDR4,
            Family::Ddr5 => NAME_DDR5,
        }
    }

    fn memory_type(self) -> u8 {
        match self {
            Family::Ddr4 => spd::SPD_DDR4_SDRAM,
            Family::Ddr5 => spd::SPD_DDR5_SDRAM,
        }
    }

    /// OpenRGB `TestDDR4Models` / `TestDDR5Models`.
    fn model_known(self, code: u8) -> bool {
        match self {
            Family::Ddr4 => matches!(code, 0x21 | 0x23),
            Family::Ddr5 => matches!(code, 0x10 | 0x11 | 0x12 | 0x15),
        }
    }
}

/// OpenRGB's `REGISTER_I2C_DRAM_DETECTOR` lines, in registration order.
const DETECTORS: [(Family, u16); 5] = [
    (Family::Ddr4, spd::JEDEC_KINGSTON),
    (Family::Ddr4, spd::JEDEC_KINGSTON_2),
    (Family::Ddr5, spd::JEDEC_KINGSTON),
    (Family::Ddr5, spd::JEDEC_KINGSTON_2),
    (Family::Ddr5, spd::JEDEC_KINGSTON_3),
];

/// OpenRGB `TestDDR5SPD`: the variant and model bytes of the SPD
/// manufacturer area (SPD 0x243, 0x244) of the supported RGB families.
fn ddr5_spd_identified(variant: u8, model: u8) -> bool {
    match variant {
        0x00 => matches!(model, 0x11 | 0x13 | 0x15),
        0x01 => matches!(model, 0x10 | 0x13 | 0x15),
        0x02 | 0x03 => matches!(model, 0x12 | 0x13 | 0x15),
        _ => false,
    }
}

/// OpenRGB's `SPDWrapper` bus conditions for a registered detector.
fn bus_matches(slots: &[SpdSlot], jedec_id: u16, memory_type: u8) -> bool {
    slots
        .last()
        .is_some_and(|slot| slot.memory_type == memory_type)
        && slots.iter().any(|slot| slot.jedec_id == jedec_id)
}

/// Register access and delays, so the protocol can be tested without
/// hardware.
trait Transport {
    /// SMBus "read word data".
    fn read_word(&mut self, address: u8, register: u8) -> io::Result<u16>;
    /// SMBus "write byte data".
    fn write(&mut self, address: u8, register: u8, value: u8) -> io::Result<()>;
    /// True when `address` acknowledges an SMBus "receive byte".
    fn present(&mut self, address: u8) -> bool;
    fn pause(&mut self, duration: Duration);
}

impl Transport for Bus {
    fn read_word(&mut self, address: u8, register: u8) -> io::Result<u16> {
        self.read_word_data(address, register)
    }

    fn write(&mut self, address: u8, register: u8, value: u8) -> io::Result<()> {
        self.write_byte_data(address, register, value)
    }

    fn present(&mut self, address: u8) -> bool {
        self.read_byte(address).is_ok()
    }

    fn pause(&mut self, duration: Duration) {
        sleep(duration);
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Probe {
    Pass,
    Fail,
    Error,
}

/// One `TestForFurySignature` run against the module at `address`.
fn probe_once<T: Transport + ?Sized>(
    transport: &mut T,
    address: u8,
    family: Family,
    spd_identified: bool,
) -> Probe {
    if transport.write(address, REG_APPLY, BEGIN_TRANSFER).is_err() {
        return Probe::Error;
    }

    transport.pause(DELAY);

    let mut result = Probe::Pass;

    if !spd_identified {
        for (register, &expected) in (1u8..).zip(SIGNATURE) {
            let mut word = None;

            for _ in 0..3 {
                word = transport.read_word(address, register).ok();
                transport.pause(DELAY);

                if matches!(word, Some(value) if value != 0xFFFF) {
                    break;
                }
            }

            match word {
                None | Some(0xFFFF) => {
                    result = Probe::Error;
                    break;
                }
                Some(value) if (value >> 8) as u8 != expected => {
                    result = Probe::Fail;
                    break;
                }
                Some(_) => {}
            }
        }
    }

    if !spd_identified && result == Probe::Pass {
        let word = transport.read_word(address, REG_MODEL);
        transport.pause(DELAY);

        result = match word {
            Err(_) | Ok(0xFFFF) => Probe::Error,
            Ok(value) if !family.model_known((value >> 8) as u8) => Probe::Fail,
            Ok(_) => Probe::Pass,
        };
    }

    if transport.write(address, REG_APPLY, END_TRANSFER).is_err() {
        return Probe::Error;
    }

    transport.pause(DELAY);
    result
}

/// The SPD slot indices (address - 0x50) of `slots` that carry a Fury
/// controller; messages for the detection log go to `notes`.
fn find_fury_slots<T: Transport + ?Sized>(
    transport: &mut T,
    family: Family,
    slots: &[&SpdSlot],
    dry_run: bool,
    notes: &mut Vec<String>,
) -> Vec<u8> {
    let mut found = Vec::new();

    for slot in slots {
        let index = slot
            .address
            .wrapping_sub(spd::SPD_ADDRESSES.start().to_owned());
        let address = family.base_address() + index;

        let spd_identified = family == Family::Ddr5
            && ddr5_spd_identified(slot.manufacturer_byte(0x18), slot.manufacturer_byte(0x19));

        if dry_run {
            if spd_identified && transport.present(address) {
                found.push(index);
            } else if !spd_identified {
                notes.push(format!(
                    "module in slot {index} cannot be identified without writing; skipped in a dry run"
                ));
            }

            continue;
        }

        let mut result = Probe::Error;
        let mut retries = 0;

        while retries < 3 && result == Probe::Error {
            result = probe_once(transport, address, family, spd_identified);

            if result == Probe::Error {
                retries += 1;
                transport.pause(DELAY);
            }
        }

        if result == Probe::Pass {
            found.push(index);
        }
    }

    found
}

/// The modules of one device, with OpenRGB's register cache.
struct Controller {
    family: Family,
    /// SPD slot indices; the module address is the base plus the index.
    slots: Vec<u8>,
    cache: Vec<HashMap<u8, u8>>,
}

impl Controller {
    fn new(family: Family, slots: Vec<u8>) -> Controller {
        let cache = vec![HashMap::new(); slots.len()];

        Controller {
            family,
            slots,
            cache,
        }
    }

    fn address(&self, slot: usize) -> u8 {
        self.family.base_address() + self.slots[slot]
    }

    fn led_count(&self) -> usize {
        self.family.leds_per_dimm() * self.slots.len()
    }

    /// `SmbusRead`: the value is the high byte of the word.
    fn smbus_read<T: Transport + ?Sized>(
        &self,
        transport: &mut T,
        slot: usize,
        register: u8,
    ) -> Option<u8> {
        for retries in 1..=WRITE_ATTEMPTS {
            if let Ok(word) = transport.read_word(self.address(slot), register) {
                return Some((word >> 8) as u8);
            }

            transport.pause(DELAY * (3 * retries));
        }

        None
    }

    /// `SmbusWrite`.
    fn smbus_write<T: Transport + ?Sized>(
        &self,
        transport: &mut T,
        slot: usize,
        register: u8,
        value: u8,
    ) -> io::Result<()> {
        let mut result = Ok(());

        for retries in 1..=WRITE_ATTEMPTS {
            result = transport.write(self.address(slot), register, value);

            if result.is_ok() {
                break;
            }

            transport.pause(DELAY * (3 * retries));
        }

        result
    }

    /// `GetMode`: register 0x09 of the first module, cached.
    fn mode<T: Transport + ?Sized>(&mut self, transport: &mut T) -> u8 {
        if let Some(&mode) = self.cache[0].get(&REG_MODE) {
            return mode;
        }

        match self.smbus_read(transport, 0, REG_MODE) {
            Some(mode) => {
                self.cache[0].insert(REG_MODE, mode);
                mode
            }
            None => 0,
        }
    }

    /// `SetRegister` with a value per module. Returns the number of
    /// modules that could not be written.
    fn set_register<T: Transport + ?Sized>(
        &mut self,
        transport: &mut T,
        register: u8,
        values: &[u8],
    ) -> usize {
        let mut failed = 0;
        let mut written = false;

        for (slot, &value) in values.iter().enumerate().take(self.slots.len()) {
            if self.cache[slot].get(&register) == Some(&value) {
                continue;
            }

            if self.smbus_write(transport, slot, register, value).is_ok() {
                self.cache[slot].insert(register, value);
                written = true;
            } else {
                failed += 1;
            }
        }

        if written {
            transport.pause(DELAY);
        }

        failed
    }

    /// `SetRegister` with the same value on every module.
    fn set_register_all<T: Transport + ?Sized>(
        &mut self,
        transport: &mut T,
        register: u8,
        value: u8,
    ) -> usize {
        let values = vec![value; self.slots.len()];
        self.set_register(transport, register, &values)
    }

    /// `SendBegin` (`begin` true) or `SendApply`: a transfer marker on
    /// every module, uncached.
    fn send_transfer<T: Transport + ?Sized>(&self, transport: &mut T, begin: bool) -> usize {
        let value = if begin { BEGIN_TRANSFER } else { END_TRANSFER };
        let mut failed = 0;

        for slot in 0..self.slots.len() {
            if self.smbus_write(transport, slot, REG_APPLY, value).is_err() {
                failed += 1;
            }
        }

        transport.pause(DELAY);
        failed
    }

    /// `SendPreamble(false)`: begin, index 0 on every module, apply.
    fn send_preamble<T: Transport + ?Sized>(&self, transport: &mut T) -> usize {
        let mut failed = self.send_transfer(transport, true);

        for slot in 0..self.slots.len() {
            if self.smbus_write(transport, slot, REG_INDEX, 0).is_err() {
                failed += 1;
            }
        }

        transport.pause(DELAY);
        failed + self.send_transfer(transport, false)
    }

    /// `SetLEDColors`: red, blue, green register of every LED, a value per
    /// module.
    fn set_led_colors<T: Transport + ?Sized>(
        &mut self,
        transport: &mut T,
        colors: &[Rgb],
    ) -> usize {
        let per_dimm = self.family.leds_per_dimm();
        let mut failed = 0;

        for led in 0..per_dimm {
            let offset = u8::try_from(3 * led).unwrap_or(0);
            let color_of = |slot: usize| colors[slot * per_dimm + led];

            let reds: Vec<u8> = (0..self.slots.len()).map(|s| color_of(s).r).collect();
            let greens: Vec<u8> = (0..self.slots.len()).map(|s| color_of(s).g).collect();
            let blues: Vec<u8> = (0..self.slots.len()).map(|s| color_of(s).b).collect();

            failed += self.set_register(transport, REG_BASE_RED + offset, &reds);
            failed += self.set_register(transport, REG_BASE_BLUE + offset, &blues);
            failed += self.set_register(transport, REG_BASE_GREEN + offset, &greens);
        }

        failed
    }

    /// The whole direct-mode update (see the module documentation).
    fn show<T: Transport + ?Sized>(&mut self, transport: &mut T, colors: &[Rgb]) -> usize {
        let mut failed = 0;

        if self.mode(transport) != MODE_DIRECT {
            failed += self.send_preamble(transport);
        }

        failed += self.send_transfer(transport, true);
        failed += self.set_register_all(transport, REG_MODE, MODE_DIRECT);
        failed += self.set_led_colors(transport, colors);
        failed += self.set_register_all(transport, REG_BRIGHTNESS, BRIGHTNESS);

        let slot_count = u8::try_from(self.slots.len().min(MAX_SYNC_SLOTS)).unwrap_or(0);
        failed += self.set_register_all(transport, REG_NUM_SLOTS, slot_count);

        failed + self.send_transfer(transport, false)
    }
}

struct KingstonFury;

struct KingstonFuryDevice {
    info: DeviceInfo,
    bus: SharedBus,
    controller: Controller,
}

impl Device for KingstonFuryDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let led_count = self.controller.led_count();

        if colors.len() != led_count {
            return Err(Error::protocol(format!(
                "expected {led_count} colours, got {}",
                colors.len()
            )));
        }

        let mut bus = smbus::lock(&self.bus);
        let failed = self.controller.show(&mut *bus, colors);

        if failed == 0 {
            Ok(())
        } else {
            // Forget what was written, the module state is unknown now
            for cache in &mut self.controller.cache {
                cache.clear();
            }

            Err(Error::protocol(format!(
                "{failed} register writes to the {} were not acknowledged",
                self.info.name
            )))
        }
    }
}

/// The adapter name and the address of the first module from an OpenRGB
/// location `I2C: <adapter> (/dev/i2c-N), addresses [0x58,0x59]`.
fn parse_location(location: &str) -> Option<(String, u8)> {
    const MARKER: &str = "addresses [0x";

    let rest = location.strip_prefix("I2C: ")?;
    let end = rest.find(" (/dev/")?;
    let adapter = rest[..end].split_whitespace().collect::<Vec<_>>().join(" ");
    let start = rest.find(MARKER)? + MARKER.len();
    let hex: String = rest[start..]
        .chars()
        .take_while(char::is_ascii_hexdigit)
        .collect();

    Some((adapter, u8::from_str_radix(&hex, 16).ok()?))
}

impl Driver for KingstonFury {
    fn name(&self) -> &'static str {
        "kingston_fury"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters = ctx.adapters().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (index, adapter) in adapters.iter().enumerate() {
            // OpenRGB IF_DRAM_SMBUS
            if !adapter.info.is_dram_smbus() {
                continue;
            }

            let slots = ctx.spd(index).to_vec();

            for (family, jedec_id) in DETECTORS {
                if !bus_matches(&slots, jedec_id, family.memory_type()) {
                    continue;
                }

                let matching: Vec<&SpdSlot> = slots
                    .iter()
                    .filter(|slot| slot.jedec_id == jedec_id)
                    .collect();
                let mut notes = Vec::new();
                let found = {
                    let mut bus = smbus::lock(&adapter.bus);
                    find_fury_slots(&mut *bus, family, &matching, ctx.dry_run, &mut notes)
                };

                for note in notes {
                    ctx.log(format!("{}: {note}", adapter.info.name));
                }

                let mut claimed = Vec::new();

                for slot in found {
                    let address = family.base_address() + slot;

                    if ctx.claim(format!("i2c-{}:0x{address:02x}", adapter.info.number)) {
                        claimed.push(slot);
                    }
                }

                if claimed.is_empty() {
                    continue;
                }

                let controller = Controller::new(family, claimed);
                let first = controller.address(0);
                let addresses: Vec<String> = (0..controller.slots.len())
                    .map(|slot| format!("0x{:02x}", controller.address(slot)))
                    .collect();
                let zones = (1..=controller.slots.len())
                    .map(|slot| {
                        ZoneInfo::fixed(format!("Fury Slot {slot}"), family.leds_per_dimm())
                    })
                    .collect();

                let info = DeviceInfo {
                    id: id::smbus(&adapter.info, first),
                    name: family.name().to_string(),
                    vendor: "Kingston".to_string(),
                    kind: DeviceKind::Dram,
                    location: format!(
                        "{} ({}), addresses {}",
                        adapter.info.dev_path.display(),
                        adapter.info.name,
                        addresses.join(", ")
                    ),
                    driver: self.name().to_string(),
                    zones,
                };

                devices.push(Box::new(KingstonFuryDevice {
                    info,
                    bus: adapter.bus.clone(),
                    controller,
                }));
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != NAME_DDR4 && controller.name != NAME_DDR5 {
            return None;
        }

        let (adapter, address) = parse_location(&controller.location)?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            format!("smbus:{adapter}:0x{address:02x}"),
            controller.name.clone(),
            colors,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::openrgb;
    use std::collections::HashSet;

    /// A fake bus: registers per address, a log of writes, optional
    /// absent addresses and one-shot failures.
    #[derive(Default)]
    struct Mock {
        registers: HashMap<(u8, u8), u16>,
        absent: HashSet<u8>,
        writes: Vec<(u8, u8, u8)>,
        reads: Vec<(u8, u8)>,
        fail_next_writes: usize,
        pauses: usize,
    }

    impl Transport for Mock {
        fn read_word(&mut self, address: u8, register: u8) -> io::Result<u16> {
            self.reads.push((address, register));

            if self.absent.contains(&address) {
                return Err(io::Error::other("nack"));
            }

            Ok(self
                .registers
                .get(&(address, register))
                .copied()
                .unwrap_or(0xFFFF))
        }

        fn write(&mut self, address: u8, register: u8, value: u8) -> io::Result<()> {
            if self.absent.contains(&address) {
                return Err(io::Error::other("nack"));
            }

            if self.fail_next_writes > 0 {
                self.fail_next_writes -= 1;
                return Err(io::Error::other("transient"));
            }

            self.writes.push((address, register, value));
            Ok(())
        }

        fn present(&mut self, address: u8) -> bool {
            !self.absent.contains(&address)
        }

        fn pause(&mut self, _duration: Duration) {
            self.pauses += 1;
        }
    }

    fn slot(address: u8, variant: u8, model: u8) -> SpdSlot {
        let mut manufacturer_data = vec![0; 0x20];
        manufacturer_data[0x18] = variant;
        manufacturer_data[0x19] = model;

        SpdSlot {
            address,
            memory_type: spd::SPD_DDR5_SDRAM,
            jedec_id: spd::JEDEC_KINGSTON,
            part_number: "KF560C36BBEAK2-32".to_string(),
            manufacturer_data,
            source: spd::SpdSource::Spd5118,
        }
    }

    fn fury_registers(mock: &mut Mock, address: u8, model: u8) {
        for (register, letter) in (1u8..).zip(SIGNATURE) {
            mock.registers
                .insert((address, register), u16::from(*letter) << 8);
        }

        mock.registers
            .insert((address, REG_MODEL), u16::from(model) << 8);
    }

    #[test]
    fn spd_identification_table() {
        assert!(ddr5_spd_identified(0x00, 0x11));
        assert!(ddr5_spd_identified(0x01, 0x10));
        assert!(ddr5_spd_identified(0x01, 0x15));
        assert!(ddr5_spd_identified(0x02, 0x12));
        assert!(ddr5_spd_identified(0x03, 0x13));
        assert!(!ddr5_spd_identified(0x00, 0x10));
        assert!(!ddr5_spd_identified(0x01, 0x20));
        assert!(!ddr5_spd_identified(0x14, 0x15));
    }

    #[test]
    fn model_codes() {
        assert!(Family::Ddr4.model_known(0x21));
        assert!(Family::Ddr4.model_known(0x23));
        assert!(!Family::Ddr4.model_known(0x10));
        assert!(Family::Ddr5.model_known(0x10));
        assert!(Family::Ddr5.model_known(0x15));
        assert!(!Family::Ddr5.model_known(0x23));
    }

    #[test]
    fn probes_the_signature_and_model() {
        let mut mock = Mock::default();
        fury_registers(&mut mock, 0x58, 0x23);

        assert_eq!(
            probe_once(&mut mock, 0x58, Family::Ddr4, false),
            Probe::Pass
        );
        // begin ... end, nothing else
        assert_eq!(mock.writes.first(), Some(&(0x58, 0x08, 0x53)));
        assert_eq!(mock.writes.last(), Some(&(0x58, 0x08, 0x44)));
        assert_eq!(mock.writes.len(), 2);

        // unknown model code
        let mut mock = Mock::default();
        fury_registers(&mut mock, 0x58, 0x99);
        assert_eq!(
            probe_once(&mut mock, 0x58, Family::Ddr4, false),
            Probe::Fail
        );
        assert_eq!(mock.writes.last(), Some(&(0x58, 0x08, 0x44)));

        // wrong signature letter
        let mut mock = Mock::default();
        fury_registers(&mut mock, 0x58, 0x23);
        mock.registers.insert((0x58, 3), u16::from(b'X') << 8);
        assert_eq!(
            probe_once(&mut mock, 0x58, Family::Ddr4, false),
            Probe::Fail
        );

        // nothing at the address
        let mut mock = Mock::default();
        mock.absent.insert(0x58);
        assert_eq!(
            probe_once(&mut mock, 0x58, Family::Ddr4, false),
            Probe::Error
        );
        assert!(mock.writes.is_empty());
    }

    #[test]
    fn spd_identified_modules_skip_the_signature_reads() {
        let mut mock = Mock::default();

        assert_eq!(probe_once(&mut mock, 0x60, Family::Ddr5, true), Probe::Pass);
        assert!(mock.reads.is_empty());
        assert_eq!(mock.writes, vec![(0x60, 0x08, 0x53), (0x60, 0x08, 0x44)]);
    }

    #[test]
    fn finds_modules_and_retries_errors() {
        let slots = [slot(0x50, 0x01, 0x10), slot(0x51, 0x01, 0x10)];
        let refs: Vec<&SpdSlot> = slots.iter().collect();
        let mut mock = Mock::default();
        // the second module does not answer
        mock.absent.insert(0x61);
        let mut notes = Vec::new();

        let found = find_fury_slots(&mut mock, Family::Ddr5, &refs, false, &mut notes);

        assert_eq!(found, vec![0]);
        assert!(notes.is_empty());
    }

    #[test]
    fn dry_run_writes_nothing() {
        let slots = [slot(0x50, 0x01, 0x10), slot(0x52, 0x00, 0x00)];
        let refs: Vec<&SpdSlot> = slots.iter().collect();
        let mut mock = Mock::default();
        let mut notes = Vec::new();

        let found = find_fury_slots(&mut mock, Family::Ddr5, &refs, true, &mut notes);

        assert_eq!(found, vec![0]);
        assert_eq!(notes.len(), 1);
        assert!(mock.writes.is_empty());
        assert!(mock.reads.is_empty());

        // DDR4 cannot be identified from the SPD
        let mut mock = Mock::default();
        let mut notes = Vec::new();
        let ddr4 = [slot(0x50, 0, 0)];
        let refs: Vec<&SpdSlot> = ddr4.iter().collect();

        assert!(find_fury_slots(&mut mock, Family::Ddr4, &refs, true, &mut notes).is_empty());
        assert_eq!(notes.len(), 1);
    }

    #[test]
    fn matches_the_openrgb_bus_conditions() {
        let ddr5 = slot(0x50, 1, 0x10);
        let mut ddr4 = ddr5.clone();
        ddr4.memory_type = spd::SPD_DDR4_SDRAM;

        assert!(bus_matches(
            std::slice::from_ref(&ddr5),
            spd::JEDEC_KINGSTON,
            spd::SPD_DDR5_SDRAM
        ));
        assert!(!bus_matches(
            std::slice::from_ref(&ddr5),
            spd::JEDEC_KINGSTON_2,
            spd::SPD_DDR5_SDRAM
        ));
        assert!(!bus_matches(
            &[ddr4],
            spd::JEDEC_KINGSTON,
            spd::SPD_DDR5_SDRAM
        ));
        assert!(!bus_matches(&[], spd::JEDEC_KINGSTON, spd::SPD_DDR5_SDRAM));
    }

    fn colors(count: usize) -> Vec<Rgb> {
        (0..count)
            .map(|led| {
                Rgb::new(
                    led as u8,
                    100u8.wrapping_add(led as u8),
                    200u8.wrapping_add(led as u8),
                )
            })
            .collect()
    }

    #[test]
    fn direct_update_sequence() {
        // two DDR5 modules in slots 0 and 1: 0x60 and 0x61, 24 LEDs
        let mut controller = Controller::new(Family::Ddr5, vec![0, 1]);
        let mut mock = Mock::default();
        // the module reports another mode, so the preamble is sent
        mock.registers.insert((0x60, REG_MODE), 0x04 << 8);

        let failed = controller.show(&mut mock, &colors(24));
        assert_eq!(failed, 0);

        let writes = &mock.writes;

        // preamble: begin, index 0, apply
        assert_eq!(
            &writes[0..6],
            &[
                (0x60, 0x08, 0x53),
                (0x61, 0x08, 0x53),
                (0x60, 0x0B, 0),
                (0x61, 0x0B, 0),
                (0x60, 0x08, 0x44),
                (0x61, 0x08, 0x44),
            ]
        );

        // begin, direct mode
        assert_eq!(
            &writes[6..10],
            &[
                (0x60, 0x08, 0x53),
                (0x61, 0x08, 0x53),
                (0x60, 0x09, 0x10),
                (0x61, 0x09, 0x10),
            ]
        );

        // LED 0: red, blue, green of both modules (LEDs 0 and 12)
        assert_eq!(
            &writes[10..16],
            &[
                (0x60, 0x50, 0),
                (0x61, 0x50, 12),
                (0x60, 0x52, 200),
                (0x61, 0x52, 212),
                (0x60, 0x51, 100),
                (0x61, 0x51, 112),
            ]
        );

        // LED 11 is the last LED of a module: registers 0x71-0x73
        let last = writes
            .iter()
            .position(|&write| write == (0x60, 0x50 + 33, 11))
            .unwrap();
        assert_eq!(writes[last + 1], (0x61, 0x50 + 33, 23));

        // brightness, module count, apply
        let tail = &writes[writes.len() - 6..];
        assert_eq!(
            tail,
            &[
                (0x60, 0x20, 100),
                (0x61, 0x20, 100),
                (0x60, 0x27, 2),
                (0x61, 0x27, 2),
                (0x60, 0x08, 0x44),
                (0x61, 0x08, 0x44),
            ]
        );

        // preamble 6, begin and mode 4, 12 LEDs * 3 registers * 2 modules, tail 6
        assert_eq!(writes.len(), 6 + 4 + 72 + 6);
    }

    #[test]
    fn already_direct_and_cached_writes_are_skipped() {
        let mut controller = Controller::new(Family::Ddr4, vec![0]);
        let mut mock = Mock::default();
        mock.registers.insert((0x58, REG_MODE), 0x10 << 8);

        assert_eq!(controller.show(&mut mock, &colors(10)), 0);
        // No preamble. The mode read filled the cache with 0x10, so the
        // mode register is not written again: begin, then the first LED.
        assert_eq!(&mock.writes[0..2], &[(0x58, 0x08, 0x53), (0x58, 0x50, 0)]);

        // the same colours again only send the transfer markers
        mock.writes.clear();
        assert_eq!(controller.show(&mut mock, &colors(10)), 0);
        assert_eq!(mock.writes, vec![(0x58, 0x08, 0x53), (0x58, 0x08, 0x44)]);

        // one changed LED writes its three registers
        mock.writes.clear();
        let mut changed = colors(10);
        changed[2] = Rgb::new(1, 2, 3);
        assert_eq!(controller.show(&mut mock, &changed), 0);
        assert_eq!(
            mock.writes,
            vec![
                (0x58, 0x08, 0x53),
                (0x58, 0x50 + 6, 1),
                (0x58, 0x50 + 8, 3),
                (0x58, 0x50 + 7, 2),
                (0x58, 0x08, 0x44),
            ]
        );
    }

    #[test]
    fn retries_failed_writes_and_counts_dead_ones() {
        let mut controller = Controller::new(Family::Ddr4, vec![0]);
        let mut mock = Mock::default();
        mock.registers.insert((0x58, REG_MODE), 0x10 << 8);
        mock.fail_next_writes = 2;

        assert_eq!(controller.show(&mut mock, &colors(10)), 0);
        assert!(mock.pauses > 0);

        let mut controller = Controller::new(Family::Ddr4, vec![0]);
        let mut mock = Mock::default();
        mock.absent.insert(0x58);

        assert!(controller.show(&mut mock, &colors(10)) > 0);
    }

    #[test]
    fn more_than_four_modules_report_four_synchronised_slots() {
        let mut controller = Controller::new(Family::Ddr5, (0..6).collect());
        let mut mock = Mock::default();
        mock.registers.insert((0x60, REG_MODE), 0x10 << 8);

        assert_eq!(controller.show(&mut mock, &colors(72)), 0);
        assert!(mock.writes.contains(&(0x65, 0x27, 4)));
    }

    #[test]
    fn imports_openrgb_controllers() {
        let profile = r#"{"controllers": [
            {"name": "Kingston Fury DDR5 DRAM", "active_mode": 0, "modes": [{"name": "Direct"}],
             "location": "I2C: SMBus PIIX4 adapter port 0 at 0b00 (/dev/i2c-0), addresses [0x60,0x61]",
             "colors": [255, 65280]},
            {"name": "Kingston Fury DDR4 DRAM", "active_mode": 0, "modes": [{"name": "Direct"}],
             "location": "I2C: i801 (/dev/i2c-1), addresses [0x59]",
             "colors": [16711680]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 2);
        assert_eq!(
            devices[0].id,
            "smbus:SMBus PIIX4 adapter port 0 at 0b00:0x60"
        );
        assert_eq!(
            devices[0].colors,
            vec![Rgb::new(255, 0, 0), Rgb::new(0, 255, 0)]
        );
        assert_eq!(devices[1].id, "smbus:i801:0x59");
    }
}
