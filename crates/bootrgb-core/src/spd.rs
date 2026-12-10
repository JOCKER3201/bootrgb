// SPDX-License-Identifier: GPL-2.0-or-later
//
//! DIMM identification from the SPD EEPROMs at 0x50-0x57 (JEDEC
//! manufacturer, memory type, part number), following OpenRGB
//! `SPDAccessor/`.
//!
//! Order of access, safest first:
//! 1. The kernel's `ee1004` (DDR4) and `spd5118` (DDR5) drivers' sysfs
//!    `eeprom` files. No bus traffic from bootrgb at all.
//! 2. Only when no kernel I2C client exists for any of 0x50-0x57 on the bus
//!    and detection is not a dry run: OpenRGB's `DDR4DirectAccessor` (page
//!    select by writing to 0x36/0x37, reads from 0x50-0x57), and the page
//!    is set back to 0 afterwards.
//!
//! Raw DDR5 access (OpenRGB `DDR5DirectAccessor`, which writes the hub's
//! MR11 page register) is never done.

use std::fs;
use std::path::PathBuf;
use std::thread::sleep;
use std::time::Duration;

use crate::smbus::{self, AdapterInfo, SharedBus};

pub const SPD_ADDRESSES: std::ops::RangeInclusive<u8> = 0x50..=0x57;

/// SPD byte 2 values (OpenRGB `SPDMemoryType`).
pub const SPD_DDR4_SDRAM: u8 = 12;
pub const SPD_DDR4E_SDRAM: u8 = 14;
pub const SPD_LPDDR4_SDRAM: u8 = 16;
pub const SPD_LPDDR4X_SDRAM: u8 = 17;
pub const SPD_DDR5_SDRAM: u8 = 18;
pub const SPD_LPDDR5_SDRAM: u8 = 19;
pub const SPD_UNKNOWN: u8 = 20;

/// JEDEC manufacturer ids in OpenRGB's encoding (`JedecIdentifier`).
pub const JEDEC_KINGSTON: u16 = 0x0117;
pub const JEDEC_CORSAIR: u16 = 0x021D;
pub const JEDEC_ADATA: u16 = 0x044A;
pub const JEDEC_GSKILL: u16 = 0x044C;
pub const JEDEC_TEAMGROUP: u16 = 0x046E;
pub const JEDEC_KINGSTON_2: u16 = 0x300F;
pub const JEDEC_KINGSTON_3: u16 = 0x3011;
pub const JEDEC_MUSHKIN: u16 = 0x8313;
pub const JEDEC_GIGABYTE: u16 = 0x8971;
pub const JEDEC_THERMALTAKE: u16 = 0x8A41;
pub const JEDEC_PATRIOT: u16 = 0x8501;

const DDR4_JEDEC_ID: usize = 0x140;
const DDR4_PART_NUMBER: std::ops::RangeInclusive<usize> = 0x149..=0x15C;
const DDR4_MANUFACTURER_DATA: std::ops::RangeInclusive<usize> = 0x161..=0x17D;
const DDR5_JEDEC_ID: usize = 0x200;
const DDR5_PART_NUMBER: std::ops::RangeInclusive<usize> = 0x209..=0x226;
const DDR5_MANUFACTURER_DATA: std::ops::RangeInclusive<usize> = 0x22B..=0x27F;

const DDR4_EEPROM_LENGTH: usize = 512;
const DDR4_PAGE_SHIFT: usize = 8;
const DDR4_PAGE_SELECT_BASE: u8 = 0x36;
const SPD_IO_DELAY: Duration = Duration::from_millis(1);

/// Where the SPD data came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpdSource {
    /// `/sys/bus/i2c/drivers/ee1004/N-00XX/eeprom`
    Ee1004,
    /// `/sys/bus/i2c/drivers/spd5118/N-00XX/eeprom`
    Spd5118,
    /// Raw DDR4 page-select reads.
    Ddr4Direct,
}

/// An occupied DIMM slot.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SpdSlot {
    /// SPD address, 0x50-0x57 (slot = address - 0x50).
    pub address: u8,
    /// SPD byte 2 (`SPD_DDR4_SDRAM`, `SPD_DDR5_SDRAM`, ...).
    pub memory_type: u8,
    /// OpenRGB's encoding: `(bank << 8) + (id & 0x7f) - 1`.
    pub jedec_id: u16,
    pub part_number: String,
    /// The manufacturer-specific SPD bytes (OpenRGB `manufacturer_data`).
    pub manufacturer_data: Vec<u8>,
    pub source: SpdSource,
}

impl SpdSlot {
    pub fn is_ddr4(&self) -> bool {
        matches!(
            self.memory_type,
            SPD_DDR4_SDRAM | SPD_DDR4E_SDRAM | SPD_LPDDR4_SDRAM | SPD_LPDDR4X_SDRAM
        )
    }

    pub fn is_ddr5(&self) -> bool {
        matches!(self.memory_type, SPD_DDR5_SDRAM | SPD_LPDDR5_SDRAM)
    }

    /// OpenRGB `manufacturer_data(index)`: 0 outside the range.
    pub fn manufacturer_byte(&self, index: usize) -> u8 {
        self.manufacturer_data.get(index).copied().unwrap_or(0)
    }
}

/// OpenRGB `spd_memory_type_name`.
pub fn memory_type_name(memory_type: u8) -> &'static str {
    const NAMES: [&str; 21] = [
        "Reserved",
        "FPM",
        "EDO",
        "Nibble",
        "SDR",
        "Multiplex ROM",
        "DDR",
        "DDR",
        "DDR2",
        "FB",
        "FB Probe",
        "DDR3",
        "DDR4",
        "Reserved",
        "DDR4e",
        "LPDDR3",
        "LPDDR4",
        "LPDDR4X",
        "DDR5",
        "LPDDR5",
        "Unknown",
    ];
    NAMES[usize::from(memory_type.min(SPD_UNKNOWN))]
}

/// Vendor name for the JEDEC ids OpenRGB knows.
pub fn jedec_vendor_name(jedec_id: u16) -> Option<&'static str> {
    Some(match jedec_id {
        JEDEC_KINGSTON | JEDEC_KINGSTON_2 | JEDEC_KINGSTON_3 => "Kingston",
        JEDEC_CORSAIR => "Corsair",
        JEDEC_ADATA => "ADATA",
        JEDEC_GSKILL => "G.Skill",
        JEDEC_TEAMGROUP => "TeamGroup",
        JEDEC_MUSHKIN => "Mushkin",
        JEDEC_GIGABYTE => "Gigabyte",
        JEDEC_THERMALTAKE => "Thermaltake",
        JEDEC_PATRIOT => "Patriot",
        _ => return None,
    })
}

fn jedec_id(first: u8, second: u8) -> u16 {
    (u16::from(first) << 8)
        .wrapping_add(u16::from(second & 0x7F))
        .wrapping_sub(1)
}

fn trimmed_string(bytes: &[u8]) -> String {
    let end = bytes
        .iter()
        .rposition(|&byte| byte != 0 && byte != b' ')
        .map_or(0, |index| index + 1);
    String::from_utf8_lossy(&bytes[..end]).into_owned()
}

fn byte_range(dump: &[u8], range: std::ops::RangeInclusive<usize>) -> Vec<u8> {
    range
        .map(|index| dump.get(index).copied().unwrap_or(0xFF))
        .collect()
}

/// Decodes an EEPROM dump; DDR5 layout when byte 2 says DDR5.
pub fn parse_dump(address: u8, dump: &[u8], source: SpdSource) -> Option<SpdSlot> {
    let memory_type = (*dump.get(2)?).min(SPD_UNKNOWN);
    let ddr5 = matches!(memory_type, SPD_DDR5_SDRAM | SPD_LPDDR5_SDRAM);

    let (id_offset, part_number, manufacturer_data) = if ddr5 {
        (DDR5_JEDEC_ID, DDR5_PART_NUMBER, DDR5_MANUFACTURER_DATA)
    } else {
        (DDR4_JEDEC_ID, DDR4_PART_NUMBER, DDR4_MANUFACTURER_DATA)
    };

    Some(SpdSlot {
        address,
        memory_type,
        jedec_id: jedec_id(*dump.get(id_offset)?, *dump.get(id_offset + 1)?),
        part_number: trimmed_string(&byte_range(dump, part_number)),
        manufacturer_data: byte_range(dump, manufacturer_data),
        source,
    })
}

fn sysfs_eeprom(driver: &str, adapter: u32, address: u8) -> PathBuf {
    PathBuf::from(format!(
        "/sys/bus/i2c/drivers/{driver}/{adapter}-{address:04x}/eeprom"
    ))
}

fn kernel_client_exists(adapter: u32, address: u8) -> bool {
    PathBuf::from(format!("/sys/bus/i2c/devices/{adapter}-{address:04x}")).exists()
}

/// Raw DDR4 reads through page selection (OpenRGB `DDR4DirectAccessor`).
struct Ddr4Direct<'a> {
    bus: &'a mut smbus::Bus,
    page: Option<u8>,
}

impl Ddr4Direct<'_> {
    fn set_page(&mut self, page: u8) {
        if self.page != Some(page) {
            let _ = self
                .bus
                .write_byte_data(DDR4_PAGE_SELECT_BASE + page, 0x00, 0xFF);
            self.page = Some(page);
            sleep(SPD_IO_DELAY);
        }
    }

    fn at(&mut self, address: u8, offset: usize) -> u8 {
        if offset >= DDR4_EEPROM_LENGTH {
            return 0xFF;
        }

        self.set_page((offset >> DDR4_PAGE_SHIFT) as u8);
        let value = self
            .bus
            .spd_read_byte_data(address, (offset & 0xFF) as u8)
            .unwrap_or(0xFF);
        sleep(SPD_IO_DELAY);
        value
    }

    fn is_available(&mut self, address: u8) -> bool {
        // OpenRGB selects the low page unconditionally here, with a send byte
        let _ = self.bus.write_byte(DDR4_PAGE_SELECT_BASE, 0x00);
        self.page = Some(0);
        sleep(SPD_IO_DELAY);
        matches!(self.bus.spd_read_byte_data(address, 0x00), Ok(0x23))
    }

    fn read(&mut self, address: u8) -> Option<SpdSlot> {
        let wanted = [2, DDR4_JEDEC_ID, DDR4_JEDEC_ID + 1]
            .into_iter()
            .chain(DDR4_PART_NUMBER)
            .chain(DDR4_MANUFACTURER_DATA);
        let mut dump = vec![0xFF; DDR4_EEPROM_LENGTH];

        for offset in wanted {
            dump[offset] = self.at(address, offset);
        }

        let slot = parse_dump(address, &dump, SpdSource::Ddr4Direct)?;
        slot.is_ddr4().then_some(slot)
    }
}

/// Reads the occupied slots of one adapter. Returns nothing for adapters
/// that are not DIMM buses (OpenRGB `IF_DRAM_SMBUS`). `allow_raw` enables
/// the DDR4 direct fallback described in the module documentation.
/// True when `slots` is not empty and every slot holds DDR4 or older
/// memory, so the bus carries no DDR5 PMIC at 0x48-0x4F.
pub fn only_pre_ddr5(slots: &[SpdSlot]) -> bool {
    !slots.is_empty() && slots.iter().all(|slot| slot.memory_type < SPD_DDR5_SDRAM)
}

pub fn read_slots(adapter: &AdapterInfo, bus: &SharedBus, allow_raw: bool) -> Vec<SpdSlot> {
    if !adapter.is_dram_smbus() {
        return Vec::new();
    }

    let mut slots = Vec::new();

    for address in SPD_ADDRESSES {
        for (driver, source) in [
            ("spd5118", SpdSource::Spd5118),
            ("ee1004", SpdSource::Ee1004),
        ] {
            if let Ok(dump) = fs::read(sysfs_eeprom(driver, adapter.number, address)) {
                if let Some(slot) = parse_dump(address, &dump, source) {
                    slots.push(slot);
                }
                break;
            }
        }
    }

    let kernel_owned = SPD_ADDRESSES
        .into_iter()
        .any(|address| kernel_client_exists(adapter.number, address));

    if !slots.is_empty() || kernel_owned || !allow_raw {
        return slots;
    }

    let mut guard = smbus::lock(bus);
    let mut direct = Ddr4Direct {
        bus: &mut guard,
        page: None,
    };

    for address in SPD_ADDRESSES {
        if direct.is_available(address) {
            if let Some(slot) = direct.read(address) {
                slots.push(slot);
            }
        }
    }

    // Leave the EEPROMs on the low page, where firmware and drivers expect it
    direct.set_page(0);

    slots
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pmic_range_opens_only_for_known_pre_ddr5_memory() {
        let slot = |memory_type| SpdSlot {
            address: 0x50,
            memory_type,
            jedec_id: 0,
            part_number: String::new(),
            manufacturer_data: Vec::new(),
            source: SpdSource::Ee1004,
        };

        assert!(!only_pre_ddr5(&[]));
        assert!(only_pre_ddr5(&[
            slot(SPD_DDR4_SDRAM),
            slot(SPD_LPDDR4X_SDRAM)
        ]));
        assert!(!only_pre_ddr5(&[
            slot(SPD_DDR4_SDRAM),
            slot(SPD_DDR5_SDRAM)
        ]));
        assert!(!only_pre_ddr5(&[slot(SPD_LPDDR5_SDRAM)]));
        assert!(!only_pre_ddr5(&[slot(SPD_UNKNOWN)]));
    }

    #[test]
    fn decodes_ddr5_dump() {
        let mut dump = vec![0u8; 1024];
        dump[2] = SPD_DDR5_SDRAM;
        // G.Skill: bank 5 (4 continuation codes), id 0xCD with parity
        dump[0x200] = 0x04;
        dump[0x201] = 0xCD;
        dump[0x209..0x209 + 6].copy_from_slice(b"F5-600");
        dump[0x22B] = 0x42;

        let slot = parse_dump(0x51, &dump, SpdSource::Spd5118).unwrap();
        assert_eq!(slot.jedec_id, JEDEC_GSKILL);
        assert!(slot.is_ddr5());
        assert_eq!(slot.part_number, "F5-600");
        assert_eq!(slot.manufacturer_byte(0), 0x42);
        assert_eq!(slot.manufacturer_byte(1000), 0);
        assert_eq!(jedec_vendor_name(slot.jedec_id), Some("G.Skill"));
        assert_eq!(memory_type_name(slot.memory_type), "DDR5");
    }

    #[test]
    fn decodes_ddr4_dump() {
        let mut dump = vec![0x20u8; 512];
        dump[2] = SPD_DDR4_SDRAM;
        dump[0x140] = 0x01;
        dump[0x141] = 0x98;
        dump[0x149..0x149 + 4].copy_from_slice(b"KF43");

        let slot = parse_dump(0x50, &dump, SpdSource::Ee1004).unwrap();
        assert_eq!(slot.jedec_id, JEDEC_KINGSTON);
        assert!(slot.is_ddr4());
        assert_eq!(slot.part_number, "KF43");
        assert!(parse_dump(0x50, &[0, 0], SpdSource::Ee1004).is_none());
    }
}
