// SPDX-License-Identifier: GPL-2.0-or-later
//
//! PCI ids used to classify SMBus adapters, from OpenRGB `pci_ids/pci_ids.h`.
//!
//! Drivers keep their device-specific ids (GPU models, subsystem vendors) in
//! their own modules; only ids shared by several drivers live here.

pub const AMD_VEN: u16 = 0x1022;
pub const INTEL_VEN: u16 = 0x8086;
pub const NVIDIA_VEN: u16 = 0x10DE;
pub const ATI_VEN: u16 = 0x1002;

pub const AMD_FCH_SMBUS_DEV: u16 = 0x790B;

pub const INTEL_ICH10_SMBUS_DEV: u16 = 0x3A30;
pub const INTEL_SUNRISE_POINT_H_SMBUS_DEV: u16 = 0xA123;
pub const INTEL_SKYLAKEX_PCU_SMBUS_DEV: u16 = 0x2085;
pub const INTEL_KABY_LAKE_H_SMBUS_DEV: u16 = 0xA2A3;
pub const INTEL_CANNON_LAKE_H_SMBUS_DEV: u16 = 0xA323;
pub const INTEL_COMET_LAKE_H_SMBUS_DEV: u16 = 0x06A3;
pub const INTEL_COMET_LAKE_V_SMBUS_DEV: u16 = 0xA3A3;
pub const INTEL_TIGER_LAKE_SMBUS_DEV: u16 = 0x43A3;
pub const INTEL_ALDER_LAKE_SMBUS_DEV: u16 = 0x7AA3;
pub const INTEL_RAPTOR_LAKE_SMBUS_DEV: u16 = 0x7A23;
pub const INTEL_ARROW_LAKE_SMBUS_DEV: u16 = 0x7F23;

const INTEL_SMBUS_DEVS: [u16; 11] = [
    INTEL_ICH10_SMBUS_DEV,
    INTEL_SUNRISE_POINT_H_SMBUS_DEV,
    INTEL_SKYLAKEX_PCU_SMBUS_DEV,
    INTEL_KABY_LAKE_H_SMBUS_DEV,
    INTEL_CANNON_LAKE_H_SMBUS_DEV,
    INTEL_COMET_LAKE_H_SMBUS_DEV,
    INTEL_COMET_LAKE_V_SMBUS_DEV,
    INTEL_TIGER_LAKE_SMBUS_DEV,
    INTEL_ALDER_LAKE_SMBUS_DEV,
    INTEL_RAPTOR_LAKE_SMBUS_DEV,
    INTEL_ARROW_LAKE_SMBUS_DEV,
];

/// OpenRGB `IF_DRAM_SMBUS`: chipset SMBus controllers DIMMs sit on.
pub fn is_dram_smbus(vendor: u16, device: u16) -> bool {
    (vendor == AMD_VEN && device == AMD_FCH_SMBUS_DEV)
        || (vendor == INTEL_VEN && INTEL_SMBUS_DEVS.contains(&device))
}

/// OpenRGB `IF_MOBO_SMBUS`: the DRAM buses plus adapters without PCI ids.
pub fn is_mobo_smbus(vendor: u16, device: u16) -> bool {
    vendor == 0 || (vendor == 0xFFFF && device == 0xFFFF) || is_dram_smbus(vendor, device)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classifies_adapters() {
        assert!(is_dram_smbus(0x1022, 0x790b));
        assert!(is_dram_smbus(0x8086, 0x7a23));
        assert!(!is_dram_smbus(0x10de, 0x2b85));
        assert!(is_mobo_smbus(0, 0));
        assert!(!is_mobo_smbus(0x10de, 0x2b85));
    }
}
