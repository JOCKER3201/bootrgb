// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASUS graphics cards with an ENE RGB controller, from the
//! `REGISTER_I2C_PCI_DETECTOR` lines of OpenRGB's
//! `ENESMBusControllerDetect.cpp` (release 1.1, GPL-2.0-or-later).
//!
//! Every card is matched on the PCI vendor, device and subsystem ids of its
//! I2C adapter (the subsystem vendor is always ASUS) and carries its ENE
//! controller at I2C address 0x67.

use crate::pci::{ATI_VEN, NVIDIA_VEN};

/// PCI subsystem vendor of every card in [`GPUS`] (OpenRGB `ASUS_SUB_VEN`).
pub const ASUS_SUBSYSTEM_VENDOR: u16 = 0x1043;

/// OpenRGB `AMD_GPU_VEN`, the same id as the ATI vendor.
const AMD_GPU_VEN: u16 = ATI_VEN;

/// I2C address of the controller on every card.
pub const GPU_ADDRESS: u8 = 0x67;

/// One card OpenRGB registers.
pub struct Gpu {
    /// OpenRGB detector and controller name.
    pub name: &'static str,
    pub vendor: u16,
    pub device: u16,
    pub subsystem_device: u16,
}

const fn nvidia(name: &'static str, device: u16, subsystem_device: u16) -> Gpu {
    Gpu {
        name,
        vendor: NVIDIA_VEN,
        device,
        subsystem_device,
    }
}

const fn amd(name: &'static str, device: u16, subsystem_device: u16) -> Gpu {
    Gpu {
        name,
        vendor: AMD_GPU_VEN,
        device,
        subsystem_device,
    }
}

pub const GPUS: [Gpu; 173] = [
    nvidia("ASUS ROG STRIX GeForce RTX 3050 Gaming", 0x2507, 0x8872),
    nvidia("ASUS KO GeForce RTX 3060 Gaming OC", 0x2503, 0x87FB),
    nvidia("ASUS TUF GeForce RTX 3060 Gaming OC", 0x2503, 0x87F5),
    nvidia("ASUS TUF GeForce RTX 3060 V2 Gaming OC", 0x2487, 0x8865),
    nvidia("ASUS TUF GeForce RTX 3060 V2 Gaming OC", 0x2504, 0x8816),
    nvidia("ASUS ROG STRIX GeForce RTX 3060 Gaming", 0x2503, 0x87F4),
    nvidia("ASUS ROG STRIX GeForce RTX 3060 Gaming OC", 0x2503, 0x87F3),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 3060 V2 Gaming OC",
        0x2504,
        0x8818,
    ),
    nvidia("ASUS KO GeForce RTX 3060 V2 Gaming OC", 0x2504, 0x8821),
    nvidia("ASUS KO GeForce RTX 3060 Ti V2 Gaming OC", 0x2489, 0x883E),
    nvidia("ASUS TUF GeForce RTX 3060 Ti OC", 0x24C9, 0x88AC),
    nvidia("ASUS KO GeForce RTX 3060 Ti Gaming OC", 0x2486, 0x87CA),
    nvidia("ASUS KO GeForce RTX 3060 Ti Gaming OC", 0x2486, 0x87CB),
    nvidia("ASUS TUF GeForce RTX 3060 Ti Gaming OC", 0x2486, 0x87C6),
    nvidia("ASUS ROG STRIX GeForce RTX 3060 Ti OC", 0x2486, 0x87BA),
    nvidia("ASUS TUF GeForce RTX 3060 Ti OC", 0x2489, 0x8827),
    nvidia("ASUS ROG STRIX GeForce RTX 3060 Ti V2 OC", 0x2489, 0x8834),
    nvidia("ASUS ROG STRIX GeForce RTX 3060 Ti V2 OC", 0x2489, 0x8835),
    nvidia("ASUS ROG STRIX GeForce RTX 3070 OC", 0x2484, 0x87B8),
    nvidia("ASUS ROG STRIX GeForce RTX 3070 Gaming OC", 0x2484, 0x87B9),
    nvidia("ASUS ROG STRIX GeForce RTX 3070 White OC", 0x2484, 0x87E0),
    nvidia("ASUS ROG STRIX GeForce RTX 3070 V2 Gaming", 0x2488, 0x882D),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 3070 V2 Gaming OC",
        0x2488,
        0x882C,
    ),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 3070 V2 White OC",
        0x2488,
        0x8832,
    ),
    nvidia("ASUS TUF GeForce RTX 3070 Gaming", 0x2484, 0x87C2),
    nvidia("ASUS TUF GeForce RTX 3070 Gaming OC", 0x2484, 0x87C1),
    nvidia("ASUS KO GeForce RTX 3070 Gaming OC", 0x2484, 0x87BE),
    nvidia("ASUS KO GeForce RTX 3070 V2 Gaming OC", 0x2488, 0x8842),
    nvidia("ASUS KO GeForce RTX 3070 V2 Gaming OC", 0x2488, 0x8843),
    nvidia("ASUS TUF GeForce RTX 3070 V2 Gaming OC", 0x2488, 0x8825),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 3070 Ti Gaming OC",
        0x2482,
        0x880E,
    ),
    nvidia("ASUS TUF GeForce RTX 3070 Ti V2 Gaming OC", 0x2482, 0x8812),
    nvidia("ASUS TUF GeForce RTX 3070 Ti V2 Gaming OC", 0x2207, 0x88BD),
    nvidia("ASUS TUF GeForce RTX 3070 Ti V2 Gaming OC", 0x2207, 0x88BC),
    nvidia("ASUS TUF GeForce RTX 3070 Ti Gaming OC", 0x2482, 0x8813),
    nvidia("ASUS TUF GeForce RTX 3080 Gaming", 0x2206, 0x87C4),
    nvidia("ASUS TUF GeForce RTX 3080 Gaming", 0x2206, 0x87B2),
    nvidia("ASUS ROG GeForce RTX 3080 GUNDAM EDITION", 0x2206, 0x87CE),
    nvidia("ASUS TUF GeForce RTX 3080 Gaming OC", 0x2206, 0x87B0),
    nvidia("ASUS ROG STRIX GeForce RTX 3080 Gaming", 0x2206, 0x87AA),
    nvidia("ASUS ROG STRIX GeForce RTX 3080 Gaming OC", 0x2206, 0x87AC),
    nvidia("ASUS ROG STRIX GeForce RTX 3080 White OC", 0x2206, 0x87D1),
    nvidia("ASUS ROG STRIX GeForce RTX 3080 V2 Gaming", 0x2216, 0x882F),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 3080 V2 Gaming OC",
        0x2216,
        0x882E,
    ),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 3080 V2 White OC",
        0x2216,
        0x8830,
    ),
    nvidia("ASUS TUF GeForce RTX 3080 V2 Gaming OC ", 0x2216, 0x8822),
    nvidia("ASUS TUF GeForce RTX 3080 V2 Gaming OC", 0x2216, 0x882B),
    nvidia("ASUS TUF GeForce RTX 3080 V2 Gaming OC", 0x2216, 0x8823),
    nvidia("ASUS TUF GeForce RTX 3080 12G Gaming", 0x220A, 0x886F),
    nvidia("ASUS TUF GeForce RTX 3080 12G Gaming OC", 0x220A, 0x886E),
    nvidia("ASUS ROG STRIX GeForce RTX 3080 12G", 0x220A, 0x886C),
    nvidia("ASUS ROG STRIX GeForce RTX 3080 12G OC", 0x220A, 0x886B),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 3080 12G OC EVA EDITION",
        0x220A,
        0x8887,
    ),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 3090 OC EVA EDITION",
        0x2204,
        0x8886,
    ),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 3090 GUNDAM EDITION",
        0x2204,
        0x87CD,
    ),
    nvidia("ASUS TUF GeForce RTX 3080 Ti Gaming", 0x2208, 0x8803),
    nvidia("ASUS TUF GeForce RTX 3080 Ti Gaming OC", 0x2208, 0x8802),
    nvidia(
        "ASUS ROG GeForce RTX STRIX 3080 Ti Gaming OC",
        0x2208,
        0x8807,
    ),
    nvidia(
        "ASUS ROG STRIX LC GeForce RTX 3080 Ti Gaming OC",
        0x2208,
        0x8809,
    ),
    nvidia("ASUS ROG STRIX GeForce RTX 3090 Gaming", 0x2204, 0x87AD),
    nvidia("ASUS ROG STRIX GeForce RTX 3090 Gaming", 0x2204, 0x87C5),
    nvidia("ASUS ROG STRIX GeForce RTX 3090 Gaming OC", 0x2204, 0x87AF),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 3090 Gaming White OC",
        0x2204,
        0x87D9,
    ),
    nvidia("ASUS TUF GeForce RTX 3090 Gaming OC", 0x2204, 0x87B5),
    nvidia("ASUS TUF GeForce RTX 3090 Gaming OC", 0x2204, 0x87B3),
    nvidia("ASUS TUF GeForce RTX 3090 Ti Gaming", 0x2203, 0x8875),
    nvidia("ASUS TUF GeForce RTX 3090 Ti Gaming OC", 0x2203, 0x8874),
    nvidia(
        "ASUS ROG STRIX LC GeForce RTX 3090 Ti Gaming OC",
        0x2203,
        0x8870,
    ),
    nvidia("ASUS TUF GeForce RTX 4060 Ti Gaming OC", 0x2803, 0x88F6),
    nvidia("ASUS ROG STRIX GeForce RTX 4060 Gaming OC", 0x2882, 0x8908),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 4060 Ti Gaming OC",
        0x2803,
        0x88FB,
    ),
    nvidia("ASUS TUF GeForce RTX 4070 Gaming", 0x2786, 0x88DE),
    nvidia("ASUS TUF GeForce RTX 4070 Gaming OC", 0x2786, 0x88DF),
    nvidia("ASUS TUF GeForce RTX 4070 Gaming OC", 0x2786, 0x88EB),
    nvidia("ASUS TUF GeForce RTX 4070 Gaming OC", 0x2786, 0x88EC),
    nvidia("ASUS TUF GeForce RTX 4070 SUPER Gaming", 0x2783, 0x8952),
    nvidia("ASUS ROG STRIX GeForce RTX 4070 Gaming OC", 0x2786, 0x88F3),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 4070 SUPER Gaming",
        0x2783,
        0x8973,
    ),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 4070 SUPER Gaming OC",
        0x2783,
        0x8972,
    ),
    nvidia("ASUS TUF GeForce RTX 4070 Ti Gaming", 0x2782, 0x88A4),
    nvidia("ASUS TUF GeForce RTX 4070 Ti Gaming", 0x2782, 0x88DD),
    nvidia("ASUS TUF GeForce RTX 4070 Ti Gaming OC", 0x2782, 0x88A3),
    nvidia("ASUS TUF GeForce RTX 4070 Ti Gaming OC", 0x2782, 0x88DC),
    nvidia(
        "ASUS TUF GeForce RTX 4070 Ti Gaming White OC",
        0x2782,
        0x8935,
    ),
    nvidia(
        "ASUS TUF GeForce RTX 4070 Ti SUPER Gaming OC",
        0x2705,
        0x8958,
    ),
    nvidia(
        "ASUS TUF GeForce RTX 4070 Ti SUPER Gaming OC",
        0x2705,
        0x8957,
    ),
    nvidia(
        "ASUS TUF GeForce RTX 4070 Ti SUPER Gaming White OC",
        0x2705,
        0x895B,
    ),
    nvidia("ASUS ROG STRIX GeForce RTX 4070 Ti Gaming", 0x2782, 0x88A6),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 4070 Ti Gaming OC",
        0x2782,
        0x88E5,
    ),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 4070 Ti Gaming OC",
        0x2782,
        0x88A7,
    ),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 4070 Ti SUPER Gaming",
        0x2705,
        0x896B,
    ),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 4070 Ti SUPER Gaming OC",
        0x2705,
        0x896D,
    ),
    nvidia("ASUS ROG STRIX GeForce RTX 4080 Gaming", 0x2704, 0x88C0),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 4080 Gaming White",
        0x2704,
        0x88C9,
    ),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 4080 Gaming White OC",
        0x2704,
        0x88C8,
    ),
    nvidia("ASUS ROG STRIX GeForce RTX 4080 Gaming OC", 0x2704, 0x88BF),
    nvidia("ASUS ROG STRIX GeForce RTX 4080 Gaming OC", 0x2704, 0x889F),
    nvidia("ASUS TUF GeForce RTX 4080 Gaming", 0x2704, 0x88A2),
    nvidia("ASUS TUF GeForce RTX 4080 Gaming", 0x2704, 0x88CB),
    nvidia("ASUS TUF GeForce RTX 4080 Gaming OC", 0x2704, 0x88CA),
    nvidia("ASUS TUF GeForce RTX 4080 Gaming OC", 0x2704, 0x88A1),
    nvidia("ASUS TUF GeForce RTX 4080 SUPER Gaming", 0x2702, 0x8963),
    nvidia("ASUS ROG STRIX GeForce RTX 4080 SUPER OC", 0x2702, 0x8964),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 4080 SUPER White",
        0x2702,
        0x8969,
    ),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 4080 SUPER White OC",
        0x2702,
        0x8968,
    ),
    nvidia("ASUS TUF GeForce RTX 4080 SUPER Gaming OC", 0x2702, 0x8962),
    nvidia("ASUS TUF GeForce RTX 4080 SUPER Gaming OC", 0x2702, 0x89C9),
    nvidia("ASUS TUF GeForce RTX 4090 Gaming OC", 0x2684, 0x889A),
    nvidia("ASUS TUF GeForce RTX 4090 Gaming OG OC", 0x2684, 0x88E6),
    nvidia("ASUS TUF GeForce RTX 4090 Gaming OC", 0x2684, 0x889B),
    nvidia("ASUS TUF GeForce RTX 4090 Gaming OC", 0x2684, 0x88E2),
    nvidia("ASUS TUF GeForce RTX 4090 Gaming OC", 0x2684, 0x88E3),
    nvidia(
        "ASUS ROG STRIX LC GeForce RTX 4090 Gaming OC",
        0x2684,
        0x88E8,
    ),
    nvidia("ASUS ROG STRIX GeForce RTX 4090 Gaming", 0x2684, 0x889D),
    nvidia("ASUS ROG STRIX GeForce RTX 4090 Gaming OC", 0x2684, 0x889C),
    nvidia("ASUS ROG STRIX GeForce RTX 4090 Gaming OC", 0x2684, 0x88EF),
    nvidia("ASUS ROG STRIX GeForce RTX 4090 Gaming", 0x2684, 0x88F0),
    nvidia("ASUS ROG STRIX GeForce RTX 4090 OC EVA-02", 0x2684, 0x890C),
    nvidia("ASUS ROG STRIX GeForce RTX 4090 Gaming OC", 0x2684, 0x8932),
    nvidia("ASUS ROG STRIX GeForce RTX 4090 Gaming OC", 0x2684, 0x8933),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 4090 Gaming White",
        0x2684,
        0x88C4,
    ),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 4090 Gaming White",
        0x2684,
        0x88F2,
    ),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 4090 Gaming White OC",
        0x2684,
        0x88C3,
    ),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 4090 Gaming White OC",
        0x2684,
        0x88F1,
    ),
    nvidia("ASUS ROG MATRIX PLATINUM GeForce RTX 4090", 0x2684, 0x8934),
    nvidia("ASUS TUF GeForce RTX 5060 Gaming OC", 0x2D05, 0x8A1A),
    nvidia("ASUS TUF GeForce RTX 5060 Ti Gaming OC", 0x2D04, 0x8A08),
    nvidia("ASUS TUF GeForce RTX 5070 Gaming OC", 0x2F04, 0x89F2),
    nvidia("ASUS ROG STRIX GeForce RTX 5070 Gaming OC", 0x2F04, 0x8A18),
    nvidia("ASUS TUF GeForce RTX 5070 Ti Gaming OC", 0x2C05, 0x89F4),
    nvidia(
        "ASUS TUF GeForce RTX 5070 Ti Gaming BTF White OC",
        0x2C05,
        0x8A37,
    ),
    nvidia(
        "ASUS TUF GeForce RTX 5070 Ti Gaming White OC",
        0x2C05,
        0x8A0C,
    ),
    nvidia(
        "ASUS ROG STRIX GeForce RTX 5070 Ti Gaming OC",
        0x2C05,
        0x8A0D,
    ),
    nvidia("ASUS TUF GeForce RTX 5080 Gaming OC", 0x2C02, 0x89D7),
    nvidia("ASUS TUF GeForce RTX 5090 Gaming OC", 0x2B85, 0x89EE),
    nvidia("ASUS TUF GeForce RTX 5090 Gaming", 0x2B85, 0x89EF),
    nvidia("ASUS ROG ASTRAL GeForce RTX 5080 OC", 0x2C02, 0x89DE),
    nvidia("ASUS ROG ASTRAL GeForce RTX 5080 OC WHITE", 0x2C02, 0x8A2B),
    nvidia("ASUS ROG ASTRAL GeForce RTX 5080", 0x2C02, 0x89DF),
    nvidia("ASUS ROG ASTRAL GeForce RTX 5080 WHITE", 0x2C02, 0x8A2C),
    nvidia("ASUS ROG ASTRAL GeForce RTX 5090 OC", 0x2B85, 0x89E3),
    nvidia("ASUS ROG ASTRAL GeForce RTX 5090", 0x2B85, 0x89E4),
    nvidia("ASUS ROG ASTRAL GeForce RTX 5090 OC BTF", 0x2B85, 0x8A3C),
    nvidia("ASUS ROG ASTRAL GeForce RTX 5090 OC BTF", 0x2B85, 0x8A5A),
    nvidia("ASUS ROG ASTRAL GeForce RTX 5090 OC WHITE", 0x2B85, 0x8A2E),
    nvidia("ASUS ROG ASTRAL LC GeForce RTX 5090 OC", 0x2B85, 0x89EC),
    nvidia("ASUS ROG ASTRAL LC OC GeForce RTX 5090 OC", 0x2B85, 0x89ED),
    nvidia("ASUS ROG MATRIX PLATINUM GeForce RTX 5090", 0x2B85, 0x8A61),
    amd("ASUS ROG STRIX Radeon RX 6600 XT Gaming OC", 0x73FF, 0x05D1),
    amd("ASUS ROG STRIX Radeon RX 6650 XT Gaming", 0x73EF, 0x05E1),
    amd("ASUS TUF Radeon RX 6700 XT Gaming OC", 0x73DF, 0x05C9),
    amd("ASUS ROG STRIX Radeon RX 6700 XT Gaming OC", 0x73DF, 0x05C7),
    amd("ASUS ROG STRIX Radeon RX 6750 XT Gaming OC", 0x73DF, 0x05E5),
    amd("ASUS TUF Radeon RX 6800 Gaming OC", 0x73BF, 0x04F6),
    amd("ASUS ROG STRIX Radeon RX 6800 Gaming OC", 0x73BF, 0x04F4),
    amd("ASUS TUF Radeon RX 6800 XT Gaming OC", 0x73BF, 0x04F2),
    amd(
        "ASUS ROG STRIX LC Radeon RX 6800 XT Gaming OC",
        0x73BF,
        0x04F0,
    ),
    amd(
        "ASUS ROG STRIX LC Radeon RX 6900 XT Gaming OC",
        0x73BF,
        0x04F8,
    ),
    amd(
        "ASUS ROG STRIX LC Radeon RX 6900 XT Gaming OC TOP",
        0x73AF,
        0x04FC,
    ),
    amd("ASUS TUF Radeon RX 6900 XT Gaming OC", 0x73BF, 0x04FA),
    amd("ASUS TUF Radeon RX 6900 XT T16G Gaming", 0x73AF, 0x04FE),
    amd("ASUS TUF Radeon RX 6950 XT Gaming OC", 0x73A5, 0x0504),
    amd(
        "ASUS ROG STRIX LC Radeon RX 6950 XT Gaming OC",
        0x73A5,
        0x05E9,
    ),
    amd("ASUS TUF Radeon RX 7600 XT O16G Gaming", 0x7480, 0x0607),
    amd("ASUS TUF Radeon RX 7700 XT Gaming OC", 0x747E, 0x0512),
    amd("ASUS TUF Radeon RX 7800 XT Gaming OC", 0x747E, 0x05FD),
    amd("ASUS TUF Radeon RX 7800 XT Gaming OC", 0x747E, 0x0606),
    amd("ASUS TUF Radeon RX 7800 XT Gaming White OC", 0x747E, 0x0601),
    amd("ASUS TUF Radeon RX 7900 GRE Gaming OC", 0x744C, 0x050C),
    amd("ASUS TUF Radeon RX 7900 XT Gaming OC", 0x744C, 0x05ED),
    amd("ASUS TUF Radeon RX 7900 XTX Gaming OC", 0x744C, 0x0506),
    amd("ASUS TUF Radeon RX 9070 Gaming OC", 0x7550, 0x0614),
    amd("ASUS TUF Radeon RX 9070 XT Gaming OC", 0x7550, 0x0613),
];

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn table_matches_openrgb() {
        assert_eq!(GPUS.len(), 173);
        assert_eq!(
            GPUS.iter().filter(|gpu| gpu.vendor == NVIDIA_VEN).count(),
            148
        );
        assert_eq!(
            GPUS.iter().filter(|gpu| gpu.vendor == AMD_GPU_VEN).count(),
            25
        );
    }

    #[test]
    fn no_card_is_registered_twice() {
        let ids: HashSet<(u16, u16, u16)> = GPUS
            .iter()
            .map(|gpu| (gpu.vendor, gpu.device, gpu.subsystem_device))
            .collect();
        assert_eq!(ids.len(), GPUS.len());
    }
}
