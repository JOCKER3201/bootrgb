// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Patriot Viper Steel RGB DDR4 modules over SMBus.
//!
//! Ported from OpenRGB 1.1 `PatriotViperSteelController` and
//! `PatriotViperSteelControllerDetect.cpp` (GPL-2.0-or-later,
//! <https://gitlab.com/CalcProgrammer1/OpenRGB>). The register protocol and
//! the detection flow are the Viper's (see `patriot_viper`), with these
//! differences:
//!
//! - JEDEC id 0xFF7E (OpenRGB encoding), DDR4;
//! - the first eight manufacturer-specific SPD bytes are `50 44 41 31 00 00
//!   00 00` ("PDA1" and four zero bytes);
//! - the controller only has direct colours: five LED registers from 0x17,
//!   written as in the Viper protocol, with no mode selection and no apply.
//!
//! Lighting modes: OpenRGB's `RGBController_PatriotViperSteel` has just
//! "Direct" (value 0xFFFF, per-LED colours) and its `DeviceUpdateMode` does
//! nothing, so that is the only mode here; it does what `set_colors` does.
//!
//! As OpenRGB, the controller is found at 0x77 with an SMBus quick write; here
//! that write is only sent after a module matched the SPD checks.

use crate::detect::Driver;

use super::patriot_viper::{ViperDriver, ViperFamily};

/// JEDEC id OpenRGB registers this detector under.
const JEDEC_PATRIOT_STEEL: u16 = 0xFF7E;

const REG_LED0_DIRECT_COLOR: u8 = 0x17;

pub(super) const STEEL: ViperFamily = ViperFamily {
    driver: "patriot_viper_steel",
    product: "Patriot Viper Steel RGB",
    zone: "Patriot Viper Steel RGB",
    jedec: JEDEC_PATRIOT_STEEL,
    signature: [0x50, 0x44, 0x41, 0x31, 0x00, 0x00, 0x00, 0x00],
    led_register: REG_LED0_DIRECT_COLOR,
    select_direct: false,
    effects: false,
};

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(ViperDriver { family: &STEEL })]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::spd::{SpdSlot, SpdSource, SPD_DDR4_SDRAM};

    #[test]
    fn matches_the_pda1_signature() {
        let make = |data: &[u8]| SpdSlot {
            address: 0x52,
            memory_type: SPD_DDR4_SDRAM,
            jedec_id: JEDEC_PATRIOT_STEEL,
            part_number: String::new(),
            manufacturer_data: data.to_vec(),
            source: SpdSource::Ee1004,
        };

        let slots = [make(b"PDA1\0\0\0\0"), make(b"PDA2\0\0\0\0"), make(b"PDA1")];

        // OpenRGB reads missing manufacturer bytes as zero, so a short
        // "PDA1" dump matches too
        assert_eq!(
            super::super::patriot_viper::matching_slots(&STEEL, &slots),
            vec![2, 2]
        );
    }

    #[test]
    fn driver_names_and_registers() {
        let drivers = drivers();

        assert_eq!(drivers.len(), 1);
        assert_eq!(drivers[0].name(), "patriot_viper_steel");
        assert_eq!(STEEL.led_register, 0x17);
        assert_eq!(STEEL.led_register + 4, 0x1B);
    }
}
