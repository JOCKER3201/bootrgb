// SPDX-License-Identifier: GPL-2.0-or-later
//
//! HyperX Fury / Predator RGB DDR4 modules (Kingston-made, SPD-matched)
//! over SMBus; port of OpenRGB's `HyperXDRAMController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection, exactly as OpenRGB's `DetectHyperXDRAMControllers`:
//! - the adapter is a DRAM SMBus (`IF_DRAM_SMBUS`);
//! - the bus carries DDR4 modules, at least one of them with the Kingston
//!   JEDEC id (`REGISTER_I2C_DRAM_DETECTOR(.., JEDEC_KINGSTON, SPD_DDR4_SDRAM)`);
//! - an SMBus "receive byte" at 0x27 is acknowledged. That is the only bus
//!   traffic of detection, so it is the same in a dry run.
//!
//! Every Kingston-id slot of the bus counts as populated (SPD address
//! 0x50 + n sets bit n of the slot mask, as in OpenRGB). SPD manufacturer
//! byte 0x06 of 1 marks a Fury module, anything else a Predator.
//!
//! Direct writes (nothing is ever stored in the module): the sequence of
//! OpenRGB's `SetAllColors` with a colour per LED: `0xE1=0x01` (begin),
//! `0xE5=0x21` (direct mode), then for each LED the red, green and blue
//! registers and the brightness register (0x64), and `0xE1=0x02`,
//! `0xE1=0x03` (apply).
//!
//! Lighting modes, as OpenRGB's `RGBController_HyperXDRAM` (nine modes:
//! Direct, Static, Rainbow, Comet, Heartbeat, Spectrum Cycle, Breathing,
//! Bounce, Blink). `set_mode` sends what `DeviceUpdateMode` sends:
//! `HyperXDRAMController::SetMode` (begin, the mode and timing registers,
//! apply) and, for modes with an own colour, `SetEffectColor` (begin, the
//! effect colour and brightness registers, apply). The random-colour
//! variants write the mode byte to register 0xE3 instead of 0xE4. Speeds
//! are the timer values OpenRGB uses (a bigger number is slower). Heartbeat
//! uses the Comet speed constants, as in OpenRGB. Nothing is written to the
//! module's memory.
//!
//! Differences from OpenRGB: a failed register write is retried twice and
//! then reported as an error (OpenRGB ignores the result), and the begin
//! write is sent once per update, not once per LED.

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
use crate::smbus::{self, SharedBus};
use crate::spd::{self, SpdSlot};

/// SMBus address of the RGB controller on the module bus.
const ADDRESS: u8 = 0x27;

const REG_TIMER_MSB: u8 = 0xD1;
const REG_TIMER_LSB: u8 = 0xD2;
const REG_ON_TIME_MSB: u8 = 0xD3;
const REG_ON_TIME_LSB: u8 = 0xD4;
const REG_CHANGE_TIME_MSB: u8 = 0xD5;
const REG_CHANGE_TIME_LSB: u8 = 0xD6;
const REG_FADE_IN_TIME_MSB: u8 = 0xD7;
const REG_FADE_IN_TIME_LSB: u8 = 0xD8;
const REG_FADE_OUT_TIME_MSB: u8 = 0xD9;
const REG_FADE_OUT_TIME_LSB: u8 = 0xDA;
const REG_OFF_TIME_MSB: u8 = 0xDB;
const REG_OFF_TIME_LSB: u8 = 0xDC;
const REG_EFFECT_BRIGHTNESS: u8 = 0xDD;
const REG_APPLY: u8 = 0xE1;
/// Mode register for the effects with random colours.
const REG_MODE_RANDOM: u8 = 0xE3;
/// Mode register for the effects with a chosen colour.
const REG_MODE_CUSTOM: u8 = 0xE4;
const REG_MODE_INDEPENDENT: u8 = 0xE5;
const REG_DELAY_TIME_MSB: u8 = 0xEA;
const REG_DELAY_TIME_LSB: u8 = 0xEB;
const REG_EFFECT_RED: u8 = 0xEC;
const REG_EFFECT_GREEN: u8 = 0xED;
const REG_EFFECT_BLUE: u8 = 0xEE;

const APPLY_BEGIN: u8 = 0x01;
const APPLY_COMMIT_1: u8 = 0x02;
const APPLY_COMMIT_2: u8 = 0x03;
const MODE_DIRECT: u8 = 0x21;

/// Values of the mode registers (`HYPERX_MODE1_*`, `HYPERX_MODE2_*`).
const MODE1_RAINBOW: u8 = 0x05;
const MODE1_CYCLE: u8 = 0x04;
const MODE2_BOUNCE: u8 = 0x02;
const MODE2_BREATHING: u8 = 0x03;
const MODE2_BLINK: u8 = 0x06;
const MODE2_HEARTBEAT: u8 = 0x07;
const MODE2_COMET: u8 = 0x08;
const MODE2_STATIC: u8 = 0x09;

/// OpenRGB's mode values (`HYPERX_MODE_*`).
const MODE_VALUE_DIRECT: u32 = 0;
const MODE_VALUE_STATIC: u32 = 1;
const MODE_VALUE_RAINBOW: u32 = 2;
const MODE_VALUE_COMET: u32 = 3;
const MODE_VALUE_HEARTBEAT: u32 = 4;
const MODE_VALUE_CYCLE: u32 = 5;
const MODE_VALUE_BREATHING: u32 = 6;
const MODE_VALUE_BOUNCE: u32 = 7;
const MODE_VALUE_BLINK: u32 = 8;

/// Timer values (`HYPERX_SPEED_*`): slowest, normal, fastest.
const SPEED_BOUNCE: (u32, u32, u32) = (0x07D0, 0x07D0, 0x0064);
const SPEED_BREATHING: (u32, u32, u32) = (0x07D0, 0x07D0, 0x0064);
const SPEED_CYCLE: (u32, u32, u32) = (0x05DC, 0x05DC, 0x00FA);
const SPEED_RAINBOW: (u32, u32, u32) = (0x07D0, 0x07D0, 0x0064);
const SPEED_BLINK: (u32, u32, u32) = (0x07D0, 0x07D0, 0x01F4);
/// OpenRGB gives Heartbeat the Comet constants.
const SPEED_COMET: (u32, u32, u32) = (0x07D0, 0x07D0, 0x0064);

/// Brightness register value for a lit LED (100 %).
const BRIGHTNESS: u8 = 0x64;

const LEDS_PER_SLOT: usize = 5;

/// First (red) register of LED 0 for each register block; green is +1,
/// blue +2 and the brightness register +0x10, three registers per LED.
const BLOCK_BASE: [u8; 4] = [0x11, 0x41, 0x71, 0xA1];

/// Order in which OpenRGB walks the register blocks (physical order).
const BLOCK_ORDER: [usize; 4] = [0, 2, 1, 3];

const NAME_DEFAULT: &str = "HyperX DRAM";
const NAME_FURY: &str = "HyperX Fury RGB";
const NAME_PREDATOR: &str = "HyperX Predator RGB";

const WRITE_ATTEMPTS: usize = 3;
const RETRY_DELAY: Duration = Duration::from_millis(2);

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(HyperxDram)]
}

/// The register blocks in use, in LED order, for a slot mask (bit n = SPD
/// address 0x50 + n). A block is used when its bit or the bit four above
/// it is set.
fn used_blocks(slots_valid: u8) -> Vec<usize> {
    BLOCK_ORDER
        .iter()
        .copied()
        .filter(|&block| slots_valid & ((0x01 << block) | (0x10 << block)) != 0)
        .collect()
}

/// Slot mask and product name for the Kingston slots of a bus.
fn classify(slots: &[&SpdSlot]) -> (u8, &'static str) {
    let mut slots_valid = 0u8;
    let mut fury = false;
    let mut predator = false;

    for slot in slots {
        slots_valid |= 1 << (slot.address & 0x07);

        if slot.manufacturer_byte(0x06) == 0x01 {
            fury = true;
        } else {
            predator = true;
        }
    }

    let name = match (fury, predator) {
        (true, false) => NAME_FURY,
        (false, true) => NAME_PREDATOR,
        _ => NAME_DEFAULT,
    };

    (slots_valid, name)
}

/// The register writes that show `colors` (one per LED, blocks in
/// [`used_blocks`] order) in direct mode.
fn direct_writes(blocks: &[usize], colors: &[Rgb]) -> Vec<(u8, u8)> {
    let mut writes = Vec::with_capacity(4 + colors.len() * 4);

    writes.push((REG_APPLY, APPLY_BEGIN));
    writes.push((REG_MODE_INDEPENDENT, MODE_DIRECT));

    for (block_index, &block) in blocks.iter().enumerate() {
        let base = BLOCK_BASE[block];

        for led in 0..LEDS_PER_SLOT {
            let color = colors
                .get(block_index * LEDS_PER_SLOT + led)
                .copied()
                .unwrap_or(Rgb::BLACK);
            let offset = u8::try_from(3 * led).unwrap_or(0);

            writes.push((base + offset, color.r));
            writes.push((base + 1 + offset, color.g));
            writes.push((base + 2 + offset, color.b));
            writes.push((base + 0x10 + offset, BRIGHTNESS));
        }
    }

    writes.push((REG_APPLY, APPLY_COMMIT_1));
    writes.push((REG_APPLY, APPLY_COMMIT_2));
    writes
}

/// True when the bus carries `memory_type` modules (OpenRGB takes the type
/// of the last occupied slot) and one of them has `jedec_id`.
fn bus_matches(slots: &[SpdSlot], jedec_id: u16, memory_type: u8) -> bool {
    slots
        .last()
        .is_some_and(|slot| slot.memory_type == memory_type)
        && slots.iter().any(|slot| slot.jedec_id == jedec_id)
}

/// The modes of OpenRGB's `RGBController_HyperXDRAM`, in its order.
fn mode_list() -> Vec<ModeInfo> {
    let speed =
        |mode: ModeInfo, (slow, normal, fast): (u32, u32, u32)| mode.with_speed(slow, fast, normal);
    let own_color = |mode: ModeInfo| mode.with_mode_colors(1, 1, &[Rgb::BLACK]);

    vec![
        ModeInfo::new("Direct", MODE_VALUE_DIRECT).with_per_led_colors(),
        own_color(ModeInfo::new("Static", MODE_VALUE_STATIC)),
        speed(ModeInfo::new("Rainbow", MODE_VALUE_RAINBOW), SPEED_RAINBOW),
        speed(
            own_color(ModeInfo::new("Comet", MODE_VALUE_COMET)),
            SPEED_COMET,
        )
        .with_random_colors(),
        speed(
            own_color(ModeInfo::new("Heartbeat", MODE_VALUE_HEARTBEAT)),
            SPEED_COMET,
        )
        .with_random_colors(),
        speed(
            ModeInfo::new("Spectrum Cycle", MODE_VALUE_CYCLE),
            SPEED_CYCLE,
        ),
        speed(
            own_color(ModeInfo::new("Breathing", MODE_VALUE_BREATHING)),
            SPEED_BREATHING,
        )
        .with_random_colors(),
        speed(
            own_color(ModeInfo::new("Bounce", MODE_VALUE_BOUNCE)),
            SPEED_BOUNCE,
        )
        .with_random_colors(),
        speed(
            own_color(ModeInfo::new("Blink", MODE_VALUE_BLINK)),
            SPEED_BLINK,
        )
        .with_random_colors(),
    ]
}

/// The register writes of `HyperXDRAMController::SetMode` for a non-direct
/// mode: begin, the mode and timer registers, apply.
fn mode_writes(value: u32, random: bool, speed: u16) -> Vec<(u8, u8)> {
    let [speed_msb, speed_lsb] = speed.to_be_bytes();
    let mode_register = if random {
        REG_MODE_RANDOM
    } else {
        REG_MODE_CUSTOM
    };
    let mut writes = vec![(REG_APPLY, APPLY_BEGIN)];

    match value {
        MODE_VALUE_DIRECT => writes.push((REG_MODE_INDEPENDENT, MODE_DIRECT)),
        MODE_VALUE_STATIC => writes.push((REG_MODE_CUSTOM, MODE2_STATIC)),
        MODE_VALUE_RAINBOW => writes.extend([
            (REG_MODE_RANDOM, MODE1_RAINBOW),
            (REG_TIMER_MSB, speed_msb),
            (REG_TIMER_LSB, speed_lsb),
        ]),
        MODE_VALUE_COMET => writes.extend([
            (mode_register, MODE2_COMET),
            (REG_TIMER_MSB, speed_msb),
            (REG_TIMER_LSB, speed_lsb),
        ]),
        MODE_VALUE_HEARTBEAT => writes.extend([
            (mode_register, MODE2_HEARTBEAT),
            (REG_OFF_TIME_MSB, speed_msb),
            (REG_OFF_TIME_LSB, speed_lsb),
            (REG_ON_TIME_MSB, speed_msb),
            (REG_ON_TIME_LSB, speed_lsb),
            (REG_DELAY_TIME_MSB, 0x03),
            (REG_DELAY_TIME_LSB, 0xE8),
        ]),
        MODE_VALUE_CYCLE => writes.extend([
            (REG_MODE_RANDOM, MODE1_CYCLE),
            (REG_ON_TIME_MSB, speed_msb),
            (REG_ON_TIME_LSB, speed_lsb),
            (REG_CHANGE_TIME_MSB, speed_msb),
            (REG_CHANGE_TIME_LSB, speed_lsb),
        ]),
        MODE_VALUE_BREATHING => writes.extend([
            (mode_register, MODE2_BREATHING),
            (REG_FADE_IN_TIME_MSB, speed_msb),
            (REG_FADE_IN_TIME_LSB, speed_lsb),
            (REG_FADE_OUT_TIME_MSB, speed_msb),
            (REG_FADE_OUT_TIME_LSB, speed_lsb),
            (REG_OFF_TIME_MSB, 0x00),
            (REG_OFF_TIME_LSB, 0x00),
        ]),
        MODE_VALUE_BOUNCE => writes.extend([
            (mode_register, MODE2_BOUNCE),
            (REG_TIMER_MSB, speed_msb),
            (REG_TIMER_LSB, speed_lsb),
        ]),
        MODE_VALUE_BLINK => writes.extend([
            (mode_register, MODE2_BLINK),
            (REG_OFF_TIME_MSB, speed_msb),
            (REG_OFF_TIME_LSB, speed_lsb),
            (REG_ON_TIME_MSB, 0x07),
            (REG_ON_TIME_LSB, 0xD4),
        ]),
        _ => {}
    }

    writes.push((REG_APPLY, APPLY_COMMIT_1));
    writes.push((REG_APPLY, APPLY_COMMIT_2));
    writes
}

/// The register writes of `HyperXDRAMController::SetEffectColor`.
fn effect_color_writes(color: Rgb) -> Vec<(u8, u8)> {
    vec![
        (REG_APPLY, APPLY_BEGIN),
        (REG_EFFECT_RED, color.r),
        (REG_EFFECT_GREEN, color.g),
        (REG_EFFECT_BLUE, color.b),
        (REG_EFFECT_BRIGHTNESS, BRIGHTNESS),
        (REG_APPLY, APPLY_COMMIT_1),
        (REG_APPLY, APPLY_COMMIT_2),
    ]
}

/// Everything OpenRGB's `DeviceUpdateMode` writes for a non-direct mode.
fn update_mode_writes(value: u32, settings: &ModeSettings) -> Vec<(u8, u8)> {
    let random = settings.color_mode == ColorMode::Random;
    // OpenRGB keeps the timer in an `unsigned short`
    let mut writes = mode_writes(value, random, settings.speed as u16);

    if settings.color_mode == ColorMode::ModeSpecific {
        writes.extend(effect_color_writes(
            settings.colors.first().copied().unwrap_or(Rgb::BLACK),
        ));
    }

    writes
}

struct HyperxDram;

struct HyperxDramDevice {
    info: DeviceInfo,
    bus: SharedBus,
    blocks: Vec<usize>,
}

impl HyperxDramDevice {
    /// Sends register writes in order, each retried like in direct mode.
    fn send(&self, writes: &[(u8, u8)]) -> Result<(), Error> {
        let mut bus = smbus::lock(&self.bus);

        for &(register, value) in writes {
            Self::write_register(&mut bus, register, value).map_err(|err| {
                Error::io(
                    format!("writing register 0x{register:02x} at 0x{ADDRESS:02x}"),
                    err,
                )
            })?;
        }

        Ok(())
    }

    fn write_register(bus: &mut smbus::Bus, register: u8, value: u8) -> io::Result<()> {
        let mut result = Ok(());

        for attempt in 0..WRITE_ATTEMPTS {
            result = bus.write_byte_data(ADDRESS, register, value);

            if result.is_ok() {
                break;
            }

            if attempt + 1 < WRITE_ATTEMPTS {
                sleep(RETRY_DELAY);
            }
        }

        result
    }
}

impl Device for HyperxDramDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let led_count = self.info.led_count();

        if colors.len() != led_count {
            return Err(Error::protocol(format!(
                "expected {led_count} colours, got {}",
                colors.len()
            )));
        }

        self.send(&direct_writes(&self.blocks, colors))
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
        let mode = mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("no lighting mode {index}")))?;

        if mode.value == MODE_VALUE_DIRECT {
            return self.set_colors(colors);
        }

        self.send(&update_mode_writes(mode.value, settings))
    }
}

impl Driver for HyperxDram {
    fn name(&self) -> &'static str {
        "hyperx_dram"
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

            if !bus_matches(&slots, spd::JEDEC_KINGSTON, spd::SPD_DDR4_SDRAM) {
                continue;
            }

            let present = smbus::lock(&adapter.bus).read_byte(ADDRESS).is_ok();

            if !present {
                continue;
            }

            let matching: Vec<&SpdSlot> = slots
                .iter()
                .filter(|slot| slot.jedec_id == spd::JEDEC_KINGSTON)
                .collect();
            let (slots_valid, name) = classify(&matching);
            let blocks = used_blocks(slots_valid);

            if blocks.is_empty() {
                continue;
            }

            if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
                continue;
            }

            let zones = (1..=blocks.len())
                .map(|slot| ZoneInfo::fixed(format!("HyperX Slot {slot}"), LEDS_PER_SLOT))
                .collect();

            let info = DeviceInfo {
                id: id::smbus(&adapter.info, ADDRESS),
                name: name.to_string(),
                vendor: "HyperX".to_string(),
                kind: DeviceKind::Dram,
                location: format!(
                    "{} ({}), address 0x{ADDRESS:02x}",
                    adapter.info.dev_path.display(),
                    adapter.info.name
                ),
                driver: self.name().to_string(),
                zones,
            };

            devices.push(Box::new(HyperxDramDevice {
                info,
                bus: adapter.bus.clone(),
                blocks,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if !matches!(
            controller.name.as_str(),
            NAME_DEFAULT | NAME_FURY | NAME_PREDATOR
        ) {
            return None;
        }

        let (adapter, address) = controller.i2c_location()?;
        let colors = controller.effective_colors();

        if address != ADDRESS || colors.is_empty() {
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
    use crate::mode::{check_modes, find_mode, ModeChoice, ModeFlags};
    use crate::openrgb;

    fn slot(address: u8, jedec_id: u16, memory_type: u8, model_byte: u8) -> SpdSlot {
        let mut manufacturer_data = vec![0; 8];
        manufacturer_data[6] = model_byte;

        SpdSlot {
            address,
            memory_type,
            jedec_id,
            part_number: String::new(),
            manufacturer_data,
            source: spd::SpdSource::Ee1004,
        }
    }

    #[test]
    fn walks_the_blocks_in_physical_order() {
        assert_eq!(used_blocks(0b0000_1111), vec![0, 2, 1, 3]);
        assert_eq!(used_blocks(0b0000_0011), vec![0, 1]);
        assert_eq!(used_blocks(0b0000_0100), vec![2]);
        // bit four above also selects the block
        assert_eq!(used_blocks(0b0001_0000), vec![0]);
        assert_eq!(used_blocks(0b1010_0000), vec![1, 3]);
        assert!(used_blocks(0).is_empty());
    }

    #[test]
    fn classifies_fury_and_predator() {
        let fury_a = slot(0x50, spd::JEDEC_KINGSTON, spd::SPD_DDR4_SDRAM, 0x01);
        let fury_b = slot(0x52, spd::JEDEC_KINGSTON, spd::SPD_DDR4_SDRAM, 0x01);
        let predator = slot(0x51, spd::JEDEC_KINGSTON, spd::SPD_DDR4_SDRAM, 0x00);

        assert_eq!(classify(&[&fury_a, &fury_b]), (0b0000_0101, NAME_FURY));
        assert_eq!(classify(&[&predator]), (0b0000_0010, NAME_PREDATOR));
        assert_eq!(classify(&[&fury_a, &predator]), (0b0000_0011, NAME_DEFAULT));
    }

    #[test]
    fn matches_the_openrgb_bus_conditions() {
        let kingston = slot(0x50, spd::JEDEC_KINGSTON, spd::SPD_DDR4_SDRAM, 1);
        let other = slot(0x51, spd::JEDEC_GSKILL, spd::SPD_DDR4_SDRAM, 1);
        let ddr5 = slot(0x50, spd::JEDEC_KINGSTON, spd::SPD_DDR5_SDRAM, 1);

        assert!(bus_matches(
            &[kingston.clone(), other.clone()],
            spd::JEDEC_KINGSTON,
            spd::SPD_DDR4_SDRAM
        ));
        assert!(!bus_matches(
            &[other],
            spd::JEDEC_KINGSTON,
            spd::SPD_DDR4_SDRAM
        ));
        assert!(!bus_matches(
            &[ddr5],
            spd::JEDEC_KINGSTON,
            spd::SPD_DDR4_SDRAM
        ));
        assert!(!bus_matches(&[], spd::JEDEC_KINGSTON, spd::SPD_DDR4_SDRAM));
    }

    #[test]
    fn builds_the_direct_write_sequence() {
        // two modules: register blocks 0 and 1
        let blocks = used_blocks(0b0000_0011);
        let colors: Vec<Rgb> = (0..10u8).map(|led| Rgb::new(led, 100 + led, 200)).collect();
        let writes = direct_writes(&blocks, &colors);

        assert_eq!(writes.len(), 2 + 10 * 4 + 2);
        assert_eq!(writes[0], (0xE1, 0x01));
        assert_eq!(writes[1], (0xE5, 0x21));

        // slot 1, LED 0: R/G/B at 0x11..0x13, brightness at 0x21
        assert_eq!(
            &writes[2..6],
            &[(0x11, 0), (0x12, 100), (0x13, 200), (0x21, 0x64)]
        );
        // slot 1, LED 1: 0x14.., brightness 0x24
        assert_eq!(
            &writes[6..10],
            &[(0x14, 1), (0x15, 101), (0x16, 200), (0x24, 0x64)]
        );
        // slot 1, LED 4: 0x1D.., brightness 0x2D
        assert_eq!(writes[2 + 16], (0x1D, 4));
        assert_eq!(writes[2 + 19], (0x2D, 0x64));
        // slot 2 (block 1) starts at 0x41 with LED 5 of the colour list
        assert_eq!(
            &writes[22..26],
            &[(0x41, 5), (0x42, 105), (0x43, 200), (0x51, 0x64)]
        );

        assert_eq!(writes[writes.len() - 2], (0xE1, 0x02));
        assert_eq!(writes[writes.len() - 1], (0xE1, 0x03));
    }

    #[test]
    fn second_zone_uses_the_physical_block_order() {
        // SPD indices 0 and 2 -> blocks 0 and 2 (0x71)
        let blocks = used_blocks(0b0000_0101);
        let writes = direct_writes(&blocks, &[Rgb::WHITE; 10]);

        assert_eq!(writes[22].0, 0x71);
        assert_eq!(writes[25].0, 0x81);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // The module is driven through a locked SMBus, which tests cannot
        // replace, so this checks the plan builders. Neither keeps state:
        // set_colors always sends the direct write sequence, which selects
        // the independent (direct) mode register, whatever mode ran before.
        let blocks = used_blocks(0b0000_0011);
        let colors: Vec<Rgb> = (0..10u8).map(|led| Rgb::new(led, 50 + led, 90)).collect();
        let direct = direct_writes(&blocks, &colors);

        assert_eq!(
            &direct[..2],
            &[(REG_APPLY, 0x01), (REG_MODE_INDEPENDENT, 0x21)]
        );
        assert_eq!(
            direct[direct.len() - 2..],
            [(REG_APPLY, 0x02), (REG_APPLY, 0x03)]
        );

        for mode in mode_list().iter().skip(1) {
            let settings = mode.settings(&ModeChoice::new(&mode.name));
            let effect = update_mode_writes(mode.value, &settings);

            // The effect runs through the custom or random mode registers
            // and never selects the direct mode, so the direct sequence is
            // the only way back
            assert!(
                !effect.contains(&(REG_MODE_INDEPENDENT, MODE_DIRECT)),
                "{}",
                mode.name
            );
            assert!(
                effect
                    .iter()
                    .any(|(register, _)| matches!(*register, REG_MODE_CUSTOM | REG_MODE_RANDOM)),
                "{}",
                mode.name
            );
        }
    }

    #[test]
    fn imports_openrgb_controllers() {
        let profile = r#"{"controllers": [
            {"name": "HyperX Fury RGB", "active_mode": 0, "modes": [{"name": "Direct"}],
             "location": "I2C: SMBus PIIX4 adapter port 0 at 0b00 (/dev/i2c-0), address 0x27",
             "colors": [255, 65280]},
            {"name": "HyperX Fury RGB", "active_mode": 0, "modes": [{"name": "Direct"}],
             "location": "I2C: i801 (/dev/i2c-1), address 0x30",
             "colors": [255]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();

        assert_eq!(result.config.devices.len(), 1);
        assert_eq!(
            result.config.devices[0].id,
            "smbus:SMBus PIIX4 adapter port 0 at 0b00:0x27"
        );
        assert_eq!(
            result.config.devices[0].colors,
            vec![Rgb::new(255, 0, 0), Rgb::new(0, 255, 0)]
        );
        assert_eq!(result.skipped.len(), 1);
    }

    fn settings_for(name: &str, choice: ModeChoice) -> (ModeInfo, ModeSettings) {
        let modes = mode_list();
        let mode = modes[find_mode(&modes, name).unwrap()].clone();
        let settings = mode.settings(&choice);

        (mode, settings)
    }

    #[test]
    fn the_mode_list_is_consistent_and_follows_openrgb() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "Static",
                "Rainbow",
                "Comet",
                "Heartbeat",
                "Spectrum Cycle",
                "Breathing",
                "Bounce",
                "Blink"
            ]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, (0..9).collect::<Vec<u32>>());

        // Direct: per-LED colours only
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        // Static: one colour of its own, no random colours, no speed
        assert_eq!(modes[1].flags, ModeFlags::MODE_SPECIFIC_COLOR);
        assert_eq!((modes[1].colors_min, modes[1].colors_max), (1, 1));
        assert_eq!(modes[1].defaults.colors, vec![Rgb::BLACK]);
        // Comet: speed, own colour or random, own colour first
        assert_eq!(
            modes[3].flags,
            ModeFlags::SPEED | ModeFlags::MODE_SPECIFIC_COLOR | ModeFlags::RANDOM_COLOR
        );
        assert_eq!(modes[3].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(
            (
                modes[3].speed_min,
                modes[3].speed_max,
                modes[3].defaults.speed
            ),
            (0x07D0, 0x0064, 0x07D0)
        );
        // Spectrum Cycle: speed only
        assert_eq!(modes[5].flags, ModeFlags::SPEED);
        assert_eq!(
            (
                modes[5].speed_min,
                modes[5].speed_max,
                modes[5].defaults.speed
            ),
            (0x05DC, 0x00FA, 0x05DC)
        );
        assert_eq!(modes[5].defaults.color_mode, ColorMode::None);
        // Blink uses its own fastest timer
        assert_eq!(modes[8].speed_max, 0x01F4);
        // nothing in these modes is saved by the firmware
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn static_writes_the_effect_colour() {
        let (mode, settings) = settings_for(
            "Static",
            ModeChoice {
                colors: Some(vec![Rgb::new(1, 2, 3)]),
                ..ModeChoice::new("Static")
            },
        );

        assert_eq!(
            update_mode_writes(mode.value, &settings),
            vec![
                (0xE1, 0x01),
                (0xE4, 0x09),
                (0xE1, 0x02),
                (0xE1, 0x03),
                (0xE1, 0x01),
                (0xEC, 1),
                (0xED, 2),
                (0xEE, 3),
                (0xDD, 0x64),
                (0xE1, 0x02),
                (0xE1, 0x03),
            ]
        );
    }

    #[test]
    fn speed_modes_split_the_timer_into_bytes() {
        let (mode, settings) = settings_for(
            "Rainbow",
            ModeChoice {
                speed: Some(0x0123),
                ..ModeChoice::new("Rainbow")
            },
        );

        // no colour of its own: nothing after the apply
        assert_eq!(
            update_mode_writes(mode.value, &settings),
            vec![
                (0xE1, 0x01),
                (0xE3, 0x05),
                (0xD1, 0x01),
                (0xD2, 0x23),
                (0xE1, 0x02),
                (0xE1, 0x03),
            ]
        );

        let (mode, settings) = settings_for("Spectrum Cycle", ModeChoice::new("Spectrum Cycle"));
        assert_eq!(
            update_mode_writes(mode.value, &settings),
            vec![
                (0xE1, 0x01),
                (0xE3, 0x04),
                (0xD3, 0x05),
                (0xD4, 0xDC),
                (0xD5, 0x05),
                (0xD6, 0xDC),
                (0xE1, 0x02),
                (0xE1, 0x03),
            ]
        );
    }

    #[test]
    fn random_colours_use_the_random_mode_register() {
        let (mode, mut settings) = settings_for(
            "Breathing",
            ModeChoice {
                color_mode: Some(ColorMode::Random),
                speed: Some(0x0100),
                ..ModeChoice::new("Breathing")
            },
        );

        assert_eq!(settings.color_mode, ColorMode::Random);
        // random: E3, and no effect colour afterwards
        assert_eq!(
            update_mode_writes(mode.value, &settings),
            vec![
                (0xE1, 0x01),
                (0xE3, 0x03),
                (0xD7, 0x01),
                (0xD8, 0x00),
                (0xD9, 0x01),
                (0xDA, 0x00),
                (0xDB, 0x00),
                (0xDC, 0x00),
                (0xE1, 0x02),
                (0xE1, 0x03),
            ]
        );

        // the same mode with its own colour uses E4 and sets the colour
        settings.color_mode = ColorMode::ModeSpecific;
        settings.colors = vec![Rgb::new(9, 8, 7)];
        let writes = update_mode_writes(mode.value, &settings);
        assert_eq!(writes[1], (0xE4, 0x03));
        assert_eq!(writes[10], (0xE1, 0x01));
        assert_eq!(&writes[11..14], &[(0xEC, 9), (0xED, 8), (0xEE, 7)]);
    }

    #[test]
    fn heartbeat_and_blink_use_fixed_secondary_timers() {
        assert_eq!(
            mode_writes(MODE_VALUE_HEARTBEAT, false, 0x07D0),
            vec![
                (0xE1, 0x01),
                (0xE4, 0x07),
                (0xDB, 0x07),
                (0xDC, 0xD0),
                (0xD3, 0x07),
                (0xD4, 0xD0),
                (0xEA, 0x03),
                (0xEB, 0xE8),
                (0xE1, 0x02),
                (0xE1, 0x03),
            ]
        );
        assert_eq!(
            mode_writes(MODE_VALUE_BLINK, true, 0x01F4),
            vec![
                (0xE1, 0x01),
                (0xE3, 0x06),
                (0xDB, 0x01),
                (0xDC, 0xF4),
                (0xD3, 0x07),
                (0xD4, 0xD4),
                (0xE1, 0x02),
                (0xE1, 0x03),
            ]
        );
        assert_eq!(
            mode_writes(MODE_VALUE_BOUNCE, false, 0x0064),
            vec![
                (0xE1, 0x01),
                (0xE4, 0x02),
                (0xD1, 0x00),
                (0xD2, 0x64),
                (0xE1, 0x02),
                (0xE1, 0x03),
            ]
        );
        assert_eq!(
            mode_writes(MODE_VALUE_COMET, false, 0x0064)[1],
            (0xE4, 0x08)
        );
    }

    #[test]
    fn mode_writes_stay_off_the_save_path() {
        // only the registers OpenRGB's SetMode / SetEffectColor touch
        for mode in mode_list().iter().skip(1) {
            let settings = mode.defaults.clone();

            for (register, _) in update_mode_writes(mode.value, &settings) {
                assert!(
                    matches!(register, 0xD1..=0xDD | 0xE1 | 0xE3 | 0xE4 | 0xEA..=0xEE),
                    "unexpected register {register:#04x} in {}",
                    mode.name
                );
            }
        }
    }
}
