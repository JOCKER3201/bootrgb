// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Gigabyte Aorus RGB Fusion 2 motherboards with an SMBus lighting
//! controller (the pre-IT5711 boards: B450/X470/X399/X299/Z370/B360 AORUS
//! generation).
//!
//! Ported from OpenRGB 1.1 `Controllers/GigabyteRGBFusion2SMBusController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection, as OpenRGB's `DetectGigabyteRGBFusion2SMBusControllers`:
//!
//! 1. The DMI board vendor is `Gigabyte Technology Co., Ltd.` and the DMI
//!    board name is on OpenRGB's default `SupportedDevices` list (the 21
//!    boards below). OpenRGB lets the user extend that list in its
//!    settings file; bootrgb has no such setting yet.
//! 2. For every SMBus adapter of `IF_MOBO_SMBUS` whose PCI subsystem
//!    vendor is Gigabyte (0x1458) and whose name does not contain `dmdc`,
//!    an SMBus "quick write" to 0x68 must be acknowledged.
//!
//! The quick write is the only detection transfer (it carries no data and
//! is OpenRGB's own presence test). In a dry run it is skipped and the
//! board name plus the adapter ids are taken as the evidence instead, like
//! the Patriot Viper driver does.
//!
//! The controller has ten "slots" of 16 bytes (mode, brightness, colour,
//! timers, options); every slot is one LED zone. As in OpenRGB, colours
//! are written in the static mode (0x04, brightness 0x64): each slot update
//! sends the 32-byte pair of slots it belongs to to the register
//! `0x20 + 2 * (slot / 2)` (OpenRGB's addressing, kept as is), and one
//! word write of 0x01FF to register 0x17 applies everything.
//!
//! Lighting modes: OpenRGB's twelve modes (Direct, Pulse, Flashing, Color
//! Cycle, Digital Wave, Digital A to G) are all per-slot effects of the
//! same slot table. OpenRGB's `DeviceUpdateMode()` is empty and a mode is
//! applied by `DeviceUpdateLEDs()`, which writes every slot with the active
//! mode's value, speed and brightness (`SetLEDEffect`) and then applies;
//! `set_mode` does exactly that with the per-LED colours it is given. The
//! mode-dependent timer and option bytes are written as OpenRGB writes
//! them (with its `unsigned char` truncation); bytes a mode does not touch
//! keep what was sent last, as in OpenRGB. `set_colors` (Direct) is the
//! exception: it starts from zeroed slots like the first write on a freshly
//! detected board, so the timer and option bytes of an earlier effect do
//! not stay next to the static mode (a small deviation from OpenRGB, which
//! keeps them) and the colours end any effect in the same way in every
//! process. There are no zone modes.
//!
//! Nothing is saved to the board: the protocol has no save command and
//! none is sent.
//!
//! OpenRGB names four of the ten slots `???`; they are called `Unknown
//! slot N` here so that zone names stay unique.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, Adapter, Bus, SharedBus};

const DRIVER_NAME: &str = "gigabyte_fusion2_smbus";
const VENDOR: &str = "Gigabyte";
const DMI_VENDOR: &str = "Gigabyte Technology Co., Ltd.";
const OPENRGB_DESCRIPTION: &str = "RGB Fusion 2 SMBus";
const GIGABYTE_SUBSYSTEM_VENDOR: u16 = 0x1458;

const ADDRESS: u8 = 0x68;

/// Number of 16-byte slots the protocol supports.
const SLOT_COUNT: usize = 10;
const SLOT_LEN: usize = 16;

const LED_START_REGISTER: u8 = 0x20;
const APPLY_REGISTER: u8 = 0x17;
const APPLY_ACTION: u16 = 0x01FF;

const IDX_MODE: usize = 0x01;
const IDX_BRIGHTNESS: usize = 0x02;
const IDX_BLUE: usize = 0x04;
const IDX_GREEN: usize = 0x05;
const IDX_RED: usize = 0x06;
const TIMER_1_LSB: usize = 0x08;
const TIMER_1_MSB: usize = 0x09;
const TIMER_2_LSB: usize = 0x0A;
const TIMER_2_MSB: usize = 0x0B;
const TIMER_3_LSB: usize = 0x0C;
const TIMER_3_MSB: usize = 0x0D;
const IDX_OPT_1: usize = 0x0E;
const IDX_OPT_2: usize = 0x0F;

const MODE_PULSE: u8 = 0x01;
const MODE_COLOR_CYCLE: u8 = 0x03;
const MODE_STATIC: u8 = 0x04;
const MODE_FLASHING: u8 = 0x05;
const MODE_DIGITAL_WAVE: u8 = 0x0A;
const MODE_DIGITAL_A: u8 = 0x0B;
const MODE_DIGITAL_B: u8 = 0x0C;
const MODE_DIGITAL_C: u8 = 0x0D;
const MODE_DIGITAL_D: u8 = 0x0F;
const MODE_DIGITAL_E: u8 = 0x10;
const MODE_DIGITAL_F: u8 = 0x11;
const MODE_DIGITAL_G: u8 = 0x12;

const BRIGHTNESS_MAX: u8 = 0x64;

const SPEED_FAST: u32 = 0x01;
const SPEED_NORMAL: u32 = 0x02;
const SPEED_SLOW: u32 = 0x04;
const DIGITAL_SPEED: u32 = 0x91;
const DIGITAL_SPEED_MIN: u32 = 0xE6;
const DIGITAL_SPEED_MAX: u32 = 0x32;
const MODE_BRIGHTNESS_MIN: u32 = 0x0F;
const MODE_BRIGHTNESS_MAX: u32 = 0x64;

/// OpenRGB's default `SupportedDevices` (DMI board names).
const BOARDS: [&str; 21] = [
    "B450 AORUS ELITE",
    "B450 AORUS ELITE V2",
    "B450 AORUS M",
    "B450 AORUS PRO WIFI-CF",
    "B450 AORUS PRO-CF",
    "B450 AORUS PRO-CF4",
    "B450 I AORUS PRO WIFI-CF",
    "B450M DS3H-CF",
    "X299 DESIGNARE EX-CF",
    "X399 AORUS XTREME-CF",
    "X399 DESIGNARE EX-CF",
    "X470 AORUS GAMING 5 WIFI",
    "X470 AORUS GAMING 5 WIFI-CF",
    "X470 AORUS GAMING 7 WIFI-CF",
    "X470 AORUS GAMING 7 WIFI-50-CF",
    "X470 AORUS ULTRA GAMING",
    "X470 AORUS ULTRA GAMING-CF",
    "B360M AORUS Gaming 3-CF",
    "B360 AORUS GAMING 3 WIFI-CF",
    "Z370 AORUS Gaming 5-CF",
    "Z370 AORUS Ultra Gaming-CF",
];

/// Zone names by slot (`rgb_fusion_zone_names`).
const ZONE_NAMES: [&str; SLOT_COUNT] = [
    "CPU",
    "Unknown slot 1",
    "Motherboard Logo",
    "Case Rear",
    "Case",
    "Unknown slot 5",
    "Unknown slot 6",
    "ARGB Header 1",
    "ARGB Header 2",
    "Unknown slot 9",
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Fusion2Smbus)]
}

/// The SMBus operations this driver needs, so the protocol code can be
/// exercised against a recording bus in the tests.
trait Port {
    fn write_block_data(&mut self, address: u8, command: u8, bytes: &[u8]) -> io::Result<()>;
    fn write_word_data(&mut self, address: u8, command: u8, value: u16) -> io::Result<()>;
}

impl Port for Bus {
    fn write_block_data(&mut self, address: u8, command: u8, bytes: &[u8]) -> io::Result<()> {
        Bus::write_block_data(self, address, command, bytes)
    }

    fn write_word_data(&mut self, address: u8, command: u8, value: u16) -> io::Result<()> {
        Bus::write_word_data(self, address, command, value)
    }
}

/// The 160 bytes of slot state OpenRGB keeps (`led_data`). The controller
/// cannot be read back, so unchanged bytes are whatever was sent last.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Slots {
    data: [[u8; SLOT_LEN]; SLOT_COUNT],
}

impl Slots {
    fn new() -> Slots {
        Slots {
            data: [[0; SLOT_LEN]; SLOT_COUNT],
        }
    }

    /// `SetLEDEffect`: the slot's bytes for `mode` (the colour, the
    /// brightness and the timers and options the mode uses).
    fn set_effect(&mut self, slot: usize, mode: u8, brightness: u32, speed: u32, color: Rgb) {
        let row = &mut self.data[slot];
        // OpenRGB computes with unsigned ints and stores into unsigned
        // chars, so every value wraps to its low byte
        let byte = |value: u32| value as u8;

        row[IDX_MODE] = mode;
        row[IDX_RED] = color.r;
        row[IDX_GREEN] = color.g;
        row[IDX_BLUE] = color.b;
        row[IDX_BRIGHTNESS] = BRIGHTNESS_MAX;

        match mode {
            MODE_PULSE => {
                // Timer 1: on time, timer 2: off time
                row[TIMER_1_LSB] = byte(0x20u32.wrapping_mul(speed));
                row[TIMER_1_MSB] = byte(0x03u32.wrapping_mul(speed));
                row[TIMER_2_LSB] = byte(0x20u32.wrapping_mul(speed));
                row[TIMER_2_MSB] = byte(0x03u32.wrapping_mul(speed));
            }
            MODE_DIGITAL_WAVE => {
                row[TIMER_1_LSB] = byte(speed);
                row[TIMER_1_MSB] = 0x00;
                row[IDX_BRIGHTNESS] = byte(brightness);
            }
            MODE_DIGITAL_A => {
                row[TIMER_1_LSB] = byte(speed);
                row[TIMER_1_MSB] = 0x00;
                row[IDX_OPT_1] = 0x01;
            }
            MODE_DIGITAL_B => {
                row[TIMER_1_LSB] = byte(speed);
                row[TIMER_1_MSB] = 0x00;
                // Light trail length
                row[IDX_OPT_1] = byte(0x05u32.wrapping_sub(speed / 60));
            }
            MODE_DIGITAL_C => {
                row[TIMER_1_LSB] = byte(speed);
                row[TIMER_1_MSB] = 0x00;
                row[IDX_OPT_1] = 0x04;
            }
            MODE_DIGITAL_D | MODE_DIGITAL_F | MODE_DIGITAL_G => {
                row[TIMER_1_LSB] = byte(speed);
                row[TIMER_1_MSB] = 0x00;
                row[IDX_OPT_1] = 0x04;
                row[IDX_BRIGHTNESS] = byte(brightness);
            }
            MODE_DIGITAL_E => {
                row[TIMER_1_LSB] = byte(speed);
                row[TIMER_1_MSB] = 0x00;
                row[IDX_OPT_1] = byte(0x05u32.wrapping_sub(speed / 50));
            }
            MODE_COLOR_CYCLE => {
                // Timer 1: cycle time; option 1: number of colours to cycle
                // through; option 2: cycle only (0) or cycle and pulse (1)
                row[TIMER_1_LSB] = 0x00;
                row[TIMER_1_MSB] = byte(0x03u32.wrapping_mul(speed));
                row[IDX_OPT_1] = 0x07;
                row[IDX_OPT_2] = 0x00;
                row[IDX_BRIGHTNESS] = byte(brightness);
            }
            MODE_FLASHING => {
                // Timer 1: on time, timer 2: interval, timer 3: cycle time
                row[TIMER_1_LSB] = 0x64;
                row[TIMER_1_MSB] = 0x00;
                row[TIMER_2_LSB] = 0xC8;
                row[TIMER_2_MSB] = 0x00;
                row[TIMER_3_LSB] = 0xD0;
                row[TIMER_3_MSB] = 0x07;
                // Number of flashes
                row[IDX_OPT_1] = byte(speed);
            }
            _ => {}
        }
    }

    /// `WriteLED`: the register and the 32 bytes (the even slot of the pair
    /// and the one after it) sent when `slot` changes. The register is
    /// `0x20 + 2 * (slot / 2)`, exactly as OpenRGB computes it.
    fn block(&self, slot: usize) -> (u8, [u8; 2 * SLOT_LEN]) {
        let register = LED_START_REGISTER + 2 * (slot / 2) as u8;
        let first = slot & !1;
        let mut bytes = [0u8; 2 * SLOT_LEN];

        bytes[..SLOT_LEN].copy_from_slice(&self.data[first]);
        bytes[SLOT_LEN..].copy_from_slice(&self.data[first + 1]);

        (register, bytes)
    }
}

/// `Apply`: the terminating sequence 0x01FF in register 0x17.
fn apply(port: &mut impl Port) -> io::Result<()> {
    port.write_word_data(ADDRESS, APPLY_REGISTER, APPLY_ACTION)
}

/// What `DeviceUpdateLEDs` does: every slot in turn with the active mode's
/// effect, then the apply sequence.
fn write_effect(
    port: &mut impl Port,
    slots: &mut Slots,
    mode: u8,
    brightness: u32,
    speed: u32,
    colors: &[Rgb],
) -> io::Result<()> {
    for slot in 0..SLOT_COUNT {
        let color = colors.get(slot).copied().unwrap_or(Rgb::BLACK);

        slots.set_effect(slot, mode, brightness, speed, color);

        let (register, bytes) = slots.block(slot);
        port.write_block_data(ADDRESS, register, &bytes)?;
    }

    apply(port)
}

/// Direct mode: the static effect on every slot. The slots start from
/// zero, as on a freshly detected board: the timer and option bytes an
/// effect left behind (the static effect does not touch them) must not
/// reach the board next to the static mode, and the traffic is the same
/// whatever ran before.
fn write_colors(port: &mut impl Port, slots: &mut Slots, colors: &[Rgb]) -> io::Result<()> {
    *slots = Slots::new();
    write_effect(port, slots, MODE_STATIC, 0, 0, colors)
}

/// OpenRGB's mode list (`RGBController_RGBFusion2SMBus`); every mode takes
/// per-LED colours.
fn mode_list() -> Vec<ModeInfo> {
    let per_led =
        |name: &str, value: u8| ModeInfo::new(name, u32::from(value)).with_per_led_colors();
    let brightness = |mode: ModeInfo| {
        mode.with_brightness(
            MODE_BRIGHTNESS_MIN,
            MODE_BRIGHTNESS_MAX,
            MODE_BRIGHTNESS_MAX,
        )
    };

    vec![
        per_led("Direct", MODE_STATIC),
        per_led("Pulse", MODE_PULSE).with_speed(SPEED_SLOW, SPEED_FAST, SPEED_NORMAL),
        per_led("Flashing", MODE_FLASHING).with_speed(0x01, 0x04, 0x02),
        brightness(per_led("Color Cycle", MODE_COLOR_CYCLE).with_speed(
            SPEED_SLOW,
            SPEED_FAST,
            SPEED_NORMAL,
        )),
        brightness(per_led("Digital Wave", MODE_DIGITAL_WAVE).with_speed(0xFF, 0x49, 0xC1)),
        per_led("Digital A", MODE_DIGITAL_A).with_speed(
            DIGITAL_SPEED_MIN,
            DIGITAL_SPEED_MAX,
            DIGITAL_SPEED,
        ),
        per_led("Digital B", MODE_DIGITAL_B).with_speed(0xF0, 0x3C, 0xA0),
        per_led("Digital C", MODE_DIGITAL_C).with_speed(
            DIGITAL_SPEED_MIN,
            DIGITAL_SPEED_MAX,
            DIGITAL_SPEED,
        ),
        brightness(per_led("Digital D", MODE_DIGITAL_D).with_speed(
            DIGITAL_SPEED_MIN,
            DIGITAL_SPEED_MAX,
            DIGITAL_SPEED,
        )),
        per_led("Digital E", MODE_DIGITAL_E).with_speed(0x96, DIGITAL_SPEED_MAX, 0x6E),
        brightness(per_led("Digital F", MODE_DIGITAL_F).with_speed(
            DIGITAL_SPEED_MIN,
            DIGITAL_SPEED_MAX,
            DIGITAL_SPEED,
        )),
        brightness(per_led("Digital G", MODE_DIGITAL_G).with_speed(0x8C, 0x46, 0x6E)),
    ]
}

struct Fusion2SmbusDevice {
    info: DeviceInfo,
    bus: SharedBus,
    slots: Slots,
}

impl Device for Fusion2SmbusDevice {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let mut bus = smbus::lock(&self.bus);

        write_colors(&mut *bus, &mut self.slots, colors)
            .map_err(|err| Error::io(format!("{}: writing colours", self.info.name), err))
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
            .ok_or_else(|| Error::unsupported(format!("{}: no mode {index}", self.info.name)))?;
        let mut bus = smbus::lock(&self.bus);

        // Direct is `set_colors`: its brightness and speed are not
        // parameters
        let written = if mode.value == u32::from(MODE_STATIC) {
            write_colors(&mut *bus, &mut self.slots, colors)
        } else {
            write_effect(
                &mut *bus,
                &mut self.slots,
                mode.value as u8,
                settings.brightness,
                settings.speed,
                colors,
            )
        };

        written.map_err(|err| {
            Error::io(
                format!("{}: setting mode {}", self.info.name, mode.name),
                err,
            )
        })
    }
}

/// Board checks of `DetectGigabyteRGBFusion2SMBusControllers`.
fn is_supported_board(vendor: &str, board: &str) -> bool {
    vendor == DMI_VENDOR && BOARDS.contains(&board)
}

/// Adapter checks: `IF_MOBO_SMBUS`, Gigabyte subsystem vendor, no `dmdc`.
fn is_candidate_adapter(adapter: &Adapter) -> bool {
    adapter.info.is_mobo_smbus()
        && adapter.info.pci_subsystem_vendor == GIGABYTE_SUBSYSTEM_VENDOR
        && !adapter.info.name.contains("dmdc")
}

struct Fusion2Smbus;

impl Driver for Fusion2Smbus {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let board = ctx.dmi().board_name.clone();

        if !is_supported_board(&ctx.dmi().board_vendor, &board) {
            return Vec::new();
        }

        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for adapter in adapters
            .iter()
            .filter(|adapter| is_candidate_adapter(adapter))
        {
            // OpenRGB's presence test: a quick write must be acknowledged
            if !ctx.dry_run {
                let acknowledged = smbus::lock(&adapter.bus).write_quick(ADDRESS, false);

                if let Err(err) = acknowledged {
                    ctx.log(format!(
                        "{}: nothing answers on 0x{ADDRESS:02x}: {err}",
                        adapter.info.name
                    ));
                    continue;
                }
            }

            if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
                continue;
            }

            let info = DeviceInfo {
                id: id::smbus(&adapter.info, ADDRESS),
                name: board.clone(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Motherboard,
                location: format!(
                    "{} ({}), address 0x{ADDRESS:02x}",
                    adapter.info.dev_path.display(),
                    adapter.info.name
                ),
                driver: DRIVER_NAME.to_string(),
                zones: ZONE_NAMES
                    .iter()
                    .map(|name| ZoneInfo::fixed(*name, 1))
                    .collect(),
            };

            devices.push(Box::new(Fusion2SmbusDevice {
                info,
                bus: adapter.bus.clone(),
                slots: Slots::new(),
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.description != OPENRGB_DESCRIPTION {
            return None;
        }

        let adapter = location_adapter(&controller.location)?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            format!("smbus:{adapter}:0x{ADDRESS:02x}"),
            controller.name.clone(),
            colors,
        ))
    }
}

/// The adapter name of this controller's location, `I2C: <adapter name>,
/// address 0x68` (this OpenRGB controller leaves out the `/dev/i2c-N` part
/// other SMBus controllers have; both forms are accepted).
fn location_adapter(location: &str) -> Option<String> {
    let rest = location.strip_prefix("I2C: ")?;
    let (adapter, address) = rest.rsplit_once(", address 0x")?;

    if u8::from_str_radix(address.trim(), 16).ok()? != ADDRESS {
        return None;
    }

    let adapter = adapter
        .split(" (/dev/")
        .next()
        .unwrap_or(adapter)
        .split_whitespace()
        .collect::<Vec<&str>>()
        .join(" ");

    (!adapter.is_empty()).then_some(adapter)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeChoice};

    #[derive(Default)]
    struct Recorder {
        blocks: Vec<(u8, u8, Vec<u8>)>,
        words: Vec<(u8, u8, u16)>,
        fail_blocks: bool,
    }

    impl Port for Recorder {
        fn write_block_data(&mut self, address: u8, command: u8, bytes: &[u8]) -> io::Result<()> {
            if self.fail_blocks {
                return Err(io::Error::from(io::ErrorKind::BrokenPipe));
            }

            self.blocks.push((address, command, bytes.to_vec()));
            Ok(())
        }

        fn write_word_data(&mut self, address: u8, command: u8, value: u16) -> io::Result<()> {
            self.words.push((address, command, value));
            Ok(())
        }
    }

    #[test]
    fn board_list_matches_openrgb() {
        assert_eq!(BOARDS.len(), 21);
        assert!(is_supported_board(DMI_VENDOR, "X470 AORUS ULTRA GAMING"));
        assert!(is_supported_board(DMI_VENDOR, "Z370 AORUS Ultra Gaming-CF"));
        assert!(!is_supported_board(DMI_VENDOR, "X870 AORUS ELITE WIFI7"));
        assert!(!is_supported_board("ASUSTeK COMPUTER INC.", "B450 AORUS M"));
        assert!(!is_supported_board(DMI_VENDOR, "b450 aorus m"));
    }

    #[test]
    fn static_slot_layout() {
        let mut slots = Slots::new();
        slots.set_effect(2, MODE_STATIC, 0, 0, Rgb::new(0x11, 0x22, 0x33));

        let row = slots.data[2];
        assert_eq!(row[IDX_MODE], 0x04);
        assert_eq!(row[IDX_BRIGHTNESS], 0x64);
        assert_eq!(row[IDX_BLUE], 0x33);
        assert_eq!(row[IDX_GREEN], 0x22);
        assert_eq!(row[IDX_RED], 0x11);
        assert_eq!(row[0], 0);
        assert_eq!(row[7], 0);
        assert_eq!(&row[8..], &[0; 8]);
    }

    #[test]
    fn write_register_follows_openrgb() {
        let slots = Slots::new();

        let registers: Vec<u8> = (0..SLOT_COUNT).map(|slot| slots.block(slot).0).collect();
        assert_eq!(
            registers,
            [0x20, 0x20, 0x22, 0x22, 0x24, 0x24, 0x26, 0x26, 0x28, 0x28]
        );
    }

    #[test]
    fn odd_slot_writes_the_pair_it_belongs_to() {
        let mut slots = Slots::new();
        slots.set_effect(2, MODE_STATIC, 0, 0, Rgb::new(1, 2, 3));
        slots.set_effect(3, MODE_STATIC, 0, 0, Rgb::new(4, 5, 6));

        let (register, bytes) = slots.block(3);
        assert_eq!(register, 0x22);
        assert_eq!(bytes.len(), 32);
        assert_eq!(&bytes[..SLOT_LEN], &slots.data[2]);
        assert_eq!(&bytes[SLOT_LEN..], &slots.data[3]);
        assert_eq!(slots.block(2), (register, bytes));
    }

    #[test]
    fn writes_every_slot_then_applies() {
        let mut port = Recorder::default();
        let mut slots = Slots::new();
        let colors: Vec<Rgb> = (0..SLOT_COUNT as u8)
            .map(|i| Rgb::new(i, 0, 255 - i))
            .collect();

        write_colors(&mut port, &mut slots, &colors).unwrap();

        assert_eq!(port.blocks.len(), SLOT_COUNT);
        assert!(port
            .blocks
            .iter()
            .all(|(address, _, _)| *address == ADDRESS));
        assert!(port.blocks.iter().all(|(_, _, bytes)| bytes.len() == 32));
        assert_eq!(port.words, [(0x68, 0x17, 0x01FF)]);

        // The write of slot 3 (second of its pair) carries both slots
        let (_, register, bytes) = &port.blocks[3];
        assert_eq!(*register, 0x22);
        assert_eq!(bytes[IDX_RED], 2);
        assert_eq!(bytes[SLOT_LEN + IDX_RED], 3);
        assert_eq!(bytes[SLOT_LEN + IDX_BLUE], 252);

        // The write of slot 2 still has the old (black) slot 3
        let (_, _, early) = &port.blocks[2];
        assert_eq!(early[SLOT_LEN + IDX_MODE], 0);
    }

    #[test]
    fn set_colors_after_mode_matches_a_fresh_device() {
        let colors: Vec<Rgb> = (0..SLOT_COUNT as u8)
            .map(|i| Rgb::new(i, 0x40, 255 - i))
            .collect();
        let mut fresh = Recorder::default();
        write_colors(&mut fresh, &mut Slots::new(), &colors).unwrap();

        // The Device impl drives these two functions on a real bus, which
        // a test cannot stand in for; the slots are the device's state
        for mode in mode_list().into_iter().skip(1) {
            let mut port = Recorder::default();
            let mut slots = Slots::new();

            write_colors(&mut port, &mut slots, &colors).unwrap();
            write_effect(
                &mut port,
                &mut slots,
                mode.value as u8,
                mode.defaults.brightness,
                mode.defaults.speed,
                &colors,
            )
            .unwrap();

            let before = (port.blocks.len(), port.words.len());
            write_colors(&mut port, &mut slots, &colors).unwrap();

            assert_eq!(port.blocks[before.0..], fresh.blocks[..], "{}", mode.name);
            assert_eq!(port.words[before.1..], fresh.words[..], "{}", mode.name);
            // Static on every slot, no timer or option bytes of the effect
            assert!(slots.data.iter().all(|row| row[IDX_MODE] == MODE_STATIC
                && row[TIMER_1_LSB..=IDX_OPT_2].iter().all(|&byte| byte == 0)));
        }
    }

    #[test]
    fn missing_colours_are_black() {
        let mut port = Recorder::default();
        let mut slots = Slots::new();

        write_colors(&mut port, &mut slots, &[Rgb::WHITE]).unwrap();

        assert_eq!(slots.data[0][IDX_RED], 255);
        assert_eq!(slots.data[9][IDX_RED], 0);
        assert_eq!(slots.data[9][IDX_MODE], MODE_STATIC);
    }

    #[test]
    fn transfer_errors_stop_the_sequence() {
        let mut port = Recorder {
            fail_blocks: true,
            ..Recorder::default()
        };
        let mut slots = Slots::new();

        assert!(write_colors(&mut port, &mut slots, &[Rgb::WHITE]).is_err());
        assert!(port.words.is_empty());
    }

    #[test]
    fn zones_are_ten_single_led_slots() {
        assert_eq!(ZONE_NAMES.len(), SLOT_COUNT);
        assert_eq!(ZONE_NAMES[0], "CPU");
        assert_eq!(ZONE_NAMES[2], "Motherboard Logo");
        assert_eq!(ZONE_NAMES[7], "ARGB Header 1");

        let mut names: Vec<&str> = ZONE_NAMES.to_vec();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), SLOT_COUNT);
    }

    #[test]
    fn parses_openrgb_locations() {
        assert_eq!(
            location_adapter("I2C: SMBus PIIX4 adapter port 0 at 0b00, address 0x68"),
            Some("SMBus PIIX4 adapter port 0 at 0b00".to_string())
        );
        assert_eq!(
            location_adapter(
                "I2C: SMBus PIIX4 adapter port 0 at 0b00\n (/dev/i2c-0), address 0x68"
            ),
            Some("SMBus PIIX4 adapter port 0 at 0b00".to_string())
        );
        assert_eq!(location_adapter("I2C: x, address 0x71"), None);
        assert_eq!(location_adapter("HID: /dev/hidraw3"), None);
    }

    #[test]
    fn imports_a_profile_controller() {
        let controller = OpenRgbController {
            name: "B450 AORUS ELITE".to_string(),
            vendor: "Gigabyte".to_string(),
            description: "RGB Fusion 2 SMBus".to_string(),
            location: "I2C: SMBus PIIX4 adapter port 0 at 0b00, address 0x68".to_string(),
            colors: vec![Rgb::new(1, 2, 3); SLOT_COUNT],
            ..OpenRgbController::default()
        };

        let config = Fusion2Smbus.import_openrgb(&controller).unwrap();
        assert_eq!(config.id, "smbus:SMBus PIIX4 adapter port 0 at 0b00:0x68");
        assert_eq!(config.name, "B450 AORUS ELITE");
        assert_eq!(config.colors.len(), SLOT_COUNT);

        let other = OpenRgbController {
            description: "Something else".to_string(),
            ..controller
        };
        assert!(Fusion2Smbus.import_openrgb(&other).is_none());
    }

    fn effect_row(mode: &str, choice: ModeChoice, color: Rgb) -> [u8; SLOT_LEN] {
        let modes = mode_list();
        let index = crate::mode::find_mode(&modes, mode).unwrap();
        let settings = modes[index].settings(&choice);
        let mut port = Recorder::default();
        let mut slots = Slots::new();

        write_effect(
            &mut port,
            &mut slots,
            modes[index].value as u8,
            settings.brightness,
            settings.speed,
            &[color; SLOT_COUNT],
        )
        .unwrap();

        // The apply sequence comes last
        assert_eq!(port.words, [(0x68, 0x17, 0x01FF)]);
        assert_eq!(port.blocks.len(), SLOT_COUNT);
        slots.data[0]
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Direct",
                "Pulse",
                "Flashing",
                "Color Cycle",
                "Digital Wave",
                "Digital A",
                "Digital B",
                "Digital C",
                "Digital D",
                "Digital E",
                "Digital F",
                "Digital G"
            ]
        );
        assert_eq!(modes[0].value, 0x04);
        assert!(modes
            .iter()
            .all(|mode| mode.defaults.color_mode == ColorMode::PerLed));
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));

        let pulse = &modes[1];
        assert_eq!(
            (pulse.speed_min, pulse.speed_max, pulse.defaults.speed),
            (4, 1, 2)
        );
        assert!(!pulse.has_brightness());

        let wave = &modes[4];
        assert_eq!(wave.value, 0x0A);
        assert_eq!(
            (wave.speed_min, wave.speed_max, wave.defaults.speed),
            (0xFF, 0x49, 0xC1)
        );
        assert_eq!(
            (
                wave.brightness_min,
                wave.brightness_max,
                wave.defaults.brightness
            ),
            (0x0F, 0x64, 0x64)
        );
        assert!(modes[9].value == 0x10 && !modes[9].has_brightness());
        assert!(modes[11].value == 0x12 && modes[11].has_brightness());
    }

    #[test]
    fn direct_mode_equals_set_colors() {
        let colors: Vec<Rgb> = (0..SLOT_COUNT as u8).map(|i| Rgb::new(i, 9, 7)).collect();
        let mut direct = Recorder::default();
        let mut direct_slots = Slots::new();
        let mut plain = Recorder::default();
        let mut plain_slots = Slots::new();

        write_effect(&mut direct, &mut direct_slots, 0x04, 0, 0, &colors).unwrap();
        write_colors(&mut plain, &mut plain_slots, &colors).unwrap();

        assert_eq!(direct.blocks, plain.blocks);
        assert_eq!(direct.words, plain.words);
    }

    #[test]
    fn pulse_timers_scale_with_speed() {
        let row = effect_row(
            "Pulse",
            ModeChoice {
                speed: Some(4),
                ..ModeChoice::new("Pulse")
            },
            Rgb::new(1, 2, 3),
        );

        assert_eq!(row[IDX_MODE], 0x01);
        assert_eq!(row[IDX_BRIGHTNESS], 0x64);
        assert_eq!((row[IDX_RED], row[IDX_GREEN], row[IDX_BLUE]), (1, 2, 3));
        // 0x20 * 4 = 0x80 and 0x03 * 4 = 0x0C, on and off time
        assert_eq!(&row[TIMER_1_LSB..=TIMER_2_MSB], &[0x80, 0x0C, 0x80, 0x0C]);
    }

    #[test]
    fn color_cycle_uses_brightness() {
        let row = effect_row(
            "Color Cycle",
            ModeChoice {
                speed: Some(1),
                brightness: Some(0x30),
                ..ModeChoice::new("Color Cycle")
            },
            Rgb::WHITE,
        );

        assert_eq!(row[IDX_MODE], 0x03);
        assert_eq!(row[IDX_BRIGHTNESS], 0x30);
        assert_eq!(row[TIMER_1_LSB], 0);
        assert_eq!(row[TIMER_1_MSB], 3);
        assert_eq!(row[IDX_OPT_1], 7);
        assert_eq!(row[IDX_OPT_2], 0);
    }

    #[test]
    fn flashing_counts_flashes_with_speed() {
        let row = effect_row(
            "Flashing",
            ModeChoice {
                speed: Some(3),
                ..ModeChoice::new("Flashing")
            },
            Rgb::WHITE,
        );

        assert_eq!(row[IDX_MODE], 0x05);
        assert_eq!(row[IDX_BRIGHTNESS], 0x64);
        assert_eq!(
            &row[TIMER_1_LSB..=TIMER_3_MSB],
            &[0x64, 0, 0xC8, 0, 0xD0, 0x07]
        );
        assert_eq!(row[IDX_OPT_1], 3);
    }

    #[test]
    fn digital_modes_write_their_options() {
        let wave = effect_row("Digital Wave", ModeChoice::new("Digital Wave"), Rgb::WHITE);
        assert_eq!(wave[IDX_MODE], 0x0A);
        assert_eq!(wave[TIMER_1_LSB], 0xC1);
        assert_eq!(wave[IDX_BRIGHTNESS], 0x64);

        let a = effect_row("Digital A", ModeChoice::new("Digital A"), Rgb::WHITE);
        assert_eq!((a[TIMER_1_LSB], a[TIMER_1_MSB], a[IDX_OPT_1]), (0x91, 0, 1));
        assert_eq!(a[IDX_BRIGHTNESS], 0x64);

        // 5 - 0xA0 / 60 = 3
        let b = effect_row("Digital B", ModeChoice::new("Digital B"), Rgb::WHITE);
        assert_eq!((b[IDX_MODE], b[TIMER_1_LSB], b[IDX_OPT_1]), (0x0C, 0xA0, 3));

        let c = effect_row("Digital C", ModeChoice::new("Digital C"), Rgb::WHITE);
        assert_eq!((c[IDX_MODE], c[IDX_OPT_1]), (0x0D, 4));

        let d = effect_row(
            "Digital D",
            ModeChoice {
                brightness: Some(0x20),
                ..ModeChoice::new("Digital D")
            },
            Rgb::WHITE,
        );
        assert_eq!(
            (d[IDX_MODE], d[IDX_OPT_1], d[IDX_BRIGHTNESS]),
            (0x0F, 4, 0x20)
        );

        // 5 - 0x6E / 50 = 3
        let e = effect_row("Digital E", ModeChoice::new("Digital E"), Rgb::WHITE);
        assert_eq!((e[IDX_MODE], e[TIMER_1_LSB], e[IDX_OPT_1]), (0x10, 0x6E, 3));

        let f = effect_row("Digital F", ModeChoice::new("Digital F"), Rgb::WHITE);
        assert_eq!(
            (f[IDX_MODE], f[IDX_OPT_1], f[IDX_BRIGHTNESS]),
            (0x11, 4, 0x64)
        );

        let g = effect_row("Digital G", ModeChoice::new("Digital G"), Rgb::WHITE);
        assert_eq!(
            (g[IDX_MODE], g[TIMER_1_LSB], g[IDX_BRIGHTNESS]),
            (0x12, 0x6E, 0x64)
        );
    }

    #[test]
    fn per_led_colours_reach_their_slots() {
        let modes = mode_list();
        let settings = modes[1].settings(&ModeChoice::new("Pulse"));
        let mut port = Recorder::default();
        let mut slots = Slots::new();
        let colors: Vec<Rgb> = (0..SLOT_COUNT as u8).map(|i| Rgb::new(i, 0, 0)).collect();

        write_effect(
            &mut port,
            &mut slots,
            0x01,
            settings.brightness,
            settings.speed,
            &colors,
        )
        .unwrap();

        for slot in 0..SLOT_COUNT {
            assert_eq!(slots.data[slot][IDX_RED], slot as u8);
            assert_eq!(slots.data[slot][IDX_MODE], 0x01);
        }
        // The pair write of slot 3 carries both slots in Pulse mode
        let (_, register, bytes) = &port.blocks[3];
        assert_eq!(*register, 0x22);
        assert_eq!(bytes[IDX_MODE], 0x01);
        assert_eq!(bytes[SLOT_LEN + IDX_MODE], 0x01);
        assert_eq!(bytes[SLOT_LEN + IDX_RED], 3);
    }

    #[test]
    fn switching_modes_keeps_untouched_bytes() {
        let mut port = Recorder::default();
        let mut slots = Slots::new();

        write_effect(&mut port, &mut slots, MODE_FLASHING, 0, 3, &[Rgb::WHITE]).unwrap();
        write_effect(&mut port, &mut slots, MODE_PULSE, 0, 2, &[Rgb::WHITE]).unwrap();

        // Like OpenRGB, one effect does not clear what another one set
        assert_eq!(slots.data[0][IDX_MODE], MODE_PULSE);
        assert_eq!(slots.data[0][TIMER_3_MSB], 0x07);
        assert_eq!(slots.data[0][IDX_OPT_1], 3);

        // Direct (`set_colors`) starts from zeroed slots instead
        write_colors(&mut port, &mut slots, &[Rgb::WHITE]).unwrap();
        assert_eq!(slots.data[0][IDX_MODE], MODE_STATIC);
        assert_eq!(slots.data[0][TIMER_3_MSB], 0);
        assert_eq!(slots.data[0][IDX_OPT_1], 0);
    }
}
