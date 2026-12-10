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
//! word write of 0x01FF to register 0x17 applies everything. The effect
//! modes of OpenRGB (pulse, flashing, colour cycle, the digital waves) are
//! not ported; they need a running host to animate.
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

const MODE_STATIC: u8 = 0x04;
const BRIGHTNESS_MAX: u8 = 0x64;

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

    /// `SetLEDEffect` for the static mode.
    fn set_static(&mut self, slot: usize, color: Rgb) {
        let row = &mut self.data[slot];

        row[IDX_MODE] = MODE_STATIC;
        row[IDX_RED] = color.r;
        row[IDX_GREEN] = color.g;
        row[IDX_BLUE] = color.b;
        row[IDX_BRIGHTNESS] = BRIGHTNESS_MAX;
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

/// What `DeviceUpdateLEDs` does in Direct mode: every slot in turn, then
/// the apply sequence.
fn write_colors(port: &mut impl Port, slots: &mut Slots, colors: &[Rgb]) -> io::Result<()> {
    for slot in 0..SLOT_COUNT {
        let color = colors.get(slot).copied().unwrap_or(Rgb::BLACK);

        slots.set_static(slot, color);

        let (register, bytes) = slots.block(slot);
        port.write_block_data(ADDRESS, register, &bytes)?;
    }

    apply(port)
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
        slots.set_static(2, Rgb::new(0x11, 0x22, 0x33));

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
        slots.set_static(2, Rgb::new(1, 2, 3));
        slots.set_static(3, Rgb::new(4, 5, 6));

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
}
