// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Gigabyte Aorus RGB Fusion 2 DRAM over SMBus.
//!
//! Ported from OpenRGB 1.1 `Controllers/GigabyteRGBFusion2DRAMController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB).
//!
//! Detection, on every DRAM SMBus (`IF_DRAM_SMBUS`), at address 0x67 only:
//!
//! 1. SMBus "quick write" to 0x67; the address must acknowledge.
//! 2. Write 0x01 to register 0xE1 (OpenRGB's identification handshake).
//! 3. Word register 0xED must read 0x3282 and word register 0xEB must read
//!    0x0800.
//!
//! Step 2 is a write, but OpenRGB needs it before the identification
//! registers can be read. In a dry run steps 2 and 3 are skipped, so a
//! dry run only logs that something acknowledges on 0x67 and never
//! identifies the module; run without `--dry-run` to detect it.
//!
//! The module has six LEDs and no direct mode of its own. As in OpenRGB,
//! per-LED colours use the pulse effect set up so that it does not pulse:
//! one packet per LED (enable mask `1 << led`, mode 2, brightness 100, the
//! colour, and the fixed bytes 16, 22, 29, 30), followed by the apply
//! command. After the first packet only bytes 0-14 are sent. Nothing is
//! saved to the module.
//!
//! # Lighting modes
//!
//! The three modes of OpenRGB's `RGBController_RGBFusion2DRAM`: "Direct"
//! (per-LED colours, brightness 0-100, initially 100), "Off" and "Static"
//! (one mode colour, brightness 0-100, initially 100). `set_mode` ports
//! `DeviceUpdateMode`, which is OpenRGB's `DeviceUpdateLEDs`: "Direct" sends
//! one packet per LED like [`Device::set_colors`], but with the brightness
//! of the mode; "Off" and "Static" send one packet for the whole module
//! (enable mask 0x3F, the mode value, the brightness, the colour, black for
//! "Off") followed by the apply command. The fixed direct-mode bytes
//! 16, 22, 29 and 30 stay in the packet buffer, as in OpenRGB, and
//! switching to a non-direct mode makes the next direct packet a full one
//! again. The module has no speed or direction. Nothing is saved.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::smbus::{self, Adapter, Bus, SharedBus};

/// The only address the module is ever found at.
const ADDRESS: u8 = 0x67;

const LED_COUNT: usize = 6;
const NAME: &str = "RGB Fusion 2 DRAM";

const IDENT_ENABLE_REGISTER: u8 = 0xE1;
const IDENT_WORD_1_REGISTER: u8 = 0xED;
const IDENT_WORD_1: u16 = 0x3282;
const IDENT_WORD_2_REGISTER: u8 = 0xEB;
const IDENT_WORD_2: u16 = 0x0800;

const LED_START_ADDRESS: u8 = 0x20;
const APPLY_ADDRESS: u8 = 0x28;
const ACTION_APPLY: u8 = 0x0F;

const PACKET_LENGTH: usize = 32;
/// Bytes that change from LED to LED (enable mask up to the colour).
const SHORT_PACKET_LENGTH: usize = 15;

const IDX_LED_ENABLE_MASK: usize = 0x00;
const IDX_MODE: usize = 0x09;
const IDX_BRIGHTNESS: usize = 0x0A;
const IDX_BLUE: usize = 0x0C;
const IDX_GREEN: usize = 0x0D;
const IDX_RED: usize = 0x0E;

const MODE_OFF: u32 = 0x00;
const MODE_STATIC: u32 = 0x01;
const MODE_PULSE: u8 = 0x02;
/// OpenRGB's value of the dummy "Direct" mode, implemented with pulse.
const MODE_DIRECT: u32 = 0xFF;
const BRIGHTNESS: u8 = 100;
const BRIGHTNESS_MAX: u32 = 100;
/// Enable mask of all six LEDs.
const ALL_LEDS: u8 = 0x3F;

/// The modes of OpenRGB's `RGBController_RGBFusion2DRAM`, in its order.
fn mode_list() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Direct", MODE_DIRECT)
            .with_per_led_colors()
            .with_brightness(0, BRIGHTNESS_MAX, BRIGHTNESS_MAX),
        ModeInfo::new("Off", MODE_OFF),
        ModeInfo::new("Static", MODE_STATIC)
            .with_mode_colors(1, 1, &[Rgb::BLACK])
            .with_brightness(0, BRIGHTNESS_MAX, BRIGHTNESS_MAX),
    ]
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GigabyteFusion2Dram)]
}

/// The SMBus operations this driver needs, so the protocol code can be
/// exercised against a recording bus in the tests.
trait Port {
    fn write_quick(&mut self, address: u8) -> io::Result<()>;
    fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()>;
    fn read_word_data(&mut self, address: u8, command: u8) -> io::Result<u16>;
    fn write_block_data(&mut self, address: u8, command: u8, bytes: &[u8]) -> io::Result<()>;
}

impl Port for Bus {
    fn write_quick(&mut self, address: u8) -> io::Result<()> {
        Bus::write_quick(self, address, false)
    }

    fn write_byte_data(&mut self, address: u8, command: u8, value: u8) -> io::Result<()> {
        Bus::write_byte_data(self, address, command, value)
    }

    fn read_word_data(&mut self, address: u8, command: u8) -> io::Result<u16> {
        Bus::read_word_data(self, address, command)
    }

    fn write_block_data(&mut self, address: u8, command: u8, bytes: &[u8]) -> io::Result<()> {
        Bus::write_block_data(self, address, command, bytes)
    }
}

/// What a probe of 0x67 found.
#[derive(Debug, PartialEq, Eq)]
enum Probe {
    /// Nothing acknowledges.
    Absent,
    /// Something acknowledges, but identification was not attempted.
    Unidentified,
    /// Not an RGB Fusion 2 DRAM controller.
    Foreign,
    /// An RGB Fusion 2 DRAM controller.
    Found,
}

/// OpenRGB `TestForGigabyteRGBFusion2DRAMController`.
fn probe(bus: &mut impl Port, address: u8, identify: bool) -> Probe {
    if bus.write_quick(address).is_err() {
        return Probe::Absent;
    }

    if !identify {
        return Probe::Unidentified;
    }

    // OpenRGB ignores the result of this write
    let _ = bus.write_byte_data(address, IDENT_ENABLE_REGISTER, 0x01);

    let first = bus.read_word_data(address, IDENT_WORD_1_REGISTER);

    if first.ok() != Some(IDENT_WORD_1) {
        return Probe::Foreign;
    }

    if bus.read_word_data(address, IDENT_WORD_2_REGISTER).ok() == Some(IDENT_WORD_2) {
        Probe::Found
    } else {
        Probe::Foreign
    }
}

/// The 32-byte controller state; unchanged bytes persist between packets
/// exactly like OpenRGB's `led_data`.
struct Packet {
    data: [u8; PACKET_LENGTH],
    /// True after the first direct-mode packet.
    direct_initialized: bool,
}

impl Packet {
    fn new() -> Packet {
        Packet {
            data: [0; PACKET_LENGTH],
            direct_initialized: false,
        }
    }

    /// Fills in the packet for one LED in OpenRGB's "direct" mode and
    /// returns how many leading bytes have to be sent.
    fn direct_led(&mut self, led: usize, color: Rgb, brightness: u8) -> usize {
        self.data[IDX_LED_ENABLE_MASK] = 1 << led;

        // Fixed bytes of OpenRGB's direct mode "hack"
        self.data[16] = 1;
        self.data[22] = 2;
        self.data[29] = 1;
        self.data[30] = 1;

        // Once the fixed bytes are on the controller only bytes 0-14 change
        let length = if self.direct_initialized {
            SHORT_PACKET_LENGTH
        } else {
            PACKET_LENGTH
        };

        self.direct_initialized = true;

        self.data[IDX_MODE] = MODE_PULSE;
        self.data[IDX_BRIGHTNESS] = brightness;
        self.data[IDX_RED] = color.r;
        self.data[IDX_GREEN] = color.g;
        self.data[IDX_BLUE] = color.b;

        length
    }

    /// Fills in the packet of every other mode (all LEDs at once) and
    /// returns the number of bytes to send, always the whole packet.
    fn all_leds(&mut self, mode: u8, brightness: u8, color: Rgb) -> usize {
        self.data[IDX_LED_ENABLE_MASK] = ALL_LEDS;

        // The next direct packet has to carry its fixed bytes again
        self.direct_initialized = false;

        self.data[IDX_MODE] = mode;
        self.data[IDX_BRIGHTNESS] = brightness;
        self.data[IDX_RED] = color.r;
        self.data[IDX_GREEN] = color.g;
        self.data[IDX_BLUE] = color.b;

        PACKET_LENGTH
    }
}

/// OpenRGB's direct mode for one LED, at `brightness` (0-100).
fn send_led_with_brightness(
    bus: &mut impl Port,
    address: u8,
    packet: &mut Packet,
    led: usize,
    color: Rgb,
    brightness: u8,
) -> io::Result<()> {
    let length = packet.direct_led(led, color, brightness);
    bus.write_block_data(address, LED_START_ADDRESS, &packet.data[..length])?;
    bus.write_byte_data(address, APPLY_ADDRESS, ACTION_APPLY)
}

/// A mode that covers all LEDs with one packet ("Off", "Static").
fn send_all_leds(
    bus: &mut impl Port,
    address: u8,
    packet: &mut Packet,
    mode: u8,
    brightness: u8,
    color: Rgb,
) -> io::Result<()> {
    let length = packet.all_leds(mode, brightness, color);
    bus.write_block_data(address, LED_START_ADDRESS, &packet.data[..length])?;
    bus.write_byte_data(address, APPLY_ADDRESS, ACTION_APPLY)
}

struct GigabyteFusion2Dram;

struct GigabyteFusion2DramDevice {
    info: DeviceInfo,
    bus: SharedBus,
    address: u8,
    packet: Packet,
}

impl Device for GigabyteFusion2DramDevice {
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
        let mode = mode_list()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{NAME} has no mode {index}")))?;
        let shared = self.bus.clone();
        let mut bus = smbus::lock(&shared);
        self.write_mode(&mut *bus, &mode, settings, colors)
    }
}

impl GigabyteFusion2DramDevice {
    /// The colour path of `set_colors`: one direct-mode packet per LED. The
    /// first one is a full packet whenever no direct packet has been sent
    /// since the last other mode, so the controller leaves that mode.
    fn write_colors(&mut self, bus: &mut impl Port, colors: &[Rgb]) -> Result<(), Error> {
        self.write_leds(bus, colors, BRIGHTNESS)
    }

    /// OpenRGB's direct mode, one packet per LED, at `brightness`.
    fn write_leds(
        &mut self,
        bus: &mut impl Port,
        colors: &[Rgb],
        brightness: u8,
    ) -> Result<(), Error> {
        let address = self.address;

        for led in 0..LED_COUNT {
            let color = colors
                .get(led)
                .or(colors.last())
                .copied()
                .unwrap_or(Rgb::BLACK);

            send_led_with_brightness(bus, address, &mut self.packet, led, color, brightness)
                .map_err(|err| Error::io(format!("writing LED {led} to 0x{address:02x}"), err))?;
        }

        Ok(())
    }

    /// `DeviceUpdateMode` for `mode`.
    fn write_mode(
        &mut self,
        bus: &mut impl Port,
        mode: &ModeInfo,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let address = self.address;
        let brightness =
            u8::try_from(settings.brightness.min(BRIGHTNESS_MAX)).unwrap_or(BRIGHTNESS);

        if mode.value == MODE_DIRECT {
            return self.write_leds(bus, colors, brightness);
        }

        // "Off" has no colour, which OpenRGB sends as black
        let color = match settings.color_mode {
            ColorMode::ModeSpecific => settings.colors.first().copied().unwrap_or(Rgb::BLACK),
            _ => Rgb::BLACK,
        };
        // "Off" and "Static" values are 0 and 1
        let value = u8::try_from(mode.value).unwrap_or(0);

        // This also makes the next direct packet a full one again
        send_all_leds(bus, address, &mut self.packet, value, brightness, color)
            .map_err(|err| Error::io(format!("setting the mode on 0x{address:02x}"), err))
    }
}

impl GigabyteFusion2Dram {
    fn detect_on(&self, ctx: &mut DetectContext, adapter: &Adapter) -> Vec<Box<dyn Device>> {
        let result = {
            let mut bus = smbus::lock(&adapter.bus);
            probe(&mut *bus, ADDRESS, !ctx.dry_run)
        };

        match result {
            Probe::Absent | Probe::Foreign => return Vec::new(),
            Probe::Unidentified => {
                ctx.log(format!(
                    "{}: something answers on 0x{ADDRESS:02x}; not identified in a dry run",
                    adapter.info.name
                ));
                return Vec::new();
            }
            Probe::Found => {}
        }

        if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
            return Vec::new();
        }

        let info = DeviceInfo {
            id: id::smbus(&adapter.info, ADDRESS),
            name: NAME.to_string(),
            vendor: "Gigabyte".to_string(),
            kind: DeviceKind::Dram,
            location: format!(
                "{} ({}), address 0x{ADDRESS:02x}",
                adapter.info.dev_path.display(),
                adapter.info.name
            ),
            driver: self.name().to_string(),
            zones: vec![ZoneInfo::fixed("DRAM", LED_COUNT)],
        };

        vec![Box::new(GigabyteFusion2DramDevice {
            info,
            bus: adapter.bus.clone(),
            address: ADDRESS,
            packet: Packet::new(),
        })]
    }
}

impl Driver for GigabyteFusion2Dram {
    fn name(&self) -> &'static str {
        "gigabyte_fusion2_dram"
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

        // A static mode keeps its colour in the mode, not in the LEDs
        let static_color = controller
            .active_mode
            .and_then(|index| controller.modes.get(index))
            .filter(|mode| mode.name == "Static")
            .and_then(|mode| mode.colors.first().copied());

        let colors = match static_color {
            Some(color) => vec![color; LED_COUNT],
            None => controller.effective_colors(),
        };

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

    /// Simulated bus: answers the identification registers when asked to
    /// and records every operation.
    #[derive(Default)]
    struct Sim {
        acknowledges: bool,
        word_1: u16,
        word_2: u16,
        enabled: bool,
        /// (command, bytes) of every block write.
        blocks: Vec<(u8, Vec<u8>)>,
        /// (command, value) of every byte write.
        bytes: Vec<(u8, u8)>,
    }

    impl Sim {
        fn module() -> Sim {
            Sim {
                acknowledges: true,
                word_1: IDENT_WORD_1,
                word_2: IDENT_WORD_2,
                ..Sim::default()
            }
        }
    }

    impl Port for Sim {
        fn write_quick(&mut self, _address: u8) -> io::Result<()> {
            if self.acknowledges {
                Ok(())
            } else {
                Err(io::Error::from_raw_os_error(6))
            }
        }

        fn write_byte_data(&mut self, _address: u8, command: u8, value: u8) -> io::Result<()> {
            if command == IDENT_ENABLE_REGISTER && value == 0x01 {
                self.enabled = true;
            }

            self.bytes.push((command, value));
            Ok(())
        }

        fn read_word_data(&mut self, _address: u8, command: u8) -> io::Result<u16> {
            assert!(self.enabled, "identification registers read before 0xE1");

            match command {
                IDENT_WORD_1_REGISTER => Ok(self.word_1),
                IDENT_WORD_2_REGISTER => Ok(self.word_2),
                _ => Err(io::Error::from_raw_os_error(5)),
            }
        }

        fn write_block_data(&mut self, _address: u8, command: u8, bytes: &[u8]) -> io::Result<()> {
            self.blocks.push((command, bytes.to_vec()));
            Ok(())
        }
    }

    #[test]
    fn identifies_the_controller() {
        let mut sim = Sim::module();
        assert_eq!(probe(&mut sim, ADDRESS, true), Probe::Found);
        assert_eq!(sim.bytes, [(0xE1, 0x01)]);

        let mut wrong_first = Sim::module();
        wrong_first.word_1 = 0x1234;
        assert_eq!(probe(&mut wrong_first, ADDRESS, true), Probe::Foreign);

        let mut wrong_second = Sim::module();
        wrong_second.word_2 = 0x0801;
        assert_eq!(probe(&mut wrong_second, ADDRESS, true), Probe::Foreign);

        let mut absent = Sim::default();
        assert_eq!(probe(&mut absent, ADDRESS, true), Probe::Absent);
        assert!(absent.bytes.is_empty());
    }

    #[test]
    fn a_dry_run_never_writes_registers() {
        let mut sim = Sim::module();
        assert_eq!(probe(&mut sim, ADDRESS, false), Probe::Unidentified);
        assert!(sim.bytes.is_empty());
        assert!(sim.blocks.is_empty());
    }

    #[test]
    fn first_led_sends_the_full_packet() {
        let mut sim = Sim::module();
        let mut packet = Packet::new();

        send_led_with_brightness(
            &mut sim,
            ADDRESS,
            &mut packet,
            2,
            Rgb::new(0x11, 0x22, 0x33),
            BRIGHTNESS,
        )
        .unwrap();

        let (command, data) = &sim.blocks[0];
        assert_eq!(*command, 0x20);
        assert_eq!(data.len(), 32);
        assert_eq!(data[0], 1 << 2);
        assert_eq!(data[9], 2);
        assert_eq!(data[10], 100);
        assert_eq!(data[12], 0x33); // blue
        assert_eq!(data[13], 0x22); // green
        assert_eq!(data[14], 0x11); // red
        assert_eq!((data[16], data[22], data[29], data[30]), (1, 2, 1, 1));
        assert_eq!(data.iter().filter(|&&byte| byte != 0).count(), 10);
        assert_eq!(sim.bytes, [(0x28, 0x0F)]);
    }

    #[test]
    fn later_leds_send_the_short_packet() {
        let mut sim = Sim::module();
        let mut packet = Packet::new();

        let send = |sim: &mut Sim, packet: &mut Packet, led, color| {
            send_led_with_brightness(sim, ADDRESS, packet, led, color, BRIGHTNESS).unwrap();
        };

        send(&mut sim, &mut packet, 0, Rgb::new(1, 2, 3));
        send(&mut sim, &mut packet, 5, Rgb::new(4, 5, 6));

        assert_eq!(sim.blocks[1].1.len(), 15);
        assert_eq!(sim.blocks[1].1[0], 1 << 5);
        assert_eq!(&sim.blocks[1].1[12..15], [6, 5, 4]);
        assert_eq!(sim.bytes, [(0x28, 0x0F), (0x28, 0x0F)]);
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();
        assert!(check_modes(&modes).is_empty());

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(names, ["Direct", "Off", "Static"]);
        assert_eq!(
            modes.iter().map(|mode| mode.value).collect::<Vec<_>>(),
            [0xFF, 0x00, 0x01]
        );

        assert_eq!(
            modes[0].flags,
            ModeFlags::PER_LED_COLOR | ModeFlags::BRIGHTNESS
        );
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[1].flags, ModeFlags::NONE);
        assert_eq!(modes[1].defaults.color_mode, ColorMode::None);
        assert_eq!(
            modes[2].flags,
            ModeFlags::MODE_SPECIFIC_COLOR | ModeFlags::BRIGHTNESS
        );
        assert_eq!(modes[2].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!((modes[2].colors_min, modes[2].colors_max), (1, 1));
        assert_eq!(modes[2].defaults.colors, vec![Rgb::BLACK]);
        assert_eq!((modes[2].brightness_min, modes[2].brightness_max), (0, 100));
        assert_eq!(modes[2].defaults.brightness, 100);
    }

    #[test]
    fn static_mode_sends_one_packet_for_all_leds() {
        let mut sim = Sim::module();
        let mut packet = Packet::new();

        send_all_leds(
            &mut sim,
            ADDRESS,
            &mut packet,
            1,
            40,
            Rgb::new(0x11, 0x22, 0x33),
        )
        .unwrap();

        assert_eq!(sim.blocks.len(), 1);
        let (command, data) = &sim.blocks[0];
        assert_eq!(*command, 0x20);
        assert_eq!(data.len(), 32);
        assert_eq!(data[0], 0x3F);
        assert_eq!(data[9], 1);
        assert_eq!(data[10], 40);
        assert_eq!((data[12], data[13], data[14]), (0x33, 0x22, 0x11));
        assert_eq!(data.iter().filter(|&&byte| byte != 0).count(), 6);
        assert_eq!(sim.bytes, [(0x28, 0x0F)]);
    }

    #[test]
    fn off_mode_is_black_with_the_mode_value_zero() {
        let mut sim = Sim::module();
        let mut packet = Packet::new();
        send_all_leds(&mut sim, ADDRESS, &mut packet, 0, 0, Rgb::BLACK).unwrap();

        let data = &sim.blocks[0].1;
        assert_eq!(data[0], 0x3F);
        assert!(data[1..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn direct_mode_uses_the_mode_brightness_and_restarts_after_other_modes() {
        let mut sim = Sim::module();
        let mut packet = Packet::new();

        send_led_with_brightness(&mut sim, ADDRESS, &mut packet, 1, Rgb::new(1, 2, 3), 55).unwrap();
        assert_eq!(sim.blocks[0].1.len(), 32);
        assert_eq!(sim.blocks[0].1[10], 55);
        assert_eq!(sim.blocks[0].1[9], 2);

        // The fixed direct bytes stay in the buffer when another mode runs
        send_all_leds(&mut sim, ADDRESS, &mut packet, 1, 100, Rgb::WHITE).unwrap();
        let data = &sim.blocks[1].1;
        assert_eq!((data[16], data[22], data[29], data[30]), (1, 2, 1, 1));

        // and the next direct packet is a full one again
        send_led_with_brightness(&mut sim, ADDRESS, &mut packet, 0, Rgb::BLACK, 100).unwrap();
        assert_eq!(sim.blocks[2].1.len(), 32);
        send_led_with_brightness(&mut sim, ADDRESS, &mut packet, 1, Rgb::BLACK, 100).unwrap();
        assert_eq!(sim.blocks[3].1.len(), 15);
    }

    fn test_device() -> GigabyteFusion2DramDevice {
        GigabyteFusion2DramDevice {
            info: DeviceInfo {
                id: "test".into(),
                name: NAME.into(),
                vendor: "Gigabyte".into(),
                kind: DeviceKind::Dram,
                location: String::new(),
                driver: "gigabyte_fusion2_dram".into(),
                zones: vec![ZoneInfo::fixed("DRAM", LED_COUNT)],
            },
            bus: std::sync::Arc::new(std::sync::Mutex::new(
                Bus::open(std::path::Path::new("/dev/null"), false)
                    .expect("/dev/null opens for reading and writing"),
            )),
            address: ADDRESS,
            packet: Packet::new(),
        }
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let colors = [Rgb::new(1, 2, 3); LED_COUNT];

        let mut fresh = Sim::module();
        test_device().write_colors(&mut fresh, &colors).unwrap();
        assert_eq!(fresh.blocks.len(), LED_COUNT);
        assert_eq!(fresh.blocks[0].1.len(), 32);

        let modes = mode_list();

        for index in [1, 2] {
            let mode = &modes[index];
            let settings = mode.settings(&crate::mode::ModeChoice::new(mode.name.clone()));
            let mut device = test_device();

            // Direct colours first, so the fixed bytes are in the buffer
            device.write_colors(&mut Sim::module(), &colors).unwrap();
            device
                .write_mode(&mut Sim::module(), mode, &settings, &colors)
                .unwrap();

            // The next colours restart with a full direct packet: the same
            // traffic as on a fresh instance
            let mut after = Sim::module();
            device.write_colors(&mut after, &colors).unwrap();
            assert_eq!(after.blocks, fresh.blocks, "{}", mode.name);
            assert_eq!(after.bytes, fresh.bytes, "{}", mode.name);
        }

        // "Direct" with its own brightness is the colour path
        let mode = &modes[0];
        let settings = mode.settings(&crate::mode::ModeChoice::new("Direct"));
        let mut sim = Sim::module();
        test_device()
            .write_mode(&mut sim, mode, &settings, &colors)
            .unwrap();
        assert_eq!(sim.blocks, fresh.blocks);
    }

    #[test]
    fn imports_static_and_direct_modes() {
        let profile = r#"{"controllers": [
            {"name": "RGB Fusion 2 DRAM", "active_mode": 0,
             "modes": [{"name": "Direct"}, {"name": "Off"}, {"name": "Static", "colors": [255]}],
             "location": "I2C: SMBus PIIX4 adapter port 0 at 0b00 (/dev/i2c-0), address 0x67",
             "colors": [65280, 16711680]},
            {"name": "RGB Fusion 2 DRAM", "active_mode": 2,
             "modes": [{"name": "Direct"}, {"name": "Off"}, {"name": "Static", "colors": [255]}],
             "location": "I2C: Other bus (/dev/i2c-3), address 0x67",
             "colors": [65280]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 2);
        assert_eq!(
            devices[0].id,
            "smbus:SMBus PIIX4 adapter port 0 at 0b00:0x67"
        );
        assert_eq!(
            devices[0].colors,
            vec![Rgb::new(0, 255, 0), Rgb::new(0, 0, 255)]
        );
        assert_eq!(devices[1].colors, vec![Rgb::new(255, 0, 0); LED_COUNT]);
    }
}
