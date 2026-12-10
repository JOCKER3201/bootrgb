// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Gigabyte graphics cards with the RGB Fusion GPU controller (GeForce GTX
//! 10 series to RTX 40 series), lit through the NVIDIA I2C adapters.
//!
//! Ported from OpenRGB's `GigabyteRGBFusionGPUController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the 87
//! cards its detector registers (`REGISTER_I2C_PCI_DETECTOR`: NVIDIA vendor,
//! the card's device id, subsystem vendor Gigabyte 0x1458, the card's
//! subsystem device id and one controller address), the identification
//! sequence and the colour and mode commands. One card can be registered
//! several times (different addresses), exactly as in OpenRGB.
//!
//! The controller speaks plain SMBus "send byte" / "receive byte"
//! transactions. Cards at address 0x62 (RTX 30 series Gaming OC and a few
//! others) need four extra zero bytes after every command.
//!
//! Detection (OpenRGB `TestForGigabyteRGBFusionGPUController`):
//!
//! 1. 0xAB is sent; no acknowledge means no controller.
//! 2. Three zero bytes follow (plus four more at 0x62); their errors are
//!    ignored like OpenRGB does.
//! 3. Four bytes are read back. The first must be 0xAB and the second one of
//!    0x10, 0x11, 0x12 or 0x14. The other two are not checked. At address
//!    0x48 the answer is not checked at all (OpenRGB does not know what
//!    that controller returns and assumes it is present).
//!
//! Command 0xAB is an identification request: it does not change lighting
//! and it is also sent during a dry run, as the card cannot be recognised
//! otherwise.
//!
//! Colours: the card is switched to its static mode (0x88 = 1, speed 0,
//! full brightness 0x63) and then gets the colour with command 0x40. The
//! "save" command 0xAA is never sent, so nothing is stored in the card.
//!
//! # Lighting modes
//!
//! The six modes of OpenRGB's `RGBController_RGBFusionGPU` are ported:
//! Direct (static, with a brightness), Breathing, Flashing, Dual Flashing,
//! Color Cycle and Spectrum Cycle. `DeviceUpdateMode` sends the mode command
//! 0x88 with the mode value, speed and brightness; `DeviceUpdateLEDs` then
//! sends the colour command 0x40, except for the two modes without colours
//! (writing the colour register could interrupt a hardware colour cycle).
//! `MODE_FLAG_MANUAL_SAVE` and `DeviceSaveMode` (command 0xAA) are not ported.

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::id;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::pci::NVIDIA_VEN;
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

const SUBSYSTEM_VENDOR_GIGABYTE: u16 = 0x1458;

const CMD_COLOR: u8 = 0x40;
const CMD_MODE: u8 = 0x88;
const CMD_IDENTIFY: u8 = 0xAB;

const MODE_STATIC: u8 = 0x01;
const MODE_BREATHING: u32 = 0x02;
const MODE_FLASHING: u32 = 0x04;
const MODE_DUAL_FLASHING: u32 = 0x08;
const MODE_COLOR_CYCLE: u32 = 0x10;
const MODE_SPECTRUM_CYCLE: u32 = 0x11;
const SPEED_SLOWEST: u8 = 0x00;
const SPEED_NORMAL: u32 = 0x05;
const SPEED_FASTEST: u32 = 0x09;
const BRIGHTNESS_MIN: u32 = 0x00;
const BRIGHTNESS_MAX: u8 = 0x63;

/// Controllers at this address need four extra zero bytes per command.
const PADDED_ADDRESS: u8 = 0x62;
/// Controller whose identification answer is not checked.
const UNCHECKED_ADDRESS: u8 = 0x48;

/// One card the OpenRGB detector registers.
struct Card {
    /// OpenRGB detector and controller name.
    name: &'static str,
    device: u16,
    subsystem_device: u16,
    address: u8,
}

const fn card(name: &'static str, device: u16, subsystem_device: u16, address: u8) -> Card {
    Card {
        name,
        device,
        subsystem_device,
        address,
    }
}

/// OpenRGB's registration order.
const CARDS: &[Card] = &[
    card("Gigabyte GTX 1050 G1 Gaming", 0x1C81, 0x372B, 0x47),
    card(
        "Gigabyte GeForce GTX 1050 Ti G1 Gaming Rev A1",
        0x1C82,
        0x372A,
        0x47,
    ),
    card(
        "Gigabyte GeForce GTX 1050 Ti G1 Gaming",
        0x1C82,
        0x372A,
        0x48,
    ),
    card("Gigabyte GeForce GTX 1060 G1 Gaming", 0x1C03, 0x3716, 0x48),
    card(
        "Gigabyte GeForce GTX 1060 G1 Gaming OC",
        0x1C03,
        0x3739,
        0x47,
    ),
    card(
        "Gigabyte GeForce GTX 1060 Xtreme Gaming V1",
        0x1C03,
        0x3757,
        0x47,
    ),
    card(
        "Gigabyte GeForce GTX 1060 Xtreme Gaming V1",
        0x1C03,
        0x3758,
        0x47,
    ),
    card(
        "Gigabyte GeForce GTX 1060 Xtreme Gaming V2",
        0x1C03,
        0x3776,
        0x47,
    ),
    card(
        "Gigabyte GeForce GTX 1060 Xtreme Gaming V2",
        0x1C03,
        0x3777,
        0x47,
    ),
    card(
        "Gigabyte GeForce GTX 1070 Xtreme Gaming",
        0x1B81,
        0x3778,
        0x47,
    ),
    card(
        "Gigabyte GeForce GTX 1070 Xtreme Gaming",
        0x1B81,
        0x3779,
        0x47,
    ),
    card(
        "Gigabyte GeForce GTX 1070 G1 Gaming V1",
        0x1B81,
        0x3772,
        0x47,
    ),
    card("Gigabyte GeForce GTX 1070 Ti Gaming", 0x1B82, 0x3794, 0x47),
    card("Gigabyte GeForce GTX 1080 G1 Gaming", 0x1B80, 0x3702, 0x48),
    card("Gigabyte GeForce GTX 1080 Ti Gaming", 0x1B06, 0x3752, 0x47),
    card(
        "Gigabyte GeForce GTX 1080 Ti Gaming OC",
        0x1B06,
        0x374C,
        0x47,
    ),
    card(
        "Gigabyte GeForce GTX 1080 Ti Gaming OC BLACK",
        0x1B06,
        0x377A,
        0x47,
    ),
    card(
        "Gigabyte GeForce GTX 1080 Ti Xtreme Edition",
        0x1B06,
        0x374E,
        0x47,
    ),
    card(
        "Gigabyte GeForce GTX 1080 Ti Xtreme Edition",
        0x1B06,
        0x3751,
        0x47,
    ),
    card(
        "Gigabyte GeForce GTX 1080 Ti Xtreme Waterforce Edition",
        0x1B06,
        0x3761,
        0x47,
    ),
    card(
        "Gigabyte GeForce GTX 1080 Ti Xtreme Waterforce Edition",
        0x1B06,
        0x3762,
        0x47,
    ),
    card("Gigabyte GeForce GTX 1650 Gaming OC", 0x1F82, 0x3FE4, 0x55),
    card(
        "Gigabyte GeForce GTX 1660 Gaming OC 6G",
        0x2184,
        0x3FC7,
        0x47,
    ),
    card(
        "Gigabyte GeForce GTX 1660 SUPER Gaming OC",
        0x21C4,
        0x4014,
        0x47,
    ),
    card(
        "Gigabyte GeForce GTX 1660 Ti Gaming OC",
        0x2182,
        0x3FC5,
        0x47,
    ),
    card("Gigabyte GeForce RTX 2060 Gaming OC", 0x1F08, 0x37CE, 0x47),
    card(
        "Gigabyte GeForce RTX 2060 Gaming OC PRO",
        0x1F08,
        0x3FC2,
        0x47,
    ),
    card(
        "Gigabyte GeForce RTX 2060 Gaming OC PRO V2",
        0x1E89,
        0x3FC9,
        0x47,
    ),
    card(
        "Gigabyte GeForce RTX 2060 Gaming OC PRO V3",
        0x1F08,
        0x3FC9,
        0x47,
    ),
    card(
        "Gigabyte GeForce RTX 2060 Gaming OC PRO White",
        0x1F08,
        0x3FD0,
        0x47,
    ),
    card(
        "Gigabyte GeForce RTX 2060 SUPER Gaming",
        0x1F06,
        0x404A,
        0x47,
    ),
    card(
        "Gigabyte GeForce RTX 2060 SUPER Gaming OC",
        0x1F06,
        0x3FED,
        0x47,
    ),
    card(
        "Gigabyte GeForce RTX 2060 SUPER Gaming OC 3X White",
        0x1F06,
        0x3FFE,
        0x47,
    ),
    card(
        "Gigabyte GeForce RTX 2060 SUPER Gaming OC 3X V2",
        0x1F06,
        0x4009,
        0x47,
    ),
    card("Gigabyte GeForce RTX 2070 Gaming OC", 0x1F02, 0x37AD, 0x47),
    card("Gigabyte GeForce RTX 2070 Gaming OC", 0x1F07, 0x37AD, 0x47),
    card(
        "Gigabyte GeForce RTX 2070 Gaming OC 8GC",
        0x1F02,
        0x37C8,
        0x47,
    ),
    card("Gigabyte GeForce RTX 2070 Windforce", 0x1F02, 0x37C2, 0x47),
    card(
        "Gigabyte GeForce RTX 2070 SUPER Gaming OC",
        0x1E84,
        0x3FEB,
        0x47,
    ),
    card(
        "Gigabyte GeForce RTX 2070 SUPER Gaming OC 3X",
        0x1E84,
        0x4008,
        0x47,
    ),
    card(
        "Gigabyte GeForce RTX 2070 SUPER Gaming OC 3X",
        0x1E84,
        0x4008,
        0x55,
    ),
    card(
        "Gigabyte GeForce RTX 2070 SUPER Gaming OC 3X White",
        0x1E84,
        0x400D,
        0x47,
    ),
    card("Gigabyte GeForce RTX 2080 Gaming OC", 0x1E82, 0x37D6, 0x47),
    card("Gigabyte GeForce RTX 2080 Gaming OC", 0x1E87, 0x37A7, 0x47),
    card(
        "Gigabyte GeForce RTX 2080 Ti GAMING OC",
        0x1E07,
        0x37A9,
        0x47,
    ),
    card(
        "Gigabyte GeForce RTX 2080 SUPER Gaming OC",
        0x1E81,
        0x3FE9,
        0x47,
    ),
    card("Gigabyte GeForce RTX 3050 Gaming OC", 0x2507, 0x40AA, 0x62),
    card("Gigabyte GeForce RTX 3060 EAGLE OC", 0x2503, 0x4072, 0x63),
    card("Gigabyte GeForce RTX 3060 EAGLE OC", 0x2487, 0x4072, 0x63),
    card(
        "Gigabyte GeForce RTX 3060 EAGLE OC V2",
        0x2504,
        0x4072,
        0x63,
    ),
    card(
        "Gigabyte GeForce RTX 3060 EAGLE LHR V2",
        0x2504,
        0x4071,
        0x63,
    ),
    card("Gigabyte GeForce RTX 3060 Vision OC", 0x2503, 0x4073, 0x63),
    card(
        "Gigabyte GeForce RTX 3060 Vision OC LHR",
        0x2504,
        0x4073,
        0x63,
    ),
    card(
        "Gigabyte GeForce RTX 3060 Vision OC V3",
        0x2487,
        0x4073,
        0x63,
    ),
    card("Gigabyte GeForce RTX 3060 Gaming OC", 0x2503, 0x4074, 0x62),
    card(
        "Gigabyte GeForce RTX 3060 Gaming OC V2",
        0x2487,
        0x4074,
        0x62,
    ),
    card("Gigabyte GeForce RTX 3060 Gaming OC", 0x2504, 0x4074, 0x62),
    card(
        "Gigabyte GeForce RTX 3060 Ti Gaming OC LHR V2",
        0x2489,
        0x405A,
        0x32,
    ),
    card(
        "Gigabyte GeForce RTX 3060 Ti EAGLE OC",
        0x2486,
        0x405B,
        0x63,
    ),
    card(
        "Gigabyte GeForce RTX 3060 Ti EAGLE OC LHR V2",
        0x2489,
        0x405B,
        0x63,
    ),
    card(
        "Gigabyte GeForce RTX 3060 Ti EAGLE OC LHR V2",
        0x2489,
        0x4060,
        0x63,
    ),
    card(
        "Gigabyte GeForce RTX 3060 Ti Vision OC",
        0x2489,
        0x4077,
        0x63,
    ),
    card("Gigabyte GeForce RTX 3070 Gaming OC", 0x2484, 0x404C, 0x62),
    card(
        "Gigabyte GeForce RTX 3070 Gaming OC LHR V3",
        0x2488,
        0x404C,
        0x62,
    ),
    card("Gigabyte GeForce RTX 3070 Vision", 0x2484, 0x404D, 0x63),
    card(
        "Gigabyte GeForce RTX 3070 Vision LHR V2",
        0x2488,
        0x404D,
        0x63,
    ),
    card("Gigabyte GeForce RTX 3070 Eagle OC", 0x2484, 0x404E, 0x63),
    card(
        "Gigabyte GeForce RTX 3070 Eagle OC LHR V2",
        0x2488,
        0x404E,
        0x63,
    ),
    card(
        "Gigabyte GeForce RTX 3070 Ti Gaming OC",
        0x2482,
        0x408F,
        0x62,
    ),
    card("Gigabyte GeForce RTX 3070 Ti EAGLE", 0x2482, 0x408C, 0x63),
    card(
        "Gigabyte GeForce RTX 3070 Ti Vision OC",
        0x2482,
        0x4090,
        0x63,
    ),
    card("Gigabyte GeForce RTX 3080 Gaming OC", 0x2206, 0x403F, 0x62),
    card("Gigabyte GeForce RTX 3080 Vision OC", 0x2206, 0x404B, 0x63),
    card("Gigabyte GeForce RTX 3080 EAGLE OC", 0x2206, 0x4040, 0x63),
    card(
        "Gigabyte GeForce RTX 3080 Gaming OC LHR",
        0x2216,
        0x403F,
        0x62,
    ),
    card(
        "Gigabyte GeForce RTX 3080 Vision OC LHR V2",
        0x2216,
        0x404B,
        0x63,
    ),
    card(
        "Gigabyte GeForce RTX 3080 12G Gaming OC",
        0x220A,
        0x40A2,
        0x62,
    ),
    card(
        "Gigabyte GeForce RTX 3080 Ti Gaming OC",
        0x2208,
        0x4088,
        0x62,
    ),
    card("Gigabyte GeForce RTX 3080 Ti EAGLE", 0x2208, 0x4085, 0x63),
    card(
        "Gigabyte GeForce RTX 3080 Ti EAGLE OC",
        0x2208,
        0x4086,
        0x63,
    ),
    card("Gigabyte GeForce RTX 3090 Gaming OC", 0x2204, 0x4043, 0x62),
    card("Gigabyte GeForce RTX 4060 Gaming OC", 0x2882, 0x4109, 0x55),
    card(
        "Gigabyte GeForce RTX 4060 Ti Gaming OC",
        0x2803,
        0x40F8,
        0x71,
    ),
    card(
        "Gigabyte GeForce RTX 4060 Ti Gaming OC",
        0x2805,
        0x4112,
        0x71,
    ),
    card("Gigabyte GeForce RTX 4060 Ti AERO OC", 0x2803, 0x4113, 0x71),
    card(
        "Gigabyte GeForce RTX 4070 Ti SUPER AERO OC",
        0x2705,
        0x413F,
        0x71,
    ),
    card(
        "Gigabyte GeForce RTX 4070 Ti SUPER EAGLE OC",
        0x2705,
        0x413E,
        0x71,
    ),
];

impl Card {
    fn matches(&self, adapter: &AdapterInfo) -> bool {
        adapter.matches_pci(
            NVIDIA_VEN,
            self.device,
            SUBSYSTEM_VENDOR_GIGABYTE,
            self.subsystem_device,
        )
    }

    fn device_id(&self, address: u8) -> String {
        format!(
            "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x{address:02x}",
            NVIDIA_VEN, self.device, SUBSYSTEM_VENDOR_GIGABYTE, self.subsystem_device
        )
    }
}

/// The byte transactions the driver needs, so the protocol can be tested
/// without hardware.
trait Port {
    fn send_byte(&mut self, value: u8) -> io::Result<()>;
    fn receive_byte(&mut self) -> io::Result<u8>;
}

/// A locked bus and the controller address.
struct BusPort<'a> {
    bus: &'a mut Bus,
    address: u8,
}

impl Port for BusPort<'_> {
    fn send_byte(&mut self, value: u8) -> io::Result<()> {
        self.bus.write_byte(self.address, value)
    }

    fn receive_byte(&mut self) -> io::Result<u8> {
        self.bus.read_byte(self.address)
    }
}

/// Sends `command` followed by its arguments and, at the padded address,
/// the four zero bytes. Stops at the first error.
fn send_command(
    port: &mut dyn Port,
    address: u8,
    command: u8,
    arguments: [u8; 3],
) -> io::Result<()> {
    port.send_byte(command)?;

    for argument in arguments {
        port.send_byte(argument)?;
    }

    if address == PADDED_ADDRESS {
        for _ in 0..4 {
            port.send_byte(0x00)?;
        }
    }

    Ok(())
}

/// OpenRGB `TestForGigabyteRGBFusionGPUController`.
fn is_controller(port: &mut dyn Port, address: u8) -> bool {
    if port.send_byte(CMD_IDENTIFY).is_err() {
        return false;
    }

    for _ in 0..3 {
        let _ = port.send_byte(0x00);
    }

    if address == PADDED_ADDRESS {
        for _ in 0..4 {
            let _ = port.send_byte(0x00);
        }
    }

    let first = port.receive_byte().ok();
    let second = port.receive_byte().ok();
    // The third and fourth byte are read and ignored
    let _ = port.receive_byte();
    let _ = port.receive_byte();

    let answered = first == Some(CMD_IDENTIFY) && matches!(second, Some(0x10 | 0x11 | 0x12 | 0x14));

    answered || address == UNCHECKED_ADDRESS
}

/// Static mode at full brightness, then the colour.
fn write_color(port: &mut dyn Port, address: u8, color: Rgb) -> io::Result<()> {
    send_command(
        port,
        address,
        CMD_MODE,
        [MODE_STATIC, SPEED_SLOWEST, BRIGHTNESS_MAX],
    )?;
    send_command(port, address, CMD_COLOR, [color.r, color.g, color.b])
}

/// The modes OpenRGB's `RGBController_RGBFusionGPU` constructor pushes. The
/// `MODE_FLAG_MANUAL_SAVE` on all of them is not ported.
fn fusion_gpu_modes() -> Vec<ModeInfo> {
    let brightness = |mode: ModeInfo| {
        mode.with_brightness(
            BRIGHTNESS_MIN,
            u32::from(BRIGHTNESS_MAX),
            u32::from(BRIGHTNESS_MAX),
        )
    };
    let speed =
        |mode: ModeInfo| mode.with_speed(u32::from(SPEED_SLOWEST), SPEED_FASTEST, SPEED_NORMAL);

    vec![
        brightness(ModeInfo::new("Direct", u32::from(MODE_STATIC)).with_per_led_colors()),
        brightness(speed(
            ModeInfo::new("Breathing", MODE_BREATHING).with_per_led_colors(),
        )),
        brightness(speed(
            ModeInfo::new("Flashing", MODE_FLASHING).with_per_led_colors(),
        )),
        brightness(speed(
            ModeInfo::new("Dual Flashing", MODE_DUAL_FLASHING).with_per_led_colors(),
        )),
        brightness(speed(ModeInfo::new("Color Cycle", MODE_COLOR_CYCLE))),
        brightness(speed(ModeInfo::new("Spectrum Cycle", MODE_SPECTRUM_CYCLE))),
    ]
}

/// OpenRGB `DeviceUpdateMode` (`SetMode`: value, speed, brightness) and, for
/// modes with colours, `DeviceUpdateLEDs` (`SetColor`). The save command is
/// never sent.
fn write_mode(
    port: &mut dyn Port,
    address: u8,
    mode: &ModeInfo,
    settings: &ModeSettings,
    colors: &[Rgb],
) -> io::Result<()> {
    let color = match (settings.color_mode, colors) {
        (ColorMode::PerLed, [color]) => Some(*color),
        (ColorMode::PerLed, _) => {
            return Err(io::Error::other("the card takes exactly one colour"));
        }
        _ => None,
    };
    // The ranges are checked by the caller and all fit a byte
    let byte = |value: u32| u8::try_from(value).unwrap_or(u8::MAX);

    send_command(
        port,
        address,
        CMD_MODE,
        [
            byte(mode.value),
            byte(settings.speed),
            byte(settings.brightness),
        ],
    )?;

    match color {
        Some(color) => send_command(port, address, CMD_COLOR, [color.r, color.g, color.b]),
        None => Ok(()),
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(GigabyteFusionGpu)]
}

struct GigabyteFusionGpu;

impl Driver for GigabyteFusionGpu {
    fn name(&self) -> &'static str {
        "gigabyte_fusion_gpu"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<FusionGpu> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for card in CARDS {
            for adapter in adapters
                .iter()
                .filter(|adapter| card.matches(&adapter.info))
            {
                let present = {
                    let mut bus = smbus::lock(&adapter.bus);
                    is_controller(
                        &mut BusPort {
                            bus: &mut bus,
                            address: card.address,
                        },
                        card.address,
                    )
                };

                if !present {
                    continue;
                }

                if !ctx.claim(format!(
                    "i2c-{}:0x{:02x}",
                    adapter.info.number, card.address
                )) {
                    continue;
                }

                let mut gpu = FusionGpu {
                    info: DeviceInfo {
                        id: id::i2c_pci(&adapter.info, card.address),
                        name: card.name.to_string(),
                        vendor: "Gigabyte".to_string(),
                        kind: DeviceKind::Gpu,
                        location: format!(
                            "{} ({}), address 0x{:02x}",
                            adapter.info.dev_path.display(),
                            adapter.info.name,
                            card.address
                        ),
                        driver: self.name().to_string(),
                        zones: vec![ZoneInfo::fixed("GPU Zone", 1)],
                    },
                    bus: adapter.bus.clone(),
                    address: card.address,
                };

                // Two identical cards share their PCI ids
                let same = found
                    .iter()
                    .filter(|other| other.info.name == gpu.info.name)
                    .count();

                if same > 0 {
                    gpu.info.id = format!("{}#{}", gpu.info.id, same + 1);
                }

                found.push(gpu);
            }
        }

        found
            .into_iter()
            .map(|gpu| Box::new(gpu) as Box<dyn Device>)
            .collect()
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let (adapter, address) = controller.i2c_location()?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        let id = import_id(
            &controller.name,
            &adapter,
            address,
            &smbus::enumerate_adapters(),
        )?;

        Some(DeviceConfig::new(id, controller.name.clone(), colors))
    }
}

/// The device id of an OpenRGB controller: the PCI ids of the running
/// system's adapter of that name when the card is one of ours, otherwise
/// the ids of the only card with that name and address.
fn import_id(name: &str, adapter: &str, address: u8, adapters: &[AdapterInfo]) -> Option<String> {
    let candidates: Vec<&Card> = CARDS
        .iter()
        .filter(|card| card.name == name && card.address == address)
        .collect();

    if candidates.is_empty() {
        return None;
    }

    if let Some(info) = adapters
        .iter()
        .find(|info| same_text(&info.name, adapter))
        .filter(|info| candidates.iter().any(|card| card.matches(info)))
    {
        return Some(id::i2c_pci(info, address));
    }

    match candidates.as_slice() {
        [card] => Some(card.device_id(address)),
        _ => None,
    }
}

/// Equal after normalising whitespace.
fn same_text(a: &str, b: &str) -> bool {
    a.split_whitespace().eq(b.split_whitespace())
}

/// A detected card.
struct FusionGpu {
    info: DeviceInfo,
    bus: SharedBus,
    address: u8,
}

impl Device for FusionGpu {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{} takes 1 colour, got {}",
                self.info.name,
                colors.len()
            )));
        };

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: self.address,
        };

        write_color(&mut port, self.address, *color)
            .map_err(|err| Error::io(format!("writing the colour to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        fusion_gpu_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = fusion_gpu_modes();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: self.address,
        };

        write_mode(&mut port, self.address, mode, settings, colors).map_err(|err| {
            Error::io(
                format!("setting the {} mode of {}", mode.name, self.info.name),
                err,
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode};
    use crate::openrgb;
    use std::path::PathBuf;

    /// A scripted card: records sent bytes, answers reads from a queue.
    #[derive(Default)]
    struct Fake {
        ack: bool,
        answers: Vec<u8>,
        sent: Vec<u8>,
        reads: usize,
    }

    impl Port for Fake {
        fn send_byte(&mut self, value: u8) -> io::Result<()> {
            if !self.ack {
                return Err(io::Error::other("no ack"));
            }

            self.sent.push(value);
            Ok(())
        }

        fn receive_byte(&mut self) -> io::Result<u8> {
            let value = self.answers.get(self.reads).copied();
            self.reads += 1;
            value.ok_or_else(|| io::Error::other("nak"))
        }
    }

    fn fake(answers: &[u8]) -> Fake {
        Fake {
            ack: true,
            answers: answers.to_vec(),
            ..Fake::default()
        }
    }

    #[test]
    fn table_matches_openrgb() {
        assert_eq!(CARDS.len(), 87);
        assert_eq!(CARDS[0].name, "Gigabyte GTX 1050 G1 Gaming");
        assert_eq!(
            (CARDS[0].device, CARDS[0].subsystem_device, CARDS[0].address),
            (0x1C81, 0x372B, 0x47)
        );

        let last = CARDS.last().unwrap();
        assert_eq!(last.name, "Gigabyte GeForce RTX 4070 Ti SUPER EAGLE OC");
        assert_eq!(last.address, 0x71);

        for card in CARDS {
            assert!(
                matches!(card.address, 0x32 | 0x47 | 0x48 | 0x55 | 0x62 | 0x63 | 0x71),
                "{}: unexpected address 0x{:02x}",
                card.name,
                card.address
            );
        }
    }

    #[test]
    fn identification_accepts_known_answers() {
        for second in [0x10, 0x11, 0x12, 0x14] {
            let mut port = fake(&[0xAB, second, 0, 0]);
            assert!(is_controller(&mut port, 0x47));
            assert_eq!(port.sent, vec![0xAB, 0, 0, 0]);
            assert_eq!(port.reads, 4);
        }
    }

    #[test]
    fn identification_rejects_wrong_answers() {
        assert!(!is_controller(&mut fake(&[0xAB, 0x13, 0, 0]), 0x47));
        assert!(!is_controller(&mut fake(&[0xAA, 0x10, 0, 0]), 0x47));
        assert!(!is_controller(&mut fake(&[]), 0x47));
        assert!(!is_controller(&mut Fake::default(), 0x47));
    }

    #[test]
    fn address_0x48_is_never_checked_once_it_acknowledges() {
        assert!(is_controller(&mut fake(&[0x00, 0x00, 0, 0]), 0x48));
        assert!(!is_controller(&mut Fake::default(), 0x48));
    }

    #[test]
    fn address_0x62_pads_identification_and_commands() {
        let mut port = fake(&[0xAB, 0x10, 0, 0]);
        assert!(is_controller(&mut port, 0x62));
        assert_eq!(port.sent, vec![0xAB, 0, 0, 0, 0, 0, 0, 0]);

        let mut port = fake(&[]);
        write_color(&mut port, 0x62, Rgb::new(1, 2, 3)).unwrap();
        assert_eq!(
            port.sent,
            vec![
                0x88, 0x01, 0x00, 0x63, 0, 0, 0, 0, // mode
                0x40, 1, 2, 3, 0, 0, 0, 0, // colour
            ]
        );
    }

    fn mode_bytes(
        address: u8,
        name: &str,
        change: impl FnOnce(&mut ModeSettings),
        colors: &[Rgb],
    ) -> Vec<u8> {
        let modes = fusion_gpu_modes();
        let index = find_mode(&modes, name).unwrap();
        let mut settings = modes[index].defaults.clone();
        change(&mut settings);

        let mut port = fake(&[]);
        write_mode(&mut port, address, &modes[index], &settings, colors).unwrap();
        port.sent
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = fusion_gpu_modes();
        assert!(check_modes(&modes).is_empty());

        let values: Vec<(&str, u32)> = modes
            .iter()
            .map(|mode| (mode.name.as_str(), mode.value))
            .collect();
        assert_eq!(
            values,
            vec![
                ("Direct", 0x01),
                ("Breathing", 0x02),
                ("Flashing", 0x04),
                ("Dual Flashing", 0x08),
                ("Color Cycle", 0x10),
                ("Spectrum Cycle", 0x11),
            ]
        );

        let direct = &modes[0];
        assert!(!direct.has_speed() && direct.has_brightness());
        assert_eq!(direct.defaults.color_mode, ColorMode::PerLed);
        assert_eq!(direct.defaults.brightness, 0x63);

        let breathing = &modes[1];
        assert_eq!(
            (
                breathing.speed_min,
                breathing.speed_max,
                breathing.defaults.speed
            ),
            (0, 9, 5)
        );

        assert!(modes[4..]
            .iter()
            .all(|mode| mode.defaults.color_mode == ColorMode::None));
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
    }

    #[test]
    fn direct_mode_equals_the_colour_write_at_full_brightness() {
        assert_eq!(
            mode_bytes(0x47, "Direct", |_| {}, &[Rgb::new(255, 0, 128)]),
            vec![0x88, 0x01, 0x00, 0x63, 0x40, 255, 0, 128]
        );
    }

    #[test]
    fn effects_send_speed_brightness_and_the_colour() {
        assert_eq!(
            mode_bytes(
                0x47,
                "Breathing",
                |settings| {
                    settings.speed = 9;
                    settings.brightness = 0x20;
                },
                &[Rgb::new(1, 2, 3)]
            ),
            vec![0x88, 0x02, 0x09, 0x20, 0x40, 1, 2, 3]
        );
        assert_eq!(
            mode_bytes(0x47, "Dual Flashing", |_| {}, &[Rgb::new(4, 5, 6)]),
            vec![0x88, 0x08, 0x05, 0x63, 0x40, 4, 5, 6]
        );
        assert_eq!(
            mode_bytes(0x47, "Flashing", |_| {}, &[Rgb::WHITE])[..4],
            [0x88, 0x04, 0x05, 0x63]
        );
    }

    #[test]
    fn colourless_modes_leave_the_colour_register_alone() {
        assert_eq!(
            mode_bytes(0x47, "Color Cycle", |_| {}, &[Rgb::WHITE]),
            vec![0x88, 0x10, 0x05, 0x63]
        );
        assert_eq!(
            mode_bytes(
                0x47,
                "Spectrum Cycle",
                |settings| settings.speed = 0,
                &[Rgb::WHITE]
            ),
            vec![0x88, 0x11, 0x00, 0x63]
        );
    }

    #[test]
    fn mode_commands_are_padded_at_0x62_and_never_save() {
        let sent = mode_bytes(0x62, "Breathing", |_| {}, &[Rgb::new(1, 2, 3)]);
        assert_eq!(
            sent,
            vec![
                0x88, 0x02, 0x05, 0x63, 0, 0, 0, 0, // mode
                0x40, 1, 2, 3, 0, 0, 0, 0, // colour
            ]
        );

        for name in [
            "Direct",
            "Breathing",
            "Flashing",
            "Dual Flashing",
            "Color Cycle",
        ] {
            assert!(!mode_bytes(0x47, name, |_| {}, &[Rgb::WHITE]).contains(&0xAA));
        }
    }

    #[test]
    fn colour_modes_reject_a_wrong_colour_count() {
        let modes = fusion_gpu_modes();
        let mut port = fake(&[]);
        let settings = modes[1].defaults.clone();

        assert!(write_mode(&mut port, 0x47, &modes[1], &settings, &[]).is_err());
        assert!(port.sent.is_empty());
    }

    #[test]
    fn colour_commands_are_unpadded_elsewhere_and_never_save() {
        let mut port = fake(&[]);
        write_color(&mut port, 0x47, Rgb::new(255, 0, 128)).unwrap();
        assert_eq!(port.sent, vec![0x88, 0x01, 0x00, 0x63, 0x40, 255, 0, 128]);
        assert!(!port.sent.contains(&0xAA));
    }

    fn adapter(name: &str, device: u16, subsystem_device: u16) -> AdapterInfo {
        AdapterInfo {
            number: 5,
            name: name.to_string(),
            dev_path: PathBuf::from("/dev/i2c-5"),
            pci_vendor: 0x10DE,
            pci_device: device,
            pci_subsystem_vendor: 0x1458,
            pci_subsystem_device: subsystem_device,
            port_id: 1,
        }
    }

    #[test]
    fn import_resolves_the_adapter_of_ambiguous_names() {
        // "RTX 3060 EAGLE OC" is registered for two device ids
        let adapters = [adapter("NVIDIA i2c adapter 1 at 1:00.0", 0x2503, 0x4072)];
        let name = "Gigabyte GeForce RTX 3060 EAGLE OC";
        let eagle: Vec<&Card> = CARDS.iter().filter(|card| card.name == name).collect();
        assert!(eagle.len() > 1);

        // Whitespace differences (a newline from sysfs) do not matter
        let id = import_id(name, "NVIDIA i2c adapter 1 at 1:00.0\n", 0x63, &adapters);
        assert_eq!(id.as_deref(), Some("i2c-pci:10de:2503:1458:4072:0x63"));

        // Unknown system and ambiguous name: no guess
        assert_eq!(import_id(name, "other", 0x63, &adapters), None);
        // Wrong address: not our card
        assert_eq!(
            import_id(name, "NVIDIA i2c adapter 1 at 1:00.0", 0x47, &adapters),
            None
        );
    }

    #[test]
    fn import_without_a_system_uses_unique_cards() {
        let id = import_id("Gigabyte GTX 1050 G1 Gaming", "whatever", 0x47, &[]);
        assert_eq!(id.as_deref(), Some("i2c-pci:10de:1c81:1458:372b:0x47"));
        assert_eq!(import_id("Not a card", "x", 0x47, &[]), None);
    }

    #[test]
    fn imports_an_openrgb_controller() {
        let profile = r#"{"controllers":[{
            "name":"Gigabyte GTX 1050 G1 Gaming",
            "location":"I2C: NVIDIA i2c adapter 1 at 1:00.0 (/dev/i2c-5), address 0x47",
            "active_mode":0,"modes":[{"name":"Direct"}],"colors":[255]}]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let config = GigabyteFusionGpu.import_openrgb(&controllers[0]);

        // The result depends on the adapters of the machine running the
        // test, but a unique card always resolves
        assert_eq!(config.map(|c| c.colors), Some(vec![Rgb::new(255, 0, 0)]));
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // `FusionGpu` holds a real SMBus handle; set_mode runs `write_mode`
        // and set_colors runs `write_color`, which is stateless and starts
        // with the static mode command at full brightness.
        let color = Rgb::new(9, 8, 7);
        let mut fresh = fake(&[]);
        write_color(&mut fresh, 0x47, color).unwrap();

        for name in [
            "Breathing",
            "Flashing",
            "Dual Flashing",
            "Color Cycle",
            "Spectrum Cycle",
        ] {
            let mut port = fake(&[]);
            let modes = fusion_gpu_modes();
            let mode = &modes[find_mode(&modes, name).unwrap()];
            write_mode(&mut port, 0x47, mode, &mode.defaults, &[color]).unwrap();
            let before = port.sent.len();
            write_color(&mut port, 0x47, color).unwrap();

            assert_eq!(port.sent[before..], fresh.sent[..], "{name}");
        }
        assert_eq!(fresh.sent[..4], [0x88, 0x01, 0x00, 0x63]);
    }
}
