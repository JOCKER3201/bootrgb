// SPDX-License-Identifier: GPL-2.0-or-later
//
//! ASRock Radeon RX 7000/9000 series graphics cards, lit through the AMD
//! GPU I2C adapters.
//!
//! Ported from OpenRGB's `ASRockGPUSMBusController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB; the
//! protocol was taken from SignalRGB's "ASRock GPU" plugin): the cards it
//! registers, the channel query and the colour packet.
//!
//! Detection (OpenRGB `REGISTER_I2C_PCI_DETECTOR`, address 0x36 on an
//! adapter whose PCI ids match one of the cards below exactly):
//!
//! 1. AMD adapters must be one of the GPU's OEM buses, named like
//!    `AMDGPU DM i2c OEM bus`, `AMDGPU i2c bit bus OEM 0x97` or `AMD ADL`
//!    (OpenRGB `is_amd_gpu_i2c_bus`); other buses of the card are skipped.
//! 2. Two queries are sent as raw 12-byte I2C writes and answered by raw
//!    32-byte reads, 20 ms apart: command 0x14 sub-command 0x01 (enabled
//!    channels, bitmap in response bytes 4-5) and sub-command 0x02 (LED
//!    counts, byte 4 + channel). The card is accepted only when at least
//!    one channel is enabled.
//!
//! There is no separate presence probe: the query packets are the only
//! writes of detection, and OpenRGB sends them to the address unprobed as
//! well. They are read requests and change no lighting state, so they are
//! also sent during a dry run (the channel list cannot be read otherwise).
//!
//! Colours: every enabled channel is one single-LED zone, set with command
//! 0x10 in the firmware's static mode (1) at full brightness. This
//! controller has no saving command and none is sent.
//!
//! Modes: OpenRGB offers exactly one, "Direct" (value 0, per-LED colours);
//! its `DeviceUpdateMode()` just calls `DeviceUpdateLEDs()`, so
//! [`Device::set_mode`] does what [`Device::set_colors`] does. The firmware
//! effects of the card (SignalRGB's plugin has none either) are not ported.

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use crate::pci::ATI_VEN;
use crate::smbus::{self, Adapter, AdapterInfo, Bus, SharedBus};

/// I2C address of the lighting controller.
const ADDRESS: u8 = 0x36;

const SUBSYSTEM_VENDOR_ASROCK: u16 = 0x1849;

const DEVICE_NAVI31: u16 = 0x744C;
const DEVICE_NAVI44: u16 = 0x7590;
const DEVICE_NAVI48: u16 = 0x7550;

/// Command and sub-commands of the channel queries.
const CMD_QUERY: u8 = 0x14;
const QUERY_CHANNELS: u8 = 0x01;
const QUERY_LED_COUNTS: u8 = 0x02;
/// Command that sets a channel's colour; the sub-command is the channel.
const CMD_COLOR: u8 = 0x10;

const PACKET_LEN: usize = 12;
const RESPONSE_LEN: usize = 32;
/// Data bytes that fit in a packet after command, 0 and sub-command.
const PACKET_DATA_LEN: usize = 9;
const CHANNEL_BITS: usize = 16;
/// Offset of the payload in a response.
const RESPONSE_PAYLOAD: usize = 4;

const MODE_STATIC: u8 = 0x01;
const EFFECT_SPEED: u8 = 0x80;
const BRIGHTNESS_FULL: u8 = 0xFF;
const DIRECTION: u8 = 0x00;
/// An unknown constant of the SignalRGB protocol.
const UNKNOWN_CONSTANT: u8 = 0x1A;

const CHANNEL_ARGB_HEADER: u8 = 3;
const CHANNEL_TOP_SIDE: u8 = 6;
const CHANNEL_FAN: u8 = 7;

const QUERY_DELAY: Duration = Duration::from_millis(20);

/// Names of the AMD OEM buses that carry the lighting controller; a bus
/// matches when its name starts with one of them.
const AMD_OEM_BUS_PREFIXES: [&str; 3] = [
    "AMD ADL",
    "AMDGPU DM i2c OEM bus",
    "AMDGPU i2c bit bus OEM 0x97",
];

/// One card the OpenRGB detector registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    device: u16,
    subsystem_device: u16,
}

const MODELS: [Model; 6] = [
    Model {
        name: "ASRock Radeon RX 7900 XTX Phantom Gaming",
        device: DEVICE_NAVI31,
        subsystem_device: 0x5304,
    },
    Model {
        name: "ASRock Radeon RX 7900 XTX Taichi 24GB OC",
        device: DEVICE_NAVI31,
        subsystem_device: 0x5305,
    },
    Model {
        name: "ASRock Radeon RX 9070 XT Steel Legend",
        device: DEVICE_NAVI48,
        subsystem_device: 0x5403,
    },
    Model {
        name: "ASRock Radeon RX 9070 XT Steel Legend Dark",
        device: DEVICE_NAVI48,
        subsystem_device: 0x5414,
    },
    Model {
        name: "ASRock Radeon RX 9070 XT Taichi 16GB OC",
        device: DEVICE_NAVI48,
        subsystem_device: 0x5401,
    },
    Model {
        name: "ASRock Radeon RX 9060 XT Steel Legend",
        device: DEVICE_NAVI44,
        subsystem_device: 0x5407,
    },
];

impl Model {
    fn matches(&self, adapter: &AdapterInfo) -> bool {
        adapter.matches_pci(
            ATI_VEN,
            self.device,
            SUBSYSTEM_VENDOR_ASROCK,
            self.subsystem_device,
        )
    }

    fn device_id(&self, address: u8) -> String {
        format!(
            "i2c-pci:{:04x}:{:04x}:{:04x}:{:04x}:0x{address:02x}",
            ATI_VEN, self.device, SUBSYSTEM_VENDOR_ASROCK, self.subsystem_device
        )
    }
}

/// OpenRGB `is_amd_gpu_i2c_bus`.
fn is_amd_gpu_i2c_bus(name: &str) -> bool {
    AMD_OEM_BUS_PREFIXES
        .iter()
        .any(|prefix| name.starts_with(prefix))
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(AsrockGpu)]
}

/// An enabled lighting channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Channel {
    index: u8,
    /// LED count the card reports (informational: a channel is one zone).
    leds: u8,
}

impl Channel {
    fn zone_name(&self) -> String {
        match self.index {
            CHANNEL_ARGB_HEADER => "ARGB Header".to_string(),
            CHANNEL_TOP_SIDE => "Top Side".to_string(),
            CHANNEL_FAN => "Fan".to_string(),
            other => format!("Channel {other}"),
        }
    }
}

/// The raw I2C accesses the driver needs, so the detection and write logic
/// can be tested without hardware.
trait Port {
    fn write(&mut self, bytes: &[u8]) -> io::Result<()>;
    fn read(&mut self, buffer: &mut [u8]) -> io::Result<()>;
    fn pause(&mut self, duration: Duration);
}

/// A locked bus and the controller address.
struct BusPort<'a> {
    bus: &'a mut Bus,
    address: u8,
}

impl Port for BusPort<'_> {
    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.bus.i2c_write(self.address, bytes)
    }

    fn read(&mut self, buffer: &mut [u8]) -> io::Result<()> {
        self.bus.i2c_read(self.address, buffer)
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

/// OpenRGB `WriteBlock`: `[command, 0, subcommand, data...]`, at most nine
/// data bytes, padded with zeros to 12 bytes.
fn packet(command: u8, subcommand: u8, data: &[u8]) -> [u8; PACKET_LEN] {
    let mut packet = [0; PACKET_LEN];
    packet[0] = command;
    packet[2] = subcommand;

    let length = data.len().min(PACKET_DATA_LEN);
    packet[3..3 + length].copy_from_slice(&data[..length]);
    packet
}

/// The channel bitmap in a query response (bytes 4 and 5).
fn channel_bits(response: &[u8; RESPONSE_LEN]) -> u16 {
    u16::from(response[RESPONSE_PAYLOAD]) | u16::from(response[RESPONSE_PAYLOAD + 1]) << 8
}

/// The enabled channels from the two query responses, lowest bit first.
fn parse_channels(channels: &[u8; RESPONSE_LEN], led_counts: &[u8; RESPONSE_LEN]) -> Vec<Channel> {
    let bits = channel_bits(channels);

    (0..CHANNEL_BITS)
        .filter(|bit| bits & (1 << bit) != 0)
        .map(|bit| Channel {
            index: bit as u8,
            leds: led_counts[RESPONSE_PAYLOAD + bit],
        })
        .collect()
}

fn query(port: &mut dyn Port, subcommand: u8) -> io::Result<[u8; RESPONSE_LEN]> {
    port.write(&packet(CMD_QUERY, subcommand, &[]))?;
    port.pause(QUERY_DELAY);

    let mut response = [0; RESPONSE_LEN];
    port.read(&mut response)?;
    Ok(response)
}

/// OpenRGB `DetectChannels`: `None` when a query fails or no channel is
/// enabled.
fn detect_channels(port: &mut dyn Port) -> Option<Vec<Channel>> {
    let channels = query(port, QUERY_CHANNELS).ok()?;
    let led_counts = query(port, QUERY_LED_COUNTS).ok()?;
    let found = parse_channels(&channels, &led_counts);

    if found.is_empty() {
        None
    } else {
        Some(found)
    }
}

/// The colour packet of OpenRGB `SetChannelColor`.
fn color_packet(channel: u8, color: Rgb) -> [u8; PACKET_LEN] {
    packet(
        CMD_COLOR,
        channel,
        &[
            MODE_STATIC,
            color.r,
            color.g,
            color.b,
            EFFECT_SPEED,
            BRIGHTNESS_FULL,
            DIRECTION,
            UNKNOWN_CONSTANT,
        ],
    )
}

fn write_channels(port: &mut dyn Port, channels: &[Channel], colors: &[Rgb]) -> io::Result<()> {
    for (channel, &color) in channels.iter().zip(colors) {
        port.write(&color_packet(channel.index, color))?;
    }

    Ok(())
}

struct AsrockGpu;

impl AsrockGpu {
    fn detect_on(
        &self,
        ctx: &mut DetectContext,
        adapter: &Adapter,
        model: &Model,
    ) -> Option<AsrockCard> {
        // OpenRGB skips the other i2c buses of an AMD card
        if adapter.info.pci_vendor == ATI_VEN && !is_amd_gpu_i2c_bus(&adapter.info.name) {
            return None;
        }

        let channels = {
            let mut bus = smbus::lock(&adapter.bus);
            let mut port = BusPort {
                bus: &mut bus,
                address: ADDRESS,
            };
            detect_channels(&mut port)
        };

        let Some(channels) = channels else {
            ctx.log(format!(
                "{}: no active channels on {} address 0x{ADDRESS:02x}, not registered",
                model.name, adapter.info.name
            ));
            return None;
        };

        if !ctx.claim(format!("i2c-{}:0x{ADDRESS:02x}", adapter.info.number)) {
            return None;
        }

        let info = DeviceInfo {
            id: model.device_id(ADDRESS),
            name: model.name.to_string(),
            vendor: "ASRock".to_string(),
            kind: DeviceKind::Gpu,
            location: format!(
                "{} ({}), address 0x{ADDRESS:02x}",
                adapter.info.dev_path.display(),
                adapter.info.name
            ),
            driver: self.name().to_string(),
            zones: channels
                .iter()
                .map(|channel| ZoneInfo::fixed(channel.zone_name(), 1))
                .collect(),
        };

        Some(AsrockCard {
            info,
            bus: adapter.bus.clone(),
            channels,
        })
    }
}

impl Driver for AsrockGpu {
    fn name(&self) -> &'static str {
        "asrock_gpu"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let adapters: Vec<Adapter> = ctx.adapters().to_vec();
        let mut found: Vec<AsrockCard> = Vec::new();

        // OpenRGB walks the detectors, then the buses
        for model in &MODELS {
            for adapter in adapters
                .iter()
                .filter(|adapter| model.matches(&adapter.info))
            {
                if let Some(mut card) = self.detect_on(ctx, adapter, model) {
                    // Two identical cards share their PCI ids
                    let same = found
                        .iter()
                        .filter(|other| other.info.name == card.info.name)
                        .count();

                    if same > 0 {
                        card.info.id = format!("{}#{}", card.info.id, same + 1);
                    }

                    found.push(card);
                }
            }
        }

        found
            .into_iter()
            .map(|card| Box::new(card) as Box<dyn Device>)
            .collect()
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let model = MODELS.iter().find(|model| model.name == controller.name)?;
        let (_, address) = controller.i2c_location()?;
        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(
            model.device_id(address),
            model.name,
            colors,
        ))
    }
}

/// OpenRGB's `Direct` mode value and its position in the list.
const MODE_DIRECT_VALUE: u32 = 0;
const MODE_DIRECT_INDEX: usize = 0;

/// The card's only mode (OpenRGB `RGBController_ASRockGPUSMBus`).
fn direct_modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", MODE_DIRECT_VALUE).with_per_led_colors()]
}

/// A detected card.
struct AsrockCard {
    info: DeviceInfo,
    bus: SharedBus,
    channels: Vec<Channel>,
}

impl Device for AsrockCard {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.info.led_count() {
            return Err(Error::protocol(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.info.led_count(),
                colors.len()
            )));
        }

        let mut bus = smbus::lock(&self.bus);
        let mut port = BusPort {
            bus: &mut bus,
            address: ADDRESS,
        };

        write_channels(&mut port, &self.channels, colors)
            .map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        direct_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        if index != MODE_DIRECT_INDEX {
            return Err(Error::unsupported(format!(
                "{} has no mode {index}",
                self.info.name
            )));
        }

        self.set_colors(colors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeFlags};
    use crate::openrgb;

    /// A scripted card: answers reads in order and records writes.
    #[derive(Default)]
    struct Fake {
        responses: Vec<io::Result<[u8; RESPONSE_LEN]>>,
        reads: usize,
        writes: Vec<Vec<u8>>,
        pauses: Vec<Duration>,
        fail_write: Option<usize>,
    }

    impl Port for Fake {
        fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
            if self.fail_write == Some(self.writes.len()) {
                return Err(io::Error::other("write failed"));
            }

            self.writes.push(bytes.to_vec());
            Ok(())
        }

        fn read(&mut self, buffer: &mut [u8]) -> io::Result<()> {
            let index = self.reads;
            self.reads += 1;

            match self.responses.get(index) {
                Some(Ok(response)) => {
                    buffer.copy_from_slice(response);
                    Ok(())
                }
                _ => Err(io::Error::other("nak")),
            }
        }

        fn pause(&mut self, duration: Duration) {
            self.pauses.push(duration);
        }
    }

    fn response(payload: &[u8]) -> io::Result<[u8; RESPONSE_LEN]> {
        let mut bytes = [0; RESPONSE_LEN];
        bytes[RESPONSE_PAYLOAD..RESPONSE_PAYLOAD + payload.len()].copy_from_slice(payload);
        Ok(bytes)
    }

    #[test]
    fn model_table_matches_openrgb() {
        assert_eq!(MODELS.len(), 6);
        assert_eq!(MODELS[0].name, "ASRock Radeon RX 7900 XTX Phantom Gaming");
        assert_eq!(
            MODELS[0].device_id(0x36),
            "i2c-pci:1002:744c:1849:5304:0x36"
        );
        assert_eq!(
            MODELS[3].device_id(0x36),
            "i2c-pci:1002:7550:1849:5414:0x36"
        );
        assert_eq!(
            MODELS[5].device_id(0x36),
            "i2c-pci:1002:7590:1849:5407:0x36"
        );

        let subsystems: Vec<u16> = MODELS.iter().map(|model| model.subsystem_device).collect();
        assert_eq!(subsystems, [0x5304, 0x5305, 0x5403, 0x5414, 0x5401, 0x5407]);
    }

    #[test]
    fn amd_oem_buses_are_recognised() {
        assert!(is_amd_gpu_i2c_bus("AMDGPU DM i2c OEM bus"));
        assert!(is_amd_gpu_i2c_bus("AMDGPU i2c bit bus OEM 0x97"));
        assert!(is_amd_gpu_i2c_bus("AMD ADL"));
        assert!(!is_amd_gpu_i2c_bus("AMDGPU DM aux hw bus 2"));
        assert!(!is_amd_gpu_i2c_bus("card AMDGPU DM i2c OEM bus"));
        assert!(!is_amd_gpu_i2c_bus(""));
    }

    #[test]
    fn packets_have_the_signalrgb_layout() {
        assert_eq!(
            packet(0x14, 0x01, &[]),
            [0x14, 0, 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0]
        );

        // More than nine data bytes are cut off
        let long = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
        assert_eq!(
            packet(0x10, 2, &long),
            [0x10, 0, 2, 1, 2, 3, 4, 5, 6, 7, 8, 9]
        );

        assert_eq!(
            color_packet(6, Rgb::new(0x11, 0x22, 0x33)),
            [0x10, 0, 6, 1, 0x11, 0x22, 0x33, 0x80, 0xFF, 0, 0x1A, 0]
        );
    }

    #[test]
    fn detects_the_enabled_channels() {
        // Channels 3 and 7 (bits 3 and 7 = 0x88), 30 and 8 LEDs
        let mut led_counts = [0; 16];
        led_counts[3] = 30;
        led_counts[7] = 8;

        let mut fake = Fake {
            responses: vec![response(&[0x88, 0x00]), response(&led_counts)],
            ..Fake::default()
        };

        let channels = detect_channels(&mut fake).unwrap();
        assert_eq!(
            channels,
            [
                Channel { index: 3, leds: 30 },
                Channel { index: 7, leds: 8 }
            ]
        );
        assert_eq!(channels[0].zone_name(), "ARGB Header");
        assert_eq!(channels[1].zone_name(), "Fan");

        // Two queries, each followed by a 20 ms wait; nothing else is written
        assert_eq!(
            fake.writes,
            [
                packet(0x14, 0x01, &[]).to_vec(),
                packet(0x14, 0x02, &[]).to_vec()
            ]
        );
        assert_eq!(fake.pauses, [QUERY_DELAY; 2]);
    }

    #[test]
    fn the_high_channel_byte_counts() {
        // Bit 9 = channel 9 (0x0200)
        let mut fake = Fake {
            responses: vec![response(&[0x40, 0x02]), response(&[])],
            ..Fake::default()
        };

        let channels = detect_channels(&mut fake).unwrap();
        assert_eq!(
            channels
                .iter()
                .map(|channel| channel.index)
                .collect::<Vec<_>>(),
            [6, 9]
        );
        assert_eq!(channels[0].zone_name(), "Top Side");
        assert_eq!(channels[1].zone_name(), "Channel 9");
    }

    #[test]
    fn rejects_cards_without_channels_or_answers() {
        let mut fake = Fake {
            responses: vec![response(&[0, 0]), response(&[])],
            ..Fake::default()
        };
        assert_eq!(detect_channels(&mut fake), None);

        // First read fails: the second query is never sent
        let mut fake = Fake::default();
        assert_eq!(detect_channels(&mut fake), None);
        assert_eq!(fake.writes.len(), 1);

        // First write fails
        let mut fake = Fake {
            responses: vec![response(&[0xFF, 0xFF]), response(&[])],
            fail_write: Some(0),
            ..Fake::default()
        };
        assert_eq!(detect_channels(&mut fake), None);
        assert_eq!(fake.reads, 0);
    }

    #[test]
    fn writes_one_packet_per_channel() {
        let channels = [
            Channel { index: 3, leds: 30 },
            Channel { index: 7, leds: 8 },
        ];
        let mut fake = Fake::default();
        write_channels(
            &mut fake,
            &channels,
            &[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)],
        )
        .unwrap();

        assert_eq!(fake.writes.len(), 2);
        assert_eq!(fake.writes[0][..8], [0x10, 0, 3, 1, 1, 2, 3, 0x80]);
        assert_eq!(fake.writes[1][..8], [0x10, 0, 7, 1, 4, 5, 6, 0x80]);
        assert!(fake.writes.iter().all(|write| write.len() == PACKET_LEN));
    }

    #[test]
    fn imports_the_openrgb_controller() {
        let profile = r#"{"controllers": [
            {"name": "ASRock Radeon RX 9070 XT Taichi 16GB OC", "vendor": "ASRock",
             "active_mode": 0, "modes": [{"name": "Direct"}],
             "location": "I2C: AMDGPU DM i2c OEM bus (/dev/i2c-8), address 0x36",
             "colors": [255, 65280, 16711680]},
            {"name": "ASRock Radeon RX 6800", "location": "I2C: x (/dev/i2c-1), address 0x36",
             "colors": [1]}
        ]}"#;

        let result = openrgb::import(profile, &drivers()).unwrap();
        let devices = &result.config.devices;

        assert_eq!(devices.len(), 1);
        assert_eq!(devices[0].id, "i2c-pci:1002:7550:1849:5401:0x36");
        assert_eq!(
            devices[0].colors,
            vec![
                Rgb::new(255, 0, 0),
                Rgb::new(0, 255, 0),
                Rgb::new(0, 0, 255)
            ]
        );
        assert_eq!(result.skipped.len(), 1);
    }

    #[test]
    fn the_only_mode_is_direct() {
        let modes = direct_modes();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);

        let direct = &modes[0];
        assert_eq!(direct.name, "Direct");
        assert_eq!(direct.value, 0);
        assert_eq!(direct.flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(direct.defaults.color_mode, ColorMode::PerLed);
        assert!(!direct.saves_automatically());
    }

    #[test]
    fn direct_mode_sends_the_colour_packets() {
        // `set_mode` forwards to `set_colors`, which is `write_channels`
        let channels = [Channel { index: 6, leds: 1 }, Channel { index: 7, leds: 1 }];
        let mut fake = Fake::default();
        write_channels(
            &mut fake,
            &channels,
            &[Rgb::new(9, 8, 7), Rgb::new(6, 5, 4)],
        )
        .unwrap();

        assert_eq!(
            fake.writes,
            [
                color_packet(6, Rgb::new(9, 8, 7)).to_vec(),
                color_packet(7, Rgb::new(6, 5, 4)).to_vec(),
            ]
        );
    }

    #[test]
    fn set_mode_checks_its_arguments_before_touching_the_bus() {
        let mut card = AsrockCard {
            info: DeviceInfo {
                id: "i2c-pci:test".into(),
                name: "ASRock Test".into(),
                vendor: "ASRock".into(),
                kind: DeviceKind::Gpu,
                location: String::new(),
                driver: "asrock_gpu".into(),
                zones: vec![ZoneInfo::fixed("Fan", 1)],
            },
            bus: std::sync::Arc::new(std::sync::Mutex::new(
                Bus::open(std::path::Path::new("/dev/null"), false)
                    .expect("/dev/null opens for reading and writing"),
            )),
            channels: vec![Channel { index: 7, leds: 1 }],
        };
        let settings = card.modes()[0].defaults.clone();

        assert!(card.set_mode(1, &settings, &[Rgb::WHITE]).is_err());
        // One colour per channel is required, as for `set_colors`
        assert!(card.set_mode(0, &settings, &[]).is_err());
    }
}
