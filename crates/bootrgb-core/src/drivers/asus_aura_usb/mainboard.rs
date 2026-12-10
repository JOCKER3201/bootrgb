//! ASUS Aura USB motherboard controllers, the ROG AURA Terminal and the ROG
//! Strix LC III pump (OpenRGB `AuraUSBController`, `AuraMainboardController`,
//! `AuraAddressableController`, `RGBController_AuraUSB`,
//! `RGBController_AuraMainboard`).
//!
//! Reports are 65 bytes with report id 0xEC.
//!
//! Detection (as OpenRGB's controller constructors), per matching node:
//! 1. `[0xEC, 0x82]` firmware version request, one answer read (only the
//!    answer is used, for the log);
//! 2. `[0xEC, 0xB0]` configuration table request; the answer must have
//!    byte 1 == 0x30, the table is bytes 4..64. Without it the node is not
//!    a device (OpenRGB frees the controller in that case).
//!
//! Both requests only read. Mainboard-type controllers get OpenRGB's
//! `SetGen1` write `[0xEC, 0x52, 0x53, 0x00, 0x01]`, which OpenRGB sends in
//! the constructor; bootrgb sends it before the first colour write instead.
//!
//! Layout: mainboard controllers have one fixed "Aura Mainboard" zone with
//! `table[0x1B]` LEDs (direct channel 4) followed by `table[0x02]`
//! addressable headers (direct channel = header index); Terminal and the
//! "Addressable" controllers only have the headers. Headers are resizable
//! from 0 to 500 LEDs and start empty, as in OpenRGB.
//!
//! Colours: on the first write, the Direct effect (0xFF) is selected per
//! non-empty zone (mainboard `[0xEC, 0x35, effect channel, 0, 0, 0xFF]`,
//! addressable `[0xEC, 0x3B, channel, 0, 0xFF, 0, 0, 0]`), then every zone
//! streams `[0xEC, 0x40, channel | flags, offset, count, R, G, B, ...]`
//! with up to 20 LEDs per report, 0x80 (apply) on the last report and the
//! 8-bit overflow flag 0x10 past LED 255.
//!
//! Never sent: the commit `[0xEC, 0x3F, 0x55]` and shutdown effects (both
//! only on OpenRGB's "Save to device").

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::openrgb::OpenRgbController;

use super::{any, detect_nodes, device_info, import_hid, open, pu, query, write, Entry, Transport};

const NAME: &str = "asus_aura_usb_mainboard";

const REPORT_ID: u8 = 0xEC;
const REQUEST_FIRMWARE_VERSION: u8 = 0x82;
const REQUEST_CONFIG_TABLE: u8 = 0xB0;
const CONTROL_MODE_DIRECT: u8 = 0x40;
const MAINBOARD_CONTROL_MODE_EFFECT: u8 = 0x35;
const ADDRESSABLE_CONTROL_MODE_EFFECT: u8 = 0x3B;
const DIRECT_CMD_APPLY: u8 = 0x80;
const DIRECT_CMD_8BIT_OVERFLOW: u8 = 0x10;
const MODE_DIRECT: u8 = 0xFF;
const LEDS_PER_PACKET: usize = 0x14;
const ADDRESSABLE_MAX_LEDS: usize = 500;
const PACKET_LEN: usize = 65;

/// Which controller class OpenRGB builds for a registration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Class {
    /// `AuraAddressableController` named "ASUS <board> Addressable".
    Addressable,
    /// `AuraAddressableController` with the registered name (Terminal).
    Terminal,
    /// `AuraMainboardController` named "ASUS <board>".
    Mainboard,
    /// `AuraMainboardController` with the registered name (Strix LC III).
    LiquidCooler,
}

pub(super) const ENTRIES: [Entry; 11] = [
    any("ASUS Aura Addressable", 0x1867),
    any("ASUS Aura Addressable", 0x1872),
    any("ASUS Aura Addressable", 0x18A3),
    any("ASUS Aura Addressable", 0x18A5),
    any("ASUS ROG Strix LC III", 0x1B29),
    any("ASUS Aura Motherboard", 0x18F3),
    any("ASUS Aura Motherboard", 0x1939),
    pu("ASUS Aura Motherboard", 0x19AF, 0xFF72, 0x00A1),
    any("ASUS Aura Motherboard", 0x1AA6),
    any("ASUS Aura Motherboard", 0x1BED),
    any("ASUS ROG AURA Terminal", 0x1889),
];

fn class(entry: &Entry) -> Class {
    match entry.name {
        "ASUS Aura Addressable" => Class::Addressable,
        "ASUS ROG AURA Terminal" => Class::Terminal,
        "ASUS ROG Strix LC III" => Class::LiquidCooler,
        _ => Class::Mainboard,
    }
}

/// OpenRGB `AuraDeviceInfo`: one zone of the controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Channel {
    effect_channel: u8,
    direct_channel: u8,
    /// LEDs of a fixed zone (1 for addressable headers, unused).
    num_leds: u8,
    addressable: bool,
}

/// The zones a configuration table describes.
fn channels(table: &[u8; 60], mainboard: bool) -> Vec<Channel> {
    let headers = table[0x02];
    let mut channels = Vec::new();

    if mainboard {
        let mainboard_leds = table[0x1B];
        let mut effect_channel = 0;

        if mainboard_leds > 0 {
            channels.push(Channel {
                effect_channel,
                direct_channel: 0x04,
                num_leds: mainboard_leds,
                addressable: false,
            });
            effect_channel += 1;
        }

        for header in 0..headers {
            channels.push(Channel {
                effect_channel,
                direct_channel: header,
                num_leds: 1,
                addressable: true,
            });
            effect_channel = effect_channel.wrapping_add(1);
        }
    } else {
        for header in 0..headers {
            channels.push(Channel {
                effect_channel: 0x01,
                direct_channel: header,
                num_leds: 1,
                addressable: true,
            });
        }
    }

    channels
}

fn zones(channels: &[Channel]) -> Vec<ZoneInfo> {
    let mut header = 0;

    channels
        .iter()
        .map(|channel| {
            if channel.addressable {
                header += 1;
                ZoneInfo::resizable(
                    format!("Addressable RGB Header {header}"),
                    0,
                    0,
                    ADDRESSABLE_MAX_LEDS,
                )
            } else {
                ZoneInfo::fixed("Aura Mainboard", usize::from(channel.num_leds))
            }
        })
        .collect()
}

/// `[0xEC, request]`, zero-padded.
fn request(code: u8) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0] = REPORT_ID;
    packet[1] = code;
    packet
}

/// OpenRGB `SetGen1`.
fn gen1_packet() -> [u8; PACKET_LEN] {
    let mut packet = request(0x52);
    packet[2] = 0x53;
    packet[3] = 0x00;
    packet[4] = 0x01;
    packet
}

/// The Direct effect for one zone (OpenRGB `SetMode(..., AURA_MODE_DIRECT)`).
fn direct_effect_packet(channel: &Channel, mainboard: bool, index: usize) -> [u8; PACKET_LEN] {
    if mainboard {
        // AuraMainboardController::SendEffect(device_info[channel].effect_channel, ...)
        let mut packet = request(MAINBOARD_CONTROL_MODE_EFFECT);
        packet[2] = channel.effect_channel;
        packet[3] = 0x00;
        packet[4] = 0x00;
        packet[5] = MODE_DIRECT;
        packet
    } else {
        // AuraAddressableController::SendEffect(channel index, ...)
        let mut packet = request(ADDRESSABLE_CONTROL_MODE_EFFECT);
        packet[2] = index as u8;
        packet[3] = 0x00;
        packet[4] = MODE_DIRECT;
        packet
    }
}

/// OpenRGB `AuraUSBController::SendDirect`, including its 8-bit offset
/// arithmetic.
fn direct_packets(device: u8, colors: &[Rgb]) -> Vec<[u8; PACKET_LEN]> {
    let led_count = colors.len();
    let mut packets = Vec::new();
    let mut command = device;
    let mut offset: u8 = 0;
    let mut in_packet = LEDS_PER_PACKET;
    let mut configured = 0usize;

    while configured < led_count {
        if configured + in_packet < led_count {
            configured += in_packet;
        } else {
            command |= DIRECT_CMD_APPLY;
            in_packet = led_count - configured;
            configured = led_count;
        }

        let mut packet = request(CONTROL_MODE_DIRECT);
        packet[2] = command;
        packet[3] = offset;
        packet[4] = in_packet as u8;

        for (index, color) in colors[configured - in_packet..configured]
            .iter()
            .enumerate()
        {
            packet[5 + index * 3] = color.r;
            packet[6 + index * 3] = color.g;
            packet[7 + index * 3] = color.b;
        }

        packets.push(packet);
        offset = offset.wrapping_add(in_packet as u8);

        if configured > 255 {
            command |= DIRECT_CMD_8BIT_OVERFLOW;
            offset = (configured - 256) as u8;
        }
    }

    packets
}

struct AuraUsbDevice<T: Transport> {
    info: DeviceInfo,
    io: T,
    channels: Vec<Channel>,
    mainboard: bool,
    initialized: bool,
}

impl<T: Transport> AuraUsbDevice<T> {
    fn initialize(&mut self) -> Result<(), Error> {
        if self.mainboard {
            write(&mut self.io, &gen1_packet(), "ASUS Aura: SetGen1")?;
        }

        for (index, channel) in self.channels.iter().enumerate() {
            if self.info.zones[index].led_count > 0 {
                let packet = direct_effect_packet(channel, self.mainboard, index);
                write(&mut self.io, &packet, "ASUS Aura: direct effect")?;
            }
        }

        self.initialized = true;
        Ok(())
    }
}

impl<T: Transport> Device for AuraUsbDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if !self.initialized {
            self.initialize()?;
        }

        for (index, channel) in self.channels.iter().enumerate() {
            let start = self.info.zone_offset(index);
            let count = self.info.zones[index].led_count;
            let zone = colors
                .get(start..start + count)
                .ok_or_else(|| Error::protocol(format!("{}: too few colours", self.info.name)))?;

            for packet in direct_packets(channel.direct_channel, zone) {
                write(&mut self.io, &packet, "ASUS Aura: direct colours")?;
            }
        }

        Ok(())
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let info = self
            .info
            .zones
            .get_mut(zone)
            .ok_or_else(|| Error::unsupported(format!("no zone {zone}")))?;

        match info.resizable {
            Some((min, max)) if (min..=max).contains(&leds) => {
                let grew = info.led_count == 0 && leds > 0;
                info.led_count = leds;

                // A header that was empty during initialisation never got
                // the Direct effect.
                if grew && self.initialized {
                    let packet = direct_effect_packet(&self.channels[zone], self.mainboard, zone);
                    write(&mut self.io, &packet, "ASUS Aura: direct effect")?;
                }

                Ok(())
            }
            Some((min, max)) => Err(Error::unsupported(format!(
                "{}: zone {zone} takes {min} to {max} LEDs",
                self.info.name
            ))),
            None => Err(Error::unsupported(format!(
                "{}: zone {zone} cannot be resized",
                self.info.name
            ))),
        }
    }
}

/// Reads the configuration table (and logs the firmware version).
fn read_config_table(io: &mut dyn Transport) -> Result<[u8; 60], String> {
    let firmware = query(io, &request(REQUEST_FIRMWARE_VERSION))
        .map_err(|err| format!("firmware version request failed: {err}"))?;
    let version = firmware
        .filter(|answer| answer[1] == 0x02)
        .map(|answer| {
            answer[2..18]
                .iter()
                .take_while(|&&byte| byte != 0)
                .map(|&byte| byte as char)
                .collect::<String>()
        })
        .unwrap_or_default();

    let answer = query(io, &request(REQUEST_CONFIG_TABLE))
        .map_err(|err| format!("config table request failed: {err}"))?
        .ok_or_else(|| "no answer to the config table request".to_string())?;

    if answer[1] != 0x30 {
        return Err(format!("[{version}] could not read the config table"));
    }

    let mut table = [0u8; 60];
    table.copy_from_slice(&answer[4..64]);
    Ok(table)
}

fn device_name(class: Class, entry: &Entry, board: &str) -> String {
    match class {
        Class::Addressable => format!("ASUS {board} Addressable"),
        Class::Mainboard => format!("ASUS {board}"),
        Class::Terminal | Class::LiquidCooler => entry.name.to_string(),
    }
}

fn build<T: Transport>(
    io: T,
    node: &HidDeviceInfo,
    id: String,
    name: String,
    class: Class,
    table: &[u8; 60],
) -> AuraUsbDevice<T> {
    let mainboard = matches!(class, Class::Mainboard | Class::LiquidCooler);
    let channels = channels(table, mainboard);
    let kind = match class {
        Class::LiquidCooler => DeviceKind::Cooler,
        _ => DeviceKind::Motherboard,
    };

    AuraUsbDevice {
        info: device_info(node, id, name, kind, NAME, zones(&channels)),
        io,
        channels,
        mainboard,
        initialized: false,
    }
}

struct AsusAuraUsbMainboard;

impl Driver for AsusAuraUsbMainboard {
    fn name(&self) -> &'static str {
        NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let board = ctx.dmi().board_name.clone();

        detect_nodes(ctx, &ENTRIES, |ctx, node, entry, id| {
            let mut io = open(ctx, node)?;
            let table = match read_config_table(&mut io) {
                Ok(table) => table,
                Err(message) => {
                    ctx.log(format!("{}: {message}", node.path.display()));
                    return None;
                }
            };
            let class = class(entry);
            let name = device_name(class, entry, &board);
            Some(Box::new(build(io, node, id, name, class, &table)) as Box<dyn Device>)
        })
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if !controller.description.starts_with("ASUS Aura USB") {
            return None;
        }

        import_hid(controller, &ENTRIES)
    }
}

pub(super) fn driver() -> Box<dyn Driver> {
    Box::new(AsusAuraUsbMainboard)
}

#[cfg(test)]
mod tests {
    use super::super::testing::{hid_info, Recorder};
    use super::*;

    fn table(mainboard_leds: u8, headers: u8) -> [u8; 60] {
        let mut table = [0u8; 60];
        table[0x02] = headers;
        table[0x1B] = mainboard_leds;
        table
    }

    #[test]
    fn config_table_is_read_from_the_answer() {
        let mut firmware = vec![0xEC, 0x02];
        firmware.extend_from_slice(b"AULA3-AR32-0207");
        let mut config = vec![0u8; 65];
        config[0] = 0xEC;
        config[1] = 0x30;
        config[4 + 0x02] = 3;
        config[4 + 0x1B] = 5;
        let mut io = Recorder::with_replies(vec![firmware, config]);

        let table = read_config_table(&mut io).unwrap();
        assert_eq!(table[0x02], 3);
        assert_eq!(table[0x1B], 5);
        assert_eq!(io.writes()[0][..2], [0xEC, 0x82]);
        assert_eq!(io.writes()[1][..2], [0xEC, 0xB0]);
        assert!(io.writes().iter().all(|packet| packet.len() == 65));

        let mut bad = Recorder::with_replies(vec![vec![0xEC, 0x02], vec![0xEC, 0x31]]);
        assert!(read_config_table(&mut bad).is_err());
    }

    #[test]
    fn mainboard_layout() {
        let channels = channels(&table(5, 2), true);
        assert_eq!(channels.len(), 3);
        assert_eq!(channels[0].direct_channel, 4);
        assert_eq!(channels[0].effect_channel, 0);
        assert_eq!(channels[2].direct_channel, 1);
        assert_eq!(channels[2].effect_channel, 2);

        let zones = zones(&channels);
        assert_eq!(zones[0], ZoneInfo::fixed("Aura Mainboard", 5));
        assert_eq!(
            zones[2],
            ZoneInfo::resizable("Addressable RGB Header 2", 0, 0, 500)
        );

        let addressable = channels_for_addressable();
        assert!(addressable
            .iter()
            .all(|channel| channel.effect_channel == 1));
    }

    fn channels_for_addressable() -> Vec<Channel> {
        channels(&table(5, 3), false)
    }

    #[test]
    fn direct_packets_split_and_flag() {
        let colors: Vec<Rgb> = (0..45).map(|i| Rgb::new(i as u8, 1, 2)).collect();
        let packets = direct_packets(0x04, &colors);

        assert_eq!(packets.len(), 3);
        assert_eq!(packets[0][..5], [0xEC, 0x40, 0x04, 0, 20]);
        assert_eq!(packets[0][5..8], [0, 1, 2]);
        assert_eq!(packets[1][..5], [0xEC, 0x40, 0x04, 20, 20]);
        assert_eq!(packets[2][..5], [0xEC, 0x40, 0x84, 40, 5]);
        assert_eq!(packets[2][5..8], [40, 1, 2]);

        // Past LED 255 the overflow flag is set and the offset restarts.
        let many = vec![Rgb::WHITE; 300];
        let packets = direct_packets(0x01, &many);
        assert_eq!(packets.len(), 15);
        assert_eq!(packets[12][2..4], [0x01, 240]);
        assert_eq!(packets[13][2..4], [0x11, 4]);
        assert_eq!(packets[14][2..5], [0x91, 24, 20]);
        assert!(direct_packets(0, &[]).is_empty());
    }

    #[test]
    fn set_colors_initializes_once() {
        let io = Recorder::default();
        let node = hid_info(0x19AF, None, &[(0xFF72, 0xA1)]);
        let mut device = build(
            io.clone(),
            &node,
            "hid:test".into(),
            "ASUS TEST".into(),
            Class::Mainboard,
            &table(2, 1),
        );

        device.resize_zone(1, 3).unwrap();
        assert!(device.resize_zone(0, 3).is_err());
        assert!(device.resize_zone(1, 501).is_err());

        let colors = vec![Rgb::new(1, 2, 3); 5];
        device.set_colors(&colors).unwrap();
        device.set_colors(&colors).unwrap();

        let writes = io.writes();
        assert_eq!(writes[0][..5], [0xEC, 0x52, 0x53, 0x00, 0x01]);
        assert_eq!(writes[1][..6], [0xEC, 0x35, 0, 0, 0, 0xFF]);
        assert_eq!(writes[2][..6], [0xEC, 0x35, 1, 0, 0, 0xFF]);
        assert_eq!(writes[3][..5], [0xEC, 0x40, 0x84, 0, 2]);
        assert_eq!(writes[4][..5], [0xEC, 0x40, 0x80, 0, 3]);
        assert_eq!(writes.len(), 7);
        assert!(writes.iter().all(|packet| packet[1] != 0x3F));
    }

    #[test]
    fn names_follow_openrgb() {
        assert_eq!(
            device_name(Class::Mainboard, &ENTRIES[5], "X570"),
            "ASUS X570"
        );
        assert_eq!(
            device_name(Class::Addressable, &ENTRIES[0], "X470"),
            "ASUS X470 Addressable"
        );
        assert_eq!(class(&ENTRIES[4]), Class::LiquidCooler);
        assert_eq!(class(&ENTRIES[10]), Class::Terminal);
    }
}
