// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Skyloong GK104 Pro keyboard (USB, full-size ANSI, per-key lighting).
//!
//! Ported from OpenRGB's `SkyloongController` (GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the framing with its CRC-16,
//! the 528-byte LED define table, and the key layout.
//!
//! Matching (OpenRGB `REGISTER_HID_DETECTOR_I`): vendor id 0x1EA7, product
//! id 0x0907, USB interface 1. Detection only opens the hidraw node; it
//! sends nothing.
//!
//! OpenRGB talks to the keyboard in a "host" mode: its controller sends
//! ping, "mode online" (0x05), ping when it is created, and "mode offline"
//! (0x04) when it is destroyed. Here that handshake is sent with the first
//! colour write (so detection stays read-only), and "offline" is never
//! sent, because it would hand the keys back to the firmware effects the
//! moment bootrgb exits.
//!
//! [`Device::set_colors`] fills the 528-byte table (four bytes per key at
//! offset `value * 4`: R, G, B, brightness 127, the keyboard's maximum) and
//! sends it in 56-byte "LE define set" packets (command 0x1A, sub-command
//! 1; address and length in the header, CRC-16/CCITT-FALSE over the whole
//! 65-byte packet in bytes 7 and 8). Keys are one zone with the names and
//! table positions of OpenRGB's `KeyboardLayoutManager` ANSI full layout
//! with this keyboard's offset values, in OpenRGB's LED order (including
//! its quirk of listing the two extra space-bar LEDs, `Key: Left Space`
//! and `Key: Right Space`, before `Key: Left Alt` and `Key: Space`).
//!
//! Not sent: OpenRGB ends every colour update with an "LE define save"
//! packet (command 0x1A, sub-command 2). The name says it stores the table
//! in the keyboard, and bootrgb never saves to a device, so the packet is
//! left out ([`SEND_LE_DEFINE_SAVE`]). If the keyboard turns out to show
//! nothing without it, that is a finding to report rather than a reason to
//! save silently.
//!
//! Modes: OpenRGB has one, "Direct" (value 0xFFFF, per-LED colours,
//! brightness 0 to 127, initially 127); its `DeviceUpdateMode` does
//! nothing. The brightness is the fourth byte of each key in the table, so
//! [`Device::set_mode`] sends the colour table with that brightness (and
//! still no "LE define save" packet).

use std::io;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x1EA7;
const PRODUCT_ID: u16 = 0x0907;
const INTERFACE: u8 = 1;

const NAME: &str = "Skyloong GK104 Pro";

const PACKET_SIZE: usize = 65;
const TOTAL_LED_BYTES: usize = 528;
const LED_BYTES_IN_CHUNK: usize = 56;
/// Offset of the data in a define packet.
const DATA_OFFSET: usize = 9;

const COMMAND_PING: u8 = 0x0C;
const COMMAND_MODE: u8 = 0x0B;
const COMMAND_LE_DEFINE: u8 = 0x1A;

const SUBCOMMAND_NONE: u8 = 0x00;
const MODE_ONLINE: u8 = 0x05;
const LE_DEFINE_SET: u8 = 0x01;
const LE_DEFINE_SAVE: u8 = 0x02;

/// OpenRGB's `BRIGHTNESS_MIN` and `BRIGHTNESS_MAX`, the keyboard's maximum.
const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u32 = 127;
const BRIGHTNESS: u8 = BRIGHTNESS_MAX as u8;
/// OpenRGB's value of the Direct mode.
const DIRECT_MODE_VALUE: u32 = 0xFFFF;

/// OpenRGB ends each update with an "LE define save" packet; bootrgb never
/// saves to a device.
const SEND_LE_DEFINE_SAVE: bool = false;

/// Key names and their positions in the LED table, in LED order.
const KEYS: [(&str, u8); 106] = [
    ("Key: Escape", 0),
    ("Key: F1", 2),
    ("Key: F2", 3),
    ("Key: F3", 4),
    ("Key: F4", 5),
    ("Key: F5", 7),
    ("Key: F6", 8),
    ("Key: F7", 9),
    ("Key: F8", 10),
    ("Key: F9", 11),
    ("Key: F10", 12),
    ("Key: F11", 13),
    ("Key: F12", 14),
    ("Key: Print Screen", 15),
    ("Key: Scroll Lock", 16),
    ("Key: Pause/Break", 17),
    ("Key: `", 22),
    ("Key: 1", 23),
    ("Key: 2", 24),
    ("Key: 3", 25),
    ("Key: 4", 26),
    ("Key: 5", 27),
    ("Key: 6", 28),
    ("Key: 7", 29),
    ("Key: 8", 30),
    ("Key: 9", 31),
    ("Key: 0", 32),
    ("Key: -", 33),
    ("Key: =", 34),
    ("Key: Backspace", 36),
    ("Key: Insert", 37),
    ("Key: Home", 38),
    ("Key: Page Up", 39),
    ("Key: Num Lock", 40),
    ("Key: Number Pad /", 41),
    ("Key: Number Pad *", 42),
    ("Key: Number Pad -", 43),
    ("Key: Tab", 44),
    ("Key: Q", 45),
    ("Key: W", 46),
    ("Key: E", 47),
    ("Key: R", 48),
    ("Key: T", 49),
    ("Key: Y", 50),
    ("Key: U", 51),
    ("Key: I", 52),
    ("Key: O", 53),
    ("Key: P", 54),
    ("Key: [", 55),
    ("Key: ]", 56),
    ("Key: \\ (ANSI)", 58),
    ("Key: Delete", 59),
    ("Key: End", 60),
    ("Key: Page Down", 61),
    ("Key: Number Pad 7", 62),
    ("Key: Number Pad 8", 63),
    ("Key: Number Pad 9", 64),
    ("Key: Number Pad +", 65),
    ("Key: Caps Lock", 66),
    ("Key: A", 67),
    ("Key: S", 68),
    ("Key: D", 69),
    ("Key: F", 70),
    ("Key: G", 71),
    ("Key: H", 72),
    ("Key: J", 73),
    ("Key: K", 74),
    ("Key: L", 75),
    ("Key: ;", 76),
    ("Key: '", 77),
    ("Key: Enter", 79),
    ("Key: Number Pad 4", 84),
    ("Key: Number Pad 5", 85),
    ("Key: Number Pad 6", 86),
    ("Key: Left Shift", 88),
    ("Key: Z", 90),
    ("Key: X", 91),
    ("Key: C", 92),
    ("Key: V", 93),
    ("Key: B", 94),
    ("Key: N", 95),
    ("Key: M", 96),
    ("Key: ,", 97),
    ("Key: .", 98),
    ("Key: /", 99),
    ("Key: Right Shift", 102),
    ("Key: Up Arrow", 104),
    ("Key: Number Pad 1", 106),
    ("Key: Number Pad 2", 107),
    ("Key: Number Pad 3", 108),
    ("Key: Number Pad Enter", 109),
    ("Key: Left Control", 110),
    ("Key: Left Windows", 111),
    ("Key: Left Space", 114),
    ("Key: Left Alt", 112),
    ("Key: Right Space", 118),
    ("Key: Space", 116),
    ("Key: Right Alt", 120),
    ("Key: Right Fn", 121),
    ("Key: Menu", 122),
    ("Key: Right Control", 124),
    ("Key: Left Arrow", 125),
    ("Key: Down Arrow", 126),
    ("Key: Right Arrow", 127),
    ("Key: Number Pad 0", 128),
    ("Key: Number Pad .", 130),
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(SkyloongGk104Pro)]
}

/// CRC-16/CCITT-FALSE (polynomial 0x1021, initial value 0xFFFF).
fn crc16_ccitt_false(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;

    for &byte in data {
        crc ^= u16::from(byte) << 8;

        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }

    crc
}

/// Writes the CRC of a packet whose CRC bytes are still zero into bytes 7
/// (low) and 8 (high).
fn seal(packet: &mut [u8; PACKET_SIZE]) {
    let crc = crc16_ccitt_false(packet);
    packet[7] = (crc & 0xFF) as u8;
    packet[8] = (crc >> 8) as u8;
}

/// OpenRGB `SendCommand`.
fn command_packet(command: u8, sub_command: u8) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[1] = command;
    packet[2] = sub_command;
    seal(&mut packet);
    packet
}

/// OpenRGB `SetLEDefine`: `data` (at most 56 bytes) for table offset
/// `address`.
fn define_packet(address: usize, data: &[u8]) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];
    packet[1] = COMMAND_LE_DEFINE;
    packet[2] = LE_DEFINE_SET;

    // The header word: address in the low 24 bits, length in the top byte
    let header = (address as u32 & 0x00FF_FFFF) | ((data.len() as u32) << 24);
    packet[3..7].copy_from_slice(&header.to_le_bytes());
    packet[DATA_OFFSET..DATA_OFFSET + data.len()].copy_from_slice(data);
    seal(&mut packet);
    packet
}

/// The LED table: R, G, B, `brightness` at `value * 4` for every key.
fn led_table(colors: &[Rgb], brightness: u8) -> [u8; TOTAL_LED_BYTES] {
    let mut table = [0u8; TOTAL_LED_BYTES];

    for ((_, value), color) in KEYS.iter().zip(colors) {
        let index = usize::from(*value) * 4;
        table[index..index + 4].copy_from_slice(&[color.r, color.g, color.b, brightness]);
    }

    table
}

/// Every packet a colour update sends, after the handshake.
fn update_packets(colors: &[Rgb], brightness: u8) -> Vec<[u8; PACKET_SIZE]> {
    let table = led_table(colors, brightness);
    let mut packets: Vec<[u8; PACKET_SIZE]> = table
        .chunks(LED_BYTES_IN_CHUNK)
        .enumerate()
        .map(|(index, chunk)| define_packet(index * LED_BYTES_IN_CHUNK, chunk))
        .collect();

    if SEND_LE_DEFINE_SAVE {
        packets.push(command_packet(COMMAND_LE_DEFINE, LE_DEFINE_SAVE));
    }

    packets
}

/// The "host mode" handshake OpenRGB sends when it creates the controller.
fn handshake_packets() -> [[u8; PACKET_SIZE]; 3] {
    [
        command_packet(COMMAND_PING, SUBCOMMAND_NONE),
        command_packet(COMMAND_MODE, MODE_ONLINE),
        command_packet(COMMAND_PING, SUBCOMMAND_NONE),
    ]
}

/// Where packets go, so the protocol can be tested without hardware.
trait Sink {
    fn write(&mut self, packet: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn write(&mut self, packet: &[u8]) -> io::Result<()> {
        HidDevice::write(self, packet).map(|_| ())
    }
}

fn is_candidate(node: &HidDeviceInfo) -> bool {
    node.matches(VENDOR_ID, PRODUCT_ID) && node.interface_number == Some(INTERFACE)
}

struct SkyloongGk104Pro;

impl Driver for SkyloongGk104Pro {
    fn name(&self) -> &'static str {
        "skyloong_gk104pro"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_candidate(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in nodes {
            if !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            let handle = match node.open() {
                Ok(handle) => handle,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", node.path.display()));
                    continue;
                }
            };

            devices.push(Box::new(Keyboard {
                info: DeviceInfo {
                    id: node.stable_id(),
                    name: NAME.to_string(),
                    vendor: "Skyloong".to_string(),
                    kind: DeviceKind::Keyboard,
                    location: node.location(),
                    driver: self.name().to_string(),
                    zones: vec![ZoneInfo::fixed("Keyboard", KEYS.len())],
                },
                sink: handle,
                online: false,
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB controller to the id of the node its location names.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != NAME || controller.vendor != "Skyloong" {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

struct Keyboard<S: Sink> {
    info: DeviceInfo,
    sink: S,
    /// The handshake has been sent.
    online: bool,
}

/// `RGBController_SkyloongGK104Pro`: "Direct" with per-LED colours and a
/// brightness from 0 to 127, initially 127.
fn keyboard_modes() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", DIRECT_MODE_VALUE)
        .with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX)
        .with_per_led_colors()]
}

impl<S: Sink> Keyboard<S> {
    /// The handshake (once) and one colour table update.
    fn send_colors(&mut self, colors: &[Rgb], brightness: u8) -> Result<(), Error> {
        if colors.len() != KEYS.len() {
            return Err(Error::protocol(format!(
                "{NAME} takes {} colours, got {}",
                KEYS.len(),
                colors.len()
            )));
        }

        let context = |err| Error::io(format!("{NAME}: cannot write a packet"), err);

        if !self.online {
            for packet in handshake_packets() {
                self.sink.write(&packet).map_err(context)?;
            }

            self.online = true;
        }

        for packet in update_packets(colors, brightness) {
            self.sink.write(&packet).map_err(context)?;
        }

        Ok(())
    }
}

impl<S: Sink + Send> Device for Keyboard<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.send_colors(colors, BRIGHTNESS)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        keyboard_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            0 => self.send_colors(colors, settings.brightness.min(BRIGHTNESS_MAX) as u8),
            _ => Err(Error::unsupported(format!("{NAME} has no mode {index}"))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[derive(Default)]
    struct Recorder(Vec<Vec<u8>>);

    impl Sink for Recorder {
        fn write(&mut self, packet: &[u8]) -> io::Result<()> {
            self.0.push(packet.to_vec());
            Ok(())
        }
    }

    fn keyboard() -> Keyboard<Recorder> {
        Keyboard {
            info: DeviceInfo {
                id: "hid:1ea7:0907:x".into(),
                name: NAME.into(),
                vendor: "Skyloong".into(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: "skyloong_gk104pro".into(),
                zones: vec![ZoneInfo::fixed("Keyboard", KEYS.len())],
            },
            sink: Recorder::default(),
            online: false,
        }
    }

    #[test]
    fn crc_matches_the_check_value() {
        // CRC-16/CCITT-FALSE check value
        assert_eq!(crc16_ccitt_false(b"123456789"), 0x29B1);
        assert_eq!(crc16_ccitt_false(&[]), 0xFFFF);
    }

    #[test]
    fn command_packets_carry_their_crc() {
        let packet = command_packet(COMMAND_MODE, MODE_ONLINE);

        assert_eq!(packet.len(), 65);
        assert_eq!(&packet[..3], [0, 0x0B, 0x05]);

        // Recomputing over the packet with the CRC bytes cleared gives it back
        let mut cleared = packet;
        cleared[7] = 0;
        cleared[8] = 0;
        let crc = crc16_ccitt_false(&cleared);
        assert_eq!(packet[7], (crc & 0xFF) as u8);
        assert_eq!(packet[8], (crc >> 8) as u8);
    }

    #[test]
    fn define_packets_have_address_length_and_data() {
        let data: Vec<u8> = (1..=56).collect();
        let packet = define_packet(0x1C0, &data);

        assert_eq!(&packet[..3], [0, 0x1A, 0x01]);
        // Address 0x1C0 little endian, length 56 in the top byte
        assert_eq!(&packet[3..7], [0xC0, 0x01, 0x00, 56]);
        assert_eq!(&packet[9..65], &data[..]);

        let last = define_packet(504, &[7; 24]);
        assert_eq!(&last[3..7], [0xF8, 0x01, 0x00, 24]);
        assert_eq!(&last[9..33], [7; 24]);
        assert_eq!(&last[33..65], [0; 32]);
    }

    #[test]
    fn layout_is_the_klm_ansi_full_layout() {
        assert_eq!(KEYS.len(), 106);

        let names: HashSet<&str> = KEYS.iter().map(|(name, _)| *name).collect();
        let values: HashSet<u8> = KEYS.iter().map(|(_, value)| *value).collect();
        assert_eq!(names.len(), 106, "key names are unique");
        assert_eq!(values.len(), 106, "table positions are unique");
        assert!(KEYS
            .iter()
            .all(|(_, value)| usize::from(*value) * 4 + 4 <= TOTAL_LED_BYTES));

        let value = |name: &str| KEYS.iter().find(|(n, _)| *n == name).unwrap().1;
        assert_eq!(value("Key: Escape"), 0);
        assert_eq!(value("Key: F1"), 2);
        assert_eq!(value("Key: Enter"), 79);
        assert_eq!(value("Key: Right Shift"), 102);
        assert_eq!(value("Key: Space"), 116);
        assert_eq!(value("Key: Left Space"), 114);
        assert_eq!(value("Key: Right Space"), 118);
        assert_eq!(value("Key: Number Pad ."), 130);

        // ANSI has no ISO or pound key
        assert!(!names.contains("Key: #"));
        assert!(!names.contains("Key: \\ (ISO)"));

        // OpenRGB's insertion quirk keeps the extra space-bar LEDs ahead of
        // Left Alt and Space
        let index = |name: &str| KEYS.iter().position(|(n, _)| *n == name).unwrap();
        assert_eq!(index("Key: Left Space") + 1, index("Key: Left Alt"));
        assert_eq!(index("Key: Right Space") + 1, index("Key: Space"));
    }

    #[test]
    fn table_holds_rgb_and_brightness_at_value_times_four() {
        let mut colors = vec![Rgb::BLACK; KEYS.len()];
        colors[0] = Rgb::new(1, 2, 3);
        let last = KEYS.len() - 1;
        colors[last] = Rgb::new(9, 8, 7);

        let table = led_table(&colors, BRIGHTNESS);
        assert_eq!(&table[0..4], [1, 2, 3, 127]);
        assert_eq!(&table[130 * 4..130 * 4 + 4], [9, 8, 7, 127]);
        // Unused slots stay zero, including brightness
        assert_eq!(&table[4..8], [0, 0, 0, 0]);
    }

    #[test]
    fn updates_send_ten_define_packets_and_no_save() {
        let packets = update_packets(&[Rgb::WHITE; 106], BRIGHTNESS);

        assert_eq!(packets.len(), 10);
        assert!(packets.iter().all(|packet| packet[1] == COMMAND_LE_DEFINE));
        assert!(packets.iter().all(|packet| packet[2] == LE_DEFINE_SET));
        assert_eq!(packets[0][3], 0);
        assert_eq!(packets[9][3..5], [0xF8, 0x01]);
        assert_eq!(packets[9][6], 24);
    }

    #[test]
    fn handshake_is_sent_once() {
        let mut keyboard = keyboard();
        keyboard.set_colors(&[Rgb::WHITE; 106]).unwrap();
        keyboard.set_colors(&[Rgb::BLACK; 106]).unwrap();

        let writes = &keyboard.sink.0;
        assert_eq!(writes.len(), 3 + 10 + 10);
        assert_eq!(writes[0][1], COMMAND_PING);
        assert_eq!(writes[1][1], COMMAND_MODE);
        assert_eq!(writes[1][2], MODE_ONLINE);
        assert_eq!(writes[2][1], COMMAND_PING);
        assert_eq!(writes[13][1], COMMAND_LE_DEFINE);
        assert!(writes.iter().all(|packet| packet.len() == 65));
        assert!(
            !writes
                .iter()
                .any(|packet| packet[1] == COMMAND_LE_DEFINE && packet[2] == LE_DEFINE_SAVE),
            "no save packet"
        );
        assert!(
            !writes
                .iter()
                .any(|packet| packet[1] == COMMAND_MODE && packet[2] == 0x04),
            "never leaves host mode"
        );
    }

    #[test]
    fn direct_is_the_only_mode() {
        let modes = keyboard_modes();
        assert!(crate::mode::check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0xFFFF);
        assert_eq!(
            (
                modes[0].brightness_min,
                modes[0].brightness_max,
                modes[0].defaults.brightness
            ),
            (0, 127, 127)
        );
        assert_eq!(modes[0].defaults.color_mode, crate::ColorMode::PerLed);
        assert!(!modes[0].saves_automatically());
    }

    #[test]
    fn direct_mode_sends_the_table_with_the_chosen_brightness() {
        let mut keyboard = keyboard();
        let mut settings = keyboard_modes()[0].defaults.clone();
        settings.brightness = 40;
        let colors = vec![Rgb::new(1, 2, 3); KEYS.len()];
        keyboard.set_mode(0, &settings, &colors).unwrap();

        let writes = &keyboard.sink.0;
        assert_eq!(writes.len(), 3 + 10);
        assert_eq!(writes[3], update_packets(&colors, 40)[0].to_vec());
        // Escape sits at table offset 0: R, G, B, brightness
        assert_eq!(&writes[3][9..13], [1, 2, 3, 40]);
        assert!(!writes
            .iter()
            .any(|packet| packet[1] == COMMAND_LE_DEFINE && packet[2] == LE_DEFINE_SAVE));

        assert!(keyboard.set_mode(1, &settings, &colors).is_err());
        assert!(keyboard.set_mode(0, &settings, &colors[..5]).is_err());
        assert_eq!(keyboard.sink.0.len(), 13);
    }

    #[test]
    fn rejects_a_wrong_colour_count() {
        let mut keyboard = keyboard();
        assert!(keyboard.set_colors(&[Rgb::WHITE; 105]).is_err());
        assert!(keyboard.sink.0.is_empty());
    }

    fn node(interface: Option<u8>, path: &str) -> HidDeviceInfo {
        HidDeviceInfo {
            path: path.into(),
            sysfs_path: Default::default(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input1".into(),
            usages: Vec::new(),
        }
    }

    #[test]
    fn matches_interface_one_only() {
        assert!(is_candidate(&node(Some(1), "/dev/hidraw3")));
        assert!(!is_candidate(&node(Some(0), "/dev/hidraw2")));
        assert!(!is_candidate(&node(None, "/dev/hidraw2")));
    }

    #[test]
    fn imports_by_hid_path() {
        let nodes = vec![node(Some(0), "/dev/hidraw2"), node(Some(1), "/dev/hidraw3")];
        let controller = OpenRgbController {
            name: NAME.into(),
            vendor: "Skyloong".into(),
            location: "HID: /dev/hidraw3".into(),
            colors: vec![Rgb::new(5, 6, 7); 106],
            ..OpenRgbController::default()
        };
        let config = import_with(&controller, &nodes).expect("import");

        assert_eq!(config.id, "hid:1ea7:0907:usb-0000:0d:00.0-6");
        assert_eq!(config.colors.len(), 106);

        let wrong_node = OpenRgbController {
            location: "HID: /dev/hidraw2".into(),
            ..controller
        };
        assert!(import_with(&wrong_node, &nodes).is_none());
    }
}
