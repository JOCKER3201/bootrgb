// SPDX-License-Identifier: GPL-2.0-or-later

use std::collections::{HashSet, VecDeque};

use super::protocol::*;
use super::*;
use crate::hid::HidUsage;
use crate::mode::{check_modes, find_mode};
use crate::openrgb::{OpenRgbMode, OpenRgbZone};

/// Records everything sent and answers reads from queues.
#[derive(Default)]
struct MockTransport {
    sent: Vec<Vec<u8>>,
    written: Vec<Vec<u8>>,
    pauses: Vec<Duration>,
    features: VecDeque<io::Result<Vec<u8>>>,
    reads: VecDeque<Vec<u8>>,
    /// Report ids of every get feature request.
    requested: Vec<(u8, usize)>,
}

impl Transport for MockTransport {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
        self.sent.push(data.to_vec());
        Ok(data.len())
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.requested.push((buffer[0], buffer.len()));
        let answer = self
            .features
            .pop_front()
            .unwrap_or_else(|| Ok(Vec::new()))?;
        let len = answer.len().min(buffer.len());
        buffer[..len].copy_from_slice(&answer[..len]);
        Ok(answer.len())
    }

    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        self.written.push(data.to_vec());
        Ok(data.len())
    }

    fn read(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
        let answer = self.reads.pop_front().unwrap_or_default();
        let len = answer.len().min(buffer.len());
        buffer[..len].copy_from_slice(&answer[..len]);
        Ok(len)
    }

    fn pause(&mut self, duration: Duration) {
        self.pauses.push(duration);
    }
}

fn config_answer(size: usize) -> Vec<u8> {
    let mut answer = vec![0u8; size];
    answer[0] = REPORT_CONFIG;
    answer
}

fn hid_info(vendor_id: u16, product_id: u16, usage: (u16, u16)) -> HidDeviceInfo {
    HidDeviceInfo {
        path: PathBuf::from("/dev/hidraw3"),
        sysfs_path: PathBuf::new(),
        bus_type: hid::BUS_USB,
        vendor_id,
        product_id,
        interface_number: Some(0),
        serial: "7E12A0123456".to_string(),
        name: String::new(),
        manufacturer: "MSI".to_string(),
        product: "MYSTIC LIGHT".to_string(),
        physical_path: "usb-0000:00:14.0-9/input0".to_string(),
        usages: vec![HidUsage {
            page: usage.0,
            usage: usage.1,
        }],
    }
}

fn rgb(value: u32) -> Rgb {
    Rgb::from_u32(value)
}

fn zone_bytes(packet: &[u8], offset: usize) -> &[u8] {
    &packet[offset..offset + 10]
}

#[test]
fn detector_table() {
    let unique: HashSet<u16> = boards::MSI_PIDS.iter().copied().collect();
    assert_eq!(unique.len(), boards::MSI_PIDS.len());
    // 109 MSI product ids + "Common" + "X870"
    assert_eq!(boards::MSI_PIDS.len() + 2, 111);
    assert!(!unique.contains(&0x7B10), "untested boards stay disabled");

    assert!(is_supported(&hid_info(0x1462, 0x7C56, (0x0001, 0x00))));
    assert!(is_supported(&hid_info(0x1462, 0xB926, (0x0001, 0x00))));
    assert!(!is_supported(&hid_info(0x1462, 0x7C56, (0xFF00, 0x01))));
    assert!(!is_supported(&hid_info(0x1462, 0x3EA4, (0x0001, 0x00))));
    assert!(is_supported(&hid_info(0x0DB0, 0x0076, (0x0001, 0x00))));
    assert!(is_supported(&hid_info(0x0DB0, 0x0076, (0xFF00, 0x01))));
    assert!(!is_supported(&hid_info(0x0DB0, 0x0077, (0xFF00, 0x01))));
}

#[test]
fn board_tables() {
    assert_eq!(boards::BOARDS_185.len(), 96);
    let pids: HashSet<u16> = boards::BOARDS_185.iter().map(|board| board.pid).collect();
    assert_eq!(pids.len(), 96);

    let b550 = boards::board_185(0x7C56).unwrap();
    assert_eq!(b550.minimum_firmware, 6);
    assert_eq!(b550.direct, DirectMode::PerLed);
    let godlike = boards::board_185(0x7D03).unwrap();
    assert_eq!(
        (godlike.onboard_leds, godlike.pipe1_leds, godlike.pipe2_leds),
        (0, 15, 18)
    );
    assert_eq!(
        boards::board_185(0x7C59).unwrap().direct,
        DirectMode::Disabled
    );
    assert!(boards::board_185(0x1234).is_none());

    assert_eq!(boards::board_162(0x7B18).onboard_leds, 6);
    assert_eq!(boards::board_162(0x7B16).onboard_leds, 10);

    assert_eq!(boards::BOARDS_761.len(), 35);
    let edge = boards::board_761("MSI MPG X870E EDGE TI WIFI (MS-7E59)").unwrap();
    assert_eq!(edge.pipe1_leds, 10);
    assert_eq!(edge.zones.last(), Some(&ZONE_J_PIPE_1));
    let tomahawk = boards::board_761("MSI MAG X870 TOMAHAWK WIFI (MS-7E51)").unwrap();
    assert_eq!(tomahawk.pipe1_leds, 0);
    assert_eq!(tomahawk.zones.len(), 4);
}

#[test]
fn common_board_id() {
    assert_eq!(board_id_from_serial("7E12A0123456"), Some(0x7E12));
    assert_eq!(board_id_from_serial("7D9G"), Some(0x7D9));
    assert_eq!(board_id_from_serial(""), None);
    assert_eq!(board_id_from_serial("XYZ1"), None);
}

#[test]
fn direct_packet_112_layout() {
    let onboard: Vec<Rgb> = (1..=7).map(|i| rgb(i * 0x010101)).collect();
    let red = [rgb(0xFF0000)];
    let green = [rgb(0x00FF00)];
    let blue = [rgb(0x0000FF)];
    let zones: Vec<(u8, &[Rgb])> = vec![
        (ZONE_J_RGB_1, &red),
        (ZONE_J_RAINBOW_1, &green),
        (ZONE_J_CORSAIR, &blue),
        (ZONE_ON_BOARD_LED_0, &onboard),
    ];
    let packet = direct_packet_112(&zones);

    assert_eq!(packet.len(), SIZE_112);
    assert_eq!(packet[0], 0x52);
    assert_eq!(packet[111], 0, "never saved");
    assert_eq!(
        zone_bytes(&packet, 1),
        [1, 0xFF, 0, 0, 0x28, 0xFF, 0, 0, 0x80, 0]
    );
    assert_eq!(
        zone_bytes(&packet, 11),
        [1, 0, 0xFF, 0, 0x28, 0, 0xFF, 0, 0x80, 0]
    );
    // JCORSAIR is not initialised: brightness 0, no custom colour flag
    assert_eq!(
        zone_bytes(&packet, 21),
        [1, 0, 0, 0xFF, 0, 0, 0, 0xFF, 0, 0]
    );
    // onboard slot 0 keeps black, LED i goes to slot i + 1, LED 7 is lost
    assert_eq!(
        zone_bytes(&packet, 41),
        [1, 0, 0, 0, 0x28, 0, 0, 0, 0x80, 0]
    );
    assert_eq!(&packet[52..55], [1, 1, 1]);
    assert_eq!(&packet[102..105], [6, 6, 6]);
    assert_eq!(zone_bytes(&packet, 31), [1, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
}

#[test]
fn static_packet_162_layout() {
    let mut settings = config_answer(SIZE_162);
    settings[161] = 1;
    settings[41 + 4] = 0x80 | 0x15; // sync bit and an effect speed
    let onboard: Vec<Rgb> = (1..=10).map(|i| rgb(i * 0x010101)).collect();
    let rainbow2 = [rgb(0x123456)];
    let zones: Vec<(u8, &[Rgb])> = vec![
        (ZONE_J_RAINBOW_2, &rainbow2),
        (ZONE_ON_BOARD_LED_0, &onboard),
    ];
    let packet = static_packet_162(&settings, &zones);

    assert_eq!(packet.len(), SIZE_162);
    assert_eq!(packet[161], 0, "save flag cleared");
    // onboard LED 0 sets slot 0 (sync bits cleared) and slot 1
    assert_eq!(
        zone_bytes(&packet, 41),
        [1, 1, 1, 1, 0x28, 1, 1, 1, 0x80, 0]
    );
    assert_eq!(
        zone_bytes(&packet, 51),
        [1, 1, 1, 1, 0x28, 1, 1, 1, 0x80, 0]
    );
    assert_eq!(&packet[62..65], [2, 2, 2]);
    // onboard LED 9 lands in slot 10, which JRAINBOW2 shares; the onboard
    // zone comes later and wins
    assert_eq!(&packet[142..145], [10, 10, 10]);
}

fn layout(pid: u16) -> Layout185 {
    Layout185::new(boards::board_185(pid).unwrap(), pid)
}

#[test]
fn enable_packet_185() {
    let b550 = layout(0x7C90); // zones set 3: JRAINBOW1/2, JCORSAIR
    let sync = b550.enable_per_led_packet(true);

    assert_eq!(sync.len(), SIZE_185);
    assert_eq!(sync[0], 0x52);
    assert_eq!(sync[184], 0, "never saved");
    assert_eq!(zone_bytes(&sync, 1), [1, 0, 0, 0, 0x08, 0, 0, 0, 0x80, 0]);
    assert_eq!(&sync[31..42], [1, 0, 0, 0, 0x29, 0, 0, 0, 0x80, 0, 40]);
    assert_eq!(&sync[53..64], [1, 0, 0, 0, 0x29, 0, 0, 0, 0x82, 0, 120]);
    assert_eq!(
        zone_bytes(&sync, 74),
        [0x25, 0, 0, 0, 0xA9, 0, 0, 0, 0xBF, 0]
    );
    assert_eq!(zone_bytes(&sync, 164), [1, 0, 0, 0, 0x28, 0, 0, 0, 0x80, 0]);
    assert_eq!(zone_bytes(&sync, 174), [1, 0, 0, 0, 0x2A, 0, 0, 0, 0x80, 0]);

    let separate = b550.enable_per_led_packet(false);
    assert_eq!((separate[31], separate[41]), (0x25, 200));
    assert_eq!((separate[42], separate[52]), (0x25, 240));
    assert_eq!((separate[53], separate[63]), (0x25, 240));
    assert_eq!(separate[74 + 8], 0xB1);

    // a board without JRAINBOW2 keeps the static header there
    let mortar = layout(0x7C67); // zones set 5: JRGB1, JRAINBOW1
    let separate = mortar.enable_per_led_packet(false);
    assert_eq!((separate[42], separate[52]), (1, 0x28));
    assert_eq!((separate[53], separate[63]), (1, 0x78));
}

#[test]
fn sync_mode_thresholds() {
    let b550 = layout(0x7C90);
    let mut settings = config_answer(SIZE_185);
    b550.set_led_counts(
        &mut settings,
        &[
            (ZONE_J_RAINBOW_1, 40),
            (ZONE_J_RAINBOW_2, 40),
            (ZONE_J_CORSAIR, 200),
        ],
    );
    assert!(b550.sync_mode(&settings), "JCORSAIR has no size byte");
    b550.set_led_counts(&mut settings, &[(ZONE_J_RAINBOW_3, 121)]);
    assert!(!b550.sync_mode(&settings));
    b550.set_led_counts(
        &mut settings,
        &[(ZONE_J_RAINBOW_3, 120), (ZONE_J_RAINBOW_2, 41)],
    );
    assert!(!b550.sync_mode(&settings));
}

#[test]
fn per_led_packets_185() {
    // MPG B550 GAMING CARBON WIFI: 6 onboard, 4 pipe 1, 1 JRGB
    let carbon = layout(0x7C90);
    let jrgb = [rgb(0x010203)];
    let rainbow1: Vec<Rgb> = (0..45).map(|i| rgb(0x100000 + i)).collect();
    let corsair = [rgb(0x0A0B0C), rgb(0x0D0E0F)];
    let pipe = [rgb(0x111111); 4];
    let onboard = [rgb(0x222222); 6];
    let zones: Vec<(u8, &[Rgb])> = vec![
        (ZONE_J_RGB_1, &jrgb),
        (ZONE_J_RAINBOW_1, &rainbow1),
        (ZONE_J_RAINBOW_2, &[]),
        (ZONE_J_CORSAIR, &corsair),
        (ZONE_J_PIPE_1, &pipe),
        (ZONE_ON_BOARD_LED_0, &onboard),
    ];

    let packets = carbon.per_led_packets(true, &zones);
    assert_eq!(packets.len(), 1);
    let packet = &packets[0];
    assert_eq!(packet.len(), PER_LED_PACKET_SIZE);
    assert_eq!(&packet[..5], [0x53, 0x25, 0x06, 0x00, 0x00]);
    let led = |index: usize| &packet[5 + index * 3..8 + index * 3];
    assert_eq!(led(0), [0x22, 0x22, 0x22]);
    assert_eq!(led(5), [0x22, 0x22, 0x22]);
    assert_eq!(led(6), [0x11, 0x11, 0x11]);
    assert_eq!(led(9), [0x11, 0x11, 0x11]);
    assert_eq!(led(10), [1, 2, 3]);
    // JRAINBOW1 at 11, cut at 40 LEDs in sync mode
    assert_eq!(led(11), [0x10, 0, 0]);
    assert_eq!(led(50), [0x10, 0, 39]);
    // JRAINBOW2 at 51 (empty), JCORSAIR at 91
    assert_eq!(led(51), [0, 0, 0]);
    assert_eq!(led(91), [0x0A, 0x0B, 0x0C]);
    assert_eq!(led(92), [0x0D, 0x0E, 0x0F]);

    let packets = carbon.per_led_packets(false, &zones);
    assert_eq!(packets.len(), 4);
    assert_eq!(&packets[0][..5], [0x53, 0x25, 0x04, 0x00, 0x00]);
    assert_eq!(&packets[1][..5], [0x53, 0x25, 0x04, 0x01, 0x00]);
    assert_eq!(&packets[2][..5], [0x53, 0x25, 0x05, 0x00, 0x00]);
    assert_eq!(&packets[0][5 + 44 * 3..8 + 44 * 3], [0x10, 0, 44]);
    assert_eq!(&packets[2][5..8], [0x0A, 0x0B, 0x0C]);
    // the combined packet no longer carries the header LEDs
    assert_eq!(&packets[3][5 + 11 * 3..8 + 11 * 3], [0, 0, 0]);
}

#[test]
fn zone_based_packet_185() {
    // MSI PRO A620M-B: zone based, mixed mode (0x7E28 >= 0x7D03)
    let a620 = layout(0x7E28);
    assert!(a620.mixed);
    let jrgb1 = [rgb(0x010101)];
    let jrgb2 = [rgb(0x020202)];
    let rainbow = [rgb(0x030303)];
    let pipe = [rgb(0x040404)];
    let onboard: Vec<Rgb> = (0..6).map(|i| rgb(0x100000 * (i + 1))).collect();
    let zones: Vec<(u8, &[Rgb])> = vec![
        (ZONE_J_RGB_1, &jrgb1),
        (ZONE_J_RGB_2, &jrgb2),
        (ZONE_J_RAINBOW_1, &rainbow),
        (ZONE_J_PIPE_1, &pipe),
        (ZONE_ON_BOARD_LED_0, &onboard),
    ];
    let packet = a620.zone_based_packet(&zones);

    assert_eq!(packet[184], 0);
    assert_eq!(zone_bytes(&packet, 1), [1, 1, 1, 1, 0x28, 1, 1, 1, 0x80, 0]);
    assert_eq!(
        zone_bytes(&packet, 11),
        [1, 4, 4, 4, 0x28, 4, 4, 4, 0x80, 0]
    );
    assert_eq!(&packet[31..42], [1, 3, 3, 3, 0x28, 3, 3, 3, 0x80, 0, 100]);
    // onboard LED 0 -> slot 1, LED 4 -> slot 5, LED 5 -> slot 6 = outer LL120
    assert_eq!(&packet[85..88], [0x10, 0, 0]);
    assert_eq!(&packet[125..128], [0x50, 0, 0]);
    assert_eq!(&packet[65..68], [0x60, 0, 0]);
    // JRGB2 uses onboard slot 6 in mixed mode
    assert_eq!(&packet[135..138], [2, 2, 2]);
    assert_eq!(&packet[175..178], [0, 0, 0]);
}

#[test]
fn static_packet_185_without_onboard_leds() {
    // MPG Z790-S WIFI: JRGB1 only, per LED without per-LED zones
    let z790 = layout(0x7D88);
    assert!(!z790.has_per_led_zones());
    let mut settings = config_answer(SIZE_185);
    settings[184] = 1;
    settings[74 + 4] = 0xFF;
    settings[74 + 8] = 0x30;
    let color = [rgb(0xABCDEF)];
    let packet = z790.static_packet(&settings, &[(ZONE_J_RGB_1, &color)]);

    assert_eq!(packet[184], 0);
    assert_eq!(
        zone_bytes(&packet, 1),
        [1, 0xAB, 0xCD, 0xEF, 0x28, 0xAB, 0xCD, 0xEF, 0x80, 0]
    );
    // the onboard zone follows JRGB1, its JRGB/JPIPE sync bits cleared
    assert_eq!(
        zone_bytes(&packet, 74),
        [1, 0xAB, 0xCD, 0xEF, 0x7F, 0xAB, 0xCD, 0xEF, 0x01, 0]
    );
}

#[test]
fn static_packet_185_onboard_and_rainbow3() {
    let board = Board185 {
        pid: 0x1234,
        ..boards::DEFAULT_185
    };
    let default = Layout185::new(board, 0x1234);
    let mut settings = config_answer(SIZE_185);
    settings[63] = 60;
    let onboard = [rgb(0x0000AA), rgb(0x00BB00)];
    let rainbow3 = [rgb(0x445566)];
    let packet = default.static_packet(
        &settings,
        &[
            (ZONE_J_RAINBOW_3, &rainbow3),
            (ZONE_ON_BOARD_LED_0, &onboard),
        ],
    );

    // JRAINBOW3 uses the JCORSAIR block with padding 4, size byte kept
    assert_eq!(
        &packet[53..64],
        [1, 0x44, 0x55, 0x66, 0x28, 0x44, 0x55, 0x66, 0x80, 4, 60]
    );
    // the first onboard colour goes to slot 0 and the 6 onboard slots
    for slot in 0..=6 {
        let offset = 74 + slot * 10;
        assert_eq!(&packet[offset + 1..offset + 4], [0, 0, 0xAA], "slot {slot}");
    }
    assert_eq!(&packet[145..148], [0, 0, 0]);
}

#[test]
fn setup_packet_761_layout() {
    let set1 = setup_packet_761(&[
        (ZONE_JAF, 12),
        (ZONE_JARGB_1, 0),
        (ZONE_JARGB_2, 60),
        (ZONE_JARGB_3, 240),
    ]);
    assert_eq!(set1.len(), SETUP_SIZE_761);
    assert_eq!(set1[0], 0x50);
    // row r occupies bytes 1 + 16 r .. 16 + 16 r, the LED count last
    assert_eq!(
        &set1[1..17],
        [9, 0xFF, 0, 0, 0, 0xFF, 0, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF, 3, 0x15, 0]
    );
    assert_eq!(set1[32], 60);
    assert_eq!(set1[48], 240);
    assert_eq!(set1[64], 12);
    // rows 4-16 cleared except their trailing byte
    for row in 4..17 {
        let start = 1 + row * 16;
        assert_eq!(set1[start], 0, "row {row}");
        assert_eq!(set1[start + 13], 0, "row {row}");
        assert_eq!(set1[start + 15], 0x1E, "row {row}");
    }
    assert_eq!(
        &set1[273..289],
        [9, 0xFF, 0, 0, 0, 0xFF, 0, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF, 3, 0x95, 0x1E]
    );
    assert_eq!(set1[289], 0);

    let set2 = setup_packet_761(&[(ZONE_JARGB_1, 30), (ZONE_J_PIPE_1, 10)]);
    assert_eq!(
        &set2[65..81],
        [9, 0xFF, 0, 0, 0, 0xFF, 0, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF, 3, 0x95, 0x1E]
    );
    assert_eq!(set2[16], 30);
    assert_eq!(set2[64], 0x78, "JAF keeps the default count when not given");
}

#[test]
fn per_led_packets_761_layout() {
    let jaf = [rgb(0x010203), rgb(0x040506)];
    let jargb2 = [rgb(0x0A0B0C)];
    let zones: Vec<(u8, &[Rgb])> = vec![
        (ZONE_JAF, &jaf),
        (ZONE_JARGB_1, &[]),
        (ZONE_JARGB_2, &jargb2),
        (ZONE_JARGB_3, &[]),
    ];
    let packets = per_led_packets_761(&zones, 0);

    assert_eq!(packets.len(), 5);
    assert!(packets
        .iter()
        .all(|packet| packet.bytes.len() == PER_LED_PACKET_SIZE_761));
    assert_eq!(
        &packets[0].bytes[..13],
        [0x51, 9, 8, 0, 0, 0, 2, 1, 2, 3, 4, 5, 6]
    );
    assert_eq!(&packets[1].bytes[..7], [0x51, 9, 4, 0, 0, 0, 0]);
    assert_eq!(
        &packets[2].bytes[..10],
        [0x51, 9, 4, 1, 0, 0, 1, 0x0A, 0x0B, 0x0C]
    );
    assert_eq!(&packets[3].bytes[..7], [0x51, 9, 4, 2, 0, 0, 0]);
    assert_eq!(&packets[4].bytes[..7], [0x51, 9, 6, 0, 0, 0, 0]);
    // without an IO shield all four ARGB packets go out, never the shield
    let sent: Vec<u8> = packets
        .iter()
        .filter(|packet| send_packet_761(packet, 0))
        .map(|packet| packet.zone)
        .collect();
    assert_eq!(sent, [ZONE_JAF, ZONE_JARGB_1, ZONE_JARGB_2, ZONE_JARGB_3]);

    let shield = [rgb(0x777777); 10];
    let zones: Vec<(u8, &[Rgb])> = vec![(ZONE_JARGB_1, &jargb2), (ZONE_J_PIPE_1, &shield)];
    let packets = per_led_packets_761(&zones, 10);
    assert_eq!(packets[0].bytes[6], 240, "unsupported outputs keep 240");
    assert_eq!(packets[4].bytes[6], 10);
    let sent: Vec<u8> = packets
        .iter()
        .filter(|packet| send_packet_761(packet, 10))
        .map(|packet| packet.zone)
        .collect();
    assert_eq!(sent, [ZONE_JARGB_1, ZONE_J_PIPE_1]);
}

#[test]
fn identifies_by_report_length() {
    for (length, label) in [
        (185, "185-byte"),
        (186, "185-byte"),
        (162, "162-byte"),
        (113, "112-byte"),
    ] {
        let mut mock = MockTransport::default();
        mock.features.push_back(Ok(config_answer(length)));
        let found = identify(&mut mock, 0x7B93, "", "MSI X", false).unwrap();
        assert_eq!(found.controller.size_label(), label);
        assert!(mock.sent.is_empty() && mock.written.is_empty(), "read only");
        assert_eq!(mock.requested, [(0x52, 200)]);
    }
}

#[test]
fn common_pid_and_firmware_minimum() {
    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(config_answer(185)));
    let found = identify(&mut mock, 0x0076, "7E12A0123456", "MSI X", false).unwrap();
    assert_eq!(found.pid, 0x7E12);
    let Controller::V185 {
        layout, settings, ..
    } = &found.controller
    else {
        panic!("not a 185-byte controller");
    };
    assert_eq!(layout.board.zones.len(), 4);
    assert!(layout.mixed);
    assert_eq!(
        (settings[41], settings[52]),
        (0, 0),
        "ARGB sizes start at 0"
    );

    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(config_answer(185)));
    assert!(identify(&mut mock, 0x0076, "", "MSI X", false).is_err());

    // MPG B550 GAMING PLUS needs APROM 6
    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(config_answer(185)));
    mock.reads.push_back(vec![0x01, 0xB0, 0x05]);
    assert!(identify(&mut mock, 0x7C56, "", "MSI X", false).is_err());
    assert_eq!(mock.written, [firmware_request().to_vec()]);
    assert_eq!(&mock.written[0][..4], [0x01, 0xB0, 0xCC, 0xCC]);

    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(config_answer(185)));
    mock.reads.push_back(vec![0x01, 0xB0, 0x10]);
    let found = identify(&mut mock, 0x7C56, "", "MSI X", false).unwrap();
    assert!(matches!(
        found.controller,
        Controller::V185 {
            firmware: Some(0x10),
            ..
        }
    ));

    // other boards get no firmware query
    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(config_answer(185)));
    identify(&mut mock, 0x7D75, "", "MSI X", false).unwrap();
    assert!(mock.written.is_empty());
}

#[test]
fn probes_761_only_for_known_boards() {
    let x870 = "MSI MAG X870 TOMAHAWK WIFI (MS-7E51)";

    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(vec![0x52; 64]));
    assert!(identify(&mut mock, 0x0076, "", "MSI SOMETHING ELSE", false).is_err());
    assert!(mock.sent.is_empty(), "no probe for unknown boards");

    let mut mock = MockTransport::default();
    mock.features
        .push_back(Err(io::Error::from_raw_os_error(32)));
    let found = identify(&mut mock, 0x0076, "", x870, true).unwrap();
    assert!(matches!(
        found.controller,
        Controller::V761 { probed: false, .. }
    ));
    assert!(mock.sent.is_empty(), "no probe in a dry run");

    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(vec![0x52; 64]));
    let found = identify(&mut mock, 0x0076, "", x870, false).unwrap();
    assert!(matches!(
        found.controller,
        Controller::V761 { probed: true, .. }
    ));
    assert_eq!(mock.requested, [(0x52, 200), (0x50, 290)]);
    assert_eq!(mock.sent.len(), 1);
    assert_eq!(mock.sent[0].len(), 761);
    assert_eq!(mock.sent[0][0], 0x51);
    assert!(mock.sent[0][1..].iter().all(|&byte| byte == 0));
}

fn device_for(info: &HidDeviceInfo, identified: Identified) -> MysticLightDevice<MockTransport> {
    build_device(
        info,
        "MSI MPG B550 GAMING CARBON WIFI (MS-7C90)",
        info.stable_id(),
        identified,
        MockTransport::default(),
    )
}

#[test]
fn per_led_device_sequence() {
    let info = hid_info(0x1462, 0x7C90, (0x0001, 0x00));
    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(config_answer(185)));
    let identified = identify(&mut mock, 0x7C90, "", "MSI X", false).unwrap();
    let mut device = device_for(&info, identified);

    let names: Vec<&str> = device
        .info()
        .zones
        .iter()
        .map(|zone| zone.name.as_str())
        .collect();
    assert_eq!(
        names,
        [
            "JRGB1",
            "JRAINBOW1",
            "JRAINBOW2",
            "JCORSAIR",
            "PIPE1",
            "ONBOARD"
        ]
    );
    assert_eq!(device.info().zones[1].resizable, Some((0, 200)));
    assert_eq!(device.info().zones[3].resizable, Some((0, 240)));
    assert_eq!(device.info().led_count(), 1 + 4 + 6);
    assert_eq!(device.info().kind, DeviceKind::Motherboard);

    device.set_colors(&[rgb(0x112233); 11]).unwrap();
    let sent = &device.transport().sent;
    assert_eq!(sent.len(), 2);
    assert_eq!(sent[0][..1], [0x52]);
    assert_eq!(sent[0][74], 0x25);
    assert_eq!(sent[1][..5], [0x53, 0x25, 0x06, 0x00, 0x00]);

    device.set_colors(&[rgb(0x112233); 11]).unwrap();
    assert_eq!(device.transport().sent.len(), 3, "enabled once");

    device.resize_zone(1, 41).unwrap();
    assert!(device.resize_zone(4, 2).is_err());
    assert!(device.resize_zone(1, 201).is_err());
    device.set_colors(&[rgb(0x445566); 52]).unwrap();
    let sent = &device.transport().sent[3..];
    // enable (separate headers), JRAINBOW1, JRAINBOW2, JCORSAIR, combined
    assert_eq!(sent.len(), 5);
    assert_eq!((sent[0][31], sent[0][41]), (0x25, 200));
    assert_eq!(sent[1][2], 0x04);
    assert_eq!(sent[4][2], 0x06);
    assert_eq!(device.transport().pauses, [PER_LED_PACKET_GAP; 3]);
    assert!(device.set_colors(&[rgb(0)]).is_err());
}

#[test]
fn static_device_sequence() {
    // CREATOR TRX40 has no direct mode
    let info = hid_info(0x1462, 0x7C59, (0x0001, 0x00));
    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(config_answer(185)));
    let identified = identify(&mut mock, 0x7C59, "", "MSI X", false).unwrap();
    let mut device = device_for(&info, identified);

    assert_eq!(device.info().zones[1].resizable, Some((0, 1)));
    device.resize_zone(1, 1).unwrap();
    let leds = device.info().led_count();
    let mut current = config_answer(185);
    current[184] = 1;
    device.transport.features.push_back(Ok(current));
    device.set_colors(&vec![rgb(0x00FF00); leds]).unwrap();

    let transport = device.transport();
    assert_eq!(transport.requested, [(0x52, 185)]);
    assert_eq!(transport.sent.len(), 2);
    assert_eq!(transport.sent[0][184], 0, "read-back settings sent unsaved");
    assert_eq!(transport.sent[1][184], 0);
    // JRAINBOW1 with its size byte 1
    assert_eq!(
        &transport.sent[1][31..42],
        [1, 0, 0xFF, 0, 0x28, 0, 0xFF, 0, 0x80, 0, 1]
    );
}

#[test]
fn device_761_sequence() {
    let mut info = hid_info(0x0DB0, 0x0076, (0xFF00, 0x01));
    info.manufacturer = "MSI".to_string();
    info.product = "MYSTIC LIGHT".to_string();
    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(vec![0x52; 64]));
    let identified = identify(
        &mut mock,
        0x0076,
        "",
        "MSI MPG X870E EDGE TI WIFI (MS-7E59)",
        false,
    )
    .unwrap();
    let mut device = device_for(&info, identified);

    assert_eq!(device.info().name, "MSI MYSTIC LIGHT");
    let names: Vec<&str> = device
        .info()
        .zones
        .iter()
        .map(|zone| zone.name.as_str())
        .collect();
    assert_eq!(names, ["JAF", "JARGB 1", "JARGB 2", "JARGB 3", "IO Shield"]);
    device.resize_zone(1, 3).unwrap();
    device.set_colors(&[rgb(0x0000FF); 13]).unwrap();

    let transport = device.transport();
    assert_eq!(transport.requested, [(0x51, 500)]);
    // setup, then only the packets with LEDs: JARGB 1 and the IO shield
    assert_eq!(transport.sent.len(), 3);
    assert_eq!(transport.sent[0][0], 0x50);
    assert_eq!(transport.sent[0][16], 3);
    assert_eq!(
        &transport.sent[1][..10],
        [0x51, 9, 4, 0, 0, 0, 3, 0, 0, 0xFF]
    );
    assert_eq!(&transport.sent[2][..7], [0x51, 9, 6, 0, 0, 0, 10]);

    device.set_colors(&[rgb(0x0000FF); 13]).unwrap();
    assert_eq!(
        device.transport().sent.len(),
        5,
        "setup only when sizes change"
    );

    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(vec![0x52; 64]));
    let identified = identify(
        &mut mock,
        0x0076,
        "",
        "MSI MPG X870E EDGE TI WIFI (MS-7E59)",
        true,
    )
    .unwrap();
    let mut device = device_for(&info, identified);
    assert!(device.info().location.contains("not probed"));
    assert!(device.set_colors(&[rgb(0); 10]).is_err());
    assert!(device.transport().sent.is_empty());
}

#[test]
fn legacy_devices() {
    let info = hid_info(0x1462, 0x7B18, (0x0001, 0x00));
    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(config_answer(162)));
    let mut device = device_for(
        &info,
        identify(&mut mock, 0x7B18, "", "MSI X", false).unwrap(),
    );
    let names: Vec<&str> = device
        .info()
        .zones
        .iter()
        .map(|zone| zone.name.as_str())
        .collect();
    assert_eq!(names, ["JRGB1", "JRGB2", "JRAINBOW1", "Onboard LEDs"]);
    assert_eq!(device.info().led_count(), 3 + 6);
    device.set_colors(&[rgb(0xFF0000); 9]).unwrap();
    assert_eq!(device.transport().sent.len(), 1);
    assert_eq!(device.transport().sent[0].len(), 162);

    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(config_answer(112)));
    let mut device = device_for(
        &info,
        identify(&mut mock, 0x7B18, "", "MSI X", false).unwrap(),
    );
    assert_eq!(device.info().led_count(), 3 + 7);
    assert!(device.resize_zone(3, 3).is_err());
    device.set_colors(&[rgb(0xFF0000); 10]).unwrap();
    assert_eq!(device.transport().sent[0].len(), 112);
}

#[test]
fn imports_zone_based_profiles() {
    let zone = |name: &str, count, min, max| OpenRgbZone {
        name: name.to_string(),
        leds_count: count,
        leds_min: min,
        leds_max: max,
    };
    let controller = OpenRgbController {
        name: "MSI PRO A620M-B (MS-7E28)".to_string(),
        vendor: VENDOR.to_string(),
        description: "MSI Mystic Light Device (185-byte)".to_string(),
        location: "HID: /dev/hidraw4".to_string(),
        active_mode: Some(0),
        modes: vec![OpenRgbMode {
            name: "Direct".to_string(),
            ..OpenRgbMode::default()
        }],
        zones: vec![
            zone("JRGB1", 1, 1, 1),
            zone("JRAINBOW1", 0, 0, 30),
            zone("JRAINBOW2", 12, 0, 30),
            zone("ONBOARD", 2, 2, 2),
        ],
        colors: vec![rgb(1), rgb(2), rgb(3), rgb(4)],
        ..OpenRgbController::default()
    };

    assert_eq!(
        import_colors(&controller),
        Some(vec![rgb(1), Rgb::BLACK, rgb(2), rgb(3), rgb(4)])
    );

    let mut other = controller.clone();
    other.description = "MSI GPU".to_string();
    assert!(MsiMotherboardDriver.import_openrgb(&other).is_none());
}

// ---------------------------------------------------------------------------
// Lighting modes
// ---------------------------------------------------------------------------

#[test]
fn mode_lists_match_openrgb() {
    let lists = [
        (modes::modes_112(), 22),
        (modes::modes_162(), 21),
        (modes::modes_185(true), 23),
        (modes::modes_185(false), 22),
        (modes::modes_761(), 1),
    ];

    for (list, count) in &lists {
        assert!(check_modes(list).is_empty(), "{:#?}", check_modes(list));
        assert_eq!(list.len(), *count);
        assert!(list.iter().all(|mode| !mode.saves_automatically()
            && !mode.requires_entire_device()
            && mode.directions().is_empty()
            && !mode.has_mode_colors()));
    }

    let find = |list: &[ModeInfo], name: &str| list[find_mode(list, name).unwrap()].clone();

    let modes_112 = modes::modes_112();
    assert_eq!(
        (modes_112[0].name.as_str(), modes_112[0].value),
        ("Direct", 100)
    );
    assert_eq!(modes_112[0].color_modes(), [ColorMode::PerLed]);
    assert!(!modes_112[0].has_speed() && !modes_112[0].has_brightness());
    let static_mode = &modes_112[1];
    assert_eq!(
        (static_mode.name.as_str(), static_mode.value),
        ("Static", 1)
    );
    assert!(!static_mode.has_speed());
    assert_eq!(
        (
            static_mode.brightness_min,
            static_mode.brightness_max,
            static_mode.defaults.brightness
        ),
        (0, 10, 10)
    );
    let breathing = find(&modes_112, "Breathing");
    assert_eq!(
        (
            breathing.speed_min,
            breathing.speed_max,
            breathing.defaults.speed
        ),
        (0, 2, 1)
    );
    assert_eq!(breathing.color_modes(), [ColorMode::PerLed]);
    let flashing = find(&modes_112, "Flashing");
    assert_eq!(
        flashing.color_modes(),
        [ColorMode::PerLed, ColorMode::Random]
    );
    assert_eq!(flashing.defaults.color_mode, ColorMode::PerLed);
    let planetary = find(&modes_112, "Planetary");
    assert_eq!(
        (planetary.value, planetary.defaults.color_mode),
        (16, ColorMode::Random)
    );
    assert_eq!(find(&modes_112, "Stack").value, 8);
    assert_eq!(modes_112[21].name, "Rainbow double flashing");

    let modes_162 = modes::modes_162();
    assert_eq!(
        (modes_162[0].name.as_str(), modes_162[0].value),
        ("Direct", 1)
    );
    assert!(modes_162[0].has_brightness() && !modes_162[0].has_speed());
    assert_eq!(modes_162[1].name, "Breathing");

    let modes_185 = modes::modes_185(true);
    let names: Vec<&str> = modes_185.iter().map(|mode| mode.name.as_str()).collect();
    assert_eq!(
        names,
        [
            "Direct",
            "Static",
            "Breathing",
            "Flashing",
            "Double flashing",
            "Lightning",
            "Meteor",
            "Color ring",
            "Planetary",
            "Double meteor",
            "Energy",
            "Blink",
            "Clock",
            "Color pulse",
            "Color shift",
            "Color wave",
            "Marquee",
            "Rainbow wave",
            "Visor",
            "Rainbow flashing",
            "Color ring double flashing",
            "Stack",
            "Fire"
        ]
    );
    let values: Vec<u32> = modes_185.iter().map(|mode| mode.value).collect();
    assert_eq!(
        values,
        [100, 1, 2, 3, 4, 5, 7, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 26, 27, 29, 35, 36, 38]
    );
    assert_eq!(
        find(&modes_185, "Color ring").color_modes(),
        [ColorMode::Random]
    );
    assert_eq!(modes::modes_185(false)[0].name, "Static");
    assert_eq!(modes::modes_761()[0].name, "Direct");
}

/// Writes the zone slot `offset` of an expected packet.
fn slot(packet: &mut [u8], offset: usize, bytes: [u8; 10]) {
    packet[offset..offset + 10].copy_from_slice(&bytes);
}

fn effect_slot(effect: u8, color: Rgb, speed_brightness: u8, color_flags: u8) -> [u8; 10] {
    [
        effect,
        color.r,
        color.g,
        color.b,
        speed_brightness,
        color.r,
        color.g,
        color.b,
        color_flags,
        0,
    ]
}

fn led_colors(count: usize) -> Vec<Rgb> {
    (0..count as u8)
        .map(|index| Rgb::new(index + 1, 0x40 + index, 0x80 + index))
        .collect()
}

fn settings_for(device: &MysticLightDevice<MockTransport>, name: &str) -> (usize, ModeSettings) {
    let modes = device.modes();
    let index = find_mode(&modes, name).unwrap();
    (index, modes[index].defaults.clone())
}

fn legacy_device(size: usize) -> MysticLightDevice<MockTransport> {
    let info = hid_info(0x1462, 0x7B18, (0x0001, 0x00));
    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(config_answer(size)));
    device_for(
        &info,
        identify(&mut mock, 0x7B18, "", "MSI X", false).unwrap(),
    )
}

#[test]
fn modes_112_packets() {
    let mut device = legacy_device(112);
    let colors = led_colors(10);

    // Breathing: speed high, brightness 50 %, per-LED colours.
    let (index, mut settings) = settings_for(&device, "Breathing");
    settings.speed = 2;
    settings.brightness = 5;
    device.set_mode(index, &settings, &colors).unwrap();

    let mut expected = config_answer(112);
    let breathing = |color| effect_slot(2, color, 0x16, 0x80);
    // JRGB1, JRAINBOW1, JCORSAIR
    slot(&mut expected, 1, breathing(colors[0]));
    slot(&mut expected, 11, breathing(colors[1]));
    slot(&mut expected, 21, breathing(colors[2]));
    // Onboard LED i (zone 13 + i) also sets slot i + 1; LED 0 also slot 0
    // (sync master flag 0x81 loses its sync bit up to double flashing);
    // LED 6 has no slot.
    slot(&mut expected, 41, breathing(colors[3]));
    for led in 0..6 {
        slot(&mut expected, 51 + led * 10, breathing(colors[3 + led]));
    }
    assert_eq!(device.transport().sent, [expected.clone()]);

    // Meteor with random colours: synchronised, only the slots up to
    // onboard LED 0 take the effect, the colours still go everywhere.
    let (index, mut settings) = settings_for(&device, "Meteor");
    settings.color_mode = ColorMode::Random;
    settings.speed = 0;
    device.set_mode(index, &settings, &colors).unwrap();

    let meteor = |color| effect_slot(7, color, 0x28 | 0x80, 0x01);
    for (offset, color) in [
        (1, colors[0]),
        (11, colors[1]),
        (21, colors[2]),
        (41, colors[3]),
    ] {
        slot(&mut expected, offset, meteor(color));
    }
    assert_eq!(device.transport().sent.len(), 2);
    assert_eq!(
        device.transport().sent[1],
        expected,
        "slots 51-101 keep Breathing"
    );
    assert_eq!(device.transport().sent[1][111], 0, "never saved");

    // Direct is the direct packet of set_colors.
    let (index, settings) = settings_for(&device, "Direct");
    device.set_mode(index, &settings, &colors).unwrap();
    let mut direct = legacy_device(112);
    direct.set_colors(&colors).unwrap();
    assert_eq!(device.transport().sent[2], direct.transport().sent[0]);
}

#[test]
fn modes_162_packets() {
    let colors = led_colors(9);

    // "Direct" at full brightness is exactly what set_colors sends.
    let mut device = legacy_device(162);
    let (index, mut settings) = settings_for(&device, "Direct");
    assert_eq!(index, 0);
    device.set_mode(index, &settings, &colors).unwrap();
    let mut reference = legacy_device(162);
    reference.set_colors(&colors).unwrap();
    assert_eq!(device.transport().sent, reference.transport().sent);

    // ... and takes OpenRGB's brightness.
    settings.brightness = 3;
    device.set_mode(index, &settings, &colors).unwrap();
    let packet = &device.transport().sent[1];
    assert_eq!(packet.len(), 162);
    assert_eq!(zone_bytes(packet, 1), effect_slot(1, colors[0], 0x0C, 0x80));
    // JRGB2 at 151, JRAINBOW1 at 11
    assert_eq!(
        zone_bytes(packet, 151),
        effect_slot(1, colors[1], 0x0C, 0x80)
    );
    assert_eq!(
        zone_bytes(packet, 11),
        effect_slot(1, colors[2], 0x0C, 0x80)
    );
    assert_eq!(packet[161], 0);

    // Clock: random only, speed low.
    let (index, mut settings) = settings_for(&device, "Clock");
    assert_eq!(settings.color_mode, ColorMode::Random);
    settings.speed = 0;
    device.set_mode(index, &settings, &colors).unwrap();
    let packet = &device.transport().sent[2];
    assert_eq!(
        zone_bytes(packet, 1),
        effect_slot(20, colors[0], 0xA8, 0x01)
    );
    assert_eq!(
        zone_bytes(packet, 41),
        effect_slot(20, colors[3], 0xA8, 0x01)
    );
}

fn per_led_185_device() -> MysticLightDevice<MockTransport> {
    let info = hid_info(0x1462, 0x7C90, (0x0001, 0x00));
    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(config_answer(185)));
    let identified = identify(&mut mock, 0x7C90, "", "MSI X", false).unwrap();
    device_for(&info, identified)
}

#[test]
fn modes_185_device_sequence() {
    let mut device = per_led_185_device();
    let leds = device.info().led_count();
    let colors = led_colors(leds);
    let first_of = |zone: usize| colors[device.info().zone_offset(zone)];
    let (jrgb1, pipe1, onboard) = (first_of(0), first_of(4), first_of(5));

    // Breathing, speed high, brightness 50 %: the controller's settings
    // go back unsaved first, then the new ones.
    let (index, mut settings) = settings_for(&device, "Breathing");
    assert_eq!(index, 2);
    settings.speed = 2;
    settings.brightness = 5;
    let mut current = config_answer(185);
    current[184] = 1;
    current[7] = 0x33;
    device.transport.features.push_back(Ok(current.clone()));
    device.set_mode(index, &settings, &colors).unwrap();

    let mut expected = config_answer(185);
    let breathing = |color| effect_slot(2, color, 0x16, 0x80);
    slot(&mut expected, 1, breathing(jrgb1));
    slot(&mut expected, 11, breathing(pipe1));
    // onboard LED 0 and the 6 onboard slots after it (up to lightning)
    for onboard_slot in 0..=6 {
        slot(&mut expected, 74 + onboard_slot * 10, breathing(onboard));
    }
    current[184] = 0;
    let transport = device.transport();
    assert_eq!(transport.requested.last(), Some(&(0x52, 185)));
    assert_eq!(transport.sent, [current, expected]);

    // Direct enables per-LED data again before the colours.
    let (index, settings) = settings_for(&device, "Direct");
    device.set_mode(index, &settings, &colors).unwrap();
    let sent = &device.transport().sent[2..];
    assert_eq!(sent.len(), 2);
    assert_eq!((sent[0][0], sent[0][74]), (0x52, 0x25));
    assert_eq!(sent[1][..5], [0x53, 0x25, 0x06, 0x00, 0x00]);
    device.set_mode(index, &settings, &colors).unwrap();
    assert_eq!(device.transport().sent.len(), 6, "Direct always enables");

    // Effects need every per-LED colour, random ones do not.
    let (index, mut settings) = settings_for(&device, "Flashing");
    assert!(device.set_mode(index, &settings, &colors[1..]).is_err());
    settings.color_mode = ColorMode::Random;
    device.set_mode(index, &settings, &[]).unwrap();
    let packet = device.transport().sent.last().unwrap();
    assert_eq!(
        zone_bytes(packet, 1),
        effect_slot(3, Rgb::BLACK, 0x29, 0x00)
    );
    assert!(device.set_mode(23, &settings, &colors).is_err());
}

#[test]
fn mode_packet_185_without_onboard_leds() {
    // MPG Z790-S WIFI: JRGB1 only; Meteor with random colours
    let z790 = layout(0x7D88);
    let mut settings = config_answer(SIZE_185);
    settings[184] = 1;
    settings[74 + 4] = 0x7F;
    settings[74 + 8] = 0x40;
    let color = [rgb(0xABCDEF)];
    let effect = Effect {
        mode: 7,
        speed: 0,
        brightness: 10,
        random: true,
    };
    let packet = z790.mode_packet(&settings, &[(ZONE_J_RGB_1, &color)], effect);

    assert_eq!(packet[184], 0);
    assert_eq!(
        zone_bytes(&packet, 1),
        [7, 0xAB, 0xCD, 0xEF, 0x28, 0xAB, 0xCD, 0xEF, 0x00, 0]
    );
    // the onboard zone follows JRGB1 and syncs JRGB/JPIPE above lightning
    assert_eq!(
        zone_bytes(&packet, 74),
        [7, 0xAB, 0xCD, 0xEF, 0xFF, 0xAB, 0xCD, 0xEF, 0x71, 0]
    );
}

#[test]
fn mode_packet_185_onboard_and_rainbow3() {
    let board = Board185 {
        pid: 0x1234,
        ..boards::DEFAULT_185
    };
    let default = Layout185::new(board, 0x1234);
    let mut settings = config_answer(SIZE_185);
    settings[63] = 60;
    let onboard = [rgb(0x0000AA), rgb(0x00BB00)];
    let rainbow3 = [rgb(0x445566)];
    // Fire, speed medium, brightness 70 %, random colours
    let effect = Effect {
        mode: 38,
        speed: 1,
        brightness: 7,
        random: true,
    };
    let packet = default.mode_packet(
        &settings,
        &[
            (ZONE_J_RAINBOW_3, &rainbow3),
            (ZONE_ON_BOARD_LED_0, &onboard),
        ],
        effect,
    );

    assert_eq!(
        &packet[53..64],
        [38, 0x44, 0x55, 0x66, 0x1D, 0x44, 0x55, 0x66, 0x00, 4, 60]
    );
    assert_eq!(
        zone_bytes(&packet, 74),
        [38, 0, 0, 0xAA, 0x9D, 0, 0, 0xAA, 0x30, 0]
    );
    // above lightning the onboard slots keep their effect, take the colour
    for onboard_slot in 1..=6 {
        assert_eq!(
            zone_bytes(&packet, 74 + onboard_slot * 10),
            [0, 0, 0, 0xAA, 0, 0, 0, 0xAA, 0, 0]
        );
    }
}

#[test]
fn modes_185_without_direct_and_761() {
    // CREATOR TRX40 has no direct mode
    let info = hid_info(0x1462, 0x7C59, (0x0001, 0x00));
    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(config_answer(185)));
    let identified = identify(&mut mock, 0x7C59, "", "MSI X", false).unwrap();
    let device = device_for(&info, identified);
    assert_eq!(device.modes(), modes::modes_185(false));

    let info = hid_info(0x0DB0, 0x0076, (0xFF00, 0x01));
    let identified = |dry_run| {
        let mut mock = MockTransport::default();
        mock.features.push_back(Ok(vec![0x52; 64]));
        identify(
            &mut mock,
            0x0076,
            "",
            "MSI MPG X870E EDGE TI WIFI (MS-7E59)",
            dry_run,
        )
        .unwrap()
    };
    let mut device = device_for(&info, identified(false));
    assert_eq!(device.modes(), modes::modes_761());
    let colors = led_colors(device.info().led_count());
    let (index, settings) = settings_for(&device, "Direct");
    device.set_mode(index, &settings, &colors).unwrap();
    let mut reference = device_for(&info, identified(false));
    reference.set_colors(&colors).unwrap();
    assert_eq!(device.transport().sent, reference.transport().sent);

    let mut unprobed = device_for(&info, identified(true));
    assert!(unprobed.set_mode(index, &settings, &colors).is_err());
    assert!(unprobed.transport().sent.is_empty());
}

/// Builds the device of `pid` with a configuration answer of `size` bytes.
fn device_of(pid: u16, size: usize) -> MysticLightDevice<MockTransport> {
    let info = hid_info(0x1462, pid, (0x0001, 0x00));
    let mut mock = MockTransport::default();
    mock.features.push_back(Ok(config_answer(size)));
    device_for(&info, identify(&mut mock, pid, "", "MSI X", false).unwrap())
}

/// After every effect mode, `set_colors` must send what it sends on a
/// freshly detected device: the packets of the colour path.
fn assert_colors_end_every_effect(make: impl Fn() -> MysticLightDevice<MockTransport>) {
    let mut fresh = make();
    let colors = led_colors(fresh.info().led_count());
    fresh.set_colors(&colors).unwrap();
    // The enable packet (when there is one) and the colour packet(s)
    let expected = fresh.transport().sent.clone();
    let expected_colour = expected.last().unwrap().clone();

    let modes = fresh.modes();
    let mut checked = 0;

    for (index, mode) in modes.iter().enumerate() {
        if mode.value == u32::from(MODE_DIRECT_DUMMY) {
            continue;
        }

        let mut device = make();
        let settings = mode.defaults.clone();
        device.set_mode(index, &settings, &colors).unwrap();
        let before = device.transport().sent.len();

        device.set_colors(&colors).unwrap();
        let sent = &device.transport().sent[before..];

        assert_eq!(
            sent.last(),
            Some(&expected_colour),
            "{} then set_colors",
            mode.name
        );
        // A second call needs no new enable packet either way
        assert_eq!(sent.len(), expected.len(), "{} then set_colors", mode.name);
        checked += 1;
    }

    assert!(checked > 0);
}

#[test]
fn set_colors_after_mode_ends_the_effect_112_and_162() {
    assert_colors_end_every_effect(|| legacy_device(112));
    assert_colors_end_every_effect(|| legacy_device(162));
}

#[test]
fn set_colors_after_mode_ends_the_effect_185_per_led() {
    assert_colors_end_every_effect(per_led_185_device);

    // The per-LED data is enabled again, not skipped as after set_colors
    let mut device = per_led_185_device();
    let colors = led_colors(device.info().led_count());
    device.set_colors(&colors).unwrap();
    let (index, settings) = settings_for(&device, "Breathing");
    device.set_mode(index, &settings, &colors).unwrap();
    let before = device.transport().sent.len();
    device.set_colors(&colors).unwrap();
    let sent = &device.transport().sent[before..];
    assert_eq!((sent[0][0], sent[0][74]), (0x52, 0x25));
    assert_eq!(sent[1][..2], [0x53, 0x25]);
}

#[test]
fn set_colors_after_mode_ends_the_effect_185_static_and_zone_based() {
    // CREATOR TRX40 has no direct mode: the static effect
    assert_colors_end_every_effect(|| device_of(0x7C59, 185));
    // 0x7C36 is zone based
    assert_colors_end_every_effect(|| device_of(0x7C36, 185));
}

#[test]
fn set_colors_after_mode_761_has_no_effects() {
    // The 761-byte controller only has "Direct": nothing to end
    assert_eq!(modes::modes_761().len(), 1);
}
