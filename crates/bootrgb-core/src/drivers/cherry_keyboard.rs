//! Cherry keyboards with per-key RGB (MX BOARD, G80-3000N, MV BOARD, ...)
//! over USB HID.
//!
//! Ported from OpenRGB's `CherryKeyboardController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the 25
//! product ids it registers, the 64-byte packet framing, the checksum and the
//! custom (per-key) colour upload.
//!
//! Matching, as OpenRGB's `REGISTER_HID_DETECTOR_IP`: vendor id 0x046A, one
//! of the product ids below, USB interface 1 and usage page 0xFF1C. The
//! models without a backlight or with a white backlight are registered by
//! OpenRGB too, so they are listed here as well; the keyboard simply ignores
//! what it cannot show.
//!
//! Detection only enumerates; nothing is written to the keyboard until
//! [`Device::set_colors`].
//!
//! Writing colours sends, every time:
//! 1. the "set parameter 0" packet that selects mode Custom (0x08) at full
//!    brightness (4) and normal speed (2), with no direction, no random
//!    colour and a black mode colour, exactly what OpenRGB sends when its
//!    Custom mode is selected;
//! 2. the 126 per-key colours (6 x 21 matrix cells, 3 bytes each) in seven
//!    "write custom colour data" packets of 54 bytes.
//!
//! Every packet is followed by a read of the keyboard's acknowledgement
//! (bounded by a timeout here, OpenRGB blocks). The Begin/End packets
//! OpenRGB defines are never sent by its controller and are not sent here.
//! There is no flash or profile-save command in this protocol; as OpenRGB's
//! mode flags say, the keyboard saves the active mode on its own.
//!
//! The checksum (bytes 1 and 2) is the sum of bytes 3..64. OpenRGB computes
//! it over `char`, which is signed on x86, so bytes of 0x80 and above count
//! as negative. That behaviour is reproduced bit for bit because it is what
//! has been running against real keyboards.
//!
//! The keyboard matrix has gaps (not every cell is a key), but the LED list
//! is the full 126 cells in the keyboard's own order, so the zone is one
//! 126-LED zone named "Keyboard".

use std::io;
use std::path::{Path, PathBuf};
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "cherry_keyboard";
const VENDOR: &str = "Cherry";

const VENDOR_ID: u16 = 0x046A;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF1C;

const PACKET_SIZE: usize = 64;
const REPORT_ID: u8 = 0x04;
/// Largest colour payload of one packet (`CHERRY_KB_MAX_PACKET_SIZE`).
const MAX_DATA_PER_PACKET: usize = 0x36;
const ACK_TIMEOUT: Duration = Duration::from_millis(200);

const MATRIX_HEIGHT: usize = 6;
const MATRIX_WIDTH: usize = 21;
const LED_COUNT: usize = MATRIX_HEIGHT * MATRIX_WIDTH;

const COMMAND_SET_PARAMETER: u8 = 0x06;
const COMMAND_WRITE_CUSTOM_COLOR_DATA: u8 = 0x0B;

const PARAMETER_MODE: u8 = 0x00;
const MODE_CUSTOM: u8 = 0x08;
const BRIGHTNESS_HIGHEST: u8 = 0x04;
const SPEED_NORMAL: u8 = 0x02;

/// One keyboard OpenRGB registers.
struct Model {
    /// OpenRGB detector and controller name.
    name: &'static str,
    product_id: u16,
}

const fn model(name: &'static str, product_id: u16) -> Model {
    Model { name, product_id }
}

const MODELS: [Model; 25] = [
    model("Cherry Keyboard MX BOARD 3.0S FL NBL", 0x0077),
    model("Cherry Keyboard MX BOARD 3.0S FL RGB", 0x0079),
    model("Cherry Keyboard MX BOARD 3.0S FL RGB KOREAN", 0x0083),
    model("Cherry Keyboard MX 1.0 FL BL", 0x00AB),
    model("Cherry Keyboard MX BOARD 1.0 TKL RGB", 0x00AC),
    model("Cherry Keyboard MX BOARD 8.0 TKL RGB", 0x00B7),
    model("Cherry Keyboard MX BOARD 10.0 FL RGB", 0x00BB),
    model("Cherry Keyboard G80-3000 TKL NBL", 0x00C3),
    model("Cherry Keyboard MX BOARD 2.0S FL RGB (EU)", 0x01A6),
    model("Cherry Keyboard MX BOARD 2.0S FL RGB (US)", 0x00C4),
    model("Cherry Keyboard MX BOARD 2.0S FL NBL", 0x00CE),
    model("Cherry Keyboard G80-3000 TKL RGB", 0x00C5),
    model("Cherry Keyboard MV BOARD 3.0 FL RGB", 0x00C7),
    model("Cherry Keyboard CCF MX 8.0 TKL BL", 0x00C9),
    model("Cherry Keyboard CCF MX 1.0 TKL BL", 0x00CA),
    model("Cherry Keyboard CCF MX 1.0 TKL NBL", 0x00CB),
    model("Cherry Keyboard G80-3000 TKL NBL KOREAN", 0x00CD),
    model("Cherry Keyboard MX 1.0 FL NBL", 0x00D2),
    model("Cherry Keyboard MX 1.0 FL RGB", 0x00D3),
    model("Cherry Keyboard G80-3000N TKL RGB (EU)", 0x00DD),
    model("Cherry Keyboard G80-3000N TKL RGB (US)", 0x00E0),
    model("Cherry Keyboard G80-3000N FL RGB (EU)", 0x00DE),
    model("Cherry Keyboard G80-3000N FL RGB (US)", 0x00E1),
    model("Cherry Keyboard MX BOARD 10.0N FL RGB (EU)", 0x00DF),
    model("Cherry Keyboard MX BOARD 10.0N FL RGB (US)", 0x00E2),
];

/// The registered model a hidraw node is, if any.
fn model_of(info: &HidDeviceInfo) -> Option<&'static Model> {
    if info.vendor_id != VENDOR_ID
        || info.interface_number != Some(INTERFACE)
        || !info.has_usage_page(USAGE_PAGE)
    {
        return None;
    }

    MODELS
        .iter()
        .find(|model| info.product_id == model.product_id)
}

/// Sets bytes 1 and 2 of `packet` to the little-endian sum of bytes 3..64,
/// counting each byte as a signed `char` like OpenRGB does on x86.
fn compute_checksum(packet: &mut [u8; PACKET_SIZE]) {
    let sum = packet[3..].iter().fold(0u16, |sum, &byte| {
        sum.wrapping_add(i16::from(byte as i8) as u16)
    });

    packet[1] = sum as u8;
    packet[2] = (sum >> 8) as u8;
}

/// `SendKeyboardParameter` with a data block (always sent as parameter 0,
/// which carries the whole mode setting).
fn parameter_packet(parameter: u8, data: &[u8]) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];

    packet[0] = REPORT_ID;
    packet[3] = COMMAND_SET_PARAMETER;
    packet[4] = data.len() as u8;
    packet[5] = parameter;
    packet[7] = 0x55;
    packet[8..8 + data.len()].copy_from_slice(data);

    compute_checksum(&mut packet);
    packet
}

/// `SendKeyboardModeEx`.
fn mode_packet(
    mode: u8,
    brightness: u8,
    speed: u8,
    direction: u8,
    random: bool,
    color: Rgb,
) -> [u8; PACKET_SIZE] {
    parameter_packet(
        PARAMETER_MODE,
        &[
            0x00,
            mode,
            brightness,
            speed,
            direction,
            u8::from(random),
            color.r,
            color.g,
            color.b,
        ],
    )
}

/// `SendKeyboardData`: `data` (at most 54 bytes) at byte `offset` of the
/// custom colour table.
fn data_packet(data: &[u8], offset: u16) -> [u8; PACKET_SIZE] {
    let mut packet = [0u8; PACKET_SIZE];

    packet[0] = REPORT_ID;
    packet[3] = COMMAND_WRITE_CUSTOM_COLOR_DATA;
    packet[4] = data.len() as u8;
    packet[5] = offset as u8;
    packet[6] = (offset >> 8) as u8;
    packet[8..8 + data.len()].copy_from_slice(data);

    compute_checksum(&mut packet);
    packet
}

/// The packets that show `colors` in Custom mode.
fn color_packets(colors: &[Rgb]) -> Vec<[u8; PACKET_SIZE]> {
    let mut packets = vec![mode_packet(
        MODE_CUSTOM,
        BRIGHTNESS_HIGHEST,
        SPEED_NORMAL,
        0,
        false,
        Rgb::BLACK,
    )];

    let bytes: Vec<u8> = colors
        .iter()
        .flat_map(|color| [color.r, color.g, color.b])
        .collect();

    for (index, chunk) in bytes.chunks(MAX_DATA_PER_PACKET).enumerate() {
        packets.push(data_packet(chunk, (index * MAX_DATA_PER_PACKET) as u16));
    }

    packets
}

/// One write followed by one acknowledgement read.
trait Transport {
    fn exchange(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()>;
}

struct HidTransport(HidDevice);

impl Transport for HidTransport {
    fn exchange(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()> {
        self.0.write(packet)?;

        // The acknowledgement carries nothing we need; a missing one is
        // not an error.
        let mut answer = [0u8; PACKET_SIZE];
        self.0.read_timeout(&mut answer, ACK_TIMEOUT)?;
        Ok(())
    }
}

fn write_colors(transport: &mut dyn Transport, colors: &[Rgb]) -> io::Result<()> {
    for packet in color_packets(colors) {
        transport.exchange(&packet)?;
    }

    Ok(())
}

struct CherryKeyboard {
    info: DeviceInfo,
    transport: HidTransport,
}

impl Device for CherryKeyboard {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::protocol(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        write_colors(&mut self.transport, colors)
            .map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }
}

struct CherryDriver;

impl CherryDriver {
    fn probe(
        &self,
        node: &HidDeviceInfo,
        model: &Model,
        id: String,
    ) -> Result<CherryKeyboard, String> {
        let device = node
            .open()
            .map_err(|err| format!("cannot open {}: {err}", node.path.display()))?;

        Ok(CherryKeyboard {
            info: DeviceInfo {
                id,
                name: model.name.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: node.location(),
                driver: DRIVER_NAME.to_string(),
                zones: vec![ZoneInfo::fixed("Keyboard", LED_COUNT)],
            },
            transport: HidTransport(device),
        })
    }
}

impl Driver for CherryDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<(HidDeviceInfo, &'static Model)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|info| model_of(info).map(|model| (info.clone(), model)))
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, model) in candidates {
            if !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            let base_id = node.stable_id();
            let taken = devices
                .iter()
                .filter(|device| {
                    device.info().id == base_id
                        || device.info().id.starts_with(&format!("{base_id}#"))
                })
                .count();
            let id = if taken == 0 {
                base_id
            } else {
                format!("{base_id}#{}", taken + 1)
            };

            match self.probe(&node, model, id) {
                Ok(keyboard) => devices.push(Box::new(keyboard)),
                Err(message) => ctx.log(message),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR {
            return None;
        }

        let model = MODELS.iter().find(|model| model.name == controller.name)?;
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;

        if model_of(&info)?.product_id != model.product_id {
            return None;
        }

        import_colors(controller)
            .map(|colors| DeviceConfig::new(info.stable_id(), model.name, colors))
    }
}

/// The colours OpenRGB shows: per-key colours in Custom mode, the mode
/// colour on every key in Static mode, otherwise the stored per-key colours
/// as the closest static equivalent.
fn import_colors(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    let mode = controller
        .active_mode
        .and_then(|index| controller.modes.get(index));

    let colors = match mode {
        Some(mode) if mode.name == "Static" && !mode.colors.is_empty() => {
            vec![mode.colors[0]; LED_COUNT]
        }
        _ => controller.effective_colors(),
    };

    (!colors.is_empty()).then_some(colors)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CherryDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::openrgb::OpenRgbMode;

    fn node(product_id: u16, interface: Option<u8>, page: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw9"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: VENDOR_ID,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-3/input1".to_string(),
            usages: vec![HidUsage { page, usage: 1 }],
        }
    }

    #[derive(Default)]
    struct Recorder {
        packets: Vec<[u8; PACKET_SIZE]>,
    }

    impl Transport for Recorder {
        fn exchange(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()> {
            self.packets.push(*packet);
            Ok(())
        }
    }

    #[test]
    fn registers_every_openrgb_model() {
        assert_eq!(MODELS.len(), 25);

        let mut ids: Vec<u16> = MODELS.iter().map(|model| model.product_id).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), 25);
        assert!(MODELS
            .iter()
            .all(|model| model.name.starts_with("Cherry Keyboard ")));
        assert_eq!(
            model_of(&node(0x01A6, Some(1), USAGE_PAGE)).unwrap().name,
            "Cherry Keyboard MX BOARD 2.0S FL RGB (EU)"
        );
        assert_eq!(
            model_of(&node(0x00E2, Some(1), USAGE_PAGE)).unwrap().name,
            "Cherry Keyboard MX BOARD 10.0N FL RGB (US)"
        );
    }

    #[test]
    fn matching_needs_interface_and_usage_page() {
        assert!(model_of(&node(0x00DD, Some(1), USAGE_PAGE)).is_some());
        assert!(model_of(&node(0x00DD, Some(0), USAGE_PAGE)).is_none());
        assert!(model_of(&node(0x00DD, None, USAGE_PAGE)).is_none());
        assert!(model_of(&node(0x00DD, Some(1), 0xFF00)).is_none());
        assert!(model_of(&node(0x0001, Some(1), USAGE_PAGE)).is_none());

        let mut other_vendor = node(0x00DD, Some(1), USAGE_PAGE);
        other_vendor.vendor_id = 0x046D;
        assert!(model_of(&other_vendor).is_none());
    }

    #[test]
    fn mode_packet_layout() {
        let packet = mode_packet(MODE_CUSTOM, 4, 2, 0, false, Rgb::BLACK);

        assert_eq!(packet[0], 0x04);
        assert_eq!(packet[3], 0x06);
        assert_eq!(packet[4], 9);
        assert_eq!(packet[5], 0);
        assert_eq!(packet[7], 0x55);
        assert_eq!(&packet[8..17], &[0, 0x08, 4, 2, 0, 0, 0, 0, 0]);

        // 0x06 + 9 + 0x55 + 0x08 + 4 + 2
        let sum = 0x06 + 9 + 0x55 + 0x08 + 4 + 2;
        assert_eq!(u16::from_le_bytes([packet[1], packet[2]]), sum);
    }

    #[test]
    fn mode_packet_carries_random_flag_and_color() {
        let packet = mode_packet(0x02, 3, 1, 0, true, Rgb::new(1, 2, 3));
        assert_eq!(&packet[8..17], &[0, 0x02, 3, 1, 0, 1, 1, 2, 3]);
    }

    #[test]
    fn checksum_counts_high_bytes_as_signed() {
        let packet = data_packet(&[0xFF, 0x80, 0x01], 0);
        // 0x0B + 3 (length) + 0 + 0 + 0 (bytes 3..8) with the data: -1 - 128 + 1
        let expected = (0x0Bi32 + 3 - 1 - 128 + 1) as u16;
        assert_eq!(u16::from_le_bytes([packet[1], packet[2]]), expected);

        // A packet whose signed sum is negative wraps into the high byte
        let packet = data_packet(&[0xFF; 54], 0);
        let expected = (0x0Bi32 + 54 - 54) as u16;
        assert_eq!(u16::from_le_bytes([packet[1], packet[2]]), expected);
    }

    #[test]
    fn data_packet_layout() {
        let packet = data_packet(&[1, 2, 3, 4], 0x0136);

        assert_eq!(packet[0], 0x04);
        assert_eq!(packet[3], 0x0B);
        assert_eq!(packet[4], 4);
        assert_eq!(packet[5], 0x36);
        assert_eq!(packet[6], 0x01);
        assert_eq!(packet[7], 0);
        assert_eq!(&packet[8..12], &[1, 2, 3, 4]);
        assert!(packet[12..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn uploads_126_keys_in_seven_packets() {
        let colors: Vec<Rgb> = (0..LED_COUNT).map(|i| Rgb::new(i as u8, 0, 1)).collect();
        let mut recorder = Recorder::default();
        write_colors(&mut recorder, &colors).unwrap();

        // mode packet + 7 data packets
        assert_eq!(recorder.packets.len(), 8);
        assert_eq!(recorder.packets[0][3], 0x06);

        let mut uploaded = Vec::new();

        for (index, packet) in recorder.packets[1..].iter().enumerate() {
            assert_eq!(packet[3], 0x0B);
            assert_eq!(packet[4], 54);
            let offset = usize::from(packet[5]) | (usize::from(packet[6]) << 8);
            assert_eq!(offset, index * 54);
            uploaded.extend_from_slice(&packet[8..8 + 54]);
        }

        assert_eq!(uploaded.len(), LED_COUNT * 3);
        assert_eq!(&uploaded[0..3], &[0, 0, 1]);
        assert_eq!(&uploaded[3 * 125..], &[125, 0, 1]);
    }

    #[test]
    fn short_final_chunk_keeps_its_length() {
        let packets = color_packets(&[Rgb::WHITE; 19]);

        // 57 bytes: 54 + 3
        assert_eq!(packets.len(), 3);
        assert_eq!(packets[1][4], 54);
        assert_eq!(packets[2][4], 3);
        assert_eq!(packets[2][5], 54);
    }

    #[test]
    fn import_prefers_static_mode_colour() {
        let mut controller = OpenRgbController {
            name: MODELS[0].name.to_string(),
            vendor: VENDOR.to_string(),
            modes: vec![
                OpenRgbMode {
                    name: "Custom".into(),
                    colors: vec![],
                },
                OpenRgbMode {
                    name: "Static".into(),
                    colors: vec![Rgb::new(9, 8, 7)],
                },
            ],
            active_mode: Some(1),
            colors: vec![Rgb::BLACK; LED_COUNT],
            ..OpenRgbController::default()
        };

        assert_eq!(
            import_colors(&controller),
            Some(vec![Rgb::new(9, 8, 7); LED_COUNT])
        );

        controller.active_mode = Some(0);
        controller.colors = vec![Rgb::new(1, 1, 1); LED_COUNT];
        assert_eq!(
            import_colors(&controller),
            Some(vec![Rgb::new(1, 1, 1); LED_COUNT])
        );
    }
}
