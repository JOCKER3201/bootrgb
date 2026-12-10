// SPDX-License-Identifier: GPL-2.0-or-later
//
//! LG UltraGear monitors with a rear LED ring (48 LEDs), over hidraw.
//!
//! Ported from OpenRGB's `LGMonitorController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! detector, the packet layout, the checksum and the mode commands.
//!
//! Detection (OpenRGB `REGISTER_HID_DETECTOR_IPU`): vendor 0x043E, product
//! 0x9A8A (LG 27GN950-B), interface 1, usage page 0xFF01, usage 0x01. The
//! node is only opened; nothing is sent. OpenRGB's registration for the
//! 38GL950G (product 0x9A57) is commented out there as untested and is not
//! ported.
//!
//! All packets are 65-byte output reports with report id 0. Every command
//! is `S C <command> 02 <length> <payload...> <xor checksum> E D`; the
//! checksum is the XOR of all bytes from `S` up to the checksum.
//!
//! # Colours
//!
//! OpenRGB's "Direct" mode streams a 48-LED frame (`C1 02 91 00`, 144 bytes
//! RGB, three 64-byte chunks) after switching the lighting on (`CF`) and
//! into direct mode (`CA 02 02 03 08`). The firmware drops the frame when
//! OpenRGB stops refreshing it (OpenRGB resends it from a keep-alive
//! thread every 500 ms), so a single frame written at boot may revert to the
//! firmware's own effect after a short while.
//!
//! That is why a frame with one colour on every LED is shown through the
//! firmware's "Static" mode instead (`CA ... 03 01`, brightness `CF ... 01
//! 0C`, slot-1 colour `CD 02 04 01 R G B`), which the monitor keeps itself
//! (OpenRGB marks it "automatic save"; no save command exists or is sent).
//! Only frames with different colours use the direct stream. Before the
//! first colour the lighting is switched on (`CF 02 02 01 00`), as OpenRGB
//! does for its Direct mode.
//!
//! # Lighting modes
//!
//! OpenRGB's five modes are ported: Direct (same as `set_colors`), Static
//! (one colour in slot 1 and a brightness of 1-12), Spectrum Cycle and
//! Rainbow Wave (brightness 1-12) and Off. `LGMonitorController::SetMode`
//! sends, in this order, for Static the slot-1 mode, the brightness and the
//! slot colour, for the two cycles the mode and the brightness, and for Off
//! the power-off command. Like OpenRGB, none of them switches the lighting
//! on first: after Off, only a Direct frame (or `set_colors`) does. OpenRGB
//! marks all but Direct `MODE_FLAG_AUTOMATIC_SAVE`: the monitor keeps them
//! itself, and no save command exists.

use std::io;
use std::path::Path;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x043E;
const PRODUCT_27GN950_B: u16 = 0x9A8A;
const INTERFACE: u8 = 1;
const USAGE_PAGE: u16 = 0xFF01;
const USAGE: u16 = 0x01;

/// OpenRGB's detector and controller name.
const NAME: &str = "LG 27GN950-B Monitor";

const LED_COUNT: usize = 48;
/// Report id 0 plus 64 payload bytes.
const PACKET_SIZE: usize = 65;
const CHUNK_SIZE: usize = 64;

const START_1: u8 = 0x53; // 'S'
const START_2: u8 = 0x43; // 'C'
const END_1: u8 = 0x45; // 'E'
const END_2: u8 = 0x44; // 'D'

const SET_POWER_STATE: u8 = 0xCF;
const SET_COLOR: u8 = 0xCD;
const SET_MODE: u8 = 0xCA;
const DIRECT_CTL: u8 = 0xC1;

const POWER_ON: u8 = 0x01;
const MODE_CTL: u8 = 0x03;
const BRIGHTNESS_CTL: u8 = 0x01;

const MODE_DIRECT: u8 = 0x08;
const MODE_STATIC_SLOT_1: u8 = 0x01;
const MODE_SPECTRUM_CYCLE: u8 = 0x05;
const MODE_RAINBOW: u8 = 0x06;
const MODE_OFF: u8 = 0x00;
/// The brightness range of the modes with one is 1-12.
const BRIGHTNESS_MIN: u8 = 1;
const BRIGHTNESS_MAX: u8 = 12;

/// XOR of `data[start..end]`.
fn checksum(data: &[u8], start: usize, end: usize) -> u8 {
    data[start..end].iter().fold(0, |acc, byte| acc ^ byte)
}

/// A short command in a 65-byte report: `S C command 02 length payload crc
/// E D`, the checksum covering everything from `S`.
fn command_packet(command: u8, length: u8, payload: &[u8]) -> [u8; PACKET_SIZE] {
    let mut buf = [0u8; PACKET_SIZE];

    buf[1] = START_1;
    buf[2] = START_2;
    buf[3] = command;
    buf[4] = 0x02;
    buf[5] = length;
    buf[6..6 + payload.len()].copy_from_slice(payload);

    let crc_index = 8.max(6 + payload.len());
    buf[crc_index] = checksum(&buf, 1, crc_index);
    buf[crc_index + 1] = END_1;
    buf[crc_index + 2] = END_2;

    buf
}

/// OpenRGB `TurnOn`.
fn power_packet(on: bool) -> [u8; PACKET_SIZE] {
    command_packet(SET_POWER_STATE, 0x02, &[if on { POWER_ON } else { 0x02 }])
}

/// OpenRGB `EnableMode`.
fn mode_packet(mode: u8) -> [u8; PACKET_SIZE] {
    command_packet(SET_MODE, 0x02, &[MODE_CTL, mode])
}

/// OpenRGB `SetBrightness`.
fn brightness_packet(brightness: u8) -> [u8; PACKET_SIZE] {
    command_packet(SET_POWER_STATE, 0x02, &[BRIGHTNESS_CTL, brightness])
}

/// OpenRGB `SetSlotColor`.
fn slot_color_packet(slot: u8, color: Rgb) -> [u8; PACKET_SIZE] {
    command_packet(SET_COLOR, 0x04, &[slot, color.r, color.g, color.b])
}

/// The three 65-byte reports of a direct frame (OpenRGB `SetDirect`).
fn direct_packets(colors: &[Rgb; LED_COUNT]) -> [[u8; PACKET_SIZE]; 3] {
    let mut data = [0u8; 3 * CHUNK_SIZE];
    let mut offset = 0;

    for byte in [START_1, START_2, DIRECT_CTL, 0x02, 0x91, 0x00] {
        data[offset] = byte;
        offset += 1;
    }

    for color in colors {
        for byte in [color.r, color.g, color.b] {
            data[offset] = byte;
            offset += 1;
        }
    }

    data[offset] = checksum(&data, 0, offset);
    data[offset + 1] = END_1;
    data[offset + 2] = END_2;

    let mut packets = [[0u8; PACKET_SIZE]; 3];

    for (packet, chunk) in packets.iter_mut().zip(data.chunks(CHUNK_SIZE)) {
        packet[1..].copy_from_slice(chunk);
    }

    packets
}

/// Where the reports go.
trait Sink {
    fn send(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn send(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()> {
        self.write(packet).map(|_| ())
    }
}

/// What the monitor was last told, like OpenRGB's `on` and
/// `direct_mode_enabled`.
#[derive(Default)]
struct State {
    on: bool,
    direct: bool,
}

/// Shows `colors`: uniform frames in Static mode, others as a direct frame.
fn show(sink: &mut dyn Sink, state: &mut State, colors: &[Rgb; LED_COUNT]) -> io::Result<()> {
    if !state.on {
        sink.send(&power_packet(true))?;
        state.on = true;
    }

    if colors.iter().all(|color| *color == colors[0]) {
        sink.send(&mode_packet(MODE_STATIC_SLOT_1))?;
        sink.send(&brightness_packet(BRIGHTNESS_MAX))?;
        sink.send(&slot_color_packet(MODE_STATIC_SLOT_1, colors[0]))?;
        state.direct = false;
        return Ok(());
    }

    if !state.direct {
        sink.send(&mode_packet(MODE_DIRECT))?;
        state.direct = true;
    }

    for packet in &direct_packets(colors) {
        sink.send(packet)?;
    }

    Ok(())
}

/// The modes OpenRGB's `RGBController_LGMonitor` constructor pushes. Its
/// `Static.colors.resize(1)` starts with one black colour.
fn monitor_modes() -> Vec<ModeInfo> {
    let brightness = |mode: ModeInfo| {
        mode.with_brightness(
            u32::from(BRIGHTNESS_MIN),
            u32::from(BRIGHTNESS_MAX),
            u32::from(BRIGHTNESS_MAX),
        )
        .with_flags(ModeFlags::AUTOMATIC_SAVE)
    };

    vec![
        ModeInfo::new("Direct", u32::from(MODE_DIRECT)).with_per_led_colors(),
        brightness(
            ModeInfo::new("Static", u32::from(MODE_STATIC_SLOT_1)).with_mode_colors(
                1,
                1,
                &[Rgb::BLACK],
            ),
        ),
        brightness(ModeInfo::new(
            "Spectrum Cycle",
            u32::from(MODE_SPECTRUM_CYCLE),
        )),
        brightness(ModeInfo::new("Rainbow Wave", u32::from(MODE_RAINBOW))),
        ModeInfo::new("Off", u32::from(MODE_OFF)).with_flags(ModeFlags::AUTOMATIC_SAVE),
    ]
}

/// OpenRGB `LGMonitorController::SetMode` for the firmware modes: Off turns
/// the lighting off, Static activates slot 1, sets the brightness and the
/// slot colour, the cycles activate the mode and set the brightness.
fn set_firmware_mode(
    sink: &mut dyn Sink,
    state: &mut State,
    mode: u8,
    brightness: u8,
    colors: &[Rgb],
) -> io::Result<()> {
    match mode {
        MODE_OFF => {
            sink.send(&power_packet(false))?;
            state.on = false;
        }
        MODE_STATIC_SLOT_1 => {
            let color = colors
                .first()
                .ok_or_else(|| io::Error::other("the Static mode needs a colour"))?;

            sink.send(&mode_packet(MODE_STATIC_SLOT_1))?;
            sink.send(&brightness_packet(brightness))?;
            sink.send(&slot_color_packet(MODE_STATIC_SLOT_1, *color))?;
        }
        MODE_SPECTRUM_CYCLE | MODE_RAINBOW => {
            sink.send(&mode_packet(mode))?;
            sink.send(&brightness_packet(brightness))?;
        }
        _ => {}
    }

    state.direct = false;
    Ok(())
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_27GN950_B)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(LgMonitor)]
}

struct LgMonitor;

impl Driver for LgMonitor {
    fn name(&self) -> &'static str {
        "lg_monitor"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_supported(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in &candidates {
            let path = info.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let hid = match info.open() {
                Ok(hid) => hid,
                Err(err) => {
                    ctx.log(format!("{path}: cannot open: {err}"));
                    continue;
                }
            };

            let base_id = info.stable_id();
            let same = devices
                .iter()
                .filter(|device| {
                    device.info().id == base_id
                        || device.info().id.starts_with(&format!("{base_id}#"))
                })
                .count();
            let id = if same == 0 {
                base_id
            } else {
                format!("{base_id}#{}", same + 1)
            };

            devices.push(Box::new(Monitor {
                info: DeviceInfo {
                    id,
                    name: NAME.to_string(),
                    vendor: "LG".to_string(),
                    kind: DeviceKind::Other,
                    location: info.location(),
                    driver: self.name().to_string(),
                    zones: vec![ZoneInfo::fixed("Screen", LED_COUNT)],
                },
                sink: Box::new(hid),
                state: State::default(),
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.name != NAME {
            return None;
        }

        // The hidraw number is only valid in the boot the profile was saved
        // in; the node must still be one of our monitors.
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(&Path::new("/sys/class/hidraw").join(node), path.into())?;

        if !is_supported(&info) {
            return None;
        }

        let colors = controller.effective_colors();

        if colors.is_empty() {
            return None;
        }

        Some(DeviceConfig::new(info.stable_id(), NAME, colors))
    }
}

struct Monitor {
    info: DeviceInfo,
    sink: Box<dyn Sink + Send>,
    state: State,
}

impl Device for Monitor {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let frame: &[Rgb; LED_COUNT] = colors.try_into().map_err(|_| {
            Error::protocol(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            ))
        })?;

        show(self.sink.as_mut(), &mut self.state, frame)
            .map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        monitor_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let modes = monitor_modes();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;
        let value = u8::try_from(mode.value).unwrap_or(MODE_OFF);

        if value == MODE_DIRECT {
            return self.set_colors(colors);
        }

        let brightness = u8::try_from(settings.brightness).unwrap_or(BRIGHTNESS_MAX);

        set_firmware_mode(
            self.sink.as_mut(),
            &mut self.state,
            value,
            brightness,
            &settings.colors,
        )
        .map_err(|err| {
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
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, find_mode, ColorMode};
    use std::path::PathBuf;

    #[derive(Default)]
    struct Recorder {
        packets: Vec<[u8; PACKET_SIZE]>,
    }

    impl Sink for Recorder {
        fn send(&mut self, packet: &[u8; PACKET_SIZE]) -> io::Result<()> {
            self.packets.push(*packet);
            Ok(())
        }
    }

    fn hid_info(product_id: u16, interface: Option<u8>, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: 0x043E,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input1".to_string(),
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn detector_matches_only_the_led_interface() {
        assert!(is_supported(&hid_info(0x9A8A, Some(1), 0xFF01, 0x01)));
        assert!(!is_supported(&hid_info(0x9A8A, Some(0), 0xFF01, 0x01)));
        assert!(!is_supported(&hid_info(0x9A8A, Some(1), 0xFF00, 0x01)));
        assert!(!is_supported(&hid_info(0x9A8A, Some(1), 0xFF01, 0x02)));
        // The commented-out 38GL950G registration is not ported
        assert!(!is_supported(&hid_info(0x9A57, Some(1), 0xFF01, 0x01)));
        assert!(!is_supported(&hid_info(0x9A8A, None, 0xFF01, 0x01)));
    }

    #[test]
    fn short_packets_match_openrgb() {
        // S C CF 02 02 01 00, crc at index 8
        let on = power_packet(true);
        assert_eq!(
            &on[..12],
            &[0x00, 0x53, 0x43, 0xCF, 0x02, 0x02, 0x01, 0x00, 0xDE, 0x45, 0x44, 0x00]
        );
        assert_eq!(on[8], 0x53 ^ 0x43 ^ 0xCF ^ 0x02 ^ 0x02 ^ 0x01);
        assert!(on[12..].iter().all(|byte| *byte == 0));

        let off = power_packet(false);
        assert_eq!(off[6], 0x02);

        let mode = mode_packet(MODE_DIRECT);
        assert_eq!(&mode[1..8], &[0x53, 0x43, 0xCA, 0x02, 0x02, 0x03, 0x08]);
        assert_eq!(mode[8], 0x53 ^ 0x43 ^ 0xCA ^ 0x02 ^ 0x02 ^ 0x03 ^ 0x08);
        assert_eq!(&mode[9..11], &[0x45, 0x44]);

        let brightness = brightness_packet(12);
        assert_eq!(
            &brightness[1..8],
            &[0x53, 0x43, 0xCF, 0x02, 0x02, 0x01, 0x0C]
        );
    }

    #[test]
    fn slot_colour_packet_has_its_own_length() {
        let packet = slot_color_packet(1, Rgb::new(0x11, 0x22, 0x33));

        assert_eq!(
            &packet[1..10],
            &[0x53, 0x43, 0xCD, 0x02, 0x04, 0x01, 0x11, 0x22, 0x33]
        );
        // The checksum covers indices 1..10 and sits at index 10
        assert_eq!(
            packet[10],
            0x53 ^ 0x43 ^ 0xCD ^ 0x02 ^ 0x04 ^ 0x01 ^ 0x11 ^ 0x22 ^ 0x33
        );
        assert_eq!(&packet[11..13], &[0x45, 0x44]);
    }

    #[test]
    fn direct_frame_is_three_chunks_with_crc_and_trailer() {
        let mut colors = [Rgb::BLACK; LED_COUNT];
        colors[0] = Rgb::new(1, 2, 3);
        colors[47] = Rgb::new(7, 8, 9);

        let packets = direct_packets(&colors);

        assert!(packets.iter().all(|packet| packet[0] == 0));
        assert_eq!(
            &packets[0][1..10],
            &[0x53, 0x43, 0xC1, 0x02, 0x91, 0x00, 1, 2, 3]
        );

        // Colours end at offset 150: byte 22 of chunk 2 (150 - 128)
        assert_eq!(&packets[2][1 + 19..1 + 22], &[7, 8, 9]);

        let mut data = Vec::new();
        for packet in &packets {
            data.extend_from_slice(&packet[1..]);
        }

        let crc = data[..150].iter().fold(0, |acc, byte| acc ^ byte);
        assert_eq!(data[150], crc);
        assert_eq!(&data[151..153], &[0x45, 0x44]);
        assert!(data[153..].iter().all(|byte| *byte == 0));
    }

    fn run_mode(name: &str, change: impl FnOnce(&mut ModeSettings)) -> (Recorder, State) {
        let modes = monitor_modes();
        let index = find_mode(&modes, name).unwrap();
        let mut settings = modes[index].defaults.clone();
        change(&mut settings);

        let mut sink = Recorder::default();
        let mut state = State {
            on: true,
            direct: true,
        };
        set_firmware_mode(
            &mut sink,
            &mut state,
            modes[index].value as u8,
            settings.brightness as u8,
            &settings.colors,
        )
        .unwrap();
        (sink, state)
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = monitor_modes();
        assert!(check_modes(&modes).is_empty());

        let names: Vec<(&str, u32)> = modes
            .iter()
            .map(|mode| (mode.name.as_str(), mode.value))
            .collect();
        assert_eq!(
            names,
            vec![
                ("Direct", 0x08),
                ("Static", 0x01),
                ("Spectrum Cycle", 0x05),
                ("Rainbow Wave", 0x06),
                ("Off", 0x00),
            ]
        );

        assert!(!modes[0].saves_automatically());
        assert!(modes[1..].iter().all(ModeInfo::saves_automatically));

        let stat = &modes[1];
        assert_eq!(stat.defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!((stat.colors_min, stat.colors_max), (1, 1));
        assert_eq!(stat.defaults.colors, vec![Rgb::BLACK]);
        assert_eq!(
            (
                stat.brightness_min,
                stat.brightness_max,
                stat.defaults.brightness
            ),
            (1, 12, 12)
        );
        assert_eq!(modes[2].defaults.color_mode, ColorMode::None);
        assert!(!modes[4].has_brightness());
    }

    #[test]
    fn static_mode_sends_slot_mode_brightness_and_colour() {
        let (sink, state) = run_mode("Static", |settings| {
            settings.brightness = 7;
            settings.colors = vec![Rgb::new(0x11, 0x22, 0x33)];
        });

        assert_eq!(
            sink.packets,
            vec![
                mode_packet(1),
                brightness_packet(7),
                slot_color_packet(1, Rgb::new(0x11, 0x22, 0x33)),
            ]
        );
        assert_eq!(&sink.packets[0][3..8], &[0xCA, 0x02, 0x02, 0x03, 0x01]);
        assert_eq!(&sink.packets[1][3..8], &[0xCF, 0x02, 0x02, 0x01, 0x07]);
        assert!(!state.direct && state.on);
    }

    #[test]
    fn cycles_send_the_mode_and_the_brightness() {
        let (sink, _) = run_mode("Spectrum Cycle", |settings| settings.brightness = 3);
        assert_eq!(sink.packets, vec![mode_packet(5), brightness_packet(3)]);

        let (sink, _) = run_mode("Rainbow Wave", |_| {});
        assert_eq!(sink.packets, vec![mode_packet(6), brightness_packet(12)]);
    }

    #[test]
    fn off_powers_down_and_forgets_the_power_state() {
        let (sink, state) = run_mode("Off", |_| {});
        assert_eq!(sink.packets, vec![power_packet(false)]);
        assert_eq!(sink.packets[0][6], 0x02);
        assert!(!state.on && !state.direct);
    }

    #[test]
    fn uniform_frames_use_the_static_mode() {
        let mut sink = Recorder::default();
        let mut state = State::default();

        show(&mut sink, &mut state, &[Rgb::new(9, 8, 7); LED_COUNT]).unwrap();

        let commands: Vec<u8> = sink.packets.iter().map(|packet| packet[3]).collect();
        // power on, mode, brightness, slot colour
        assert_eq!(commands, vec![0xCF, 0xCA, 0xCF, 0xCD]);
        assert_eq!(sink.packets[1][7], MODE_STATIC_SLOT_1);
        assert_eq!(&sink.packets[3][6..10], &[1, 9, 8, 7]);
        assert!(!state.direct);
        assert!(state.on);
    }

    #[test]
    fn mixed_frames_stream_directly_and_switch_mode_once() {
        let mut sink = Recorder::default();
        let mut state = State::default();
        let mut colors = [Rgb::BLACK; LED_COUNT];
        colors[3] = Rgb::WHITE;

        show(&mut sink, &mut state, &colors).unwrap();
        // power on, direct mode, three chunks
        assert_eq!(sink.packets.len(), 5);
        assert_eq!(sink.packets[1][7], MODE_DIRECT);

        sink.packets.clear();
        show(&mut sink, &mut state, &colors).unwrap();
        assert_eq!(sink.packets.len(), 3);

        // Back to a uniform colour and to a mixed frame again
        sink.packets.clear();
        show(&mut sink, &mut state, &[Rgb::WHITE; LED_COUNT]).unwrap();
        show(&mut sink, &mut state, &colors).unwrap();
        assert_eq!(sink.packets.len(), 3 + 1 + 3);
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        // `Monitor` owns a hidraw node, so this drives `set_firmware_mode`
        // (set_mode) and `show` (set_colors) on one `State`, as the device
        // does. The state starts as after a direct frame.
        let mut mixed = [Rgb::BLACK; LED_COUNT];
        mixed[3] = Rgb::WHITE;
        let uniform = [Rgb::new(9, 8, 7); LED_COUNT];

        let mut fresh_mixed = Recorder::default();
        show(&mut fresh_mixed, &mut State::default(), &mixed).unwrap();
        let mut fresh_uniform = Recorder::default();
        show(&mut fresh_uniform, &mut State::default(), &uniform).unwrap();

        for name in ["Static", "Spectrum Cycle", "Rainbow Wave", "Off"] {
            let (mut sink, mut state) = run_mode(name, |_| {});
            sink.packets.clear();
            show(&mut sink, &mut state, &mixed).unwrap();

            // Always the direct mode switch and the frame; the power-on
            // command first when the mode (Off) powered the lighting down.
            let skip = if name == "Off" { 0 } else { 1 };
            assert_eq!(sink.packets[..], fresh_mixed.packets[skip..], "{name}");

            let (mut sink, mut state) = run_mode(name, |_| {});
            sink.packets.clear();
            show(&mut sink, &mut state, &uniform).unwrap();
            assert_eq!(sink.packets[..], fresh_uniform.packets[skip..], "{name}");
        }
    }
}
