// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Keychron K3 V2 optical RGB keyboard (USB id 05ac:024f, as OpenRGB
//! registers it) over hidraw.
//!
//! Ported from OpenRGB release 1.1,
//! `Controllers/KeychronKeyboardController` (Morgan Guimard, GPL-2.0-or-later,
//! https://gitlab.com/CalcProgrammer1/OpenRGB): the detector, the 64-byte
//! feature-report protocol, the K3 V2 LED layout and the LED slot table.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_IPU` for 05ac:024f, interface 0, usage page
//! 0x0001, usage 0x06 ("Keychron Gaming Keyboard 1"). The node is only
//! opened; nothing is sent during detection.
//!
//! # Write sequence of `set_colors` (OpenRGB "Custom" mode)
//!
//! Every packet is a 64-byte payload sent as a 65-byte feature report with
//! report id 0, followed by a 10 ms pause. Where OpenRGB reads the answer
//! (feature report 0, 65 bytes, result ignored) a 10 ms pause follows too.
//! The sequence is OpenRGB's `SetMode` with the Custom mode active:
//!
//! 1. `04 18` (customization on) + read,
//! 2. `04 13 00 00 00 00 00 00 12` (18 pages follow) + read,
//! 3. five packets, each holding four 16-byte effect pages for the 20
//!    built-in effects (`<value> 00 00 00 00 00 00 00 00 <brightness> 00 00
//!    00 00 AA 55`; brightness 0x0F for the effects that have one, 0 for
//!    "Off"; speed, direction and colours are zero as in OpenRGB's freshly
//!    created modes),
//! 4. three all-zero packets,
//! 5. nine packets with the 576-byte colour table: 144 slots of `80 RR GG
//!    BB`; the LED at index `c` is written to slot `SLOT[c]`, unused slots
//!    keep `80 00 00 00`,
//! 6. the selected-mode page, which for Custom is the "Off" page (`80`) with
//!    the Custom brightness 0x0F,
//! 7. `04 02` (end of communication) + read,
//! 8. `04 F0` (apply the effect pages).
//!
//! # Lighting modes
//!
//! The 21 modes of OpenRGB: "Custom" (per-LED colours, what `set_colors`
//! shows), the 19 built-in effects and "Off". Every mode is
//! `MODE_FLAG_AUTOMATIC_SAVE`, as in OpenRGB: the keyboard stores the
//! effect area it is sent in its own flash, and OpenRGB (and so this
//! driver) has no other way to change a mode. `set_mode` runs the same
//! sequence as `set_colors`, with these differences, all from OpenRGB's
//! `SetMode`:
//!
//! - customization is turned on (`04 18`) for "Custom" and off (`04 19`) for
//!   every effect and "Off";
//! - the page of the selected mode carries its settings: colour (bytes 1 to
//!   3), the random switch (byte 8), brightness (9), speed (10) and
//!   direction (11); the page of every other effect is the neutral page of
//!   a freshly created OpenRGB mode, as for `set_colors` (bootrgb keeps no
//!   per-mode settings);
//! - the selected-mode page is that effect's page (for "Custom": the "Off"
//!   page with the Custom brightness).
//!
//! The 16 colour packets carry the per-LED colours passed in for every mode,
//! as in OpenRGB, so effects do not erase the "Custom" colours.
//!
//! Deviations: OpenRGB starts "Random colors" and "Spectrum cycle" (which
//! only offer random colours) with colour mode "none"; here it is "random"
//! (the only colour choice), which sets the random switch (byte 8). The
//! initial direction of "Vertical gradient" is up, the first direction the
//! mode offers (OpenRGB leaves its direction at 0).
//!
//! The keyboard has no direct-colour command: custom colours are only
//! available by rewriting its effect area, and OpenRGB marks every mode of
//! this device "automatic save". The firmware may therefore keep the
//! written colours across power cycles. No separate save or flash command
//! exists and none is sent.
//!
//! # Layout
//!
//! OpenRGB builds the K3 V2 matrix column by column; the LED order (the
//! colour order here) is that order, 84 LEDs in one zone. LED names are
//! OpenRGB's, see [`led_names`].

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "keychron_keyboard";
const VENDOR: &str = "Keychron";
const NAME: &str = "Keychron Gaming Keyboard 1";

const VENDOR_ID: u16 = 0x05AC;
const PRODUCT_ID: u16 = 0x024F;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0x0001;
const USAGE: u16 = 0x06;

const PACKET_LEN: usize = 64;
const PACKET_HEADER: u8 = 0x04;
const COLOR_BUF_SIZE: usize = 576;
const EFFECT_PAGE_LEN: usize = 16;
const EFFECT_PAGE_CHECK_L: u8 = 0xAA;
const EFFECT_PAGE_CHECK_H: u8 = 0x55;
const LED_SPECIAL_EFFECT_PACKETS: u8 = 0x12;

const CMD_COMMUNICATION_END: u8 = 0x02;
const CMD_WRITE_LED_SPECIAL_EFFECT_AREA: u8 = 0x13;
const CMD_TURN_ON_CUSTOMIZATION: u8 = 0x18;
const CMD_TURN_OFF_CUSTOMIZATION: u8 = 0x19;
const CMD_LED_EFFECT_START: u8 = 0xF0;

/// Brightness and speed range (`KEYCHRON_MAX_BRIGHTNESS`,
/// `KEYCHRON_MAX_SPEED`).
const BRIGHTNESS_MAX: u8 = 0x0F;
const SPEED_MAX: u32 = 0x0F;
/// Value of the "Custom" mode.
const MODE_CUSTOM: u32 = 0x00;
/// Mode value of "Off"; Custom (0x00) shares its effect page.
const MODE_OFF: u8 = 0x80;

/// The pause OpenRGB leaves after every send and read.
const PACKET_DELAY: Duration = Duration::from_millis(10);

/// What an effect offers besides its colour options.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Extra {
    /// Nothing more than random colours.
    Plain,
    /// Up and down.
    Vertical,
    /// Left and right.
    Horizontal,
}

/// One built-in effect.
struct Effect {
    name: &'static str,
    value: u8,
    /// `MODE_FLAG_HAS_MODE_SPECIFIC_COLOR`.
    colored: bool,
    /// `MODE_FLAG_HAS_SPEED`.
    speed: bool,
    /// `MODE_FLAG_HAS_BRIGHTNESS`.
    brightness: bool,
    /// `MODE_FLAG_HAS_RANDOM_COLOR`.
    random: bool,
    extra: Extra,
}

const fn effect(name: &'static str, value: u8, colored: bool, speed: bool, extra: Extra) -> Effect {
    Effect {
        name,
        value,
        colored,
        speed,
        brightness: true,
        random: true,
        extra,
    }
}

/// The 20 built-in effects, in OpenRGB's mode order after "Custom".
const EFFECTS: [Effect; 20] = [
    effect("Static", 0x01, true, false, Extra::Plain),
    effect("Keystroke light up", 0x02, true, true, Extra::Plain),
    effect("Keystroke dim", 0x03, true, true, Extra::Plain),
    effect("Sparkle", 0x04, true, true, Extra::Plain),
    effect("Rain", 0x05, true, true, Extra::Plain),
    effect("Random colors", 0x06, false, true, Extra::Plain),
    effect("Breathing", 0x07, true, true, Extra::Plain),
    effect("Spectrum cycle", 0x08, false, true, Extra::Plain),
    effect("Ring gradient", 0x09, true, true, Extra::Plain),
    effect("Vertical gradient", 0x0A, true, true, Extra::Vertical),
    effect(
        "Horizontal gradient / Rainbow wave",
        0x0B,
        true,
        true,
        Extra::Horizontal,
    ),
    effect("Around edges", 0x0C, true, true, Extra::Plain),
    effect("Keystroke horizontal lines", 0x0D, true, true, Extra::Plain),
    effect("Keystroke tilted lines", 0x0E, true, true, Extra::Plain),
    effect("Keystroke ripples", 0x0F, true, true, Extra::Plain),
    effect("Sequence", 0x10, true, true, Extra::Horizontal),
    effect("Wave line", 0x11, true, true, Extra::Plain),
    effect("Tilted lines", 0x12, true, true, Extra::Plain),
    effect("Back and forth", 0x13, true, true, Extra::Horizontal),
    Effect {
        name: "Off",
        value: MODE_OFF,
        colored: false,
        speed: false,
        brightness: false,
        random: false,
        extra: Extra::Plain,
    },
];

/// One LED of the K3 V2: OpenRGB's name and its slot in the colour table.
pub struct Key {
    pub name: &'static str,
    pub slot: u8,
}

impl Key {
    const fn new(name: &'static str, slot: u8) -> Key {
        Key { name, slot }
    }
}

/// The K3 V2 LEDs in OpenRGB's order (matrix column by column), with the
/// `led_sequence_positions` slot of each.
pub const KEYS: [Key; 84] = [
    Key::new("Key: Escape", 143),
    Key::new("Key: `", 18),
    Key::new("Key: Tab", 34),
    Key::new("Key: Caps Lock", 50),
    Key::new("Key: Left Shift", 66),
    Key::new("Key: Left Control", 81),
    Key::new("Key: F1", 2),
    Key::new("Key: 1", 19),
    Key::new("Key: Left Windows", 82),
    Key::new("Key: F2", 3),
    Key::new("Key: 2", 20),
    Key::new("Key: Q", 35),
    Key::new("Key: A", 51),
    Key::new("Key: Z", 67),
    Key::new("Key: Left Alt", 83),
    Key::new("Key: F3", 4),
    Key::new("Key: 3", 21),
    Key::new("Key: W", 36),
    Key::new("Key: S", 52),
    Key::new("Key: X", 68),
    Key::new("Key: F4", 5),
    Key::new("Key: 4", 22),
    Key::new("Key: E", 37),
    Key::new("Key: D", 53),
    Key::new("Key: C", 69),
    Key::new("Key: F5", 6),
    Key::new("Key: 5", 23),
    Key::new("Key: R", 38),
    Key::new("Key: F", 54),
    Key::new("Key: V", 70),
    Key::new("Key: F6", 7),
    Key::new("Key: 6", 24),
    Key::new("Key: T", 39),
    Key::new("Key: G", 55),
    Key::new("Key: B", 71),
    Key::new("Key: Space", 84),
    Key::new("Key: F7", 8),
    Key::new("Key: 7", 25),
    Key::new("Key: Y", 40),
    Key::new("Key: H", 56),
    Key::new("Key: N", 72),
    Key::new("Key: F8", 9),
    Key::new("Key: 8", 26),
    Key::new("Key: U", 41),
    Key::new("Key: J", 57),
    Key::new("Key: M", 73),
    Key::new("Key: F9", 10),
    Key::new("Key: 9", 27),
    Key::new("Key: I", 42),
    Key::new("Key: K", 58),
    Key::new("Key: ,", 74),
    Key::new("Key: F10", 11),
    Key::new("Key: 0", 28),
    Key::new("Key: O", 43),
    Key::new("Key: L", 59),
    Key::new("Key: .", 75),
    Key::new("Key: Right Alt", 85),
    Key::new("Key: F11", 12),
    Key::new("Key: -", 29),
    Key::new("Key: P", 44),
    Key::new("Key: ;", 60),
    Key::new("Key: /", 76),
    Key::new("Key: Right Fn", 86),
    Key::new("Key: F12", 13),
    Key::new("Key: Number Pad +", 30),
    Key::new("Key: [", 45),
    Key::new("Key: '", 61),
    Key::new("Key: Left Shift", 77),
    Key::new("Key: Right Control", 87),
    Key::new("Key: Print Screen", 14),
    Key::new("Key: Backspace", 31),
    Key::new("Key: ]", 46),
    Key::new("Key: Left Arrow", 88),
    Key::new("Key: Delete", 15),
    Key::new("Key: \\\\ (ANSI)", 47),
    Key::new("Key: Enter (ISO)", 63),
    Key::new("Key: Up Arrow", 78),
    Key::new("Key: Down Arrow", 89),
    Key::new("Key: Light", 16),
    Key::new("Key: Page Up", 32),
    Key::new("Key: Page Down", 48),
    Key::new("Key: Home", 64),
    Key::new("Key: End", 79),
    Key::new("Key: Right Arrow", 90),
];

/// LED names in colour order (for front ends that label keys).
pub fn led_names() -> Vec<&'static str> {
    KEYS.iter().map(|key| key.name).collect()
}

/// OpenRGB's mode list: "Custom", the 19 effects and "Off", every mode
/// with `MODE_FLAG_AUTOMATIC_SAVE`.
fn mode_list() -> Vec<ModeInfo> {
    let brightness_max = u32::from(BRIGHTNESS_MAX);
    let mut modes = vec![ModeInfo::new("Custom", MODE_CUSTOM)
        .with_brightness(0, brightness_max, brightness_max)
        .with_per_led_colors()
        .with_flags(ModeFlags::AUTOMATIC_SAVE)];

    for effect in &EFFECTS {
        let mut mode = ModeInfo::new(effect.name, u32::from(effect.value))
            .with_flags(ModeFlags::AUTOMATIC_SAVE);

        if effect.colored {
            mode = mode.with_mode_colors(1, 1, &[Rgb::BLACK]);
        }
        if effect.random {
            mode = mode.with_random_colors();
        }
        if effect.speed {
            mode = mode.with_speed(0, SPEED_MAX, 0);
        }
        if effect.brightness {
            mode = mode.with_brightness(0, brightness_max, brightness_max);
        }

        mode = match effect.extra {
            Extra::Plain => mode,
            Extra::Vertical => mode.with_directions(ModeFlags::DIRECTION_UD, Direction::Up),
            Extra::Horizontal => mode.with_directions(ModeFlags::DIRECTION_LR, Direction::Left),
        };

        modes.push(mode);
    }

    modes
}

/// The report layer: what the protocol needs from a hidraw node.
trait Port {
    /// A feature report; `data[0]` is the report id.
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()>;
    /// Reads feature report `buffer[0]`.
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<()>;
    fn pause(&mut self, duration: Duration);
}

struct HidPort(HidDevice);

impl Port for HidPort {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
        self.0.send_feature_report(data).map(|_| ())
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<()> {
        self.0.get_feature_report(buffer).map(|_| ())
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

/// OpenRGB `Send`: report id 0 plus the 64-byte payload, then 10 ms.
fn send(port: &mut dyn Port, payload: &[u8; PACKET_LEN]) -> io::Result<()> {
    let mut report = [0u8; PACKET_LEN + 1];
    report[1..].copy_from_slice(payload);

    port.send_feature(&report)?;
    port.pause(PACKET_DELAY);
    Ok(())
}

/// OpenRGB `Read`: the answer is ignored, only the pause matters.
fn read(port: &mut dyn Port) {
    let mut report = [0u8; PACKET_LEN + 1];

    let _ = port.get_feature(&mut report);
    port.pause(PACKET_DELAY);
}

/// A command packet: `04 <command>` and the zero padding.
fn command(command: u8) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0] = PACKET_HEADER;
    packet[1] = command;
    packet
}

/// One 16-byte effect page of a freshly created OpenRGB mode (zero colour,
/// speed and direction).
fn effect_page(value: u8, brightness: u8) -> [u8; EFFECT_PAGE_LEN] {
    let mut page = [0u8; EFFECT_PAGE_LEN];
    page[0] = value;
    page[9] = brightness;
    page[14] = EFFECT_PAGE_CHECK_L;
    page[15] = EFFECT_PAGE_CHECK_H;
    page
}

fn default_brightness(has_brightness: bool) -> u8 {
    if has_brightness {
        BRIGHTNESS_MAX
    } else {
        0
    }
}

/// The page of a mode the user selected: the neutral page plus its
/// colour, random switch, brightness, speed and direction.
fn active_page(mode: &ModeInfo, settings: &ModeSettings) -> [u8; EFFECT_PAGE_LEN] {
    let mut page = effect_page(mode.value as u8, 0);

    if mode.has_mode_colors() {
        if let Some(color) = settings.colors.first() {
            page[1] = color.r;
            page[2] = color.g;
            page[3] = color.b;
        }
    }

    page[8] = u8::from(settings.color_mode == ColorMode::Random);
    page[9] = if mode.has_brightness() {
        settings.brightness as u8
    } else {
        0
    };
    page[10] = if mode.has_speed() {
        settings.speed as u8
    } else {
        0
    };
    page[11] = settings.direction.openrgb_value() as u8;
    page
}

/// What `SetMode` activates.
enum Selection {
    /// "Custom": the per-LED colours, shown with this brightness.
    Custom { brightness: u8 },
    /// An effect (index into [`EFFECTS`], "Off" included) with its page.
    Effect {
        index: usize,
        page: [u8; EFFECT_PAGE_LEN],
    },
}

/// The five packets with four effect pages each; `active` replaces the
/// page of the selected effect.
fn effect_packets(active: Option<(usize, [u8; EFFECT_PAGE_LEN])>) -> Vec<[u8; PACKET_LEN]> {
    let mut packets = Vec::new();

    for (chunk, effects) in EFFECTS.chunks(4).enumerate() {
        let mut packet = [0u8; PACKET_LEN];

        for (index, effect) in effects.iter().enumerate() {
            let page = match active {
                Some((selected, page)) if selected == chunk * 4 + index => page,
                _ => effect_page(effect.value, default_brightness(effect.brightness)),
            };
            packet[index * EFFECT_PAGE_LEN..(index + 1) * EFFECT_PAGE_LEN].copy_from_slice(&page);
        }

        packets.push(packet);
    }

    packets
}

/// The 576-byte colour table: `80 00 00 00` in every slot, the LED colours
/// at their slots.
fn color_table(colors: &[Rgb]) -> [u8; COLOR_BUF_SIZE] {
    let mut table = [0u8; COLOR_BUF_SIZE];

    for slot in table.as_chunks_mut::<4>().0 {
        slot[0] = 0x80;
    }

    for (key, color) in KEYS.iter().zip(colors) {
        let offset = usize::from(key.slot) * 4;
        table[offset + 1] = color.r;
        table[offset + 2] = color.g;
        table[offset + 3] = color.b;
    }

    table
}

/// OpenRGB `SetMode` for the "Custom" mode.
fn write_colors(port: &mut dyn Port, colors: &[Rgb], brightness: u8) -> io::Result<()> {
    write_mode(port, &Selection::Custom { brightness }, colors)
}

/// OpenRGB `SetMode`: customization on or off, the effect pages, the colour
/// table, the selected-mode page, end of communication, apply.
fn write_mode(port: &mut dyn Port, selection: &Selection, colors: &[Rgb]) -> io::Result<()> {
    // Customization is on for "Custom" and off for everything else
    let customization = if matches!(selection, Selection::Custom { .. }) {
        CMD_TURN_ON_CUSTOMIZATION
    } else {
        CMD_TURN_OFF_CUSTOMIZATION
    };
    send(port, &command(customization))?;
    read(port);

    // 18 packets follow
    let mut start = command(CMD_WRITE_LED_SPECIAL_EFFECT_AREA);
    start[8] = LED_SPECIAL_EFFECT_PACKETS;
    send(port, &start)?;
    read(port);

    let active = match selection {
        Selection::Custom { .. } => None,
        Selection::Effect { index, page } => Some((*index, *page)),
    };

    for packet in effect_packets(active) {
        send(port, &packet)?;
    }

    for _ in 0..3 {
        send(port, &[0u8; PACKET_LEN])?;
    }

    let table = color_table(colors);

    for packet in table.as_chunks::<PACKET_LEN>().0 {
        send(port, packet)?;
    }

    // The selected-mode page: Custom shares the "Off" page, with the
    // Custom brightness
    let page = match selection {
        Selection::Custom { brightness } => effect_page(MODE_OFF, *brightness),
        Selection::Effect { page, .. } => *page,
    };
    let mut selected = [0u8; PACKET_LEN];
    selected[..EFFECT_PAGE_LEN].copy_from_slice(&page);
    send(port, &selected)?;

    send(port, &command(CMD_COMMUNICATION_END))?;
    read(port);

    send(port, &command(CMD_LED_EFFECT_START))
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

struct KeychronKeyboard;

impl Driver for KeychronKeyboard {
    fn name(&self) -> &'static str {
        DRIVER_NAME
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

            let device = match info.open() {
                Ok(device) => device,
                Err(err) => {
                    ctx.log(format!("{path}: cannot open: {err}"));
                    continue;
                }
            };

            let base_id = info.stable_id();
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

            devices.push(Box::new(Keyboard {
                info: DeviceInfo {
                    id,
                    name: NAME.to_string(),
                    vendor: VENDOR.to_string(),
                    kind: DeviceKind::Keyboard,
                    location: info.location(),
                    driver: DRIVER_NAME.to_string(),
                    zones: vec![ZoneInfo::fixed("Keyboard", KEYS.len())],
                },
                port: HidPort(device),
            }));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.name != NAME {
            return None;
        }

        // The hidraw number is only valid in the boot the profile was saved
        // in; the node must still be our keyboard.
        let path = controller.hid_path()?;
        let node = std::path::Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &std::path::Path::new("/sys/class/hidraw").join(node),
            std::path::PathBuf::from(path),
        )?;
        let colors = controller.effective_colors();

        if !is_supported(&info) || colors.len() != KEYS.len() {
            return None;
        }

        Some(DeviceConfig::new(info.stable_id(), NAME, colors))
    }
}

struct Keyboard<P = HidPort> {
    info: DeviceInfo,
    port: P,
}

impl<P: Port + Send> Device for Keyboard<P> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        self.check_colors(colors)?;

        write_colors(&mut self.port, colors, BRIGHTNESS_MAX)
            .map_err(|err| Error::io(format!("writing the colours to {}", self.info.name), err))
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
        let modes = mode_list();
        let mode = modes
            .get(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        self.check_colors(colors)?;

        let selection = if mode.value == MODE_CUSTOM {
            Selection::Custom {
                brightness: settings.brightness as u8,
            }
        } else {
            Selection::Effect {
                // "Custom" comes first, the effects follow in table order
                index: index - 1,
                page: active_page(mode, settings),
            }
        };

        write_mode(&mut self.port, &selection, colors)
            .map_err(|err| Error::io(format!("setting a mode on {}", self.info.name), err))
    }
}

impl<P> Keyboard<P> {
    fn check_colors(&self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() == KEYS.len() {
            return Ok(());
        }

        Err(Error::protocol(format!(
            "{} takes {} colours, got {}",
            self.info.name,
            KEYS.len(),
            colors.len()
        )))
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(KeychronKeyboard)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, find_mode, ModeChoice};
    use std::collections::HashSet;
    use std::path::PathBuf;

    #[derive(Default)]
    struct Fake {
        /// `(report id, payload)` of every feature report sent, 0 for
        /// reads.
        sent: Vec<Vec<u8>>,
        reads: usize,
        pauses: usize,
        events: Vec<&'static str>,
    }

    impl Port for Fake {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
            self.sent.push(data.to_vec());
            self.events.push("send");
            Ok(())
        }

        fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<()> {
            assert_eq!(buffer.len(), 65);
            assert_eq!(buffer[0], 0);
            self.reads += 1;
            self.events.push("read");
            Err(io::Error::other("ignored"))
        }

        fn pause(&mut self, duration: Duration) {
            assert_eq!(duration, PACKET_DELAY);
            self.pauses += 1;
        }
    }

    fn hid_info(
        vendor: u16,
        product: u16,
        interface: Option<u8>,
        usage: HidUsage,
    ) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw3"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: vendor,
            product_id: product,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input0".to_string(),
            usages: vec![usage],
        }
    }

    #[test]
    fn layout_matches_the_openrgb_k3_v2_tables() {
        assert_eq!(KEYS.len(), 84);
        assert_eq!(KEYS[0].name, "Key: Escape");
        assert_eq!(KEYS[0].slot, 143);
        assert_eq!(KEYS[83].name, "Key: Right Arrow");
        assert_eq!(KEYS[83].slot, 90);
        assert_eq!(KEYS[78].name, "Key: Light");
        assert_eq!(led_names().len(), 84);

        let slots: HashSet<u8> = KEYS.iter().map(|key| key.slot).collect();
        assert_eq!(slots.len(), 84, "slots must be unique");
        assert!(KEYS
            .iter()
            .all(|key| usize::from(key.slot) * 4 + 3 < COLOR_BUF_SIZE));
    }

    #[test]
    fn effect_pages() {
        let packets = effect_packets(None);

        assert_eq!(packets.len(), 5);
        // First page: Static
        assert_eq!(
            packets[0][..16],
            [0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0x0F, 0, 0, 0, 0, 0xAA, 0x55]
        );
        // Last page of the last packet: Off without brightness
        assert_eq!(
            packets[4][48..],
            [0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0x00, 0, 0, 0, 0, 0xAA, 0x55]
        );
        assert_eq!(packets[4][16], 0x12);
    }

    #[test]
    fn colour_table() {
        let mut colors = vec![Rgb::BLACK; 84];
        colors[0] = Rgb::new(1, 2, 3);
        colors[1] = Rgb::new(4, 5, 6);
        let table = color_table(&colors);

        // Escape goes to slot 143, Backtick to slot 18
        assert_eq!(table[143 * 4..143 * 4 + 4], [0x80, 1, 2, 3]);
        assert_eq!(table[18 * 4..18 * 4 + 4], [0x80, 4, 5, 6]);
        // An unused slot keeps the marker
        assert_eq!(table[100 * 4..100 * 4 + 4], [0x80, 0, 0, 0]);
    }

    #[test]
    fn write_sequence() {
        let mut port = Fake::default();
        let colors = vec![Rgb::new(9, 8, 7); 84];

        write_colors(&mut port, &colors, BRIGHTNESS_MAX).unwrap();

        // 2 + 5 + 3 + 9 + 1 + 1 + 1 = 22 sends
        assert_eq!(port.sent.len(), 22);
        assert!(port.sent.iter().all(|report| report.len() == 65));
        assert!(port.sent.iter().all(|report| report[0] == 0));

        // Customization on, then the page announcement
        assert_eq!(port.sent[0][1..3], [0x04, 0x18]);
        assert_eq!(port.sent[1][1..3], [0x04, 0x13]);
        assert_eq!(port.sent[1][9], 0x12);
        // Three empty packets
        for index in 7..10 {
            assert!(port.sent[index][1..].iter().all(|&byte| byte == 0));
        }
        // The selected-mode page is Off with brightness 0x0F
        assert_eq!(
            port.sent[19][1..17],
            [0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0x0F, 0, 0, 0, 0, 0xAA, 0x55]
        );
        // End of communication, then apply
        assert_eq!(port.sent[20][1..3], [0x04, 0x02]);
        assert_eq!(port.sent[21][1..3], [0x04, 0xF0]);

        // Reads after steps 1, 2 and 7 only; a pause after every send/read
        assert_eq!(port.reads, 3);
        assert_eq!(port.pauses, 22 + 3);
        assert_eq!(&port.events[..4], ["send", "read", "send", "read"]);

        // The nine colour packets reassemble the table
        let table: Vec<u8> = port.sent[10..19]
            .iter()
            .flat_map(|report| report[1..].to_vec())
            .collect();
        assert_eq!(table, color_table(&colors).to_vec());
    }

    fn keyboard() -> Keyboard<Fake> {
        Keyboard {
            info: DeviceInfo {
                id: "test".to_string(),
                name: NAME.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Keyboard,
                location: String::new(),
                driver: DRIVER_NAME.to_string(),
                zones: vec![ZoneInfo::fixed("Keyboard", KEYS.len())],
            },
            port: Fake::default(),
        }
    }

    #[test]
    fn set_colors_after_mode_matches_a_fresh_device() {
        let colors = vec![Rgb::new(9, 8, 7); KEYS.len()];
        let mut fresh = keyboard();

        fresh.set_colors(&colors).unwrap();

        // Every effect and Off turn customization off; the colours turn it
        // on again and replace the selected page
        for index in 1..mode_list().len() {
            let mut kb = keyboard();
            let mode = kb.modes()[index].clone();
            let settings = mode.settings(&ModeChoice::new(&mode.name));

            kb.set_colors(&colors).unwrap();
            kb.set_mode(index, &settings, &colors).unwrap();

            let before = kb.port.sent.len();
            kb.set_colors(&colors).unwrap();

            assert_eq!(kb.port.sent[before..], fresh.port.sent[..], "{}", mode.name);
            assert_eq!(kb.port.sent[before][1..3], [0x04, 0x18], "{}", mode.name);
        }
    }

    /// Runs mode `choice` and returns the sent payloads (without the report
    /// id).
    fn run(choice: ModeChoice) -> Vec<Vec<u8>> {
        let mut kb = keyboard();
        let modes = kb.modes();
        let index = find_mode(&modes, &choice.name).unwrap();
        let settings = modes[index].settings(&choice);
        let colors = vec![Rgb::new(9, 8, 7); KEYS.len()];

        kb.set_mode(index, &settings, &colors).unwrap();
        kb.port
            .sent
            .iter()
            .map(|report| report[1..].to_vec())
            .collect()
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert_eq!(modes.len(), 21);
        assert!(modes.iter().all(|mode| mode.saves_automatically()));
        assert_eq!(modes[0].name, "Custom");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(modes[0].brightness_max, 0x0F);
        assert_eq!(modes[20].name, "Off");
        assert_eq!(modes[20].value, 0x80);
        assert_eq!(modes[20].flags, ModeFlags::AUTOMATIC_SAVE);

        // Static: no speed; Random colors and Spectrum cycle: no mode colour
        assert!(!modes[1].has_speed());
        assert!(modes[1].has_mode_colors());
        assert_eq!(modes[1].defaults.color_mode, ColorMode::ModeSpecific);
        assert_eq!(modes[6].name, "Random colors");
        assert!(!modes[6].has_mode_colors());
        assert_eq!(modes[6].color_modes(), [ColorMode::Random]);
        assert_eq!(modes[8].name, "Spectrum cycle");
        assert!(!modes[8].has_mode_colors());

        // Directions
        assert_eq!(modes[10].name, "Vertical gradient");
        assert_eq!(modes[10].directions(), [Direction::Up, Direction::Down]);
        assert_eq!(modes[11].name, "Horizontal gradient / Rainbow wave");
        assert_eq!(modes[11].directions(), [Direction::Left, Direction::Right]);
        assert_eq!(modes[16].name, "Sequence");
        assert_eq!(modes[19].name, "Back and forth");
        assert_eq!(modes[19].directions(), [Direction::Left, Direction::Right]);
        assert_eq!(
            modes
                .iter()
                .filter(|mode| !mode.directions().is_empty())
                .count(),
            4
        );

        for mode in &modes[2..20] {
            assert_eq!((mode.speed_min, mode.speed_max), (0, 0x0F), "{}", mode.name);
        }
    }

    #[test]
    fn custom_mode_is_the_colour_path() {
        let sent = run(ModeChoice::new("Custom"));
        let mut port = Fake::default();

        write_colors(
            &mut port,
            &vec![Rgb::new(9, 8, 7); KEYS.len()],
            BRIGHTNESS_MAX,
        )
        .unwrap();

        let expected: Vec<Vec<u8>> = port
            .sent
            .iter()
            .map(|report| report[1..].to_vec())
            .collect();
        assert_eq!(sent, expected);

        // A dimmer Custom shows in the selected-mode page only
        let sent = run(ModeChoice {
            brightness: Some(3),
            ..ModeChoice::new("Custom")
        });
        assert_eq!(sent.len(), 22);
        assert_eq!(sent[0][..2], [0x04, 0x18]);
        assert_eq!(
            sent[19][..16],
            [0x80, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0, 0, 0, 0, 0xAA, 0x55]
        );
    }

    #[test]
    fn effect_with_speed_colour_and_brightness() {
        // Breathing is the 7th effect: page 2 of packet 1 (index 6)
        let sent = run(ModeChoice {
            speed: Some(5),
            brightness: Some(0x0A),
            colors: Some(vec![Rgb::new(1, 2, 3)]),
            ..ModeChoice::new("Breathing")
        });

        assert_eq!(sent.len(), 22);
        // Customization off
        assert_eq!(sent[0][..2], [0x04, 0x19]);
        assert_eq!(sent[1][..2], [0x04, 0x13]);
        let breathing = [0x07, 1, 2, 3, 0, 0, 0, 0, 0, 0x0A, 5, 0, 0, 0, 0xAA, 0x55];
        // Effects 4..8 are in packet 1 (sent[3]); Breathing is its third page
        assert_eq!(sent[3][32..48], breathing);
        // The other pages stay neutral
        assert_eq!(
            sent[3][..16],
            [0x05, 0, 0, 0, 0, 0, 0, 0, 0, 0x0F, 0, 0, 0, 0, 0xAA, 0x55]
        );
        // The selected-mode page is the same page
        assert_eq!(sent[19][..16], breathing);
        // The colour table still carries the LED colours
        let colors = vec![Rgb::new(9, 8, 7); KEYS.len()];
        let table: Vec<u8> = sent[10..19].iter().flatten().copied().collect();
        assert_eq!(table, color_table(&colors).to_vec());
        assert_eq!(sent[20][..2], [0x04, 0x02]);
        assert_eq!(sent[21][..2], [0x04, 0xF0]);
    }

    #[test]
    fn effect_with_random_colours_and_direction() {
        // Vertical gradient, down, random colours (effect 9: packet 2, page 1)
        let sent = run(ModeChoice {
            direction: Some(Direction::Down),
            color_mode: Some(ColorMode::Random),
            ..ModeChoice::new("Vertical gradient")
        });
        let page = [0x0A, 0, 0, 0, 0, 0, 0, 0, 1, 0x0F, 0, 3, 0, 0, 0xAA, 0x55];

        assert_eq!(sent[2 + 2][16..32], page);
        assert_eq!(sent[19][..16], page);

        // Spectrum cycle (only random colours): speed, no colour bytes
        let sent = run(ModeChoice {
            speed: Some(9),
            ..ModeChoice::new("Spectrum cycle")
        });
        let page = [0x08, 0, 0, 0, 0, 0, 0, 0, 1, 0x0F, 9, 0, 0, 0, 0xAA, 0x55];

        assert_eq!(sent[19][..16], page);
        assert_eq!(sent[2 + 1][48..], page);

        // Back and forth, right (the 19th effect: packet 5, page 3)
        let sent = run(ModeChoice {
            direction: Some(Direction::Right),
            colors: Some(vec![Rgb::new(255, 0, 0)]),
            ..ModeChoice::new("Back and forth")
        });
        let page = [0x13, 255, 0, 0, 0, 0, 0, 0, 0, 0x0F, 0, 1, 0, 0, 0xAA, 0x55];

        assert_eq!(sent[2 + 4][32..48], page);
        assert_eq!(sent[19][..16], page);
    }

    #[test]
    fn off_turns_customization_off() {
        let sent = run(ModeChoice::new("Off"));

        assert_eq!(sent[0][..2], [0x04, 0x19]);
        let page = [0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xAA, 0x55];
        assert_eq!(sent[19][..16], page);
        assert_eq!(sent[2 + 4][48..], page);
        assert_eq!(sent.len(), 22);
    }

    #[test]
    fn detector_matches_openrgb() {
        let usage = HidUsage {
            page: 0x0001,
            usage: 0x06,
        };

        assert!(is_supported(&hid_info(0x05AC, 0x024F, Some(0), usage)));
        assert!(!is_supported(&hid_info(0x05AC, 0x024F, Some(1), usage)));
        assert!(!is_supported(&hid_info(0x05AC, 0x024F, None, usage)));
        assert!(!is_supported(&hid_info(0x05AC, 0x0250, Some(0), usage)));
        assert!(!is_supported(&hid_info(
            0x05AC,
            0x024F,
            Some(0),
            HidUsage {
                page: 0x0001,
                usage: 0x02
            }
        )));
    }

    #[test]
    fn driver_registration() {
        let list = drivers();

        assert_eq!(list.len(), 1);
        assert_eq!(list[0].name(), "keychron_keyboard");
    }
}
