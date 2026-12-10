// SPDX-License-Identifier: GPL-2.0-or-later
//
//! VSG Mintaka keyboard (USB id 05AC:0256, ISO Spanish layout, 62 keys).
//!
//! Ported from OpenRGB 1.1 `Controllers/MintakaKeyboardController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB), which is
//! based on its Keychron keyboard controller.
//!
//! Matching, as `REGISTER_HID_DETECTOR_IPU("VSG Mintaka", ..., 0x05AC,
//! 0x0256, 0, 0x0001, 0x06)`: interface 0, usage page 0x0001, usage 0x06.
//! Detection only opens the node; nothing is sent.
//!
//! The keyboard has no direct mode. OpenRGB's "Custom" mode (per-LED
//! colours) is a full upload of the keyboard's lighting tables as feature
//! reports with report id 0 and 64 data bytes, with a 10 ms pause after
//! every report. Every mode (Custom and the 20 built-in effects) is sent
//! with the same upload; only the customization command, the active page
//! and the page contents differ:
//!
//! 1. `04 18` (customization on, for Custom) or `04 19` (off, for every
//!    effect), answered by a feature read
//! 2. `04 13 .. [8] = 0x12` (start of the 18 effect packets), feature read
//! 3. five packets of four 16-byte effect pages (the 20 built-in effects,
//!    each with its mode value, mode colour (bytes 1-3), random switch
//!    (8), brightness (9), speed (10), direction (11) and the 0xAA 0x55
//!    check code)
//! 4. three empty packets
//! 5. nine packets with the 144 LED entries `80 RR GG BB`; the entry of
//!    LED `n` is at slot `POSITIONS[n]`
//! 6. the page of the active effect (for Custom: the "Off" page, with the
//!    Custom brightness)
//! 7. `04 02` (end of communication), feature read
//! 8. `04 F0` (start the effect), which applies everything
//!
//! This is the only way the keyboard takes per-key colours, and the
//! keyboard keeps what it receives (OpenRGB marks every mode of this
//! device "automatic save"). There is no separate save command and none is
//! sent, but unlike the volatile modes of other drivers, the colours set
//! here are what the keyboard shows after the next power cycle until
//! something else is uploaded. Every upload carries the pages of all 20
//! effects: OpenRGB keeps their settings in its mode list, so the device
//! keeps them for as long as it lives (initially OpenRGB's defaults: black
//! mode colour, brightness 15, speed 0, direction 0, no random colours)
//! and each `set_mode` updates the page of its effect. There are no zone
//! modes.
//!
//! The 62 LEDs are the ISO QWERTY sixty-percent layout of OpenRGB's
//! `KeyboardLayoutManager` with the Spanish regional overlay, in the order
//! the layout manager lists them (row by row). Keyboard matrix maps are not
//! needed here; the keys are one zone with named LEDs.

use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "vsg_mintaka";
const DEVICE_NAME: &str = "VSG Mintaka";
const VENDOR: &str = "VSG";

const VENDOR_ID: u16 = 0x05AC;
const PRODUCT_ID: u16 = 0x0256;
const INTERFACE: u8 = 0;
const USAGE_PAGE: u16 = 0x0001;
const USAGE: u16 = 0x06;

const REPORT_ID: u8 = 0x00;
const PACKET_LEN: usize = 64;
const PAGE_LEN: usize = 16;
const COLOR_BUF_LEN: usize = 576;
const PACKET_HEADER: u8 = 0x04;
const CHECK_CODE_L: u8 = 0xAA;
const CHECK_CODE_H: u8 = 0x55;
const EFFECT_PACKETS: u8 = 0x12;
const PAUSE: Duration = Duration::from_millis(10);

const CMD_END_COMMUNICATION: u8 = 0x02;
const CMD_WRITE_LED_SPECIAL_EFFECT_AREA: u8 = 0x13;
const CMD_TURN_ON_CUSTOMIZATION: u8 = 0x18;
const CMD_TURN_OFF_CUSTOMIZATION: u8 = 0x19;
const CMD_LED_EFFECT_START: u8 = 0xF0;

/// Mode value of the Custom (per-LED) mode.
const MODE_CUSTOM: u8 = 0x00;
/// Mode value of the Off effect; the Custom mode reuses its page.
const MODE_OFF: u8 = 0x80;
const MIN_SPEED: u32 = 0x00;
const MAX_SPEED: u32 = 0x0F;
const MIN_BRIGHTNESS: u32 = 0x00;
const MAX_BRIGHTNESS: u32 = 0x0F;
/// Number of built-in effects after Custom.
const EFFECT_COUNT: usize = 20;

/// One built-in effect of OpenRGB's mode list.
struct Effect {
    name: &'static str,
    value: u8,
    /// `MODE_FLAG_HAS_MODE_SPECIFIC_COLOR`.
    color: bool,
    /// `MODE_FLAG_HAS_SPEED`.
    speed: bool,
    /// The direction flags, if the effect has directions.
    directions: ModeFlags,
}

const fn effect(name: &'static str, value: u8, color: bool, speed: bool) -> Effect {
    Effect {
        name,
        value,
        color,
        speed,
        directions: ModeFlags::NONE,
    }
}

const fn directed(effect: Effect, directions: ModeFlags) -> Effect {
    Effect {
        directions,
        ..effect
    }
}

/// The 20 built-in effects in OpenRGB's mode order (after Custom). All of
/// them can show random colours and have a brightness, except Off.
const EFFECTS: [Effect; EFFECT_COUNT] = [
    effect("Static", 0x01, true, false),
    effect("Keystroke light up", 0x02, true, true),
    effect("Keystroke dim", 0x03, true, true),
    effect("Sparkle", 0x04, true, true),
    effect("Rain", 0x05, true, true),
    effect("Random colors", 0x06, false, true),
    effect("Breathing", 0x07, true, true),
    effect("Spectrum cycle", 0x08, false, true),
    effect("Ring gradient", 0x09, true, true),
    directed(
        effect("Vertical gradient", 0x0A, true, true),
        ModeFlags::DIRECTION_UD,
    ),
    directed(
        effect("Horizontal gradient / Rainbow wave", 0x0B, true, true),
        ModeFlags::DIRECTION_LR,
    ),
    effect("Around edges", 0x0C, true, true),
    effect("Keystroke horizontal lines", 0x0D, true, true),
    effect("Keystroke tilted lines", 0x0E, true, true),
    effect("Keystroke ripples", 0x0F, true, true),
    directed(
        effect("Sequence", 0x10, true, true),
        ModeFlags::DIRECTION_LR,
    ),
    effect("Wave line", 0x11, true, true),
    effect("Tilted lines", 0x12, true, true),
    directed(
        effect("Back and forth", 0x13, true, true),
        ModeFlags::DIRECTION_LR,
    ),
    effect("Off", MODE_OFF, false, false),
];

/// OpenRGB's mode list (`RGBController_MintakaKeyboard`): Custom, then the
/// 20 effects. Effects that take no colour of their own start with
/// OpenRGB's `MODE_COLORS_NONE` replaced by random colours, the only
/// colour option the mode offers.
fn mode_list() -> Vec<ModeInfo> {
    let save = ModeFlags::AUTOMATIC_SAVE;
    let mut modes = vec![ModeInfo::new("Custom", u32::from(MODE_CUSTOM))
        .with_brightness(MIN_BRIGHTNESS, MAX_BRIGHTNESS, MAX_BRIGHTNESS)
        .with_per_led_colors()
        .with_flags(save)];

    for effect in &EFFECTS {
        let mut mode = ModeInfo::new(effect.name, u32::from(effect.value)).with_flags(save);

        if effect.value == MODE_OFF {
            modes.push(mode);
            continue;
        }

        if effect.color {
            mode = mode.with_mode_colors(1, 1, &[Rgb::BLACK]);
        }

        mode = mode.with_random_colors();

        if effect.speed {
            mode = mode.with_speed(MIN_SPEED, MAX_SPEED, MIN_SPEED);
        }

        mode = mode.with_brightness(MIN_BRIGHTNESS, MAX_BRIGHTNESS, MAX_BRIGHTNESS);

        if effect.directions != ModeFlags::NONE {
            mode = mode.with_directions(effect.directions, Direction::Left);
        }

        modes.push(mode);
    }

    modes
}

/// LED name and slot (`mintaka_offset_values.default_values`) of the 62
/// keys of the ISO sixty-percent layout, in LED order.
const KEYS: [(&str, u8); 62] = [
    ("Key: Escape", 19),
    ("Key: 1", 20),
    ("Key: 2", 21),
    ("Key: 3", 22),
    ("Key: 4", 23),
    ("Key: 5", 24),
    ("Key: 6", 25),
    ("Key: 7", 26),
    ("Key: 8", 27),
    ("Key: 9", 28),
    ("Key: 0", 29),
    ("Key: '", 30),
    ("Key: \u{bf}/\u{a1}", 31),
    ("Key: Backspace", 103),
    ("Key: Tab", 37),
    ("Key: Q", 38),
    ("Key: W", 39),
    ("Key: E", 40),
    ("Key: R", 41),
    ("Key: T", 42),
    ("Key: Y", 43),
    ("Key: U", 44),
    ("Key: I", 45),
    ("Key: O", 46),
    ("Key: P", 47),
    ("Key: \u{b4}/\u{a8}", 48),
    ("Key: +", 49),
    ("Key: Caps Lock", 55),
    ("Key: A", 56),
    ("Key: S", 57),
    ("Key: D", 58),
    ("Key: F", 59),
    ("Key: G", 60),
    ("Key: H", 61),
    ("Key: J", 62),
    ("Key: K", 63),
    ("Key: L", 64),
    ("Key: \u{d1}", 65),
    ("Key: [", 66),
    ("Key: ]", 108),
    ("Key: Enter", 85),
    ("Key: Left Shift", 73),
    ("Key: < >", 109),
    ("Key: Z", 74),
    ("Key: X", 75),
    ("Key: C", 76),
    ("Key: V", 77),
    ("Key: B", 78),
    ("Key: N", 79),
    ("Key: M", 80),
    ("Key: ,", 81),
    ("Key: .", 82),
    ("Key: - _", 83),
    ("Key: Right Shift", 84),
    ("Key: Left Control", 91),
    ("Key: Left Windows", 92),
    ("Key: Left Alt", 93),
    ("Key: Space", 94),
    ("Key: Right Alt", 95),
    ("Key: Menu", 96),
    ("Key: Right Control", 97),
    ("Key: Right Fn", 98),
];

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(VsgMintaka)]
}

/// What the protocol needs from the HID node, so the upload sequence can be
/// checked against a recording transport in the tests.
trait Transport {
    /// One feature report: report id 0 and these 64 bytes. Waits 10 ms.
    fn send(&mut self, data: &[u8; PACKET_LEN]) -> io::Result<()>;
    /// OpenRGB's `Read()`: a feature read whose answer is ignored. Waits
    /// 10 ms.
    fn read(&mut self);
}

struct HidTransport {
    device: HidDevice,
}

impl Transport for HidTransport {
    fn send(&mut self, data: &[u8; PACKET_LEN]) -> io::Result<()> {
        let mut report = [0u8; PACKET_LEN + 1];
        report[0] = REPORT_ID;
        report[1..].copy_from_slice(data);

        let result = self.device.send_feature_report(&report);
        thread::sleep(PAUSE);
        result.map(|_| ())
    }

    fn read(&mut self) {
        let mut report = [0u8; PACKET_LEN + 1];
        report[0] = REPORT_ID;

        // OpenRGB ignores the answer and any error
        let _ = self.device.get_feature_report(&mut report);
        thread::sleep(PAUSE);
    }
}

/// A command packet: header, command, rest zero.
fn command(command: u8) -> [u8; PACKET_LEN] {
    let mut packet = [0u8; PACKET_LEN];
    packet[0] = PACKET_HEADER;
    packet[1] = command;
    packet
}

/// `StartEffectPage`: the number of effect packets that follow is byte 8.
fn start_effect_page() -> [u8; PACKET_LEN] {
    let mut packet = command(CMD_WRITE_LED_SPECIAL_EFFECT_AREA);
    packet[8] = EFFECT_PACKETS;
    packet
}

/// One 16-byte effect page of `mode` with its `settings`: the mode colour
/// (for effects that have one), the random switch, brightness, speed and
/// direction, as OpenRGB sends every mode of its list.
fn effect_page(mode: &ModeInfo, settings: &ModeSettings) -> [u8; PAGE_LEN] {
    let mut page = [0u8; PAGE_LEN];

    page[0] = mode.value as u8;

    if mode.has(ModeFlags::MODE_SPECIFIC_COLOR) {
        let color = settings.colors.first().copied().unwrap_or(Rgb::BLACK);

        page[1] = color.r;
        page[2] = color.g;
        page[3] = color.b;
    }

    page[8] = u8::from(settings.color_mode == ColorMode::Random);
    page[9] = settings.brightness as u8;
    page[10] = settings.speed as u8;
    page[11] = settings.direction.openrgb_value() as u8;
    page[14] = CHECK_CODE_L;
    page[15] = CHECK_CODE_H;
    page
}

/// The five effect packets of four pages each, from the settings of the 20
/// effects (`effects[i]` belongs to `modes[i + 1]`), and the page of the
/// active mode. The page of the active effect (for Custom: Off) carries the
/// active brightness.
fn effect_packets(
    modes: &[ModeInfo],
    effects: &[ModeSettings],
    active_mode: u8,
    active_brightness: u8,
) -> ([[u8; PACKET_LEN]; 5], [u8; PAGE_LEN]) {
    let mut packets = [[0u8; PACKET_LEN]; 5];
    let mut selected = [0u8; PAGE_LEN];

    for (index, (mode, settings)) in modes[1..].iter().zip(effects).enumerate() {
        let mut page = effect_page(mode, settings);

        if mode.value == u32::from(active_mode)
            || (mode.value == u32::from(MODE_OFF) && active_mode == MODE_CUSTOM)
        {
            page[9] = active_brightness;
            selected = page;
        }

        let offset = (index % 4) * PAGE_LEN;
        packets[index / 4][offset..offset + PAGE_LEN].copy_from_slice(&page);
    }

    (packets, selected)
}

/// The 576-byte LED table: every entry `80 00 00 00` except the keys set.
fn color_table(colors: &[Rgb]) -> [u8; COLOR_BUF_LEN] {
    let mut table = [0u8; COLOR_BUF_LEN];

    for marker in table.iter_mut().step_by(4) {
        *marker = 0x80;
    }

    for (&(_, position), color) in KEYS.iter().zip(colors) {
        let offset = usize::from(position) * 4;

        table[offset + 1] = color.r;
        table[offset + 2] = color.g;
        table[offset + 3] = color.b;
    }

    table
}

/// `SetMode`: the whole upload for the active mode. `active_mode` is the
/// mode value and `active_brightness` its brightness; `effects` are the
/// settings of the 20 effects.
fn upload(
    transport: &mut impl Transport,
    modes: &[ModeInfo],
    effects: &[ModeSettings],
    active_mode: u8,
    active_brightness: u8,
    colors: &[Rgb],
) -> io::Result<()> {
    // Customization on for Custom, off for the effects
    transport.send(&command(if active_mode == MODE_CUSTOM {
        CMD_TURN_ON_CUSTOMIZATION
    } else {
        CMD_TURN_OFF_CUSTOMIZATION
    }))?;
    transport.read();

    // The effect pages follow
    transport.send(&start_effect_page())?;
    transport.read();

    let (packets, selected) = effect_packets(modes, effects, active_mode, active_brightness);

    for packet in &packets {
        transport.send(packet)?;
    }

    for _ in 0..3 {
        transport.send(&[0u8; PACKET_LEN])?;
    }

    let table = color_table(colors);

    for start in (0..COLOR_BUF_LEN).step_by(PACKET_LEN) {
        let mut packet = [0u8; PACKET_LEN];
        packet.copy_from_slice(&table[start..start + PACKET_LEN]);
        transport.send(&packet)?;
    }

    // The active effect, last packet of the 18
    let mut last = [0u8; PACKET_LEN];
    last[..PAGE_LEN].copy_from_slice(&selected);
    transport.send(&last)?;

    // The pages are sent
    transport.send(&command(CMD_END_COMMUNICATION))?;
    transport.read();

    // Apply
    transport.send(&command(CMD_LED_EFFECT_START))
}

struct MintakaDevice<T: Transport> {
    info: DeviceInfo,
    transport: T,
    /// The settings of the 20 effects, which every upload sends along
    /// (OpenRGB's mode list keeps them).
    effects: Vec<ModeSettings>,
}

impl<T: Transport> MintakaDevice<T> {
    fn new(info: DeviceInfo, transport: T) -> MintakaDevice<T> {
        // OpenRGB's initial colour mode of the effects without a colour of
        // their own is "none", which `modes()` reports as random colours
        let effects = mode_list()[1..]
            .iter()
            .map(|mode| ModeSettings {
                color_mode: if mode.has_mode_colors() {
                    ColorMode::ModeSpecific
                } else {
                    ColorMode::None
                },
                ..mode.defaults.clone()
            })
            .collect();

        MintakaDevice {
            info,
            transport,
            effects,
        }
    }
}

impl<T: Transport + Send> Device for MintakaDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let modes = mode_list();

        upload(
            &mut self.transport,
            &modes,
            &self.effects,
            MODE_CUSTOM,
            MAX_BRIGHTNESS as u8,
            colors,
        )
        .map_err(|err| Error::io(format!("{DEVICE_NAME}: uploading colours"), err))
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
            .ok_or_else(|| Error::unsupported(format!("{DEVICE_NAME}: no mode {index}")))?;

        // The effects keep their settings in the pages; Custom only has its
        // brightness, which goes into the Off page
        if index > 0 {
            self.effects[index - 1] = settings.clone();
        }

        upload(
            &mut self.transport,
            &modes,
            &self.effects,
            mode.value as u8,
            settings.brightness as u8,
            colors,
        )
        .map_err(|err| Error::io(format!("{DEVICE_NAME}: setting mode {}", mode.name), err))
    }
}

fn is_candidate(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID)
        && info.interface_number == Some(INTERFACE)
        && info.has_usage(USAGE_PAGE, USAGE)
}

fn device_info(node: &HidDeviceInfo) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: DEVICE_NAME.to_string(),
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Keyboard,
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: vec![ZoneInfo::fixed("Keyboard", KEYS.len())],
    }
}

struct VsgMintaka;

impl Driver for VsgMintaka {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|node| is_candidate(node))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for node in candidates {
            if !ctx.claim(node.path.display().to_string()) {
                continue;
            }

            match node.open() {
                Ok(device) => devices.push(Box::new(MintakaDevice::new(
                    device_info(&node),
                    HidTransport { device },
                ))),
                Err(err) => ctx.log(format!("cannot open {}: {err}", node.path.display())),
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &crate::hid::enumerate())
    }
}

/// Maps an OpenRGB "VSG Mintaka" controller to the id of the node its
/// location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != DEVICE_NAME || controller.vendor != VENDOR {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes
        .iter()
        .find(|node| node.path.as_os_str() == path && is_candidate(node))?;
    let colors = controller.effective_colors();

    if colors.len() != KEYS.len() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), DEVICE_NAME, colors))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ModeChoice};
    use std::path::PathBuf;

    #[derive(Debug, PartialEq, Eq)]
    enum Event {
        Send(Vec<u8>),
        Read,
    }

    #[derive(Default)]
    struct Recorder {
        events: Vec<Event>,
        fail_after: Option<usize>,
    }

    impl Transport for Recorder {
        fn send(&mut self, data: &[u8; PACKET_LEN]) -> io::Result<()> {
            if self.fail_after == Some(self.events.len()) {
                return Err(io::Error::from(io::ErrorKind::BrokenPipe));
            }

            self.events.push(Event::Send(data.to_vec()));
            Ok(())
        }

        fn read(&mut self) {
            self.events.push(Event::Read);
        }
    }

    fn sent(recorder: &Recorder) -> Vec<&Vec<u8>> {
        recorder
            .events
            .iter()
            .filter_map(|event| match event {
                Event::Send(data) => Some(data),
                Event::Read => None,
            })
            .collect()
    }

    fn node(vid: u16, pid: u16, interface: Option<u8>, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
            sysfs_path: PathBuf::new(),
            bus_type: 3,
            vendor_id: vid,
            product_id: pid,
            interface_number: interface,
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: "usb-0000:0d:00.0-6/input0".to_string(),
            usages: usages
                .iter()
                .map(|&(page, usage)| crate::hid::HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn layout_has_62_unique_keys_and_slots() {
        assert_eq!(KEYS.len(), 62);

        let mut slots: Vec<u8> = KEYS.iter().map(|&(_, slot)| slot).collect();
        slots.sort_unstable();
        slots.dedup();
        assert_eq!(slots.len(), 62);
        assert!(slots
            .iter()
            .all(|&slot| usize::from(slot) * 4 + 4 <= COLOR_BUF_LEN));

        let mut names: Vec<&str> = KEYS.iter().map(|&(name, _)| name).collect();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), 62);
    }

    #[test]
    fn layout_follows_the_spanish_iso_overlay() {
        let at = |index: usize| KEYS[index];

        assert_eq!(at(0), ("Key: Escape", 19));
        assert_eq!(at(13), ("Key: Backspace", 103));
        assert_eq!(at(12).1, 31);
        assert_eq!(at(14), ("Key: Tab", 37));
        assert_eq!(at(38), ("Key: [", 66));
        assert_eq!(at(39), ("Key: ]", 108));
        assert_eq!(at(40), ("Key: Enter", 85));
        assert_eq!(at(41), ("Key: Left Shift", 73));
        assert_eq!(at(42), ("Key: < >", 109));
        assert_eq!(at(53), ("Key: Right Shift", 84));
        assert_eq!(at(57), ("Key: Space", 94));
        assert_eq!(at(61), ("Key: Right Fn", 98));
    }

    fn initial_effects() -> Vec<ModeSettings> {
        MintakaDevice::new(
            device_info(&node(0x05AC, 0x0256, Some(0), &[])),
            Recorder::default(),
        )
        .effects
    }

    #[test]
    fn effect_pages_follow_the_mode_table() {
        let modes = mode_list();
        let (packets, selected) = effect_packets(&modes, &initial_effects(), MODE_CUSTOM, 15);

        // First packet: Static, Keystroke light up, Keystroke dim, Sparkle
        let first = &packets[0];
        assert_eq!(first[0], 0x01);
        assert_eq!(first[PAGE_LEN], 0x02);
        assert_eq!(first[2 * PAGE_LEN], 0x03);
        assert_eq!(first[3 * PAGE_LEN], 0x04);
        assert_eq!(first[9], 15);
        assert_eq!(first[14], 0xAA);
        assert_eq!(first[15], 0x55);
        assert_eq!(&first[1..9], &[0; 8]);
        assert_eq!(&first[10..14], &[0; 4]);

        // Last packet: Wave line, Tilted lines, Back and forth, Off
        let last = &packets[4];
        assert_eq!(last[0], 0x11);
        assert_eq!(last[PAGE_LEN], 0x12);
        assert_eq!(last[2 * PAGE_LEN], 0x13);
        assert_eq!(last[3 * PAGE_LEN], 0x80);

        // The Off page of Custom carries the Custom brightness
        assert_eq!(last[3 * PAGE_LEN + 9], 15);
        assert_eq!(selected[0], 0x80);
        assert_eq!(selected[9], 15);
        assert_eq!(selected[14..], [0xAA, 0x55]);
    }

    #[test]
    fn off_page_without_active_brightness_is_zero() {
        let modes = mode_list();
        let (packets, _) = effect_packets(&modes, &initial_effects(), 0x01, 7);

        // Off has no brightness of its own and is not the active page
        assert_eq!(packets[4][3 * PAGE_LEN + 9], 0);
        assert_eq!(packets[0][9], 7);
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mode_list();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 21);
        assert_eq!(modes[0].name, "Custom");
        assert_eq!(modes[0].value, 0x00);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
        assert_eq!(
            (
                modes[0].brightness_min,
                modes[0].brightness_max,
                modes[0].defaults.brightness
            ),
            (0, 15, 15)
        );
        assert!(modes.iter().all(ModeInfo::saves_automatically));

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(names[1], "Static");
        assert_eq!(names[6], "Random colors");
        assert_eq!(names[10], "Vertical gradient");
        assert_eq!(names[11], "Horizontal gradient / Rainbow wave");
        assert_eq!(names[20], "Off");

        // Static: mode colour, random, brightness, no speed
        let stat = &modes[1];
        assert_eq!(
            stat.color_modes(),
            [ColorMode::ModeSpecific, ColorMode::Random]
        );
        assert!(!stat.has_speed() && stat.has_brightness());
        assert_eq!(stat.defaults.colors, [Rgb::BLACK]);

        // Keystroke light up has a speed 0..15 starting at 0
        let keystroke = &modes[2];
        assert_eq!(
            (
                keystroke.speed_min,
                keystroke.speed_max,
                keystroke.defaults.speed
            ),
            (0, 15, 0)
        );

        // Random colors / Spectrum cycle: no mode colour
        for index in [6, 8] {
            assert!(!modes[index].has_mode_colors());
            assert_eq!(modes[index].color_modes(), [ColorMode::Random]);
        }

        assert_eq!(modes[10].directions(), [Direction::Up, Direction::Down]);
        assert_eq!(modes[11].directions(), [Direction::Left, Direction::Right]);
        assert_eq!(modes[16].directions(), [Direction::Left, Direction::Right]);
        assert_eq!(modes[19].directions(), [Direction::Left, Direction::Right]);
        assert!(modes[5].directions().is_empty());

        // Off: nothing but the automatic save flag
        let off = &modes[20];
        assert_eq!(off.value, 0x80);
        assert_eq!(off.flags, ModeFlags::AUTOMATIC_SAVE);
        assert_eq!(modes.iter().filter(|mode| mode.value == 0x80).count(), 1);
    }

    #[test]
    fn effect_table_and_mode_values_agree() {
        let modes = mode_list();

        for (mode, effect) in modes[1..].iter().zip(&EFFECTS) {
            assert_eq!(mode.name, effect.name);
            assert_eq!(mode.value, u32::from(effect.value));
        }
    }

    #[test]
    fn color_table_places_keys() {
        let colors: Vec<Rgb> = (0..62u8).map(|i| Rgb::new(i, 100 + i, 200)).collect();
        let table = color_table(&colors);

        assert_eq!(table.len(), 576);
        // Unused entries are `80 00 00 00`
        assert_eq!(&table[0..4], &[0x80, 0, 0, 0]);
        // Escape is slot 19
        assert_eq!(&table[19 * 4..19 * 4 + 4], &[0x80, 0, 100, 200]);
        // Right Fn is slot 98, the last key
        assert_eq!(&table[98 * 4..98 * 4 + 4], &[0x80, 61, 161, 200]);
        // Backspace is slot 103
        assert_eq!(&table[103 * 4..103 * 4 + 4], &[0x80, 13, 113, 200]);
    }

    fn upload_custom(recorder: &mut Recorder, colors: &[Rgb]) -> io::Result<()> {
        upload(
            recorder,
            &mode_list(),
            &initial_effects(),
            MODE_CUSTOM,
            15,
            colors,
        )
    }

    #[test]
    fn upload_sequence() {
        let mut recorder = Recorder::default();
        let colors = vec![Rgb::new(10, 20, 30); 62];

        upload_custom(&mut recorder, &colors).unwrap();

        let packets = sent(&recorder);
        // 1 + 1 + 5 + 3 + 9 + 1 + 1 + 1
        assert_eq!(packets.len(), 22);
        assert_eq!(packets.iter().filter(|p| p.len() == 64).count(), 22);

        // The reads follow packets 1, 2 and 21 (customization, start, end)
        let read_positions: Vec<usize> = recorder
            .events
            .iter()
            .enumerate()
            .filter(|(_, event)| **event == Event::Read)
            .map(|(index, _)| index)
            .collect();
        assert_eq!(read_positions, [1, 3, recorder.events.len() - 2]);

        assert_eq!(&packets[0][..2], &[0x04, 0x18]);
        assert_eq!(&packets[1][..2], &[0x04, 0x13]);
        assert_eq!(packets[1][8], 0x12);
        assert_eq!(packets[2][0], 0x01);
        assert_eq!(packets[6][0], 0x11);

        // Three empty packets
        for packet in &packets[7..10] {
            assert!(packet.iter().all(|&b| b == 0));
        }

        // Nine colour packets reassemble the table
        let table: Vec<u8> = packets[10..19]
            .iter()
            .flat_map(|p| p.iter().copied())
            .collect();
        assert_eq!(table, color_table(&colors).to_vec());

        // The active effect page, then end and start
        assert_eq!(packets[19][..2], [0x80, 0]);
        assert_eq!(packets[19][9], 15);
        assert_eq!(packets[19][14..16], [0xAA, 0x55]);
        assert!(packets[19][16..].iter().all(|&b| b == 0));
        assert_eq!(&packets[20][..2], &[0x04, 0x02]);
        assert_eq!(&packets[21][..2], &[0x04, 0xF0]);
        assert!(packets[21][2..].iter().all(|&b| b == 0));
    }

    #[test]
    fn set_colors_keeps_the_default_pages() {
        let mut device = MintakaDevice::new(
            device_info(&node(0x05AC, 0x0256, Some(0), &[])),
            Recorder::default(),
        );

        device.set_colors(&[Rgb::new(1, 2, 3); 62]).unwrap();

        let packets = sent(&device.transport);
        // Pages as before the modes: mode value, brightness 15 (the Off
        // page takes the Custom brightness), check code, nothing else
        for packet in &packets[2..7] {
            for page in packet.chunks(PAGE_LEN) {
                assert_eq!(page[9], 15);
                assert!(page[1..9].iter().all(|&byte| byte == 0));
                assert!(page[10..14].iter().all(|&byte| byte == 0));
                assert_eq!(page[14..], [0xAA, 0x55]);
            }
        }
    }

    fn set_effect(
        device: &mut MintakaDevice<Recorder>,
        name: &str,
        choice: ModeChoice,
    ) -> Vec<Vec<u8>> {
        let modes = device.modes();
        let index = crate::mode::find_mode(&modes, name).unwrap();
        let settings = modes[index].settings(&choice);
        let before = device.transport.events.len();

        device
            .set_mode(index, &settings, &[Rgb::BLACK; 62])
            .unwrap();
        sent_since(&device.transport, before)
    }

    fn sent_since(recorder: &Recorder, from: usize) -> Vec<Vec<u8>> {
        recorder.events[from..]
            .iter()
            .filter_map(|event| match event {
                Event::Send(data) => Some(data.clone()),
                Event::Read => None,
            })
            .collect()
    }

    fn fresh_device() -> MintakaDevice<Recorder> {
        MintakaDevice::new(
            device_info(&node(0x05AC, 0x0256, Some(0), &[])),
            Recorder::default(),
        )
    }

    #[test]
    fn set_colors_after_mode_matches_a_fresh_device() {
        let colors = [Rgb::new(1, 2, 3); 62];
        let mut fresh = fresh_device();

        fresh.set_colors(&colors).unwrap();

        // The upload of the colours is the same whichever effect ran, apart
        // from the pages of the effects, which keep their settings: the
        // effect pages (packets 2 to 6) are left out of the comparison
        for index in 1..mode_list().len() {
            let mut device = fresh_device();
            let name = mode_list()[index].name.clone();

            device.set_colors(&colors).unwrap();
            set_effect(&mut device, &name, ModeChoice::new(&name));

            let before = device.transport.events.len();
            device.set_colors(&colors).unwrap();
            let after = sent_since(&device.transport, before);
            let reference = sent(&fresh.transport);

            assert_eq!(after.len(), reference.len(), "{name}");

            for (number, (packet, expected)) in after.iter().zip(&reference).enumerate() {
                if !(2..7).contains(&number) {
                    assert_eq!(packet, *expected, "{name}, packet {number}");
                }
            }

            // Customization on, the Off page with the full Custom brightness
            assert_eq!(after[0][..2], [0x04, 0x18], "{name}");
            assert_eq!(after[0], *reference[0], "{name}");
        }
    }

    #[test]
    fn effects_turn_customization_off() {
        let mut device = fresh_device();
        let packets = set_effect(&mut device, "Static", ModeChoice::new("Static"));

        assert_eq!(packets.len(), 22);
        assert_eq!(&packets[0][..2], &[0x04, 0x19]);
        assert_eq!(&packets[21][..2], &[0x04, 0xF0]);
    }

    #[test]
    fn static_page_carries_colour_and_brightness() {
        let mut device = fresh_device();
        let packets = set_effect(
            &mut device,
            "Static",
            ModeChoice {
                colors: Some(vec![Rgb::new(0x11, 0x22, 0x33)]),
                brightness: Some(9),
                ..ModeChoice::new("Static")
            },
        );

        // Static is the first page of the first effect packet
        let page = &packets[2][..PAGE_LEN];
        assert_eq!(
            page,
            &[0x01, 0x11, 0x22, 0x33, 0, 0, 0, 0, 0, 9, 0, 0, 0, 0, 0xAA, 0x55]
        );
        // The last packet repeats the active page
        assert_eq!(&packets[19][..PAGE_LEN], page);
        assert!(packets[19][PAGE_LEN..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn speed_direction_and_random_reach_their_page() {
        let mut device = fresh_device();
        let packets = set_effect(
            &mut device,
            "Sequence",
            ModeChoice {
                speed: Some(12),
                brightness: Some(3),
                direction: Some(Direction::Right),
                color_mode: Some(ColorMode::Random),
                colors: Some(vec![Rgb::new(9, 9, 9)]),
                ..ModeChoice::new("Sequence")
            },
        );

        // Sequence is effect 16 (index 15): packet 3, page 3
        let page = &packets[2 + 3][3 * PAGE_LEN..4 * PAGE_LEN];
        assert_eq!(page[0], 0x10);
        assert_eq!(&page[1..4], &[9, 9, 9]);
        assert_eq!(page[8], 1);
        assert_eq!(page[9], 3);
        assert_eq!(page[10], 12);
        assert_eq!(page[11], 1);
        assert_eq!(&packets[19][..PAGE_LEN], page);
    }

    #[test]
    fn vertical_direction_values_follow_openrgb() {
        let mut device = fresh_device();
        let packets = set_effect(
            &mut device,
            "Vertical gradient",
            ModeChoice {
                direction: Some(Direction::Down),
                ..ModeChoice::new("Vertical gradient")
            },
        );

        // Vertical gradient is effect 10 (index 9): packet 2, page 1
        assert_eq!(packets[2 + 2][PAGE_LEN], 0x0A);
        assert_eq!(packets[2 + 2][PAGE_LEN + 11], 3);
    }

    #[test]
    fn random_colour_effects_without_a_colour() {
        let mut device = fresh_device();
        let packets = set_effect(
            &mut device,
            "Spectrum cycle",
            ModeChoice::new("Spectrum cycle"),
        );

        // Spectrum cycle is effect 8 (index 7): packet 1, page 3
        let page = &packets[2 + 1][3 * PAGE_LEN..4 * PAGE_LEN];
        assert_eq!(page[0], 0x08);
        assert_eq!(&page[1..4], &[0, 0, 0]);
        assert_eq!(page[8], 1);
        assert_eq!(page[9], 15);
    }

    #[test]
    fn off_has_the_off_page_with_zero_brightness() {
        let mut device = fresh_device();
        let packets = set_effect(&mut device, "Off", ModeChoice::new("Off"));

        assert_eq!(
            &packets[19][..PAGE_LEN],
            &[0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xAA, 0x55]
        );
        assert_eq!(&packets[0][..2], &[0x04, 0x19]);
    }

    #[test]
    fn custom_brightness_goes_into_the_off_page() {
        let mut device = fresh_device();
        let packets = set_effect(
            &mut device,
            "Custom",
            ModeChoice {
                brightness: Some(5),
                ..ModeChoice::new("Custom")
            },
        );

        assert_eq!(&packets[0][..2], &[0x04, 0x18]);
        assert_eq!(packets[19][0], 0x80);
        assert_eq!(packets[19][9], 5);
        // The Off page inside the effect packets carries it too
        assert_eq!(packets[6][3 * PAGE_LEN + 9], 5);
    }

    #[test]
    fn effects_keep_their_settings_between_uploads() {
        let mut device = fresh_device();

        set_effect(
            &mut device,
            "Breathing",
            ModeChoice {
                speed: Some(7),
                ..ModeChoice::new("Breathing")
            },
        );
        let packets = set_effect(&mut device, "Static", ModeChoice::new("Static"));

        // Breathing is effect 7 (index 6): packet 1, page 2
        let page = &packets[2 + 1][2 * PAGE_LEN..3 * PAGE_LEN];
        assert_eq!(page[0], 0x07);
        assert_eq!(page[10], 7);
    }

    #[test]
    fn colour_table_is_always_uploaded() {
        let mut device = fresh_device();
        let modes = device.modes();
        let index = crate::mode::find_mode(&modes, "Rain").unwrap();
        let colors = vec![Rgb::new(5, 6, 7); 62];

        device
            .set_mode(index, &modes[index].defaults.clone(), &colors)
            .unwrap();

        let packets = sent(&device.transport);
        let table: Vec<u8> = packets[10..19]
            .iter()
            .flat_map(|p| p.iter().copied())
            .collect();
        assert_eq!(table, color_table(&colors).to_vec());
    }

    #[test]
    fn unknown_mode_is_unsupported() {
        let mut device = fresh_device();

        assert!(device
            .set_mode(21, &ModeSettings::default(), &[Rgb::BLACK; 62])
            .is_err());
        assert!(device.transport.events.is_empty());
    }

    #[test]
    fn send_errors_stop_the_upload() {
        let mut recorder = Recorder {
            fail_after: Some(4),
            ..Recorder::default()
        };

        assert!(upload_custom(&mut recorder, &[Rgb::WHITE; 62]).is_err());
        assert_eq!(recorder.events.len(), 4);
    }

    #[test]
    fn detection_requires_interface_and_usage() {
        let keyboard = node(0x05AC, 0x0256, Some(0), &[(0x0001, 0x06)]);

        assert!(is_candidate(&keyboard));
        assert!(!is_candidate(&node(
            0x05AC,
            0x0256,
            Some(1),
            &[(0x0001, 0x06)]
        )));
        assert!(!is_candidate(&node(
            0x05AC,
            0x0256,
            Some(0),
            &[(0x0001, 0x02)]
        )));
        assert!(!is_candidate(&node(
            0x05AC,
            0x0257,
            Some(0),
            &[(0x0001, 0x06)]
        )));
        assert!(!is_candidate(&node(
            0x05AC,
            0x0256,
            None,
            &[(0x0001, 0x06)]
        )));
    }

    #[test]
    fn device_has_one_keyboard_zone() {
        let info = device_info(&node(0x05AC, 0x0256, Some(0), &[(0x0001, 0x06)]));

        assert_eq!(info.led_count(), 62);
        assert_eq!(info.zones.len(), 1);
        assert_eq!(info.kind, DeviceKind::Keyboard);
        assert_eq!(info.id, "hid:05ac:0256:usb-0000:0d:00.0-6");
        assert_eq!(info.location, "HID: /dev/hidraw5");
    }

    #[test]
    fn imports_a_profile_controller() {
        let nodes = [node(0x05AC, 0x0256, Some(0), &[(0x0001, 0x06)])];
        let controller = OpenRgbController {
            name: "VSG Mintaka".to_string(),
            vendor: "VSG".to_string(),
            location: "HID: /dev/hidraw5".to_string(),
            colors: vec![Rgb::new(1, 2, 3); 62],
            ..OpenRgbController::default()
        };

        let config = import_with(&controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:05ac:0256:usb-0000:0d:00.0-6");
        assert_eq!(config.colors.len(), 62);

        let moved = OpenRgbController {
            location: "HID: /dev/hidraw9".to_string(),
            ..controller.clone()
        };
        assert!(import_with(&moved, &nodes).is_none());

        let short = OpenRgbController {
            colors: vec![Rgb::WHITE; 3],
            ..controller
        };
        assert!(import_with(&short, &nodes).is_none());
    }
}
