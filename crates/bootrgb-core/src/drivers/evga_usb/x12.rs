// SPDX-License-Identifier: GPL-2.0-or-later
//
//! EVGA X12 gaming mouse.
//!
//! Ported from OpenRGB 1.1 `EVGAX12Controller` (QuickMythril).
//!
//! # Detection
//!
//! Vendor 0x3842, product 0x2422 "EVGA X12 Gaming Mouse", USB interface 1,
//! usage page 0x0008 usage 0x4B. The node is opened and, like OpenRGB's
//! constructor, the mode and static colour reports are requested once for
//! the log (`07 EA 01 <command>`, answered by a feature report). Both
//! requests only read; a missing answer does not hide the device.
//!
//! # Zones and LEDs
//!
//! Three zones of one LED each: `Side` (drives both physical side lights,
//! firmware slot 0), `Scroll Wheel` (slot 2) and `Logo` (slot 3). Slot 1
//! (the right head light) is writable but has no emitter and stays dark.
//!
//! # Protocol
//!
//! 40 byte feature reports with report id 7 and the header `07 EA <dir>
//! <command>`, direction 1 = get, 2 = set, command 1 = mode, 2 = static
//! colours:
//!
//! - Mode report: bytes 4..7 hold the mode of firmware slots 0 to 3
//!   (0 off, 1 static).
//! - Static report: four bytes per firmware slot from byte 4, `<brightness>
//!   <R> <G> <B>`, and bytes 20..23 = 1 ("start with profile").
//!
//! A set of the static report is read back with the get request and
//! compared slot by slot, up to three times, with 5 ms between the
//! steps; the reply is polled up to five times. `set_colors` writes the
//! static report (brightness 255) and, the first time, activates the static
//! mode (the same report order as OpenRGB's `SetStaticAndActivate`).
//!
//! Lighting changes are volatile; the mouse returns to its onboard profile
//! when it is reconnected.
//!
//! # Lighting modes
//!
//! OpenRGB's two modes: `Direct` (value 1, per-LED colours and a brightness
//! of 0 to 255, initially 255) and `Off` (value 0). `DeviceUpdateMode`
//! sends `SetModeReport(0)` for Off, and for Direct `SetStaticAndActivate`
//! (the static report with the mode's brightness, read back, then the
//! static mode report), which is also what [`X12Device::set_colors`] does the
//! first time. OpenRGB's `DeviceUpdateLEDs` after it would repeat the same
//! static report, so it is not sent a second time. There are no hardware
//! effects and nothing is saved.

use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use super::{
    detect_hid, find_registration, import_config, resolve_import, Registration, Transport, VENDOR,
};

pub const DRIVER_NAME: &str = "evga_usb_x12";

pub const X12_PID: u16 = 0x2422;

/// The `REGISTER_HID_DETECTOR_IPU` entry.
pub const REGISTRATIONS: [Registration; 1] = [Registration {
    name: "EVGA X12 Gaming Mouse",
    product_id: X12_PID,
    interface: 1,
    usage_page: 0x08,
    usage: 0x4B,
}];

pub const REPORT_ID: u8 = 0x07;
pub const REPORT_SIZE: usize = 40;
pub const LED_COUNT: usize = 3;
pub const SLOT_COUNT: usize = 4;
pub const BRIGHTNESS_MAX: u8 = 255;

const HEADER: u8 = 0xEA;
const DIRECTION_GET: u8 = 0x01;
const DIRECTION_SET: u8 = 0x02;
const COMMAND_MODE: u8 = 0x01;
const COMMAND_STATIC: u8 = 0x02;
const START_WITH_PROFILE: u8 = 0x01;
const READ_ATTEMPTS: usize = 5;
const WRITE_ATTEMPTS: usize = 3;
const DELAY: Duration = Duration::from_millis(5);

pub const MODE_OFF: u8 = 0;
pub const MODE_STATIC: u8 = 1;

/// Firmware slot of each LED: the left head light drives both side lights,
/// slot 1 (the right head light) has no emitter.
pub const LED_TO_SLOT: [usize; LED_COUNT] = [0, 2, 3];
pub const ZONE_NAMES: [&str; LED_COUNT] = ["Side", "Scroll Wheel", "Logo"];

type Report = [u8; REPORT_SIZE];

fn header(direction: u8, command: u8) -> Report {
    let mut packet = [0u8; REPORT_SIZE];
    packet[0] = REPORT_ID;
    packet[1] = HEADER;
    packet[2] = direction;
    packet[3] = command;
    packet
}

/// The get request for a command (`GetReport`).
pub fn get_request(command: u8) -> Report {
    header(DIRECTION_GET, command)
}

/// The set-mode report (`SetModeReport`): `mode` for every used slot.
pub fn mode_report(mode: u8) -> Report {
    let mut packet = header(DIRECTION_SET, COMMAND_MODE);

    for slot in LED_TO_SLOT {
        packet[4 + slot] = mode;
    }

    packet
}

/// The set-static report (`SetStaticReport`).
pub fn static_report(colors: &[Rgb; LED_COUNT], brightness: u8) -> Report {
    let mut packet = header(DIRECTION_SET, COMMAND_STATIC);

    for slot in 0..SLOT_COUNT {
        packet[20 + slot] = START_WITH_PROFILE;
    }

    for (led, color) in colors.iter().enumerate() {
        let offset = 4 + LED_TO_SLOT[led] * 4;

        packet[offset] = brightness;
        packet[offset + 1] = color.r;
        packet[offset + 2] = color.g;
        packet[offset + 3] = color.b;
    }

    packet
}

/// True when both static reports hold the same data for all four slots.
pub fn slots_match(sent: &Report, reply: &Report) -> bool {
    sent[4..4 + SLOT_COUNT * 4] == reply[4..4 + SLOT_COUNT * 4]
}

/// The lighting the mouse reports.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct LightingState {
    /// Mode of each LED, when the mode report arrived.
    pub modes: Option<[u8; LED_COUNT]>,
    /// Brightness and colour of each LED, when the static report arrived.
    pub statics: Option<[(u8, Rgb); LED_COUNT]>,
}

pub struct Controller<T: Transport> {
    transport: T,
    name: String,
}

impl<T: Transport> Controller<T> {
    pub fn new(transport: T, name: impl Into<String>) -> Controller<T> {
        Controller {
            transport,
            name: name.into(),
        }
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }

    fn send(&mut self, packet: &Report) -> Result<(), Error> {
        match self.transport.send_feature(packet) {
            Ok(written) if written == REPORT_SIZE => Ok(()),
            Ok(written) => Err(Error::protocol(format!(
                "{}: wrote {written} of {REPORT_SIZE} bytes",
                self.name
            ))),
            Err(err) => Err(Error::io(format!("writing to {}", self.name), err)),
        }
    }

    /// `GetReport`: requests `command` and polls for the answer. `None`
    /// when the request cannot be sent, the read fails or no matching
    /// answer arrives.
    pub fn get_report(&mut self, command: u8) -> Option<Report> {
        self.send(&get_request(command)).ok()?;

        for _ in 0..READ_ATTEMPTS {
            self.transport.pause(DELAY);

            let mut packet = [0u8; REPORT_SIZE];
            packet[0] = REPORT_ID;

            let length = self.transport.get_feature(&mut packet).ok()?;

            if length == REPORT_SIZE && packet[1] == HEADER && packet[3] == command {
                return Some(packet);
            }
        }

        None
    }

    /// `GetLightingState`.
    pub fn lighting_state(&mut self) -> LightingState {
        let modes = self.get_report(COMMAND_MODE).map(|packet| {
            let mut modes = [0u8; LED_COUNT];

            for (led, mode) in modes.iter_mut().enumerate() {
                *mode = packet[4 + LED_TO_SLOT[led]];
            }

            modes
        });
        let statics = self.get_report(COMMAND_STATIC).map(|packet| {
            let mut statics = [(0u8, Rgb::BLACK); LED_COUNT];

            for (led, entry) in statics.iter_mut().enumerate() {
                let offset = 4 + LED_TO_SLOT[led] * 4;
                *entry = (
                    packet[offset],
                    Rgb::new(packet[offset + 1], packet[offset + 2], packet[offset + 3]),
                );
            }

            statics
        });

        LightingState { modes, statics }
    }

    /// `SetModeReport`.
    pub fn set_mode(&mut self, mode: u8) -> Result<(), Error> {
        self.send(&mode_report(mode))
    }

    /// `SetStaticReport`: sends the colours and reads them back, up to
    /// three times.
    pub fn set_static(&mut self, colors: &[Rgb; LED_COUNT], brightness: u8) -> Result<(), Error> {
        let packet = static_report(colors, brightness);

        for _ in 0..WRITE_ATTEMPTS {
            self.send(&packet)?;
            self.transport.pause(DELAY);

            if let Some(reply) = self.get_report(COMMAND_STATIC) {
                if slots_match(&packet, &reply) {
                    return Ok(());
                }
            }
        }

        Err(Error::protocol(format!(
            "{} did not confirm the colours after {WRITE_ATTEMPTS} attempts",
            self.name
        )))
    }

    /// `SetStaticAndActivate`.
    pub fn set_static_and_activate(
        &mut self,
        colors: &[Rgb; LED_COUNT],
        brightness: u8,
    ) -> Result<(), Error> {
        self.set_static(colors, brightness)?;
        self.transport.pause(DELAY);
        self.set_mode(MODE_STATIC)
    }
}

pub struct X12Device<T: Transport> {
    info: DeviceInfo,
    controller: Controller<T>,
    activated: bool,
}

impl<T: Transport> X12Device<T> {
    pub fn new(info: DeviceInfo, controller: Controller<T>) -> X12Device<T> {
        X12Device {
            info,
            controller,
            activated: false,
        }
    }

    pub fn controller(&self) -> &Controller<T> {
        &self.controller
    }
}

impl<T: Transport> Device for X12Device<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let colors: [Rgb; LED_COUNT] = colors.try_into().map_err(|_| {
            Error::config(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            ))
        })?;

        if self.activated {
            self.controller.set_static(&colors, BRIGHTNESS_MAX)
        } else {
            self.controller
                .set_static_and_activate(&colors, BRIGHTNESS_MAX)?;
            self.activated = true;
            Ok(())
        }
    }

    fn modes(&self) -> Vec<ModeInfo> {
        x12_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = x12_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;

        if mode.value == u32::from(MODE_OFF) {
            self.controller.set_mode(MODE_OFF)?;
            // The next set_colors has to switch the LEDs on again
            self.activated = false;
            return Ok(());
        }

        let colors: [Rgb; LED_COUNT] = colors.try_into().map_err(|_| {
            Error::config(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            ))
        })?;

        self.controller
            .set_static_and_activate(&colors, settings.brightness as u8)?;
        self.activated = true;
        Ok(())
    }
}

/// OpenRGB's mode list: Direct, then Off.
pub fn x12_modes() -> Vec<ModeInfo> {
    vec![
        ModeInfo::new("Direct", u32::from(MODE_STATIC))
            .with_per_led_colors()
            .with_brightness(0, u32::from(BRIGHTNESS_MAX), u32::from(BRIGHTNESS_MAX)),
        ModeInfo::new("Off", u32::from(MODE_OFF)),
    ]
}

pub fn is_supported(info: &HidDeviceInfo) -> bool {
    find_registration(&REGISTRATIONS, info).is_some()
}

pub fn zones() -> Vec<ZoneInfo> {
    ZONE_NAMES
        .iter()
        .map(|&name| ZoneInfo::fixed(name, 1))
        .collect()
}

pub struct X12Driver;

impl X12Driver {
    fn probe(
        &self,
        ctx: &mut DetectContext,
        info: &HidDeviceInfo,
        id: String,
    ) -> Option<Box<dyn Device>> {
        let registration = find_registration(&REGISTRATIONS, info)?;
        let path = info.path.display().to_string();

        let transport = match info.open() {
            Ok(hid) => hid,
            Err(err) => {
                ctx.log(format!("{path}: cannot open: {err}"));
                return None;
            }
        };

        let mut controller = Controller::new(transport, registration.name);
        let state = controller.lighting_state();

        match (&state.modes, &state.statics) {
            (Some(modes), Some(statics)) => ctx.log(format!(
                "{path}: {}, modes {modes:?}, brightness {}",
                registration.name, statics[0].0
            )),
            _ => ctx.log(format!(
                "{path}: {}, the lighting state could not be read",
                registration.name
            )),
        }

        let device_info = DeviceInfo {
            id,
            name: registration.name.to_string(),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Mouse,
            location: info.location(),
            driver: DRIVER_NAME.to_string(),
            zones: zones(),
        };

        Some(Box::new(X12Device::new(device_info, controller)))
    }
}

impl Driver for X12Driver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        detect_hid(ctx, is_supported, |ctx, info, id| self.probe(ctx, info, id))
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        let info = resolve_import(controller, is_supported)?;
        let colors = controller.effective_colors();
        import_config(&info, controller, colors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, find_mode, ColorMode, ModeChoice};
    use std::io;
    use std::path::PathBuf;

    /// A mouse that remembers the reports it was sent and answers get
    /// requests; the first `drop_sets` static writes are ignored.
    struct SimMouse {
        mode: Report,
        statics: Report,
        pending: Option<u8>,
        drop_sets: usize,
        silent: bool,
        sent: Vec<Report>,
        pauses: usize,
    }

    impl Transport for SimMouse {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
            let mut packet = [0u8; REPORT_SIZE];
            packet.copy_from_slice(data);
            self.sent.push(packet);

            match (data[2], data[3]) {
                (DIRECTION_GET, command) => self.pending = Some(command),
                (DIRECTION_SET, COMMAND_MODE) => self.mode = packet,
                (DIRECTION_SET, COMMAND_STATIC) => {
                    if self.drop_sets > 0 {
                        self.drop_sets -= 1;
                    } else {
                        self.statics = packet;
                    }
                }
                _ => {}
            }

            Ok(data.len())
        }

        fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            if self.silent {
                return Ok(0);
            }

            let source = match self.pending {
                Some(COMMAND_MODE) => &self.mode,
                Some(COMMAND_STATIC) => &self.statics,
                _ => return Ok(0),
            };
            let mut reply = *source;
            reply[0] = REPORT_ID;
            reply[1] = HEADER;
            reply[2] = DIRECTION_GET;
            reply[3] = self.pending.unwrap();
            buffer.copy_from_slice(&reply);
            Ok(REPORT_SIZE)
        }

        fn pause(&mut self, _duration: Duration) {
            self.pauses += 1;
        }
    }

    impl Default for SimMouse {
        fn default() -> SimMouse {
            SimMouse {
                mode: [0; REPORT_SIZE],
                statics: [0; REPORT_SIZE],
                pending: None,
                drop_sets: 0,
                silent: false,
                sent: Vec::new(),
                pauses: 0,
            }
        }
    }

    fn device(sim: SimMouse) -> X12Device<SimMouse> {
        let info = DeviceInfo {
            id: "hid:3842:2422:x".into(),
            name: "EVGA X12 Gaming Mouse".into(),
            vendor: VENDOR.into(),
            kind: DeviceKind::Mouse,
            location: "HID: /dev/hidraw6".into(),
            driver: DRIVER_NAME.into(),
            zones: zones(),
        };
        X12Device::new(info, Controller::new(sim, "EVGA X12"))
    }

    const COLORS: [Rgb; 3] = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];

    fn run_mode(
        mouse: &mut X12Device<SimMouse>,
        name: &str,
        choice: ModeChoice,
    ) -> Result<(), Error> {
        let modes = mouse.modes();
        let index = find_mode(&modes, name).unwrap();
        let settings = modes[index].settings(&choice);

        mouse.set_mode(index, &settings, &COLORS)
    }

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = x12_modes();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        assert_eq!(modes.len(), 2);
        assert_eq!((modes[0].name.as_str(), modes[0].value), ("Direct", 1));
        assert_eq!((modes[1].name.as_str(), modes[1].value), ("Off", 0));
        assert_eq!(modes[0].color_modes(), [ColorMode::PerLed]);
        assert!(modes[0].has_brightness() && !modes[0].has_speed());
        assert_eq!((modes[0].brightness_min, modes[0].brightness_max), (0, 255));
        assert_eq!(modes[0].defaults.brightness, 255);
        assert_eq!(modes[1].color_modes(), [ColorMode::None]);
        assert!(!modes[1].has_brightness());
        assert!(modes.iter().all(|mode| !mode.saves_automatically()));
        assert!(device(SimMouse::default()).zone_modes(0).is_empty());
    }

    #[test]
    fn direct_mode_sets_the_static_report_with_the_brightness() {
        let mut mouse = device(SimMouse::default());

        run_mode(
            &mut mouse,
            "Direct",
            ModeChoice {
                brightness: Some(120),
                ..ModeChoice::new("Direct")
            },
        )
        .unwrap();

        let sim = mouse.controller().transport();
        assert_eq!(sim.sent.len(), 3);
        assert_eq!(sim.sent[0], static_report(&COLORS, 120));
        assert_eq!(sim.sent[1], get_request(COMMAND_STATIC));
        assert_eq!(sim.sent[2], mode_report(MODE_STATIC));

        // Activated: set_colors writes the colours only
        mouse.set_colors(&COLORS).unwrap();
        assert_eq!(mouse.controller().transport().sent.len(), 5);
    }

    #[test]
    fn direct_mode_activates_every_time() {
        let mut mouse = device(SimMouse::default());

        run_mode(&mut mouse, "Direct", ModeChoice::new("Direct")).unwrap();
        run_mode(&mut mouse, "Direct", ModeChoice::new("Direct")).unwrap();

        let sim = mouse.controller().transport();
        assert_eq!(sim.sent.len(), 6);
        assert_eq!(sim.sent[0], static_report(&COLORS, 255));
        assert_eq!(sim.sent[5], mode_report(MODE_STATIC));
    }

    #[test]
    fn off_mode_sends_one_mode_report() {
        let mut mouse = device(SimMouse::default());

        run_mode(&mut mouse, "Off", ModeChoice::new("Off")).unwrap();

        let sim = mouse.controller().transport();
        assert_eq!(sim.sent.len(), 1);
        assert_eq!(sim.sent[0], mode_report(MODE_OFF));
        assert_eq!(&sim.sent[0][4..8], &[0, 0, 0, 0]);

        // Colours afterwards switch the LEDs on again
        mouse.set_colors(&COLORS).unwrap();
        let sim = mouse.controller().transport();
        assert_eq!(sim.sent.len(), 4);
        assert_eq!(sim.sent[3], mode_report(MODE_STATIC));
    }

    /// After Off the next `set_colors` activates the static mode again, with
    /// the same traffic as on a fresh device; after Direct it only writes the
    /// colours.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let mut fresh = device(SimMouse::default());
        fresh.set_colors(&COLORS).unwrap();
        let expected = fresh.controller().transport().sent.clone();
        assert_eq!(expected.last().unwrap(), &mode_report(MODE_STATIC));

        let mut mouse = device(SimMouse::default());
        run_mode(&mut mouse, "Off", ModeChoice::new("Off")).unwrap();
        let before = mouse.controller().transport().sent.len();
        mouse.set_colors(&COLORS).unwrap();
        assert_eq!(mouse.controller().transport().sent[before..], expected[..]);

        let mut mouse = device(SimMouse::default());
        run_mode(&mut mouse, "Direct", ModeChoice::new("Direct")).unwrap();
        let before = mouse.controller().transport().sent.len();
        mouse.set_colors(&COLORS).unwrap();
        let sent = &mouse.controller().transport().sent[before..];
        assert_eq!(sent[0], static_report(&COLORS, 255));
        assert!(sent.iter().all(|packet| packet != &mode_report(MODE_OFF)));
    }

    #[test]
    fn mode_needs_valid_input() {
        let mut mouse = device(SimMouse::default());

        assert!(mouse
            .set_mode(2, &ModeSettings::default(), &COLORS)
            .is_err());

        let modes = mouse.modes();
        let settings = modes[0].settings(&ModeChoice::new("Direct"));
        assert!(mouse.set_mode(0, &settings, &COLORS[..2]).is_err());
        assert!(mouse.controller().transport().sent.is_empty());
    }

    #[test]
    fn static_report_layout() {
        let packet = static_report(&COLORS, 255);

        assert_eq!(packet.len(), 40);
        assert_eq!(&packet[..4], &[0x07, 0xEA, 0x02, 0x02]);
        // Side = slot 0, wheel = slot 2, logo = slot 3, slot 1 unused
        assert_eq!(&packet[4..8], &[255, 1, 2, 3]);
        assert_eq!(&packet[8..12], &[0, 0, 0, 0]);
        assert_eq!(&packet[12..16], &[255, 4, 5, 6]);
        assert_eq!(&packet[16..20], &[255, 7, 8, 9]);
        assert_eq!(&packet[20..24], &[1, 1, 1, 1]);
        assert!(packet[24..].iter().all(|&b| b == 0));
    }

    #[test]
    fn mode_report_layout() {
        let packet = mode_report(MODE_STATIC);

        assert_eq!(&packet[..4], &[0x07, 0xEA, 0x02, 0x01]);
        assert_eq!(&packet[4..8], &[1, 0, 1, 1]);
        assert_eq!(&mode_report(MODE_OFF)[4..8], &[0, 0, 0, 0]);
        assert_eq!(&get_request(2)[..4], &[0x07, 0xEA, 0x01, 0x02]);
    }

    #[test]
    fn first_write_sets_colours_and_activates() {
        let mut mouse = device(SimMouse::default());

        mouse.set_colors(&COLORS).unwrap();

        let sim = mouse.controller().transport();
        // set static, get request, set mode
        assert_eq!(sim.sent.len(), 3);
        assert_eq!(sim.sent[0], static_report(&COLORS, 255));
        assert_eq!(sim.sent[1], get_request(COMMAND_STATIC));
        assert_eq!(sim.sent[2], mode_report(MODE_STATIC));
        assert_eq!(sim.statics[4..8], [255, 1, 2, 3]);
    }

    #[test]
    fn later_writes_only_set_colours() {
        let mut mouse = device(SimMouse::default());

        mouse.set_colors(&COLORS).unwrap();
        mouse.set_colors(&[Rgb::WHITE; 3]).unwrap();

        let sim = mouse.controller().transport();
        assert_eq!(sim.sent.len(), 5);
        assert_eq!(sim.sent[3], static_report(&[Rgb::WHITE; 3], 255));
        assert_eq!(sim.sent[4], get_request(COMMAND_STATIC));
    }

    #[test]
    fn retries_when_the_readback_differs() {
        let mut mouse = device(SimMouse {
            drop_sets: 2,
            ..SimMouse::default()
        });

        mouse.set_colors(&COLORS).unwrap();

        let sim = mouse.controller().transport();
        // 3 x (set + get) + mode
        assert_eq!(sim.sent.len(), 7);
    }

    #[test]
    fn gives_up_after_three_attempts() {
        let mut mouse = device(SimMouse {
            drop_sets: 99,
            ..SimMouse::default()
        });

        assert!(matches!(mouse.set_colors(&COLORS), Err(Error::Protocol(_))));
        // Never activated
        let sim = mouse.controller().transport();
        assert_eq!(sim.sent.len(), 6);
        assert!(sim.sent.iter().all(|packet| packet[3] == COMMAND_STATIC));
    }

    #[test]
    fn a_silent_mouse_polls_five_times_per_attempt() {
        let mut controller = Controller::new(
            SimMouse {
                silent: true,
                ..SimMouse::default()
            },
            "EVGA X12",
        );

        assert!(controller.get_report(COMMAND_MODE).is_none());
        assert_eq!(controller.transport().pauses, READ_ATTEMPTS);
    }

    #[test]
    fn reads_the_lighting_state() {
        let sim = SimMouse {
            mode: mode_report(MODE_STATIC),
            statics: static_report(&COLORS, 200),
            ..SimMouse::default()
        };
        let mut controller = Controller::new(sim, "EVGA X12");

        let state = controller.lighting_state();

        assert_eq!(state.modes, Some([1, 1, 1]));
        assert_eq!(
            state.statics,
            Some([
                (200, Rgb::new(1, 2, 3)),
                (200, Rgb::new(4, 5, 6)),
                (200, Rgb::new(7, 8, 9)),
            ])
        );
    }

    #[test]
    fn wrong_colour_count_is_refused() {
        let mut mouse = device(SimMouse::default());
        assert!(mouse.set_colors(&[Rgb::WHITE; 4]).is_err());
        assert!(mouse.controller().transport().sent.is_empty());
    }

    #[test]
    fn detector_matches_one_registration() {
        let node = |pid: u16, interface: u8, usage: u16| HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw6"),
            sysfs_path: PathBuf::new(),
            bus_type: crate::hid::BUS_USB,
            vendor_id: super::super::EVGA_VID,
            product_id: pid,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: vec![HidUsage { page: 0x08, usage }],
        };

        assert!(is_supported(&node(0x2422, 1, 0x4B)));
        assert!(!is_supported(&node(0x2422, 2, 0x4B)));
        assert!(!is_supported(&node(0x2422, 1, 0x4C)));
        assert!(!is_supported(&node(0x260A, 1, 0x4B)));
    }
}
