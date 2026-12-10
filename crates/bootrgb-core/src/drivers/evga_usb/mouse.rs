// SPDX-License-Identifier: GPL-2.0-or-later
//
//! EVGA X20 gaming mouse, wired and through its USB receiver.
//!
//! Ported from OpenRGB 1.1 `EVGAMouseController` (Cooper Knaak).
//!
//! # Detection
//!
//! Vendor 0x3842, USB interface 2, usage page 0xFFFF usage 0:
//! product 0x2420 "EVGA X20 Gaming Mouse" (wired, connection type 0) and
//! product 0x2402 "EVGA X20 USB Receiver" (wireless, connection type 2).
//!
//! The node is opened and, like OpenRGB's constructor, the state of the logo
//! LED is requested once (`00 00 00 <conn> 1D 02 80 02`, LED index at byte
//! 8, answered by a feature report). The request only reads; a mouse that is
//! asleep or not paired with the receiver still produces a device, as in
//! OpenRGB, and the log says so. The answer decides whether the mode switch
//! of [`MouseDevice::set_colors`] is needed.
//!
//! # Zones and LEDs
//!
//! Three zones of one LED each: `Front` (LED index 0), `Scroll Wheel` (1)
//! and `Logo` (2, OpenRGB calls it "Back LED").
//!
//! # Protocol
//!
//! Every packet is a 65 byte feature report with report id 0:
//!
//! | Byte | Meaning |
//! |---|---|
//! | 1 | 0, or 0xA1 for the "activate" copy of a colour packet |
//! | 3 | connection type, 0 wired / 2 wireless |
//! | 4..7 | `1D 02 xx 02`: `xx` = 0x00 set colour, 0x80 get state |
//! | 8 | LED index |
//! | 9 | mode: 1 static, 2 breathing, 3 rainbow, 4 pulse, 6 trigger |
//! | 10 | brightness 0 to 100 |
//! | 11 | speed 0 to 100 |
//! | 14 | colour count (up to 7) |
//! | 15.. | `R G B` per colour |
//!
//! The mode packet is `00 00 00 00 1D 02 81 01` with the LED index at byte
//! 8 and the mode at byte 9 (byte 3 is 0 for the wireless receiver as well,
//! as in OpenRGB). After every colour packet OpenRGB reads one feature
//! report and repeats the read while the device answers "response not
//! ready" (`00 A0 00 02 1D 02 80 02`, up to 100 times), because writes sent
//! meanwhile are dropped silently. An "asleep" answer (`00 A4 00 02 1D 02
//! 80 02`) means the wireless mouse is not listening; `set_colors` then
//! fails. In wireless mode every read and every write is preceded by a 10 ms
//! pause (packets sent closer together overwrite each other).
//!
//! `set_colors` shows the static mode: when the logo LED was not seen in
//! static mode, once per device the mode packet is sent for the three
//! LEDs, then one colour packet per LED with brightness 100 and speed 100.
//!
//! # Lighting modes
//!
//! The five modes of OpenRGB's `RGBController_EVGAMouse`: Static (per-LED
//! colours, brightness), Breathing (two colours, speed, brightness),
//! Spectrum Cycle (speed, brightness), Pulse (2 to 7 colours, speed,
//! brightness) and Trigger (7 colours, brightness), all
//! `MODE_FLAG_AUTOMATIC_SAVE`. There is no Direct or Off mode. OpenRGB's
//! `DeviceUpdateMode` sends, in this order:
//!
//! 1. the mode packet for LED 0, 1 and 2 (`SetMode`, each followed by one
//!    read);
//! 2. one colour packet per LED (`SetAllLeds`), every one carrying the
//!    whole colour list: the mode's colours for modes that have their own
//!    and for Spectrum Cycle (OpenRGB passes its seven default colours, the
//!    effect restarts early with another count), otherwise the three
//!    per-LED colours. Breathing sends each of the three packets twice, the
//!    second one with the "activate" byte (`SetAllLedsAndActivate`);
//! 3. for Static (per-LED colours), `DeviceUpdateLEDs`: one packet per LED
//!    with that LED's own colour.
//!
//! Brightness and speed are the mode's settings (0 to 100). Static and
//! Trigger have no speed, so the speed byte is 0 as in OpenRGB.
//! [`MouseDevice::set_colors`] keeps showing the static mode with its own
//! fixed brightness and speed; after a mode other than Static it switches
//! the LEDs back to Static first. OpenRGB's named colours (`COLOR_GREEN`,
//! ...) are `0xRRGGBB` constants used as `0x00BBGGRR` values, so its default
//! effect colours come out with red and blue swapped; the named colours are
//! used here, as intended.
//!
//! # Persistence
//!
//! Every mode keeps `MODE_FLAG_AUTOMATIC_SAVE`, as in OpenRGB: the firmware
//! stores each change.
//!
//! The X20 stores every lighting change in its onboard profile by itself
//! (OpenRGB: `MODE_FLAG_AUTOMATIC_SAVE`). The protocol has no volatile
//! variant, and no save command exists or is sent; the colours simply
//! survive a power cycle, so applying them at every boot rewrites the same
//! values.

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::HidDeviceInfo;
use crate::mode::{ModeFlags, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;
use std::time::Duration;

use super::{
    detect_hid, find_registration, import_config, resolve_import, Registration, Transport, VENDOR,
};

pub const DRIVER_NAME: &str = "evga_usb_mouse";

pub const X20_WIRED_PID: u16 = 0x2420;
pub const X20_WIRELESS_ADAPTER_PID: u16 = 0x2402;

/// The two `REGISTER_HID_DETECTOR_IPU` entries.
pub const REGISTRATIONS: [Registration; 2] = [
    Registration {
        name: "EVGA X20 Gaming Mouse",
        product_id: X20_WIRED_PID,
        interface: 2,
        usage_page: 0xFFFF,
        usage: 0,
    },
    Registration {
        name: "EVGA X20 USB Receiver",
        product_id: X20_WIRELESS_ADAPTER_PID,
        interface: 2,
        usage_page: 0xFFFF,
        usage: 0,
    },
];

pub const PACKET_SIZE: usize = 65;
pub const LED_COUNT: usize = 3;
pub const LED_NAMES: [&str; LED_COUNT] = ["Front LED", "Scroll Wheel LED", "Back LED"];
const ZONE_NAMES: [&str; LED_COUNT] = ["Front", "Scroll Wheel", "Logo"];

pub const MODE_STATIC: u8 = 1;
pub const MODE_BREATHING: u8 = 2;
pub const MODE_RAINBOW: u8 = 3;
pub const MODE_PULSE: u8 = 4;
/// Pulse to Trigger skips from 4 to 6.
pub const MODE_TRIGGER: u8 = 6;
pub const CONNECTION_WIRED: u8 = 0;
pub const CONNECTION_WIRELESS: u8 = 2;

/// The LED whose state OpenRGB trusts (the logo).
const LED_SOURCE_OF_TRUTH: u8 = 2;
const BRIGHTNESS: u8 = 100;
const SPEED: u8 = 100;
const MAX_ATTEMPTS: u32 = 100;
const PACKET_DELAY: Duration = Duration::from_millis(10);

const LED_INDEX_BYTE: usize = 8;
const MODE_BYTE: usize = 9;
const BRIGHTNESS_BYTE: usize = 10;
const SPEED_BYTE: usize = 11;
const COLOR_COUNT_BYTE: usize = 14;
const COLORS_BYTE: usize = 15;
const MAX_COLORS: usize = 7;

const BRIGHTNESS_MIN: u32 = 0;
const BRIGHTNESS_MAX: u32 = 100;
const SPEED_SLOWEST: u32 = 0;
const SPEED_FASTEST: u32 = 100;

/// `COLOR_RED`, `COLOR_YELLOW`, `COLOR_GREEN`, `COLOR_CYAN`, `COLOR_BLUE`, `COLOR_MAGENTA`,
/// `COLOR_WHITE`: the default colours of Spectrum Cycle, Pulse and Trigger.
const SPECTRUM: [Rgb; 7] = [
    Rgb::new(0xFF, 0x00, 0x00),
    Rgb::new(0xFF, 0xFF, 0x00),
    Rgb::new(0x00, 0x80, 0x00),
    Rgb::new(0x00, 0xFF, 0xFF),
    Rgb::new(0x00, 0x00, 0xFF),
    Rgb::new(0xFF, 0x00, 0xFF),
    Rgb::new(0xFF, 0xFF, 0xFF),
];

/// OpenRGB's mode list, in its order.
pub fn mouse_modes() -> Vec<ModeInfo> {
    let save = ModeFlags::AUTOMATIC_SAVE;
    let brightness =
        |mode: ModeInfo| mode.with_brightness(BRIGHTNESS_MIN, BRIGHTNESS_MAX, BRIGHTNESS_MAX);
    let speed = |mode: ModeInfo| mode.with_speed(SPEED_SLOWEST, SPEED_FASTEST, SPEED_FASTEST);

    // Static takes one colour per LED; OpenRGB still gives it the range of
    // one mode colour (and one black initial colour)
    let mut static_mode =
        brightness(ModeInfo::new("Static", u32::from(MODE_STATIC)).with_per_led_colors());
    static_mode.colors_min = 1;
    static_mode.colors_max = 1;
    static_mode.defaults.colors = vec![Rgb::BLACK];

    // Spectrum Cycle offers no colours but still needs them in the packet
    let mut rainbow = speed(brightness(ModeInfo::new(
        "Spectrum Cycle",
        u32::from(MODE_RAINBOW),
    )));
    rainbow.defaults.colors = SPECTRUM.to_vec();

    vec![
        static_mode.with_flags(save),
        speed(brightness(
            ModeInfo::new("Breathing", u32::from(MODE_BREATHING)).with_mode_colors(
                2,
                2,
                &[Rgb::new(0x00, 0x80, 0x00), Rgb::new(0x00, 0x00, 0xFF)],
            ),
        ))
        .with_flags(save),
        rainbow.with_flags(save),
        speed(brightness(
            ModeInfo::new("Pulse", u32::from(MODE_PULSE)).with_mode_colors(2, 7, &SPECTRUM),
        ))
        .with_flags(save),
        brightness(
            ModeInfo::new("Trigger", u32::from(MODE_TRIGGER)).with_mode_colors(7, 7, &SPECTRUM),
        )
        .with_flags(save),
    ]
}

/// What the device reported for one LED.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LedState {
    pub mode: u8,
    pub brightness: u8,
    pub speed: u8,
    pub colors: Vec<Rgb>,
}

/// The set-mode packet (`SetMode`).
pub fn mode_packet(mode: u8, index: u8) -> [u8; PACKET_SIZE] {
    let mut buffer = [0u8; PACKET_SIZE];
    buffer[..8].copy_from_slice(&[0x00, 0x00, 0x00, 0x00, 0x1D, 0x02, 0x81, 0x01]);
    buffer[LED_INDEX_BYTE] = index;
    buffer[MODE_BYTE] = mode;
    buffer
}

/// The colour packet (`SetLed`); `activate` makes it the second copy that
/// activates the mode.
pub fn led_packet(
    connection: u8,
    index: u8,
    mode: u8,
    brightness: u8,
    speed: u8,
    colors: &[Rgb],
    activate: bool,
) -> [u8; PACKET_SIZE] {
    let mut buffer = [0u8; PACKET_SIZE];
    buffer[..8].copy_from_slice(&[0x00, 0x00, 0x00, connection, 0x1D, 0x02, 0x00, 0x02]);

    if activate {
        buffer[1] = 0xA1;
    }

    buffer[LED_INDEX_BYTE] = index;
    buffer[MODE_BYTE] = mode;
    buffer[BRIGHTNESS_BYTE] = brightness;
    buffer[SPEED_BYTE] = speed;

    let count = colors.len().min(MAX_COLORS);
    buffer[COLOR_COUNT_BYTE] = count as u8;

    for (i, color) in colors.iter().take(count).enumerate() {
        let offset = COLORS_BYTE + i * 3;
        buffer[offset] = color.r;
        buffer[offset + 1] = color.g;
        buffer[offset + 2] = color.b;
    }

    buffer
}

/// The get-state packet (`RefreshDeviceState`).
pub fn state_request_packet(connection: u8, led: u8) -> [u8; PACKET_SIZE] {
    let mut buffer = [0u8; PACKET_SIZE];
    buffer[..8].copy_from_slice(&[0x00, 0x00, 0x00, connection, 0x1D, 0x02, 0x80, 0x02]);
    buffer[LED_INDEX_BYTE] = led;
    buffer
}

fn has_prefix(buffer: &[u8], expected: [u8; 8]) -> bool {
    buffer.len() >= expected.len() && buffer[..expected.len()] == expected
}

/// `IsAsleepPacket`.
pub fn is_asleep(buffer: &[u8]) -> bool {
    has_prefix(buffer, [0x00, 0xA4, 0x00, 0x02, 0x1D, 0x02, 0x80, 0x02])
}

/// `IsResponseNotReadyPacket`.
pub fn is_not_ready(buffer: &[u8]) -> bool {
    has_prefix(buffer, [0x00, 0xA0, 0x00, 0x02, 0x1D, 0x02, 0x80, 0x02])
}

/// Parses a get-state answer. `None` when it carries no colours (the mouse
/// is probably asleep).
pub fn parse_state(buffer: &[u8; PACKET_SIZE]) -> Option<LedState> {
    let count = usize::from(buffer[COLOR_COUNT_BYTE]);

    if count == 0 {
        return None;
    }

    // 7 colours end at byte 35, inside the packet
    let colors = (0..count.min(MAX_COLORS))
        .map(|i| {
            let offset = COLORS_BYTE + i * 3;
            Rgb::new(buffer[offset], buffer[offset + 1], buffer[offset + 2])
        })
        .collect();

    Some(LedState {
        mode: buffer[MODE_BYTE],
        brightness: buffer[BRIGHTNESS_BYTE],
        speed: buffer[SPEED_BYTE],
        colors,
    })
}

/// Why the answer to a colour packet is not an acknowledgement.
#[derive(Debug, PartialEq, Eq)]
enum Ack {
    Ready,
    NotReady,
    Asleep,
}

/// The packet engine over one transport.
pub struct Controller<T: Transport> {
    transport: T,
    name: String,
    connection: u8,
}

impl<T: Transport> Controller<T> {
    pub fn new(transport: T, name: impl Into<String>, connection: u8) -> Controller<T> {
        Controller {
            transport,
            name: name.into(),
            connection,
        }
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }

    fn wireless(&self) -> bool {
        self.connection == CONNECTION_WIRELESS
    }

    /// `Wait()`: only the wireless link needs the pause.
    fn wait(&mut self) {
        if self.wireless() {
            self.transport.pause(PACKET_DELAY);
        }
    }

    fn send(&mut self, packet: &[u8; PACKET_SIZE]) -> Result<(), Error> {
        self.transport
            .send_feature(packet)
            .map(|_| ())
            .map_err(|err| Error::io(format!("writing to {}", self.name), err))
    }

    /// `ReadPacketOrWait`: reads until the device stops answering "not
    /// ready", at most `max_attempts` times.
    fn read_packet(
        &mut self,
        buffer: &mut [u8; PACKET_SIZE],
        max_attempts: u32,
    ) -> Result<usize, Error> {
        let mut attempts = 1;

        self.wait();
        buffer[0] = 0;
        let mut length = self.get(buffer)?;

        while length == PACKET_SIZE && attempts < max_attempts && is_not_ready(buffer) {
            self.wait();
            buffer[0] = 0;
            length = self.get(buffer)?;
            attempts += 1;
        }

        Ok(length)
    }

    fn get(&mut self, buffer: &mut [u8; PACKET_SIZE]) -> Result<usize, Error> {
        self.transport
            .get_feature(buffer)
            .map_err(|err| Error::io(format!("reading from {}", self.name), err))
    }

    /// `ReadPacketOrLogErrors`.
    fn read_ack(&mut self, buffer: &mut [u8; PACKET_SIZE]) -> Result<Ack, Error> {
        self.read_packet(buffer, MAX_ATTEMPTS)?;

        Ok(if is_not_ready(buffer) {
            Ack::NotReady
        } else if is_asleep(buffer) {
            Ack::Asleep
        } else {
            Ack::Ready
        })
    }

    /// Requests and parses the state of one LED (`RefreshDeviceState`).
    /// `Ok(None)` when the device did not report colours.
    pub fn read_state(&mut self, led: u8) -> Result<Option<LedState>, Error> {
        let mut buffer = state_request_packet(self.connection, led);

        self.send(&buffer)?;
        // Wireless: the request and the read must not follow each other too
        // closely
        self.wait();

        Ok(match self.read_ack(&mut buffer)? {
            Ack::Ready => parse_state(&buffer),
            Ack::NotReady | Ack::Asleep => None,
        })
    }

    /// `SetMode(mode, index)`: the set-mode packet, then one read whose
    /// content is ignored.
    pub fn set_mode(&mut self, mode: u8, index: u8) -> Result<(), Error> {
        let mut buffer = mode_packet(mode, index);

        self.send(&buffer)?;
        buffer[0] = 0;
        self.get(&mut buffer)?;
        Ok(())
    }

    /// `SetLed`: one colour packet followed by the acknowledgement read.
    pub fn set_led(
        &mut self,
        index: u8,
        mode: u8,
        brightness: u8,
        speed: u8,
        colors: &[Rgb],
        activate: bool,
    ) -> Result<(), Error> {
        let mut buffer = led_packet(
            self.connection,
            index,
            mode,
            brightness,
            speed,
            colors,
            activate,
        );

        self.send(&buffer)?;

        match self.read_ack(&mut buffer)? {
            Ack::Ready => Ok(()),
            Ack::NotReady => Err(Error::protocol(format!(
                "{} stayed busy; the colour may not have been applied",
                self.name
            ))),
            Ack::Asleep => Err(Error::protocol(format!(
                "{} is asleep and cannot take colours until it wakes up",
                self.name
            ))),
        }
    }
}

pub struct MouseDevice<T: Transport> {
    info: DeviceInfo,
    controller: Controller<T>,
    switch_mode: bool,
}

impl<T: Transport> MouseDevice<T> {
    /// `switch_mode`: the logo LED was not seen in static mode, so the first
    /// `set_colors` switches the LEDs to it.
    pub fn new(info: DeviceInfo, controller: Controller<T>, switch_mode: bool) -> MouseDevice<T> {
        MouseDevice {
            info,
            controller,
            switch_mode,
        }
    }

    pub fn controller(&self) -> &Controller<T> {
        &self.controller
    }
}

impl<T: Transport> Device for MouseDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        if self.switch_mode {
            for index in 0..LED_COUNT as u8 {
                self.controller.set_mode(MODE_STATIC, index)?;
            }

            self.switch_mode = false;
        }

        for (index, color) in colors.iter().enumerate() {
            self.controller.set_led(
                index as u8,
                MODE_STATIC,
                BRIGHTNESS,
                SPEED,
                &[*color],
                false,
            )?;
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mouse_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mouse_modes()
            .into_iter()
            .nth(index)
            .ok_or_else(|| Error::unsupported(format!("{} has no mode {index}", self.info.name)))?;
        let value = mode.value as u8;
        let per_led = mode.has(ModeFlags::PER_LED_COLOR);

        if per_led && colors.len() != LED_COUNT {
            return Err(Error::config(format!(
                "{} takes {LED_COUNT} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        // Modes with colours of their own, and Spectrum Cycle, send those;
        // the others send the per-LED colours
        let list: Vec<Rgb> = if value == MODE_RAINBOW {
            SPECTRUM.to_vec()
        } else if mode.has_mode_colors() {
            settings.colors.clone()
        } else {
            colors.to_vec()
        };
        let brightness = settings.brightness as u8;
        let speed = settings.speed as u8;

        for index in 0..LED_COUNT as u8 {
            self.controller.set_mode(value, index)?;
        }

        for index in 0..LED_COUNT as u8 {
            self.controller
                .set_led(index, value, brightness, speed, &list, false)?;

            if value == MODE_BREATHING {
                self.controller
                    .set_led(index, value, brightness, speed, &list, true)?;
            }
        }

        // `DeviceUpdateLEDs`
        if per_led {
            for (index, color) in colors.iter().enumerate() {
                self.controller
                    .set_led(index as u8, value, brightness, speed, &[*color], false)?;
            }
        }

        // `set_colors` needs the static mode again after an effect
        self.switch_mode = value != MODE_STATIC;
        Ok(())
    }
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

pub struct MouseDriver;

impl MouseDriver {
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

        let connection = if info.product_id == X20_WIRELESS_ADAPTER_PID {
            CONNECTION_WIRELESS
        } else {
            CONNECTION_WIRED
        };
        let mut controller = Controller::new(transport, registration.name, connection);

        let state = match controller.read_state(LED_SOURCE_OF_TRUTH) {
            Ok(state) => state,
            Err(err) => {
                ctx.log(format!("{path}: state request failed: {err}"));
                None
            }
        };

        match &state {
            Some(state) => ctx.log(format!(
                "{path}: {} (product 0x{:04x}), logo mode {}, brightness {}",
                registration.name, info.product_id, state.mode, state.brightness
            )),
            None => ctx.log(format!(
                "{path}: {} (product 0x{:04x}), no state reported (asleep or not paired)",
                registration.name, info.product_id
            )),
        }

        let switch_mode = state.map(|state| state.mode) != Some(MODE_STATIC);
        let device_info = DeviceInfo {
            id,
            name: registration.name.to_string(),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::Mouse,
            location: info.location(),
            driver: DRIVER_NAME.to_string(),
            zones: zones(),
        };

        Some(Box::new(MouseDevice::new(
            device_info,
            controller,
            switch_mode,
        )))
    }
}

impl Driver for MouseDriver {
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
    use super::super::test_support::Recorder;
    use super::*;
    use crate::hid::HidUsage;
    use crate::mode::{check_modes, find_mode, ColorMode, ModeChoice};
    use std::path::PathBuf;

    fn reply(prefix: &[u8]) -> Vec<u8> {
        let mut packet = vec![0u8; PACKET_SIZE];
        packet[..prefix.len()].copy_from_slice(prefix);
        packet
    }

    fn not_ready() -> Vec<u8> {
        reply(&[0x00, 0xA0, 0x00, 0x02, 0x1D, 0x02, 0x80, 0x02])
    }

    fn controller(connection: u8) -> Controller<Recorder> {
        Controller::new(Recorder::default(), "EVGA X20", connection)
    }

    fn device(switch_mode: bool, connection: u8) -> MouseDevice<Recorder> {
        let info = DeviceInfo {
            id: "hid:3842:2420:x".into(),
            name: "EVGA X20 Gaming Mouse".into(),
            vendor: VENDOR.into(),
            kind: DeviceKind::Mouse,
            location: "HID: /dev/hidraw4".into(),
            driver: DRIVER_NAME.into(),
            zones: zones(),
        };
        MouseDevice::new(info, controller(connection), switch_mode)
    }

    #[test]
    fn mode_packet_layout() {
        let packet = mode_packet(MODE_STATIC, 2);

        assert_eq!(packet.len(), 65);
        assert_eq!(&packet[..10], &[0, 0, 0, 0, 0x1D, 0x02, 0x81, 0x01, 2, 1]);
        assert!(packet[10..].iter().all(|&b| b == 0));
    }

    #[test]
    fn led_packet_layout() {
        let colors = [Rgb::new(0x11, 0x22, 0x33)];
        let packet = led_packet(2, 1, MODE_STATIC, 100, 50, &colors, false);

        assert_eq!(&packet[..8], &[0, 0, 0, 2, 0x1D, 0x02, 0x00, 0x02]);
        assert_eq!(packet[8], 1);
        assert_eq!(packet[9], 1);
        assert_eq!(packet[10], 100);
        assert_eq!(packet[11], 50);
        assert_eq!(packet[14], 1);
        assert_eq!(&packet[15..18], &[0x11, 0x22, 0x33]);

        let activate = led_packet(2, 1, MODE_STATIC, 100, 50, &colors, true);
        assert_eq!(activate[1], 0xA1);
        assert_eq!(&activate[2..], &packet[2..]);
    }

    #[test]
    fn led_packet_caps_colours_at_seven() {
        let colors = vec![Rgb::new(1, 2, 3); 9];
        let packet = led_packet(0, 0, 3, 100, 100, &colors, false);

        assert_eq!(packet[14], 7);
        assert_eq!(&packet[33..36], &[1, 2, 3]);
        assert!(packet[36..].iter().all(|&b| b == 0));
    }

    #[test]
    fn state_request_layout() {
        let packet = state_request_packet(2, 2);
        assert_eq!(&packet[..9], &[0, 0, 0, 2, 0x1D, 0x02, 0x80, 0x02, 2]);
    }

    #[test]
    fn parses_state() {
        let mut buffer = [0u8; PACKET_SIZE];
        buffer[9] = 2;
        buffer[10] = 80;
        buffer[11] = 30;
        buffer[14] = 2;
        buffer[15..21].copy_from_slice(&[1, 2, 3, 4, 5, 6]);

        let state = parse_state(&buffer).unwrap();
        assert_eq!(state.mode, 2);
        assert_eq!(state.brightness, 80);
        assert_eq!(state.speed, 30);
        assert_eq!(state.colors, vec![Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)]);

        buffer[14] = 0;
        assert!(parse_state(&buffer).is_none());
    }

    #[test]
    fn recognises_busy_and_asleep_packets() {
        assert!(is_not_ready(&not_ready()));
        assert!(!is_asleep(&not_ready()));
        assert!(is_asleep(&reply(&[
            0x00, 0xA4, 0x00, 0x02, 0x1D, 0x02, 0x80, 0x02
        ])));
        assert!(!is_asleep(&reply(&[0])));
    }

    #[test]
    fn set_colors_switches_mode_once_then_writes_each_led() {
        let mut mouse = device(true, CONNECTION_WIRED);
        let colors = [Rgb::new(1, 0, 0), Rgb::new(0, 2, 0), Rgb::new(0, 0, 3)];

        mouse.set_colors(&colors).unwrap();
        mouse.set_colors(&colors).unwrap();

        let sent = &mouse.controller().transport().sent;
        // 3 mode packets + 3 colour packets + 3 colour packets
        assert_eq!(sent.len(), 9);
        for (index, packet) in sent[..3].iter().enumerate() {
            assert_eq!(&packet[4..8], &[0x1D, 0x02, 0x81, 0x01]);
            assert_eq!(packet[8], index as u8);
        }
        for (index, packet) in sent[3..6].iter().enumerate() {
            assert_eq!(&packet[4..8], &[0x1D, 0x02, 0x00, 0x02]);
            assert_eq!(packet[8], index as u8);
            assert_eq!(packet[14], 1);
        }
        assert_eq!(&sent[3][15..18], &[1, 0, 0]);
        assert_eq!(&sent[4][15..18], &[0, 2, 0]);
        assert_eq!(&sent[5][15..18], &[0, 0, 3]);
        assert!(mouse.controller().transport().pauses.is_empty());
    }

    #[test]
    fn static_logo_needs_no_mode_switch() {
        let mut mouse = device(false, CONNECTION_WIRED);

        mouse.set_colors(&[Rgb::WHITE; 3]).unwrap();

        let sent = &mouse.controller().transport().sent;
        assert_eq!(sent.len(), 3);
        assert!(sent.iter().all(|packet| packet[6] == 0x00));
    }

    #[test]
    fn wireless_waits_between_packets() {
        let mut mouse = device(false, CONNECTION_WIRELESS);

        mouse.set_colors(&[Rgb::WHITE; 3]).unwrap();

        let transport = mouse.controller().transport();
        assert!(transport.sent.iter().all(|packet| packet[3] == 2));
        // One pause before each acknowledgement read
        assert_eq!(transport.pauses.len(), 3);
        assert!(transport.pauses.iter().all(|&p| p == PACKET_DELAY));
    }

    #[test]
    fn waits_while_the_device_is_busy() {
        let mut mouse = device(false, CONNECTION_WIRED);
        let transport = &mut mouse.controller.transport;
        transport.replies.push_back(not_ready());
        transport.replies.push_back(not_ready());
        transport.replies.push_back(reply(&[]));

        mouse.set_colors(&[Rgb::WHITE; 3]).unwrap();

        assert_eq!(mouse.controller().transport().sent.len(), 3);
        assert!(mouse.controller().transport().replies.is_empty());
    }

    #[test]
    fn gives_up_on_a_busy_device() {
        let mut mouse = device(false, CONNECTION_WIRED);

        for _ in 0..MAX_ATTEMPTS + 5 {
            mouse.controller.transport.replies.push_back(not_ready());
        }

        let result = mouse.set_colors(&[Rgb::WHITE; 3]);

        assert!(matches!(result, Err(Error::Protocol(_))));
        // The first LED consumed exactly MAX_ATTEMPTS reads
        assert_eq!(mouse.controller().transport().replies.len(), 5);
    }

    #[test]
    fn a_sleeping_mouse_is_an_error() {
        let mut mouse = device(false, CONNECTION_WIRELESS);
        mouse
            .controller
            .transport
            .replies
            .push_back(reply(&[0x00, 0xA4, 0x00, 0x02, 0x1D, 0x02, 0x80, 0x02]));

        assert!(matches!(
            mouse.set_colors(&[Rgb::WHITE; 3]),
            Err(Error::Protocol(_))
        ));
    }

    #[test]
    fn reads_state_for_detection() {
        let mut controller = controller(CONNECTION_WIRED);
        let mut answer = reply(&[0x00, 0x00, 0x00, 0x00, 0x1D, 0x02, 0x80, 0x02]);
        answer[9] = 1;
        answer[10] = 100;
        answer[14] = 1;
        answer[15..18].copy_from_slice(&[9, 8, 7]);
        controller.transport.replies.push_back(answer);

        let state = controller.read_state(2).unwrap().unwrap();

        assert_eq!(state.mode, MODE_STATIC);
        assert_eq!(state.colors, vec![Rgb::new(9, 8, 7)]);
        assert_eq!(controller.transport().sent[0][6], 0x80);
        assert_eq!(controller.transport().sent[0][8], 2);
    }

    #[test]
    fn wrong_colour_count_is_refused() {
        let mut mouse = device(false, CONNECTION_WIRED);
        assert!(mouse.set_colors(&[Rgb::WHITE; 2]).is_err());
        assert!(mouse.controller().transport().sent.is_empty());
    }

    /// Runs mode `choice` on a wired mouse that already shows Static and
    /// returns the packets sent.
    fn run_mode(choice: ModeChoice, colors: &[Rgb]) -> Vec<Vec<u8>> {
        let mut mouse = device(false, CONNECTION_WIRED);
        let modes = mouse.modes();
        let index = find_mode(&modes, &choice.name).unwrap();
        let settings = modes[index].settings(&choice);

        mouse.set_mode(index, &settings, colors).unwrap();
        mouse.controller().transport().sent.clone()
    }

    const LEDS: [Rgb; 3] = [Rgb::new(1, 2, 3), Rgb::new(4, 5, 6), Rgb::new(7, 8, 9)];

    #[test]
    fn mode_list_matches_openrgb() {
        let modes = mouse_modes();

        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));

        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            ["Static", "Breathing", "Spectrum Cycle", "Pulse", "Trigger"]
        );
        let values: Vec<u32> = modes.iter().map(|mode| mode.value).collect();
        assert_eq!(values, [1, 2, 3, 4, 6]);
        assert!(modes.iter().all(|mode| mode.saves_automatically()));
        assert!(modes.iter().all(|mode| mode.has_brightness()));
        assert!(modes
            .iter()
            .all(|mode| (mode.brightness_min, mode.brightness_max) == (0, 100)));
        assert!(modes.iter().all(|mode| mode.defaults.brightness == 100));

        assert_eq!(modes[0].color_modes(), [ColorMode::PerLed]);
        assert_eq!((modes[0].colors_min, modes[0].colors_max), (1, 1));
        assert!(!modes[0].has_speed());
        assert_eq!(
            modes[1].defaults.colors,
            vec![Rgb::new(0, 128, 0), Rgb::new(0, 0, 255)]
        );
        assert_eq!((modes[1].speed_min, modes[1].speed_max), (0, 100));
        assert_eq!(modes[1].defaults.speed, 100);
        assert_eq!(modes[2].color_modes(), [ColorMode::None]);
        assert_eq!(modes[2].defaults.colors, SPECTRUM);
        assert_eq!((modes[3].colors_min, modes[3].colors_max), (2, 7));
        assert_eq!(modes[3].defaults.colors, SPECTRUM);
        assert!(!modes[4].has_speed());
        assert_eq!((modes[4].colors_min, modes[4].colors_max), (7, 7));
        assert!(modes.iter().all(|mode| mode.directions().is_empty()));
        assert!(device(false, CONNECTION_WIRED).zone_modes(0).is_empty());
    }

    #[test]
    fn static_mode_packets() {
        let sent = run_mode(
            ModeChoice {
                brightness: Some(60),
                ..ModeChoice::new("Static")
            },
            &LEDS,
        );

        // 3 mode packets, SetAllLeds with the 3 colours, DeviceUpdateLEDs
        assert_eq!(sent.len(), 9);
        for (index, packet) in sent[..3].iter().enumerate() {
            assert_eq!(
                &packet[..10],
                &[0, 0, 0, 0, 0x1D, 0x02, 0x81, 0x01, index as u8, 1]
            );
        }
        for (index, packet) in sent[3..6].iter().enumerate() {
            assert_eq!(&packet[..8], &[0, 0, 0, 0, 0x1D, 0x02, 0x00, 0x02]);
            assert_eq!((packet[8], packet[9]), (index as u8, 1));
            // Brightness 60, no speed in Static mode, all three colours
            assert_eq!((packet[10], packet[11], packet[14]), (60, 0, 3));
            assert_eq!(&packet[15..24], &[1, 2, 3, 4, 5, 6, 7, 8, 9]);
            assert!(packet[24..].iter().all(|&b| b == 0));
        }
        for (index, packet) in sent[6..].iter().enumerate() {
            assert_eq!((packet[8], packet[9], packet[10]), (index as u8, 1, 60));
            assert_eq!(packet[14], 1);
            assert_eq!(
                &packet[15..18],
                &[LEDS[index].r, LEDS[index].g, LEDS[index].b]
            );
            assert!(packet[18..].iter().all(|&b| b == 0));
        }
    }

    #[test]
    fn breathing_activates_every_led() {
        let sent = run_mode(
            ModeChoice {
                speed: Some(40),
                brightness: Some(70),
                colors: Some(vec![Rgb::new(10, 20, 30), Rgb::new(40, 50, 60)]),
                ..ModeChoice::new("Breathing")
            },
            &LEDS,
        );

        // 3 mode packets, then two identical colour packets per LED
        assert_eq!(sent.len(), 9);
        assert!(sent[..3].iter().all(|packet| packet[9] == 2));
        for led in 0..3 {
            let plain = &sent[3 + led * 2];
            let activate = &sent[4 + led * 2];

            assert_eq!(plain[1], 0x00);
            assert_eq!(activate[1], 0xA1);
            assert_eq!(&plain[2..], &activate[2..]);
            assert_eq!(
                (plain[8], plain[9], plain[10], plain[11]),
                (led as u8, 2, 70, 40)
            );
            assert_eq!(plain[14], 2);
            assert_eq!(&plain[15..21], &[10, 20, 30, 40, 50, 60]);
        }
    }

    #[test]
    fn spectrum_cycle_sends_its_seven_colours() {
        let sent = run_mode(ModeChoice::new("Spectrum Cycle"), &LEDS);

        assert_eq!(sent.len(), 6);
        for (index, packet) in sent[3..].iter().enumerate() {
            assert_eq!(
                (packet[8], packet[9], packet[10], packet[11]),
                (index as u8, 3, 100, 100)
            );
            assert_eq!(packet[14], 7);
            assert_eq!(&packet[15..18], &[255, 0, 0]);
            assert_eq!(&packet[18..21], &[255, 255, 0]);
            assert_eq!(&packet[21..24], &[0, 128, 0]);
            assert_eq!(&packet[33..36], &[255, 255, 255]);
        }
    }

    #[test]
    fn pulse_and_trigger_use_their_own_colours() {
        let sent = run_mode(
            ModeChoice {
                speed: Some(25),
                colors: Some(vec![
                    Rgb::new(1, 1, 1),
                    Rgb::new(2, 2, 2),
                    Rgb::new(3, 3, 3),
                ]),
                ..ModeChoice::new("Pulse")
            },
            &LEDS,
        );

        assert_eq!(sent.len(), 6);
        assert!(sent[..3].iter().all(|packet| packet[9] == 4));
        assert_eq!((sent[3][9], sent[3][10], sent[3][11]), (4, 100, 25));
        assert_eq!(sent[3][14], 3);
        assert_eq!(&sent[3][15..24], &[1, 1, 1, 2, 2, 2, 3, 3, 3]);

        // Trigger has no speed: the byte stays 0
        let sent = run_mode(
            ModeChoice {
                speed: Some(25),
                ..ModeChoice::new("Trigger")
            },
            &[],
        );

        assert_eq!(sent.len(), 6);
        assert!(sent[..3].iter().all(|packet| packet[9] == 6));
        assert_eq!((sent[3][9], sent[3][10], sent[3][11]), (6, 100, 0));
        assert_eq!(sent[3][14], 7);
    }

    #[test]
    fn wireless_mode_packets_carry_the_connection_type() {
        let mut mouse = device(false, CONNECTION_WIRELESS);
        let modes = mouse.modes();

        mouse
            .set_mode(
                2,
                &modes[2].settings(&ModeChoice::new("Spectrum Cycle")),
                &LEDS,
            )
            .unwrap();

        let transport = mouse.controller().transport();
        // The mode packets have a 0 there, as in OpenRGB; the colour packets
        // use the connection type
        assert!(transport.sent[..3].iter().all(|packet| packet[3] == 0));
        assert!(transport.sent[3..].iter().all(|packet| packet[3] == 2));
        assert!(!transport.pauses.is_empty());
    }

    #[test]
    fn set_colors_switches_back_after_an_effect() {
        let mut mouse = device(false, CONNECTION_WIRED);
        let modes = mouse.modes();

        mouse
            .set_mode(1, &modes[1].settings(&ModeChoice::new("Breathing")), &LEDS)
            .unwrap();
        mouse.controller.transport.sent.clear();
        mouse.set_colors(&LEDS).unwrap();

        // Mode switch for the three LEDs, then the colours
        let sent = &mouse.controller().transport().sent;
        assert_eq!(sent.len(), 6);
        assert!(sent[..3].iter().all(|packet| packet[6] == 0x81));

        // Static mode needs no switch afterwards
        mouse.controller.transport.sent.clear();
        mouse
            .set_mode(0, &modes[0].settings(&ModeChoice::new("Static")), &LEDS)
            .unwrap();
        mouse.controller.transport.sent.clear();
        mouse.set_colors(&LEDS).unwrap();
        assert_eq!(mouse.controller().transport().sent.len(), 3);
    }

    /// After any effect `set_colors` switches the three LEDs back to Static
    /// first and then writes the colours: the same traffic as on a fresh
    /// device that found the logo LED outside Static mode.
    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let mut fresh = device(true, CONNECTION_WIRED);
        fresh.set_colors(&LEDS).unwrap();
        let expected = fresh.controller().transport().sent.clone();
        assert_eq!(expected.len(), 6);
        assert!(expected[..3].iter().all(|packet| packet[6] == 0x81));
        assert!(expected[..3].iter().all(|packet| packet[9] == MODE_STATIC));

        for (index, mode) in mouse_modes().iter().enumerate() {
            if mode.value == u32::from(MODE_STATIC) {
                continue;
            }

            let mut mouse = device(false, CONNECTION_WIRED);
            mouse.set_mode(index, &mode.defaults, &LEDS).unwrap();
            mouse.controller.transport.sent.clear();
            mouse.set_colors(&LEDS).unwrap();

            assert_eq!(
                mouse.controller().transport().sent,
                expected,
                "{} must be ended by the next colour write",
                mode.name
            );
        }
    }

    #[test]
    fn static_mode_needs_three_colours() {
        let mut mouse = device(false, CONNECTION_WIRED);
        let modes = mouse.modes();

        assert!(mouse
            .set_mode(
                0,
                &modes[0].settings(&ModeChoice::new("Static")),
                &LEDS[..2]
            )
            .is_err());
        assert!(mouse.set_mode(5, &ModeSettings::default(), &LEDS).is_err());
        assert!(mouse.controller().transport().sent.is_empty());
    }

    #[test]
    fn a_sleeping_mouse_fails_an_effect() {
        let mut mouse = device(false, CONNECTION_WIRELESS);
        let modes = mouse.modes();
        // The mode packets read, then the first colour packet reads "asleep"
        for _ in 0..3 {
            mouse.controller.transport.replies.push_back(reply(&[]));
        }
        mouse
            .controller
            .transport
            .replies
            .push_back(reply(&[0x00, 0xA4, 0x00, 0x02, 0x1D, 0x02, 0x80, 0x02]));

        assert!(matches!(
            mouse.set_mode(3, &modes[3].settings(&ModeChoice::new("Pulse")), &LEDS),
            Err(Error::Protocol(_))
        ));
    }

    fn node(pid: u16, interface: u8, page: u16, usage: u16) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw5"),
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
            usages: vec![HidUsage { page, usage }],
        }
    }

    #[test]
    fn detector_matches_the_two_registrations() {
        assert!(is_supported(&node(0x2420, 2, 0xFFFF, 0)));
        assert!(is_supported(&node(0x2402, 2, 0xFFFF, 0)));
        assert!(!is_supported(&node(0x2420, 1, 0xFFFF, 0)));
        assert!(!is_supported(&node(0x2420, 2, 0xFFFF, 1)));
        assert!(!is_supported(&node(0x2422, 2, 0xFFFF, 0)));
        assert_eq!(REGISTRATIONS.len(), 2);
    }
}
