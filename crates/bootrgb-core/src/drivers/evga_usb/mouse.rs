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
//! # Persistence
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
