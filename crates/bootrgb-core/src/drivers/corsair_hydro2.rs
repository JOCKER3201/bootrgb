// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Corsair H100i v2 AIO cooler (pump head LED) over raw USB.
//!
//! Ported from OpenRGB release 1.1, `Controllers/CorsairHydro2Controller`
//! (Tim Demand; GPL-2.0-or-later). OpenRGB uses libusb; this driver reaches
//! the device through usbfs ([`super::usbfs_access`]).
//!
//! # Detection
//!
//! OpenRGB `REGISTER_DETECTOR` with `libusb_open_device_with_vid_pid`: the
//! first USB device 1B1C:0C09 (one cooler). Detection only lists devices
//! through sysfs and opens nothing, so it is the same in a dry run.
//! OpenRGB's detector then unbinds a kernel driver from interface 0,
//! claims it, and the controller constructor resets the device and sends
//! the init control transfers; all of that happens here at the first
//! [`Device::set_colors`] of the device, never during detection.
//!
//! # Protocol
//!
//! Init (also repeated when the device stops answering, "reinitialization
//! after sleep"): reset the device, then the vendor control transfers
//! (`0x40`, request, value, index 0, no data) `0 / 0xFFFF`, `2 / 2`,
//! `1 / 2`, `4 / 2`; errors of these transfers are ignored like in OpenRGB.
//!
//! Colour: a 19-byte packet on bulk endpoint 0x02 (1000 ms)
//!
//! ```text
//! 10 <r> <g> <b> 00 FF FF FF FF FF 00 0A 05 <enable> 00 00 00 00 01
//! ```
//!
//! with `enable` 0 for black and 1 otherwise (the LED does not go dark
//! with 00 00 00 alone), then a 32-byte read from bulk endpoint 0x82. If
//! the answer is not 32 bytes the device is re-initialised and the packet
//! is sent once more (OpenRGB only re-initialises). The pump head has one
//! LED. Nothing is saved.
//!
//! # Modes
//!
//! OpenRGB has a single "Direct" mode (value 0, per-LED colours) and its
//! `DeviceUpdateMode` is empty; [`Device::set_mode`] sends the colour like
//! [`Device::set_colors`], as the porting rules ask for "Direct". No
//! hardware effects, no zone modes.

use std::io;
use std::time::Duration;

use super::usbfs_access::{self as usb, TransferKind, UsbDevice, UsbDeviceInfo};
use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const VENDOR_ID: u16 = 0x1B1C;
const PRODUCT_ID: u16 = 0x0C09;

const NAME: &str = "Corsair H100i v2";

const INTERFACE: u8 = 0;
const ENDPOINT_OUT: u8 = 0x02;
const ENDPOINT_IN: u8 = 0x82;
const TRANSFER_TIMEOUT: Duration = Duration::from_millis(1000);
/// OpenRGB passes 0 (no timeout) for the init control transfers; a bound
/// keeps a dead device from blocking the boot service.
const CONTROL_TIMEOUT: Duration = Duration::from_millis(1000);

const REQUEST_TYPE_VENDOR_OUT: u8 = 0x40;
/// `(request, value)` of the init control transfers, index 0.
const INIT_TRANSFERS: [(u8, u16); 4] = [(0, 0xFFFF), (2, 0x0002), (1, 0x0002), (4, 0x0002)];

const PACKET_LENGTH: usize = 19;
const ANSWER_LENGTH: usize = 32;

/// OpenRGB `SetLED`. The source names the green and blue variables the
/// other way round and swaps them again when writing, so the bytes are R,
/// G, B.
fn color_packet(color: Rgb) -> [u8; PACKET_LENGTH] {
    let enable = u8::from(color.r != 0 || color.g != 0 || color.b != 0);

    [
        0x10, color.r, color.g, color.b, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x0A, 0x05,
        enable, 0x00, 0x00, 0x00, 0x00, 0x01,
    ]
}

/// What the driver needs of the USB device.
trait Usb {
    /// Unbinds the kernel driver and claims the interface.
    fn open_interface(&mut self) -> io::Result<()>;
    fn reset(&mut self) -> io::Result<()>;
    fn control_out(&mut self, request: u8, value: u16) -> io::Result<()>;
    fn bulk_out(&mut self, packet: &[u8]) -> io::Result<usize>;
    fn bulk_in(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
}

struct Port {
    device: UsbDevice,
}

impl Usb for Port {
    fn open_interface(&mut self) -> io::Result<()> {
        self.device.detach_kernel_driver(INTERFACE)?;
        self.device.claim_interface(INTERFACE)
    }

    fn reset(&mut self) -> io::Result<()> {
        self.device.reset()
    }

    fn control_out(&mut self, request: u8, value: u16) -> io::Result<()> {
        self.device
            .control_out(
                REQUEST_TYPE_VENDOR_OUT,
                request,
                value,
                0,
                &[],
                CONTROL_TIMEOUT,
            )
            .map(|_| ())
    }

    fn bulk_out(&mut self, packet: &[u8]) -> io::Result<usize> {
        let mut data = packet.to_vec();
        self.device.transfer(
            TransferKind::Bulk,
            ENDPOINT_OUT,
            &mut data,
            TRANSFER_TIMEOUT,
        )
    }

    fn bulk_in(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.device
            .transfer(TransferKind::Bulk, ENDPOINT_IN, buffer, TRANSFER_TIMEOUT)
    }
}

/// OpenRGB `SendInit`: reset, then the four control transfers. The reset
/// error is returned; the transfers' errors are ignored like in OpenRGB.
fn send_init(usb: &mut dyn Usb) -> io::Result<()> {
    let reset = usb.reset();

    for (request, value) in INIT_TRANSFERS {
        let _ = usb.control_out(request, value);
    }

    reset
}

/// One colour packet and its answer. `Ok(true)` when the 32-byte answer
/// arrived.
fn exchange(usb: &mut dyn Usb, packet: &[u8]) -> io::Result<bool> {
    usb.bulk_out(packet)?;

    let mut answer = [0u8; ANSWER_LENGTH];
    let received = match usb.bulk_in(&mut answer) {
        Ok(received) => received,
        Err(err) if err.kind() == io::ErrorKind::TimedOut => 0,
        Err(err) => return Err(err),
    };

    Ok(received == ANSWER_LENGTH)
}

/// OpenRGB `SetLED` with the retry after a re-initialisation.
fn set_led(usb: &mut dyn Usb, color: Rgb) -> io::Result<()> {
    let packet = color_packet(color);

    if exchange(usb, &packet)? {
        return Ok(());
    }

    // The device did not answer: it probably slept
    send_init(usb)?;

    if exchange(usb, &packet)? {
        Ok(())
    } else {
        Err(io::Error::other("the cooler does not answer"))
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CorsairHydro2)]
}

struct CorsairHydro2;

impl Driver for CorsairHydro2 {
    fn name(&self) -> &'static str {
        "corsair_hydro2"
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        // libusb_open_device_with_vid_pid returns the first match only
        let Some(node) = usb::enumerate()
            .into_iter()
            .find(|node| node.matches(VENDOR_ID, PRODUCT_ID))
        else {
            return Vec::new();
        };

        if !ctx.claim(node.path.display().to_string()) {
            return Vec::new();
        }

        vec![Box::new(Hydro2 {
            info: build_info(&node, self.name()),
            path: node,
            port: None,
        })]
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &usb::enumerate())
    }
}

fn build_info(node: &UsbDeviceInfo, driver: &str) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: NAME.to_string(),
        vendor: "Corsair".to_string(),
        kind: DeviceKind::Cooler,
        location: format!(
            "USB: {:04x}:{:04x} ({})",
            VENDOR_ID,
            PRODUCT_ID,
            node.path.display()
        ),
        driver: driver.to_string(),
        zones: vec![ZoneInfo::fixed("Pump Zone", 1)],
    }
}

/// OpenRGB's location is `USB: 1b1c:0c09`; it names no port, so the first
/// cooler (the one OpenRGB opens) is used.
fn import_with(controller: &OpenRgbController, nodes: &[UsbDeviceInfo]) -> Option<DeviceConfig> {
    if controller.name != NAME {
        return None;
    }

    let node = nodes
        .iter()
        .find(|node| node.matches(VENDOR_ID, PRODUCT_ID))?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(node.stable_id(), NAME, colors))
}

struct Hydro2 {
    info: DeviceInfo,
    path: UsbDeviceInfo,
    /// The device, opened, claimed and initialised at the first colour write.
    port: Option<Port>,
}

impl Hydro2 {
    fn port(&mut self) -> Result<&mut Port, Error> {
        if self.port.is_none() {
            let device = self
                .path
                .open()
                .map_err(|err| Error::io(format!("opening {}", self.path.path.display()), err))?;
            let mut port = Port { device };

            port.open_interface()
                .map_err(|err| Error::io("claiming the cooler's interface", err))?;
            send_init(&mut port).map_err(|err| Error::io("resetting the cooler", err))?;
            // The reset re-enumerates the device; make sure the claim holds
            let _ = port.device.claim_interface(INTERFACE);
            self.port = Some(port);
        }

        self.port
            .as_mut()
            .ok_or_else(|| Error::protocol("the cooler is not open"))
    }
}

impl Device for Hydro2 {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let [color] = colors else {
            return Err(Error::protocol(format!(
                "{NAME} takes one colour, got {}",
                colors.len()
            )));
        };

        let port = self.port()?;
        set_led(port, *color).map_err(|err| Error::io("writing the colour to the cooler", err))
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mode_list()
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!("{NAME} has no mode {index}"))),
        }
    }
}

/// OpenRGB's constructor list: "Direct" only.
fn mode_list() -> Vec<ModeInfo> {
    vec![ModeInfo::new("Direct", 0).with_per_led_colors()]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, ColorMode, ModeFlags};
    use crate::openrgb;
    use std::path::PathBuf;

    #[derive(Debug, PartialEq, Eq)]
    enum Call {
        Reset,
        Control(u8, u16),
        BulkOut(Vec<u8>),
        BulkIn,
    }

    #[derive(Default)]
    struct Fake {
        calls: Vec<Call>,
        /// Lengths the answers have, in order; the last one repeats.
        answers: Vec<usize>,
        reads: usize,
    }

    impl Usb for Fake {
        fn open_interface(&mut self) -> io::Result<()> {
            Ok(())
        }

        fn reset(&mut self) -> io::Result<()> {
            self.calls.push(Call::Reset);
            Ok(())
        }

        fn control_out(&mut self, request: u8, value: u16) -> io::Result<()> {
            self.calls.push(Call::Control(request, value));
            Ok(())
        }

        fn bulk_out(&mut self, packet: &[u8]) -> io::Result<usize> {
            self.calls.push(Call::BulkOut(packet.to_vec()));
            Ok(packet.len())
        }

        fn bulk_in(&mut self, _buffer: &mut [u8]) -> io::Result<usize> {
            self.calls.push(Call::BulkIn);
            let index = self.reads.min(self.answers.len() - 1);
            self.reads += 1;
            Ok(self.answers[index])
        }
    }

    fn node(address: u32) -> UsbDeviceInfo {
        UsbDeviceInfo {
            name: "1-3".to_string(),
            path: PathBuf::from(format!("/dev/bus/usb/001/{address:03}")),
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID,
            bus: 1,
            address,
            serial: String::new(),
            manufacturer: String::new(),
            product: String::new(),
        }
    }

    #[test]
    fn direct_is_the_only_mode() {
        let modes = mode_list();
        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);
    }

    #[test]
    fn packet_is_plain_rgb_with_enable_flag() {
        let packet = color_packet(Rgb::new(0x11, 0x22, 0x33));
        assert_eq!(packet.len(), 19);
        assert_eq!(&packet[..5], &[0x10, 0x11, 0x22, 0x33, 0x00]);
        assert_eq!(
            &packet[5..13],
            &[0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x0A, 0x05]
        );
        assert_eq!(packet[13], 1);
        assert_eq!(&packet[14..], &[0, 0, 0, 0, 1]);

        // Black needs the enable flag cleared
        assert_eq!(color_packet(Rgb::BLACK)[13], 0);
        assert_eq!(color_packet(Rgb::new(0, 0, 1))[13], 1);
    }

    #[test]
    fn init_sequence() {
        let mut fake = Fake::default();
        send_init(&mut fake).unwrap();

        assert_eq!(
            fake.calls,
            [
                Call::Reset,
                Call::Control(0, 0xFFFF),
                Call::Control(2, 2),
                Call::Control(1, 2),
                Call::Control(4, 2),
            ]
        );
    }

    #[test]
    fn answered_packet_is_sent_once() {
        let mut fake = Fake {
            answers: vec![32],
            ..Fake::default()
        };
        set_led(&mut fake, Rgb::WHITE).unwrap();

        assert_eq!(fake.calls.len(), 2);
        assert!(matches!(fake.calls[0], Call::BulkOut(_)));
        assert_eq!(fake.calls[1], Call::BulkIn);
    }

    #[test]
    fn short_answer_reinitialises_and_retries_once() {
        let mut fake = Fake {
            answers: vec![0, 32],
            ..Fake::default()
        };
        set_led(&mut fake, Rgb::WHITE).unwrap();

        // out, in, init (reset + 4 control), out, in
        assert_eq!(fake.calls.len(), 2 + 5 + 2);
        assert_eq!(fake.calls[2], Call::Reset);

        let mut dead = Fake {
            answers: vec![0],
            ..Fake::default()
        };
        assert!(set_led(&mut dead, Rgb::WHITE).is_err());
    }

    #[test]
    fn info_and_import() {
        let info = build_info(&node(7), "corsair_hydro2");
        assert_eq!(info.id, "usb:1b1c:0c09:1-3");
        assert_eq!(info.led_count(), 1);
        assert_eq!(info.kind, DeviceKind::Cooler);

        let profile = r#"{"controllers":[{"name":"Corsair H100i v2","location":"USB: 1b1c:0c09",
            "active_mode":0,"modes":[{"name":"Direct"}],"colors":[255]}]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let config = import_with(&controllers[0], &[node(7), node(9)]).unwrap();

        assert_eq!(config.id, "usb:1b1c:0c09:1-3");
        assert_eq!(config.colors, [Rgb::new(255, 0, 0)]);
        assert!(import_with(&controllers[0], &[]).is_none());
    }
}
