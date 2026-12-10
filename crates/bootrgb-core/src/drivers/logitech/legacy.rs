//! OpenRGB's fixed-protocol Logitech controllers: G213 keyboard,
//! G Lightsync mice (G203 Prodigy, G303, G403 HERO, G Pro, G Pro HERO),
//! G203 Lightsync, G600, G933 headset and the X56 HOTAS. Each uses
//! hard-coded HID++ feature indices or vendor reports; detection only
//! matches the HID registration (no request is sent, like OpenRGB).

use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

use super::hidpp::{write_and_read, Link};
use super::LOGITECH_VID;

const X56_VID: u16 = 0x0738;

/// OpenRGB `LOGITECH_READ_TIMEOUT` and friends; the legacy controllers
/// block on `hid_read`, bounded here.
const READ_TIMEOUT: Duration = Duration::from_millis(300);
const G203L_READ_TIMEOUT: Duration = Duration::from_millis(10);
const G933_READ_TIMEOUT: Duration = Duration::from_millis(20);

/// The fixed protocols.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Protocol {
    /// `LogitechG213Controller`.
    G213,
    /// `LogitechGLightsyncController` (device index 0xFF, feature index
    /// 0x0E, function byte 0x3A or 0x3C).
    GLightsync { two_zones: bool, function: u8 },
    /// `LogitechG203LController`.
    G203L,
    /// `LogitechG600Controller`.
    G600,
    /// `LogitechG933Controller`.
    G933,
    /// `LogitechX56Controller`.
    X56,
}

/// One OpenRGB registration of a fixed-protocol device.
pub struct Registration {
    pub driver: &'static str,
    pub name: &'static str,
    pub vendor_id: u16,
    pub product_id: u16,
    pub interface: u8,
    pub usage_page: u16,
    /// `None` for `REGISTER_HID_DETECTOR_IP`.
    pub usage: Option<u16>,
    pub protocol: Protocol,
    pub kind: DeviceKind,
    pub description: &'static str,
}

#[allow(clippy::too_many_arguments)]
const fn reg(
    driver: &'static str,
    name: &'static str,
    vendor_id: u16,
    product_id: u16,
    interface: u8,
    usage_page: u16,
    usage: Option<u16>,
    protocol: Protocol,
    kind: DeviceKind,
    description: &'static str,
) -> Registration {
    Registration {
        driver,
        name,
        vendor_id,
        product_id,
        interface,
        usage_page,
        usage,
        protocol,
        kind,
        description,
    }
}

pub const DRIVER_G213: &str = "logitech_g213";
pub const DRIVER_GLIGHTSYNC: &str = "logitech_glightsync";
pub const DRIVER_G203L: &str = "logitech_g203l";
pub const DRIVER_G600: &str = "logitech_g600";
pub const DRIVER_G933: &str = "logitech_g933";
pub const DRIVER_X56: &str = "logitech_x56";

const ONE_ZONE: Protocol = Protocol::GLightsync {
    two_zones: false,
    function: 0x3A,
};
const TWO_ZONES: Protocol = Protocol::GLightsync {
    two_zones: true,
    function: 0x3A,
};
const GPRO: Protocol = Protocol::GLightsync {
    two_zones: false,
    function: 0x3C,
};

/// Every fixed-protocol registration of `LogitechControllerDetect.cpp`.
pub const REGISTRATIONS: [Registration; 14] = [
    reg(
        DRIVER_G213,
        "Logitech G213",
        LOGITECH_VID,
        0xC336,
        1,
        0xFF43,
        Some(0x0602),
        Protocol::G213,
        DeviceKind::Keyboard,
        "Logitech G213 Keyboard Device",
    ),
    reg(
        DRIVER_GLIGHTSYNC,
        "Logitech G203 Prodigy",
        LOGITECH_VID,
        0xC084,
        1,
        0xFF00,
        None,
        ONE_ZONE,
        DeviceKind::Mouse,
        "Logitech G Lightsync Mouse Single Zone",
    ),
    reg(
        DRIVER_G203L,
        "Logitech G203 Lightsync",
        LOGITECH_VID,
        0xC092,
        1,
        0xFF00,
        Some(2),
        Protocol::G203L,
        DeviceKind::Mouse,
        "Logitech Mouse Device",
    ),
    reg(
        DRIVER_G203L,
        "Logitech G203 Lightsync",
        LOGITECH_VID,
        0xC09D,
        1,
        0xFF00,
        Some(2),
        Protocol::G203L,
        DeviceKind::Mouse,
        "Logitech Mouse Device",
    ),
    reg(
        DRIVER_GLIGHTSYNC,
        "Logitech G303 Daedalus Apex",
        LOGITECH_VID,
        0xC080,
        1,
        0xFF00,
        None,
        TWO_ZONES,
        DeviceKind::Mouse,
        "Logitech G Lightsync Mouse",
    ),
    reg(
        DRIVER_GLIGHTSYNC,
        "Logitech G403 HERO",
        LOGITECH_VID,
        0xC08F,
        1,
        0xFF00,
        None,
        TWO_ZONES,
        DeviceKind::Mouse,
        "Logitech G Lightsync Mouse",
    ),
    reg(
        DRIVER_G600,
        "Logitech G600 Gaming Mouse",
        LOGITECH_VID,
        0xC24A,
        1,
        0xFF80,
        None,
        Protocol::G600,
        DeviceKind::Mouse,
        "Logitech Mouse Device",
    ),
    reg(
        DRIVER_GLIGHTSYNC,
        "Logitech G Pro Gaming Mouse",
        LOGITECH_VID,
        0xC085,
        1,
        0xFF00,
        None,
        GPRO,
        DeviceKind::Mouse,
        "Logitech G Lightsync Mouse Single Zone",
    ),
    reg(
        DRIVER_GLIGHTSYNC,
        "Logitech G Pro HERO Gaming Mouse",
        LOGITECH_VID,
        0xC08C,
        1,
        0xFF00,
        None,
        GPRO,
        DeviceKind::Mouse,
        "Logitech G Lightsync Mouse Single Zone",
    ),
    reg(
        DRIVER_G933,
        "Logitech G933 Lightsync Headset",
        LOGITECH_VID,
        0x0A5B,
        3,
        0xFF43,
        Some(514),
        Protocol::G933,
        DeviceKind::Headset,
        "Logitech G933 Lightsync Headset",
    ),
    reg(
        DRIVER_X56,
        "Logitech X56 Rhino Hotas Joystick",
        X56_VID,
        0x2221,
        2,
        0xFF00,
        Some(1),
        Protocol::X56,
        DeviceKind::Other,
        "Logitech X56 Device",
    ),
    reg(
        DRIVER_X56,
        "Logitech X56 Rhino Hotas Throttle",
        X56_VID,
        0xA221,
        2,
        0xFF00,
        Some(1),
        Protocol::X56,
        DeviceKind::Other,
        "Logitech X56 Device",
    ),
    reg(
        DRIVER_X56,
        "Logitech X56 Rhino Hotas Joystick",
        X56_VID,
        0x2221,
        2,
        0xFF00,
        Some(3),
        Protocol::X56,
        DeviceKind::Other,
        "Logitech X56 Device",
    ),
    reg(
        DRIVER_X56,
        "Logitech X56 Rhino Hotas Throttle",
        X56_VID,
        0xA221,
        2,
        0xFF00,
        Some(3),
        Protocol::X56,
        DeviceKind::Other,
        "Logitech X56 Device",
    ),
];

impl Registration {
    pub fn matches(&self, info: &HidDeviceInfo) -> bool {
        if !info.matches(self.vendor_id, self.product_id)
            || info.interface_number != Some(self.interface)
        {
            return false;
        }

        match (self.protocol, self.usage) {
            // OpenRGB opens the usage-1 and usage-2 collections; on Linux
            // both live on the one node
            (Protocol::GLightsync { .. }, _) => {
                info.has_usage(self.usage_page, 1) && info.has_usage(self.usage_page, 2)
            }
            (_, Some(usage)) => info.has_usage(self.usage_page, usage),
            (_, None) => info.has_usage_page(self.usage_page),
        }
    }
}

/// Zones and LED values of a protocol, OpenRGB `SetupZones`.
pub fn zones(protocol: Protocol) -> Vec<ZoneInfo> {
    match protocol {
        Protocol::G213 => vec![ZoneInfo::fixed("Keyboard", 5)],
        Protocol::GLightsync {
            two_zones: true, ..
        } => vec![ZoneInfo::fixed("DPI", 1), ZoneInfo::fixed("Logo", 1)],
        Protocol::GLightsync { .. } => vec![ZoneInfo::fixed("Logo", 1)],
        Protocol::G203L => vec![ZoneInfo::fixed("Mouse Zone", 3)],
        Protocol::G600 => vec![ZoneInfo::fixed("Side Lights", 1)],
        Protocol::G933 => vec![ZoneInfo::fixed("Logo", 1), ZoneInfo::fixed("LED Strip", 1)],
        Protocol::X56 => vec![ZoneInfo::fixed("X56", 1)],
    }
}

/// G213 Direct: `[0x11, 0xFF, 0x0C, 0x3A, zone, 0x01, R, G, B, 0x02]` per
/// area (zones 1-5: left, middle, right, arrows/home keys, numpad).
pub fn g213_direct(zone: u8, color: Rgb) -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..10].copy_from_slice(&[
        0x11, 0xFF, 0x0C, 0x3A, zone, 0x01, color.r, color.g, color.b, 0x02,
    ]);
    report
}

/// G Lightsync `SetDirectMode(true)`: short report on the usage-1
/// collection.
pub fn glightsync_direct_mode() -> [u8; 7] {
    [0x10, 0xFF, 0x0E, 0x8A, 0x01, 0x01, 0x00]
}

/// G Lightsync `UpdateMouseLED` with the Static mode Direct is sent as.
pub fn glightsync_static(function: u8, zone: u8, color: Rgb) -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..10].copy_from_slice(&[
        0x11, 0xFF, 0x0E, function, zone, 0x01, color.r, color.g, color.b, 0x02,
    ]);
    report
}

/// G203 Lightsync "enable software control" (sent by OpenRGB's
/// constructor; here before the first frame).
pub fn g203l_software_control() -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..7].copy_from_slice(&[0x11, 0xFF, 0x0E, 0x50, 0x01, 0x03, 0x07]);
    report
}

/// G203 Lightsync `SetDevice`: the three LEDs in one report.
pub fn g203l_frame(colors: &[Rgb; 3]) -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..4].copy_from_slice(&[0x11, 0xFF, 0x12, 0x10]);

    for (index, color) in colors.iter().enumerate() {
        let base = 4 + index * 4;
        report[base] = index as u8 + 1;
        report[base + 1] = color.r;
        report[base + 2] = color.g;
        report[base + 3] = color.b;
    }

    report[0x10] = 0xFF;
    report
}

/// G203 Lightsync `SendApply`.
pub fn g203l_apply() -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..4].copy_from_slice(&[0x11, 0xFF, 0x12, 0x70]);
    report
}

/// G600 `SetMode` in Direct mode: feature report 0xF1.
pub fn g600_direct(color: Rgb) -> [u8; 8] {
    [0xF1, color.r, color.g, color.b, 0x00, 0x00, 0x00, 0x00]
}

/// G933 `SetDirectMode` (sent by OpenRGB when Direct is selected).
pub fn g933_direct_mode(zone: u8) -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..5].copy_from_slice(&[0x11, 0xFF, 0x04, 0xCA, zone]);
    report
}

/// G933 `SendHeadsetMode` in Direct mode.
pub fn g933_color(zone: u8, color: Rgb) -> [u8; 20] {
    let mut report = [0u8; 20];
    report[..10].copy_from_slice(&[
        0x11, 0xFF, 0x04, 0x3A, zone, 0x01, color.r, color.g, color.b, 0x02,
    ]);
    report
}

/// X56 `SetColor`: brightness then colour, as 64-byte feature reports
/// (Direct brightness 0x64). `Save()` is never sent.
pub fn x56_reports(color: Rgb) -> [[u8; 64]; 2] {
    let mut brightness = [0u8; 64];
    brightness[0] = 0x09;
    brightness[2] = 0x02;
    brightness[3] = 0x64;

    let mut rgb = [0u8; 64];
    rgb[0] = 0x09;
    rgb[2] = 0x03;
    rgb[3] = color.r;
    rgb[4] = color.g;
    rgb[5] = color.b;

    [brightness, rgb]
}

pub struct LegacyDevice<L: Link> {
    info: DeviceInfo,
    link: L,
    protocol: Protocol,
}

impl<L: Link> LegacyDevice<L> {
    pub fn new(info: DeviceInfo, link: L, protocol: Protocol) -> LegacyDevice<L> {
        LegacyDevice {
            info,
            link,
            protocol,
        }
    }

    fn write(&mut self, report: &[u8], timeout: Duration) -> Result<(), Error> {
        write_and_read(&mut self.link, report, timeout)
            .map(|_| ())
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))
    }

    /// G933 `fail_retry_write`: up to three attempts, 1 ms before each.
    fn write_retry(&mut self, report: &[u8]) -> Result<(), Error> {
        let mut last = None;

        for _ in 0..3 {
            thread::sleep(Duration::from_millis(1));

            match self.link.write_report(report) {
                Ok(20) => {
                    thread::sleep(Duration::from_millis(1));
                    let mut buffer = [0u8; 20];
                    let _ = self.link.read_report(&mut buffer, G933_READ_TIMEOUT);
                    return Ok(());
                }
                Ok(_) => {}
                Err(err) => last = Some(err),
            }

            thread::sleep(Duration::from_millis(10));
        }

        Err(match last {
            Some(err) => Error::io(format!("writing to {}", self.info.name), err),
            None => Error::protocol(format!("short write to {}", self.info.name)),
        })
    }

    fn feature(&mut self, report: &[u8]) -> Result<(), Error> {
        self.link
            .send_feature(report)
            .map(|_| ())
            .map_err(|err| Error::io(format!("writing to {}", self.info.name), err))
    }
}

impl<L: Link> Device for LegacyDevice<L> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let expected = self.info.led_count();

        if colors.len() != expected {
            return Err(Error::config(format!(
                "{} takes {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        match self.protocol {
            Protocol::G213 => {
                for (zone, &color) in (1u8..).zip(colors) {
                    self.write(&g213_direct(zone, color), READ_TIMEOUT)?;
                }
            }
            Protocol::GLightsync { function, .. } => {
                self.write(&glightsync_direct_mode(), READ_TIMEOUT)?;

                for (zone, &color) in (0u8..).zip(colors) {
                    self.write(&glightsync_static(function, zone, color), READ_TIMEOUT)?;
                }
            }
            Protocol::G203L => {
                let frame = [colors[0], colors[1], colors[2]];
                self.write(&g203l_software_control(), G203L_READ_TIMEOUT)?;

                // OpenRGB sends the frame twice ("workaround for colour lag")
                for _ in 0..2 {
                    self.write(&g203l_frame(&frame), G203L_READ_TIMEOUT)?;
                    self.write(&g203l_apply(), G203L_READ_TIMEOUT)?;
                }
            }
            Protocol::G600 => self.feature(&g600_direct(colors[0]))?,
            Protocol::G933 => {
                for (zone, &color) in (0u8..).zip(colors) {
                    self.write_retry(&g933_direct_mode(zone))?;
                    self.write_retry(&g933_color(zone, color))?;
                }
            }
            Protocol::X56 => {
                for report in x56_reports(colors[0]) {
                    self.feature(&report)?;
                }
            }
        }

        Ok(())
    }
}

/// One driver per family.
pub struct LegacyDriver {
    pub name: &'static str,
}

impl Driver for LegacyDriver {
    fn name(&self) -> &'static str {
        self.name
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let mut found: Vec<(HidDeviceInfo, &'static Registration)> = Vec::new();

        for info in ctx.hid_devices() {
            if let Some(registration) = REGISTRATIONS
                .iter()
                .find(|registration| registration.driver == self.name && registration.matches(info))
            {
                found.push((info.clone(), registration));
            }
        }

        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for (node, registration) in found {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let link = match node.open() {
                Ok(link) => link,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            let info = DeviceInfo {
                id: node.stable_id(),
                name: registration
                    .name
                    .strip_prefix("Logitech ")
                    .unwrap_or(registration.name)
                    .to_string(),
                vendor: "Logitech".to_string(),
                kind: registration.kind,
                location: node.location(),
                driver: self.name.to_string(),
                zones: zones(registration.protocol),
            };

            devices.push(Box::new(LegacyDevice::new(
                info,
                link,
                registration.protocol,
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(self.name, controller, &hid::enumerate())
    }
}

fn import_with(
    driver: &str,
    controller: &OpenRgbController,
    nodes: &[HidDeviceInfo],
) -> Option<DeviceConfig> {
    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| node.path.as_os_str() == path)?;
    let registration = REGISTRATIONS.iter().find(|registration| {
        registration.driver == driver
            && registration.description == controller.description
            && registration.matches(node)
    })?;
    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    let name = registration
        .name
        .strip_prefix("Logitech ")
        .unwrap_or(registration.name);

    Some(DeviceConfig::new(node.stable_id(), name, colors))
}

#[cfg(test)]
mod tests {
    use super::super::hidpp::fake::FakeLink;
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use std::path::PathBuf;

    fn node(vid: u16, pid: u16, interface: u8, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw4"),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: vid,
            product_id: pid,
            interface_number: Some(interface),
            serial: "ABC".to_string(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    fn registration_for(info: &HidDeviceInfo) -> Option<&'static Registration> {
        REGISTRATIONS
            .iter()
            .find(|registration| registration.matches(info))
    }

    #[test]
    fn matches_openrgb_registrations() {
        let g213 = node(
            LOGITECH_VID,
            0xC336,
            1,
            &[(0xFF43, 0x0602), (0xFF43, 0x0604)],
        );
        assert_eq!(registration_for(&g213).map(|r| r.driver), Some(DRIVER_G213));

        let g203 = node(LOGITECH_VID, 0xC084, 1, &[(0xFF00, 1), (0xFF00, 2)]);
        assert_eq!(registration_for(&g203).map(|r| r.protocol), Some(ONE_ZONE));

        let g203_one_usage = node(LOGITECH_VID, 0xC084, 1, &[(0xFF00, 1)]);
        assert!(registration_for(&g203_one_usage).is_none());

        let x56 = node(X56_VID, 0xA221, 2, &[(0xFF00, 3)]);
        assert_eq!(registration_for(&x56).map(|r| r.driver), Some(DRIVER_X56));

        let wrong_interface = node(LOGITECH_VID, 0x0A5B, 1, &[(0xFF43, 514)]);
        assert!(registration_for(&wrong_interface).is_none());
    }

    #[test]
    fn builds_reports() {
        let color = Rgb::new(0x11, 0x22, 0x33);

        assert_eq!(
            g213_direct(3, color)[..10],
            [0x11, 0xFF, 0x0C, 0x3A, 3, 1, 0x11, 0x22, 0x33, 2]
        );
        assert_eq!(glightsync_static(0x3C, 0, color)[3], 0x3C);
        assert_eq!(g600_direct(color), [0xF1, 0x11, 0x22, 0x33, 0, 0, 0, 0]);

        let frame = g203l_frame(&[color, Rgb::BLACK, Rgb::WHITE]);
        assert_eq!(
            frame[4..16],
            [1, 0x11, 0x22, 0x33, 2, 0, 0, 0, 3, 255, 255, 255]
        );
        assert_eq!(frame[16], 0xFF);

        let [brightness, rgb] = x56_reports(color);
        assert_eq!(brightness[..4], [0x09, 0, 0x02, 0x64]);
        assert_eq!(rgb[..6], [0x09, 0, 0x03, 0x11, 0x22, 0x33]);
    }

    #[test]
    fn writes_g933_and_glightsync_frames() {
        let link = FakeLink::new(Box::new(|_| vec![vec![0x11; 20]]));
        let written = link.written.clone();
        let info = DeviceInfo {
            id: "x".to_string(),
            name: "G933".to_string(),
            vendor: "Logitech".to_string(),
            kind: DeviceKind::Headset,
            location: String::new(),
            driver: DRIVER_G933.to_string(),
            zones: zones(Protocol::G933),
        };
        let mut device = LegacyDevice::new(info, link, Protocol::G933);
        device.set_colors(&[Rgb::WHITE, Rgb::BLACK]).unwrap();

        let written = written.lock().unwrap();
        assert_eq!(written.len(), 4);
        assert_eq!(written[0][3], 0xCA);
        assert_eq!(written[3][..6], [0x11, 0xFF, 0x04, 0x3A, 1, 1]);

        let link = FakeLink::silent();
        let written = link.written.clone();
        let info = DeviceInfo {
            id: "y".to_string(),
            name: "G303".to_string(),
            vendor: "Logitech".to_string(),
            kind: DeviceKind::Mouse,
            location: String::new(),
            driver: DRIVER_GLIGHTSYNC.to_string(),
            zones: zones(TWO_ZONES),
        };
        let mut device = LegacyDevice::new(info, link, TWO_ZONES);
        device.set_colors(&[Rgb::WHITE, Rgb::BLACK]).unwrap();

        let written = written.lock().unwrap();
        assert_eq!(written[0], glightsync_direct_mode().to_vec());
        assert_eq!(written[2][4], 1);
    }

    #[test]
    fn imports_by_description_and_node() {
        let nodes = vec![node(LOGITECH_VID, 0xC336, 1, &[(0xFF43, 0x0602)])];
        let controller = OpenRgbController {
            name: "Logitech G213".to_string(),
            vendor: "Logitech".to_string(),
            description: "Logitech G213 Keyboard Device".to_string(),
            version: String::new(),
            serial: String::new(),
            location: "HID: /dev/hidraw4".to_string(),
            device_type: 0,
            active_mode: None,
            modes: Vec::new(),
            zones: Vec::new(),
            colors: vec![Rgb::WHITE; 5],
        };

        let config = import_with(DRIVER_G213, &controller, &nodes).unwrap();
        assert_eq!(config.id, "hid:046d:c336:ABC");
        assert_eq!(config.name, "G213");
        assert!(import_with(DRIVER_G600, &controller, &nodes).is_none());
    }
}
