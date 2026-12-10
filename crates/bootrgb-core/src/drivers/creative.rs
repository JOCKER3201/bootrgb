// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Creative Sound BlasterX G6 (USB DAC / sound card with a lit logo).
//!
//! Ported from OpenRGB 1.1 `Controllers/CreativeController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB):
//! `CreativeSoundBlasterXG6Controller`, its detector and RGB controller.
//!
//! Matching: `REGISTER_HID_DETECTOR_I("Creative SoundBlasterX G6", 0x041E,
//! 0x3256, 4)`: USB interface 4. Opening the node is all detection does; no
//! report is sent.
//!
//! `set_colors` sends OpenRGB's three 64 byte output reports (report id 0,
//! payload from offset 1, every update):
//! 1. `5A 3A 02 06 01`,
//! 2. `5A 3A 06 04 00 03 01 00 01`,
//! 3. `5A 3A 09 0A 00 03 01 01 <brightness> <B> <G> <R>`, with the full
//!    brightness 0xFF that is OpenRGB's default.
//!
//! The logo is a single LED. OpenRGB's "Direct" mode is the only mode.
//!
//! Skipped: the Creative Sound Blaster AE-5 (`CreativeSoundBlasterAE5`).
//! OpenRGB only builds it on Windows (`*_Windows.cpp`): it talks to the HD
//! Audio device through `SetupAPI` and `DeviceIoControl` with a Windows
//! kernel interface and has no Linux counterpart in OpenRGB 1.1.

use std::io;
use std::path::Path;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "creative";
const VENDOR: &str = "Creative";
const DEVICE_NAME: &str = "Creative SoundBlasterX G6";
const VENDOR_ID: u16 = 0x041E;
const PRODUCT_ID_G6: u16 = 0x3256;
const INTERFACE: u8 = 4;

/// OpenRGB `XG6_BRIGHTNESS_MAX`, the brightness of its Direct mode.
const BRIGHTNESS: u8 = 0xFF;
const REPORT_LEN: usize = 64;

fn is_candidate(info: &HidDeviceInfo) -> bool {
    info.matches(VENDOR_ID, PRODUCT_ID_G6) && info.interface_number == Some(INTERFACE)
}

/// The three reports that show `color` on the logo.
fn color_reports(color: Rgb, brightness: u8) -> [[u8; REPORT_LEN]; 3] {
    let mut start = [0u8; REPORT_LEN];
    start[1..6].copy_from_slice(&[0x5A, 0x3A, 0x02, 0x06, 0x01]);

    let mut setup = [0u8; REPORT_LEN];
    setup[1..5].copy_from_slice(&[0x5A, 0x3A, 0x06, 0x04]);
    setup[6] = 0x03;
    setup[7] = 0x01;
    setup[9] = 0x01;

    let mut set = [0u8; REPORT_LEN];
    set[1..5].copy_from_slice(&[0x5A, 0x3A, 0x09, 0x0A]);
    set[6] = 0x03;
    set[7] = 0x01;
    set[8] = 0x01;
    set[9] = brightness;
    set[10] = color.b;
    set[11] = color.g;
    set[12] = color.r;

    [start, setup, set]
}

trait Sink: Send {
    fn write(&mut self, data: &[u8]) -> io::Result<()>;
}

impl Sink for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        let written = HidDevice::write(self, data)?;

        if written < data.len() {
            return Err(io::Error::new(
                io::ErrorKind::WriteZero,
                format!("short write ({written} of {} bytes)", data.len()),
            ));
        }

        Ok(())
    }
}

struct SoundBlasterG6<S: Sink> {
    info: DeviceInfo,
    sink: S,
}

impl<S: Sink> SoundBlasterG6<S> {
    fn new(id: String, location: String, sink: S) -> SoundBlasterG6<S> {
        SoundBlasterG6 {
            info: DeviceInfo {
                id,
                name: DEVICE_NAME.to_string(),
                vendor: VENDOR.to_string(),
                kind: DeviceKind::Headset,
                location,
                driver: DRIVER_NAME.to_string(),
                zones: vec![ZoneInfo::fixed("Logo", 1)],
            },
            sink,
        }
    }
}

impl<S: Sink> Device for SoundBlasterG6<S> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);

        for report in color_reports(color, BRIGHTNESS) {
            self.sink
                .write(&report)
                .map_err(|err| Error::io("Sound BlasterX G6 write", err))?;
        }

        Ok(())
    }
}

struct CreativeDriver;

impl Driver for CreativeDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let candidates: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| is_candidate(info))
            .cloned()
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for info in &candidates {
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

            let hid = match info.open() {
                Ok(hid) => hid,
                Err(err) => {
                    ctx.log(format!("cannot open {}: {err}", info.path.display()));
                    continue;
                }
            };

            let base_id = info.stable_id();
            let id = if devices.is_empty() {
                base_id
            } else {
                format!("{base_id}#{}", devices.len() + 1)
            };

            devices.push(Box::new(SoundBlasterG6::new(id, info.location(), hid)));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || controller.name != DEVICE_NAME {
            return None;
        }

        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(&Path::new("/sys/class/hidraw").join(node), path.into())?;

        if !is_candidate(&info) {
            return None;
        }

        let color = *controller.effective_colors().first()?;

        Some(DeviceConfig::new(
            info.stable_id(),
            DEVICE_NAME,
            vec![color],
        ))
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(CreativeDriver)]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Recorder(Vec<Vec<u8>>);

    impl Sink for Recorder {
        fn write(&mut self, data: &[u8]) -> io::Result<()> {
            self.0.push(data.to_vec());
            Ok(())
        }
    }

    #[test]
    fn builds_openrgb_reports() {
        let reports = color_reports(Rgb::new(0x11, 0x22, 0x33), 0xFF);

        assert_eq!(reports[0][..7], [0, 0x5A, 0x3A, 0x02, 0x06, 0x01, 0]);
        assert_eq!(
            reports[1][..10],
            [0, 0x5A, 0x3A, 0x06, 0x04, 0, 0x03, 0x01, 0, 0x01]
        );
        assert_eq!(
            reports[2][..13],
            [0, 0x5A, 0x3A, 0x09, 0x0A, 0, 0x03, 0x01, 0x01, 0xFF, 0x33, 0x22, 0x11]
        );
        assert!(reports.iter().all(|report| report.len() == REPORT_LEN));
        assert!(reports[2][13..].iter().all(|byte| *byte == 0));
    }

    #[test]
    fn device_sends_all_three_reports() {
        let mut device = SoundBlasterG6::new("hid:test".into(), String::new(), Recorder::default());

        assert_eq!(device.info().zones, [ZoneInfo::fixed("Logo", 1)]);
        assert_eq!(device.info().led_count(), 1);
        device.set_colors(&[Rgb::new(1, 2, 3)]).unwrap();

        assert_eq!(device.sink.0.len(), 3);
        assert_eq!(device.sink.0[2][10..13], [3, 2, 1]);
    }

    #[test]
    fn matches_interface_4_only() {
        let mut info = HidDeviceInfo {
            path: "/dev/hidraw9".into(),
            sysfs_path: Default::default(),
            bus_type: hid::BUS_USB,
            vendor_id: VENDOR_ID,
            product_id: PRODUCT_ID_G6,
            interface_number: Some(4),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: String::new(),
            usages: Vec::new(),
        };

        assert!(is_candidate(&info));
        info.interface_number = Some(3);
        assert!(!is_candidate(&info));
        info.interface_number = Some(4);
        info.product_id = 0x3257;
        assert!(!is_candidate(&info));
    }
}
