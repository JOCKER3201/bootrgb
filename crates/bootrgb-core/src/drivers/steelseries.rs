// SPDX-License-Identifier: GPL-2.0-or-later
//
//! SteelSeries mice, headsets, mousemats and keyboards over hidraw.
//!
//! Ported from OpenRGB release 1.1 `Controllers/SteelSeriesController`
//! (GPL-2.0-or-later): every controller class of the family, i.e. Rival
//! (100/105/106/110, 300 and its editions, 600, 650, 700/710), Sensei
//! (Sensei TEN/310, Rival 310), Rival 3, Rival 3 Wireless, Rival 5, Aerox 3,
//! Aerox 5 and the Aerox 3/5/9 Wireless family, Siberia 350, Arctis 5,
//! Arctis Nova 3, QCK Prism Cloth mousemats, Apex 3, Apex 3 TKL, the
//! per-key Apex 5/7/9/Pro family, Apex M750 and the old Apex (OG/Fnatic,
//! 350). The 76 detector registrations live in `steelseries/devices.rs`,
//! the reports in `steelseries/protocol.rs`, the Apex key tables in
//! `steelseries/apex_keys.rs`.
//!
//! # Detection
//!
//! Exactly OpenRGB's `REGISTER_HID_DETECTOR_I` / `_IPU` lines: vendor
//! 0x1038, the product id, the interface number and, for `_IPU`, usage page
//! 0xFFC0 usage 1. The first matching registration names the device (the
//! Rival 300 and Rival 300 Black Ops Edition share 0x1710). Matching nodes
//! are only opened; detection sends nothing.
//!
//! OpenRGB's constructors talk to several devices during detection; all of
//! that is left out here (stricter):
//! - Aerox 3/5 and Aerox Wireless: feature report `00 2D 00 ...`, which per
//!   OpenRGB's own comment sets the sensitivity (DPI) list, and the 0x90
//!   firmware query. Neither is sent at all; colours do not need them
//!   (rivalcfg sets colours the same way without them).
//! - Rival 3 (`00 10 00`), Rival 300/700 (`00 10 00`): firmware queries.
//! - Apex: the 0xFF serial query (Gen1), the 0xF5 region query (Pro TKL
//!   Gen 3), the 0xA3 brightness query, and the 0x90 firmware query plus
//!   the 0x4B init. The firmware query and the init are needed for the
//!   colours and are sent before the first colour update instead (below).
//! - Apex M750: the three "enable LED control" feature reports, also moved
//!   to the first colour update.
//!
//! # Colour updates (`set_colors`)
//!
//! Every device is driven in OpenRGB's "Direct" mode (Siberia: "Static"),
//! with its default brightness, the way OpenRGB's `DeviceUpdateMode()` +
//! `DeviceUpdateLEDs()` do it. Reports sent only on the first update after
//! the node was opened (OpenRGB: constructor, mode change or brightness
//! change):
//! - Aerox 3/5 wired: brightness `00 23 64`; Aerox Wireless and Rival 3
//!   Wireless: `00 23 0A` (with the 0x40 flag in 2.4 GHz mode);
//! - Rival 5: reactive effect off `00 26 00` and brightness `00 23 64`;
//! - Apex 3 TKL: brightness `00 23 10`;
//! - Apex: for the Pro TKL (0x1614), Apex 9 TKL and Apex 9 Mini the
//!   firmware query `00 90 00` and its answer, which upgrades the protocol
//!   to Gen3 on firmware 1.19.7 or newer (stale input reports are drained
//!   first and the answer gets 100 ms instead of OpenRGB's 2 ms; OpenRGB's
//!   second, informational LED-firmware query `00 90 01` is not sent); for
//!   Gen3 keyboards the init feature report `00 4B`;
//! - Apex M750: the three enable reports.
//!
//! Never sent: the save commands (`00 09` Rival 3/old Rival, `00 11` Aerox,
//! `00 59` Sensei, `00 06 00 08` + `00 09` Apex 3), OpenRGB's "Onboard"
//! switch of the Apex unless the "Onboard" mode is chosen (it is also what
//! OpenRGB's destructor sends, so the keyboard keeps the colours after
//! bootrgb exits), and the Rival 650's `SetLightEffectAll` (OpenRGB has no
//! Rival 650 branch there and sends command 0x00 eight times).
//!
//! Devices that store state by themselves: OpenRGB notes that the Rival 5
//! saves its current state automatically; the Arctis Nova 3 "apply" report
//! (`06 09` / `06 A3`) is the same one OpenRGB's "Save" sends; the QCK mats
//! get `00 0D` after the colours. All three are part of OpenRGB's normal
//! Direct path and are needed for the colours to show.
//!
//! # Lighting modes
//!
//! `modes()` lists what the OpenRGB `RGBController_SteelSeries*` of the
//! family offers (`steelseries/modes.rs`): Rival and Rival 300/600/650/700
//! "Pulsate", Sensei "Breathing" and "Rainbow", the Rival 3 family's
//! "Breathing", "Spectrum Cycle" and "Rainbow Breathing" (per mouse table),
//! Aerox wireless "Rainbow Breathing", Rival 5 "Reactive" and "Rainbow",
//! Arctis Nova 3 "Off", "Breathe" and three "Color Shift" effects, Apex 3
//! TKL "Rainbow Wave", and "Onboard" for the per-key Apex and Apex M750.
//! `set_mode` sends what OpenRGB's `DeviceUpdateMode()` sends (plus the
//! per-LED colours of modes that have them), in `steelseries/effects.rs`.
//! None of these modes has OpenRGB's automatic-save or whole-device flag,
//! there are no zone modes, and OpenRGB's save buttons stay unported
//! (`MODE_FLAG_MANUAL_SAVE` is dropped). The report of an effect is the one
//! OpenRGB sends on every colour update as well; the Arctis Nova 3 "apply"
//! report that ends every effect is what OpenRGB's own "Save" sends too.
//! Choosing "Direct" does what `set_colors` does, with the mode's brightness
//! setting; after "Reactive" (Rival 5) or "Onboard" (Apex) the next
//! `set_colors` first undoes them like OpenRGB's switch back to "Direct".
//! The Apex "Onboard" mode has no brightness parameter: OpenRGB offers it
//! only after a read-back request that detection does not send here.
//!
//! The regional LED names of the Apex (ISO/JP/Nordic SKUs) need the serial
//! query, so the ANSI names are used; they do not change which colour goes
//! where.

mod apex_keys;
mod devices;
mod effects;
mod modes;
mod protocol;

use std::collections::HashSet;
use std::io;
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use devices::{Family, Registration, REGISTRATIONS, STEELSERIES_VID};
use protocol::{ApexQuirk, Op, Session, Update};

const DRIVER_NAME: &str = "steelseries";

/// How long the Apex firmware query waits for its answer (OpenRGB waits
/// 2 ms; `STEELSERIES_APEX_HID_TIMEOUT` is 100 ms).
const APEX_FIRMWARE_TIMEOUT: Duration = Duration::from_millis(100);
/// Size of an input report of these devices.
const READ_BUFFER_LEN: usize = 65;
/// Most stale input reports dropped before the Apex firmware query.
const DRAIN_LIMIT: usize = 32;

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(SteelSeriesDriver)]
}

/// The LED names of a SteelSeries product, zone by zone, as OpenRGB shows
/// them (`None` for products this driver does not know).
pub fn led_names(product_id: u16) -> Option<Vec<(String, Vec<String>)>> {
    let registration = REGISTRATIONS
        .iter()
        .find(|registration| registration.product_id == product_id)?;

    Some(
        devices::layout(registration.family)
            .into_iter()
            .map(|zone| {
                (
                    zone.name.to_string(),
                    zone.leds.iter().map(|(name, _)| name.to_string()).collect(),
                )
            })
            .collect(),
    )
}

/// The registration matching a hidraw node, if any.
fn registration_for(node: &HidDeviceInfo) -> Option<&'static Registration> {
    if node.vendor_id != STEELSERIES_VID {
        return None;
    }

    REGISTRATIONS.iter().find(|registration| {
        registration.product_id == node.product_id
            && node.interface_number == Some(registration.interface)
            && registration
                .usage
                .is_none_or(|(page, usage)| node.has_usage(page, usage))
    })
}

fn build_info(node: &HidDeviceInfo, registration: &Registration) -> DeviceInfo {
    DeviceInfo {
        id: node.stable_id(),
        name: registration.name.to_string(),
        vendor: "SteelSeries".to_string(),
        kind: devices::device_kind(registration.family),
        location: node.location(),
        driver: DRIVER_NAME.to_string(),
        zones: devices::zone_infos(&devices::layout(registration.family)),
    }
}

struct SteelSeriesDriver;

impl Driver for SteelSeriesDriver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<(HidDeviceInfo, &'static Registration)> = ctx
            .hid_devices()
            .iter()
            .filter_map(|node| {
                registration_for(node).map(|registration| (node.clone(), registration))
            })
            .collect();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();
        let mut ids = HashSet::new();

        for (node, registration) in nodes {
            let path = node.path.display().to_string();

            if !ctx.claim(path.clone()) {
                continue;
            }

            let io = match node.open() {
                Ok(io) => io,
                Err(err) => {
                    ctx.log(format!("cannot open {path}: {err}"));
                    continue;
                }
            };

            let mut info = build_info(&node, registration);

            // Two nodes can share an id, e.g. two registered interfaces of
            // one product with the same serial
            if !ids.insert(info.id.clone()) {
                let base = info.id.clone();
                let mut index = 2;

                while !ids.insert(format!("{base}#{index}")) {
                    index += 1;
                }

                info.id = format!("{base}#{index}");
            }

            ctx.log(format!("{path}: {}", info.name));
            devices.push(Box::new(SteelSeriesDevice::new(
                info,
                io,
                registration.family,
                node.product_id,
            )));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB SteelSeries controller to the id of the node its
/// location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    if controller.vendor != "SteelSeries" {
        return None;
    }

    // The Apex "Onboard" mode shows the keyboard's own lighting
    if controller.active_mode_name() == Some("Onboard") {
        return None;
    }

    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| node.path.as_os_str() == path)?;
    let registration = registration_for(node)?;

    if devices::openrgb_description(registration.family) != controller.description {
        return None;
    }

    let colors = controller.effective_colors();

    if colors.is_empty() {
        return None;
    }

    Some(DeviceConfig::new(
        node.stable_id(),
        &controller.name,
        colors,
    ))
}

/// Where the reports go; the hidraw node, or a recorder in tests.
trait Transport: Send {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize>;
    fn send_feature(&mut self, report: &[u8]) -> io::Result<usize>;
    /// Reads one input report; 0 when nothing arrived within `timeout`.
    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
}

impl Transport for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
        self.write(report)
    }

    fn send_feature(&mut self, report: &[u8]) -> io::Result<usize> {
        self.send_feature_report(report)
    }

    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }
}

struct SteelSeriesDevice<T: Transport> {
    info: DeviceInfo,
    io: T,
    family: Family,
    product_id: u16,
    /// OpenRGB's `led.value` of every LED, in colour order.
    values: Vec<u8>,
    session: Session,
}

impl<T: Transport> SteelSeriesDevice<T> {
    fn new(info: DeviceInfo, io: T, family: Family, product_id: u16) -> SteelSeriesDevice<T> {
        let values = devices::layout(family)
            .into_iter()
            .flat_map(|zone| zone.leds.into_iter().map(|(_, value)| value))
            .collect();

        SteelSeriesDevice {
            info,
            io,
            family,
            product_id,
            values,
            session: Session::new(product_id),
        }
    }

    fn io_error(&self, err: io::Error) -> Error {
        Error::io(format!("writing to {}", self.info.name), err)
    }

    /// OpenRGB `SendInitialization()`: the firmware version decides
    /// whether a Pro TKL / Apex 9 speaks the Gen3 protocol. Runs before the
    /// first update, and again when an Apex returns from its onboard
    /// lighting (Gen2 and newer).
    fn settle_apex_quirk(&mut self) -> Result<(), Error> {
        if self.family != Family::Apex || !protocol::apex_needs_firmware_query(self.product_id) {
            return Ok(());
        }

        // Drop stale input reports so the answer is the first one read
        let mut buffer = [0u8; READ_BUFFER_LEN];

        for _ in 0..DRAIN_LIMIT {
            if !matches!(self.io.read_report(&mut buffer, Duration::ZERO), Ok(len) if len > 0) {
                break;
            }
        }

        self.io
            .write_report(&protocol::apex_firmware_query())
            .map_err(|err| self.io_error(err))?;

        let mut reply = [0u8; READ_BUFFER_LEN];
        let len = self
            .io
            .read_report(&mut reply, APEX_FIRMWARE_TIMEOUT)
            .unwrap_or(0);

        if len > 0 && protocol::apex_firmware_is_gen3(&reply[..len]) {
            self.session.apex_quirk = ApexQuirk::Gen3;
        }

        Ok(())
    }

    /// The preparation OpenRGB does before a Direct update: the Apex
    /// firmware query before the first one, and again when the keyboard
    /// leaves its onboard lighting (not for Gen1).
    fn settle_before_direct(&mut self) -> Result<(), Error> {
        if self.session.first
            || (self.session.apex_onboard && self.session.apex_quirk != ApexQuirk::Gen1)
        {
            self.settle_apex_quirk()?;
        }

        Ok(())
    }

    /// Sends an update's reports and, once they went through, remembers
    /// the state they leave behind.
    fn commit(&mut self, update: Update) -> Result<(), Error> {
        self.run(&update.ops)?;
        self.session = update.session;
        Ok(())
    }

    fn run(&mut self, ops: &[Op]) -> Result<(), Error> {
        for op in ops {
            match op {
                Op::Write(report) => {
                    self.io
                        .write_report(report)
                        .map_err(|err| self.io_error(err))?;
                }
                Op::Feature(report) => {
                    self.io
                        .send_feature(report)
                        .map_err(|err| self.io_error(err))?;
                }
                Op::ReadBack(timeout) => {
                    // The acknowledgement is not checked, like in OpenRGB
                    let mut buffer = [0u8; READ_BUFFER_LEN];
                    let _ = self.io.read_report(&mut buffer, *timeout);
                }
                Op::Sleep(delay) => thread::sleep(*delay),
            }
        }

        Ok(())
    }
}

impl<T: Transport> Device for SteelSeriesDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        if colors.len() != self.values.len() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.values.len(),
                colors.len()
            )));
        }

        self.settle_before_direct()?;
        let update = protocol::plan_direct(
            self.family,
            self.product_id,
            &self.values,
            colors,
            &self.session,
            None,
            false,
        );
        self.commit(update)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        modes::modes(self.family)
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode =
            self.modes().into_iter().nth(index).ok_or_else(|| {
                Error::unsupported(format!("{} has no mode {index}", self.info.name))
            })?;

        // The per-LED colours are only used by modes that show them
        if settings.color_mode == ColorMode::PerLed && colors.len() != self.values.len() {
            return Err(Error::config(format!(
                "{} takes {} colours, got {}",
                self.info.name,
                self.values.len(),
                colors.len()
            )));
        }

        if mode.value == modes::APEX_DIRECT && matches!(self.family, Family::Apex | Family::ApexM) {
            self.settle_before_direct()?;
        } else if self.session.first {
            self.settle_apex_quirk()?;
        }

        let update = effects::plan_mode(
            self.family,
            self.product_id,
            &self.values,
            colors,
            &self.session,
            &mode,
            settings,
        )
        .ok_or_else(|| {
            Error::unsupported(format!("{} cannot run mode {}", self.info.name, mode.name))
        })?;
        self.commit(update)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::device::DeviceKind;
    use crate::openrgb;
    use std::collections::VecDeque;
    use std::path::PathBuf;
    use std::sync::{Arc, Mutex};

    #[derive(Clone, Debug, PartialEq, Eq)]
    enum Sent {
        Write(Vec<u8>),
        Feature(Vec<u8>),
        Read,
    }

    type Log = Arc<Mutex<Vec<Sent>>>;

    struct Recorder {
        log: Log,
        replies: VecDeque<Vec<u8>>,
    }

    impl Transport for Recorder {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.log.lock().unwrap().push(Sent::Write(report.to_vec()));
            Ok(report.len())
        }

        fn send_feature(&mut self, report: &[u8]) -> io::Result<usize> {
            self.log
                .lock()
                .unwrap()
                .push(Sent::Feature(report.to_vec()));
            Ok(report.len())
        }

        fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
            if timeout.is_zero() {
                return Ok(0);
            }

            self.log.lock().unwrap().push(Sent::Read);
            let Some(reply) = self.replies.pop_front() else {
                return Ok(0);
            };
            buffer[..reply.len()].copy_from_slice(&reply);
            Ok(reply.len())
        }
    }

    fn node(product_id: u16, interface: Option<u8>, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from("/dev/hidraw9"),
            sysfs_path: PathBuf::new(),
            bus_type: hid::BUS_USB,
            vendor_id: STEELSERIES_VID,
            product_id,
            interface_number: interface,
            serial: String::new(),
            name: "SteelSeries device".to_string(),
            manufacturer: "SteelSeries".to_string(),
            product: "device".to_string(),
            physical_path: "usb-0000:0d:00.0-3/input0".to_string(),
            usages: usages
                .iter()
                .map(|&(page, usage)| hid::HidUsage { page, usage })
                .collect(),
        }
    }

    fn device(product_id: u16, replies: Vec<Vec<u8>>) -> (SteelSeriesDevice<Recorder>, Log) {
        let info_node = node(product_id, Some(1), &[]);
        let registration = REGISTRATIONS
            .iter()
            .find(|registration| registration.product_id == product_id)
            .unwrap();
        let log = Log::default();
        let recorder = Recorder {
            log: Arc::clone(&log),
            replies: replies.into(),
        };
        let device = SteelSeriesDevice::new(
            build_info(&info_node, registration),
            recorder,
            registration.family,
            product_id,
        );
        (device, log)
    }

    #[test]
    fn registrations_match_openrgb() {
        assert_eq!(REGISTRATIONS.len(), 76);

        // _I: interface only
        let rival3 = node(0x184C, Some(3), &[(0x000C, 1)]);
        assert_eq!(
            registration_for(&rival3).unwrap().name,
            "SteelSeries Rival 3"
        );
        assert!(registration_for(&node(0x184C, Some(0), &[])).is_none());
        assert!(registration_for(&node(0x184C, None, &[])).is_none());

        // _IPU: interface and usage
        let aerox = node(0x1838, Some(3), &[(0xFFC0, 1)]);
        assert_eq!(
            registration_for(&aerox).unwrap().name,
            "SteelSeries Aerox 3 Wireless"
        );
        assert!(registration_for(&node(0x1838, Some(3), &[(0xFF00, 1)])).is_none());

        // The first of two registrations with one product id wins
        let rival300 = node(0x1710, Some(0), &[]);
        assert_eq!(
            registration_for(&rival300).unwrap().name,
            "SteelSeries Rival 300"
        );

        let mut other_vendor = node(0x1710, Some(0), &[]);
        other_vendor.vendor_id = 0x046D;
        assert!(registration_for(&other_vendor).is_none());

        for registration in &REGISTRATIONS {
            assert!(
                registration.name.contains("SteelSeries") || registration.name.contains("Rival")
            );
        }
    }

    #[test]
    fn layouts_match_openrgb() {
        let (rival650, _) = device(0x172B, vec![]);
        assert_eq!(rival650.info.led_count(), 8);
        assert_eq!(
            rival650.values,
            vec![0x11, 0x10, 0x12, 0x14, 0x16, 0x13, 0x15, 0x17]
        );
        assert_eq!(rival650.info.kind, DeviceKind::Mouse);

        let (apex, _) = device(0x1612, vec![]);
        assert_eq!(apex.info.zones.len(), 1);
        assert_eq!(apex.info.zones[0].led_count, 112);
        assert_eq!(apex.info.kind, DeviceKind::Keyboard);

        let names = led_names(0x1612).unwrap();
        assert_eq!(names[0].1[0], "Key: A");
        assert_eq!(names[0].1[111], "Key: Media Play/Pause");

        let names = led_names(0x1838).unwrap();
        let zones: Vec<&str> = names.iter().map(|(zone, _)| zone.as_str()).collect();
        assert_eq!(zones, ["Front", "Middle", "Rear"]);
        assert_eq!(led_names(0x1858).unwrap().len(), 4);
        assert_eq!(led_names(0x1830).unwrap()[0].0, "Scroll Wheel");
        assert!(led_names(0x9999).is_none());

        let (nova, _) = device(0x12EC, vec![]);
        assert_eq!(nova.info.kind, DeviceKind::Headset);
        assert_eq!(nova.info.zones[0].name, "Nova 3");
        assert_eq!(nova.info.led_count(), 2);

        let (mat, _) = device(0x150D, vec![]);
        assert_eq!(mat.info.led_count(), 2);
        assert_eq!(mat.info.kind, DeviceKind::Other);

        let (old, _) = device(0x1202, vec![]);
        assert_eq!(old.info.zones.len(), 5);

        // Every family has a layout with at least one LED
        for registration in &REGISTRATIONS {
            let zones = devices::layout(registration.family);
            assert!(zones.iter().all(|zone| !zone.leds.is_empty()));
        }
    }

    #[test]
    fn rejects_wrong_colour_count() {
        let (mut mouse, log) = device(0x1702, vec![]);
        assert!(mouse.set_colors(&[]).is_err());
        assert!(log.lock().unwrap().is_empty());
    }

    #[test]
    fn sends_one_time_reports_once() {
        let (mut mouse, log) = device(0x1836, vec![]);
        mouse.set_colors(&[Rgb::WHITE; 3]).unwrap();
        assert_eq!(log.lock().unwrap().len(), 4);

        log.lock().unwrap().clear();
        mouse.set_colors(&[Rgb::WHITE; 3]).unwrap();
        let sent = log.lock().unwrap().clone();
        assert_eq!(sent.len(), 3);
        assert!(sent
            .iter()
            .all(|sent| matches!(sent, Sent::Write(report) if report[1] == 0x21)));
    }

    #[test]
    fn upgrades_apex_to_gen3_from_firmware() {
        let mut reply = vec![0x90];
        reply.extend_from_slice(b"1.19.7");
        let (mut apex, log) = device(0x1614, vec![reply]);
        apex.set_colors(&[Rgb::BLACK; 112]).unwrap();

        let sent = log.lock().unwrap().clone();
        assert_eq!(sent.len(), 4);
        assert!(matches!(&sent[0], Sent::Write(report) if report[..3] == [0, 0x90, 0]));
        assert_eq!(sent[1], Sent::Read);
        assert!(matches!(&sent[2], Sent::Feature(report) if report[..2] == [0, 0x4B]));
        assert!(matches!(
            &sent[3],
            Sent::Feature(report) if report[1] == 0x40 && report.len() == 643
        ));

        // Old firmware and other keyboards stay on the Gen1 protocol
        let mut reply = vec![0x90];
        reply.extend_from_slice(b"1.19.6");
        let (mut apex, log) = device(0x1614, vec![reply]);
        apex.set_colors(&[Rgb::BLACK; 112]).unwrap();
        let sent = log.lock().unwrap().clone();
        assert_eq!(sent.len(), 3);
        assert!(matches!(&sent[2], Sent::Feature(report) if report[1] == 0x3A));

        let (mut apex7, log) = device(0x1612, vec![]);
        apex7.set_colors(&[Rgb::BLACK; 112]).unwrap();
        assert_eq!(log.lock().unwrap().len(), 1);
    }

    #[test]
    fn wireless_aerox_reads_acknowledgements() {
        let (mut mouse, log) = device(0x1838, vec![]);
        mouse.set_colors(&[Rgb::WHITE; 3]).unwrap();
        let sent = log.lock().unwrap().clone();
        assert_eq!(sent.len(), 8);
        assert_eq!(sent.iter().filter(|sent| **sent == Sent::Read).count(), 4);
        assert!(matches!(&sent[0], Sent::Write(report) if report[1] == 0x61 && report.len() == 64));
    }

    fn settings_for(device: &impl Device, name: &str) -> (usize, ModeSettings) {
        let modes = device.modes();
        let index = crate::mode::find_mode(&modes, name).unwrap();
        let settings = modes[index].settings(&crate::mode::ModeChoice::new(name));
        (index, settings)
    }

    #[test]
    fn every_registration_offers_consistent_modes() {
        for registration in &REGISTRATIONS {
            let (device, _) = device(registration.product_id, vec![]);
            let modes = device.modes();
            assert!(!modes.is_empty(), "{}", registration.name);
            assert!(
                crate::mode::check_modes(&modes).is_empty(),
                "{}",
                registration.name
            );
            assert!(device.zone_modes(0).is_empty());
        }
    }

    #[test]
    fn direct_mode_sends_what_set_colors_sends() {
        let colors = [Rgb::new(1, 2, 3), Rgb::WHITE, Rgb::BLACK, Rgb::new(9, 8, 7)];
        let (mut by_colors, colors_log) = device(0x184C, vec![]);
        by_colors.set_colors(&colors).unwrap();

        let (mut by_mode, mode_log) = device(0x184C, vec![]);
        let (index, settings) = settings_for(&by_mode, "Direct");
        by_mode.set_mode(index, &settings, &colors).unwrap();

        assert_eq!(*colors_log.lock().unwrap(), *mode_log.lock().unwrap());
        assert_eq!(mode_log.lock().unwrap().len(), 5);
    }

    #[test]
    fn rival3_breathing_sends_colours_then_the_effect() {
        let (mut mouse, log) = device(0x184C, vec![]);
        let (index, settings) = settings_for(&mouse, "Breathing");
        mouse.set_mode(index, &settings, &[Rgb::WHITE; 4]).unwrap();

        let sent = log.lock().unwrap().clone();
        assert_eq!(sent.len(), 5);
        assert_eq!(
            sent[0],
            Sent::Write(vec![0x00, 0x05, 0x00, 1, 0xFF, 0xFF, 0xFF, 0x00])
        );
        // Speed 1: effect 3 - 1
        assert_eq!(sent[4], Sent::Write(vec![0x00, 0x06, 0x00, 0x02]));
    }

    #[test]
    fn effects_without_colours_need_none() {
        let (mut mouse, log) = device(0x184C, vec![]);
        let (index, settings) = settings_for(&mouse, "Spectrum Cycle");
        mouse.set_mode(index, &settings, &[]).unwrap();
        assert_eq!(
            *log.lock().unwrap(),
            vec![Sent::Write(vec![0x00, 0x06, 0x00, 0x00])]
        );

        // Colours the mode shows must be complete
        let (index, settings) = settings_for(&mouse, "Breathing");
        assert!(mouse.set_mode(index, &settings, &[Rgb::WHITE]).is_err());
        assert_eq!(log.lock().unwrap().len(), 1);
    }

    #[test]
    fn refuses_unknown_modes_and_zone_modes() {
        let (mut mouse, log) = device(0x1702, vec![]);
        let settings = mouse.modes()[0].settings(&crate::mode::ModeChoice::new("Direct"));
        assert!(mouse.set_mode(7, &settings, &[Rgb::WHITE]).is_err());
        assert!(mouse.set_zone_mode(0, 0, &settings, &[Rgb::WHITE]).is_err());
        assert!(log.lock().unwrap().is_empty());
    }

    #[test]
    fn apex_onboard_round_trip_on_gen3() {
        let mut reply = vec![0x90];
        reply.extend_from_slice(b"1.19.7");
        let (mut apex, log) = device(0x1614, vec![reply.clone(), reply]);
        let (onboard, settings) = settings_for(&apex, "Onboard");
        apex.set_mode(onboard, &settings, &[Rgb::BLACK; 112])
            .unwrap();

        // Firmware query, its answer, the init report, then the onboard switch
        let sent = log.lock().unwrap().clone();
        assert_eq!(sent.len(), 4);
        assert!(matches!(&sent[0], Sent::Write(report) if report[..3] == [0, 0x90, 0]));
        assert_eq!(sent[1], Sent::Read);
        assert!(matches!(&sent[2], Sent::Feature(report) if report[..2] == [0, 0x4B]));
        assert!(matches!(&sent[3], Sent::Write(report) if report[..2] == [0, 0x41]));

        // Colours again: the keyboard is initialised once more first
        log.lock().unwrap().clear();
        apex.set_colors(&[Rgb::BLACK; 112]).unwrap();
        let sent = log.lock().unwrap().clone();
        assert_eq!(sent.len(), 4);
        assert!(matches!(&sent[2], Sent::Feature(report) if report[..2] == [0, 0x4B]));
        assert!(matches!(&sent[3], Sent::Feature(report) if report[1] == 0x40));

        // And no further initialisation for the next update
        log.lock().unwrap().clear();
        apex.set_colors(&[Rgb::BLACK; 112]).unwrap();
        assert_eq!(log.lock().unwrap().len(), 1);
    }

    #[test]
    fn failed_updates_leave_the_session_alone() {
        struct Broken;

        impl Transport for Broken {
            fn write_report(&mut self, _report: &[u8]) -> io::Result<usize> {
                Err(io::Error::other("unplugged"))
            }

            fn send_feature(&mut self, _report: &[u8]) -> io::Result<usize> {
                Err(io::Error::other("unplugged"))
            }

            fn read_report(&mut self, _buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
                Ok(0)
            }
        }

        let registration = REGISTRATIONS
            .iter()
            .find(|registration| registration.product_id == 0x183C)
            .unwrap();
        let mut mouse = SteelSeriesDevice::new(
            build_info(&node(0x183C, Some(0), &[]), registration),
            Broken,
            registration.family,
            0x183C,
        );
        let (index, settings) = settings_for(&mouse, "Rainbow");
        assert!(mouse.set_mode(index, &settings, &[Rgb::WHITE; 10]).is_err());
        assert!(mouse.session.first);
    }

    #[test]
    fn imports_openrgb_controllers() {
        let profile = r#"{"controllers": [{
            "name": "SteelSeries Rival 3", "vendor": "SteelSeries",
            "description": "SteelSeries Mouse Device", "location": "HID: /dev/hidraw9",
            "active_mode": 0, "modes": [{"name": "Direct"}],
            "zones": [{"name": "Front", "leds_count": 1}, {"name": "Middle", "leds_count": 1},
                      {"name": "Rear", "leds_count": 1}, {"name": "Logo", "leds_count": 1}],
            "colors": [255, 65280, 16711680, 0]}]}"#;
        let controllers = openrgb::parse_profile(profile).unwrap();
        let nodes = [node(0x184C, Some(3), &[])];

        let config = import_with(&controllers[0], &nodes).unwrap();
        assert_eq!(config.id, "hid:1038:184c:usb-0000:0d:00.0-3");
        assert_eq!(config.name, "SteelSeries Rival 3");
        assert_eq!(config.colors.len(), 4);
        assert_eq!(config.colors[0], Rgb::new(0xFF, 0, 0));

        assert!(import_with(&controllers[0], &[]).is_none());

        let mut other = controllers[0].clone();
        other.description = "SteelSeries Apex RGB Device".to_string();
        assert!(import_with(&other, &nodes).is_none());

        let mut other = controllers[0].clone();
        other.vendor = "Logitech".to_string();
        assert!(import_with(&other, &nodes).is_none());
    }

    /// The Gen3 firmware answer the Apex Pro TKL upgrades on.
    fn gen3_reply() -> Vec<u8> {
        let mut reply = vec![0x90];
        reply.extend_from_slice(b"1.19.7");
        reply
    }

    /// The traffic of `set_colors` on a fresh device and of `set_colors`
    /// right after the mode `name` ran on another one.
    fn colors_after_mode(
        product_id: u16,
        name: &str,
        replies: &[Vec<u8>],
    ) -> (Vec<Sent>, Vec<Sent>) {
        let (mut fresh, fresh_log) = device(product_id, replies.to_vec());
        let colors = vec![Rgb::new(10, 20, 30); fresh.info().led_count()];
        fresh.set_colors(&colors).unwrap();
        let expected = fresh_log.lock().unwrap().clone();

        let (mut mouse, log) = device(product_id, replies.to_vec());
        let (index, settings) = settings_for(&mouse, name);
        mouse.set_mode(index, &settings, &colors).unwrap();
        log.lock().unwrap().clear();
        mouse.set_colors(&colors).unwrap();
        let actual = log.lock().unwrap().clone();

        (expected, actual)
    }

    #[test]
    fn set_colors_after_mode_ends_the_effect() {
        let gen3 = vec![gen3_reply(), gen3_reply()];

        for (product_id, name, replies) in [
            (0x1702, "Pulsate", vec![]),
            (0x1710, "Pulsate", vec![]),
            (0x1724, "Pulsate", vec![]),
            (0x172B, "Pulsate", vec![]),
            (0x1700, "Pulsate", vec![]),
            (0x1720, "Breathing", vec![]),
            (0x1720, "Rainbow", vec![]),
            (0x184C, "Breathing", vec![]),
            (0x184C, "Spectrum Cycle", vec![]),
            (0x184C, "Rainbow Breathing", vec![]),
            (0x1838, "Rainbow Breathing", vec![]),
            // Rival 5: the reactive effect is switched off by the first
            // update of a node, also after a mode that did not send that
            (0x183C, "Reactive", vec![]),
            (0x183C, "Rainbow", vec![]),
            (0x12EC, "Off", vec![]),
            (0x12EC, "Breathe", vec![]),
            (0x12EC, "Color Shift - Rainbow", vec![]),
            (0x1612, "Onboard", vec![]),
            (0x1614, "Onboard", gen3),
            // Apex M750: LED control is enabled by the first update, also
            // after "Onboard", which sends nothing
            (0x0616, "Onboard", vec![]),
        ] {
            let (expected, actual) = colors_after_mode(product_id, name, &replies);

            assert!(!expected.is_empty(), "{product_id:04x} {name}");
            assert_eq!(actual, expected, "{product_id:04x} {name}");
        }
    }

    #[test]
    fn set_colors_after_mode_resends_the_apex3_tkl_colours() {
        // The wave sets the default brightness, so the colour update only
        // differs from a fresh one by the brightness report it can skip.
        let (expected, actual) = colors_after_mode(0x1622, "Rainbow Wave", &[]);

        assert_eq!(expected.len(), 2);
        assert_eq!(actual, expected[..1]);
        assert!(matches!(&actual[0], Sent::Write(report) if report[..3] == [0, 0x21, 0xFF]));
    }
}
