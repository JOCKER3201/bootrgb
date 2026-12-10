// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Sinowealth-based mice and keyboards (USB vendor id 0x258A): Glorious
//! Model O / D (wired and wireless), Everest GT-100, ZET Fury Pro, Genesis
//! Xenon 200, Genesis Thor 300 and the 0x010C keyboards (AULA F75 / F87 Pro /
//! F99, Kreo Swarm, LEOBOG Hi75C Pro, Redragon K686 Eisa Pro).
//!
//! Ported from OpenRGB 1.1 `Controllers/SinowealthController`
//! (GPL-2.0-or-later, https://gitlab.com/CalcProgrammer1/OpenRGB): the
//! detector file `SinowealthControllerDetect.cpp` with its `DetectUsages`
//! claim logic, and the controllers `SinowealthController` (wired Glorious
//! mice), `SinowealthController1007` (ZET Fury Pro), `SinowealthGMOW`
//! (wireless Glorious mice), `GenesisXenon200Controller`,
//! `SinowealthKeyboard90Controller` (Genesis Thor 300) and
//! `SinowealthKeyboard10cController`.
//!
//! Registrations, in OpenRGB order (all vendor id 0x258A):
//!
//! | Name | Product | Interface | Usage page / usage | Family |
//! |---|---|---|---|---|
//! | Glorious Model O / O- | 0x0036 | any | 0xFF00 / any | wired mouse |
//! | Glorious Model D / D- | 0x0033 | any | 0xFF00 / any | wired mouse |
//! | Everest GT-100 RGB | 0x0029 | any | 0xFF00 / any | wired mouse |
//! | ZET Fury Pro | 0x1007 | 1 | 0xFF00 / 1 | ZET Fury Pro |
//! | Glorious Model O / O- Wireless | 0x2022 | any | 0xFFFF / 1 | wireless, dongle |
//! | Glorious Model O / O- Wireless | 0x2011 | any | 0xFFFF / 0 | wireless, cable |
//! | Glorious Model D / D- Wireless | 0x2023 | any | 0xFFFF / 0 | wireless, dongle |
//! | Glorious Model D / D- Wireless | 0x2012 | any | 0xFFFF / 0 | wireless, cable |
//! | Genesis Xenon 200 | 0x1007 | any | 0xFF00 / 1 | Genesis Xenon 200 |
//! | Genesis Thor 300 | 0x0090 | 1 | 0xFF00 / 1 | Thor 300 keyboard |
//! | Sinowealth Keyboard | 0x010C | 1 | 0xFF00 / 1 | 0x010C keyboard |
//!
//! OpenRGB's two disabled registrations (FL ESPORTS F11 0x0049 and the
//! 0x0016 keyboards, `SinowealthKeyboardController` and
//! `SinowealthKeyboard16Controller`) are not ported: OpenRGB turned them off
//! because the same ids are used by Redragon keyboards and bricked them.
//!
//! # Detection
//!
//! The wired mice, the ZET Fury Pro, the Genesis Xenon 200 and the 0x010C
//! keyboards expose several vendor collections and OpenRGB finds the right
//! node by asking every node for a feature report (`DetectUsages`). This
//! module does the same, with the same conditions:
//!
//! - all usage pairs on page 0xFF00 of all nodes with the same vendor and
//!   product id are counted (OpenRGB counts hidapi entries, one per pair);
//!   fewer than expected (3 for the mice and keyboards, 5 for 0x1007) means
//!   no device;
//! - wired mice: the request `05 11 00 00 00 00` (feature report 5, "read
//!   the configuration") is sent to every candidate node, then feature
//!   report 4 (520 bytes) is read from every node;
//! - 0x010C keyboards: the 520-byte request `06 82 01 00 01 00 06 00..`
//!   (feature report 6, a read of the model information) is sent to every
//!   candidate node, then feature report 6 (520 bytes) is read from every
//!   node; byte 13 of the answer is the model id;
//! - ZET Fury Pro: feature report 4 (59 bytes) is read; Genesis Xenon 200:
//!   feature reports 4 (154 bytes) and 8 (9 bytes) are read;
//! - the node that answers last is used, as in OpenRGB; nodes that
//!   answered are claimed for the rest of the run.
//!
//! These two requests only select what the device returns in the next
//! feature-report read; they do not change the lighting or the stored
//! configuration, so detection is the same in a dry run. Stricter than
//! OpenRGB: a device is only created when every expected report was
//! answered (OpenRGB only compares the number of answers), and duplicate
//! entries of one node are probed once instead of once per usage pair.
//! Nodes that cannot be opened are left out (OpenRGB would use a null
//! handle). Like OpenRGB, an unknown 0x010C model id gives no device.
//!
//! The wireless Glorious mice and the Thor 300 are taken on the matching
//! node without any I/O, like in OpenRGB. No firmware-version request is
//! sent (OpenRGB sends one to the wired and wireless Glorious mice to fill
//! its "version" field).
//!
//! # Writing colours
//!
//! None of these devices has a volatile direct mode except the 0x010C
//! keyboards. The others store the lighting mode in their configuration
//! memory whenever it is changed (OpenRGB marks every mode "automatic
//! save"); that is inherent to the protocol, and bootrgb sends exactly the
//! packets of the mode OpenRGB uses for a per-LED or static colour. No
//! separate save command exists or is sent. See each submodule for the
//! packets.
//!
//! # Lighting modes
//!
//! Every device lists OpenRGB's modes (`Device::modes`) with the same names,
//! order, values, flags, ranges and initial settings, and `set_mode` sends
//! what OpenRGB's `DeviceUpdateMode` (plus `DeviceUpdateLEDs` for per-LED
//! modes) sends. All modes except those of the 0x010C keyboards carry
//! OpenRGB's `MODE_FLAG_AUTOMATIC_SAVE`: the firmware stores each mode
//! change in its configuration memory. None of these controllers has
//! zone-specific modes.

mod genesis_xenon200;
mod gmow;
mod keyboard_10c;
mod keyboard_10c_layouts;
mod mouse;
mod thor300;
mod zet_fury_pro;

use std::collections::HashSet;
use std::io;
use std::path::{Path, PathBuf};

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::ModeInfo;
use crate::openrgb::OpenRgbController;

/// Sinowealth's USB vendor id.
pub const SINOWEALTH_VID: u16 = 0x258A;

/// The vendor usage page `DetectUsages` counts entries on.
const VENDOR_PAGE: u16 = 0xFF00;

/// The driver list of this module.
pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(Sinowealth)]
}

/// Feature-report I/O, so the protocol code can be tested without hardware.
pub(crate) trait FeatureIo {
    /// Sends a feature report; `data[0]` is the report id.
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize>;
    /// Reads a feature report; `buffer[0]` holds the report id.
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
}

impl FeatureIo for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
        self.send_feature_report(data)
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }
}

/// Mode `index` of `modes`, or an error naming the device.
fn mode_at(modes: Vec<ModeInfo>, index: usize, device: &str) -> Result<ModeInfo, Error> {
    modes
        .into_iter()
        .nth(index)
        .ok_or_else(|| Error::unsupported(format!("{device}: no mode {index}")))
}

/// Colour `index` of `colors`, black where the list is shorter (OpenRGB
/// reads zero-initialised mode colours there).
fn color_at(colors: &[Rgb], index: usize) -> Rgb {
    colors.get(index).copied().unwrap_or(Rgb::BLACK)
}

/// What OpenRGB's detector function does with a matching node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Family {
    /// `DetectSinowealthMouse`: Glorious Model O / D, Everest GT-100.
    Mouse,
    /// `DetectZetFuryPro`.
    ZetFuryPro,
    /// `DetectGMOW_Dongle`.
    WirelessDongle,
    /// `DetectGMOW_Cable`.
    WirelessCable,
    /// `DetectGenesisXenon200`.
    GenesisXenon200,
    /// `DetectSinowealthGenesisKeyboard`.
    Thor300,
    /// `DetectSinowealthKeyboard10c`.
    Keyboard10c,
}

/// The HID part of a registration (`REGISTER_HID_DETECTOR_P/_PU/_IPU`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum UsageMatch {
    Page(u16),
    PageUsage(u16, u16),
    InterfacePageUsage(u8, u16, u16),
}

struct Registration {
    name: &'static str,
    vendor: &'static str,
    product_id: u16,
    usage: UsageMatch,
    family: Family,
}

impl Registration {
    fn matches(&self, info: &HidDeviceInfo) -> bool {
        if !info.matches(SINOWEALTH_VID, self.product_id) {
            return false;
        }

        match self.usage {
            UsageMatch::Page(page) => info.has_usage_page(page),
            UsageMatch::PageUsage(page, usage) => info.has_usage(page, usage),
            UsageMatch::InterfacePageUsage(interface, page, usage) => {
                info.interface_number == Some(interface) && info.has_usage(page, usage)
            }
        }
    }
}

/// OpenRGB's registrations, in its order (see the module documentation).
const REGISTRATIONS: [Registration; 11] = [
    Registration {
        name: "Glorious Model O / O-",
        vendor: "Glorious",
        product_id: 0x0036,
        usage: UsageMatch::Page(VENDOR_PAGE),
        family: Family::Mouse,
    },
    Registration {
        name: "Glorious Model D / D-",
        vendor: "Glorious",
        product_id: 0x0033,
        usage: UsageMatch::Page(VENDOR_PAGE),
        family: Family::Mouse,
    },
    Registration {
        name: "Everest GT-100 RGB",
        vendor: "Everest",
        product_id: 0x0029,
        usage: UsageMatch::Page(VENDOR_PAGE),
        family: Family::Mouse,
    },
    Registration {
        name: "ZET Fury Pro",
        vendor: "ZET",
        product_id: 0x1007,
        usage: UsageMatch::InterfacePageUsage(1, VENDOR_PAGE, 1),
        family: Family::ZetFuryPro,
    },
    Registration {
        name: "Glorious Model O / O- Wireless",
        vendor: "Glorious",
        product_id: 0x2022,
        usage: UsageMatch::PageUsage(0xFFFF, 1),
        family: Family::WirelessDongle,
    },
    Registration {
        name: "Glorious Model O / O- Wireless",
        vendor: "Glorious",
        product_id: 0x2011,
        usage: UsageMatch::PageUsage(0xFFFF, 0),
        family: Family::WirelessCable,
    },
    Registration {
        name: "Glorious Model D / D- Wireless",
        vendor: "Glorious",
        product_id: 0x2023,
        usage: UsageMatch::PageUsage(0xFFFF, 0),
        family: Family::WirelessDongle,
    },
    Registration {
        name: "Glorious Model D / D- Wireless",
        vendor: "Glorious",
        product_id: 0x2012,
        usage: UsageMatch::PageUsage(0xFFFF, 0),
        family: Family::WirelessCable,
    },
    Registration {
        name: "Genesis Xenon 200",
        vendor: "Genesis",
        product_id: 0x1007,
        usage: UsageMatch::PageUsage(VENDOR_PAGE, 1),
        family: Family::GenesisXenon200,
    },
    Registration {
        name: "Genesis Thor 300",
        vendor: "Genesis",
        product_id: 0x0090,
        usage: UsageMatch::InterfacePageUsage(1, VENDOR_PAGE, 1),
        family: Family::Thor300,
    },
    Registration {
        name: "Sinowealth Keyboard",
        vendor: "Sinowealth",
        product_id: 0x010C,
        usage: UsageMatch::InterfacePageUsage(1, VENDOR_PAGE, 1),
        family: Family::Keyboard10c,
    },
];

/// One report `DetectUsages` waits for (OpenRGB `expected_report`).
#[derive(Clone, Debug, PartialEq, Eq)]
struct ExpectedReport {
    id: u8,
    size: usize,
    /// Sent to every candidate before the read, when present.
    command: Option<Vec<u8>>,
}

impl ExpectedReport {
    fn read(id: u8, size: usize) -> ExpectedReport {
        ExpectedReport {
            id,
            size,
            command: None,
        }
    }

    fn with_command(id: u8, size: usize, command: Vec<u8>) -> ExpectedReport {
        ExpectedReport {
            id,
            size,
            command: Some(command),
        }
    }
}

/// Which candidate answered an expected report.
#[derive(Clone, Debug, PartialEq, Eq)]
struct ReportAnswer {
    /// Index of the node that answered the read (the last one that did).
    device: usize,
    /// Index of the node that took the command (the last one that did).
    command: Option<usize>,
    response: Vec<u8>,
}

/// The result of probing: one answer per expected report, and which
/// candidates took part (OpenRGB `path_in_use_flag`).
#[derive(Clone, Debug, PartialEq, Eq)]
struct Probe {
    answers: Vec<ReportAnswer>,
    in_use: Vec<bool>,
}

/// The hidapi entries `DetectUsages` would collect for `trigger`: every
/// usage pair on the trigger's vendor page of every node with the same
/// vendor and product id whose path is not claimed yet. A node appears once
/// per pair, like in hidapi.
fn candidate_entries(
    trigger: &HidDeviceInfo,
    nodes: &[HidDeviceInfo],
    claimed: &HashSet<PathBuf>,
) -> Vec<PathBuf> {
    nodes
        .iter()
        .filter(|node| node.matches(trigger.vendor_id, trigger.product_id))
        .filter(|node| !claimed.contains(&node.path))
        .flat_map(|node| {
            node.usages
                .iter()
                .filter(|usage| usage.page == VENDOR_PAGE)
                .map(|_| node.path.clone())
        })
        .collect()
}

/// Distinct paths in first-seen order.
fn distinct_paths(entries: &[PathBuf]) -> Vec<PathBuf> {
    let mut seen = HashSet::new();
    entries
        .iter()
        .filter(|path| seen.insert(path.to_path_buf()))
        .cloned()
        .collect()
}

/// OpenRGB `DetectUsages` from the opened candidates on: for each expected
/// report, send its command to every candidate (if it has one), then read
/// it from every candidate; the last node that answers wins. Returns `None`
/// unless every report was answered.
fn probe_reports<I: FeatureIo>(handles: &mut [I], reports: &[ExpectedReport]) -> Option<Probe> {
    let mut in_use = vec![false; handles.len()];
    let mut answers = Vec::with_capacity(reports.len());

    for report in reports {
        let mut command_node = None;

        if let Some(command) = &report.command {
            for (index, handle) in handles.iter_mut().enumerate() {
                if handle.send_feature(command).is_ok() {
                    command_node = Some(index);
                    in_use[index] = true;
                }
            }

            command_node?;
        }

        let mut answer = None;

        for (index, handle) in handles.iter_mut().enumerate() {
            let mut buffer = vec![0u8; report.size];
            buffer[0] = report.id;

            if handle.get_feature(&mut buffer).is_ok() {
                in_use[index] = true;
                answer = Some(ReportAnswer {
                    device: index,
                    command: command_node,
                    response: buffer,
                });
            }
        }

        answers.push(answer?);
    }

    Some(Probe { answers, in_use })
}

/// The opened candidates of a successful `DetectUsages`.
struct Found {
    handles: Vec<Option<HidDevice>>,
    paths: Vec<PathBuf>,
    answers: Vec<ReportAnswer>,
}

impl Found {
    /// Takes the handle of candidate `index`.
    fn take(&mut self, index: usize) -> Option<HidDevice> {
        self.handles.get_mut(index)?.take()
    }

    /// The handles of candidates `data` and `command`; the second is `None`
    /// when both are the same node.
    fn take_pair(&mut self, data: usize, command: usize) -> Option<(HidDevice, Option<HidDevice>)> {
        let data_handle = self.take(data)?;

        if command == data {
            return Some((data_handle, None));
        }

        let command_handle = self.take(command)?;
        Some((data_handle, Some(command_handle)))
    }
}

/// State of one detection run: OpenRGB's Sinowealth claim registry and the
/// ids handed out so far.
#[derive(Default)]
struct Run {
    claimed: HashSet<PathBuf>,
    ids: HashSet<String>,
}

impl Run {
    /// The node's stable id, with `#2`, `#3`, ... when this run already
    /// gave it to another device.
    fn unique_id(&mut self, base: String) -> String {
        let mut id = base.clone();
        let mut suffix = 2;

        while self.ids.contains(&id) {
            id = format!("{base}#{suffix}");
            suffix += 1;
        }

        self.ids.insert(id.clone());
        id
    }

    fn device_info(
        &mut self,
        trigger: &HidDeviceInfo,
        name: &str,
        vendor: &str,
        kind: DeviceKind,
        zone: ZoneInfo,
    ) -> DeviceInfo {
        DeviceInfo {
            id: self.unique_id(trigger.stable_id()),
            name: name.to_string(),
            vendor: vendor.to_string(),
            kind,
            location: trigger.location(),
            driver: DRIVER_NAME.to_string(),
            zones: vec![zone],
        }
    }

    /// OpenRGB `DetectUsages` for `trigger`: count the candidate entries,
    /// open the candidates, probe them and claim the nodes that answered.
    fn detect_usages(
        &mut self,
        ctx: &mut DetectContext,
        registration: &Registration,
        trigger: &HidDeviceInfo,
        nodes: &[HidDeviceInfo],
        expected_entries: usize,
        reports: &[ExpectedReport],
    ) -> Option<Found> {
        if self.claimed.contains(&trigger.path) {
            return None;
        }

        let entries = candidate_entries(trigger, nodes, &self.claimed);

        if entries.len() < expected_entries {
            return None;
        }

        let mut paths = Vec::new();
        let mut handles = Vec::new();

        for path in distinct_paths(&entries) {
            match HidDevice::open(&path) {
                Ok(handle) => {
                    paths.push(path);
                    handles.push(handle);
                }
                Err(err) => ctx.log(format!(
                    "{}: cannot open {}: {err}",
                    registration.name,
                    path.display()
                )),
            }
        }

        let probe = probe_reports(&mut handles, reports)?;

        for (path, used) in paths.iter().zip(&probe.in_use) {
            if *used {
                self.claimed.insert(path.clone());
            }
        }

        Some(Found {
            handles: handles.into_iter().map(Some).collect(),
            paths,
            answers: probe.answers,
        })
    }

    fn detect_one(
        &mut self,
        ctx: &mut DetectContext,
        registration: &Registration,
        trigger: &HidDeviceInfo,
        nodes: &[HidDeviceInfo],
    ) -> Option<Box<dyn Device>> {
        let kind = match registration.family {
            Family::Thor300 | Family::Keyboard10c => DeviceKind::Keyboard,
            _ => DeviceKind::Mouse,
        };

        match registration.family {
            Family::Mouse => {
                let reports = [ExpectedReport::with_command(
                    mouse::CONFIG_REPORT_ID,
                    mouse::CONFIG_REPORT_SIZE,
                    mouse::CONFIG_REQUEST.to_vec(),
                )];
                let mut found =
                    self.detect_usages(ctx, registration, trigger, nodes, 3, &reports)?;
                let data_index = found.answers[0].device;
                let command_index = found.answers[0].command?;
                let data_path = found.paths[data_index].clone();
                let command_path = found.paths[command_index].clone();

                if !claim_paths(ctx, &[&data_path, &command_path]) {
                    return None;
                }

                let (data, command) = found.take_pair(data_index, command_index)?;
                let zone = ZoneInfo::fixed("Mouse", 1);
                let info =
                    self.device_info(trigger, registration.name, registration.vendor, kind, zone);
                ctx.log(format!(
                    "{}: configuration on {}, commands on {}",
                    registration.name,
                    data_path.display(),
                    command_path.display()
                ));
                Some(Box::new(mouse::SinowealthMouse::new(info, data, command)))
            }
            Family::ZetFuryPro => {
                let reports = [ExpectedReport::read(
                    zet_fury_pro::STATE_REPORT_ID,
                    zet_fury_pro::STATE_LENGTH,
                )];
                let mut found =
                    self.detect_usages(ctx, registration, trigger, nodes, 5, &reports)?;
                let data_index = found.answers[0].device;

                if !claim_paths(ctx, &[&found.paths[data_index]]) {
                    return None;
                }

                let data = found.take(data_index)?;
                let zone = ZoneInfo::fixed("Mouse", zet_fury_pro::LED_NAMES.len());
                let info =
                    self.device_info(trigger, registration.name, registration.vendor, kind, zone);
                Some(Box::new(zet_fury_pro::ZetFuryPro::new(info, data)))
            }
            Family::GenesisXenon200 => {
                let reports = [
                    ExpectedReport::read(
                        genesis_xenon200::CONFIG_REPORT_ID,
                        genesis_xenon200::CONFIG_REPORT_SIZE,
                    ),
                    ExpectedReport::read(
                        genesis_xenon200::APPLY_REPORT_ID,
                        genesis_xenon200::APPLY_REPORT_SIZE,
                    ),
                ];
                let mut found =
                    self.detect_usages(ctx, registration, trigger, nodes, 5, &reports)?;
                let data_index = found.answers[0].device;
                let command_index = found.answers[1].device;
                let data_path = found.paths[data_index].clone();
                let command_path = found.paths[command_index].clone();

                if !claim_paths(ctx, &[&data_path, &command_path]) {
                    return None;
                }

                let (data, command) = found.take_pair(data_index, command_index)?;
                let zone = ZoneInfo::fixed("Mouse", 1);
                let info =
                    self.device_info(trigger, registration.name, registration.vendor, kind, zone);
                Some(Box::new(genesis_xenon200::GenesisXenon200::new(
                    info, data, command,
                )))
            }
            Family::Keyboard10c => {
                let reports = [ExpectedReport::with_command(
                    keyboard_10c::REPORT_ID,
                    keyboard_10c::REPORT_SIZE,
                    keyboard_10c::model_request(),
                )];
                let mut found =
                    self.detect_usages(ctx, registration, trigger, nodes, 3, &reports)?;
                let data_index = found.answers[0].device;
                let model_id = found.answers[0].response[keyboard_10c::MODEL_ID_OFFSET];
                let data_path = found.paths[data_index].clone();

                let Some(model) = keyboard_10c::model(model_id) else {
                    ctx.log(format!(
                        "{}: unknown model id 0x{model_id:02x}",
                        data_path.display()
                    ));
                    return None;
                };

                if !claim_paths(ctx, &[&data_path]) {
                    return None;
                }

                let data = found.take(data_index)?;
                let zone = ZoneInfo::fixed("Keyboard", model.leds.len());
                let info = self.device_info(trigger, model.name, model.vendor, kind, zone);
                ctx.log(format!(
                    "model 0x{model_id:02x} ({}) on {}",
                    model.name,
                    data_path.display()
                ));
                Some(Box::new(keyboard_10c::Keyboard10c::new(info, data)))
            }
            Family::WirelessDongle | Family::WirelessCable => {
                let handle = open_trigger(ctx, trigger)?;
                let zone = ZoneInfo::fixed("Mouse", 1);
                let info =
                    self.device_info(trigger, registration.name, registration.vendor, kind, zone);
                Some(Box::new(gmow::WirelessMouse::new(info, handle)))
            }
            Family::Thor300 => {
                let handle = open_trigger(ctx, trigger)?;
                let zone = ZoneInfo::fixed("Keyboard", thor300::LEDS.len());
                let info =
                    self.device_info(trigger, registration.name, registration.vendor, kind, zone);
                Some(Box::new(thor300::Thor300::new(info, handle)))
            }
        }
    }
}

/// Claims the nodes a device uses in the detection context.
fn claim_paths(ctx: &mut DetectContext, paths: &[&Path]) -> bool {
    let mut seen: Vec<&Path> = Vec::new();

    for path in paths {
        // Data and command may be the same node
        if seen.contains(path) {
            continue;
        }

        seen.push(path);

        if !ctx.claim(path.display().to_string()) {
            return false;
        }
    }

    true
}

/// Opens the matching node itself (the detectors without `DetectUsages`).
fn open_trigger(ctx: &mut DetectContext, trigger: &HidDeviceInfo) -> Option<HidDevice> {
    if !ctx.claim(trigger.path.display().to_string()) {
        return None;
    }

    match trigger.open() {
        Ok(handle) => Some(handle),
        Err(err) => {
            ctx.log(format!("cannot open {}: {err}", trigger.path.display()));
            None
        }
    }
}

const DRIVER_NAME: &str = "sinowealth";

struct Sinowealth;

impl Driver for Sinowealth {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let nodes: Vec<HidDeviceInfo> = ctx
            .hid_devices()
            .iter()
            .filter(|info| info.vendor_id == SINOWEALTH_VID)
            .cloned()
            .collect();
        let mut run = Run::default();
        let mut devices = Vec::new();

        for registration in &REGISTRATIONS {
            for trigger in nodes.iter().filter(|node| registration.matches(node)) {
                if let Some(device) = run.detect_one(ctx, registration, trigger, &nodes) {
                    devices.push(device);
                }
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        import_with(controller, &hid::enumerate())
    }
}

/// Maps an OpenRGB Sinowealth controller to the id of the node its
/// location names on the running system.
fn import_with(controller: &OpenRgbController, nodes: &[HidDeviceInfo]) -> Option<DeviceConfig> {
    // OpenRGB description -> (LED count in bootrgb, per-LED mode name)
    let (led_count, per_led_mode) = match controller.description.as_str() {
        // Wired (per-LED "Custom") and wireless Glorious mice
        "Sinowealth Device" => (1, Some("Custom")),
        "ZET Fury Pro Mouse Device" => (zet_fury_pro::LED_NAMES.len(), Some("Custom")),
        "Genesis Xenon 200 Mouse Device" => (1, None),
        "Generic Sinowealth Keyboard" => (thor300::LEDS.len(), Some("Custom")),
        "Sinowealth Keyboard Device" => (
            keyboard_10c::model_by_name(&controller.name)?.leds.len(),
            Some("Direct"),
        ),
        _ => return None,
    };
    let path = controller.hid_path()?;
    let node = nodes.iter().find(|node| {
        node.path.as_os_str() == path
            && REGISTRATIONS
                .iter()
                .any(|registration| node.matches(SINOWEALTH_VID, registration.product_id))
    })?;
    let colors = import_colors(controller, per_led_mode, led_count)?;

    Some(DeviceConfig::new(
        node.stable_id(),
        &controller.name,
        colors,
    ))
}

/// The colours to configure: the per-LED colours in the per-LED mode,
/// black for "Off", else the active mode's first colour on every LED.
fn import_colors(
    controller: &OpenRgbController,
    per_led_mode: Option<&str>,
    led_count: usize,
) -> Option<Vec<Rgb>> {
    let mode = controller.active_mode_name()?;

    if mode == "Off" {
        return Some(vec![Rgb::BLACK; led_count]);
    }

    if per_led_mode == Some(mode) && controller.colors.len() == led_count {
        return Some(controller.colors.clone());
    }

    let color = controller
        .modes
        .get(controller.active_mode?)?
        .colors
        .first()
        .copied()?;
    Some(vec![color; led_count])
}

#[cfg(test)]
pub(crate) mod fake {
    //! A scripted feature-report endpoint for the protocol tests.

    use std::collections::HashMap;
    use std::io;

    use super::FeatureIo;

    #[derive(Default)]
    pub struct FakeIo {
        /// Every report sent, in order.
        pub sent: Vec<Vec<u8>>,
        /// Answers by report id; the read copies as much as fits.
        pub answers: HashMap<u8, Vec<u8>>,
        /// Sends fail when set.
        pub refuse_sends: bool,
        /// Number of feature reads.
        pub reads: usize,
    }

    impl FakeIo {
        pub fn answering(id: u8, answer: Vec<u8>) -> FakeIo {
            let mut io = FakeIo::default();
            io.answers.insert(id, answer);
            io
        }
    }

    impl FeatureIo for FakeIo {
        fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
            if self.refuse_sends {
                return Err(io::Error::from_raw_os_error(32));
            }

            self.sent.push(data.to_vec());
            Ok(data.len())
        }

        fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            self.reads += 1;
            let answer = self
                .answers
                .get(&buffer[0])
                .ok_or_else(|| io::Error::from_raw_os_error(32))?;
            let length = answer.len().min(buffer.len());
            buffer[..length].copy_from_slice(&answer[..length]);
            Ok(length)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::fake::FakeIo;
    use super::*;
    use crate::hid::{HidUsage, BUS_USB};
    use crate::openrgb::OpenRgbMode;

    fn node(path: &str, product_id: u16, interface: u8, usages: &[(u16, u16)]) -> HidDeviceInfo {
        HidDeviceInfo {
            path: PathBuf::from(path),
            sysfs_path: PathBuf::new(),
            bus_type: BUS_USB,
            vendor_id: SINOWEALTH_VID,
            product_id,
            interface_number: Some(interface),
            serial: String::new(),
            name: String::new(),
            manufacturer: String::new(),
            product: String::new(),
            physical_path: format!("usb-0000:0d:00.0-3/input{interface}"),
            usages: usages
                .iter()
                .map(|&(page, usage)| HidUsage { page, usage })
                .collect(),
        }
    }

    #[test]
    fn registrations_match_openrgb() {
        let ids: Vec<u16> = REGISTRATIONS.iter().map(|r| r.product_id).collect();
        assert_eq!(
            ids,
            [
                0x0036, 0x0033, 0x0029, 0x1007, 0x2022, 0x2011, 0x2023, 0x2012, 0x1007, 0x0090,
                0x010C
            ]
        );

        let thor = node("/dev/hidraw3", 0x0090, 1, &[(0xFF00, 1)]);
        let thor_wrong_interface = node("/dev/hidraw2", 0x0090, 0, &[(0xFF00, 1)]);
        assert!(REGISTRATIONS[9].matches(&thor));
        assert!(!REGISTRATIONS[9].matches(&thor_wrong_interface));

        // Model O: any usage on page 0xFF00, any interface
        let model_o = node("/dev/hidraw5", 0x0036, 2, &[(0x0001, 6), (0xFF00, 0x0E)]);
        assert!(REGISTRATIONS[0].matches(&model_o));

        // 0x1007: ZET needs interface 1, Genesis does not
        let fury = node("/dev/hidraw6", 0x1007, 0, &[(0xFF00, 1)]);
        assert!(!REGISTRATIONS[3].matches(&fury));
        assert!(REGISTRATIONS[8].matches(&fury));

        // Model O wireless dongle uses usage 1, the others usage 0
        assert!(REGISTRATIONS[4].matches(&node("/dev/hidraw1", 0x2022, 1, &[(0xFFFF, 1)])));
        assert!(!REGISTRATIONS[4].matches(&node("/dev/hidraw1", 0x2022, 1, &[(0xFFFF, 0)])));
        assert!(REGISTRATIONS[6].matches(&node("/dev/hidraw1", 0x2023, 1, &[(0xFFFF, 0)])));
    }

    #[test]
    fn candidates_count_usage_pairs_like_hidapi() {
        let nodes = [
            node("/dev/hidraw4", 0x0036, 0, &[(0x0001, 2)]),
            node("/dev/hidraw5", 0x0036, 1, &[(0xFF00, 1), (0xFF00, 2)]),
            node("/dev/hidraw6", 0x0036, 2, &[(0xFF00, 1)]),
            node("/dev/hidraw7", 0x0033, 1, &[(0xFF00, 1)]),
        ];
        let mut claimed = HashSet::new();
        let entries = candidate_entries(&nodes[1], &nodes, &claimed);

        assert_eq!(
            entries,
            [
                PathBuf::from("/dev/hidraw5"),
                PathBuf::from("/dev/hidraw5"),
                PathBuf::from("/dev/hidraw6")
            ]
        );
        assert_eq!(distinct_paths(&entries).len(), 2);

        claimed.insert(PathBuf::from("/dev/hidraw6"));
        assert_eq!(candidate_entries(&nodes[1], &nodes, &claimed).len(), 2);
    }

    #[test]
    fn probe_takes_the_last_answering_node() {
        let mut handles = vec![
            FakeIo::default(),
            FakeIo::answering(0x04, vec![0x04, 0xAA]),
            FakeIo::answering(0x04, vec![0x04, 0xBB]),
        ];
        handles[0].refuse_sends = true;
        let reports = [ExpectedReport::with_command(
            0x04,
            520,
            vec![0x05, 0x11, 0, 0, 0, 0],
        )];
        let probe = probe_reports(&mut handles, &reports).unwrap();

        assert_eq!(probe.answers[0].device, 2);
        assert_eq!(probe.answers[0].command, Some(2));
        assert_eq!(probe.answers[0].response[1], 0xBB);
        assert_eq!(probe.answers[0].response.len(), 520);
        assert_eq!(probe.in_use, [false, true, true]);
        assert_eq!(handles[1].sent, [vec![0x05, 0x11, 0, 0, 0, 0]]);
    }

    #[test]
    fn probe_needs_every_report() {
        let mut handles = vec![FakeIo::answering(0x04, vec![0x04; 154])];
        let reports = [
            ExpectedReport::read(0x04, 154),
            ExpectedReport::read(0x08, 9),
        ];
        assert_eq!(probe_reports(&mut handles, &reports), None);

        handles[0].answers.insert(0x08, vec![0x08; 9]);
        let probe = probe_reports(&mut handles, &reports).unwrap();
        assert_eq!(probe.answers.len(), 2);
        // Read-only reports send nothing
        assert!(handles[0].sent.is_empty());
    }

    #[test]
    fn detection_without_matching_nodes_finds_nothing() {
        let mut ctx = DetectContext::with_parts(
            Vec::new(),
            vec![node("/dev/hidraw9", 0x0036, 1, &[(0xFF00, 1)])],
            crate::dmi::DmiInfo::default(),
            true,
        );

        // Only one entry on page 0xFF00 where OpenRGB expects three
        assert!(Sinowealth.detect(&mut ctx).is_empty());
    }

    fn controller(
        description: &str,
        name: &str,
        mode: &str,
        colors: Vec<Rgb>,
    ) -> OpenRgbController {
        OpenRgbController {
            name: name.to_string(),
            description: description.to_string(),
            location: "HID: /dev/hidraw5".to_string(),
            active_mode: Some(0),
            modes: vec![OpenRgbMode {
                name: mode.to_string(),
                colors: vec![Rgb::new(1, 2, 3)],
            }],
            colors,
            ..OpenRgbController::default()
        }
    }

    #[test]
    fn imports_openrgb_controllers() {
        let nodes = [node("/dev/hidraw5", 0x0090, 1, &[(0xFF00, 1)])];
        let thor = controller(
            "Generic Sinowealth Keyboard",
            "Genesis Thor 300",
            "Custom",
            vec![Rgb::new(9, 9, 9); 104],
        );
        let config = import_with(&thor, &nodes).unwrap();
        assert_eq!(config.id, "hid:258a:0090:usb-0000:0d:00.0-3");
        assert_eq!(config.colors.len(), 104);

        let static_mode = controller(
            "Generic Sinowealth Keyboard",
            "Genesis Thor 300",
            "Static",
            Vec::new(),
        );
        assert_eq!(
            import_with(&static_mode, &nodes).unwrap().colors,
            vec![Rgb::new(1, 2, 3); 104]
        );

        let off = controller(
            "Generic Sinowealth Keyboard",
            "Genesis Thor 300",
            "Off",
            Vec::new(),
        );
        assert_eq!(
            import_with(&off, &nodes).unwrap().colors,
            vec![Rgb::BLACK; 104]
        );

        let other = controller("Something Else", "Genesis Thor 300", "Custom", Vec::new());
        assert_eq!(import_with(&other, &nodes), None);
    }
}
