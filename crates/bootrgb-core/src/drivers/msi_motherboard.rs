// SPDX-License-Identifier: GPL-2.0-or-later
//
//! MSI Mystic Light motherboards (USB HID), the 112-, 162-, 185- and
//! 761-byte controller generations.
//!
//! Ported from OpenRGB release 1.1, `Controllers/MSIMotherboardController`
//! (Adam Honse and contributors). Board tables are in
//! `msi_motherboard/boards.rs`, packet layouts in
//! `msi_motherboard/protocol.rs`.
//!
//! # Detection
//!
//! OpenRGB `REGISTER_HID_DETECTOR_PU`: vendor 0x1462 with the 109 tested
//! product ids of [`boards::MSI_PIDS`] and usage page 0x0001 / usage 0x00,
//! plus 0DB0:0076 with page 0x0001 / usage 0x00 ("Common") or page 0xFF00 /
//! usage 0x01 ("X870"), any interface (111 registrations). The 13 boards
//! OpenRGB compiles only with `ENABLE_UNTESTED_MYSTIC_LIGHT` (bricking risk)
//! are not matched.
//!
//! The node is opened and its configuration is read with get feature
//! report 0x52 (200-byte buffer). The returned length picks the
//! generation: 185-186 bytes, 162-163, 112-113. Anything else (including a
//! failed read) is a 761-byte controller candidate, for which OpenRGB
//! writes during detection:
//!
//! 1. get feature report 0x50 (290 bytes), "enables subsequent reads",
//! 2. send feature report 0x51 with 760 zero bytes (761 bytes in all); the
//!    controller is accepted when the write succeeds.
//!
//! Here this probe runs only when `"MSI " + DMI board_name` is in the
//! 761-byte board table (OpenRGB probes first and rejects unknown boards
//! afterwards), never in a dry run (the device is then listed unprobed),
//! and the write must actually succeed (OpenRGB casts an error to a huge
//! `size_t` and accepts it).
//!
//! 185-byte boards on the common product id 0x0076 take their board id
//! from the first four hex digits of the USB serial number. The MPG B550
//! GAMING PLUS (0x7C56) needs APROM firmware 6 or newer: only for boards
//! with such a minimum the firmware query `01 B0 CC...` (64-byte output
//! report) is sent and byte 2 of the 64-byte answer compared, exactly the
//! request OpenRGB sends to every board. No other detection writes;
//! OpenRGB's firmware queries of the other boards are informational only.
//!
//! # Colours (`set_colors`)
//!
//! - 112 bytes: OpenRGB "Direct", report 0x52 built from the struct
//!   defaults with the colour of each zone/LED, save flag 0.
//! - 162 bytes: OpenRGB "Direct" is a static effect: the settings read at
//!   detection with each LED set to static, brightness 100 %, save flag 0.
//! - 185 bytes, per board ([`boards::DirectMode`]):
//!   - per LED: once (and after a resize) the enable packet (report 0x52,
//!     onboard effect 0x25, save flag 0), then report 0x53 packets: one
//!     combined packet when JRAINBOW1/2 have at most 40 LEDs and
//!     JRAINBOW3/JCORSAIR at most 120, otherwise the separate header
//!     packets (13 ms apart) followed by the combined one;
//!   - zone based: one report 0x52 with one colour per zone, save flag 0;
//!   - none (and per-LED boards without any per-LED zone): OpenRGB
//!     "Static" with the first colour of each zone: the current settings
//!     are read back and re-sent, then the changed settings, save flag 0.
//! - 761 bytes: once the settings read (get feature 0x51, 500 bytes), the
//!   header setup (report 0x50, 290 bytes, LED counts) when the sizes
//!   changed, then one report 0x51 per output (JAF, JARGB 1-3, IO shield).
//!
//! The save flag (last byte of the 0x52 packets, "save to flash") is
//! always 0; OpenRGB's "Save to device" (`DeviceSaveMode()`, the
//! `MODE_FLAG_MANUAL_SAVE` of every effect) is not ported.
//!
//! # Lighting modes
//!
//! The lists of `SetupModes()` (`msi_motherboard/modes.rs`): 22 modes on
//! 112 bytes, 21 on 162 bytes (its "Direct" is the static effect with a
//! brightness), 23 on 185 bytes (22 without "Direct" on boards without a
//! direct mode) and only "Direct" on 761 bytes. Speed is 0-2, brightness
//! 0-10 as in OpenRGB. `set_mode` sends what `DeviceUpdateMode()` sends:
//!
//! - "Direct" (`MSI_MODE_DIRECT_DUMMY`): what `set_colors` does; on
//!   185-byte per-LED boards the enable packet is sent again first, as
//!   `SetDirectMode(true)` does.
//! - every other mode: `SetMode()` and `SetZoneColor()` with the per-LED
//!   colours on the settings OpenRGB keeps (112/162 bytes: every LED; 185
//!   bytes: the first LED of every zone with LEDs) and one report 0x52 with
//!   the save flag 0; on 185 bytes the controller's current settings are
//!   read back and re-sent first, as in `Update()`. The settings stay with
//!   the device, like OpenRGB's `data`, so later modes build on them.
//!
//! OpenRGB's `GetDeviceConfig()`, which copies the speed, brightness and
//! colour mode the board runs at start into the matching mode, is not
//! ported: the initial settings are the constructor's, whatever the board
//! ran before.
//!
//! # Zones
//!
//! As in OpenRGB. Resizable ARGB headers start with 0 LEDs. On zone-based
//! 185-byte boards OpenRGB gives the ARGB headers an "effects only" size
//! (0-30) and at most one LED; here they are fixed one-LED zones (the size
//! is not sent in that mode), and an OpenRGB profile with size 0 imports
//! as black, which is what OpenRGB sends for them.

mod boards;
mod modes;
mod protocol;

use std::io;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::Duration;

use crate::config::DeviceConfig;
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::hid::{self, HidDevice, HidDeviceInfo};
use crate::mode::{ColorMode, ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

use boards::{Board185, Board761, DirectMode};
use protocol::{Effect, Layout185};

const DRIVER_NAME: &str = "msi_motherboard";
const VENDOR: &str = "MSI";
/// Prefix of OpenRGB's controller descriptions ("... (185-byte)").
const DESCRIPTION_PREFIX: &str = "MSI Mystic Light Device";

const USAGE_PAGE: u16 = 0x0001;
const USAGE: u16 = 0x00;
const USAGE_PAGE_X870: u16 = 0xFF00;
const USAGE_X870: u16 = 0x01;

/// OpenRGB's `temp_buffer` for the first configuration read.
const PROBE_BUFFER: usize = 200;
const SETTINGS_SIZE_761: usize = 500;
const SETUP_READ_SIZE_761: usize = 290;
const FIRMWARE_TIMEOUT: Duration = Duration::from_millis(1000);
const PER_LED_PACKET_GAP: Duration = Duration::from_millis(13);
/// OpenRGB "effects only" ARGB size range of zone-based boards.
const ZONE_BASED_ARGB_MAX: usize = 30;

/// The HID calls the controllers need; a mock implements it in the tests.
trait Transport {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize>;
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize>;
    fn write(&mut self, data: &[u8]) -> io::Result<usize>;
    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
    fn pause(&mut self, duration: Duration);
}

impl Transport for HidDevice {
    fn send_feature(&mut self, data: &[u8]) -> io::Result<usize> {
        self.send_feature_report(data)
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }

    fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        HidDevice::write(self, data)
    }

    fn read(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }

    fn pause(&mut self, duration: Duration) {
        thread::sleep(duration);
    }
}

/// The controller generation and its state.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Controller {
    V112 {
        settings: Vec<u8>,
    },
    V162 {
        settings: Vec<u8>,
    },
    V185 {
        layout: Layout185,
        settings: Vec<u8>,
        firmware: Option<u8>,
        per_led_enabled: bool,
    },
    V761 {
        board: Board761,
        probed: bool,
        settings_read: bool,
        setup_dirty: bool,
    },
}

impl Controller {
    fn size_label(&self) -> &'static str {
        match self {
            Controller::V112 { .. } => "112-byte",
            Controller::V162 { .. } => "162-byte",
            Controller::V185 { .. } => "185-byte",
            Controller::V761 { .. } => "761-byte",
        }
    }
}

fn zone_name(zone: u8, generation_761: bool) -> &'static str {
    use protocol::*;

    match zone {
        ZONE_J_RGB_1 => "JRGB1",
        ZONE_J_RGB_2 => "JRGB2",
        ZONE_J_RAINBOW_1 => "JRAINBOW1",
        ZONE_J_RAINBOW_2 => "JRAINBOW2",
        ZONE_J_RAINBOW_3 => "JRAINBOW3",
        ZONE_J_CORSAIR => "JCORSAIR",
        ZONE_J_PIPE_1 if generation_761 => "IO Shield",
        ZONE_J_PIPE_1 => "PIPE1",
        ZONE_J_PIPE_2 => "PIPE2",
        ZONE_JAF => "JAF",
        ZONE_JARGB_1 => "JARGB 1",
        ZONE_JARGB_2 => "JARGB 2",
        ZONE_JARGB_3 => "JARGB 3",
        _ => "ONBOARD",
    }
}

fn is_argb_185(zone: u8) -> bool {
    use protocol::*;

    matches!(
        zone,
        ZONE_J_RAINBOW_1 | ZONE_J_RAINBOW_2 | ZONE_J_RAINBOW_3 | ZONE_J_CORSAIR
    )
}

/// The zones of a controller, in OpenRGB's order, with their types.
fn zones_of(controller: &Controller, pid: u16) -> Vec<(u8, ZoneInfo)> {
    use protocol::*;

    match controller {
        Controller::V112 { .. } => boards::ZONES_112
            .iter()
            .map(|&zone| {
                let leds = if zone == ZONE_ON_BOARD_LED_0 {
                    boards::ONBOARD_LEDS_112
                } else {
                    1
                };
                (zone, legacy_zone(zone, leds))
            })
            .collect(),
        Controller::V162 { .. } => {
            let board = boards::board_162(pid);
            board
                .zones
                .iter()
                .map(|&zone| {
                    let leds = if zone == ZONE_ON_BOARD_LED_0 {
                        board.onboard_leds
                    } else {
                        1
                    };
                    (zone, legacy_zone(zone, leds))
                })
                .collect()
        }
        Controller::V185 { layout, .. } => layout
            .board
            .zones
            .iter()
            .map(|&zone| {
                let name = zone_name(zone, false);
                let max = layout.max_direct_leds(zone);
                let info = if !is_argb_185(zone) {
                    ZoneInfo::fixed(name, max)
                } else if layout.board.direct == DirectMode::ZoneBased {
                    ZoneInfo::fixed(name, 1)
                } else {
                    ZoneInfo::resizable(name, 0, 0, max)
                };
                (zone, info)
            })
            .collect(),
        Controller::V761 { board, .. } => board
            .zones
            .iter()
            .map(|&zone| {
                let name = zone_name(zone, true);
                let info = if zone == ZONE_J_PIPE_1 {
                    ZoneInfo::fixed(name, board.pipe1_leds)
                } else {
                    ZoneInfo::resizable(name, 0, 0, protocol::MAX_LEDS_761)
                };
                (zone, info)
            })
            .collect(),
    }
}

/// 112/162-byte zone names ("Onboard LEDs" instead of "ONBOARD").
fn legacy_zone(zone: u8, leds: usize) -> ZoneInfo {
    let name = if zone == protocol::ZONE_ON_BOARD_LED_0 {
        "Onboard LEDs"
    } else {
        zone_name(zone, false)
    };
    ZoneInfo::fixed(name, leds)
}

/// `std::stoi(serial.substr(0, 4), nullptr, 16)`: the virtual product id
/// of a common-PID board.
fn board_id_from_serial(serial: &str) -> Option<u16> {
    let head: String = serial.chars().take(4).collect();
    let text = head.trim_start();
    let text = text
        .strip_prefix("0x")
        .or_else(|| text.strip_prefix("0X"))
        .unwrap_or(text);
    let digits: String = text.chars().take_while(char::is_ascii_hexdigit).collect();

    if digits.is_empty() {
        return None;
    }

    u16::from_str_radix(&digits, 16).ok()
}

/// What a probe found.
#[derive(Debug, PartialEq, Eq)]
struct Identified {
    controller: Controller,
    /// The board id the tables were looked up with.
    pid: u16,
}

/// Reads the APROM firmware version byte (0 when there is no answer).
fn read_firmware<T: Transport>(transport: &mut T) -> io::Result<u8> {
    transport.write(&protocol::firmware_request())?;
    let mut response = [0u8; 64];
    transport.read(&mut response, FIRMWARE_TIMEOUT)?;
    Ok(response[2])
}

/// OpenRGB `DetectMSIMotherboardControllers` after the device is open.
fn identify<T: Transport>(
    transport: &mut T,
    product_id: u16,
    serial: &str,
    dmi_name: &str,
    dry_run: bool,
) -> Result<Identified, String> {
    let mut buffer = [0u8; PROBE_BUFFER];
    buffer[0] = protocol::REPORT_CONFIG;
    let length = transport.get_feature(&mut buffer).ok();
    let fits = |size: usize| length.is_some_and(|length| (size..=size + 1).contains(&length));

    if fits(protocol::SIZE_185) {
        let pid = if product_id == boards::COMMON_PID {
            board_id_from_serial(serial)
                .ok_or_else(|| format!("no board id in serial number \"{serial}\""))?
        } else {
            product_id
        };
        let board = boards::board_185(pid);
        let mut firmware = None;

        if let Some(board) = board.filter(|board| board.minimum_firmware > 0) {
            let version =
                read_firmware(transport).map_err(|err| format!("firmware query failed: {err}"))?;
            firmware = Some(version);

            if version < board.minimum_firmware {
                return Err(format!(
                    "firmware {}.{} is below the supported minimum {}.{}, skipped",
                    version >> 4,
                    version & 0x0F,
                    board.minimum_firmware >> 4,
                    board.minimum_firmware & 0x0F
                ));
            }
        }

        let board = board.unwrap_or(Board185 {
            pid,
            ..boards::DEFAULT_185
        });
        let layout = Layout185::new(board, pid);
        let mut settings = protocol::settings_packet(&buffer, protocol::SIZE_185);
        // SetupZones(): every ARGB header starts with 0 LEDs.
        let sizes: Vec<(u8, usize)> = board.zones.iter().map(|&zone| (zone, 0)).collect();
        layout.set_led_counts(&mut settings, &sizes);

        return Ok(Identified {
            controller: Controller::V185 {
                layout,
                settings,
                firmware,
                per_led_enabled: false,
            },
            pid,
        });
    }

    if fits(protocol::SIZE_162) {
        return Ok(Identified {
            controller: Controller::V162 {
                settings: protocol::settings_packet(&buffer, protocol::SIZE_162),
            },
            pid: product_id,
        });
    }

    if fits(protocol::SIZE_112) {
        return Ok(Identified {
            controller: Controller::V112 {
                settings: protocol::settings_packet(&buffer, protocol::SIZE_112),
            },
            pid: product_id,
        });
    }

    let length_text = length.map_or("an error".to_string(), |length| format!("{length} bytes"));
    let Some(board) = boards::board_761(dmi_name) else {
        return Err(format!(
            "configuration read returned {length_text} and \"{dmi_name}\" is not a known 761-byte board"
        ));
    };

    if !dry_run {
        let mut probe = [0u8; protocol::PROBE_SIZE_761];
        probe[0] = protocol::REPORT_SETUP_761;
        // OpenRGB: "Using this enables subsequent reads to work".
        let _ = transport.get_feature(&mut probe[..SETUP_READ_SIZE_761]);

        probe.fill(0);
        probe[0] = protocol::REPORT_PER_LED_761;

        match transport.send_feature(&probe) {
            Ok(written) if written > 0 => {}
            Ok(_) => return Err("761-byte probe was not accepted".to_string()),
            Err(err) => return Err(format!("761-byte probe failed: {err}")),
        }
    }

    Ok(Identified {
        controller: Controller::V761 {
            board,
            probed: !dry_run,
            settings_read: false,
            setup_dirty: true,
        },
        pid: product_id,
    })
}

/// A detected Mystic Light controller.
struct MysticLightDevice<T: Transport> {
    info: DeviceInfo,
    zone_types: Vec<u8>,
    controller: Controller,
    transport: T,
}

impl<T: Transport> MysticLightDevice<T> {
    fn new(
        info: DeviceInfo,
        zones: Vec<(u8, ZoneInfo)>,
        controller: Controller,
        transport: T,
    ) -> Self {
        let (zone_types, zone_infos): (Vec<u8>, Vec<ZoneInfo>) = zones.into_iter().unzip();

        MysticLightDevice {
            info: DeviceInfo {
                zones: zone_infos,
                ..info
            },
            zone_types,
            controller,
            transport,
        }
    }

    /// `(zone type, colours)` of every zone; `colors` holds
    /// `info.led_count()` colours.
    fn split<'a>(&self, colors: &'a [Rgb]) -> Vec<(u8, &'a [Rgb])> {
        let mut zones: Vec<(u8, &[Rgb])> = Vec::with_capacity(self.zone_types.len());
        let mut start = 0;

        for (&zone, info) in self.zone_types.iter().zip(&self.info.zones) {
            zones.push((zone, &colors[start..start + info.led_count]));
            start += info.led_count;
        }

        zones
    }

    fn show(&mut self, colors: &[Rgb]) -> io::Result<()> {
        let zones = self.split(colors);

        match &mut self.controller {
            Controller::V112 { .. } => {
                let packet = protocol::direct_packet_112(&zones);
                self.transport.send_feature(&packet)?;
            }
            Controller::V162 { settings } => {
                let packet = protocol::static_packet_162(settings, &zones);
                self.transport.send_feature(&packet)?;
                *settings = packet;
            }
            Controller::V185 {
                layout,
                settings,
                per_led_enabled,
                ..
            } => {
                let layout = *layout;

                match layout.board.direct {
                    DirectMode::PerLed if layout.has_per_led_zones() => {
                        let sync = layout.sync_mode(settings);

                        if !*per_led_enabled {
                            let enable = layout.enable_per_led_packet(sync);
                            self.transport.send_feature(&enable)?;
                            *per_led_enabled = true;
                        }

                        let packets = layout.per_led_packets(sync, &zones);
                        let last = packets.len() - 1;

                        for (index, packet) in packets.iter().enumerate() {
                            self.transport.send_feature(packet)?;

                            if index != last {
                                self.transport.pause(PER_LED_PACKET_GAP);
                            }
                        }
                    }
                    DirectMode::ZoneBased => {
                        let packet = layout.zone_based_packet(&zones);
                        self.transport.send_feature(&packet)?;
                    }
                    _ => {
                        let packet = layout.static_packet(settings, &zones);
                        send_settings_185(&mut self.transport, &packet)?;
                        *settings = packet;
                    }
                }
            }
            Controller::V761 {
                board,
                settings_read,
                setup_dirty,
                ..
            } => {
                if !*settings_read {
                    let mut buffer = [0u8; SETTINGS_SIZE_761];
                    buffer[0] = protocol::REPORT_PER_LED_761;
                    let _ = self.transport.get_feature(&mut buffer);
                    *settings_read = true;
                }

                if *setup_dirty {
                    let sizes: Vec<(u8, usize)> = zones
                        .iter()
                        .map(|&(zone, colors)| (zone, colors.len()))
                        .collect();
                    self.transport
                        .send_feature(&protocol::setup_packet_761(&sizes))?;
                    *setup_dirty = false;
                }

                let pipe1_leds = board.pipe1_leds;

                for packet in protocol::per_led_packets_761(&zones, pipe1_leds) {
                    if protocol::send_packet_761(&packet, pipe1_leds) {
                        self.transport.send_feature(&packet.bytes)?;
                    }
                }
            }
        }

        Ok(())
    }
}

impl<T: Transport> MysticLightDevice<T> {
    /// `DeviceUpdateMode()` of an effect: `SetMode()` and `SetZoneColor()`
    /// on the kept settings, then `Update(false)`.
    fn show_effect(&mut self, effect: Effect, colors: &[Rgb]) -> Result<(), Error> {
        use protocol::{zone_offset_112, zone_offset_162, SIZE_112, SIZE_162};

        let zones = self.split(colors);
        let result = match &mut self.controller {
            Controller::V112 { settings } => {
                let packet = protocol::legacy_mode_packet(
                    settings,
                    SIZE_112,
                    zone_offset_112,
                    &zones,
                    effect,
                );
                let result = self.transport.send_feature(&packet).map(drop);
                *settings = packet;
                result
            }
            Controller::V162 { settings } => {
                let packet = protocol::legacy_mode_packet(
                    settings,
                    SIZE_162,
                    zone_offset_162,
                    &zones,
                    effect,
                );
                let result = self.transport.send_feature(&packet).map(drop);
                *settings = packet;
                result
            }
            Controller::V185 {
                layout,
                settings,
                per_led_enabled,
                ..
            } => {
                // SetDirectMode(false): per-LED data must be enabled again.
                *per_led_enabled = false;
                let packet = layout.mode_packet(settings, &zones, effect);
                let result = send_settings_185(&mut self.transport, &packet);
                *settings = packet;
                result
            }
            Controller::V761 { .. } => {
                return Err(Error::unsupported(format!(
                    "{}: the 761-byte controller has no effects",
                    self.info.name
                )))
            }
        };

        result.map_err(|err| Error::io(format!("writing the mode of {}", self.info.name), err))
    }

    #[cfg(test)]
    fn transport(&self) -> &T {
        &self.transport
    }
}

impl<T: Transport + Send> Device for MysticLightDevice<T> {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let expected = self.info.led_count();

        if colors.len() != expected {
            return Err(Error::config(format!(
                "{}: expected {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        if let Controller::V761 { probed: false, .. } = self.controller {
            return Err(Error::unsupported(format!(
                "{}: listed by a dry run without the 761-byte probe",
                self.info.name
            )));
        }

        self.show(colors)
            .map_err(|err| Error::io(format!("writing the colours of {}", self.info.name), err))
    }

    fn resize_zone(&mut self, zone: usize, leds: usize) -> Result<(), Error> {
        let name = &self.info.name;
        let Some(info) = self.info.zones.get_mut(zone) else {
            return Err(Error::NotFound(format!("{name}: no zone {zone}")));
        };
        let Some((min, max)) = info.resizable else {
            return Err(Error::unsupported(format!(
                "{name}: zone {} has a fixed size",
                info.name
            )));
        };

        if !(min..=max).contains(&leds) {
            return Err(Error::config(format!(
                "{name}: zone {} takes {min} to {max} LEDs, not {leds}",
                info.name
            )));
        }

        let changed = info.led_count != leds;
        info.led_count = leds;
        let zone_type = self.zone_types[zone];

        match &mut self.controller {
            Controller::V185 {
                layout,
                settings,
                per_led_enabled,
                ..
            } => {
                // SetZoneLEDCount(): the size byte, then the per-LED
                // protocol is selected (and enabled) again.
                layout.set_led_counts(settings, &[(zone_type, leds)]);
                *per_led_enabled = false;
            }
            Controller::V761 { setup_dirty, .. } if changed => *setup_dirty = true,
            _ => {}
        }

        Ok(())
    }

    fn modes(&self) -> Vec<ModeInfo> {
        match &self.controller {
            Controller::V112 { .. } => modes::modes_112(),
            Controller::V162 { .. } => modes::modes_162(),
            Controller::V185 { layout, .. } => {
                modes::modes_185(layout.board.direct != DirectMode::Disabled)
            }
            Controller::V761 { .. } => modes::modes_761(),
        }
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let Some(mode) = self.modes().into_iter().nth(index) else {
            return Err(Error::NotFound(format!(
                "{}: no mode {index}",
                self.info.name
            )));
        };

        if mode.value == u32::from(protocol::MODE_DIRECT_DUMMY) {
            // SetDirectMode(true) sends the per-LED enable packet again.
            if let Controller::V185 {
                per_led_enabled, ..
            } = &mut self.controller
            {
                *per_led_enabled = false;
            }
            return self.set_colors(colors);
        }

        // The colours go into the packet whatever the colour mode, as in
        // OpenRGB; with random colours the custom colour flag is cleared.
        let expected = self.info.led_count();
        let black;
        let colors = if colors.len() == expected {
            colors
        } else if settings.color_mode == ColorMode::PerLed {
            return Err(Error::config(format!(
                "{}: expected {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        } else {
            black = vec![Rgb::BLACK; expected];
            &black
        };

        let effect = Effect {
            mode: mode.value as u8,
            speed: settings.speed.min(u32::from(u8::MAX)) as u8,
            brightness: settings.brightness.min(u32::from(u8::MAX)) as u8,
            random: settings.color_mode == ColorMode::Random,
        };

        self.show_effect(effect, colors)
    }
}

fn is_supported(info: &HidDeviceInfo) -> bool {
    let msi = info.vendor_id == boards::MSI_VID
        && boards::MSI_PIDS.contains(&info.product_id)
        && info.has_usage(USAGE_PAGE, USAGE);
    let common = info.matches(boards::COMMON_VID, boards::COMMON_PID)
        && (info.has_usage(USAGE_PAGE, USAGE) || info.has_usage(USAGE_PAGE_X870, USAGE_X870));

    msi || common
}

/// `Update(false)` of the 185-byte controller outside direct mode: the
/// controller's own settings are read back and sent first (unsaved), then
/// the new ones, as Mystic Light does.
fn send_settings_185<T: Transport>(transport: &mut T, packet: &[u8]) -> io::Result<()> {
    let mut current = packet.to_vec();
    let _ = transport.get_feature(&mut current);
    current[0] = protocol::REPORT_CONFIG;
    current[protocol::SIZE_185 - 1] = 0;
    transport.send_feature(&current)?;
    transport.send_feature(packet)?;
    Ok(())
}

/// `ReadName()` of the 761-byte controller: USB manufacturer and product.
fn name_761(info: &HidDeviceInfo, fallback: &str) -> String {
    let name = format!("{} {}", info.manufacturer, info.product);
    let name = name.trim();

    if name.is_empty() {
        fallback.to_string()
    } else {
        name.to_string()
    }
}

struct MsiMotherboardDriver;

impl MsiMotherboardDriver {
    fn probe(
        &self,
        ctx: &mut DetectContext,
        info: &HidDeviceInfo,
        id: String,
    ) -> Option<Box<dyn Device>> {
        let path = info.path.display().to_string();

        let mut hid = match info.open() {
            Ok(hid) => hid,
            Err(err) => {
                ctx.log(format!("{path}: cannot open: {err}"));
                return None;
            }
        };

        let dmi_name = format!("MSI {}", ctx.dmi().board_name);
        let identified = match identify(
            &mut hid,
            info.product_id,
            &info.serial,
            &dmi_name,
            ctx.dry_run,
        ) {
            Ok(identified) => identified,
            Err(message) => {
                ctx.log(format!("{path}: {message}"));
                return None;
            }
        };

        let device = build_device(info, &dmi_name, id, identified, hid);
        ctx.log(format!(
            "{path}: {} ({})",
            device.info.name, device.info.location
        ));
        Some(Box::new(device))
    }
}

fn build_device<T: Transport>(
    info: &HidDeviceInfo,
    dmi_name: &str,
    id: String,
    identified: Identified,
    transport: T,
) -> MysticLightDevice<T> {
    let Identified { controller, pid } = identified;
    let mut location = format!(
        "{}, Mystic Light {}",
        info.location(),
        controller.size_label()
    );

    let name = match &controller {
        Controller::V761 { probed, .. } => {
            if !probed {
                location.push_str(", not probed (dry run)");
            }
            name_761(info, dmi_name)
        }
        Controller::V185 {
            layout, firmware, ..
        } => {
            location.push_str(&format!(", board 0x{pid:04X}"));
            if let Some(version) = firmware {
                location.push_str(&format!(", APROM {}.{}", version >> 4, version & 0x0F));
            }
            if boards::board_185(layout.board.pid).is_none() {
                location.push_str(", untested board (defaults)");
            }
            dmi_name.to_string()
        }
        _ => dmi_name.to_string(),
    };

    let zones = zones_of(&controller, pid);
    let device_info = DeviceInfo {
        id,
        name,
        vendor: VENDOR.to_string(),
        kind: DeviceKind::Motherboard,
        location,
        driver: DRIVER_NAME.to_string(),
        zones: Vec::new(),
    };

    MysticLightDevice::new(device_info, zones, controller, transport)
}

impl Driver for MsiMotherboardDriver {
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
            if !ctx.claim(info.path.display().to_string()) {
                continue;
            }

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

            if let Some(device) = self.probe(ctx, info, id) {
                devices.push(device);
            }
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if controller.vendor != VENDOR || !controller.description.starts_with(DESCRIPTION_PREFIX) {
            return None;
        }

        // The hidraw number is only valid in the boot the profile was saved
        // in; the node must still be one of our controllers.
        let path = controller.hid_path()?;
        let node = Path::new(path).file_name()?.to_str()?;
        let info = hid::read_device_info(
            &Path::new("/sys/class/hidraw").join(node),
            PathBuf::from(path),
        )?;

        if !is_supported(&info) {
            return None;
        }

        import_colors(controller).map(|colors| DeviceConfig {
            zone_sizes: controller.zone_sizes(),
            ..DeviceConfig::new(info.stable_id(), controller.name.clone(), colors)
        })
    }
}

/// OpenRGB's per-LED colours mapped to this driver's zones: an "effects
/// only" ARGB zone (zone-based 185-byte boards, size 0-30) has at most one
/// LED in OpenRGB and exactly one here, black when OpenRGB had none.
fn import_colors(controller: &OpenRgbController) -> Option<Vec<Rgb>> {
    let colors = controller.effective_colors();
    let mut result = Vec::new();
    let mut position = 0;

    for zone in &controller.zones {
        if zone.leds_min == 0 && zone.leds_max == ZONE_BASED_ARGB_MAX {
            let used = zone.leds_count.min(1);
            let color = if used == 1 {
                colors.get(position).copied().unwrap_or(Rgb::BLACK)
            } else {
                Rgb::BLACK
            };
            result.push(color);
            position += used;
        } else {
            for index in 0..zone.leds_count {
                result.push(colors.get(position + index).copied().unwrap_or(Rgb::BLACK));
            }
            position += zone.leds_count;
        }
    }

    (!result.is_empty()).then_some(result)
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(MsiMotherboardDriver)]
}

#[cfg(test)]
mod tests;
