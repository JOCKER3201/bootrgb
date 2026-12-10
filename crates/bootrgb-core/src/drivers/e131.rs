// SPDX-License-Identifier: GPL-2.0-or-later
//
//! E1.31 (sACN, ANSI streaming ACN) LED controllers and strips, sent as
//! UDP datagrams.
//!
//! Ported from OpenRGB release 1.1, `Controllers/E131Controller` (Adam
//! Honse). The wire format is the one of OpenRGB's bundled libe131
//! (ANSI E1.31-2016 root, framing and DMP layers, priority 100, empty
//! source name and CID, one packet per universe), written out here without
//! the library.
//!
//! # Endpoints come from the configuration
//!
//! Nothing is probed. The driver reads a list of endpoints from the first
//! of these files that contains one: the user configuration
//! (`config::user_config_path()`), the system configuration
//! (`config::system_config_path()`) and OpenRGB's own `OpenRGB.json`
//! (`$XDG_CONFIG_HOME/OpenRGB/OpenRGB.json`, `~/.config/OpenRGB/...`).
//! bootrgb files use the top-level key `e131_devices`, OpenRGB's the
//! `E131Devices` object with a `devices` list; both hold the same entries:
//!
//! ```json
//! "e131_devices": [
//!   { "name": "Shelf", "ip": "192.168.1.50", "num_leds": 60,
//!     "start_universe": 1, "start_channel": 1, "universe_size": 512,
//!     "keepalive_time": 0 }
//! ]
//! ```
//!
//! `ip` empty or missing means multicast (`239.255.<universe>`); an IPv4
//! address or a host name means unicast to port 5568. Defaults, as in
//! OpenRGB: `start_universe` 1, `start_channel` 1, `universe_size` 512,
//! `keepalive_time` 0. Entries that cannot work (no LEDs, a universe size
//! outside 1..=512, a start channel beyond the universe, universes outside
//! 1..=63999, an unresolvable host name) are skipped with a log message.
//!
//! Entries of the same destination whose universe ranges overlap are
//! combined into one controller with one zone per entry, exactly like
//! OpenRGB's `DetectE131Controllers`, because they share packets. The
//! controller is named after its only entry, or `E1.31 Device Group (<ip>)`.
//!
//! Device id: `e131:<ip or multicast>:<start universe>:<start channel>` of
//! the group's first entry.
//!
//! # Colours
//!
//! One datagram per universe of the group, every [`Device::set_colors`]
//! call: red, green, blue per LED from the entry's start channel on,
//! continuing in the next universe when the LEDs do not fit. The sequence
//! number increments per datagram. OpenRGB's keepalive thread (resending
//! the last frame every `keepalive_time` ms) is not ported: the boot tool
//! exits after applying, so `keepalive_time` is read and ignored.
//!
//! Like OpenRGB, the number of universes of an entry is
//! `ceil((3 * num_leds + start_channel) / universe_size)`, which can send
//! one all-zero universe more than the data needs.

use std::env;
use std::fs;
use std::io;
use std::net::{Ipv4Addr, SocketAddrV4, ToSocketAddrs, UdpSocket};
use std::path::PathBuf;

use crate::config::{self, DeviceConfig};
use crate::detect::{DetectContext, Driver};
use crate::device::{Device, DeviceInfo, DeviceKind, Rgb, ZoneInfo};
use crate::error::Error;
use crate::json::{self, Value};
use crate::mode::{ModeInfo, ModeSettings};
use crate::openrgb::OpenRgbController;

const DRIVER_NAME: &str = "e131";
const VENDOR: &str = "E1.31";
/// OpenRGB `E131_DEFAULT_PORT`.
const PORT: u16 = 5568;
/// OpenRGB `E131_DEFAULT_PRIORITY`.
const PRIORITY: u8 = 0x64;
const MAX_UNIVERSE: u32 = 63_999;
/// Slots of a full universe.
const MAX_SLOTS: u32 = 512;
/// More LEDs than 63999 universes can hold; also keeps the slot arithmetic
/// of [`Endpoint::universe_count`] far from overflowing.
const MAX_LEDS: u32 = 11_000_000;

/// One `e131_devices` entry (OpenRGB `E131Device`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Endpoint {
    pub name: String,
    /// Empty = multicast.
    pub ip: String,
    pub num_leds: u32,
    pub start_channel: u32,
    pub start_universe: u32,
    /// Read for compatibility, not used (no keepalive thread).
    pub keepalive_time: u32,
    pub universe_size: u32,
}

impl Endpoint {
    /// Universes this entry sends, OpenRGB's `total_universes`.
    fn universe_count(&self) -> u32 {
        (self.num_leds * 3 + self.start_channel).div_ceil(self.universe_size)
    }

    /// Why the entry cannot be used, if it cannot.
    fn problem(&self) -> Option<String> {
        if self.num_leds == 0 || self.num_leds > MAX_LEDS {
            return Some(format!(
                "num_leds {} is outside 1..={MAX_LEDS}",
                self.num_leds
            ));
        }

        if self.universe_size == 0 || self.universe_size > MAX_SLOTS {
            return Some(format!(
                "universe_size {} is outside 1..={MAX_SLOTS}",
                self.universe_size
            ));
        }

        if self.start_channel == 0 || self.start_channel > self.universe_size {
            return Some(format!(
                "start_channel {} is outside 1..={}",
                self.start_channel, self.universe_size
            ));
        }

        if self.start_universe == 0
            || self.start_universe + self.universe_count() - 1 > MAX_UNIVERSE
        {
            return Some(format!(
                "universes {}..={} are outside 1..={MAX_UNIVERSE}",
                self.start_universe,
                self.start_universe + self.universe_count() - 1
            ));
        }

        None
    }
}

fn number_field(entry: &Value, key: &str, default: u32) -> Result<u32, String> {
    match entry.get(key) {
        None | Some(Value::Null) => Ok(default),
        Some(Value::Number(number))
            if *number >= 0.0 && number.fract() == 0.0 && *number <= f64::from(u32::MAX) =>
        {
            Ok(*number as u32)
        }
        Some(_) => Err(format!("`{key}` must be a non-negative integer")),
    }
}

fn parse_endpoint(entry: &Value) -> Result<Endpoint, String> {
    let text = |key: &str| match entry.get(key) {
        None | Some(Value::Null) => Ok(String::new()),
        Some(Value::String(text)) => Ok(text.clone()),
        Some(_) => Err(format!("`{key}` must be a string")),
    };

    Ok(Endpoint {
        name: text("name")?,
        ip: text("ip")?,
        num_leds: number_field(entry, "num_leds", 0)?,
        start_channel: number_field(entry, "start_channel", 1)?,
        start_universe: number_field(entry, "start_universe", 1)?,
        keepalive_time: number_field(entry, "keepalive_time", 0)?,
        universe_size: number_field(entry, "universe_size", 512)?,
    })
}

/// The endpoint list of a parsed configuration or OpenRGB settings file:
/// `e131_devices`, else `E131Devices.devices`. `None` when the file has no
/// list; entries that are malformed are reported in the second value.
fn parse_endpoints(root: &Value) -> Option<(Vec<Endpoint>, Vec<String>)> {
    let list = root
        .get("e131_devices")
        .or_else(|| root.get("E131Devices").and_then(|v| v.get("devices")))?
        .as_array()?;
    let mut endpoints = Vec::new();
    let mut problems = Vec::new();

    for (index, entry) in list.iter().enumerate() {
        match parse_endpoint(entry) {
            Ok(endpoint) => endpoints.push(endpoint),
            Err(problem) => problems.push(format!("entry {index}: {problem}")),
        }
    }

    Some((endpoints, problems))
}

/// Port of the grouping loop of `DetectE131Controllers`: an entry joins the
/// first list that has an entry of the same address with an overlapping
/// universe range (using 512-slot universes for the range, as OpenRGB does).
pub fn group_endpoints(endpoints: &[Endpoint]) -> Vec<Vec<Endpoint>> {
    let range = |endpoint: &Endpoint| {
        let slots = u64::from(endpoint.start_channel) + 3 * u64::from(endpoint.num_leds);
        let start = u64::from(endpoint.start_universe);

        (start, start + slots.saturating_sub(2) / 512)
    };
    let mut lists: Vec<Vec<Endpoint>> = Vec::new();

    for endpoint in endpoints {
        let (start, end) = range(endpoint);
        let existing = lists.iter().position(|list| {
            list.iter().any(|other| {
                let (other_start, other_end) = range(other);

                other.ip == endpoint.ip && !(end < other_start || other_end < start)
            })
        });

        match existing {
            Some(index) => lists[index].push(endpoint.clone()),
            None => lists.push(vec![endpoint.clone()]),
        }
    }

    lists
}

/// OpenRGB's controller name for a group.
fn group_name(group: &[Endpoint]) -> String {
    if group.len() == 1 {
        group[0].name.clone()
    } else if group[0].ip.is_empty() {
        "E1.31 Device Group".to_string()
    } else {
        format!("E1.31 Device Group ({})", group[0].ip)
    }
}

/// The universes of a group in OpenRGB's order (first use).
fn universe_list(group: &[Endpoint]) -> Vec<u32> {
    let mut universes = Vec::new();

    for endpoint in group {
        for offset in 0..endpoint.universe_count() {
            let universe = endpoint.start_universe + offset;

            if !universes.contains(&universe) {
                universes.push(universe);
            }
        }
    }

    universes
}

/// OpenRGB's location string, e.g. `E1.31: Unicast 10.0.0.5, Universes 1, 2`.
fn group_location(group: &[Endpoint], universes: &[u32]) -> String {
    let destination = if group[0].ip.is_empty() {
        "Multicast, ".to_string()
    } else {
        format!("Unicast {}, ", group[0].ip)
    };
    let list: Vec<String> = universes.iter().map(u32::to_string).collect();

    format!(
        "E1.31: {destination}Universe{} {}",
        if universes.len() > 1 { "s" } else { "" },
        list.join(", ")
    )
}

fn group_id(group: &[Endpoint]) -> String {
    let first = &group[0];
    let destination = if first.ip.is_empty() {
        "multicast"
    } else {
        first.ip.as_str()
    };

    format!(
        "e131:{destination}:{}:{}",
        first.start_universe, first.start_channel
    )
}

/// One sACN datagram under construction (OpenRGB `e131_packet_t`).
#[derive(Clone, Debug)]
struct Packet {
    universe: u32,
    /// Slots the datagram carries (`e131_pkt_init`'s `num_slots`).
    slots: usize,
    sequence: u8,
    /// Start code (index 0) and up to 512 slots.
    data: [u8; 513],
}

impl Packet {
    fn new(universe: u32, slots: usize) -> Packet {
        Packet {
            universe,
            slots,
            sequence: 0,
            data: [0; 513],
        }
    }

    /// `e131_send`'s datagram: root, framing and DMP layer, then the
    /// start code and slots.
    fn encode(&self) -> Vec<u8> {
        let property_count = self.slots + 1;
        // Sizes of the DMP header without values (10), the framing layer
        // (77) and the root layer's length, CID and vector (22).
        let dmp_length = property_count + 10;
        let frame_length = 77 + dmp_length;
        let root_length = 22 + frame_length;
        let mut out = Vec::with_capacity(16 + root_length);

        // Root layer
        out.extend_from_slice(&0x0010u16.to_be_bytes());
        out.extend_from_slice(&0x0000u16.to_be_bytes());
        out.extend_from_slice(b"ASC-E1.17\0\0\0");
        out.extend_from_slice(&(0x7000 | root_length as u16).to_be_bytes());
        out.extend_from_slice(&4u32.to_be_bytes());
        out.extend_from_slice(&[0; 16]);
        // Framing layer
        out.extend_from_slice(&(0x7000 | frame_length as u16).to_be_bytes());
        out.extend_from_slice(&2u32.to_be_bytes());
        out.extend_from_slice(&[0; 64]);
        out.push(PRIORITY);
        out.extend_from_slice(&0u16.to_be_bytes());
        out.push(self.sequence);
        out.push(0);
        out.extend_from_slice(&(self.universe as u16).to_be_bytes());
        // DMP layer
        out.extend_from_slice(&(0x7000 | dmp_length as u16).to_be_bytes());
        out.push(0x02);
        out.push(0xA1);
        out.extend_from_slice(&0u16.to_be_bytes());
        out.extend_from_slice(&1u16.to_be_bytes());
        out.extend_from_slice(&(property_count as u16).to_be_bytes());
        out.extend_from_slice(&self.data[..property_count]);

        out
    }
}

/// Where datagrams go; a recorder in the tests.
trait Sender: Send {
    fn send(&mut self, datagram: &[u8], destination: SocketAddrV4) -> io::Result<()>;
}

impl Sender for UdpSocket {
    fn send(&mut self, datagram: &[u8], destination: SocketAddrV4) -> io::Result<()> {
        self.send_to(datagram, destination).map(|_| ())
    }
}

/// OpenRGB `e131_multicast_dest`: `239.255.<universe high>.<low>`.
fn multicast_destination(universe: u32) -> SocketAddrV4 {
    SocketAddrV4::new(Ipv4Addr::from(0xEFFF_0000 | universe), PORT)
}

/// First IPv4 address of `host` (`getaddrinfo` with `AF_INET`).
fn resolve(host: &str) -> io::Result<SocketAddrV4> {
    (host, PORT)
        .to_socket_addrs()?
        .find_map(|address| match address {
            std::net::SocketAddr::V4(v4) => Some(v4),
            std::net::SocketAddr::V6(_) => None,
        })
        .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "no IPv4 address"))
}

struct E131Group {
    info: DeviceInfo,
    endpoints: Vec<Endpoint>,
    packets: Vec<Packet>,
    destinations: Vec<SocketAddrV4>,
    sender: Box<dyn Sender>,
}

impl E131Group {
    /// Builds the packets of a group: one per universe in
    /// [`universe_list`] order, sized by the entry that first uses it,
    /// all addressed to the first entry's host (unicast) or to the
    /// universe's multicast group.
    fn new(
        group: Vec<Endpoint>,
        unicast: Option<SocketAddrV4>,
        sender: Box<dyn Sender>,
    ) -> E131Group {
        let universes = universe_list(&group);
        let mut packets: Vec<Packet> = Vec::new();

        for endpoint in &group {
            for offset in 0..endpoint.universe_count() {
                let universe = endpoint.start_universe + offset;

                if !packets.iter().any(|packet| packet.universe == universe) {
                    packets.push(Packet::new(universe, endpoint.universe_size as usize));
                }
            }
        }

        let destinations = packets
            .iter()
            .map(|packet| unicast.unwrap_or_else(|| multicast_destination(packet.universe)))
            .collect();

        let info = DeviceInfo {
            id: group_id(&group),
            name: group_name(&group),
            vendor: VENDOR.to_string(),
            kind: DeviceKind::LedStrip,
            location: group_location(&group, &universes),
            driver: DRIVER_NAME.to_string(),
            zones: group
                .iter()
                .map(|endpoint| ZoneInfo::fixed(endpoint.name.clone(), endpoint.num_leds as usize))
                .collect(),
        };

        E131Group {
            info,
            endpoints: group,
            packets,
            destinations,
            sender,
        }
    }

    /// Writes the colours into the packets (OpenRGB `DeviceUpdateLEDs`
    /// without the sending). LED `i` of an entry occupies the slots
    /// `start_channel - 1 + 3 * i ..` counted from the entry's first
    /// universe, spilling into the following universes.
    fn fill(&mut self, colors: &[Rgb]) {
        let mut next = colors.iter();

        for endpoint in &self.endpoints {
            let size = endpoint.universe_size as usize;
            let first = endpoint.start_channel as usize - 1;

            for led in 0..endpoint.num_leds as usize {
                let Some(color) = next.next() else {
                    return;
                };

                for (component, value) in [color.r, color.g, color.b].into_iter().enumerate() {
                    let slot = first + 3 * led + component;
                    let universe = endpoint.start_universe + (slot / size) as u32;

                    if let Some(packet) = self
                        .packets
                        .iter_mut()
                        .find(|packet| packet.universe == universe)
                    {
                        packet.data[slot % size + 1] = value;
                    }
                }
            }
        }
    }
}

impl Device for E131Group {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let expected = self.info.led_count();

        if colors.len() != expected {
            return Err(Error::protocol(format!(
                "{}: expected {expected} colours, got {}",
                self.info.name,
                colors.len()
            )));
        }

        self.fill(colors);

        let mut failure = None;

        for (packet, destination) in self.packets.iter_mut().zip(&self.destinations) {
            if let Err(err) = self.sender.send(&packet.encode(), *destination) {
                failure.get_or_insert_with(|| {
                    Error::io(
                        format!(
                            "{}: sending universe {} to {destination}",
                            self.info.name, packet.universe
                        ),
                        err,
                    )
                });
            }

            packet.sequence = packet.sequence.wrapping_add(1);
        }

        failure.map_or(Ok(()), Err)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        vec![direct_mode()]
    }

    fn set_mode(
        &mut self,
        index: usize,
        _settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        match index {
            0 => self.set_colors(colors),
            _ => Err(Error::unsupported(format!(
                "{}: no lighting mode {index}",
                self.info.name
            ))),
        }
    }
}

/// OpenRGB's only mode, `Direct` (value 0; `DeviceUpdateMode` is empty).
fn direct_mode() -> ModeInfo {
    ModeInfo::new("Direct", 0).with_per_led_colors()
}

/// Files the endpoint list may live in, most specific first.
fn settings_paths() -> Vec<PathBuf> {
    let mut paths = Vec::new();

    paths.extend(config::user_config_path());
    paths.push(config::system_config_path());

    let openrgb = env::var_os("XDG_CONFIG_HOME")
        .map(PathBuf::from)
        .filter(|dir| dir.is_absolute())
        .or_else(|| {
            env::var_os("HOME")
                .map(PathBuf::from)
                .filter(|home| home.is_absolute())
                .map(|home| home.join(".config"))
        })
        .map(|dir| dir.join("OpenRGB/OpenRGB.json"));

    paths.extend(openrgb);
    paths
}

/// The first file with an endpoint list, with its entries and problems.
fn load_endpoints(paths: &[PathBuf]) -> Option<(PathBuf, Vec<Endpoint>, Vec<String>)> {
    paths.iter().find_map(|path| {
        let text = fs::read_to_string(path).ok()?;
        let root = json::parse(&text).ok()?;
        let (endpoints, problems) = parse_endpoints(&root)?;

        Some((path.clone(), endpoints, problems))
    })
}

struct E131Driver {
    paths: Vec<PathBuf>,
}

impl E131Driver {
    fn groups(&self) -> (Vec<Vec<Endpoint>>, Vec<String>) {
        let Some((path, endpoints, mut problems)) = load_endpoints(&self.paths) else {
            return (Vec::new(), Vec::new());
        };
        let mut usable = Vec::new();

        for endpoint in endpoints {
            match endpoint.problem() {
                Some(problem) => problems.push(format!("`{}`: {problem}", endpoint.name)),
                None => usable.push(endpoint),
            }
        }

        let problems = problems
            .into_iter()
            .map(|problem| format!("{}: {problem}", path.display()))
            .collect();

        (group_endpoints(&usable), problems)
    }
}

impl Driver for E131Driver {
    fn name(&self) -> &'static str {
        DRIVER_NAME
    }

    fn detect(&self, ctx: &mut DetectContext) -> Vec<Box<dyn Device>> {
        let (groups, problems) = self.groups();
        let mut devices: Vec<Box<dyn Device>> = Vec::new();

        for problem in problems {
            ctx.log(format!("skipping an entry, {problem}"));
        }

        for group in groups {
            let unicast = if group[0].ip.is_empty() {
                None
            } else {
                match resolve(&group[0].ip) {
                    Ok(address) => Some(address),
                    Err(err) => {
                        ctx.log(format!("cannot resolve `{}`: {err}", group[0].ip));
                        continue;
                    }
                }
            };

            if !ctx.claim(group_id(&group)) {
                continue;
            }

            let socket = match UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)) {
                Ok(socket) => socket,
                Err(err) => {
                    ctx.log(format!("cannot create a UDP socket: {err}"));
                    return devices;
                }
            };

            devices.push(Box::new(E131Group::new(group, unicast, Box::new(socket))));
        }

        devices
    }

    fn import_openrgb(&self, controller: &OpenRgbController) -> Option<DeviceConfig> {
        if !controller.location.starts_with("E1.31:") {
            return None;
        }

        let (groups, _) = self.groups();
        let group = groups.iter().find(|group| {
            group_name(group) == controller.name && group.len() == controller.zones.len()
        })?;
        let colors = controller.effective_colors();

        (!colors.is_empty())
            .then(|| DeviceConfig::new(group_id(group), controller.name.clone(), colors))
    }
}

pub fn drivers() -> Vec<Box<dyn Driver>> {
    vec![Box::new(E131Driver {
        paths: settings_paths(),
    })]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{check_modes, find_mode, ColorMode, ModeChoice, ModeFlags};
    use std::sync::{Arc, Mutex};

    type Datagram = (Vec<u8>, SocketAddrV4);

    #[derive(Clone, Default)]
    struct Recorder(Arc<Mutex<Vec<Datagram>>>);

    impl Sender for Recorder {
        fn send(&mut self, datagram: &[u8], destination: SocketAddrV4) -> io::Result<()> {
            self.0
                .lock()
                .unwrap()
                .push((datagram.to_vec(), destination));
            Ok(())
        }
    }

    fn endpoint(name: &str, ip: &str, leds: u32, universe: u32, channel: u32) -> Endpoint {
        Endpoint {
            name: name.to_string(),
            ip: ip.to_string(),
            num_leds: leds,
            start_channel: channel,
            start_universe: universe,
            keepalive_time: 0,
            universe_size: 512,
        }
    }

    #[test]
    fn full_universe_datagram_has_the_standard_layout() {
        let mut packet = Packet::new(7, 512);
        packet.sequence = 9;
        packet.data[1] = 0xAB;
        packet.data[512] = 0xCD;

        let datagram = packet.encode();

        assert_eq!(datagram.len(), 638);
        assert_eq!(&datagram[..4], [0x00, 0x10, 0x00, 0x00]);
        assert_eq!(&datagram[4..16], b"ASC-E1.17\0\0\0");
        // Root PDU length 622, vector 4
        assert_eq!(&datagram[16..18], [0x72, 0x6E]);
        assert_eq!(&datagram[18..22], [0, 0, 0, 4]);
        // Framing PDU length 600, vector 2, priority, sequence, universe
        assert_eq!(&datagram[38..40], [0x72, 0x58]);
        assert_eq!(&datagram[40..44], [0, 0, 0, 2]);
        assert_eq!(datagram[108], 100);
        assert_eq!(datagram[111], 9);
        assert_eq!(&datagram[113..115], [0, 7]);
        // DMP PDU length 523, vector, type, addresses, count 513
        assert_eq!(&datagram[115..117], [0x72, 0x0B]);
        assert_eq!(&datagram[117..119], [0x02, 0xA1]);
        assert_eq!(&datagram[119..123], [0, 0, 0, 1]);
        assert_eq!(&datagram[123..125], [0x02, 0x01]);
        // Start code, first and last slot
        assert_eq!(datagram[125], 0);
        assert_eq!(datagram[126], 0xAB);
        assert_eq!(datagram[637], 0xCD);
    }

    #[test]
    fn short_universes_are_truncated() {
        let datagram = Packet::new(1, 12).encode();

        assert_eq!(datagram.len(), 126 + 12);
        assert_eq!(&datagram[123..125], [0x00, 13]);
    }

    #[test]
    fn multicast_and_universe_counts() {
        assert_eq!(
            multicast_destination(0x0102),
            SocketAddrV4::new(Ipv4Addr::new(239, 255, 1, 2), 5568)
        );

        // 170 LEDs = 510 slots; the formula adds the start channel.
        assert_eq!(endpoint("a", "", 170, 1, 1).universe_count(), 1);
        assert_eq!(endpoint("a", "", 170, 1, 3).universe_count(), 2);
        assert_eq!(endpoint("a", "", 169, 1, 1).universe_count(), 1);
        assert_eq!(endpoint("a", "", 171, 1, 1).universe_count(), 2);
    }

    #[test]
    fn groups_overlapping_endpoints_like_openrgb() {
        let list = [
            endpoint("a", "10.0.0.2", 100, 1, 1),
            endpoint("b", "10.0.0.3", 100, 1, 1),
            endpoint("c", "10.0.0.2", 10, 1, 301),
            endpoint("d", "10.0.0.2", 10, 5, 1),
        ];
        let groups = group_endpoints(&list);

        assert_eq!(groups.len(), 3);
        assert_eq!(
            groups[0]
                .iter()
                .map(|e| e.name.as_str())
                .collect::<Vec<_>>(),
            ["a", "c"]
        );
        assert_eq!(group_name(&groups[0]), "E1.31 Device Group (10.0.0.2)");
        assert_eq!(group_name(&groups[1]), "b");
        assert_eq!(group_id(&groups[2]), "e131:10.0.0.2:5:1");
    }

    #[test]
    fn names_and_locations() {
        let group = vec![endpoint("x", "", 200, 3, 1), endpoint("y", "", 5, 4, 1)];
        let universes = universe_list(&group);

        assert_eq!(universes, [3, 4]);
        assert_eq!(
            group_location(&group, &universes),
            "E1.31: Multicast, Universes 3, 4"
        );
        assert_eq!(group_name(&group), "E1.31 Device Group");
        assert_eq!(
            group_location(&group[1..], &[4]),
            "E1.31: Multicast, Universe 4"
        );
        assert_eq!(group_id(&group), "e131:multicast:3:1");
    }

    #[test]
    fn leds_spill_into_the_next_universe() {
        let recorder = Recorder::default();
        let group = vec![endpoint("strip", "10.0.0.2", 171, 1, 1)];
        let destination = SocketAddrV4::new(Ipv4Addr::new(10, 0, 0, 2), PORT);
        let mut device = E131Group::new(group, Some(destination), Box::new(recorder.clone()));
        let mut colors: Vec<Rgb> = (0..171).map(|_| Rgb::BLACK).collect();

        colors[0] = Rgb::new(1, 2, 3);
        colors[169] = Rgb::new(10, 11, 12);
        colors[170] = Rgb::new(20, 21, 22);

        assert_eq!(device.info().zones[0].led_count, 171);
        assert_eq!(
            device.info().location,
            "E1.31: Unicast 10.0.0.2, Universes 1, 2"
        );

        device.set_colors(&colors).unwrap();
        device.set_colors(&colors).unwrap();

        let sent = recorder.0.lock().unwrap();
        assert_eq!(sent.len(), 4);
        assert_eq!(sent[0].1, destination);

        let first = &sent[0].0;
        let second = &sent[1].0;
        assert_eq!(&first[113..115], [0, 1]);
        assert_eq!(&second[113..115], [0, 2]);
        // Slots 1..=3 hold LED 0, slots 508..=510 LED 169, 511/512 the
        // red and green of LED 170, slot 1 of universe 2 its blue.
        assert_eq!(&first[126..129], [1, 2, 3]);
        assert_eq!(&first[126 + 507..126 + 510], [10, 11, 12]);
        assert_eq!(&first[126 + 510..126 + 512], [20, 21]);
        assert_eq!(second[126], 22);
        // Sequence numbers increment per datagram.
        assert_eq!((first[111], sent[2].0[111]), (0, 1));
    }

    #[test]
    fn respects_the_start_channel_and_multicast() {
        let recorder = Recorder::default();
        let group = vec![endpoint("strip", "", 2, 9, 4)];
        let mut device = E131Group::new(group, None, Box::new(recorder.clone()));

        device
            .set_colors(&[Rgb::new(1, 2, 3), Rgb::new(4, 5, 6)])
            .unwrap();

        let sent = recorder.0.lock().unwrap();
        assert_eq!(sent.len(), 1);
        assert_eq!(
            sent[0].1,
            SocketAddrV4::new(Ipv4Addr::new(239, 255, 0, 9), PORT)
        );
        // Channel 4 is slot index 4 (index 0 is the start code).
        assert_eq!(&sent[0].0[125..134], [0, 0, 0, 0, 1, 2, 3, 4, 5]);
        assert!(device.set_colors(&[Rgb::BLACK]).is_err());
    }

    #[test]
    fn parses_bootrgb_and_openrgb_settings() {
        let bootrgb = json::parse(
            r#"{"version": 1, "e131_devices": [
                {"name": "Shelf", "ip": "10.0.0.9", "num_leds": 60},
                {"name": "Bad", "num_leds": -3}
            ]}"#,
        )
        .unwrap();
        let (endpoints, problems) = parse_endpoints(&bootrgb).unwrap();

        assert_eq!(endpoints.len(), 1);
        assert_eq!(endpoints[0], endpoint("Shelf", "10.0.0.9", 60, 1, 1));
        assert_eq!(problems.len(), 1);

        let openrgb = json::parse(
            r#"{"E131Devices": {"devices": [
                {"name": "Wall", "num_leds": 12, "start_universe": 4, "start_channel": 2,
                 "universe_size": 510, "keepalive_time": 1000}
            ]}}"#,
        )
        .unwrap();
        let (endpoints, _) = parse_endpoints(&openrgb).unwrap();

        assert_eq!(endpoints[0].universe_size, 510);
        assert_eq!(endpoints[0].keepalive_time, 1000);
        assert_eq!(endpoints[0].problem(), None);
        assert!(parse_endpoints(&json::parse(r#"{"version": 1}"#).unwrap()).is_none());
    }

    #[test]
    fn rejects_unusable_endpoints() {
        assert!(endpoint("a", "", 0, 1, 1).problem().is_some());
        assert!(endpoint("a", "", 1, 0, 1).problem().is_some());
        assert!(endpoint("a", "", 1, 1, 0).problem().is_some());
        assert!(endpoint("a", "", 1, 1, 513).problem().is_some());
        assert!(endpoint("a", "", 1, 63_999, 1).problem().is_none());
        assert!(endpoint("a", "", 300, 63_999, 1).problem().is_some());

        let mut zero = endpoint("a", "", 1, 1, 1);
        zero.universe_size = 0;
        assert!(zero.problem().is_some());
        zero.universe_size = 513;
        assert!(zero.problem().is_some());
    }

    #[test]
    fn imports_a_matching_openrgb_controller() {
        let dir = std::env::temp_dir().join(format!("bootrgb-e131-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let file = dir.join("config.json");
        fs::write(
            &file,
            r#"{"version": 1, "e131_devices": [{"name": "Shelf", "ip": "10.0.0.9", "num_leds": 2}]}"#,
        )
        .unwrap();

        let driver = E131Driver { paths: vec![file] };
        let profile = r##"{"controllers": [
            {"name": "Shelf", "location": "E1.31: Unicast 10.0.0.9, Universe 1",
             "zones": [{"name": "Shelf", "leds_count": 2}], "colors": [255, 65280]}
        ]}"##;
        let controllers = crate::openrgb::parse_profile(profile).unwrap();
        let mapped = driver.import_openrgb(&controllers[0]).unwrap();

        assert_eq!(mapped.id, "e131:10.0.0.9:1:1");
        assert_eq!(mapped.colors, [Rgb::new(255, 0, 0), Rgb::new(0, 255, 0)]);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn direct_is_the_only_mode_and_sends_what_set_colors_sends() {
        let colors: Vec<Rgb> = (0..60).map(|i| Rgb::new(i, 2 * i, 3)).collect();
        let build = |recorder: &Recorder| {
            E131Group::new(
                vec![endpoint("strip", "10.0.0.2", 60, 1, 1)],
                Some(SocketAddrV4::new(Ipv4Addr::new(10, 0, 0, 2), PORT)),
                Box::new(recorder.clone()),
            )
        };
        let reference = Recorder::default();
        build(&reference).set_colors(&colors).unwrap();

        let recorder = Recorder::default();
        let mut device = build(&recorder);
        let modes = device.modes();

        assert!(check_modes(&modes).is_empty());
        assert_eq!(modes.len(), 1);
        assert_eq!(modes[0].name, "Direct");
        assert_eq!(modes[0].value, 0);
        assert_eq!(modes[0].flags, ModeFlags::PER_LED_COLOR);
        assert_eq!(modes[0].defaults.color_mode, ColorMode::PerLed);

        let index = find_mode(&modes, "Direct").unwrap();
        let settings = modes[index].settings(&ModeChoice::new("Direct"));
        device.set_mode(index, &settings, &colors).unwrap();

        assert_eq!(*recorder.0.lock().unwrap(), *reference.0.lock().unwrap());
        assert!(device.set_mode(1, &settings, &colors).is_err());
    }
}
