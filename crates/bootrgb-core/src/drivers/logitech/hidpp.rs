// SPDX-License-Identifier: GPL-2.0-or-later
//
//! HID++ transport shared by the Logitech drivers: the [`Link`] to a
//! hidraw node, HID++ 2.0 framing for the standard transport (report ids
//! 0x10/0x11 with a device index, OpenRGB `SendStandard`) and for the
//! Centurion transport (report id 0x51 or addressed 0x50, CPL framing and
//! optional CentPPBridge routing to a sub-device, OpenRGB `SendCenturion` /
//! `ReadCenturionDirect`), the request/answer exchange with OpenRGB's retry
//! policies, the IRoot feature lookup and the Centurion feature table.

use std::collections::HashMap;
use std::io;
use std::thread;
use std::time::{Duration, Instant};

use crate::hid::HidDevice;

/// Our software id, the low nibble of every function byte. OpenRGB uses
/// 0x07; a different id keeps an OpenRGB instance running at the same time
/// from taking our answers (and us from taking its answers).
pub const SW_ID: u8 = 0x0B;

pub const REPORT_SHORT: u8 = 0x10;
pub const REPORT_LONG: u8 = 0x11;
pub const REPORT_VERY_LONG: u8 = 0x12;
pub const SHORT_LEN: usize = 7;
pub const LONG_LEN: usize = 20;
pub const CENTURION_LEN: usize = 64;
/// Parameter bytes of a long report.
pub const PAYLOAD_LEN: usize = 16;
const READ_LEN: usize = 64;

/// Device index of a device that is addressed directly.
pub const DIRECT_INDEX: u8 = 0xFF;

/// Feature index of a HID++ 2.0 error report.
const ERROR_HIDPP20: u8 = 0xFF;
/// Sub id of a HID++ 1.0 error report.
const ERROR_HIDPP10: u8 = 0x8F;
pub const ERROR_BUSY: u8 = 0x08;

pub const ROOT_INDEX: u8 = 0x00;
const FN_ROOT_GET_FEATURE: u8 = 0x00;
const FN_FEATURE_SET_COUNT: u8 = 0x00;
const FN_FEATURE_SET_ID: u8 = 0x10;

/// Reports from other traffic skipped while waiting for one answer
/// (OpenRGB `HIDPP20_READ_DRAIN_BUDGET`).
const DRAIN_BUDGET: usize = 64;
/// Centurion feature table entries per GetFeatureID answer
/// (OpenRGB `CENTURION_FEATURES_PER_FRAME`).
const CENTURION_FEATURES_PER_FRAME: usize = 13;
/// Unanswered GetFeatureID frames before giving up
/// (OpenRGB `CENTURION_FEATURE_MISS_BUDGET`).
const CENTURION_FEATURE_MISS_BUDGET: usize = 3;

/// What the Logitech protocols need from a hidraw node; a trait so tests
/// can script a device.
pub trait Link: Send {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize>;
    /// Reads one report; 0 when nothing arrived within `timeout`.
    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize>;
    fn send_feature(&mut self, report: &[u8]) -> io::Result<usize>;
}

impl Link for HidDevice {
    fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
        self.write(report)
    }

    fn read_report(&mut self, buffer: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.read_timeout(buffer, timeout)
    }

    fn send_feature(&mut self, report: &[u8]) -> io::Result<usize> {
        self.send_feature_report(report)
    }
}

/// Drops reports queued from earlier traffic.
pub fn flush<L: Link + ?Sized>(link: &mut L) {
    let mut buffer = [0u8; READ_LEN];

    for _ in 0..DRAIN_BUDGET {
        match link.read_report(&mut buffer, Duration::ZERO) {
            Ok(n) if n > 0 => continue,
            _ => break,
        }
    }
}

/// Writes one report and waits up to `timeout` for any answer, like the
/// legacy controllers' `hid_write` + `hid_read_timeout` pairs. The answer is
/// not interpreted.
pub fn write_and_read<L: Link + ?Sized>(
    link: &mut L,
    report: &[u8],
    timeout: Duration,
) -> io::Result<Vec<u8>> {
    link.write_report(report)?;
    let mut buffer = [0u8; READ_LEN];
    let len = link.read_report(&mut buffer, timeout)?;
    Ok(buffer[..len].to_vec())
}

/// Retry policy of one request (OpenRGB `HIDPP20RetryPolicy`).
pub struct Policy {
    /// Delay before each attempt; its length is the number of attempts.
    pub backoff_ms: &'static [u64],
    /// How long one attempt waits for the answer.
    pub window: Duration,
}

/// OpenRGB `HIDPP20_POLICY_PROBE`.
pub const POLICY_PROBE: Policy = Policy {
    backoff_ms: &[0, 100],
    window: Duration::from_millis(200),
};

/// OpenRGB `HIDPP20_POLICY_FIRST_CONTACT`.
pub const POLICY_FIRST_CONTACT: Policy = Policy {
    backoff_ms: &[0, 100, 250, 500],
    window: Duration::from_millis(300),
};

/// OpenRGB `HIDPP20_POLICY_RELIABLE`.
pub const POLICY_RELIABLE: Policy = Policy {
    backoff_ms: &[0, 63, 125, 250, 500, 1000, 2000],
    window: Duration::from_millis(300),
};

/// OpenRGB `HIDPP20_POLICY_BLUETOOTH`.
pub const POLICY_BLUETOOTH: Policy = Policy {
    backoff_ms: &[0, 200, 500],
    window: Duration::from_millis(700),
};

/// Centurion framing state (OpenRGB `HIDPP20Transport`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Centurion {
    /// 0x51 (direct) or 0x50 (addressed).
    pub report_id: u8,
    /// Device address byte of the addressed 0x50 framing.
    pub address: Option<u8>,
    /// CentPPBridge feature index on the dongle when requests are routed to
    /// the sub-device (the headset behind it).
    pub bridge: Option<u8>,
    /// CentPPBridge sub-device id.
    pub sub_device: u8,
}

/// How requests are framed on the wire.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Framing {
    /// Report ids 0x10/0x11 (usage pages 0xFF00 and 0xFF43).
    Standard { device_index: u8 },
    /// Report ids 0x50/0x51 (usage page 0xFFA0).
    Centurion(Centurion),
}

/// One HID++ message pulled out of a report.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Message {
    pub feature: u8,
    pub function: u8,
    pub data: Vec<u8>,
}

/// Builds the report for a request.
pub fn build_request(framing: &Framing, feature: u8, function: u8, params: &[u8]) -> Vec<u8> {
    let function_byte = (function & 0xF0) | SW_ID;

    match framing {
        Framing::Standard { device_index } => {
            let mut report = vec![0u8; LONG_LEN];
            report[0] = REPORT_LONG;
            report[1] = *device_index;
            report[2] = feature;
            report[3] = function_byte;
            let len = params.len().min(PAYLOAD_LEN);
            report[4..4 + len].copy_from_slice(&params[..len]);
            report
        }
        Framing::Centurion(centurion) => {
            let mut report = vec![0u8; CENTURION_LEN];
            let mut pos = 0;
            report[pos] = centurion.report_id;
            pos += 1;

            if let Some(address) = centurion.address {
                report[pos] = address;
                pos += 1;
            }

            match centurion.bridge {
                Some(bridge) => {
                    // subCPL + feature index + function + data
                    let params = &params[..params.len().min(CENTURION_LEN - pos - 9)];
                    let sub_len = 3 + params.len();
                    report[pos] = (5 + sub_len) as u8; // cplLen
                    report[pos + 1] = 0x00; // flags: single fragment
                    report[pos + 2] = bridge;
                    report[pos + 3] = 0x10 | SW_ID; // sendFragment (function 1)
                    report[pos + 4] = (centurion.sub_device << 4) | ((sub_len >> 8) & 0x0F) as u8;
                    report[pos + 5] = (sub_len & 0xFF) as u8;
                    report[pos + 6] = 0x00; // sub-CPL
                    report[pos + 7] = feature;
                    report[pos + 8] = function_byte;
                    report[pos + 9..pos + 9 + params.len()].copy_from_slice(params);
                }
                None => {
                    let params = &params[..params.len().min(CENTURION_LEN - pos - 4)];
                    report[pos] = (3 + params.len()) as u8; // cplLen
                    report[pos + 1] = 0x00; // flags
                    report[pos + 2] = feature;
                    report[pos + 3] = function_byte;
                    report[pos + 4..pos + 4 + params.len()].copy_from_slice(params);
                }
            }

            report
        }
    }
}

/// The messages a report carries for this framing (none when the report
/// belongs to something else).
pub fn parse_report(framing: &Framing, report: &[u8]) -> Vec<Message> {
    match framing {
        Framing::Standard { device_index } => {
            if report.len() < 4
                || !matches!(report[0], REPORT_SHORT | REPORT_LONG | REPORT_VERY_LONG)
                || report[1] != *device_index
            {
                return Vec::new();
            }

            vec![Message {
                feature: report[2],
                function: report[3],
                data: report[4..].to_vec(),
            }]
        }
        Framing::Centurion(centurion) => {
            let header = usize::from(centurion.address.is_some());

            if report.len() < 5 + header || report[0] != centurion.report_id {
                return Vec::new();
            }

            let outer = Message {
                feature: report[3 + header],
                function: report[4 + header],
                data: report[5 + header..].to_vec(),
            };

            match centurion.bridge {
                // A bridge MessageEvent carries the sub-device's answer past
                // the 3-byte bridge header; our own sendFragment ack is
                // passed on unchanged (the matcher ignores it).
                Some(bridge)
                    if outer.feature == bridge
                        && outer.function & 0x0F != SW_ID
                        && report.len() >= 5 + header + 5 =>
                {
                    let sub = 5 + header + 3;
                    vec![Message {
                        feature: report[sub],
                        function: report[sub + 1],
                        data: report[sub + 2..].to_vec(),
                    }]
                }
                _ => vec![outer],
            }
        }
    }
}

/// What a report means for a pending request.
#[derive(Debug, PartialEq, Eq)]
pub enum Reply {
    /// The answer, parameter bytes zero-padded to at least 16.
    Answer(Vec<u8>),
    /// A HID++ error code for the request.
    Error(u8),
    /// Not for this request.
    Foreign,
}

/// Matches the messages of one report against a request.
pub fn classify(messages: &[Message], feature: u8, function: u8, bridge: Option<u8>) -> Reply {
    let function_byte = (function & 0xF0) | SW_ID;
    let byte = |data: &[u8], index: usize| data.get(index).copied().unwrap_or(0);

    for message in messages {
        match message.feature {
            // HID++ 2.0 error: feature index, function, code
            ERROR_HIDPP20 => {
                let error_function = byte(&message.data, 0);
                let ours = message.function == feature && error_function == function_byte;
                let bridge_error = bridge.is_some_and(|bridge| message.function == bridge);

                if ours || bridge_error {
                    return Reply::Error(byte(&message.data, 1));
                }
            }
            // HID++ 1.0 error: sub id, address, code
            ERROR_HIDPP10 if bridge.is_none() => {
                if message.function == feature && byte(&message.data, 0) == function_byte {
                    return Reply::Error(byte(&message.data, 1));
                }
            }
            index if index == feature && message.function == function_byte => {
                let mut data = message.data.clone();

                if data.len() < PAYLOAD_LEN {
                    data.resize(PAYLOAD_LEN, 0);
                }

                return Reply::Answer(data);
            }
            _ => {}
        }
    }

    Reply::Foreign
}

/// Why a request failed.
#[derive(Debug)]
pub enum RequestError {
    /// The device answered with this HID++ error code.
    Hidpp(u8),
    /// No answer within the retry policy.
    Timeout,
    Io(io::Error),
}

impl RequestError {
    pub fn describe(&self) -> String {
        match self {
            RequestError::Hidpp(code) => format!("HID++ error 0x{code:02x}"),
            RequestError::Timeout => "no answer".to_string(),
            RequestError::Io(err) => err.to_string(),
        }
    }
}

/// HID++ 2.0 exchange with one device (a node, or a slot behind a receiver
/// or a Centurion bridge).
pub struct Hidpp<L: Link> {
    pub link: L,
    pub framing: Framing,
    features: HashMap<u16, u8>,
    /// The feature table was enumerated completely; missing pages are
    /// absent without asking (Centurion).
    complete: bool,
}

impl<L: Link> Hidpp<L> {
    pub fn new(link: L, framing: Framing) -> Hidpp<L> {
        Hidpp {
            link,
            framing,
            features: HashMap::new(),
            complete: false,
        }
    }

    fn bridge(&self) -> Option<u8> {
        match self.framing {
            Framing::Centurion(centurion) => centurion.bridge,
            Framing::Standard { .. } => None,
        }
    }

    /// Sends a request and waits for its answer, retrying per `policy`.
    pub fn request(
        &mut self,
        feature: u8,
        function: u8,
        params: &[u8],
        policy: &Policy,
    ) -> Result<Vec<u8>, RequestError> {
        let report = build_request(&self.framing, feature, function, params);
        let mut last_error = RequestError::Timeout;

        flush(&mut self.link);

        for &delay in policy.backoff_ms {
            if delay > 0 {
                thread::sleep(Duration::from_millis(delay));
            }

            if let Err(err) = self.link.write_report(&report) {
                last_error = RequestError::Io(err);
                continue;
            }

            match self.await_reply(feature, function, policy.window) {
                Ok(Some(Reply::Answer(data))) => return Ok(data),
                Ok(Some(Reply::Error(ERROR_BUSY))) => last_error = RequestError::Hidpp(ERROR_BUSY),
                Ok(Some(Reply::Error(code))) => return Err(RequestError::Hidpp(code)),
                Ok(_) => last_error = RequestError::Timeout,
                Err(err) => return Err(RequestError::Io(err)),
            }
        }

        Err(last_error)
    }

    fn await_reply(
        &mut self,
        feature: u8,
        function: u8,
        window: Duration,
    ) -> io::Result<Option<Reply>> {
        let deadline = Instant::now() + window;
        let mut buffer = [0u8; READ_LEN];
        let mut drained = 0;
        let bridge = self.bridge();

        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());

            if remaining.is_zero() || drained > DRAIN_BUDGET {
                return Ok(None);
            }

            let len = self.link.read_report(&mut buffer, remaining)?;

            if len == 0 {
                return Ok(None);
            }

            let messages = parse_report(&self.framing, &buffer[..len]);

            match classify(&messages, feature, function, bridge) {
                Reply::Foreign => drained += 1,
                reply => return Ok(Some(reply)),
            }
        }
    }

    /// IRoot.GetFeature: the index of `page`, 0 when absent. Answers are
    /// cached.
    pub fn feature_index(&mut self, page: u16, policy: &Policy) -> Result<u8, RequestError> {
        if page == 0x0000 {
            return Ok(ROOT_INDEX);
        }

        if let Some(&index) = self.features.get(&page) {
            return Ok(index);
        }

        if self.complete {
            return Ok(0);
        }

        let data = self.request(ROOT_INDEX, FN_ROOT_GET_FEATURE, &page.to_be_bytes(), policy)?;
        self.features.insert(page, data[0]);
        Ok(data[0])
    }

    /// Like [`Hidpp::feature_index`] with the reliable policy, `None` when
    /// absent or unanswered.
    pub fn find(&mut self, page: u16) -> Option<u8> {
        self.feature_index(page, &POLICY_RELIABLE)
            .ok()
            .filter(|&index| index != 0)
    }

    /// Reads the Centurion feature table through the feature-set feature
    /// at `feature_set` (OpenRGB `EnumerateFeatures`). The count request
    /// retries per `first`. Returns false when nothing was read.
    pub fn enumerate_centurion_features(&mut self, feature_set: u8, first: &Policy) -> bool {
        let Ok(answer) = self.request(feature_set, FN_FEATURE_SET_COUNT, &[], first) else {
            return false;
        };

        let count = usize::from(answer[0]);
        let mut table = HashMap::new();
        let mut next = 0usize;
        let mut misses = 0;

        while next < count {
            let parsed =
                match self.request(feature_set, FN_FEATURE_SET_ID, &[next as u8], &POLICY_PROBE) {
                    Ok(data) => parse_centurion_feature_frame(&data, next, count, &mut table),
                    Err(_) => 0,
                };

            if parsed == 0 {
                misses += 1;

                if misses > CENTURION_FEATURE_MISS_BUDGET {
                    break;
                }

                continue;
            }

            misses = 0;
            next += parsed;
        }

        if table.is_empty() {
            return false;
        }

        table.insert(0x0000, ROOT_INDEX);
        self.features = table;
        self.complete = true;
        true
    }
}

/// Parses one CenturionFeatureSet GetFeatureID answer: entry count, then
/// `[id hi, id lo, type, version]` per feature, starting at index `first`.
/// Returns the number of entries taken.
pub fn parse_centurion_feature_frame(
    data: &[u8],
    first: usize,
    count: usize,
    table: &mut HashMap<u16, u8>,
) -> usize {
    let in_frame =
        usize::from(data.first().copied().unwrap_or(0)).min(CENTURION_FEATURES_PER_FRAME);
    let mut parsed = 0;

    for entry in 0..in_frame {
        let index = first + entry;
        let offset = 1 + entry * 4;

        if index >= count || offset + 1 >= data.len() || index > usize::from(u8::MAX) {
            break;
        }

        let id = u16::from_be_bytes([data[offset], data[offset + 1]]);

        // The table wrapped around to IRoot: the rest is not there
        if id == 0x0000 && index != 0 {
            break;
        }

        table.insert(id, index as u8);
        parsed += 1;
    }

    parsed
}

#[cfg(test)]
pub mod fake {
    //! A scripted hidraw node for the unit tests.

    use super::Link;
    use std::collections::VecDeque;
    use std::io;
    use std::sync::{Arc, Mutex};
    use std::time::Duration;

    pub type Handler = Box<dyn FnMut(&[u8]) -> Vec<Vec<u8>> + Send>;

    pub struct FakeLink {
        pub written: Arc<Mutex<Vec<Vec<u8>>>>,
        pub features: Arc<Mutex<Vec<Vec<u8>>>>,
        queue: VecDeque<Vec<u8>>,
        handler: Handler,
    }

    impl FakeLink {
        pub fn new(handler: Handler) -> FakeLink {
            FakeLink {
                written: Arc::new(Mutex::new(Vec::new())),
                features: Arc::new(Mutex::new(Vec::new())),
                queue: VecDeque::new(),
                handler,
            }
        }

        /// A node that answers nothing.
        pub fn silent() -> FakeLink {
            FakeLink::new(Box::new(|_| Vec::new()))
        }
    }

    impl Link for FakeLink {
        fn write_report(&mut self, report: &[u8]) -> io::Result<usize> {
            self.written.lock().unwrap().push(report.to_vec());
            let answers = (self.handler)(report);
            self.queue.extend(answers);
            Ok(report.len())
        }

        fn read_report(&mut self, buffer: &mut [u8], _timeout: Duration) -> io::Result<usize> {
            match self.queue.pop_front() {
                Some(report) => {
                    let len = report.len().min(buffer.len());
                    buffer[..len].copy_from_slice(&report[..len]);
                    Ok(len)
                }
                None => Ok(0),
            }
        }

        fn send_feature(&mut self, report: &[u8]) -> io::Result<usize> {
            self.features.lock().unwrap().push(report.to_vec());
            Ok(report.len())
        }
    }

    /// A long standard answer to `request` carrying `data`.
    pub fn answer(request: &[u8], data: &[u8]) -> Vec<u8> {
        let mut report = vec![0u8; 20];
        report[..4].copy_from_slice(&request[..4]);
        report[4..4 + data.len()].copy_from_slice(data);
        report
    }

    /// A HID++ 2.0 error answer to a standard `request`.
    pub fn error(request: &[u8], code: u8) -> Vec<u8> {
        let mut report = vec![0u8; 20];
        report[0] = 0x11;
        report[1] = request[1];
        report[2] = 0xFF;
        report[3] = request[2];
        report[4] = request[3];
        report[5] = code;
        report
    }
}

#[cfg(test)]
mod tests {
    use super::fake::{answer, error, FakeLink};
    use super::*;

    #[test]
    fn frames_standard_requests() {
        let report = build_request(&Framing::Standard { device_index: 2 }, 0x0B, 0x13, &[1, 2]);

        assert_eq!(report.len(), LONG_LEN);
        assert_eq!(&report[..6], &[0x11, 0x02, 0x0B, 0x1B, 0x01, 0x02]);
    }

    #[test]
    fn frames_centurion_requests() {
        let direct = Framing::Centurion(Centurion {
            report_id: 0x51,
            address: None,
            bridge: None,
            sub_device: 0,
        });
        let report = build_request(&direct, 0x05, 0x20, &[0xAA]);
        assert_eq!(report.len(), CENTURION_LEN);
        assert_eq!(&report[..7], &[0x51, 0x04, 0x00, 0x05, 0x2B, 0xAA, 0x00]);

        let bridged = Framing::Centurion(Centurion {
            report_id: 0x51,
            address: None,
            bridge: Some(0x03),
            sub_device: 0,
        });
        let report = build_request(&bridged, 0x07, 0x50, &[1, 2, 3]);
        assert_eq!(
            &report[..13],
            &[0x51, 0x0B, 0x00, 0x03, 0x1B, 0x00, 0x06, 0x00, 0x07, 0x5B, 1, 2, 3]
        );

        let addressed = Framing::Centurion(Centurion {
            report_id: 0x50,
            address: Some(0x23),
            bridge: Some(0x03),
            sub_device: 1,
        });
        let report = build_request(&addressed, 0x07, 0x50, &[]);
        assert_eq!(
            &report[..11],
            &[0x50, 0x23, 0x08, 0x00, 0x03, 0x1B, 0x10, 0x03, 0x00, 0x07, 0x5B]
        );
    }

    #[test]
    fn parses_bridged_answers() {
        let framing = Framing::Centurion(Centurion {
            report_id: 0x51,
            address: None,
            bridge: Some(0x03),
            sub_device: 0,
        });

        // Our sendFragment ack: passed on, not an answer
        let ack = [0x51, 0x03, 0x00, 0x03, 0x1B, 0x00];
        let messages = parse_report(&framing, &ack);
        assert_eq!(classify(&messages, 0x07, 0x50, Some(3)), Reply::Foreign);

        // MessageEvent with the sub-device's answer
        let event = [
            0x51, 0x0A, 0x00, 0x03, 0x00, 0x00, 0x05, 0x00, 0x07, 0x5B, 0x42,
        ];
        let messages = parse_report(&framing, &event);
        assert_eq!(messages[0].feature, 0x07);
        match classify(&messages, 0x07, 0x50, Some(3)) {
            Reply::Answer(data) => assert_eq!(data[0], 0x42),
            other => panic!("unexpected {other:?}"),
        }

        // Error of the bridge itself
        let bridge_error = [0x51, 0x05, 0x00, 0xFF, 0x03, 0x1B, 0x05];
        let messages = parse_report(&framing, &bridge_error);
        assert_eq!(classify(&messages, 0x07, 0x50, Some(3)), Reply::Error(0x05));
    }

    #[test]
    fn classifies_standard_answers_and_errors() {
        let framing = Framing::Standard { device_index: 0xFF };
        let request = build_request(&framing, 0x00, 0x00, &[0x80, 0x71]);

        let reply = parse_report(&framing, &answer(&request, &[0x0A]));
        assert!(matches!(classify(&reply, 0x00, 0x00, None), Reply::Answer(ref d) if d[0] == 0x0A));

        let reply = parse_report(&framing, &error(&request, 0x02));
        assert_eq!(classify(&reply, 0x00, 0x00, None), Reply::Error(0x02));

        // HID++ 1.0 error from a receiver
        let hidpp10 = [0x10, 0xFF, 0x8F, 0x00, 0x0B, 0x01, 0x00];
        let reply = parse_report(&framing, &hidpp10);
        assert_eq!(classify(&reply, 0x00, 0x00, None), Reply::Error(0x01));

        // Other device index: foreign
        let other = answer(
            &build_request(&Framing::Standard { device_index: 1 }, 0, 0, &[]),
            &[1],
        );
        assert!(parse_report(&framing, &other).is_empty());
    }

    #[test]
    fn looks_up_and_caches_features() {
        let link = FakeLink::new(Box::new(|request: &[u8]| {
            if request[2] == 0x00 && request[4..6] == [0x80, 0x71] {
                vec![answer(request, &[0x0A, 0x00, 0x01])]
            } else {
                vec![answer(request, &[0x00])]
            }
        }));
        let written = link.written.clone();
        let mut hidpp = Hidpp::new(link, Framing::Standard { device_index: 0xFF });

        assert_eq!(hidpp.find(0x8071), Some(0x0A));
        assert_eq!(hidpp.find(0x8071), Some(0x0A));
        assert_eq!(hidpp.find(0x8070), None);
        assert_eq!(written.lock().unwrap().len(), 2);
    }

    #[test]
    fn parses_centurion_feature_frames() {
        let mut table = HashMap::new();
        let frame = [
            3, 0x00, 0x00, 0, 1, 0x00, 0x01, 0, 1, 0x06, 0x20, 0, 2, 0xFF,
        ];

        assert_eq!(parse_centurion_feature_frame(&frame, 0, 10, &mut table), 3);
        assert_eq!(table.get(&0x0620), Some(&2));
        assert_eq!(table.get(&0x0001), Some(&1));

        // A wrap back to IRoot ends the table
        let mut table = HashMap::new();
        let frame = [2, 0x01, 0x01, 0, 1, 0x00, 0x00, 0, 0];
        assert_eq!(parse_centurion_feature_frame(&frame, 5, 10, &mut table), 1);
    }
}
