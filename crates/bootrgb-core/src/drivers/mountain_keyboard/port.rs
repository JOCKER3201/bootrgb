// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The report transport the Mountain keyboards are driven through, so the
//! packet sequences can be tested without hardware.

use std::io;
use std::thread;
use std::time::Duration;

use crate::hid::HidDevice;

/// Length of every report, including the leading report id byte (0).
pub(super) const REPORT_LEN: usize = 65;

/// One hidraw node of a keyboard.
pub(super) trait Port: Send + 'static {
    /// Sends an output report (`data[0]` is the report id, 0).
    fn write(&mut self, data: &[u8]) -> io::Result<()>;

    /// Sends a feature report (`data[0]` is the report id, 0).
    fn send_feature(&mut self, data: &[u8]) -> io::Result<()>;

    /// Reads a feature report into `buffer` (`buffer[0]` is the report id).
    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize>;

    /// Waits between two reports; tests replace this with a no-op.
    fn pause(&self, duration: Duration) {
        thread::sleep(duration);
    }
}

impl Port for HidDevice {
    fn write(&mut self, data: &[u8]) -> io::Result<()> {
        HidDevice::write(self, data).map(|_| ())
    }

    fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
        self.send_feature_report(data).map(|_| ())
    }

    fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        self.get_feature_report(buffer)
    }
}

/// Records everything written; used by the unit tests of both keyboards.
#[cfg(test)]
pub(super) mod fake {
    use super::*;
    use std::sync::{Arc, Mutex};

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(in crate::drivers::mountain_keyboard) enum Kind {
        Output,
        Feature,
        FeatureRead,
    }

    pub(in crate::drivers::mountain_keyboard) type Log = Arc<Mutex<Vec<(Kind, Vec<u8>)>>>;

    /// A port that logs every transfer and never waits.
    pub(in crate::drivers::mountain_keyboard) struct FakePort {
        pub log: Log,
        pub fail: bool,
    }

    impl FakePort {
        pub fn new() -> (FakePort, Log) {
            let log = Log::default();
            (
                FakePort {
                    log: log.clone(),
                    fail: false,
                },
                log,
            )
        }
    }

    impl Port for FakePort {
        fn write(&mut self, data: &[u8]) -> io::Result<()> {
            if self.fail {
                return Err(io::Error::other("fake failure"));
            }
            self.log.lock().unwrap().push((Kind::Output, data.to_vec()));
            Ok(())
        }

        fn send_feature(&mut self, data: &[u8]) -> io::Result<()> {
            if self.fail {
                return Err(io::Error::other("fake failure"));
            }
            self.log
                .lock()
                .unwrap()
                .push((Kind::Feature, data.to_vec()));
            Ok(())
        }

        fn get_feature(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            self.log
                .lock()
                .unwrap()
                .push((Kind::FeatureRead, buffer.to_vec()));
            Ok(buffer.len())
        }

        fn pause(&self, _duration: Duration) {}
    }
}
