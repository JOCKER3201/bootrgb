// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Small helpers for reading sysfs attributes.

use std::fs;
use std::path::Path;

/// Reads an attribute and trims trailing whitespace and newlines.
pub fn read_string(path: impl AsRef<Path>) -> Option<String> {
    let text = fs::read_to_string(path).ok()?;
    Some(text.trim_end().to_string())
}

/// Reads a hexadecimal attribute such as `0x10de` or `10de`.
pub fn read_hex_u16(path: impl AsRef<Path>) -> Option<u16> {
    parse_hex_u16(&read_string(path)?)
}

/// Parses `0x10de` or `10de`.
pub fn parse_hex_u16(text: &str) -> Option<u16> {
    let text = text.trim();
    let hex = text
        .strip_prefix("0x")
        .or_else(|| text.strip_prefix("0X"))
        .unwrap_or(text);
    u16::from_str_radix(hex, 16).ok()
}

/// Parses `KEY=value` lines (uevent files).
pub fn uevent_value<'a>(uevent: &'a str, key: &str) -> Option<&'a str> {
    uevent.lines().find_map(|line| {
        let (name, value) = line.split_once('=')?;
        (name == key).then_some(value)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hex_and_uevent() {
        assert_eq!(parse_hex_u16("0x10de\n"), Some(0x10de));
        assert_eq!(parse_hex_u16("790B"), Some(0x790b));
        assert_eq!(parse_hex_u16("zz"), None);

        let uevent = "DRIVER=hid-generic\nHID_ID=0003:0000046D:0000C08B\nHID_UNIQ=\n";
        assert_eq!(
            uevent_value(uevent, "HID_ID"),
            Some("0003:0000046D:0000C08B")
        );
        assert_eq!(uevent_value(uevent, "HID_UNIQ"), Some(""));
        assert_eq!(uevent_value(uevent, "HID_NAME"), None);
    }
}
