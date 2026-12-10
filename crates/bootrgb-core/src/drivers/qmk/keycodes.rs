// SPDX-License-Identifier: GPL-2.0-or-later
//
//! QMK keycode to LED name table, ported from OpenRGB 1.1
//! `Controllers/QMKController/QMKKeycodes.cpp` (`qmk_keynames`) with the
//! names of `RGBController/RGBControllerKeyNames.cpp`.
//!
//! Generated from those two files; the codes are QMK basic keycodes plus
//! the five QMK-OpenRGB extras (196, 202, 203, 216, 217).

/// `(keycode, LED name)`, sorted by keycode.
const KEY_NAMES: &[(u16, &str)] = &[
    (0x0000, ""),
    (0x0001, "Key: Right Fn"),
    (0x0004, "Key: A"),
    (0x0005, "Key: B"),
    (0x0006, "Key: C"),
    (0x0007, "Key: D"),
    (0x0008, "Key: E"),
    (0x0009, "Key: F"),
    (0x000A, "Key: G"),
    (0x000B, "Key: H"),
    (0x000C, "Key: I"),
    (0x000D, "Key: J"),
    (0x000E, "Key: K"),
    (0x000F, "Key: L"),
    (0x0010, "Key: M"),
    (0x0011, "Key: N"),
    (0x0012, "Key: O"),
    (0x0013, "Key: P"),
    (0x0014, "Key: Q"),
    (0x0015, "Key: R"),
    (0x0016, "Key: S"),
    (0x0017, "Key: T"),
    (0x0018, "Key: U"),
    (0x0019, "Key: V"),
    (0x001A, "Key: W"),
    (0x001B, "Key: X"),
    (0x001C, "Key: Y"),
    (0x001D, "Key: Z"),
    (0x001E, "Key: 1"),
    (0x001F, "Key: 2"),
    (0x0020, "Key: 3"),
    (0x0021, "Key: 4"),
    (0x0022, "Key: 5"),
    (0x0023, "Key: 6"),
    (0x0024, "Key: 7"),
    (0x0025, "Key: 8"),
    (0x0026, "Key: 9"),
    (0x0027, "Key: 0"),
    (0x0028, "Key: Enter"),
    (0x0029, "Key: Escape"),
    (0x002A, "Key: Backspace"),
    (0x002B, "Key: Tab"),
    (0x002C, "Key: Space"),
    (0x002D, "Key: -"),
    (0x002E, "Key: ="),
    (0x002F, "Key: ["),
    (0x0030, "Key: ]"),
    (0x0031, "Key: \\ (ANSI)"),
    (0x0032, "Key: #"),
    (0x0033, "Key: ;"),
    (0x0034, "Key: '"),
    (0x0035, "Key: `"),
    (0x0036, "Key: ,"),
    (0x0037, "Key: ."),
    (0x0038, "Key: /"),
    (0x0039, "Key: Caps Lock"),
    (0x003A, "Key: F1"),
    (0x003B, "Key: F2"),
    (0x003C, "Key: F3"),
    (0x003D, "Key: F4"),
    (0x003E, "Key: F5"),
    (0x003F, "Key: F6"),
    (0x0040, "Key: F7"),
    (0x0041, "Key: F8"),
    (0x0042, "Key: F9"),
    (0x0043, "Key: F10"),
    (0x0044, "Key: F11"),
    (0x0045, "Key: F12"),
    (0x0046, "Key: Print Screen"),
    (0x0047, "Key: Scroll Lock"),
    (0x0048, "Key: Pause/Break"),
    (0x0049, "Key: Insert"),
    (0x004A, "Key: Home"),
    (0x004B, "Key: Page Up"),
    (0x004C, "Key: Delete"),
    (0x004D, "Key: End"),
    (0x004E, "Key: Page Down"),
    (0x004F, "Key: Right Arrow"),
    (0x0050, "Key: Left Arrow"),
    (0x0051, "Key: Down Arrow"),
    (0x0052, "Key: Up Arrow"),
    (0x0053, "Key: Num Lock"),
    (0x0054, "Key: Number Pad /"),
    (0x0055, "Key: Number Pad *"),
    (0x0056, "Key: Number Pad -"),
    (0x0057, "Key: Number Pad +"),
    (0x0058, "Key: Number Pad Enter"),
    (0x0059, "Key: Number Pad 1"),
    (0x005A, "Key: Number Pad 2"),
    (0x005B, "Key: Number Pad 3"),
    (0x005C, "Key: Number Pad 4"),
    (0x005D, "Key: Number Pad 5"),
    (0x005E, "Key: Number Pad 6"),
    (0x005F, "Key: Number Pad 7"),
    (0x0060, "Key: Number Pad 8"),
    (0x0061, "Key: Number Pad 9"),
    (0x0062, "Key: Number Pad 0"),
    (0x0063, "Key: Number Pad ."),
    (0x0064, "Key: \\ (ISO)"),
    (0x0065, "Key: Menu"),
    (0x0068, "Key: F13"),
    (0x0069, "Key: F14"),
    (0x006A, "Key: F15"),
    (0x006B, "Key: F16"),
    (0x006C, "Key: F17"),
    (0x006D, "Key: F18"),
    (0x006E, "Key: F19"),
    (0x006F, "Key: F20"),
    (0x0070, "Key: F21"),
    (0x0071, "Key: F22"),
    (0x0072, "Key: F23"),
    (0x0073, "Key: F24"),
    (0x00A8, "Key: Media Mute"),
    (0x00A9, "Key: Media Volume +"),
    (0x00AA, "Key: Media Volume -"),
    (0x00AB, "Key: Media Next"),
    (0x00AC, "Key: Media Previous"),
    (0x00AD, "Key: Media Stop"),
    (0x00AE, "Key: Media Play/Pause"),
    (0x00AF, "Key: Media Select"),
    (0x00B0, "Key: Media Eject"),
    (0x00BD, "Key: Brightness Up"),
    (0x00BE, "Key: Brightness Down"),
    (0x00C4, "Key: Task Manager"),
    (0x00CA, "Key: RGB Brightness Up"),
    (0x00CB, "Key: RGB Brightness Down"),
    (0x00D8, "Key: Left Shift"),
    (0x00D9, "Key: Right Shift"),
    (0x00E0, "Key: Left Control"),
    (0x00E1, "Key: Left Shift"),
    (0x00E2, "Key: Left Alt"),
    (0x00E3, "Key: Left Windows"),
    (0x00E4, "Key: Right Control"),
    (0x00E5, "Key: Right Shift"),
    (0x00E6, "Key: Right Alt"),
    (0x00E7, "Key: Right Windows"),
];

/// The OpenRGB LED name of a QMK keycode, `None` when OpenRGB's map has no
/// entry for it.
pub fn key_name(code: u16) -> Option<&'static str> {
    KEY_NAMES
        .binary_search_by_key(&code, |&(key, _)| key)
        .ok()
        .map(|index| KEY_NAMES[index].1)
}

/// What OpenRGB's `qmk_keynames[code]` yields: the name, or an empty string
/// for unknown codes (`std::map::operator[]` default-constructs one).
pub fn key_name_or_empty(code: u16) -> &'static str {
    key_name(code).unwrap_or("")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_is_sorted_and_unique() {
        assert!(KEY_NAMES.windows(2).all(|pair| pair[0].0 < pair[1].0));
        assert_eq!(KEY_NAMES.len(), 136);
    }

    #[test]
    fn looks_up_names() {
        assert_eq!(key_name(0x0004), Some("Key: A"));
        assert_eq!(key_name(0x0029), Some("Key: Escape"));
        assert_eq!(key_name(0x0001), Some("Key: Right Fn"));
        assert_eq!(key_name(196), Some("Key: Task Manager"));
        assert_eq!(key_name(216), Some("Key: Left Shift"));
        assert_eq!(key_name(0x00E7), Some("Key: Right Windows"));
        assert_eq!(key_name(0x5221), None);
        assert_eq!(key_name_or_empty(0x0000), "");
        assert_eq!(key_name_or_empty(0x7FFF), "");
    }
}
