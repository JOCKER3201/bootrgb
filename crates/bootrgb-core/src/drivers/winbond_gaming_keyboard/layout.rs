// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The key list of a Winbond gaming keyboard: which LED name and which
//! (message, index) slot of the 8 colour messages each LED has.
//!
//! This is a port of the part of OpenRGB's `KeyboardLayoutManager` that
//! `RGBController_WinbondGamingKeyboard` uses (base key blocks, regional
//! edits, overlay swaps, the 60 % fixes) together with the controller's own
//! `InitLayouts` slot tables. OpenRGB's behaviour is reproduced as it is,
//! including its quirks, because the LED order is the index space of
//! OpenRGB profiles that `bootrgb import-openrgb` reads:
//!
//! - `SwapKey` inserts a missing key before the *preceding* key, so the
//!   four extra multimedia keys of full-size boards end up between Scroll
//!   Lock and Pause.
//! - Overlay entries are applied with `SwapKeys`, which ignores their
//!   opcode, so the JIS Yen key replaces Backspace instead of being
//!   inserted in front of it.
//! - On 60 % boards the Escape key replaces the backtick key and carries no
//!   slot (value 0), so it cannot be coloured.
//!
//! The expected lists were generated from the real `KeyboardLayoutManager`
//! sources and are checked by a hash in the tests.

/// Keyboard layouts the version string can announce.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    Ansi,
    Iso,
    Jis,
}

/// Physical sizes of the Winbond keyboards.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Size {
    Full,
    Tkl,
    Sixty,
}

/// One key LED: its OpenRGB name and its colour slot. `value` is
/// `1 << 16 | message << 8 | index`, 0 when the key has no slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Led {
    pub name: &'static str,
    pub value: u32,
}

impl Led {
    /// `(message number, LED index in the message)`, or `None` without slot.
    pub fn slot(self) -> Option<(u8, u8)> {
        if self.value == 0 {
            None
        } else {
            Some(((self.value >> 8) as u8, self.value as u8))
        }
    }
}

const ZONE_MAIN: u8 = 1;
const ZONE_FN_ROW: u8 = 2;
const ZONE_EXTRA: u8 = 4;
const ZONE_NUMPAD: u8 = 8;

impl Size {
    fn zones(self) -> u8 {
        match self {
            Size::Full => ZONE_MAIN | ZONE_FN_ROW | ZONE_EXTRA | ZONE_NUMPAD,
            Size::Tkl => ZONE_MAIN | ZONE_FN_ROW | ZONE_EXTRA,
            Size::Sixty => ZONE_MAIN,
        }
    }
}

/// OpenRGB's `KV(MSG_NUM, IDX)` macro.
pub const fn kv(message: u32, index: u32) -> u32 {
    message << 8 | index | 1 << 16
}

/// Message number that marks the logo light.
pub const LOGO_MESSAGE: u8 = 255;

#[derive(Clone, Copy)]
struct Key {
    row: u8,
    col: u8,
    value: u32,
    name: &'static str,
}

const fn key(row: u8, col: u8, name: &'static str) -> Key {
    Key {
        row,
        col,
        value: 0,
        name,
    }
}

const MAIN: [Key; 63] = [
    key(1, 0, "Key: `"),
    key(1, 1, "Key: 1"),
    key(1, 2, "Key: 2"),
    key(1, 3, "Key: 3"),
    key(1, 4, "Key: 4"),
    key(1, 5, "Key: 5"),
    key(1, 6, "Key: 6"),
    key(1, 7, "Key: 7"),
    key(1, 8, "Key: 8"),
    key(1, 9, "Key: 9"),
    key(1, 10, "Key: 0"),
    key(1, 11, "Key: -"),
    key(1, 12, "Key: ="),
    key(1, 13, "Key: Backspace"),
    key(2, 0, "Key: Tab"),
    key(2, 1, "Key: Q"),
    key(2, 2, "Key: W"),
    key(2, 3, "Key: E"),
    key(2, 4, "Key: R"),
    key(2, 5, "Key: T"),
    key(2, 6, "Key: Y"),
    key(2, 7, "Key: U"),
    key(2, 8, "Key: I"),
    key(2, 9, "Key: O"),
    key(2, 10, "Key: P"),
    key(2, 11, "Key: ["),
    key(2, 12, "Key: ]"),
    key(2, 13, "Key: \\ (ANSI)"),
    key(3, 0, "Key: Caps Lock"),
    key(3, 1, "Key: A"),
    key(3, 2, "Key: S"),
    key(3, 3, "Key: D"),
    key(3, 4, "Key: F"),
    key(3, 5, "Key: G"),
    key(3, 6, "Key: H"),
    key(3, 7, "Key: J"),
    key(3, 8, "Key: K"),
    key(3, 9, "Key: L"),
    key(3, 10, "Key: ;"),
    key(3, 11, "Key: '"),
    key(3, 12, "Key: #"),
    key(3, 13, "Key: Enter"),
    key(4, 0, "Key: Left Shift"),
    key(4, 1, "Key: \\ (ISO)"),
    key(4, 2, "Key: Z"),
    key(4, 3, "Key: X"),
    key(4, 4, "Key: C"),
    key(4, 5, "Key: V"),
    key(4, 6, "Key: B"),
    key(4, 7, "Key: N"),
    key(4, 8, "Key: M"),
    key(4, 9, "Key: ,"),
    key(4, 10, "Key: ."),
    key(4, 11, "Key: /"),
    key(4, 13, "Key: Right Shift"),
    key(5, 0, "Key: Left Control"),
    key(5, 1, "Key: Left Windows"),
    key(5, 2, "Key: Left Alt"),
    key(5, 6, "Key: Space"),
    key(5, 10, "Key: Right Alt"),
    key(5, 11, "Key: Right Fn"),
    key(5, 12, "Key: Menu"),
    key(5, 13, "Key: Right Control"),
];

const FN_ROW: [Key; 13] = [
    key(0, 0, "Key: Escape"),
    key(0, 2, "Key: F1"),
    key(0, 3, "Key: F2"),
    key(0, 4, "Key: F3"),
    key(0, 5, "Key: F4"),
    key(0, 6, "Key: F5"),
    key(0, 7, "Key: F6"),
    key(0, 8, "Key: F7"),
    key(0, 9, "Key: F8"),
    key(0, 10, "Key: F9"),
    key(0, 11, "Key: F10"),
    key(0, 12, "Key: F11"),
    key(0, 13, "Key: F12"),
];

const EXTRAS: [Key; 13] = [
    key(0, 14, "Key: Print Screen"),
    key(0, 15, "Key: Scroll Lock"),
    key(0, 16, "Key: Pause/Break"),
    key(1, 14, "Key: Insert"),
    key(1, 15, "Key: Home"),
    key(1, 16, "Key: Page Up"),
    key(2, 14, "Key: Delete"),
    key(2, 15, "Key: End"),
    key(2, 16, "Key: Page Down"),
    key(4, 15, "Key: Up Arrow"),
    key(5, 14, "Key: Left Arrow"),
    key(5, 15, "Key: Down Arrow"),
    key(5, 16, "Key: Right Arrow"),
];

const NUMPAD: [Key; 17] = [
    key(1, 17, "Key: Num Lock"),
    key(1, 18, "Key: Number Pad /"),
    key(1, 19, "Key: Number Pad *"),
    key(1, 20, "Key: Number Pad -"),
    key(2, 17, "Key: Number Pad 7"),
    key(2, 18, "Key: Number Pad 8"),
    key(2, 19, "Key: Number Pad 9"),
    key(2, 20, "Key: Number Pad +"),
    key(3, 17, "Key: Number Pad 4"),
    key(3, 18, "Key: Number Pad 5"),
    key(3, 19, "Key: Number Pad 6"),
    key(4, 17, "Key: Number Pad 1"),
    key(4, 18, "Key: Number Pad 2"),
    key(4, 19, "Key: Number Pad 3"),
    key(4, 20, "Key: Number Pad Enter"),
    key(5, 18, "Key: Number Pad 0"),
    key(5, 19, "Key: Number Pad ."),
];

/// The four extra multimedia keys above the number block (full size only).
const MULTIMEDIA: [Key; 4] = [
    Key {
        row: 0,
        col: 17,
        value: kv(1, 0),
        name: "Key: Media Volume +",
    },
    Key {
        row: 0,
        col: 18,
        value: kv(1, 1),
        name: "Key: Media Volume -",
    },
    Key {
        row: 0,
        col: 19,
        value: kv(1, 2),
        name: "Key: Media Mute",
    },
    Key {
        row: 0,
        col: 20,
        value: kv(1, 3),
        name: "Key: Cylinder?!",
    },
];

/// The slot of every key in key-list order (OpenRGB `InitLayouts`).
fn default_values(size: Size, hator: bool) -> Vec<u32> {
    let zones = size.zones();
    let mut values = Vec::new();
    let mut add = |message: u32, indices: &[u32]| {
        values.extend(indices.iter().map(|&index| kv(message, index)));
    };

    // Message 0: Esc, F1-F12, Print, Scroll Lock, Pause
    if zones & ZONE_FN_ROW != 0 {
        add(0, &[0, 2, 3, 4, 5, 7, 8, 9, 10, 11, 12, 13, 14]);
    }

    if zones & ZONE_EXTRA != 0 {
        add(0, &[15, 16, 17]);
    }

    // Message 1: backtick, 1-0, minus, equals
    if zones & ZONE_MAIN != 0 {
        add(1, &(4..=16).collect::<Vec<u32>>());
        add(2, &[0]);
    }

    // Insert, Home, Page Up
    if zones & ZONE_EXTRA != 0 {
        add(2, &[1, 2, 3]);
    }

    // Num Lock, /, *, -
    if zones & ZONE_NUMPAD != 0 {
        add(2, &[4, 5, 6, 7]);
    }

    // Tab, Q ... O
    if zones & ZONE_MAIN != 0 {
        add(2, &(8..=17).collect::<Vec<u32>>());
        // P, [, ], backslash
        add(3, &[0, 1, 2, if hator { 4 } else { 3 }]);
    }

    // Delete, End, Page Down
    if zones & ZONE_EXTRA != 0 {
        add(3, &[5, 6, 7]);
    }

    // Num 7, 8, 9, +
    if zones & ZONE_NUMPAD != 0 {
        add(3, &[8, 9, 10, 11]);
    }

    // Caps Lock, A, S, D, F
    if zones & ZONE_MAIN != 0 {
        add(3, &[12, 14, 15, 16, 17]);
        // G, H, J, K, L, ;, ', #, Enter
        add(4, &[0, 1, 2, 3, 4, 5, 6, 7, 8]);
    }

    // Num 4, 5, 6
    if zones & ZONE_NUMPAD != 0 {
        add(4, &[12, 13, 14]);
    }

    // Left Shift, ISO backslash
    if zones & ZONE_MAIN != 0 {
        add(4, &[16, 17]);
        // Z ... /, Right Shift
        add(5, &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 12]);
    }

    // Up
    if zones & ZONE_EXTRA != 0 {
        add(5, &[14]);
    }

    // Num 1, 2
    if zones & ZONE_NUMPAD != 0 {
        add(5, &[16, 17]);
        // Num 3, Num Enter
        add(6, &[0, 1]);
    }

    // Left Control, Windows, Left Alt, Space, Right Alt, Fn, Menu, Right Control
    if zones & ZONE_MAIN != 0 {
        add(6, &[2, 3, 4, 8, 12, 13, 14, 15]);
    }

    // Left, Down, Right
    if zones & ZONE_EXTRA != 0 {
        add(6, &[17]);
        add(7, &[0, 1]);
    }

    // Num 0, Num .
    if zones & ZONE_NUMPAD != 0 {
        add(7, &[3, 5]);
    }

    values
}

/// OpenRGB `KeyboardLayoutManager` key list with its edit operations.
struct KeyMap {
    keys: Vec<Key>,
}

impl KeyMap {
    fn rows(&self) -> u8 {
        self.keys.iter().map(|key| key.row).max().unwrap_or(0) + 1
    }

    /// `InsertKey` with the insert-and-shift-right opcode.
    fn insert(&mut self, new: Key) {
        let mut index = self
            .keys
            .iter()
            .position(|key| new.row < key.row || (new.row == key.row && new.col <= key.col))
            .unwrap_or(self.keys.len());
        let mut shift = true;

        if index == self.keys.len() {
            self.keys.push(new);
            shift = false;
        } else if !new.name.is_empty() {
            self.keys.insert(index, new);
            index += 1;
        }

        if shift {
            while index < self.keys.len() {
                if self.keys[index].row == new.row && self.keys[index].col >= new.col {
                    self.keys[index].col += 1;
                }

                if self.keys[index].row > new.row {
                    break;
                }

                index += 1;
            }
        }
    }

    /// `SwapKey`: replaces the key at the position, removes it for an empty
    /// name, or inserts a missing key before the preceding entry.
    fn swap(&mut self, new: Key) {
        if self.keys.is_empty() {
            self.keys.push(new);
            return;
        }

        for index in 0..self.keys.len() {
            let (row, col) = (self.keys[index].row, self.keys[index].col);

            if row == new.row && col == new.col {
                if new.name.is_empty() {
                    self.keys.remove(index);
                } else {
                    self.keys[index].name = new.name;
                    self.keys[index].value = new.value;
                }

                break;
            }

            if row > new.row || (row == new.row && col > new.col) {
                if !new.name.is_empty() {
                    self.keys.insert(index.saturating_sub(1), new);
                }

                break;
            }
        }
    }

    /// `RemoveRow`: drops the keys of a row and moves later rows up. With
    /// an empty row (the 60 % case) the rows above it still move up, as in
    /// OpenRGB.
    fn remove_row(&mut self, row: u8) {
        if row >= self.rows() {
            return;
        }

        self.keys.retain(|key| key.row != row);

        for key in &mut self.keys {
            if key.row > row {
                key.row -= 1;
            }
        }
    }
}

/// The LEDs of the key matrix zone in OpenRGB's order.
pub fn build(layout: Layout, size: Size, hator: bool) -> Vec<Led> {
    let zones = size.zones();
    let mut map = KeyMap { keys: Vec::new() };

    for (flag, keys) in [
        (ZONE_MAIN, &MAIN[..]),
        (ZONE_FN_ROW, &FN_ROW[..]),
        (ZONE_EXTRA, &EXTRAS[..]),
        (ZONE_NUMPAD, &NUMPAD[..]),
    ] {
        if zones & flag != 0 {
            for key in keys {
                map.insert(*key);
            }
        }
    }

    for (key, value) in map.keys.iter_mut().zip(default_values(size, hator)) {
        key.value = value;
    }

    // Regional edits of the base layout (the opcode-less swaps)
    match layout {
        Layout::Ansi => {
            map.swap(key(3, 12, ""));
            map.swap(key(4, 1, ""));
        }
        Layout::Iso => map.swap(key(2, 13, "")),
        // JIS only adds alternative names, which are not used here
        Layout::Jis => {}
    }

    // Regional overlay with the Winbond slots
    let mut overlay: Vec<Key> = match layout {
        Layout::Iso => vec![
            Key {
                row: 3,
                col: 12,
                value: kv(4, 7),
                name: "Key: #",
            },
            Key {
                row: 4,
                col: 1,
                value: kv(4, 17),
                name: "Key: \\ (ISO)",
            },
        ],
        Layout::Jis => vec![Key {
            row: 1,
            col: 13,
            value: kv(1, 17),
            name: "Key: ¥",
        }],
        Layout::Ansi => Vec::new(),
    };

    if size == Size::Full {
        overlay.extend_from_slice(&MULTIMEDIA);
    }

    for key in overlay {
        map.swap(key);
    }

    if size == Size::Sixty {
        map.remove_row(0);
        map.swap(FN_ROW[0]);
    }

    map.keys
        .iter()
        .map(|key| Led {
            name: key.name,
            value: key.value,
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// FNV-1a over `"<value>\t<name>\n"` of every LED.
    fn fingerprint(leds: &[Led]) -> u64 {
        let mut hash: u64 = 0xcbf29ce484222325;

        for led in leds {
            for byte in format!("{}\t{}\n", led.value, led.name).bytes() {
                hash ^= u64::from(byte);
                hash = hash.wrapping_mul(0x100000001b3);
            }
        }

        hash
    }

    /// Generated with OpenRGB's real `KeyboardLayoutManager.cpp` and the
    /// controller's `InitLayouts`: (layout, size, Hator, count, fingerprint).
    const REFERENCE: [(Layout, Size, bool, usize, u64); 18] = [
        (Layout::Ansi, Size::Full, false, 108, 0x64aedf38a6bb10e1),
        (Layout::Ansi, Size::Full, true, 108, 0x0a18c00b4a6be6ca),
        (Layout::Iso, Size::Full, false, 109, 0xed0f35f33c81cf8f),
        (Layout::Iso, Size::Full, true, 109, 0xed0f35f33c81cf8f),
        (Layout::Jis, Size::Full, false, 110, 0xc2da33192b2ffde9),
        (Layout::Jis, Size::Full, true, 110, 0xf79d1dfef3c99aba),
        (Layout::Ansi, Size::Tkl, false, 87, 0xdca24fc0678f7c8c),
        (Layout::Ansi, Size::Tkl, true, 87, 0x6ee09cb5ad50899f),
        (Layout::Iso, Size::Tkl, false, 88, 0xc38156863a7cad86),
        (Layout::Iso, Size::Tkl, true, 88, 0xc38156863a7cad86),
        (Layout::Jis, Size::Tkl, false, 89, 0x5e44ee7d99f5c85e),
        (Layout::Jis, Size::Tkl, true, 89, 0x7d6470731f252ead),
        (Layout::Ansi, Size::Sixty, false, 61, 0xc88137c1ba1515a2),
        (Layout::Ansi, Size::Sixty, true, 61, 0xce6658cf3b8121d3),
        (Layout::Iso, Size::Sixty, false, 62, 0x049c485dd8ca06f4),
        (Layout::Iso, Size::Sixty, true, 62, 0x049c485dd8ca06f4),
        (Layout::Jis, Size::Sixty, false, 63, 0x413de098e960bff8),
        (Layout::Jis, Size::Sixty, true, 63, 0x4d39c9a1d43821c5),
    ];

    #[test]
    fn matches_openrgb_key_manager() {
        for (layout, size, hator, count, hash) in REFERENCE {
            let leds = build(layout, size, hator);
            assert_eq!(leds.len(), count, "{layout:?} {size:?} hator={hator}");
            assert_eq!(
                fingerprint(&leds),
                hash,
                "{layout:?} {size:?} hator={hator}"
            );
        }
    }

    #[test]
    fn spot_checks() {
        let iso = build(Layout::Iso, Size::Full, false);
        assert_eq!(iso[0].name, "Key: Escape");
        assert_eq!(iso[0].slot(), Some((0, 0)));
        // The multimedia keys sit before Pause/Break
        let pause = iso.iter().position(|led| led.name == "Key: Pause/Break");
        assert_eq!(pause, Some(iso.len() - 109 + 19));
        assert_eq!(iso[15].name, "Key: Media Volume +");
        assert_eq!(iso[15].slot(), Some((1, 0)));

        let sixty = build(Layout::Ansi, Size::Sixty, false);
        assert_eq!(sixty[0].name, "Key: Escape");
        assert_eq!(sixty[0].slot(), None);

        // Every slot is used once
        for (layout, size, hator, _, _) in REFERENCE {
            let mut slots: Vec<u32> = build(layout, size, hator)
                .iter()
                .filter(|led| led.value != 0)
                .map(|led| led.value)
                .collect();
            let before = slots.len();
            slots.sort_unstable();
            slots.dedup();
            assert_eq!(slots.len(), before, "{layout:?} {size:?}");
        }
    }
}
