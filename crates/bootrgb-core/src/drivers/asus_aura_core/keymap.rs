// SPDX-License-Identifier: GPL-2.0-or-later
//
//! A port of the parts of OpenRGB's `KeyboardLayoutManager` (Chris M, Dr_No)
//! that the ASUS Aura Core laptop controller uses: the base key matrix of a
//! full-size or 75 % keyboard, the ANSI / ISO QWERTY overlays and the edit
//! operations (insert and shift right, swap, remove and shift left, insert
//! row).
//!
//! The matrix itself is not needed by bootrgb. What matters is the order of
//! the keys and the buffer index (`value`) of every key, because OpenRGB
//! profiles list one colour per LED in that order. Every quirk of the
//! original (for example `InsertKey` appending an unnamed key at the end of
//! the list, or `SwapKey` inserting one position early) is kept on purpose.

/// OpenRGB key names (`RGBControllerKeyNames.cpp`), English variants only.
pub(super) mod names {
    pub const UNUSED: &str = "";
    pub const ESCAPE: &str = "Key: Escape";
    pub const F1: &str = "Key: F1";
    pub const F2: &str = "Key: F2";
    pub const F3: &str = "Key: F3";
    pub const F4: &str = "Key: F4";
    pub const F5: &str = "Key: F5";
    pub const F6: &str = "Key: F6";
    pub const F7: &str = "Key: F7";
    pub const F8: &str = "Key: F8";
    pub const F9: &str = "Key: F9";
    pub const F10: &str = "Key: F10";
    pub const F11: &str = "Key: F11";
    pub const F12: &str = "Key: F12";
    pub const PRINT_SCREEN: &str = "Key: Print Screen";
    pub const SCROLL_LOCK: &str = "Key: Scroll Lock";
    pub const PAUSE_BREAK: &str = "Key: Pause/Break";
    pub const BACK_TICK: &str = "Key: `";
    pub const N1: &str = "Key: 1";
    pub const N2: &str = "Key: 2";
    pub const N3: &str = "Key: 3";
    pub const N4: &str = "Key: 4";
    pub const N5: &str = "Key: 5";
    pub const N6: &str = "Key: 6";
    pub const N7: &str = "Key: 7";
    pub const N8: &str = "Key: 8";
    pub const N9: &str = "Key: 9";
    pub const N0: &str = "Key: 0";
    pub const MINUS: &str = "Key: -";
    pub const EQUALS: &str = "Key: =";
    pub const BACKSPACE: &str = "Key: Backspace";
    pub const INSERT: &str = "Key: Insert";
    pub const HOME: &str = "Key: Home";
    pub const PAGE_UP: &str = "Key: Page Up";
    pub const TAB: &str = "Key: Tab";
    pub const Q: &str = "Key: Q";
    pub const W: &str = "Key: W";
    pub const E: &str = "Key: E";
    pub const R: &str = "Key: R";
    pub const T: &str = "Key: T";
    pub const Y: &str = "Key: Y";
    pub const U: &str = "Key: U";
    pub const I: &str = "Key: I";
    pub const O: &str = "Key: O";
    pub const P: &str = "Key: P";
    pub const LEFT_BRACKET: &str = "Key: [";
    pub const RIGHT_BRACKET: &str = "Key: ]";
    pub const ANSI_BACK_SLASH: &str = "Key: \\ (ANSI)";
    pub const DELETE: &str = "Key: Delete";
    pub const END: &str = "Key: End";
    pub const PAGE_DOWN: &str = "Key: Page Down";
    pub const CAPS_LOCK: &str = "Key: Caps Lock";
    pub const A: &str = "Key: A";
    pub const S: &str = "Key: S";
    pub const D: &str = "Key: D";
    pub const F: &str = "Key: F";
    pub const G: &str = "Key: G";
    pub const H: &str = "Key: H";
    pub const J: &str = "Key: J";
    pub const K: &str = "Key: K";
    pub const L: &str = "Key: L";
    pub const SEMICOLON: &str = "Key: ;";
    pub const QUOTE: &str = "Key: '";
    pub const POUND: &str = "Key: #";
    pub const ANSI_ENTER: &str = "Key: Enter";
    pub const LEFT_SHIFT: &str = "Key: Left Shift";
    pub const ISO_BACK_SLASH: &str = "Key: \\ (ISO)";
    pub const Z: &str = "Key: Z";
    pub const X: &str = "Key: X";
    pub const C: &str = "Key: C";
    pub const V: &str = "Key: V";
    pub const B: &str = "Key: B";
    pub const N: &str = "Key: N";
    pub const M: &str = "Key: M";
    pub const COMMA: &str = "Key: ,";
    pub const PERIOD: &str = "Key: .";
    pub const FORWARD_SLASH: &str = "Key: /";
    pub const RIGHT_SHIFT: &str = "Key: Right Shift";
    pub const UP_ARROW: &str = "Key: Up Arrow";
    pub const LEFT_CONTROL: &str = "Key: Left Control";
    pub const LEFT_WINDOWS: &str = "Key: Left Windows";
    pub const LEFT_FUNCTION: &str = "Key: Left Fn";
    pub const LEFT_ALT: &str = "Key: Left Alt";
    pub const SPACE: &str = "Key: Space";
    pub const RIGHT_ALT: &str = "Key: Right Alt";
    pub const RIGHT_FUNCTION: &str = "Key: Right Fn";
    pub const MENU: &str = "Key: Menu";
    pub const RIGHT_CONTROL: &str = "Key: Right Control";
    pub const LEFT_ARROW: &str = "Key: Left Arrow";
    pub const DOWN_ARROW: &str = "Key: Down Arrow";
    pub const RIGHT_ARROW: &str = "Key: Right Arrow";
    pub const NUMPAD_LOCK: &str = "Key: Num Lock";
    pub const NUMPAD_DIVIDE: &str = "Key: Number Pad /";
    pub const NUMPAD_TIMES: &str = "Key: Number Pad *";
    pub const NUMPAD_MINUS: &str = "Key: Number Pad -";
    pub const NUMPAD_PLUS: &str = "Key: Number Pad +";
    pub const NUMPAD_PERIOD: &str = "Key: Number Pad .";
    pub const NUMPAD_ENTER: &str = "Key: Number Pad Enter";
    pub const NUMPAD_0: &str = "Key: Number Pad 0";
    pub const NUMPAD_1: &str = "Key: Number Pad 1";
    pub const NUMPAD_2: &str = "Key: Number Pad 2";
    pub const NUMPAD_3: &str = "Key: Number Pad 3";
    pub const NUMPAD_4: &str = "Key: Number Pad 4";
    pub const NUMPAD_5: &str = "Key: Number Pad 5";
    pub const NUMPAD_6: &str = "Key: Number Pad 6";
    pub const NUMPAD_7: &str = "Key: Number Pad 7";
    pub const NUMPAD_8: &str = "Key: Number Pad 8";
    pub const NUMPAD_9: &str = "Key: Number Pad 9";
    pub const MEDIA_PLAY_PAUSE: &str = "Key: Media Play/Pause";
    pub const MEDIA_PREVIOUS: &str = "Key: Media Previous";
    pub const MEDIA_NEXT: &str = "Key: Media Next";
    pub const MEDIA_STOP: &str = "Key: Media Stop";
    pub const MEDIA_MUTE: &str = "Key: Media Mute";
    pub const MEDIA_VOLUME_DOWN: &str = "Key: Media Volume -";
    pub const MEDIA_VOLUME_UP: &str = "Key: Media Volume +";
}

use names as n;

/// `KEYBOARD_ZONE_*` bits of the keyboard size.
const ZONE_MAIN: u8 = 1 << 0;
const ZONE_FN_ROW: u8 = 1 << 1;
const ZONE_EXTRA: u8 = 1 << 2;
const ZONE_NUMPAD: u8 = 1 << 3;

/// `KEYBOARD_SIZE_*`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Size {
    Empty,
    Full,
    SeventyFive,
}

impl Size {
    fn bits(self) -> u8 {
        match self {
            Size::Empty => 0,
            Size::Full => ZONE_MAIN | ZONE_FN_ROW | ZONE_EXTRA | ZONE_NUMPAD,
            Size::SeventyFive => ZONE_MAIN | ZONE_FN_ROW,
        }
    }
}

/// The regional layout the keyboard reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Layout {
    AnsiQwerty,
    IsoQwerty,
}

/// `KEYBOARD_OPCODE_*` (the ones the Aura Core tables use).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Op {
    InsertShiftRight,
    SwapOnly,
    RemoveShiftLeft,
    InsertRow,
}

/// One entry of an edit list (`keyboard_led` with an opcode).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Edit {
    pub row: u32,
    pub col: u32,
    pub value: u32,
    pub name: &'static str,
    pub op: Op,
}

/// Insert a named key at `(row, col)`, shifting the rest of the row right.
pub(super) const fn ins(row: u32, col: u32, value: u32, name: &'static str) -> Edit {
    Edit {
        row,
        col,
        value,
        name,
        op: Op::InsertShiftRight,
    }
}

/// Insert an unnamed gap at `(row, col)`.
pub(super) const fn gap(row: u32, col: u32) -> Edit {
    ins(row, col, 0, n::UNUSED)
}

/// Replace the key at `(row, col)`.
pub(super) const fn swap(row: u32, col: u32, value: u32, name: &'static str) -> Edit {
    Edit {
        row,
        col,
        value,
        name,
        op: Op::SwapOnly,
    }
}

/// Delete the key at `(row, col)` without shifting.
pub(super) const fn delete(row: u32, col: u32) -> Edit {
    swap(row, col, 0, n::UNUSED)
}

/// Remove the key at `(row, col)`, shifting the rest of the row left.
pub(super) const fn remove(row: u32, col: u32) -> Edit {
    Edit {
        row,
        col,
        value: 0,
        name: n::UNUSED,
        op: Op::RemoveShiftLeft,
    }
}

/// Insert a row before `row` and put a named key at `(row, col)`.
pub(super) const fn ins_row(row: u32, col: u32, value: u32, name: &'static str) -> Edit {
    Edit {
        row,
        col,
        value,
        name,
        op: Op::InsertRow,
    }
}

/// One LED of a keyboard map.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct Key {
    pub row: u32,
    pub col: u32,
    /// Index into the device's colour buffer.
    pub value: u32,
    pub name: &'static str,
}

type Base = (u32, u32, &'static str);

const MAIN: &[Base] = &[
    (1, 0, n::BACK_TICK),
    (1, 1, n::N1),
    (1, 2, n::N2),
    (1, 3, n::N3),
    (1, 4, n::N4),
    (1, 5, n::N5),
    (1, 6, n::N6),
    (1, 7, n::N7),
    (1, 8, n::N8),
    (1, 9, n::N9),
    (1, 10, n::N0),
    (1, 11, n::MINUS),
    (1, 12, n::EQUALS),
    (1, 13, n::BACKSPACE),
    (2, 0, n::TAB),
    (2, 1, n::Q),
    (2, 2, n::W),
    (2, 3, n::E),
    (2, 4, n::R),
    (2, 5, n::T),
    (2, 6, n::Y),
    (2, 7, n::U),
    (2, 8, n::I),
    (2, 9, n::O),
    (2, 10, n::P),
    (2, 11, n::LEFT_BRACKET),
    (2, 12, n::RIGHT_BRACKET),
    (2, 13, n::ANSI_BACK_SLASH),
    (3, 0, n::CAPS_LOCK),
    (3, 1, n::A),
    (3, 2, n::S),
    (3, 3, n::D),
    (3, 4, n::F),
    (3, 5, n::G),
    (3, 6, n::H),
    (3, 7, n::J),
    (3, 8, n::K),
    (3, 9, n::L),
    (3, 10, n::SEMICOLON),
    (3, 11, n::QUOTE),
    (3, 12, n::POUND),
    (3, 13, n::ANSI_ENTER),
    (4, 0, n::LEFT_SHIFT),
    (4, 1, n::ISO_BACK_SLASH),
    (4, 2, n::Z),
    (4, 3, n::X),
    (4, 4, n::C),
    (4, 5, n::V),
    (4, 6, n::B),
    (4, 7, n::N),
    (4, 8, n::M),
    (4, 9, n::COMMA),
    (4, 10, n::PERIOD),
    (4, 11, n::FORWARD_SLASH),
    (4, 13, n::RIGHT_SHIFT),
    (5, 0, n::LEFT_CONTROL),
    (5, 1, n::LEFT_WINDOWS),
    (5, 2, n::LEFT_ALT),
    (5, 6, n::SPACE),
    (5, 10, n::RIGHT_ALT),
    (5, 11, n::RIGHT_FUNCTION),
    (5, 12, n::MENU),
    (5, 13, n::RIGHT_CONTROL),
];

const FN_ROW: &[Base] = &[
    (0, 0, n::ESCAPE),
    (0, 2, n::F1),
    (0, 3, n::F2),
    (0, 4, n::F3),
    (0, 5, n::F4),
    (0, 6, n::F5),
    (0, 7, n::F6),
    (0, 8, n::F7),
    (0, 9, n::F8),
    (0, 10, n::F9),
    (0, 11, n::F10),
    (0, 12, n::F11),
    (0, 13, n::F12),
];

const EXTRAS: &[Base] = &[
    (0, 14, n::PRINT_SCREEN),
    (0, 15, n::SCROLL_LOCK),
    (0, 16, n::PAUSE_BREAK),
    (1, 14, n::INSERT),
    (1, 15, n::HOME),
    (1, 16, n::PAGE_UP),
    (2, 14, n::DELETE),
    (2, 15, n::END),
    (2, 16, n::PAGE_DOWN),
    (4, 15, n::UP_ARROW),
    (5, 14, n::LEFT_ARROW),
    (5, 15, n::DOWN_ARROW),
    (5, 16, n::RIGHT_ARROW),
];

const NUMPAD: &[Base] = &[
    (1, 17, n::NUMPAD_LOCK),
    (1, 18, n::NUMPAD_DIVIDE),
    (1, 19, n::NUMPAD_TIMES),
    (1, 20, n::NUMPAD_MINUS),
    (2, 17, n::NUMPAD_7),
    (2, 18, n::NUMPAD_8),
    (2, 19, n::NUMPAD_9),
    (2, 20, n::NUMPAD_PLUS),
    (3, 17, n::NUMPAD_4),
    (3, 18, n::NUMPAD_5),
    (3, 19, n::NUMPAD_6),
    (4, 17, n::NUMPAD_1),
    (4, 18, n::NUMPAD_2),
    (4, 19, n::NUMPAD_3),
    (4, 20, n::NUMPAD_ENTER),
    (5, 18, n::NUMPAD_0),
    (5, 19, n::NUMPAD_PERIOD),
];

/// `ansi_qwerty`: drop the ISO-only keys.
const ANSI_QWERTY: &[Edit] = &[delete(3, 12), delete(4, 1)];

/// `iso_qwerty`: drop the ANSI-only backslash.
const ISO_QWERTY: &[Edit] = &[delete(2, 13)];

/// A keyboard map under construction (`KeyboardLayoutManager`).
#[derive(Clone, Debug, Default)]
pub(super) struct Keymap {
    keys: Vec<Key>,
    rows: u32,
    cols: u32,
}

impl Keymap {
    /// The constructor with values: base blocks of `size`, `values` assigned
    /// in key order, then the regional overlay.
    pub fn new(layout: Layout, size: Size, values: &[u32]) -> Keymap {
        let mut map = Keymap::default();

        if size == Size::Empty {
            return map;
        }

        let bits = size.bits();
        let blocks = [
            (ZONE_MAIN, MAIN),
            (ZONE_FN_ROW, FN_ROW),
            (ZONE_EXTRA, EXTRAS),
            (ZONE_NUMPAD, NUMPAD),
        ];

        for (bit, block) in blocks {
            if bits & bit != 0 {
                for &(row, col, name) in block {
                    map.insert_key(Key {
                        row,
                        col,
                        value: 0,
                        name,
                    });
                }

                map.update_dimensions();
            }
        }

        for (key, &value) in map.keys.iter_mut().zip(values) {
            key.value = value;
        }

        map.change_keys(match layout {
            Layout::AnsiQwerty => ANSI_QWERTY,
            Layout::IsoQwerty => ISO_QWERTY,
        });
        map.update_dimensions();
        map
    }

    /// An empty map (`KEYBOARD_SIZE_EMPTY`) to be built from edits only.
    pub fn empty() -> Keymap {
        Keymap::default()
    }

    /// `ChangeKeys`: applies an edit list in order.
    pub fn change_keys(&mut self, edits: &[Edit]) {
        for edit in edits {
            let key = Key {
                row: edit.row,
                col: edit.col,
                value: edit.value,
                name: edit.name,
            };

            match edit.op {
                Op::InsertShiftRight => self.insert_key(key),
                Op::SwapOnly => self.swap_key(key),
                Op::RemoveShiftLeft => self.remove_key(key.row, key.col),
                Op::InsertRow => {
                    if self.insert_row(key.row) {
                        self.swap_key(key);
                    }
                }
            }
        }

        self.update_dimensions();
    }

    pub fn keys(&self) -> &[Key] {
        &self.keys
    }

    fn update_dimensions(&mut self) {
        let max_row = self.keys.iter().map(|key| key.row).max().unwrap_or(0);
        let max_col = self.keys.iter().map(|key| key.col).max().unwrap_or(0);
        self.rows = max_row + 1;
        self.cols = max_col + 1;
    }

    fn insert_key(&mut self, key: Key) {
        let (row, col) = (key.row, key.col);
        let mut index = self
            .keys
            .iter()
            .position(|other| row < other.row || (row == other.row && col <= other.col))
            .unwrap_or(self.keys.len());
        let mut shift_row = true;

        if index == self.keys.len() {
            self.keys.push(key);
            shift_row = false;
        } else if key.name.is_empty() {
            // An unnamed key in the middle is not stored: it only shifts
        } else {
            self.keys.insert(index, key);
            index += 1;
        }

        if shift_row {
            while index < self.keys.len() {
                if self.keys[index].row == row && self.keys[index].col >= col {
                    self.keys[index].col += 1;
                }

                if self.keys[index].row > row {
                    break;
                }

                index += 1;
            }
        }
    }

    fn swap_key(&mut self, key: Key) {
        if self.keys.is_empty() {
            self.keys.push(key);
            return;
        }

        for index in 0..self.keys.len() {
            let other = &self.keys[index];

            if other.row == key.row && other.col == key.col {
                if key.name.is_empty() {
                    self.keys.remove(index);
                } else {
                    self.keys[index].name = key.name;
                    self.keys[index].value = key.value;
                }

                return;
            }

            if other.row > key.row || (other.row == key.row && other.col > key.col) {
                if !key.name.is_empty() {
                    // OpenRGB inserts before the previous key (or at the
                    // front), not before this one
                    self.keys.insert(index.saturating_sub(1), key);
                }

                return;
            }
        }
    }

    fn remove_key(&mut self, row: u32, col: u32) {
        for index in 0..self.keys.len() {
            let other = &self.keys[index];

            if other.row == row && other.col == col {
                self.keys.remove(index);
                self.shift_left(index, row);
                return;
            }

            if other.row == row && col < other.col {
                self.shift_left(index, row);
                return;
            }
        }
    }

    fn shift_left(&mut self, from: usize, row: u32) {
        for key in self.keys[from..].iter_mut() {
            if key.row != row {
                break;
            }

            key.col = key.col.saturating_sub(1);
        }
    }

    fn insert_row(&mut self, row: u32) -> bool {
        if row >= self.rows {
            return false;
        }

        if let Some(first) = self.keys.iter().position(|key| row <= key.row) {
            for key in &mut self.keys[first..] {
                key.row += 1;
            }
        }

        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plain(count: usize) -> Vec<u32> {
        (1..=count as u32).collect()
    }

    #[test]
    fn base_blocks_have_the_standard_key_counts() {
        // An empty keyboard has no keys
        let empty = Keymap::new(Layout::AnsiQwerty, Size::Empty, &[]);
        assert!(empty.keys().is_empty());

        // The main block has 63 keys, the function row 13; the overlays
        // remove the ISO-only (ANSI) or the ANSI-only (ISO) keys
        let ansi = Keymap::new(Layout::AnsiQwerty, Size::SeventyFive, &plain(200));
        let iso = Keymap::new(Layout::IsoQwerty, Size::SeventyFive, &plain(200));
        assert_eq!(ansi.keys().len(), 63 + 13 - 2);
        assert_eq!(iso.keys().len(), 63 + 13 - 1);

        // Full size: + 13 extra keys + 17 numpad keys
        let full = Keymap::new(Layout::AnsiQwerty, Size::Full, &plain(200));
        assert_eq!(full.keys().len(), 63 + 13 + 13 + 17 - 2);
    }

    #[test]
    fn keys_are_ordered_by_row_then_column() {
        let full = Keymap::new(Layout::IsoQwerty, Size::Full, &plain(200));
        let positions: Vec<(u32, u32)> = full.keys().iter().map(|k| (k.row, k.col)).collect();
        let mut sorted = positions.clone();
        sorted.sort();
        assert_eq!(positions, sorted);
        assert_eq!(full.keys()[0].name, n::ESCAPE);
        assert_eq!(full.keys()[12].name, n::F12);
        assert_eq!(full.keys()[13].name, n::PRINT_SCREEN);
    }

    #[test]
    fn values_follow_the_unedited_key_order() {
        let map = Keymap::new(Layout::AnsiQwerty, Size::SeventyFive, &plain(200));
        // The first key of the function row got the first value
        assert_eq!(map.keys()[0].value, 1);
        assert_eq!(map.keys()[0].name, n::ESCAPE);
        // Values 14 (Backspace-row first key) is unaffected by the overlay
        assert_eq!(map.keys()[13].value, 14);
    }

    #[test]
    fn insert_shifts_the_row_to_the_right() {
        let mut map = Keymap::empty();
        map.change_keys(&[ins(0, 0, 10, "a"), ins(0, 1, 11, "b"), ins(0, 2, 12, "c")]);
        map.change_keys(&[ins(0, 1, 20, "x")]);

        let list: Vec<(&str, u32)> = map.keys().iter().map(|k| (k.name, k.col)).collect();
        assert_eq!(list, [("a", 0), ("x", 1), ("b", 2), ("c", 3)]);

        // An unnamed gap in the middle only shifts
        map.change_keys(&[gap(0, 1)]);
        let list: Vec<(&str, u32)> = map.keys().iter().map(|k| (k.name, k.col)).collect();
        assert_eq!(list, [("a", 0), ("x", 2), ("b", 3), ("c", 4)]);
    }

    #[test]
    fn remove_and_swap_follow_openrgb() {
        let mut map = Keymap::empty();
        map.change_keys(&[ins(0, 0, 1, "a"), ins(0, 1, 2, "b"), ins(0, 2, 3, "c")]);

        map.change_keys(&[remove(0, 1)]);
        let list: Vec<(&str, u32)> = map.keys().iter().map(|k| (k.name, k.col)).collect();
        assert_eq!(list, [("a", 0), ("c", 1)]);

        map.change_keys(&[swap(0, 1, 9, "z")]);
        assert_eq!((map.keys()[1].name, map.keys()[1].value), ("z", 9));

        map.change_keys(&[delete(0, 0)]);
        assert_eq!(map.keys().len(), 1);
        assert_eq!(map.keys()[0].col, 1);
    }

    #[test]
    fn insert_row_moves_everything_down() {
        let mut map = Keymap::new(Layout::AnsiQwerty, Size::SeventyFive, &plain(200));
        map.change_keys(&[ins_row(0, 2, 2, n::MEDIA_VOLUME_DOWN)]);

        assert_eq!(map.keys()[0].name, n::MEDIA_VOLUME_DOWN);
        assert_eq!(map.keys()[0].row, 0);
        assert_eq!(map.keys()[1].name, n::ESCAPE);
        assert_eq!(map.keys()[1].row, 1);
    }
}
