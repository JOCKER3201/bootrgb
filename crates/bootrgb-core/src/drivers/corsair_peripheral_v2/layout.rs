// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The keyboard key maps of the Corsair V2 keyboards.
//!
//! OpenRGB builds these maps with its `KeyboardLayoutManager`: a base map
//! of the standard 104/105-key blocks (function row, main block, extras,
//! numpad), the device's own key values assigned in reading order, the
//! regional layout applied, then the device specific overlay (media keys,
//! macro keys, light bars, ...) inserted. The order of the resulting keys
//! is the LED order of the OpenRGB controller, and the key value is the
//! index of the key's colour in the data sent to the keyboard.
//!
//! This is a compact port of exactly the parts of the layout manager the
//! Corsair V2 devices exercise: insert-and-shift-right, swap/remove and
//! insert-row, including its quirks (the stale row count inside one batch
//! of edits, the "insert before the previous key" rule of a swap into an
//! empty position). Alternate (translated) key names are not needed and
//! left out.

const MEDIA_STOP: &str = "Key: Media Stop";
const MEDIA_PREVIOUS: &str = "Key: Media Previous";
const MEDIA_PLAY_PAUSE: &str = "Key: Media Play/Pause";
const MEDIA_NEXT: &str = "Key: Media Next";
const MEDIA_MUTE: &str = "Key: Media Mute";
const MEDIA_VOLUME_UP: &str = "Key: Media Volume +";
const SPACE: &str = "Key: Space";

/// One key of a map.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Key {
    pub row: u8,
    pub col: u8,
    pub name: String,
    /// Index of the key's colour in the data sent to the device.
    pub value: u32,
}

/// The regional layout the keyboard reports (query 0x41).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KeyboardLayout {
    Ansi,
    Iso,
    Jis,
}

impl KeyboardLayout {
    /// OpenRGB: ISO (2) and JIS (4) select their layouts, ANSI (1), ABNT
    /// (3) and anything else the ANSI QWERTY one.
    pub fn from_device(value: u32) -> KeyboardLayout {
        match value {
            2 => KeyboardLayout::Iso,
            4 => KeyboardLayout::Jis,
            _ => KeyboardLayout::Ansi,
        }
    }
}

/// The overlay a device uses (OpenRGB `corsair_*_layout`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LayoutId {
    K57,
    K60,
    K60Tkl,
    K70,
    K70Pro,
    K70TklCs,
    K70CoreTkl,
    K95,
    K100,
}

/// Which of the standard blocks a layout starts from.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Size {
    Full,
    Tkl,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Op {
    InsertShiftRight,
    Swap,
    InsertRow,
}

struct Edit {
    op: Op,
    row: u8,
    col: u8,
    value: u32,
    name: String,
}

fn edit(op: Op, row: u8, col: u8, value: u32, name: &str) -> Edit {
    Edit {
        op,
        row,
        col,
        value,
        name: name.to_string(),
    }
}

fn shift(row: u8, col: u8, value: u32, name: &str) -> Edit {
    edit(Op::InsertShiftRight, row, col, value, name)
}

fn new_row(row: u8, col: u8, value: u32, name: &str) -> Edit {
    edit(Op::InsertRow, row, col, value, name)
}

fn swap(row: u8, col: u8, value: u32, name: &str) -> Edit {
    edit(Op::Swap, row, col, value, name)
}

type BaseKey = (u8, u8, &'static str);

const MAIN_BLOCK: [BaseKey; 63] = [
    (1, 0, "Key: `"),
    (1, 1, "Key: 1"),
    (1, 2, "Key: 2"),
    (1, 3, "Key: 3"),
    (1, 4, "Key: 4"),
    (1, 5, "Key: 5"),
    (1, 6, "Key: 6"),
    (1, 7, "Key: 7"),
    (1, 8, "Key: 8"),
    (1, 9, "Key: 9"),
    (1, 10, "Key: 0"),
    (1, 11, "Key: -"),
    (1, 12, "Key: ="),
    (1, 13, "Key: Backspace"),
    (2, 0, "Key: Tab"),
    (2, 1, "Key: Q"),
    (2, 2, "Key: W"),
    (2, 3, "Key: E"),
    (2, 4, "Key: R"),
    (2, 5, "Key: T"),
    (2, 6, "Key: Y"),
    (2, 7, "Key: U"),
    (2, 8, "Key: I"),
    (2, 9, "Key: O"),
    (2, 10, "Key: P"),
    (2, 11, "Key: ["),
    (2, 12, "Key: ]"),
    (2, 13, "Key: \\ (ANSI)"),
    (3, 0, "Key: Caps Lock"),
    (3, 1, "Key: A"),
    (3, 2, "Key: S"),
    (3, 3, "Key: D"),
    (3, 4, "Key: F"),
    (3, 5, "Key: G"),
    (3, 6, "Key: H"),
    (3, 7, "Key: J"),
    (3, 8, "Key: K"),
    (3, 9, "Key: L"),
    (3, 10, "Key: ;"),
    (3, 11, "Key: '"),
    (3, 12, "Key: #"),
    (3, 13, "Key: Enter"),
    (4, 0, "Key: Left Shift"),
    (4, 1, "Key: \\ (ISO)"),
    (4, 2, "Key: Z"),
    (4, 3, "Key: X"),
    (4, 4, "Key: C"),
    (4, 5, "Key: V"),
    (4, 6, "Key: B"),
    (4, 7, "Key: N"),
    (4, 8, "Key: M"),
    (4, 9, "Key: ,"),
    (4, 10, "Key: ."),
    (4, 11, "Key: /"),
    (4, 13, "Key: Right Shift"),
    (5, 0, "Key: Left Control"),
    (5, 1, "Key: Left Windows"),
    (5, 2, "Key: Left Alt"),
    (5, 6, SPACE),
    (5, 10, "Key: Right Alt"),
    (5, 11, "Key: Right Fn"),
    (5, 12, "Key: Menu"),
    (5, 13, "Key: Right Control"),
];

const FN_ROW: [BaseKey; 13] = [
    (0, 0, "Key: Escape"),
    (0, 2, "Key: F1"),
    (0, 3, "Key: F2"),
    (0, 4, "Key: F3"),
    (0, 5, "Key: F4"),
    (0, 6, "Key: F5"),
    (0, 7, "Key: F6"),
    (0, 8, "Key: F7"),
    (0, 9, "Key: F8"),
    (0, 10, "Key: F9"),
    (0, 11, "Key: F10"),
    (0, 12, "Key: F11"),
    (0, 13, "Key: F12"),
];

const EXTRAS: [BaseKey; 13] = [
    (0, 14, "Key: Print Screen"),
    (0, 15, "Key: Scroll Lock"),
    (0, 16, "Key: Pause/Break"),
    (1, 14, "Key: Insert"),
    (1, 15, "Key: Home"),
    (1, 16, "Key: Page Up"),
    (2, 14, "Key: Delete"),
    (2, 15, "Key: End"),
    (2, 16, "Key: Page Down"),
    (4, 15, "Key: Up Arrow"),
    (5, 14, "Key: Left Arrow"),
    (5, 15, "Key: Down Arrow"),
    (5, 16, "Key: Right Arrow"),
];

const NUMPAD: [BaseKey; 17] = [
    (1, 17, "Key: Num Lock"),
    (1, 18, "Key: Number Pad /"),
    (1, 19, "Key: Number Pad *"),
    (1, 20, "Key: Number Pad -"),
    (2, 17, "Key: Number Pad 7"),
    (2, 18, "Key: Number Pad 8"),
    (2, 19, "Key: Number Pad 9"),
    (2, 20, "Key: Number Pad +"),
    (3, 17, "Key: Number Pad 4"),
    (3, 18, "Key: Number Pad 5"),
    (3, 19, "Key: Number Pad 6"),
    (4, 17, "Key: Number Pad 1"),
    (4, 18, "Key: Number Pad 2"),
    (4, 19, "Key: Number Pad 3"),
    (4, 20, "Key: Number Pad Enter"),
    (5, 18, "Key: Number Pad 0"),
    (5, 19, "Key: Number Pad ."),
];

/// Key values of a tenkeyless board, in the reading order of the base map
/// (`corsair_tkl_values`).
const TKL_VALUES: [u32; 89] = [
    41, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71, 72, //
    53, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 45, 46, 42, 73, 74, 75, //
    43, 20, 26, 8, 21, 23, 28, 24, 12, 18, 19, 47, 48, 49, 76, 77, 78, //
    57, 4, 22, 7, 9, 10, 11, 13, 14, 15, 51, 52, 50, 40, //
    106, 100, 29, 27, 6, 25, 5, 17, 16, 54, 55, 56, 110, 82, //
    105, 108, 107, 44, 111, 122, 101, 109, 80, 81, 79,
];

/// Key values of a full-size board (`corsair_full_size_values`).
const FULL_VALUES: [u32; 106] = [
    41, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71, 72, //
    53, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 45, 46, 42, 73, 74, 75, 83, 84, 85, 86, //
    43, 20, 26, 8, 21, 23, 28, 24, 12, 18, 19, 47, 48, 49, 76, 77, 78, 95, 96, 97, 87, //
    57, 4, 22, 7, 9, 10, 11, 13, 14, 15, 51, 52, 50, 40, 92, 93, 94, //
    106, 100, 29, 27, 6, 25, 5, 17, 16, 54, 55, 56, 110, 82, 89, 90, 91, 88, //
    105, 108, 107, 44, 111, 122, 101, 109, 80, 81, 79, 98, 99,
];

impl LayoutId {
    fn size(self) -> Size {
        match self {
            LayoutId::K60Tkl | LayoutId::K70TklCs | LayoutId::K70CoreTkl => Size::Tkl,
            _ => Size::Full,
        }
    }

    fn values(self) -> &'static [u32] {
        match self.size() {
            Size::Full => &FULL_VALUES,
            Size::Tkl => &TKL_VALUES,
        }
    }

    /// The device specific edits (OpenRGB `edit_keys`), in order.
    fn edits(self) -> Vec<Edit> {
        match self {
            LayoutId::K57 => {
                let mut edits = vec![
                    new_row(0, 17, 0, "Power/Wireless Indicator"),
                    shift(0, 18, 1, "Lock/Macro Indicator"),
                ];
                edits.extend(
                    (1..=6).map(|row| shift(row, 0, 130 + u32::from(row), &format!("Key: G{row}"))),
                );
                edits
            }
            LayoutId::K60 | LayoutId::K60Tkl | LayoutId::K70 => Vec::new(),
            LayoutId::K70Pro => vec![
                new_row(0, 0, 128, "Profile"),
                shift(0, 1, 113, "Light"),
                shift(0, 2, 114, "Lock"),
                shift(0, 10, 138, "Logo"),
                shift(0, 18, 102, MEDIA_MUTE),
                shift(1, 17, 123, MEDIA_STOP),
                shift(1, 18, 126, MEDIA_PREVIOUS),
                shift(1, 19, 124, MEDIA_PLAY_PAUSE),
                shift(1, 20, 125, MEDIA_NEXT),
                shift(6, 5, 140, SPACE),
                shift(6, 7, 141, SPACE),
            ],
            LayoutId::K70TklCs => vec![
                new_row(0, 1, 123, MEDIA_STOP),
                shift(0, 2, 126, MEDIA_PREVIOUS),
                shift(0, 3, 124, MEDIA_PLAY_PAUSE),
                shift(0, 4, 125, MEDIA_NEXT),
                shift(0, 7, 1, "Logo L"),
                shift(0, 8, 3, "Logo R"),
                shift(0, 11, 128, "Profile"),
                shift(0, 12, 113, "Light"),
                shift(0, 13, 114, "Lock"),
                shift(0, 14, 102, MEDIA_MUTE),
            ],
            LayoutId::K70CoreTkl => vec![
                swap(0, 14, 70, MEDIA_MUTE),
                swap(0, 15, 71, ""),
                swap(0, 16, 72, MEDIA_VOLUME_UP),
            ],
            LayoutId::K95 => {
                let mut edits = vec![
                    swap(5, 11, 112, "Key: Right Windows"),
                    shift(0, 17, 123, MEDIA_STOP),
                    shift(0, 18, 126, MEDIA_PREVIOUS),
                    shift(0, 19, 124, MEDIA_PLAY_PAUSE),
                    shift(0, 20, 125, MEDIA_NEXT),
                    new_row(0, 4, 128, "Profile"),
                    shift(0, 5, 113, "Light"),
                    shift(0, 6, 114, "Lock"),
                    shift(0, 18, 102, MEDIA_MUTE),
                ];
                edits.extend(macro_keys());
                edits.push(new_row(0, 0, 137, "Top Bar 1"));
                edits.extend((1..19u8).map(|col| {
                    shift(
                        0,
                        col,
                        137 + u32::from(col),
                        &format!("Top Bar {}", u32::from(col) + 1),
                    )
                }));
                edits
            }
            LayoutId::K100 => {
                let mut edits = vec![
                    shift(0, 17, 123, MEDIA_STOP),
                    shift(0, 18, 126, MEDIA_PREVIOUS),
                    shift(0, 19, 124, MEDIA_PLAY_PAUSE),
                    shift(0, 20, 125, MEDIA_NEXT),
                    new_row(0, 1, 128, "Profile"),
                    shift(0, 2, 137, "iCue"),
                    shift(0, 3, 114, "Lock"),
                    shift(0, 10, 190, "Logo L"),
                    shift(0, 11, 191, "Logo M"),
                    shift(0, 12, 192, "Logo R"),
                    shift(0, 18, 102, MEDIA_MUTE),
                ];
                edits.extend(macro_keys());

                // Underglow: the top edge (a new row), then the left and
                // right edges, 44 LEDs in all
                edits.push(new_row(0, 0, 138, "Underglow 1"));
                edits.extend((1..22u8).map(|col| {
                    shift(
                        0,
                        col,
                        138 + u32::from(col),
                        &format!("Underglow {}", u32::from(col) + 1),
                    )
                }));
                edits.extend((0..11u8).map(|row| {
                    shift(
                        row,
                        0,
                        160 + u32::from(row),
                        &format!("Underglow {}", 23 + u32::from(row)),
                    )
                }));
                edits.extend((0..11u8).map(|row| {
                    shift(
                        row,
                        23,
                        171 + u32::from(row),
                        &format!("Underglow {}", 34 + u32::from(row)),
                    )
                }));

                // The volume wheel, a new row of 8 LEDs
                edits.push(new_row(0, 0, 182, "Wheel 1"));
                edits.extend((1..8u8).map(|col| {
                    shift(
                        0,
                        col,
                        182 + u32::from(col),
                        &format!("Wheel {}", u32::from(col) + 1),
                    )
                }));
                edits
            }
        }
    }
}

/// The macro keys G1-G6 down the left side (K95, K100).
fn macro_keys() -> Vec<Edit> {
    (1..=6u8)
        .map(|row| shift(row, 0, 130 + u32::from(row), &format!("G{row}")))
        .collect()
}

/// A key map under construction (OpenRGB `KeyboardLayoutManager`).
struct KeyMap {
    keys: Vec<Key>,
    rows: u8,
    cols: u8,
}

impl KeyMap {
    fn update_dimensions(&mut self) {
        let max_row = self.keys.iter().map(|key| key.row).max().unwrap_or(0);
        let max_col = self.keys.iter().map(|key| key.col).max().unwrap_or(0);

        self.rows = max_row + 1;
        self.cols = max_col + 1;
    }

    fn insert_key(&mut self, new: Key) {
        let mut index = self
            .keys
            .iter()
            .position(|key| new.row < key.row || (new.row == key.row && new.col <= key.col))
            .unwrap_or(self.keys.len());
        let mut update_row = true;

        if index == self.keys.len() {
            self.keys.push(new.clone());
            update_row = false;
        } else if !new.name.is_empty() {
            self.keys.insert(index, new.clone());
            index += 1;
        }

        // Every following key of the same row moves one column right
        if update_row {
            while index < self.keys.len() {
                let key = &mut self.keys[index];

                if key.row == new.row && key.col >= new.col {
                    key.col += 1;
                }

                if key.row > new.row {
                    break;
                }

                index += 1;
            }
        }
    }

    fn swap_key(&mut self, new: Key) {
        if self.keys.is_empty() {
            self.keys.push(new);
            return;
        }

        for index in 0..self.keys.len() {
            let key = &self.keys[index];

            if key.row == new.row && key.col == new.col {
                if new.name.is_empty() {
                    self.keys.remove(index);
                } else {
                    self.keys[index].name = new.name;
                    self.keys[index].value = new.value;
                }
                return;
            }

            // Past the position without a key there: insert (OpenRGB puts
            // the key before the one preceding the first greater key)
            if key.row > new.row || (key.row == new.row && key.col > new.col) {
                if !new.name.is_empty() {
                    self.keys.insert(index.saturating_sub(1), new);
                }
                return;
            }
        }
    }

    fn insert_row(&mut self, row: u8) -> bool {
        if row >= self.rows {
            return false;
        }

        if let Some(start) = self.keys.iter().position(|key| row <= key.row) {
            for key in &mut self.keys[start..] {
                key.row += 1;
            }
        }

        true
    }

    fn apply(&mut self, edits: &[Edit]) {
        for edit in edits {
            let key = Key {
                row: edit.row,
                col: edit.col,
                name: edit.name.clone(),
                value: edit.value,
            };

            match edit.op {
                Op::InsertShiftRight => self.insert_key(key),
                Op::Swap => self.swap_key(key),
                Op::InsertRow => {
                    if self.insert_row(edit.row) {
                        self.swap_key(key);
                    }
                }
            }
        }

        self.update_dimensions();
    }
}

/// The finished key map of a keyboard.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct KeyLayout {
    /// The keys in OpenRGB's LED order.
    pub keys: Vec<Key>,
    pub rows: u8,
    pub cols: u8,
}

impl KeyLayout {
    /// Builds the map of `layout` for a keyboard reporting `regional`.
    pub fn build(layout: LayoutId, regional: KeyboardLayout) -> KeyLayout {
        let mut map = KeyMap {
            keys: Vec::new(),
            rows: 0,
            cols: 0,
        };
        let include_numpad = layout.size() == Size::Full;

        // Blocks, then the key values in reading order
        for block in [&MAIN_BLOCK[..], &FN_ROW, &EXTRAS] {
            for &(row, col, name) in block {
                map.insert_key(base_key(row, col, name));
            }
        }

        if include_numpad {
            for &(row, col, name) in &NUMPAD {
                map.insert_key(base_key(row, col, name));
            }
        }

        map.update_dimensions();

        for (key, &value) in map.keys.iter_mut().zip(layout.values()) {
            key.value = value;
        }

        // Regional layout: ANSI drops the ISO-only keys, ISO the ANSI
        // backslash, JIS only renames keys (nothing to do here)
        match regional {
            KeyboardLayout::Ansi => map.apply(&[swap(3, 12, 0, ""), swap(4, 1, 0, "")]),
            KeyboardLayout::Iso => map.apply(&[swap(2, 13, 0, "")]),
            KeyboardLayout::Jis => {}
        }

        map.apply(&layout.edits());

        KeyLayout {
            keys: map.keys,
            rows: map.rows,
            cols: map.cols,
        }
    }

    /// Length of the colour data of the device: the highest key value + 1.
    pub fn data_len(&self) -> usize {
        self.keys
            .iter()
            .map(|key| key.value as usize + 1)
            .max()
            .unwrap_or(0)
    }
}

fn base_key(row: u8, col: u8, name: &str) -> Key {
    Key {
        row,
        col,
        name: name.to_string(),
        value: 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    const ALL: [LayoutId; 9] = [
        LayoutId::K57,
        LayoutId::K60,
        LayoutId::K60Tkl,
        LayoutId::K70,
        LayoutId::K70Pro,
        LayoutId::K70TklCs,
        LayoutId::K70CoreTkl,
        LayoutId::K95,
        LayoutId::K100,
    ];

    fn count(layout: LayoutId, regional: KeyboardLayout) -> usize {
        KeyLayout::build(layout, regional).keys.len()
    }

    #[test]
    fn value_tables_match_the_base_maps() {
        assert_eq!(FULL_VALUES.len(), 63 + 13 + 13 + 17);
        assert_eq!(TKL_VALUES.len(), 63 + 13 + 13);
    }

    #[test]
    fn standard_boards_have_the_standard_key_counts() {
        assert_eq!(count(LayoutId::K70, KeyboardLayout::Ansi), 104);
        assert_eq!(count(LayoutId::K70, KeyboardLayout::Iso), 105);
        // JIS keeps every key of the base map
        assert_eq!(count(LayoutId::K70, KeyboardLayout::Jis), 106);
        assert_eq!(count(LayoutId::K60Tkl, KeyboardLayout::Ansi), 87);
        assert_eq!(count(LayoutId::K60, KeyboardLayout::Ansi), 104);
    }

    #[test]
    fn overlays_add_their_keys() {
        // 104 + stop/prev/play/next + 7 upper-row keys + 6 G + 44 + 8
        assert_eq!(count(LayoutId::K100, KeyboardLayout::Ansi), 173);
        // 104 + 4 media + Profile/Light/Lock/Mute + 6 G + 19 top bar,
        // the right Fn key is replaced by the right Windows key
        assert_eq!(count(LayoutId::K95, KeyboardLayout::Ansi), 137);
        assert_eq!(count(LayoutId::K57, KeyboardLayout::Ansi), 112);
        assert_eq!(count(LayoutId::K70Pro, KeyboardLayout::Ansi), 115);
        assert_eq!(count(LayoutId::K70TklCs, KeyboardLayout::Ansi), 97);
        // Scroll Lock is removed, Print Screen and Pause are renamed
        assert_eq!(count(LayoutId::K70CoreTkl, KeyboardLayout::Ansi), 86);
    }

    #[test]
    fn data_lengths_cover_the_highest_value() {
        assert_eq!(
            KeyLayout::build(LayoutId::K100, KeyboardLayout::Ansi).data_len(),
            193
        );
        assert_eq!(
            KeyLayout::build(LayoutId::K70, KeyboardLayout::Ansi).data_len(),
            123
        );
        assert_eq!(
            KeyLayout::build(LayoutId::K95, KeyboardLayout::Ansi).data_len(),
            156
        );
    }

    #[test]
    fn values_are_unique_and_names_are_set() {
        for layout in ALL {
            for regional in [
                KeyboardLayout::Ansi,
                KeyboardLayout::Iso,
                KeyboardLayout::Jis,
            ] {
                let built = KeyLayout::build(layout, regional);
                let mut values = HashSet::new();

                for key in &built.keys {
                    assert!(!key.name.is_empty(), "{layout:?}: unnamed key");
                    assert!(
                        values.insert(key.value),
                        "{layout:?} {regional:?}: duplicate value {} ({})",
                        key.value,
                        key.name
                    );
                }
            }
        }
    }

    #[test]
    fn keys_are_unique_per_position_and_fit_the_matrix() {
        // The device matrix of OpenRGB's table. The K70 PRO overlay inserts
        // two spacebar keys that push the last numpad key one column past
        // it; OpenRGB leaves such a key out of its matrix map, the LED
        // stays.
        for (layout, rows, cols, overflow) in [
            (LayoutId::K57, 7, 22, 0),
            (LayoutId::K60, 6, 21, 0),
            (LayoutId::K60Tkl, 6, 17, 0),
            (LayoutId::K70, 6, 21, 0),
            (LayoutId::K70Pro, 7, 21, 1),
            (LayoutId::K70TklCs, 7, 17, 0),
            (LayoutId::K70CoreTkl, 6, 17, 0),
            (LayoutId::K95, 8, 22, 0),
            (LayoutId::K100, 12, 24, 0),
        ] {
            let built = KeyLayout::build(layout, KeyboardLayout::Ansi);
            let mut positions = HashSet::new();

            for key in &built.keys {
                assert!(
                    positions.insert((key.row, key.col)),
                    "{layout:?}: two keys at {},{} ({})",
                    key.row,
                    key.col,
                    key.name
                );
            }

            assert_eq!(
                (built.rows, built.cols),
                (rows, cols + overflow),
                "{layout:?}: map size"
            );
        }
    }

    #[test]
    fn key_order_is_row_major() {
        let built = KeyLayout::build(LayoutId::K70, KeyboardLayout::Ansi);
        let positions: Vec<(u8, u8)> = built.keys.iter().map(|k| (k.row, k.col)).collect();
        let mut sorted = positions.clone();
        sorted.sort();

        assert_eq!(positions, sorted);
        assert_eq!(built.keys[0].name, "Key: Escape");
        assert_eq!(built.keys[0].value, 41);
        assert_eq!(built.keys[1].name, "Key: F1");
        assert_eq!(built.keys[1].value, 58);
    }

    #[test]
    fn k70_pro_overlay_moves_the_function_row_down() {
        let built = KeyLayout::build(LayoutId::K70Pro, KeyboardLayout::Ansi);
        let first_row: Vec<&str> = built
            .keys
            .iter()
            .filter(|key| key.row == 0)
            .map(|key| key.name.as_str())
            .collect();

        assert_eq!(first_row[0], "Profile");
        assert_eq!(first_row[1], "Light");
        assert_eq!(first_row[2], "Lock");
        assert!(first_row.contains(&"Logo"));
        assert!(first_row.contains(&MEDIA_MUTE));

        let escape = built.keys.iter().find(|k| k.name == "Key: Escape").unwrap();
        assert_eq!((escape.row, escape.col), (1, 0));
        assert_eq!(escape.value, 41);
    }

    #[test]
    fn k70_core_tkl_swaps_keys_in_place() {
        let built = KeyLayout::build(LayoutId::K70CoreTkl, KeyboardLayout::Ansi);
        let find = |name: &str| built.keys.iter().find(|key| key.name == name);

        assert_eq!(find(MEDIA_MUTE).unwrap().value, 70);
        assert_eq!(find(MEDIA_VOLUME_UP).unwrap().value, 72);
        assert!(find("Key: Scroll Lock").is_none());
        assert!(find("Key: Print Screen").is_none());
    }

    #[test]
    fn regional_layouts_change_the_key_set() {
        let ansi = KeyLayout::build(LayoutId::K70, KeyboardLayout::Ansi);
        let iso = KeyLayout::build(LayoutId::K70, KeyboardLayout::Iso);

        assert!(ansi.keys.iter().any(|key| key.name == "Key: \\ (ANSI)"));
        assert!(!ansi.keys.iter().any(|key| key.name == "Key: \\ (ISO)"));
        assert!(iso.keys.iter().any(|key| key.name == "Key: \\ (ISO)"));
        assert!(iso.keys.iter().any(|key| key.name == "Key: #"));
        assert!(!iso.keys.iter().any(|key| key.name == "Key: \\ (ANSI)"));
        assert_eq!(KeyboardLayout::from_device(1), KeyboardLayout::Ansi);
        assert_eq!(KeyboardLayout::from_device(2), KeyboardLayout::Iso);
        assert_eq!(KeyboardLayout::from_device(3), KeyboardLayout::Ansi);
        assert_eq!(KeyboardLayout::from_device(4), KeyboardLayout::Jis);
        assert_eq!(
            KeyboardLayout::from_device(0xFFFF_FFFF),
            KeyboardLayout::Ansi
        );
    }
}
