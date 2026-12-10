// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Key tables of the per-key SteelSeries Apex keyboards, from OpenRGB 1.1
//! `SteelSeriesApexController.cpp` (`keys`), `SteelSeriesApexMController.cpp`
//! (`keys_m`) and `SteelSeriesApexRegions.h` (`led_names`).

/// Number of LEDs OpenRGB gives every Apex and Apex M750 keyboard.
pub const APEX_LED_COUNT: usize = 112;

/// HID usage code written in front of each LED's colour in the Apex direct
/// report, in LED order (OpenRGB `keys`).
pub const APEX_KEY_CODES: [u8; APEX_LED_COUNT] = [
    0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, //
    0x0E, 0x0F, 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, //
    0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F, 0x20, 0x21, //
    0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x2B, //
    0x2C, 0x2D, 0x2E, 0x2F, 0x30, 0x32, 0x33, 0x34, 0x35, 0x36, //
    0x37, 0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E, 0x3F, 0x40, //
    0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4A, //
    0x4B, 0x4C, 0x4D, 0x4E, 0x4F, 0x50, 0x51, 0x52, 0x64, 0xE0, //
    0xE1, 0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xF0, 0x31, 0x87, //
    0x88, 0x89, 0x8A, 0x8B, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, //
    0x59, 0x5A, 0x5B, 0x5C, 0x5D, 0x5E, 0x5F, 0x60, 0x61, 0x62, //
    0x63, 0xFB,
];

/// Marks an Apex M750 report slot without a key.
pub const APEX_M_NO_KEY: u8 = 0xFF;

/// Apex M750 report slots in order: the LED index whose colour goes into
/// the slot, or [`APEX_M_NO_KEY`] (OpenRGB `keys_m`, 6 rows of 22).
pub const APEX_M_SLOTS: [u8; 132] = {
    const NA: u8 = APEX_M_NO_KEY;
    [
        // LCTRL LWIN LALT - SPACE - - - - RALT RWIN FN RCTRL - - LEFT DOWN RIGHT - #0 - #.
        79, 82, 81, NA, 40, NA, NA, NA, NA, 85, 86, 87, 83, NA, NA, 75, 76, 74, NA, 104, NA, 105,
        // LSHIFT Z X C V B N M , . / - RSHIFT - - - UP - #1 #2 #3 #ENTER
        80, 25, 23, 2, 21, 1, 13, 12, 49, 50, 51, NA, 84, NA, NA, NA, 77, NA, 95, 96, 97, 94,
        // CAPS A S D F G H J K L ; ' - ENTER - - - - #4 #5 #6 -
        52, 0, 18, 3, 5, 6, 7, 9, 10, 11, 46, 47, NA, 36, NA, NA, NA, NA, 98, 99, 100, NA,
        // TAB Q W E R T Y U I O P [ ] - \ DEL END PGDN #7 #8 #9 #+
        39, 16, 22, 4, 17, 19, 24, 20, 8, 14, 15, 43, 44, NA, 88, 71, 72, 73, 101, 102, 103, 93,
        // ` 1 2 3 4 5 6 7 8 9 0 - = - BKSP INS HOME PGUP NUMLK #/ #* #-
        48, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 41, 42, NA, 38, 68, 69, 70, 89, 90, 91, 92,
        // ESC F1 F2 F3 F4 - F5 F6 F7 F8 - F9 F10 F11 F12 PRTSC SCRLK PAUSE - - - -
        37, 53, 54, 55, 56, NA, 57, 58, 59, 60, NA, 61, 62, 63, 64, 65, 66, 67, NA, NA, NA, NA,
    ]
};

/// LED names of the Apex keyboards (OpenRGB `led_names`, ANSI names; the
/// regional renames need the keyboard's SKU, see the module header).
pub const APEX_LED_NAMES: [&str; APEX_LED_COUNT] = [
    "Key: A",
    "Key: B",
    "Key: C",
    "Key: D",
    "Key: E",
    "Key: F",
    "Key: G",
    "Key: H",
    "Key: I",
    "Key: J",
    "Key: K",
    "Key: L",
    "Key: M",
    "Key: N",
    "Key: O",
    "Key: P",
    "Key: Q",
    "Key: R",
    "Key: S",
    "Key: T",
    "Key: U",
    "Key: V",
    "Key: W",
    "Key: X",
    "Key: Y",
    "Key: Z",
    "Key: 1",
    "Key: 2",
    "Key: 3",
    "Key: 4",
    "Key: 5",
    "Key: 6",
    "Key: 7",
    "Key: 8",
    "Key: 9",
    "Key: 0",
    "Key: Enter",
    "Key: Escape",
    "Key: Backspace",
    "Key: Tab",
    "Key: Space",
    "Key: -",
    "Key: =",
    "Key: [",
    "Key: ]",
    "Key: #",
    "Key: ;",
    "Key: '",
    "Key: `",
    "Key: ,",
    "Key: .",
    "Key: /",
    "Key: Caps Lock",
    "Key: F1",
    "Key: F2",
    "Key: F3",
    "Key: F4",
    "Key: F5",
    "Key: F6",
    "Key: F7",
    "Key: F8",
    "Key: F9",
    "Key: F10",
    "Key: F11",
    "Key: F12",
    "Key: Print Screen",
    "Key: Scroll Lock",
    "Key: Pause/Break",
    "Key: Insert",
    "Key: Home",
    "Key: Page Up",
    "Key: Delete",
    "Key: End",
    "Key: Page Down",
    "Key: Right Arrow",
    "Key: Left Arrow",
    "Key: Down Arrow",
    "Key: Up Arrow",
    "Key: \\ (ISO)",
    "Key: Left Control",
    "Key: Left Shift",
    "Key: Left Alt",
    "Key: Left Windows",
    "Key: Right Control",
    "Key: Right Shift",
    "Key: Right Alt",
    "Key: Right Windows",
    "Key: Right Fn",
    "Key: \\ (ANSI)",
    "Key: _",
    "Key: かな",
    "Key: ¥",
    "Key: 変換",
    "Key: 無変換",
    "Key: Num Lock",
    "Key: Number Pad /",
    "Key: Number Pad *",
    "Key: Number Pad -",
    "Key: Number Pad +",
    "Key: Number Pad Enter",
    "Key: Number Pad 1",
    "Key: Number Pad 2",
    "Key: Number Pad 3",
    "Key: Number Pad 4",
    "Key: Number Pad 5",
    "Key: Number Pad 6",
    "Key: Number Pad 7",
    "Key: Number Pad 8",
    "Key: Number Pad 9",
    "Key: Number Pad 0",
    "Key: Number Pad .",
    "Key: Media Play/Pause",
];
