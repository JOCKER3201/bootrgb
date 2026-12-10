// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The Aura Core laptop device table: ported from OpenRGB 1.1
//! `AsusAuraCoreLaptopDevices.cpp` (Chris M, Dr_No). A model is found by
//! its DMI board name; each model lists its zones (keyboard, lid, lightbar,
//! keystone) and, for each zone, the key values and edits that
//! [`super::keymap`] turns into the LED list.

use super::keymap::names as n;
use super::keymap::{delete, gap, ins, ins_row, remove, swap, Edit, Keymap, Layout, Size};

/// Key values (colour buffer indices) of the 75 % keyboards (G533Z, G614J).
const VALUES_15_16: &[u32] = &[
    21, 23, 24, 25, 26, 28, 29, 30, 31, 33, 34, 35, 36, //
    42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, //
    63, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, 74, 75, 76, //
    84, 85, 86, 87, 88, 89, 90, 91, 92, 93, 94, 95, 96, 98, //
    105, 106, 107, 108, 109, 110, 111, 112, 113, 114, 115, 116, 119, //
    126, 128, 129, 131, 135, 136, 136, 137,
];

/// Key values of the full-size G713R / G733Z keyboards.
const VALUES_17: &[u32] = &[
    21, 23, 24, 25, 26, 28, 29, 30, 31, 33, 34, 35, 36, 0, 0, 39, //
    42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 56, 0, 0, 0, 59, 60, 61, 62, //
    63, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, 74, 75, 76, 0, 0, 0, 80, 81, 82, 83, //
    84, 85, 86, 87, 88, 89, 90, 91, 92, 93, 94, 95, 96, 98, 101, 102, 103, //
    105, 106, 107, 108, 109, 110, 111, 112, 113, 114, 115, 116, 119, 139, 122, 123, 124,
    125, //
    126, 128, 129, 131, 135, 136, 136, 137, 159, 160, 161, 144, 145,
];

/// Key values of the G814J keyboards (the arrow keys differ from `17`).
const VALUES_18: &[u32] = &[
    21, 23, 24, 25, 26, 28, 29, 30, 31, 33, 34, 35, 36, 0, 0, 39, //
    42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 56, 0, 0, 0, 59, 60, 61, 62, //
    63, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, 74, 75, 76, 0, 0, 0, 80, 81, 82, 83, //
    84, 85, 86, 87, 88, 89, 90, 91, 92, 93, 94, 95, 96, 98, 101, 102, 103, //
    105, 106, 107, 108, 109, 110, 111, 112, 113, 114, 115, 116, 119, 121, 122, 123, 124,
    125, //
    126, 128, 129, 131, 135, 136, 136, 137, 141, 142, 143, 144, 145,
];

/// How the LEDs of one zone are laid out.
pub(super) struct ZoneLayout {
    pub size: Size,
    pub values: &'static [u32],
    pub edits: &'static [Edit],
}

pub(super) struct ZoneDef {
    pub name: &'static str,
    pub layout: &'static ZoneLayout,
}

pub(super) struct Model {
    /// DMI board name.
    pub dmi_name: &'static str,
    /// Marketing name, for the device name.
    pub product: &'static str,
    pub zones: &'static [ZoneDef],
}

// ---------------------------------------------------------------------------
// Keyboards
// ---------------------------------------------------------------------------

static G533ZM_KEYBOARD: ZoneLayout = ZoneLayout {
    size: Size::SeventyFive,
    values: VALUES_15_16,
    edits: &[
        ins(0, 15, 37, n::DELETE),
        ins(1, 15, 58, n::MEDIA_PLAY_PAUSE),
        ins(2, 15, 79, n::MEDIA_STOP),
        ins(3, 15, 100, n::MEDIA_PREVIOUS),
        ins(4, 13, 139, n::UP_ARROW),
        ins(4, 15, 121, n::MEDIA_NEXT),
        ins(5, 12, 159, n::LEFT_ARROW),
        ins(5, 13, 160, n::DOWN_ARROW),
        ins(5, 14, 161, n::RIGHT_ARROW),
    ],
};

static G533ZW_KEYBOARD: ZoneLayout = ZoneLayout {
    size: Size::SeventyFive,
    values: VALUES_15_16,
    edits: &[
        ins(0, 15, 37, n::DELETE),
        ins(1, 15, 58, n::MEDIA_PLAY_PAUSE),
        ins(2, 15, 79, n::MEDIA_STOP),
        ins(3, 15, 100, n::MEDIA_PREVIOUS),
        ins(4, 15, 121, n::MEDIA_NEXT),
        ins(5, 1, 127, n::LEFT_FUNCTION),
        remove(5, 4),
        remove(5, 11),
        remove(5, 11),
        ins(5, 13, 139, n::UP_ARROW),
        ins(5, 15, 142, n::PRINT_SCREEN),
        ins(5, 16, 175, "Keystone"),
        ins(6, 12, 159, n::LEFT_ARROW),
        ins(6, 13, 160, n::DOWN_ARROW),
        ins(6, 14, 161, n::RIGHT_ARROW),
        ins_row(0, 2, 2, n::MEDIA_VOLUME_DOWN),
        ins(0, 3, 3, n::MEDIA_VOLUME_UP),
        ins(0, 4, 4, "Mic On / Off"),
        ins(0, 5, 5, "Hyperfan"),
        ins(0, 6, 6, "Armoury Crate"),
    ],
};

static G533ZW_LID: ZoneLayout = ZoneLayout {
    size: Size::Empty,
    values: &[],
    edits: &[
        ins(0, 0, 167, "Logo"),
        ins(0, 1, 176, "Vertical Cut Left"),
        ins(0, 2, 177, "Vertical Cut Right"),
    ],
};

/// The six-LED lightbar of the G533ZW, G713RW and G733QR.
static LIGHTBAR_6: ZoneLayout = ZoneLayout {
    size: Size::Empty,
    values: &[],
    edits: &[
        ins(0, 0, 174, "Lightbar L1"),
        ins(0, 1, 173, "Lightbar L2"),
        ins(0, 2, 172, "Lightbar L3"),
        ins(0, 3, 171, "Lightbar R3"),
        ins(0, 4, 170, "Lightbar R2"),
        ins(0, 5, 169, "Lightbar R1"),
    ],
};

static G614JZ_KEYBOARD: ZoneLayout = ZoneLayout {
    size: Size::SeventyFive,
    values: VALUES_15_16,
    edits: &[
        ins_row(0, 2, 2, n::MEDIA_VOLUME_DOWN),
        ins(0, 3, 3, n::MEDIA_VOLUME_UP),
        ins(0, 4, 4, n::MEDIA_MUTE),
        ins(0, 5, 5, "Key: Fan"),
        ins(0, 6, 6, "Key: ROG"),
        ins(6, 1, 127, n::LEFT_FUNCTION),
        remove(6, 8),
        remove(6, 8),
        remove(6, 10),
        remove(6, 10),
        ins(1, 15, 37, n::DELETE),
        ins(2, 15, 58, n::MEDIA_PLAY_PAUSE),
        ins(3, 15, 79, n::MEDIA_STOP),
        swap(3, 13, 76, n::ANSI_BACK_SLASH),
        ins(4, 15, 100, n::MEDIA_PREVIOUS),
        ins(5, 15, 121, n::MEDIA_NEXT),
        remove(5, 12),
        ins(6, 10, 136, n::PRINT_SCREEN),
        remove(6, 15),
        remove(1, 14),
        remove(2, 14),
        remove(3, 14),
        remove(4, 14),
        delete(6, 13),
        swap(5, 13, 120, n::UP_ARROW),
        ins(6, 12, 140, n::LEFT_ARROW),
        ins(6, 13, 141, n::DOWN_ARROW),
        ins(6, 14, 142, n::RIGHT_ARROW),
    ],
};

static G614JZ_LIGHTBAR: ZoneLayout = ZoneLayout {
    size: Size::Empty,
    values: &[],
    edits: &[
        ins(0, 0, 173, "Lightbar L1"),
        ins(1, 0, 172, "Lightbar L2"),
        ins(0, 14, 169, "Lightbar R1"),
        ins(1, 14, 170, "Lightbar R2"),
    ],
};

static G713RW_KEYBOARD: ZoneLayout = ZoneLayout {
    size: Size::Full,
    values: VALUES_17,
    edits: &[
        ins_row(0, 2, 2, n::MEDIA_VOLUME_DOWN),
        ins(0, 3, 3, n::MEDIA_VOLUME_UP),
        ins(0, 4, 4, n::MEDIA_MUTE),
        ins(0, 5, 5, "Key: Fan"),
        ins(0, 6, 6, "Key: ROG"),
        ins(6, 1, 127, n::LEFT_FUNCTION),
        remove(6, 8),
        remove(6, 8),
        remove(6, 10),
        remove(6, 10),
        delete(1, 14),
        remove(1, 15),
        ins(1, 15, 38, n::DELETE),
        ins(1, 17, 40, n::PRINT_SCREEN),
        ins(1, 18, 41, n::HOME),
        remove(2, 14),
        remove(2, 14),
        swap(3, 13, 76, n::ANSI_BACK_SLASH),
        remove(3, 14),
        remove(3, 14),
        remove(4, 14),
        remove(4, 14),
        remove(5, 12),
        remove(5, 13),
        gap(6, 11),
        remove(6, 15),
        gap(6, 16),
        remove(1, 14),
        remove(2, 14),
        remove(3, 14),
        remove(4, 14),
        remove(5, 14),
        remove(6, 14),
        delete(5, 13),
        delete(6, 13),
        swap(6, 12, 139, n::UP_ARROW),
        ins(7, 11, 159, n::LEFT_ARROW),
        ins(7, 12, 160, n::DOWN_ARROW),
        ins(7, 13, 161, n::RIGHT_ARROW),
    ],
};

/// The G733QR keyboard is built from edits only.
static G733QR_KEYBOARD: ZoneLayout = ZoneLayout {
    size: Size::Empty,
    values: &[],
    edits: &[
        ins(0, 2, 2, n::MEDIA_VOLUME_DOWN),
        ins(0, 3, 3, n::MEDIA_VOLUME_UP),
        ins(0, 4, 4, n::MEDIA_MUTE),
        ins(0, 5, 5, "Key: Fan"),
        ins(0, 6, 6, "Key: ROG"),
        ins(1, 0, 21, n::ESCAPE),
        ins(1, 2, 23, n::F1),
        ins(1, 3, 24, n::F2),
        ins(1, 4, 25, n::F3),
        ins(1, 5, 26, n::F4),
        ins(1, 7, 28, n::F5),
        ins(1, 8, 29, n::F6),
        ins(1, 9, 30, n::F7),
        ins(1, 10, 31, n::F8),
        ins(1, 11, 33, n::F9),
        ins(1, 12, 34, n::F10),
        ins(1, 13, 35, n::F11),
        ins(1, 14, 36, n::F12),
        ins(1, 15, 38, n::DELETE),
        ins(1, 16, 39, n::NUMPAD_7),
        ins(1, 17, 40, n::NUMPAD_8),
        ins(1, 18, 41, n::NUMPAD_9),
        ins(2, 0, 42, n::BACK_TICK),
        ins(2, 1, 43, n::N1),
        ins(2, 2, 44, n::N2),
        ins(2, 3, 45, n::N3),
        ins(2, 4, 46, n::N4),
        ins(2, 5, 47, n::N5),
        ins(2, 6, 48, n::N6),
        ins(2, 7, 49, n::N7),
        ins(2, 8, 50, n::N8),
        ins(2, 9, 51, n::N9),
        ins(2, 10, 52, n::N0),
        ins(2, 11, 53, n::MINUS),
        ins(2, 12, 54, n::EQUALS),
        ins(2, 13, 56, n::BACKSPACE),
        ins(2, 15, 59, n::NUMPAD_DIVIDE),
        ins(2, 16, 60, n::NUMPAD_4),
        ins(2, 17, 61, n::NUMPAD_5),
        ins(2, 18, 62, n::NUMPAD_6),
        ins(3, 0, 63, n::TAB),
        ins(3, 1, 64, n::Q),
        ins(3, 2, 65, n::W),
        ins(3, 3, 66, n::E),
        ins(3, 4, 67, n::R),
        ins(3, 5, 68, n::T),
        ins(3, 6, 69, n::Y),
        ins(3, 7, 70, n::U),
        ins(3, 8, 71, n::I),
        ins(3, 9, 72, n::O),
        ins(3, 10, 73, n::P),
        ins(3, 11, 74, n::LEFT_BRACKET),
        ins(3, 12, 75, n::RIGHT_BRACKET),
        ins(3, 13, 78, n::POUND),
        ins(3, 15, 80, n::NUMPAD_TIMES),
        ins(3, 16, 81, n::NUMPAD_1),
        ins(3, 17, 82, n::NUMPAD_2),
        ins(3, 18, 83, n::NUMPAD_3),
        ins(4, 0, 84, n::CAPS_LOCK),
        ins(4, 1, 85, n::A),
        ins(4, 2, 86, n::S),
        ins(4, 3, 87, n::D),
        ins(4, 4, 88, n::F),
        ins(4, 5, 89, n::G),
        ins(4, 6, 90, n::H),
        ins(4, 7, 91, n::J),
        ins(4, 8, 92, n::K),
        ins(4, 9, 93, n::L),
        ins(4, 10, 94, n::SEMICOLON),
        ins(4, 11, 95, n::QUOTE),
        ins(4, 12, 98, n::ANSI_ENTER),
        ins(4, 15, 101, n::NUMPAD_MINUS),
        ins(4, 16, 102, n::NUMPAD_PLUS),
        ins(4, 17, 103, n::NUMPAD_0),
        ins(4, 18, 104, n::NUMPAD_PERIOD),
        ins(5, 0, 105, n::LEFT_SHIFT),
        ins(5, 1, 106, n::ANSI_BACK_SLASH),
        ins(5, 2, 107, n::Z),
        ins(5, 3, 108, n::X),
        ins(5, 4, 109, n::C),
        ins(5, 5, 110, n::V),
        ins(5, 6, 111, n::B),
        ins(5, 7, 112, n::N),
        ins(5, 8, 113, n::M),
        ins(5, 9, 114, n::COMMA),
        ins(5, 10, 115, n::PERIOD),
        ins(5, 11, 116, n::FORWARD_SLASH),
        ins(5, 12, 118, n::RIGHT_SHIFT),
        ins(5, 16, 123, n::UP_ARROW),
        ins(6, 0, 126, n::LEFT_CONTROL),
        ins(6, 1, 127, n::LEFT_FUNCTION),
        ins(6, 2, 128, n::LEFT_WINDOWS),
        ins(6, 3, 129, n::LEFT_ALT),
        ins(6, 4, 132, n::SPACE),
        ins(6, 9, 135, n::RIGHT_ALT),
        ins(6, 10, 137, n::PRINT_SCREEN),
        ins(6, 11, 139, n::RIGHT_FUNCTION),
        ins(6, 12, 141, n::RIGHT_CONTROL),
        ins(6, 15, 143, n::LEFT_ARROW),
        ins(6, 16, 144, n::DOWN_ARROW),
        ins(6, 17, 145, n::RIGHT_ARROW),
    ],
};

static G733QR_LID: ZoneLayout = ZoneLayout {
    size: Size::Empty,
    values: &[],
    edits: &[
        ins(0, 0, 167, "ROG Logo"),
        ins(0, 1, 176, "Vertical Cut Left"),
        ins(0, 2, 177, "Vertical Cut Right"),
    ],
};

static G733QR_KEYSTONE: ZoneLayout = ZoneLayout {
    size: Size::Empty,
    values: &[],
    edits: &[ins(0, 0, 175, "Keystone")],
};

static G814JV_KEYBOARD: ZoneLayout = ZoneLayout {
    size: Size::Full,
    values: VALUES_18,
    edits: &[
        ins_row(0, 2, 2, n::MEDIA_VOLUME_DOWN),
        ins(0, 3, 3, n::MEDIA_VOLUME_UP),
        ins(0, 4, 4, n::MEDIA_MUTE),
        ins(0, 5, 5, "Key: Fan"),
        ins(0, 6, 6, "Key: ROG"),
        remove(6, 8),
        remove(6, 8),
        ins(6, 1, 127, n::LEFT_FUNCTION),
        swap(6, 10, 136, n::PRINT_SCREEN),
        remove(6, 11),
        remove(1, 14),
        swap(1, 14, 38, n::DELETE),
        ins(1, 16, 40, n::PRINT_SCREEN),
        ins(1, 17, 41, n::HOME),
        remove(2, 14),
        remove(2, 14),
        remove(2, 14),
        swap(3, 13, 76, n::ANSI_BACK_SLASH),
        remove(3, 14),
        remove(3, 14),
        remove(3, 14),
        remove(4, 14),
        remove(4, 14),
        remove(4, 14),
        remove(5, 12),
        remove(5, 13),
        remove(5, 14),
        remove(6, 15),
    ],
};

static G814JV_LIGHTBAR: ZoneLayout = ZoneLayout {
    size: Size::Empty,
    values: &[],
    edits: &[
        ins(0, 0, 173, "Lightbar L1"),
        ins(0, 1, 172, "Lightbar L2"),
        ins(0, 2, 170, "Lightbar R2"),
        ins(0, 3, 169, "Lightbar R1"),
    ],
};

// ---------------------------------------------------------------------------
// Zones and models
// ---------------------------------------------------------------------------

const KEYBOARD: &str = "Keyboard";

static MODELS: &[Model] = &[
    Model {
        dmi_name: "G533ZM",
        product: "ROG Strix SCAR 15",
        zones: &[ZoneDef {
            name: KEYBOARD,
            layout: &G533ZM_KEYBOARD,
        }],
    },
    Model {
        dmi_name: "G533ZW",
        product: "ROG Strix SCAR 15",
        zones: &[
            ZoneDef {
                name: KEYBOARD,
                layout: &G533ZW_KEYBOARD,
            },
            ZoneDef {
                name: "Lid",
                layout: &G533ZW_LID,
            },
            ZoneDef {
                name: "Lightbar",
                layout: &LIGHTBAR_6,
            },
        ],
    },
    Model {
        dmi_name: "G614JZ",
        product: "ROG Strix SCAR 16",
        zones: &[
            ZoneDef {
                name: KEYBOARD,
                layout: &G614JZ_KEYBOARD,
            },
            ZoneDef {
                name: "Lightbar",
                layout: &G614JZ_LIGHTBAR,
            },
        ],
    },
    Model {
        dmi_name: "G713RW",
        product: "ROG Strix SCAR 17",
        zones: &[
            ZoneDef {
                name: KEYBOARD,
                layout: &G713RW_KEYBOARD,
            },
            ZoneDef {
                name: "Lightbar",
                layout: &LIGHTBAR_6,
            },
        ],
    },
    Model {
        dmi_name: "G733QR",
        product: "ROG Strix G17",
        zones: &[
            ZoneDef {
                name: KEYBOARD,
                layout: &G733QR_KEYBOARD,
            },
            ZoneDef {
                name: "Lid",
                layout: &G733QR_LID,
            },
            ZoneDef {
                name: "Lightbar",
                layout: &LIGHTBAR_6,
            },
            ZoneDef {
                name: "Keystone",
                layout: &G733QR_KEYSTONE,
            },
        ],
    },
    Model {
        dmi_name: "G814JV",
        product: "ROG Strix G18",
        zones: &[
            ZoneDef {
                name: KEYBOARD,
                layout: &G814JV_KEYBOARD,
            },
            ZoneDef {
                name: "Lightbar",
                layout: &G814JV_LIGHTBAR,
            },
        ],
    },
    // Same keyboard and lightbar layout as the G814JV
    Model {
        dmi_name: "G814JIR",
        product: "ROG Strix G18",
        zones: &[
            ZoneDef {
                name: KEYBOARD,
                layout: &G814JV_KEYBOARD,
            },
            ZoneDef {
                name: "Lightbar",
                layout: &G814JV_LIGHTBAR,
            },
        ],
    },
];

/// The model whose DMI board name is `dmi_name`.
pub(super) fn find_model(dmi_name: &str) -> Option<&'static Model> {
    MODELS.iter().find(|model| model.dmi_name == dmi_name)
}

#[cfg(test)]
pub(super) fn models() -> &'static [Model] {
    MODELS
}

/// One LED of a built zone.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct Led {
    pub name: String,
    /// Index into the device's colour buffer.
    pub value: usize,
}

/// A zone with its LEDs in OpenRGB's order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct BuiltZone {
    pub name: &'static str,
    pub leds: Vec<Led>,
}

/// Builds the zones of `model` for the given keyboard layout.
pub(super) fn build_zones(model: &Model, iso: bool) -> Vec<BuiltZone> {
    let layout = if iso {
        Layout::IsoQwerty
    } else {
        Layout::AnsiQwerty
    };

    model
        .zones
        .iter()
        .map(|zone| {
            let spec = zone.layout;
            let mut map = if spec.size == Size::Empty {
                Keymap::empty()
            } else {
                Keymap::new(layout, spec.size, spec.values)
            };
            map.change_keys(spec.edits);

            BuiltZone {
                name: zone.name,
                leds: map
                    .keys()
                    .iter()
                    .map(|key| Led {
                        name: if key.name.is_empty() {
                            "Unused".to_string()
                        } else {
                            key.name.to_string()
                        },
                        value: key.value as usize,
                    })
                    .collect(),
            }
        })
        .collect()
}

/// The length of OpenRGB's colour buffer map: the highest value, plus one
/// per zone (OpenRGB adds one after every zone, not only at the end).
pub(super) fn buffer_len(zones: &[BuiltZone]) -> usize {
    let mut max_value = 0;

    for zone in zones {
        for led in &zone.leds {
            max_value = max_value.max(led.value);
        }

        max_value += 1;
    }

    max_value
}

#[cfg(test)]
mod tests {
    use super::*;

    fn led_count(model: &Model, iso: bool) -> usize {
        build_zones(model, iso)
            .iter()
            .map(|zone| zone.leds.len())
            .sum()
    }

    #[test]
    fn finds_models_by_dmi_name() {
        assert_eq!(find_model("G814JV").unwrap().product, "ROG Strix G18");
        assert!(find_model("G814JIR").is_some());
        assert!(find_model("G814").is_none());
        assert!(find_model("").is_none());
        assert_eq!(models().len(), 7);
    }

    #[test]
    fn value_tables_match_the_base_key_counts() {
        // 75 % = 63 main + 13 function row keys, minus the 3 values that
        // OpenRGB lists for keys the table never created
        assert_eq!(VALUES_15_16.len(), 13 + 14 + 14 + 14 + 13 + 8);
        assert_eq!(VALUES_17.len(), 16 + 21 + 21 + 17 + 18 + 13);
        assert_eq!(VALUES_18.len(), VALUES_17.len());
    }

    #[test]
    fn every_value_fits_the_buffer_and_no_value_is_negative() {
        for model in models() {
            for iso in [false, true] {
                let zones = build_zones(model, iso);
                let len = buffer_len(&zones);

                assert!(len <= 255, "{} buffer {len}", model.dmi_name);

                for zone in &zones {
                    assert!(!zone.leds.is_empty(), "{} {}", model.dmi_name, zone.name);

                    for led in &zone.leds {
                        assert!(led.value < len, "{} {}", model.dmi_name, led.name);
                    }
                }
            }
        }
    }

    #[test]
    fn led_counts_per_model() {
        // Regression values of this port (ANSI, ISO); the OpenRGB originals
        // could not be run on the build machine
        let expected = [
            ("G533ZM", 83, 84),
            ("G533ZW", 98, 99),
            ("G614JZ", 92, 94),
            ("G713RW", 109, 111),
            ("G733QR", 111, 111),
            ("G814JV", 108, 110),
            ("G814JIR", 108, 110),
        ];

        for (name, ansi, iso) in expected {
            let model = find_model(name).unwrap();
            assert_eq!(led_count(model, false), ansi, "{name} ANSI");
            assert_eq!(led_count(model, true), iso, "{name} ISO");
        }
    }

    #[test]
    fn no_led_is_a_leftover_gap() {
        for model in models() {
            for iso in [false, true] {
                for zone in build_zones(model, iso) {
                    assert!(
                        zone.leds.iter().all(|led| led.name != "Unused"),
                        "{} {}",
                        model.dmi_name,
                        zone.name
                    );
                }
            }
        }
    }

    #[test]
    fn lightbars_and_lids() {
        let g533zw = build_zones(find_model("G533ZW").unwrap(), false);
        assert_eq!(g533zw.len(), 3);
        assert_eq!(g533zw[1].name, "Lid");
        assert_eq!(
            g533zw[1]
                .leds
                .iter()
                .map(|led| led.value)
                .collect::<Vec<_>>(),
            [167, 176, 177]
        );
        assert_eq!(
            g533zw[2]
                .leds
                .iter()
                .map(|led| led.value)
                .collect::<Vec<_>>(),
            [174, 173, 172, 171, 170, 169]
        );

        let g733qr = build_zones(find_model("G733QR").unwrap(), false);
        let names: Vec<&str> = g733qr.iter().map(|zone| zone.name).collect();
        assert_eq!(names, ["Keyboard", "Lid", "Lightbar", "Keystone"]);
        assert_eq!(g733qr[3].leds[0].value, 175);
        assert_eq!(g733qr[1].leds[0].name, "ROG Logo");
    }

    #[test]
    fn g733qr_keyboard_is_built_from_edits_only() {
        let zones = build_zones(find_model("G733QR").unwrap(), false);
        let keyboard = &zones[0];

        // Rows of 5, 17, 18, 18, 17, 14 and 12 keys
        assert_eq!(keyboard.leds.len(), 5 + 17 + 18 + 18 + 17 + 14 + 12);
        assert_eq!(keyboard.leds[5].name, "Key: Escape");
        assert_eq!(keyboard.leds[5].value, 21);
        // The highest value 177 (lid) plus one for each of the three zones
        // after the keyboard: OpenRGB adds one after every zone, and the
        // keyboard's own values end below the lid's
        assert_eq!(buffer_len(&zones), 177 + 3);
    }

    #[test]
    fn escape_and_space_have_their_documented_values() {
        for name in ["G533ZM", "G533ZW", "G614JZ", "G713RW", "G814JV"] {
            let zones = build_zones(find_model(name).unwrap(), false);
            let keyboard = &zones[0];
            let escape = keyboard
                .leds
                .iter()
                .find(|led| led.name == n::ESCAPE)
                .unwrap_or_else(|| panic!("{name} has no Escape"));
            assert_eq!(escape.value, 21, "{name}");
            assert!(
                keyboard.leds.iter().any(|led| led.name == n::SPACE),
                "{name} has no Space"
            );
        }
    }

    #[test]
    fn iso_and_ansi_differ_only_in_the_return_key_area() {
        let model = find_model("G533ZM").unwrap();
        let ansi = build_zones(model, false);
        let iso = build_zones(model, true);
        let ansi_names: Vec<&str> = ansi[0].leds.iter().map(|led| led.name.as_str()).collect();
        let iso_names: Vec<&str> = iso[0].leds.iter().map(|led| led.name.as_str()).collect();

        assert!(iso_names.contains(&n::ISO_BACK_SLASH));
        assert!(!ansi_names.contains(&n::ISO_BACK_SLASH));
        assert!(ansi_names.contains(&n::ANSI_BACK_SLASH));
    }
}
