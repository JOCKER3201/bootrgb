// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Cooler Master keyboards, OpenRGB `CMKeyboardV1Controller` (MasterKeys
//! Pro S / Pro L / Pro L White) and `CMKeyboardV2Controller` (SK622,
//! SK630, SK650, SK652, SK653, MK730, MK750, CK530, CK530 V2, CK550 V2,
//! CK550 V1 / CK552). Every command is write+read (OpenRGB `SendCommand`).
//!
//! V1, every call (`SetLeds`): `41 02` (manual LED control), then 8
//! packets `C0 02 <2 x i> 00 <16 x RGB>` covering LED indices 0-127.
//!
//! V2, first call (selecting OpenRGB's Direct mode): `41 80`, `52`, `56 81
//! 00 00 01 00 00 00 01 00 00 00 88 88 88 88`. Every call (`SetLeds`):
//! `41 05`, the model's `Initialize()` sequence (profile select `51 00 00
//! 00 <profile>`, the "magic" `56 81 ... <id> 00 00 00 BB BB BB BB` and,
//! on SK622/SK652/SK653, `12`, `12 20`, `12 01`, `12 22`, `42 00 00 00 01
//! 00 00 01 01`, `43 00 00 00 01`), then `56 83 00 00 01 00 00 00 80 01 00
//! C1 00 00 00 00 FF FF FF FF 00 00 00 00 <40 bytes>`, 9 packets `56 83 <i>
//! 00 <60 bytes>` of the RGB map (LED indices 0-192) and `51 28 00 00 FF`.
//! The profile select is what OpenRGB sends with every direct update;
//! `50 55` (save profile) is never sent.

use super::keyboard_layouts as layouts;
use super::{report, Protocol, Step};
use super::{
    PID_CK530, PID_CK530_V2, PID_CK550_V2, PID_CK552_V2, PID_MK730, PID_MK750, PID_PRO_L,
    PID_PRO_L_WHITE, PID_PRO_S, PID_SK622B, PID_SK622W, PID_SK630, PID_SK650, PID_SK652, PID_SK653,
};
use crate::device::{Rgb, ZoneInfo};

/// Size of OpenRGB's colour map (`CM_MAX_LEDS`).
const MAX_LEDS: usize = 255;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Generation {
    V1,
    V2,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Model {
    pub product_id: u16,
    pub generation: Generation,
    /// (LED name, colour map index), in zone order.
    pub layout: &'static [(&'static str, u8)],
}

/// The keyboards OpenRGB 1.1 creates a controller for.
pub(crate) fn model(product_id: u16) -> Option<Model> {
    let (generation, layout) = match product_id {
        PID_PRO_S | PID_PRO_L_WHITE => (Generation::V1, layouts::MK_PRO_S),
        PID_PRO_L => (Generation::V1, layouts::MK_PRO_L),
        PID_SK622W | PID_SK622B => (Generation::V2, layouts::SK622),
        PID_SK630 => (Generation::V2, layouts::SK630),
        PID_SK650 => (Generation::V2, layouts::SK650),
        PID_SK652 | PID_SK653 => (Generation::V2, layouts::SK652),
        PID_MK730 => (Generation::V2, layouts::MK730),
        PID_MK750 => (Generation::V2, layouts::MK750),
        PID_CK530 => (Generation::V2, layouts::CK530),
        PID_CK530_V2 => (Generation::V2, layouts::CK530_V2),
        PID_CK550_V2 => (Generation::V2, layouts::CK550_V2),
        PID_CK552_V2 => (Generation::V2, layouts::CK552),
        _ => return None,
    };

    Some(Model {
        product_id,
        generation,
        layout,
    })
}

pub(crate) struct KeyboardProtocol {
    model: Model,
}

impl KeyboardProtocol {
    pub(crate) fn new(model: Model) -> KeyboardProtocol {
        KeyboardProtocol { model }
    }

    /// `rgbColorMap`: colours by controller LED index.
    fn color_map(&self, colors: &[Rgb]) -> Vec<Rgb> {
        let mut map = vec![Rgb::BLACK; MAX_LEDS];

        for (&(_, index), &color) in self.model.layout.iter().zip(colors) {
            map[usize::from(index)] = color;
        }

        map
    }

    fn command(bytes: &[u8]) -> Step {
        Step::WriteRead(report(bytes))
    }

    fn magic_command(profile: u8) -> Step {
        Self::command(&[
            0x56, 0x81, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, profile, 0x00, 0x00, 0x00, 0xBB, 0xBB,
            0xBB, 0xBB,
        ])
    }

    fn active_profile(profile: u8) -> Step {
        Self::command(&[0x51, 0x00, 0x00, 0x00, profile])
    }

    fn magic_startup() -> Vec<Step> {
        vec![
            Self::command(&[0x12]),
            Self::command(&[0x12, 0x20]),
            Self::command(&[0x12, 0x01]),
            Self::command(&[0x12, 0x22]),
            Self::command(&[0x42, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x01, 0x01]),
            Self::command(&[0x43, 0x00, 0x00, 0x00, 0x01]),
        ]
    }

    /// `CMKeyboardV2Controller::Initialize()`.
    fn v2_initialize(&self) -> Vec<Step> {
        match self.model.product_id {
            PID_SK622B | PID_SK622W => {
                let mut steps = Self::magic_startup();
                steps.push(Self::magic_command(0x09));
                steps
            }
            PID_SK630 | PID_SK650 => vec![Self::active_profile(0x0C)],
            PID_SK652 | PID_SK653 => {
                let mut steps = Self::magic_startup();
                steps.push(Self::magic_command(0x0C));
                steps
            }
            PID_CK530 | PID_CK530_V2 | PID_MK730 => {
                vec![Self::active_profile(0x05), Self::magic_command(0x0A)]
            }
            PID_CK550_V2 => vec![Self::active_profile(0x05), Self::magic_command(0x09)],
            PID_CK552_V2 => vec![Self::command(&[0x41, 0x80]), Self::magic_command(0x01)],
            _ => vec![Self::command(&[
                0x56, 0x81, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x0A, 0x00, 0x00, 0x00, 0xBB, 0xBB,
                0xBB,
            ])],
        }
    }

    fn v1_plan(&self, colors: &[Rgb]) -> Vec<Step> {
        let map = self.color_map(colors);
        let mut steps = vec![Self::command(&[0x41, 0x02])];

        for (packet, chunk) in map.chunks(16).take(8).enumerate() {
            let mut data = vec![0xC0, 0x02, (packet * 2) as u8, 0x00];
            data.extend(chunk.iter().flat_map(|c| [c.r, c.g, c.b]));
            steps.push(Self::command(&data));
        }

        steps
    }

    fn v2_plan(&self, colors: &[Rgb], first: bool) -> Vec<Step> {
        let mut steps = Vec::new();

        if first {
            steps.push(Self::command(&[0x41, 0x80]));
            steps.push(Self::command(&[0x52]));
            steps.push(Self::command(&[
                0x56, 0x81, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x88, 0x88,
                0x88, 0x88,
            ]));
        }

        steps.push(Self::command(&[0x41, 0x05]));
        steps.extend(self.v2_initialize());

        let linear: Vec<u8> = self
            .color_map(colors)
            .iter()
            .flat_map(|c| [c.r, c.g, c.b])
            .collect();

        let mut data = vec![
            0x56, 0x83, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x80, 0x01, 0x00, 0xC1, 0x00, 0x00,
            0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00,
        ];
        data.extend_from_slice(&linear[..40]);
        steps.push(Self::command(&data));

        let mut offset = 40;
        for packet in 1..10u8 {
            let mut data = vec![0x56, 0x83, packet, 0x00];
            data.extend_from_slice(&linear[offset..offset + 60]);
            offset += 60;
            steps.push(Self::command(&data));
        }

        steps.push(Self::command(&[0x51, 0x28, 0x00, 0x00, 0xFF]));
        steps
    }
}

impl Protocol for KeyboardProtocol {
    fn plan(&self, _zones: &[ZoneInfo], colors: &[Rgb], first: bool) -> Vec<Step> {
        match self.model.generation {
            Generation::V1 => self.v1_plan(colors),
            Generation::V2 => self.v2_plan(colors, first),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::REGISTRATIONS;
    use super::super::{Family, PID_MK850, PID_SK620B, PID_SK620W};
    use super::*;
    use std::collections::HashSet;

    fn reports(steps: &[Step]) -> Vec<Vec<u8>> {
        steps.iter().map(|s| s.report().to_vec()).collect()
    }

    #[test]
    fn every_registered_keyboard_has_a_model_or_is_skipped_like_openrgb() {
        for registration in REGISTRATIONS
            .iter()
            .filter(|r| matches!(r.family, Family::KeyboardV1 | Family::KeyboardV2))
        {
            let skipped = [PID_MK850, PID_SK620W, PID_SK620B].contains(&registration.product_id);
            assert_eq!(
                model(registration.product_id).is_none(),
                skipped,
                "{}",
                registration.name
            );
        }
    }

    #[test]
    fn layouts_have_unique_indices_within_range() {
        for table in [
            layouts::MK_PRO_S,
            layouts::MK_PRO_L,
            layouts::SK622,
            layouts::SK630,
            layouts::SK650,
            layouts::SK652,
            layouts::MK730,
            layouts::MK750,
            layouts::CK530,
            layouts::CK530_V2,
            layouts::CK550_V2,
            layouts::CK552,
        ] {
            let indices: HashSet<u8> = table.iter().map(|&(_, index)| index).collect();
            assert_eq!(indices.len(), table.len());
            assert!(table.iter().all(|&(_, index)| index < 0xC1));
        }

        assert_eq!(layouts::MK_PRO_S[0], ("Key: Escape", 96));
        assert_eq!(layouts::MK_PRO_L.len(), 106 + 4);
        assert_eq!(layouts::SK622[0], ("Light: Top 1", 7));
        assert_eq!(layouts::SK622[15], ("Light: Left 1", 0));
        assert_eq!(layouts::SK622[16], ("Key: Escape", 8));
    }

    #[test]
    fn v1_packets() {
        let protocol = KeyboardProtocol::new(model(PID_PRO_S).unwrap());
        let mut colors = vec![Rgb::BLACK; layouts::MK_PRO_S.len()];
        colors[0] = Rgb::new(1, 2, 3); // Escape, LED 96
        let r = reports(&protocol.plan(&[], &colors, true));
        assert_eq!(r.len(), 9);
        assert_eq!(&r[0][..3], &[0, 0x41, 0x02]);
        assert_eq!(&r[7][..5], &[0, 0xC0, 0x02, 12, 0]);
        // LED 96 is the first of packet 6 (LEDs 96-111)
        assert_eq!(&r[7][5..8], &[1, 2, 3]);
        assert_eq!(&r[8][..4], &[0, 0xC0, 0x02, 14]);
    }

    #[test]
    fn v2_packets() {
        let protocol = KeyboardProtocol::new(model(PID_CK550_V2).unwrap());
        let mut colors = vec![Rgb::BLACK; layouts::CK550_V2.len()];
        colors[0] = Rgb::new(1, 2, 3); // Escape, LED 0
        colors[1] = Rgb::new(4, 5, 6); // F1, LED 18
        let r = reports(&protocol.plan(&[], &colors, true));
        // 3 mode packets, 41 05, profile, magic, 10 data packets, apply
        assert_eq!(r.len(), 3 + 1 + 2 + 10 + 1);
        assert_eq!(&r[3][..3], &[0, 0x41, 0x05]);
        assert_eq!(&r[4][..6], &[0, 0x51, 0, 0, 0, 0x05]);
        assert_eq!(r[5][9], 0x09);
        assert_eq!(&r[6][..5], &[0, 0x56, 0x83, 0x00, 0x00]);
        assert_eq!(&r[6][25..28], &[1, 2, 3]);
        // LED 18 -> byte 54 -> second packet at 54 - 40 = 14
        assert_eq!(&r[7][..4], &[0, 0x56, 0x83, 0x01]);
        assert_eq!(&r[7][5 + 14..5 + 17], &[4, 5, 6]);
        assert_eq!(&r[16][..6], &[0, 0x51, 0x28, 0, 0, 0xFF]);

        let later = reports(&protocol.plan(&[], &colors, false));
        assert_eq!(later.len(), 14);
        assert!(!later.iter().any(|p| p[1] == 0x50), "no save packet");
    }
}
