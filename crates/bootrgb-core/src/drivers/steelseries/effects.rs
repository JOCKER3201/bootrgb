// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The reports of the SteelSeries lighting modes: what OpenRGB 1.1's
//! `DeviceUpdateMode()` sends (plus `DeviceUpdateLEDs()` where the mode has
//! per-LED colours), byte for byte, minus every save command.
//!
//! Where OpenRGB's code only works by accident or sends nothing useful the
//! difference is kept small and listed here:
//! - Rival 650 "Pulsate": OpenRGB's `SetLightEffectAll` has no branch for
//!   it and sends command 0x00 eight times; that is left out, like in the
//!   Direct path, so only the colours are sent. The Rival 600 and 700 send
//!   no effect command in OpenRGB either.
//! - Sensei "Rainbow": the effect ignores the colour, but OpenRGB's packet
//!   still carries bytes 0x1D/0x1E of the zone's current colour, which tints
//!   the first colour stop. Black is used instead, so the rainbow does not
//!   depend on the colours stored for the device.
//! - Rival 3 modes without a brightness parameter (Breathing) send the
//!   per-LED colours with brightness byte 0, because OpenRGB passes the
//!   mode's unset `brightness`.
//! - Apex 3 TKL "Rainbow Wave": OpenRGB's `DeviceUpdateMode` sends the
//!   effect through `SetColor` with the mode's (empty) colour list.
//! - Apex M750 "Onboard": OpenRGB's `SetMode` does nothing for this
//!   keyboard, so nothing is sent.

use crate::device::Rgb;
use crate::mode::{ColorMode, ModeInfo, ModeSettings};

use super::devices::{Family, WirelessModel};
use super::modes::*;
use super::protocol::*;

/// The reports for choosing `mode` with `settings` (`colors` are the
/// per-LED colours), or `None` for a mode this family does not have.
pub fn plan_mode(
    family: Family,
    product_id: u16,
    values: &[u8],
    colors: &[Rgb],
    session: &Session,
    mode: &ModeInfo,
    settings: &ModeSettings,
) -> Option<Update> {
    let per_led = settings.color_mode == ColorMode::PerLed;
    let brightness = mode
        .has_brightness()
        .then(|| u8::try_from(settings.brightness).unwrap_or(u8::MAX));
    let direct = |brightness: Option<u8>| {
        Some(plan_direct(
            family, product_id, values, colors, session, brightness, true,
        ))
    };
    let mut next = *session;

    // `Session::first` is the one-time preparation of the next colour update.
    // Only two families have one that a mode does not send itself: Rival 5
    // (reactive off; "Rainbow" does not send it) and the Apex M750 (LED
    // control enable; its "Onboard" mode sends nothing). For them it stays
    // set, so `set_colors` after a mode sends what it sends on a freshly
    // opened node. For all others it has no effect on the colour update.
    if !matches!(family, Family::Rival5 | Family::ApexM) {
        next.first = false;
    }

    let ops = match (family, mode.value) {
        (
            Family::Rival100
            | Family::Rival300
            | Family::Rival600
            | Family::Rival650
            | Family::Rival700,
            RIVAL_DIRECT,
        ) => return direct(None),
        (
            Family::Rival100
            | Family::Rival300
            | Family::Rival600
            | Family::Rival650
            | Family::Rival700,
            RIVAL_PULSATE,
        ) => rival_colors(family, values, colors, settings.speed as u8),

        (Family::Sensei, SENSEI_DIRECT) => return direct(None),
        (Family::Sensei, SENSEI_BREATHING | SENSEI_RAINBOW) => {
            let mut ops = Vec::new();

            for (index, &zone) in values.iter().enumerate() {
                let color = colors.get(index).copied().filter(|_| per_led);
                let color = color.unwrap_or(Rgb::BLACK);
                ops.push(Op::Write(sensei_effect(
                    zone,
                    mode.value as u8,
                    settings.speed as u8,
                    color,
                )));
            }

            ops
        }

        (Family::Rival3, MOUSE_DIRECT) => return direct(brightness),
        (Family::Rival3, MOUSE_BREATHING_MIN) => {
            let effect = mode.value.wrapping_sub(settings.speed) as u8;

            if per_led {
                rival3_colors(
                    values,
                    colors,
                    u8::try_from(settings.brightness).unwrap_or(u8::MAX),
                    effect,
                )
            } else {
                vec![Op::Write(rival3_effect(effect))]
            }
        }
        (Family::Rival3, MOUSE_SPECTRUM_CYCLE | MOUSE_RAINBOW_BREATHING) => {
            vec![Op::Write(rival3_effect(mode.value as u8))]
        }

        (Family::Aerox3 | Family::Aerox5, MOUSE_DIRECT) => return direct(brightness),
        (Family::AeroxWireless { .. }, MOUSE_DIRECT) => return direct(brightness),
        (Family::AeroxWireless { model, wireless }, MOUSE_RAINBOW_BREATHING)
            if model != WirelessModel::Rival3 =>
        {
            let mut ops = Vec::new();
            aerox_wireless_push(&mut ops, report(64, &[0x00, 0x22, 0xFF]), wireless);
            ops
        }

        (Family::Rival5, MOUSE_DIRECT) => return direct(brightness),
        (Family::Rival5, MOUSE_REACTIVE) => {
            let color = settings.colors.first().copied().unwrap_or(Rgb::WHITE);
            next.rival5_reactive = true;
            vec![Op::Feature(report(
                64,
                &[0x00, 0x26, 0x01, 0x00, color.r, color.g, color.b],
            ))]
        }
        (Family::Rival5, MOUSE_RAINBOW) => {
            // The mode's brightness is not sent, like in OpenRGB
            vec![Op::Feature(report(64, &[0x00, 0x22, 0xFF, 0x03]))]
        }

        (Family::Siberia | Family::Arctis5 | Family::QckMat, 0) => return direct(None),
        (Family::ApexOld, OLD_APEX_DIRECT) => return direct(None),

        (Family::ArctisNova3, NOVA3_DIRECT) => return direct(None),
        (Family::ArctisNova3, NOVA3_OFF) => {
            let mut ops = Vec::new();

            for &zone in values {
                ops.push(Op::Write(nova3_select(zone, 0x00)));
                ops.push(Op::Write(nova3_apply(zone)));
            }

            ops
        }
        (
            Family::ArctisNova3,
            NOVA3_BREATHE
            | NOVA3_COLORSHIFT_RAINBOW
            | NOVA3_COLORSHIFT_ORANGE
            | NOVA3_COLORSHIFT_BLUE,
        ) => {
            let mut ops = Vec::new();

            for (index, &zone) in values.iter().enumerate() {
                let color = colors.get(index).copied().unwrap_or(Rgb::BLACK);
                ops.push(Op::Write(nova3_effect(
                    mode.value,
                    zone,
                    settings.speed as u8,
                    color,
                )?));
                ops.push(Op::Write(nova3_select(zone, 0x0A)));
                ops.push(Op::Write(nova3_apply(zone)));
            }

            ops
        }

        (Family::Apex3, APEX3_DIRECT) => return direct(brightness),
        (Family::Apex3Tkl, APEX3_DIRECT) => return direct(brightness),
        (Family::Apex3Tkl, APEX3_RAINBOW_WAVE) => {
            let mut ops = vec![Op::Write(report(65, &[0x00, 0x22, 0xFF]))];
            apex3_tkl_brightness(
                &mut ops,
                &mut next,
                brightness.unwrap_or(APEX3_TKL_BRIGHTNESS),
            );
            ops
        }

        (Family::Apex | Family::ApexM, APEX_DIRECT) => return direct(None),
        (Family::Apex, APEX_ONBOARD) => {
            let mut ops = Vec::new();

            // `SetMode` does nothing when the keyboard already is onboard
            if !session.apex_onboard {
                // The constructor's `SendInitialization()`
                if apex_needs_init(session) {
                    ops.push(Op::Feature(apex_init()));
                }

                let reset = if session.apex_quirk >= ApexQuirk::Gen3 {
                    APEX_2023_PACKET_ID_ONBOARD
                } else {
                    APEX_GEN1_PACKET_ID_ONBOARD
                };
                ops.push(Op::Write(report(APEX_SHORT_PACKET, &[0x00, reset])));
                next.apex_onboard = true;
            }

            ops
        }
        (Family::ApexM, APEX_ONBOARD) => Vec::new(),

        _ => return None,
    };

    Some(Update { ops, session: next })
}

/// `SteelSeriesSenseiController::SetLightEffect` for Breathing (effect 1)
/// and Rainbow (effect 2): a 65-byte report with id 0.
pub fn sensei_effect(zone: u8, effect: u8, speed: u8, color: Rgb) -> Vec<u8> {
    let mut data = [0u8; 65];
    let (mut dur1, mut dur2) = (0x27, 0x10);

    data[0x00] = 0x5B;
    data[0x02] = zone;

    if u32::from(effect) == SENSEI_BREATHING {
        match speed {
            2 => (dur1, dur2) = (0x27, 0x10), // 10 s cycle
            3 => (dur1, dur2) = (0x13, 0x88), // 5 s cycle
            4 => (dur1, dur2) = (0x09, 0xC4), // 2.5 s cycle
            _ => {}
        }

        data[0x1B] = 0x03; // number of colours
        data[0x1C] = color.r;
        data[0x1D] = color.g;
        data[0x1E] = color.b;
        data[0x1F] = color.r;
        data[0x20] = color.g;
        data[0x21] = color.b;
        data[0x26] = 0x7F;
        data[0x27] = color.r;
        data[0x28] = color.g;
        data[0x29] = color.b;
        data[0x2A] = 0x7F;
    } else {
        match speed {
            5 => (dur1, dur2) = (0x4E, 0x20), // 20 s cycle
            6 => (dur1, dur2) = (0x27, 0x10), // 10 s cycle
            7 => (dur1, dur2) = (0x13, 0x88), // 5 s cycle
            _ => {}
        }

        data[0x1B] = 0x07;
        data[0x1D] = color.g;
        data[0x1E] = color.b;

        for (offset, value) in [
            (0x1C, 0xFF),
            (0x1F, 0xFF),
            (0x22, 0x14),
            (0x23, 0xFF),
            (0x24, 0xFF),
            (0x26, 0x2B),
            (0x28, 0xFF),
            (0x2A, 0x2B),
            (0x2C, 0xFF),
            (0x2D, 0xFF),
            (0x2E, 0x28),
            (0x31, 0xFF),
            (0x32, 0x2B),
            (0x33, 0xFF),
            (0x35, 0xFF),
            (0x36, 0x2B),
            (0x37, 0xFF),
            (0x3A, 0x14),
        ] {
            data[offset] = value;
        }
    }

    data[0x04] = dur1;
    data[0x03] = dur2;
    usb_msg(65, &data)
}

/// `SteelSeriesArctisNova3Controller::SelectZone`: 64 bytes, id 6.
pub fn nova3_select(zone: u8, state: u8) -> Vec<u8> {
    report(
        64,
        &[0x06, 0xA5, if zone == 0 { 0x02 } else { 0x01 }, state],
    )
}

/// `SteelSeriesArctisNova3Controller::ApplyZone`: 64 bytes, id 6.
pub fn nova3_apply(zone: u8) -> Vec<u8> {
    report(64, &[0x06, if zone == 0 { 0x09 } else { 0xA3 }])
}

/// `SteelSeriesArctisNova3Controller::SetSpeedBytes`.
fn nova3_speed_bytes(buffer: &mut [u8], speed: u8) {
    let (first, second) = match speed {
        1 => (0x30, 0x75),
        2 => (0x2E, 0x68),
        3 => (0x2C, 0x5B),
        4 => (0x20, 0x4E),
        5 => (0x1E, 0x41),
        6 => (0x1C, 0x34),
        7 => (0x1A, 0x27),
        8 => (0x0E, 0x1A),
        10 => (0x94, 0x02),
        _ => (0x0C, 0x0D),
    };
    buffer[0x0D] = first;
    buffer[0x0E] = second;
}

/// The 521-byte effect report of `SetBreathe`, `SetColorShiftRainbow`,
/// `SetColorShiftOrange` and `SetColorShiftBlue`; `None` for another mode.
pub fn nova3_effect(mode: u32, zone: u8, speed: u8, color: Rgb) -> Option<Vec<u8>> {
    let mut buffer = vec![0u8; 521];
    buffer[0x00] = 0x06;
    buffer[0x01] = 0xAA;
    buffer[0x02] = if zone == 0 { 0x01 } else { 0x00 };
    nova3_speed_bytes(&mut buffer, speed);
    buffer[0x15] = 0x55;
    buffer[0x17] = 0x96;

    match mode {
        NOVA3_BREATHE => {
            buffer[0x25] = 0x03;
            put_rgb(&mut buffer, 0x29, color);
            buffer[0x30] = 0x7F;
            put_rgb(&mut buffer, 0x31, color);
            buffer[0x34] = 0x7F;
        }
        NOVA3_COLORSHIFT_RAINBOW => {
            buffer[0x25] = 0x07;
            let stops = [
                0xFF, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x2B, 0x00, 0xFF, 0x00,
                0x2B, 0x00, 0xFF, 0xFF, 0x2B, 0x00, 0x00, 0xFF, 0x2B, 0xFF, 0x00, 0xFF, 0x2B, 0xFF,
                0x00, 0x00, 0x26,
            ];
            buffer[0x26..0x26 + stops.len()].copy_from_slice(&stops);
        }
        NOVA3_COLORSHIFT_ORANGE => {
            buffer[0x25] = 0x03;
            let stops = [
                0xFF, 0xEA, 0x00, 0xFF, 0xEA, 0x00, 0x00, 0xFF, 0x4D, 0x00, 0x7F, 0xFF, 0xEA, 0x00,
                0x7F,
            ];
            buffer[0x26..0x26 + stops.len()].copy_from_slice(&stops);
        }
        NOVA3_COLORSHIFT_BLUE => {
            buffer[0x25] = 0x03;
            let stops = [
                0x8C, 0x00, 0xFF, 0x8C, 0x00, 0xFF, 0x00, 0x3B, 0xD1, 0xFF, 0x7F, 0x8C, 0x00, 0xFF,
                0x7F,
            ];
            buffer[0x26..0x26 + stops.len()].copy_from_slice(&stops);
        }
        _ => return None,
    }

    Some(buffer)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mode::{find_mode, ModeChoice};

    const COLOR: Rgb = Rgb::new(0x11, 0x22, 0x33);

    const AEROX3_WIRELESS: Family = Family::AeroxWireless {
        model: WirelessModel::Aerox3,
        wireless: true,
    };

    fn layout_values(family: Family) -> Vec<u8> {
        super::super::devices::layout(family)
            .into_iter()
            .flat_map(|zone| zone.leds.into_iter().map(|(_, value)| value))
            .collect()
    }

    /// Runs mode `name` of `family` with the choice's parameters.
    fn run(family: Family, product_id: u16, session: &Session, choice: ModeChoice) -> Update {
        let modes = modes(family);
        let index = find_mode(&modes, &choice.name).unwrap();
        let settings = modes[index].settings(&choice);
        let values = layout_values(family);
        let colors = vec![COLOR; values.len()];
        plan_mode(
            family,
            product_id,
            &values,
            &colors,
            session,
            &modes[index],
            &settings,
        )
        .unwrap()
    }

    fn mode(name: &str) -> ModeChoice {
        ModeChoice::new(name)
    }

    fn speed(name: &str, speed: u32) -> ModeChoice {
        ModeChoice {
            speed: Some(speed),
            ..ModeChoice::new(name)
        }
    }

    fn brightness(name: &str, brightness: u32) -> ModeChoice {
        ModeChoice {
            brightness: Some(brightness),
            ..ModeChoice::new(name)
        }
    }

    fn bytes(op: &Op) -> &[u8] {
        match op {
            Op::Write(bytes) | Op::Feature(bytes) => bytes,
            other => panic!("not a report: {other:?}"),
        }
    }

    fn fresh() -> Session {
        Session::new(0)
    }

    fn settled(brightness: Option<u8>) -> Session {
        Session {
            first: false,
            brightness,
            ..Session::new(0)
        }
    }

    #[test]
    fn rival_pulsate_sends_the_speed_as_effect() {
        let update = run(Family::Rival100, 0x1702, &fresh(), speed("Pulsate", 4));
        assert_eq!(update.ops.len(), 2);
        assert_eq!(
            update.ops[0],
            Op::Write(vec![0, 0x07, 0x00, 0x04, 0, 0, 0, 0, 0, 0])
        );
        assert_eq!(
            update.ops[1],
            Op::Write(vec![0, 0x05, 0x00, 0x11, 0x22, 0x33, 0, 0, 0, 0])
        );
        assert!(!update.session.first);

        // Initial speed is STEELSERIES_RIVAL_EFFECT_PULSATE_MID
        let update = run(Family::Rival300, 0x1710, &fresh(), mode("Pulsate"));
        assert_eq!(update.ops.len(), 4);
        assert_eq!(bytes(&update.ops[0])[..4], [0, 0x07, 0x01, 0x03]);
        assert_eq!(bytes(&update.ops[1])[..4], [0, 0x07, 0x02, 0x03]);
        assert_eq!(
            bytes(&update.ops[2])[..6],
            [0, 0x08, 0x01, 0x11, 0x22, 0x33]
        );
        assert_eq!(bytes(&update.ops[3])[..3], [0, 0x08, 0x02]);

        // No effect command exists for these in OpenRGB (or it is junk)
        let update = run(Family::Rival600, 0x1724, &fresh(), mode("Pulsate"));
        assert_eq!(update.ops.len(), 8);
        assert!(update.ops.iter().all(|op| bytes(op)[0] == 0x1C));

        let update = run(Family::Rival650, 0x172B, &fresh(), mode("Pulsate"));
        assert_eq!(update.ops.len(), 8 * 4);
        assert!(update.ops.iter().all(|op| bytes(op)[1] != 0x00));

        let update = run(Family::Rival700, 0x1700, &fresh(), mode("Pulsate"));
        assert_eq!(update.ops.len(), 2);
        assert!(update.ops.iter().all(|op| matches!(op, Op::Feature(_))));
    }

    #[test]
    fn rival_direct_mode_matches_the_colour_path() {
        let modes = modes(Family::Rival300);
        let settings = modes[0].settings(&mode("Direct"));
        let values = layout_values(Family::Rival300);
        let colors = [COLOR, Rgb::WHITE];
        let from_mode = plan_mode(
            Family::Rival300,
            0x1710,
            &values,
            &colors,
            &fresh(),
            &modes[0],
            &settings,
        )
        .unwrap();
        let direct = plan_direct(
            Family::Rival300,
            0x1710,
            &values,
            &colors,
            &fresh(),
            None,
            false,
        );
        assert_eq!(from_mode.ops, direct.ops);
        assert_eq!(bytes(&from_mode.ops[0])[..4], [0, 0x07, 0x01, 0x01]);
    }

    #[test]
    fn sensei_breathing_and_rainbow_reports() {
        let update = run(Family::Sensei, 0x1832, &fresh(), speed("Breathing", 4));
        assert_eq!(update.ops.len(), 2);
        let first = bytes(&update.ops[0]);
        assert_eq!(first.len(), 66);
        // data[0x00] = 0x5B, zone, duration (second byte at 3, first at 4)
        assert_eq!(first[..6], [0, 0x5B, 0, 0, 0xC4, 0x09]);
        assert_eq!(first[0x1C], 0x03);
        assert_eq!(first[0x1D..0x23], [0x11, 0x22, 0x33, 0x11, 0x22, 0x33]);
        assert_eq!(first[0x27], 0x7F);
        assert_eq!(first[0x28..0x2B], [0x11, 0x22, 0x33]);
        assert_eq!(first[0x2B], 0x7F);
        assert_eq!(bytes(&update.ops[1])[3], 0x01);

        let slow = run(Family::Sensei, 0x1832, &fresh(), speed("Breathing", 2));
        assert_eq!(bytes(&slow.ops[0])[4..6], [0x10, 0x27]);
        let mid = run(Family::Sensei, 0x1832, &fresh(), mode("Breathing"));
        assert_eq!(bytes(&mid.ops[0])[4..6], [0x88, 0x13]);

        let update = run(Family::Sensei, 0x1832, &fresh(), speed("Rainbow", 5));
        let report = bytes(&update.ops[0]);
        assert_eq!(report[..6], [0, 0x5B, 0, 0, 0x20, 0x4E]);
        assert_eq!(report[0x1C], 0x07);
        // No colour of its own: the first stop is pure red
        assert_eq!(report[0x1D..0x20], [0xFF, 0x00, 0x00]);
        assert_eq!(report[0x20], 0xFF);
        assert_eq!(report[0x23], 0x14);
        assert_eq!(report[0x24..0x26], [0xFF, 0xFF]);
        assert_eq!(report[0x27], 0x2B);
        assert_eq!(report[0x3B], 0x14);
        let fast = run(Family::Sensei, 0x1832, &fresh(), speed("Rainbow", 7));
        assert_eq!(bytes(&fast.ops[0])[4..6], [0x88, 0x13]);
    }

    #[test]
    fn rival3_modes_send_value_minus_speed() {
        // Breathing: value 3, speed 0..2
        let update = run(Family::Rival3, 0x184C, &fresh(), speed("Breathing", 0));
        assert_eq!(update.ops.len(), 5);
        // Per-LED colours carry the mode's own brightness, which is unset
        assert_eq!(
            bytes(&update.ops[0]),
            [0x00, 0x05, 0x00, 1, 0x11, 0x22, 0x33, 0x00]
        );
        assert_eq!(bytes(&update.ops[4]), [0x00, 0x06, 0x00, 0x03]);

        let update = run(Family::Rival3, 0x184C, &fresh(), speed("Breathing", 2));
        assert_eq!(bytes(&update.ops[4]), [0x00, 0x06, 0x00, 0x01]);

        let update = run(Family::Rival3, 0x184C, &fresh(), mode("Spectrum Cycle"));
        assert_eq!(update.ops, vec![Op::Write(vec![0x00, 0x06, 0x00, 0x00])]);

        let update = run(Family::Rival3, 0x184C, &fresh(), mode("Rainbow Breathing"));
        assert_eq!(update.ops, vec![Op::Write(vec![0x00, 0x06, 0x00, 0x05])]);

        // Direct: the brightness setting goes into every colour report
        let update = run(Family::Rival3, 0x184C, &fresh(), brightness("Direct", 50));
        assert_eq!(update.ops.len(), 5);
        assert_eq!(bytes(&update.ops[3])[3..], [4, 0x11, 0x22, 0x33, 50]);
        assert_eq!(bytes(&update.ops[4]), [0x00, 0x06, 0x00, 0x04]);
    }

    #[test]
    fn aerox_direct_follows_the_brightness_setting() {
        let update = run(Family::Aerox3, 0x1836, &fresh(), brightness("Direct", 50));
        assert_eq!(update.ops.len(), 4);
        assert_eq!(bytes(&update.ops[1])[..3], [0, 0x23, 50]);
        assert_eq!(update.session.brightness, Some(50));

        // Unchanged brightness is not sent again (`current_brightness`)
        let update = run(
            Family::Aerox3,
            0x1836,
            &settled(Some(50)),
            brightness("Direct", 50),
        );
        assert_eq!(update.ops.len(), 3);

        let update = run(
            Family::Aerox5,
            0x1850,
            &settled(None),
            brightness("Direct", 0),
        );
        assert_eq!(bytes(&update.ops[2])[..3], [0, 0x23, 0]);
        assert_eq!(update.ops.len(), 10);
    }

    #[test]
    fn aerox_wireless_rainbow_breathing_and_brightness() {
        let update = run(AEROX3_WIRELESS, 0x1838, &fresh(), mode("Rainbow Breathing"));
        assert_eq!(update.ops.len(), 2);
        assert_eq!(bytes(&update.ops[0])[..4], [0, 0x62, 0xFF, 0]);
        assert_eq!(bytes(&update.ops[0]).len(), 64);
        assert_eq!(update.ops[1], Op::ReadBack(AEROX_WIRELESS_TIMEOUT));

        let wired = Family::AeroxWireless {
            model: WirelessModel::Aerox9,
            wireless: false,
        };
        let update = run(wired, 0x185A, &fresh(), mode("Rainbow Breathing"));
        assert_eq!(update.ops, vec![Op::Write(report(64, &[0x00, 0x22, 0xFF]))]);

        // Ten brightness steps
        let update = run(AEROX3_WIRELESS, 0x1838, &fresh(), brightness("Direct", 55));
        assert_eq!(bytes(&update.ops[2])[..3], [0, 0x63, 5]);
        assert_eq!(update.session.brightness, Some(5));
    }

    #[test]
    fn rival5_modes() {
        let reactive = ModeChoice {
            colors: Some(vec![Rgb::new(1, 2, 3)]),
            ..ModeChoice::new("Reactive")
        };
        let update = run(Family::Rival5, 0x183C, &fresh(), reactive);
        assert_eq!(
            update.ops,
            vec![Op::Feature(report(64, &[0x00, 0x26, 0x01, 0x00, 1, 2, 3]))]
        );
        assert!(update.session.rival5_reactive);

        // Colour changes afterwards switch the reactive effect off first
        let direct = plan_direct(
            Family::Rival5,
            0x183C,
            &[0; 10],
            &[COLOR; 10],
            &update.session,
            None,
            false,
        );
        assert_eq!(bytes(&direct.ops[0])[..3], [0, 0x26, 0]);
        assert!(!direct.session.rival5_reactive);

        let update = run(Family::Rival5, 0x183C, &fresh(), mode("Rainbow"));
        assert_eq!(
            update.ops,
            vec![Op::Feature(report(64, &[0x00, 0x22, 0xFF, 0x03]))]
        );

        // Direct: reactive off, brightness step, colours
        let update = run(Family::Rival5, 0x183C, &fresh(), brightness("Direct", 70));
        assert_eq!(update.ops.len(), 3);
        assert_eq!(bytes(&update.ops[0])[..3], [0, 0x26, 0]);
        assert_eq!(bytes(&update.ops[1])[..3], [0, 0x23, 0x32]);
        assert_eq!(bytes(&update.ops[2])[..4], [0, 0x21, 0xFF, 0x03]);

        // Choosing Direct always switches the reactive effect off
        let update = run(Family::Rival5, 0x183C, &settled(Some(100)), mode("Direct"));
        assert_eq!(update.ops.len(), 2);
        assert_eq!(bytes(&update.ops[0])[..3], [0, 0x26, 0]);

        for (brightness, step) in [(100, 0x64), (88, 0x64), (87, 0x32), (63, 0x32), (62, 0x19)] {
            assert_eq!(rival5_brightness_step(brightness), step);
        }
        assert_eq!(rival5_brightness_step(38), 0x19);
        assert_eq!(rival5_brightness_step(37), 0x0C);
        assert_eq!(rival5_brightness_step(13), 0x0C);
        assert_eq!(rival5_brightness_step(12), 0x00);
    }

    #[test]
    fn nova3_modes() {
        let update = run(Family::ArctisNova3, 0x12EC, &fresh(), mode("Off"));
        assert_eq!(update.ops.len(), 4);
        assert_eq!(bytes(&update.ops[0])[..4], [0x06, 0xA5, 0x02, 0x00]);
        assert_eq!(bytes(&update.ops[1])[..2], [0x06, 0x09]);
        assert_eq!(bytes(&update.ops[2])[..4], [0x06, 0xA5, 0x01, 0x00]);
        assert_eq!(bytes(&update.ops[3])[..2], [0x06, 0xA3]);
        assert_eq!(bytes(&update.ops[0]).len(), 64);

        // Breathe, speed 9 (initial)
        let update = run(Family::ArctisNova3, 0x12EC, &fresh(), mode("Breathe"));
        assert_eq!(update.ops.len(), 6);
        let effect = bytes(&update.ops[0]);
        assert_eq!(effect.len(), 521);
        assert_eq!(effect[..3], [0x06, 0xAA, 0x01]);
        assert_eq!(effect[0x0D..0x0F], [0x0C, 0x0D]);
        assert_eq!(effect[0x15], 0x55);
        assert_eq!(effect[0x17], 0x96);
        assert_eq!(effect[0x25], 0x03);
        assert_eq!(effect[0x29..0x2C], [0x11, 0x22, 0x33]);
        assert_eq!(effect[0x30], 0x7F);
        assert_eq!(effect[0x31..0x35], [0x11, 0x22, 0x33, 0x7F]);
        assert_eq!(bytes(&update.ops[1])[..4], [0x06, 0xA5, 0x02, 0x0A]);
        assert_eq!(bytes(&update.ops[2])[..2], [0x06, 0x09]);
        assert_eq!(bytes(&update.ops[3])[..3], [0x06, 0xAA, 0x00]);

        // Colour shifts: the speed bytes and the colour stops
        let update = run(
            Family::ArctisNova3,
            0x12EC,
            &fresh(),
            speed("Color Shift - Rainbow", 10),
        );
        let effect = bytes(&update.ops[0]);
        assert_eq!(effect[0x0D..0x0F], [0x94, 0x02]);
        assert_eq!(effect[0x25], 0x07);
        assert_eq!(effect[0x26..0x2C], [0xFF, 0x00, 0x00, 0xFF, 0x00, 0x00]);
        assert_eq!(effect[0x26 + 30], 0x26);
        assert_eq!(effect[0x26 + 31], 0x00);

        let update = run(
            Family::ArctisNova3,
            0x12EC,
            &fresh(),
            speed("Color Shift - Heat Orange", 1),
        );
        let effect = bytes(&update.ops[0]);
        assert_eq!(effect[0x0D..0x0F], [0x30, 0x75]);
        assert_eq!(effect[0x25], 0x03);
        assert_eq!(effect[0x26..0x2A], [0xFF, 0xEA, 0x00, 0xFF]);
        assert_eq!(effect[0x26 + 14], 0x7F);

        let update = run(
            Family::ArctisNova3,
            0x12EC,
            &fresh(),
            speed("Color Shift - Frost Blue", 5),
        );
        let effect = bytes(&update.ops[0]);
        assert_eq!(effect[0x0D..0x0F], [0x1E, 0x41]);
        assert_eq!(effect[0x26..0x2A], [0x8C, 0x00, 0xFF, 0x8C]);

        // Direct is unchanged
        let update = run(Family::ArctisNova3, 0x12EC, &fresh(), mode("Direct"));
        assert_eq!(update.ops.len(), 6);
        assert_eq!(bytes(&update.ops[0])[0x2D..0x31], [0x11, 0x22, 0x33, 0xFF]);
    }

    #[test]
    fn apex3_family_modes() {
        // Apex 3: brightness report, then the colours
        let update = run(Family::Apex3, 0x161A, &fresh(), brightness("Direct", 20));
        assert_eq!(bytes(&update.ops[0])[..4], [0, 0x0A, 0, 20]);
        assert_eq!(bytes(&update.ops[1])[..6], [0, 0x0B, 0, 0x11, 0x22, 0x33]);

        // Apex 3 TKL Rainbow Wave: `0x21 + 1`, no colours, brightness on change
        let update = run(
            Family::Apex3Tkl,
            0x1622,
            &fresh(),
            brightness("Rainbow Wave", 8),
        );
        assert_eq!(update.ops.len(), 2);
        assert_eq!(bytes(&update.ops[0]), report(65, &[0x00, 0x22, 0xFF]));
        assert_eq!(bytes(&update.ops[1])[..3], [0, 0x23, 8]);

        let update = run(
            Family::Apex3Tkl,
            0x1622,
            &settled(Some(0x10)),
            mode("Rainbow Wave"),
        );
        assert_eq!(update.ops.len(), 1);

        let update = run(Family::Apex3Tkl, 0x1622, &fresh(), brightness("Direct", 5));
        assert_eq!(
            bytes(&update.ops[0])[..6],
            [0, 0x21, 0xFF, 0x11, 0x22, 0x33]
        );
        assert_eq!(bytes(&update.ops[1])[..3], [0, 0x23, 5]);
    }

    #[test]
    fn apex_onboard_switches_the_keyboard_to_its_own_lighting() {
        // Gen1: one output report with the old onboard id
        let update = run(Family::Apex, 0x1612, &fresh(), mode("Onboard"));
        assert_eq!(update.ops, vec![Op::Write(report(65, &[0x00, 0x3B]))]);
        assert!(update.session.apex_onboard);

        // Already onboard: OpenRGB's `SetMode` does nothing
        let again = run(Family::Apex, 0x1612, &update.session, mode("Onboard"));
        assert!(again.ops.is_empty());

        // Gen3: the init report of the constructor, then the new id
        let gen3 = Session {
            apex_quirk: ApexQuirk::Gen3,
            ..fresh()
        };
        let update = run(Family::Apex, 0x1642, &gen3, mode("Onboard"));
        assert_eq!(
            update.ops,
            vec![
                Op::Feature(report(65, &[0x00, 0x4B])),
                Op::Write(report(65, &[0x00, 0x41])),
            ]
        );

        // Back to Direct: Gen3 is initialised again before the colours
        let back = run(Family::Apex, 0x1642, &update.session, mode("Direct"));
        assert_eq!(back.ops.len(), 2);
        assert_eq!(bytes(&back.ops[0])[..2], [0, 0x4B]);
        assert_eq!(bytes(&back.ops[1])[..3], [0, 0x40, 112]);
        assert!(!back.session.apex_onboard);

        // Gen1 needs no initialisation
        let onboard = run(Family::Apex, 0x1612, &fresh(), mode("Onboard")).session;
        let back = run(Family::Apex, 0x1612, &onboard, mode("Direct"));
        assert_eq!(back.ops.len(), 1);

        // The Apex M750: OpenRGB's `SetMode` is empty
        let update = run(Family::ApexM, 0x0616, &fresh(), mode("Onboard"));
        assert!(update.ops.is_empty());
    }

    #[test]
    fn single_mode_devices_use_their_colour_path() {
        for (family, pid, name) in [
            (Family::Siberia, 0x1229, "Static"),
            (Family::Arctis5, 0x1250, "Direct"),
            (Family::QckMat, 0x150D, "Direct"),
            (Family::ApexOld, 0x1202, "Direct"),
            (Family::Aerox5, 0x1850, "Direct"),
            (Family::Apex, 0x1612, "Direct"),
            (Family::ApexM, 0x0616, "Direct"),
        ] {
            let values = layout_values(family);
            let colors = vec![COLOR; values.len()];
            let update = run(family, pid, &fresh(), mode(name));
            let direct = plan_direct(family, pid, &values, &colors, &fresh(), None, false);
            assert_eq!(update.ops, direct.ops, "{family:?}");
        }
    }

    #[test]
    fn unknown_modes_are_refused() {
        let modes = modes(Family::Siberia);
        let settings = modes[0].settings(&ModeChoice::new("Static"));
        let mut other = modes[0].clone();
        other.value = 9;
        assert!(plan_mode(
            Family::Siberia,
            0x1229,
            &[0],
            &[COLOR],
            &fresh(),
            &other,
            &settings
        )
        .is_none());
    }
}
