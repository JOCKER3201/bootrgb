// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Genesis Xenon 200 (OpenRGB `GenesisXenon200Controller`,
//! `RGBController_GenesisXenon200`).
//!
//! OpenRGB gives this mouse no LEDs, only modes with a colour; bootrgb
//! shows one LED. Every change is the controller's `SaveMode`, the only
//! write it has (`DeviceUpdateMode` calls it; `DeviceSaveMode` is empty):
//! read feature report 4 (154 bytes) from the data node, set byte 0x5D to
//! the mode, byte 0x60 to the mode value and bytes 0x61..0x63 to R, G, B,
//! send it back, then read feature report 8 (9 bytes) from the command node
//! and send the same bytes back to it (the device applies the new
//! configuration on that echo; it keeps the configuration itself, OpenRGB
//! marks every mode "automatic save").
//!
//! `set_colors` uses "Static" (0x18) with the highest brightness value 0xA1
//! (OpenRGB's default is 0x51), and "Off" (0x11, value 0, colour 0) for
//! black. Stricter than OpenRGB: a failed read stops the write instead of
//! sending a buffer that was never filled.
//!
//! # Modes
//!
//! OpenRGB's four modes, all "automatic save": Static (brightness 0..2 ->
//! value 0x11, 0x51, 0xA1), Breathing (speed 0..2 -> 0x51, 0x31, 0x11),
//! Spectrum Cycle (speed 0..2 -> 0xC1, 0x81, 0x41) and Off (value 0). The
//! colour is the mode's own colour, black for modes without one.

use super::{color_at, mode_at, FeatureIo};
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::hid::HidDevice;
use crate::mode::{ColorMode, ModeFlags, ModeInfo, ModeSettings};

pub(super) const CONFIG_REPORT_ID: u8 = 0x04;
pub(super) const CONFIG_REPORT_SIZE: usize = 154;
pub(super) const APPLY_REPORT_ID: u8 = 0x08;
pub(super) const APPLY_REPORT_SIZE: usize = 9;

/// `GENESIS_XENON_200_MODE_*`.
const MODE_STATIC: u8 = 0x18;
const MODE_BREATHING: u8 = 0x12;
const MODE_SPECTRUM_CYCLE: u8 = 0x14;
const MODE_OFF: u8 = 0x11;
/// `GENESIS_XENON_200_STATIC_BRIGHTESS_VALUES`.
const STATIC_BRIGHTNESS_VALUES: [u8; 3] = [0x11, 0x51, 0xA1];
/// `GENESIS_XENON_200_BREATHING_SPEED_VALUES`.
const BREATHING_SPEED_VALUES: [u8; 3] = [0x51, 0x31, 0x11];
/// `GENESIS_XENON_200_SPECTRUM_CYCLE_SPEED_VALUES`.
const SPECTRUM_CYCLE_SPEED_VALUES: [u8; 3] = [0xC1, 0x81, 0x41];

/// The configuration with byte 0x5D = `mode`, 0x60 = `value` and `color`.
pub(super) fn mode_config(config: &[u8], mode: u8, value: u8, color: Rgb) -> Vec<u8> {
    let mut packet = vec![0u8; CONFIG_REPORT_SIZE];
    let length = config.len().min(CONFIG_REPORT_SIZE);
    packet[..length].copy_from_slice(&config[..length]);
    packet[0] = CONFIG_REPORT_ID;
    packet[0x5D] = mode;
    packet[0x60] = value;
    packet[0x61] = color.r;
    packet[0x62] = color.g;
    packet[0x63] = color.b;
    packet
}

/// The configuration with `color` in Static mode (black selects Off).
#[cfg(test)]
pub(super) fn static_config(config: &[u8], color: Rgb) -> Vec<u8> {
    if color == Rgb::BLACK {
        mode_config(config, MODE_OFF, 0, Rgb::BLACK)
    } else {
        mode_config(config, MODE_STATIC, STATIC_BRIGHTNESS_VALUES[2], color)
    }
}

/// OpenRGB `SaveMode` with `mode`, `value` and `color`. `command` is `None`
/// when both reports live on the data node.
pub(super) fn write_mode<I: FeatureIo>(
    data: &mut I,
    command: Option<&mut I>,
    mode: u8,
    value: u8,
    color: Rgb,
) -> Result<(), Error> {
    let mut config = vec![0u8; CONFIG_REPORT_SIZE];
    config[0] = CONFIG_REPORT_ID;
    data.get_feature(&mut config)
        .map_err(|err| Error::io("Genesis Xenon 200: reading the configuration", err))?;
    data.send_feature(&mode_config(&config, mode, value, color))
        .map_err(|err| Error::io("Genesis Xenon 200: writing the configuration", err))?;

    let command = match command {
        Some(command) => command,
        None => data,
    };
    let mut apply = [0u8; APPLY_REPORT_SIZE];
    apply[0] = APPLY_REPORT_ID;
    command
        .get_feature(&mut apply)
        .map_err(|err| Error::io("Genesis Xenon 200: reading report 8", err))?;
    command
        .send_feature(&apply)
        .map_err(|err| Error::io("Genesis Xenon 200: writing report 8", err))?;
    Ok(())
}

/// `write_mode` for a static colour (black selects Off).
pub(super) fn write_static<I: FeatureIo>(
    data: &mut I,
    command: Option<&mut I>,
    color: Rgb,
) -> Result<(), Error> {
    if color == Rgb::BLACK {
        write_mode(data, command, MODE_OFF, 0, Rgb::BLACK)
    } else {
        write_mode(
            data,
            command,
            MODE_STATIC,
            STATIC_BRIGHTNESS_VALUES[2],
            color,
        )
    }
}

/// The modes of `RGBController_GenesisXenon200`, in its order.
pub(super) fn xenon_modes() -> Vec<ModeInfo> {
    let mode = |name: &str, value: u8| {
        ModeInfo::new(name, u32::from(value)).with_flags(ModeFlags::AUTOMATIC_SAVE)
    };

    vec![
        mode("Static", MODE_STATIC)
            .with_brightness(0, 2, 1)
            .with_mode_colors(1, 1, &[Rgb::BLACK]),
        mode("Breathing", MODE_BREATHING)
            .with_speed(0, 2, 1)
            .with_mode_colors(1, 1, &[Rgb::BLACK]),
        mode("Spectrum Cycle", MODE_SPECTRUM_CYCLE).with_speed(0, 2, 1),
        mode("Off", MODE_OFF),
    ]
}

/// OpenRGB `RGBController_GenesisXenon200::DeviceUpdateMode`: the mode
/// value and colour `SaveMode` gets for `mode` with `settings`.
pub(super) fn mode_value(mode: &ModeInfo, settings: &ModeSettings) -> (u8, Rgb) {
    let color = if settings.color_mode == ColorMode::ModeSpecific {
        color_at(&settings.colors, 0)
    } else {
        Rgb::BLACK
    };
    let level = |table: &[u8; 3], index: u32| table[(index as usize).min(table.len() - 1)];
    let value = match mode.value as u8 {
        MODE_STATIC => level(&STATIC_BRIGHTNESS_VALUES, settings.brightness),
        MODE_BREATHING => level(&BREATHING_SPEED_VALUES, settings.speed),
        MODE_SPECTRUM_CYCLE => level(&SPECTRUM_CYCLE_SPEED_VALUES, settings.speed),
        _ => 0,
    };
    (value, color)
}

pub(super) struct GenesisXenon200 {
    info: DeviceInfo,
    data: HidDevice,
    command: Option<HidDevice>,
}

impl GenesisXenon200 {
    pub(super) fn new(info: DeviceInfo, data: HidDevice, command: Option<HidDevice>) -> Self {
        GenesisXenon200 {
            info,
            data,
            command,
        }
    }
}

impl Device for GenesisXenon200 {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);
        write_static(&mut self.data, self.command.as_mut(), color)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        xenon_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        _colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_at(xenon_modes(), index, &self.info.name)?;
        let (value, color) = mode_value(&mode, settings);
        write_mode(
            &mut self.data,
            self.command.as_mut(),
            mode.value as u8,
            value,
            color,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::super::fake::FakeIo;
    use super::*;
    use crate::mode::{check_modes, ModeChoice};

    #[test]
    fn static_and_off_layout() {
        let config = vec![0x55; CONFIG_REPORT_SIZE];
        let packet = static_config(&config, Rgb::new(1, 2, 3));

        assert_eq!(packet.len(), 154);
        assert_eq!(packet[0], 0x04);
        assert_eq!(packet[0x5D], 0x18);
        assert_eq!(packet[0x5E], 0x55);
        assert_eq!(&packet[0x60..0x64], &[0xA1, 1, 2, 3]);

        let off = static_config(&config, Rgb::BLACK);
        assert_eq!(off[0x5D], 0x11);
        assert_eq!(&off[0x60..0x64], &[0, 0, 0, 0]);
    }

    #[test]
    fn echoes_report_8_on_the_command_node() {
        let mut data = FakeIo::answering(0x04, vec![0x04; 154]);
        let mut command = FakeIo::answering(0x08, vec![0x08, 1, 2, 3, 4, 5, 6, 7, 8]);
        write_static(&mut data, Some(&mut command), Rgb::WHITE).unwrap();

        assert_eq!(data.sent.len(), 1);
        assert_eq!(command.sent, [vec![0x08, 1, 2, 3, 4, 5, 6, 7, 8]]);
    }

    #[test]
    fn mode_list_is_consistent() {
        let modes = xenon_modes();
        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(names, ["Static", "Breathing", "Spectrum Cycle", "Off"]);
        assert!(modes.iter().all(ModeInfo::saves_automatically));
    }

    /// The configuration write and report-8 echo of mode `index`.
    fn written(index: usize, choice: ModeChoice) -> Vec<u8> {
        let mode = &xenon_modes()[index];
        let (value, color) = mode_value(mode, &mode.settings(&choice));
        let mut data = FakeIo::answering(0x04, vec![0x55; 154]);
        let mut command = FakeIo::answering(0x08, vec![0x08; 9]);
        write_mode(
            &mut data,
            Some(&mut command),
            mode.value as u8,
            value,
            color,
        )
        .unwrap();
        assert_eq!(command.sent, [vec![0x08; 9]]);
        data.sent.pop().unwrap()
    }

    #[test]
    fn set_colors_after_mode_matches_a_fresh_device() {
        // Same shape as the mouse: every write is a read-modify-write that
        // names its mode, so the colours replace an effect
        let color = Rgb::new(1, 2, 3);
        let mut fresh_data = FakeIo::answering(0x04, vec![0x55; 154]);
        let mut fresh_command = FakeIo::answering(0x08, vec![0x08; 9]);

        write_static(&mut fresh_data, Some(&mut fresh_command), color).unwrap();

        for mode in xenon_modes().iter().filter(|mode| mode.name != "Static") {
            let mut data = FakeIo::answering(0x04, vec![0x55; 154]);
            let mut command = FakeIo::answering(0x08, vec![0x08; 9]);
            let settings = mode.settings(&ModeChoice::new(&mode.name));
            let (value, mode_color) = mode_value(mode, &settings);

            write_mode(
                &mut data,
                Some(&mut command),
                mode.value as u8,
                value,
                mode_color,
            )
            .unwrap();
            let before = (data.sent.len(), command.sent.len());
            write_static(&mut data, Some(&mut command), color).unwrap();

            assert_eq!(data.sent[before.0..], fresh_data.sent[..], "{}", mode.name);
            assert_eq!(
                command.sent[before.1..],
                fresh_command.sent[..],
                "{}",
                mode.name
            );
            assert_eq!(data.sent[before.0][0x5D], 0x18, "{}", mode.name);
        }
    }

    #[test]
    fn brightness_speed_and_colour() {
        let static_mode = written(
            0,
            ModeChoice {
                brightness: Some(0),
                colors: Some(vec![Rgb::new(1, 2, 3)]),
                ..ModeChoice::new("Static")
            },
        );
        assert_eq!(static_mode[0x5D], 0x18);
        assert_eq!(&static_mode[0x60..0x64], &[0x11, 1, 2, 3]);

        let breathing = written(
            1,
            ModeChoice {
                speed: Some(2),
                colors: Some(vec![Rgb::new(4, 5, 6)]),
                ..ModeChoice::new("Breathing")
            },
        );
        assert_eq!(breathing[0x5D], 0x12);
        assert_eq!(&breathing[0x60..0x64], &[0x11, 4, 5, 6]);

        let spectrum = written(2, ModeChoice::new("Spectrum Cycle"));
        assert_eq!(spectrum[0x5D], 0x14);
        assert_eq!(&spectrum[0x60..0x64], &[0x81, 0, 0, 0]);

        let off = written(3, ModeChoice::new("Off"));
        assert_eq!(off, static_config(&[0x55; 154], Rgb::BLACK));
    }
}
