// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Wired Glorious Model O / D and Everest GT-100 (OpenRGB
//! `SinowealthController`, `RGBController_Sinowealth`).
//!
//! The mouse keeps its whole configuration (DPI, polling rate, lighting) in
//! feature report 4. Every change is read-modify-write, exactly like
//! OpenRGB's `SetMode`:
//!
//! 1. send `05 11 00 00 00 00` (feature report 5, "read configuration") on
//!    the command node; it must accept all 6 bytes;
//! 2. read feature report 4 (520 bytes) from the data node; at least 131
//!    bytes must come back;
//! 3. take the first 167 bytes of it, set byte 3 to 0x7B ("write"), byte 6
//!    to 0, byte 0x35 to the mode and the mode's parameters, and send the
//!    520-byte feature report 4 back on the data node;
//! 4. wait 50 ms (the configuration reads back as zeros from 0x2C onward
//!    right after a write).
//!
//! `set_colors` uses OpenRGB's "Custom" mode (value 0x02): byte 0x38 is the
//! brightness in the high nibble (bootrgb: 4, the highest level; OpenRGB
//! defaults to 2) and bytes 0x39..0x3B are the colour as R, B, G. OpenRGB
//! leaves bytes 167..519 of its stack buffer uninitialised; bootrgb sends
//! zeros there.
//!
//! # Modes
//!
//! The ten modes of `RGBController_Sinowealth`, all "automatic save". Each
//! one is a single configuration write as above (`SetMode`): byte 0x35 is
//! the mode, and the mode's own bytes get `brightness << 4 | speed`
//! (brightness 4 and speed 3 where the mode has no such parameter) and its
//! colours as R, B, G:
//!
//! | Mode | Value | Bytes |
//! |---|---|---|
//! | Custom | 0x02 | 0x38 brightness << 4, 0x39.. colour |
//! | Off | 0x00 | none |
//! | Rainbow | 0x01 | 0x36 level, 0x37 direction (1 up, 0 down) |
//! | Seemless Breathing | 0x03 | 0x3C level, 0x3D = 7, 0x3E.. seven colours |
//! | Tail | 0x04 | 0x53 level |
//! | Spectrum Cycle | 0x05 | 0x54 level |
//! | Rave | 0x07 | 0x74 level, 0x75.. two colours |
//! | Epilepsy | 0x08 | none |
//! | Wave | 0x09 | 0x7C level |
//! | Breathing | 0x0A | 0x7D level, 0x7E.. colour |
//!
//! OpenRGB's `DeviceUpdateLEDs` is `DeviceUpdateMode`, so "Custom" sends
//! the write once, with the first LED colour.

use std::thread;
use std::time::Duration;

use super::{color_at, mode_at, FeatureIo};
use crate::device::{Device, DeviceInfo, Rgb};
use crate::error::Error;
use crate::hid::HidDevice;
use crate::mode::{ColorMode, Direction, ModeFlags, ModeInfo, ModeSettings};

pub(super) const CONFIG_REPORT_ID: u8 = 0x04;
/// `SINOWEALTH_CONFIG_REPORT_SIZE`.
pub(super) const CONFIG_REPORT_SIZE: usize = 520;
/// `SINOWEALTH_CONFIG_SIZE`: the part of the configuration written back.
const CONFIG_SIZE: usize = 167;
/// `SINOWEALTH_CONFIG_SIZE_MIN`.
const CONFIG_SIZE_MIN: usize = 131;
/// The "read configuration" request (`GetProfile`).
pub(super) const CONFIG_REQUEST: [u8; 6] = [0x05, 0x11, 0x00, 0x00, 0x00, 0x00];

/// `GLORIOUS_MODE_*`.
const MODE_OFF: u8 = 0x00;
const MODE_RAINBOW: u8 = 0x01;
/// OpenRGB's "Custom" mode.
const MODE_STATIC: u8 = 0x02;
const MODE_SPECTRUM_BREATHING: u8 = 0x03;
const MODE_TAIL: u8 = 0x04;
const MODE_SPECTRUM_CYCLE: u8 = 0x05;
const MODE_RAVE: u8 = 0x07;
const MODE_EPILEPSY: u8 = 0x08;
const MODE_WAVE: u8 = 0x09;
const MODE_BREATHING: u8 = 0x0A;

/// `GLORIOUS_SPEED_*`.
const SPEED_SLOW: u32 = 0x01;
const SPEED_NORMAL: u32 = 0x02;
const SPEED_FAST: u32 = 0x03;
/// `GLORIOUS_BRIGHTNESS_*`.
const BRIGHTNESS_LOW: u32 = 0x01;
const BRIGHTNESS_NORMAL: u32 = 0x02;
const BRIGHTNESS_HIGH: u32 = 0x04;
/// `GLORIOUS_DIRECTION_*`.
const DIRECTION_DOWN: u8 = 0x00;
const DIRECTION_UP: u8 = 0x01;
const SETTLE_TIME: Duration = Duration::from_millis(50);

/// The parameters of one `SetMode` call.
#[derive(Clone, Copy, Debug)]
pub(super) struct ModeWrite<'a> {
    pub mode: u8,
    pub speed: u8,
    pub brightness: u8,
    pub direction: u8,
    /// The colour buffer OpenRGB passes (black where it is shorter).
    pub colors: &'a [Rgb],
}

impl ModeWrite<'_> {
    /// `brightness << 4 | speed`, the level byte of most modes.
    fn level(&self) -> u8 {
        ((self.brightness & 0x0F) << 4) | (self.speed & 0x0F)
    }

    /// Writes colour `index` as R, B, G at `offset`.
    fn put_color(&self, packet: &mut [u8], offset: usize, index: usize) {
        let color = color_at(self.colors, index);
        packet[offset..offset + 3].copy_from_slice(&[color.r, color.b, color.g]);
    }
}

/// The configuration write for `write` built on the configuration read
/// back from the mouse (OpenRGB `SetMode`).
pub(super) fn mode_config(config: &[u8], write: &ModeWrite) -> Vec<u8> {
    let mut packet = vec![0u8; CONFIG_REPORT_SIZE];
    let length = config.len().min(CONFIG_SIZE);
    packet[..length].copy_from_slice(&config[..length]);

    packet[0x00] = CONFIG_REPORT_ID;
    packet[0x03] = 0x7B;
    packet[0x06] = 0x00;
    packet[0x35] = write.mode;

    match write.mode {
        MODE_RAINBOW => {
            packet[0x36] = write.level();
            packet[0x37] = write.direction;
        }
        MODE_STATIC => {
            packet[0x38] = (write.brightness & 0x0F) << 4;
            write.put_color(&mut packet, 0x39, 0);
        }
        MODE_SPECTRUM_BREATHING => {
            packet[0x3C] = write.level();
            packet[0x3D] = 0x07;
            for index in 0..7 {
                write.put_color(&mut packet, 0x3E + 3 * index, index);
            }
        }
        MODE_TAIL => packet[0x53] = write.level(),
        MODE_SPECTRUM_CYCLE => packet[0x54] = write.level(),
        MODE_RAVE => {
            packet[0x74] = write.level();
            write.put_color(&mut packet, 0x75, 0);
            write.put_color(&mut packet, 0x78, 1);
        }
        MODE_WAVE => packet[0x7C] = write.level(),
        MODE_BREATHING => {
            packet[0x7D] = write.level();
            write.put_color(&mut packet, 0x7E, 0);
        }
        _ => {}
    }

    packet
}

/// The configuration write for a static colour (`set_colors`).
#[cfg(test)]
pub(super) fn static_config(config: &[u8], color: Rgb) -> Vec<u8> {
    mode_config(config, &static_write(&[color]))
}

fn static_write(colors: &[Rgb]) -> ModeWrite<'_> {
    ModeWrite {
        mode: MODE_STATIC,
        speed: SPEED_FAST as u8,
        brightness: BRIGHTNESS_HIGH as u8,
        direction: DIRECTION_DOWN,
        colors,
    }
}

/// Reads the configuration and writes it back changed by `write` (OpenRGB
/// `GetProfile` + `SetMode`). `command` is `None` when the command and data
/// collections are the same node.
pub(super) fn write_mode<I: FeatureIo>(
    data: &mut I,
    command: Option<&mut I>,
    write: &ModeWrite,
) -> Result<(), Error> {
    let sent = match command {
        Some(command) => command.send_feature(&CONFIG_REQUEST),
        None => data.send_feature(&CONFIG_REQUEST),
    }
    .map_err(|err| Error::io("Sinowealth mouse: configuration request", err))?;

    if sent != CONFIG_REQUEST.len() {
        return Err(Error::protocol(format!(
            "Sinowealth mouse: configuration request took {sent} of 6 bytes"
        )));
    }

    let mut config = vec![0u8; CONFIG_REPORT_SIZE];
    config[0] = CONFIG_REPORT_ID;
    let length = data
        .get_feature(&mut config)
        .map_err(|err| Error::io("Sinowealth mouse: reading the configuration", err))?;

    if length < CONFIG_SIZE_MIN {
        return Err(Error::protocol(format!(
            "Sinowealth mouse: configuration has {length} bytes, expected at least {CONFIG_SIZE_MIN}"
        )));
    }

    data.send_feature(&mode_config(&config, write))
        .map_err(|err| Error::io("Sinowealth mouse: writing the configuration", err))?;
    thread::sleep(SETTLE_TIME);
    Ok(())
}

/// `write_mode` with a static colour.
pub(super) fn write_static<I: FeatureIo>(
    data: &mut I,
    command: Option<&mut I>,
    color: Rgb,
) -> Result<(), Error> {
    write_mode(data, command, &static_write(&[color]))
}

/// The modes of `RGBController_Sinowealth`, in its order.
pub(super) fn mouse_modes() -> Vec<ModeInfo> {
    let save = ModeFlags::AUTOMATIC_SAVE;
    let speed = |mode: ModeInfo| mode.with_speed(SPEED_SLOW, SPEED_FAST, SPEED_NORMAL);
    let brightness =
        |mode: ModeInfo| mode.with_brightness(BRIGHTNESS_LOW, BRIGHTNESS_HIGH, BRIGHTNESS_NORMAL);
    let mode = |name: &str, value: u8| ModeInfo::new(name, u32::from(value)).with_flags(save);

    vec![
        brightness(mode("Custom", MODE_STATIC)).with_per_led_colors(),
        mode("Off", MODE_OFF),
        speed(mode("Rainbow", MODE_RAINBOW))
            .with_directions(ModeFlags::DIRECTION_UD, Direction::Up),
        speed(mode("Seemless Breathing", MODE_SPECTRUM_BREATHING)).with_mode_colors(
            7,
            7,
            &[Rgb::BLACK; 7],
        ),
        brightness(speed(mode("Tail", MODE_TAIL))),
        speed(mode("Spectrum Cycle", MODE_SPECTRUM_CYCLE)),
        brightness(speed(mode("Rave", MODE_RAVE))).with_mode_colors(2, 2, &[Rgb::BLACK; 2]),
        mode("Epilepsy", MODE_EPILEPSY),
        brightness(speed(mode("Wave", MODE_WAVE))),
        speed(mode("Breathing", MODE_BREATHING)).with_mode_colors(1, 1, &[Rgb::BLACK]),
    ]
}

/// OpenRGB `RGBController_Sinowealth::DeviceUpdateMode`: the `SetMode`
/// parameters of `mode` with `settings`; `colors` are the LED colours.
pub(super) fn mode_write<'a>(
    mode: &ModeInfo,
    settings: &'a ModeSettings,
    colors: &'a [Rgb],
) -> ModeWrite<'a> {
    let speed = if mode.has_speed() {
        settings.speed
    } else {
        SPEED_FAST
    };
    let brightness = if mode.has_brightness() {
        settings.brightness
    } else {
        BRIGHTNESS_HIGH
    };
    let direction = if mode.directions().is_empty() || settings.direction != Direction::Up {
        DIRECTION_DOWN
    } else {
        DIRECTION_UP
    };
    let colors: &[Rgb] = match settings.color_mode {
        ColorMode::None => &[],
        ColorMode::PerLed => colors,
        ColorMode::ModeSpecific | ColorMode::Random => &settings.colors,
    };

    ModeWrite {
        mode: mode.value as u8,
        speed: speed as u8,
        brightness: brightness as u8,
        direction,
        colors,
    }
}

pub(super) struct SinowealthMouse {
    info: DeviceInfo,
    data: HidDevice,
    command: Option<HidDevice>,
}

impl SinowealthMouse {
    pub(super) fn new(info: DeviceInfo, data: HidDevice, command: Option<HidDevice>) -> Self {
        SinowealthMouse {
            info,
            data,
            command,
        }
    }
}

impl Device for SinowealthMouse {
    fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn set_colors(&mut self, colors: &[Rgb]) -> Result<(), Error> {
        let color = colors.first().copied().unwrap_or(Rgb::BLACK);
        write_static(&mut self.data, self.command.as_mut(), color)
    }

    fn modes(&self) -> Vec<ModeInfo> {
        mouse_modes()
    }

    fn set_mode(
        &mut self,
        index: usize,
        settings: &ModeSettings,
        colors: &[Rgb],
    ) -> Result<(), Error> {
        let mode = mode_at(mouse_modes(), index, &self.info.name)?;
        let write = mode_write(&mode, settings, colors);
        write_mode(&mut self.data, self.command.as_mut(), &write)
    }
}

#[cfg(test)]
mod tests {
    use super::super::fake::FakeIo;
    use super::*;
    use crate::mode::{check_modes, ModeChoice};

    fn stored_config() -> Vec<u8> {
        (0..CONFIG_REPORT_SIZE).map(|i| (i % 251) as u8).collect()
    }

    #[test]
    fn static_packet_layout() {
        let packet = static_config(&stored_config(), Rgb::new(0x11, 0x22, 0x33));

        assert_eq!(packet.len(), 520);
        assert_eq!(packet[0], 0x04);
        assert_eq!(packet[3], 0x7B);
        assert_eq!(packet[6], 0x00);
        assert_eq!(packet[0x35], 0x02);
        assert_eq!(packet[0x38], 0x40);
        // R, B, G
        assert_eq!(&packet[0x39..0x3C], &[0x11, 0x33, 0x22]);
        // Untouched configuration bytes are kept up to 167, zero after
        assert_eq!(packet[0x10], 0x10);
        assert_eq!(packet[166], 166);
        assert!(packet[167..].iter().all(|&byte| byte == 0));
    }

    #[test]
    fn read_modify_write_sequence() {
        let mut data = FakeIo::answering(0x04, stored_config());
        let mut command = FakeIo::default();
        write_static(&mut data, Some(&mut command), Rgb::new(1, 2, 3)).unwrap();

        assert_eq!(command.sent, [CONFIG_REQUEST.to_vec()]);
        assert_eq!(data.reads, 1);
        assert_eq!(data.sent.len(), 1);
        assert_eq!(&data.sent[0][0x39..0x3C], &[1, 3, 2]);
    }

    #[test]
    fn mode_list_is_consistent() {
        let modes = mouse_modes();
        assert!(check_modes(&modes).is_empty(), "{:?}", check_modes(&modes));
        let names: Vec<&str> = modes.iter().map(|mode| mode.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Custom",
                "Off",
                "Rainbow",
                "Seemless Breathing",
                "Tail",
                "Spectrum Cycle",
                "Rave",
                "Epilepsy",
                "Wave",
                "Breathing"
            ]
        );
        assert!(modes.iter().all(ModeInfo::saves_automatically));
        assert_eq!(modes[0].defaults.brightness, 2);
        assert_eq!(modes[2].defaults.direction, Direction::Up);
    }

    /// The packet `set_mode` writes for mode `index` with `settings`.
    fn mode_packet(index: usize, settings: &ModeSettings, colors: &[Rgb]) -> Vec<u8> {
        let mode = &mouse_modes()[index];
        let mut data = FakeIo::answering(0x04, vec![0u8; CONFIG_REPORT_SIZE]);
        write_mode(&mut data, None, &mode_write(mode, settings, colors)).unwrap();
        assert_eq!(data.sent[0], CONFIG_REQUEST);
        data.sent[1].clone()
    }

    #[test]
    fn custom_mode_uses_brightness_and_led_colour() {
        let mode = &mouse_modes()[0];
        let settings = mode.settings(&ModeChoice {
            brightness: Some(1),
            ..ModeChoice::new("Custom")
        });
        let packet = mode_packet(0, &settings, &[Rgb::new(0x11, 0x22, 0x33)]);
        assert_eq!(packet[0x35], 0x02);
        assert_eq!(&packet[0x38..0x3C], &[0x10, 0x11, 0x33, 0x22]);
    }

    #[test]
    fn rainbow_speed_and_direction() {
        let mode = &mouse_modes()[2];
        let up = mode.settings(&ModeChoice {
            speed: Some(1),
            ..ModeChoice::new("Rainbow")
        });
        let packet = mode_packet(2, &up, &[]);
        // No brightness: OpenRGB uses GLORIOUS_BRIGHTNESS_HIGH
        assert_eq!(&packet[0x35..0x38], &[0x01, 0x41, 0x01]);

        let down = mode.settings(&ModeChoice {
            direction: Some(Direction::Down),
            ..ModeChoice::new("Rainbow")
        });
        assert_eq!(&mode_packet(2, &down, &[])[0x36..0x38], &[0x42, 0x00]);
    }

    #[test]
    fn mode_colours_brightness_and_speed() {
        let red = Rgb::new(0xFF, 0x01, 0x02);
        let blue = Rgb::new(0x03, 0x04, 0xFF);

        let rave = &mouse_modes()[6];
        let settings = rave.settings(&ModeChoice {
            speed: Some(3),
            brightness: Some(4),
            colors: Some(vec![red, blue]),
            ..ModeChoice::new("Rave")
        });
        let packet = mode_packet(6, &settings, &[]);
        assert_eq!(packet[0x35], 0x07);
        assert_eq!(
            &packet[0x74..0x7B],
            &[0x43, 0xFF, 0x02, 0x01, 0x03, 0xFF, 0x04]
        );

        let spectrum = &mouse_modes()[3];
        let colors: Vec<Rgb> = (1..=7).map(|i| Rgb::new(i, 0x10 + i, 0x20 + i)).collect();
        let settings = spectrum.settings(&ModeChoice {
            colors: Some(colors),
            ..ModeChoice::new("Seemless Breathing")
        });
        let packet = mode_packet(3, &settings, &[]);
        assert_eq!(&packet[0x3C..0x41], &[0x42, 0x07, 0x01, 0x21, 0x11]);
        assert_eq!(&packet[0x50..0x53], &[0x07, 0x27, 0x17]);

        let breathing = &mouse_modes()[9];
        let settings = breathing.settings(&ModeChoice::new("Breathing"));
        assert_eq!(
            &mode_packet(9, &settings, &[])[0x7D..0x81],
            &[0x42, 0, 0, 0]
        );
    }

    #[test]
    fn modes_without_bytes_only_set_the_mode() {
        let off = &mouse_modes()[1];
        let packet = mode_packet(1, &off.settings(&ModeChoice::new("Off")), &[]);
        assert_eq!(packet[0x35], 0x00);
        assert!(packet[0x36..CONFIG_SIZE].iter().all(|&byte| byte == 0));

        let wave = &mouse_modes()[8];
        let packet = mode_packet(8, &wave.settings(&ModeChoice::new("Wave")), &[]);
        assert_eq!((packet[0x35], packet[0x7C]), (0x09, 0x22));
    }

    #[test]
    fn set_colors_after_mode_matches_a_fresh_device() {
        // `set_colors` is a read-modify-write of the stored configuration
        // that always writes the Custom mode byte, so an effect left by
        // `set_mode` is replaced whatever the process has done before. The
        // fake answers the same configuration every time; the device is
        // the only place the effect byte lives.
        let color = Rgb::new(0x11, 0x22, 0x33);
        let mut fresh = FakeIo::answering(0x04, stored_config());

        write_static(&mut fresh, None, color).unwrap();

        for mode in mouse_modes().iter().skip(1) {
            let mut io = FakeIo::answering(0x04, stored_config());
            let settings = mode.settings(&ModeChoice::new(&mode.name));

            write_mode(&mut io, None, &mode_write(mode, &settings, &[color])).unwrap();
            let before = io.sent.len();
            write_static(&mut io, None, color).unwrap();

            assert_eq!(io.sent[before..], fresh.sent[..], "{}", mode.name);
            assert_eq!(io.sent[before + 1][0x35], MODE_STATIC, "{}", mode.name);
        }
    }

    #[test]
    fn short_configuration_is_not_written_back() {
        let mut data = FakeIo::answering(0x04, vec![0x04; 64]);
        assert!(write_static(&mut data, None, Rgb::WHITE).is_err());
        // Only the request went out
        assert_eq!(data.sent, [CONFIG_REQUEST.to_vec()]);
    }
}
