// SPDX-License-Identifier: GPL-2.0-or-later
//
//! Small widget helpers: colour conversion, colour buttons, LED swatches.

use std::cell::Cell;
use std::rc::Rc;

use adw::prelude::*;
use bootrgb_core::Rgb;
use gtk::gdk;

use crate::strings;

pub fn to_rgba(color: Rgb) -> gdk::RGBA {
    gdk::RGBA::new(
        f32::from(color.r) / 255.0,
        f32::from(color.g) / 255.0,
        f32::from(color.b) / 255.0,
        1.0,
    )
}

pub fn from_rgba(rgba: &gdk::RGBA) -> Rgb {
    let channel = |value: f32| (value.clamp(0.0, 1.0) * 255.0).round() as u8;
    Rgb::new(
        channel(rgba.red()),
        channel(rgba.green()),
        channel(rgba.blue()),
    )
}

pub fn color_dialog(title: &str) -> gtk::ColorDialog {
    let dialog = gtk::ColorDialog::new();
    dialog.set_title(title);
    dialog.set_with_alpha(false);
    dialog.set_modal(true);
    dialog
}

/// A colour button that reports user changes only (not programmatic ones
/// made while `updating` is set).
pub fn color_button(
    updating: &Rc<Cell<bool>>,
    on_change: impl Fn(Rgb) + 'static,
) -> gtk::ColorDialogButton {
    let button = gtk::ColorDialogButton::new(Some(color_dialog(strings::CHOOSE_COLOUR)));
    button.set_valign(gtk::Align::Center);

    let updating = updating.clone();
    button.connect_rgba_notify(move |button| {
        if !updating.get() {
            on_change(from_rgba(&button.rgba()));
        }
    });

    button
}

/// Sets a colour button without reporting a change.
pub fn set_button_color(button: &gtk::ColorDialogButton, color: Rgb) {
    if from_rgba(&button.rgba()) != color {
        button.set_rgba(&to_rgba(color));
    }
}

/// A 0-100 % slider.
pub fn brightness_scale(updating: &Rc<Cell<bool>>, on_change: impl Fn(u8) + 'static) -> gtk::Scale {
    let scale = gtk::Scale::with_range(gtk::Orientation::Horizontal, 0.0, 100.0, 1.0);
    scale.set_hexpand(true);
    scale.set_valign(gtk::Align::Center);
    scale.set_width_request(180);
    scale.set_draw_value(true);
    scale.set_value_pos(gtk::PositionType::Right);
    scale.set_round_digits(0);
    scale.set_format_value_func(|_, value| strings::brightness_value(value.round() as u8));
    scale.update_property(&[gtk::accessible::Property::Label(strings::BRIGHTNESS)]);

    let updating = updating.clone();
    scale.connect_value_changed(move |scale| {
        if !updating.get() {
            on_change(scale.value().round().clamp(0.0, 100.0) as u8);
        }
    });

    scale
}

/// A clickable square showing one LED colour.
pub struct Swatch {
    pub button: gtk::Button,
    area: gtk::DrawingArea,
    color: Rc<Cell<Rgb>>,
    index: usize,
    /// The driver's name for the LED, such as a key name.
    name: Option<String>,
}

impl Swatch {
    /// `index` is the LED number within its zone and `name` the driver's
    /// name for it; both are shown in the tooltip.
    pub fn new(index: usize, name: Option<String>, color: Rgb) -> Swatch {
        let color = Rc::new(Cell::new(color));
        let area = gtk::DrawingArea::new();
        area.set_content_width(22);
        area.set_content_height(22);

        let shown = color.clone();
        area.set_draw_func(move |_, cr, width, height| {
            let color = shown.get();
            let (width, height) = (f64::from(width), f64::from(height));
            let radius = 4.0;

            cr.new_sub_path();
            cr.arc(width - radius, radius, radius, -90f64.to_radians(), 0.0);
            cr.arc(
                width - radius,
                height - radius,
                radius,
                0.0,
                90f64.to_radians(),
            );
            cr.arc(
                radius,
                height - radius,
                radius,
                90f64.to_radians(),
                180f64.to_radians(),
            );
            cr.arc(
                radius,
                radius,
                radius,
                180f64.to_radians(),
                270f64.to_radians(),
            );
            cr.close_path();
            cr.set_source_rgb(
                f64::from(color.r) / 255.0,
                f64::from(color.g) / 255.0,
                f64::from(color.b) / 255.0,
            );
            let _ = cr.fill_preserve();
            cr.set_source_rgba(0.5, 0.5, 0.5, 0.6);
            cr.set_line_width(1.0);
            let _ = cr.stroke();
        });

        let button = gtk::Button::builder()
            .child(&area)
            .css_classes(["flat", "bootrgb-swatch"])
            .build();

        let swatch = Swatch {
            button,
            area,
            color,
            index,
            name,
        };
        swatch.update_tooltip();
        swatch
    }

    /// The colour cell, for click handlers that need the current colour.
    pub fn shared_color(&self) -> Rc<Cell<Rgb>> {
        self.color.clone()
    }

    pub fn set_color(&self, color: Rgb) {
        if self.color.get() != color {
            self.color.set(color);
            self.area.queue_draw();
            self.update_tooltip();
        }
    }

    fn update_tooltip(&self) {
        let text = strings::led_tooltip(
            self.index,
            self.name.as_deref(),
            &self.color.get().to_string(),
        );
        self.button.set_tooltip_text(Some(&text));
        self.button
            .update_property(&[gtk::accessible::Property::Label(&text)]);
    }
}

/// Runs `f` with `updating` set, so widget signals are ignored.
pub fn quietly(updating: &Cell<bool>, f: impl FnOnce()) {
    let previous = updating.replace(true);
    f();
    updating.set(previous);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rgba_round_trip() {
        for color in [Rgb::BLACK, Rgb::WHITE, Rgb::new(1, 128, 254)] {
            assert_eq!(from_rgba(&to_rgba(color)), color);
        }
    }
}
