// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The effect editor: a dropdown with the lighting modes of a device or zone
//! and the controls of the chosen mode (speed, brightness, direction,
//! colour source and the mode's own colours). It shows only what the mode
//! offers.

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use adw::prelude::*;
use bootrgb_core::mode::find_mode;
use bootrgb_core::{ColorMode, Direction, ModeChoice, ModeInfo};

use crate::model::{
    mode_color_limits, position_to_value, range_steps, value_to_position, ModeEdit,
};
use crate::strings;
use crate::ui::widgets::{self, quietly};

pub type EditSink = Rc<dyn Fn(ModeEdit)>;

pub struct EffectEditor {
    modes: Vec<ModeInfo>,
    updating: Rc<Cell<bool>>,
    sink: EditSink,
    /// The first entry: "Colours (default)" or "Follow device".
    none_subtitle: &'static str,
    combo: adw::ComboRow,
    speed_row: adw::ActionRow,
    speed: gtk::Scale,
    brightness_row: adw::ActionRow,
    brightness: gtk::Scale,
    direction_row: adw::ComboRow,
    color_mode_row: adw::ComboRow,
    colors_row: adw::ActionRow,
    colors_box: gtk::Box,
    add_button: gtk::Button,
    remove_button: gtk::Button,
    color_buttons: RefCell<Vec<gtk::ColorDialogButton>>,
    /// The mode whose ranges and lists the controls show.
    shown: Cell<Option<usize>>,
    speed_range: Rc<Cell<(u32, u32)>>,
    brightness_range: Rc<Cell<(u32, u32)>>,
    directions: Rc<RefCell<Vec<Direction>>>,
    color_modes: Rc<RefCell<Vec<ColorMode>>>,
}

/// A slider over the steps of a range; reports positions.
fn step_scale(
    updating: &Rc<Cell<bool>>,
    label: &str,
    on_change: impl Fn(u32) + 'static,
) -> gtk::Scale {
    let scale = gtk::Scale::with_range(gtk::Orientation::Horizontal, 0.0, 1.0, 1.0);
    scale.set_hexpand(true);
    scale.set_valign(gtk::Align::Center);
    scale.set_width_request(180);
    scale.set_round_digits(0);
    scale.update_property(&[gtk::accessible::Property::Label(label)]);

    let updating = updating.clone();
    scale.connect_value_changed(move |scale| {
        if !updating.get() {
            on_change(scale.value().round().max(0.0) as u32);
        }
    });

    scale
}

fn set_scale(scale: &gtk::Scale, steps: u32, position: u32) {
    let upper = f64::from(steps.max(1));
    let adjustment = scale.adjustment();
    if adjustment.upper() != upper {
        scale.set_range(0.0, upper);
    }
    if scale.value().round() as u32 != position {
        scale.set_value(f64::from(position));
    }
}

fn select(row: &adw::ComboRow, position: Option<usize>) {
    let position = position.map_or(gtk::INVALID_LIST_POSITION, |position| position as u32);
    if row.selected() != position {
        row.set_selected(position);
    }
}

impl EffectEditor {
    /// `none_label` names the first entry, which stands for "no mode".
    pub fn new(
        modes: Vec<ModeInfo>,
        none_label: &str,
        none_subtitle: &'static str,
        updating: &Rc<Cell<bool>>,
        sink: EditSink,
    ) -> EffectEditor {
        let mut labels: Vec<&str> = vec![none_label];
        labels.extend(modes.iter().map(|mode| mode.name.as_str()));

        let combo = adw::ComboRow::builder()
            .title(strings::EFFECT)
            .subtitle(none_subtitle)
            .model(&gtk::StringList::new(&labels))
            .build();
        {
            let (sink, updating) = (sink.clone(), updating.clone());
            combo.connect_selected_notify(move |row| {
                let position = row.selected();
                if updating.get() || position == gtk::INVALID_LIST_POSITION {
                    return;
                }
                let index = (position as usize).checked_sub(1);
                sink(ModeEdit::Select(index));
            });
        }

        // Speed: Slow on the left, Fast on the right, whatever the order of
        // the driver's range.
        let speed_range = Rc::new(Cell::new((0, 0)));
        let speed = {
            let (sink, range) = (sink.clone(), speed_range.clone());
            step_scale(updating, strings::EFFECT_SPEED, move |position| {
                let (min, max) = range.get();
                sink(ModeEdit::Speed(position_to_value(min, max, position)));
            })
        };
        speed.set_draw_value(false);
        let speed_box = gtk::Box::new(gtk::Orientation::Horizontal, 6);
        speed_box.append(
            &gtk::Label::builder()
                .label(strings::EFFECT_SLOW)
                .css_classes(["dim-label", "caption"])
                .build(),
        );
        speed_box.append(&speed);
        speed_box.append(
            &gtk::Label::builder()
                .label(strings::EFFECT_FAST)
                .css_classes(["dim-label", "caption"])
                .build(),
        );
        let speed_row = adw::ActionRow::builder()
            .title(strings::EFFECT_SPEED)
            .build();
        speed_row.add_suffix(&speed_box);

        let brightness_range = Rc::new(Cell::new((0, 0)));
        let brightness = {
            let (sink, range) = (sink.clone(), brightness_range.clone());
            step_scale(updating, strings::EFFECT_BRIGHTNESS, move |position| {
                let (min, max) = range.get();
                sink(ModeEdit::Brightness(position_to_value(min, max, position)));
            })
        };
        brightness.set_draw_value(true);
        brightness.set_value_pos(gtk::PositionType::Right);
        {
            let range = brightness_range.clone();
            brightness.set_format_value_func(move |_, value| {
                let (min, max) = range.get();
                let steps = f64::from(range_steps(min, max).max(1));
                strings::brightness_value((value.max(0.0) * 100.0 / steps).round().min(100.0) as u8)
            });
        }
        let brightness_row = adw::ActionRow::builder()
            .title(strings::EFFECT_BRIGHTNESS)
            .build();
        brightness_row.add_suffix(&brightness);

        let directions = Rc::new(RefCell::new(Vec::new()));
        let direction_row = adw::ComboRow::builder()
            .title(strings::EFFECT_DIRECTION)
            .build();
        {
            let (sink, updating, directions) = (sink.clone(), updating.clone(), directions.clone());
            direction_row.connect_selected_notify(move |row| {
                if updating.get() {
                    return;
                }
                let direction = directions.borrow().get(row.selected() as usize).copied();
                if let Some(direction) = direction {
                    sink(ModeEdit::Direction(direction));
                }
            });
        }

        let color_modes = Rc::new(RefCell::new(Vec::new()));
        let color_mode_row = adw::ComboRow::builder()
            .title(strings::EFFECT_COLOUR_MODE)
            .build();
        {
            let (sink, updating, color_modes) =
                (sink.clone(), updating.clone(), color_modes.clone());
            color_mode_row.connect_selected_notify(move |row| {
                if updating.get() {
                    return;
                }
                let color_mode = color_modes.borrow().get(row.selected() as usize).copied();
                if let Some(color_mode) = color_mode {
                    sink(ModeEdit::ColorMode(color_mode));
                }
            });
        }

        let colors_box = gtk::Box::new(gtk::Orientation::Horizontal, 4);
        colors_box.set_valign(gtk::Align::Center);
        let add_button = gtk::Button::builder()
            .icon_name("list-add-symbolic")
            .tooltip_text(strings::EFFECT_ADD_COLOUR)
            .valign(gtk::Align::Center)
            .css_classes(["flat"])
            .build();
        let remove_button = gtk::Button::builder()
            .icon_name("list-remove-symbolic")
            .tooltip_text(strings::EFFECT_REMOVE_COLOUR)
            .valign(gtk::Align::Center)
            .css_classes(["flat"])
            .build();
        {
            let sink = sink.clone();
            add_button.connect_clicked(move |_| sink(ModeEdit::AddColor));
        }
        {
            let sink = sink.clone();
            remove_button.connect_clicked(move |_| sink(ModeEdit::RemoveColor));
        }
        let colors_row = adw::ActionRow::builder()
            .title(strings::EFFECT_COLOURS)
            .build();
        colors_row.add_suffix(&colors_box);
        colors_row.add_suffix(&remove_button);
        colors_row.add_suffix(&add_button);

        EffectEditor {
            modes,
            updating: updating.clone(),
            sink,
            none_subtitle,
            combo,
            speed_row,
            speed,
            brightness_row,
            brightness,
            direction_row,
            color_mode_row,
            colors_row,
            colors_box,
            add_button,
            remove_button,
            color_buttons: RefCell::new(Vec::new()),
            shown: Cell::new(None),
            speed_range,
            brightness_range,
            directions,
            color_modes,
        }
    }

    /// The rows, in order, for a preferences group or an expander row.
    pub fn rows(&self) -> [gtk::Widget; 6] {
        [
            self.combo.clone().upcast(),
            self.speed_row.clone().upcast(),
            self.brightness_row.clone().upcast(),
            self.direction_row.clone().upcast(),
            self.color_mode_row.clone().upcast(),
            self.colors_row.clone().upcast(),
        ]
    }

    /// Shows `choice` (`None`: the first entry) without reporting changes.
    pub fn refresh(&self, choice: Option<&ModeChoice>) {
        quietly(&self.updating, || self.show(choice));
    }

    fn show(&self, choice: Option<&ModeChoice>) {
        let found = choice
            .and_then(|choice| find_mode(&self.modes, &choice.name).map(|index| (index, choice)));

        let subtitle = match (choice, found) {
            (None, _) => self.none_subtitle.to_string(),
            (Some(choice), None) => strings::effect_unknown(&choice.name),
            (Some(_), Some((index, _))) if self.modes[index].saves_automatically() => {
                strings::EFFECT_AUTOMATIC_SAVE.to_string()
            }
            (Some(_), Some(_)) => String::new(),
        };
        self.combo.set_subtitle(&subtitle);
        select(
            &self.combo,
            match (choice, found) {
                (None, _) => Some(0),
                (Some(_), Some((index, _))) => Some(index + 1),
                (Some(_), None) => None,
            },
        );

        let Some((index, choice)) = found else {
            self.shown.set(None);
            for row in &self.rows()[1..] {
                row.set_visible(false);
            }
            return;
        };

        let mode = &self.modes[index];
        let settings = mode.settings(choice);

        if self.shown.replace(Some(index)) != Some(index) {
            self.speed_range.set((mode.speed_min, mode.speed_max));
            self.brightness_range
                .set((mode.brightness_min, mode.brightness_max));

            let directions = mode.directions();
            let labels: Vec<&str> = directions
                .iter()
                .map(|direction| direction.label())
                .collect();
            self.direction_row
                .set_model(Some(&gtk::StringList::new(&labels)));
            self.directions.replace(directions);

            let color_modes = mode.color_modes();
            let labels: Vec<&str> = color_modes.iter().map(|mode| mode.label()).collect();
            self.color_mode_row
                .set_model(Some(&gtk::StringList::new(&labels)));
            self.color_modes.replace(color_modes);
        }

        let speed_steps = range_steps(mode.speed_min, mode.speed_max);
        self.speed_row
            .set_visible(mode.has_speed() && speed_steps > 0);
        set_scale(
            &self.speed,
            speed_steps,
            value_to_position(mode.speed_min, mode.speed_max, settings.speed),
        );

        let brightness_steps = range_steps(mode.brightness_min, mode.brightness_max);
        self.brightness_row
            .set_visible(mode.has_brightness() && brightness_steps > 0);
        set_scale(
            &self.brightness,
            brightness_steps,
            value_to_position(
                mode.brightness_min,
                mode.brightness_max,
                settings.brightness,
            ),
        );

        let directions = self.directions.borrow();
        self.direction_row.set_visible(!directions.is_empty());
        select(
            &self.direction_row,
            directions
                .iter()
                .position(|direction| *direction == settings.direction),
        );

        let color_modes = self.color_modes.borrow();
        self.color_mode_row.set_visible(color_modes.len() > 1);
        select(
            &self.color_mode_row,
            color_modes
                .iter()
                .position(|color_mode| *color_mode == settings.color_mode),
        );

        let own_colors = mode.has_mode_colors() && settings.color_mode == ColorMode::ModeSpecific;
        self.colors_row.set_visible(own_colors);
        if own_colors {
            self.show_colors(mode, &settings.colors);
        }
    }

    fn show_colors(&self, mode: &ModeInfo, colors: &[bootrgb_core::Rgb]) {
        let (fewest, most) = mode_color_limits(mode);
        self.add_button.set_sensitive(colors.len() < most);
        self.remove_button.set_sensitive(colors.len() > fewest);

        let mut buttons = self.color_buttons.borrow_mut();

        if buttons.len() != colors.len() {
            for button in buttons.drain(..) {
                self.colors_box.remove(&button);
            }

            for index in 0..colors.len() {
                let sink = self.sink.clone();
                let button = widgets::color_button(&self.updating, move |color| {
                    sink(ModeEdit::Color(index, color))
                });
                button.set_dialog(&widgets::color_dialog(strings::EFFECT_CHOOSE_COLOUR));
                let tooltip = strings::effect_colour_tooltip(index);
                button.set_tooltip_text(Some(&tooltip));
                button.update_property(&[gtk::accessible::Property::Label(&tooltip)]);
                self.colors_box.append(&button);
                buttons.push(button);
            }
        }

        for (button, &color) in buttons.iter().zip(colors) {
            widgets::set_button_color(button, color);
        }
    }
}
