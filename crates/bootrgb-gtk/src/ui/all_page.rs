// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The "All devices" page: one switch, colour and brightness for every
//! included device, and the include switches.

use std::cell::Cell;
use std::rc::Rc;

use adw::prelude::*;
use bootrgb_core::Rgb;

use crate::model::{short_location, Model};
use crate::strings;
use crate::ui::widgets::{self, quietly};

#[derive(Clone, Copy, Debug)]
pub enum AllAction {
    On(bool),
    Color(Rgb),
    Brightness(u8),
    Include(usize, bool),
}

pub type AllSink = Rc<dyn Fn(AllAction)>;

pub struct AllPage {
    pub root: adw::PreferencesPage,
    updating: Rc<Cell<bool>>,
    on_row: adw::SwitchRow,
    color_row: adw::ActionRow,
    color_button: gtk::ColorDialogButton,
    brightness_row: adw::ActionRow,
    brightness: gtk::Scale,
    include_rows: Vec<adw::SwitchRow>,
}

impl AllPage {
    pub fn new(model: &Model, sink: AllSink) -> Rc<AllPage> {
        let updating = Rc::new(Cell::new(false));
        let root = adw::PreferencesPage::new();

        let main = adw::PreferencesGroup::builder()
            .title(strings::ALL_DEVICES)
            .description(strings::ALL_DESCRIPTION)
            .build();

        let on_row = adw::SwitchRow::builder()
            .title(strings::LIGHTING_ON)
            .subtitle(strings::ALL_ON_SUBTITLE)
            .build();
        {
            let (sink, updating) = (sink.clone(), updating.clone());
            on_row.connect_active_notify(move |row| {
                if !updating.get() {
                    sink(AllAction::On(row.is_active()));
                }
            });
        }

        let color_button = {
            let sink = sink.clone();
            widgets::color_button(&updating, move |color| sink(AllAction::Color(color)))
        };
        let color_row = adw::ActionRow::builder()
            .title(strings::COLOUR)
            .subtitle(strings::ALL_COLOUR_SUBTITLE)
            .activatable_widget(&color_button)
            .build();
        color_row.add_suffix(&color_button);

        let brightness = {
            let sink = sink.clone();
            widgets::brightness_scale(&updating, move |percent| {
                sink(AllAction::Brightness(percent))
            })
        };
        let brightness_row = adw::ActionRow::builder().title(strings::BRIGHTNESS).build();
        brightness_row.add_suffix(&brightness);

        main.add(&on_row);
        main.add(&color_row);
        main.add(&brightness_row);
        root.add(&main);

        let included = adw::PreferencesGroup::builder()
            .title(strings::INCLUDED)
            .description(strings::INCLUDED_DESCRIPTION)
            .build();

        let include_rows = model
            .devices()
            .iter()
            .enumerate()
            .map(|(index, device)| {
                let row = adw::SwitchRow::builder()
                    .title(device.info.name.as_str())
                    .build();

                let (sink, updating) = (sink.clone(), updating.clone());
                row.connect_active_notify(move |row| {
                    if !updating.get() {
                        sink(AllAction::Include(index, row.is_active()));
                    }
                });

                included.add(&row);
                row
            })
            .collect();

        root.add(&included);

        let page = Rc::new(AllPage {
            root,
            updating,
            on_row,
            color_row,
            color_button,
            brightness_row,
            brightness,
            include_rows,
        });
        page.refresh(model);
        page
    }

    pub fn refresh(&self, model: &Model) {
        quietly(&self.updating, || {
            let any = model
                .devices()
                .iter()
                .any(|device| device.is_included() && device.is_enabled());

            self.on_row.set_active(model.all_on());
            self.on_row.set_sensitive(any);
            widgets::set_button_color(&self.color_button, model.all_color());
            self.color_row.set_sensitive(any);

            if self.brightness.value().round() as u8 != model.all_brightness() {
                self.brightness.set_value(f64::from(model.all_brightness()));
            }
            self.brightness_row.set_sensitive(any);

            for (row, device) in self.include_rows.iter().zip(model.devices()) {
                row.set_active(device.is_included());
                row.set_sensitive(device.is_enabled());

                let subtitle = if device.is_enabled() {
                    format!(
                        "{} · {}",
                        strings::kind_section(device.info.kind),
                        short_location(&device.info.location)
                    )
                } else {
                    strings::INCLUDED_NOT_CONTROLLED.to_string()
                };
                row.set_subtitle(&subtitle);
            }
        });
    }
}
