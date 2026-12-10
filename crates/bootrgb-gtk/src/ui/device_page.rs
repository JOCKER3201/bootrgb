// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The page of one device: device settings (options such as a graphics
//! card's lighting source), effect (hardware lighting mode), lighting
//! switch, colour, brightness, zones and single LEDs.

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use adw::prelude::*;
use bootrgb_core::Rgb;

use crate::model::{DeviceModes, DeviceState, LiveOptions, ModeEdit, ModeTarget};
use crate::strings;
use crate::ui::effect::EffectEditor;
use crate::ui::widgets::{self, quietly, Swatch};

/// What the user changed on a device page.
#[derive(Clone, Copy, Debug)]
pub enum DeviceAction {
    Enabled(bool),
    On(bool),
    Color(Rgb),
    Brightness(u8),
    ZoneColor(usize, Rgb),
    /// LED index over all zones.
    Led(usize, Rgb),
    Resize(usize, usize),
    /// Choice `choice` of option `option`, both as indices into the
    /// device's reported options.
    Option {
        option: usize,
        choice: usize,
    },
    /// Ask the device how many LEDs hang on its zones.
    DetectLeds,
    /// A change to the effect of the device or of one zone.
    Mode(ModeTarget, ModeEdit),
}

pub type ActionSink = Rc<dyn Fn(DeviceAction)>;

struct ZoneWidgets {
    expander: adw::ExpanderRow,
    button: gtk::ColorDialogButton,
    spin: Option<adw::SpinRow>,
    flow: gtk::FlowBox,
    flow_row: gtk::ListBoxRow,
    swatches: RefCell<Vec<Swatch>>,
    /// (offset, count) the swatches were built for.
    layout: Cell<(usize, usize)>,
}

pub struct DevicePage {
    pub root: adw::PreferencesPage,
    updating: Rc<Cell<bool>>,
    sink: ActionSink,
    note: gtk::Label,
    /// Shown while another controller drives the LEDs.
    external_note: gtk::Label,
    /// One row per reported option, in [`LiveOptions::options`] order.
    option_rows: Vec<adw::ComboRow>,
    /// Starts an LED count query; insensitive while one runs.
    detect_button: Option<gtk::Button>,
    live: RefCell<LiveOptions>,
    control_row: adw::SwitchRow,
    on_row: adw::SwitchRow,
    color_row: adw::ActionRow,
    color_button: gtk::ColorDialogButton,
    brightness_row: adw::ActionRow,
    brightness: gtk::Scale,
    lighting: adw::PreferencesGroup,
    /// The effect group; `None` when neither the device nor a zone has
    /// modes.
    effect_group: Option<adw::PreferencesGroup>,
    /// The device's effect editor, when the device has modes.
    device_effect: Option<EffectEditor>,
    /// Per zone with modes of its own: the zone, its expander and editor.
    zone_effects: Vec<(usize, adw::ExpanderRow, EffectEditor)>,
    modes: DeviceModes,
    zones_group: adw::PreferencesGroup,
    zones: Vec<ZoneWidgets>,
    /// Per zone, the driver's LED names (empty when it has none).
    led_names: Vec<Vec<String>>,
}

fn header_group(title: &str, detail: &str) -> (adw::PreferencesGroup, gtk::Label, gtk::Label) {
    let title_label = gtk::Label::builder()
        .label(title)
        .wrap(true)
        .xalign(0.0)
        .css_classes(["title-2"])
        .build();
    let detail_label = gtk::Label::builder()
        .label(detail)
        .wrap(true)
        .xalign(0.0)
        .selectable(true)
        .css_classes(["dim-label"])
        .build();
    let note = gtk::Label::builder()
        .label(strings::NOT_MANAGED)
        .wrap(true)
        .xalign(0.0)
        .visible(false)
        .css_classes(["caption", "warning"])
        .build();
    let external_note = gtk::Label::builder()
        .wrap(true)
        .xalign(0.0)
        .visible(false)
        .css_classes(["caption", "accent"])
        .build();

    let header = gtk::Box::new(gtk::Orientation::Vertical, 6);
    header.append(&title_label);
    header.append(&detail_label);
    header.append(&note);
    header.append(&external_note);

    let group = adw::PreferencesGroup::new();
    group.add(&header);
    (group, note, external_note)
}

/// The option row's subtitle: the description, plus what the device reports
/// when that differs from the wanted value.
fn option_subtitle(option: &bootrgb_core::DeviceOption, wanted: Option<&str>) -> String {
    match (wanted, option.current.as_deref()) {
        (Some(wanted), Some(current)) if wanted != current => {
            let label = option
                .choice(current)
                .map_or(current, |choice| choice.label.as_str());
            strings::option_reported(&option.description, label)
        }
        _ => option.description.clone(),
    }
}

impl DevicePage {
    /// `led_names` holds the driver's LED names per zone, used as swatch
    /// tooltips; `live` what the device reports besides its colours;
    /// `modes` the lighting modes of the device and its zones.
    pub fn new(
        state: &DeviceState,
        led_names: Vec<Vec<String>>,
        live: LiveOptions,
        modes: DeviceModes,
        sink: ActionSink,
    ) -> Rc<DevicePage> {
        let info = &state.info;
        let updating = Rc::new(Cell::new(false));
        let root = adw::PreferencesPage::new();

        let detail = format!("{} · {}", info.vendor, info.location);
        let (header, note, external_note) = header_group(&info.name, &detail);
        root.add(&header);

        // Device settings (options), above the colours they may disable.
        let option_rows: Vec<adw::ComboRow> = live
            .options
            .iter()
            .enumerate()
            .map(|(index, option)| {
                let labels: Vec<&str> = option
                    .choices
                    .iter()
                    .map(|choice| choice.label.as_str())
                    .collect();
                let row = adw::ComboRow::builder()
                    .title(option.label.as_str())
                    .subtitle(option.description.as_str())
                    .model(&gtk::StringList::new(&labels))
                    .build();

                let (sink, updating) = (sink.clone(), updating.clone());
                row.connect_selected_notify(move |row| {
                    let choice = row.selected();
                    if !updating.get() && choice != gtk::INVALID_LIST_POSITION {
                        sink(DeviceAction::Option {
                            option: index,
                            choice: choice as usize,
                        });
                    }
                });
                row
            })
            .collect();

        if !option_rows.is_empty() {
            let settings = adw::PreferencesGroup::builder()
                .title(strings::DEVICE_SETTINGS)
                .build();
            for row in &option_rows {
                settings.add(row);
            }
            root.add(&settings);
        }

        // Effect, above the colours it may replace.
        let effect_sink = |target: ModeTarget| -> Rc<dyn Fn(ModeEdit)> {
            let sink = sink.clone();
            Rc::new(move |edit| sink(DeviceAction::Mode(target, edit)))
        };
        let device_effect = (!modes.modes.is_empty()).then(|| {
            EffectEditor::new(
                modes.modes.clone(),
                strings::EFFECT_COLOURS_DEFAULT,
                strings::EFFECT_COLOURS_DEFAULT_SUBTITLE,
                &updating,
                effect_sink(ModeTarget::Device),
            )
        });
        let zone_effects: Vec<(usize, adw::ExpanderRow, EffectEditor)> = modes
            .zones
            .iter()
            .enumerate()
            .filter(|(_, list)| !list.is_empty())
            .filter_map(|(zone, list)| {
                let name = info.zones.get(zone)?.name.as_str();
                let editor = EffectEditor::new(
                    list.clone(),
                    strings::EFFECT_FOLLOW_DEVICE,
                    strings::EFFECT_ZONE_SUBTITLE,
                    &updating,
                    effect_sink(ModeTarget::Zone(zone)),
                );
                let expander = adw::ExpanderRow::builder().title(name).build();
                for row in editor.rows() {
                    expander.add_row(&row);
                }
                Some((zone, expander, editor))
            })
            .collect();

        let effect_group = (device_effect.is_some() || !zone_effects.is_empty()).then(|| {
            let group = adw::PreferencesGroup::builder()
                .title(strings::EFFECT_GROUP)
                .description(strings::EFFECT_GROUP_DESCRIPTION)
                .build();
            if let Some(editor) = &device_effect {
                for row in editor.rows() {
                    group.add(&row);
                }
            }
            for (_, expander, _) in &zone_effects {
                group.add(expander);
            }
            root.add(&group);
            group
        });

        // Lighting.
        let lighting = adw::PreferencesGroup::builder()
            .title(strings::LIGHTING)
            .build();

        let on_row = adw::SwitchRow::builder()
            .title(strings::LIGHTING_ON)
            .subtitle(strings::LIGHTING_ON_SUBTITLE)
            .build();
        {
            let (sink, updating) = (sink.clone(), updating.clone());
            on_row.connect_active_notify(move |row| {
                if !updating.get() {
                    sink(DeviceAction::On(row.is_active()));
                }
            });
        }

        let color_button = {
            let sink = sink.clone();
            widgets::color_button(&updating, move |color| sink(DeviceAction::Color(color)))
        };
        let color_row = adw::ActionRow::builder()
            .title(strings::COLOUR)
            .subtitle(strings::COLOUR_ALL_LEDS)
            .activatable_widget(&color_button)
            .build();
        color_row.add_suffix(&color_button);

        let brightness = {
            let sink = sink.clone();
            widgets::brightness_scale(&updating, move |percent| {
                sink(DeviceAction::Brightness(percent))
            })
        };
        let brightness_row = adw::ActionRow::builder().title(strings::BRIGHTNESS).build();
        brightness_row.add_suffix(&brightness);

        let control_row = adw::SwitchRow::builder()
            .title(strings::CONTROL)
            .subtitle(strings::CONTROL_SUBTITLE)
            .build();
        {
            let (sink, updating) = (sink.clone(), updating.clone());
            control_row.connect_active_notify(move |row| {
                if !updating.get() {
                    sink(DeviceAction::Enabled(row.is_active()));
                }
            });
        }

        lighting.add(&on_row);
        lighting.add(&color_row);
        lighting.add(&brightness_row);
        lighting.add(&control_row);
        root.add(&lighting);

        // Zones.
        let zones_group = adw::PreferencesGroup::builder()
            .title(strings::ZONES)
            .description(strings::ZONES_DESCRIPTION)
            .build();

        let detect_button = live.detects_led_counts.then(|| {
            let button = gtk::Button::builder()
                .label(strings::DETECT)
                .valign(gtk::Align::Center)
                .build();
            let row = adw::ActionRow::builder()
                .title(strings::DETECT_LEDS)
                .subtitle(strings::DETECT_LEDS_SUBTITLE)
                .activatable_widget(&button)
                .build();
            row.add_suffix(&button);
            zones_group.add(&row);

            let sink = sink.clone();
            button.connect_clicked(move |button| {
                button.set_sensitive(false);
                sink(DeviceAction::DetectLeds);
            });
            button
        });

        let zones = info
            .zones
            .iter()
            .enumerate()
            .map(|(zone, zone_info)| {
                let button = {
                    let sink = sink.clone();
                    widgets::color_button(&updating, move |color| {
                        sink(DeviceAction::ZoneColor(zone, color))
                    })
                };
                button.set_tooltip_text(Some(strings::ZONE_COLOUR_TOOLTIP));

                let expander = adw::ExpanderRow::builder()
                    .title(zone_info.name.as_str())
                    .subtitle(strings::led_count(zone_info.led_count))
                    .build();
                expander.add_suffix(&button);

                let spin = zone_info.resizable.map(|(min, max)| {
                    let spin = adw::SpinRow::with_range(min as f64, max as f64, 1.0);
                    spin.set_title(strings::LED_COUNT);
                    spin.set_subtitle(strings::LED_COUNT_SUBTITLE);
                    spin.set_value(zone_info.led_count as f64);

                    let (sink, updating) = (sink.clone(), updating.clone());
                    spin.connect_value_notify(move |spin| {
                        if !updating.get() {
                            let leds = spin.value().round().max(0.0) as usize;
                            sink(DeviceAction::Resize(zone, leds));
                        }
                    });

                    expander.add_row(&spin);
                    spin
                });

                let flow = gtk::FlowBox::builder()
                    .selection_mode(gtk::SelectionMode::None)
                    .homogeneous(true)
                    .min_children_per_line(4)
                    .max_children_per_line(32)
                    .column_spacing(4)
                    .row_spacing(4)
                    .margin_top(12)
                    .margin_bottom(12)
                    .margin_start(12)
                    .margin_end(12)
                    .build();
                let flow_row = gtk::ListBoxRow::builder()
                    .activatable(false)
                    .selectable(false)
                    .child(&flow)
                    .build();
                expander.add_row(&flow_row);

                zones_group.add(&expander);

                ZoneWidgets {
                    expander,
                    button,
                    spin,
                    flow,
                    flow_row,
                    swatches: RefCell::new(Vec::new()),
                    layout: Cell::new((usize::MAX, usize::MAX)),
                }
            })
            .collect();

        root.add(&zones_group);

        let page = Rc::new(DevicePage {
            root,
            updating,
            sink,
            note,
            external_note,
            option_rows,
            detect_button,
            live: RefCell::new(live),
            control_row,
            on_row,
            color_row,
            color_button,
            brightness_row,
            brightness,
            lighting,
            effect_group,
            device_effect,
            zone_effects,
            modes,
            zones_group,
            zones,
            led_names,
        });
        page.refresh(state);
        page
    }

    /// An LED count query finished: the button works again.
    pub fn detection_done(&self) {
        if let Some(button) = &self.detect_button {
            button.set_sensitive(true);
        }
    }

    /// Takes what the device reports now (after an option change) and shows
    /// `state` with it.
    pub fn set_live(&self, live: LiveOptions, state: &DeviceState) {
        self.live.replace(live);
        self.refresh(state);
    }

    /// Shows `state` without reporting any change.
    pub fn refresh(&self, state: &DeviceState) {
        quietly(&self.updating, || {
            let live = self.live.borrow();
            let external = live.external.as_deref();
            let enabled = state.is_enabled();
            let lit = enabled && state.is_on() && external.is_none();

            self.note.set_visible(!state.has_colors());
            self.external_note
                .set_label(&external.map(strings::external_control).unwrap_or_default());
            self.external_note.set_visible(external.is_some());

            for (row, option) in self.option_rows.iter().zip(&live.options) {
                let wanted = state.option_value(&option.key);
                let shown = wanted.or(option.current.as_deref());
                let position = shown
                    .and_then(|value| {
                        option
                            .choices
                            .iter()
                            .position(|choice| choice.value == value)
                    })
                    .map_or(gtk::INVALID_LIST_POSITION, |position| position as u32);

                if row.selected() != position {
                    row.set_selected(position);
                }
                row.set_subtitle(&option_subtitle(option, wanted));
            }

            self.control_row.set_active(enabled);
            self.on_row.set_active(state.is_on());
            self.on_row.set_sensitive(enabled && external.is_none());

            // Effects: only while the device shows light of its own.
            if let Some(group) = &self.effect_group {
                group.set_sensitive(lit);
                group.set_description(Some(if enabled && !state.is_on() && external.is_none() {
                    strings::EFFECT_LIGHTING_OFF
                } else {
                    strings::EFFECT_GROUP_DESCRIPTION
                }));
            }
            // The effects as they run, with their colours written out; an
            // Off device keeps them and shows them insensitive.
            if let Some(editor) = &self.device_effect {
                editor.refresh(
                    state
                        .effective_choice(&self.modes, ModeTarget::Device)
                        .as_ref(),
                );
            }
            let blocked = state.zone_modes_blocked(&self.modes);
            for (zone, expander, editor) in &self.zone_effects {
                let choice = state.zone_mode(*zone);
                editor.refresh(
                    state
                        .effective_choice(&self.modes, ModeTarget::Zone(*zone))
                        .as_ref(),
                );
                expander.set_sensitive(!blocked);
                expander.set_subtitle(&if blocked {
                    strings::EFFECT_ENTIRE_DEVICE.to_string()
                } else {
                    strings::zone_effect(choice.map(|choice| choice.name.as_str()))
                });
                if blocked {
                    expander.set_expanded(false);
                }
            }

            // The per-LED colours, dimmed while the effect brings its own.
            let zone_colors: Vec<bool> = (0..self.zones.len())
                .map(|zone| state.uses_led_colors(&self.modes, Some(zone)))
                .collect();
            let device_colors = state.uses_led_colors(&self.modes, None);
            let any_colors = device_colors || zone_colors.iter().any(|&used| used);
            self.lighting
                .set_description((!any_colors).then_some(strings::EFFECT_COLOURS_UNUSED));

            widgets::set_button_color(&self.color_button, state.display_color());
            self.color_row.set_subtitle(match state.uniform_color() {
                Some(_) => strings::COLOUR_ALL_LEDS,
                None => strings::COLOUR_MIXED,
            });
            self.color_row.set_sensitive(lit && any_colors);

            if self.brightness.value().round() as u8 != state.brightness() {
                self.brightness.set_value(f64::from(state.brightness()));
            }
            self.brightness_row.set_sensitive(lit && any_colors);
            self.zones_group.set_sensitive(lit);

            for (zone, widgets) in self.zones.iter().enumerate() {
                let Some(info) = state.info.zones.get(zone) else {
                    continue;
                };
                let colors = state.zone_base(zone);
                let used = zone_colors.get(zone).copied().unwrap_or(true);
                widgets.button.set_sensitive(used);
                widgets.flow_row.set_sensitive(used);
                widgets
                    .flow_row
                    .set_tooltip_text((!used).then_some(strings::EFFECT_COLOURS_UNUSED));

                widgets
                    .expander
                    .set_subtitle(&strings::led_count(info.led_count));
                widgets::set_button_color(
                    &widgets.button,
                    state
                        .zone_uniform_color(zone)
                        .or_else(|| colors.first().copied())
                        .unwrap_or_else(|| state.display_color()),
                );

                if let Some(spin) = &widgets.spin {
                    if spin.value().round() as usize != info.led_count {
                        spin.set_value(info.led_count as f64);
                    }
                }

                self.update_swatches(zone, widgets, state.info.zone_offset(zone), colors);
            }
        });
    }

    fn update_swatches(&self, zone: usize, widgets: &ZoneWidgets, offset: usize, colors: &[Rgb]) {
        if widgets.layout.get() != (offset, colors.len()) {
            widgets.flow.remove_all();
            let names = self.led_names.get(zone).map_or(&[][..], Vec::as_slice);

            let swatches: Vec<Swatch> = colors
                .iter()
                .enumerate()
                .map(|(index, &color)| {
                    let name = names.get(index).filter(|name| !name.is_empty()).cloned();
                    let swatch = Swatch::new(index, name, color);
                    let led = offset + index;
                    let sink = self.sink.clone();

                    let color = swatch.shared_color();

                    swatch.button.connect_clicked(move |button| {
                        pick_led_color(button, led, color.get(), sink.clone());
                    });

                    widgets.flow.append(&swatch.button);
                    swatch
                })
                .collect();

            widgets.swatches.replace(swatches);
            widgets.layout.set((offset, colors.len()));
            return;
        }

        for (swatch, &color) in widgets.swatches.borrow().iter().zip(colors) {
            swatch.set_color(color);
        }
    }
}

/// Opens a colour dialog for one LED.
fn pick_led_color(button: &gtk::Button, led: usize, current: Rgb, sink: ActionSink) {
    let parent = button.root().and_downcast::<gtk::Window>();
    let dialog = widgets::color_dialog(strings::CHOOSE_LED_COLOUR);

    dialog.choose_rgba(
        parent.as_ref(),
        Some(&widgets::to_rgba(current)),
        gtk::gio::Cancellable::NONE,
        move |result| {
            if let Ok(rgba) = result {
                sink(DeviceAction::Led(led, widgets::from_rgba(&rgba)));
            }
        },
    );
}
