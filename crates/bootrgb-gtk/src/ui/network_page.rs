// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The "Network devices" page: the addresses and ports of the lamps each
//! network driver talks to (`endpoints.<driver>` in the configuration).

use std::cell::RefCell;
use std::rc::Rc;

use adw::prelude::*;

use crate::endpoints::{is_valid_host, Endpoint, NetworkDriver};
use crate::model::Model;
use crate::strings;

/// What the user changed on the page.
#[derive(Clone, Debug)]
pub enum NetworkAction {
    Add(NetworkDriver),
    Remove(&'static str, usize),
    Host(&'static str, usize, String),
    Port(&'static str, usize, u16),
}

pub type ActionSink = Rc<dyn Fn(NetworkAction)>;

struct DriverGroup {
    driver: NetworkDriver,
    group: adw::PreferencesGroup,
    rows: RefCell<Vec<gtk::Widget>>,
}

pub struct NetworkPage {
    pub root: adw::PreferencesPage,
    groups: Vec<DriverGroup>,
    sink: ActionSink,
}

impl NetworkPage {
    pub fn new(drivers: &[NetworkDriver], model: &Model, sink: ActionSink) -> Rc<NetworkPage> {
        let root = adw::PreferencesPage::builder()
            .description(strings::NETWORK_DESCRIPTION)
            .build();

        if drivers.is_empty() {
            let group = adw::PreferencesGroup::builder()
                .description(strings::NETWORK_NO_DRIVERS)
                .build();
            root.add(&group);
        }

        let groups = drivers
            .iter()
            .map(|&driver| {
                let add = gtk::Button::builder()
                    .icon_name("list-add-symbolic")
                    .tooltip_text(strings::NETWORK_ADD)
                    .valign(gtk::Align::Center)
                    .css_classes(["flat"])
                    .build();
                {
                    let sink = sink.clone();
                    add.connect_clicked(move |_| sink(NetworkAction::Add(driver)));
                }

                let group = adw::PreferencesGroup::builder()
                    .title(strings::driver_label(driver.name))
                    .header_suffix(&add)
                    .build();
                root.add(&group);

                DriverGroup {
                    driver,
                    group,
                    rows: RefCell::new(Vec::new()),
                }
            })
            .collect();

        let page = Rc::new(NetworkPage { root, groups, sink });
        page.rebuild(model);
        page
    }

    /// Shows the endpoints of `model` again. Called after entries were added
    /// or removed and after revert or import, not after typing, so the
    /// focused entry stays.
    pub fn rebuild(&self, model: &Model) {
        for group in &self.groups {
            for row in group.rows.take() {
                group.group.remove(&row);
            }

            let driver = group.driver;
            group
                .group
                .set_description(Some(&strings::network_group_description(
                    driver.default_port,
                    model.is_driver_enabled(driver.name),
                )));

            let rows: Vec<gtk::Widget> = model
                .endpoints(driver.name)
                .iter()
                .enumerate()
                .map(|(index, endpoint)| self.endpoint_row(driver, index, endpoint))
                .collect();

            for row in &rows {
                group.group.add(row);
            }

            group.rows.replace(rows);
        }
    }

    fn remove_button(&self, driver: NetworkDriver, index: usize) -> gtk::Button {
        let button = gtk::Button::builder()
            .icon_name("user-trash-symbolic")
            .tooltip_text(strings::NETWORK_REMOVE)
            .valign(gtk::Align::Center)
            .css_classes(["flat"])
            .build();
        let sink = self.sink.clone();
        button.connect_clicked(move |_| sink(NetworkAction::Remove(driver.name, index)));
        button
    }

    fn endpoint_row(
        &self,
        driver: NetworkDriver,
        index: usize,
        endpoint: &Endpoint,
    ) -> gtk::Widget {
        if !endpoint.is_editable() {
            let row = adw::ActionRow::builder()
                .title(endpoint.value().to_json())
                .subtitle(strings::NETWORK_READ_ONLY)
                .build();
            row.add_suffix(&self.remove_button(driver, index));
            return row.upcast();
        }

        let row = adw::EntryRow::builder()
            .title(strings::NETWORK_ADDRESS)
            .text(endpoint.host())
            .build();
        show_validity(&row, endpoint.host());
        {
            let sink = self.sink.clone();
            row.connect_changed(move |row| {
                let host = row.text().to_string();
                show_validity(row, &host);
                sink(NetworkAction::Host(driver.name, index, host));
            });
        }

        let port = gtk::SpinButton::with_range(1.0, 65535.0, 1.0);
        port.set_value(f64::from(endpoint.port().unwrap_or(driver.default_port)));
        port.set_numeric(true);
        port.set_digits(0);
        port.set_width_chars(5);
        port.set_valign(gtk::Align::Center);
        port.set_tooltip_text(Some(strings::NETWORK_PORT));
        port.update_property(&[gtk::accessible::Property::Label(strings::NETWORK_PORT)]);
        {
            let sink = self.sink.clone();
            port.connect_value_changed(move |port| {
                let value = port.value().round().clamp(1.0, 65535.0) as u16;
                sink(NetworkAction::Port(driver.name, index, value));
            });
        }

        row.add_suffix(&port);
        row.add_suffix(&self.remove_button(driver, index));
        row.upcast()
    }
}

/// Marks an address the drivers cannot use.
fn show_validity(row: &adw::EntryRow, host: &str) {
    if is_valid_host(host) {
        row.remove_css_class("error");
        row.set_tooltip_text(None);
    } else {
        row.add_css_class("error");
        row.set_tooltip_text(Some(strings::NETWORK_INVALID_ADDRESS));
    }
}
