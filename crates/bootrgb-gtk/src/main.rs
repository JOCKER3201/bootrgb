// SPDX-License-Identifier: GPL-2.0-or-later
//
//! BootRGB: a GTK 4 / libadwaita front end for bootrgb. Detects the RGB
//! hardware, shows colour changes live and saves them to the user
//! configuration that the boot service applies.

#![forbid(unsafe_code)]

mod catalog;
mod endpoints;
mod gui_state;
mod model;
mod processes;
mod strings;
mod ui;
mod worker;

use std::cell::RefCell;
use std::rc::Rc;

use adw::prelude::*;
use gtk::glib;

fn main() -> glib::ExitCode {
    let (worker, events) = worker::spawn();
    let sender = worker.sender();
    let events = RefCell::new(Some(events));
    let window: RefCell<Option<Rc<ui::Window>>> = RefCell::new(None);

    let app = adw::Application::builder()
        .application_id(strings::APP_ID)
        .build();

    // GTK is initialised only once the application starts up.
    app.connect_startup(|_| gtk::Window::set_default_icon_name(strings::APP_ID));

    app.connect_activate(move |app| {
        if let Some(window) = window.borrow().as_ref() {
            window.present();
            return;
        }

        let Some(events) = events.borrow_mut().take() else {
            return;
        };

        let new = ui::Window::new(app, sender.clone(), events);
        new.present();
        *window.borrow_mut() = Some(new);
    });

    let code = app.run();

    // Sends the colours still waiting in the worker before exiting.
    worker.shutdown();
    code
}
