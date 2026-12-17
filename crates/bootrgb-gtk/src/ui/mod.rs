// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The main window: a navigation split view with the device list on the
//! left and one page per device on the right.

mod all_page;
mod device_page;
mod effect;
mod network_page;
mod widgets;

use std::cell::{Cell, RefCell};
use std::collections::{HashMap, HashSet};
use std::path::PathBuf;
use std::rc::{Rc, Weak};
use std::sync::mpsc;
use std::time::{Duration, Instant};

use adw::prelude::*;
use bootrgb_core::{drivers, profiles, DeviceKind};
use gtk::{gio, glib};

use crate::catalog;
use crate::endpoints::{registered_network_drivers, NetworkDriver};
use crate::model::{short_location, ApplyRequest, DeviceModes, DeviceState, LiveOptions, Model};
use crate::processes;
use crate::strings;
use crate::worker::{Detection, Event, Request};

use all_page::{AllAction, AllPage};
use device_page::{DeviceAction, DevicePage};
use network_page::{NetworkAction, NetworkPage};

const ALL_KEY: &str = "all";
const NETWORK_KEY: &str = "network";
const DETECTING_KEY: &str = "detecting";
const EMPTY_KEY: &str = "empty";
/// How often to look for a running OpenRGB.
const PROCESS_CHECK_SECONDS: u32 = 5;

/// logind (elogind) announces sleep and waking with `PrepareForSleep`.
const LOGIN1_NAME: &str = "org.freedesktop.login1";
const LOGIN1_PATH: &str = "/org/freedesktop/login1";
const LOGIN1_MANAGER: &str = "org.freedesktop.login1.Manager";

/// After waking, devices come back and the sleep hook restarts the boot
/// service (`bootrgb apply`). Detection starts once that has run, so the
/// two do not talk to the same device at once: at least this long after
/// waking ...
const RESUME_SETTLE: Duration = Duration::from_secs(2);
/// ... and then once no `bootrgb apply` runs, checked this often ...
const RESUME_POLL: Duration = Duration::from_millis(500);
/// ... but no later than this.
const RESUME_MAX_WAIT: Duration = Duration::from_secs(40);

const CSS: &str = "
.bootrgb-swatch { padding: 3px; min-width: 0; min-height: 0; }
";

fn device_key(index: usize) -> String {
    format!("device-{index}")
}

fn kind_icon(kind: DeviceKind) -> &'static str {
    match kind {
        DeviceKind::Dram => "media-flash-symbolic",
        DeviceKind::Motherboard => "computer-symbolic",
        DeviceKind::Gpu => "video-display-symbolic",
        DeviceKind::Keyboard => "input-keyboard-symbolic",
        DeviceKind::Mouse => "input-mouse-symbolic",
        DeviceKind::Headset => "audio-headset-symbolic",
        DeviceKind::Cooler => "weather-windy-symbolic",
        DeviceKind::LedStrip => "display-brightness-symbolic",
        DeviceKind::Mousemat => "input-touchpad-symbolic",
        DeviceKind::Gamepad => "input-gaming-symbolic",
        DeviceKind::Monitor => "video-display-symbolic",
        DeviceKind::Light => "weather-clear-symbolic",
        DeviceKind::Storage => "drive-harddisk-symbolic",
        DeviceKind::Other => "preferences-color-symbolic",
    }
}

type Handler = fn(&Rc<Window>);

/// The open profiles dialog, the group that lists the profiles and its rows.
struct ProfilesDialog {
    dialog: adw::PreferencesDialog,
    list: adw::PreferencesGroup,
    rows: Vec<gtk::Widget>,
}

/// Runs `f` when the window still exists.
fn upgrade(weak: &Weak<Window>, f: impl FnOnce(&Rc<Window>)) {
    if let Some(window) = weak.upgrade() {
        f(&window);
    }
}

pub struct Window {
    window: adw::ApplicationWindow,
    worker: mpsc::Sender<Request>,
    model: RefCell<Model>,
    loaded: Cell<bool>,
    detecting: Cell<bool>,
    toasts: adw::ToastOverlay,
    split: adw::NavigationSplitView,
    sidebar: adw::Sidebar,
    content_page: adw::NavigationPage,
    stack: gtk::Stack,
    permission_banner: adw::Banner,
    openrgb_banner: adw::Banner,
    /// Every sidebar item with the stack child name it shows.
    items: RefCell<Vec<(adw::SidebarItem, String)>>,
    selected_key: RefCell<String>,
    search: gtk::SearchEntry,
    /// The search text the sidebar filter uses.
    query: Rc<RefCell<String>>,
    filter: gtk::CustomFilter,
    network_drivers: Vec<NetworkDriver>,
    device_pages: RefCell<Vec<Rc<DevicePage>>>,
    all_page: RefCell<Option<Rc<AllPage>>>,
    network_page: RefCell<Option<Rc<NetworkPage>>>,
    /// Per device and zone, the driver's LED names.
    led_names: RefCell<Vec<Vec<Vec<String>>>>,
    /// Per device, its options and whether another controller drives it.
    live: RefCell<Vec<LiveOptions>>,
    /// Per device, the lighting modes of the device and its zones.
    modes: RefCell<Vec<DeviceModes>>,
    dynamic_children: RefCell<Vec<gtk::Widget>>,
    permission_problems: RefCell<Vec<String>>,
    /// Devices whose last colour change failed (one toast per failure run).
    failed: RefCell<HashSet<String>>,
    /// Per device, the effect warnings last shown (one toast until they
    /// change).
    warned: RefCell<HashMap<String, Vec<String>>>,
    close_after_save: Cell<bool>,
    close_confirmed: Cell<bool>,
    profiles_dialog: RefCell<Option<ProfilesDialog>>,
    profile_names: RefCell<Vec<String>>,
    /// Open the profiles dialog when the next profile list arrives.
    profiles_wanted: Cell<bool>,
    /// The subscription to logind's `PrepareForSleep`, kept while the
    /// window lives.
    sleep_watch: RefCell<Option<gio::SignalSubscription>>,
}

impl Window {
    pub fn new(
        app: &adw::Application,
        worker: mpsc::Sender<Request>,
        events: async_channel::Receiver<Event>,
    ) -> Rc<Window> {
        load_css();

        // Sidebar.
        let menu = gio::Menu::new();
        menu.append(Some(strings::MENU_DETECT), Some("win.detect"));
        menu.append(Some(strings::MENU_PROFILES), Some("win.profiles"));
        menu.append(Some(strings::MENU_IMPORT), Some("win.import"));
        menu.append(Some(strings::MENU_DRIVERS), Some("win.drivers"));
        let about = gio::Menu::new();
        about.append(Some(strings::MENU_ABOUT), Some("win.about"));
        menu.append_section(None, &about);

        let menu_button = gtk::MenuButton::builder()
            .icon_name("open-menu-symbolic")
            .menu_model(&menu)
            .primary(true)
            .tooltip_text(strings::MAIN_MENU)
            .build();

        let sidebar_header = adw::HeaderBar::new();
        sidebar_header.pack_end(&menu_button);

        let search = gtk::SearchEntry::builder()
            .placeholder_text(strings::SEARCH_DEVICES)
            .margin_start(6)
            .margin_end(6)
            .margin_bottom(6)
            .build();
        search.update_property(&[gtk::accessible::Property::Label(strings::SEARCH_DEVICES)]);

        let query = Rc::new(RefCell::new(String::new()));
        let filter = {
            let query = query.clone();
            gtk::CustomFilter::new(move |object| {
                object
                    .downcast_ref::<adw::SidebarItem>()
                    .is_none_or(|item| item_matches(item, &query.borrow()))
            })
        };

        let placeholder = adw::StatusPage::builder()
            .icon_name("edit-find-symbolic")
            .title(strings::NO_MATCHES)
            .css_classes(["compact"])
            .build();

        let sidebar = adw::Sidebar::builder().placeholder(&placeholder).build();
        sidebar.set_filter(Some(&filter));
        let sidebar_view = adw::ToolbarView::new();
        sidebar_view.add_top_bar(&sidebar_header);
        sidebar_view.add_top_bar(&search);
        sidebar_view.set_content(Some(&sidebar));

        let sidebar_page = adw::NavigationPage::builder()
            .title(strings::APP_NAME)
            .tag("sidebar")
            .child(&sidebar_view)
            .build();

        // Content.
        let save_button = gtk::Button::builder()
            .label(strings::SAVE)
            .action_name("win.save")
            .tooltip_text(strings::SAVE_TOOLTIP)
            .css_classes(["suggested-action"])
            .build();
        let revert_button = gtk::Button::builder()
            .label(strings::REVERT)
            .action_name("win.revert")
            .tooltip_text(strings::REVERT_TOOLTIP)
            .build();

        let content_header = adw::HeaderBar::new();
        content_header.pack_start(&revert_button);
        content_header.pack_end(&save_button);

        let openrgb_banner = adw::Banner::new(strings::OPENRGB_BANNER);
        let permission_banner = adw::Banner::builder()
            .title(strings::PERMISSION_BANNER)
            .button_label(strings::PERMISSION_DETAILS)
            .build();

        let stack = gtk::Stack::builder()
            .transition_type(gtk::StackTransitionType::Crossfade)
            .vhomogeneous(false)
            .build();

        let spinner = adw::Spinner::builder()
            .width_request(48)
            .height_request(48)
            .halign(gtk::Align::Center)
            .build();
        let detecting_page = adw::StatusPage::builder()
            .title(strings::DETECTING)
            .description(strings::DETECTING_DESCRIPTION)
            .child(&spinner)
            .build();
        stack.add_named(&detecting_page, Some(DETECTING_KEY));

        let detect_button = gtk::Button::builder()
            .label(strings::MENU_DETECT)
            .action_name("win.detect")
            .halign(gtk::Align::Center)
            .css_classes(["pill"])
            .build();
        let empty_page = adw::StatusPage::builder()
            .icon_name("preferences-color-symbolic")
            .title(strings::NO_DEVICES)
            .description(strings::NO_DEVICES_DESCRIPTION)
            .child(&detect_button)
            .build();
        stack.add_named(&empty_page, Some(EMPTY_KEY));
        stack.set_visible_child_name(DETECTING_KEY);

        let content_view = adw::ToolbarView::new();
        content_view.add_top_bar(&content_header);
        content_view.add_top_bar(&openrgb_banner);
        content_view.add_top_bar(&permission_banner);
        content_view.set_content(Some(&stack));

        let content_page = adw::NavigationPage::builder()
            .title(strings::ALL_DEVICES)
            .tag("content")
            .child(&content_view)
            .build();

        let split = adw::NavigationSplitView::builder()
            .sidebar(&sidebar_page)
            .content(&content_page)
            .build();

        let toasts = adw::ToastOverlay::new();
        toasts.set_child(Some(&split));

        let window = adw::ApplicationWindow::builder()
            .application(app)
            .title(strings::APP_NAME)
            .default_width(960)
            .default_height(720)
            .width_request(360)
            .height_request(294)
            .content(&toasts)
            .build();

        let breakpoint = adw::Breakpoint::new(
            adw::BreakpointCondition::parse("max-width: 640sp")
                .expect("the breakpoint condition is valid"),
        );
        breakpoint.add_setter(&split, "collapsed", Some(&true.to_value()));
        window.add_breakpoint(breakpoint);

        let this = Rc::new(Window {
            window,
            worker,
            model: RefCell::new(Model::default()),
            loaded: Cell::new(false),
            detecting: Cell::new(true),
            toasts,
            split,
            sidebar,
            content_page,
            stack,
            permission_banner,
            openrgb_banner,
            items: RefCell::new(Vec::new()),
            selected_key: RefCell::new(ALL_KEY.to_string()),
            search,
            query,
            filter,
            network_drivers: registered_network_drivers(&drivers::names()),
            device_pages: RefCell::new(Vec::new()),
            all_page: RefCell::new(None),
            network_page: RefCell::new(None),
            led_names: RefCell::new(Vec::new()),
            live: RefCell::new(Vec::new()),
            modes: RefCell::new(Vec::new()),
            dynamic_children: RefCell::new(Vec::new()),
            permission_problems: RefCell::new(Vec::new()),
            failed: RefCell::new(HashSet::new()),
            warned: RefCell::new(HashMap::new()),
            close_after_save: Cell::new(false),
            close_confirmed: Cell::new(false),
            profiles_dialog: RefCell::new(None),
            profile_names: RefCell::new(Vec::new()),
            profiles_wanted: Cell::new(false),
            sleep_watch: RefCell::new(None),
        });

        this.connect_signals(app);
        this.listen(events);
        this.watch_sleep();
        this.update_actions();
        this.send(Request::Start);
        this.send(Request::CheckProcesses);
        this
    }

    pub fn present(&self) {
        self.window.present();
    }

    fn send(&self, request: Request) {
        // The worker only stops after the window is gone.
        let _ = self.worker.send(request);
    }

    fn send_all(&self, requests: Vec<ApplyRequest>) {
        for request in requests {
            self.send(Request::Apply(request));
        }
    }

    fn toast(&self, title: &str) {
        let toast = adw::Toast::builder().title(title).timeout(4).build();
        self.toasts.add_toast(toast);
    }

    fn connect_signals(self: &Rc<Self>, app: &adw::Application) {
        let actions: [(&str, Handler); 8] = [
            ("save", Window::save),
            ("revert", Window::revert),
            ("detect", Window::detect),
            ("profiles", Window::show_profiles),
            ("import", Window::import),
            ("drivers", Window::show_drivers),
            ("about", Window::show_about),
            ("search", Window::focus_search),
        ];

        for (name, handler) in actions {
            let action = gio::SimpleAction::new(name, None);
            let weak = Rc::downgrade(self);
            action.connect_activate(move |_, _| upgrade(&weak, handler));
            self.window.add_action(&action);
        }

        app.set_accels_for_action("win.save", &["<Control>s"]);
        app.set_accels_for_action("win.detect", &["F5"]);
        app.set_accels_for_action("win.search", &["<Control>f"]);

        let weak = Rc::downgrade(self);
        self.sidebar.connect_selected_notify(move |sidebar| {
            let Some(selected) = sidebar.selected_item() else {
                return;
            };
            upgrade(&weak, |this| {
                let key = this
                    .items
                    .borrow()
                    .iter()
                    .find(|(item, _)| *item == selected)
                    .map(|(_, key)| key.clone());

                if let Some(key) = key {
                    this.show_key(&key);
                }
            });
        });

        let weak = Rc::downgrade(self);
        self.search.connect_search_changed(move |entry| {
            upgrade(&weak, |this| {
                *this.query.borrow_mut() = entry.text().to_string();
                this.filter.changed(gtk::FilterChange::Different);
            });
        });

        let weak = Rc::downgrade(self);
        self.search.connect_stop_search(move |entry| {
            entry.set_text("");
            upgrade(&weak, |this| {
                this.sidebar.grab_focus();
            });
        });

        let weak = Rc::downgrade(self);
        self.sidebar.connect_activated(move |_, _| {
            upgrade(&weak, |this| this.split.set_show_content(true));
        });

        let weak = Rc::downgrade(self);
        self.permission_banner.connect_button_clicked(move |_| {
            upgrade(&weak, Window::show_permission_problems);
        });

        let weak = Rc::downgrade(self);
        self.window.connect_close_request(move |_| {
            let mut propagation = glib::Propagation::Proceed;
            upgrade(&weak, |this| propagation = this.confirm_close());
            propagation
        });

        let weak = Rc::downgrade(self);
        glib::timeout_add_seconds_local(PROCESS_CHECK_SECONDS, move || match weak.upgrade() {
            Some(this) => {
                this.send(Request::CheckProcesses);
                glib::ControlFlow::Continue
            }
            None => glib::ControlFlow::Break,
        });
    }

    fn listen(self: &Rc<Self>, events: async_channel::Receiver<Event>) {
        let weak = Rc::downgrade(self);

        glib::spawn_future_local(async move {
            while let Ok(event) = events.recv().await {
                match weak.upgrade() {
                    Some(this) => this.handle(event),
                    None => break,
                }
            }
        });
    }

    fn handle(self: &Rc<Self>, event: Event) {
        match event {
            Event::Loaded { config, gui, error } => {
                *self.model.borrow_mut() = Model::new(config, gui);
                self.loaded.set(true);

                if let Some(error) = error {
                    self.toast(&strings::load_failed(&error));
                }
            }
            Event::Detecting => {
                self.detecting.set(true);
                self.stack.set_visible_child_name(DETECTING_KEY);
                self.sidebar.set_sensitive(false);
            }
            Event::Detected(detection) => self.detected(detection),
            Event::Applied { id, name, warnings } => {
                self.failed.borrow_mut().remove(&id);
                // Shown where failures are, once per set of warnings.
                let changed = self.warned.borrow().get(&id) != Some(&warnings);
                if changed {
                    if !warnings.is_empty() {
                        self.toast(&strings::apply_warnings(&name, &warnings));
                    }
                    self.warned.borrow_mut().insert(id, warnings);
                }
            }
            Event::ApplyFailed { id, name, message } => {
                if self.failed.borrow_mut().insert(id) {
                    self.toast(&strings::apply_failed(&name, &message));
                }
            }
            Event::OptionSet {
                id,
                name,
                key,
                live,
                error,
            } => self.option_set(&id, &name, &key, live, error),
            Event::LedsDetected { id, name, result } => self.leds_detected(&id, &name, result),
            Event::ProfileList(names) => self.profiles_listed(names),
            Event::ProfileSaved { name, result } => match result {
                Ok(()) => self.profile_toast(&strings::profile_saved(&name)),
                Err(error) => self.profile_toast(&strings::profile_failed(&name, &error)),
            },
            Event::ProfileLoaded { name, result } => match result {
                Ok(config) => {
                    let revert = self.model.borrow_mut().load_profile(&config);
                    self.send_all(revert.requests);

                    if revert.detect_again {
                        self.detect();
                    } else {
                        self.refresh_pages();
                        self.refresh_network();
                    }
                    self.profile_toast(&strings::profile_loaded(&name));
                }
                Err(error) => self.profile_toast(&strings::profile_failed(&name, &error)),
            },
            Event::ProfileDeleted { name, result } => match result {
                Ok(()) => self.profile_toast(&strings::profile_deleted(&name)),
                Err(error) => self.profile_toast(&strings::profile_failed(&name, &error)),
            },
            Event::Saved {
                config,
                gui,
                result,
            } => match result {
                Ok(()) => {
                    self.model.borrow_mut().mark_saved(config, gui);
                    self.toast(strings::SAVED);

                    if self.close_after_save.get() {
                        self.close_confirmed.set(true);
                        self.window.close();
                    }
                }
                Err(error) => {
                    self.close_after_save.set(false);
                    self.toast(&strings::save_failed(&error));
                }
            },
            Event::Imported(Ok((config, skipped))) => {
                let requests = self.model.borrow_mut().import(&config);
                self.send_all(requests);
                self.refresh_pages();
                self.refresh_network();
                self.toast(&strings::imported(config.devices.len(), skipped));
            }
            Event::Imported(Err(error)) => self.toast(&strings::import_failed(&error)),
            Event::OpenRgbRunning(running) => self.openrgb_banner.set_revealed(running),
        }

        self.update_actions();
    }

    fn detected(self: &Rc<Self>, detection: Detection) {
        for message in &detection.messages {
            eprintln!("{message}");
        }

        self.model.borrow_mut().set_devices(detection.devices);
        *self.led_names.borrow_mut() = detection.led_names;
        *self.live.borrow_mut() = detection.live;
        *self.modes.borrow_mut() = detection.modes;
        self.permission_banner
            .set_revealed(!detection.permission_problems.is_empty());
        *self.permission_problems.borrow_mut() = detection.permission_problems;
        self.failed.borrow_mut().clear();
        self.detecting.set(false);
        self.sidebar.set_sensitive(true);
        self.rebuild_pages();
    }

    /// Recreates the sidebar and every page after detection.
    fn rebuild_pages(self: &Rc<Self>) {
        for child in self.dynamic_children.take() {
            self.stack.remove(&child);
        }

        let model = self.model.borrow();
        let mut children: Vec<gtk::Widget> = Vec::new();

        let weak = Rc::downgrade(self);
        let all_page = AllPage::new(
            &model,
            Rc::new(move |action| upgrade(&weak, |this| this.on_all_action(action))),
        );
        self.stack.add_named(&all_page.root, Some(ALL_KEY));
        children.push(all_page.root.clone().upcast());

        let network_page = (!self.network_drivers.is_empty()).then(|| {
            let weak = Rc::downgrade(self);
            let page = NetworkPage::new(
                &self.network_drivers,
                &model,
                Rc::new(move |action| upgrade(&weak, |this| this.on_network_action(action))),
            );
            self.stack.add_named(&page.root, Some(NETWORK_KEY));
            children.push(page.root.clone().upcast());
            page
        });

        let led_names = self.led_names.borrow();
        let live = self.live.borrow();
        let modes = self.modes.borrow();
        let pages: Vec<Rc<DevicePage>> = model
            .devices()
            .iter()
            .enumerate()
            .map(|(index, device)| {
                let weak = Rc::downgrade(self);
                let page = DevicePage::new(
                    device,
                    led_names.get(index).cloned().unwrap_or_default(),
                    live.get(index).cloned().unwrap_or_default(),
                    modes.get(index).cloned().unwrap_or_default(),
                    Rc::new(move |action| {
                        upgrade(&weak, |this| this.on_device_action(index, action))
                    }),
                );
                self.stack.add_named(&page.root, Some(&device_key(index)));
                children.push(page.root.clone().upcast());
                page
            })
            .collect();

        drop(led_names);
        drop(live);
        drop(modes);

        // Sidebar: "All devices" and "Network devices", then one section per
        // kind.
        let mut items = Vec::new();
        let mut sections = Vec::new();

        let first = adw::SidebarSection::new();
        let all_item = adw::SidebarItem::builder()
            .title(strings::ALL_DEVICES)
            .subtitle(strings::ALL_DEVICES_SUBTITLE)
            .icon_name("view-grid-symbolic")
            .build();
        first.append(all_item.clone());
        items.push((all_item, ALL_KEY.to_string()));

        if network_page.is_some() {
            let network_item = adw::SidebarItem::builder()
                .title(strings::NETWORK_DEVICES)
                .subtitle(strings::NETWORK_DEVICES_SUBTITLE)
                .icon_name("network-wired-symbolic")
                .build();
            first.append(network_item.clone());
            items.push((network_item, NETWORK_KEY.to_string()));
        }
        sections.push(first);

        for kind in DeviceKind::ALL {
            let members: Vec<(usize, &DeviceState)> = model
                .devices()
                .iter()
                .enumerate()
                .filter(|(_, device)| device.info.kind == kind)
                .collect();

            if members.is_empty() {
                continue;
            }

            let section = adw::SidebarSection::new();
            section.set_title(Some(strings::kind_section(kind)));

            for (index, device) in members {
                let item = adw::SidebarItem::builder()
                    .title(device.info.name.as_str())
                    .subtitle(short_location(&device.info.location))
                    .tooltip(format!("{} · {}", device.info.vendor, device.info.location))
                    .icon_name(kind_icon(kind))
                    .build();
                section.append(item.clone());
                items.push((item, device_key(index)));
            }

            sections.push(section);
        }

        drop(model);

        *self.dynamic_children.borrow_mut() = children;
        *self.device_pages.borrow_mut() = pages;
        *self.all_page.borrow_mut() = Some(all_page);
        *self.network_page.borrow_mut() = network_page;

        let wanted = self.selected_key.borrow().clone();
        let (item, key) = items
            .iter()
            .find(|(_, key)| *key == wanted)
            .unwrap_or(&items[0])
            .clone();
        *self.items.borrow_mut() = items;

        self.sidebar.remove_all();
        for section in sections {
            self.sidebar.append(section);
        }

        self.sidebar.set_selected(item.index());
        self.show_key(&key);
    }

    fn show_key(&self, key: &str) {
        *self.selected_key.borrow_mut() = key.to_string();

        if self.detecting.get() {
            return;
        }

        let model = self.model.borrow();

        if key == ALL_KEY {
            let name = if model.devices().is_empty() {
                EMPTY_KEY
            } else {
                ALL_KEY
            };
            self.stack.set_visible_child_name(name);
            self.content_page.set_title(strings::ALL_DEVICES);
            return;
        }

        if key == NETWORK_KEY {
            self.stack.set_visible_child_name(NETWORK_KEY);
            self.content_page.set_title(strings::NETWORK_DEVICES);
            return;
        }

        let device = key
            .strip_prefix("device-")
            .and_then(|index| index.parse::<usize>().ok())
            .and_then(|index| model.device(index));

        if let Some(device) = device {
            self.stack.set_visible_child_name(key);
            self.content_page.set_title(&device.info.name);
        }
    }

    fn refresh_device(&self, index: usize) {
        let model = self.model.borrow();

        if let (Some(page), Some(device)) =
            (self.device_pages.borrow().get(index), model.device(index))
        {
            page.refresh(device);
        }
    }

    fn refresh_pages(&self) {
        let model = self.model.borrow();

        for (page, device) in self.device_pages.borrow().iter().zip(model.devices()) {
            page.refresh(device);
        }

        if let Some(page) = self.all_page.borrow().as_ref() {
            page.refresh(&model);
        }
    }

    /// Shows the endpoints again after a change that added or removed rows.
    fn refresh_network(&self) {
        if let Some(page) = self.network_page.borrow().as_ref() {
            page.rebuild(&self.model.borrow());
        }
    }

    fn on_network_action(&self, action: NetworkAction) {
        let rebuild = {
            let mut model = self.model.borrow_mut();

            match action {
                NetworkAction::Add(driver) => {
                    model.add_endpoint(driver.name, driver.default_port);
                    true
                }
                NetworkAction::Remove(driver, index) => model.remove_endpoint(driver, index),
                NetworkAction::Host(driver, index, host) => {
                    model.set_endpoint_host(driver, index, &host);
                    false
                }
                NetworkAction::Port(driver, index, port) => {
                    model.set_endpoint_port(driver, index, port);
                    false
                }
            }
        };

        if rebuild {
            self.refresh_network();
        }

        self.update_actions();
    }

    fn on_device_action(&self, index: usize, action: DeviceAction) {
        if let DeviceAction::Option { option, choice } = action {
            self.on_option(index, option, choice);
            return;
        }

        if let DeviceAction::DetectLeds = action {
            let id = self
                .model
                .borrow()
                .device(index)
                .map(|device| device.id().to_string());
            if let Some(id) = id {
                self.send(Request::DetectLeds { id });
            }
            return;
        }

        let modes = self.modes.borrow().get(index).cloned().unwrap_or_default();
        let request = self.model.borrow_mut().edit(index, |device| match action {
            DeviceAction::Enabled(enabled) => device.set_enabled(enabled),
            DeviceAction::On(on) => device.set_on(on),
            DeviceAction::Color(color) => device.set_all(color),
            DeviceAction::Brightness(percent) => device.set_brightness(percent),
            DeviceAction::ZoneColor(zone, color) => device.set_zone(zone, color),
            DeviceAction::Led(led, color) => device.set_led(led, color),
            DeviceAction::Resize(zone, leds) => {
                device.resize_zone(zone, leds);
            }
            DeviceAction::Mode(target, edit) => {
                device.edit_mode(&modes, target, edit);
            }
            DeviceAction::Option { .. } | DeviceAction::DetectLeds => {}
        });

        if let Some(request) = request {
            self.send(Request::Apply(request));
        }

        self.refresh_device(index);

        if let Some(page) = self.all_page.borrow().as_ref() {
            page.refresh(&self.model.borrow());
        }

        self.update_actions();
    }

    /// The user picked a value for an option: it becomes the wanted value
    /// and goes to the device right away.
    fn on_option(&self, index: usize, option: usize, choice: usize) {
        let picked = self.live.borrow().get(index).and_then(|live| {
            let option = live.options.get(option)?;
            Some((
                option.key.clone(),
                option.choices.get(choice)?.value.clone(),
            ))
        });
        let Some((key, value)) = picked else {
            return;
        };

        let changed = self.model.borrow_mut().set_option(index, &key, &value);

        if let Some(id) = changed {
            self.send(Request::SetOption { id, key, value });
        }

        self.refresh_device(index);
        self.update_actions();
    }

    /// The device answered an LED count query: resize the zones it
    /// reported and show the device again.
    fn leds_detected(&self, id: &str, name: &str, result: Result<Vec<Option<usize>>, String>) {
        let Some(index) = self
            .model
            .borrow()
            .devices()
            .iter()
            .position(|device| device.id() == id)
        else {
            return;
        };

        let counts = match result {
            Ok(counts) => counts,
            Err(error) => {
                self.toast(&strings::leds_detect_failed(name, &error));
                Vec::new()
            }
        };

        let request = self.model.borrow_mut().apply_led_counts(index, &counts);

        if let Some(request) = request {
            self.send(Request::Apply(request));
        }

        if !counts.is_empty() {
            let zones: Vec<(String, Option<usize>)> = self
                .model
                .borrow()
                .device(index)
                .map(|device| {
                    device
                        .info
                        .zones
                        .iter()
                        .zip(&counts)
                        .filter(|(zone, _)| zone.resizable.is_some())
                        .map(|(zone, count)| (zone.name.clone(), *count))
                        .collect()
                })
                .unwrap_or_default();
            self.toast(&strings::leds_detected(name, &zones));
        }

        if let Some(page) = self.device_pages.borrow().get(index) {
            page.detection_done();
        }

        self.refresh_device(index);

        if let Some(page) = self.all_page.borrow().as_ref() {
            page.refresh(&self.model.borrow());
        }

        self.update_actions();
    }

    /// The device answered an option change.
    fn option_set(
        &self,
        id: &str,
        name: &str,
        key: &str,
        live: LiveOptions,
        error: Option<String>,
    ) {
        let Some(index) = self
            .model
            .borrow()
            .devices()
            .iter()
            .position(|device| device.id() == id)
        else {
            return;
        };

        self.model
            .borrow_mut()
            .option_result(id, key, error.is_none());

        match &error {
            Some(error) => self.toast(&strings::option_failed(name, error)),
            None if live.external.is_none() => {
                // The device shows its own colours again: send the current ones.
                let request = self
                    .model
                    .borrow()
                    .device(index)
                    .and_then(DeviceState::apply_request);

                if let Some(request) = request {
                    self.send(Request::Apply(request));
                }
            }
            None => {}
        }

        if let Some(slot) = self.live.borrow_mut().get_mut(index) {
            *slot = live.clone();
        }

        if let (Some(page), Some(device)) = (
            self.device_pages.borrow().get(index),
            self.model.borrow().device(index),
        ) {
            page.set_live(live, device);
        }

        self.update_actions();
    }

    fn on_all_action(&self, action: AllAction) {
        let requests = {
            let mut model = self.model.borrow_mut();

            match action {
                AllAction::On(on) => model.set_all_on(on),
                AllAction::Color(color) => model.set_all_color(color),
                AllAction::Brightness(percent) => model.set_all_brightness(percent),
                AllAction::Include(index, included) => {
                    model.set_included(index, included);
                    Vec::new()
                }
            }
        };

        self.send_all(requests);
        self.refresh_pages();
        self.update_actions();
    }

    fn update_actions(&self) {
        let ready = self.loaded.get() && !self.detecting.get();
        let dirty = ready && self.model.borrow().is_dirty();

        for (name, enabled) in [
            ("save", dirty),
            ("revert", dirty),
            ("detect", ready),
            ("import", ready),
            ("drivers", ready),
            ("profiles", ready),
        ] {
            if let Some(action) = self
                .window
                .lookup_action(name)
                .and_downcast::<gio::SimpleAction>()
            {
                action.set_enabled(enabled);
            }
        }
    }

    fn save(self: &Rc<Self>) {
        if !self.loaded.get() {
            return;
        }

        let model = self.model.borrow();
        self.send(Request::Save {
            config: model.to_config(),
            gui: model.to_gui_state(),
        });
    }

    fn revert(self: &Rc<Self>) {
        let revert = self.model.borrow_mut().revert();
        self.send_all(revert.requests);
        self.refresh_pages();
        self.refresh_network();
        self.update_actions();
        if revert.unsaved > 0 {
            self.toast(strings::REVERTED_UNSAVED);
        } else {
            self.toast(strings::REVERTED);
        }
        if revert.detect_again {
            self.detect();
        }
    }

    /// Detects the devices again after the machine wakes from sleep: USB
    /// devices come back with new device nodes, and the handles the worker
    /// holds no longer reach them. Without a system bus (or logind) nothing
    /// is watched.
    fn watch_sleep(self: &Rc<Self>) {
        let weak = Rc::downgrade(self);
        glib::spawn_future_local(async move {
            let Ok(connection) = gio::bus_get_future(gio::BusType::System).await else {
                return;
            };
            let Some(this) = weak.upgrade() else {
                return;
            };
            let subscription = connection.subscribe_to_signal(
                Some(LOGIN1_NAME),
                Some(LOGIN1_MANAGER),
                Some("PrepareForSleep"),
                Some(LOGIN1_PATH),
                None,
                gio::DBusSignalFlags::NONE,
                move |signal| {
                    // `true` before sleeping, `false` after waking
                    if signal.parameters.get::<(bool,)>() == Some((false,)) {
                        upgrade(&weak, |this| this.after_resume());
                    }
                },
            );
            *this.sleep_watch.borrow_mut() = Some(subscription);
        });
    }

    fn after_resume(self: &Rc<Self>) {
        let weak = Rc::downgrade(self);
        let woke = Instant::now();
        glib::timeout_add_local(RESUME_POLL, move || {
            let waited = woke.elapsed();
            let wait_more = waited < RESUME_SETTLE
                || (waited < RESUME_MAX_WAIT && processes::bootrgb_apply_running());
            if wait_more {
                return glib::ControlFlow::Continue;
            }
            upgrade(&weak, |this| this.detect());
            glib::ControlFlow::Break
        });
    }

    fn detect(self: &Rc<Self>) {
        if self.detecting.get() {
            return;
        }

        let config = self.model.borrow().detect_config();
        self.detecting.set(true);
        self.update_actions();
        self.send(Request::Detect { config });
    }

    fn focus_search(self: &Rc<Self>) {
        self.split.set_show_content(false);
        self.search.grab_focus();
    }

    fn import(self: &Rc<Self>) {
        let filter = gtk::FileFilter::new();
        filter.set_name(Some(strings::IMPORT_FILTER));
        filter.add_pattern("*.json");

        let filters = gio::ListStore::new::<gtk::FileFilter>();
        filters.append(&filter);

        let dialog = gtk::FileDialog::builder()
            .title(strings::IMPORT_TITLE)
            .modal(true)
            .filters(&filters)
            .default_filter(&filter)
            .build();

        if let Some(folder) = openrgb_profile_folder() {
            dialog.set_initial_folder(Some(&gio::File::for_path(folder)));
        }

        let weak = Rc::downgrade(self);
        dialog.open(Some(&self.window), gio::Cancellable::NONE, move |result| {
            let Some(path) = result.ok().and_then(|file| file.path()) else {
                return;
            };
            upgrade(&weak, |this| this.send(Request::Import { path }));
        });
    }

    /// Asks the worker for the profile list; the dialog opens when it comes.
    fn show_profiles(self: &Rc<Self>) {
        self.profiles_wanted.set(true);
        self.send(Request::ListProfiles);
    }

    fn profiles_listed(self: &Rc<Self>, names: Vec<String>) {
        *self.profile_names.borrow_mut() = names;

        if self.profiles_dialog.borrow().is_some() {
            self.fill_profile_list();
        } else if self.profiles_wanted.replace(false) {
            self.open_profiles_dialog();
        }
    }

    fn open_profiles_dialog(self: &Rc<Self>) {
        let page = adw::PreferencesPage::builder()
            .description(strings::PROFILES_DESCRIPTION)
            .build();

        let save_group = adw::PreferencesGroup::builder()
            .title(strings::PROFILE_SAVE_GROUP)
            .build();
        let entry = adw::EntryRow::builder()
            .title(strings::PROFILE_NAME)
            .build();
        let save = gtk::Button::builder()
            .label(strings::PROFILE_SAVE)
            .valign(gtk::Align::Center)
            .css_classes(["suggested-action"])
            .build();
        entry.add_suffix(&save);
        save_group.add(&entry);

        {
            let (weak, entry) = (Rc::downgrade(self), entry.clone());
            save.connect_clicked(move |_| {
                upgrade(&weak, |this| this.save_profile(entry.text().to_string()));
            });
        }
        {
            let weak = Rc::downgrade(self);
            entry.connect_entry_activated(move |entry| {
                upgrade(&weak, |this| this.save_profile(entry.text().to_string()));
            });
        }

        let list = adw::PreferencesGroup::builder()
            .title(strings::PROFILE_LIST_GROUP)
            .build();
        page.add(&save_group);
        page.add(&list);

        let dialog = adw::PreferencesDialog::builder()
            .title(strings::PROFILES_TITLE)
            .build();
        dialog.add(&page);

        let weak = Rc::downgrade(self);
        dialog.connect_closed(move |_| {
            upgrade(&weak, |this| {
                this.profiles_dialog.replace(None);
            });
        });

        *self.profiles_dialog.borrow_mut() = Some(ProfilesDialog {
            dialog: dialog.clone(),
            list,
            rows: Vec::new(),
        });
        self.fill_profile_list();
        dialog.present(Some(&self.window));
    }

    /// Lists the profiles in the open dialog: Load and Delete per profile.
    fn fill_profile_list(self: &Rc<Self>) {
        let mut guard = self.profiles_dialog.borrow_mut();
        let Some(state) = guard.as_mut() else {
            return;
        };

        for row in state.rows.drain(..) {
            state.list.remove(&row);
        }

        let names = self.profile_names.borrow().clone();

        if names.is_empty() {
            let row = adw::ActionRow::builder()
                .title(strings::PROFILE_NONE)
                .css_classes(["dim-label"])
                .build();
            state.list.add(&row);
            state.rows.push(row.upcast());
        }

        for name in names {
            let row = adw::ActionRow::builder().title(name.as_str()).build();
            let load = gtk::Button::builder()
                .label(strings::PROFILE_LOAD)
                .valign(gtk::Align::Center)
                .build();
            let delete = gtk::Button::builder()
                .icon_name("user-trash-symbolic")
                .tooltip_text(strings::PROFILE_DELETE_TOOLTIP)
                .valign(gtk::Align::Center)
                .css_classes(["flat"])
                .build();
            row.add_suffix(&load);
            row.add_suffix(&delete);

            {
                let (weak, name) = (Rc::downgrade(self), name.clone());
                load.connect_clicked(move |_| {
                    upgrade(&weak, |this| {
                        this.send(Request::LoadProfile { name: name.clone() })
                    });
                });
            }
            {
                let (weak, name) = (Rc::downgrade(self), name.clone());
                delete.connect_clicked(move |_| {
                    upgrade(&weak, |this| this.confirm_delete_profile(name.clone()));
                });
            }

            state.list.add(&row);
            state.rows.push(row.upcast());
        }
    }

    /// Saves the window's current settings (saved or not) as a profile,
    /// asking first when one of that name exists.
    fn save_profile(self: &Rc<Self>, name: String) {
        let name = name.trim().to_string();

        if let Err(error) = profiles::check_name(&name) {
            self.profile_toast(&error.to_string());
            return;
        }

        if !self.profile_names.borrow().contains(&name) {
            self.send_profile_save(name);
            return;
        }

        let dialog = adw::AlertDialog::new(Some(&strings::profile_replace_question(&name)), None);
        dialog.add_responses(&[
            ("cancel", strings::PROFILE_CANCEL),
            ("replace", strings::PROFILE_REPLACE),
        ]);
        dialog.set_response_appearance("replace", adw::ResponseAppearance::Destructive);
        dialog.set_default_response(Some("cancel"));
        dialog.set_close_response("cancel");

        let weak = Rc::downgrade(self);
        dialog.connect_response(None, move |_, response| {
            if response == "replace" {
                upgrade(&weak, |this| this.send_profile_save(name.clone()));
            }
        });
        self.present_over_profiles(&dialog);
    }

    fn send_profile_save(&self, name: String) {
        let config = self.model.borrow().to_config();
        self.send(Request::SaveProfile { name, config });
    }

    fn confirm_delete_profile(self: &Rc<Self>, name: String) {
        let dialog = adw::AlertDialog::new(Some(&strings::profile_delete_question(&name)), None);
        dialog.add_responses(&[
            ("cancel", strings::PROFILE_CANCEL),
            ("delete", strings::PROFILE_DELETE),
        ]);
        dialog.set_response_appearance("delete", adw::ResponseAppearance::Destructive);
        dialog.set_default_response(Some("cancel"));
        dialog.set_close_response("cancel");

        let weak = Rc::downgrade(self);
        dialog.connect_response(None, move |_, response| {
            if response == "delete" {
                upgrade(&weak, |this| {
                    this.send(Request::DeleteProfile { name: name.clone() })
                });
            }
        });
        self.present_over_profiles(&dialog);
    }

    /// Shows `dialog` over the profiles dialog when it is open.
    fn present_over_profiles(&self, dialog: &adw::AlertDialog) {
        match self.profiles_dialog.borrow().as_ref() {
            Some(state) => dialog.present(Some(&state.dialog)),
            None => dialog.present(Some(&self.window)),
        }
    }

    /// A toast in the profiles dialog when it is open, else in the window.
    fn profile_toast(&self, text: &str) {
        match self.profiles_dialog.borrow().as_ref() {
            Some(state) => state.dialog.add_toast(adw::Toast::new(text)),
            None => self.toast(text),
        }
    }

    fn show_drivers(self: &Rc<Self>) {
        let before = self.model.borrow().disabled_drivers().to_vec();

        let page = adw::PreferencesPage::builder()
            .description(strings::DRIVERS_DESCRIPTION)
            .build();

        for (vendor, names) in catalog::group_drivers(&drivers::names()) {
            let group = adw::PreferencesGroup::builder().title(vendor).build();

            for name in names {
                let row = adw::SwitchRow::builder()
                    .title(strings::driver_label(name))
                    .subtitle(strings::driver_subtitle(name))
                    .active(self.model.borrow().is_driver_enabled(name))
                    .build();

                let weak = Rc::downgrade(self);
                row.connect_active_notify(move |row| {
                    upgrade(&weak, |this| {
                        this.model
                            .borrow_mut()
                            .set_driver_enabled(name, row.is_active());
                        this.update_actions();
                    });
                });

                group.add(&row);
            }

            page.add(&group);
        }

        let dialog = adw::PreferencesDialog::builder()
            .title(strings::DRIVERS_TITLE)
            .search_enabled(true)
            .build();
        dialog.add(&page);

        let weak = Rc::downgrade(self);
        dialog.connect_closed(move |_| {
            upgrade(&weak, |this| {
                let changed = {
                    let model = this.model.borrow();
                    let mut now = model.disabled_drivers().to_vec();
                    let mut was = before.clone();
                    now.sort();
                    was.sort();
                    now != was
                };

                // The network page says which of its drivers are off.
                this.refresh_network();

                if changed {
                    this.detect();
                }
            });
        });

        dialog.present(Some(&self.window));
    }

    fn show_about(self: &Rc<Self>) {
        let dialog = adw::AboutDialog::builder()
            .application_name(strings::APP_NAME)
            .application_icon(strings::APP_ID)
            .version(env!("CARGO_PKG_VERSION"))
            .developer_name(strings::DEVELOPER)
            .comments(strings::APP_COMMENTS)
            .license_type(gtk::License::Gpl20)
            .build();
        dialog.add_acknowledgement_section(
            Some("OpenRGB"),
            &["OpenRGB contributors https://openrgb.org"],
        );
        dialog.present(Some(&self.window));
    }

    fn show_permission_problems(self: &Rc<Self>) {
        let body = format!(
            "{}\n\n{}",
            strings::PERMISSION_DIALOG_BODY,
            self.permission_problems.borrow().join("\n")
        );
        let dialog = adw::AlertDialog::new(Some(strings::PERMISSION_DIALOG_HEADING), Some(&body));
        dialog.add_response("close", strings::CLOSE);
        dialog.set_default_response(Some("close"));
        dialog.set_close_response("close");
        dialog.present(Some(&self.window));
    }

    /// Asks before closing with unsaved changes.
    fn confirm_close(self: &Rc<Self>) -> glib::Propagation {
        if self.close_confirmed.get() || !self.model.borrow().is_dirty() {
            return glib::Propagation::Proceed;
        }

        let dialog = adw::AlertDialog::new(Some(strings::CLOSE_HEADING), Some(strings::CLOSE_BODY));
        dialog.add_responses(&[
            ("cancel", strings::CANCEL),
            ("discard", strings::DISCARD),
            ("save", strings::SAVE),
        ]);
        dialog.set_response_appearance("discard", adw::ResponseAppearance::Destructive);
        dialog.set_response_appearance("save", adw::ResponseAppearance::Suggested);
        dialog.set_default_response(Some("save"));
        dialog.set_close_response("cancel");

        let weak = Rc::downgrade(self);
        dialog.connect_response(None, move |_, response| {
            upgrade(&weak, |this| match response {
                "save" => {
                    this.close_after_save.set(true);
                    this.save();
                }
                "discard" => {
                    // Show the saved colours again; the worker sends them
                    // before it stops.
                    let revert = this.model.borrow_mut().revert();
                    this.send_all(revert.requests);
                    this.close_confirmed.set(true);
                    this.window.close();
                }
                _ => {}
            });
        });

        dialog.present(Some(&self.window));
        glib::Propagation::Stop
    }
}

/// Whether a sidebar item matches the search: its title, subtitle, tooltip
/// (vendor and full location) or section title.
fn item_matches(item: &adw::SidebarItem, query: &str) -> bool {
    let section = item
        .section()
        .and_then(|section| section.title())
        .unwrap_or_default();
    let title = item.title().unwrap_or_default();
    let subtitle = item.subtitle().unwrap_or_default();
    let tooltip = item.tooltip().unwrap_or_default();

    catalog::matches_query(query, &[&title, &subtitle, &tooltip, &section])
}

fn openrgb_profile_folder() -> Option<PathBuf> {
    let base = std::env::var_os("XDG_CONFIG_HOME")
        .map(PathBuf::from)
        .filter(|dir| dir.is_absolute())
        .or_else(|| std::env::var_os("HOME").map(|home| PathBuf::from(home).join(".config")))?;
    let folder = base.join("OpenRGB/profiles");
    folder.is_dir().then_some(folder)
}

fn load_css() {
    let Some(display) = gtk::gdk::Display::default() else {
        return;
    };

    let provider = gtk::CssProvider::new();
    provider.load_from_string(CSS);
    gtk::style_context_add_provider_for_display(
        &display,
        &provider,
        gtk::STYLE_PROVIDER_PRIORITY_APPLICATION,
    );
}
