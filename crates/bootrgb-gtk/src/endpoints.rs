// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The network devices the user enters by hand: the `endpoints` section of
//! the configuration, one list per network driver. Only the address and
//! the port are edited here; every other member of an entry (tokens, names,
//! zone counts) and every entry of other drivers is kept as it is.

use bootrgb_core::json::Value;
use bootrgb_core::Config;

/// A driver that talks to lamps over the network and reads its devices from
/// `endpoints.<name>`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NetworkDriver {
    pub name: &'static str,
    /// The port the driver uses when an entry has none.
    pub default_port: u16,
}

/// The network drivers the page offers, in page order: only those that
/// read their lamps from `endpoints.<driver>` as a list of address/port
/// objects. The other network drivers still read their own, older
/// configuration shapes (see README.md) or need a pairing token the page
/// cannot obtain (nanoleaf, philips_hue), so entries made here would be
/// saved but ignored.
pub const NETWORK_DRIVERS: &[NetworkDriver] = &[NetworkDriver {
    name: "elgato_keylight",
    default_port: 9123,
}];

/// Member names that hold the address, in order of preference; a new entry
/// uses the first.
const HOST_KEYS: [&str; 3] = ["ip", "host", "address"];
const PORT_KEY: &str = "port";

/// The network drivers that are registered, in page order.
pub fn registered_network_drivers(registered: &[&str]) -> Vec<NetworkDriver> {
    NETWORK_DRIVERS
        .iter()
        .filter(|driver| registered.contains(&driver.name))
        .copied()
        .collect()
}

/// One configured device of a network driver.
#[derive(Clone, Debug, PartialEq)]
pub struct Endpoint {
    value: Value,
}

impl Endpoint {
    /// A new entry with an empty address.
    pub fn new(port: u16) -> Endpoint {
        Endpoint {
            value: Value::Object(vec![
                (HOST_KEYS[0].into(), Value::String(String::new())),
                (PORT_KEY.into(), Value::Number(f64::from(port))),
            ]),
        }
    }

    pub fn from_value(value: Value) -> Endpoint {
        Endpoint { value }
    }

    pub fn value(&self) -> &Value {
        &self.value
    }

    /// The address: a plain string entry, or the first address member of an
    /// object entry.
    pub fn host(&self) -> &str {
        match &self.value {
            Value::String(host) => host,
            Value::Object(_) => HOST_KEYS
                .iter()
                .find_map(|key| self.value.get(key).and_then(Value::as_str))
                .unwrap_or(""),
            _ => "",
        }
    }

    /// The port, when the entry has a valid one.
    pub fn port(&self) -> Option<u16> {
        self.value
            .get(PORT_KEY)
            .and_then(Value::as_f64)
            .filter(|port| port.fract() == 0.0 && (1.0..=65535.0).contains(port))
            .map(|port| port as u16)
    }

    /// Whether the GUI can edit this entry at all (other JSON values are
    /// kept but shown read-only).
    pub fn is_editable(&self) -> bool {
        matches!(self.value, Value::String(_) | Value::Object(_))
    }

    pub fn set_host(&mut self, host: &str) {
        match &mut self.value {
            Value::String(old) => *old = host.to_string(),
            Value::Object(members) => {
                let existing = HOST_KEYS.iter().find_map(|key| {
                    members
                        .iter()
                        .position(|(name, value)| name == key && matches!(value, Value::String(_)))
                });

                match existing {
                    Some(position) => members[position].1 = Value::String(host.to_string()),
                    None => members.insert(0, (HOST_KEYS[0].into(), Value::String(host.into()))),
                }
            }
            _ => {}
        }
    }

    /// Sets the port; a plain string entry becomes an object.
    pub fn set_port(&mut self, port: u16) {
        if let Value::String(host) = &self.value {
            self.value = Value::Object(vec![(HOST_KEYS[0].into(), Value::String(host.clone()))]);
        }

        if let Value::Object(members) = &mut self.value {
            let port = Value::Number(f64::from(port));

            match members.iter_mut().find(|(name, _)| name == PORT_KEY) {
                Some((_, value)) => *value = port,
                None => members.push((PORT_KEY.into(), port)),
            }
        }
    }
}

/// The entries of `driver` in `config`.
pub fn endpoints(config: &Config, driver: &str) -> Vec<Endpoint> {
    config
        .endpoints(driver)
        .iter()
        .cloned()
        .map(Endpoint::from_value)
        .collect()
}

/// Replaces the entries of `driver`. An empty list removes the driver's
/// member unless `keep_empty` is set (the saved file had one), so adding and
/// removing an entry is not a change.
pub fn set_endpoints(config: &mut Config, driver: &str, list: &[Endpoint], keep_empty: bool) {
    let position = config.endpoints.iter().position(|(name, _)| name == driver);

    if list.is_empty() && !keep_empty {
        if let Some(position) = position {
            config.endpoints.remove(position);
        }
        return;
    }

    let value = Value::Array(list.iter().map(|entry| entry.value.clone()).collect());

    match position {
        Some(position) => config.endpoints[position].1 = value,
        None => config.endpoints.push((driver.to_string(), value)),
    }
}

/// Whether `host` looks like an address the drivers can use: a non-empty
/// name or IP address without spaces, schemes or paths.
pub fn is_valid_host(host: &str) -> bool {
    let host = host.trim();
    !host.is_empty()
        && host.len() <= 253
        && host
            .chars()
            .all(|character| character.is_ascii_alphanumeric() || ".-_:[]".contains(character))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config(text: &str) -> Config {
        Config::parse(text).unwrap()
    }

    #[test]
    fn reads_hosts_and_ports() {
        let config = config(
            r#"{"version": 1, "devices": [], "endpoints": {
                "nanoleaf": [{"ip": "10.0.0.5", "port": 16021, "auth_token": "x"}],
                "lifx": ["10.0.0.9", {"host": "lamp.lan"}, 7, {"address": "b", "port": 70000}]
            }}"#,
        );

        let nanoleaf = endpoints(&config, "nanoleaf");
        assert_eq!(nanoleaf.len(), 1);
        assert_eq!(nanoleaf[0].host(), "10.0.0.5");
        assert_eq!(nanoleaf[0].port(), Some(16021));

        let lifx = endpoints(&config, "lifx");
        assert_eq!(lifx[0].host(), "10.0.0.9");
        assert_eq!(lifx[0].port(), None);
        assert_eq!(lifx[1].host(), "lamp.lan");
        assert!(!lifx[2].is_editable());
        assert_eq!(lifx[2].host(), "");
        assert_eq!(lifx[3].host(), "b");
        assert_eq!(lifx[3].port(), None, "out of range");
        assert!(endpoints(&config, "yeelight").is_empty());
    }

    #[test]
    fn edits_keep_other_members() {
        let config = config(
            r#"{"version": 1, "devices": [], "endpoints": {
                "nanoleaf": [{"auth_token": "x", "host": "old", "port": 1}]
            }}"#,
        );

        let mut entry = endpoints(&config, "nanoleaf").remove(0);
        entry.set_host("10.0.0.7");
        entry.set_port(16021);

        assert_eq!(
            entry.value(),
            &Value::Object(vec![
                ("auth_token".into(), Value::String("x".into())),
                ("host".into(), Value::String("10.0.0.7".into())),
                ("port".into(), Value::Number(16021.0)),
            ])
        );
    }

    #[test]
    fn plain_entries_become_objects_for_a_port() {
        let mut entry = Endpoint::from_value(Value::String("lamp".into()));
        entry.set_host("lamp2");
        assert_eq!(entry.value(), &Value::String("lamp2".into()));
        entry.set_port(56700);
        assert_eq!(entry.host(), "lamp2");
        assert_eq!(entry.port(), Some(56700));

        let mut fresh = Endpoint::new(9123);
        assert_eq!(fresh.host(), "");
        assert_eq!(fresh.port(), Some(9123));
        fresh.set_host("light");
        assert_eq!(
            fresh.value(),
            &Value::Object(vec![
                ("ip".into(), Value::String("light".into())),
                ("port".into(), Value::Number(9123.0)),
            ])
        );
    }

    #[test]
    fn setting_lists_adds_and_removes_members() {
        let mut config = Config::default();
        set_endpoints(&mut config, "lifx", &[Endpoint::new(56700)], false);
        assert_eq!(endpoints(&config, "lifx").len(), 1);
        assert_eq!(config.endpoints.len(), 1);

        set_endpoints(&mut config, "lifx", &[], false);
        assert!(config.endpoints.is_empty());

        set_endpoints(&mut config, "lifx", &[], true);
        assert_eq!(
            config.endpoints,
            vec![("lifx".to_string(), Value::Array(Vec::new()))]
        );
    }

    #[test]
    fn hosts() {
        assert!(is_valid_host("192.168.1.50"));
        assert!(is_valid_host("lamp.local"));
        assert!(is_valid_host("[fe80::1]"));
        assert!(!is_valid_host(""));
        assert!(!is_valid_host("  "));
        assert!(!is_valid_host("http://lamp/"));
        assert!(!is_valid_host("two words"));
    }

    #[test]
    fn every_network_driver_is_registered() {
        let names = bootrgb_core::drivers::names();
        assert_eq!(
            registered_network_drivers(&names).len(),
            NETWORK_DRIVERS.len()
        );
    }
}
