// SPDX-License-Identifier: GPL-2.0-or-later
//
//! The crate-wide error type.

use std::fmt;
use std::io;

/// Errors returned by devices, detection helpers and the configuration code.
#[derive(Debug)]
pub enum Error {
    /// An I/O error, with a short description of what was being done.
    Io { context: String, source: io::Error },
    /// The device or driver does not support the request.
    Unsupported(String),
    /// The device answered, but not the way the protocol expects.
    Protocol(String),
    /// A configuration or profile file is malformed.
    Config(String),
    /// Something that was asked for does not exist.
    NotFound(String),
}

impl Error {
    /// Wraps an I/O error with a description of the failed operation.
    pub fn io(context: impl Into<String>, source: io::Error) -> Error {
        Error::Io {
            context: context.into(),
            source,
        }
    }

    pub fn unsupported(message: impl Into<String>) -> Error {
        Error::Unsupported(message.into())
    }

    pub fn protocol(message: impl Into<String>) -> Error {
        Error::Protocol(message.into())
    }

    pub fn config(message: impl Into<String>) -> Error {
        Error::Config(message.into())
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Io { context, source } if context.is_empty() => write!(f, "{source}"),
            Error::Io { context, source } => write!(f, "{context}: {source}"),
            Error::Unsupported(message) => write!(f, "not supported: {message}"),
            Error::Protocol(message) => write!(f, "protocol error: {message}"),
            Error::Config(message) => write!(f, "{message}"),
            Error::NotFound(message) => write!(f, "not found: {message}"),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Error::Io { source, .. } => Some(source),
            _ => None,
        }
    }
}

impl From<io::Error> for Error {
    fn from(source: io::Error) -> Error {
        Error::Io {
            context: String::new(),
            source,
        }
    }
}
