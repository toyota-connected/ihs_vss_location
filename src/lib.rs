// SPDX-FileCopyrightText: 2026 Toyota Connected North America
// SPDX-License-Identifier: Apache-2.0

//! Vehicle speed and yaw rate from a KUKSA databroker, as a measurement source
//! for ivi-homescreen's location service (`ihs/location.h`).
//!
//! The service fuses them with GNSS through one of its filters. Either signal
//! may be missing: the source delivers what the vehicle has.

mod config;
mod ffi;
mod ihs;
mod signal;
mod source;

#[rustfmt::skip]
#[allow(clippy::all, missing_docs)]
#[path = "kuksa.val.v2.rs"]
mod kuksa;

pub use ffi::*;

/// One line on stderr, as the location service itself logs. Never given a
/// token, a position, a speed or text from the databroker.
macro_rules! log {
    ($($arg:tt)*) => { eprintln!("[ihs_vss_location] {}", format_args!($($arg)*)) };
}
pub(crate) use log;

#[cfg(test)]
mod tests;
