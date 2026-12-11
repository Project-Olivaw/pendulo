//! The wire format of the `olivaw-pilot` phone app, so the app that drives the Olivaw car drives
//! this robot too.
//!
//! Three things cross the BLE link: drive frames (text), control opcodes and a 19-byte telemetry
//! frame. The format is defined in `olivaw-fw` (`olivaw-drive::parse_frame`,
//! `olivaw-proto::Control`, `olivaw-proto::Telemetry`). It is written out again here, instead of
//! depending on that repository by path, so that this one builds on its own; the tests pin the
//! bytes to the fixture `olivaw-proto` and the app's TypeScript decoder share.
#![no_std]
#![forbid(unsafe_code)]

mod control;
mod drive;
mod telemetry;

pub use control::{Control, ControlError};
pub use drive::{DriveError, STICK_MAX, Stick, parse_drive};
pub use telemetry::{Flags, TELEMETRY_LEN, Telemetry};

/// The GATT service the app looks for.
pub const SERVICE_UUID: &str = "12345678-1234-5678-1234-56789abcdef0";
/// Drive characteristic: write, write without response.
pub const DRIVE_UUID: &str = "12345678-1234-5678-1234-56789abcdef1";
/// Telemetry characteristic: read, notify.
pub const TELEMETRY_UUID: &str = "12345678-1234-5678-1234-56789abcdef2";
/// Control characteristic: write, write without response.
pub const CONTROL_UUID: &str = "12345678-1234-5678-1234-56789abcdef3";
