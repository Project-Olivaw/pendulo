//! Every decision Péndulo makes, with no hardware in it.
//!
//! The firmware binary reads the IMU, calls [`Core::tick`] 250 times a second and plays the step
//! bursts it gets back. Whether the motors may run at all is decided here, and the tests in
//! `tests/safety.rs` are the safety contract:
//!
//! - it boots disarmed, with the drivers disabled;
//! - balancing starts only after arming, and only once the body is held upright and still;
//! - a tilt beyond the limit, a silent IMU or a speed pinned at its limit switches the motors off;
//! - a silent phone centres the stick (the robot keeps balancing, on the spot);
//! - stop works from every state, always.
//!
//! The safe state is "drivers disabled": the wheels turn freely and the robot tips onto a bumper.
#![no_std]
#![forbid(unsafe_code)]

mod battery;
pub mod cli;
mod core;
mod drive;
mod estimate;
mod mode;

pub use crate::core::{Core, Output, Status};
pub use battery::Battery;
pub use estimate::{Estimators, ImuReading, Tilt};
pub use mode::{ArmRefused, ControllerKind, EstimatorKind, Fault, Mode};
