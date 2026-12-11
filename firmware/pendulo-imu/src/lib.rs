//! The MPU-6500 (GY-6500 module) over I2C, answering in the robot's axes and in SI units.
//!
//! The chip is mounted flat under the battery tray, upside down. `hardware/params.toml` says which
//! chip axis points forward and which points up; [`Mounting`] turns raw counts into what the tilt
//! filters expect. The ICM-42688-P the roadmap names is not supported yet: it is not owned.
#![no_std]
#![forbid(unsafe_code)]

mod driver;
mod mounting;
pub mod regs;

pub use driver::{Config, Error, Mpu6500, Sample, decode};
pub use mounting::{Mounting, Reading};
