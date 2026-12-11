//! Board support for Péndulo on the ESP32 DevKit V1 (ESP32-WROOM-32D).
//!
//! The only crate that knows which GPIO does what. It must agree with `hardware/params.toml`,
//! which the wiring diagram and the manual are drawn from: `board.rs` refuses to compile if a pin
//! number here differs from the generated constants.
//!
//! **Compiled, never run.** No robot has been built. The step pulse timing in particular has not
//! been seen on a logic analyser.
#![no_std]

pub mod battery;
pub mod board;
pub mod i2c;
pub mod steppers;

pub use board::{BOARD_NAME, Board, BoardError};
