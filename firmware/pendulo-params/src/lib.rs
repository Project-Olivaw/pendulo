//! Constants shared by the simulator and the firmware.
//!
//! `generated.rs` is written by `cd sim && uv run pendulo codegen` from `hardware/params.toml` and
//! `hardware/cad/mass.toml`. Nothing here is typed by hand, so the gains the firmware runs are the
//! gains the simulator tested.
#![no_std]
#![forbid(unsafe_code)]

#[rustfmt::skip]
#[allow(clippy::unreadable_literal, clippy::excessive_precision)]
mod generated;
pub use generated::*;

/// Standard gravity, m/s2: what the filters assume.
pub const G_M_S2: f32 = 9.806_65;
