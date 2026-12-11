//! The controllers of a wheeled inverted pendulum whose input is a wheel acceleration.
//!
//! The derivations are `docs/derivations/02-pid.md` and `03-lqr.md`. Nothing here knows a gain:
//! they arrive as arguments, computed by the simulator.
//!
//! Units: tilt rad, rates rad/s, positions m, speeds m/s, output m/s2 of wheel rim acceleration.
#![no_std]
#![forbid(unsafe_code)]

mod cascade;
mod pid;
mod shaping;

pub use cascade::{Cascade, CascadeGains};
pub use pid::Pid;
pub use shaping::{Reference, SpeedRamp};

/// `v` limited to `-limit ..= limit`. A NaN comes out as zero: a controller must never pass one on.
#[must_use]
pub fn clamp(v: f32, limit: f32) -> f32 {
    if v.is_nan() {
        return 0.0;
    }
    v.clamp(-limit, limit)
}

/// State feedback `u = -K (s - s_ref)`, clamped. `K` comes from the LQR.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StateFeedback {
    /// Gains on tilt, tilt rate, position and speed.
    pub k: [f32; 4],
    /// Largest output, m/s2.
    pub out_max: f32,
}

impl StateFeedback {
    /// The wheel acceleration for this state and reference.
    #[must_use]
    pub fn update(&self, theta: f32, theta_dot: f32, x: f32, v: f32, x_ref: f32, v_ref: f32) -> f32 {
        let k = self.k;
        clamp(
            -(k[0] * theta + k[1] * theta_dot + k[2] * (x - x_ref) + k[3] * (v - v_ref)),
            self.out_max,
        )
    }
}
