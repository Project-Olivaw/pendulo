//! Tilt of a balancing body from one gyro axis and two accelerometer axes.
//!
//! Three filters, each fixing the main fault of the one before. The derivation, with worked numbers
//! that the tests of this crate repeat, is `docs/derivations/04-tilt-filters.md`.
//!
//! Conventions: tilt is positive leaning forward, rad. `ax` points forward and `az` up in the body
//! frame, m/s2, as specific force (standing still: `ax = 0`, `az = +g`). `gyro` is the pitch rate.
#![no_std]
#![forbid(unsafe_code)]

mod complementary;
mod ekf;
mod kalman;

pub use complementary::Complementary;
pub use ekf::Ekf;
pub use kalman::{Covariance, Kalman};

/// Standard gravity, m/s2.
pub const G_M_S2: f32 = 9.806_65;

/// Tilt from the direction of gravity alone: equation (1). Wrong while the robot accelerates.
#[must_use]
pub fn accel_angle_rad(ax: f32, az: f32) -> f32 {
    libm::atan2f(-ax, az)
}

/// What every filter here needs to be told about its noise. Computed by the simulator from the
/// IMU's numbers (equations 16 to 18), never tuned by hand.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Noise {
    /// Variance added to the tilt per second, rad2/s.
    pub q_theta: f32,
    /// Variance added to the gyro bias per second, (rad/s)2/s.
    pub q_bias: f32,
    /// Variance of the measurement: rad2 for [`Kalman`], (m/s2)2 per axis for [`Ekf`].
    pub r: f32,
}
