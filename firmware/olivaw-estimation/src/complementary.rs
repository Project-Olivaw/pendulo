//! Complementary filter: the gyro for fast changes, the accelerometer for slow ones.

use crate::accel_angle_rad;

/// One state, one line: equation (4). Keeps a constant error of `tau` times the gyro bias.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Complementary {
    tau_s: f32,
    theta_rad: f32,
}

impl Complementary {
    /// `tau_s`: below this time scale the gyro is trusted, above it the accelerometer.
    #[must_use]
    pub const fn new(tau_s: f32, theta_rad: f32) -> Self {
        Self { tau_s, theta_rad }
    }

    /// One sample. Returns the new tilt.
    pub fn update(&mut self, gyro_rad_s: f32, ax: f32, az: f32, dt_s: f32) -> f32 {
        let a = self.tau_s / (self.tau_s + dt_s);
        self.theta_rad = a * (self.theta_rad + gyro_rad_s * dt_s) + (1.0 - a) * accel_angle_rad(ax, az);
        self.theta_rad
    }

    /// The estimate.
    #[must_use]
    pub const fn theta_rad(&self) -> f32 {
        self.theta_rad
    }

    /// Start again from a known tilt.
    pub fn reset(&mut self, theta_rad: f32) {
        self.theta_rad = theta_rad;
    }
}
