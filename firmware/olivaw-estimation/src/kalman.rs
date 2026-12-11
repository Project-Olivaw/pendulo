//! Linear Kalman filter. State: tilt and gyro bias. Measurement: the accelerometer angle.

use crate::{Noise, accel_angle_rad};

/// The 2 x 2 covariance of `[tilt, bias]`, row by row.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Covariance {
    /// Variance of the tilt.
    pub p00: f32,
    /// Tilt against bias.
    pub p01: f32,
    /// Bias against tilt.
    pub p10: f32,
    /// Variance of the bias.
    pub p11: f32,
}

impl Covariance {
    /// No correlation yet: just how wrong each state may be.
    #[must_use]
    pub const fn diagonal(theta_var: f32, bias_var: f32) -> Self {
        Self {
            p00: theta_var,
            p01: 0.0,
            p10: 0.0,
            p11: bias_var,
        }
    }

    /// The predict step, shared with the EKF: equations (7) and (8).
    pub(crate) fn predict(&mut self, q_theta: f32, q_bias: f32, dt: f32) {
        self.p00 += dt * (dt * self.p11 - self.p01 - self.p10 + q_theta);
        self.p01 -= dt * self.p11;
        self.p10 -= dt * self.p11;
        self.p11 += q_bias * dt;
    }

    /// `P <- (I - K H) P` when only the first column of `K H` is not zero: `g0`, `g1`.
    pub(crate) fn correct(&mut self, g0: f32, g1: f32) {
        let (p00, p01) = (self.p00, self.p01);
        self.p00 = p00 - g0 * p00;
        self.p01 = p01 - g0 * p01;
        self.p10 -= g1 * p00;
        self.p11 -= g1 * p01;
    }
}

/// Estimates the gyro bias, so the constant error of the complementary filter goes away. Still
/// believes the accelerometer angle, so it is fooled while the robot accelerates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Kalman {
    noise: Noise,
    theta_rad: f32,
    bias_rad_s: f32,
    p: Covariance,
}

impl Kalman {
    /// `noise.r` is the variance of the accelerometer angle, rad2.
    #[must_use]
    pub const fn new(noise: Noise, theta_rad: f32, bias_rad_s: f32, p: Covariance) -> Self {
        Self {
            noise,
            theta_rad,
            bias_rad_s,
            p,
        }
    }

    /// One sample: predict with the gyro, correct with the accelerometer. Returns the new tilt.
    pub fn update(&mut self, gyro_rad_s: f32, ax: f32, az: f32, dt_s: f32) -> f32 {
        self.theta_rad += (gyro_rad_s - self.bias_rad_s) * dt_s;
        self.p.predict(self.noise.q_theta, self.noise.q_bias, dt_s);
        // Equations (9) to (11). H = [1 0], so S is a scalar and nothing is inverted.
        let y = accel_angle_rad(ax, az) - self.theta_rad;
        let s = self.p.p00 + self.noise.r;
        let (k0, k1) = (self.p.p00 / s, self.p.p10 / s);
        self.theta_rad += k0 * y;
        self.bias_rad_s += k1 * y;
        self.p.correct(k0, k1);
        self.theta_rad
    }

    /// The estimate.
    #[must_use]
    pub const fn theta_rad(&self) -> f32 {
        self.theta_rad
    }

    /// The gyro bias it has found.
    #[must_use]
    pub const fn bias_rad_s(&self) -> f32 {
        self.bias_rad_s
    }

    /// How sure it is.
    #[must_use]
    pub const fn covariance(&self) -> Covariance {
        self.p
    }

    /// Start again from a known tilt and bias.
    pub fn reset(&mut self, theta_rad: f32, bias_rad_s: f32, p: Covariance) {
        (self.theta_rad, self.bias_rad_s, self.p) = (theta_rad, bias_rad_s, p);
    }
}
