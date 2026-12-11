//! Extended Kalman filter. Same state; the measurement is the raw accelerometer vector, and the
//! robot's own forward acceleration is part of the measurement model.

use crate::{Covariance, G_M_S2, Noise};

/// The filter that survives driving: it is told how hard the robot accelerates (the firmware
/// commanded it), so it does not mistake that for a lean. Equations (12) and (13).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ekf {
    noise: Noise,
    theta_rad: f32,
    bias_rad_s: f32,
    p: Covariance,
}

impl Ekf {
    /// `noise.r` is the variance of each accelerometer axis, (m/s2)2.
    #[must_use]
    pub const fn new(noise: Noise, theta_rad: f32, bias_rad_s: f32, p: Covariance) -> Self {
        Self {
            noise,
            theta_rad,
            bias_rad_s,
            p,
        }
    }

    /// One sample. `accel_forward_m_s2` is the acceleration of the axle along the floor.
    /// Returns the new tilt.
    pub fn update(&mut self, gyro_rad_s: f32, ax: f32, az: f32, accel_forward_m_s2: f32, dt_s: f32) -> f32 {
        self.theta_rad += (gyro_rad_s - self.bias_rad_s) * dt_s;
        self.p.predict(self.noise.q_theta, self.noise.q_bias, dt_s);
        let (g, a, r) = (G_M_S2, accel_forward_m_s2, self.noise.r);
        let (s, c) = (libm::sinf(self.theta_rad), libm::cosf(self.theta_rad));
        // What the accelerometer should read, and how that changes with tilt.
        let (hx, hz) = (-g * s + a * c, g * c + a * s);
        let (jx, jz) = (-g * c - a * s, -g * s + a * c);
        let (yx, yz) = (ax - hx, az - hz);
        // S = H P H' + R with H = [[jx, 0], [jz, 0]], inverted by hand.
        let p00 = self.p.p00;
        let (s00, s01, s11) = (jx * p00 * jx + r, jx * p00 * jz, jz * p00 * jz + r);
        let det = s00 * s11 - s01 * s01;
        if det <= 0.0 || !det.is_finite() {
            return self.theta_rad; // r > 0 makes S positive definite; this only guards bad input
        }
        let (i00, i01, i11) = (s11 / det, -s01 / det, s00 / det);
        // K = P H' S^-1: row 0 moves the tilt, row 1 the bias.
        let (a0, b0, a1, b1) = (p00 * jx, p00 * jz, self.p.p10 * jx, self.p.p10 * jz);
        let (k00, k01) = (a0 * i00 + b0 * i01, a0 * i01 + b0 * i11);
        let (k10, k11) = (a1 * i00 + b1 * i01, a1 * i01 + b1 * i11);
        self.theta_rad += k00 * yx + k01 * yz;
        self.bias_rad_s += k10 * yx + k11 * yz;
        self.p.correct(k00 * jx + k01 * jz, k10 * jx + k11 * jz);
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
