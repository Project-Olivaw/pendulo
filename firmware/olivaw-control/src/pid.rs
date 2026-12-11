//! PID whose derivative is a measured rate and whose integrator stops while the output is
//! saturated.

use crate::clamp;

/// See the algorithm in `docs/derivations/02-pid.md`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pid {
    kp: f32,
    ki: f32,
    kd: f32,
    out_max: f32,
    integral: f32,
}

impl Pid {
    /// Gains and the output limit.
    #[must_use]
    pub const fn new(kp: f32, ki: f32, kd: f32, out_max: f32) -> Self {
        Self {
            kp,
            ki,
            kd,
            out_max,
            integral: 0.0,
        }
    }

    /// One step. `rate` is the measured derivative of the controlled variable (the gyro), so
    /// nothing is differentiated here.
    pub fn update(&mut self, error: f32, rate: f32, dt_s: f32) -> f32 {
        let candidate = self.integral + error * dt_s;
        let out = self.kp * error + self.ki * candidate + self.kd * rate;
        if !out.is_finite() {
            return 0.0;
        }
        if out.abs() <= self.out_max {
            self.integral = candidate;
            return out;
        }
        // Saturated. Integrate only if the error is pulling the output back from the limit.
        if (out > 0.0) != (error > 0.0) {
            self.integral = candidate;
        }
        clamp(out, self.out_max)
    }

    /// The integral of the error so far.
    #[must_use]
    pub const fn integral(&self) -> f32 {
        self.integral
    }

    /// Forget the integral.
    pub fn reset(&mut self) {
        self.integral = 0.0;
    }
}
