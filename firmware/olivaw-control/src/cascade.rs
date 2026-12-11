//! Two PID loops: speed outside, tilt inside.

use crate::Pid;

/// The four gains of `docs/derivations/02-pid.md` and the limit between the loops.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CascadeGains {
    /// Tilt loop, m/s2 per rad.
    pub kp: f32,
    /// Tilt loop, m/s2 per rad/s.
    pub kd: f32,
    /// Speed loop, rad per m/s.
    pub kp_v: f32,
    /// Speed loop, rad per m.
    pub ki_v: f32,
    /// Largest lean the speed loop may ask for, rad.
    pub theta_ref_max: f32,
}

/// The outer loop turns a speed error into a lean; the inner loop turns a lean error into a wheel
/// acceleration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cascade {
    outer: Pid,
    inner: Pid,
}

impl Cascade {
    /// `accel_max`: the limit of the output, m/s2.
    #[must_use]
    pub const fn new(g: CascadeGains, accel_max: f32) -> Self {
        Self {
            outer: Pid::new(g.kp_v, g.ki_v, 0.0, g.theta_ref_max),
            inner: Pid::new(g.kp, 0.0, g.kd, accel_max),
        }
    }

    /// One step. Returns the wheel acceleration.
    pub fn update(&mut self, theta: f32, theta_dot: f32, v: f32, v_ref: f32, dt_s: f32) -> f32 {
        let theta_ref = self.outer.update(v_ref - v, 0.0, dt_s);
        self.inner.update(theta - theta_ref, theta_dot, dt_s)
    }

    /// Forget both integrals.
    pub fn reset(&mut self) {
        self.outer.reset();
        self.inner.reset();
    }
}
