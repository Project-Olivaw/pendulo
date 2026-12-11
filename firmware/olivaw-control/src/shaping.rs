//! What goes into the controller (a reference it can follow) and what comes out of it (a speed the
//! stepper can follow).

use crate::clamp;

/// Turns the stick's speed request into a speed and a position reference.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Reference {
    accel: f32,
    /// Speed reference, m/s.
    pub v: f32,
    /// Position reference, m.
    pub x: f32,
}

impl Reference {
    /// `accel_m_s2`: how fast the speed reference may change.
    #[must_use]
    pub const fn new(accel_m_s2: f32) -> Self {
        Self {
            accel: accel_m_s2,
            v: 0.0,
            x: 0.0,
        }
    }

    /// Move towards `v_wanted`.
    pub fn update(&mut self, v_wanted: f32, dt_s: f32) {
        self.v += clamp(v_wanted - self.v, self.accel * dt_s);
        self.x += self.v * dt_s;
    }

    /// Stand still at `x`.
    pub fn reset(&mut self, x: f32) {
        (self.v, self.x) = (0.0, x);
    }
}

/// The stepper as the model sees it: the commanded acceleration integrated into a wheel speed,
/// inside the acceleration and speed limits (`docs/derivations/05-steps.md`, equation 1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpeedRamp {
    accel_max: f32,
    speed_max: f32,
    /// Wheel rim speed relative to the body, m/s.
    pub v: f32,
    /// Its integral, m.
    pub x: f32,
    /// The last update wanted more speed than the limit.
    pub saturated: bool,
}

impl SpeedRamp {
    /// The two limits.
    #[must_use]
    pub const fn new(accel_max: f32, speed_max: f32) -> Self {
        Self {
            accel_max,
            speed_max,
            v: 0.0,
            x: 0.0,
            saturated: false,
        }
    }

    /// One step. Returns the acceleration that really happened.
    pub fn update(&mut self, u: f32, dt_s: f32) -> f32 {
        let wanted = self.v + clamp(u, self.accel_max) * dt_s;
        self.saturated = wanted.abs() > self.speed_max;
        let v_new = clamp(wanted, self.speed_max);
        let applied = (v_new - self.v) / dt_s;
        self.x += f32::midpoint(self.v, v_new) * dt_s;
        self.v = v_new;
        applied
    }

    /// Stopped, at zero.
    pub fn reset(&mut self) {
        (self.v, self.x, self.saturated) = (0.0, 0.0, false);
    }
}
