//! From chip axes and counts to the robot's axes and SI units.

use crate::{Config, Sample};

/// Degrees to radians.
const RAD_PER_DEG: f32 = core::f32::consts::PI / 180.0;

/// What the tilt filters need, in the robot frame.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Reading {
    /// Pitch rate, rad/s, positive leaning forward.
    pub gyro_rad_s: f32,
    /// Specific force along the body's forward axis, m/s2.
    pub ax_m_s2: f32,
    /// Specific force along the body's up axis, m/s2 (`+g` standing still).
    pub az_m_s2: f32,
}

impl Reading {
    /// False if any value is NaN or infinite.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        self.gyro_rad_s.is_finite() && self.ax_m_s2.is_finite() && self.az_m_s2.is_finite()
    }
}

/// Which chip axis is which, and the scale factors.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mounting {
    /// Chip axis (0 = x) and sign that point forward.
    pub forward: (usize, f32),
    /// Chip axis and sign that point up.
    pub up: (usize, f32),
    /// Gyro axis and sign for the pitch rate.
    pub pitch: (usize, f32),
    /// m/s2 per count.
    pub accel_scale: f32,
    /// rad/s per count.
    pub gyro_scale: f32,
}

impl Mounting {
    /// The mounting in `hardware/params.toml`, for the ranges of `cfg`.
    #[must_use]
    pub fn robot(cfg: Config) -> Self {
        Self {
            forward: pendulo_params::IMU_FORWARD,
            up: pendulo_params::IMU_UP,
            pitch: pendulo_params::IMU_PITCH,
            accel_scale: pendulo_params::G_M_S2 / cfg.accel_lsb_per_g,
            gyro_scale: RAD_PER_DEG / cfg.gyro_lsb_per_dps,
        }
    }

    /// One sample in the robot frame. An axis index out of range reads as zero.
    #[must_use]
    pub fn apply(&self, s: &Sample) -> Reading {
        let pick =
            |v: &[i16; 3], (axis, sign): (usize, f32)| sign * f32::from(v.get(axis).copied().unwrap_or(0));
        Reading {
            gyro_rad_s: pick(&s.gyro, self.pitch) * self.gyro_scale,
            ax_m_s2: pick(&s.accel, self.forward) * self.accel_scale,
            az_m_s2: pick(&s.accel, self.up) * self.accel_scale,
        }
    }
}
