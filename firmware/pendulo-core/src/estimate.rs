//! The three tilt filters side by side, and the gyro offset measured at boot.

use olivaw_estimation::{Complementary, Covariance, Ekf, Kalman, Noise, accel_angle_rad};
use pendulo_params as params;

use crate::EstimatorKind;

/// One IMU sample in the robot frame (see `pendulo-imu`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ImuReading {
    /// Pitch rate, rad/s, positive leaning forward.
    pub gyro_rad_s: f32,
    /// Specific force forward, m/s2.
    pub ax_m_s2: f32,
    /// Specific force up, m/s2.
    pub az_m_s2: f32,
}

impl ImuReading {
    /// False if any value is NaN or infinite.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        self.gyro_rad_s.is_finite() && self.ax_m_s2.is_finite() && self.az_m_s2.is_finite()
    }
}

/// What the three filters say, for the log that compares them.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Tilt {
    /// Complementary filter, rad.
    pub complementary: f32,
    /// Kalman filter, rad.
    pub kalman: f32,
    /// Extended Kalman filter, rad.
    pub ekf: f32,
    /// Gyro bias found by the Kalman filter, rad/s (on top of the boot offset).
    pub kalman_bias: f32,
    /// Gyro bias found by the EKF, rad/s.
    pub ekf_bias: f32,
}

/// A sample further than this from the running mean means the robot moved: start again, rad/s.
const STILL_RAD_S: f32 = 0.05;
const CALIBRATION_SAMPLES: u32 = params::GYRO_CALIBRATION_MS * params::CONTROL_HZ / 1000;
const P0: Covariance = Covariance::diagonal(params::FILTER_P0_THETA, params::FILTER_P0_BIAS);
const NOISE_ANGLE: Noise = Noise {
    q_theta: params::FILTER_Q_THETA,
    q_bias: params::FILTER_Q_BIAS,
    r: params::FILTER_R_ANGLE,
};
const NOISE_ACCEL: Noise = Noise {
    q_theta: params::FILTER_Q_THETA,
    q_bias: params::FILTER_Q_BIAS,
    r: params::FILTER_R_ACCEL,
};

/// Runs every filter on every sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Estimators {
    complementary: Complementary,
    kalman: Kalman,
    ekf: Ekf,
    offset_rad_s: f32,
    sum: f32,
    count: u32,
    calibrated: bool,
    rate_rad_s: f32,
}

impl Default for Estimators {
    fn default() -> Self {
        Self::new()
    }
}

impl Estimators {
    /// Not calibrated, all filters at zero.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            complementary: Complementary::new(params::COMPLEMENTARY_TAU_S, 0.0),
            kalman: Kalman::new(NOISE_ANGLE, 0.0, 0.0, P0),
            ekf: Ekf::new(NOISE_ACCEL, 0.0, 0.0, P0),
            offset_rad_s: 0.0,
            sum: 0.0,
            count: 0,
            calibrated: false,
            rate_rad_s: 0.0,
        }
    }

    /// One sample. `accel_forward_m_s2` is the axle's acceleration as far as the firmware knows it
    /// (zero while the motors are off). Until the gyro offset is known the sample goes to the
    /// calibration and the filters wait.
    pub fn update(&mut self, r: ImuReading, accel_forward_m_s2: f32, dt_s: f32) {
        if !self.calibrated {
            self.calibrate(r);
            return;
        }
        let gyro = r.gyro_rad_s - self.offset_rad_s;
        self.rate_rad_s = gyro;
        self.complementary.update(gyro, r.ax_m_s2, r.az_m_s2, dt_s);
        self.kalman.update(gyro, r.ax_m_s2, r.az_m_s2, dt_s);
        self.ekf
            .update(gyro, r.ax_m_s2, r.az_m_s2, accel_forward_m_s2, dt_s);
    }

    /// The mean of the gyro over a still second. Movement starts it again.
    fn calibrate(&mut self, r: ImuReading) {
        if self.count > 0 && (r.gyro_rad_s - self.sum / self.count as f32).abs() > STILL_RAD_S {
            (self.sum, self.count) = (0.0, 0);
        }
        self.sum += r.gyro_rad_s;
        self.count += 1;
        if self.count >= CALIBRATION_SAMPLES {
            self.offset_rad_s = self.sum / self.count as f32;
            self.calibrated = true;
            let theta = accel_angle_rad(r.ax_m_s2, r.az_m_s2);
            self.complementary.reset(theta);
            self.kalman.reset(theta, 0.0, P0);
            self.ekf.reset(theta, 0.0, P0);
        }
    }

    /// The gyro offset has been measured and the filters are running.
    #[must_use]
    pub const fn calibrated(&self) -> bool {
        self.calibrated
    }

    /// The offset measured at boot, rad/s.
    #[must_use]
    pub const fn gyro_offset_rad_s(&self) -> f32 {
        self.offset_rad_s
    }

    /// Tilt according to one filter, rad.
    #[must_use]
    pub const fn theta_rad(&self, kind: EstimatorKind) -> f32 {
        match kind {
            EstimatorKind::Complementary => self.complementary.theta_rad(),
            EstimatorKind::Kalman => self.kalman.theta_rad(),
            EstimatorKind::Ekf => self.ekf.theta_rad(),
        }
    }

    /// Tilt rate according to one filter: the gyro less the bias that filter has found, rad/s.
    #[must_use]
    pub fn rate_rad_s(&self, kind: EstimatorKind) -> f32 {
        match kind {
            EstimatorKind::Complementary => self.rate_rad_s,
            EstimatorKind::Kalman => self.rate_rad_s - self.kalman.bias_rad_s(),
            EstimatorKind::Ekf => self.rate_rad_s - self.ekf.bias_rad_s(),
        }
    }

    /// Everything, for the log.
    #[must_use]
    pub const fn tilt(&self) -> Tilt {
        Tilt {
            complementary: self.complementary.theta_rad(),
            kalman: self.kalman.theta_rad(),
            ekf: self.ekf.theta_rad(),
            kalman_bias: self.kalman.bias_rad_s(),
            ekf_bias: self.ekf.bias_rad_s(),
        }
    }
}
