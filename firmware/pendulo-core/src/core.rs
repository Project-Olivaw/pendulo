//! The state machine and the balance loop.

use olivaw_control::{Cascade, CascadeGains, Reference, SpeedRamp, StateFeedback};
use pendulo_params as params;
use pendulo_stepper::{Burst, StepPlanner, rate_mhz};

use crate::drive::Drive;
use crate::{Battery, ControllerKind, EstimatorKind, Estimators, Fault, ImuReading, Mode, Tilt};

mod commands;

const DT: f32 = params::CONTROL_DT_S;
const GAINS: CascadeGains = CascadeGains {
    kp: params::PID_KP,
    kd: params::PID_KD,
    kp_v: params::PID_KP_V,
    ki_v: params::PID_KI_V,
    theta_ref_max: params::PID_THETA_REF_MAX_RAD,
};
const FEEDBACK: StateFeedback = StateFeedback {
    k: params::LQR_K,
    out_max: params::MAX_ACCEL_M_S2,
};

/// What the board must do for the coming control period.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Output {
    /// Drivers enabled. False means the EN pin is released and no pulse is sent.
    pub enable: bool,
    /// Left motor pulses. `forward` is the level of its DIR pin.
    pub left: Burst,
    /// Right motor pulses.
    pub right: Burst,
}

impl Output {
    /// Motors off.
    pub const OFF: Self = Self {
        enable: false,
        left: Burst::NONE,
        right: Burst::NONE,
    };
}

/// A snapshot for the serial log.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Status {
    /// State machine.
    pub mode: Mode,
    /// Controller in use.
    pub controller: ControllerKind,
    /// Filter feeding the controller.
    pub estimator: EstimatorKind,
    /// All three filters.
    pub tilt: Tilt,
    /// Tilt rate used by the controller, rad/s.
    pub rate_rad_s: f32,
    /// Wheel rim speed relative to the body, m/s.
    pub wheel_speed_m_s: f32,
    /// Its integral, m.
    pub wheel_travel_m: f32,
    /// The wheel acceleration of the last period, m/s2.
    pub accel_m_s2: f32,
    /// Speed reference, m/s.
    pub speed_ref_m_s: f32,
    /// Pack voltage, mV.
    pub battery_mv: u16,
}

/// The robot's decisions. Owns no hardware.
#[derive(Debug, Clone, Copy)]
pub struct Core {
    mode: Mode,
    controller: ControllerKind,
    estimator: EstimatorKind,
    estimators: Estimators,
    cascade: Cascade,
    reference: Reference,
    ramp: SpeedRamp,
    drive: Drive,
    left: StepPlanner,
    right: StepPlanner,
    battery: Battery,
    driver_ready: bool,
    linked: bool,
    applied_m_s2: f32,
    last_imu_ms: Option<u32>,
    engage_since_ms: Option<u32>,
    saturated_since_ms: Option<u32>,
}

impl Core {
    /// Disarmed, not calibrated.
    #[must_use]
    pub const fn new(controller: ControllerKind, estimator: EstimatorKind) -> Self {
        Self {
            mode: Mode::Disarmed,
            controller,
            estimator,
            estimators: Estimators::new(),
            cascade: Cascade::new(GAINS, params::MAX_ACCEL_M_S2),
            reference: Reference::new(params::DRIVE_ACCEL_M_S2),
            ramp: SpeedRamp::new(params::MAX_ACCEL_M_S2, params::MAX_SPEED_M_S),
            drive: Drive::new(),
            left: StepPlanner::new(params::MAX_RATE_MHZ),
            right: StepPlanner::new(params::MAX_RATE_MHZ),
            battery: Battery::UNKNOWN,
            driver_ready: false,
            linked: false,
            applied_m_s2: 0.0,
            last_imu_ms: None,
            engage_since_ms: None,
            saturated_since_ms: None,
        }
    }

    /// One control period. `imu` is this period's sample, or `None` if the read failed.
    pub fn tick(&mut self, now_ms: u32, imu: Option<ImuReading>) -> Output {
        if let Some(r) = imu.filter(ImuReading::is_finite) {
            self.last_imu_ms = Some(now_ms);
            let balancing = self.mode == Mode::Balancing;
            // The axle's acceleration, from the model (01-model.md, equation 10). Motors off: zero.
            let theta = self.estimators.theta_rad(EstimatorKind::Ekf);
            let known = self.applied_m_s2 * (1.0 - params::WHEEL_RADIUS_M * params::BETA)
                + params::WHEEL_RADIUS_M * params::ALPHA * theta;
            self.estimators.update(r, if balancing { known } else { 0.0 }, DT);
        }
        match self.mode {
            Mode::Disarmed | Mode::Fault(_) => Output::OFF,
            Mode::Standby => self.standby(now_ms),
            Mode::Balancing => self.balance(now_ms),
        }
    }

    fn imu_fresh(&self, now_ms: u32) -> bool {
        self.last_imu_ms
            .is_some_and(|at| now_ms.wrapping_sub(at) <= params::IMU_TIMEOUT_MS)
    }

    /// Armed and waiting: start only once upright and still for the hold time.
    fn standby(&mut self, now_ms: u32) -> Output {
        let theta = self.estimators.theta_rad(self.estimator);
        let rate = self.estimators.rate_rad_s(self.estimator);
        let ready = self.imu_fresh(now_ms)
            && theta.abs() < params::ENGAGE_TILT_RAD
            && rate.abs() < params::ENGAGE_RATE_RAD_S;
        if !ready {
            self.engage_since_ms = None;
            return Output::OFF;
        }
        let since = *self.engage_since_ms.get_or_insert(now_ms);
        if now_ms.wrapping_sub(since) < params::ENGAGE_HOLD_MS {
            return Output::OFF;
        }
        self.reset_motion();
        self.mode = Mode::Balancing;
        Output {
            enable: true,
            ..Output::OFF
        }
    }

    fn balance(&mut self, now_ms: u32) -> Output {
        if !self.imu_fresh(now_ms) {
            return self.fault(Fault::ImuLost);
        }
        let theta = self.estimators.theta_rad(self.estimator);
        let rate = self.estimators.rate_rad_s(self.estimator);
        if !theta.is_finite() || !rate.is_finite() || theta.abs() > params::TILT_CUTOFF_RAD {
            return self.fault(Fault::Tilt);
        }
        // The axle's speed and position, from what the wheels were told to do (01-model.md, eq. 2).
        let v = self.ramp.v + params::WHEEL_RADIUS_M * rate;
        let x = self.ramp.x + params::WHEEL_RADIUS_M * theta;
        let wanted = if self.battery.empty() {
            0.0
        } else {
            self.drive.speed_m_s(now_ms)
        };
        self.reference.update(wanted, DT);
        self.drive.update_turn(now_ms, DT);
        let u = match self.controller {
            ControllerKind::Lqr => FEEDBACK.update(theta, rate, x, v, self.reference.x, self.reference.v),
            ControllerKind::Pid => self.cascade.update(theta, rate, v, self.reference.v, DT),
        };
        self.applied_m_s2 = self.ramp.update(u, DT);
        if self.ramp.saturated {
            let since = *self.saturated_since_ms.get_or_insert(now_ms);
            if now_ms.wrapping_sub(since) > params::SATURATION_TIMEOUT_MS {
                return self.fault(Fault::Saturated);
            }
        } else {
            self.saturated_since_ms = None;
        }
        let d = self.drive.half_difference_m_s;
        let rate_of =
            |speed: f32, direction: i32| rate_mhz(speed, params::USTEPS_PER_M).saturating_mul(direction);
        Output {
            enable: true,
            left: self
                .left
                .plan(rate_of(self.ramp.v - d, params::LEFT_DIRECTION), params::TICK_NS),
            right: self
                .right
                .plan(rate_of(self.ramp.v + d, params::RIGHT_DIRECTION), params::TICK_NS),
        }
    }

    fn fault(&mut self, fault: Fault) -> Output {
        self.mode = Mode::Fault(fault);
        self.reset_motion();
        Output::OFF
    }

    /// Everything that remembers motion goes back to zero: the next start is from rest, here.
    fn reset_motion(&mut self) {
        self.cascade.reset();
        self.reference.reset(0.0);
        self.ramp.reset();
        self.left.reset();
        self.right.reset();
        self.drive.half_difference_m_s = 0.0;
        (self.applied_m_s2, self.engage_since_ms, self.saturated_since_ms) = (0.0, None, None);
    }
}
