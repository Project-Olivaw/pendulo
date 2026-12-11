//! What can be asked of the core from outside the control loop, and what it reports.

use pendulo_link::{Control, Flags, Stick, Telemetry};
use pendulo_params as params;

use super::{Core, Status};
use crate::{ArmRefused, ControllerKind, EstimatorKind, Mode};

impl Core {
    /// Stop. Works from every state; the motors are off from this call on.
    pub fn stop(&mut self) {
        self.mode = Mode::Disarmed;
        self.drive.clear();
        self.reset_motion();
    }

    /// Arm: go to standby, from where balancing starts once the robot is held upright.
    ///
    /// # Errors
    ///
    /// [`ArmRefused`] says what is missing. Nothing changes when arming is refused.
    pub fn arm(&mut self, now_ms: u32) -> Result<(), ArmRefused> {
        if matches!(self.mode, Mode::Standby | Mode::Balancing) {
            return Ok(());
        }
        if !self.imu_fresh(now_ms) {
            return Err(ArmRefused::ImuMissing);
        }
        if !self.estimators.calibrated() {
            return Err(ArmRefused::NotCalibrated);
        }
        if self.battery.empty() {
            return Err(ArmRefused::BatteryEmpty);
        }
        if !self.driver_ready {
            return Err(ArmRefused::DriverNotReady);
        }
        self.reset_motion();
        self.mode = Mode::Standby;
        Ok(())
    }

    /// The button on the board: stop if armed, arm otherwise.
    ///
    /// # Errors
    ///
    /// [`ArmRefused`] when it tried to arm and could not.
    pub fn toggle(&mut self, now_ms: u32) -> Result<(), ArmRefused> {
        if matches!(self.mode, Mode::Standby | Mode::Balancing) {
            self.stop();
            return Ok(());
        }
        self.arm(now_ms)
    }

    /// A drive frame from the phone. It feeds the command watchdog.
    pub fn drive(&mut self, stick: Stick, now_ms: u32) {
        self.drive.set(stick, now_ms);
    }

    /// A control opcode from the phone.
    ///
    /// # Errors
    ///
    /// [`ArmRefused`] when `Clear` could not arm.
    pub fn control(&mut self, control: Control, now_ms: u32) -> Result<(), ArmRefused> {
        match control {
            Control::EStop => self.stop(),
            Control::Clear => self.arm(now_ms)?,
            Control::SetMaxDuty(permille) => self.drive.set_max_duty(permille),
            Control::NotApplicable(_) => {}
        }
        Ok(())
    }

    /// The phone connected or went away. Going away centres the stick at once; the robot keeps
    /// balancing where it is, because switching the motors off would drop it.
    pub fn set_linked(&mut self, linked: bool) {
        self.linked = linked;
        if !linked {
            self.drive.clear();
        }
    }

    /// Change the controller. The integrators start again and the position reference moves to
    /// where the robot is, so the change does not make it lurch.
    pub fn set_controller(&mut self, kind: ControllerKind) {
        self.controller = kind;
        self.cascade.reset();
        let x = self.ramp.x + params::WHEEL_RADIUS_M * self.estimators.theta_rad(self.estimator);
        let v = self.reference.v;
        self.reference.reset(x);
        self.reference.v = v;
    }

    /// Change the filter that feeds the controller.
    pub fn set_estimator(&mut self, kind: EstimatorKind) {
        self.estimator = kind;
    }

    /// A pack voltage measurement, mV.
    pub fn set_battery_mv(&mut self, mv: u16) {
        self.battery.set_mv(mv);
    }

    /// Whether both drivers confirmed their configuration over UART.
    pub fn set_driver_ready(&mut self, ready: bool) {
        self.driver_ready = ready;
    }

    /// The state machine.
    #[must_use]
    pub const fn mode(&self) -> Mode {
        self.mode
    }

    /// The gyro offset has been measured.
    #[must_use]
    pub const fn calibrated(&self) -> bool {
        self.estimators.calibrated()
    }

    /// A snapshot for the log.
    #[must_use]
    pub fn status(&self) -> Status {
        Status {
            mode: self.mode,
            controller: self.controller,
            estimator: self.estimator,
            tilt: self.estimators.tilt(),
            rate_rad_s: self.estimators.rate_rad_s(self.estimator),
            wheel_speed_m_s: self.ramp.v,
            wheel_travel_m: self.ramp.x,
            accel_m_s2: self.applied_m_s2,
            speed_ref_m_s: self.reference.v,
            battery_mv: self.battery.mv(),
        }
    }

    /// Microsteps asked of each motor since balancing started: left, right, in DIR-pin sign.
    #[must_use]
    pub const fn steps(&self) -> (i64, i64) {
        (self.left.position(), self.right.position())
    }

    /// The frame the phone is sent.
    #[must_use]
    pub fn telemetry(&self, now_ms: u32, rssi_dbm: i8) -> Telemetry {
        let mut flags = Flags::default();
        flags.set(
            Flags::E_STOP,
            matches!(self.mode, Mode::Disarmed | Mode::Fault(_)),
        );
        flags.set(Flags::LOW_BATTERY, self.battery.low());
        flags.set(Flags::CRITICAL_BATTERY, self.battery.empty());
        flags.set(Flags::BLE_CONNECTED, self.linked);
        flags.set(Flags::WATCHDOG_STALE, self.drive.stale(now_ms));
        let d = self.drive.half_difference_m_s;
        let permille = |v: f32| (v / params::MAX_SPEED_M_S * 1000.0).clamp(-1000.0, 1000.0) as i16;
        Telemetry {
            flags,
            battery_mv: self.battery.mv(),
            battery_pct: self.battery.percent(),
            left: permille(self.ramp.v - d),
            right: permille(self.ramp.v + d),
            uptime_s: now_ms / 1000,
            rssi_dbm,
            max_duty_permille: self.drive.max_duty_permille(),
        }
    }
}
