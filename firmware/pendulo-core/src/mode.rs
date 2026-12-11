//! The states the robot can be in, and the choices that can be made while it runs.

/// What the robot is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Motors off. The state after power-on and after any stop.
    Disarmed,
    /// Armed, motors still off: waiting to be held upright and still.
    Standby,
    /// Motors on, the balance loop is running.
    Balancing,
    /// Motors off because something went wrong. Arm again to leave.
    Fault(Fault),
}

impl Mode {
    /// A short name for logs.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Disarmed => "disarmed",
            Self::Standby => "standby",
            Self::Balancing => "balancing",
            Self::Fault(Fault::Tilt) => "fault: tilt beyond the limit",
            Self::Fault(Fault::ImuLost) => "fault: no IMU samples",
            Self::Fault(Fault::Saturated) => "fault: speed limit reached and held",
        }
    }
}

/// Why the motors were switched off.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The body tilted beyond the cut-off: it fell, or was picked up and turned.
    Tilt,
    /// No good IMU sample for longer than the timeout.
    ImuLost,
    /// The wheels stayed at their speed limit: the robot is running away or pushing a wall.
    Saturated,
}

/// Why a request to arm was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArmRefused {
    /// The gyro offset has not been measured yet: keep the robot still for a second.
    NotCalibrated,
    /// No IMU samples are arriving.
    ImuMissing,
    /// The pack is below its cut-off voltage.
    BatteryEmpty,
    /// The stepper drivers did not confirm their configuration over UART.
    DriverNotReady,
}

impl ArmRefused {
    /// A sentence for the person at the serial console.
    #[must_use]
    pub const fn reason(self) -> &'static str {
        match self {
            Self::NotCalibrated => "gyro not calibrated yet: keep the robot still for one second",
            Self::ImuMissing => "no IMU samples: check SDA, SCL and 3V3",
            Self::BatteryEmpty => "battery below the cut-off voltage: charge it",
            Self::DriverNotReady => {
                "the TMC2209 drivers did not answer over UART: check the PDN_UART wiring and motor power"
            }
        }
    }
}

/// Which controller closes the loop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ControllerKind {
    /// The cascade of `docs/derivations/02-pid.md`.
    Pid,
    /// The state feedback of `docs/derivations/03-lqr.md`.
    Lqr,
}

/// Which tilt filter feeds the controller. All three always run, so their logs can be compared.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EstimatorKind {
    /// Complementary filter.
    Complementary,
    /// Linear Kalman filter.
    Kalman,
    /// Extended Kalman filter.
    Ekf,
}
