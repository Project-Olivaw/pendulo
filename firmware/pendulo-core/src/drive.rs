//! The phone's stick, with the watchdog that centres it when the phone goes quiet.

use olivaw_control::clamp;
use pendulo_link::Stick;
use pendulo_params as params;

/// The last drive command and how old it is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Drive {
    stick: Stick,
    at_ms: Option<u32>,
    max_duty_permille: u16,
    /// Half the rim speed difference between the wheels that is in force, m/s.
    pub half_difference_m_s: f32,
}

impl Drive {
    pub(crate) const fn new() -> Self {
        Self {
            stick: Stick { left: 0, right: 0 },
            at_ms: None,
            max_duty_permille: 1000,
            half_difference_m_s: 0.0,
        }
    }

    pub(crate) fn set(&mut self, stick: Stick, now_ms: u32) {
        (self.stick, self.at_ms) = (stick, Some(now_ms));
    }

    /// Forget the command: the link dropped, or the robot stopped.
    pub(crate) fn clear(&mut self) {
        (self.stick, self.at_ms) = (Stick::default(), None);
    }

    pub(crate) fn set_max_duty(&mut self, permille: u16) {
        self.max_duty_permille = permille.min(1000);
    }

    pub(crate) const fn max_duty_permille(&self) -> u16 {
        self.max_duty_permille
    }

    /// No command newer than the timeout.
    pub(crate) fn stale(&self, now_ms: u32) -> bool {
        self.at_ms
            .is_none_or(|at| now_ms.wrapping_sub(at) > params::COMMAND_TIMEOUT_MS)
    }

    /// The stick in force: the last command while it is fresh, centred otherwise.
    fn stick(&self, now_ms: u32) -> Stick {
        if self.stale(now_ms) {
            Stick::default()
        } else {
            self.stick
        }
    }

    /// The speed the stick asks for, m/s.
    pub(crate) fn speed_m_s(&self, now_ms: u32) -> f32 {
        self.stick(now_ms).forward() * params::DRIVE_SPEED_M_S * f32::from(self.max_duty_permille) / 1000.0
    }

    /// Move the wheel speed difference towards what the stick asks for, at the drive acceleration.
    pub(crate) fn update_turn(&mut self, now_ms: u32, dt_s: f32) {
        let yaw =
            self.stick(now_ms).turn() * params::DRIVE_YAW_RAD_S * f32::from(self.max_duty_permille) / 1000.0;
        let wanted = yaw * params::TRACK_M / 2.0;
        self.half_difference_m_s += clamp(wanted - self.half_difference_m_s, params::DRIVE_ACCEL_M_S2 * dt_s);
    }
}
