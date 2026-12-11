//! Step pulses from a speed, in integers.
//!
//! Each control period the planner is given a step rate and answers with a burst: how many pulses,
//! when the first one is due and how far apart they are. It carries the fraction of a step that
//! did not fit, so no distance is ever lost between periods. The arithmetic and a worked example
//! are in `docs/derivations/05-steps.md` (equations 3 and 4).
#![no_std]
#![forbid(unsafe_code)]

/// One whole microstep of phase: rate in millihertz times time in nanoseconds.
pub const STEP: i64 = 1_000_000_000_000;

/// The pulses of one control period for one motor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Burst {
    /// Direction for the whole burst.
    pub forward: bool,
    /// How many pulses.
    pub count: u32,
    /// From the start of the period to the first pulse, ns. Zero when `count` is zero.
    pub first_ns: u32,
    /// Between pulses, ns. Zero when `count` is zero.
    pub period_ns: u32,
}

impl Burst {
    /// No pulses.
    pub const NONE: Self = Self {
        forward: true,
        count: 0,
        first_ns: 0,
        period_ns: 0,
    };
}

/// Keeps the phase between periods and counts every microstep it has asked for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StepPlanner {
    max_rate_mhz: i32,
    phase: i64,
    position: i64,
}

impl StepPlanner {
    /// `max_rate_mhz`: rates beyond this are clamped.
    #[must_use]
    pub const fn new(max_rate_mhz: i32) -> Self {
        Self {
            max_rate_mhz: max_rate_mhz.abs(),
            phase: 0,
            position: 0,
        }
    }

    /// The burst for a period of `tick_ns` at `rate_mhz` (signed, millihertz).
    pub fn plan(&mut self, rate_mhz: i32, tick_ns: u32) -> Burst {
        let rate = rate_mhz.clamp(-self.max_rate_mhz, self.max_rate_mhz);
        if rate == 0 {
            return Burst::NONE;
        }
        let mag = i64::from(rate.unsigned_abs());
        let travel = mag * i64::from(tick_ns);
        let forward = rate > 0;
        // Floor division in both directions: the grid of step positions is the same either way,
        // so reversing never gains or loses a step.
        let (total, first) = if forward {
            (self.phase + travel, (STEP - self.phase) / mag)
        } else {
            (self.phase - travel, self.phase / mag)
        };
        let whole = total.div_euclid(STEP);
        self.phase = total.rem_euclid(STEP);
        self.position += whole;
        let count = u32::try_from(whole.unsigned_abs()).unwrap_or(u32::MAX);
        if count == 0 {
            return Burst {
                forward,
                ..Burst::NONE
            };
        }
        let as_ns = |v: i64| u32::try_from(v).unwrap_or(u32::MAX);
        Burst {
            forward,
            count,
            first_ns: as_ns(first),
            period_ns: as_ns(STEP / mag),
        }
    }

    /// Microsteps asked for since the last reset, signed.
    #[must_use]
    pub const fn position(&self) -> i64 {
        self.position
    }

    /// The fraction of a step carried to the next period, `0 .. STEP`.
    #[must_use]
    pub const fn phase(&self) -> i64 {
        self.phase
    }

    /// Forget the position and the phase. Only while the driver is disabled.
    pub fn reset(&mut self) {
        (self.phase, self.position) = (0, 0);
    }
}

/// A rim speed as a step rate in millihertz, rounded half away from zero. Not finite is zero.
#[must_use]
pub fn rate_mhz(speed_m_s: f32, usteps_per_m: f32) -> i32 {
    let v = f64::from(speed_m_s) * f64::from(usteps_per_m) * 1000.0;
    if !v.is_finite() {
        return 0;
    }
    libm::round(v).clamp(f64::from(i32::MIN), f64::from(i32::MAX)) as i32
}
