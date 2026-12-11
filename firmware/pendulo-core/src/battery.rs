//! The pack voltage, from the divider on the ADC pin.

use pendulo_params as params;

/// Below this the divider is taken as not connected (the board is on USB alone), mV.
const PRESENT_MV: u16 = 6000;

/// The last pack voltage and what it means.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Battery {
    mv: u16,
}

impl Battery {
    /// Nothing measured yet.
    pub const UNKNOWN: Self = Self { mv: 0 };

    /// Pack voltage from the voltage at the ADC pin, through the divider of `params.toml`.
    #[must_use]
    pub const fn pack_mv_from_pin(pin_mv: u32) -> u16 {
        let (top, bottom) = (
            params::BATTERY_DIVIDER_TOP_OHM as u64,
            params::BATTERY_DIVIDER_BOTTOM_OHM as u64,
        );
        let mv = pin_mv as u64 * (top + bottom) / bottom;
        if mv > u16::MAX as u64 { u16::MAX } else { mv as u16 }
    }

    /// Record a measurement.
    pub fn set_mv(&mut self, mv: u16) {
        self.mv = mv;
    }

    /// The last measurement, mV. Zero before the first one.
    #[must_use]
    pub const fn mv(&self) -> u16 {
        self.mv
    }

    /// A pack is connected to the divider.
    #[must_use]
    pub const fn present(&self) -> bool {
        self.mv >= PRESENT_MV
    }

    /// Present and below the warning voltage.
    #[must_use]
    pub const fn low(&self) -> bool {
        self.present() && self.mv < params::BATTERY_LOW_MV
    }

    /// Present and below the cut-off voltage.
    #[must_use]
    pub const fn empty(&self) -> bool {
        self.present() && self.mv < params::BATTERY_EMPTY_MV
    }

    /// A straight line from the cut-off to full. Not a state of charge: a LiPo's curve is not a
    /// line. It is what the phone shows.
    #[must_use]
    pub const fn percent(&self) -> u8 {
        let (lo, hi) = (params::BATTERY_EMPTY_MV, params::BATTERY_FULL_MV);
        if self.mv <= lo {
            0
        } else if self.mv >= hi {
            100
        } else {
            ((self.mv - lo) as u32 * 100 / (hi - lo) as u32) as u8
        }
    }
}
