//! From an RMS current to the driver's current scale, in integers.
//!
//! `I_rms = (CS + 1) / 32 * V_fs / (R_sense + 20 mOhm) / sqrt(2)`, with `V_fs` 0.325 V or, with
//! the vsense bit, 0.180 V (`docs/derivations/05-steps.md`, equation 7).

/// A current scale and the sense range it is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CurrentSetting {
    /// CS, 0 to 31.
    pub scale: u8,
    /// The sensitive range (0.180 V full scale).
    pub vsense: bool,
}

/// Full-scale sense voltage in microvolts.
const fn full_scale_uv(vsense: bool) -> u64 {
    if vsense { 180_000 } else { 325_000 }
}

/// sqrt(2) times one million.
const SQRT2_MICRO: u64 = 1_414_214;

/// RMS current at CS = 31, in microamps.
const fn full_ua(sense_mohm: u16, vsense: bool) -> u64 {
    // uV / mOhm = mA; times 1e3 for uA; divided by sqrt(2).
    full_scale_uv(vsense) * 1_000 * 1_000_000 / ((sense_mohm as u64 + 20) * SQRT2_MICRO)
}

/// CS for an RMS current in one sense range, rounded to the nearest and limited to 0..=31.
#[must_use]
pub const fn current_scale(rms_ma: u16, sense_mohm: u16, vsense: bool) -> u8 {
    let full = full_ua(sense_mohm, vsense);
    // round(32 * I / full) - 1, with I in microamps
    let steps = (64 * rms_ma as u64 * 1_000 + full) / (2 * full);
    if steps == 0 {
        0
    } else if steps > 32 {
        31
    } else {
        (steps - 1) as u8
    }
}

/// The setting for a run current: the sensitive range when the coarse one would use less than half
/// of its scale.
#[must_use]
pub const fn current_setting(rms_ma: u16, sense_mohm: u16) -> CurrentSetting {
    let coarse = current_scale(rms_ma, sense_mohm, false);
    if coarse < 16 {
        CurrentSetting {
            scale: current_scale(rms_ma, sense_mohm, true),
            vsense: true,
        }
    } else {
        CurrentSetting {
            scale: coarse,
            vsense: false,
        }
    }
}

/// The RMS current a setting really gives, mA.
#[must_use]
pub const fn rms_ma(setting: CurrentSetting, sense_mohm: u16) -> u16 {
    ((setting.scale as u64 + 1) * full_ua(sense_mohm, setting.vsense) / 32_000) as u16
}
