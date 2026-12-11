//! Control opcodes: one byte, then an optional little-endian payload.

/// What the app's buttons send. The car's lidar and uplink opcodes are accepted and do nothing
/// here: this robot has neither, and the app must not see an error for a button it shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Control {
    /// `0x01`: stop now. Motors off until [`Control::Clear`].
    EStop,
    /// `0x02`: clear the stop. On this robot: arm.
    Clear,
    /// `0x30`: scale the stick, per-mille.
    SetMaxDuty(u16),
    /// A car opcode this robot has no use for (`0x10`, `0x11`, `0x20`, `0x21`).
    NotApplicable(u8),
}

/// Why a control frame was rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ControlError {
    /// Empty, or a payload cut short.
    TooShort,
    /// An opcode nobody defined.
    BadOpcode(u8),
}

impl Control {
    /// Decode one frame.
    ///
    /// # Errors
    ///
    /// [`ControlError`]: unknown opcodes are rejected, never ignored.
    pub fn decode(bytes: &[u8]) -> Result<Self, ControlError> {
        match bytes {
            [] => Err(ControlError::TooShort),
            [0x01, ..] => Ok(Self::EStop),
            [0x02, ..] => Ok(Self::Clear),
            [op @ (0x10 | 0x11 | 0x20 | 0x21), ..] => Ok(Self::NotApplicable(*op)),
            [0x30, lo, hi, ..] => Ok(Self::SetMaxDuty(u16::from_le_bytes([*lo, *hi]))),
            [0x30, ..] => Err(ControlError::TooShort),
            [op, ..] => Err(ControlError::BadOpcode(*op)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_the_car_opcodes() {
        assert_eq!(Control::decode(&[0x01]), Ok(Control::EStop));
        assert_eq!(Control::decode(&[0x02, 0, 0]), Ok(Control::Clear));
        assert_eq!(Control::decode(&[0x30, 0x26, 0x02]), Ok(Control::SetMaxDuty(550)));
        assert_eq!(Control::decode(&[0x10]), Ok(Control::NotApplicable(0x10)));
    }

    #[test]
    fn rejects_unknown_and_truncated() {
        assert_eq!(Control::decode(&[0x7F]), Err(ControlError::BadOpcode(0x7F)));
        assert_eq!(Control::decode(&[]), Err(ControlError::TooShort));
        assert_eq!(Control::decode(&[0x30, 1]), Err(ControlError::TooShort));
    }
}
