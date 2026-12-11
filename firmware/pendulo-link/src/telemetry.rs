//! The 19-byte telemetry frame (version 1), little-endian, as `olivaw-proto` defines it.
//!
//! ```text
//!  0  version            u8   = 1
//!  1  flags              u8
//!  2  battery_mv         u16
//!  4  battery_pct        u8
//!  5  left               i16  per-mille
//!  7  right              i16  per-mille
//!  9  uptime_s           u32
//! 13  rssi_dbm           i8   0 = unknown
//! 14  lidar, wifi, mqtt  u8 each: link state, 0 = off
//! 17  max_duty_permille  u16
//! ```

/// Length of the frame.
pub const TELEMETRY_LEN: usize = 19;

/// Flag bits of byte 1.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Flags(pub u8);

impl Flags {
    /// Motors are off until `Clear`. On this robot: disarmed or in a fault.
    pub const E_STOP: Self = Self(1 << 0);
    /// Pack below the warning voltage.
    pub const LOW_BATTERY: Self = Self(1 << 1);
    /// Pack below the cut-off voltage.
    pub const CRITICAL_BATTERY: Self = Self(1 << 2);
    /// A phone is connected.
    pub const BLE_CONNECTED: Self = Self(1 << 3);
    /// No fresh drive command: the stick is treated as centred.
    pub const WATCHDOG_STALE: Self = Self(1 << 4);

    /// Set or clear the bits of `other`.
    pub fn set(&mut self, other: Self, on: bool) {
        if on {
            self.0 |= other.0;
        } else {
            self.0 &= !other.0;
        }
    }

    /// True if every bit of `other` is set.
    #[must_use]
    pub const fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }
}

/// One telemetry sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Telemetry {
    /// Status bits.
    pub flags: Flags,
    /// Pack voltage, mV.
    pub battery_mv: u16,
    /// State of charge, percent.
    pub battery_pct: u8,
    /// Left wheel speed as per-mille of the speed limit.
    pub left: i16,
    /// Right wheel speed, the same way.
    pub right: i16,
    /// Seconds since boot.
    pub uptime_s: u32,
    /// RSSI seen by the robot, dBm. Zero is unknown.
    pub rssi_dbm: i8,
    /// The stick scale in force, per-mille.
    pub max_duty_permille: u16,
}

impl Telemetry {
    /// The frame. The three link-state bytes of the car (lidar, Wi-Fi, MQTT) are sent as 0, "off".
    #[must_use]
    pub fn encode(&self) -> [u8; TELEMETRY_LEN] {
        let mut b = [0u8; TELEMETRY_LEN];
        b[0] = 1;
        b[1] = self.flags.0;
        b[2..4].copy_from_slice(&self.battery_mv.to_le_bytes());
        b[4] = self.battery_pct;
        b[5..7].copy_from_slice(&self.left.to_le_bytes());
        b[7..9].copy_from_slice(&self.right.to_le_bytes());
        b[9..13].copy_from_slice(&self.uptime_s.to_le_bytes());
        b[13] = self.rssi_dbm.to_le_bytes()[0];
        b[17..19].copy_from_slice(&self.max_duty_permille.to_le_bytes());
        b
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The byte fixture of `olivaw-proto`'s `layout_is_stable` test, which the app's TypeScript
    /// decoder mirrors, with the car's three link-state bytes (2, 1, 0 there) at zero.
    #[test]
    fn layout_matches_olivaw_proto() {
        let mut flags = Flags::default();
        flags.set(Flags::BLE_CONNECTED, true);
        flags.set(Flags::LOW_BATTERY, true);
        let t = Telemetry {
            flags,
            battery_mv: 11_432,
            battery_pct: 63,
            left: -250,
            right: 1000,
            uptime_s: 123_456,
            rssi_dbm: -67,
            max_duty_permille: 550,
        };
        let want = [
            1,
            0b0000_1010,
            0xA8,
            0x2C,
            63,
            0x06,
            0xFF,
            0xE8,
            0x03,
            0x40,
            0xE2,
            0x01,
            0x00,
            0xBD,
            0,
            0,
            0,
            0x26,
            0x02,
        ];
        assert_eq!(t.encode(), want);
    }
}
