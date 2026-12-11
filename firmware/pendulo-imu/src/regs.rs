//! Register map (MPU-6500; the MPU-9250 and MPU-9255 share it).
#![allow(missing_docs)]

pub const SMPLRT_DIV: u8 = 0x19;
pub const CONFIG: u8 = 0x1A;
pub const GYRO_CONFIG: u8 = 0x1B;
pub const ACCEL_CONFIG: u8 = 0x1C;
pub const ACCEL_CONFIG2: u8 = 0x1D;
pub const ACCEL_XOUT_H: u8 = 0x3B;
pub const PWR_MGMT_1: u8 = 0x6B;
pub const PWR_MGMT_2: u8 = 0x6C;
pub const WHO_AM_I: u8 = 0x75;

/// PWR_MGMT_1: device reset.
pub const RESET: u8 = 0x80;
/// PWR_MGMT_1: PLL from a gyro axis as the clock.
pub const CLK_PLL: u8 = 0x01;
