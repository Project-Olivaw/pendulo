//! The registers this robot touches and the values it writes to them.

/// Global configuration.
pub const GCONF: u8 = 0x00;
/// Global status: reset, driver error, undervoltage. Write 1 to clear a bit.
pub const GSTAT: u8 = 0x01;
/// Counts the write datagrams the driver accepted. The firmware checks it after every write.
pub const IFCNT: u8 = 0x02;
/// Pin states and the chip version in the top byte (0x21 for a TMC2209).
pub const IOIN: u8 = 0x06;
/// Hold and run current.
pub const IHOLD_IRUN: u8 = 0x10;
/// Delay before the current drops to the hold value.
pub const TPOWERDOWN: u8 = 0x11;
/// Chopper configuration: microsteps, sense range.
pub const CHOPCONF: u8 = 0x6C;
/// Driver status: overtemperature, short, open load.
pub const DRV_STATUS: u8 = 0x6F;

/// The version byte of IOIN for a TMC2209.
pub const VERSION_TMC2209: u8 = 0x21;
/// CHOPCONF after reset.
pub const CHOPCONF_RESET: u32 = 0x1000_0053;

/// GCONF for UART control: PDN_UART pin as UART (bit 6), microsteps from the register (bit 7),
/// step filter (bit 8), and SpreadCycle instead of StealthChop (bit 2) if asked.
#[must_use]
pub const fn gconf(spreadcycle: bool) -> u32 {
    (1 << 6) | (1 << 7) | (1 << 8) | if spreadcycle { 1 << 2 } else { 0 }
}

/// CHOPCONF.MRES for a microstep count: 0 is 256 microsteps, 8 is full steps. `None` unless the
/// count is a power of two from 1 to 256.
#[must_use]
pub const fn mres(microsteps: u16) -> Option<u32> {
    if microsteps == 0 || microsteps > 256 || !microsteps.is_power_of_two() {
        return None;
    }
    Some(8 - microsteps.trailing_zeros())
}

/// The reset value of CHOPCONF with the microsteps and the sense range replaced. Interpolation to
/// 256 microsteps stays on. `None` for a microstep count the driver does not have.
#[must_use]
pub const fn chopconf(microsteps: u16, vsense: bool) -> Option<u32> {
    let Some(m) = mres(microsteps) else { return None };
    let base = CHOPCONF_RESET & !(0xF << 24) & !(1 << 17);
    Some(base | (m << 24) | if vsense { 1 << 17 } else { 0 })
}

/// IHOLD_IRUN from the two current scales (0 to 31) and the power-down ramp (0 to 15).
#[must_use]
pub const fn ihold_irun(ihold: u8, irun: u8, delay: u8) -> u32 {
    (ihold as u32 & 0x1F) | ((irun as u32 & 0x1F) << 8) | ((delay as u32 & 0xF) << 16)
}

/// The version byte of an IOIN value.
#[must_use]
pub const fn version(ioin: u32) -> u8 {
    (ioin >> 24) as u8
}
