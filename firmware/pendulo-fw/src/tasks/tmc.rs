//! Configure both TMC2209 drivers over their shared single-wire UART, and keep checking them.
//!
//! Until both drivers have confirmed every write, the core refuses to arm: an unconfigured driver
//! runs at whatever current its trimmer and whatever microstepping its pins say.

use embassy_time::{Duration, Timer, with_timeout};
use esp_hal::Async;
use esp_hal::uart::Uart;
use olivaw_tmc2209::{READ_REPLY_LEN, current_scale, current_setting, parse_reply, read_request, reg, write};
use pendulo_params as params;

use crate::shared::with_core;

const REPLY_TIMEOUT: Duration = Duration::from_millis(20);
const RETRY: Duration = Duration::from_secs(1);
const CHECK: Duration = Duration::from_secs(2);
/// GSTAT bit 0: the driver has been reset since the bit was last cleared.
const GSTAT_RESET: u32 = 1;

/// Why a driver is not ready.
#[derive(Debug, Clone, Copy)]
enum TmcError {
    /// Nothing, or garbage, came back.
    NoReply,
    /// Something answered that is not a TMC2209 (the version byte read, shown in the log).
    #[allow(dead_code)]
    WrongChip(u8),
    /// The driver did not count every write.
    WriteNotCounted,
    /// `params.toml` asks for something the driver does not have.
    BadConfig,
}

/// Runs forever.
#[embassy_executor::task]
pub async fn run(mut uart: Uart<'static, Async>) {
    let addrs = [("left", params::TMC_ADDR_LEFT), ("right", params::TMC_ADDR_RIGHT)];
    loop {
        let mut ready = true;
        for (name, addr) in addrs {
            match configure(&mut uart, addr).await {
                Ok(()) => log::info!("tmc {name} (address {addr}): configured"),
                Err(e) => {
                    log::warn!("tmc {name} (address {addr}): {e:?}. Is the battery switch on?");
                    ready = false;
                }
            }
        }
        with_core(|core| core.set_driver_ready(ready));
        if !ready {
            Timer::after(RETRY).await;
            continue;
        }
        // Watch for a driver that lost power and came back with its reset values.
        loop {
            Timer::after(CHECK).await;
            let mut ok = true;
            for (_, addr) in addrs {
                ok &= matches!(read(&mut uart, addr, reg::GSTAT).await, Ok(v) if v & GSTAT_RESET == 0);
            }
            if !ok {
                log::warn!("tmc: a driver was reset or stopped answering; configuring again");
                with_core(|core| core.set_driver_ready(false));
                break;
            }
        }
    }
}

async fn configure(uart: &mut Uart<'static, Async>, addr: u8) -> Result<(), TmcError> {
    let version = reg::version(read(uart, addr, reg::IOIN).await?);
    if version != reg::VERSION_TMC2209 {
        return Err(TmcError::WrongChip(version));
    }
    let run = current_setting(params::TMC_RUN_MA, params::TMC_SENSE_MOHM);
    let hold = current_scale(params::TMC_HOLD_MA, params::TMC_SENSE_MOHM, run.vsense);
    let chopconf = reg::chopconf(params::TMC_MICROSTEPS, run.vsense).ok_or(TmcError::BadConfig)?;
    let writes = [
        (reg::GCONF, reg::gconf(params::TMC_SPREADCYCLE)),
        (reg::CHOPCONF, chopconf),
        (reg::IHOLD_IRUN, reg::ihold_irun(hold, run.scale, 4)),
        (reg::TPOWERDOWN, 20),
        (reg::GSTAT, 0b111),
    ];
    let before = read(uart, addr, reg::IFCNT).await?;
    for (register, value) in writes {
        transfer(uart, &write(addr, register, value), None).await?;
    }
    let after = read(uart, addr, reg::IFCNT).await?;
    if after.wrapping_sub(before) & 0xFF != writes.len() as u32 {
        return Err(TmcError::WriteNotCounted);
    }
    Ok(())
}

async fn read(uart: &mut Uart<'static, Async>, addr: u8, register: u8) -> Result<u32, TmcError> {
    let mut reply = [0u8; READ_REPLY_LEN];
    transfer(uart, &read_request(addr, register), Some(&mut reply)).await?;
    parse_reply(register, &reply).map_err(|_| TmcError::NoReply)
}

/// Send a datagram. The wire is shared, so the bytes sent come back first and are dropped; then,
/// for a read, the reply.
async fn transfer(
    uart: &mut Uart<'static, Async>,
    out: &[u8],
    reply: Option<&mut [u8; READ_REPLY_LEN]>,
) -> Result<(), TmcError> {
    // Drop anything left over from an earlier, failed exchange.
    let mut junk = [0u8; 16];
    while with_timeout(Duration::from_micros(200), uart.read_async(&mut junk))
        .await
        .is_ok()
    {}
    let mut sent = 0;
    while sent < out.len() {
        sent += uart
            .write_async(&out[sent..])
            .await
            .map_err(|_| TmcError::NoReply)?;
    }
    uart.flush_async().await.map_err(|_| TmcError::NoReply)?;
    let mut echo = [0u8; 8];
    fill(uart, &mut echo[..out.len()]).await?;
    if let Some(reply) = reply {
        fill(uart, reply).await?;
    }
    // The driver wants a pause between datagrams.
    Timer::after(Duration::from_millis(2)).await;
    Ok(())
}

async fn fill(uart: &mut Uart<'static, Async>, buf: &mut [u8]) -> Result<(), TmcError> {
    let mut got = 0;
    while got < buf.len() {
        match with_timeout(REPLY_TIMEOUT, uart.read_async(&mut buf[got..])).await {
            Ok(Ok(n)) => got += n,
            _ => return Err(TmcError::NoReply),
        }
    }
    Ok(())
}
