//! What the tasks share: the core behind a mutex, and a few flags.

use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, AtomicI8, AtomicU32, Ordering};

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use pendulo_core::{ControllerKind, Core, EstimatorKind};

/// The robot's decisions. Every task goes through [`with_core`]; the lock is held for one call.
static CORE: Mutex<CriticalSectionRawMutex, RefCell<Core>> =
    Mutex::new(RefCell::new(Core::new(ControllerKind::Lqr, EstimatorKind::Ekf)));

/// The 50 Hz log of the three filters is on.
pub static LOG_ON: AtomicBool = AtomicBool::new(false);
/// When the log was switched on, ms: the LED flashes then, to line a camera recording up with it.
pub static LOG_MARK_MS: AtomicU32 = AtomicU32::new(0);
/// RSSI of the phone as the robot sees it, dBm. Zero is unknown.
pub static RSSI_DBM: AtomicI8 = AtomicI8::new(0);

/// Run `f` on the core.
pub fn with_core<R>(f: impl FnOnce(&mut Core) -> R) -> R {
    CORE.lock(|cell| f(&mut cell.borrow_mut()))
}

/// Milliseconds since boot. Wraps after 49 days; the core compares times with wrapping arithmetic.
pub fn now_ms() -> u32 {
    embassy_time::Instant::now().as_millis() as u32
}

/// Switch the log, and mark the moment when it starts.
pub fn set_log(on: bool) {
    if on {
        LOG_MARK_MS.store(now_ms(), Ordering::Relaxed);
    }
    LOG_ON.store(on, Ordering::Relaxed);
}
