//! The slow things, 50 times a second: battery, LED, button, the filter log.

use core::sync::atomic::Ordering;

use embassy_time::{Duration, Ticker};
use esp_hal::gpio::{Input, Output};
use pendulo_board::battery::BatteryAdc;
use pendulo_core::{Battery, Mode};

use crate::shared::{LOG_MARK_MS, LOG_ON, now_ms, with_core};

const PERIOD_MS: u32 = 20;
/// How long the LED is forced on when the log starts, ms.
const MARK_MS: u32 = 200;

/// Runs forever.
#[embassy_executor::task]
pub async fn run(mut battery: BatteryAdc, mut led: Output<'static>, button: Input<'static>) {
    let mut ticker = Ticker::every(Duration::from_millis(u64::from(PERIOD_MS)));
    let (mut n, mut lows, mut was_logging) = (0u32, 0u8, false);
    loop {
        ticker.next().await;
        n = n.wrapping_add(1);
        let now = now_ms();

        if n.is_multiple_of(25) {
            let mv = Battery::pack_mv_from_pin(battery.read_pin_mv());
            with_core(|core| core.set_battery_mv(mv));
        }

        // The BOOT button: two samples low in a row is a press.
        lows = if button.is_low() {
            lows.saturating_add(1)
        } else {
            0
        };
        if lows == 2 {
            match with_core(|core| core.toggle(now).map(|()| core.mode())) {
                Ok(mode) => log::info!("button: {}", mode.name()),
                Err(e) => log::warn!("button: cannot arm, {}", e.reason()),
            }
        }

        let status = with_core(|core| core.status());
        // LED: slow blink disarmed, fast blink waiting to be stood up, on while balancing,
        // flicker in a fault. A solid flash marks the start of a log.
        let lit = match status.mode {
            _ if now.wrapping_sub(LOG_MARK_MS.load(Ordering::Relaxed)) < MARK_MS
                && LOG_ON.load(Ordering::Relaxed) =>
            {
                true
            }
            Mode::Disarmed => n % 50 < 5,
            Mode::Standby => n % 10 < 5,
            Mode::Balancing => true,
            Mode::Fault(_) => n % 4 < 2,
        };
        led.set_level(lit.into());

        let logging = LOG_ON.load(Ordering::Relaxed);
        if logging && !was_logging {
            esp_println::println!("# LED flash at t_ms={}", LOG_MARK_MS.load(Ordering::Relaxed));
            esp_println::println!(
                "t_ms,complementary_rad,kalman_rad,ekf_rad,rate_rad_s,wheel_m_s,accel_m_s2,mode"
            );
        }
        was_logging = logging;
        if logging {
            let t = status.tilt;
            esp_println::println!(
                "{now},{:.5},{:.5},{:.5},{:.4},{:.4},{:.3},{}",
                t.complementary,
                t.kalman,
                t.ekf,
                status.rate_rad_s,
                status.wheel_speed_m_s,
                status.accel_m_s2,
                status.mode.name()
            );
        }
    }
}
