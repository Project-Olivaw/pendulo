//! The control loop: 250 times a second, read the IMU, ask the core, play the step bursts.

use embassy_futures::join::join;
use embassy_time::{Duration, Ticker};
use pendulo_board::i2c::SharedI2c;
use pendulo_board::steppers::Steppers;
use pendulo_core::{ImuReading, Output};
use pendulo_imu::{Mounting, Mpu6500};
use pendulo_params as params;

use crate::shared::{now_ms, with_core};

/// Runs forever. Each period plays the bursts decided in the period before while it reads the IMU
/// and decides the next ones, so the pulses start on the tick and the decision has a whole period
/// to arrive. That is one period of delay, which is what the simulator assumes.
///
/// Stopping does not wait for that: the enable line is released as soon as the core says "off",
/// at most two periods (8 ms) after the stop was asked for.
#[embassy_executor::task]
pub async fn run(mut steppers: Steppers, mut imu: Option<Mpu6500<SharedI2c>>, mounting: Mounting) {
    let mut ticker = Ticker::every(Duration::from_hz(u64::from(params::CONTROL_HZ)));
    let mut pending = Output::OFF;
    loop {
        ticker.next().await;
        steppers.set_enabled(pending.enable);
        let now = now_ms();
        let decide = async {
            let reading = match imu.as_mut() {
                Some(dev) => dev.read().await.ok().map(|s| mounting.apply(&s)),
                None => None,
            };
            let reading = reading.map(|r| ImuReading {
                gyro_rad_s: r.gyro_rad_s,
                ax_m_s2: r.ax_m_s2,
                az_m_s2: r.az_m_s2,
            });
            with_core(|core| core.tick(now, reading))
        };
        let ((), next) = join(steppers.play(pending.left, pending.right), decide).await;
        if !next.enable {
            steppers.set_enabled(false);
        }
        pending = next;
    }
}
