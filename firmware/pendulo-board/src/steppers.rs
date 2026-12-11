//! Step pulses on the RMT peripheral, direction and enable on plain outputs.
//!
//! One RMT channel per motor. A burst from `pendulo-stepper` becomes a list of pulse codes that the
//! peripheral plays on its own, with a resolution of 0.25 us and no CPU between pulses. What this
//! design does not guarantee is the join between two control periods: the next list starts when
//! the control task runs again. That jitter has not been measured.

use embassy_futures::join::join;
use esp_hal::Async;
use esp_hal::gpio::interconnect::PeripheralOutput;
use esp_hal::gpio::{Level, Output, OutputConfig};
use esp_hal::peripherals::RMT;
use esp_hal::rmt::{Channel, PulseCode, Rmt, Tx, TxChannelConfig, TxChannelCreator};
use esp_hal::time::Rate;
use pendulo_params as params;
use pendulo_stepper::Burst;

use crate::board::BoardError;

/// RMT ticks per microsecond: 80 MHz / 20 = 4 MHz.
const TICKS_PER_US: u32 = 4;
const CLK_DIVIDER: u8 = 20;
/// Pulse codes one RMT memory block holds on the ESP32.
const BLOCK: usize = 64;
/// The most pulses one period can hold: the rate limit times the period, plus one.
const MAX_PULSES: usize =
    (params::MAX_RATE_MHZ as u64 * params::TICK_NS as u64 / 1_000_000_000_000 + 1) as usize;
const _: () = assert!(
    MAX_PULSES < BLOCK,
    "a burst must fit one RMT memory block with its end marker"
);
const _: () = assert!(
    params::TICK_NS / 1000 * TICKS_PER_US < 0x7FFF,
    "one period must fit a 15-bit RMT duration"
);

const HIGH_TICKS: u16 = (params::STEP_PULSE_US as u32 * TICKS_PER_US) as u16;

/// Both motors.
pub struct Steppers {
    step_left: Channel<'static, Async, Tx>,
    step_right: Channel<'static, Async, Tx>,
    dir_left: Output<'static>,
    dir_right: Output<'static>,
    enable: Output<'static>,
}

impl Steppers {
    /// Configure both channels. `enable` must already be high (drivers off).
    ///
    /// # Errors
    ///
    /// [`BoardError::Rmt`] if the peripheral rejects its configuration.
    pub fn new(
        rmt: RMT<'static>,
        step_left: impl PeripheralOutput<'static>,
        dir_left: impl esp_hal::gpio::OutputPin + 'static,
        step_right: impl PeripheralOutput<'static>,
        dir_right: impl esp_hal::gpio::OutputPin + 'static,
        enable: Output<'static>,
    ) -> Result<Self, BoardError> {
        let rmt = Rmt::new(rmt, Rate::from_mhz(80))
            .map_err(|_| BoardError::Rmt)?
            .into_async();
        let config = TxChannelConfig::default()
            .with_clk_divider(CLK_DIVIDER)
            .with_idle_output(true)
            .with_idle_output_level(Level::Low);
        Ok(Self {
            step_left: rmt
                .channel0
                .configure_tx(&config)
                .map_err(|_| BoardError::Rmt)?
                .with_pin(step_left),
            step_right: rmt
                .channel1
                .configure_tx(&config)
                .map_err(|_| BoardError::Rmt)?
                .with_pin(step_right),
            dir_left: Output::new(dir_left, Level::Low, OutputConfig::default()),
            dir_right: Output::new(dir_right, Level::Low, OutputConfig::default()),
            enable,
        })
    }

    /// Enable or disable both drivers. The line is active low; disabled is the safe state.
    pub fn set_enabled(&mut self, on: bool) {
        self.enable.set_level(if on { Level::Low } else { Level::High });
    }

    /// Play one control period's pulses on both motors and return when both lists are done.
    pub async fn play(&mut self, left: Burst, right: Burst) {
        let (mut codes_l, mut codes_r) = ([PulseCode::end_marker(); BLOCK], [PulseCode::end_marker(); BLOCK]);
        let (n_l, n_r) = (encode(left, &mut codes_l), encode(right, &mut codes_r));
        if n_l > 0 {
            self.dir_left
                .set_level(if left.forward { Level::High } else { Level::Low });
        }
        if n_r > 0 {
            self.dir_right
                .set_level(if right.forward { Level::High } else { Level::Low });
        }
        let send_l = async {
            if n_l > 0 && self.step_left.transmit(&codes_l[..=n_l]).await.is_err() {
                log::warn!("steppers: left burst not sent");
            }
        };
        let send_r = async {
            if n_r > 0 && self.step_right.transmit(&codes_r[..=n_r]).await.is_err() {
                log::warn!("steppers: right burst not sent");
            }
        };
        join(send_l, send_r).await;
    }
}

/// A burst as pulse codes: low until the pulse is due, then high for the pulse width. Returns the
/// number of pulses written; the slot after the last one is left as the end marker.
fn encode(burst: Burst, codes: &mut [PulseCode; BLOCK]) -> usize {
    let count = (burst.count as usize).min(BLOCK - 1);
    let ticks = |ns: u32| ((u64::from(ns) * u64::from(TICKS_PER_US) / 1000) as u32).clamp(1, 0x7FFF) as u16;
    // The first pulse starts `first_ns` into the period; later ones follow a period apart, so the
    // low time before each is the period less the pulse that came before it.
    let first = ticks(burst.first_ns);
    let gap = ticks(burst.period_ns).saturating_sub(HIGH_TICKS).max(1);
    for (i, code) in codes.iter_mut().take(count).enumerate() {
        *code = PulseCode::new_clamped(
            Level::Low,
            if i == 0 { first } else { gap },
            Level::High,
            HIGH_TICKS,
        );
    }
    count
}
