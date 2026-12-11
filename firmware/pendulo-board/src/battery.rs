//! The pack divider on ADC1 (GPIO34), 11 dB attenuation.

use esp_hal::Blocking;
use esp_hal::analog::adc::{Adc, AdcConfig, AdcPin, Attenuation};
use esp_hal::peripherals::{ADC1, GPIO34};

/// Nominal, uncalibrated ESP32 ADC at 11 dB and 12 bits: about 0.15 V at code 190 and 3.1 V at
/// full scale. Good to roughly 5 %; calibrate against a multimeter for better ([measure]).
const RAW_LO: u32 = 190;
const MV_LO: u32 = 150;
const RAW_HI: u32 = 4095;
const MV_HI: u32 = 3100;

/// Owns ADC1 and the sense pin.
pub struct BatteryAdc {
    adc: Adc<'static, ADC1<'static>, Blocking>,
    pin: AdcPin<GPIO34<'static>, ADC1<'static>>,
}

impl BatteryAdc {
    /// Configure the pin.
    #[must_use]
    pub fn new(adc1: ADC1<'static>, sense: GPIO34<'static>) -> Self {
        let mut cfg = AdcConfig::new();
        let pin = cfg.enable_pin(sense, Attenuation::_11dB);
        Self {
            adc: Adc::new(adc1, cfg),
            pin,
        }
    }

    /// The voltage at the pin, mV: the mean of 16 conversions through the nominal ADC model.
    /// Zero below the ADC's dead band.
    pub fn read_pin_mv(&mut self) -> u32 {
        let mut sum = 0u32;
        for _ in 0..16 {
            sum += u32::from(nb::block!(self.adc.read_oneshot(&mut self.pin)).unwrap_or(0));
        }
        let raw = sum / 16;
        if raw < RAW_LO {
            return 0;
        }
        MV_LO + (raw - RAW_LO) * (MV_HI - MV_LO) / (RAW_HI - RAW_LO)
    }
}
