//! `Board::init`: peripherals in, typed parts out.

use esp_hal::gpio::{Input, InputConfig, Level, Output, OutputConfig, Pull};
use esp_hal::peripherals::{BT, Peripherals, SW_INTERRUPT, TIMG0};
use esp_hal::uart::{Config as UartConfig, Uart, UartRx};
use esp_hal::{Async, Blocking};
use pendulo_params as params;

use crate::battery::BatteryAdc;
use crate::i2c::I2cBus;
use crate::steppers::Steppers;

/// Human-readable board name.
pub const BOARD_NAME: &str = "ESP32 DevKit V1 (ESP32-WROOM-32D)";

// The wiring below must match hardware/params.toml (the wiring diagram and the manual read it).
const _: () = assert!(params::PIN_I2C_SDA == 21 && params::PIN_I2C_SCL == 22);
const _: () = assert!(params::PIN_STEP_LEFT == 25 && params::PIN_DIR_LEFT == 26);
const _: () = assert!(params::PIN_STEP_RIGHT == 32 && params::PIN_DIR_RIGHT == 33);
const _: () = assert!(params::PIN_ENABLE == 27);
const _: () = assert!(params::PIN_TMC_UART_TX == 17 && params::PIN_TMC_UART_RX == 16);
const _: () = assert!(params::PIN_BATTERY_ADC == 34);
const _: () = assert!(params::PIN_LED == 2 && params::PIN_BUTTON == 0);

/// Board bring-up failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoardError {
    /// I2C configuration rejected.
    I2c,
    /// RMT (step pulses) configuration rejected.
    Rmt,
    /// UART configuration rejected.
    Uart,
}

impl core::fmt::Display for BoardError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::I2c => "I2C bus configuration rejected",
            Self::Rmt => "RMT step pulse configuration rejected",
            Self::Uart => "UART configuration rejected",
        })
    }
}

/// Radio and scheduler peripherals, handed to the binary untouched.
pub struct Radio {
    /// Bluetooth.
    pub bt: BT<'static>,
    /// Timer group 0: the scheduler's time base.
    pub timg0: TIMG0<'static>,
    /// Software interrupts: the scheduler's context switches.
    pub sw_interrupt: SW_INTERRUPT<'static>,
}

/// Everything the firmware tasks need.
pub struct Board {
    /// Both step and direction outputs and the shared enable line. Drivers disabled.
    pub steppers: Steppers,
    /// The I2C bus with the IMU on it.
    pub i2c: &'static I2cBus,
    /// UART2, wired to both drivers' PDN_UART pins (single wire: every byte sent is read back).
    pub tmc_uart: Uart<'static, Async>,
    /// The receive side of UART0, the USB serial port: the console's input.
    pub console_rx: UartRx<'static, Async>,
    /// The divider on the pack.
    pub battery: BatteryAdc,
    /// On-board LED.
    pub led: Output<'static>,
    /// BOOT button, low when pressed.
    pub button: Input<'static>,
    /// Radio and scheduler.
    pub radio: Radio,
}

impl Board {
    /// Split the peripherals along the robot's wiring. The first thing it does is drive the
    /// enable line high: drivers off.
    ///
    /// # Errors
    ///
    /// [`BoardError`] names the peripheral that rejected its configuration.
    pub fn init(p: Peripherals) -> Result<Self, BoardError> {
        let enable = Output::new(p.GPIO27, Level::High, OutputConfig::default());
        let steppers = Steppers::new(p.RMT, p.GPIO25, p.GPIO26, p.GPIO32, p.GPIO33, enable)?;
        let i2c = crate::i2c::init(p.I2C0, p.GPIO21, p.GPIO22)?;
        let tmc_uart = Uart::new(p.UART2, UartConfig::default().with_baudrate(params::TMC_BAUD))
            .map_err(|_| BoardError::Uart)?
            .with_tx(p.GPIO17)
            .with_rx(p.GPIO16)
            .into_async();
        let console_rx: UartRx<'static, Blocking> =
            UartRx::new(p.UART0, UartConfig::default().with_baudrate(115_200))
                .map_err(|_| BoardError::Uart)?
                .with_rx(p.GPIO3);
        Ok(Self {
            steppers,
            i2c,
            tmc_uart,
            console_rx: console_rx.into_async(),
            battery: BatteryAdc::new(p.ADC1, p.GPIO34),
            led: Output::new(p.GPIO2, Level::Low, OutputConfig::default()),
            button: Input::new(p.GPIO0, InputConfig::default().with_pull(Pull::Up)),
            radio: Radio {
                bt: p.BT,
                timg0: p.TIMG0,
                sw_interrupt: p.SW_INTERRUPT,
            },
        })
    }
}
