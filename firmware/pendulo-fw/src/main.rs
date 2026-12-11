//! # pendulo-fw: Péndulo firmware (ESP32 DevKit V1)
//!
//! A thin shell around [`pendulo_core::Core`]. `main` brings up the board, the scheduler, the IMU
//! and the radio and starts one task per concern (`tasks/`). Every decision, and above all
//! whether the motors may run, is made in the host-tested core.
//!
//! **This binary compiles and has never run.** No robot has been built.

#![no_std]
#![no_main]

extern crate alloc;

mod heap;
mod shared;
mod tasks;

use embassy_executor::{SpawnError, SpawnToken, Spawner};
use embassy_time::{Duration, Timer};
use esp_backtrace as _;
use esp_hal::clock::CpuClock;
use esp_hal::interrupt::software::SoftwareInterruptControl;
use esp_hal::timer::timg::TimerGroup;
use esp_radio::ble::controller::BleConnector;
use pendulo_board::{BOARD_NAME, Board};
use pendulo_imu::{Config as ImuConfig, Mounting, Mpu6500};
use pendulo_params as params;
use trouble_host::prelude::ExternalController;

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    heap::init();
    log::info!("pendulo {} on {BOARD_NAME}", env!("CARGO_PKG_VERSION"));

    // Board::init drives the enable line high before anything else: the drivers start disabled.
    let board = match Board::init(peripherals) {
        Ok(board) => board,
        Err(e) => {
            log::error!("board init failed: {e}");
            halt().await
        }
    };
    let radio = board.radio;
    let timg0 = TimerGroup::new(radio.timg0);
    let sw_int = SoftwareInterruptControl::new(radio.sw_interrupt);
    esp_rtos::start(timg0.timer0, sw_int.software_interrupt0);

    let Some(imu_config) = ImuConfig::robot() else {
        log::error!("params.toml asks for an IMU range the MPU-6500 does not have");
        halt().await
    };
    let i2c = pendulo_board::i2c::device(board.i2c);
    let imu = match Mpu6500::probe(i2c, params::IMU_I2C_ADDR, &params::IMU_WHO_AM_I).await {
        Ok(mut dev) => match dev.init(imu_config, &mut embassy_time::Delay).await {
            Ok(()) => {
                log::info!(
                    "imu: WHO_AM_I {:#04x} at {:#04x}",
                    dev.who_am_i(),
                    params::IMU_I2C_ADDR
                );
                Some(dev)
            }
            Err(e) => {
                log::error!("imu: init failed: {e:?}");
                None
            }
        },
        Err((_, e)) => {
            log::error!("imu: not found ({e:?}). Check SDA 21, SCL 22, 3V3 and GND. The robot will not arm.");
            None
        }
    };

    spawn(
        spawner,
        "control",
        tasks::control::run(board.steppers, imu, Mounting::robot(imu_config)),
    );
    spawn(spawner, "tmc", tasks::tmc::run(board.tmc_uart));
    spawn(
        spawner,
        "housekeeping",
        tasks::housekeeping::run(board.battery, board.led, board.button),
    );
    spawn(spawner, "console", tasks::console::run(board.console_rx));
    match BleConnector::new(radio.bt, esp_radio::ble::Config::default()) {
        Ok(connector) => spawn(
            spawner,
            "ble",
            tasks::ble::run(ExternalController::new(connector)),
        ),
        Err(e) => log::error!("ble: controller init failed ({e:?}); serial console only"),
    }
    log::info!("disarmed. Type `help`, or press BOOT to arm.");

    loop {
        Timer::after(Duration::from_secs(60)).await;
        log::info!("heap: {} bytes used", esp_alloc::HEAP.used());
    }
}

/// Spawn a task or say which one could not start.
fn spawn<S>(spawner: Spawner, name: &str, token: Result<SpawnToken<S>, SpawnError>) {
    match token {
        Ok(token) => spawner.spawn(token),
        Err(e) => log::error!("could not spawn task {name}: {e:?}"),
    }
}

/// Park forever after an unrecoverable init error. The drivers stay disabled.
async fn halt() -> ! {
    loop {
        Timer::after(Duration::from_secs(60)).await;
    }
}
