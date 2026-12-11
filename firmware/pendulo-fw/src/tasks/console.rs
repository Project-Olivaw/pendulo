//! The serial console on the USB port: one command per line (`help` lists them).

use esp_hal::Async;
use esp_hal::uart::UartRx;
use pendulo_core::cli::{self, Command};

use crate::shared::{now_ms, set_log, with_core};

/// Runs forever.
#[embassy_executor::task]
pub async fn run(mut rx: UartRx<'static, Async>) {
    let (mut line, mut len) = ([0u8; 32], 0usize);
    let mut buf = [0u8; 16];
    loop {
        let Ok(n) = rx.read_async(&mut buf).await else {
            continue;
        };
        for &byte in &buf[..n] {
            if byte == b'\n' || byte == b'\r' {
                if let Ok(text) = core::str::from_utf8(&line[..len]) {
                    execute(text);
                }
                len = 0;
            } else if len < line.len() {
                line[len] = byte;
                len += 1;
            }
        }
    }
}

fn execute(text: &str) {
    let now = now_ms();
    match cli::parse(text) {
        Some(Command::Stop) => {
            with_core(pendulo_core::Core::stop);
            esp_println::println!("stopped");
        }
        Some(Command::Arm) => match with_core(|core| core.arm(now)) {
            Ok(()) => esp_println::println!("armed: hold the robot upright and still"),
            Err(e) => esp_println::println!("not armed: {}", e.reason()),
        },
        Some(Command::Controller(kind)) => {
            with_core(|core| core.set_controller(kind));
            esp_println::println!("controller: {kind:?}");
        }
        Some(Command::Estimator(kind)) => {
            with_core(|core| core.set_estimator(kind));
            esp_println::println!("filter: {kind:?}");
        }
        Some(Command::Log(on)) => set_log(on),
        Some(Command::Status) => {
            let s = with_core(|core| core.status());
            esp_println::println!(
                "{}: {:?} with {:?}, tilt {:.4} / {:.4} / {:.4} rad (complementary / kalman / ekf), battery {} mV",
                s.mode.name(),
                s.controller,
                s.estimator,
                s.tilt.complementary,
                s.tilt.kalman,
                s.tilt.ekf,
                s.battery_mv
            );
        }
        Some(Command::Help) => esp_println::println!("{}", cli::HELP),
        None if text.trim().is_empty() => {}
        None => esp_println::println!("unknown command. {}", cli::HELP),
    }
}
