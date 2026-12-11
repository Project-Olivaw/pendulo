# Firmware

Rust, `no_std`, Embassy. Everything that decides something is in a library crate that is tested on
a computer; the two crates that touch hardware only read sensors, play pulses and call
`pendulo_core::Core`.

**Built for the ESP32. Never flashed.** The host tests pass; no line of this has run on a board.

| Crate | What | Tested on a computer |
| --- | --- | --- |
| `pendulo-params` | Constants generated from `hardware/params.toml` by `sim` (`uv run pendulo codegen`). Never edit `generated.rs` | compile-time asserts |
| `olivaw-estimation` | Tilt filters: complementary, Kalman, extended Kalman | worked examples from derivation 04, replay of `fixtures/filters.json` |
| `olivaw-control` | PID, the cascade, state feedback, reference shaping | worked examples from derivations 02 and 03, `fixtures/controllers.json` |
| `olivaw-tmc2209` | TMC2209 UART datagrams, CRC, registers, current setting | worked datagram from derivation 05, `fixtures/tmc2209.json` |
| `pendulo-stepper` | Wheel speed to step bursts, with no fraction of a step lost | `fixtures/stepper.json` |
| `pendulo-link` | The `olivaw-pilot` wire format: drive, control, telemetry | byte layouts pinned |
| `pendulo-imu` | MPU-6500 driver over `embedded-hal-async` I2C, mounting | a mock bus |
| `pendulo-core` | The state machine, the safety rules, the control tick | `tests/safety.rs` (the contract), `tests/closed_loop.rs` (the control code around a nonlinear model) |
| `pendulo-board` | Pins, I2C, ADC, RMT step outputs. Not in the workspace: Xtensa only | builds |
| `pendulo-fw` | The binary: tasks for control, drivers, console, Bluetooth, housekeeping | builds |

The three `olivaw-*` crates carry nothing specific to this robot and are meant to move to a shared
repository once a second robot needs them.

## Commands

```bash
cargo test                                    # host crates
cargo clippy --all-targets -- -D warnings
cargo fmt --all --check

. ~/export-esp.sh                             # the esp toolchain, from espup
cd pendulo-fw && cargo build --release        # the ESP32 binary
cargo run --release                           # flash and monitor (docs/03-flash.md)
```

## Timing

The control task runs every 4 ms. In one period it starts the step bursts decided in the previous
period (RMT, one memory block per motor), reads the IMU while they play, and decides the next
ones. So the wheels are one period behind the decision; the simulator assumes one period of
delay on top of that, and the gains keep a margin of seven.

## The safety contract

`pendulo-core/tests/safety.rs`. Motors are off at boot and in every fault. `stop` works from any
state. Arming is refused without IMU samples, a calibrated gyro, a battery above the cut-off and
both drivers configured. Balancing starts only when the robot is held upright and still. Tilt past
45 degrees, 20 ms without IMU data, or 0.4 s at the speed limit latch the motors off. A lost
phone link stops driving and keeps balancing. Never weaken a test to make a change pass.

## The ESP crate set

`esp-hal` 1.1.2 with `esp-rtos` 0.3.0, `esp-radio` 1.0.0-beta.0 and `trouble-host` 0.6.0: the set
`olivaw-fw` uses. The newer set (`esp-hal` 1.2.2, `esp-radio` beta.1, `trouble-host` 0.7) did not
link Bluetooth on the classic ESP32 when this was written. Move all `esp-*` crates together or not
at all.
