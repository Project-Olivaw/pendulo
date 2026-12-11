# 03 Flash

The firmware is a Rust workspace in [`firmware/`](../firmware/). The libraries are tested on a
computer; the binary in `firmware/pendulo-fw` is built for the ESP32. **It has been built. It has
never been flashed.** The first time it runs will be on your board.

## Tools, once

```bash
cargo install espup espflash
espup install            # the Xtensa Rust toolchain, as ~/export-esp.sh
```

## Build

```bash
. ~/export-esp.sh
cd firmware/pendulo-fw
cargo build --release
```

## Flash and watch

ESP32 on USB, battery switch **off**, wheels off the ground or the robot on its side.

```bash
cargo run --release      # espflash: flash, then the serial monitor at 115200 baud
```

If the port is not found, hold the BOOT button while it connects.

What the log should say on a board with only the IMU connected:

```text
pendulo 0.1.0 on ESP32 DevKit V1 (ESP32-WROOM-32D)
imu: WHO_AM_I 0x70 at 0x68
ble: advertising as PENDULO
disarmed. Type `help`, or press BOOT to arm.
tmc left (address 0): NoReply. Is the battery switch on?
```

The last line repeats every second until the drivers have power and answer. That is expected with
the switch off, and while it lasts the robot refuses to arm.

## The serial console

Type a word and Enter:

| Command | What it does |
| --- | --- |
| `status` | Mode, controller, filter, the three tilt estimates, battery |
| `arm` | Go to standby. It says why if it refuses |
| `stop` | Motors off, from any state. Any word starting with `s` other than `status` also stops |
| `pid`, `lqr` | Choose the controller, also while balancing |
| `comp`, `kalman`, `ekf` | Choose the tilt filter that feeds the controller |
| `log on`, `log off` | 50 lines a second with the three filters, as CSV. The LED flashes when it starts |

The BOOT button toggles between armed and stopped.

## The LED

| LED | State |
| --- | --- |
| Short blink once a second | Disarmed |
| Fast blink | Armed, waiting to be held upright and still |
| On | Balancing |
| Flicker | Fault: motors off. `status` says which. Arm again to leave |

## After changing a parameter

The firmware's numbers come from `hardware/params.toml` through a generated file:

```bash
cd sim && uv run pendulo codegen       # writes firmware/pendulo-params/src/generated.rs
cd ../firmware && cargo test           # the Rust still agrees with the simulator
```

`scripts/verify.sh` fails if the generated file is stale.
