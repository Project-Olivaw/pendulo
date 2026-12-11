# Péndulo

> A two-wheel robot that balances on stepper motors, with the control derived on paper before it
> was written: a PID cascade and an LQR on the same robot, and three tilt filters compared on one
> recording.

![Péndulo, drawn from the CAD](docs/manual/img/hero.png)

Part of [Project Olivaw](https://github.com/Project-Olivaw) (roadmap project P1).

**Status: designed and simulated. Not built yet.** The frame has not been printed, the motors and
drivers have not been bought, and the firmware has been compiled and tested on a computer but has
never run on a board. Every number in this repository is a design value or a simulator prediction,
and every size marked `[measure]` in [`hardware/params.toml`](hardware/params.toml) is a typical
value waiting for a caliper.

## What is here

| Path | What |
| --- | --- |
| [`docs/00-overview.md`](docs/00-overview.md) | Start here. The guide: [parts](docs/01-parts.md), [wiring](docs/02-wiring.md), [flash](docs/03-flash.md), [bring-up](docs/04-bring-up.md), [simulate](docs/05-simulate.md), [tune](docs/06-tune.md), [troubleshooting](docs/07-troubleshooting.md) |
| [`docs/derivations/`](docs/derivations/README.md) | The maths, with worked numbers: [model](docs/derivations/01-model.md), [PID](docs/derivations/02-pid.md), [LQR](docs/derivations/03-lqr.md), [tilt filters](docs/derivations/04-tilt-filters.md), [steps](docs/derivations/05-steps.md), and the [numbers for this robot](docs/derivations/numbers.md) |
| [`docs/manual/`](docs/manual/README.md) | Assembly manual, every step with a picture ([PDF](docs/manual/pendulo-assembly-manual.pdf)) |
| [`docs/papers/`](docs/papers/README.md) | What to read next, grouped by question |
| [`hardware/params.toml`](hardware/params.toml) | Every dimension, limit and tuning target: one source of truth |
| [`hardware/bom.md`](hardware/bom.md) | Parts: owned, in transit, to print, to buy |
| [`hardware/cad/`](hardware/cad/CAD_REPORT.md) | The CAD as code (CadQuery), STEP and STL, the mass report |
| [`hardware/schematics/`](hardware/schematics/wiring.png) | The wiring diagram, generated |
| [`sim/`](docs/05-simulate.md) | The model, the gain design and the predictions (Python, uv) |
| [`firmware/`](firmware/README.md) | Rust, `no_std`, Embassy: host-tested libraries and the ESP32 binary |
| [`video/`](video/README.md) | The tutorial video as a Remotion project ([storyboard](video/STORYBOARD.md), [shot list](video/SHOTLIST.md)) |
| [`scripts/verify.sh`](scripts/verify.sh) | Everything that can be checked without a robot |

## The robot

| | |
| --- | --- |
| Size | about 195 mm wide, 155 mm tall, 90 mm wheels, 1.1 kg (from the CAD) |
| Controller | ESP32 DevKit V1 (ESP32-WROOM-32D), control loop at 250 Hz |
| Motors | 2 NEMA 17 steppers on TMC2209 drivers, configured over UART. **To buy** |
| Sensor | GY-6500 (MPU-6500), under the battery tray |
| Power | 3S LiPo, switch, 5 A fuse, MP1584EN buck for 5 V |
| Phone | [`olivaw-pilot`](https://github.com/Project-Olivaw/olivaw-pilot) over Bluetooth LE, unchanged |

## What the simulator predicts

From [`numbers.md`](docs/derivations/numbers.md), for estimated masses and a guessed IMU noise.
These are the claims the build will be measured against.

![A push, PID and LQR](docs/images/sim-push.png)

- Both controllers recover from a 0.1 rad lean.
- Both take a push of about 0.33 N s before the motors run out of torque.
- With an uncorrected gyro bias, only the extended Kalman filter stays under the roadmap's
  0.5 degrees of tilt error while driving; standing still, both Kalman filters do and the
  complementary filter does not.

## Check it

```bash
./scripts/verify.sh
```

Regenerates the gains and checks they are committed, runs the simulator's tests, formats, lints
and tests the firmware, builds the ESP32 binary, rebuilds the CAD with its interference and torque
checks, checks the links in the docs and type-checks the video. Needs uv, Rust, the esp toolchain
(`espup`), pnpm.

## Author

Juan Manuel Young Hoyos · [@Youngermaster](https://github.com/Youngermaster)

Code under the [MIT licence](LICENSE).
