# 00 Overview

Péndulo is a two-wheel robot that stands on its wheels by driving them under its own fall. It is
project P1 of the Olivaw roadmap: the first robot where the control is derived on paper before it
is written.

**Status: designed and simulated. Not built yet.** The frame has not been printed, the motors and
drivers have not been bought, and the firmware has been compiled and tested on a computer but
never run on a board. This guide says what to do, in order, and what each step should show. Where
a number is a prediction it says so.

## What it is made of

| | |
| --- | --- |
| Controller | ESP32 DevKit V1, firmware in Rust (Embassy) |
| Motors | Two NEMA 17 steppers, each on a TMC2209 driver set up over UART |
| Sensor | MPU-6500 gyro and accelerometer, low in the frame |
| Power | 3S LiPo, switch, fuse; a buck module makes 5 V for the ESP32 |
| Frame | Printed: two side plates, three cross members, two wheels with TPU tyres, two bumpers |
| Phone | The `olivaw-pilot` app over Bluetooth LE, unchanged |

About 195 mm wide, 155 mm tall, 90 mm wheels, 1.1 kg (from the CAD, not weighed).

## How it stays up

The motors are steppers, so the firmware does not command a torque: it commands how fast the wheels
turn. The control input is the wheel **acceleration**. 250 times a second:

1. Read the gyro and the accelerometer.
2. Estimate the tilt. Three filters run side by side (complementary, Kalman, extended Kalman) so
   they can be compared on the same recording.
3. Compute a wheel acceleration from the tilt, its rate, the position and the speed. Two
   controllers can be chosen while it runs: a PID cascade and an LQR.
4. Turn the acceleration into a speed, and the speed into step pulses, without losing a fraction
   of a step.

Each of these is derived in [`derivations/`](derivations/README.md), with worked numbers that the
tests repeat.

## The guide

| | |
| --- | --- |
| [01 Parts](01-parts.md) | What to print and buy, and what to measure first |
| [02 Wiring](02-wiring.md) | The diagram, the order to wire in, the checks before power |
| [03 Flash](03-flash.md) | Build the firmware and put it on the ESP32 |
| [04 Bring-up](04-bring-up.md) | First power, one subsystem at a time, to the first balance |
| [05 Simulate](05-simulate.md) | The model, and how to regenerate the gains |
| [06 Tune](06-tune.md) | Measure the robot, correct the model, compare PID and LQR |
| [07 Troubleshooting](07-troubleshooting.md) | Symptoms and where to look |
| [Assembly manual](manual/README.md) | Every mechanical step with a picture |
| [Derivations](derivations/README.md) | The maths, before the code |
| [Papers](papers/README.md) | What to read next |

## Safety

- **LiPo.** Charge on a balance charger, in a LiPo bag, never unattended. Do not run a cell under
  3.5 V. A swollen pack is finished.
- **The safe state is motors off.** With the drivers disabled the wheels turn freely and the robot
  tips onto a bumper. Every fault ends there, and so does `stop`.
- **Tether it** for every first: a string from the hole in the top plate to your hand, slack.
- **Clear floor**, nothing fragile within a metre, and never on a table.
- The firmware's safety rules are tests: `firmware/pendulo-core/tests/safety.rs`. They have passed
  on a computer. They have not been tried on a robot.
