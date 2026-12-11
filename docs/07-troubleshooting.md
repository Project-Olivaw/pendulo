# 07 Troubleshooting

Written before the robot exists: these are the failures the design makes likely, not ones that were
seen. Add the real ones as they happen.

## It will not arm

`arm` on the serial console says why.

| Message | Look at |
| --- | --- |
| no IMU samples | SDA on D21, SCL on D22, 3V3, GND. The boot log says whether the chip was found and its WHO_AM_I. An id that is not in `imu.who_am_i_accepted` is a different chip: add it only after reading its datasheet |
| gyro not calibrated yet | The robot must be still for one second after power-on. It restarts whenever it is moved |
| battery below the cut-off voltage | Charge. Or the divider is wrong: compare `status` with a multimeter |
| the TMC2209 drivers did not answer | Next section |

## A driver does not answer over UART

The log repeats `tmc left (address 0): ...` every second.

- `NoReply`: is the battery switch on? The drivers need motor power to talk. Then: PDN_UART wired
  to **both** RX2 directly and TX2 through 1 kOhm; common ground; VIO at 3.3 V.
- `NoReply` on one driver only: its address. Left is MS1 and MS2 to ground, right is MS1 to 3V3.
  Some modules have solder jumpers or a pull-down on these pins: read the maker's drawing.
- `WrongChip(n)`: something answered that is not a TMC2209 (a TMC2208 has no address pins and
  both would answer at once).
- `WriteNotCounted`: the driver hears the ESP32 but rejects the datagrams. This would mean the CRC
  or the framing in `olivaw-tmc2209` is wrong. It was checked against another library's source, not
  against a chip. Capture the line with the logic analyser and compare with the worked datagram in
  [derivation 05](derivations/05-steps.md).

## It arms but never starts

The LED stays on fast blink. Balancing starts only when the tilt is within 5 degrees and the rate
is under 0.35 rad/s for half a second. `status` shows the tilt the firmware believes. If it reads
several degrees with the robot held upright, the IMU is not mounted square, or the centre of mass
is not over the axle: the balance point is where the robot balances, not where the frame looks
vertical. Hold it where it feels weightless.

## It starts and falls at once

- Wheels drive the wrong way (it accelerates the fall): the sign test of
  [04](04-bring-up.md), step 5.
- Tilt sign wrong: leaning forward must read positive in `status`.
- One wheel wrong: it spins on the spot and falls.

## It balances but shakes or hums

- Loud, rough motors at standstill: motor current too high, or resonance. Try `driver.microsteps = 16`.
- A fast shake (10 Hz or more): the loop has more delay than the model. Lower `lqr.max_input_m_s2`
  for smaller gains, and look for the delay (a slow I2C bus, the log running at the same time).
- A slow sway (about 1 Hz) that grows, with the PID: the speed loop is too fast for the tilt loop.
  Raise `pid.outer_ratio`.

## It walks away slowly

The tilt estimate has an offset: the robot leans a little and drives to hold that lean. The
position term of the LQR and the integral of the PID's speed loop should absorb it. If they do not,
the gyro calibration at boot was done while moving (power it on standing still, or lying still),
or the wheels are slipping.

## It stops with a fault

`status` says which.

| Fault | Meaning |
| --- | --- |
| tilt beyond the limit | It fell, or was picked up and tilted past 45 degrees. Normal |
| no IMU samples | The I2C bus failed for more than 20 ms. A loose wire, or motor noise on the bus: shorten the IMU wires, keep them away from the motor leads |
| speed limit reached and held | The wheels were at 1.2 m/s for 0.4 s. A push it could not answer, a wall, or the wheels in the air |

## Steps are lost

Symptoms: a wheel clicks or whines under a push, the robot ends up displaced without the firmware
knowing. The model assumes the wheels do exactly what was commanded; a stalled stepper breaks it.

- Raise `driver.run_current_ma` (and check the motor's rating and temperature).
- Lower `control.max_accel_m_s2`, regenerate. `cad.sh` recomputes the torque budget.
- Check the set screws: a wheel slipping on its shaft looks the same.

## The ESP32 resets

Brown-out when the motors start: the buck's input sags. Check the 470 uF capacitors and the battery
connector. The log's first line after a reset is the boot banner.

## The phone does not find it

The app looks for a device by name: set it to `PENDULO`. Only one phone at a time can be connected.
