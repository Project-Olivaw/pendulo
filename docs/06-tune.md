# 06 Tune

The gains in the firmware are computed from a model. When the robot does not behave as predicted,
the model is wrong somewhere. Tuning here means finding where, by measurement, and regenerating the
gains. Editing a gain by hand hides the error from one controller and leaves it in the other.

Nothing on this page has been done. It is the method.

## 1. Measure the model

Three numbers decide almost everything ([derivation 01](derivations/01-model.md)): the body's mass,
the height of its centre of mass above the axle, and its inertia about the axle.

| Quantity | How to measure | Where it goes |
| --- | --- | --- |
| Body mass | Kitchen scale: the whole robot less the two wheels | `[identified] body_mass_kg` |
| Wheel mass | Scale: both wheels with tyres and set screws | `[identified] wheels_mass_kg` |
| Centre of mass height | Wheels off. Lay the body on its side across the edge of a ruler, the edge parallel to the axle, and slide it until it balances. Measure from the axle line to the ruler's edge | `[identified] com_height_m` |
| Body inertia | Hang the body from its axle line so it swings freely as a pendulum, time 20 small swings. With period $T$: $J = m_b\,g\,l\,T^2 / 4\pi^2$ | `[identified] body_inertia_axle_kgm2` |

The swing test needs the body hanging **below** its pivot, free to rotate: two pins through the
shaft holes with the motors removed, or the shafts resting in two V-blocks with the wheels off and
the drivers disabled.

The CAD's estimates, for comparison, are in [`derivations/numbers.md`](derivations/numbers.md).

```bash
cd sim && uv run pendulo codegen && uv run pendulo report --write
```

## 2. Measure the sensor

`log on` with the robot standing still, motors holding, for five minutes. From the log:

- Standard deviation of the gyro and of the accelerometer angle: `imu.gyro_noise_rad_s`,
  `imu.accel_noise_m_s2` and `imu.accel_vibration_m_s2`.
- An Allan variance plot of the gyro gives the bias random walk
  ([papers](papers/README.md) has the tool and the method).

These set the filters' noise numbers ([derivation 04](derivations/04-tilt-filters.md), equations
16 to 18). They are guesses today.

## 3. The PID, by the documented method

The procedure is at the end of [derivation 02](derivations/02-pid.md): inner loop alone with the
damping lowered so that it rings, compare the ringing with what the model predicts (1.9 Hz, halving
every 0.18 s for the example robot), correct the **model** until they match, then close the outer
loop.

The two frequencies are in `params.toml`, `[pid]`: `inner_natural_hz` and `outer_ratio`. The ratio
is 12. Under about 6 the cascade is close to unstable, and at 4 it is unstable although each loop
is stable alone: the derivation computes the poles.

## 4. The LQR

Q and R are in `params.toml`, `[lqr]`, as the largest acceptable value of each state and of the
input (Bryson's rule, [derivation 03](derivations/03-lqr.md)). To change the robot's character,
change those limits and say why, not the gains:

- holds its spot too softly: lower `max_position_m`;
- too nervous, motors loud: lower `max_input_m_s2`. That raises the cost of input (R is one over its
  square) and the gains come out smaller.

After `codegen`, the sim's tests check the new gain: two solvers agree, the loop is stable, the
delay margin is at least three periods, and it still balances a body 20 % heavier and 50 % taller.

## 5. The roadmap's comparison

Same robot, same floor, same day, `pid` against `lqr`:

| Test | How | Metric |
| --- | --- | --- |
| Standing still | `log on` for 60 s | RMS tilt (camera or pivot reference), drift in mm |
| Push | A 100 g mass on a string, swung from a marked height against the top plate | Largest height recovered from. Impulse = mass x speed at impact |
| Filters | The camera method of [derivation 04](derivations/04-tilt-filters.md#ground-truth-not-another-filter) | RMS error of each filter, same recording |

The simulator's predictions for the first two are in `numbers.md`. The post-mortem is the table of
prediction against measurement, and the explanation of each difference.
