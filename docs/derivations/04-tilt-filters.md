# 04 Tilt filters

The controller needs the tilt $\theta$ and its rate. The IMU gives neither cleanly. Three filters,
in the order the roadmap asks for, each one fixing the main fault of the one before; and, at the
end, how to measure which is best without asking another filter.

## What the sensors say

In the robot frame, after the axis mapping in `params.toml`:

- **Gyro**, pitch axis: $\omega_m = \dot\theta + b + n_g$. Fast and clean, but $b$ (a bias of some
  hundredths of rad/s) drifts with temperature, and integrating it makes the angle wander off.
- **Accelerometer**: it measures specific force, the acceleration minus gravity. Standing still that
  is $g$ pointing up, which in the tilted body frame reads $a_x = -g\sin\theta$, $a_z = g\cos\theta$, so

$$\theta_{acc} = \operatorname{atan2}(-a_x,\ a_z) \tag{1}$$

  No drift at all. But the motors shake it, and when the axle accelerates at $\ddot x$ it reads

$$a_x = -g\sin\theta + \ddot x\cos\theta, \qquad a_z = g\cos\theta + \ddot x\sin\theta \tag{2}$$

  and (1) is simply wrong for as long as the robot speeds up or brakes. A balancing robot does that
  all the time.

The filters below use $g = 9.80665$ m/s².

## 1. Complementary filter

Trust the gyro for fast changes and the accelerometer for slow ones. In transfer functions: low-pass
the accelerometer angle, high-pass the integrated gyro, with the same time constant $\tau$ so that
the two add up to exactly one:

$$\hat\theta = \frac{1}{\tau s + 1}\,\theta_{acc} + \frac{\tau s}{\tau s + 1}\cdot\frac{\omega_m}{s} \tag{3}$$

Multiply out, $(\tau s + 1)\hat\theta = \theta_{acc} + \tau\omega_m$, and replace $s\hat\theta$ by
$(\hat\theta_k - \hat\theta_{k-1})/\Delta t$:

$$\hat\theta_k = a\,(\hat\theta_{k-1} + \omega_m\Delta t) + (1 - a)\,\theta_{acc}, \qquad a = \frac{\tau}{\tau + \Delta t} \tag{4}$$

One line of code. Its fault is in (3): a constant gyro bias $b$ passes through $\tau/(\tau s + 1)$,
which at $s = 0$ is $\tau$. The estimate is wrong, forever, by

$$\hat\theta - \theta = \tau\,b \tag{5}$$

With $\tau = 0.5$ s and $b = 0.03$ rad/s that is 0.015 rad, 0.86°. A smaller $\tau$ shrinks it and
lets more accelerometer noise through. There is no good value; the bias has to be estimated.

**Worked number.** $\tau = 0.5$, $\Delta t = 0.004$: $a = 0.5/0.504 = 0.992063$. From
$\hat\theta = 0.05$ with $\omega_m = 0.2$, $a_x = -0.6$, $a_z = 9.79$:
$\theta_{acc} = \operatorname{atan2}(0.6, 9.79) = 0.0612105$, and
$\hat\theta = 0.992063\,(0.0508) + 0.007937\,(0.0612105) = 0.0508826$.

## 2. Linear Kalman filter

Make the bias a state. $\mathbf{x} = [\theta,\ b]^T$, the gyro is the input, the accelerometer angle
(1) is the measurement:

$$\mathbf{x}_k = \underbrace{\begin{bmatrix} 1 & -\Delta t \\ 0 & 1 \end{bmatrix}}_{F}\mathbf{x}_{k-1}
   + \begin{bmatrix} \Delta t \\ 0 \end{bmatrix}\omega_m, \qquad
   z = \underbrace{[\,1\ \ 0\,]}_{H}\,\mathbf{x} + n \tag{6}$$

The filter carries the estimate and its covariance $P$ (how wrong the estimate may be).

**Predict**: $\hat\theta \mathrel{+}= (\omega_m - \hat b)\,\Delta t$ and $P \leftarrow FPF^T + Q$,
which written out for the four entries is

$$P_{00} \mathrel{+}= \Delta t\,(\Delta t\,P_{11} - P_{01} - P_{10} + q_\theta), \quad
  P_{01} \mathrel{-}= \Delta t\,P_{11}, \quad P_{10} \mathrel{-}= \Delta t\,P_{11}, \quad
  P_{11} \mathrel{+}= q_b\,\Delta t \tag{7, 8}$$

**Update** with the innovation $y = \theta_{acc} - \hat\theta$. Because $H = [1\ 0]$ nothing needs a
matrix inverse:

$$S = P_{00} + r, \qquad K = \frac{1}{S}\begin{bmatrix} P_{00} \\ P_{10} \end{bmatrix} \tag{9}$$

$$\hat\theta \mathrel{+}= K_0\,y, \qquad \hat b \mathrel{+}= K_1\,y \tag{10}$$

$$P \leftarrow (I - KH)\,P = \begin{bmatrix} P_{00} - K_0 P_{00} & P_{01} - K_0 P_{01} \\ P_{10} - K_1 P_{00} & P_{11} - K_1 P_{01} \end{bmatrix} \tag{11}$$

The gain is no longer a constant somebody picked: it is large while $P$ is large (just after
power-on) and settles by itself. $K_1$ is negative: if the accelerometer keeps saying the angle is
larger than the gyro integrated to, the gyro must be reading low, so the bias estimate goes down.

**Worked number.** From $\hat\theta = 0.05$, $\hat b = 0.01$, $P = \operatorname{diag}(0.04,\ 0.0025)$,
with $q_\theta = 10^{-6}$, $q_b = 10^{-7}$, $r = 0.004$ and the same sample as above.
Predict: $\hat\theta = 0.05 + 0.19\,(0.004) = 0.05076$, $P_{00} = 0.040000044$, $P_{01} = P_{10} = -10^{-5}$.
Update: $y = 0.0104505$, $S = 0.044000044$, $K_0 = 0.909091$, $K_1 = -0.000227273$;
$\hat\theta = 0.0602604$, $\hat b = 0.00999762$, $P_{00} = 0.00363636$.

Its fault: it still believes (1). Give it the sample of a robot that really leans at 0.06 rad while
accelerating at 1 m/s², which by (2) is $a_x = 0.41$, $a_z = 9.85$. Then
$\theta_{acc} = \operatorname{atan2}(-0.41, 9.85) = -0.0416$: the wrong sign. From the same starting
point the Kalman filter's estimate jumps to $-0.0332$.

## 3. Extended Kalman filter

Stop converting the accelerometer to an angle. Use its two axes as the measurement and (2) as the
measurement model. $\ddot x$ is not a mystery to this robot: the firmware commanded the wheel
acceleration $u$, and equation (10) of [the model page](01-model.md) gives
$a = \ddot x = r\alpha\,\hat\theta + (1 - r\beta)\,u$.

$$h(\theta) = \begin{bmatrix} -g\sin\theta + a\cos\theta \\ g\cos\theta + a\sin\theta \end{bmatrix} \tag{12}$$

$h$ is not linear in $\theta$, so the filter linearises it at the current estimate. That is the
whole meaning of "extended":

$$H = \frac{\partial h}{\partial\,[\theta,\ b]} = \begin{bmatrix} j_x & 0 \\ j_z & 0 \end{bmatrix}, \qquad
  j_x = -g\cos\theta - a\sin\theta, \quad j_z = -g\sin\theta + a\cos\theta \tag{13}$$

The predict step is (7, 8) unchanged. In the update, $S = HPH^T + rI$ is now 2 × 2,

$$S = \begin{bmatrix} j_x^2 P_{00} + r & j_x j_z P_{00} \\ j_x j_z P_{00} & j_z^2 P_{00} + r \end{bmatrix}$$

and is inverted with the 2 × 2 formula (swap the diagonal, negate the rest, divide by the
determinant). Then $K = PH^TS^{-1}$, the state moves by $K\,(z - h(\hat\theta))$ and
$P \leftarrow (I - KH)P$, as before. No matrix library: about thirty lines in
`firmware/olivaw-estimation/src/ekf.rs`.

**Worked number.** Same starting point, the accelerating sample ($a_x = 0.41$, $a_z = 9.85$,
$a = 1.0$), $r = 0.36\ (\text{m/s}^2)^2$. After the predict step $\hat\theta = 0.05076$:
$h = [\,0.50114,\ 9.84476\,]$, $j_x = -9.84476$, $j_z = 0.50114$, innovation
$[\,-0.09114,\ 0.00524\,]$. Result: $\hat\theta = 0.0592358$, $\hat b = 0.00999788$. The truth was
0.06; the linear filter, given the same numbers, said $-0.0332$.

## Where the noise numbers come from

They are not tuning knobs. `design.py` computes them from the `[imu]` table of `params.toml`:

$$q_\theta = \sigma_g^2\,\Delta t \tag{16}$$

Each step integrates one gyro sample with noise $\sigma_g$, adding $(\sigma_g\Delta t)^2$ of
variance to the angle. There are $1/\Delta t$ steps per second, so $\sigma_g^2\Delta t$ per second.
($\sigma_g$ is the gyro noise times `gyro_noise_scale`: the model is never as good as the sensor.)

$$q_b = \sigma_{bw}^2 \tag{17}$$

the bias random walk, in (rad/s)² per second.

$$r_{accel} = \sigma_a^2 + \sigma_{vib}^2, \qquad r_{angle} = r_{accel} / g^2 \tag{18}$$

sensor noise plus motor vibration; divided by $g^2$ because near upright an error $\delta a_x$ is an
angle error $\delta a_x / g$. All four are `[measure]`: they come from a log of the robot standing
with its motors on, and an Allan variance plot of the gyro.

## Where the IMU sits

The IMU is not on the axle. At $(x_i, z_i)$ from it in the body frame, its acceleration is the
axle's plus two terms from the body's rotation:

$$\ddot p_x = \ddot x + \ddot\theta\,(-x_i\sin\theta + z_i\cos\theta) - \dot\theta^2\,(x_i\cos\theta + z_i\sin\theta) \tag{14}$$

$$\ddot p_z = \ddot\theta\,(-x_i\cos\theta - z_i\sin\theta) - \dot\theta^2\,(-x_i\sin\theta + z_i\cos\theta) \tag{15}$$

and the accelerometer reads $(\ddot p_x,\ \ddot p_z + g)$ turned into the body frame. Near upright
the tangential term is $z_i\ddot\theta$ along $x$. The IMU is under the battery tray,
$z_i \approx 24$ mm; a tilt acceleration of 20 rad/s² then adds 0.48 m/s², which read as an angle is
2.8°. At board height, 70 mm up, it would be 8°. That is why the IMU is as close to the axle as the
frame allows. None of the filters models this term; the simulator's sensor model
(`sensors.py`) includes it, so the filters are tested against it.

## Ground truth: not another filter

Comparing the EKF with the complementary filter measures nothing: they share the same sensor and
the same mistakes. A phone's inclinometer app is also a filter on an IMU. The reference must be
physical and independent. Two methods, both giving the tilt of the same recording for all three
filters, which the firmware runs side by side and logs every sample.

**A. Camera and plumb line (owned hardware, no purchase).**

1. Tape a 150 mm steel ruler along the front edge of the left side plate, standing above the robot.
   The edge is straight and parallel to the body's $z$ axis by construction.
2. Hang a plumb line (thread and a nut) in the same picture, in the same plane, 10 cm from the robot.
3. Phone on a tripod at axle height, 1.5 m or more away, looking along the axle. Slow motion,
   120 frames per second or more.
4. The tilt in each frame is the angle between the ruler's edge and the thread. Both are lines in
   the same image, so camera roll cancels. A line fitted to an edge 150 mm long, about 300 pixels,
   is good to roughly 0.1 pixel across: 0.02°. Perspective is the larger error: keep the robot within
   10 cm of the image centre.
5. Time alignment: the firmware blinks the on-board LED at a logged time. Find that frame.
6. Metric: RMS of (filter − camera) over the recording, per filter, same recording. The table goes
   in the post-mortem.

This gives truth while the robot balances and drives, with the motors running, at 120 Hz.

**B. Pivot rig with a magnetic encoder (the roadmap's method; needs an AS5600 and a magnet).**
The body hangs on a pivot through the axle line with an AS5600 reading the pivot angle directly:
12 bits, 0.088° per count, sampled by the same ESP32 over I2C. It needs a printed jig that is not
designed yet, and it is on the "to buy" list. It is better for the standing-still tests and for the
bias convergence time; method A is the one that works while driving.

Neither has been done: there is no robot. The simulator can only compare the filters with its own
true state, which is in [numbers.md](numbers.md) and is a prediction, not a measurement.
