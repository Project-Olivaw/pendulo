# 02 PID

Two loops, one inside the other. The inner loop holds a tilt; the outer loop chooses which tilt, so
that the robot holds a speed. Both sets of gains are computed from the model of
[01](01-model.md), not found by turning knobs.

## Inner loop: tilt

The linear model is $\ddot\theta = \alpha\theta - \beta u$. Take a proportional and a derivative
term on the tilt error:

$$u = k_p\,(\theta - \theta_{ref}) + k_d\,\dot\theta \tag{1}$$

The sign is positive on purpose: leaning forward ($\theta > 0$) must drive the wheels forward
($u > 0$). Substituting, with $\theta_{ref} = 0$:

$$\ddot\theta + \beta k_d\,\dot\theta + (\beta k_p - \alpha)\,\theta = 0 \tag{2}$$

A second-order system. Ask for natural frequency $\omega_n$ and damping $\zeta$,

$$s^2 + 2\zeta\omega_n s + \omega_n^2 \tag{3}$$

and match coefficients:

$$k_p = \frac{\alpha + \omega_n^2}{\beta} \tag{4} \qquad\qquad k_d = \frac{2\zeta\omega_n}{\beta} \tag{5}$$

Two things to read from (2) and (4). The loop is unstable for any $k_p < \alpha/\beta$: below that
gain the wheels do not out-run the fall. And $k_p$ has two parts: $\alpha/\beta$ only cancels
gravity, $\omega_n^2/\beta$ is what makes it stiff.

**No integral term here.** An integrator on tilt would fight the outer loop, which already has one.
**The derivative is the gyro.** $\dot\theta$ is measured directly, so nothing is differentiated and
no noise is amplified by $1/\Delta t$.

**Choosing $\omega_n$.** It must be clearly faster than the fall ($p = \sqrt\alpha = 6.45$ rad/s),
and clearly slower than what the loop delay and the right-half-plane zero at 9.4 rad/s allow.
$\omega_n = 2\pi \cdot 2\ \text{Hz} = 12.57$ rad/s is about $2p$. $\zeta = 0.9$: almost no overshoot.

**Worked numbers** (example robot, $\alpha = 41.5825$, $\beta = 11.7038$):

$$k_p = \frac{41.5825 + 157.914}{11.7038} = 17.0455\ \frac{\text{m/s}^2}{\text{rad}}, \qquad
  k_d = \frac{2\,(0.9)(12.566)}{11.7038} = 1.93267\ \frac{\text{m/s}^2}{\text{rad/s}}$$

## Outer loop: speed

If the inner loop is much faster than the outer one, the outer loop sees a body that is simply *at*
the tilt it asks for. Equation (12) of the model page says what a held tilt does:

$$\dot v = \kappa\,\theta_{ref}, \qquad \kappa = \frac{\alpha}{\beta} \tag{6}$$

An integrator with gain $\kappa$. Put a PI controller on the speed error:

$$\theta_{ref} = k_{pv}\,(v_{ref} - v) + k_{iv}\int (v_{ref} - v)\,dt \tag{7}$$

To go faster, lean forward: positive error, positive lean. The closed loop is

$$s^2 + \kappa k_{pv}\,s + \kappa k_{iv} \tag{8}$$

and matching it to $s^2 + 2\zeta_v\omega_v s + \omega_v^2$:

$$k_{pv} = \frac{2\zeta_v\omega_v}{\kappa} \tag{9} \qquad\qquad k_{iv} = \frac{\omega_v^2}{\kappa} \tag{10}$$

The integral of a speed error is a position error, so $k_{iv}$ is what brings the robot back to
where it started after a push. It also absorbs a centre of mass that is not exactly over the axle:
the robot settles at the small lean that balances it.

The speed $v$ is not measured by an encoder. It is known: the firmware commanded the wheel's
relative speed $v_w$, and $v = v_w + r\dot\theta$ by equation (2) of the model page.

**Worked numbers.** $\kappa = 3.55292$. With $\omega_v = \omega_n / 12 = 1.0472$ rad/s and
$\zeta_v = 1$: $k_{pv} = 2\,(1.0472)/3.55292 = 0.58949$ rad per m/s, $k_{iv} = 1.09662/3.55292 = 0.30865$ rad per m.

## The check that the shortcut hides

"Much faster" was an assumption. Check it. With $v_{ref} = 0$ the integral of $-v$ is $-x$, so the
two loops together are

$$u = k_p\theta + k_d\dot\theta + k_p k_{iv}\,x + k_p k_{pv}\,v \tag{11}$$

A cascade PID is a state feedback in disguise, $u = -Ks$ with
$K = -[\,k_p,\ k_d,\ k_p k_{iv},\ k_p k_{pv}\,]$. Its four closed-loop poles are the eigenvalues of
$A - BK$, and they can be computed exactly instead of assumed:

| Ratio $\omega_n / \omega_v$ | Closed-loop poles | Verdict |
| --- | --- | --- |
| 12 | $-6.97 \pm 7.06j$, $-3.24$, $-0.685$ | stable, damping 0.70 |
| 4 | $+0.62 \pm 11.5j$, $-7.65$, $-1.94$ | **unstable** |

With a ratio of 4 each loop is stable on its own page and the robot falls anyway. The reason is the
term $k_p k_{pv} v$ in (11): it is positive feedback on the wheel speed, the mathematical form of
"to slow down, first speed up so the body leans back". It only works if the tilt loop wins the
race. `sim/tests/test_pid.py` computes these poles; the ratio in `params.toml` is 12.

Compare with the LQR of [03](03-lqr.md), which gets
$K = -[\,39.5,\ 4.52,\ 25.0,\ 23.0\,]$ for the same robot: more of everything, in proportions
nobody would guess. The PID above is $-[\,17.0,\ 1.93,\ 5.26,\ 10.0\,]$.

## The algorithm

`Pid::update(error, rate, dt)` in `firmware/olivaw-control/src/pid.rs`:

1. Candidate integral $I' = I + e\,\Delta t$.
2. Output $o = k_p e + k_i I' + k_d\,\text{rate}$.
3. If $|o| \le o_{max}$: keep $I'$, return $o$.
4. Otherwise return $o$ clamped, and keep $I'$ only if the error is pulling the output back from the
   limit. This is anti-windup by conditional integration: while the wheels are saturated the
   integrator does not keep charging.

**Worked number.** $k_p = 2$, $k_i = 0.5$, $k_d = 0.1$, $e = 0.3$, rate $= -0.2$, $\Delta t = 0.01$.
First call: $I' = 0.003$, $o = 0.6 + 0.0015 - 0.02 = 0.5815$. Second call, same inputs:
$I' = 0.006$, $o = 0.583$.

## Tuning on the robot

The computed gains are the starting point. What gets adjusted on the robot is the **model**, by
measurement, not the gains by feel:

1. **Sign test, wheels in the air.** Tilt the body forward by hand: both wheels must turn forward.
2. **Inner loop alone** ($k_{pv} = k_{iv} = 0$), on a tether, short runs. Tap it and log $\theta$.
   The ringing must have the frequency and decay of (3):
   $f = \omega_n\sqrt{1 - \zeta^2} / 2\pi$. With $\zeta = 0.9$ there is almost none, so for this
   test set $\zeta = 0.3$: the model predicts ringing at 1.9 Hz that halves every 0.18 s.
3. **If the measured frequency is off**, $\alpha$ or $\beta$ is wrong. Fix the mass, the height of
   the centre of mass or the inertia in `params.toml` under `[identified]`
   ([06 Tune](../06-tune.md) says how to measure each), regenerate the gains, and repeat step 2.
   Do not edit a gain by hand to hide a model error: the LQR uses the same model and would inherit it.
4. **Close the outer loop** at ratio 12. Push the robot 10 cm: it must return in about
   $4/\omega_v \approx 4$ s without ringing. If it rings, the inner loop is slower than the model
   says (delay, lost steps): raise the ratio, then find the delay.
5. Write the result in the post-mortem: computed gains, final gains, and which measurement moved them.
