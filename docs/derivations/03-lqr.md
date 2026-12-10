# 03 LQR

The PID of [02](02-pid.md) places poles one loop at a time and hopes the loops do not meet. The
linear-quadratic regulator takes the whole state at once and returns the gain that is best for a
cost that is written down. The work is in writing the cost, and in checking the answer.

## The problem

For $\dot s = As + Bu$ (equation (11) of [the model page](01-model.md)), find $u(t)$ that minimises

$$\mathcal{J} = \int_0^\infty \left(s^T Q\,s + u^T R\,u\right) dt \tag{1}$$

$Q$ says how much each state error costs, $R$ how much input costs. The answer is a constant state
feedback,

$$u = -K s, \qquad K = R^{-1} B^T P \tag{2}$$

where $P$ is the symmetric positive-definite solution of the algebraic Riccati equation

$$A^T P + P A - P B R^{-1} B^T P + Q = 0 \tag{3}$$

**Where (3) comes from.** Guess that the cost still to pay from state $s$ is $V(s) = s^T P s$. Along
the optimal path the cost paid per second equals the drop in $V$:
$\min_u\,[\,s^TQs + u^TRu + \dot V\,] = 0$, with $\dot V = 2 s^T P (As + Bu)$. Setting the derivative
with respect to $u$ to zero gives $2Ru + 2B^TPs = 0$, which is (2). Putting that $u$ back and
requiring the result to hold for every $s$ gives (3).

## Q and R: Bryson's rule

Each weight is one over the square of the largest value that is acceptable. Then every term of the
cost is "1" when its variable is at its limit, and the units cancel.

| Variable | Largest acceptable | Why this number | Weight |
| --- | --- | --- | --- |
| $\theta$ | 0.10 rad (5.7°) | the linear model is good to a few percent up to here | $Q_{11} = 100$ |
| $\dot\theta$ | 1.0 rad/s | crossing the tilt band in 0.1 s is already an emergency | $Q_{22} = 1$ |
| $x$ | 0.10 m | hold position to about a wheel diameter | $Q_{33} = 100$ |
| $\dot x$ | 0.5 m/s | the full-stick driving speed | $Q_{44} = 4$ |
| $u$ | 2.5 m/s² | half the acceleration limit: the other half is reserve for pushes | $R = 0.16$ |

These are in `params.toml` under `[lqr]`. They are design choices, and the place to change the
robot's character: a smaller position limit makes it hold its spot harder and lean more to do it.

## By hand: the tilt subsystem

The 4 × 4 Riccati equation has no tidy closed form, but the 2 × 2 one for tilt alone does, and it
shows what the solver is doing. States $[\theta, \dot\theta]$:

$$A = \begin{bmatrix} 0 & 1 \\ \alpha & 0 \end{bmatrix}, \quad
  B = \begin{bmatrix} 0 \\ -\beta \end{bmatrix}, \quad
  Q = \begin{bmatrix} q_1 & 0 \\ 0 & q_2 \end{bmatrix}, \quad R = \rho, \quad
  P = \begin{bmatrix} p_1 & p_2 \\ p_2 & p_3 \end{bmatrix}$$

$B R^{-1} B^T$ has a single entry, $\beta^2/\rho$ at the bottom right. Writing (3) entry by entry:

$$(1,1):\quad 2\alpha p_2 - \frac{\beta^2}{\rho} p_2^2 + q_1 = 0 \tag{4}$$

$$(2,2):\quad 2 p_2 - \frac{\beta^2}{\rho} p_3^2 + q_2 = 0 \tag{5}$$

$$(1,2):\quad p_1 + \alpha p_3 - \frac{\beta^2}{\rho} p_2 p_3 = 0 \tag{6}$$

(4) is a quadratic in $p_2$ alone; the positive root is the one that gives a positive-definite $P$:

$$p_2 = \frac{\rho}{\beta^2}\left(\alpha + \sqrt{\alpha^2 + q_1\beta^2/\rho}\right), \qquad
  p_3 = \frac{\sqrt{\rho\,(2 p_2 + q_2)}}{\beta} \tag{7}$$

and from (2), $K = -\frac{\beta}{\rho}\,[\,p_2,\ p_3\,]$:

$$k_1 = -\frac{\alpha + \sqrt{\alpha^2 + q_1\beta^2/\rho}}{\beta}, \qquad
  k_2 = -\sqrt{\frac{2 p_2 + q_2}{\rho}} \tag{8}$$

Read (8): with no cost on tilt ($q_1 = 0$), $k_1 = -2\alpha/\beta$. That is the cheapest gain that
stabilises: it mirrors the unstable pole $+\sqrt\alpha$ to $-\sqrt\alpha$ and spends nothing more.
(The PID page found that anything under $\alpha/\beta$ falls.) Raising $q_1$ buys stiffness.

**Worked numbers** (example robot, $q_1 = 100$, $q_2 = 1$, $\rho = 0.16$):
$\sqrt{41.5825^2 + 100\,(11.7038)^2/0.16} = \sqrt{1729.10 + 85611.8} = 295.535$;
$p_2 = 0.16\,(41.5825 + 295.535)/136.979 = 0.393776$; $p_3 = \sqrt{0.16\,(1.787552)}/11.7038 = 0.0456945$;

$$k_1 = -28.8041, \qquad k_2 = -3.34248$$

Closed-loop poles of the subsystem: $-10.23$ and $-28.89$ rad/s. `test_lqr.py` solves the same
2 × 2 problem numerically and must get these numbers.

## Four states, and discrete time

The firmware does not run in continuous time. It measures, computes and holds $u$ constant for one
period $\Delta t$. The exact model for that is

$$s_{k+1} = A_d s_k + B_d u_k, \qquad
\begin{bmatrix} A_d & B_d \\ 0 & 1 \end{bmatrix} = \exp\left(\begin{bmatrix} A & B \\ 0 & 0 \end{bmatrix}\Delta t\right) \tag{9}$$

and the discrete Riccati equation and gain are

$$P = Q + A_d^T P\,(A_d - B_d K), \qquad K = (R + B_d^T P B_d)^{-1} B_d^T P A_d \tag{10}$$

`lqr.py` solves (10) by simply iterating it from $P = Q$ until $P$ stops changing: the Riccati
recursion run backwards in time, a dozen lines that can be read. It then solves it again with
SciPy's solver, and a test requires the two to agree.

**Worked numbers** (example robot, $\Delta t = 4$ ms):

| | $k_\theta$ | $k_{\dot\theta}$ | $k_x$ | $k_{\dot x}$ |
| --- | --- | --- | --- | --- |
| Continuous, (2) and (3) | $-39.4560$ | $-4.51745$ | $-25.0000$ | $-23.0274$ |
| Discrete, (10): **what the firmware uses** | $-36.7222$ | $-4.22924$ | $-22.9879$ | $-21.2217$ |

Units: m/s² per rad, per rad/s, per m, per m/s. Three things to notice. $k_x = -25.0000$ exactly:
for this structure $k_x = -\sqrt{Q_{33}/R} = -\sqrt{100/0.16}$, a useful check on any solver. The
tilt gain is larger than the 2-state $-28.8$, because position errors are now corrected through
tilt. And the discrete gain is about 7 % smaller: holding the input for 4 ms is a small delay, and
the optimal answer to delay is less gain.

Closed-loop poles: $-29.0$, $-10.2$, $-1.38 \pm 1.26j$ rad/s (continuous);
$0.8906$, $0.9599$, $0.9945 \pm 0.0050j$ (discrete, all inside the unit circle).

## Verifying the gain

A gain from a solver is a claim. The checks, all in `sim/tests/`:

1. **Two solvers agree**: our iteration and SciPy, to 1e-8.
2. **The Riccati residual is zero**: put $P$ back into (10).
3. **The closed loop is stable**: eigenvalues of $A_d - B_d K$ inside the unit circle.
4. **Delay margin**: add whole periods of input delay to the discrete model until it goes unstable.
   The example robot survives 7 extra periods (28 ms). The real loop has about one.
5. **Wrong model**: the nonlinear simulator with the body 20 % heavier and its centre of mass 50 %
   higher than the model the gain was computed from still balances.
6. **The firmware has the same numbers**: the gain is written to
   `firmware/pendulo-params/src/generated.rs` by `pendulo codegen`, never typed, and
   `scripts/verify.sh` fails if that file is stale.

What is left for the robot: the roadmap's test (largest push recovered, standing-still tilt RMS,
PID against LQR) on hardware. The simulator's prediction is in [numbers.md](numbers.md).

## Driving

To drive, the reference moves instead of the gain changing:
$u = -K\,[\,\theta,\ \dot\theta,\ x - x_{ref},\ \dot x - v_{ref}\,]^T$, with $v_{ref}$ ramped
towards the stick's request and $x_{ref}$ its integral. When the phone link is lost, $v_{ref}$ ramps
to zero and the robot holds the spot where it stopped.
