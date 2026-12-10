# Derivations

The maths the code implements, written before the code. The roadmap's rule is *derive before
delegating*: a filter, a controller or a solver gets a page here first, and a test then checks the
code against a number worked out on that page.

| Page | What it derives | Code | Test that checks the page's numbers |
| --- | --- | --- | --- |
| [01 The model](01-model.md) | Wheeled inverted pendulum with wheel acceleration as input, linearisation, the unstable pole | `sim/src/pendulo_sim/model.py` | `sim/tests/test_model.py`, `firmware/pendulo-core/tests/closed_loop.rs` |
| [02 PID](02-pid.md) | Cascade PID by pole placement, and why the two loops must be far apart | `sim/.../pid.py`, `firmware/olivaw-control/src/pid.rs` | `sim/tests/test_pid.py`, `firmware/olivaw-control/tests/worked.rs` |
| [03 LQR](03-lqr.md) | Q and R by Bryson's rule, the Riccati equation by hand for two states, the gain for four | `sim/.../lqr.py`, `firmware/olivaw-control/src/feedback.rs` | `sim/tests/test_lqr.py`, `firmware/olivaw-control/tests/worked.rs` |
| [04 Tilt filters](04-tilt-filters.md) | Complementary filter, linear Kalman filter, extended Kalman filter, and how to get ground truth | `sim/.../estimators.py`, `firmware/olivaw-estimation/` | `sim/tests/test_estimators.py`, `firmware/olivaw-estimation/tests/worked.rs` |
| [05 Steps](05-steps.md) | Step timing without lost steps, the acceleration limit, TMC2209 current and CRC | `sim/.../stepper.py`, `sim/.../tmc.py`, `firmware/pendulo-stepper/`, `firmware/olivaw-tmc2209/` | `sim/tests/test_stepper.py`, `firmware/pendulo-stepper/tests/worked.rs`, `firmware/olivaw-tmc2209/tests/worked.rs` |
| [Numbers](numbers.md) | The same formulas with this robot's numbers. Generated: `cd sim && uv run pendulo report --write` | | |

## The example robot

Every page works its numbers on one small, round set of values, so the pages do not change when the
CAD does. They are close to the real estimate but they are **not** the robot: the robot's own
numbers are in [numbers.md](numbers.md).

| Symbol | Meaning | Example value |
| --- | --- | --- |
| $m_b$ | mass of everything that tilts | 1.0 kg |
| $l$ | height of that mass's centre above the axle | 0.03 m |
| $J$ | its inertia about the axle ($I_b + m_b l^2$) | 2.0e-3 kg m² |
| $m_w$ | both wheels | 0.1 kg |
| $I_w$ | both wheels and both rotors, about the axle | 1.5e-4 kg m² |
| $r$ | wheel radius | 0.045 m |
| $g$ | gravity | 9.81 m/s² |
| $\Delta t$ | control period | 0.004 s (250 Hz) |

## Conventions

- Robot frame: $x$ forward, $y$ left, $z$ up.
- $\theta$: tilt of the body from vertical, positive when it leans **forward**. It is a rotation
  about $+y$.
- $x$: position of the axle along the floor. $\varphi = x / r$: angle of the wheels in the world.
- $\psi = \varphi - \theta$: angle of the wheels **relative to the body**. This is what a stepper
  motor sets.
- $u = r\ddot\psi$: the input. Acceleration of the wheel rim relative to the body, in m/s².
