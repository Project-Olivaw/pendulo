"""The control laws the firmware runs, in float64: the reference for firmware/olivaw-control and
firmware/pendulo-core. One step in, one acceleration out.

Sign convention: u > 0 accelerates the wheels forward, which pushes the body's tilt back.
"""

from __future__ import annotations

from dataclasses import dataclass

from .pid import PidGains


def clamp(v: float, lim: float) -> float:
    return max(-lim, min(lim, v))


@dataclass
class Pid:
    """PID with the derivative taken from a measured rate (no differentiated noise) and an
    integrator that stops while the output is saturated in the same direction."""

    kp: float
    ki: float
    kd: float
    out_max: float
    integral: float = 0.0

    def update(self, error: float, rate: float, dt: float) -> float:
        candidate = self.integral + error * dt
        out = self.kp * error + self.ki * candidate + self.kd * rate
        if abs(out) <= self.out_max:
            self.integral = candidate
            return out
        if (out > 0) != (error > 0):  # saturated, but the error is pulling it back: let it integrate
            self.integral = candidate
        return clamp(out, self.out_max)

    def reset(self) -> None:
        self.integral = 0.0


@dataclass
class Cascade:
    """Outer speed loop sets the lean, inner tilt loop sets the wheel acceleration."""

    gains: PidGains
    accel_max: float

    def __post_init__(self) -> None:
        g = self.gains
        self.outer = Pid(g.kp_v, g.ki_v, 0.0, g.theta_ref_max)
        self.inner = Pid(g.kp, 0.0, g.kd, self.accel_max)

    def update(self, theta: float, theta_dot: float, v: float, v_ref: float, dt: float) -> float:
        theta_ref = self.outer.update(v_ref - v, 0.0, dt)
        return self.inner.update(theta - theta_ref, theta_dot, dt)

    def reset(self) -> None:
        self.outer.reset()
        self.inner.reset()


@dataclass
class StateFeedback:
    """u = -K (s - s_ref), clamped. K comes from the LQR."""

    k: tuple[float, float, float, float]
    out_max: float

    def update(self, theta: float, theta_dot: float, x: float, v: float, x_ref: float, v_ref: float) -> float:
        k = self.k
        return clamp(-(k[0] * theta + k[1] * theta_dot + k[2] * (x - x_ref) + k[3] * (v - v_ref)), self.out_max)


@dataclass
class Reference:
    """Turns the stick's speed request into a speed and position the robot can follow."""

    accel: float  # m/s2: how fast the speed reference may change
    v: float = 0.0
    x: float = 0.0

    def update(self, v_wanted: float, dt: float) -> None:
        step = self.accel * dt
        self.v += clamp(v_wanted - self.v, step)
        self.x += self.v * dt

    def reset(self, x: float) -> None:
        self.v, self.x = 0.0, x


@dataclass
class SpeedRamp:
    """The stepper as the model sees it: integrates the commanded acceleration into a wheel speed,
    inside the acceleration and speed limits. Mirrors firmware/pendulo-stepper::SpeedRamp."""

    accel_max: float
    speed_max: float
    v: float = 0.0
    x: float = 0.0
    saturated: bool = False

    def update(self, u: float, dt: float) -> float:
        """Returns the acceleration that really happened."""
        u = clamp(u, self.accel_max)
        v_new = self.v + u * dt
        self.saturated = abs(v_new) > self.speed_max
        v_new = clamp(v_new, self.speed_max)
        applied = (v_new - self.v) / dt
        self.x += 0.5 * (self.v + v_new) * dt
        self.v = v_new
        return applied
