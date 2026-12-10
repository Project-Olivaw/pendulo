"""Closed loop: the nonlinear plant, the IMU model, a tilt filter, a controller and the stepper's
limits, stepped at the firmware's control rate. Everything a test or a plot needs is in the log.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from . import controllers, estimators, model
from .design import Design
from .sensors import ImuModel

SUBSTEPS = 4  # plant integration steps per control tick


@dataclass
class Scenario:
    controller: str = "lqr"  # "lqr" or "pid"
    estimator: str = "ekf"  # "complementary", "kalman", "ekf" or "truth"
    seconds: float = 5.0
    theta0: float = 0.0  # rad
    push_ns: float = 0.0  # horizontal impulse on the body, N s
    push_at: float = 1.0  # s
    push_ms: float = 20.0  # how long the push lasts
    push_height: float = 0.08  # m above the axle
    v_ref: float = 0.0  # stick, m/s
    v_ref_from: float = 0.0  # s
    v_ref_to: float = 1e9  # s
    delay_ticks: int = 1  # whole control ticks of delay on top of the sample-and-hold itself
    noise: bool = True
    seed: int = 0
    gyro_bias: float | None = None  # rad/s; None draws one from the IMU's range
    mass_scale: float = 1.0  # the real body is this much heavier than the model the gains came from
    height_scale: float = 1.0  # ... and its centre of mass this much higher


@dataclass
class Log:
    t: np.ndarray
    theta: np.ndarray
    theta_dot: np.ndarray
    x: np.ndarray
    v: np.ndarray
    u: np.ndarray
    torque: np.ndarray
    est: dict[str, np.ndarray] = field(default_factory=dict)
    bias: dict[str, np.ndarray] = field(default_factory=dict)
    imu: list[tuple[float, float, float, float]] = field(default_factory=list)  # gyro, ax, az, a_fwd per tick
    fell: bool = False
    saturated_ticks: int = 0
    imu_bias: float = 0.0  # the gyro bias the simulated IMU really had at the end
    torque_available: float = 0.0

    @property
    def lost_steps(self) -> bool:
        """True if the run asked the motors for more torque than the budget assumes they have."""
        return bool(self.torque.max() > self.torque_available)

    def rmse(self, name: str, after: float = 1.0) -> float:
        m = self.t >= after
        return float(np.sqrt(np.mean((self.est[name][m] - self.theta[m]) ** 2)))

    def settle_time(self, after: float, band: float = 0.02) -> float:
        """Seconds after `after` until |theta| stays inside the band."""
        m = np.where((self.t >= after) & (np.abs(self.theta) > band))[0]
        return float(self.t[m[-1]] - after) if len(m) else 0.0


def run(d: Design, sc: Scenario) -> Log:
    p, dt = d.p, d.dt
    plant = d.plant
    if sc.mass_scale != 1.0 or sc.height_scale != 1.0:
        from dataclasses import replace

        mb, l = plant.m_b * sc.mass_scale, plant.l * sc.height_scale
        plant = replace(plant, m_b=mb, l=l, J=plant.J * sc.mass_scale * sc.height_scale**2)
    n = round(sc.seconds / dt)
    imu = ImuModel.from_params(p, seed=sc.seed, noise=sc.noise)
    if sc.gyro_bias is not None:
        imu.gyro_bias = sc.gyro_bias
    nz = d.noise
    filters = {
        "complementary": estimators.Complementary(p["estimator"]["complementary_tau_s"], theta=sc.theta0),
        "kalman": estimators.Kalman(
            nz.q_theta, nz.q_bias, nz.r_angle, theta=sc.theta0, p=[nz.p0_theta, 0, 0, nz.p0_bias]
        ),
        "ekf": estimators.Ekf(nz.q_theta, nz.q_bias, nz.r_accel, theta=sc.theta0, p=[nz.p0_theta, 0, 0, nz.p0_bias]),
    }
    c = p["control"]
    ramp = controllers.SpeedRamp(c["max_accel_m_s2"], c["max_speed_m_s"])
    ref = controllers.Reference(c["drive_accel_m_s2"])
    cascade = controllers.Cascade(d.pid, c["max_accel_m_s2"])
    k = d.K[0]
    feedback = controllers.StateFeedback((float(k[0]), float(k[1]), float(k[2]), float(k[3])), c["max_accel_m_s2"])
    s = np.array([sc.theta0, 0.0, 0.0, 0.0])
    pipe = [0.0] * (sc.delay_ticks + 1)
    applied = 0.0
    log = Log(*(np.zeros(n) for _ in range(7)))
    for name in filters:
        log.est[name], log.bias[name] = np.zeros(n), np.zeros(n)
    force = sc.push_ns / (sc.push_ms / 1000) if sc.push_ns else 0.0
    cutoff = p["safety"]["tilt_cutoff_rad"]
    h = dt / SUBSTEPS
    for i in range(n):
        t = i * dt
        # the plant moves for one tick under the input decided `delay_ticks` ago
        applied = ramp.update(pipe.pop(0), dt)
        tau = 0.0
        for j in range(SUBSTEPS):
            tt = t + j * h
            push = force if sc.push_at <= tt < sc.push_at + sc.push_ms / 1000 else 0.0
            thdd = model.theta_ddot(plant, s[0], s[1], applied, push, sc.push_height)
            imu.filter(imu.ideal(s[0], s[1], thdd, applied + plant.r * thdd), h)
            tau = max(tau, abs(model.motor_torque(plant, s, applied, push, sc.push_height)))
            s = model.rk4(plant, s, applied, h, push, sc.push_height)
        gyro, ax, az = imu.sample(dt, moving=True)
        a_fwd = applied * (1 - d.plant.r * d.plant.beta) + d.plant.r * d.plant.alpha * filters["ekf"].theta
        log.imu.append((gyro, ax, az, a_fwd))
        filters["complementary"].update(gyro, ax, az, dt)
        filters["kalman"].update(gyro, ax, az, dt)
        filters["ekf"].update(gyro, ax, az, a_fwd, dt)
        for name, f in filters.items():
            log.est[name][i] = f.theta
            log.bias[name][i] = getattr(f, "bias", 0.0)
        if sc.estimator == "truth":
            theta, rate = s[0], s[1]
        else:
            f = filters[sc.estimator]
            theta = f.theta
            rate = gyro - getattr(f, "bias", 0.0)
        v_hat = ramp.v + d.plant.r * rate
        x_hat = ramp.x + d.plant.r * theta
        ref.update(sc.v_ref if sc.v_ref_from <= t < sc.v_ref_to else 0.0, dt)
        if sc.controller == "lqr":
            u = feedback.update(theta, rate, x_hat, v_hat, ref.x, ref.v)
        else:
            u = cascade.update(theta, rate, v_hat, ref.v, dt)
        pipe.append(u)
        log.saturated_ticks += int(ramp.saturated)
        log.t[i], log.theta[i], log.theta_dot[i], log.x[i], log.v[i] = t + dt, s[0], s[1], s[2], s[3]
        log.u[i], log.torque[i] = applied, tau
        if abs(s[0]) > cutoff:
            log.fell = True
            for arr in (log.t, log.theta, log.theta_dot, log.x, log.v, log.u, log.torque):
                arr[i + 1 :] = arr[i]
            log.t[i + 1 :] = [(j + 1) * dt for j in range(i + 1, n)]
            break
    log.imu_bias = imu.gyro_bias
    log.torque_available = d.torque_available
    return log


def max_push(
    d: Design, controller: str, estimator: str = "ekf", hi: float = 3.0, tol: float = 0.005, within_torque: bool = True
) -> float:
    """Largest impulse (N s) the robot recovers from, by bisection. Noise off: a repeatable number.
    With `within_torque`, a run that asks for more torque than the motors are assumed to have counts
    as a failure: a stepper that loses steps is no longer the robot the model describes."""
    lo = 0.0
    while hi - lo > tol:
        mid = 0.5 * (lo + hi)
        lg = run(d, Scenario(controller=controller, estimator=estimator, push_ns=mid, noise=False, seconds=4.0))
        if lg.fell or abs(lg.theta[-1]) > 0.05 or math.isnan(lg.theta[-1]) or (within_torque and lg.lost_steps):
            hi = mid
        else:
            lo = mid
    return lo
