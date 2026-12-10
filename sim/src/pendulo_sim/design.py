"""Everything that is designed from the model, computed once: the bundle the report, the tests,
the simulator and the firmware code generator all read."""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import cache
from typing import Any

import numpy as np

from . import lqr, model, params, pid
from .params import G, Plant


@dataclass(frozen=True)
class FilterNoise:
    q_theta: float  # rad2 per second, added to P00
    q_bias: float  # (rad/s)2 per second, added to P11
    r_angle: float  # rad2: variance of the accelerometer angle
    r_accel: float  # (m/s2)2: variance of one accelerometer axis
    p0_theta: float
    p0_bias: float


@dataclass(frozen=True)
class Design:
    p: dict[str, Any]
    plant: Plant
    dt: float
    A: np.ndarray
    B: np.ndarray
    Ad: np.ndarray
    Bd: np.ndarray
    Q: np.ndarray
    R: np.ndarray
    K: np.ndarray  # discrete LQR gain, the one the firmware uses
    K_continuous: np.ndarray
    pid: pid.PidGains
    noise: FilterNoise
    torque_available: float  # both motors together, N m: docs/derivations/05-steps.md eq. (6)


def filter_noise(p: dict[str, Any], dt: float) -> FilterNoise:
    """Equations (16) to (18) of docs/derivations/04-tilt-filters.md."""
    i, e = p["imu"], p["estimator"]
    sigma_g = i["gyro_noise_rad_s"] * e["gyro_noise_scale"]
    sigma_a2 = i["accel_noise_m_s2"] ** 2 + i["accel_vibration_m_s2"] ** 2
    return FilterNoise(
        q_theta=sigma_g**2 * dt,
        q_bias=i["gyro_bias_walk_rad_s_sqrt_s"] ** 2,
        r_angle=sigma_a2 / G**2,
        r_accel=sigma_a2,
        p0_theta=e["initial_angle_sigma_rad"] ** 2,
        p0_bias=e["initial_bias_sigma_rad_s"] ** 2,
    )


def torque_available(p: dict[str, Any]) -> float:
    m, dr = p["motor"], p["driver"]
    ratio = min(1.0, math.sqrt(2) * dr["run_current_ma"] / 1000 / m["rated_current_a"])
    return 2 * m["holding_torque_nm"] * dr["pullout_derating"] * ratio


def make(p: dict[str, Any], plant: Plant) -> Design:
    dt = 1.0 / p["control"]["control_hz"]
    A, B = model.linearise(plant)
    Ad, Bd = lqr.c2d(A, B, dt)
    Q, R = lqr.bryson(p["lqr"])
    K, _ = lqr.dlqr(Ad, Bd, Q, R)
    gains = pid.design(plant, p["pid"], theta_ref_max=p["lqr"]["max_tilt_rad"])
    return Design(
        p, plant, dt, A, B, Ad, Bd, Q, R, K, lqr.clqr(A, B, Q, R), gains, filter_noise(p, dt), torque_available(p)
    )


@cache
def current() -> Design:
    return make(params.load(), params.plant())
