"""Cascade PID gains by pole placement on the linear model. Derivation: docs/derivations/02-pid.md.

Inner loop (tilt):  u = kp (theta - theta_ref) + kd theta_dot
Outer loop (speed): theta_ref = kp_v (v_ref - v) + ki_v integral(v_ref - v)
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from .params import Plant


@dataclass(frozen=True)
class PidGains:
    kp: float  # m/s2 per rad
    kd: float  # m/s2 per rad/s
    kp_v: float  # rad per m/s
    ki_v: float  # rad per m
    theta_ref_max: float  # rad: the outer loop may not ask for more lean than this


def design(p: Plant, cfg: dict[str, Any], theta_ref_max: float) -> PidGains:
    wn = 2 * math.pi * cfg["inner_natural_hz"]
    zeta = cfg["inner_damping"]
    kp = (p.alpha + wn**2) / p.beta  # equation (4)
    kd = 2 * zeta * wn / p.beta  # equation (5)
    kappa = p.alpha / p.beta  # equation (6): v_dot = kappa theta_ref
    wv = wn / cfg["outer_ratio"]
    kp_v = 2 * cfg["outer_damping"] * wv / kappa  # equation (9)
    ki_v = wv**2 / kappa  # equation (10)
    return PidGains(kp=kp, kd=kd, kp_v=kp_v, ki_v=ki_v, theta_ref_max=theta_ref_max)
