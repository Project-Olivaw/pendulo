"""What the IMU would read: the simulator's side of the tilt filters' problem.

The IMU sits at (imu_x, imu_z) from the axle in the body frame, so it feels the axle's
acceleration, the tilt's angular acceleration times its lever arm, and the centripetal term.
Equations (14) and (15) of docs/derivations/04-tilt-filters.md.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from .params import G


@dataclass
class ImuModel:
    imu_x: float  # m ahead of the axle
    imu_z: float  # m above the axle
    gyro_noise: float
    gyro_bias: float
    bias_walk: float
    accel_noise: float
    vibration: float
    lowpass_hz: float
    rng: np.random.Generator = field(default_factory=lambda: np.random.default_rng(0))
    _lp: np.ndarray | None = None

    @classmethod
    def from_params(cls, p: dict[str, Any], seed: int = 0, noise: bool = True) -> ImuModel:
        i, f = p["imu"], p["frame"]
        k = 1.0 if noise else 0.0
        rng = np.random.default_rng(seed)
        z = (f["tray_bottom_z_mm"] - i["board_thickness_mm"] - p["wheel"]["diameter_mm"] / 2) / 1000
        return cls(
            imu_x=0.0,
            imu_z=z,
            gyro_noise=k * i["gyro_noise_rad_s"],
            gyro_bias=k * float(rng.uniform(-1, 1)) * i["gyro_bias_rad_s"],
            bias_walk=k * i["gyro_bias_walk_rad_s_sqrt_s"],
            accel_noise=k * i["accel_noise_m_s2"],
            vibration=k * i["accel_vibration_m_s2"],
            lowpass_hz=i["dlpf_hz"],
            rng=rng,
        )

    def ideal(self, theta: float, theta_dot: float, theta_ddot: float, x_ddot: float) -> tuple[float, float, float]:
        """(gyro, ax, az) with no noise and no filtering."""
        s, c = math.sin(theta), math.cos(theta)
        xi, zi = self.imu_x, self.imu_z
        px = x_ddot + theta_ddot * (-xi * s + zi * c) - theta_dot**2 * (xi * c + zi * s)
        pz = theta_ddot * (-xi * c - zi * s) - theta_dot**2 * (-xi * s + zi * c)
        fx, fz = px, pz + G  # specific force in the world frame
        return theta_dot, fx * c - fz * s, fx * s + fz * c

    def filter(self, raw: tuple[float, float, float], dt: float) -> None:
        """The chip's low-pass, run on the simulator's fine time grid."""
        v = np.array(raw)
        if self._lp is None:
            self._lp = v
            return
        a = 1.0 - math.exp(-2 * math.pi * self.lowpass_hz * dt)
        self._lp = self._lp + a * (v - self._lp)

    def sample(self, dt: float, moving: bool) -> tuple[float, float, float]:
        """One reading at the control rate: the filtered signal plus noise, bias and vibration."""
        assert self._lp is not None
        self.gyro_bias += self.bias_walk * math.sqrt(dt) * float(self.rng.normal())
        sigma_a = math.hypot(self.accel_noise, self.vibration if moving else 0.0)
        gyro = self._lp[0] + self.gyro_bias + self.gyro_noise * float(self.rng.normal())
        ax = self._lp[1] + sigma_a * float(self.rng.normal())
        az = self._lp[2] + sigma_a * float(self.rng.normal())
        return float(gyro), float(ax), float(az)
