"""Three tilt estimators, in the order the roadmap asks for. Reference implementations in float64;
the firmware's are the same equations in f32 (firmware/olivaw-estimation) and are tested against
fixtures written from these. Derivation: docs/derivations/04-tilt-filters.md.

Inputs, in the robot frame: gyro = pitch rate (rad/s, positive tilting forward),
ax = specific force forward, az = specific force up (m/s2). Standing still: ax = -g sin(theta),
az = g cos(theta).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

G = 9.80665


def accel_angle(ax: float, az: float) -> float:
    """Tilt from the direction of gravity alone. Equation (1)."""
    return math.atan2(-ax, az)


@dataclass
class Complementary:
    tau: float
    theta: float = 0.0

    def update(self, gyro: float, ax: float, az: float, dt: float) -> float:
        a = self.tau / (self.tau + dt)  # equation (4)
        self.theta = a * (self.theta + gyro * dt) + (1 - a) * accel_angle(ax, az)
        return self.theta


@dataclass
class Kalman:
    """Linear Kalman filter. State [theta, gyro bias]; measurement: the accelerometer angle."""

    q_theta: float  # process noise added to P00 per second
    q_bias: float  # process noise added to P11 per second
    r_angle: float  # measurement variance, rad2
    theta: float = 0.0
    bias: float = 0.0
    p: list[float] = field(default_factory=lambda: [1.0, 0.0, 0.0, 1.0])  # P00 P01 P10 P11

    def update(self, gyro: float, ax: float, az: float, dt: float) -> float:
        # predict: equations (7) and (8)
        self.theta += (gyro - self.bias) * dt
        p00, p01, p10, p11 = self.p
        p00 += dt * (dt * p11 - p01 - p10 + self.q_theta)
        p01 -= dt * p11
        p10 -= dt * p11
        p11 += self.q_bias * dt
        # update: equations (9) to (11)
        y = accel_angle(ax, az) - self.theta
        s = p00 + self.r_angle
        k0, k1 = p00 / s, p10 / s
        self.theta += k0 * y
        self.bias += k1 * y
        self.p = [p00 - k0 * p00, p01 - k0 * p01, p10 - k1 * p00, p11 - k1 * p01]
        return self.theta

    def rate(self, gyro: float) -> float:
        return gyro - self.bias


@dataclass
class Ekf:
    """Extended Kalman filter. Same state; the measurement is the raw accelerometer vector, and the
    robot's own acceleration `a_fwd` (known: the firmware commands it) is part of the model."""

    q_theta: float
    q_bias: float
    r_accel: float  # variance of each accelerometer axis, (m/s2)^2
    theta: float = 0.0
    bias: float = 0.0
    p: list[float] = field(default_factory=lambda: [1.0, 0.0, 0.0, 1.0])

    def update(self, gyro: float, ax: float, az: float, a_fwd: float, dt: float) -> float:
        self.theta += (gyro - self.bias) * dt
        p00, p01, p10, p11 = self.p
        p00 += dt * (dt * p11 - p01 - p10 + self.q_theta)
        p01 -= dt * p11
        p10 -= dt * p11
        p11 += self.q_bias * dt
        s, c = math.sin(self.theta), math.cos(self.theta)
        hx, hz = -G * s + a_fwd * c, G * c + a_fwd * s  # equation (12): what the accelerometer should read
        jx, jz = -G * c - a_fwd * s, -G * s + a_fwd * c  # equation (13): d h / d theta
        yx, yz = ax - hx, az - hz
        # S = H P H' + R with H = [[jx, 0], [jz, 0]]; inverted by hand (2 x 2)
        s00 = jx * p00 * jx + self.r_accel
        s01 = jx * p00 * jz
        s11 = jz * p00 * jz + self.r_accel
        det = s00 * s11 - s01 * s01
        i00, i01, i11 = s11 / det, -s01 / det, s00 / det
        # K = P H' S^-1: row 0 for theta, row 1 for the bias
        a0, b0 = p00 * jx, p00 * jz
        a1, b1 = p10 * jx, p10 * jz
        k00, k01 = a0 * i00 + b0 * i01, a0 * i01 + b0 * i11
        k10, k11 = a1 * i00 + b1 * i01, a1 * i01 + b1 * i11
        self.theta += k00 * yx + k01 * yz
        self.bias += k10 * yx + k11 * yz
        g0 = k00 * jx + k01 * jz  # (K H) column 0, row 0
        g1 = k10 * jx + k11 * jz  # row 1
        self.p = [p00 - g0 * p00, p01 - g0 * p01, p10 - g1 * p00, p11 - g1 * p01]
        return self.theta

    def rate(self, gyro: float) -> float:
        return gyro - self.bias
