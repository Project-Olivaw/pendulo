"""The wheeled inverted pendulum with wheel acceleration as its input.

State s = [theta, theta_dot, x, x_dot]: tilt from vertical (positive forward), axle position.
Input u = r psi'': the acceleration of the wheel rim RELATIVE TO THE BODY, m/s2, which is what a
stepper motor sets. Derivation and the numbers the tests check: docs/derivations/01-model.md.
"""

from __future__ import annotations

import math

import numpy as np

from .params import Plant

Array = np.ndarray


def theta_ddot(p: Plant, theta: float, theta_dot: float, u: float, push: float = 0.0, push_h: float = 0.0) -> float:
    """Equation (8) of the derivation. `push` is a horizontal force (N) on the body, `push_h`
    metres above the axle: equation (13)."""
    s, c = math.sin(theta), math.cos(theta)
    den = p.J + 2 * p.m_b * p.l * p.r * c + p.M * p.r**2
    num = p.m_b * p.g * p.l * s + p.r * p.m_b * p.l * theta_dot**2 * s - (p.M * p.r + p.m_b * p.l * c) * u
    return (num + push * (p.r + push_h * c)) / den


def deriv(p: Plant, s: Array, u: float, push: float = 0.0, push_h: float = 0.0) -> Array:
    th, thd, _, xd = s
    thdd = theta_ddot(p, th, thd, u, push, push_h)
    return np.array([thd, thdd, xd, u + p.r * thdd])


def rk4(p: Plant, s: Array, u: float, dt: float, push: float = 0.0, push_h: float = 0.0) -> Array:
    k1 = deriv(p, s, u, push, push_h)
    k2 = deriv(p, s + 0.5 * dt * k1, u, push, push_h)
    k3 = deriv(p, s + 0.5 * dt * k2, u, push, push_h)
    k4 = deriv(p, s + dt * k3, u, push, push_h)
    return s + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def motor_torque(p: Plant, s: Array, u: float, push: float = 0.0, push_h: float = 0.0) -> float:
    """Total torque the two motors must give for this state and input, N m (from equation (4))."""
    th, thd, _, _ = s
    thdd = theta_ddot(p, th, thd, u, push, push_h)
    xdd = u + p.r * thdd
    return p.r * (p.M * xdd + p.m_b * p.l * math.cos(th) * thdd - p.m_b * p.l * math.sin(th) * thd**2 - push)


def energy(p: Plant, s: Array) -> float:
    """Kinetic plus potential energy, J. Constant while the wheels are locked to the body (u = 0)
    only if they are also not turning; in general the motors do work. Used by a test."""
    th, thd, _, xd = s
    kin = 0.5 * p.M * xd**2 + p.m_b * p.l * math.cos(th) * xd * thd + 0.5 * p.J * thd**2
    return kin + p.m_b * p.g * p.l * math.cos(th)


def linearise(p: Plant) -> tuple[Array, Array]:
    """A and B about upright, from the closed forms alpha and beta (equations (9) to (11))."""
    a, b, r = p.alpha, p.beta, p.r
    A = np.array([[0, 1, 0, 0], [a, 0, 0, 0], [0, 0, 0, 1], [r * a, 0, 0, 0]], dtype=float)
    B = np.array([[0], [-b], [0], [1 - r * b]], dtype=float)
    return A, B


def linearise_numeric(p: Plant, eps: float = 1e-6) -> tuple[Array, Array]:
    """The same matrices by finite differences on the nonlinear model: an independent check."""
    s0 = np.zeros(4)
    A = np.zeros((4, 4))
    for i in range(4):
        d = np.zeros(4)
        d[i] = eps
        A[:, i] = (deriv(p, s0 + d, 0.0) - deriv(p, s0 - d, 0.0)) / (2 * eps)
    B = ((deriv(p, s0, eps) - deriv(p, s0, -eps)) / (2 * eps)).reshape(4, 1)
    return A, B


def controllability_rank(A: Array, B: Array) -> int:
    n = A.shape[0]
    C = np.hstack([np.linalg.matrix_power(A, i) @ B for i in range(n)])
    return int(np.linalg.matrix_rank(C))
