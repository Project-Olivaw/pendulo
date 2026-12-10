"""LQR for the linear model: weights by Bryson's rule, zero-order-hold discretisation, and the
Riccati equation solved two ways (our own iteration and SciPy) so one checks the other.

Derivation: docs/derivations/03-lqr.md.
"""

from __future__ import annotations

from typing import Any

import numpy as np
from scipy import linalg

Array = np.ndarray


def bryson(lq: dict[str, Any]) -> tuple[Array, Array]:
    """Q and R: each weight is 1 / (largest acceptable value)^2."""
    limits = [lq["max_tilt_rad"], lq["max_tilt_rate_rad_s"], lq["max_position_m"], lq["max_speed_m_s"]]
    Q = np.diag([1.0 / v**2 for v in limits])
    R = np.array([[1.0 / lq["max_input_m_s2"] ** 2]])
    return Q, R


def c2d(A: Array, B: Array, dt: float) -> tuple[Array, Array]:
    """Exact discretisation for an input held constant over dt: expm of the block matrix [[A, B], [0, 0]]."""
    n, m = B.shape
    blk = np.zeros((n + m, n + m))
    blk[:n, :n], blk[:n, n:] = A, B
    e = linalg.expm(blk * dt)
    return e[:n, :n], e[:n, n:]


def dare_iterate(Ad: Array, Bd: Array, Q: Array, R: Array, tol: float = 1e-12, max_iter: int = 200_000) -> Array:
    """Discrete Riccati equation by running the recursion backwards until it stops changing."""
    P = Q.copy()
    for _ in range(max_iter):
        BtP = Bd.T @ P
        K = np.linalg.solve(R + BtP @ Bd, BtP @ Ad)
        Pn = Q + Ad.T @ P @ (Ad - Bd @ K)
        Pn = 0.5 * (Pn + Pn.T)
        if np.max(np.abs(Pn - P)) <= tol * max(1.0, float(np.max(np.abs(Pn)))):
            return Pn
        P = Pn
    raise RuntimeError("Riccati iteration did not converge")


def gain_from(P: Array, Ad: Array, Bd: Array, R: Array) -> Array:
    BtP = Bd.T @ P
    return np.linalg.solve(R + BtP @ Bd, BtP @ Ad)


def dlqr(Ad: Array, Bd: Array, Q: Array, R: Array) -> tuple[Array, Array]:
    """Gain K (1 x 4) for u = -K s, and the Riccati solution, from our own iteration."""
    P = dare_iterate(Ad, Bd, Q, R)
    return gain_from(P, Ad, Bd, R), P


def dlqr_scipy(Ad: Array, Bd: Array, Q: Array, R: Array) -> Array:
    return gain_from(linalg.solve_discrete_are(Ad, Bd, Q, R), Ad, Bd, R)


def clqr(A: Array, B: Array, Q: Array, R: Array) -> Array:
    """Continuous-time gain, for comparison with the page: K = R^-1 B' P."""
    P = linalg.solve_continuous_are(A, B, Q, R)
    return np.linalg.solve(R, B.T @ P)


def closed_loop_poles(Ad: Array, Bd: Array, K: Array) -> Array:
    return np.linalg.eigvals(Ad - Bd @ K)


def delay_margin_ticks(Ad: Array, Bd: Array, K: Array, max_ticks: int = 40) -> int:
    """How many whole control periods of extra input delay the loop survives (0 = none)."""
    n = Ad.shape[0]
    for d in range(1, max_ticks + 1):
        # augmented state: s, then the d inputs still in the pipe
        Aa = np.zeros((n + d, n + d))
        Aa[:n, :n] = Ad
        Aa[:n, n] = Bd[:, 0]
        for i in range(d - 1):
            Aa[n + i, n + i + 1] = 1.0
        Aa[n + d - 1, :n] = -K[0]
        if np.max(np.abs(np.linalg.eigvals(Aa))) >= 1.0:
            return d - 1
    return max_ticks
