"""docs/derivations/03-lqr.md."""

import math

import numpy as np
import pytest
from conftest import DT

from pendulo_sim import lqr, model

Q, R = np.diag([100.0, 1.0, 100.0, 4.0]), np.array([[0.16]])


def test_bryson():
    q, r = lqr.bryson(
        {
            "max_tilt_rad": 0.10,
            "max_tilt_rate_rad_s": 1.0,
            "max_position_m": 0.10,
            "max_speed_m_s": 0.5,
            "max_input_m_s2": 2.5,
        }
    )
    assert np.allclose(q, Q) and np.allclose(r, R)


def test_page_two_state_closed_form(example):
    a, b, q1, q2, rho = example.alpha, example.beta, 100.0, 1.0, 0.16
    root = math.sqrt(a * a + q1 * b * b / rho)
    p2 = rho / b**2 * (a + root)
    k1, k2 = -(a + root) / b, -math.sqrt((2 * p2 + q2) / rho)
    assert (p2, k1, k2) == pytest.approx((0.393776, -28.804120, -3.342484), abs=2e-6)
    A, B = np.array([[0, 1], [a, 0]]), np.array([[0], [-b]])
    K = lqr.clqr(A, B, np.diag([q1, q2]), np.array([[rho]]))
    assert K[0] == pytest.approx([k1, k2], abs=1e-6)
    assert np.sort(np.linalg.eigvals(A - B @ K).real) == pytest.approx([-28.8900, -10.2296], abs=1e-4)


def test_page_gains(example):
    A, B = model.linearise(example)
    assert lqr.clqr(A, B, Q, R)[0] == pytest.approx([-39.455983, -4.517452, -25.0, -23.027413], abs=1e-5)
    Ad, Bd = lqr.c2d(A, B, DT)
    K, P = lqr.dlqr(Ad, Bd, Q, R)
    assert K[0] == pytest.approx([-36.722234, -4.229237, -22.987934, -21.221668], abs=1e-5)
    assert lqr.dlqr_scipy(Ad, Bd, Q, R) == pytest.approx(K, abs=1e-8)
    residual = Q + Ad.T @ P @ (Ad - Bd @ K) - P
    assert np.abs(residual).max() < 1e-6
    poles = np.sort_complex(lqr.closed_loop_poles(Ad, Bd, K))
    assert np.abs(poles).max() < 1.0
    assert poles[0].real == pytest.approx(0.89063, abs=1e-5)
    assert lqr.delay_margin_ticks(Ad, Bd, K) == 7


def test_c2d_against_series(example):
    A, B = model.linearise(example)
    Ad, Bd = lqr.c2d(A, B, DT)
    series = np.eye(4) + A * DT + A @ A * DT**2 / 2 + A @ A @ A * DT**3 / 6
    assert np.allclose(Ad, series, atol=1e-8)
    assert np.allclose(Bd, (np.eye(4) * DT + A * DT**2 / 2 + A @ A * DT**3 / 6) @ B, atol=1e-7)


def test_robot_gain_is_stable_and_is_what_the_firmware_has(robot):
    assert np.abs(lqr.closed_loop_poles(robot.Ad, robot.Bd, robot.K)).max() < 1.0
    assert lqr.delay_margin_ticks(robot.Ad, robot.Bd, robot.K) >= 3
    from pendulo_sim import rustgen

    text = rustgen.OUT.read_text()
    assert text == rustgen.render(robot), "run `uv run pendulo codegen`"
