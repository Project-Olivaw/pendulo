"""docs/derivations/02-pid.md."""

import numpy as np
import pytest

from pendulo_sim import controllers, model, pid

CFG = {"inner_natural_hz": 2.0, "inner_damping": 0.9, "outer_ratio": 12.0, "outer_damping": 1.0}


def poles(example, g):
    A, B = model.linearise(example)
    K = -np.array([[g.kp, g.kd, g.kp * g.ki_v, g.kp * g.kp_v]])
    return np.sort_complex(np.linalg.eigvals(A - B @ K))


def test_page_gains(example):
    g = pid.design(example, CFG, 0.1)
    assert (g.kp, g.kd, g.kp_v, g.ki_v) == pytest.approx((17.045481, 1.932667, 0.589486, 0.308654), abs=1e-6)


def test_inner_loop_has_the_poles_that_were_asked_for(example):
    g = pid.design(example, CFG, 0.1)
    wn = 2 * np.pi * 2.0
    got = np.roots([1, example.beta * g.kd, example.beta * g.kp - example.alpha])
    want = np.roots([1, 2 * 0.9 * wn, wn * wn])
    assert np.sort_complex(got) == pytest.approx(np.sort_complex(want))


def test_page_cascade_poles(example):
    p = poles(example, pid.design(example, CFG, 0.1))
    assert p.real.max() < 0
    assert p[0] == pytest.approx(-6.967 - 7.065j, abs=2e-3)
    assert sorted(p.real)[-2:] == pytest.approx([-3.245, -0.685], abs=2e-3)


def test_page_ratio_four_is_unstable(example):
    p = poles(example, pid.design(example, {**CFG, "outer_ratio": 4.0}, 0.1))
    assert p.real.max() == pytest.approx(0.621, abs=2e-3)


def test_page_pid_algorithm():
    c = controllers.Pid(2.0, 0.5, 0.1, 10.0)
    assert c.update(0.3, -0.2, 0.01) == pytest.approx(0.5815)
    assert c.update(0.3, -0.2, 0.01) == pytest.approx(0.583)


def test_integrator_does_not_wind_up_while_saturated():
    c = controllers.Pid(2.0, 0.5, 0.0, 1.0)
    for _ in range(1000):
        assert c.update(5.0, 0.0, 0.01) == 1.0
    assert c.integral == 0.0
    assert c.update(-0.1, 0.0, 0.01) == pytest.approx(-0.2 - 0.0005)
