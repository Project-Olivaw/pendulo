"""docs/derivations/04-tilt-filters.md."""

import math

import pytest

from pendulo_sim import estimators as est
from pendulo_sim import simulate
from pendulo_sim.simulate import Scenario

START = {"theta": 0.05, "bias": 0.01, "p": [0.04, 0.0, 0.0, 0.0025]}


def test_page_accel_angle():
    assert est.accel_angle(-0.6, 9.79) == pytest.approx(0.0612105, abs=1e-7)
    assert est.accel_angle(0.41, 9.85) == pytest.approx(-0.0416004, abs=1e-6)


def test_page_complementary():
    f = est.Complementary(0.5, theta=0.05)
    assert f.update(0.2, -0.6, 9.79, 0.004) == pytest.approx(0.0508826, abs=1e-7)


def test_complementary_keeps_the_error_tau_times_bias():
    f, bias = est.Complementary(0.5), 0.03
    for _ in range(5000):
        f.update(bias, 0.0, est.G, 0.004)
    assert f.theta == pytest.approx(0.5 * bias, rel=1e-3)


def test_page_kalman():
    f = est.Kalman(1e-6, 1e-7, 0.004, **START)
    assert f.update(0.2, -0.6, 9.79, 0.004) == pytest.approx(0.0602604, abs=1e-7)
    assert f.bias == pytest.approx(0.00999762, abs=1e-8)
    assert f.p[0] == pytest.approx(0.00363636, abs=1e-8)
    assert f.p[1] == pytest.approx(f.p[2])


def test_kalman_finds_the_bias():
    f, bias = est.Kalman(1e-6, 1e-7, 0.004), 0.03
    for _ in range(int(5 / 0.004)):
        f.update(bias, 0.0, est.G, 0.004)
    assert f.bias == pytest.approx(bias, abs=0.003)
    assert abs(f.theta) < 0.002


def test_page_kalman_is_fooled_by_acceleration_and_the_ekf_is_not():
    k = est.Kalman(1e-6, 1e-7, 0.004, **START)
    assert k.update(0.2, 0.41, 9.85, 0.004) == pytest.approx(-0.0332040, abs=1e-6)
    e = est.Ekf(1e-6, 1e-7, 0.36, **START)
    assert e.update(0.2, 0.41, 9.85, 1.0, 0.004) == pytest.approx(0.0592358, abs=1e-6)
    assert e.bias == pytest.approx(0.00999788, abs=1e-8)


def test_ekf_measurement_model_matches_the_physics():
    """A robot leaning at theta and accelerating at a reads what equation (2) says."""
    theta, a = 0.06, 1.0
    ax = -est.G * math.sin(theta) + a * math.cos(theta)
    az = est.G * math.cos(theta) + a * math.sin(theta)
    f = est.Ekf(1e-6, 1e-7, 0.36, theta=theta, bias=0.0, p=[1e-4, 0, 0, 1e-6])
    assert f.update(0.0, ax, az, a, 0.004) == pytest.approx(theta, abs=1e-9)


@pytest.mark.parametrize("name", ["complementary", "kalman", "ekf"])
def test_standing_error_is_under_half_a_degree_in_the_simulator(robot, name):
    lg = simulate.run(robot, Scenario(seconds=10.0, seed=1))
    assert math.degrees(lg.rmse(name, after=5.0)) < 0.5


def test_ekf_is_the_one_that_survives_driving(robot):
    lg = simulate.run(robot, Scenario(seconds=10.0, seed=1, v_ref=0.5, v_ref_from=1.0, v_ref_to=5.0))
    assert math.degrees(lg.rmse("ekf")) < 0.5
    assert lg.rmse("kalman") > 2 * lg.rmse("ekf")
