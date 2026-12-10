"""The roadmap's questions, asked of the simulator: does it balance, does it take a push, does it
survive a model that is wrong. These are predictions. The robot's answers go in the post-mortem."""

import math

import numpy as np
import pytest

from pendulo_sim import simulate
from pendulo_sim.simulate import Scenario

BOTH = pytest.mark.parametrize("ctrl", ["pid", "lqr"])


@BOTH
@pytest.mark.parametrize("estimator", ["complementary", "kalman", "ekf"])
def test_recovers_from_a_lean(robot, ctrl, estimator):
    lg = simulate.run(robot, Scenario(controller=ctrl, estimator=estimator, theta0=0.10, seconds=6.0))
    assert not lg.fell
    assert np.abs(lg.theta[lg.t > 4.0]).max() < 0.03


@BOTH
def test_stands_for_a_minute_without_walking_away(robot, ctrl):
    lg = simulate.run(robot, Scenario(controller=ctrl, seconds=60.0))
    assert not lg.fell
    assert math.degrees(float(np.sqrt(np.mean(lg.theta[lg.t > 2] ** 2)))) < 0.5
    assert np.abs(lg.x).max() < 0.05


@BOTH
def test_takes_a_push(robot, ctrl):
    lg = simulate.run(robot, Scenario(controller=ctrl, push_ns=0.2, seconds=6.0))
    assert not lg.fell and not lg.lost_steps
    assert np.abs(lg.theta[lg.t > 5.0]).max() < 0.03


@BOTH
def test_largest_push(robot, ctrl):
    assert simulate.max_push(robot, ctrl) > 0.25


def test_a_push_that_is_too_large_is_reported_as_a_fall(robot):
    assert simulate.run(robot, Scenario(push_ns=2.0, noise=False)).fell


@BOTH
def test_survives_a_wrong_model(robot, ctrl):
    """Body 20 % heavier and its centre of mass 50 % higher than the gains were computed for."""
    lg = simulate.run(robot, Scenario(controller=ctrl, theta0=0.08, mass_scale=1.2, height_scale=1.5, seconds=6.0))
    assert not lg.fell
    assert np.abs(lg.theta[lg.t > 4.0]).max() < 0.03


@BOTH
def test_drives_and_stops(robot, ctrl):
    lg = simulate.run(robot, Scenario(controller=ctrl, v_ref=0.5, v_ref_from=1.0, v_ref_to=5.0, seconds=10.0))
    assert not lg.fell
    assert lg.v[(lg.t > 3.5) & (lg.t < 5.0)].mean() == pytest.approx(0.5, abs=0.12)
    assert abs(lg.v[-1]) < 0.05


def test_lqr_survives_three_periods_of_delay(robot):
    assert not simulate.run(robot, Scenario(theta0=0.08, delay_ticks=3, seconds=5.0)).fell


def test_no_scenario_asks_for_more_torque_than_the_budget_when_standing(robot):
    lg = simulate.run(robot, Scenario(seconds=10.0))
    assert lg.torque.max() < robot.torque_available
