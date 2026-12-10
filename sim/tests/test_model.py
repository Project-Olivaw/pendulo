"""docs/derivations/01-model.md."""

import math

import numpy as np
import pytest

from pendulo_sim import model


def test_page_constants(example):
    assert example.M == pytest.approx(1.174074, abs=1e-6)
    assert example.D0 == pytest.approx(0.0070775, abs=1e-9)
    assert example.alpha == pytest.approx(41.58248, abs=1e-5)
    assert example.beta == pytest.approx(11.703756, abs=1e-6)
    assert example.pole == pytest.approx(6.448448, abs=1e-6)
    assert example.alpha / example.beta == pytest.approx(3.552918, abs=1e-6)
    assert 1 - example.r * example.beta == pytest.approx(0.473331, abs=1e-6)
    assert math.sqrt(example.alpha / (1 - example.r * example.beta)) == pytest.approx(9.372873, abs=1e-6)


def test_page_nonlinear_point(example):
    assert model.theta_ddot(example, 0.2, 0.5, 1.0) == pytest.approx(-3.374285, abs=1e-6)
    assert model.motor_torque(example, np.array([0.2, 0.5, 0.0, 0.0]), 1.0) == pytest.approx(0.040279, abs=1e-6)


def test_page_push(example):
    assert model.theta_ddot(example, 0.0, 0.0, 0.0, 10.0, 0.08) == pytest.approx(176.616, abs=1e-3)


def test_linearisation_matches_finite_differences(example):
    A, B = model.linearise(example)
    An, Bn = model.linearise_numeric(example)
    assert np.allclose(A, An, atol=1e-5)
    assert np.allclose(B, Bn, atol=1e-5)
    assert A[1, 0] == pytest.approx(example.alpha)
    assert B[1, 0] == pytest.approx(-example.beta)


def test_controllable(example):
    assert model.controllability_rank(*model.linearise(example)) == 4


def test_energy_is_conserved_with_the_wheels_locked(example):
    """u = 0 means the wheels are locked to the body: nothing does work, so energy must not change.
    This checks the equations of motion against a quantity they were not derived from."""
    s = np.array([0.3, 0.0, 0.0, 0.0])
    e0 = model.energy(example, s)
    for _ in range(2000):
        s = model.rk4(example, s, 0.0, 0.0005)
    assert abs(s[0]) > 1.0  # it really fell
    assert model.energy(example, s) == pytest.approx(e0, abs=1e-7)


def test_falls_at_the_rate_of_the_pole(example):
    """Small tilt, no input: theta(t) = theta0 cosh(p t)."""
    s, dt = np.array([1e-4, 0.0, 0.0, 0.0]), 0.0005
    for _ in range(600):
        s = model.rk4(example, s, 0.0, dt)
    assert s[0] == pytest.approx(1e-4 * math.cosh(example.pole * 0.3), rel=1e-3)


def test_a_lower_centre_of_mass_falls_more_slowly_here(example):
    """The counter-intuitive note of the model page, kept true by a test."""
    from dataclasses import replace

    assert replace(example, l=0.02).pole < example.pole
