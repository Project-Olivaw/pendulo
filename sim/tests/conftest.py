"""The example robot of docs/derivations/README.md. Every test named "page" checks a number that is
printed on one of those pages."""

import pytest

from pendulo_sim import design
from pendulo_sim.params import Plant

EXAMPLE = Plant(m_b=1.0, l=0.03, J=2.0e-3, m_w=0.1, I_w=1.5e-4, r=0.045, track=0.15, g=9.81)
DT = 0.004


@pytest.fixture(scope="session")
def example() -> Plant:
    return EXAMPLE


@pytest.fixture(scope="session")
def robot() -> design.Design:
    return design.current()
