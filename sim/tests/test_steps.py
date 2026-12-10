"""docs/derivations/05-steps.md: the step planner and the TMC2209 numbers."""

import random

import pytest

from pendulo_sim import stepper, tmc
from pendulo_sim.stepper import STEP, StepPlanner


def test_page_rate():
    k = 200 * 8 / (3.141592653589793 * 0.09)
    assert k == pytest.approx(5658.8424, abs=1e-4)
    assert stepper.rate_mhz(1.2, k) == 6_790_611


def test_page_bursts():
    sp, rows = StepPlanner(8_000_000), []
    for _ in range(5):
        b = sp.plan(2_600_000, 4_000_000)
        rows.append((b.count, b.first_ns, b.period_ns))
    assert [r[0] for r in rows] == [10, 10, 11, 10, 11]
    assert [r[1] for r in rows] == [384615, 230769, 76923, 307692, 153846]
    assert {r[2] for r in rows} == {384615}
    assert (sp.position, sp.phase) == (52, 0)


def test_pulses_fit_inside_the_period():
    rng, sp = random.Random(5), StepPlanner(8_000_000)
    for _ in range(5000):
        b = sp.plan(rng.randint(-8_000_000, 8_000_000), 4_000_000)
        if b.count:
            assert 0 < b.first_ns and b.first_ns + (b.count - 1) * b.period_ns <= 4_000_000


def test_no_step_is_lost_over_any_profile():
    rng, sp, total = random.Random(9), StepPlanner(8_000_000), 0
    for _ in range(20000):
        rate = rng.randint(-8_000_000, 8_000_000)
        sp.plan(rate, 4_000_000)
        total += rate * 4_000_000
        assert sp.position == total // STEP
        assert 0 <= sp.phase < STEP


def test_there_and_back_is_zero():
    sp = StepPlanner(8_000_000)
    for rate in [1_234_567] * 77 + [-1_234_567] * 77:
        sp.plan(rate, 4_000_000)
    assert (sp.position, sp.phase) == (0, 0)


def test_rate_is_clamped():
    sp = StepPlanner(1_000_000)
    assert sp.plan(9_000_000, 4_000_000).count == 4


def test_page_crc_and_datagram():
    assert tmc.crc8(bytes([0x05])) == 0x69
    assert tmc.crc8(bytes([0x05, 0x00])) == 0x18
    assert tmc.crc8(bytes([0x05, 0x00, 0x80])) == 0x4F
    assert tmc.gconf(True) == 0x1C4
    assert tmc.write_datagram(0, tmc.GCONF, 0x1C4).hex() == "050080000001c416"
    assert tmc.read_request(1, tmc.IFCNT).hex() == "05010239"


def test_page_current():
    assert tmc.current_setting(1000, 110) == (17, False)
    assert tmc.rms_ma(17, 110, False) == pytest.approx(994.4, abs=0.1)
    assert tmc.current_scale(600, 110, False) == 10
    assert tmc.rms_ma(10, 110, False) == pytest.approx(607.7, abs=0.1)
    assert tmc.current_setting(300, 110)[1] is True
    assert tmc.chopconf(8, False) == 0x15000053
    assert tmc.ihold_irun(10, 17) == 0x4110A
