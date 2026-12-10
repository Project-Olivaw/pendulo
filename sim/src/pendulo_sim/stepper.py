"""Step timing in integers, exactly as the firmware does it (firmware/pendulo-stepper::planner).

A rate in millihertz (1/1000 microstep per second) times a time in nanoseconds gives phase in
units of 1e-12 microstep. A microstep happens each time the phase crosses a multiple of STEP.
The remainder is kept between control ticks, so no step is ever lost or invented by rounding.
"""

from __future__ import annotations

from dataclasses import dataclass

STEP = 10**12


@dataclass(frozen=True)
class Burst:
    forward: bool
    count: int
    first_ns: int  # from the start of the tick to the first pulse
    period_ns: int  # between pulses


@dataclass
class StepPlanner:
    max_rate_mhz: int
    phase: int = 0  # 0 <= phase < STEP
    position: int = 0  # microsteps since reset, signed

    def plan(self, rate_mhz: int, tick_ns: int) -> Burst:
        rate = max(-self.max_rate_mhz, min(self.max_rate_mhz, rate_mhz))
        if rate == 0:
            return Burst(True, 0, 0, 0)
        mag = abs(rate)
        period = STEP // mag
        if rate > 0:
            total = self.phase + mag * tick_ns
            count = total // STEP
            first = (STEP - self.phase) // mag
            self.phase = total - count * STEP
            self.position += count
        else:
            total = self.phase - mag * tick_ns
            q = total // STEP  # floor: zero or negative
            count = -q
            first = self.phase // mag
            self.phase = total - q * STEP
            self.position -= count
        return Burst(rate > 0, count, first if count else 0, period if count else 0)


def rate_mhz(speed_m_s: float, usteps_per_m: float) -> int:
    """Wheel rim speed to a step rate. Rounds half away from zero, like the firmware."""
    v = speed_m_s * usteps_per_m * 1000.0
    return int(v + 0.5) if v >= 0 else -int(-v + 0.5)
