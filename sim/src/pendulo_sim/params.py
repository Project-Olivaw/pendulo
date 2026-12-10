"""Loads hardware/params.toml and hardware/cad/mass.toml: the only place numbers come from.

mass.toml is the CAD's estimate. Once the robot exists, measured values go in params.toml under
[identified] with the same keys and take precedence here.
"""

from __future__ import annotations

import math
import tomllib
from dataclasses import dataclass
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[3]
PARAMS_PATH = ROOT / "hardware" / "params.toml"
MASS_PATH = ROOT / "hardware" / "cad" / "mass.toml"
G = 9.80665


@dataclass(frozen=True)
class Plant:
    """The numbers of the wheeled inverted pendulum (docs/derivations/01-model.md)."""

    m_b: float  # body mass, kg
    l: float  # body centre of mass above the axle, m
    J: float  # body inertia about the axle, kg m2 (= I_b + m_b l^2)
    m_w: float  # both wheels, kg
    I_w: float  # both wheels and rotors about the axle, kg m2
    r: float  # wheel radius, m
    track: float  # wheel centre to wheel centre, m
    g: float = G

    @property
    def M(self) -> float:
        """Everything that moves along x, as one mass: m_b + m_w + I_w / r^2."""
        return self.m_b + self.m_w + self.I_w / self.r**2

    @property
    def D0(self) -> float:
        return self.J + 2 * self.m_b * self.l * self.r + self.M * self.r**2

    @property
    def alpha(self) -> float:
        """theta'' = alpha theta - beta u, linearised. 1/s2."""
        return self.m_b * self.g * self.l / self.D0

    @property
    def beta(self) -> float:
        """rad/s2 of tilt per m/s2 of wheel acceleration. 1/m."""
        return (self.M * self.r + self.m_b * self.l) / self.D0

    @property
    def pole(self) -> float:
        """The unstable pole, rad/s: tilt grows as exp(pole t) with the wheels held."""
        return math.sqrt(self.alpha)


def load() -> dict[str, Any]:
    return tomllib.loads(PARAMS_PATH.read_text())


def mass() -> dict[str, float]:
    m = dict(tomllib.loads(MASS_PATH.read_text())["mass"])
    m.update(load().get("identified", {}))
    return m


def plant() -> Plant:
    m = mass()
    return Plant(
        m_b=m["body_mass_kg"],
        l=m["com_height_m"],
        J=m["body_inertia_axle_kgm2"],
        m_w=m["wheels_mass_kg"],
        I_w=m["wheels_inertia_kgm2"],
        r=m["wheel_radius_m"],
        track=m["track_m"],
    )


def control_dt() -> float:
    return 1.0 / load()["control"]["control_hz"]


def usteps_per_m(p: dict[str, Any] | None = None) -> float:
    """Microsteps per metre of wheel rim travel."""
    p = p or load()
    per_rev = p["motor"]["full_steps_per_rev"] * p["driver"]["microsteps"]
    return per_rev / (math.pi * p["wheel"]["diameter_mm"] / 1000)
