"""Figures for the docs, written to docs/images/. Every figure says "simulated" on itself: none of
this was measured on a robot."""

from __future__ import annotations

import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from . import simulate
from .design import Design
from .params import ROOT
from .simulate import Scenario

OUT = ROOT / "docs" / "images"
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
INK, MUTED, GRID = "#1f1f1f", "#6b6b6b", "#e6e6e6"
STAMP = "Simulated, not measured: no robot has been built"


def _axes(ax: plt.Axes, ylabel: str) -> None:
    ax.set_ylabel(ylabel, color=MUTED, fontsize=9)
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.tick_params(colors=MUTED, labelsize=8, length=0)
    for side in ("top", "right", "left", "bottom"):
        ax.spines[side].set_visible(False)
    ax.axhline(0, color="#bdbdbd", linewidth=0.8)


def _finish(fig: plt.Figure, title: str, path: Path) -> Path:
    fig.suptitle(title, x=0.01, ha="left", fontsize=12, color=INK, fontweight="bold")
    fig.text(0.99, 0.005, STAMP, ha="right", va="bottom", fontsize=7.5, color=MUTED)
    fig.tight_layout(rect=(0, 0.02, 1, 0.96))
    OUT.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150, facecolor="white")
    plt.close(fig)
    return path


def push(d: Design) -> Path:
    """Tilt and position after the same push, PID against LQR."""
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
    for ctrl, colour in (("pid", BLUE), ("lqr", ORANGE)):
        lg = simulate.run(d, Scenario(controller=ctrl, push_ns=0.25, push_at=0.5, seconds=5.0, noise=False))
        a1.plot(lg.t, np.degrees(lg.theta), color=colour, linewidth=2, label=ctrl.upper())
        a2.plot(lg.t, lg.x * 1000, color=colour, linewidth=2, label=ctrl.upper())
    _axes(a1, "Tilt (deg)")
    _axes(a2, "Position (mm)")
    a2.set_xlabel("Time (s)", color=MUTED, fontsize=9)
    a1.legend(frameon=False, fontsize=9, labelcolor=INK, loc="upper right")
    return _finish(fig, "A push of 0.25 N s at 0.5 s, 80 mm above the axle", OUT / "sim-push.png")


def filters(d: Design) -> Path:
    """Error of each tilt filter while the robot drives off and brakes."""
    bias = d.p["imu"]["gyro_bias_rad_s"]
    lg = simulate.run(d, Scenario(seconds=8.0, seed=1, gyro_bias=bias, v_ref=0.5, v_ref_from=2.0, v_ref_to=5.0))
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 5.4), sharex=True, height_ratios=(1, 2))
    a1.plot(lg.t, lg.v, color=INK, linewidth=1.5)
    _axes(a1, "Speed (m/s)")
    for name, colour in (("complementary", BLUE), ("kalman", ORANGE), ("ekf", AQUA)):
        a2.plot(
            lg.t,
            np.degrees(lg.est[name] - lg.theta),
            color=colour,
            linewidth=1.5,
            label=f"{name}: RMS {math.degrees(lg.rmse(name)):.2f} deg",
        )
    _axes(a2, "Estimate minus true tilt (deg)")
    a2.set_xlabel("Time (s)", color=MUTED, fontsize=9)
    a2.legend(frameon=False, fontsize=9, labelcolor=INK, loc="upper right")
    return _finish(fig, "Tilt filter error: drive at 0.5 m/s from 2 s, stop at 5 s", OUT / "sim-filters.png")


def recover(d: Design) -> Path:
    """Released at 0.1 rad: tilt and the acceleration asked of the wheels."""
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
    for ctrl, colour in (("pid", BLUE), ("lqr", ORANGE)):
        lg = simulate.run(d, Scenario(controller=ctrl, theta0=0.10, seconds=3.0, noise=False))
        a1.plot(lg.t, np.degrees(lg.theta), color=colour, linewidth=2, label=ctrl.upper())
        a2.plot(lg.t, lg.u, color=colour, linewidth=2, label=ctrl.upper())
    _axes(a1, "Tilt (deg)")
    _axes(a2, "Wheel acceleration (m/s²)")
    a2.set_xlabel("Time (s)", color=MUTED, fontsize=9)
    a1.legend(frameon=False, fontsize=9, labelcolor=INK, loc="upper right")
    return _finish(fig, "Released leaning 0.1 rad (5.7 deg)", OUT / "sim-recover.png")


def write_all(d: Design) -> list[Path]:
    return [recover(d), push(d), filters(d)]
