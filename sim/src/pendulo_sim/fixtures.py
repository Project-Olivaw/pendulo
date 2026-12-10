"""Writes fixtures/*.json: inputs and the outputs this reference code gives for them. The firmware's
tests replay the inputs through the Rust code and must get the same outputs. That is how two
implementations of one equation are kept equal without sharing a line of code.
"""

from __future__ import annotations

import json
from typing import Any

import numpy as np

from . import controllers, estimators, model, simulate, stepper, tmc
from .design import Design
from .params import ROOT, Plant

DIR = ROOT / "fixtures"
EXAMPLE = Plant(m_b=1.0, l=0.03, J=2.0e-3, m_w=0.1, I_w=1.5e-4, r=0.045, track=0.15, g=9.81)


def _r(v: Any, n: int = 9) -> Any:
    if isinstance(v, float | np.floating):
        return float(f"{float(v):.{n}g}")
    if isinstance(v, list | tuple | np.ndarray):
        return [_r(x, n) for x in v]
    return v


def model_fixture(d: Design) -> dict[str, Any]:
    pl = d.plant
    return {
        "note": "The robot's model and gains, as the sim computed them from params.toml and mass.toml.",
        "plant": {"m_b": pl.m_b, "l": pl.l, "J": pl.J, "m_w": pl.m_w, "I_w": pl.I_w, "r": pl.r, "g": pl.g},
        "alpha": _r(pl.alpha),
        "beta": _r(pl.beta),
        "pole": _r(pl.pole),
        "dt": d.dt,
        "lqr_k": _r(d.K[0]),
        "lqr_k_continuous": _r(d.K_continuous[0]),
        "pid": {"kp": _r(d.pid.kp), "kd": _r(d.pid.kd), "kp_v": _r(d.pid.kp_v), "ki_v": _r(d.pid.ki_v)},
    }


def plant_fixture() -> dict[str, Any]:
    """The example robot of docs/derivations, stepped with RK4: checks the Rust test plant."""
    s, dt, rows = np.array([0.05, 0.0, 0.0, 0.0]), 0.001, []
    for i in range(400):
        u = 1.5 if 100 <= i < 200 else (-1.0 if i >= 300 else 0.0)
        push = 4.0 if 220 <= i < 240 else 0.0
        s = model.rk4(EXAMPLE, s, u, dt, push, 0.08)
        if (i + 1) % 50 == 0:
            rows.append({"step": i + 1, "u": u, "state": _r(s, 12)})
    return {
        "note": "Example robot, s0 = [0.05, 0, 0, 0], dt = 1 ms, u = 1.5 for steps 100..199 and -1.0 from 300, "
        "push of 4 N at 0.08 m for steps 220..239.",
        "plant": {"m_b": 1.0, "l": 0.03, "J": 2.0e-3, "m_w": 0.1, "I_w": 1.5e-4, "r": 0.045, "g": 9.81},
        "rows": rows,
    }


def filters_fixture(d: Design) -> dict[str, Any]:
    """IMU samples from a simulated drive with a push, and each filter's answer to them."""
    sc = simulate.Scenario(seconds=3.0, theta0=0.06, push_ns=0.15, push_at=0.8, v_ref=0.4, v_ref_from=1.4, seed=7)
    log = simulate.run(d, sc)
    nz, dt = d.noise, d.dt
    comp = estimators.Complementary(d.p["estimator"]["complementary_tau_s"])
    kal = estimators.Kalman(nz.q_theta, nz.q_bias, nz.r_angle, p=[nz.p0_theta, 0, 0, nz.p0_bias])
    ekf = estimators.Ekf(nz.q_theta, nz.q_bias, nz.r_accel, p=[nz.p0_theta, 0, 0, nz.p0_bias])
    rows = []
    for gyro, ax, az, a_fwd in log.imu:
        c = comp.update(gyro, ax, az, dt)
        k = kal.update(gyro, ax, az, dt)
        e = ekf.update(gyro, ax, az, a_fwd, dt)
        rows.append(_r([gyro, ax, az, a_fwd, c, k, kal.bias, e, ekf.bias]))
    return {
        "note": "Columns: gyro, ax, az, a_fwd, complementary, kalman theta, kalman bias, ekf theta, ekf bias. "
        "All filters start at theta = 0, bias = 0.",
        "dt": dt,
        "tau": d.p["estimator"]["complementary_tau_s"],
        "q_theta": nz.q_theta,
        "q_bias": nz.q_bias,
        "r_angle": _r(nz.r_angle),
        "r_accel": _r(nz.r_accel),
        "p0_theta": nz.p0_theta,
        "p0_bias": nz.p0_bias,
        "rows": rows,
    }


def controllers_fixture(d: Design) -> dict[str, Any]:
    rng = np.random.default_rng(3)
    c, dt = d.p["control"], d.dt
    k = tuple(float(v) for v in d.K[0])
    fb = controllers.StateFeedback(k, c["max_accel_m_s2"])  # type: ignore[arg-type]
    lqr_rows = []
    for _ in range(40):
        s = [float(v) for v in rng.uniform(-1, 1, 6) * np.array([0.15, 1.5, 0.2, 0.6, 0.2, 0.6])]
        lqr_rows.append(_r([*s, fb.update(*s)]))
    cas = controllers.Cascade(d.pid, c["max_accel_m_s2"])
    pid_rows = []
    for i in range(120):
        th, rate = 0.12 * np.sin(i * 0.11), 0.9 * np.cos(i * 0.07)
        v, v_ref = 0.5 * np.sin(i * 0.05) + 0.3, (0.4 if i > 40 else 0.0)
        pid_rows.append(_r([th, rate, v, v_ref, cas.update(float(th), float(rate), float(v), v_ref, dt)]))
    ref, ramp, ref_rows, ramp_rows = (
        controllers.Reference(c["drive_accel_m_s2"]),
        controllers.SpeedRamp(c["max_accel_m_s2"], c["max_speed_m_s"]),
        [],
        [],
    )
    for i in range(200):
        wanted = 0.5 if i < 120 else -0.2
        ref.update(wanted, dt)
        ref_rows.append(_r([wanted, ref.v, ref.x]))
        u = 9.0 * float(np.sin(i * 0.045)) + 4.0
        applied = ramp.update(u, dt)
        ramp_rows.append(_r([u, applied, ramp.v, ramp.x, int(ramp.saturated)]))
    return {
        "note": "lqr: theta, rate, x, v, x_ref, v_ref, u. cascade: theta, rate, v, v_ref, u (state carried row to "
        "row). reference: wanted, v, x. ramp: u, applied, v, x, saturated.",
        "dt": dt,
        "k": _r(list(k)),
        "accel_max": c["max_accel_m_s2"],
        "speed_max": c["max_speed_m_s"],
        "drive_accel": c["drive_accel_m_s2"],
        "pid": {
            "kp": _r(d.pid.kp),
            "kd": _r(d.pid.kd),
            "kp_v": _r(d.pid.kp_v),
            "ki_v": _r(d.pid.ki_v),
            "theta_ref_max": d.pid.theta_ref_max,
        },
        "lqr": lqr_rows,
        "cascade": pid_rows,
        "reference": ref_rows,
        "ramp": ramp_rows,
    }


def stepper_fixture(d: Design) -> dict[str, Any]:
    from .params import usteps_per_m

    k = usteps_per_m(d.p)
    max_rate = stepper.rate_mhz(d.p["control"]["max_speed_m_s"], k)
    tick = round(d.dt * 1e9)
    rng = np.random.default_rng(11)
    sp, rows = stepper.StepPlanner(max_rate), []
    rates = [2_600_000] * 5 + [0, 0, -2_600_000, -2_600_000, 1, -1, 999, max_rate + 5_000_000]
    rates += [int(v) for v in rng.integers(-max_rate, max_rate, 60)]
    for rate in rates:
        b = sp.plan(rate, tick)
        rows.append([rate, int(b.forward), b.count, b.first_ns, b.period_ns, sp.position, sp.phase])
    speeds = [0.0, 0.1, -0.1, 1.2, 0.33333, -0.77777, 1e-4, -1e-4]
    return {
        "note": "rows: rate_mhz, forward, count, first_ns, period_ns, position, phase. One planner, in order.",
        "tick_ns": tick,
        "max_rate_mhz": max_rate,
        "usteps_per_m": _r(k),
        "rows": rows,
        "rates": [[v, stepper.rate_mhz(v, k)] for v in speeds],
    }


def tmc_fixture(d: Design) -> dict[str, Any]:
    dr = d.p["driver"]
    cs_run, vsense = tmc.current_setting(dr["run_current_ma"], dr["sense_resistor_mohm"])
    cs_hold = tmc.current_scale(dr["hold_current_ma"], dr["sense_resistor_mohm"], vsense)
    gconf, chop, ihr = (
        tmc.gconf(dr["spreadcycle"]),
        tmc.chopconf(dr["microsteps"], vsense),
        tmc.ihold_irun(cs_hold, cs_run),
    )
    writes = [
        [a, reg, val, tmc.write_datagram(a, reg, val).hex()]
        for a in (dr["address_left"], dr["address_right"])
        for reg, val in ((tmc.GCONF, gconf), (tmc.CHOPCONF, chop), (tmc.IHOLD_IRUN, ihr), (tmc.TPOWERDOWN, 20))
    ]
    currents = [[ma, rs, *tmc.current_setting(ma, rs)] for ma in (300, 600, 1000, 1400, 2000) for rs in (110, 150)]
    return {
        "note": "writes: address, register, value, datagram hex. reads: address, register, request, value, reply. "
        "currents: rms mA, sense mOhm, CS, vsense.",
        "gconf": gconf,
        "chopconf": chop,
        "ihold_irun": ihr,
        "irun": cs_run,
        "ihold": cs_hold,
        "vsense": vsense,
        "writes": writes,
        "reads": [
            [a, reg, tmc.read_request(a, reg).hex(), val, tmc.read_reply(reg, val).hex()]
            for a, reg, val in ((0, tmc.IFCNT, 7), (1, tmc.IOIN, 0x21000040), (0, tmc.DRV_STATUS, 0x80110003))
        ],
        "currents": [[a, b, c, bool(v)] for a, b, c, v in currents],
    }


def write_all(d: Design) -> list[str]:
    """Writes every fixture; returns the names of those that changed."""
    DIR.mkdir(exist_ok=True)
    made = {
        "model": model_fixture(d),
        "plant": plant_fixture(),
        "filters": filters_fixture(d),
        "controllers": controllers_fixture(d),
        "stepper": stepper_fixture(d),
        "tmc2209": tmc_fixture(d),
    }
    changed = []
    for name, data in made.items():
        path, text = DIR / f"{name}.json", json.dumps(data, indent=1) + "\n"
        if not path.exists() or path.read_text() != text:
            path.write_text(text)
            changed.append(name)
    return changed
