"""Writes firmware/pendulo-params/src/generated.rs: every constant the firmware shares with the
model. The firmware never types one of these numbers; scripts/verify.sh fails if the file is stale.
"""

from __future__ import annotations

import math

from . import stepper, tmc
from .design import Design
from .params import ROOT, usteps_per_m

OUT = ROOT / "firmware" / "pendulo-params" / "src" / "generated.rs"
AXES = {"+x": (0, 1), "-x": (0, -1), "+y": (1, 1), "-y": (1, -1), "+z": (2, 1), "-z": (2, -1)}


def f32(v: float) -> str:
    s = f"{v:.9g}"
    return s if any(c in s for c in ".en") else s + ".0"


def pitch_axis(forward: str, up: str) -> tuple[int, int]:
    """The chip axis that measures pitch rate: y = z cross x, with the mounting signs."""
    (fi, fs), (ui, us) = AXES[forward], AXES[up]
    idx = 3 - fi - ui
    cyclic = (ui + 1) % 3 == fi  # (up, forward, pitch) in the order z, x, y
    return idx, us * fs * (1 if cyclic else -1)


def render(d: Design) -> str:
    p, pl, g, nz = d.p, d.plant, d.pid, d.noise
    c, s, e, dr, pins, imu = p["control"], p["safety"], p["estimator"], p["driver"], p["pins"], p["imu"]
    k = usteps_per_m(p)
    cs_run, vsense = tmc.current_setting(dr["run_current_ma"], dr["sense_resistor_mohm"])
    cs_hold = tmc.current_scale(dr["hold_current_ma"], dr["sense_resistor_mohm"], vsense)
    (fi, fs), (ui, us) = AXES[imu["forward_axis"]], AXES[imu["up_axis"]]
    pi_, ps = pitch_axis(imu["forward_axis"], imu["up_axis"])
    rows: list[tuple[str, str, str, str]] = [
        ("CONTROL_HZ", "u32", str(c["control_hz"]), "Control loop rate."),
        ("CONTROL_DT_S", "f32", f32(d.dt), "Control period, seconds."),
        ("TICK_NS", "u32", str(round(d.dt * 1e9)), "Control period, nanoseconds."),
        ("WHEEL_RADIUS_M", "f32", f32(pl.r), "Wheel radius."),
        ("TRACK_M", "f32", f32(pl.track), "Wheel centre to wheel centre."),
        ("ALPHA", "f32", f32(pl.alpha), "theta'' = ALPHA theta - BETA u (docs/derivations/01-model.md, eq. 9)."),
        ("BETA", "f32", f32(pl.beta), "See ALPHA."),
        (
            "LQR_K",
            "[f32; 4]",
            "[" + ", ".join(f32(float(v)) for v in d.K[0]) + "]",
            "u = -K [theta, theta_dot, x - x_ref, v - v_ref] (docs/derivations/03-lqr.md, eq. 10).",
        ),
        ("PID_KP", "f32", f32(g.kp), "Tilt loop, m/s2 per rad (docs/derivations/02-pid.md, eq. 4)."),
        ("PID_KD", "f32", f32(g.kd), "Tilt loop, m/s2 per rad/s (eq. 5)."),
        ("PID_KP_V", "f32", f32(g.kp_v), "Speed loop, rad per m/s (eq. 9)."),
        ("PID_KI_V", "f32", f32(g.ki_v), "Speed loop, rad per m (eq. 10)."),
        ("PID_THETA_REF_MAX_RAD", "f32", f32(g.theta_ref_max), "Largest lean the speed loop may ask for."),
        ("MAX_SPEED_M_S", "f32", f32(c["max_speed_m_s"]), "Wheel rim speed limit."),
        ("MAX_ACCEL_M_S2", "f32", f32(c["max_accel_m_s2"]), "Wheel rim acceleration limit."),
        ("DRIVE_SPEED_M_S", "f32", f32(c["drive_speed_m_s"]), "Speed at full stick."),
        ("DRIVE_YAW_RAD_S", "f32", f32(c["drive_yaw_rad_s"]), "Yaw rate at full stick."),
        ("DRIVE_ACCEL_M_S2", "f32", f32(c["drive_accel_m_s2"]), "Slew limit of the speed reference."),
        ("USTEPS_PER_M", "f32", f32(k), "Microsteps per metre of rim travel (docs/derivations/05-steps.md, eq. 2)."),
        (
            "MAX_RATE_MHZ",
            "i32",
            str(stepper.rate_mhz(c["max_speed_m_s"], k)),
            "Step rate at the speed limit, millihertz.",
        ),
        ("LEFT_DIRECTION", "i32", str(c["left_direction"]), "+1 or -1: which DIR level is forward."),
        ("RIGHT_DIRECTION", "i32", str(c["right_direction"]), "See LEFT_DIRECTION."),
        ("STEP_PULSE_US", "u16", str(c["step_pulse_us"]), "Width of a STEP pulse."),
        ("TILT_CUTOFF_RAD", "f32", f32(s["tilt_cutoff_rad"]), "Beyond this tilt the motors are switched off."),
        ("ENGAGE_TILT_RAD", "f32", f32(s["engage_tilt_rad"]), "Balancing starts only inside this tilt ..."),
        ("ENGAGE_RATE_RAD_S", "f32", f32(s["engage_rate_rad_s"]), "... this still ..."),
        ("ENGAGE_HOLD_MS", "u32", str(s["engage_hold_ms"]), "... for this long."),
        ("COMMAND_TIMEOUT_MS", "u32", str(s["command_timeout_ms"]), "Drive frames older than this are dropped."),
        ("IMU_TIMEOUT_MS", "u32", str(s["imu_timeout_ms"]), "No good IMU sample for this long is a fault."),
        (
            "SATURATION_TIMEOUT_MS",
            "u32",
            str(s["saturation_timeout_ms"]),
            "Speed pinned at the limit for this long is a fault.",
        ),
        ("COMPLEMENTARY_TAU_S", "f32", f32(e["complementary_tau_s"]), "docs/derivations/04-tilt-filters.md, eq. 4."),
        ("FILTER_Q_THETA", "f32", f32(nz.q_theta), "eq. 16."),
        ("FILTER_Q_BIAS", "f32", f32(nz.q_bias), "eq. 17."),
        ("FILTER_R_ANGLE", "f32", f32(nz.r_angle), "eq. 18."),
        ("FILTER_R_ACCEL", "f32", f32(nz.r_accel), "eq. 18."),
        ("FILTER_P0_THETA", "f32", f32(nz.p0_theta), "Initial variance of the tilt estimate."),
        ("FILTER_P0_BIAS", "f32", f32(nz.p0_bias), "Initial variance of the bias estimate."),
        ("GYRO_CALIBRATION_MS", "u32", str(e["gyro_calibration_ms"]), "Still time averaged for the gyro offset."),
        ("IMU_I2C_ADDR", "u8", f"0x{imu['i2c_addr']:02X}", "MPU-6500 address (AD0 low)."),
        (
            "IMU_WHO_AM_I",
            "[u8; 4]",
            "[" + ", ".join(f"0x{v:02X}" for v in imu["who_am_i_accepted"]) + "]",
            "Accepted chip ids.",
        ),
        ("IMU_ACCEL_RANGE_G", "u8", str(imu["accel_range_g"]), "Accelerometer full scale."),
        ("IMU_GYRO_RANGE_DPS", "u16", str(imu["gyro_range_dps"]), "Gyro full scale."),
        ("IMU_DLPF_HZ", "u8", str(imu["dlpf_hz"]), "Chip low-pass."),
        ("IMU_FORWARD", "(usize, f32)", f"({fi}, {f32(fs)})", "Chip axis (0 = x) and sign that point forward."),
        ("IMU_UP", "(usize, f32)", f"({ui}, {f32(us)})", "Chip axis and sign that point up."),
        (
            "IMU_PITCH",
            "(usize, f32)",
            f"({pi_}, {f32(ps)})",
            "Gyro axis and sign for pitch rate, positive leaning forward.",
        ),
        ("TMC_ADDR_LEFT", "u8", str(dr["address_left"]), "UART address of the left driver."),
        ("TMC_ADDR_RIGHT", "u8", str(dr["address_right"]), "UART address of the right driver."),
        ("TMC_BAUD", "u32", str(dr["uart_baud"]), "UART speed."),
        ("TMC_MICROSTEPS", "u16", str(dr["microsteps"]), "Microsteps per full step."),
        ("TMC_RUN_MA", "u16", str(dr["run_current_ma"]), "RMS run current."),
        ("TMC_HOLD_MA", "u16", str(dr["hold_current_ma"]), "RMS hold current."),
        ("TMC_SENSE_MOHM", "u16", str(dr["sense_resistor_mohm"]), "Sense resistor."),
        ("TMC_SPREADCYCLE", "bool", str(dr["spreadcycle"]).lower(), "SpreadCycle chopper."),
        ("TMC_EXPECT_IRUN", "u8", str(cs_run), "CS the sim computed for the run current: the firmware must agree."),
        ("TMC_EXPECT_IHOLD", "u8", str(cs_hold), "CS for the hold current."),
        ("BATTERY_CELLS", "u8", str(p["battery"]["cells"]), "Cells in series."),
        ("BATTERY_FULL_MV", "u16", str(p["battery"]["full_mv"]), "Full pack (LiHV)."),
        ("BATTERY_LOW_MV", "u16", str(p["battery"]["low_mv"]), "Warn below this."),
        ("BATTERY_EMPTY_MV", "u16", str(p["battery"]["empty_mv"]), "Refuse to balance below this."),
        ("BATTERY_DIVIDER_TOP_OHM", "u32", str(p["battery"]["divider_top_ohm"]), "Pack + to the ADC pin."),
        ("BATTERY_DIVIDER_BOTTOM_OHM", "u32", str(p["battery"]["divider_bottom_ohm"]), "ADC pin to ground."),
        ("BLE_NAME", "&str", f'"{p["ble"]["name"]}"', "Advertised name; olivaw-pilot filters on it."),
    ]
    rows += [(f"PIN_{key[:-5].upper()}", "u8", str(v), f"GPIO, {key}.") for key, v in pins.items()]
    out = [
        "// Generated by `cd sim && uv run pendulo codegen` from hardware/params.toml and hardware/cad/mass.toml.",
        "// Do not edit: change the source and regenerate.",
        "",
    ]
    for name, ty, val, doc in rows:
        out += [f"/// {doc}", f"pub const {name}: {ty} = {val};"]
    assert math.isfinite(pl.alpha)
    return "\n".join(out) + "\n"


def write(d: Design) -> bool:
    """Returns True if the file changed."""
    text = render(d)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    if OUT.exists() and OUT.read_text() == text:
        return False
    OUT.write_text(text)
    return True
