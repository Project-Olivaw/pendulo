"""The CAD checks itself: interference between every pair of solids, bed size, mass properties."""
import math

import cadquery as cq

from dims import MOTOR, P, PRINT, R_WHEEL, Y_WHEEL, WHEEL, Z_BOARD_TOP

TOL_MM3 = 0.5
# Pairs that overlap on purpose, by name prefix, and why. Everything else must be clear.
ALLOWED = [
    (("scr", "m2_"), ("ins_",), "a screw in its insert"),
    (("scr8_motor",), ("ref_motor",), "a screw in the motor's thread"),
    (("m2_",), ("battery_tray", "pcb_imu"), "a self-tapping screw in its pilot hole"),
    (("ref_strap",), ("",), "the strap is cloth: it follows whatever it touches"),
]


def allowed(a, b):
    for pa, pb, _ in ALLOWED:
        for x, y in ((a, b), (b, a)):
            if x.startswith(pa) and y.startswith(pb):
                return True
    return False


def interference(solids):
    """solids: [(name, shape)]. Returns (pairs checked, [problem text])."""
    boxes = [s.BoundingBox() for _, s in solids]
    checked, problems = 0, []
    for i, (a, sa) in enumerate(solids):
        for j in range(i + 1, len(solids)):
            b, sb = solids[j]
            A, B = boxes[i], boxes[j]
            if (A.xmax < B.xmin or B.xmax < A.xmin or A.ymax < B.ymin or B.ymax < A.ymin
                    or A.zmax < B.zmin or B.zmax < A.zmin) or allowed(a, b):
                continue
            checked += 1
            common = sa.intersect(sb).Volume()
            if common > TOL_MM3:
                problems.append(f"{a} and {b} intersect: {common:.1f} mm3")
    return checked, problems


def bed(name, flat):
    bb = flat.BoundingBox()
    if max(bb.xlen, bb.ylen) > PRINT["bed_mm"]:
        return [f"{name} does not fit the bed: {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f}"]
    return []


def _inertia_y(shape, mass_g):
    """(mass kg, centre, inertia about the part's own centre around y, kg m2), uniform density."""
    vol = shape.Volume()
    iyy = cq.Shape.matrixOfInertia(shape)[1][1] / vol          # mm2 per unit mass
    return mass_g / 1000, shape.Center(), mass_g / 1000 * iyy * 1e-6


def mass_properties(items):
    """items: [(name, shape, mass g, group)]. The numbers the pendulum model needs.

    Body: everything that tilts. Wheels: everything that turns, plus the two rotors.
    l is the height of the body's centre of mass above the axle; J the body's inertia about the axle.
    """
    mb = sx = sz = j_axle = mw = iw = 0.0
    for _, shape, mass_g, group in items:
        m, c, i_own = _inertia_y(shape, mass_g)
        dx, dz = c.x / 1000, (c.z - R_WHEEL) / 1000
        if group == "wheel":
            mw += m
            iw += i_own + m * (dx * dx + dz * dz)
        else:
            mb += m
            sx += m * dx
            sz += m * dz
            j_axle += i_own + m * (dx * dx + dz * dz)
    wiring = P["electronics"]["wiring_mass_g"] / 1000         # loose wires: a point mass at board height
    dz = (Z_BOARD_TOP - R_WHEEL) / 1000
    mb, sz, j_axle = mb + wiring, sz + wiring * dz, j_axle + wiring * dz * dz
    iw += 2 * MOTOR["rotor_inertia_g_cm2"] * 1e-7
    l, x = sz / mb, sx / mb
    r = R_WHEEL / 1000
    return {
        "body_mass_kg": round(mb, 4),
        "com_height_m": round(l, 5),
        "com_forward_m": round(x, 5),
        "body_inertia_axle_kgm2": round(j_axle, 7),
        "body_inertia_com_kgm2": round(j_axle - mb * (l * l + x * x), 7),
        "wheels_mass_kg": round(mw, 4),
        "wheels_inertia_kgm2": round(iw, 7),
        "wheel_radius_m": r,
        "track_m": round(2 * (Y_WHEEL + WHEEL["width_mm"] / 2) / 1000, 4),
        "static_lean_rad": round(-math.atan2(x, l), 5),
    }


def torque_budget(mp):
    """Torque per motor to push the whole robot at the acceleration limit, against what a stepper
    is assumed to give at speed: holding torque x derating x (peak drive current / rated current).
    The TMC2209 current is RMS, a motor's rating is per phase, so peak = 1.41 x RMS.
    First-order: tau = r M a / 2."""
    r = mp["wheel_radius_m"]
    m_eq = mp["body_mass_kg"] + mp["wheels_mass_kg"] + mp["wheels_inertia_kgm2"] / (r * r)
    need = r * m_eq * P["control"]["max_accel_m_s2"] / 2
    have = MOTOR["holding_torque_nm"] * P["driver"]["pullout_derating"]
    have *= min(1.0, math.sqrt(2) * P["driver"]["run_current_ma"] / 1000 / MOTOR["rated_current_a"])
    return need, have


def rest_angle_deg():
    """Tilt at which the bumper touches the floor: where the robot ends up after a fall."""
    from dims import BUMPER, X_H, Z_TOP_TOP
    x, z = X_H + BUMPER["nose_x_mm"], Z_TOP_TOP + BUMPER["flange_z_mm"] - R_WHEEL
    return math.degrees(math.acos(-R_WHEEL / math.hypot(x, z)) - math.atan2(x, z))
