"""Péndulo's CAD, in code. Reads ../params.toml and writes the assembly STEP, one STEP and one STL
per printed part, mass.toml and CAD_REPORT.md. Run ./cad.sh. It exits with an error if two parts
collide or a part does not fit the bed.

Every component has a name the manual can select: side_plate_L, wheel_R, scr8_motor_L_1 ...
"""
import sys

import cadquery as cq

import bought
import checks
import frame
import wheel
from dims import HERE, P, PRINT, R_WHEEL, V, Y_WHEEL, mirror_x, mirror_y

ORIGIN, X, Y = V(0, 0, 0), V(1, 0, 0), V(0, 1, 0)


def on_axle(local, side):
    """Wheel-frame solid (axis +z, inner face at z = 0) onto the left or right end of the axle."""
    left = local.rotate(ORIGIN, X, -90).translate(V(0, Y_WHEEL, R_WHEEL))
    return left if side == "L" else mirror_y(left)


def printed_parts():
    """name -> (solid in the robot frame, solid in print orientation, material, quantity, how it prints)."""
    plate, tray, deck, top = frame.side_plate(), frame.battery_tray(), frame.deck(), frame.top_plate()
    clamp, bump = frame.board_clamp(), frame.bumper()
    w, t, tp = wheel.wheel_local(), wheel.tyre_local(), wheel.tyre_local(printed=True)
    return {
        "side_plate": (plate, plate.rotate(ORIGIN, X, 90), "PETG", 2, "flat, outer face down"),
        "battery_tray": (tray, tray.rotate(ORIGIN, X, 180), "PETG", 1, "upside down, top face on the bed"),
        "deck": (deck, deck, "PETG", 1, "floor down"),
        "top_plate": (top, top.rotate(ORIGIN, X, 180), "PLA", 1, "upside down, top face on the bed"),
        "board_clamp": (clamp, clamp.rotate(ORIGIN, X, 180), "PLA", 2, "upside down, lip up"),
        "bumper": (bump, bump.rotate(ORIGIN, Y, 180), "TPU", 2, "upside down, nose up"),
        "wheel": (on_axle(w, "L"), w, "PETG", 2, "inner face down"),
        "tyre": (on_axle(t, "L"), tp, "TPU", 2, "on its side; printed 1 mm under size"),
        "fit_hub": (wheel.fit_hub(), wheel.fit_hub(), "PETG", 1, "test piece, print first"),
    }


def placed(parts):
    """(part, instance name, solid) for every printed copy in the robot."""
    s = {k: v[0] for k, v in parts.items()}
    return [
        ("side_plate", "side_plate_L", s["side_plate"]), ("side_plate", "side_plate_R", mirror_y(s["side_plate"])),
        ("battery_tray", "battery_tray_1", s["battery_tray"]), ("deck", "deck_1", s["deck"]),
        ("top_plate", "top_plate_1", s["top_plate"]),
        ("board_clamp", "board_clamp_1", s["board_clamp"]), ("board_clamp", "board_clamp_2", mirror_y(s["board_clamp"])),
        ("bumper", "bumper_1", s["bumper"]), ("bumper", "bumper_2", mirror_x(s["bumper"])),
        ("wheel", "wheel_L", s["wheel"]), ("wheel", "wheel_R", mirror_y(s["wheel"])),
        ("tyre", "tyre_L", s["tyre"]), ("tyre", "tyre_R", mirror_y(s["tyre"])),
    ]


def density(material):
    fill = PRINT["fill_factor_tpu"] if material == "TPU" else PRINT["fill_factor"]
    return PRINT[f"density_{material.lower()}_g_cm3"] * fill


def main():
    parts, problems = printed_parts(), []
    for d in ("step", "stl"):
        (HERE / d).mkdir(exist_ok=True)
    rows, printed_g = [], {"PETG": 0.0, "PLA": 0.0, "TPU": 0.0}
    for name, (solid, flat, material, qty, how) in parts.items():
        problems += checks.bed(name, flat)
        bb = flat.BoundingBox()
        flat = flat.translate(V(-bb.xmin - bb.xlen / 2, -bb.ymin - bb.ylen / 2, -bb.zmin))
        solid.exportStep(str(HERE / "step" / f"{name}.step"))
        flat.exportStl(str(HERE / "stl" / f"{name}.stl"), 0.02, 0.2)
        grams = flat.Volume() / 1000 * density(material)
        printed_g[material] += grams * qty
        rows.append(f"| {name} | {qty} | {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} | {flat.Volume() / 1000:.1f} | {grams:.0f} | {material} | {how} |")

    asm = cq.Assembly(name=P["robot"]["slug"])
    items, solids = [], []
    for part, inst, solid in placed(parts):
        asm.add(solid, name=inst)
        solids.append((inst, solid))
        grams = parts[part][1].Volume() / 1000 * density(parts[part][2])
        items.append((inst, solid, grams, "wheel" if part in ("wheel", "tyre") else "body"))
    hardware = bought.all_bought()
    for inst, solid, grams, group in hardware:
        asm.add(solid, name=inst)
        solids.append((inst, solid))
        items.append((inst, solid, grams, group))
    names = [n for n, _ in solids]
    if len(set(names)) != len(names):
        problems.append("two components share a name")
    asm.export(str(HERE / f"{P['robot']['slug']}-assembly.step"))

    n_pairs, hits = checks.interference(solids)
    problems += hits
    mp = checks.mass_properties(items)
    need, have = checks.torque_budget(mp)
    if need > have:
        problems.append(f"torque: {need:.3f} N m needed per motor at the acceleration limit, {have:.3f} assumed available")
    write_mass(mp)
    write_report(rows, printed_g, hardware, mp, n_pairs, len(solids), need, have, problems)
    print(f"{len(solids)} components, {n_pairs} close pairs checked, body {mp['body_mass_kg']:.3f} kg, "
          f"centre of mass {mp['com_height_m'] * 1000:.1f} mm above the axle")
    if problems:
        sys.exit("\n".join(["CAD PROBLEMS:"] + problems))


def write_mass(mp):
    lines = ["# Generated by hardware/cad/build.py from the CAD and the masses in params.toml. Do not edit.",
             "# An ESTIMATE: nothing was weighed. The simulator reads this file; after the build, measured",
             "# values go in params.toml under [identified] and take precedence (docs/06-tune.md).", "", "[mass]"]
    lines += [f"{k} = {v}" for k, v in mp.items()]
    (HERE / "mass.toml").write_text("\n".join(lines) + "\n")


def write_report(rows, printed_g, hardware, mp, n_pairs, n_solids, need, have, problems):
    bought_g = sum(g for _, _, g, _ in hardware) + P["electronics"]["wiring_mass_g"]
    r = ["# CAD report", "", "Generated by `build.py` from `../params.toml`. Do not edit.", "",
         "Nothing here was measured: the robot has not been printed or built. Masses are the solid volume",
         "times the filament density times a fill factor, plus the `[measure]` masses of the bought parts.", "",
         "## Printed parts", "",
         "| Part | Qty | Size as printed (mm) | Volume (cm3) | Mass each (g) | Material | Orientation |",
         "| --- | --- | --- | --- | --- | --- | --- |"] + rows
    r += ["", "Filament: " + ", ".join(f"{g:.0f} g {m}" for m, g in printed_g.items()) + ".", "",
          "## Mass and the pendulum model", "",
          "| Quantity | Value |", "| --- | --- |",
          f"| Printed parts | {sum(printed_g.values()):.0f} g |",
          f"| Bought parts and wiring | {bought_g:.0f} g |",
          f"| Body (everything that tilts) | {mp['body_mass_kg'] * 1000:.0f} g |",
          f"| Wheels with tyres and set screws | {mp['wheels_mass_kg'] * 1000:.0f} g |",
          f"| Centre of mass above the axle, l | {mp['com_height_m'] * 1000:.1f} mm |",
          f"| Centre of mass ahead of the axle | {mp['com_forward_m'] * 1000:.2f} mm (static lean {mp['static_lean_rad'] * 57.2958:.2f} degrees) |",
          f"| Body inertia about the axle, J | {mp['body_inertia_axle_kgm2']:.3e} kg m2 |",
          f"| Wheel and rotor inertia, both sides | {mp['wheels_inertia_kgm2']:.3e} kg m2 |",
          f"| Track, wheel centre to wheel centre | {mp['track_m'] * 1000:.0f} mm |",
          f"| Torque per motor at {P['control']['max_accel_m_s2']} m/s2 | {need:.3f} N m needed, {have:.3f} N m assumed available |",
          f"| Resting tilt after a fall (bumper on the floor) | {checks.rest_angle_deg():.0f} degrees |", "",
          "The same numbers are in `mass.toml`, which the simulator reads.", "", "## Checks", ""]
    if problems:
        r += [f"- PROBLEM: {p}" for p in problems]
    else:
        r += [f"- {n_solids} named components; {n_pairs} pairs with touching bounding boxes intersected: none overlaps by more than {checks.TOL_MM3} mm3.",
              f"- Every printed part fits a {PRINT['bed_mm']:.0f} x {PRINT['bed_mm']:.0f} mm bed in its print orientation.",
              "- The motors can give the torque the acceleration limit asks for, under the assumed derating."]
    r += ["", "Overlaps allowed on purpose:", ""] + [f"- {why}." for _, _, why in checks.ALLOWED]
    (HERE / "CAD_REPORT.md").write_text("\n".join(r) + "\n")


if __name__ == "__main__":
    main()
