"""Wheel, tyre and the shaft-socket test piece. Built around +z with the inner face at z = 0,
the D-flat of the bore and the set screw on the +x side, then placed on the axle."""
import cadquery as cq

from dims import EPS, FAST, MOTOR, R_SEAT, R_WHEEL, WHEEL, V, cut, cyl, union

Z = (0, 0, 1)


def d_bore(length):
    """The motor shaft's shape plus the sliding clearance: a cylinder with one flat at +x."""
    c = WHEEL["bore_clearance_mm"]
    r = MOTOR["shaft_diameter_mm"] / 2 + c
    flat = MOTOR["shaft_flat_to_centre_mm"] + c
    rod = cyl((0, 0, -EPS), Z, 2 * r, length + 2 * EPS)
    keep = cq.Solid.makeBox(r + flat, 2 * r, length + 2 * EPS, V(-r, -r, -EPS))
    return rod.intersect(keep)


def grub_holes(z, r_hub):
    """Insert hole from the hub's outside and a clearance hole on to the bore, along -x."""
    d = FAST["m3_insert_depth_mm"]
    return [cyl((r_hub + EPS, 0, z), (-1, 0, 0), FAST["m3_insert_hole_mm"], d + EPS),
            cyl((r_hub - d + EPS, 0, z), (-1, 0, 0), FAST["m3_clear_mm"], r_hub - d)]


def wheel_local():
    w, r_hub = WHEEL["width_mm"], WHEEL["hub_diameter_mm"] / 2
    r_in = R_SEAT - WHEEL["rim_wall_mm"]
    edge = (w - WHEEL["tyre_width_mm"]) / 2
    rim = cut(cyl((0, 0, 0), Z, 2 * R_SEAT, w), cyl((0, 0, -EPS), Z, 2 * r_in, w + 2 * EPS))
    flange = cut(cyl((0, 0, 0), Z, 2 * (R_SEAT + WHEEL["inner_flange_height_mm"]), edge),
                 cyl((0, 0, -EPS), Z, 2 * r_in, edge + 2 * EPS))
    lip = cut(cyl((0, 0, w - edge), Z, 2 * (R_SEAT + WHEEL["outer_lip_height_mm"]), edge),
              cyl((0, 0, w - edge - EPS), Z, 2 * r_in, edge + 2 * EPS))
    web = cyl((0, 0, 0), Z, 2 * r_in + EPS, WHEEL["web_mm"])
    hub = cyl((0, 0, 0), Z, 2 * r_hub, WHEEL["hub_length_mm"])
    body = union(rim, flange, lip, web, hub)
    holes = [d_bore(WHEEL["hub_length_mm"])] + grub_holes(WHEEL["grub_from_inner_face_mm"], r_hub)
    n = WHEEL["web_hole_count"]
    for i in range(n):
        h = cyl((WHEEL["web_hole_radius_mm"], 0, -EPS), Z, WHEEL["web_hole_diameter_mm"], WHEEL["web_mm"] + 2 * EPS)
        holes.append(h.rotate(V(0, 0, 0), V(0, 0, 1), (i + 0.5) * 360 / n))
    return cut(body, *holes)


def tyre_local(printed=False):
    """On the wheel the bore equals the seat. As printed it is smaller, so it grips."""
    edge = (WHEEL["width_mm"] - WHEEL["tyre_width_mm"]) / 2
    shrink = WHEEL["tyre_stretch_mm"] / 2 if printed else 0.0
    outer = cyl((0, 0, edge), Z, 2 * (R_WHEEL - shrink), WHEEL["tyre_width_mm"])
    return cut(outer, cyl((0, 0, edge - EPS), Z, 2 * (R_SEAT - shrink), WHEEL["tyre_width_mm"] + 2 * EPS))


def fit_hub():
    """Test piece: the hub alone, cut short. Proves the D bore and the insert before a wheel is printed."""
    r_hub, length = WHEEL["hub_diameter_mm"] / 2, WHEEL["grub_from_inner_face_mm"]
    return cut(cyl((0, 0, 0), Z, 2 * r_hub, length), d_bore(length), *grub_holes(length / 2, r_hub))
