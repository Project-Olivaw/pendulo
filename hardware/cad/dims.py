"""Every number the CAD uses: hardware/params.toml plus the dimensions derived from it.

Robot frame: x forward, y left, z up, origin on the floor under the middle of the wheel axle.
Nothing in this folder types a dimension: a number is either in params.toml or computed here.
"""
import pathlib
import tomllib

import cadquery as cq

HERE = pathlib.Path(__file__).parent
P = tomllib.loads((HERE.parent / "params.toml").read_text())
MOTOR, WHEEL, FRAME, BUMPER = P["motor"], P["wheel"], P["frame"], P["bumper"]
BAT, ELEC, IMU, FAST, PRINT = P["battery"], P["electronics"], P["imu"], P["fasteners"], P["print"]

# Tolerances shared by all parts (the only numbers typed in the CAD).
EPS = 0.01            # overlap used to make unions watertight
SKIN = 0.6            # material left under a blind hole
PILOT_CLEAR = 0.6     # on the diameter of the hole around the motor pilot
SHAFT_CLEAR = 1.5     # on the diameter of the hole around a rotating part

R_WHEEL = WHEEL["diameter_mm"] / 2          # the axle is this high
Y_IN = FRAME["inner_width_mm"] / 2          # inner face of a side plate
Y_OUT = Y_IN + FRAME["plate_mm"]            # outer face of a side plate
Y_END = Y_IN - FAST["slide_fit_mm"]         # end face of a cross member
X_H = FRAME["depth_mm"] / 2
X_BLOCK = X_H - FRAME["block_x_mm"] / 2     # x of every cross-member screw
Z_TRAY = FRAME["tray_bottom_z_mm"]
Z_TRAY_TOP = Z_TRAY + FRAME["floor_mm"]
Z_DECK = FRAME["deck_bottom_z_mm"]
Z_DECK_TOP = Z_DECK + FRAME["floor_mm"]
Z_BOARD = Z_DECK_TOP + FRAME["board_rib_height_mm"]      # underside of the prototype board
Z_BOARD_TOP = Z_BOARD + ELEC["proto_thickness_mm"]
Z_TOP = FRAME["top_bottom_z_mm"]
Z_TOP_TOP = Z_TOP + FRAME["top_mm"]
Z_TRAY_SCREW = Z_TRAY_TOP - FRAME["block_z_mm"] / 2    # the tray's blocks hang down, beside the motors
Z_DECK_SCREW = Z_DECK + FRAME["block_z_mm"] / 2
Z_TOP_SCREW = Z_TOP_TOP - FRAME["block_z_mm"] / 2
CROSS_SCREWS = {"tray": Z_TRAY_SCREW, "deck": Z_DECK_SCREW, "top": Z_TOP_SCREW}
Y_WHEEL = Y_OUT + WHEEL["plate_gap_mm"]     # inner face of a wheel
Y_SHAFT_TIP = Y_IN + MOTOR["shaft_length_mm"]
R_SEAT = R_WHEEL - WHEEL["tyre_thickness_mm"]            # tyre seat on the rim
PROTO_X, PROTO_Y = ELEC["proto_x_mm"] / 2, ELEC["proto_y_mm"] / 2
CLAMP_Y0 = PROTO_Y + SHAFT_CLEAR                         # clamp body starts here
CLAMP_SCREW_Y = (CLAMP_Y0 + Y_END) / 2
BUMPER_SCREW_X = X_H - BUMPER["screw_inset_x_mm"]
SWITCH_X = FRAME["switch_x_mm"]


def V(*a):
    return cq.Vector(*a)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl(p, axis, dia, length):
    """Cylinder from point p along the unit vector `axis`."""
    return cq.Solid.makeCylinder(dia / 2, length, V(*p), V(*axis))


def union(first, *rest):
    out = first
    for s in rest:
        out = out.fuse(s)
    return out.clean()


def cut(first, *rest):
    out = first
    for s in rest:
        out = out.cut(s)
    return out.clean()


def mirror_x(s):
    return s.mirror("YZ")


def mirror_y(s):
    return s.mirror("XZ")


def four(s):
    """A feature and its three mirror images about the x = 0 and y = 0 planes."""
    return [s, mirror_x(s), mirror_y(s), mirror_y(mirror_x(s))]


def insert_hole_y(x, z, side=1):
    """Hole for a heat-set insert in the end face of a cross member, axis along y."""
    d = FAST["m3_insert_depth_mm"]
    return cyl((x, side * (Y_END + EPS), z), (0, -side, 0), FAST["m3_insert_hole_mm"], d + EPS)


def insert_hole_z(x, y, z_top):
    """Hole for a heat-set insert pressed in from above."""
    d = FAST["m3_insert_depth_mm"]
    return cyl((x, y, z_top + EPS), (0, 0, -1), FAST["m3_insert_hole_mm"], d + EPS)


def fillet(solid, radius, *selectors):
    """Round the edges picked by a chain of CadQuery selectors, e.g. "|Y" then ">X"."""
    wp = cq.Workplane(obj=solid)
    for sel in selectors:
        wp = wp.edges(sel)
    return wp.fillet(radius).val()


def chamfer(solid, size, selector):
    return cq.Workplane(obj=solid).edges(selector).chamfer(size).val()
