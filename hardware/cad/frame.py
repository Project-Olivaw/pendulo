"""The printed frame: two side plates, three cross members, two board clamps, two bumpers."""
from dims import (BAT, BUMPER, BUMPER_SCREW_X, CLAMP_SCREW_Y, CLAMP_Y0, CROSS_SCREWS, ELEC, EPS, FAST, FRAME,
                  IMU, MOTOR, PILOT_CLEAR, PROTO_Y, R_WHEEL, SKIN, SWITCH_X, X_BLOCK, X_H, Y_END, Y_IN, Y_OUT,
                  Z_BOARD, Z_BOARD_TOP, Z_DECK, Z_DECK_TOP, Z_TOP, Z_TOP_TOP, Z_TRAY, Z_TRAY_TOP,
                  box, cut, cyl, fillet, four, insert_hole_y, insert_hole_z, mirror_x, mirror_y, union)

T = FRAME["floor_mm"]


def side_plate():
    """Left plate (+y). The right one is the same part: it is symmetric front to back."""
    y0, th = Y_IN, FRAME["plate_mm"]
    plate = box(-X_H, X_H, y0, Y_OUT, FRAME["plate_bottom_z_mm"], Z_TOP_TOP)
    plate = fillet(plate, FRAME["corner_radius_mm"], "|Y")

    def hole(x, z, dia):
        return cyl((x, y0 - EPS, z), (0, 1, 0), dia, th + 2 * EPS)
    h = MOTOR["hole_pitch_mm"] / 2
    holes = [hole(0, R_WHEEL, MOTOR["pilot_diameter_mm"] + PILOT_CLEAR)]
    holes += [hole(sx * h, R_WHEEL + sz * h, FAST["m3_clear_mm"]) for sx in (-1, 1) for sz in (-1, 1)]
    holes += [hole(sx * X_BLOCK, z, FAST["m3_clear_mm"]) for sx in (-1, 1) for z in CROSS_SCREWS.values()]
    w, z0, z1 = FRAME["window_width_mm"] / 2, FRAME["window_z0_mm"], FRAME["window_z1_mm"]
    r = (z1 - z0) / 2
    holes += [box(-w + r, w - r, y0 - EPS, Y_OUT + EPS, z0, z1), hole(-w + r, z0 + r, 2 * r), hole(w - r, z0 + r, 2 * r)]
    return cut(plate, *holes)


def _blocks(z0, z1):
    b = box(X_H - FRAME["block_x_mm"], X_H, Y_END - FRAME["block_y_mm"], Y_END, z0, z1)
    return four(b)


def _notches(z0, z1):
    w, d = FRAME["cable_notch_width_mm"] / 2, FRAME["cable_notch_depth_mm"]
    n = box(X_H - d, X_H + EPS, -w, w, z0 - EPS, z1 + EPS)
    return [n, mirror_x(n)]


def _cross_insert_holes(z):
    return [insert_hole_y(sx * X_BLOCK, z, side) for sx in (-1, 1) for side in (-1, 1)]


def imu_holes():
    """(x, y) of the two IMU screws. The board lies flat under the tray, long side along x."""
    x = IMU["board_x_mm"] / 2 - IMU["hole_from_end_mm"]
    return [(x, IMU["hole_pitch_mm"] / 2), (x, -IMU["hole_pitch_mm"] / 2)]


def battery_tray():
    """Floor, four corner blocks with inserts, four strap slots. The blocks hang below the floor, beside the
    motors, and the top is flat, so the pack slides out to the front or the back without taking the frame
    apart. Optional ribs locate the pack; without them the straps do, and the tray prints top face down."""
    rib, rh = FRAME["rib_mm"], FRAME["battery_rib_height_mm"]
    body = box(-X_H, X_H, -Y_END, Y_END, Z_TRAY, Z_TRAY_TOP)
    x_rib = BAT["width_mm"] / 2 + FAST["slide_fit_mm"] * 2
    y_rib = Y_END - FRAME["block_y_mm"] - rib
    r = box(x_rib, x_rib + rib, -y_rib, y_rib, Z_TRAY_TOP - EPS, Z_TRAY_TOP + rh)
    body = union(body, *_blocks(Z_TRAY_TOP - FRAME["block_z_mm"], Z_TRAY_TOP))
    if rh > 0:
        body = union(body, r, mirror_x(r))
    x_slot = x_rib + rib + SKIN
    sl, sw = FRAME["strap_slot_length_mm"] / 2, FRAME["strap_slot_width_mm"]
    s = box(x_slot, x_slot + sw, FRAME["strap_y_mm"] - sl, FRAME["strap_y_mm"] + sl, Z_TRAY - EPS, Z_TRAY_TOP + EPS)
    pilots = [cyl((x, y, Z_TRAY - EPS), (0, 0, 1), FAST["m2_pilot_mm"], T - SKIN + EPS) for x, y in imu_holes()]
    return cut(body, *four(s), *_notches(Z_TRAY, Z_TRAY_TOP), *_cross_insert_holes(CROSS_SCREWS["tray"]), *pilots)


def strap_slot_x():
    """Centre of a strap slot, for the strap reference body."""
    return BAT["width_mm"] / 2 + FAST["slide_fit_mm"] * 2 + FRAME["rib_mm"] + SKIN + FRAME["strap_slot_width_mm"] / 2


def clamp_pad_x():
    return FRAME["clamp_screw_x_mm"]


def deck():
    """Floor, corner blocks, two ribs the board rests on, four pads with inserts for the clamps."""
    rib = FRAME["rib_mm"]
    body = box(-X_H, X_H, -Y_END, Y_END, Z_DECK, Z_DECK_TOP)
    ry = FRAME["board_rib_y_mm"]
    r = box(-(X_H - FRAME["block_x_mm"]), X_H - FRAME["block_x_mm"], ry - rib / 2, ry + rib / 2, Z_DECK_TOP - EPS, Z_BOARD)
    half = FAST["m3_insert_boss_mm"] / 2
    pad = box(clamp_pad_x() - half, clamp_pad_x() + half, CLAMP_Y0, Y_END, Z_DECK_TOP - EPS, Z_BOARD)
    body = union(body, *_blocks(Z_DECK, Z_DECK + FRAME["block_z_mm"]), r, mirror_y(r), *four(pad))
    holes = [insert_hole_z(sx * clamp_pad_x(), sy * CLAMP_SCREW_Y, Z_BOARD) for sx in (-1, 1) for sy in (-1, 1)]
    return cut(body, *_notches(Z_DECK, Z_DECK_TOP), *_cross_insert_holes(CROSS_SCREWS["deck"]), *holes)


def top_plate():
    """Plate with the kill switch, the tether holes and the inserts for the bumpers. Printed upside down."""
    body = box(-X_H, X_H, -Y_END, Y_END, Z_TOP, Z_TOP_TOP)
    body = union(body, *_blocks(Z_TOP_TOP - FRAME["block_z_mm"], Z_TOP_TOP))
    sx, sy = FRAME["switch_cutout_x_mm"] / 2, FRAME["switch_cutout_y_mm"] / 2
    holes = [box(SWITCH_X - sx, SWITCH_X + sx, -sy, sy, Z_TOP - EPS, Z_TOP_TOP + EPS)]
    holes += [cyl((0, s * FRAME["tether_hole_y_mm"], Z_TOP - EPS), (0, 0, 1), FRAME["tether_hole_mm"],
                  FRAME["top_mm"] + 2 * EPS) for s in (-1, 1)]
    holes += [cyl((sx_ * BUMPER_SCREW_X, sy_ * BUMPER["screw_y_mm"], Z_TOP - EPS), (0, 0, 1), FAST["m3_insert_hole_mm"],
                  FRAME["top_mm"] + 2 * EPS) for sx_ in (-1, 1) for sy_ in (-1, 1)]
    return cut(body, *_cross_insert_holes(CROSS_SCREWS["top"]), *holes)


def board_clamp():
    """Clamp on the +y edge of the prototype board: a bar on two pads with a lip over the board."""
    half = FRAME["clamp_length_mm"] / 2
    z1 = Z_BOARD + FRAME["clamp_height_mm"]
    bar = box(-half, half, CLAMP_Y0, Y_END - FAST["slide_fit_mm"], Z_BOARD, z1)
    lip = box(-half, half, PROTO_Y - FRAME["clamp_lip_mm"], CLAMP_Y0 + EPS, Z_BOARD_TOP, z1)
    holes = [cyl((sx * clamp_pad_x(), CLAMP_SCREW_Y, Z_BOARD - EPS), (0, 0, 1), FAST["m3_clear_mm"], z1 - Z_BOARD + 2 * EPS)
             for sx in (-1, 1)]
    return cut(union(bar, lip), *holes)


def bumper():
    """Front bumper (+x), TPU: a flange screwed on the top plate and a nose in front of its edge."""
    half = BUMPER["length_mm"] / 2
    z1 = Z_TOP_TOP + BUMPER["flange_z_mm"]
    flange = box(X_H - BUMPER["flange_x_mm"], X_H + EPS, -half, half, Z_TOP_TOP, z1)
    nose = box(X_H + FAST["slide_fit_mm"], X_H + BUMPER["nose_x_mm"], -half, half, z1 - BUMPER["nose_z_mm"], z1)
    cap = box(X_H, X_H + BUMPER["nose_x_mm"], -half, half, Z_TOP_TOP, z1)
    body = fillet(union(flange, nose, cap), BUMPER["corner_radius_mm"], "|Y", ">X")
    holes = [cyl((BUMPER_SCREW_X, s * BUMPER["screw_y_mm"], Z_TOP_TOP - EPS), (0, 0, 1), FAST["m3_clear_mm"],
                 BUMPER["flange_z_mm"] + 2 * EPS) for s in (-1, 1)]
    return cut(body, *holes)
