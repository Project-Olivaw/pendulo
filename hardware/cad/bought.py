"""Bought parts as simple reference bodies: motors, battery, boards, switch, screws, inserts.
They are in the assembly for the pictures, the interference check and the mass estimate.

Each entry is (name, solid, mass in g, group). group "wheel" turns with the wheels, "body" tilts.
Name prefixes are the makerkit's: ref_ pcb_ blk_ bat_ scr8_ scr10_ wsh_ ins_ m2_.
"""
from dims import (BAT, BUMPER, BUMPER_SCREW_X, CLAMP_SCREW_Y, CROSS_SCREWS, ELEC, FAST, FRAME, IMU, MOTOR, PROTO_X,
                  PROTO_Y, R_WHEEL, SKIN, SWITCH_X, WHEEL, X_BLOCK, Y_END, Y_IN, Y_OUT, Y_WHEEL, Z_BOARD, Z_BOARD_TOP,
                  Z_TOP_TOP, Z_TRAY, Z_TRAY_TOP, box, chamfer, cut, cyl, fillet, mirror_y, union)
from frame import clamp_pad_x, imu_holes, strap_slot_x

STEEL, BRASS = 7.85, 8.5      # g/cm3


def _vol_g(solid, density):
    return solid.Volume() / 1000 * density


def screw(name, seat, out, length, dia=3.0, head=None, head_h=None, group="body"):
    """Button-head screw. `seat` is the point under the head, `out` the unit vector towards the head."""
    head = head or FAST["m3_head_diameter_mm"]
    head_h = head_h or FAST["m3_head_height_mm"]
    back = tuple(-c for c in out)
    s = union(cyl(seat, out, head, head_h), cyl(seat, back, dia, length))
    return (name, s, _vol_g(s, STEEL), group)


def insert(name, mouth, into, group="body"):
    """Heat-set insert, drawn at the size of its hole so that it does not count as a collision."""
    d, length = FAST["m3_insert_hole_mm"], FAST["m3_insert_length_mm"]
    s = cut(cyl(mouth, into, d, length), cyl(mouth, into, 3.0, length))
    return (name, s, _vol_g(s, BRASS), group)


def motor(side):
    """NEMA 17 with its shaft along +y (left) or -y (right). The D-flat faces +x."""
    f, n = MOTOR["face_mm"] / 2, MOTOR["body_length_mm"]
    body = chamfer(box(-f, f, Y_IN - n, Y_IN, R_WHEEL - f, R_WHEEL + f), f / 5, "|Y")
    pilot = cyl((0, Y_IN, R_WHEEL), (0, 1, 0), MOTOR["pilot_diameter_mm"], MOTOR["pilot_height_mm"])
    r = MOTOR["shaft_diameter_mm"] / 2
    shaft = cyl((0, Y_IN, R_WHEEL), (0, 1, 0), 2 * r, MOTOR["shaft_length_mm"])
    flat = box(MOTOR["shaft_flat_to_centre_mm"], r + 1, Y_WHEEL, Y_IN + MOTOR["shaft_length_mm"] + 1, R_WHEEL - r, R_WHEEL + r)
    s = union(body, pilot, cut(shaft, flat))
    return ("ref_motor_" + side, s if side == "L" else mirror_y(s), MOTOR["mass_g"], "body")


def motor_screws(side):
    sgn, h = (1 if side == "L" else -1), MOTOR["hole_pitch_mm"] / 2
    pts = [(sx * h, R_WHEEL + sz * h) for sz in (1, -1) for sx in (-1, 1)]
    return [screw(f"scr8_motor_{side}_{i}", (x, sgn * Y_OUT, z), (0, sgn, 0), 8) for i, (x, z) in enumerate(pts, 1)]


def cross_hardware(member, side):
    sgn, z, out = (1 if side == "L" else -1), CROSS_SCREWS[member], []
    for i, sx in enumerate((-1, 1), 1):
        out.append(screw(f"scr10_{member}_{side}_{i}", (sx * X_BLOCK, sgn * Y_OUT, z), (0, sgn, 0), 10))
        out.append(insert(f"ins_{member}_{side}_{i}", (sx * X_BLOCK, sgn * Y_END, z), (0, -sgn, 0)))
    return out


def clamp_hardware():
    out, z = [], Z_BOARD + FRAME["clamp_height_mm"]
    pts = [(sx * clamp_pad_x(), sy * CLAMP_SCREW_Y) for sy in (1, -1) for sx in (-1, 1)]
    for i, (x, y) in enumerate(pts, 1):
        out.append(screw(f"scr8_clamp_{i}", (x, y, z), (0, 0, 1), 8))
        out.append(insert(f"ins_clamp_{i}", (x, y, Z_BOARD), (0, 0, -1)))
    return out


def bumper_hardware():
    out, wt = [], FAST["m3_washer_thickness_mm"]
    z = Z_TOP_TOP + BUMPER["flange_z_mm"]
    pts = [(sx * BUMPER_SCREW_X, sy * BUMPER["screw_y_mm"]) for sx in (1, -1) for sy in (1, -1)]
    for i, (x, y) in enumerate(pts, 1):
        w = cut(cyl((x, y, z), (0, 0, 1), FAST["m3_washer_diameter_mm"], wt), cyl((x, y, z), (0, 0, 1), FAST["m3_clear_mm"], wt))
        out.append((f"wsh_bumper_{i}", w, _vol_g(w, STEEL), "body"))
        out.append(screw(f"scr8_bumper_{i}", (x, y, z + wt), (0, 0, 1), 8))
        out.append(insert(f"ins_bumper_{i}", (x, y, Z_TOP_TOP), (0, 0, -1)))
    return out


def wheel_hardware(side):
    """Set screw on the shaft flat, through an insert in the hub. Both wheels have it at +x."""
    sgn = 1 if side == "L" else -1
    y = sgn * (Y_WHEEL + WHEEL["grub_from_inner_face_mm"])
    seat_x = MOTOR["shaft_flat_to_centre_mm"] + 10
    return [screw(f"scr10_wheel_{side}", (seat_x, y, R_WHEEL), (1, 0, 0), 10, group="wheel"),
            insert(f"ins_wheel_{side}", (WHEEL["hub_diameter_mm"] / 2, y, R_WHEEL), (-1, 0, 0), group="wheel")]


def battery():
    x, y = BAT["width_mm"] / 2, BAT["length_mm"] / 2
    pack = fillet(box(-x, x, -y, y, Z_TRAY_TOP, Z_TRAY_TOP + BAT["height_mm"]), BAT["height_mm"] / 8, "|Y")
    out, t, w = [("bat_lipo", pack, BAT["mass_g"], "body")], BAT["strap_thickness_mm"], BAT["strap_width_mm"] / 2
    xs, z1 = strap_slot_x() + t / 2, Z_TRAY_TOP + BAT["height_mm"]
    for i, sy in enumerate((1, -1), 1):
        yc = sy * FRAME["strap_y_mm"]
        ring = cut(box(-xs, xs, yc - w, yc + w, Z_TRAY - t, z1 + t), box(-xs + t, xs - t, yc - w - 1, yc + w + 1, Z_TRAY, z1))
        out.append((f"ref_strap_{i}", ring, 4.0, "body"))
    return out


def imu():
    x, y, t = IMU["board_x_mm"] / 2, IMU["board_y_mm"] / 2, IMU["board_thickness_mm"]
    out = [("pcb_imu", box(-x, x, -y, y, Z_TRAY - t, Z_TRAY), IMU["mass_g"], "body"),
           ("blk_imu_chip", box(-2, 2, -2, 2, Z_TRAY - t - 1, Z_TRAY - t), 0.1, "body")]
    length = t + FRAME["floor_mm"] - SKIN
    for i, (hx, hy) in enumerate(imu_holes(), 1):
        out.append(screw(f"m2_imu_{i}", (hx, hy, Z_TRAY - t), (0, 0, -1), int(length), dia=2.0,
                         head=FAST["m2_head_diameter_mm"], head_h=1.3))
    return out


def electronics():
    """Prototype board with the ESP32, two drivers, the buck module and two capacitors; the switch."""
    e, z0, z1 = ELEC, Z_BOARD_TOP, Z_BOARD_TOP + ELEC["header_height_mm"]
    t = e["proto_thickness_mm"]
    out = [("pcb_proto", box(-PROTO_X, PROTO_X, -PROTO_Y, PROTO_Y, Z_BOARD, Z_BOARD_TOP), e["proto_mass_g"], "body")]
    ex0, ex1, ey1 = e["esp32_x0_mm"], e["esp32_x0_mm"] + e["esp32_x_mm"], e["esp32_y1_mm"]
    ey0 = ey1 - e["esp32_y_mm"]
    out += [("pcb_esp32", box(ex0, ex1, ey0, ey1, z1, z1 + t), e["esp32_mass_g"], "body"),
            ("blk_esp32_hdr", union(box(ex0, ex0 + 2.5, ey0 + 6, ey1 - 6, z0, z1), box(ex1 - 2.5, ex1, ey0 + 6, ey1 - 6, z0, z1)), 0.0, "body"),
            ("blk_esp32_can", box(ex0 + 5, ex1 - 5, ey0 + 1, ey0 + 19, z1 + t, z1 + t + 3), 0.0, "body"),
            ("blk_esp32_usb", box((ex0 + ex1) / 2 - 4, (ex0 + ex1) / 2 + 4, ey1 - 5, ey1 + 1, z1 + t, z1 + t + 3), 0.0, "body")]
    tx0, tx1, ty0, ty1 = e["tmc_x0_mm"], e["tmc_x0_mm"] + e["tmc_x_mm"], e["tmc_y0_mm"], e["tmc_y0_mm"] + e["tmc_y_mm"]
    for side, m in (("L", lambda s: s), ("R", mirror_y)):
        out += [(f"pcb_tmc_{side}", m(box(tx0, tx1, ty0, ty1, z1, z1 + t)), e["tmc_mass_g"], "body"),
                (f"blk_tmc_{side}_hdr", m(union(box(tx0, tx0 + 2.5, ty0, ty1, z0, z1), box(tx1 - 2.5, tx1, ty0, ty1, z0, z1))), 0.0, "body"),
                (f"blk_tmc_{side}_sink", m(box(tx0 + 3, tx1 - 3, ty0 + 5, ty1 - 5, z1 + t, z1 + e["tmc_height_mm"])), 0.0, "body"),
                (f"blk_cap_{side}", m(cyl((e["capacitor_x_mm"], e["capacitor_y_mm"], z0), (0, 0, 1), e["capacitor_diameter_mm"],
                                          e["capacitor_height_mm"])), e["capacitor_mass_g"], "body")]
    bx, by = e["buck_x0_mm"], e["buck_y0_mm"]
    out.append(("pcb_buck", box(bx, bx + e["buck_x_mm"], by, by + e["buck_y_mm"], z0 + 2, z0 + 2 + t), e["buck_mass_g"], "body"))
    sx, sy = FRAME["switch_cutout_x_mm"] / 2, FRAME["switch_cutout_y_mm"] / 2
    sw = union(box(SWITCH_X - sx, SWITCH_X + sx, -sy, sy, Z_TOP_TOP - FRAME["switch_depth_mm"], Z_TOP_TOP),
               box(SWITCH_X - sx - 1, SWITCH_X + sx + 1, -sy - 1, sy + 1, Z_TOP_TOP, Z_TOP_TOP + 2))
    out.append(("blk_switch", sw, e["switch_mass_g"], "body"))
    return out


def all_bought():
    out = []
    for side in ("L", "R"):
        out += [motor(side)] + motor_screws(side) + wheel_hardware(side)
        for member in CROSS_SCREWS:
            out += cross_hardware(member, side)
    return out + clamp_hardware() + bumper_hardware() + battery() + imu() + electronics()
