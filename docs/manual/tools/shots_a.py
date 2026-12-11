"""Pictures for the cover, the map, the parts pages, the fit test, the inserts, the wheels and the deck."""
import os

import numpy as np
import pyvista as pv

from scene import shot as _shot

VIEW = (1, -1.3, 0.8)                                                  # from the front right, a little above
LEFT = (1, 1.3, 0.6)                                                   # from the front left
BENCH = [[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]]      # robot on its right side: left (+y) up
BENCH_R = [[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]]    # robot on its left side: right (-y) up
FLIP = [[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1]]      # upside down

BOARD = "pcb_proto pcb_esp32 pcb_tmc_* pcb_buck blk_esp32_* blk_tmc_* blk_cap_*"
CLAMPS = "board_clamp_* scr8_clamp_*"
DECK = "deck_1 ins_deck_* ins_clamp_* " + BOARD + " " + CLAMPS
IMU = "pcb_imu blk_imu_chip m2_imu_*"
TRAY = "battery_tray_1 ins_tray_* " + IMU
TOP = "top_plate_1 ins_top_* ins_bumper_*"
WHEELS = "wheel_* tyre_* scr10_wheel_* ins_wheel_*"
BATTERY = "bat_lipo ref_strap_*"

THUMBS = {  # picture name -> (patterns, view, turn)
    "side_plate": ("side_plate_L", LEFT, None), "battery_tray": ("battery_tray_1", VIEW, None),
    "deck": ("deck_1", VIEW, None), "top_plate": ("top_plate_1", VIEW, None),
    "board_clamp": ("board_clamp_2", (1, 1.3, 0.8), None), "bumper": ("bumper_1", VIEW, None),
    "wheel": ("wheel_L", LEFT, None), "tyre": ("tyre_L", LEFT, None),
    "motor": ("ref_motor_L", LEFT, None), "battery": ("bat_lipo", VIEW, None),
    "board": (BOARD, VIEW, None), "imu": ("pcb_imu blk_imu_chip", VIEW, FLIP),
    "switch": ("blk_switch", VIEW, None), "m2": ("m2_imu_1", (1, -1.3, 0.5), FLIP),
}


def shot(*a, **k):
    """Labels a little larger than the kit's default: a step picture is printed at half its size."""
    k.setdefault("lsize", 50)
    return _shot(*a, **k)


def fit_parts(P, stl):
    """The test piece over a motor standing on its back, shaft up."""
    T = np.array(BENCH, float)
    motor = P["ref_motor_L"].transform(T, inplace=False)
    b = motor.bounds
    hub = pv.read(os.path.join(stl, "fit_hub.stl"))
    hub = hub.translate((-hub.center[0], -hub.center[1], -hub.bounds[4]), inplace=False)
    cx, cy = (b[0] + b[1]) / 2, (b[2] + b[3]) / 2
    return {"ref_motor_fit": motor, "fit_hub_1": hub.translate((cx, cy, b[5] - 14.0), inplace=False)}


def render(P, out, root):
    o = lambda n: os.path.join(out, n + ".png")
    shot(P, o("hero"), old="*", pale=False, view=VIEW, size=(1700, 1250))
    shot(P, o("hero-side"), old="*", pale=False, view=(0.02, 1, 0.1), size=(1500, 1150))
    frame = "side_plate_* ref_motor_* scr8_motor_* scr10_tray_* scr10_deck_* scr10_top_* bumper_* wsh_bumper_* " \
            "scr8_bumper_* blk_switch " + TRAY + " " + TOP
    shot(P, o("map"), pale=False, view=VIEW, size=(1700, 1500), new=[
        (frame, (0, 0, 0)), ("wheel_L tyre_L scr10_wheel_L ins_wheel_L", (0, 55, 0), (0, 0, 0), "none"),
        ("wheel_R tyre_R scr10_wheel_R ins_wheel_R", (0, -55, 0), (0, 0, 0), "none"),
        (DECK, (125, 0, 0), (0, 0, 0), "none"), (BATTERY, (-120, 0, 0), (0, 0, 0), "none")],
        labels=[("B  wheels", (0, -150, 45), (150, 110)), ("C  deck and board", (125, -20, 135), (170, -90)),
                ("D  frame", (0, -70, 150), (60, -170)), ("E  battery", (-120, 0, 100), (-160, -90))], lsize=40)
    for name, (pat, view, turn) in THUMBS.items():
        shot(P, o("part-" + name), old=pat, pale=False, view=view, turn=turn, size=(700, 600))

    # T: the shaft fit
    F = fit_parts(P, os.path.join(root, "hardware", "cad", "stl"))
    shot(F, o("t1"), old="ref_motor_fit", new=[("fit_hub_1", (0, 0, 30))], view=VIEW, size=(1100, 900),
         labels=[("flat of the shaft", (2, -45, 84), (190, -20))])

    # A: inserts
    shot(P, o("a1"), old="battery_tray_1 deck_1 top_plate_1",
         new=[("ins_*_L_*", (0, 26, 0), (0, 0, 0), "each"), ("ins_*_R_*", (0, -26, 0), (0, 0, 0), "each")],
         view=(1.3, -1.0, 0.7), size=(1500, 1150))
    shot(P, o("a2"), old="deck_1 ins_deck_*", new=[("ins_clamp_*", (0, 0, 26), (0, 0, 0), "each")],
         view=VIEW, size=(1400, 950))
    shot(P, o("a3"), old="top_plate_1 ins_top_*", new=[("ins_bumper_*", (0, 0, 26), (0, 0, 0), "each")],
         view=(1, -1.3, 1.5), size=(1400, 1000), labels=[("switch cut-out", (4, 10, 152), (-420, -120))])
    shot(P, o("a4"), old="wheel_L", new=[("ins_wheel_L", (24, 0, 0))], view=(-0.7, 1.3, 0.45), size=(1200, 950))

    # B: wheels
    shot(P, o("b1"), old="wheel_L ins_wheel_L", new=[("tyre_L", (0, 45, 0))], view=LEFT, size=(1300, 950),
         labels=[("flange: inner side", (0, 74, 89), (-170, -70))])

    # C: the board on the deck
    shot(P, o("c1"), old="deck_1 ins_deck_* ins_clamp_*", new=[(BOARD, (0, 0, 38))], view=VIEW, size=(1500, 1100),
         labels=[("USB, left side", (-19, 44, 163), (-150, -80)), ("drivers, front", (22, -22, 172), (280, -110))])
    shot(P, o("c2"), old="deck_1 ins_deck_* ins_clamp_* " + BOARD,
         new=[("board_clamp_*", (0, 0, 26), (0, 0, 0), "each"), ("scr8_clamp_*", (0, 0, 52), (0, 0, 0), "none")],
         view=VIEW, size=(1500, 1100))
