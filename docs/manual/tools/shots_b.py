"""Pictures for the frame and the finish."""
import os

from shots_a import shot, BATTERY, BENCH, BENCH_R, DECK, FLIP, LEFT, TOP, TRAY, VIEW, WHEELS

MOTOR_L = "side_plate_L ref_motor_L scr8_motor_L_*"
MOTOR_R = "side_plate_R ref_motor_R scr8_motor_R_*"
CROSS_L = "scr10_tray_L_* scr10_deck_L_* scr10_top_L_*"
CROSS_R = "scr10_tray_R_* scr10_deck_R_* scr10_top_R_*"
BUMPERS = "bumper_* wsh_bumper_* scr8_bumper_*"
FRAME = " ".join([MOTOR_L, MOTOR_R, CROSS_L, CROSS_R, TRAY, DECK, TOP])


def render(P, out, root):
    o = lambda n: os.path.join(out, n + ".png")
    # D1: a motor on a side plate, on the bench, shaft up
    shot(P, o("d1"), turn=BENCH, view=VIEW, size=(1400, 1150),
         new=[("ref_motor_L", (0, 0, 0)), ("side_plate_L", (0, 0, 38)), ("scr8_motor_L_*", (0, 0, 70), (0, 0, 0), "none")],
         labels=[("window: top of the plate", (-20, 108, 127), (-250, -110))])
    # D2: the IMU under the tray, tray upside down
    shot(P, o("d2"), turn=FLIP, view=VIEW, size=(1400, 1000), old="battery_tray_1 ins_tray_*",
         new=[("pcb_imu blk_imu_chip", (0, 0, 22)), ("m2_imu_*", (0, 0, 42), (0, 0, 0), "none")],
         labels=[("front of the robot", (38, 0, 71), (190, 100)), ("chip up, away from the tray", (-8, 0, 46), (-330, -170))])
    # D3: left plate onto the three cross members standing on their right ends
    shot(P, o("d3"), turn=BENCH, view=(1.3, -1.0, 0.75), size=(1500, 1300), old=" ".join([TRAY, DECK, TOP]),
         new=[("side_plate_L", (0, 0, 62)), ("ref_motor_L scr8_motor_L_*", (0, 0, 62), (0, 0, 0), "none"),
              (CROSS_L, (0, 0, 100), (0, 0, 0), "none")],
         labels=[("top plate", (38, -65, 150), (40, 90)), ("deck", (38, -65, 111), (170, 80)),
                 ("battery tray", (38, -65, 72), (330, 30))])
    # D4: turned over, the right plate
    shot(P, o("d4"), turn=BENCH_R, view=(1.3, -1.0, 0.75), size=(1500, 1300),
         old=" ".join([TRAY, DECK, TOP, MOTOR_L, CROSS_L]),
         new=[("side_plate_R", (0, 0, 62)), ("ref_motor_R scr8_motor_R_*", (0, 0, 62), (0, 0, 0), "none"),
              (CROSS_R, (0, 0, 100), (0, 0, 0), "none")])
    # D5: bumpers and switch
    shot(P, o("d5"), view=VIEW, size=(1500, 1200), old=FRAME,
         new=[("bumper_*", (0, 0, 24), (0, 0, 0), "each"), ("wsh_bumper_* scr8_bumper_*", (0, 0, 48), (0, 0, 0), "none"),
              ("blk_switch", (0, 0, 60))])
    # E: battery, straps, wheels
    built = FRAME + " " + BUMPERS + " blk_switch"
    shot(P, o("e1"), view=VIEW, size=(1600, 1150), old=built, new=[("bat_lipo", (95, 0, 0))],
         labels=[("leads at this end", (95, -53, 90), (230, 110))])
    shot(P, o("e2"), view=VIEW, size=(1500, 1150), old=built + " bat_lipo", new=[("ref_strap_*", (0, 0, 0))],
         labels=[("strap through the slots", (24, -30, 72), (260, 80))])
    shot(P, o("e3"), view=VIEW, size=(1600, 1150), old=built + " " + BATTERY + " wheel_L tyre_L ins_wheel_L scr10_wheel_L",
         new=[("wheel_R tyre_R ins_wheel_R", (0, -60, 0)), ("scr10_wheel_R", (0, -60, 0), (0, 0, 0), "none")],
         labels=[("set screw onto the flat", (12, -144, 45), (300, 150))])
    shot(P, o("done"), old="*", pale=False, view=(-1, -1.3, 0.7), size=(1600, 1200),
         labels=[("tether holes", (0, -38, 152), (140, -150))])
