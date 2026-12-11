"""Manual content, second half: the frame, the finish, the checks before power."""

BLOCKS = [
    ("h", "D  Frame"),
    ("step", "D1", "Motor on a side plate", "x 2", [(1, "side"), (1, "motor"), (4, "M3x8")], "d1",
     "Stand a motor on its back, shaft up. Lower a side plate over it: the round boss of the motor fits the large "
     "hole. Turn the motor so that its cable leaves towards the **top** of the plate (the end with the long "
     "window). Four M3 x 8 into the motor's own threads. Do the same with the second plate: the two are identical.", 7.5),
    ("warn", "The motor's threads are about 4.5 mm deep. An M3 x 8 through the 5 mm plate uses 3 mm of them. "
             "A longer screw bottoms out and can damage the winding."),
    ("step", "D2", "IMU under the battery tray", "", [(1, "tray"), (1, "imu"), (2, "M2")], "d2",
     "Turn the battery tray upside down. Solder four wires to the IMU first (VCC, GND, SCL, SDA), about 120 mm long. "
     "The board goes on the centre line with the chip facing **away** from the tray and its two holes towards the "
     "front. Two M2 screws into the pilot holes, gently: they cut their own thread in 2.4 mm of plastic.", 6.5),
    ("note", "The firmware assumes the chip's X arrow points to the front of the robot. If your module is printed "
             "differently, mount it as it fits and correct `imu.forward_axis` and `imu.up_axis` in `params.toml`. "
             "Step 2 of the bring-up checks the sign."),
    ("step", "D3", "Left side plate", "", [(6, "M3x10")], "d3",
     "Stand the top plate, the deck and the battery tray on their right-hand ends, in that order, all with their "
     "top faces the same way. The top plate's corner blocks point **down** into the robot, like the tray's; the "
     "deck's point up. Lower the left plate with its motor over them and put in six M3 x 10. Leave them one turn loose.", 8.5),
    ("step", "D4", "Right side plate", "", [(6, "M3x10")], "d4",
     "Turn it over onto the left plate, with the motor shaft hanging over the edge of the table. Feed the motor "
     "cables and the IMU wires up through the notches of the tray and the deck. Lower the right plate, six "
     "M3 x 10. Stand the frame on a flat table and tighten all twelve.", 8.5),
    ("good", "**Good:** the frame does not rock on the table and the two motor shafts are on one line: a ruler "
             "laid along one shaft points at the other."),
    ("step", "D5", "Bumpers and switch", "", [(2, "bumper"), (4, "M3x8"), (4, "washer"), (1, "switch")], "d5",
     "A bumper on the front edge and one on the back edge of the top plate, nose down over the edge, two M3 x 8 "
     "with washers each. TPU creeps under a screw head: stop when the washer starts to sink in. Push the switch "
     "into its cut-out from above until it clicks, with its wires already soldered.", 7.5),
    ("note", "If the switch is loose or will not go in, measure its body and set `frame.switch_cutout_x_mm` and "
             "`switch_cutout_y_mm`. The top plate is a short print."),

    ("h", "E  Finish"),
    ("step", "E1", "Battery", "", [(1, "battery")], "e1",
     "Slide the pack onto the tray from the front, long side first, until it is centred between the strap slots. "
     "There is 12 mm at each end for the leads. Do not connect it yet.", 7.0),
    ("step", "E2", "Two straps", "", [], "e2",
     "A strap through each pair of slots, round the pack, pulled firm. The pack must not slide when you shake the "
     "robot: a pack that moves changes the balance point.", 7.0),
    ("step", "E3", "Wheels", "x 2", [(1, "wheel"), (1, "M3x10")], "e3",
     "Push a wheel on each shaft, flat to flat, until the hub is 3 mm from the side plate (a 3 mm hex key laid "
     "against the plate is the gauge). Tighten the M3 x 10 set screw onto the flat of the shaft.", 7.5),
    ("good", "**Good:** each wheel spins freely by hand with the power off, does not touch the screw heads on the "
             "plate, and cannot turn on its shaft."),

    ("h", "Before you switch on"),
    ("img", "done", 0.62),
    ("p", "Connect the motors to the drivers, the IMU to the board and the switch and fuse between the battery "
          "and the board, as in [`docs/02-wiring.md`](../02-wiring.md). Then, before the battery is plugged in:"),
    ("table", ["Check", "How"], [
        ["Nothing rubs", "spin each wheel by hand: at least two free turns"],
        ["Nothing is loose", "shake the robot: no rattle, the pack does not move"],
        ["No wire near a wheel", "motor cables tied to the frame, nothing hangs below the tray"],
        ["Switch is off", "then plug in the battery"],
        ["Tether", "a string through the two large holes in the top plate, held slack in your hand"]]),
    ("warn", "Never plug or unplug a motor while its driver has power: it destroys the driver. Charge the pack "
             "out of the robot, in a LiPo bag, on a balance charger."),
    ("p", "Next: [`docs/04-bring-up.md`](../04-bring-up.md), from step 5."),
]
