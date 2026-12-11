"""Manual content, first half: overview, parts, the fit test, inserts, wheels, the board on the deck.
See build_docs.py for the block types."""

# key -> (label, picture or screw length)
CATALOG = {
    "M3x8": ("M3 x 8", 8), "M3x10": ("M3 x 10", 10), "washer": ("M3 washer", "washer"),
    "insert": ("M3 insert", "insert"), "M2": ("M2 x 4 screw", "part-m2"),
    "side": ("side plate", "part-side_plate"), "tray": ("battery tray", "part-battery_tray"),
    "deck": ("deck", "part-deck"), "top": ("top plate", "part-top_plate"),
    "clamp": ("board clamp", "part-board_clamp"), "bumper": ("bumper", "part-bumper"),
    "wheel": ("wheel", "part-wheel"), "tyre": ("tyre", "part-tyre"),
    "motor": ("NEMA 17 motor", "part-motor"), "board": ("wired board", "part-board"),
    "imu": ("GY-6500 IMU", "part-imu"), "switch": ("rocker switch", "part-switch"),
    "battery": ("3S battery", "part-battery"),
}

BLOCKS = [
    ("warn", "**This robot has not been built.** Every picture is drawn from the CAD, and every step is the plan, "
             "not a record. The motors and drivers are not bought yet and their sizes are typical values. Measure "
             "your parts first ([`docs/01-parts.md`](../01-parts.md)), and expect to correct this manual."),
    ("h", "How this manual works"),
    ("p", "A fit test, then five small builds. Do them in this order."),
    ("img", "map", 0.74),
    ("table", ["", "Build", "What you make"], [
        ["**T**", "Fit test", "one small print that proves the wheel fits the motor shaft"],
        ["**A**", "Inserts", "22 heat-set inserts in five printed parts"],
        ["**B**", "Wheels", "two wheels with their tyres"],
        ["**C**", "Deck", "the wired board clamped on the deck"],
        ["**D**", "Frame", "motors, IMU, three cross members between two side plates, bumpers, switch"],
        ["**E**", "Finish", "battery, straps, wheels"]]),
    ("p", "In every picture the **coloured** parts are the ones you add in that step. **Pale** parts are already "
          "there. A blue arrow shows the way a part goes on."),
    ("screws",),
    ("h", "Parts"),
    ("p", "Printed parts. The number is how many you need. Files, materials and print orientation: "
          "[`hardware/cad/CAD_REPORT.md`](../../hardware/cad/CAD_REPORT.md)."),
    ("parts", [(2, "side"), (1, "tray"), (1, "deck"), (1, "top"), (2, "clamp"), (2, "bumper"), (2, "wheel"), (2, "tyre")]),
    ("p", "Bought parts. The board is the prototype board with the ESP32, both TMC2209 drivers, the buck module and "
          "the two capacitors, wired and tested on the bench as in [`docs/02-wiring.md`](../02-wiring.md) and "
          "[`docs/04-bring-up.md`](../04-bring-up.md), steps 1 to 5."),
    ("parts", [(2, "motor"), (1, "board"), (1, "imu"), (1, "switch"), (1, "battery")]),
    ("table", ["Hardware", "Qty", "Where"], [
        ["M3 x 8", "16", "8 motor screws, 4 board clamp screws, 4 bumper screws"],
        ["M3 x 10", "14", "12 through the side plates, 2 wheel set screws"],
        ["M3 washer", "4", "under the bumper screws"],
        ["M3 heat-set insert", "22", "see Inserts"],
        ["M2 x 4 self-tapping screw", "2", "IMU"],
        ["20 mm hook-and-loop strap", "2", "battery"],
        ["Tools", "", "2 mm hex key, soldering iron, calipers, small cross-head screwdriver"]]),

    ("h", "T  Fit test"),
    ("step", "T1", "The hub on the shaft", "`fit_hub`, PETG", [(1, "motor")], "t1",
     "Print `fit_hub` before anything else: ten minutes. Line up the flat in its bore with the flat on the motor "
     "shaft and push it on by hand.", 6.5),
    ("good", "**Good:** it slides on with a light push, does not rock, and cannot turn on the shaft."),
    ("table", ["If", "Then", "Change in `hardware/params.toml`"], [
        ["it will not go on by hand", "too tight", "`wheel.bore_clearance_mm` from 0.10 to 0.15"],
        ["it rocks or turns on the shaft", "too loose", "`wheel.bore_clearance_mm` from 0.10 to 0.05"],
        ["the flat is in the wrong place", "your shaft differs", "measure it: `motor.shaft_flat_to_centre_mm`"]]),
    ("note", "After a change run `hardware/cad/cad.sh` and print `fit_hub` again. Print the wheels only when the "
             "test piece fits. The same piece is the place to practise one heat-set insert."),

    ("h", "A  Inserts"),
    ("p", "Iron at about 220 °C for PETG and 200 °C for PLA+. Set the insert on the hole, let its own weight and "
          "the heat do the work, stop when it is flush, and press the hot part flat on the table for a second so "
          "the insert ends up square. An insert that stands proud keeps two parts from closing."),
    ("step", "A1", "Ends of the three cross members", "x 12", [(12, "insert")], "a1",
     "Two inserts in each end of the top plate (orange, with the switch hole), the deck (with the four small pads) "
     "and the battery tray (with the strap slots). They go in along the length of the part, flush with the end face.", 7.5),
    ("step", "A2", "Deck: the clamp pads", "x 4", [(4, "insert")], "a2",
     "One insert in each of the four pads on top of the deck, from above.", 6.2),
    ("step", "A3", "Top plate: the bumpers", "x 4", [(4, "insert")], "a3",
     "One insert near each corner of the top face. The two large holes are for a tether and take no insert.", 6.2),
    ("step", "A4", "Wheel hub", "x 2", [(1, "insert")], "a4",
     "One insert in the side of each hub, from inside the cup of the wheel. Go slowly: this one holds the set "
     "screw, and it must not close the bore. Look through the bore afterwards.", 6.5),

    ("h", "B  Wheels"),
    ("step", "B1", "Tyre on the wheel", "x 2", [(1, "wheel"), (1, "tyre")], "b1",
     "The tyre is printed 1 mm smaller than the rim. Warm it in your hands, hook one side over the low lip on the "
     "**outer** side of the wheel and work it round until it sits against the tall flange on the inner side.", 6.5),
    ("good", "**Good:** the tyre sits flat all round and does not turn on the rim when you twist it by hand. "
             "If it does, a drop of cyanoacrylate under it in three places."),

    ("h", "C  Deck"),
    ("step", "C1", "Board on the deck", "", [(1, "deck"), (1, "board")], "c1",
     "Lay the wired board on the two ribs of the deck. The ESP32's USB socket points to the **left** side of the "
     "robot, the two drivers are at the **front**. Solder joints under the board must clear the ribs.", 7.2),
    ("step", "C2", "Two clamps", "", [(2, "clamp"), (4, "M3x8")], "c2",
     "A clamp over each long edge of the board, lip over the board, two M3 x 8 each. Snug, not hard: the clamp "
     "should hold the board without bending it.", 7.2),
    ("note", "If your prototype board is not 70 x 90 mm, set `electronics.proto_x_mm` and `proto_y_mm` and "
             "rebuild the CAD before printing the deck and the clamps."),
]
