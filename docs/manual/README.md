# Péndulo: assembly manual

**Juan Manuel Young Hoyos** · [@Youngermaster](https://github.com/Youngermaster) · Project Olivaw

[This robot](https://github.com/Project-Olivaw/pendulo) · [Build guide](https://github.com/Project-Olivaw/pendulo/tree/master/docs) · [Project Olivaw](https://github.com/Project-Olivaw)

PDF version: [pendulo-assembly-manual.pdf](pendulo-assembly-manual.pdf)

<p align="center"><img src="img/hero.png" width="640"></p>

Two NEMA 17 steppers, two TMC2209 drivers, an IMU and an ESP32 in a printed frame that stands on two wheels. 13 printed pieces and one test piece, 30 M3 screws, 22 heat-set inserts. The robot in these pictures has not been built yet: the manual is drawn from the CAD so the build finds its mistakes on paper first.

> **Warning.** **This robot has not been built.** Every picture is drawn from the CAD, and every step is the plan, not a record. The motors and drivers are not bought yet and their sizes are typical values. Measure your parts first ([`docs/01-parts.md`](../01-parts.md)), and expect to correct this manual.

## How this manual works

A fit test, then five small builds. Do them in this order.

<p align="center"><img src="img/map.png" width="74%"></p>

|  | Build | What you make |
| --- | --- | --- |
| **T** | Fit test | one small print that proves the wheel fits the motor shaft |
| **A** | Inserts | 22 heat-set inserts in five printed parts |
| **B** | Wheels | two wheels with their tyres |
| **C** | Deck | the wired board clamped on the deck |
| **D** | Frame | motors, IMU, three cross members between two side plates, bumpers, switch |
| **E** | Finish | battery, straps, wheels |

In every picture the **coloured** parts are the ones you add in that step. **Pale** parts are already there. A blue arrow shows the way a part goes on.

Screws are colour-coded by length in the pictures (real ones are all the same colour):

| Screw | Colour in the pictures |
| --- | --- |
| M3 x 8 | blue |
| M3 x 10 | purple |

Yellow cylinders are heat-set inserts, light grey discs are washers.

## Parts

Printed parts. The number is how many you need. Files, materials and print orientation: [`hardware/cad/CAD_REPORT.md`](../../hardware/cad/CAD_REPORT.md).

| <img src="img/part-side_plate.png" width="150"> | <img src="img/part-battery_tray.png" width="150"> | <img src="img/part-deck.png" width="150"> | <img src="img/part-top_plate.png" width="150"> |
| :---: | :---: | :---: | :---: |
| **2 x** side plate | **1 x** battery tray | **1 x** deck | **1 x** top plate |

| <img src="img/part-board_clamp.png" width="150"> | <img src="img/part-bumper.png" width="150"> | <img src="img/part-wheel.png" width="150"> | <img src="img/part-tyre.png" width="150"> |
| :---: | :---: | :---: | :---: |
| **2 x** board clamp | **2 x** bumper | **2 x** wheel | **2 x** tyre |


Bought parts. The board is the prototype board with the ESP32, both TMC2209 drivers, the buck module and the two capacitors, wired and tested on the bench as in [`docs/02-wiring.md`](../02-wiring.md) and [`docs/04-bring-up.md`](../04-bring-up.md), steps 1 to 5.

| <img src="img/part-motor.png" width="150"> | <img src="img/part-board.png" width="150"> | <img src="img/part-imu.png" width="150"> | <img src="img/part-switch.png" width="150"> |
| :---: | :---: | :---: | :---: |
| **2 x** NEMA 17 motor | **1 x** wired board | **1 x** GY-6500 IMU | **1 x** rocker switch |

| <img src="img/part-battery.png" width="150"> |
| :---: |
| **1 x** 3S battery |


| Hardware | Qty | Where |
| --- | --- | --- |
| M3 x 8 | 16 | 8 motor screws, 4 board clamp screws, 4 bumper screws |
| M3 x 10 | 14 | 12 through the side plates, 2 wheel set screws |
| M3 washer | 4 | under the bumper screws |
| M3 heat-set insert | 22 | see Inserts |
| M2 x 4 self-tapping screw | 2 | IMU |
| 20 mm hook-and-loop strap | 2 | battery |
| Tools |  | 2 mm hex key, soldering iron, calipers, small cross-head screwdriver |

## T  Fit test

### T1  The hub on the shaft  (`fit_hub`, PETG)

**You need:** 1 x NEMA 17 motor

<p align="center"><img src="img/t1.png" width="640"></p>

Print `fit_hub` before anything else: ten minutes. Line up the flat in its bore with the flat on the motor shaft and push it on by hand.

> **Good:** it slides on with a light push, does not rock, and cannot turn on the shaft.

| If | Then | Change in `hardware/params.toml` |
| --- | --- | --- |
| it will not go on by hand | too tight | `wheel.bore_clearance_mm` from 0.10 to 0.15 |
| it rocks or turns on the shaft | too loose | `wheel.bore_clearance_mm` from 0.10 to 0.05 |
| the flat is in the wrong place | your shaft differs | measure it: `motor.shaft_flat_to_centre_mm` |

> After a change run `hardware/cad/cad.sh` and print `fit_hub` again. Print the wheels only when the test piece fits. The same piece is the place to practise one heat-set insert.

## A  Inserts

Iron at about 220 °C for PETG and 200 °C for PLA+. Set the insert on the hole, let its own weight and the heat do the work, stop when it is flush, and press the hot part flat on the table for a second so the insert ends up square. An insert that stands proud keeps two parts from closing.

### A1  Ends of the three cross members  (x 12)

**You need:** 12 x M3 insert

<p align="center"><img src="img/a1.png" width="640"></p>

Two inserts in each end of the top plate (orange, with the switch hole), the deck (with the four small pads) and the battery tray (with the strap slots). They go in along the length of the part, flush with the end face.

### A2  Deck: the clamp pads  (x 4)

**You need:** 4 x M3 insert

<p align="center"><img src="img/a2.png" width="640"></p>

One insert in each of the four pads on top of the deck, from above.

### A3  Top plate: the bumpers  (x 4)

**You need:** 4 x M3 insert

<p align="center"><img src="img/a3.png" width="640"></p>

One insert near each corner of the top face. The two large holes are for a tether and take no insert.

### A4  Wheel hub  (x 2)

**You need:** 1 x M3 insert

<p align="center"><img src="img/a4.png" width="640"></p>

One insert in the side of each hub, from inside the cup of the wheel. Go slowly: this one holds the set screw, and it must not close the bore. Look through the bore afterwards.

## B  Wheels

### B1  Tyre on the wheel  (x 2)

**You need:** 1 x wheel, 1 x tyre

<p align="center"><img src="img/b1.png" width="640"></p>

The tyre is printed 1 mm smaller than the rim. Warm it in your hands, hook one side over the low lip on the **outer** side of the wheel and work it round until it sits against the tall flange on the inner side.

> **Good:** the tyre sits flat all round and does not turn on the rim when you twist it by hand. If it does, a drop of cyanoacrylate under it in three places.

## C  Deck

### C1  Board on the deck

**You need:** 1 x deck, 1 x wired board

<p align="center"><img src="img/c1.png" width="640"></p>

Lay the wired board on the two ribs of the deck. The ESP32's USB socket points to the **left** side of the robot, the two drivers are at the **front**. Solder joints under the board must clear the ribs.

### C2  Two clamps

**You need:** 2 x board clamp, 4 x M3 x 8 (blue)

<p align="center"><img src="img/c2.png" width="640"></p>

A clamp over each long edge of the board, lip over the board, two M3 x 8 each. Snug, not hard: the clamp should hold the board without bending it.

> If your prototype board is not 70 x 90 mm, set `electronics.proto_x_mm` and `proto_y_mm` and rebuild the CAD before printing the deck and the clamps.

## D  Frame

### D1  Motor on a side plate  (x 2)

**You need:** 1 x side plate, 1 x NEMA 17 motor, 4 x M3 x 8 (blue)

<p align="center"><img src="img/d1.png" width="640"></p>

Stand a motor on its back, shaft up. Lower a side plate over it: the round boss of the motor fits the large hole. Turn the motor so that its cable leaves towards the **top** of the plate (the end with the long window). Four M3 x 8 into the motor's own threads. Do the same with the second plate: the two are identical.

> **Warning.** The motor's threads are about 4.5 mm deep. An M3 x 8 through the 5 mm plate uses 3 mm of them. A longer screw bottoms out and can damage the winding.

### D2  IMU under the battery tray

**You need:** 1 x battery tray, 1 x GY-6500 IMU, 2 x M2 x 4 screw

<p align="center"><img src="img/d2.png" width="640"></p>

Turn the battery tray upside down. Solder four wires to the IMU first (VCC, GND, SCL, SDA), about 120 mm long. The board goes on the centre line with the chip facing **away** from the tray and its two holes towards the front. Two M2 screws into the pilot holes, gently: they cut their own thread in 2.4 mm of plastic.

> The firmware assumes the chip's X arrow points to the front of the robot. If your module is printed differently, mount it as it fits and correct `imu.forward_axis` and `imu.up_axis` in `params.toml`. Step 2 of the bring-up checks the sign.

### D3  Left side plate

**You need:** 6 x M3 x 10 (purple)

<p align="center"><img src="img/d3.png" width="640"></p>

Stand the top plate, the deck and the battery tray on their right-hand ends, in that order, all with their top faces the same way. The top plate's corner blocks point **down** into the robot, like the tray's; the deck's point up. Lower the left plate with its motor over them and put in six M3 x 10. Leave them one turn loose.

### D4  Right side plate

**You need:** 6 x M3 x 10 (purple)

<p align="center"><img src="img/d4.png" width="640"></p>

Turn it over onto the left plate, with the motor shaft hanging over the edge of the table. Feed the motor cables and the IMU wires up through the notches of the tray and the deck. Lower the right plate, six M3 x 10. Stand the frame on a flat table and tighten all twelve.

> **Good:** the frame does not rock on the table and the two motor shafts are on one line: a ruler laid along one shaft points at the other.

### D5  Bumpers and switch

**You need:** 2 x bumper, 4 x M3 x 8 (blue), 4 x M3 washer, 1 x rocker switch

<p align="center"><img src="img/d5.png" width="640"></p>

A bumper on the front edge and one on the back edge of the top plate, nose down over the edge, two M3 x 8 with washers each. TPU creeps under a screw head: stop when the washer starts to sink in. Push the switch into its cut-out from above until it clicks, with its wires already soldered.

> If the switch is loose or will not go in, measure its body and set `frame.switch_cutout_x_mm` and `switch_cutout_y_mm`. The top plate is a short print.

## E  Finish

### E1  Battery

**You need:** 1 x 3S battery

<p align="center"><img src="img/e1.png" width="640"></p>

Slide the pack onto the tray from the front, long side first, until it is centred between the strap slots. There is 12 mm at each end for the leads. Do not connect it yet.

### E2  Two straps

<p align="center"><img src="img/e2.png" width="640"></p>

A strap through each pair of slots, round the pack, pulled firm. The pack must not slide when you shake the robot: a pack that moves changes the balance point.

### E3  Wheels  (x 2)

**You need:** 1 x wheel, 1 x M3 x 10 (purple)

<p align="center"><img src="img/e3.png" width="640"></p>

Push a wheel on each shaft, flat to flat, until the hub is 3 mm from the side plate (a 3 mm hex key laid against the plate is the gauge). Tighten the M3 x 10 set screw onto the flat of the shaft.

> **Good:** each wheel spins freely by hand with the power off, does not touch the screw heads on the plate, and cannot turn on its shaft.

## Before you switch on

<p align="center"><img src="img/done.png" width="62%"></p>

Connect the motors to the drivers, the IMU to the board and the switch and fuse between the battery and the board, as in [`docs/02-wiring.md`](../02-wiring.md). Then, before the battery is plugged in:

| Check | How |
| --- | --- |
| Nothing rubs | spin each wheel by hand: at least two free turns |
| Nothing is loose | shake the robot: no rattle, the pack does not move |
| No wire near a wheel | motor cables tied to the frame, nothing hangs below the tray |
| Switch is off | then plug in the battery |
| Tether | a string through the two large holes in the top plate, held slack in your hand |

> **Warning.** Never plug or unplug a motor while its driver has power: it destroys the driver. Charge the pack out of the robot, in a LiPo bag, on a balance charger.

Next: [`docs/04-bring-up.md`](../04-bring-up.md), from step 5.

## About this manual

The pictures are drawn from `hardware/cad/pendulo-assembly.step` by the scripts in [`tools/`](tools/); the text lives in `tools/content_a.py` and `tools/content_b.py`. To rebuild everything after a CAD change, run `./build.sh` in this folder.
