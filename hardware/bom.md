# Bill of materials

The robot has not been built. "Owned" and "in transit" come from the Olivaw hardware pool; the rest
has to be bought. Every size marked `[measure]` in `params.toml` is a typical value for the part,
to be replaced by a caliper reading when the part is on the bench.

## Owned

| Part | Qty | Notes |
| --- | --- | --- |
| ESP32 DevKit V1 (ESP32-WROOM-32D, 30 pin) | 1 | The controller. Classic ESP32: Bluetooth LE, two cores, FPU |
| GY-6500 module (MPU-6500) | 1 | Gyro and accelerometer over I2C, address 0x68 |
| Prototype board, double sided, about 70 x 90 mm | 1 | Carries the ESP32, both drivers and the buck. `[measure]`: the kit has several sizes |
| Pin headers, 2.54 mm, female | about 80 pins | So that no module is soldered down |
| Hook-up wire, heat shrink, solder | | |
| M3 x 8 screws | 16 | See "Fasteners" |
| M3 x 10 screws | 14 | |
| M3 heat-set inserts, about 5.7 mm long | 22 | `[measure]` the outer diameter: the holes are 4.0 mm |
| M3 washers | 4 | |
| M2 x 4 self-tapping screws | 2 | For the IMU. Double-sided tape works too |
| Filament: PETG black, PLA+ orange, TPU 95A black | 182 g, 49 g, 75 g | Estimates from `CAD_REPORT.md` |
| USB logic analyser | 1 | For the step pulse test, not for the robot |

## In transit

| Part | Qty | Notes |
| --- | --- | --- |
| LiPo 3S 2200 mAh, XT60 (OVONIC, LiHV) | 1 | 13.05 V full, 11.4 V nominal. The tray is sized for 106 x 35 x 26 mm `[measure]` |
| MP1584EN buck module | 1 | Pack voltage down to 5 V for the ESP32. Set it to 5.0 V with a multimeter **before** connecting the ESP32 |

## To print

Nine parts, twelve prints. Print the `fit_hub` test piece first: it checks the D-bore on the real
shaft before two wheels are printed. Orientation and estimated mass are in
[`cad/CAD_REPORT.md`](cad/CAD_REPORT.md).

| Part | Qty | Material | Notes |
| --- | --- | --- | --- |
| `fit_hub` | 1 | PETG | Test piece for the shaft fit. Not part of the robot |
| `side_plate` | 2 | PETG | Motor mount and frame side |
| `battery_tray` | 1 | PETG | Lower cross member, flat on top so the pack slides out; the IMU screws under it |
| `deck` | 1 | PETG | Middle cross member; carries the board |
| `top_plate` | 1 | PLA+ | Top cross member, with the switch cut-out |
| `board_clamp` | 2 | PLA+ | Hold the prototype board on the deck |
| `bumper` | 2 | TPU | On the top plate, front and back: what the robot lands on |
| `wheel` | 2 | PETG | D-bore hub and rim in one piece |
| `tyre` | 2 | TPU | Printed 1 mm under size, stretched over the rim |

## To buy

No part number is given on purpose: these are generic parts and listings change. Prices are not
quoted because none was checked.

| Part | Qty | Why, and what to check |
| --- | --- | --- |
| NEMA 17 stepper, 34 to 40 mm body, 1.5 to 2 A, 5 mm D-shaft | 2 | The actuators. Holding torque 0.40 N m or more. The model assumes 280 g each `[measure]` |
| TMC2209 driver module (step-stick) with UART pin | 2 | Current and microstepping are set over UART. Read the sense resistor value printed on the board `[measure]` (110 mOhm assumed) |
| Electrolytic capacitor 470 uF, 25 V or more | 2 | One across VM and GND at each driver. A driver without it can be destroyed by the supply spike |
| Fuse holder with 5 A blade fuse | 1 | Between the battery and everything else |
| Rocker switch, snap-in, 13 x 20 mm cut-out, 6 A or more | 1 | `[measure]` the body before printing `top_plate` |
| XT60 female pigtail | 1 | To the battery |
| Hook-and-loop strap, 20 mm wide, about 250 mm | 2 | Hold the battery on the tray |
| Resistors: 10 kOhm, 1 kOhm, 100 kOhm, 22 kOhm | 1 each | EN pull-up, UART series resistor, battery divider |
| 3S LiPo cell alarm | 1 | A second, independent warning for a low cell |
| LiPo-safe charging bag and a balance charger | 1 | If not already on the bench |

Planned, not needed for the first build:

| Part | Qty | Why |
| --- | --- | --- |
| AS5600 magnetic encoder with magnet | 1 | Ground truth for the tilt filters on a pivot rig ([derivation 04](../docs/derivations/04-tilt-filters.md)) |
| ICM-42688-P module | 1 | The IMU the roadmap names. The firmware supports the MPU-6500 only |

## Fasteners

| Fastener | Qty | Where |
| --- | --- | --- |
| M3 x 8 | 8 | Motors to the side plates (four each), into the motor's own thread |
| M3 x 8 | 4 | Board clamps to the deck |
| M3 x 8, with washer | 4 | Bumpers to the top plate |
| M3 x 10 | 12 | Side plates to the three cross members (two per joint) |
| M3 x 10 | 2 | Wheel set screws, onto the flat of the shaft |
| M3 heat-set insert | 12 | Ends of the three cross members |
| M3 heat-set insert | 4 | Deck, for the board clamps |
| M3 heat-set insert | 4 | Top plate, for the bumpers |
| M3 heat-set insert | 2 | Wheel hubs, radial |
| M2 x 4 self-tapping | 2 | IMU under the battery tray |
