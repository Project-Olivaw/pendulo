# 01 Parts

The full list, with counts, is [`hardware/bom.md`](../hardware/bom.md). This page is the order to
do things in so that nothing is printed twice.

## Buy

Two NEMA 17 steppers, two TMC2209 modules, two 470 uF capacitors, a fuse holder with a 5 A fuse, a
rocker switch, an XT60 pigtail, two straps, four resistors. Details and what to check on each are
in the BOM.

## Measure, then edit `params.toml`

The CAD is code. Every dimension is in [`hardware/params.toml`](../hardware/params.toml), and the
ones marked `[measure]` are typical values, not readings. With the parts on the bench, measure with
a caliper and correct:

| What | Key | Why it matters |
| --- | --- | --- |
| Motor body length | `motor.body_length_mm` | The motors must clear each other inside the frame |
| Shaft: diameter, length, flat | `motor.shaft_*` | The wheel's D-bore |
| Motor mass | `motor.mass_g` | Two thirds of the robot's mass: it sets the model |
| Battery: three sizes and mass | `battery.*` | The tray and the centre of mass |
| Rocker switch body | `frame.switch_cutout_*` | The cut-out in the top plate |
| Prototype board | `electronics.proto_*` | The clamps on the deck |
| Heat-set insert outer diameter | `fasteners.m3_insert_hole_mm` | Hole is 4.0 mm for a 4.6 mm insert |
| Sense resistor on the TMC2209 | `driver.sense_resistor_mohm` | The current the motor really gets |

Then rebuild everything that depends on them:

```bash
hardware/cad/cad.sh                    # STEP, STL, CAD_REPORT.md, mass.toml
cd sim && uv run pendulo codegen       # gains and constants for the firmware
uv run pendulo report --write          # docs/derivations/numbers.md
```

`cad.sh` stops with a message if two parts now overlap, if a part no longer fits the printer bed, or
if the motors can no longer give the torque the acceleration limit asks for.

## Print

`hardware/cad/stl/` has each part in its print orientation. Materials, orientation and estimated
mass: [`CAD_REPORT.md`](../hardware/cad/CAD_REPORT.md).

1. **`fit_hub` first.** Ten minutes of PETG. Push it on a motor shaft: it must go on by hand with no
   wobble. Too tight or too loose: change `wheel.bore_clearance_mm` and print it again.
2. The two wheels and the two tyres. A tyre is printed 1 mm under the rim's diameter and stretched on.
3. Side plates, tray, deck, top plate, clamps, bumpers.

Settings that matter: PETG and PLA+ at 0.2 mm layers, 4 walls, 30 % infill or more for the side
plates (they carry the motors). TPU slowly (25 mm/s is a safe start).

## Then

[Assembly manual](manual/README.md) for the mechanics, [02 Wiring](02-wiring.md) for the board.
Wire and test the board on the bench **before** it goes into the frame ([04 Bring-up](04-bring-up.md)).
