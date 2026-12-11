# 02 Wiring

![Wiring diagram](../hardware/schematics/wiring.png)

The diagram is generated from `hardware/params.toml` by
[`hardware/schematics/gen_wiring.py`](../hardware/schematics/gen_wiring.py) (also as
[SVG](../hardware/schematics/wiring.svg)). The firmware's pin map is checked against the same file
at compile time. **It was drawn from the design and has not been wired.**

## Connections

| From | To | Note |
| --- | --- | --- |
| Battery + | Switch, then fuse (5 A), then the VM rail | Nothing is connected before the fuse |
| VM rail | VM of both TMC2209 | A 470 uF capacitor across VM and GND **at each driver** |
| VM rail | MP1584EN IN+ | |
| MP1584EN OUT+ (5.0 V) | ESP32 VIN | Set the output with a multimeter first |
| VM rail | 100 kOhm, then D34, then 22 kOhm to GND | The battery measurement: pack voltage / 5.5 |
| ESP32 3V3 | VIO of both drivers, VCC of the IMU | The drivers' logic runs at 3.3 V |
| D25, D26 | STEP, DIR of the left driver | |
| D32, D33 | STEP, DIR of the right driver | |
| D27 | EN of both drivers | Low enables. Add 10 kOhm from EN to 3V3 so they are off during boot |
| TX2 (D17) | 1 kOhm, then PDN_UART of both drivers | One wire for both |
| RX2 (D16) | PDN_UART of both drivers | Directly |
| D21, D22 | SDA, SCL of the IMU | The module has its own pull-ups |
| Left driver MS1, MS2 | GND, GND | UART address 0 |
| Right driver MS1, MS2 | 3V3, GND | UART address 1 |
| Each driver A1, A2 / B1, B2 | One motor coil each | Find the pairs with a multimeter: a coil reads a few ohms |
| Every GND | Together | Battery -, buck IN- and OUT-, ESP32, drivers, IMU |

Pin names on TMC2209 modules differ between makers (PDN, UART, PDN_UART; A1/A2 or OA1/OA2). Match
the function, and check the maker's pin drawing for your module: this table was not checked against
a physical board.

## The order to solder in

1. Female headers for the ESP32, both drivers and the buck, on the prototype board. Layout: ESP32
   along the left edge with its USB port at the board's edge, drivers on the right, buck at the
   front (the positions are in `params.toml`, `[electronics]`, and in the manual's pictures).
2. Ground and 3V3 wires.
3. The buck alone: battery, switch, fuse, buck. **Set it to 5.0 V** before anything is plugged in.
4. The signal wires, the two resistors, the divider, the capacitors (mind their polarity).
5. Leave the modules out of their headers until the checks below pass.

## Before the first power

With no module in its header, the battery connected and the switch on:

- [ ] VM rail reads the pack voltage (11 to 13 V).
- [ ] The ESP32 header's VIN pin reads 5.0 V, its 3V3 pin reads 0 V (nothing is feeding it).
- [ ] Each driver header's VM pin reads the pack voltage and its VIO pin 0 V.
- [ ] D34's pin reads the pack voltage / 5.5: between 2.0 and 2.4 V. **Over 3.3 V here would damage the ESP32.**
- [ ] No continuity between VM and GND, 5 V and GND, 3V3 and GND (switch off, battery out).

Switch off. Plug in the ESP32 only and go to [03 Flash](03-flash.md).

**Never plug or unplug a motor while its driver has power.** It destroys the driver.
