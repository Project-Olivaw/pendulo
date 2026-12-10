# 05 Steps

The controller's output is an acceleration. A stepper driver wants pulses. This page is the path
between the two, the limit that keeps the model honest, and the two TMC2209 calculations the
firmware does.

## From acceleration to a step rate

Each control period the firmware integrates the commanded acceleration into a wheel speed, inside
two limits:

$$v_w \leftarrow \operatorname{clamp}\big(v_w + \operatorname{clamp}(u,\ \pm a_{max})\,\Delta t,\ \pm v_{max}\big) \tag{1}$$

$v_w$ is the rim speed of the wheels relative to the body. Turning adds and subtracts a difference:
$v_{L,R} = v_w \mp \dot\gamma\,T/2$ for a yaw rate $\dot\gamma$ and track $T$. A stepper is a speed
source, so yaw needs no controller of its own.

One microstep moves the rim by a fixed distance, so speed is a pulse rate:

$$k = \frac{N_{full}\,N_{micro}}{2\pi r} \quad [\text{microsteps/m}], \qquad f = k\,v \tag{2}$$

**Worked numbers.** 200 full steps, 8 microsteps, wheel diameter 90 mm:
$k = 1600 / (\pi \cdot 0.09) = 5658.84$ microsteps/m. One microstep is 0.177 mm of floor. At
$v_{max} = 1.2$ m/s, $f = 6790.6$ Hz, 255 rpm, and 27 pulses in each 4 ms period.

## Pulses without lost steps

Sending "round($f\,\Delta t$) pulses per period" loses the fraction every period: at 10.4 pulses per
period that is 4 % of the distance, silently. The firmware keeps the fraction.

All in integers: a rate in millihertz times a time in nanoseconds is a phase in units of
$10^{-12}$ microstep. Call $S = 10^{12}$ one whole microstep. The planner keeps a phase
$\phi \in [0, S)$ between periods. For a period of $t$ ns at rate $f$ (mHz, forward):

$$\text{total} = \phi + f\,t, \qquad n = \lfloor \text{total} / S \rfloor, \qquad \phi \leftarrow \text{total} - nS \tag{3}$$

$n$ pulses are sent. The first is due when the phase reaches $S$ and the rest follow one period of
the rate apart:

$$t_{first} = \left\lfloor \frac{S - \phi}{f} \right\rfloor, \qquad t_{period} = \left\lfloor \frac{S}{f} \right\rfloor \tag{4}$$

Backwards is the mirror image with the floor taken towards $-\infty$, so that the grid of step
positions is the same in both directions and reversing does not gain or lose a step. Over any run
the number of pulses equals the integral of the rate to within one microstep: a test checks it
against random speed profiles.

**Worked number.** $f = 2\,600\,000$ mHz, $t = 4\,000\,000$ ns: $f\,t = 10.4\,S$,
$t_{period} = 384\,615$ ns. Five periods from $\phi = 0$:

| Period | Pulses | First pulse at (ns) |
| --- | --- | --- |
| 1 | 10 | 384 615 |
| 2 | 10 | 230 769 |
| 3 | 11 | 76 923 |
| 4 | 10 | 307 692 |
| 5 | 11 | 153 846 |

52 pulses in 20 ms: exactly 2600 per second.

The pulses themselves come from the ESP32's RMT peripheral, which plays a list of (level, duration)
pairs with 1 µs resolution and no CPU in between. What is **not** guaranteed by this design is the
join between two periods: the next list starts when the control task runs again. The roadmap's test
for this part (jitter under 5 µs on a logic analyser, ten minutes at full speed with a mark on the
wheel) has not been run.

## The acceleration limit

The model of [01](01-model.md) assumes the wheel does what the step count says. That holds while
the motor has the torque. Pushing the whole robot at the limit takes, per motor, to first order

$$\tau = \frac{r\,M\,a_{max}}{2} \tag{5}$$

and a stepper has less torque at speed than its holding torque. The budget assumes

$$\tau_{avail} = \tau_{hold} \cdot d \cdot \min\!\left(1,\ \frac{\sqrt2\,I_{rms}}{I_{rated}}\right) \tag{6}$$

with a derating $d$ for speed. The $\sqrt2$: the TMC2209's current setting is RMS, a motor's rating
is the per-phase peak.

**Worked number.** Example robot, $a_{max} = 5$ m/s²:
$\tau = 0.045 \cdot 1.174074 \cdot 5 / 2 = 0.1321$ N m. With $\tau_{hold} = 0.40$ N m, $d = 0.5$,
$I_{rms} = 1.0$ A, $I_{rated} = 1.5$ A: $\tau_{avail} = 0.40 \cdot 0.5 \cdot 0.943 = 0.189$ N m.
Margin 1.43.

$d = 0.5$ is an assumption, not a measurement, and so is $\tau_{hold}$: no motor has been bought.
`build.py` recomputes the budget for the real mass estimate and fails if it does not close
(`hardware/cad/CAD_REPORT.md`). The simulator also reports the largest torque each scenario asked
for. On the robot the measurement is the roadmap's: a mark on the wheel, and steps counted against it.

## TMC2209 current setting

The driver regulates the coil current to a fraction of a full-scale voltage across the sense
resistor. From the datasheet's formula, with CS from 0 to 31:

$$I_{rms} = \frac{CS + 1}{32}\cdot\frac{V_{fs}}{R_{sense} + 20\ \text{m}\Omega}\cdot\frac{1}{\sqrt2},
\qquad V_{fs} = 0.325\ \text{V}\ (\text{vsense} = 0)\ \text{or}\ 0.180\ \text{V}\ (\text{vsense} = 1) \tag{7}$$

Solved for the setting: $CS = \operatorname{round}\big(32\sqrt2\,I_{rms}\,(R_{sense} + 0.02)/V_{fs}\big) - 1$.
If that is under 16 with the coarse range, the fine range (vsense = 1) is used instead, for
resolution.

**Worked number.** $I_{rms} = 1.0$ A, $R_{sense} = 0.11\ \Omega$:
$32 \cdot 1.41421 \cdot 1.0 \cdot 0.13 / 0.325 = 18.10$, so $CS = 17$, vsense = 0, and the current
really set is $18/32 \cdot 0.325/0.13/1.41421 = 0.994$ A. The hold current, 0.6 A, in the same range:
$CS = 10$, 0.608 A.

## TMC2209 UART datagram and CRC

A write is eight bytes: sync `0x05`, driver address, register with bit 7 set, four data bytes most
significant first, CRC. The CRC is 8 bits, polynomial $x^8 + x^2 + x + 1$ (`0x07`), start value 0,
and each byte is fed **least significant bit first**:

```text
for each byte, for bit = 0..7:
    feedback = (crc >> 7) xor ((byte >> bit) and 1)
    crc = (crc << 1) and 0xFF
    if feedback: crc = crc xor 0x07
```

**Worked number.** Writing GCONF (register `0x00`) on driver 0 with the value this robot uses,
`0x000001C4` (SpreadCycle, PDN_UART pin as UART, microsteps from the register, step filter):

```text
05 00 80 00 00 01 C4 | CRC
```

The CRC after the first byte is `0x69`, after two `0x18`, after three `0x4F`, and after all seven
`0x16`. The datagram is `05 00 80 00 00 01 C4 16`.

The sim (`tmc.py`) and the firmware (`olivaw-tmc2209`) implement this separately and are compared
through `fixtures/tmc2209.json`. The register layout was checked against the open-source
`TMCStepper` library (see [papers](../papers/README.md)). **Neither was checked against a real
driver.** After every write the firmware reads the driver's write counter (IFCNT) and expects it to
have gone up by one: that is the first thing bring-up will prove or disprove.
