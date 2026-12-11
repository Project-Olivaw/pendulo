# 04 Bring-up

One subsystem at a time, each with a check that passes before the next is powered. Nothing on this
page has been done: it is the plan, written from the design. Write down what happens at each step.
The differences from this page are the post-mortem.

Do steps 1 to 5 with the board on the bench, before it goes into the frame.

## 1. The ESP32 alone

USB only. Flash ([03](03-flash.md)). The LED blinks once a second. `status` answers.

## 2. The IMU

Plug in the IMU. The log says `imu: WHO_AM_I 0x70 at 0x68`. Type `status` with the module lying flat
in the position it has in the robot (chip side down): all three tilts are near 0. Tilt it the way
the robot leans **forward**: the tilts go **positive**. If they go negative, or do not move, the
axes in `params.toml` (`[imu]`, `forward_axis`, `up_axis`) do not match how your module is mounted.

Leave it still: after 5 s, the three estimates agree to a few thousandths of a radian.

## 3. Power and the battery reading

Battery in, switch on, still no drivers. `status` shows the pack voltage. Compare with a multimeter
on the pack: within 5 % is what an uncalibrated ESP32 ADC gives. If it is worse, the divider
resistors are not what `params.toml` says.

## 4. The drivers, no motors

Switch off. Plug in both drivers. Switch on. Within a second the log says:

```text
tmc left (address 0): configured
tmc right (address 1): configured
```

This is the first real test of the UART code: it has only ever talked to a simulator. If a driver
does not answer, see [07](07-troubleshooting.md). "configured" means the driver counted every write
(its IFCNT register went up by exactly five).

## 5. The motors, in the air

Switch off. Connect both motors. Switch on. The motors are still free: the drivers are disabled
until the robot balances.

There is no "spin the motor" command on purpose. The first motion is the sign test: hold the board
(or the assembled robot with its **wheels off the ground**) upright and still, type `arm`, and wait
for the LED to go solid. Then lean it forward a little.

- [ ] Both wheels turn **forward**, the way that would bring the wheels back under the body.
- [ ] Lean back: both turn backward.
- [ ] `stop`: the motors go free at once.

A wheel that turns the wrong way: flip `left_direction` or `right_direction` in `params.toml`,
regenerate, flash. Do not swap wires with the power on.

With the wheels in the air nothing closes the loop, so the wheels speed up to the limit and after
0.4 s the firmware stops with `fault: speed limit reached and held`. That is the saturation rule
working.

## 6. Step pulses (the roadmap's test)

Logic analyser on D25 and D32. The roadmap asks for pulse jitter under 5 us and no lost steps in ten
minutes at full speed. This design plays each control period's pulses from the RMT peripheral; the
pauses **between** periods depend on the control task waking on time, and have not been measured.
Mark a wheel, drive a known number of steps, check the mark.

## 7. First balance

Assemble ([manual](manual/README.md)). Tether from the top plate. Clear floor.

1. Robot upright, held with two fingers, wheels on the floor. `lqr`, then `arm`.
2. Hold it still and upright. After half a second inside 5 degrees the LED goes solid and the wheels
   hold.
3. Let go, slowly.

The simulator says it stands and holds its position within a few millimetres. Expect less: the mass
numbers are estimates. If it oscillates or runs away, `stop`, and go to [06 Tune](06-tune.md): the
model is corrected by measurement, not the gains by feel.

## 8. The phone

Open `olivaw-pilot`. In its settings, set the device name to `PENDULO`. Connect.

- The app's **Clear** arms the robot. Its **stop** stops it.
- The sticks drive: both forward is forward at up to 0.5 m/s, a difference turns.
- Walk away until the link drops, or close the app: the robot must stop driving and keep balancing
  where it is.
