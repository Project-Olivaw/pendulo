# Storyboard: Péndulo, full build

One 16:9 YouTube video, 1920 x 1080 at 30 fps, about 5 to 7 minutes once the footage is in.
The data is `src/timeline.ts`; this page is the idea behind it.

**No footage exists.** The robot has not been built, so every slot renders as a placeholder that
says what to film. The explainer is drawn in code and labels its curves as a sketch.

## Concept

**"2 wheels, no fall. PID vs LQR."** A robot that is always falling and stays up because it does
the maths in time. The video shows it take a push in the first 12 seconds, explains the idea in
24, builds it in the same steps as the manual, and ends on the honest part: what was predicted
before the build, next to what the robot does.

- **Voice:** short lines in English, one idea each. Hands and parts do the rest. Lines are in
  `SHOTLIST.md`.
- **Look:** the assembly manual, moving. White and pale grey grounds, blue for structure, orange
  for the PID, blue for the LQR, in every figure.
- **Rule:** a number on screen is either measured on the robot or labelled as predicted. Never
  a sketch that looks like data.

## Reads

| When | Segment | The viewer must understand |
| --- | --- | --- |
| 0:00 | Hook (footage) | It takes a push and stays up. I want to know how |
| 0:12 | Title card | What this is and who made it |
| 0:17 | How it balances (code) | It falls on its own; the wheels drive under the fall; a loop does it 250 times a second; two controllers are compared |
| 0:41 | Parts (code) + printing (footage) | Mostly printed, common bought parts |
| 1:03 | T Fit test | Test the shaft fit before printing wheels |
| 1:13 | A Inserts | Set every insert before building |
| 1:37 | B Wheels | The tyre is printed small and stretched on |
| 1:51 | C Deck + wiring card | One board carries everything; six signal wires |
| 2:29 | D Frame | Motors on plates, sensor low, three cross members, bumpers |
| 3:23 | E Finish | Battery, straps, wheels |
| 3:57 | First balance (footage) | The sign test in the air, then it stands on a tether |
| 4:23 | PID vs LQR (footage) | The same push with each controller; prediction against measurement |
| 4:51 | End card | Where to get everything |

Times are with every slot at its placeholder length; `pnpm docs` rewrites the real ones into
`SHOTLIST.md` and `YOUTUBE.md`.

## On-screen assets (all drawn in code)

| Asset | Where | File |
| --- | --- | --- |
| Step badge, "you need" chips, manual picture | every build step | `src/kit/overlays.tsx` |
| The robot from the side, leaning and driving | How it balances | `src/scenes/Robot.tsx` |
| The loop and the two-controller sketch | How it balances | `src/scenes/HowItBalances.tsx` |
| Wiring pairs | after C2 | `pairs` card in `src/timeline.ts` |

## Filming notes

- Camera above the table looking down for build steps, on a plain light surface.
- Keep the top-left and both bottom corners free of anything important: overlays sit there.
- One step per clip. Start recording, wait a second, do the step once, slowly, wait a second.
- Balance and push shots: side on, low, the whole robot and a metre of floor in frame, tether
  visible and slack. The same framing for `pid` and `lqr` so the two can be cut together.
- `compare` is a screen recording of the measured log over the simulator's curve. Replace the
  sketch in `HowItBalances.tsx` with the measured curves at the same time.
