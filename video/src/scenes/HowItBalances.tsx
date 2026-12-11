/** The explainer, drawn in code: the fall, the loop, the two controllers. 24 s. Nothing here is footage. */
import React from "react";
import { AbsoluteFill } from "remotion";

import { presence, rise, seg, spring, useT } from "../kit/motion";
import { C, FONT, H, SAFE, W } from "../kit/theme";
import { Robot, pushed } from "./Robot";

const Headline: React.FC<{ t: number; from: number; to: number; top: string; bottom: string; accent: string }> = ({ t, from, to, top, bottom, accent }) => (
  <div style={{ position: "absolute", left: SAFE.x, top: 250, width: 860, fontFamily: FONT, color: C.ink }}>
    <div style={{ fontSize: 88, fontWeight: 900, lineHeight: 1.04, ...rise(t, from, to) }}>{top}</div>
    <div style={{ fontSize: 88, fontWeight: 900, lineHeight: 1.04, color: accent, ...rise(t, from + 0.35, to) }}>{bottom}</div>
  </div>
);

const Note: React.FC<{ t: number; from: number; to: number; text: string }> = ({ t, from, to, text }) => (
  <div style={{ position: "absolute", left: SAFE.x, top: 520, width: 780, fontFamily: FONT, fontSize: 40, fontWeight: 600, lineHeight: 1.25, color: C.muted, ...rise(t, from, to) }}>{text}</div>
);

const GROUND = 860;

const Ground: React.FC = () => <line x1={980} y1={GROUND} x2={1860} y2={GROUND} stroke={C.gray} strokeWidth={6} strokeLinecap="round" />;

const STEPS: [title: string, sub: string, color: string][] = [
  ["Measure", "gyro + accelerometer", C.green],
  ["Estimate", "tilt, from a filter", C.orange],
  ["Decide", "wheel acceleration", C.blue],
  ["Step", "pulses to the motors", C.red],
];

/** One trace of the comparison: a decaying response, slower or faster. Illustrative, not data. */
const trace = (fast: boolean, p: number): string => {
  const pts: string[] = [];
  for (let i = 0; i <= 120 * p; i++) {
    const u = i / 120;
    const y = fast ? Math.exp(-7 * u) * Math.cos(9 * u) : Math.exp(-3.2 * u) * Math.cos(13 * u);
    pts.push(`${(u * 760).toFixed(1)},${(-y * 150).toFixed(1)}`);
  }
  return pts.join(" ");
};

export const HowItBalances: React.FC = () => {
  const t = useT();
  const a = presence(t, 0, 8.5);
  const b = presence(t, 8.5, 16);
  const c = presence(t, 16, 24.5);
  // 1: lean without control until 2.4 s, then the same push with the wheels driving
  const free = Math.min(34, 2.2 * (Math.exp(1.35 * Math.max(0, t - 0.6)) - 1));
  const ctl = pushed((t - 3.4) % 5);
  const first = t < 3.2;
  return (
    <AbsoluteFill style={{ background: C.mist }}>
      <svg width={W} height={H} style={{ position: "absolute", opacity: a }}>
        <Ground />
        <g transform={`translate(1380 ${GROUND})`}>
          {first ? <Robot lean={free} x={0} k={1.55} label /> : <Robot lean={ctl.lean} x={ctl.x} k={1.55} arrow={ctl.lean / 5} label />}
        </g>
      </svg>
      <Headline t={t} from={0.3} to={3.2} top="It always falls." bottom="That is the point." accent={C.red} />
      <Headline t={t} from={3.4} to={8.5} top="So the wheels" bottom="drive under the fall" accent={C.blue} />
      <Note t={t} from={4.4} to={8.5} text="Lean forward, drive forward. The wheels end up back under the body." />

      <div style={{ position: "absolute", inset: 0, opacity: b, fontFamily: FONT }}>
        <div style={{ position: "absolute", left: SAFE.x, right: SAFE.x, top: 470, display: "flex", gap: 34 }}>
          {STEPS.map(([title, sub, color], i) => {
            const on = Math.floor(Math.max(0, t - 9.6) * 2.5) % 4 === i && t > 9.6;
            return (
              <div key={title} style={{ flex: 1, background: C.paper, border: `6px solid ${on ? color : C.gray}`, borderRadius: 26, padding: "34px 30px", transform: `scale(${0.9 + 0.1 * spring(t, 8.8 + i * 0.2)})`, boxShadow: on ? `0 0 0 10px ${color}33` : "none" }}>
                <div style={{ fontSize: 30, fontWeight: 700, color }}>{i + 1}</div>
                <div style={{ fontSize: 62, fontWeight: 900, color: C.ink, lineHeight: 1.1 }}>{title}</div>
                <div style={{ fontSize: 34, fontWeight: 600, color: C.muted, marginTop: 10 }}>{sub}</div>
              </div>
            );
          })}
        </div>
        <div style={{ position: "absolute", left: SAFE.x, top: 800, fontSize: 40, fontWeight: 600, color: C.muted, ...rise(t, 10.2, 16) }}>
          Stepper motors take a speed, not a torque: the controller commands how fast the wheels speed up.
        </div>
      </div>
      <div style={{ position: "absolute", left: SAFE.x, top: 200, fontFamily: FONT, color: C.ink, opacity: b }}>
        <div style={{ fontSize: 88, fontWeight: 900, lineHeight: 1.04, ...rise(t, 8.7, 16) }}>
          250 times <span style={{ color: C.blue }}>a second</span>
        </div>
      </div>

      <svg width={W} height={H} style={{ position: "absolute", opacity: c, fontFamily: FONT }}>
        <g transform="translate(1040 560)">
          <line x1={0} y1={0} x2={780} y2={0} stroke={C.gray} strokeWidth={4} />
          <line x1={0} y1={-190} x2={0} y2={190} stroke={C.gray} strokeWidth={4} />
          <polyline points={trace(false, seg(t, 17.2, 20))} fill="none" stroke={C.orange} strokeWidth={9} strokeLinejoin="round" strokeLinecap="round" />
          <polyline points={trace(true, seg(t, 19, 21.8))} fill="none" stroke={C.blue} strokeWidth={9} strokeLinejoin="round" strokeLinecap="round" />
          <text x={-20} y={-210} fontSize={36} fontWeight={700} fill={C.muted}>tilt after a push</text>
          <text x={520} y={-175} fontSize={44} fontWeight={900} fill={C.orange} opacity={seg(t, 17.6, 18.2)}>PID cascade</text>
          <text x={520} y={-118} fontSize={44} fontWeight={900} fill={C.blue} opacity={seg(t, 19.4, 20)}>LQR</text>
          <text x={0} y={250} fontSize={32} fontWeight={600} fill={C.muted}>A sketch. The measured curves replace it after the build.</text>
        </g>
      </svg>
      <Headline t={t} from={16.2} to={24.5} top="Two controllers," bottom="one robot" accent={C.orange} />
      <Note t={t} from={17.2} to={24.5} text="Both are derived on paper first, simulated, then compared on the same floor." />
    </AbsoluteFill>
  );
};
