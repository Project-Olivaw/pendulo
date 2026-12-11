/** The robot from the side, drawn in code: a wheel on the ground and a body that leans. */
import React from "react";

import { C, FONT } from "../kit/theme";

/**
 * An illustration of a push and a recovery, not a simulation: a damped swing. The wheel first
 * rolls back a little, then drives under the fall, which is what the real controller does.
 * Returns the lean in degrees and the wheel position in pixels, `u` seconds after the push.
 */
export const pushed = (u: number): { lean: number; x: number } => {
  if (u <= 0) return { lean: 0, x: 0 };
  const e = Math.exp(-1.7 * u);
  return { lean: 16 * e * Math.sin(5.2 * u), x: 150 * (1 - e * (Math.cos(2.6 * u) + 0.65 * Math.sin(2.6 * u))) - 60 * e * Math.sin(5.2 * u) };
};

export const Robot: React.FC<{ lean: number; x: number; k?: number; arrow?: number; label?: boolean }> = ({ lean, x, k = 1, arrow = 0, label = false }) => {
  const r = 90 * k;
  const w = 150 * k;
  const h = 260 * k;
  return (
    <g transform={`translate(${x} 0)`}>
      <g transform={`rotate(${lean} 0 ${-r})`}>
        <rect x={-w / 2} y={-r - h + 46 * k} width={w} height={h} rx={18 * k} fill={C.slate} stroke={C.ink} strokeWidth={5} />
        <rect x={-w / 2 - 10 * k} y={-r - h + 34 * k} width={w + 20 * k} height={26 * k} rx={10 * k} fill={C.orange} stroke={C.ink} strokeWidth={5} />
        <rect x={-46 * k} y={-r - 96 * k} width={92 * k} height={44 * k} rx={8 * k} fill={C.yellow} stroke={C.ink} strokeWidth={4} />
        <line x1={0} y1={-r} x2={0} y2={-r - h - 40 * k} stroke={C.red} strokeWidth={5} strokeDasharray="14 12" />
        {label && (
          <text x={26 * k} y={-r - h - 10 * k} fontFamily={FONT} fontSize={40} fontWeight={700} fill={C.red}>
            tilt
          </text>
        )}
      </g>
      <line x1={0} y1={-r} x2={0} y2={-r - h - 40 * k} stroke={C.gray} strokeWidth={4} />
      <circle cx={0} cy={-r} r={r} fill={C.ink} />
      <circle cx={0} cy={-r} r={r - 20 * k} fill={C.gray} stroke={C.ink} strokeWidth={4} />
      <g transform={`rotate(${(x / r) * 57.3} 0 ${-r})`}>
        {[0, 72, 144, 216, 288].map((a) => (
          <circle key={a} cx={Math.cos((a * Math.PI) / 180) * r * 0.48} cy={-r + Math.sin((a * Math.PI) / 180) * r * 0.48} r={13 * k} fill={C.mist} />
        ))}
      </g>
      {Math.abs(arrow) > 0.05 && (
        <g transform={`translate(0 ${34 * k})`} opacity={Math.min(1, Math.abs(arrow))}>
          <line x1={-70 * Math.sign(arrow)} y1={0} x2={70 * Math.sign(arrow)} y2={0} stroke={C.blue} strokeWidth={12} strokeLinecap="round" />
          <polygon points={`${110 * Math.sign(arrow)},0 ${62 * Math.sign(arrow)},-22 ${62 * Math.sign(arrow)},22`} fill={C.blue} />
        </g>
      )}
    </g>
  );
};
