/** What this video is about: names, links, thumbnail words, the parts card, the YouTube text. */
import { Project } from "./kit/types";

export const PROJECT: Project = {
  slug: "pendulo",
  name: "Péndulo",
  titleLines: ["Péndulo"],
  kicker: "Full build guide",
  author: "Juan Manuel Young Hoyos",
  handle: "@Youngermaster",
  org: "Project Olivaw",
  repo: "github.com/Project-Olivaw/pendulo",
  links: [
    { what: "Models, manual, firmware, simulator", url: "github.com/Project-Olivaw/pendulo" },
    { what: "The maths, step by step", url: "github.com/Project-Olivaw/pendulo/tree/master/docs/derivations" },
    { what: "Phone app", url: "github.com/Project-Olivaw/olivaw-pilot" },
  ],
  hero: "hero",
  map: "map",
  thumb: { lines: ["2 WHEELS", "NO FALL"], badge: "PID vs LQR" },
  parts: {
    items: [
      ["part-side_plate", "2", "side plates"], ["part-battery_tray", "3", "cross members"], ["part-wheel", "2", "wheels"], ["part-tyre", "2", "TPU tyres"],
      ["part-motor", "2", "NEMA 17"], ["part-board", "1", "ESP32 + 2 TMC2209"], ["part-imu", "1", "MPU-6500"], ["part-battery", "1", "3S LiPo"],
    ],
    footer: "plus a 5 V buck, a switch, a fuse, 30 M3 screws and 22 inserts · full list in the manual",
  },
  youtube: {
    titles: [
      "I derived the maths first, then built a balancing robot (PID vs LQR)",
      "A self-balancing robot on stepper motors: full build guide",
      "Self-balancing robot with ESP32, TMC2209 and Rust: PID, LQR and three tilt filters",
    ],
    about:
      "A two-wheel robot that balances on two stepper motors. The control was derived on paper and simulated before the build: a PID cascade and an LQR on the same robot, and three tilt filters compared on one recording.\nEverything is free and open: models, assembly manual (PDF), derivations, simulator and firmware in Rust.",
    partsLine:
      "Parts: 2 NEMA 17 steppers, 2 TMC2209 drivers, ESP32 DevKit V1, GY-6500 (MPU-6500), 3S LiPo, MP1584EN 5 V buck, 2 x 470 uF, switch, 5 A fuse, M3 screws and heat-set inserts. PETG, PLA+ and TPU.",
    tags: "self balancing robot, inverted pendulum, lqr, pid, kalman filter, esp32, tmc2209, stepper motor, rust embedded, 3d printed robot, robot build",
  },
};
