# CLAUDE.md: pendulo

> A two-wheel self-balancing robot (ESP32 DevKit V1, 2 NEMA 17 + TMC2209, MPU-6500), Olivaw
> roadmap project P1. Public repository; guide in `docs/`. **Designed and simulated, not built:**
> never write "verified", "tested on the robot" or a measured number until there is one.

## The contract (read before changing anything that crosses a language boundary)

- `hardware/params.toml` is the single source of truth. The CAD reads it and writes
  `hardware/cad/mass.toml`; the simulator reads both, computes the gains and writes
  `firmware/pendulo-params/src/generated.rs`, `fixtures/*.json` and `docs/derivations/numbers.md`.
  Never edit a generated file. After a parameter change:
  `hardware/cad/cad.sh && cd sim && uv run pendulo codegen && uv run pendulo report --write`.
- The maths exists twice: Python (`sim/src/pendulo_sim/`) and Rust (`firmware/olivaw-*`,
  `pendulo-stepper`). `fixtures/` pins them together. Change both, regenerate, run both test suites.
- A derivation in `docs/derivations/` comes before code. Its worked numbers are asserted by the
  tests of both languages. If there is no derivation, there is no code.
- The phone link is `olivaw-pilot`'s wire format, reimplemented in `pendulo-link` and pinned by tests.
- `[measure]` in `params.toml` marks a value that was not measured. Remove the mark only with a
  caliper or a scale in hand.

## Rules

- Firmware: logic in host-tested `no_std` crates; `pendulo-board` and `pendulo-fw` only own
  hardware. `#![forbid(unsafe_code)]` in libraries. No unwrap, expect or panic outside tests. Units
  in names (`_rad`, `_m_s2`, `_mv`). The esp-* crates are pinned as one set (see `firmware/README.md`).
- Safety contract `firmware/pendulo-core/tests/safety.rs`: never weaken it.
- Sim: uv, Python 3.12, ruff, pytest.
- Files around 300 lines: split instead of growing. English. No emojis. They/them for people.
- Never invent a link, a paper, a part number or a measurement.
- Files whose first line says "Olivaw makerkit file" are not edited here.
- Video: `pnpm verify`; never run `./render.sh` from an agent session.
- `./scripts/verify.sh` green before anything is called done. It never needs hardware.
- Commits as the repository owner, branch `master`, no AI attribution.

## Commands

```sh
./scripts/verify.sh                          # everything (FAST=1 skips the CAD and the ESP32 build)
hardware/cad/cad.sh                          # STEP, STL, CAD_REPORT.md, mass.toml
cd sim && uv run pendulo report              # model, gains, predictions
cd firmware && cargo test && cargo clippy --all-targets -- -D warnings
cd firmware/pendulo-fw && . ~/export-esp.sh && cargo build --release
cd docs/manual && LATEX_IMAGE=cv-latex-es ./build.sh
cd video && pnpm verify && pnpm docs
```
