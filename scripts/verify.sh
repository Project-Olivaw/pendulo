#!/usr/bin/env bash
# The single gate: everything that can be checked without a robot.
#   ./scripts/verify.sh            # all
#   FAST=1 ./scripts/verify.sh     # skip the CAD rebuild and the ESP32 build
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
step() { printf '\n==> %s\n' "$*"; }

step "sim: generated files are current (codegen, fixtures, numbers.md)"
(cd "$ROOT/sim" && uv run pendulo codegen >/dev/null && uv run pendulo report --write >/dev/null)
if ! git -C "$ROOT" diff --quiet -- firmware/pendulo-params/src/generated.rs fixtures docs/derivations/numbers.md; then
  echo "generated files changed: commit them, they are part of the contract"
  git -C "$ROOT" diff --stat -- firmware/pendulo-params/src/generated.rs fixtures docs/derivations/numbers.md
  exit 1
fi

step "sim: ruff + pytest"
(cd "$ROOT/sim" && uv run ruff check src tests && uv run pytest -q)

step "firmware host crates: fmt + clippy + test"
(cd "$ROOT/firmware" && cargo fmt --all --check && cargo clippy -q --all-targets -- -D warnings && cargo test -q 2>&1 | grep -E "^test result|FAILED|panicked|error" )

if [ -z "${FAST:-}" ] && [ -f "$HOME/export-esp.sh" ]; then
  step "firmware: ESP32 build + fmt + clippy (built, not flashed)"
  # shellcheck disable=SC1091
  (. "$HOME/export-esp.sh" \
    && cd "$ROOT/firmware/pendulo-board" && cargo fmt --check \
    && cd "$ROOT/firmware/pendulo-fw" && cargo fmt --check \
    && cargo build --release -q && cargo clippy --release -q -- -D warnings)
  SZ=$(find "$HOME/.rustup/toolchains/esp" -name xtensa-esp32-elf-size 2>/dev/null | head -1)
  [ -n "$SZ" ] && "$SZ" "$ROOT/firmware/target-xtensa/xtensa-esp32-none-elf/release/pendulo-fw"
else
  echo "(ESP32 build skipped)"
fi

if [ -z "${FAST:-}" ]; then
  step "cad: rebuild, interference, printer bed, torque budget"
  "$ROOT/hardware/cad/cad.sh" | tail -4
  # A STEP file carries the time it was written. Put back the ones where nothing else changed,
  # and fail if the geometry did: then the committed CAD is stale.
  for f in $(git -C "$ROOT" diff --name-only -- hardware/cad | grep '\.step$' || true); do
    git -C "$ROOT" diff --quiet -I'^FILE_NAME' -- "$f" && git -C "$ROOT" checkout -q -- "$f"
  done
  if ! git -C "$ROOT" diff --quiet -- hardware/cad; then
    echo "the CAD outputs changed: commit them"; git -C "$ROOT" diff --stat -- hardware/cad; exit 1
  fi
else
  echo "(CAD rebuild skipped)"
fi

step "docs: links between files resolve"
python3 "$ROOT/scripts/check_links.py"

if [ -d "$ROOT/video/node_modules" ]; then
  step "video: pnpm verify"
  (cd "$ROOT/video" && pnpm verify)
else
  echo "(video skipped: cd video && pnpm install)"
fi

step "all green"
