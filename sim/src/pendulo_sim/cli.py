"""pendulo: report, codegen, plots. Run with `uv run pendulo <command>`."""

from __future__ import annotations

import argparse
import sys

from . import design, fixtures, report, rustgen


def main() -> None:
    ap = argparse.ArgumentParser(prog="pendulo", description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    rep = sub.add_parser("report", help="the model, the gains and the simulator's predictions")
    rep.add_argument("--write", action="store_true", help="write docs/derivations/numbers.md")
    sub.add_parser("codegen", help="write the firmware constants and the fixtures")
    sub.add_parser("plots", help="write docs/images/*.png")
    args = ap.parse_args()
    d = design.current()
    if args.cmd == "report":
        if args.write:
            print("numbers.md " + ("written" if report.write(d) else "unchanged"))
        else:
            print("\n".join(report.lines(d)))
    elif args.cmd == "codegen":
        print("generated.rs " + ("written" if rustgen.write(d) else "unchanged"))
        changed = fixtures.write_all(d)
        print("fixtures: " + (", ".join(changed) + " written" if changed else "unchanged"))
    elif args.cmd == "plots":
        from . import plots

        for path in plots.write_all(d):
            print(path)
    else:
        sys.exit(2)
