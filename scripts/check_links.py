#!/usr/bin/env python3
"""Check that every relative link and image in the repository's Markdown points at a file."""

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SKIP = {"node_modules", ".venv", "target", "target-xtensa", ".git"}
LINK = re.compile(r"!?\[[^\]]*\]\(([^)\s]+)\)")


def main() -> int:
    bad = []
    for md in ROOT.rglob("*.md"):
        if SKIP & set(md.relative_to(ROOT).parts):
            continue
        text = re.sub(r"```.*?```", "", md.read_text(encoding="utf-8"), flags=re.S)
        for target in LINK.findall(text):
            if target.startswith(("http://", "https://", "mailto:", "#")):
                continue
            path = (md.parent / target.split("#")[0]).resolve()
            if not path.exists():
                bad.append(f"{md.relative_to(ROOT)}: {target}")
    for line in bad:
        print("broken link:", line)
    print(f"{'FAILED' if bad else 'ok'}: relative links")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
