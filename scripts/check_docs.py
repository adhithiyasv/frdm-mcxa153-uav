from __future__ import annotations

import re
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
LINK_RE = re.compile(r"\[[^\]]+\]\(([^)]+)\)")


def main() -> int:
    broken: list[str] = []
    sources = [
        ROOT / "README.md",
        *(ROOT / "docs").glob("*.md"),
        ROOT / "hardware" / "shield" / "README.md",
        ROOT / "firmware" / "flight_controller" / "bringup" / "README.md",
    ]
    for source in sources:
        if not source.exists():
            continue
        text = source.read_text(encoding="utf-8")
        for target in LINK_RE.findall(text):
            target = target.strip().split(" ", 1)[0].strip("<>")
            if target.startswith(("http://", "https://", "#", "mailto:")):
                continue
            resolved = (source.parent / target).resolve()
            if not resolved.exists():
                broken.append(f"{source.relative_to(ROOT)} -> {target}")

    if broken:
        print("Broken relative links:")
        print("\n".join(broken))
        return 1
    print("Documentation link check: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
