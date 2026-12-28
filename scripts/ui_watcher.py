"""Example: watch for a color-matched HUD element via DXGI vision and click it."""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "python"))

from rbxkit import RbxClient

TARGET_COLOR = "#14c8ff"
TOLERANCE = 35
MIN_PX = 500
MAX_ITERATIONS = 5
DRY_RUN = True


def main() -> None:
    with RbxClient(focus=True) as rbx:
        for i in range(1, MAX_ITERATIONS + 1):
            hits = rbx.find_color(TARGET_COLOR, tolerance=TOLERANCE, min_px=MIN_PX)
            if hits:
                top = hits[0]
                sx, sy = top["screenX"], top["screenY"]
                if DRY_RUN:
                    print(f"[#{i}] matched {TARGET_COLOR} at screen ({sx:.1f}, {sy:.1f}) area={top['area']} (dry-run)")
                else:
                    rbx.click(sx, sy, jitter_ms=40)
                    print(f"[#{i}] clicked ({sx:.1f}, {sy:.1f}) area={top['area']}")
            else:
                print(f"[#{i}] no match")
            rbx.wait(750, jitter_ms=100)


if __name__ == "__main__":
    main()
