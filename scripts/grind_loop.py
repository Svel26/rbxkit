"""Example: periodic walk + wait + interact loop with jitter."""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "python"))

from rbxkit import RbxClient

MAX_ITERATIONS = 5


def main() -> None:
    with RbxClient(focus=True) as rbx:
        for i in range(1, MAX_ITERATIONS + 1):
            print(f"[#{i}] walking forward")
            rbx.key("W", hold_ms=500, jitter_ms=100)
            rbx.wait(250, jitter_ms=100)
            print(f"[#{i}] pressing E")
            rbx.key("E", hold_ms=80, jitter_ms=30)
            rbx.wait(2000, jitter_ms=250)


if __name__ == "__main__":
    main()
