"""Example: open and close a PlayerGui menu using pure memory projection (zero vision)."""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "python"))

from rbxkit import RbxClient


def main() -> None:
    with RbxClient(focus=True) as rbx:
        players = rbx.tree(path="Players", depth=1)["root"]["children"]
        if not players:
            print("no players found")
            return
        player_name = players[0]["name"]
        open_btn = f"Players.{player_name}.PlayerGui.HUD.GameHUD.LeftControls.IndexBTN"
        close_btn = f"Players.{player_name}.PlayerGui.Index.Frame.Close"

        print(f"opening {open_btn}")
        res = rbx.click_target(open_btn, jitter_ms=20)
        print(f"clicked open at ({res['x']}, {res['y']})")

        rbx.wait(700, jitter_ms=50)

        print(f"closing {close_btn}")
        res = rbx.click_target(close_btn, jitter_ms=20)
        print(f"clicked close at ({res['x']}, {res['y']})")


if __name__ == "__main__":
    main()
