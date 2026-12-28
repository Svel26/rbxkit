"""Demo: navigate the local player toward a target part or world coordinate.

Usage:
    python scripts/nav_demo.py Workspace.Fixtures.WedgePartFixture
    python scripts/nav_demo.py 20 5 -20 --mode grid25d --debug-png grid.png
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "python"))

from nav import Navigator  # noqa: E402
from rbxkit import RbxClient  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="Walk local player using rbxkit 3-tier navigation.")
    parser.add_argument("target", nargs="+", help="DataModel path OR three floats X Y Z")
    parser.add_argument("--mode", choices=["auto", "direct", "grid25d", "surface3d"], default="auto")
    parser.add_argument("--radius", type=float, default=160.0)
    parser.add_argument("--tolerance", type=float, default=3.5)
    parser.add_argument("--debug-png", default=None, help="Optional Tier 2 debug PNG output path")
    parser.add_argument("--plan-only", action="store_true", help="Snapshot & plan without sending input")
    args = parser.parse_args()

    with RbxClient(focus=not args.plan_only) as rbx:
        if len(args.target) == 3:
            goal = (float(args.target[0]), float(args.target[1]), float(args.target[2]))
        elif len(args.target) == 1:
            pos = rbx.get(f"{args.target[0]}.Position")
            if not pos:
                print(f"Could not read Position for {args.target[0]}", file=sys.stderr)
                return 1
            goal = (float(pos["x"]), float(pos["y"]), float(pos["z"]))
        else:
            parser.error("pass either <DataModelPath> or <X> <Y> <Z>")

        nav = Navigator(rbx)
        if args.plan_only:
            player_name = nav._ensure_player_name()
            start = nav._read_hrp_pos(player_name)
            parts = rbx.workspace_parts(
                center=start,
                radius=args.radius,
                exclude=[f"Workspace.{player_name}"],
                only_collidable=True,
            )
            path = nav.plan(start, goal, parts, mode=args.mode, debug_png=args.debug_png)
            print(f"parts={len(parts)} start={start} goal={goal} waypoints={len(path) if path else 0}")
            if path:
                for i, wp in enumerate(path):
                    print(f"  [{i}] ({wp.x:.2f}, {wp.y:.2f}, {wp.z:.2f}) jump={wp.jump}")
            return 0 if path else 1

        reached = nav.walk_to(
            goal,
            mode=args.mode,
            radius=args.radius,
            tolerance=args.tolerance,
            debug_png=args.debug_png,
        )
        print(f"Reached target: {reached}")
        return 0 if reached else 1


if __name__ == "__main__":
    raise SystemExit(main())
