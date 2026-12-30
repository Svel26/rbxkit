"""Showcase & debug tour for the rbxkit M5 navigation harness (`Workspace.NavFixtures`).

Walks (or `--plan-only` audits) every obstacle and terrain zone built by
`testdata/rbxkit-harness/build-m5.luau`, checking semantic path properties
and printing a structured summary table.

Usage:
    python scripts/nav_harness_tour.py --list
    python scripts/nav_harness_tour.py --plan-only
    python scripts/nav_harness_tour.py --stages csg,terrain --debug-dir debug_nav
    python scripts/nav_harness_tour.py --turn-camera --loop 1
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "python"))

from nav import Navigator  # noqa: E402
from rbxkit import RbxClient  # noqa: E402

Vec3 = tuple[float, float, float]


@dataclass(frozen=True)
class Stage:
    """One showcase/debug navigation leg in the M5 harness place."""

    name: str
    tag: str
    description: str
    entry: Vec3
    goal: Vec3
    default_mode: str = "navmesh3d"
    dynamic_window_ms: int = 0
    tolerance: float = 3.5
    y_tolerance: float | None = None
    replan_interval_s: float = 0.0
    timeout_s: float | None = None
    check: str | None = None


@dataclass
class StageResult:
    """Measured outcome of one stage."""

    stage: Stage
    mode: str
    plan_ok: bool
    check_ok: bool | None
    check_note: str
    walk_ok: bool | None
    final_dist: float | None
    plan_ms: float
    walk_s: float | None
    waypoints: int
    flags: str


STAGES: tuple[Stage, ...] = (
    Stage(
        name="cg_passable",
        tag="cg",
        description="Pass straight through RbxKitPassable wall (CanCollide=true, ignored via matrix)",
        entry=(-10.0, 0.5, 30.0),
        goal=(-10.0, 0.5, 50.0),
        check="through_x:-10:4.0:40",
    ),
    Stage(
        name="cg_solid",
        tag="cg",
        description="Detour around RbxKitSolid wall",
        entry=(4.0, 0.5, 50.0),
        goal=(4.0, 0.5, 30.0),
        check="detour_x:4:4.5:40",
    ),
    Stage(
        name="cg_self_only",
        tag="cg",
        description="Pass straight through RbxKitSelfOnly wall (passable to Default)",
        entry=(18.0, 0.5, 30.0),
        goal=(18.0, 0.5, 50.0),
        check="through_x:18:4.0:40",
    ),
    Stage(
        name="truss_climb",
        tag="climb",
        description="Climb TrussLadder to UpperPlatform (Y=16)",
        entry=(46.0, 0.5, 28.0),
        goal=(46.0, 16.5, 42.0),
        y_tolerance=3.0,
        check="flag:climb",
    ),
    Stage(
        name="wedge_ramp",
        tag="ramp",
        description="Ascend StartLedgeRamp (WedgePart) to StartLedge",
        entry=(60.0, 0.5, 22.0),
        goal=(60.0, 5.2, 42.0),
        y_tolerance=2.5,
        check="min_goal_y:4.2",
    ),
    Stage(
        name="moving_platform",
        tag="dynamic",
        description="Cross MovingPlatform between StartLedge and EndLedge",
        entry=(60.0, 5.2, 42.0),
        goal=(88.0, 5.2, 42.0),
        default_mode="surface3d",
        dynamic_window_ms=350,
        y_tolerance=2.5,
        timeout_s=45.0,
        check="min_moving:1",
    ),
    Stage(
        name="moving_obstacle",
        tag="dynamic",
        description="Navigate across MovingObstacle lane with velocity tracking",
        entry=(74.0, 0.5, 30.0),
        goal=(74.0, 0.5, 12.0),
        dynamic_window_ms=350,
        replan_interval_s=0.6,
        check="min_moving:1",
    ),
    Stage(
        name="csg_arch_precise",
        tag="csg",
        description="Walk through Arch_Precise convex hull tunnel",
        entry=(68.0, 0.5, -60.0),
        goal=(68.0, 0.5, -70.0),
        check="through_x:68:3.5:-65",
    ),
    Stage(
        name="csg_arch_hull",
        tag="csg",
        description="Detour around Arch_Hull single convex hull",
        entry=(48.0, 0.5, -75.0),
        goal=(48.0, 0.5, -55.0),
        check="detour_x:48:6.0:-65",
    ),
    Stage(
        name="csg_arch_box",
        tag="csg",
        description="Detour around Arch_Box bounding box",
        entry=(28.0, 0.5, -55.0),
        goal=(28.0, 0.5, -75.0),
        check="detour_x:28:6.0:-65",
    ),
    Stage(
        name="terrain_ramp",
        tag="terrain",
        description="Climb SmoothGrid sand ramp onto grassy plateau",
        entry=(-42.0, 0.5, -8.0),
        goal=(-42.0, 10.5, -38.0),
        y_tolerance=4.0,
        check="min_voxels:1",
    ),
    Stage(
        name="terrain_water",
        tag="terrain",
        description="Swim across SmoothGrid water pool",
        entry=(-42.0, 10.5, -38.0),
        goal=(-34.0, 10.5, -72.0),
        y_tolerance=4.0,
        check="flag:swim",
    ),
    Stage(
        name="terrain_hill",
        tag="terrain",
        description="Ascend SmoothGrid rock hill",
        entry=(-34.0, 10.5, -72.0),
        goal=(-60.0, 20.5, -64.0),
        y_tolerance=4.0,
        check="min_goal_y:17.0",
    ),
    Stage(
        name="return_spawn",
        tag="terrain",
        description="Return from rock hill to spawn (tests plateau descent)",
        entry=(-60.0, 20.5, -64.0),
        goal=(0.0, 1.0, 0.0),
        check="min_voxels:1",
    ),
)


def _sample_polyline(waypoints: list[dict[str, Any]], step: float = 0.5) -> list[Vec3]:
    """Sample points densely along consecutive waypoint segments."""
    if not waypoints:
        return []
    pts: list[Vec3] = []
    for i in range(len(waypoints) - 1):
        a = waypoints[i]
        b = waypoints[i + 1]
        ax, ay, az = float(a["x"]), float(a["y"]), float(a["z"])
        bx, by, bz = float(b["x"]), float(b["y"]), float(b["z"])
        seg_len = math.sqrt((bx - ax) ** 2 + (by - ay) ** 2 + (bz - az) ** 2)
        steps = max(2, int(math.ceil(seg_len / step)) + 1)
        end_k = steps if i == len(waypoints) - 2 else steps - 1
        for k in range(end_k):
            t = k / (steps - 1)
            pts.append((ax + (bx - ax) * t, ay + (by - ay) * t, az + (bz - az) * t))
    if len(waypoints) == 1:
        w = waypoints[0]
        pts.append((float(w["x"]), float(w["y"]), float(w["z"])))
    return pts


def _wp_flags(waypoints: list[dict[str, Any]]) -> str:
    flags: set[str] = set()
    for w in waypoints:
        for k in ("jump", "doubleJump", "climb", "swim"):
            if w.get(k):
                flags.add(k)
        if w.get("platform"):
            flags.add("platform")
    return ",".join(sorted(flags))


def evaluate_check(
    check: str | None,
    waypoints: list[dict[str, Any]],
    plan_res: dict[str, Any],
) -> tuple[bool | None, str]:
    """Evaluate a semantic diagnostic check against a `plan_path` result."""
    if not check:
        return None, "-"
    if not plan_res.get("found") or not waypoints:
        return False, "no path"

    parts = check.split(":")
    kind = parts[0]

    if kind == "through_x":
        cx, half_w, z_mid = float(parts[1]), float(parts[2]), float(parts[3])
        pts = _sample_polyline(waypoints)
        crossings = [p for p in pts if abs(p[2] - z_mid) <= 0.75]
        if not crossings:
            return False, f"never crossed z={z_mid:.1f}"
        max_dx = max(abs(p[0] - cx) for p in crossings)
        ok = max_dx <= half_w
        return ok, f"max|dx|={max_dx:.2f} (<= {half_w:.1f})"

    if kind == "detour_x":
        cx, half_w, z_mid = float(parts[1]), float(parts[2]), float(parts[3])
        pts = _sample_polyline(waypoints)
        band = [p for p in pts if abs(p[2] - z_mid) <= 3.0]
        if not band:
            return False, f"never crossed z={z_mid:.1f}±3"
        min_dx = min(abs(p[0] - cx) for p in band)
        ok = min_dx > half_w
        return ok, f"min|dx|={min_dx:.2f} (> {half_w:.1f})"

    if kind == "flag":
        want = parts[1]
        if want == "platform":
            ok = any(w.get("platform") for w in waypoints)
        else:
            ok = any(bool(w.get(want)) for w in waypoints)
        return ok, f"flag '{want}'={'yes' if ok else 'missing'}"

    if kind == "min_voxels":
        need = int(parts[1])
        got = int(plan_res.get("voxelsCount") or 0)
        return got >= need, f"voxels={got} (>= {need})"

    if kind == "min_moving":
        need = int(parts[1])
        got = int(plan_res.get("movingPartsCount") or 0)
        return got >= need, f"moving={got} (>= {need})"

    if kind == "min_goal_y":
        need = float(parts[1])
        got = float(waypoints[-1]["y"])
        return got >= need, f"goal_y={got:.2f} (>= {need:.1f})"

    return None, f"unknown check: {check}"


def _read_hrp_pos(nav: Navigator) -> Vec3 | None:
    try:
        return nav._read_hrp_pos(nav._ensure_player_name())
    except Exception:
        return None


def _dist3(a: Vec3, b: Vec3) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def _select_stages(spec: str | None) -> list[Stage]:
    if not spec:
        return list(STAGES)
    tokens = [t.strip().lower() for t in spec.split(",") if t.strip()]
    selected: list[Stage] = []
    seen: set[str] = set()
    for tok in tokens:
        matched = [s for s in STAGES if s.name.lower() == tok or s.tag.lower() == tok]
        if not matched:
            raise SystemExit(f"Unknown stage or tag: {tok!r} (use --list to inspect)")
        for s in matched:
            if s.name not in seen:
                selected.append(s)
                seen.add(s.name)
    return selected


def _print_summary(results: list[StageResult], *, plan_only: bool) -> None:
    print()
    header = (
        f"{'Stage':<18} {'Tag':<8} {'Mode':<10} {'Plan':<5} {'Check':<6} "
        f"{'Walk':<5} {'Dist':>6} {'PlanMs':>7} {'WalkS':>6}  Note"
    )
    print(header)
    print("-" * len(header))
    for r in results:
        plan_s = "OK" if r.plan_ok else "FAIL"
        chk_s = "-" if r.check_ok is None else ("OK" if r.check_ok else "FAIL")
        if plan_only or r.walk_ok is None:
            walk_s = "-"
        else:
            walk_s = "OK" if r.walk_ok else "FAIL"
        dist_s = "-" if r.final_dist is None else f"{r.final_dist:5.1f}"
        wt_s = "-" if r.walk_s is None else f"{r.walk_s:5.1f}"
        note = r.check_note
        if r.flags:
            note = f"{note} [{r.flags}]" if note and note != "-" else f"[{r.flags}]"
        print(
            f"{r.stage.name:<18} {r.stage.tag:<8} {r.mode:<10} {plan_s:<5} {chk_s:<6} "
            f"{walk_s:<5} {dist_s:>6} {r.plan_ms:7.1f} {wt_s:>6}  {note}"
        )


def main() -> int:
    parser = argparse.ArgumentParser(description="Showcase & debug tour for Workspace.NavFixtures.")
    parser.add_argument("--plan-only", action="store_true", help="Run diagnostic plan_path checks without sending input")
    parser.add_argument("--stages", default=None, help="Comma-separated stage names or tags (e.g. csg,terrain)")
    parser.add_argument("--mode", choices=["auto", "grid25d", "surface3d", "navmesh3d"], default=None, help="Override mode for all stages")
    parser.add_argument("--cell-size", type=float, default=2.0)
    parser.add_argument("--radius", type=float, default=180.0)
    parser.add_argument("--timeout", type=float, default=35.0, help="Per-stage walk timeout in seconds")
    parser.add_argument("--turn-camera", action="store_true", help="Smoothly RMB-drag camera toward waypoints")
    parser.add_argument("--double-jump", action="store_true", help="Allow double-jump ledges in navmesh3d")
    parser.add_argument("--debug-dir", default=None, help="Directory for <stage>.png debug images")
    parser.add_argument("--loop", type=int, default=1, help="Number of tour passes (0 = infinite)")
    parser.add_argument("--list", action="store_true", help="List available stages and exit")
    parser.add_argument("--verbose", action="store_true", help="Print planned waypoints for each stage")
    args = parser.parse_args()

    if args.list:
        for s in STAGES:
            print(f"{s.name:<18} [{s.tag:<7}] mode={s.default_mode:<10} {s.description}")
        return 0

    stages = _select_stages(args.stages)
    debug_dir = Path(args.debug_dir) if args.debug_dir else None
    if debug_dir:
        debug_dir.mkdir(parents=True, exist_ok=True)

    results: list[StageResult] = []
    any_failed = False

    with RbxClient(focus=not args.plan_only) as rbx:
        if not rbx.exists("Workspace.NavFixtures"):
            print("[tour] WARNING: Workspace.NavFixtures not found — are you in the harness place?", file=sys.stderr)

        nav = Navigator(rbx)
        player_name: str | None = None
        try:
            player_name = nav._ensure_player_name()
        except RuntimeError as exc:
            if not args.plan_only:
                print(f"[tour] {exc}", file=sys.stderr)
                return 1

        pass_idx = 0
        try:
            while args.loop == 0 or pass_idx < args.loop:
                pass_idx += 1
                if args.loop != 1:
                    print(f"\n=== Tour pass {pass_idx} ===")

                for stage in stages:
                    mode = args.mode or stage.default_mode
                    dbg_png = str(debug_dir / f"{stage.name}.png") if debug_dir else None
                    print(f"\n[tour] {stage.name} ({stage.tag}, mode={mode}) — {stage.description}")

                    if not args.plan_only:
                        cur = _read_hrp_pos(nav)
                        entry_y_tol = 3.0 if stage.entry[1] >= 4.0 else None
                        if cur is not None and (
                            _dist3(cur, stage.entry) > 6.0
                            or (entry_y_tol is not None and abs(cur[1] - (stage.entry[1] + 2.5)) > entry_y_tol + 1.5)
                        ):
                            print(f"[tour]   moving to entry {stage.entry} (dist={_dist3(cur, stage.entry):.1f})")
                            nav.walk_to(
                                stage.entry,
                                mode="navmesh3d",
                                radius=args.radius,
                                cell_size=args.cell_size,
                                tolerance=4.5,
                                y_tolerance=entry_y_tol,
                                timeout_s=args.timeout,
                                allow_partial=True,
                                allow_double_jump=args.double_jump,
                                turn_camera=args.turn_camera,
                            )

                    plan_res = rbx.plan_path(
                        goal=stage.goal,
                        start=stage.entry,
                        mode=mode,
                        cell_size=args.cell_size,
                        radius=args.radius,
                        include_terrain=True,
                        debug_png=dbg_png,
                        player_name=player_name,
                        dynamic_window_ms=stage.dynamic_window_ms,
                        allow_partial=False,
                        allow_double_jump=args.double_jump,
                    )
                    wps = plan_res.get("waypoints", [])
                    plan_ok = bool(plan_res.get("found"))
                    plan_ms = float(plan_res.get("durationMs") or 0.0)
                    actual_mode = str(plan_res.get("mode") or mode)
                    flags = _wp_flags(wps)
                    check_ok, check_note = evaluate_check(stage.check, wps, plan_res)

                    print(
                        f"[tour]   plan: found={plan_ok} mode={actual_mode} wps={len(wps)} "
                        f"{plan_ms:.1f}ms parts={plan_res.get('partsCount')} "
                        f"voxels={plan_res.get('voxelsCount')} moving={plan_res.get('movingPartsCount')} "
                        f"check={check_ok} ({check_note})"
                    )
                    if args.verbose:
                        for i, w in enumerate(wps):
                            wf = [k for k in ("jump", "doubleJump", "climb", "swim") if w.get(k)]
                            if w.get("platform"):
                                wf.append(f"platform={w['platform']}")
                            tag = f" [{','.join(wf)}]" if wf else ""
                            print(f"    [{i}] ({w['x']:.2f}, {w['y']:.2f}, {w['z']:.2f}){tag}")

                    walk_ok: bool | None = None
                    walk_s: float | None = None
                    final_dist: float | None = None
                    if not args.plan_only:
                        t0 = time.monotonic()
                        walk_ok = nav.walk_to(
                            stage.goal,
                            mode=mode,
                            radius=args.radius,
                            cell_size=args.cell_size,
                            tolerance=stage.tolerance,
                            y_tolerance=stage.y_tolerance,
                            replan_interval_s=stage.replan_interval_s,
                            dynamic_window_ms=stage.dynamic_window_ms,
                            timeout_s=stage.timeout_s if stage.timeout_s is not None else args.timeout,
                            allow_partial=True,
                            allow_double_jump=args.double_jump,
                            turn_camera=args.turn_camera,
                        )
                        walk_s = time.monotonic() - t0
                        cur_after = _read_hrp_pos(nav)
                        final_dist = _dist3(cur_after, stage.goal) if cur_after is not None else None
                        print(f"[tour]   walk: reached={walk_ok} dist={final_dist if final_dist is not None else -1:.1f} in {walk_s:.1f}s")

                    stage_failed = (not plan_ok) or (check_ok is False) or (walk_ok is False)
                    if stage_failed:
                        any_failed = True

                    results.append(
                        StageResult(
                            stage=stage,
                            mode=actual_mode,
                            plan_ok=plan_ok,
                            check_ok=check_ok,
                            check_note=check_note,
                            walk_ok=walk_ok,
                            final_dist=final_dist,
                            plan_ms=plan_ms,
                            walk_s=walk_s,
                            waypoints=len(wps),
                            flags=flags,
                        )
                    )
        except KeyboardInterrupt:
            print("\n[tour] Interrupted by user — releasing keys and printing partial summary.")

    _print_summary(results, plan_only=args.plan_only)
    return 1 if any_failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
