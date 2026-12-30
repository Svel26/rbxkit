"""Zero-dependency Python client for rbxkit via `rbx session` (NDJSON stdio).

Usage:
    from rbxkit import RbxClient

    with RbxClient(focus=True) as rbx:
        pos = rbx.get("Players.Me.Character.HumanoidRootPart.Position")
        hit = rbx.project("Players.Me.PlayerGui.HUD.GameHUD.LeftControls.IndexBTN")
        if hit["visible"]:
            rbx.click(hit["screen"]["x"], hit["screen"]["y"])
"""

from __future__ import annotations

import json
import os
import random
import subprocess
import time
from pathlib import Path
from typing import Any


class RbxError(RuntimeError):
    """Error returned by the `rbx session` backend."""

    def __init__(self, message: str, code: int = 1) -> None:
        super().__init__(message)
        self.code = code


def _default_rbx_bin() -> str:
    env = os.environ.get("RBX_BIN")
    if env:
        return env
    repo_root = Path(__file__).resolve().parent.parent
    for rel in ("target/release/rbx.exe", "target/debug/rbx.exe"):
        candidate = repo_root / rel
        if candidate.is_file():
            return str(candidate)
    return "rbx"


def _normalize_mouse_button(button: str) -> str:
    norm = button.strip().lower()
    if norm in ("left", "l", "lmb", "1"):
        return "left"
    if norm in ("right", "r", "rmb", "2"):
        return "right"
    if norm in ("middle", "m", "mmb", "3"):
        return "middle"
    return norm


class RbxClient:
    """Persistent stdio NDJSON session wrapping a single `rbx session` process."""

    def __init__(
        self,
        rbx_bin: str | None = None,
        *,
        pid: int | None = None,
        offsets: str | None = None,
        focus: bool = False,
        bg: bool = False,
    ) -> None:
        self._bin = rbx_bin or _default_rbx_bin()
        self._args = [self._bin, "session"]
        if pid is not None:
            self._args += ["--pid", str(pid)]
        if offsets is not None:
            self._args += ["--offsets", offsets]
        if focus:
            self._args.append("--focus")
        if bg:
            self._args.append("--bg")
        self._proc: subprocess.Popen[str] | None = None
        self._next_id = 1
        self._held_keys: dict[str, bool] = {}
        self._held_mouse: dict[str, tuple[bool, int | None, int | None]] = {}

    def __enter__(self) -> "RbxClient":
        self.start()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()

    def start(self) -> None:
        if self._proc is not None and self._proc.poll() is None:
            return
        self._proc = subprocess.Popen(
            self._args,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            bufsize=1,
        )

    def close(self) -> None:
        self.release_all_keys()
        self.release_all_mouse()
        proc = self._proc
        if proc is None:
            return
        self._proc = None
        try:
            if proc.poll() is None and proc.stdin is not None:
                proc.stdin.write(json.dumps({"cmd": "quit"}) + "\n")
                proc.stdin.flush()
                proc.wait(timeout=2)
        except Exception:
            proc.kill()
        finally:
            if proc.stdin:
                proc.stdin.close()
            if proc.stdout:
                proc.stdout.close()
            if proc.stderr:
                proc.stderr.close()

    def call(self, cmd: str, **kwargs: Any) -> Any:
        if self._proc is None or self._proc.poll() is not None:
            raise RbxError("rbx session is not running (call start() or use a 'with' block)", 2)
        assert self._proc.stdin is not None and self._proc.stdout is not None
        req_id = self._next_id
        self._next_id += 1
        payload: dict[str, Any] = {"id": req_id, "cmd": cmd}
        for k, v in kwargs.items():
            if v is not None:
                payload[k] = v
        self._proc.stdin.write(json.dumps(payload) + "\n")
        self._proc.stdin.flush()
        line = self._proc.stdout.readline()
        if not line:
            err_text = self._proc.stderr.read().strip() if self._proc.stderr else ""
            code = self._proc.poll() or 1
            raise RbxError(err_text or "rbx session closed unexpectedly", code)
        resp = json.loads(line)
        if not resp.get("ok"):
            raise RbxError(resp.get("error", "unknown error"), int(resp.get("code", 1)))
        return resp["data"]

    # ---- Session ----

    def ping(self) -> dict[str, Any]:
        return self.call("ping")

    def reattach(self) -> dict[str, Any]:
        return self.call("reattach")

    # ---- Observation ----

    def tree(
        self,
        path: str | None = None,
        depth: int | None = None,
        max_children: int | None = None,
    ) -> dict[str, Any]:
        return self.call("tree", path=path, depth=depth, max_children=max_children)

    def get_raw(self, path: str, prop: str | None = None) -> dict[str, Any]:
        return self.call("get", path=path, property=prop)

    def get(self, path: str, prop: str | None = None) -> Any:
        res = self.get_raw(path, prop)
        if not res.get("supported"):
            return None
        return res.get("value")

    def exists(self, path: str) -> bool:
        return bool(self.call("exists", path=path)["exists"])

    def project(self, path: str) -> dict[str, Any]:
        return self.call("project", path=path)

    def workspace_parts(
        self,
        root: str | None = None,
        center: tuple[float, float, float] | list[float] | None = None,
        radius: float | None = None,
        max_parts: int = 2000,
        exclude: list[str] | None = None,
        only_collidable: bool = False,
        collider_group: int | None = None,
        include_hulls: bool = True,
    ) -> list[dict[str, Any]]:
        center_list = [float(center[0]), float(center[1]), float(center[2])] if center else None
        return self.call(
            "workspace_parts",
            root=root,
            center=center_list,
            radius=radius,
            max_parts=max_parts,
            exclude=list(exclude) if exclude else [],
            only_collidable=only_collidable,
            collider_group=collider_group,
            include_hulls=include_hulls,
        )

    def collision_groups(self) -> dict[str, Any]:
        return self.call("collision_groups")

    def terrain_voxels(
        self,
        center: tuple[float, float, float] | list[float] | None = None,
        radius: float | None = None,
        min_occupancy: float = 0.05,
        max_voxels: int = 20000,
    ) -> list[dict[str, Any]]:
        center_list = [float(center[0]), float(center[1]), float(center[2])] if center else None
        return self.call(
            "terrain_voxels",
            center=center_list,
            radius=radius,
            min_occupancy=float(min_occupancy),
            max_voxels=int(max_voxels),
        )

    def plan_path(
        self,
        goal: tuple[float, float, float] | list[float] | None = None,
        *,
        target: str | None = None,
        start: tuple[float, float, float] | list[float] | None = None,
        mode: str = "auto",
        cell_size: float = 2.0,
        radius: float = 160.0,
        bounds_pad: float | None = None,
        exclude: list[str] | None = None,
        collider_group: int | None = None,
        include_terrain: bool = True,
        include_hulls: bool = True,
        debug_png: str | None = None,
        player_name: str | None = None,
        dynamic_window_ms: int = 0,
        predict_horizon_s: float | None = None,
        allow_partial: bool = False,
        allow_double_jump: bool = False,
        water_level: float | None = None,
        max_window: float | None = None,
        blocked_points: list[tuple[float, float, float] | list[float]] | None = None,
    ) -> dict[str, Any]:
        start_list = [float(start[0]), float(start[1]), float(start[2])] if start is not None else None
        goal_list = [float(goal[0]), float(goal[1]), float(goal[2])] if goal is not None else None
        blocked_list = (
            [[float(p[0]), float(p[1]), float(p[2])] for p in blocked_points]
            if blocked_points
            else None
        )
        return self.call(
            "plan_path",
            start=start_list,
            goal=goal_list,
            target=target,
            mode=mode,
            cell_size=float(cell_size),
            radius=float(radius),
            bounds_pad=float(bounds_pad) if bounds_pad is not None else None,
            exclude=exclude,
            collider_group=collider_group,
            include_terrain=include_terrain,
            include_hulls=include_hulls,
            debug_png=debug_png,
            player_name=player_name,
            dynamic_window_ms=int(dynamic_window_ms),
            predict_horizon_s=float(predict_horizon_s) if predict_horizon_s is not None else None,
            allow_partial=bool(allow_partial),
            allow_double_jump=bool(allow_double_jump),
            water_level=float(water_level) if water_level is not None else None,
            max_window=float(max_window) if max_window is not None else None,
            blocked_points=blocked_list,
        )

    def predict_move(
        self,
        waypoint: tuple[float, float, float] | list[float],
        *,
        horizon_s: float = 0.6,
        walk_speed: float | None = None,
        radius: float = 55.0,
        exclude: list[str] | None = None,
        player_name: str | None = None,
        include_terrain: bool = True,
        include_hulls: bool = True,
    ) -> dict[str, Any]:
        return self.call(
            "predict_move",
            waypoint=[float(waypoint[0]), float(waypoint[1]), float(waypoint[2])],
            horizon_s=float(horizon_s),
            walk_speed=float(walk_speed) if walk_speed is not None else None,
            radius=float(radius),
            exclude=exclude,
            player_name=player_name,
            include_terrain=include_terrain,
            include_hulls=include_hulls,
        )

    def humanoids(
        self,
        root: str = "Workspace.Enemies",
        *,
        only_alive: bool = True,
    ) -> list[dict[str, Any]]:
        return self.call("humanoids", root=root, only_alive=bool(only_alive))

    # ---- Vision ----

    def shot(self, out: str = "shot.png", full_window: bool = False) -> dict[str, Any]:
        return self.call("shot", out=out, full_window=full_window)

    def find_color(
        self,
        hex_color: str,
        tolerance: int = 15,
        min_px: int = 1,
        max_px: int | None = None,
    ) -> list[dict[str, Any]]:
        return self.call(
            "vision_find",
            color=hex_color,
            tolerance=tolerance,
            min_px=min_px,
            max_px=max_px,
        )

    def find_template(
        self,
        template_path: str,
        threshold: float = 0.85,
        max_results: int = 10,
    ) -> list[dict[str, Any]]:
        return self.call(
            "vision_find",
            template=template_path,
            threshold=threshold,
            max_results=max_results,
        )

    # ---- Input ----

    def key(
        self,
        name: str,
        hold_ms: int = 50,
        jitter_ms: int = 0,
        bg: bool = False,
    ) -> None:
        self.call("key", key=name, hold_ms=hold_ms, jitter_ms=jitter_ms, bg=bg)

    def key_down(self, name: str, bg: bool = False) -> None:
        norm = name.strip().upper()
        self.call("key_down", key=name, bg=bg)
        self._held_keys[norm] = bg

    def key_up(self, name: str, bg: bool = False) -> None:
        norm = name.strip().upper()
        self._held_keys.pop(norm, None)
        self.call("key_up", key=name, bg=bg)

    def release_all_keys(self) -> None:
        held = list(self._held_keys.items())
        self._held_keys.clear()
        if not held or self._proc is None or self._proc.poll() is not None:
            return
        for name, bg in held:
            try:
                self.call("key_up", key=name, bg=bg)
            except Exception:
                pass

    def mouse_down(
        self,
        button: str = "left",
        x: int | float | None = None,
        y: int | float | None = None,
        *,
        project: str | None = None,
        bg: bool = False,
    ) -> dict[str, Any]:
        norm = _normalize_mouse_button(button)
        rx = int(round(x)) if x is not None else None
        ry = int(round(y)) if y is not None else None
        res = self.call("mouse_down", button=button, x=rx, y=ry, project=project, bg=bg)
        # Remember coordinates only for background PostMessage releases so
        # foreground shutdown never warps the user's cursor back.
        if bg:
            self._held_mouse[norm] = (True, res.get("x", rx), res.get("y", ry))
        else:
            self._held_mouse[norm] = (False, None, None)
        return res

    def mouse_up(
        self,
        button: str = "left",
        x: int | float | None = None,
        y: int | float | None = None,
        *,
        project: str | None = None,
        bg: bool = False,
    ) -> dict[str, Any]:
        norm = _normalize_mouse_button(button)
        rx = int(round(x)) if x is not None else None
        ry = int(round(y)) if y is not None else None
        self._held_mouse.pop(norm, None)
        return self.call("mouse_up", button=button, x=rx, y=ry, project=project, bg=bg)

    def release_all_mouse(self) -> None:
        held = list(self._held_mouse.items())
        self._held_mouse.clear()
        if not held or self._proc is None or self._proc.poll() is not None:
            return
        for button, (bg, x, y) in held:
            try:
                self.call("mouse_up", button=button, x=x, y=y, bg=bg)
            except Exception:
                pass

    def click(
        self,
        x: int | float,
        y: int | float,
        button: str = "left",
        hold_ms: int = 30,
        jitter_ms: int = 0,
        bg: bool = False,
    ) -> dict[str, Any]:
        return self.call(
            "click",
            x=int(round(x)),
            y=int(round(y)),
            button=button,
            hold_ms=hold_ms,
            jitter_ms=jitter_ms,
            bg=bg,
        )

    def click_target(
        self,
        path: str,
        button: str = "left",
        hold_ms: int = 30,
        jitter_ms: int = 0,
        bg: bool = False,
    ) -> dict[str, Any]:
        return self.call(
            "click",
            project=path,
            button=button,
            hold_ms=hold_ms,
            jitter_ms=jitter_ms,
            bg=bg,
        )

    def move(
        self,
        x: int | float,
        y: int | float,
        relative: bool = False,
        bg: bool = False,
    ) -> dict[str, Any]:
        return self.call("move", x=int(round(x)), y=int(round(y)), relative=relative, bg=bg)

    def wheel(self, delta: int, bg: bool = False) -> dict[str, Any]:
        return self.call("wheel", delta=delta, bg=bg)

    # ---- Convenience ----

    @staticmethod
    def wait(ms: int, jitter_ms: int = 0) -> None:
        extra = random.randint(0, jitter_ms) if jitter_ms > 0 else 0
        time.sleep((ms + extra) / 1000.0)
