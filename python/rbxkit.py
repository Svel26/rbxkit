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
        )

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
