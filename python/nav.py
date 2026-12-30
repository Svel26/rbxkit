"""Zero-dependency 3-tier navigation for rbxkit (stdlib only).

Tiers:
  - Tier 1 (`Steerer`): reactive WASD + jump steering using camera CFrame
    basis vectors and `rbx.key_down` / `rbx.key_up`.
  - Tier 2 (`GridMap25D`): 2.5D heightfield grid with 8-dir A*, diagonal
    corner-cutting guard, jump/drop edges, LOS smoothing, and pure-stdlib
    debug PNG export.
  - Tier 3 (`SurfaceGraph3D`): 3D walkable top-face sampling graph handling
    stacked floors, bridges over rooms, stairs, and jump gaps.

`Navigator` provides a high-level facade wrapping `workspace_parts` snapshots,
auto mode selection, steering, and stall replanning.
"""

from __future__ import annotations

import heapq
import math
import struct
import time
import weakref
import zlib
from dataclasses import dataclass
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class Waypoint:
    """World-space navigation target."""

    x: float
    y: float
    z: float
    jump: bool = False
    double_jump: bool = False
    climb: bool = False
    swim: bool = False
    platform: str | None = None


@dataclass(frozen=True)
class FollowResult:
    """Outcome returned by `Steerer.follow_path`."""

    reached: bool
    reached_frontier: bool = False
    blocked_point: tuple[float, float, float] | None = None
    waypoints_reached: int = 0


def groups_collide(
    collision_groups: dict[str, Any] | None,
    group_a: int,
    group_b: int,
) -> bool:
    """Return whether `group_a` collides with `group_b` using a `collision_groups()` table."""
    if not collision_groups:
        return True
    groups = collision_groups.get("groups")
    if not isinstance(groups, list):
        return True
    for entry in groups:
        if entry.get("id") == group_a:
            mask = int(entry.get("mask", 0xFFFFFFFF))
            return bool(mask & (1 << (group_b & 31)))
    return True


def is_solid(
    part: dict[str, Any],
    *,
    collider_group: int | None = None,
    collision_groups: dict[str, Any] | None = None,
) -> bool:
    """Return whether a `workspace_parts` dict should be treated as solid."""
    cc = part.get("canCollide")
    solid = cc if isinstance(cc, bool) else (float(part.get("transparency", 0.0)) < 0.99)
    if not solid:
        return False
    if collider_group is not None and collision_groups is not None:
        part_cg = int(part.get("collisionGroupId", 0))
        if not groups_collide(collision_groups, collider_group, part_cg):
            return False
    return True


def terrain_voxels_to_obbs(
    voxels: list[dict[str, Any]] | None,
    solid_threshold: float = 0.25,
) -> tuple[list[OBB], list[dict[str, Any]]]:
    """Convert `terrain_voxels()` dicts into `(solid_obbs, water_voxels)`.

    Solid voxels become axis-aligned `OBB`s spanning `[x-2, x+2] × [y-2, y-2+4*occ] × [z-2, z+2]`.
    Water voxels (with low solid occupancy) are returned separately so they are
    treated as swimmable rather than solid walls.
    """
    solid_obbs: list[OBB] = []
    water_voxels: list[dict[str, Any]] = []
    if not voxels:
        return solid_obbs, water_voxels
    ident = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
    for v in voxels:
        occ = float(v.get("occupancy", 0.0))
        w_occ = float(v.get("waterOccupancy", 0.0))
        x = float(v["x"])
        y = float(v["y"])
        z = float(v["z"])
        if occ >= solid_threshold:
            occ_c = min(1.0, max(0.0, occ))
            h = 4.0 * occ_c
            cy = (y - 2.0) + 0.5 * h
            mat = str(v.get("material", "Terrain"))
            solid_obbs.append(
                OBB(
                    center=(x, cy, z),
                    rotation=ident,
                    size=(4.0, h, 4.0),
                    class_name="Terrain",
                    can_collide=True,
                    transparency=0.0,
                    path=f"Workspace.Terrain:{mat}({x:.0f},{y:.0f},{z:.0f})",
                )
            )
        if w_occ >= solid_threshold and occ < 0.5:
            water_voxels.append(v)
    return solid_obbs, water_voxels


def _expand_parts_to_obbs(
    parts: list[dict[str, Any]] | list[OBB],
    *,
    terrain_voxels: list[dict[str, Any]] | None = None,
    collider_group: int | None = None,
    collision_groups: dict[str, Any] | None = None,
) -> tuple[list[OBB], list[dict[str, Any]]]:
    obbs: list[OBB] = []
    for p in parts:
        if isinstance(p, OBB):
            obbs.append(p)
        elif is_solid(p, collider_group=collider_group, collision_groups=collision_groups):
            obbs.extend(OBB.from_part_hulls(p))
    t_obbs, water_voxels = terrain_voxels_to_obbs(terrain_voxels)
    obbs.extend(t_obbs)
    return obbs, water_voxels


class OBB:
    """Oriented bounding box representing a Roblox `BasePart` (or `WedgePart`)."""

    __slots__ = (
        "path",
        "class_name",
        "cx",
        "cy",
        "cz",
        "rot",
        "hx",
        "hy",
        "hz",
        "can_collide",
        "transparency",
        "aabb_min_x",
        "aabb_min_y",
        "aabb_min_z",
        "aabb_max_x",
        "aabb_max_y",
        "aabb_max_z",
        "planes",
    )

    def __init__(
        self,
        center: tuple[float, float, float],
        rotation: list[float] | tuple[float, ...],
        size: tuple[float, float, float],
        class_name: str = "Part",
        can_collide: bool | None = True,
        transparency: float = 0.0,
        path: str = "",
        planes: list[tuple[float, float, float, float]] | None = None,
    ) -> None:
        self.path = path
        self.class_name = class_name
        self.cx, self.cy, self.cz = float(center[0]), float(center[1]), float(center[2])
        self.rot = tuple(float(v) for v in rotation)
        if len(self.rot) != 9:
            raise ValueError(f"OBB rotation must have 9 floats, got {len(self.rot)}")
        self.hx = max(0.0, float(size[0]) * 0.5)
        self.hy = max(0.0, float(size[1]) * 0.5)
        self.hz = max(0.0, float(size[2]) * 0.5)
        self.can_collide = can_collide
        self.transparency = float(transparency)
        self.planes = planes

        m11, m12, m13, m21, m22, m23, m31, m32, m33 = self.rot
        ax = abs(m11) * self.hx + abs(m12) * self.hy + abs(m13) * self.hz
        ay = abs(m21) * self.hx + abs(m22) * self.hy + abs(m23) * self.hz
        az = abs(m31) * self.hx + abs(m32) * self.hy + abs(m33) * self.hz
        self.aabb_min_x = self.cx - ax
        self.aabb_max_x = self.cx + ax
        self.aabb_min_y = self.cy - ay
        self.aabb_max_y = self.cy + ay
        self.aabb_min_z = self.cz - az
        self.aabb_max_z = self.cz + az

    @classmethod
    def from_part(cls, part: dict[str, Any]) -> "OBB":
        pos = part["position"]
        size = part["size"]
        rot = part.get("rotation", [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])
        return cls(
            center=(pos["x"], pos["y"], pos["z"]),
            rotation=rot,
            size=(size["x"], size["y"], size["z"]),
            class_name=str(part.get("class", "Part")),
            can_collide=part.get("canCollide"),
            transparency=float(part.get("transparency", 0.0)),
            path=str(part.get("path", "")),
        )

    @classmethod
    def from_part_hulls(cls, part: dict[str, Any]) -> list["OBB"]:
        """Expand a `workspace_parts` dict into its world-space convex hull `OBB`s.

        Falls back to a single full-part `OBB` when `collisionHulls` is absent or empty.
        """
        hulls = part.get("collisionHulls")
        if not hulls:
            return [cls.from_part(part)]
        pos = part["position"]
        px, py, pz = float(pos["x"]), float(pos["y"]), float(pos["z"])
        rot = tuple(float(v) for v in part.get("rotation", [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]))
        m11, m12, m13, m21, m22, m23, m31, m32, m33 = rot
        path = str(part.get("path", ""))
        cc = part.get("canCollide")
        tr = float(part.get("transparency", 0.0))
        out: list[OBB] = []
        for idx, hull in enumerate(hulls):
            mn = hull["min"]
            mx = hull["max"]
            sx = max(0.0, float(mx["x"]) - float(mn["x"]))
            sy = max(0.0, float(mx["y"]) - float(mn["y"]))
            sz = max(0.0, float(mx["z"]) - float(mn["z"]))
            if sx <= 0.0 or sy <= 0.0 or sz <= 0.0:
                continue
            lcx = 0.5 * (float(mn["x"]) + float(mx["x"]))
            lcy = 0.5 * (float(mn["y"]) + float(mx["y"]))
            lcz = 0.5 * (float(mn["z"]) + float(mx["z"]))
            wcx = px + m11 * lcx + m12 * lcy + m13 * lcz
            wcy = py + m21 * lcx + m22 * lcy + m23 * lcz
            wcz = pz + m31 * lcx + m32 * lcy + m33 * lcz
            raw_planes = hull.get("planes")
            shifted_planes: list[tuple[float, float, float, float]] | None = None
            if raw_planes:
                shifted_planes = [
                    (
                        float(pl[0]),
                        float(pl[1]),
                        float(pl[2]),
                        float(pl[3]) - (float(pl[0]) * lcx + float(pl[1]) * lcy + float(pl[2]) * lcz),
                    )
                    for pl in raw_planes
                ]
            out.append(
                cls(
                    center=(wcx, wcy, wcz),
                    rotation=rot,
                    size=(sx, sy, sz),
                    class_name="Part",
                    can_collide=cc,
                    transparency=tr,
                    path=f"{path}#hull{idx}",
                    planes=shifted_planes,
                )
            )
        return out if out else [cls.from_part(part)]

    def world_to_local(self, x: float, y: float, z: float) -> tuple[float, float, float]:
        dx = x - self.cx
        dy = y - self.cy
        dz = z - self.cz
        m11, m12, m13, m21, m22, m23, m31, m32, m33 = self.rot
        # R^T * d
        return (
            m11 * dx + m21 * dy + m31 * dz,
            m12 * dx + m22 * dy + m32 * dz,
            m13 * dx + m23 * dy + m33 * dz,
        )

    def local_to_world(self, lx: float, ly: float, lz: float) -> tuple[float, float, float]:
        m11, m12, m13, m21, m22, m23, m31, m32, m33 = self.rot
        # c + R * l
        return (
            self.cx + m11 * lx + m12 * ly + m13 * lz,
            self.cy + m21 * lx + m22 * ly + m23 * lz,
            self.cz + m31 * lx + m32 * ly + m33 * lz,
        )

    def _wedge_contains_local(self, lx: float, ly: float, lz: float, eps: float = 1e-5) -> bool:
        """Return True if local point is inside a Roblox WedgePart.

        Front face (`-Z`) is low (`-hy`), back face (`+Z`) is high (`+hy`).
        """
        if abs(lx) > self.hx + eps or abs(ly) > self.hy + eps or abs(lz) > self.hz + eps:
            return False
        if self.hz < 1e-6 or self.hy < 1e-6:
            return True
        return self.hz * ly - self.hy * lz <= eps * (self.hz + self.hy)

    def top_y_at(self, x: float, z: float) -> float | None:
        """Return highest world Y on this OBB at `(x, z)`, or None if missed."""
        eps = 1e-5
        if (
            x < self.aabb_min_x - eps
            or x > self.aabb_max_x + eps
            or z < self.aabb_min_z - eps
            or z > self.aabb_max_z + eps
        ):
            return None

        m22 = self.rot[4]
        # Fast path for upright parts without convex half-space planes (covers ~95% of world geometry).
        if abs(m22) > 0.999 and not self.planes:
            lx, _, lz = self.world_to_local(x, self.cy, z)
            if abs(lx) > self.hx + eps or abs(lz) > self.hz + eps:
                return None
            if self.class_name == "WedgePart" and m22 > 0.0 and self.hz > 1e-6:
                slope_y = self.hy * max(-1.0, min(1.0, lz / self.hz))
                return self.cy + slope_y
            return self.cy + self.hy

        # General rotated OBB: intersect vertical ray p(t) = (x, cy + t, z) with local box.
        l0x, l0y, l0z = self.world_to_local(x, self.cy, z)
        dx, dy, dz = self.rot[3], self.rot[4], self.rot[5]  # R^T * (0, 1, 0)
        t_min = -math.inf
        t_max = math.inf
        for l0, d, h in ((l0x, dx, self.hx), (l0y, dy, self.hy), (l0z, dz, self.hz)):
            if abs(d) < 1e-9:
                if abs(l0) > h + eps:
                    return None
            else:
                t1 = (-h - l0) / d
                t2 = (h - l0) / d
                if t1 > t2:
                    t1, t2 = t2, t1
                if t1 > t_min:
                    t_min = t1
                if t2 < t_max:
                    t_max = t2
                if t_min > t_max:
                    return None

        if self.class_name == "WedgePart":
            # Clip interval against half-space hz * ly - hy * lz <= 0.
            c0 = self.hz * l0y - self.hy * l0z
            cd = self.hz * dy - self.hy * dz
            if abs(cd) < 1e-9:
                if c0 > eps * (self.hz + self.hy):
                    return None
            else:
                t_plane = -c0 / cd
                if cd > 0.0:
                    t_max = min(t_max, t_plane)
                else:
                    t_min = max(t_min, t_plane)
                if t_min > t_max:
                    return None

        if self.planes:
            for nx, ny, nz, d in self.planes:
                c0 = nx * l0x + ny * l0y + nz * l0z - d
                cd = nx * dx + ny * dy + nz * dz
                if abs(cd) < 1e-9:
                    if c0 > eps:
                        return None
                else:
                    t_plane = -c0 / cd
                    if cd > 0.0:
                        t_max = min(t_max, t_plane)
                    else:
                        t_min = max(t_min, t_plane)
                    if t_min > t_max + eps:
                        return None

        return self.cy + t_max

    def sphere_intersects(self, x: float, y: float, z: float, radius: float) -> bool:
        """Return True if sphere `(x, y, z, radius)` intersects this OBB."""
        if (
            x + radius < self.aabb_min_x
            or x - radius > self.aabb_max_x
            or y + radius < self.aabb_min_y
            or y - radius > self.aabb_max_y
            or z + radius < self.aabb_min_z
            or z - radius > self.aabb_max_z
        ):
            return False
        lx, ly, lz = self.world_to_local(x, y, z)
        # Closest point on box in local space.
        qx = max(-self.hx, min(self.hx, lx))
        qy = max(-self.hy, min(self.hy, ly))
        qz = max(-self.hz, min(self.hz, lz))
        dx = lx - qx
        dy = ly - qy
        dz = lz - qz
        if dx * dx + dy * dy + dz * dz > radius * radius:
            return False
        if self.class_name == "WedgePart" and self.hz > 1e-6 and self.hy > 1e-6:
            # Distance from the closest point/center to the open half-space above the slope.
            # Normal of slope plane hz*y - hy*z = 0 points into empty air.
            nlen = math.hypot(self.hz, self.hy)
            signed = (self.hz * ly - self.hy * lz) / nlen
            if signed > radius:
                return False
        if self.planes:
            for nx, ny, nz, d in self.planes:
                if nx * lx + ny * ly + nz * lz - d > radius:
                    return False
        return True

    def blocks_capsule(
        self,
        x: float,
        z: float,
        foot_y: float,
        radius: float = 1.5,
        step_height: float = 2.2,
        head_height: float = 5.0,
    ) -> bool:
        """Return True if this OBB blocks an upright agent capsule above `foot_y`."""
        y_lo = foot_y + step_height
        y_hi = foot_y + head_height
        if (
            x + radius < self.aabb_min_x
            or x - radius > self.aabb_max_x
            or z + radius < self.aabb_min_z
            or z - radius > self.aabb_max_z
            or y_hi < self.aabb_min_y
            or y_lo > self.aabb_max_y
        ):
            return False
        # Sample bottom, middle, and top of the capsule torso/head band.
        r = max(0.05, radius)
        span = max(0.0, y_hi - y_lo)
        steps = max(2, int(math.ceil(span / max(r, 1.0))) + 1)
        for i in range(steps):
            t = i / (steps - 1) if steps > 1 else 0.5
            sy = y_lo + t * span
            if self.sphere_intersects(x, sy, z, r):
                return True
        return False


def _rot_dict_to_list(rot: dict[str, float] | list[float] | tuple[float, ...]) -> tuple[float, ...]:
    if isinstance(rot, dict):
        return (
            float(rot["m11"]),
            float(rot["m12"]),
            float(rot["m13"]),
            float(rot["m21"]),
            float(rot["m22"]),
            float(rot["m23"]),
            float(rot["m31"]),
            float(rot["m32"]),
            float(rot["m33"]),
        )
    return tuple(float(v) for v in rot)


def _pos_to_tuple(pos: dict[str, float] | tuple[float, float, float] | list[float] | Waypoint) -> tuple[float, float, float]:
    if isinstance(pos, Waypoint):
        return (pos.x, pos.y, pos.z)
    if isinstance(pos, dict):
        return (float(pos["x"]), float(pos["y"]), float(pos["z"]))
    return (float(pos[0]), float(pos[1]), float(pos[2]))


# ---------------------------------------------------------------------------
# Tier 1: Reactive Steering
# ---------------------------------------------------------------------------


def compute_move_keys(
    pos: tuple[float, float, float] | dict[str, float] | list[float],
    target: Waypoint | tuple[float, float, float] | dict[str, float],
    cam_rot: dict[str, float] | list[float] | tuple[float, ...],
    deadzone: float = 0.25,
) -> set[str]:
    """Compute held WASD keys to walk horizontally from `pos` toward `target`.

    Uses camera `CFrame` columns: `Forward = (-m13, -m33)`, `Right = (m11, m31)`.
    """
    px, _, pz = _pos_to_tuple(pos)
    tx, _, tz = _pos_to_tuple(target)
    dx = tx - px
    dz = tz - pz
    dist = math.hypot(dx, dz)
    if dist < 1e-6:
        return set()
    dir_x = dx / dist
    dir_z = dz / dist

    m11, _m12, m13, m21, _m22, m23, m31, _m32, m33 = _rot_dict_to_list(cam_rot)
    fx, fz = -m13, -m33
    flen = math.hypot(fx, fz)
    if flen < 1e-4:
        # Degenerate straight-up/down camera pitch: fall back to Up column projected.
        fx, fz = -m23, -m21
        flen = math.hypot(fx, fz)
    if flen < 1e-6:
        fx, fz = 0.0, -1.0
    else:
        fx /= flen
        fz /= flen

    rx, rz = m11, m31
    rlen = math.hypot(rx, rz)
    if rlen < 1e-6:
        # Right = Forward × Up(0,1,0) = (-fz, fx)
        rx, rz = -fz, fx
    else:
        rx /= rlen
        rz /= rlen

    fwd = dir_x * fx + dir_z * fz
    rgt = dir_x * rx + dir_z * rz

    keys: set[str] = set()
    if fwd > deadzone:
        keys.add("W")
    elif fwd < -deadzone:
        keys.add("S")
    if rgt > deadzone:
        keys.add("D")
    elif rgt < -deadzone:
        keys.add("A")
    return keys


def resolve_character_path(rbx: Any, player_name: str | None = None) -> str:
    """Resolve the DataModel path of a player's Character model.

    Prefers `Players.<name>.Character` (or `Players.LocalPlayer.Character`),
    which handles games that parent characters under custom folders such as
    `Workspace.Characters.<name>`. Falls back to `Workspace.<name>` only when
    the `Character` offset is unavailable or null.
    """
    query = f"Players.{player_name}.Character" if player_name else "Players.LocalPlayer.Character"
    try:
        ref = rbx.get(query)
        if isinstance(ref, dict):
            path = ref.get("path")
            if isinstance(path, str) and path:
                return path
    except Exception:
        pass
    if player_name:
        return f"Workspace.{player_name}"
    raise RuntimeError("could not resolve character path (pass player_name or char_path)")


def _camera_yaw(cam_rot: dict[str, float] | list[float] | tuple[float, ...]) -> float:
    _m11, _m12, m13, _m21, _m22, _m23, _m31, _m32, m33 = _rot_dict_to_list(cam_rot)
    return math.atan2(-m13, -m33)


def compute_yaw_error(
    pos: tuple[float, float, float] | dict[str, float] | list[float],
    target: Waypoint | tuple[float, float, float] | dict[str, float],
    cam_rot: dict[str, float] | list[float] | tuple[float, ...],
) -> float:
    """Return signed yaw angle (radians in `[-pi, pi]`) from camera forward to `target`."""
    px, _, pz = _pos_to_tuple(pos)
    tx, _, tz = _pos_to_tuple(target)
    dx = tx - px
    dz = tz - pz
    if math.hypot(dx, dz) < 1e-6:
        return 0.0
    cam_yaw = _camera_yaw(cam_rot)
    target_yaw = math.atan2(dx, dz)
    return (target_yaw - cam_yaw + math.pi) % (2.0 * math.pi) - math.pi


class SmoothCameraController:
    """Non-blocking, self-calibrating RMB camera steering controller.

    Estimates Roblox's live `px_per_rad` sensitivity online via EMA so turns run
    at natural human angular velocity (~430 deg/s peak) with smooth exponential
    ease-out and zero overshoot across any DPI/sensitivity setting.
    """

    _shared_px_per_rad: float = 1600.0

    def __init__(
        self,
        rbx: Any,
        *,
        engage_rad: float = 0.14,
        release_rad: float = 0.05,
        release_hold_s: float = 0.70,
        kp_omega: float = 7.5,
        max_omega: float = 7.5,
        max_step_px: int = 380,
        settle_s: float = 0.025,
    ) -> None:
        self.rbx = rbx
        self.engage_rad = float(engage_rad)
        self.release_rad = float(release_rad)
        self.release_hold_s = float(release_hold_s)
        self.kp_omega = float(kp_omega)
        self.max_omega = float(max_omega)
        self.max_step_px = int(max_step_px)
        self.settle_s = float(settle_s)
        self.px_per_rad: float = SmoothCameraController._shared_px_per_rad
        self.rmb_held = False
        self._lock_until = 0.0
        self._aligned_since: float | None = None
        self._last_tick_t: float | None = None
        self._last_step_dx: int = 0
        self._last_cam_yaw: float | None = None

    def update(
        self,
        now: float,
        pos: tuple[float, float, float] | dict[str, float] | list[float],
        target: Waypoint | tuple[float, float, float] | dict[str, float],
        cam_rot: dict[str, float] | list[float] | tuple[float, ...],
    ) -> bool:
        """Advance camera steering one frame. Returns True while actively turning."""
        if not (hasattr(self.rbx, "mouse_down") and hasattr(self.rbx, "mouse_up")):
            return False

        yaw_err = compute_yaw_error(pos, target, cam_rot)
        cam_yaw = _camera_yaw(cam_rot)
        abs_err = abs(yaw_err)

        # Online sensitivity calibration from the previous emitted delta.
        if (
            self.rmb_held
            and self._last_step_dx != 0
            and self._last_cam_yaw is not None
            and now >= self._lock_until
        ):
            actual_dyaw = (cam_yaw - self._last_cam_yaw + math.pi) % (2.0 * math.pi) - math.pi
            if (
                abs(self._last_step_dx) >= 20
                and abs(actual_dyaw) >= 0.012
                and self._last_step_dx * actual_dyaw < 0
            ):
                measured = abs(self._last_step_dx / actual_dyaw)
                measured = max(180.0, min(6000.0, measured))
                self.px_per_rad = 0.65 * self.px_per_rad + 0.35 * measured
                SmoothCameraController._shared_px_per_rad = self.px_per_rad
            self._last_step_dx = 0

        if not self.rmb_held:
            if abs_err <= self.engage_rad:
                return False
            has_ping = hasattr(self.rbx, "ping")
            pos_c = _get_window_center(self.rbx) if has_ping else None
            if pos_c is None and has_ping:
                try:
                    self.rbx.move(0, 0, relative=True)
                except Exception:
                    pass
                pos_c = _get_window_center(self.rbx)
                if pos_c is None:
                    return False
            if pos_c is not None:
                self.rbx.mouse_down("right", x=pos_c[0], y=pos_c[1])
            else:
                self.rbx.mouse_down("right")
            self.rmb_held = True
            self._lock_until = now + self.settle_s
            self._aligned_since = None
            self._last_tick_t = now
            self._last_step_dx = 0
            self._last_cam_yaw = cam_yaw
            return True

        # Keep RMB held smoothly across curves; release only after staying aligned.
        if abs_err < self.release_rad:
            self._last_tick_t = now
            self._last_cam_yaw = cam_yaw
            self._last_step_dx = 0
            if self._aligned_since is None:
                self._aligned_since = now
            elif (now - self._aligned_since) >= self.release_hold_s:
                self.release()
                return False
            return True

        self._aligned_since = None
        if now < self._lock_until:
            self._last_tick_t = now
            self._last_cam_yaw = cam_yaw
            return True

        dt = max(0.014, min(0.06, now - (self._last_tick_t if self._last_tick_t is not None else now - 0.02)))
        self._last_tick_t = now
        omega = max(-self.max_omega, min(self.max_omega, yaw_err * self.kp_omega))
        max_dyaw = abs_err * 0.72
        desired_dyaw = max(-max_dyaw, min(max_dyaw, omega * dt))
        step_dx = int(max(-self.max_step_px, min(self.max_step_px, round(-desired_dyaw * self.px_per_rad))))
        if step_dx != 0:
            if abs(step_dx) > 140:
                s1 = step_dx // 2
                s2 = step_dx - s1
                self.rbx.move(s1, 0, relative=True)
                time.sleep(0.004)
                self.rbx.move(s2, 0, relative=True)
            else:
                self.rbx.move(step_dx, 0, relative=True)
        self._last_step_dx = step_dx
        self._last_cam_yaw = cam_yaw
        return True

    def release(self) -> None:
        if self.rmb_held:
            self.rmb_held = False
            self._aligned_since = None
            self._last_step_dx = 0
            self._last_cam_yaw = None
            self._last_tick_t = None
            try:
                self.rbx.mouse_up("right")
            except Exception:
                pass


_window_centers: "weakref.WeakKeyDictionary[Any, tuple[tuple[int, int], float]]" = weakref.WeakKeyDictionary()
_WINDOW_CENTER_TTL_S = 2.0


def _valid_window_rect(left: Any, top: Any, width: Any, height: Any) -> bool:
    return (
        all(isinstance(v, (int, float)) for v in (left, top, width, height))
        and width >= 100
        and height >= 100
        and left > -20000
        and top > -20000
    )


def _get_window_center(rbx: Any) -> tuple[int, int] | None:
    """Return the screen-space center of the Roblox client window (short-TTL cached).

    Rejects Windows minimized sentinel coordinates (e.g. `(-32000, -32000)`) and
    tiny/degenerate rects without caching them.
    """
    now = time.monotonic()
    try:
        cached = _window_centers.get(rbx)
        if cached is not None and (now - cached[1]) < _WINDOW_CENTER_TTL_S:
            return cached[0]
    except TypeError:
        pass
    if not hasattr(rbx, "ping"):
        return None
    try:
        info = rbx.ping()
        win = info.get("window") if isinstance(info, dict) else None
        if not isinstance(win, dict):
            return None
        cl, ct, cw, ch = win.get("clientLeft"), win.get("clientTop"), win.get("clientWidth"), win.get("clientHeight")
        if _valid_window_rect(cl, ct, cw, ch):
            center = (int(round(cl + cw * 0.5)), int(round(ct + ch * 0.5)))
        else:
            l, t, w, h = win.get("left"), win.get("top"), win.get("width"), win.get("height")
            if _valid_window_rect(l, t, w, h):
                center = (int(round(l + w * 0.5)), int(round(t + h * 0.5)))
            else:
                return None
        try:
            _window_centers[rbx] = (center, now)
        except TypeError:
            pass
        return center
    except Exception:
        return None


def turn_camera_rmb(
    rbx: Any,
    dx_px: int,
    *,
    steps: int = 6,
    anchor: tuple[int, int] | None = None,
    settle_s: float = 0.035,
    step_delay_s: float = 0.010,
) -> None:
    """Rotate Roblox's third-person camera using a smooth right-mouse drag.

    Anchors the right-click inside the Roblox client window (supporting negative
    multi-monitor coordinates) and waits briefly so cursor-lock engages before
    emitting relative deltas. Never right-clicks outside Roblox if the window
    is minimized/invalid. Falls back to bare relative `rbx.move` when
    `mouse_down`/`mouse_up` are absent (e.g. mocks).
    """
    total = int(round(dx_px))
    if total == 0:
        return
    n = max(1, int(steps))
    if not (hasattr(rbx, "mouse_down") and hasattr(rbx, "mouse_up")):
        rbx.move(total, 0, relative=True)
        return
    pos = anchor
    if pos is None and hasattr(rbx, "ping"):
        pos = _get_window_center(rbx)
        if pos is None:
            # Give the session one chance to restore/focus Roblox, then re-query.
            try:
                rbx.move(0, 0, relative=True)
            except Exception:
                pass
            pos = _get_window_center(rbx)
            if pos is None:
                return
    base = total // n
    rem = total - base * n
    try:
        if pos is not None:
            rbx.mouse_down("right", x=pos[0], y=pos[1])
        else:
            rbx.mouse_down("right")
        if settle_s > 0:
            time.sleep(settle_s)
        for i in range(n):
            step = base + (1 if i < rem else 0) if rem > 0 else base + (-1 if i < -rem else 0)
            if step != 0:
                rbx.move(step, 0, relative=True)
            if step_delay_s > 0:
                time.sleep(step_delay_s)
        if step_delay_s > 0:
            time.sleep(0.015)
    finally:
        rbx.mouse_up("right")


def _do_double_jump(rbx: Any) -> None:
    rbx.key("Space", hold_ms=55, jitter_ms=10)
    time.sleep(0.20)
    rbx.key("Space", hold_ms=55, jitter_ms=10)


def _lookahead_point(
    px: float,
    pz: float,
    waypoints: list[Waypoint],
    wp_idx: int,
    lookahead: float = 10.0,
) -> tuple[float, float, float]:
    """Return a pure-pursuit point `lookahead` studs ahead along the remaining path."""
    if not waypoints:
        return (px, 0.0, pz)
    idx = max(0, min(wp_idx, len(waypoints) - 1))
    rem = max(0.5, float(lookahead))
    cx, cz = px, pz
    for i in range(idx, len(waypoints)):
        wp = waypoints[i]
        dx = wp.x - cx
        dz = wp.z - cz
        seg = math.hypot(dx, dz)
        if seg >= rem and seg > 1e-6:
            t = rem / seg
            return (cx + dx * t, wp.y, cz + dz * t)
        rem -= seg
        cx, cz = wp.x, wp.z
    last = waypoints[-1]
    return (last.x, last.y, last.z)


def _waypoint_passed(
    px: float,
    py: float,
    pz: float,
    wp: Waypoint,
    nxt: Waypoint,
) -> bool:
    if wp.jump or wp.double_jump or wp.climb or nxt.jump or nxt.double_jump:
        return False
    y_ok = abs((py - 3.0) - wp.y) <= 5.5 or abs(py - wp.y) <= 6.5
    if not y_ok:
        return False
    wp_dist = math.hypot(wp.x - px, wp.z - pz)
    if wp_dist > 14.0:
        return False
    seg_x = nxt.x - wp.x
    seg_z = nxt.z - wp.z
    rel_x = px - wp.x
    rel_z = pz - wp.z
    dot = seg_x * rel_x + seg_z * rel_z
    nxt_dist = math.hypot(nxt.x - px, nxt.z - pz)
    seg_len = math.hypot(seg_x, seg_z)
    return dot > 0.0 and nxt_dist < seg_len + 2.0


class Steerer:
    """Tier 1 reactive WASD + jump controller over an `RbxClient` session."""

    @staticmethod
    def walk_to_direct(
        rbx: Any,
        player_name: str,
        target: Waypoint | tuple[float, float, float],
        tolerance: float = 3.0,
        timeout_s: float = 15.0,
        turn_camera: bool = False,
        jump_on_stuck: bool = True,
        poll_hz: float = 35.0,
        char_path: str | None = None,
        y_tolerance: float | None = None,
    ) -> bool:
        """Steer directly toward `target`, returning True if reached within `tolerance`."""
        wp = target if isinstance(target, Waypoint) else Waypoint(*target)
        cpath = char_path or resolve_character_path(rbx, player_name)
        hrp_path = f"{cpath}.HumanoidRootPart.Position"
        cam_path = "Workspace.CurrentCamera.CFrame"
        period = 1.0 / max(5.0, poll_hz)

        held: set[str] = set()
        t_start = time.monotonic()
        last_check_t = t_start
        last_check_pos: tuple[float, float, float] | None = None
        last_cam_t = 0.0
        strafe_sign = 1
        pending_jump = wp.jump or wp.double_jump

        def sync_keys(desired: set[str]) -> None:
            for k in list(held - desired):
                rbx.key_up(k)
                held.remove(k)
            for k in desired - held:
                rbx.key_down(k)
                held.add(k)

        try:
            while time.monotonic() - t_start < timeout_s:
                t_loop = time.monotonic()
                pos = rbx.get(hrp_path)
                cf = rbx.get(cam_path)
                if not pos or not cf:
                    time.sleep(period)
                    continue
                px, py, pz = float(pos["x"]), float(pos["y"]), float(pos["z"])
                goal_wp = wp
                if wp.platform:
                    plat_pos = rbx.get(f"{wp.platform}.Position")
                    if plat_pos:
                        plat_x = float(plat_pos["x"])
                        plat_y = float(plat_pos["y"]) + 0.5
                        plat_z = float(plat_pos["z"])
                        plat_dist = math.hypot(plat_x - px, plat_z - pz)
                        goal_wp = Waypoint(
                            plat_x,
                            plat_y,
                            plat_z,
                            jump=wp.jump,
                            double_jump=wp.double_jump,
                            platform=wp.platform,
                        )
                        # If the moving platform temporarily swung too far to jump, wait in place.
                        if plat_dist > 8.5:
                            sync_keys(set())
                            elapsed = time.monotonic() - t_loop
                            if elapsed < period:
                                time.sleep(period - elapsed)
                            continue
                hdist = math.hypot(goal_wp.x - px, goal_wp.z - pz)
                if goal_wp.climb:
                    if hdist <= tolerance and abs(py - goal_wp.y) <= (y_tolerance or 2.5):
                        return True
                elif y_tolerance is not None:
                    if hdist <= tolerance and abs(py - goal_wp.y) <= y_tolerance:
                        return True
                elif hdist <= tolerance:
                    return True

                if pending_jump and not goal_wp.climb and hdist <= 6.5:
                    pending_jump = False
                    if goal_wp.double_jump:
                        _do_double_jump(rbx)
                    else:
                        rbx.key("Space", hold_ms=55, jitter_ms=10)

                if turn_camera and (t_loop - last_cam_t) >= 0.12:
                    yaw_err = compute_yaw_error((px, py, pz), goal_wp, cf["rotation"])
                    if abs(yaw_err) > 0.35:
                        last_cam_t = t_loop
                        dx_px = int(max(-300, min(300, round(-yaw_err * 350.0))))
                        turn_camera_rmb(rbx, dx_px, steps=5)

                desired = compute_move_keys((px, py, pz), goal_wp, cf["rotation"])
                sync_keys(desired)

                # Stuck detector: less than 0.8 studs progress (horizontal or vertical) in 0.45s.
                if jump_on_stuck and not goal_wp.climb:
                    if last_check_pos is None:
                        last_check_pos = (px, py, pz)
                        last_check_t = t_loop
                    elif t_loop - last_check_t >= 0.45:
                        moved = math.hypot(px - last_check_pos[0], pz - last_check_pos[2])
                        vmoved = abs(py - last_check_pos[1])
                        last_check_pos = (px, py, pz)
                        last_check_t = t_loop
                        if moved < 0.8 and vmoved < 0.8:
                            strafe_key = "D" if strafe_sign > 0 else "A"
                            strafe_sign = -strafe_sign
                            rbx.key("Space", hold_ms=50, jitter_ms=10)
                            sync_keys(desired | {strafe_key})
                            time.sleep(0.18)

                elapsed = time.monotonic() - t_loop
                if elapsed < period:
                    time.sleep(period - elapsed)
            return False
        finally:
            for k in list(held):
                try:
                    rbx.key_up(k)
                except Exception:
                    pass
            held.clear()

    @staticmethod
    def follow_path(
        rbx: Any,
        player_name: str,
        waypoints: list[Waypoint],
        *,
        goal: tuple[float, float, float] | None = None,
        tolerance: float = 3.5,
        y_tolerance: float | None = None,
        cell_size: float = 2.0,
        timeout_s: float = 20.0,
        turn_camera: bool = False,
        jump_on_stuck: bool = True,
        poll_hz: float = 30.0,
        char_path: str | None = None,
    ) -> FollowResult:
        """Follow a full waypoint route with ONE persistent WASD key state.

        Scales intermediate tolerances with live `Humanoid.WalkSpeed`, advances
        past overshot waypoints, triggers single/double jumps near takeoff ledges,
        and reports a `blocked_point` when stalled so callers can replan around it.
        """
        if not waypoints:
            return FollowResult(reached=False, waypoints_reached=0)

        cpath = char_path or resolve_character_path(rbx, player_name)
        hrp_path = f"{cpath}.HumanoidRootPart.Position"
        cam_path = "Workspace.CurrentCamera.CFrame"
        final_goal = goal if goal is not None else (waypoints[-1].x, waypoints[-1].y, waypoints[-1].z)
        eff_y_tol = max(6.5, tolerance) if y_tolerance is None else float(y_tolerance)

        walk_speed = 16.0
        try:
            ws = rbx.get(f"{cpath}.Humanoid.WalkSpeed")
            if isinstance(ws, (int, float)) and ws > 1.0:
                walk_speed = float(ws)
        except Exception:
            pass
        base_wp_tol = max(3.5, min(7.0, walk_speed * 0.16), cell_size * 2.2)

        period = 1.0 / max(5.0, poll_hz)
        deadline = time.monotonic() + max(0.25, timeout_s)
        held: set[str] = set()
        wp_idx = 0
        jumped_wp: set[int] = set()
        last_check_t = time.monotonic()
        last_check_pos: tuple[float, float, float] | None = None
        last_jump_t = 0.0
        last_climb_latch_t = 0.0
        stall_count = 0
        cam_ctrl = SmoothCameraController(rbx)

        def sync_keys(desired: set[str]) -> None:
            for k in list(held - desired):
                rbx.key_up(k)
                held.remove(k)
            for k in desired - held:
                rbx.key_down(k)
                held.add(k)

        def release_rmb() -> None:
            cam_ctrl.release()

        try:
            while time.monotonic() < deadline:
                t_loop = time.monotonic()
                pos = rbx.get(hrp_path)
                cf = rbx.get(cam_path)
                if not pos or not cf:
                    time.sleep(period)
                    continue
                px, py, pz = float(pos["x"]), float(pos["y"]), float(pos["z"])

                goal_hdist = math.hypot(final_goal[0] - px, final_goal[2] - pz)
                goal_dy = abs(final_goal[1] - py)
                if goal_hdist <= tolerance and goal_dy <= eff_y_tol:
                    return FollowResult(reached=True, waypoints_reached=len(waypoints))

                # Advance past reached or overshot intermediate waypoints.
                n_wps = len(waypoints)
                while wp_idx < n_wps - 1:
                    wp = waypoints[wp_idx]
                    nxt = waypoints[wp_idx + 1]
                    next_is_jump = nxt.jump or nxt.double_jump
                    eff_tol = 3.0 if next_is_jump else (2.6 if wp.climb else base_wp_tol)
                    hdist = math.hypot(wp.x - px, wp.z - pz)
                    if wp.climb:
                        if hdist <= eff_tol and (py >= wp.y - 1.5 or abs(py - wp.y) <= 2.5):
                            wp_idx += 1
                            continue
                        break
                    if wp.platform and nxt.platform != wp.platform:
                        # Do not leave a moving platform before it nears the exit ledge.
                        nxt_dist = math.hypot(px - nxt.x, pz - nxt.z)
                        if nxt_dist > 9.5:
                            plat_pos_chk = rbx.get(f"{wp.platform}.Position")
                            if plat_pos_chk:
                                p_to_nxt = math.hypot(
                                    float(plat_pos_chk["x"]) - nxt.x,
                                    float(plat_pos_chk["z"]) - nxt.z,
                                )
                                if p_to_nxt > 9.5:
                                    break
                    y_ok = abs((py - 3.0) - wp.y) <= 5.5 or abs(py - wp.y) <= 6.5
                    if (hdist <= eff_tol and y_ok) or _waypoint_passed(px, py, pz, wp, nxt):
                        wp_idx += 1
                    else:
                        break

                active = waypoints[wp_idx]
                target_wp = active
                is_last = wp_idx == n_wps - 1
                waiting_or_riding = False
                steer_target: tuple[float, float, float] | Waypoint = active

                if active.platform:
                    plat_pos = rbx.get(f"{active.platform}.Position")
                    if plat_pos:
                        plx, ply, plz = float(plat_pos["x"]), float(plat_pos["y"]) + 0.5, float(plat_pos["z"])
                        plat_dist = math.hypot(plx - px, plz - pz)
                        target_wp = Waypoint(
                            plx,
                            ply,
                            plz,
                            jump=active.jump,
                            double_jump=active.double_jump,
                            climb=active.climb,
                            swim=active.swim,
                            platform=active.platform,
                        )
                        steer_target = target_wp
                        if plat_dist > 8.5:
                            waiting_or_riding = True
                            sync_keys(set())
                            release_rmb()
                            last_check_pos = None
                            last_check_t = t_loop
                            stall_count = 0
                            elapsed = time.monotonic() - t_loop
                            if elapsed < period:
                                time.sleep(period - elapsed)
                            continue
                        if not is_last and waypoints[wp_idx + 1].platform != active.platform:
                            nxt_after = waypoints[wp_idx + 1]
                            p_to_nxt = math.hypot(plx - nxt_after.x, plz - nxt_after.z)
                            if plat_dist <= 5.5 and p_to_nxt > 9.5:
                                waiting_or_riding = True
                                last_check_pos = None
                                last_check_t = t_loop
                                stall_count = 0
                                if plat_dist <= 2.2:
                                    sync_keys(set())
                                    release_rmb()
                                    elapsed = time.monotonic() - t_loop
                                    if elapsed < period:
                                        time.sleep(period - elapsed)
                                    continue

                # When the final waypoint is only cell-center-snapped next to final_goal
                # (not a distant sliding-window frontier), steer all the way to final_goal
                # instead of stopping short and triggering a reached_frontier replan loop.
                last_to_goal = 0.0
                if is_last and not active.climb and not active.platform:
                    last_to_goal = math.hypot(final_goal[0] - active.x, final_goal[2] - active.z)
                    if last_to_goal <= max(tolerance, cell_size * 1.6):
                        target_wp = Waypoint(
                            final_goal[0],
                            final_goal[1],
                            final_goal[2],
                            jump=active.jump,
                            double_jump=active.double_jump,
                            climb=active.climb,
                            swim=active.swim,
                            platform=active.platform,
                        )
                        steer_target = final_goal

                active_hdist = math.hypot(target_wp.x - px, target_wp.z - pz)
                if is_last and active_hdist <= tolerance and abs(target_wp.y - py) <= eff_y_tol:
                    if goal_hdist <= tolerance and goal_dy <= eff_y_tol:
                        return FollowResult(reached=True, waypoints_reached=wp_idx + 1)
                    if last_to_goal > max(tolerance, cell_size * 1.6):
                        return FollowResult(
                            reached=False,
                            reached_frontier=True,
                            waypoints_reached=wp_idx + 1,
                        )

                # Intelligent TrussPart climbing: once latched onto the ladder, steer
                # horizontally toward the top exit ledge so WASD presses INTO the rungs.
                exit_wp: Waypoint | None = None
                if active.climb:
                    exit_idx = wp_idx
                    while exit_idx < n_wps - 1 and waypoints[exit_idx].climb:
                        exit_idx += 1
                    exit_wp = waypoints[exit_idx]
                    if active_hdist <= 2.2 and (exit_wp.x != active.x or exit_wp.z != active.z):
                        steer_target = exit_wp
                    else:
                        steer_target = active
                    if last_check_pos is None:
                        last_check_pos = (px, py, pz)
                        last_check_t = t_loop
                    elif t_loop - last_check_t >= 0.65:
                        vmoved = abs(py - last_check_pos[1])
                        last_check_pos = (px, py, pz)
                        last_check_t = t_loop
                        if vmoved < 0.5 and (t_loop - last_climb_latch_t) >= 0.8:
                            last_climb_latch_t = t_loop
                            steer_target = active
                            rbx.key("Space", hold_ms=55, jitter_ms=10)

                # Water exit assist when swimming toward a dry bank above us.
                if (
                    active.swim
                    and not is_last
                    and not waypoints[wp_idx + 1].swim
                    and waypoints[wp_idx + 1].y > py - 1.5
                    and active_hdist <= 5.5
                    and (t_loop - last_jump_t) >= 0.75
                ):
                    last_jump_t = t_loop
                    rbx.key("Space", hold_ms=65, jitter_ms=10)

                if (
                    wp_idx not in jumped_wp
                    and not target_wp.climb
                    and not target_wp.swim
                    and active_hdist <= 6.5
                    and (t_loop - last_jump_t) >= 0.55
                ):
                    if target_wp.double_jump:
                        jumped_wp.add(wp_idx)
                        last_jump_t = t_loop
                        _do_double_jump(rbx)
                    elif target_wp.jump:
                        jumped_wp.add(wp_idx)
                        last_jump_t = t_loop
                        rbx.key("Space", hold_ms=55, jitter_ms=10)

                # Continuous non-blocking self-calibrating RMB camera steering.
                cam_active = False
                if turn_camera:
                    if active.climb and exit_wp is not None:
                        cam_target: tuple[float, float, float] | Waypoint = exit_wp
                    elif active.platform:
                        cam_target = target_wp
                    else:
                        cam_target = _lookahead_point(px, pz, waypoints, wp_idx, lookahead=10.0)
                    cam_active = cam_ctrl.update(t_loop, (px, py, pz), cam_target, cf["rotation"])

                desired = compute_move_keys((px, py, pz), steer_target, cf["rotation"])
                sync_keys(desired)

                if jump_on_stuck and not target_wp.climb and not waiting_or_riding:
                    stall_win = 0.75 if active.swim else 0.45
                    if last_check_pos is None:
                        last_check_pos = (px, py, pz)
                        last_check_t = t_loop
                    elif t_loop - last_check_t >= stall_win:
                        moved = math.hypot(px - last_check_pos[0], pz - last_check_pos[2])
                        vmoved = abs(py - last_check_pos[1])
                        last_check_pos = (px, py, pz)
                        last_check_t = t_loop
                        if moved < 1.0 and vmoved < 1.0:
                            stall_count += 1
                            if stall_count == 1:
                                last_jump_t = t_loop
                                if (target_wp.y - py) > 4.5 and target_wp.double_jump:
                                    _do_double_jump(rbx)
                                else:
                                    rbx.key("Space", hold_ms=60, jitter_ms=10)
                            else:
                                dx = target_wp.x - px
                                dz = target_wp.z - pz
                                dlen = math.hypot(dx, dz) or 1.0
                                bp = (px + (dx / dlen) * 2.5, py, pz + (dz / dlen) * 2.5)
                                return FollowResult(
                                    reached=False,
                                    blocked_point=bp,
                                    waypoints_reached=wp_idx,
                                )
                        else:
                            stall_count = 0

                target_period = min(period, 0.02) if cam_active else period
                elapsed = time.monotonic() - t_loop
                if elapsed < target_period:
                    time.sleep(target_period - elapsed)
            return FollowResult(reached=False, waypoints_reached=wp_idx)
        finally:
            release_rmb()
            for k in list(held):
                try:
                    rbx.key_up(k)
                except Exception:
                    pass
            held.clear()


# ---------------------------------------------------------------------------
# Tier 2: 2.5D Heightfield Grid (A* + LOS smoothing + stdlib debug PNG)
# ---------------------------------------------------------------------------


def _write_rgb_png(path: str | Path, width: int, height: int, rgb_bytes: bytes) -> None:
    """Write an 8-bit RGB PNG using only Python stdlib (`struct` + `zlib`)."""
    def chunk(tag: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(tag + data) & 0xFFFFFFFF
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)

    raw_rows = bytearray()
    stride = width * 3
    for y in range(height):
        raw_rows.append(0)  # filter type 0 (None)
        raw_rows.extend(rgb_bytes[y * stride : (y + 1) * stride])

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    idat = zlib.compress(bytes(raw_rows), level=6)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) + chunk(b"IEND", b"")
    Path(path).write_bytes(png)


class GridMap25D:
    """Tier 2 2.5D heightfield navigation grid with 8-directional A*."""

    def __init__(
        self,
        origin_x: float,
        origin_z: float,
        cell_size: float,
        nx: int,
        nz: int,
        heights: list[float | None],
        obbs: list[OBB],
        agent_radius: float = 1.5,
        step_height: float = 2.2,
        jump_height: float = 7.2,
        head_height: float = 5.0,
        max_drop: float = 25.0,
        water_cells: set[tuple[int, int]] | None = None,
    ) -> None:
        self.origin_x = origin_x
        self.origin_z = origin_z
        self.cell_size = cell_size
        self.nx = nx
        self.nz = nz
        self.heights = heights
        self.obbs = obbs
        self.agent_radius = agent_radius
        self.step_height = step_height
        self.jump_height = jump_height
        self.head_height = head_height
        self.max_drop = max_drop
        self.water_cells: set[tuple[int, int]] = water_cells if water_cells is not None else set()

    @classmethod
    def build(
        cls,
        parts: list[dict[str, Any]] | list[OBB],
        bounds_min: tuple[float, float],
        bounds_max: tuple[float, float],
        cell_size: float = 2.0,
        agent_radius: float = 1.5,
        step_height: float = 2.2,
        jump_height: float = 7.2,
        head_height: float = 5.0,
        max_drop: float = 25.0,
        start_y: float | None = None,
        terrain_voxels: list[dict[str, Any]] | None = None,
        collider_group: int | None = None,
        collision_groups: dict[str, Any] | None = None,
    ) -> "GridMap25D":
        obbs, water_voxels = _expand_parts_to_obbs(
            parts,
            terrain_voxels=terrain_voxels,
            collider_group=collider_group,
            collision_groups=collision_groups,
        )

        min_x, min_z = float(bounds_min[0]), float(bounds_min[1])
        max_x, max_z = float(bounds_max[0]), float(bounds_max[1])
        nx = max(1, int(math.ceil((max_x - min_x) / cell_size)))
        nz = max(1, int(math.ceil((max_z - min_z) / cell_size)))

        # Bucket OBBs into grid cells via their expanded world AABB.
        buckets: list[list[OBB]] = [[] for _ in range(nx * nz)]
        pad = agent_radius
        for obb in obbs:
            ix0 = max(0, int(math.floor((obb.aabb_min_x - pad - min_x) / cell_size)))
            ix1 = min(nx - 1, int(math.floor((obb.aabb_max_x + pad - min_x) / cell_size)))
            iz0 = max(0, int(math.floor((obb.aabb_min_z - pad - min_z) / cell_size)))
            iz1 = min(nz - 1, int(math.floor((obb.aabb_max_z + pad - min_z) / cell_size)))
            for iz in range(iz0, iz1 + 1):
                row = iz * nx
                for ix in range(ix0, ix1 + 1):
                    buckets[row + ix].append(obb)

        heights: list[float | None] = [None] * (nx * nz)
        y_cap = (start_y + jump_height + step_height) if start_y is not None else math.inf
        for iz in range(nz):
            cz = min_z + (iz + 0.5) * cell_size
            row = iz * nx
            for ix in range(nx):
                cx = min_x + (ix + 0.5) * cell_size
                cands = buckets[row + ix]
                if not cands:
                    continue
                tops: list[float] = []
                for obb in cands:
                    ty = obb.top_y_at(cx, cz)
                    if ty is not None:
                        tops.append(ty)
                if not tops:
                    continue
                # Deduplicate close heights, sort descending (prefer reachable roof/floor).
                tops.sort(reverse=True)
                # Try surfaces within start_y context first, then any remaining.
                ordered = [t for t in tops if t <= y_cap] + [t for t in tops if t > y_cap]
                chosen: float | None = None
                for ty in ordered:
                    blocked = False
                    for obb in cands:
                        if obb.blocks_capsule(cx, cz, ty, radius=agent_radius, step_height=step_height, head_height=head_height):
                            blocked = True
                            break
                    if not blocked:
                        chosen = ty
                        break
                heights[row + ix] = chosen

        water_cells: set[tuple[int, int]] = set()
        if water_voxels:
            for wv in water_voxels:
                wx = float(wv["x"])
                wy = float(wv["y"])
                wz = float(wv["z"])
                w_occ = min(1.0, max(0.0, float(wv.get("waterOccupancy", 0.0))))
                surf_y = (wy - 2.0) + 4.0 * w_occ
                ix0 = max(0, int(math.floor((wx - 2.0 - min_x) / cell_size)))
                ix1 = min(nx - 1, int(math.floor((wx + 2.0 - min_x) / cell_size)))
                iz0 = max(0, int(math.floor((wz - 2.0 - min_z) / cell_size)))
                iz1 = min(nz - 1, int(math.floor((wz + 2.0 - min_z) / cell_size)))
                for iz in range(iz0, iz1 + 1):
                    row = iz * nx
                    for ix in range(ix0, ix1 + 1):
                        cur_h = heights[row + ix]
                        if cur_h is None or cur_h < surf_y - 0.5:
                            heights[row + ix] = surf_y
                            water_cells.add((ix, iz))

        return cls(
            origin_x=min_x,
            origin_z=min_z,
            cell_size=cell_size,
            nx=nx,
            nz=nz,
            heights=heights,
            obbs=obbs,
            agent_radius=agent_radius,
            step_height=step_height,
            jump_height=jump_height,
            head_height=head_height,
            max_drop=max_drop,
            water_cells=water_cells,
        )

    def world_to_cell(self, x: float, z: float) -> tuple[int, int]:
        ix = max(0, min(self.nx - 1, int(math.floor((x - self.origin_x) / self.cell_size))))
        iz = max(0, min(self.nz - 1, int(math.floor((z - self.origin_z) / self.cell_size))))
        return (ix, iz)

    def cell_center(self, ix: int, iz: int) -> tuple[float, float]:
        return (
            self.origin_x + (ix + 0.5) * self.cell_size,
            self.origin_z + (iz + 0.5) * self.cell_size,
        )

    def height_at(self, ix: int, iz: int) -> float | None:
        if 0 <= ix < self.nx and 0 <= iz < self.nz:
            return self.heights[iz * self.nx + ix]
        return None

    def _nearest_walkable(self, ix: int, iz: int, max_ring: int = 4) -> tuple[int, int] | None:
        if self.height_at(ix, iz) is not None:
            return (ix, iz)
        best: tuple[float, tuple[int, int]] | None = None
        for r in range(1, max_ring + 1):
            for dz in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if max(abs(dx), abs(dz)) != r:
                        continue
                    cx, cz = ix + dx, iz + dz
                    if self.height_at(cx, cz) is not None:
                        d = dx * dx + dz * dz
                        if best is None or d < best[0]:
                            best = (d, (cx, cz))
            if best is not None:
                return best[1]
        return None

    def _has_line_of_sight(self, a: tuple[int, int], b: tuple[int, int]) -> bool:
        ax, az = self.cell_center(a[0], a[1])
        bx, bz = self.cell_center(b[0], b[1])
        ah = self.height_at(a[0], a[1])
        bh = self.height_at(b[0], b[1])
        if ah is None or bh is None or abs(bh - ah) > self.step_height:
            return False
        dist = math.hypot(bx - ax, bz - az)
        steps = max(2, int(math.ceil(dist / (self.cell_size * 0.5))))
        prev_h = ah
        for i in range(1, steps + 1):
            t = i / steps
            sx = ax + t * (bx - ax)
            sz = az + t * (bz - az)
            ix, iz = self.world_to_cell(sx, sz)
            h = self.height_at(ix, iz)
            if h is None or abs(h - prev_h) > self.step_height:
                return False
            prev_h = h
        return True

    def _smooth(self, cells: list[tuple[int, int]], jump_flags: list[bool]) -> list[Waypoint]:
        if len(cells) <= 2:
            out_short: list[Waypoint] = []
            for c, j in zip(cells, jump_flags):
                cx, cz = self.cell_center(c[0], c[1])
                cy = self.heights[c[1] * self.nx + c[0]] or 0.0
                out_short.append(Waypoint(cx, cy, cz, jump=j))
            return out_short
        kept = [0]
        i = 0
        n = len(cells)
        while i < n - 1:
            # Never skip across a jump waypoint.
            best = i + 1
            for j in range(i + 2, n):
                if jump_flags[j - 1] or jump_flags[j]:
                    break
                if self._has_line_of_sight(cells[i], cells[j]):
                    best = j
                else:
                    break
            kept.append(best)
            i = best
        out: list[Waypoint] = []
        for idx in kept:
            cx, cz = self.cell_center(cells[idx][0], cells[idx][1])
            cy = self.heights[cells[idx][1] * self.nx + cells[idx][0]] or 0.0
            out.append(Waypoint(cx, cy, cz, jump=jump_flags[idx]))
        return out

    def find_path(
        self,
        start: tuple[float, float, float] | Waypoint,
        goal: tuple[float, float, float] | Waypoint,
        smooth: bool = True,
    ) -> list[Waypoint] | None:
        """Find a path via 8-directional A*, or return None if unreachable."""
        sx, _, sz = _pos_to_tuple(start)
        gx, _, gz = _pos_to_tuple(goal)
        sc = self._nearest_walkable(*self.world_to_cell(sx, sz))
        gc = self._nearest_walkable(*self.world_to_cell(gx, gz))
        if sc is None or gc is None:
            return None
        if sc == gc:
            cx, cz = self.cell_center(gc[0], gc[1])
            return [Waypoint(cx, self.heights[gc[1] * self.nx + gc[0]] or 0.0, cz)]

        dirs = (
            (1, 0, 1.0),
            (-1, 0, 1.0),
            (0, 1, 1.0),
            (0, -1, 1.0),
            (1, 1, math.sqrt(2.0)),
            (1, -1, math.sqrt(2.0)),
            (-1, 1, math.sqrt(2.0)),
            (-1, -1, math.sqrt(2.0)),
        )
        # 2-cell jump offsets allow hopping across the 1-cell agent-radius moat
        # around jumpable ledges (e.g., a 5-stud platform) without clipping walls.
        jump_dirs = (
            (2, 0, 2.0),
            (-2, 0, 2.0),
            (0, 2, 2.0),
            (0, -2, 2.0),
        )

        def heuristic(ix: int, iz: int) -> float:
            return math.hypot(ix - gc[0], iz - gc[1]) * self.cell_size

        g_score: dict[tuple[int, int], float] = {sc: 0.0}
        came_from: dict[tuple[int, int], tuple[tuple[int, int], bool]] = {}
        heap: list[tuple[float, int, tuple[int, int]]] = [(heuristic(*sc), 0, sc)]
        closed: set[tuple[int, int]] = set()
        counter = 0

        while heap:
            _, _, cur = heapq.heappop(heap)
            if cur in closed:
                continue
            closed.add(cur)
            if cur == gc:
                cells: list[tuple[int, int]] = []
                jumps: list[bool] = []
                node = cur
                while node in came_from:
                    prev, is_jump = came_from[node]
                    cells.append(node)
                    jumps.append(is_jump)
                    node = prev
                cells.append(sc)
                jumps.append(False)
                cells.reverse()
                jumps.reverse()
                if smooth:
                    return self._smooth(cells, jumps)
                return [
                    Waypoint(
                        self.cell_center(c[0], c[1])[0],
                        self.heights[c[1] * self.nx + c[0]] or 0.0,
                        self.cell_center(c[0], c[1])[1],
                        jump=j,
                    )
                    for c, j in zip(cells, jumps)
                ]

            ch = self.heights[cur[1] * self.nx + cur[0]]
            if ch is None:
                continue
            cg = g_score[cur]

            for dx, dz, mult in dirs:
                nx_i, nz_i = cur[0] + dx, cur[1] + dz
                nh = self.height_at(nx_i, nz_i)
                if nh is None:
                    continue
                # Diagonal corner-cutting guard: both cardinal neighbors must be walkable.
                if dx != 0 and dz != 0:
                    h1 = self.height_at(cur[0] + dx, cur[1])
                    h2 = self.height_at(cur[0], cur[1] + dz)
                    if h1 is None or h2 is None:
                        continue
                    if (h1 - ch) > self.step_height or (h2 - ch) > self.step_height:
                        continue

                dy = nh - ch
                if dy > self.jump_height or dy < -self.max_drop:
                    continue
                is_jump = dy > self.step_height
                step_cost = mult * self.cell_size
                if (nx_i, nz_i) in self.water_cells:
                    step_cost *= 1.8
                if is_jump:
                    step_cost += 6.0 + dy * 1.2
                elif dy < -self.step_height:
                    step_cost += abs(dy) * 0.5
                ng = cg + step_cost
                nbr = (nx_i, nz_i)
                if ng < g_score.get(nbr, math.inf):
                    g_score[nbr] = ng
                    came_from[nbr] = (cur, is_jump)
                    counter += 1
                    heapq.heappush(heap, (ng + heuristic(nx_i, nz_i), counter, nbr))

            # Evaluate 2-cell jump-up / drop-down edges across a blocked moat cell.
            for dx, dz, mult in jump_dirs:
                nx_i, nz_i = cur[0] + dx, cur[1] + dz
                nh = self.height_at(nx_i, nz_i)
                if nh is None:
                    continue
                mid_i, mid_z = cur[0] + dx // 2, cur[1] + dz // 2
                if self.height_at(mid_i, mid_z) is not None:
                    continue
                dy = nh - ch
                if not (self.step_height < dy <= self.jump_height):
                    continue
                # Ensure the intermediate moat cell is not blocked above the target top.
                mcx, mcz = self.cell_center(mid_i, mid_z)
                apex_y = nh
                if any(
                    obb.blocks_capsule(
                        mcx, mcz, apex_y, radius=self.agent_radius * 0.6, step_height=0.2, head_height=self.head_height
                    )
                    for obb in self.obbs
                ):
                    continue
                step_cost = mult * self.cell_size + 6.0 + dy * 1.2
                ng = cg + step_cost
                nbr = (nx_i, nz_i)
                if ng < g_score.get(nbr, math.inf):
                    g_score[nbr] = ng
                    came_from[nbr] = (cur, True)
                    counter += 1
                    heapq.heappush(heap, (ng + heuristic(nx_i, nz_i), counter, nbr))
        return None

    def save_debug_png(
        self,
        path: str | Path,
        path_waypoints: list[Waypoint] | None = None,
        start: tuple[float, float, float] | Waypoint | None = None,
        goal: tuple[float, float, float] | Waypoint | None = None,
        scale: int = 4,
    ) -> None:
        """Export a top-down debug PNG (dark=blocked, teal=walkable, amber=path)."""
        valid_h = [h for h in self.heights if h is not None]
        h_min = min(valid_h) if valid_h else 0.0
        h_max = max(valid_h) if valid_h else 1.0
        h_span = max(1e-6, h_max - h_min)

        grid_rgb: list[tuple[int, int, int]] = [(30, 32, 38)] * (self.nx * self.nz)
        for idx, h in enumerate(self.heights):
            if h is not None:
                ix = idx % self.nx
                iz = idx // self.nx
                t = (h - h_min) / h_span
                if (ix, iz) in self.water_cells:
                    grid_rgb[idx] = (
                        int(35 + 40 * t),
                        int(110 + 70 * t),
                        int(195 + 55 * t),
                    )
                else:
                    grid_rgb[idx] = (
                        int(45 + 90 * t),
                        int(95 + 115 * t),
                        int(115 + 120 * t),
                    )

        if path_waypoints:
            for i in range(len(path_waypoints) - 1):
                a, b = path_waypoints[i], path_waypoints[i + 1]
                steps = max(2, int(math.ceil(math.hypot(b.x - a.x, b.z - a.z) / (self.cell_size * 0.5))))
                for s in range(steps + 1):
                    t = s / steps
                    ix, iz = self.world_to_cell(a.x + t * (b.x - a.x), a.z + t * (b.z - a.z))
                    grid_rgb[iz * self.nx + ix] = (255, 195, 40)
            for wp in path_waypoints:
                ix, iz = self.world_to_cell(wp.x, wp.z)
                grid_rgb[iz * self.nx + ix] = (255, 60, 220) if wp.jump else (255, 220, 80)

        if start is not None:
            sx, _, sz = _pos_to_tuple(start)
            ix, iz = self.world_to_cell(sx, sz)
            grid_rgb[iz * self.nx + ix] = (40, 240, 90)
        if goal is not None:
            gx, _, gz = _pos_to_tuple(goal)
            ix, iz = self.world_to_cell(gx, gz)
            grid_rgb[iz * self.nx + ix] = (255, 55, 55)

        sc = max(1, int(scale))
        w = self.nx * sc
        h = self.nz * sc
        buf = bytearray(w * h * 3)
        for iz in range(self.nz):
            row_off = iz * self.nx
            for sy in range(sc):
                py = iz * sc + sy
                base = py * w * 3
                for ix in range(self.nx):
                    r, g, b = grid_rgb[row_off + ix]
                    for sx in range(sc):
                        p = base + (ix * sc + sx) * 3
                        buf[p] = r
                        buf[p + 1] = g
                        buf[p + 2] = b
        _write_rgb_png(path, w, h, bytes(buf))


# ---------------------------------------------------------------------------
# Tier 3: 3D Multi-Level Surface Graph
# ---------------------------------------------------------------------------


class SurfaceGraph3D:
    """Tier 3 multi-level walkable surface graph (handles bridges, roofs, stairs)."""

    def __init__(
        self,
        nodes: list[tuple[float, float, float]],
        edges: list[list[tuple[int, float, bool]]],
        obbs: list[OBB],
        cell_size: float = 3.0,
    ) -> None:
        self.nodes = nodes
        self.edges = edges
        self.obbs = obbs
        self.cell_size = cell_size
        self._node_buckets: dict[tuple[int, int], list[int]] = {}
        bsize = max(1.0, cell_size * 2.0)
        self._bucket_size = bsize
        for idx, (x, _, z) in enumerate(nodes):
            key = (int(math.floor(x / bsize)), int(math.floor(z / bsize)))
            self._node_buckets.setdefault(key, []).append(idx)

    @classmethod
    def build(
        cls,
        parts: list[dict[str, Any]] | list[OBB],
        cell_size: float = 3.0,
        agent_radius: float = 1.5,
        step_height: float = 2.2,
        jump_height: float = 7.2,
        jump_gap: float = 10.0,
        max_drop: float = 25.0,
        head_height: float = 5.0,
        bounds_center: tuple[float, float, float] | None = None,
        bounds_radius: float | None = None,
        terrain_voxels: list[dict[str, Any]] | None = None,
        collider_group: int | None = None,
        collision_groups: dict[str, Any] | None = None,
    ) -> "SurfaceGraph3D":
        obbs, _water_voxels = _expand_parts_to_obbs(
            parts,
            terrain_voxels=terrain_voxels,
            collider_group=collider_group,
            collision_groups=collision_groups,
        )

        # Spatial hash of OBBs for fast capsule clearance checks.
        obb_bin = max(4.0, cell_size * 4.0)
        obb_buckets: dict[tuple[int, int], list[int]] = {}
        pad = agent_radius
        for idx, obb in enumerate(obbs):
            bx0 = int(math.floor((obb.aabb_min_x - pad) / obb_bin))
            bx1 = int(math.floor((obb.aabb_max_x + pad) / obb_bin))
            bz0 = int(math.floor((obb.aabb_min_z - pad) / obb_bin))
            bz1 = int(math.floor((obb.aabb_max_z + pad) / obb_bin))
            # Avoid blowing up huge Baseplates into tens of thousands of buckets.
            if (bx1 - bx0 + 1) * (bz1 - bz0 + 1) > 4000:
                continue
            for bz in range(bz0, bz1 + 1):
                for bx in range(bx0, bx1 + 1):
                    obb_buckets.setdefault((bx, bz), []).append(idx)
        huge_obbs = [
            idx
            for idx, obb in enumerate(obbs)
            if (
                int(math.floor((obb.aabb_max_x + pad) / obb_bin))
                - int(math.floor((obb.aabb_min_x - pad) / obb_bin))
                + 1
            )
            * (
                int(math.floor((obb.aabb_max_z + pad) / obb_bin))
                - int(math.floor((obb.aabb_min_z - pad) / obb_bin))
                + 1
            )
            > 4000
        ]

        def capsule_blocked(x: float, y: float, z: float, ignore_idx: int = -1) -> bool:
            bx = int(math.floor(x / obb_bin))
            bz = int(math.floor(z / obb_bin))
            for idx in obb_buckets.get((bx, bz), ()):
                if idx != ignore_idx and obbs[idx].blocks_capsule(
                    x, z, y, radius=agent_radius, step_height=step_height, head_height=head_height
                ):
                    return True
            for idx in huge_obbs:
                if idx != ignore_idx and obbs[idx].blocks_capsule(
                    x, z, y, radius=agent_radius, step_height=step_height, head_height=head_height
                ):
                    return True
            return False

        nodes: list[tuple[float, float, float]] = []
        max_samples_per_part = 2500

        for obb_idx, obb in enumerate(obbs):
            # Walkable top face check: local +Y normal must point upward enough (< 60° slope).
            up_y = obb.rot[4]
            if up_y < 0.5:
                continue
            # Clamp sampling range to bounds_radius in local space so huge floors
            # like 512x512 Baseplates keep fine `cell_size` density near start/goal.
            nx_half = obb.hx
            nz_half = obb.hz
            if nx_half * 2.0 < 0.5 or nz_half * 2.0 < 0.5:
                continue
            lx_min, lx_max = -nx_half, nx_half
            lz_min, lz_max = -nz_half, nz_half
            if bounds_center is not None and bounds_radius is not None:
                clx, _, clz = obb.world_to_local(*bounds_center)
                # Loose horizontal pad accounting for rotation/margin.
                r_pad = bounds_radius + cell_size
                lx_min = max(lx_min, clx - r_pad)
                lx_max = min(lx_max, clx + r_pad)
                lz_min = max(lz_min, clz - r_pad)
                lz_max = min(lz_max, clz + r_pad)
                if lx_min > lx_max or lz_min > lz_max:
                    continue
            span_local_x = lx_max - lx_min
            span_local_z = lz_max - lz_min
            step_x = max(cell_size, span_local_x / math.sqrt(max_samples_per_part))
            step_z = max(cell_size, span_local_z / math.sqrt(max_samples_per_part))

            count_x = max(1, int(math.floor(span_local_x / step_x)) + 1)
            count_z = max(1, int(math.floor(span_local_z / step_z)) + 1)
            if count_x == 1:
                xs = [(lx_min + lx_max) * 0.5]
            else:
                margin_x = min(agent_radius * 0.4, nx_half * 0.3)
                lo_x = max(lx_min, -nx_half + margin_x)
                hi_x = min(lx_max, nx_half - margin_x)
                xs = [lo_x + (hi_x - lo_x) * (i / (count_x - 1)) for i in range(count_x)]
            if count_z == 1:
                zs = [(lz_min + lz_max) * 0.5]
            else:
                margin_z = min(agent_radius * 0.4, nz_half * 0.3)
                lo_z = max(lz_min, -nz_half + margin_z)
                hi_z = min(lz_max, nz_half - margin_z)
                zs = [lo_z + (hi_z - lo_z) * (j / (count_z - 1)) for j in range(count_z)]

            for lz in zs:
                for lx in xs:
                    if obb.class_name == "WedgePart" and obb.hz > 1e-6:
                        ly = obb.hy * max(-1.0, min(1.0, lz / obb.hz))
                    else:
                        ly = obb.hy
                    wx, wy, wz = obb.local_to_world(lx, ly, lz)
                    if bounds_center is not None and bounds_radius is not None:
                        if math.hypot(wx - bounds_center[0], wz - bounds_center[2]) > bounds_radius:
                            continue
                    if not capsule_blocked(wx, wy, wz, ignore_idx=obb_idx):
                        nodes.append((wx, wy, wz))

        # Spatial hash for neighbor linking.
        link_range = max(jump_gap, cell_size * 2.0)
        bsize = max(1.0, link_range)
        buckets: dict[tuple[int, int], list[int]] = {}
        for idx, (x, _, z) in enumerate(nodes):
            key = (int(math.floor(x / bsize)), int(math.floor(z / bsize)))
            buckets.setdefault(key, []).append(idx)

        walk_range = cell_size * 1.65
        drop_range = cell_size * 2.0
        edges: list[list[tuple[int, float, bool]]] = [[] for _ in range(len(nodes))]

        for i, (ax, ay, az) in enumerate(nodes):
            bx = int(math.floor(ax / bsize))
            bz = int(math.floor(az / bsize))
            for dz_b in (-1, 0, 1):
                for dx_b in (-1, 0, 1):
                    for j in buckets.get((bx + dx_b, bz + dz_b), ()):
                        if i == j:
                            continue
                        cx, cy, cz = nodes[j]
                        hdist = math.hypot(cx - ax, cz - az)
                        if hdist < 0.05 or hdist > link_range:
                            continue
                        dy = cy - ay
                        if dy > jump_height or dy < -max_drop:
                            continue

                        mid_x = (ax + cx) * 0.5
                        mid_z = (az + cz) * 0.5
                        if hdist <= walk_range and -step_height <= dy <= step_height:
                            # Regular walk / step edge.
                            if not capsule_blocked(mid_x, max(ay, cy), mid_z):
                                edges[i].append((j, hdist + abs(dy) * 0.25, False))
                        elif hdist <= drop_range and -max_drop <= dy < -step_height:
                            # Drop-down edge (check horizontal takeoff + vertical landing clearance).
                            if not capsule_blocked(mid_x, ay, mid_z) and not capsule_blocked(cx, ay, cz):
                                edges[i].append((j, hdist + abs(dy) * 0.5, False))
                        elif hdist <= jump_gap and -2.0 <= dy <= jump_height:
                            # Jump edge (climb ledge or jump across horizontal gap).
                            apex_y = max(ay, cy) + 1.5
                            if not capsule_blocked(mid_x, apex_y, mid_z):
                                cost = hdist + 6.0 + max(0.0, dy) * 1.2 + max(0.0, hdist - walk_range) * 0.8
                                edges[i].append((j, cost, True))

        return cls(nodes=nodes, edges=edges, obbs=obbs, cell_size=cell_size)

    def has_overlapping_levels(self, pos: tuple[float, float, float], radius: float = 40.0) -> bool:
        """Return True if at least two walkable surfaces overlap vertically near `pos`."""
        px, _, pz = pos
        bins: dict[tuple[int, int], list[float]] = {}
        r2 = radius * radius
        for x, y, z in self.nodes:
            if (x - px) ** 2 + (z - pz) ** 2 > r2:
                continue
            key = (int(math.floor(x / max(1.0, self.cell_size))), int(math.floor(z / max(1.0, self.cell_size))))
            ys = bins.setdefault(key, [])
            for prev_y in ys:
                if abs(y - prev_y) >= 4.0:
                    return True
            ys.append(y)
        return False

    def _nearest_node(self, pos: tuple[float, float, float]) -> int | None:
        px, py, pz = pos
        bx = int(math.floor(px / self._bucket_size))
        bz = int(math.floor(pz / self._bucket_size))
        best: tuple[float, int] | None = None
        for r in range(0, 6):
            for dz_b in range(-r, r + 1):
                for dx_b in range(-r, r + 1):
                    if r > 0 and max(abs(dx_b), abs(dz_b)) != r:
                        continue
                    for idx in self._node_buckets.get((bx + dx_b, bz + dz_b), ()):
                        nx, ny, nz = self.nodes[idx]
                        score = math.hypot(nx - px, nz - pz) + 2.0 * abs(ny - py)
                        if best is None or score < best[0]:
                            best = (score, idx)
            if best is not None:
                return best[1]
        # Global fallback for sparse graphs.
        for idx, (nx, ny, nz) in enumerate(self.nodes):
            score = math.hypot(nx - px, nz - pz) + 2.0 * abs(ny - py)
            if best is None or score < best[0]:
                best = (score, idx)
        return best[1] if best is not None else None

    def find_path(
        self,
        start: tuple[float, float, float] | Waypoint,
        goal: tuple[float, float, float] | Waypoint,
    ) -> list[Waypoint] | None:
        """Find a 3D path via A*, or return None if unreachable."""
        if not self.nodes:
            return None
        s_idx = self._nearest_node(_pos_to_tuple(start))
        g_idx = self._nearest_node(_pos_to_tuple(goal))
        if s_idx is None or g_idx is None:
            return None
        if s_idx == g_idx:
            return [Waypoint(*self.nodes[g_idx])]

        gx, gy, gz = self.nodes[g_idx]

        def heuristic(idx: int) -> float:
            nx, ny, nz = self.nodes[idx]
            return math.sqrt((nx - gx) ** 2 + (ny - gy) ** 2 + (nz - gz) ** 2)

        g_score: dict[int, float] = {s_idx: 0.0}
        came_from: dict[int, tuple[int, bool]] = {}
        heap: list[tuple[float, int, int]] = [(heuristic(s_idx), 0, s_idx)]
        closed: set[int] = set()
        counter = 0

        while heap:
            _, _, cur = heapq.heappop(heap)
            if cur in closed:
                continue
            closed.add(cur)
            if cur == g_idx:
                out: list[Waypoint] = []
                node = cur
                while node in came_from:
                    prev, is_jump = came_from[node]
                    out.append(Waypoint(*self.nodes[node], jump=is_jump))
                    node = prev
                out.append(Waypoint(*self.nodes[s_idx], jump=False))
                out.reverse()
                return out
            cg = g_score[cur]
            for nbr, cost, is_jump in self.edges[cur]:
                if nbr in closed:
                    continue
                ng = cg + cost
                if ng < g_score.get(nbr, math.inf):
                    g_score[nbr] = ng
                    came_from[nbr] = (cur, is_jump)
                    counter += 1
                    heapq.heappush(heap, (ng + heuristic(nbr), counter, nbr))
        return None


# ---------------------------------------------------------------------------
# High-level Navigator Facade
# ---------------------------------------------------------------------------


class Navigator:
    """Combines `workspace_parts`, planner selection, steering, and replanning."""

    def __init__(self, rbx: Any, player_name: str | None = None) -> None:
        self.rbx = rbx
        self.player_name = player_name

    def _ensure_player_name(self) -> str:
        if not self.player_name:
            name = None
            try:
                name = self.rbx.get("Players.LocalPlayer.Name")
            except Exception:
                name = None
            if not name:
                # Fallback when `Players.LocalPlayer` offset is absent on this client:
                # pick the sole/first `Player` child under `Players`.
                try:
                    dump = self.rbx.tree(path="Players", depth=1)
                    players = [
                        c["name"]
                        for c in dump.get("root", {}).get("children", [])
                        if c.get("class") == "Player"
                    ]
                    if len(players) == 1:
                        name = players[0]
                    elif players:
                        # Prefer a player whose Character resolves via Player.Character or Workspace.
                        for cand in players:
                            try:
                                cpath = resolve_character_path(self.rbx, cand)
                                if self.rbx.exists(f"{cpath}.HumanoidRootPart"):
                                    name = cand
                                    break
                            except Exception:
                                pass
                except Exception:
                    name = None
            if not name:
                raise RuntimeError("could not resolve local player name (pass player_name=...)")
            self.player_name = str(name)
        return self.player_name

    def _ensure_character_path(self) -> str:
        pname = self._ensure_player_name()
        return resolve_character_path(self.rbx, pname)

    def _read_hrp_pos(self, player_name: str, char_path: str | None = None) -> tuple[float, float, float]:
        cpath = char_path or resolve_character_path(self.rbx, player_name)
        pos = self.rbx.get(f"{cpath}.HumanoidRootPart.Position")
        if not pos:
            raise RuntimeError(f"could not read {cpath}.HumanoidRootPart.Position")
        return (float(pos["x"]), float(pos["y"]), float(pos["z"]))

    def plan(
        self,
        start: tuple[float, float, float],
        goal: tuple[float, float, float],
        parts: list[dict[str, Any]],
        mode: str = "auto",
        cell_size: float = 2.0,
        debug_png: str | Path | None = None,
        terrain_voxels: list[dict[str, Any]] | None = None,
        collider_group: int | None = None,
        collision_groups: dict[str, Any] | None = None,
    ) -> list[Waypoint] | None:
        """Plan a path using `direct`, `grid25d`, `surface3d`, or `auto`."""
        if mode == "direct":
            return [Waypoint(*goal)]

        pad = 24.0
        bmin = (min(start[0], goal[0]) - pad, min(start[2], goal[2]) - pad)
        bmax = (max(start[0], goal[0]) + pad, max(start[2], goal[2]) + pad)

        if mode == "surface3d":
            graph = SurfaceGraph3D.build(
                parts,
                cell_size=max(cell_size, 3.0),
                bounds_center=((start[0] + goal[0]) * 0.5, (start[1] + goal[1]) * 0.5, (start[2] + goal[2]) * 0.5),
                bounds_radius=max(60.0, math.hypot(goal[0] - start[0], goal[2] - start[2]) * 0.5 + 30.0),
                terrain_voxels=terrain_voxels,
                collider_group=collider_group,
                collision_groups=collision_groups,
            )
            return graph.find_path(start, goal)

        grid = GridMap25D.build(
            parts,
            bounds_min=bmin,
            bounds_max=bmax,
            cell_size=cell_size,
            start_y=start[1],
            terrain_voxels=terrain_voxels,
            collider_group=collider_group,
            collision_groups=collision_groups,
        )
        if mode == "grid25d":
            path = grid.find_path(start, goal)
            if debug_png:
                grid.save_debug_png(debug_png, path_waypoints=path, start=start, goal=goal)
            return path

        if mode == "auto":
            # Check if stacked walkable surfaces exist near start/goal; if so, prefer Tier 3.
            graph = SurfaceGraph3D.build(
                parts,
                cell_size=max(cell_size, 3.0),
                bounds_center=((start[0] + goal[0]) * 0.5, (start[1] + goal[1]) * 0.5, (start[2] + goal[2]) * 0.5),
                bounds_radius=max(40.0, math.hypot(goal[0] - start[0], goal[2] - start[2]) * 0.5 + 24.0),
                terrain_voxels=terrain_voxels,
                collider_group=collider_group,
                collision_groups=collision_groups,
            )
            if graph.has_overlapping_levels(start, radius=40.0) or graph.has_overlapping_levels(goal, radius=40.0):
                path = graph.find_path(start, goal)
                if path is not None:
                    return path
            path = grid.find_path(start, goal)
            if debug_png:
                grid.save_debug_png(debug_png, path_waypoints=path, start=start, goal=goal)
            if path is not None:
                return path
            return [Waypoint(*goal)]

        raise ValueError(f"unknown navigation mode: {mode!r}")

    def plan_remote(
        self,
        goal: tuple[float, float, float] | Waypoint,
        *,
        mode: str = "auto",
        radius: float = 160.0,
        cell_size: float = 2.0,
        debug_png: str | Path | None = None,
        include_terrain: bool = True,
        start: tuple[float, float, float] | None = None,
        dynamic_window_ms: int = 0,
        predict_horizon_s: float | None = None,
        allow_partial: bool = False,
        allow_double_jump: bool = False,
        water_level: float | None = None,
        max_window: float | None = None,
        blocked_points: list[tuple[float, float, float]] | None = None,
    ) -> list[Waypoint] | None:
        """Delegate planning to the Rust `plan_path` session command."""
        goal_t = _pos_to_tuple(goal)
        res = self.rbx.plan_path(
            goal=goal_t,
            start=start,
            mode=mode,
            cell_size=cell_size,
            radius=radius,
            include_terrain=include_terrain,
            debug_png=str(debug_png) if debug_png else None,
            player_name=self.player_name,
            dynamic_window_ms=dynamic_window_ms,
            predict_horizon_s=predict_horizon_s,
            allow_partial=allow_partial,
            allow_double_jump=allow_double_jump,
            water_level=water_level,
            max_window=max_window,
            blocked_points=blocked_points,
        )
        if not res.get("found"):
            return None
        return [
            Waypoint(
                x=float(w["x"]),
                y=float(w["y"]),
                z=float(w["z"]),
                jump=bool(w.get("jump", False)),
                double_jump=bool(w.get("doubleJump", False)),
                climb=bool(w.get("climb", False)),
                swim=bool(w.get("swim", False)),
                platform=w.get("platform"),
            )
            for w in res.get("waypoints", [])
        ]

    def walk_to(
        self,
        target: tuple[float, float, float] | Waypoint,
        mode: str = "auto",
        radius: float = 160.0,
        tolerance: float = 3.5,
        replans: int = 5,
        debug_png: str | Path | None = None,
        cell_size: float = 2.0,
        include_terrain: bool = True,
        use_rust_planner: bool = True,
        replan_interval_s: float = 0.0,
        timeout_s: float = 30.0,
        predict_horizon_s: float = 0.75,
        allow_double_jump: bool = False,
        water_level: float | None = None,
        max_window: float | None = 140.0,
        allow_partial: bool = True,
        y_tolerance: float | None = None,
        turn_camera: bool = False,
        dynamic_window_ms: int = 100,
        blocked_points: list[tuple[float, float, float]] | None = None,
    ) -> bool:
        """Plan a route (via Rust `plan_path` by default) and steer continuously to `target`.

        Uses `Steerer.follow_path` to hold one persistent WASD key state across the
        whole route and maintains a 20s-TTL runtime `blocked_points` list so stalled
        obstacles are detoured around on the next replan.
        """
        player_name = self._ensure_player_name()
        char_path = self._ensure_character_path()
        goal = _pos_to_tuple(target)
        exclude = [char_path]
        use_remote = use_rust_planner and hasattr(self.rbx, "plan_path")

        player_cg = 0
        if not use_remote:
            try:
                cg_val = self.rbx.get(f"{char_path}.HumanoidRootPart.CollisionGroupId")
                player_cg = int(cg_val) if cg_val is not None else 0
            except Exception:
                player_cg = 0

        eff_y_tol = max(6.5, tolerance) if y_tolerance is None else float(y_tolerance)
        runtime_blocked: list[tuple[tuple[float, float, float], float]] = []
        if blocked_points:
            exp = time.monotonic() + 20.0
            for bp in blocked_points[-16:]:
                runtime_blocked.append(((float(bp[0]), float(bp[1]), float(bp[2])), exp))

        deadline = time.monotonic() + max(1.0, timeout_s)
        failures = 0
        attempt = 0
        last_frontier_dist: float | None = None
        while time.monotonic() < deadline and failures < max(1, replans):
            now = time.monotonic()
            runtime_blocked = [(bp, exp) for bp, exp in runtime_blocked if exp > now][-16:]
            active_blocked = [bp for bp, _ in runtime_blocked]

            start = self._read_hrp_pos(player_name, char_path=char_path)
            if math.hypot(goal[0] - start[0], goal[2] - start[2]) <= tolerance and abs(goal[1] - start[1]) <= eff_y_tol:
                return True

            if use_remote:
                path = self.plan_remote(
                    goal,
                    mode=mode,
                    radius=radius,
                    cell_size=cell_size,
                    debug_png=debug_png if attempt == 0 else None,
                    include_terrain=include_terrain,
                    start=start,
                    dynamic_window_ms=dynamic_window_ms if attempt == 0 else 0,
                    predict_horizon_s=predict_horizon_s,
                    allow_partial=allow_partial,
                    allow_double_jump=allow_double_jump,
                    water_level=water_level,
                    max_window=max_window,
                    blocked_points=active_blocked or None,
                )
            else:
                parts = self.rbx.workspace_parts(
                    center=start,
                    radius=radius,
                    exclude=exclude,
                    only_collidable=True,
                    collider_group=player_cg,
                )
                terrain_voxels = None
                if include_terrain:
                    try:
                        terrain_voxels = self.rbx.terrain_voxels(center=start, radius=radius)
                    except Exception:
                        terrain_voxels = None
                path = self.plan(
                    start,
                    goal,
                    parts,
                    mode=mode,
                    cell_size=cell_size,
                    debug_png=debug_png if attempt == 0 else None,
                    terrain_voxels=terrain_voxels,
                )
            attempt += 1
            if not path:
                failures += 1
                continue

            rem_t = deadline - time.monotonic()
            if rem_t <= 0.1:
                break
            slice_t = min(rem_t, replan_interval_s) if replan_interval_s > 0.0 else rem_t
            res = Steerer.follow_path(
                self.rbx,
                player_name,
                path,
                goal=goal,
                tolerance=tolerance,
                y_tolerance=eff_y_tol,
                cell_size=cell_size,
                timeout_s=slice_t,
                turn_camera=turn_camera,
                char_path=char_path,
            )
            if res.reached:
                return True
            if res.blocked_point is not None:
                runtime_blocked.append((res.blocked_point, time.monotonic() + 20.0))
                runtime_blocked = runtime_blocked[-16:]
                last_frontier_dist = None
                failures += 1
            elif res.reached_frontier:
                try:
                    cur_after = self._read_hrp_pos(player_name, char_path=char_path)
                    cur_dist = math.hypot(goal[0] - cur_after[0], goal[2] - cur_after[2])
                except Exception:
                    cur_dist = math.hypot(goal[0] - start[0], goal[2] - start[2])
                if last_frontier_dist is not None and (last_frontier_dist - cur_dist) < 2.0:
                    failures += 1
                else:
                    last_frontier_dist = cur_dist
            elif replan_interval_s <= 0.0:
                last_frontier_dist = None
                failures += 1
        return False
