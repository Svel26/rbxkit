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
    climb: bool = False
    swim: bool = False
    platform: str | None = None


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
            out.append(
                cls(
                    center=(wcx, wcy, wcz),
                    rotation=rot,
                    size=(sx, sy, sz),
                    class_name="Part",
                    can_collide=cc,
                    transparency=tr,
                    path=f"{path}#hull{idx}",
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
        # Fast path for upright parts (covers ~95% of world geometry).
        if abs(m22) > 0.999:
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
    ) -> bool:
        """Steer directly toward `target`, returning True if reached within `tolerance`."""
        wp = target if isinstance(target, Waypoint) else Waypoint(*target)
        hrp_path = f"Workspace.{player_name}.HumanoidRootPart.Position"
        cam_path = "Workspace.CurrentCamera.CFrame"
        period = 1.0 / max(5.0, poll_hz)

        held: set[str] = set()
        t_start = time.monotonic()
        last_check_t = t_start
        last_check_pos: tuple[float, float, float] | None = None
        strafe_sign = 1
        pending_jump = wp.jump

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
                        goal_wp = Waypoint(plat_x, plat_y, plat_z, jump=wp.jump, platform=wp.platform)
                        # If the moving platform temporarily swung too far to jump, wait in place.
                        if plat_dist > 8.5:
                            sync_keys(set())
                            elapsed = time.monotonic() - t_loop
                            if elapsed < period:
                                time.sleep(period - elapsed)
                            continue
                hdist = math.hypot(goal_wp.x - px, goal_wp.z - pz)
                if goal_wp.climb:
                    if hdist <= tolerance and abs(py - goal_wp.y) <= 2.5:
                        return True
                elif hdist <= tolerance:
                    return True

                if pending_jump and not goal_wp.climb:
                    pending_jump = False
                    rbx.key("Space", hold_ms=45, jitter_ms=10)

                if turn_camera:
                    # Gentle horizontal look nudge toward target if requested.
                    m11, _, m13, _, _, _, m31, _, m33 = _rot_dict_to_list(cf["rotation"])
                    fx, fz = -m13, -m33
                    rx, rz = m11, m31
                    tx_n = (goal_wp.x - px) / max(hdist, 1e-6)
                    tz_n = (goal_wp.z - pz) / max(hdist, 1e-6)
                    cross = fx * tz_n - fz * tx_n
                    dot = tx_n * rx + tz_n * rz
                    if abs(dot) > 0.35 or (fx * tx_n + fz * tz_n) < 0.0:
                        rbx.move(int(max(-40, min(40, cross * 35))), 0, relative=True)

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
                        # Prefer a player whose character model exists in Workspace.
                        for cand in players:
                            if self.rbx.exists(f"Workspace.{cand}.HumanoidRootPart"):
                                name = cand
                                break
                except Exception:
                    name = None
            if not name:
                raise RuntimeError("could not resolve local player name (pass player_name=...)")
            self.player_name = str(name)
        return self.player_name

    def _read_hrp_pos(self, player_name: str) -> tuple[float, float, float]:
        pos = self.rbx.get(f"Workspace.{player_name}.HumanoidRootPart.Position")
        if not pos:
            raise RuntimeError(f"could not read Workspace.{player_name}.HumanoidRootPart.Position")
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
        )
        if not res.get("found"):
            return None
        return [
            Waypoint(
                x=float(w["x"]),
                y=float(w["y"]),
                z=float(w["z"]),
                jump=bool(w.get("jump", False)),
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
        replans: int = 3,
        debug_png: str | Path | None = None,
        cell_size: float = 2.0,
        include_terrain: bool = True,
        use_rust_planner: bool = True,
        replan_interval_s: float = 0.6,
        timeout_s: float = 30.0,
        predict_horizon_s: float = 0.75,
    ) -> bool:
        """Plan a route (via Rust `plan_path` by default) and steer to `target`.

        With `use_rust_planner=True` and `replan_interval_s > 0`, steers in short
        slices and refreshes the route from Rust's live `MotionTracker` so moving
        obstacles are dodged in real time.
        """
        player_name = self._ensure_player_name()
        goal = _pos_to_tuple(target)
        exclude = [f"Workspace.{player_name}"]
        use_remote = use_rust_planner and hasattr(self.rbx, "plan_path")

        player_cg = 0
        if not use_remote:
            try:
                cg_val = self.rbx.get(f"Workspace.{player_name}.HumanoidRootPart.CollisionGroupId")
                player_cg = int(cg_val) if cg_val is not None else 0
            except Exception:
                player_cg = 0

        deadline = time.monotonic() + max(1.0, timeout_s)
        failures = 0
        attempt = 0
        while time.monotonic() < deadline and failures < max(1, replans):
            start = self._read_hrp_pos(player_name)
            if math.hypot(goal[0] - start[0], goal[2] - start[2]) <= tolerance:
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
                    dynamic_window_ms=100 if attempt == 0 else 0,
                    predict_horizon_s=predict_horizon_s,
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

            slice_deadline = (
                time.monotonic() + replan_interval_s
                if (use_remote and replan_interval_s > 0.0)
                else deadline
            )
            ok_all = True
            needs_refresh = False
            for idx, wp in enumerate(path):
                is_last = idx == len(path) - 1
                wp_tol = tolerance if is_last else max(tolerance, cell_size * 1.25)
                remaining = min(deadline, slice_deadline) - time.monotonic()
                if remaining <= 0.05 and use_remote and replan_interval_s > 0.0:
                    needs_refresh = True
                    ok_all = False
                    break
                wp_timeout = max(0.25, remaining) if (use_remote and replan_interval_s > 0.0) else 10.0
                reached = Steerer.walk_to_direct(
                    self.rbx,
                    player_name,
                    wp,
                    tolerance=wp_tol,
                    timeout_s=wp_timeout,
                )
                if not reached:
                    if use_remote and replan_interval_s > 0.0 and time.monotonic() < deadline:
                        needs_refresh = True
                    ok_all = False
                    break
            if ok_all:
                return True
            if not needs_refresh:
                failures += 1
        return False
