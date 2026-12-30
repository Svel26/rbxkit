"""Offline unit tests for python/nav.py (zero external deps)."""

from __future__ import annotations

import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import nav  # noqa: E402

IDENT_ROT = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]


def make_part(
    path: str,
    pos: tuple[float, float, float],
    size: tuple[float, float, float],
    *,
    cls: str = "Part",
    rot: list[float] | None = None,
    can_collide: bool | None = True,
    transparency: float = 0.0,
) -> dict:
    d = {
        "path": path,
        "class": cls,
        "position": {"x": pos[0], "y": pos[1], "z": pos[2]},
        "rotation": rot if rot is not None else list(IDENT_ROT),
        "size": {"x": size[0], "y": size[1], "z": size[2]},
        "transparency": transparency,
        "anchored": True,
    }
    if can_collide is not None:
        d["canCollide"] = can_collide
    return d


def yaw_rot(rad: float) -> list[float]:
    c = math.cos(rad)
    s = math.sin(rad)
    # Standard Roblox Y-axis rotation matrix (row-major).
    return [c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c]


class TestOBB(unittest.TestCase):
    def test_transforms_and_is_solid(self) -> None:
        obb = nav.OBB.from_part(make_part("P", (10, 5, -20), (4, 6, 8), rot=yaw_rot(math.pi / 2)))
        lx, ly, lz = obb.world_to_local(14, 7, -20)
        wx, wy, wz = obb.local_to_world(lx, ly, lz)
        self.assertAlmostEqual(wx, 14.0, places=5)
        self.assertAlmostEqual(wy, 7.0, places=5)
        self.assertAlmostEqual(wz, -20.0, places=5)

        self.assertTrue(nav.is_solid(make_part("A", (0, 0, 0), (1, 1, 1), can_collide=True, transparency=1.0)))
        self.assertFalse(nav.is_solid(make_part("B", (0, 0, 0), (1, 1, 1), can_collide=False, transparency=0.0)))
        self.assertTrue(nav.is_solid(make_part("C", (0, 0, 0), (1, 1, 1), can_collide=None, transparency=0.5)))
        self.assertFalse(nav.is_solid(make_part("D", (0, 0, 0), (1, 1, 1), can_collide=None, transparency=1.0)))

    def test_wedge_slope_top_y_and_clearance(self) -> None:
        wedge = nav.OBB.from_part(make_part("W", (0, 2, 0), (4, 4, 8), cls="WedgePart"))
        # Front (-Z) is low (y=0), center is mid (y=2), back (+Z) is high (y=4).
        self.assertAlmostEqual(wedge.top_y_at(0, -4), 0.0, places=5)
        self.assertAlmostEqual(wedge.top_y_at(0, 0), 2.0, places=5)
        self.assertAlmostEqual(wedge.top_y_at(0, 4), 4.0, places=5)
        self.assertIsNone(wedge.top_y_at(5, 0))
        # High above the low end is clear air; back end at foot_y=0 blocks torso.
        self.assertFalse(wedge.blocks_capsule(0, -3.5, foot_y=0.0))
        self.assertTrue(wedge.blocks_capsule(0, 3.5, foot_y=0.0))

    def test_blocks_capsule_respects_step_height(self) -> None:
        curb = nav.OBB.from_part(make_part("Curb", (0, 0.75, 0), (4, 1.5, 4)))
        # Top is y=1.5 < step_height=2.2 -> walkable step, does not block torso.
        self.assertFalse(curb.blocks_capsule(0, 0, foot_y=0.0, step_height=2.2))
        wall = nav.OBB.from_part(make_part("Wall", (0, 4, 0), (4, 8, 4)))
        self.assertTrue(wall.blocks_capsule(0, 0, foot_y=0.0, step_height=2.2))


class TestComputeMoveKeys(unittest.TestCase):
    def test_four_cardinal_yaws_and_diagonal(self) -> None:
        origin = (0.0, 0.0, 0.0)
        # Yaw 0: facing -Z, right +X.
        self.assertEqual(nav.compute_move_keys(origin, (0, 0, -10), yaw_rot(0)), {"W"})
        self.assertEqual(nav.compute_move_keys(origin, (0, 0, 10), yaw_rot(0)), {"S"})
        self.assertEqual(nav.compute_move_keys(origin, (10, 0, 0), yaw_rot(0)), {"D"})
        self.assertEqual(nav.compute_move_keys(origin, (-10, 0, 0), yaw_rot(0)), {"A"})
        self.assertEqual(nav.compute_move_keys(origin, (10, 0, -10), yaw_rot(0)), {"W", "D"})
        # Yaw +90°: facing -X, right -Z.
        self.assertEqual(nav.compute_move_keys(origin, (-10, 0, 0), yaw_rot(math.pi / 2)), {"W"})
        self.assertEqual(nav.compute_move_keys(origin, (0, 0, -10), yaw_rot(math.pi / 2)), {"D"})
        # Yaw 180°: facing +Z, right -X.
        self.assertEqual(nav.compute_move_keys(origin, (0, 0, 10), yaw_rot(math.pi)), {"W"})
        self.assertEqual(nav.compute_move_keys(origin, (-10, 0, 0), yaw_rot(math.pi)), {"D"})
        # Yaw -90°: facing +X, right +Z.
        self.assertEqual(nav.compute_move_keys(origin, (10, 0, 0), yaw_rot(-math.pi / 2)), {"W"})
        self.assertEqual(nav.compute_move_keys(origin, (0, 0, 10), yaw_rot(-math.pi / 2)), {"D"})
        # Already on target.
        self.assertEqual(nav.compute_move_keys(origin, origin, yaw_rot(0)), set())


class TestGridMap25D(unittest.TestCase):
    def test_u_wall_detour_and_debug_png(self) -> None:
        parts = [
            make_part("Floor", (0, -1, 0), (80, 2, 80)),
            # U-wall blocking direct line from (-10, 0) to (10, 0).
            make_part("WallBack", (0, 4, 0), (2, 8, 20)),
            make_part("WallTop", (-6, 4, -10), (14, 8, 2)),
            make_part("WallBot", (-6, 4, 10), (14, 8, 2)),
        ]
        grid = nav.GridMap25D.build(parts, (-30, -30), (30, 30), cell_size=2.0, start_y=0.0)
        path = grid.find_path((-6, 0, 0), (12, 0, 0))
        self.assertIsNotNone(path)
        assert path is not None
        # Path must escape out of the U-pocket (|z| > 11) before reaching x=12.
        self.assertTrue(any(abs(wp.z) > 11.0 for wp in path))

        with tempfile.TemporaryDirectory() as td:
            png = Path(td) / "grid.png"
            grid.save_debug_png(png, path_waypoints=path, start=(-6, 0, 0), goal=(12, 0, 0))
            data = png.read_bytes()
            self.assertTrue(data.startswith(b"\x89PNG\r\n\x1a\n"))
            self.assertGreater(len(data), 100)

    def test_doorway_and_walled_off_goal(self) -> None:
        # Doorway gap at z ∈ [-3, 3].
        parts = [
            make_part("Floor", (0, -1, 0), (60, 2, 60)),
            make_part("WallL", (0, 4, -14), (2, 8, 22)),
            make_part("WallR", (0, 4, 14), (2, 8, 22)),
        ]
        grid = nav.GridMap25D.build(parts, (-25, -25), (25, 25), cell_size=2.0)
        path = grid.find_path((-10, 0, 12), (10, 0, -12))
        self.assertIsNotNone(path)

        # Completely seal goal inside a closed box.
        sealed = [
            make_part("Floor", (0, -1, 0), (60, 2, 60)),
            make_part("N", (10, 4, -6), (12, 8, 2)),
            make_part("S", (10, 4, 6), (12, 8, 2)),
            make_part("W", (4, 4, 0), (2, 8, 14)),
            make_part("E", (16, 4, 0), (2, 8, 14)),
        ]
        grid2 = nav.GridMap25D.build(sealed, (-25, -25), (25, 25), cell_size=2.0)
        self.assertIsNone(grid2.find_path((-10, 0, 0), (10, 0, 0)))

    def test_jumpable_ledge_sets_jump_flag(self) -> None:
        parts = [
            make_part("Floor", (0, -1, 0), (60, 2, 60)),
            # 5-stud high platform (between step_height=2.2 and jump_height=7.2).
            make_part("Ledge", (12, 2.5, 0), (16, 5, 16)),
        ]
        grid = nav.GridMap25D.build(parts, (-20, -20), (25, 20), cell_size=2.0)
        path = grid.find_path((-8, 0, 0), (12, 5, 0))
        self.assertIsNotNone(path)
        assert path is not None
        self.assertTrue(any(wp.jump for wp in path))


class TestSurfaceGraph3D(unittest.TestCase):
    def test_stacked_bridge_over_room_at_same_xz(self) -> None:
        # Room floor at y=0, bridge directly above it at y=10 spanning identical (x, z).
        parts = [
            make_part("GroundFloor", (0, -1, 0), (60, 2, 20)),
            make_part("Bridge", (0, 9.5, 0), (60, 1, 8)),
        ]
        graph = nav.SurfaceGraph3D.build(parts, cell_size=4.0, jump_height=7.2)
        self.assertTrue(graph.has_overlapping_levels((0, 0, 0), radius=30.0))

        # Route on the lower floor stays near y=0.
        low = graph.find_path((-20, 0, 0), (20, 0, 0))
        self.assertIsNotNone(low)
        assert low is not None
        self.assertTrue(all(abs(wp.y) < 1.0 for wp in low))

        # Route on the upper bridge stays near y=10.
        high = graph.find_path((-20, 10, 0), (20, 10, 0))
        self.assertIsNotNone(high)
        assert high is not None
        self.assertTrue(all(abs(wp.y - 10.0) < 1.0 for wp in high))

    def test_staircase_and_jump_gap(self) -> None:
        # Staircase rising 1.5 studs per step (walkable without jumping).
        stairs = [make_part(f"S{i}", (i * 4.0, i * 1.5 - 0.5, 0), (4.5, 1, 6)) for i in range(5)]
        g_stairs = nav.SurfaceGraph3D.build(stairs, cell_size=3.0)
        p_stairs = g_stairs.find_path((0, 0, 0), (16, 6, 0))
        self.assertIsNotNone(p_stairs)
        assert p_stairs is not None
        self.assertGreater(p_stairs[-1].y, 5.0)

        # Two platforms separated by a 6-stud gap (reachable only via jump).
        gap_parts = [
            make_part("Left", (-7, -0.5, 0), (8, 1, 8)),
            make_part("Right", (7, -0.5, 0), (8, 1, 8)),
        ]
        g_gap = nav.SurfaceGraph3D.build(gap_parts, cell_size=3.0, jump_gap=10.0)
        p_gap = g_gap.find_path((-7, 0, 0), (7, 0, 0))
        self.assertIsNotNone(p_gap)
        assert p_gap is not None
        self.assertTrue(any(wp.jump for wp in p_gap))


class TestM5Geometry(unittest.TestCase):
    def test_arch_precise_hulls_allow_tunnel_vs_box_detour(self) -> None:
        floor = make_part("Floor", (0, -1, 0), (80, 2, 80))
        arch_precise = make_part(
            "Arch_Precise",
            (0, 6, 0),
            (14, 12, 4),
            cls="UnionOperation",
        )
        arch_precise["collisionFidelity"] = "PreciseConvexDecomposition"
        arch_precise["collisionHulls"] = [
            {"min": {"x": -7, "y": -6, "z": -2}, "max": {"x": -4, "y": 6, "z": 2}},
            {"min": {"x": 4, "y": -6, "z": -2}, "max": {"x": 7, "y": 6, "z": 2}},
            {"min": {"x": -7, "y": 2, "z": -2}, "max": {"x": 7, "y": 6, "z": 2}},
        ]
        g_prec = nav.GridMap25D.build([floor, arch_precise], (-20, -20), (20, 20), cell_size=1.0, start_y=0.0)
        p_prec = g_prec.find_path((0, 0, -10), (0, 0, 10))
        self.assertIsNotNone(p_prec)
        assert p_prec is not None
        self.assertTrue(all(abs(wp.x) < 2.0 for wp in p_prec))

        arch_box = make_part("Arch_Box", (0, 6, 0), (14, 12, 4), cls="UnionOperation")
        arch_box["collisionFidelity"] = "Box"
        g_box = nav.GridMap25D.build([floor, arch_box], (-20, -20), (20, 20), cell_size=1.0, start_y=0.0)
        p_box = g_box.find_path((0, 0, -10), (0, 0, 10))
        self.assertIsNotNone(p_box)
        assert p_box is not None
        self.assertTrue(any(abs(wp.x) > 7.5 for wp in p_box))

    def test_collision_group_filtering(self) -> None:
        floor = make_part("Floor", (0, -1, 0), (80, 2, 80))
        passable = make_part("PassableWall", (0, 5, 0), (14, 10, 2))
        passable["collisionGroupId"] = 1
        solid = make_part("SolidGroupWall", (0, 5, 0), (14, 10, 2))
        solid["collisionGroupId"] = 2
        self_only = make_part("SelfOnlyWall", (0, 5, 0), (14, 10, 2))
        self_only["collisionGroupId"] = 3

        cg_table = {
            "groups": [
                {"id": 0, "name": "Default", "mask": 0xFFFFFFF5},       # collides 0, 2; not 1, 3
                {"id": 1, "name": "RbxKitPassable", "mask": 0xFFFFFFFE},
                {"id": 2, "name": "RbxKitSolid", "mask": 0xFFFFFFFF},
                {"id": 3, "name": "RbxKitSelfOnly", "mask": 0xFFFFFFFE}, # collides with 3, not 0
            ]
        }

        self.assertFalse(nav.is_solid(passable, collider_group=0, collision_groups=cg_table))
        self.assertTrue(nav.is_solid(solid, collider_group=0, collision_groups=cg_table))
        self.assertFalse(nav.is_solid(self_only, collider_group=0, collision_groups=cg_table))
        self.assertTrue(nav.is_solid(self_only, collider_group=3, collision_groups=cg_table))

        g_pass = nav.GridMap25D.build(
            [floor, passable], (-20, -20), (20, 20), cell_size=2.0,
            collider_group=0, collision_groups=cg_table,
        )
        p_pass = g_pass.find_path((0, 0, -10), (0, 0, 10))
        self.assertIsNotNone(p_pass)
        assert p_pass is not None
        self.assertTrue(all(abs(wp.x) < 3.0 for wp in p_pass))

        g_block = nav.GridMap25D.build(
            [floor, self_only], (-20, -20), (20, 20), cell_size=2.0,
            collider_group=3, collision_groups=cg_table,
        )
        # Floor is in Default (0), which does not collide with group 3 -> no floor under group 3.
        self.assertIsNone(g_block.find_path((0, 0, -10), (0, 0, 10)))

        # With a floor in group 2 (RbxKitSolid, collides with all groups), group 3 detours around SelfOnlyWall.
        solid_floor = make_part("SolidFloor", (0, -1, 0), (80, 2, 80))
        solid_floor["collisionGroupId"] = 2
        g_block2 = nav.GridMap25D.build(
            [solid_floor, self_only], (-20, -20), (20, 20), cell_size=2.0,
            collider_group=3, collision_groups=cg_table,
        )
        p_block = g_block2.find_path((0, 0, -10), (0, 0, 10))
        self.assertIsNotNone(p_block)
        assert p_block is not None
        self.assertTrue(any(abs(wp.x) > 7.0 for wp in p_block))

    def test_convex_hull_planes_ramp_and_empty_corner(self) -> None:
        inv = 1.0 / math.sqrt(5.0)
        ramp = make_part("HullRamp", (0, 3, 0), (12, 6, 8), cls="MeshPart")
        ramp["collisionHulls"] = [
            {
                "min": {"x": -6, "y": -3, "z": -4},
                "max": {"x": 6, "y": 3, "z": 4},
                "planes": [[-inv, 2.0 * inv, 0.0, 0.0]],
            }
        ]
        obb = nav.OBB.from_part_hulls(ramp)[0]
        self.assertAlmostEqual(obb.top_y_at(-4.0, 0.0), 1.0, places=4)
        self.assertAlmostEqual(obb.top_y_at(0.0, 0.0), 3.0, places=4)
        self.assertAlmostEqual(obb.top_y_at(4.0, 0.0), 5.0, places=4)
        # Empty air above low end of ramp (inside the AABB) must not intersect.
        self.assertFalse(obb.sphere_intersects(-4.0, 5.0, 0.0, 1.0))
        # Solid lower region must intersect.
        self.assertTrue(obb.sphere_intersects(4.0, 1.0, 0.0, 1.0))

    def test_terrain_voxels_solid_and_water(self) -> None:
        floor = make_part("Floor", (0, -1, 0), (80, 2, 80))
        voxels = [
            # Solid rock hill at (0, 6, 0) + (0, 10, 0)
            {"x": 0.0, "y": 2.0, "z": 0.0, "materialId": 8, "material": "Rock", "occupancy": 1.0, "waterOccupancy": 0.0},
            {"x": 0.0, "y": 6.0, "z": 0.0, "materialId": 8, "material": "Rock", "occupancy": 1.0, "waterOccupancy": 0.0},
            # Water pool strip along x=8..16
            {"x": 10.0, "y": 2.0, "z": 0.0, "materialId": 1, "material": "Water", "occupancy": 0.0, "waterOccupancy": 1.0},
            {"x": 14.0, "y": 2.0, "z": 0.0, "materialId": 1, "material": "Water", "occupancy": 0.0, "waterOccupancy": 1.0},
        ]
        solid_obbs, water_vox = nav.terrain_voxels_to_obbs(voxels)
        self.assertEqual(len(solid_obbs), 2)
        self.assertEqual(len(water_vox), 2)

        grid = nav.GridMap25D.build(
            [floor], (-20, -20), (24, 20), cell_size=2.0, start_y=0.0, terrain_voxels=voxels
        )
        # Water cells tagged at x=10..14, z=0
        wix, wiz = grid.world_to_cell(10.0, 0.0)
        self.assertIn((wix, wiz), grid.water_cells)
        # Path across water stays traversable
        p_water = grid.find_path((10, 4, -8), (10, 4, 8))
        self.assertIsNotNone(p_water)

        graph = nav.SurfaceGraph3D.build([floor], cell_size=3.0, terrain_voxels=voxels)
        self.assertTrue(any(y >= 7.5 for _, y, _ in graph.nodes))

    def test_navigator_plan_remote_deserializes_flags(self) -> None:
        calls: list[dict] = []

        class MockRbx:
            def get(self, path: str):
                if path.endswith(".Position"):
                    return {"x": 0.0, "y": 0.0, "z": 0.0}
                return "Bot"

            def plan_path(self, **kwargs):
                calls.append(kwargs)
                return {
                    "found": True,
                    "mode": "surface3d",
                    "waypoints": [
                        {"x": 0.0, "y": 0.0, "z": 0.0, "jump": False, "climb": False, "swim": False},
                        {"x": 0.0, "y": 16.0, "z": 0.0, "jump": False, "climb": True, "swim": False},
                        {"x": 8.0, "y": 16.0, "z": 0.0, "jump": False, "climb": False, "swim": True},
                    ],
                }

        n = nav.Navigator(MockRbx(), player_name="Bot")
        wps = n.plan_remote((8.0, 16.0, 0.0), mode="auto", start=(0.0, 0.0, 0.0))
        self.assertIsNotNone(wps)
        assert wps is not None
        self.assertEqual(len(wps), 3)
        self.assertTrue(wps[1].climb)
        self.assertTrue(wps[2].swim)
        self.assertEqual(len(calls), 1)
        self.assertEqual(calls[0]["mode"], "auto")

    def test_plan_remote_platform_and_steerer_waits_for_range(self) -> None:
        class PlatformMockRbx:
            def __init__(self) -> None:
                self.tick = 0
                self.held: list[str] = []
                self.released: list[str] = []

            def plan_path(self, **kwargs):
                return {
                    "found": True,
                    "mode": "surface3d",
                    "waypoints": [
                        {
                            "x": 74.0,
                            "y": 5.0,
                            "z": 42.0,
                            "jump": True,
                            "climb": False,
                            "swim": False,
                            "platform": "Workspace.MovingPlatform",
                        }
                    ],
                }

            def get(self, path: str):
                if path == "Workspace.MovingPlatform.Position":
                    self.tick += 1
                    # First 2 polls: platform is far (x=80, dist=20 > 8.5) -> must wait!
                    if self.tick <= 2:
                        return {"x": 80.0, "y": 4.5, "z": 42.0}
                    # Third poll: platform swings close (x=66, dist=6 <= 8.5).
                    return {"x": 66.0, "y": 4.5, "z": 42.0}
                if path.endswith(".Position"):
                    # Player reaches platform on 4th poll.
                    return {"x": 66.0 if self.tick >= 4 else 60.0, "y": 5.0, "z": 42.0}
                if path.endswith(".CFrame"):
                    return {"rotation": {"m11": 1, "m12": 0, "m13": 0, "m21": 0, "m22": 1, "m23": 0, "m31": 0, "m32": 0, "m33": 1}}
                return None

            def key_down(self, k: str) -> None:
                self.held.append(k)

            def key_up(self, k: str) -> None:
                self.released.append(k)

            def key(self, k: str, hold_ms: int = 50, jitter_ms: int = 0) -> None:
                self.held.append(k)

        rbx = PlatformMockRbx()
        n = nav.Navigator(rbx, player_name="Bot")
        wps = n.plan_remote((88.0, 5.0, 42.0), mode="auto", start=(60.0, 5.0, 42.0))
        self.assertIsNotNone(wps)
        assert wps is not None
        self.assertEqual(wps[0].platform, "Workspace.MovingPlatform")

        ok = nav.Steerer.walk_to_direct(rbx, "Bot", wps[0], tolerance=3.5, timeout_s=2.0, poll_hz=50.0)
        self.assertTrue(ok)
        self.assertGreaterEqual(rbx.tick, 4)

    def test_follow_path_keeps_keys_held_and_skips_overshot(self) -> None:
        events: list[tuple[str, str]] = []

        class FollowRbx:
            def __init__(self) -> None:
                self.pos = [0.0, 3.0, -6.0]  # Already overshot wp[0] (0,0,0) toward wp[1] (0,0,-20)

            def get(self, path: str):
                if path.endswith(".WalkSpeed"):
                    return 36.0
                if path.endswith(".Position"):
                    self.pos[2] -= 4.0
                    return {"x": self.pos[0], "y": self.pos[1], "z": self.pos[2]}
                if path.endswith(".CFrame"):
                    return {"rotation": {"m11": 1, "m12": 0, "m13": 0, "m21": 0, "m22": 1, "m23": 0, "m31": 0, "m32": 0, "m33": 1}}
                return None

            def key_down(self, k: str) -> None:
                events.append(("down", k))

            def key_up(self, k: str) -> None:
                events.append(("up", k))

            def key(self, k: str, hold_ms: int = 50, jitter_ms: int = 0) -> None:
                events.append(("tap", k))

        wps = [
            nav.Waypoint(0.0, 0.0, 0.0),
            nav.Waypoint(0.0, 0.0, -20.0),
            nav.Waypoint(0.0, 0.0, -24.0),
        ]
        res = nav.Steerer.follow_path(
            FollowRbx(),
            "Bot",
            wps,
            goal=(0.0, 3.0, -24.0),
            tolerance=4.0,
            timeout_s=2.0,
            poll_hz=50.0,
        )
        self.assertTrue(res.reached)
        # Only one key_down("W") and one key_up("W") in finally -> zero stop-start stuttering!
        self.assertEqual(events.count(("down", "W")), 1)
        self.assertEqual(events.count(("up", "W")), 1)
        self.assertNotIn(("down", "S"), events)

    def test_follow_path_reports_blocked_point_on_stall(self) -> None:
        class StuckRbx:
            def get(self, path: str):
                if path.endswith(".WalkSpeed"):
                    return 16.0
                if path.endswith(".Position"):
                    return {"x": 0.0, "y": 3.0, "z": 0.0}
                if path.endswith(".CFrame"):
                    return {"rotation": {"m11": 1, "m12": 0, "m13": 0, "m21": 0, "m22": 1, "m23": 0, "m31": 0, "m32": 0, "m33": 1}}
                return None

            def key_down(self, k: str) -> None:
                pass

            def key_up(self, k: str) -> None:
                pass

            def key(self, k: str, hold_ms: int = 50, jitter_ms: int = 0) -> None:
                pass

        res = nav.Steerer.follow_path(
            StuckRbx(),
            "Bot",
            [nav.Waypoint(20.0, 0.0, 0.0)],
            timeout_s=2.5,
            poll_hz=30.0,
        )
        self.assertFalse(res.reached)
        self.assertIsNotNone(res.blocked_point)
        assert res.blocked_point is not None
        self.assertAlmostEqual(res.blocked_point[0], 2.5, places=2)

    def test_plan_remote_deserializes_double_jump_and_rmb_turn(self) -> None:
        events: list[tuple] = []

        class MockRbx:
            def plan_path(self, **kwargs):
                return {
                    "found": True,
                    "mode": "navmesh3d",
                    "waypoints": [{"x": 0.0, "y": 10.0, "z": 0.0, "doubleJump": True}],
                }

            def mouse_down(self, button: str = "left") -> None:
                events.append(("down", button))

            def move(self, x: int, y: int, relative: bool = False) -> None:
                events.append(("move", x, y, relative))

            def mouse_up(self, button: str = "left") -> None:
                events.append(("up", button))

        rbx = MockRbx()
        wps = nav.Navigator(rbx, player_name="Bot").plan_remote((0.0, 10.0, 0.0), mode="navmesh3d", start=(0.0, 0.0, 0.0))
        self.assertIsNotNone(wps)
        assert wps is not None
        self.assertTrue(wps[0].double_jump)

        nav.turn_camera_rmb(rbx, 120, steps=4)
        self.assertEqual(events[0], ("down", "right"))
        self.assertEqual(events[-1], ("up", "right"))
        self.assertEqual(sum(e[1] for e in events if e[0] == "move"), 120)

    def test_turn_camera_rmb_anchors_in_negative_multimonitor_window(self) -> None:
        events: list[tuple] = []

        class MultiMonRbx:
            def ping(self):
                return {
                    "window": {
                        "clientLeft": -1920,
                        "clientTop": 23,
                        "clientWidth": 1920,
                        "clientHeight": 1009,
                    }
                }

            def mouse_down(self, button: str = "left", x=None, y=None) -> None:
                events.append(("down", button, x, y))

            def move(self, x: int, y: int, relative: bool = False) -> None:
                events.append(("move", x, y, relative))

            def mouse_up(self, button: str = "left") -> None:
                events.append(("up", button))

        nav.turn_camera_rmb(MultiMonRbx(), -155, steps=5, settle_s=0.0, step_delay_s=0.0)
        self.assertEqual(events[0], ("down", "right", -960, 528))
        self.assertEqual(events[-1], ("up", "right"))
        moves = [e for e in events if e[0] == "move"]
        self.assertTrue(all(e[3] is True for e in moves))
        self.assertEqual(sum(e[1] for e in moves), -155)

    def test_get_window_center_rejects_minimized_sentinel(self) -> None:
        events: list[tuple] = []

        class MinimizedThenRestoredRbx:
            def __init__(self) -> None:
                self.minimized = True

            def ping(self):
                if self.minimized:
                    return {
                        "window": {
                            "clientLeft": -32000,
                            "clientTop": -32000,
                            "clientWidth": 160,
                            "clientHeight": 28,
                            "left": -32000,
                            "top": -32000,
                            "width": 160,
                            "height": 28,
                        }
                    }
                return {
                    "window": {
                        "clientLeft": -1920,
                        "clientTop": 23,
                        "clientWidth": 1920,
                        "clientHeight": 1009,
                    }
                }

            def mouse_down(self, button: str = "left", x=None, y=None) -> None:
                events.append(("down", button, x, y))

            def move(self, x: int, y: int, relative: bool = False) -> None:
                events.append(("move", x, y, relative))

            def mouse_up(self, button: str = "left") -> None:
                events.append(("up", button))

        rbx = MinimizedThenRestoredRbx()
        # Minimized -> returns None, not cached, and RMB must NOT be pressed!
        self.assertIsNone(nav._get_window_center(rbx))
        nav.turn_camera_rmb(rbx, 100, steps=4, settle_s=0.0, step_delay_s=0.0)
        self.assertFalse(any(e[0] == "down" for e in events))

        # Restored -> returns live coordinates and anchors RMB properly!
        rbx.minimized = False
        self.assertEqual(nav._get_window_center(rbx), (-960, 528))
        events.clear()
        nav.turn_camera_rmb(rbx, 100, steps=4, settle_s=0.0, step_delay_s=0.0)
        self.assertEqual(events[0], ("down", "right", -960, 528))
        self.assertEqual(events[-1], ("up", "right"))

    def test_follow_path_walks_to_exact_final_goal_past_snapped_waypoint(self) -> None:
        # Final waypoint (5, 0, 31) is cell-snapped ~1.41 studs from goal (4, 0, 30).
        # Player starts at (7.2, 3.0, 33.2): ~3.1 studs from snapped waypoint (<= 3.5),
        # but ~4.5 studs from goal (> 3.5). Must keep walking straight to goal!
        class SnappedGoalRbx:
            def __init__(self) -> None:
                self.x = 7.2
                self.z = 33.2
                self.keys: set[str] = set()

            def get(self, path: str):
                if path.endswith(".WalkSpeed"):
                    return 16.0
                if path.endswith(".Position"):
                    if "W" in self.keys:
                        self.z -= 0.6
                    if "A" in self.keys:
                        self.x -= 0.6
                    return {"x": self.x, "y": 3.0, "z": self.z}
                if path.endswith(".CFrame"):
                    return {"rotation": {"m11": 1, "m12": 0, "m13": 0, "m21": 0, "m22": 1, "m23": 0, "m31": 0, "m32": 0, "m33": 1}}
                return None

            def key_down(self, k: str) -> None:
                self.keys.add(k)

            def key_up(self, k: str) -> None:
                self.keys.discard(k)

            def key(self, k: str, hold_ms: int = 50, jitter_ms: int = 0) -> None:
                pass

        res = nav.Steerer.follow_path(
            SnappedGoalRbx(),
            "Bot",
            [nav.Waypoint(5.0, 0.0, 31.0)],
            goal=(4.0, 0.0, 30.0),
            tolerance=3.5,
            cell_size=2.0,
            timeout_s=2.0,
            poll_hz=30.0,
        )
        self.assertTrue(res.reached)
        self.assertFalse(res.reached_frontier)

    def test_smooth_camera_controller_self_calibrates_and_turns_fast(self) -> None:
        import math

        events: list[tuple] = []
        true_sens = -0.000440  # ~2273 px/rad (live Roblox/Blox Fruits sensitivity)

        class SimCamRbx:
            def __init__(self) -> None:
                self.yaw = 0.0  # looking toward (0, -1)

            def ping(self):
                return {"window": {"clientLeft": 0, "clientTop": 0, "clientWidth": 1920, "clientHeight": 1080}}

            def mouse_down(self, button: str = "left", x=None, y=None) -> None:
                events.append(("down", button, x, y))

            def move(self, dx: int, dy: int, relative: bool = False) -> None:
                events.append(("move", dx, dy, relative))
                self.yaw += dx * true_sens

            def mouse_up(self, button: str = "left") -> None:
                events.append(("up", button))

            def rot(self):
                # Forward = (-m13, -m33) = (sin(yaw), cos(yaw)) matching Roblox camera basis.
                return {
                    "m11": math.cos(self.yaw), "m12": 0.0, "m13": -math.sin(self.yaw),
                    "m21": 0.0, "m22": 1.0, "m23": 0.0,
                    "m31": math.sin(self.yaw), "m32": 0.0, "m33": -math.cos(self.yaw),
                }

        rbx = SimCamRbx()
        # Reset shared gain to default 1600 so calibration is genuinely exercised.
        nav.SmoothCameraController._shared_px_per_rad = 1600.0
        ctrl = nav.SmoothCameraController(rbx)
        target = (10.0, 0.0, 0.0)  # +pi/2 (90 deg right of forward)
        t = 0.0
        for _ in range(20):
            ctrl.update(t, (0.0, 0.0, 0.0), target, rbx.rot())
            t += 0.025
        rem_err = nav.compute_yaw_error((0.0, 0.0, 0.0), target, rbx.rot())
        self.assertLess(abs(rem_err), 0.08, f"too slow to converge: rem_err={rem_err:.3f}")
        self.assertGreater(rem_err, -0.05, f"overshot target: rem_err={rem_err:.3f}")
        self.assertAlmostEqual(ctrl.px_per_rad, 1.0 / abs(true_sens), delta=350.0)
        ctrl.release()
        self.assertEqual(events[0], ("down", "right", 960, 540))
        self.assertEqual(events[-1], ("up", "right"))


if __name__ == "__main__":
    unittest.main()
