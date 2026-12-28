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


if __name__ == "__main__":
    unittest.main()
