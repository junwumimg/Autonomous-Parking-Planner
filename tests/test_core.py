import unittest
from pathlib import Path

import numpy as np

from Astar import A_star, Dijkstra, directions1, directions2
from map_loader import iter_grids
from parking.scene import audit, collisions, intersects, rectangle_corners
from parking.vehicle import L, MAX_STEER, move, normalize_angle, is_park


class VehicleTests(unittest.TestCase):
    def test_straight_reverse(self):
        np.testing.assert_allclose(move(1, 2, 0, -2, 0), (-1, 2, 0))

    def test_quarter_turn(self):
        r = L / np.tan(MAX_STEER)
        pose = move(0, 0, 0, np.pi * r / 2, MAX_STEER)
        np.testing.assert_allclose(pose, (r, r, np.pi / 2))

    def test_reversible(self):
        p = (2, 3, 3.1)
        q = move(*p, 3, 0.4)
        np.testing.assert_allclose(move(*q, -3, 0.4), p)
        self.assertEqual(normalize_angle(np.pi), -np.pi)

    def test_limits(self):
        with self.assertRaises(ValueError):
            move(0, 0, 0, 1, 0.6)

    def test_slot(self):
        lot = rectangle_corners([1.15, 0], 4.3, 1.8, 0)
        self.assertTrue(is_park(0, 0, 0, lot[::-1]))
        self.assertFalse(is_park(0.01, 0, 0, lot))

    def test_sat(self):
        a = rectangle_corners([0, 0], 4, 1, 0)
        self.assertTrue(intersects(a, a + [4, 0]))
        self.assertTrue(intersects(a, rectangle_corners([0, 0], 4, 1, np.pi / 2)))
        b = rectangle_corners([2.4, 0.9], 1, 1, np.pi / 4)
        self.assertFalse(intersects(a, b))

    def test_bounds(self):
        scene = dict(bounds=dict(x_min=0, y_min=0, x_max=10, y_max=10), obstacles=[])
        self.assertEqual(collisions(scene, (0, 5, 0)), ["bounds"])

    def test_scenes(self):
        root = Path(__file__).resolve().parents[1] / "maps"
        for name in ["angled_60", "parking/parallel_curb", "parking/angled_garage",
                     "parking/perpendicular_garage", "parking/narrow_garage",
                     "parking/occupied_goal"]:
            with self.subTest(name=name):
                hits = ["occupied_slot"] if name.endswith("occupied_goal") else []
                self.assertEqual(audit(root / (name + ".json")),
                                 dict(start=[], goal=hits, inside=True))


class GridTests(unittest.TestCase):
    def test_no_corner_cutting(self):
        for fn in (A_star, Dijkstra):
            self.assertEqual(fn((0, 0), (1, 1), (), 2, 0, directions2,
                                occupancy_map=np.array([[0, 1], [1, 0]])), [])

    def test_manifest(self):
        for suite in ("mazes", "search"):
            for name, grid, start, goal, expected in iter_grids(suite):
                for fn in (A_star, Dijkstra):
                    with self.subTest(name=name, planner=fn.__name__):
                        path = fn(start, goal, (), max(grid.shape), 0, directions1,
                                  occupancy_map=grid)
                        self.assertEqual(len(path) - 1 if path else None, expected)
                        if path:
                            self.assertEqual((path[0], path[-1]), (start, goal))
                            x, y = np.array(path).T
                            self.assertFalse(grid[y, x].any())
                            self.assertTrue(np.all(abs(np.diff(x)) + abs(np.diff(y)) == 1))

