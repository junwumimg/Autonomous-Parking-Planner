import json
from pathlib import Path
import unittest

import numpy as np

from extensions.grid_run import solve
from extensions.hybrid import World, plan, replay
from extensions.routing import city, route
from extensions.spatial import Quad
from parking.scene import collisions, box
from parking.vehicle import is_park


class ExtensionTests(unittest.TestCase):
    def test_quadtree(self):
        rng = np.random.default_rng(32)
        for _ in range(16):
            grid = (rng.random((16, 16)) < .18).astype(np.uint8)
            grid[0, 0] = grid[-1, -1] = 0
            q = Quad(grid)
            for y, x in np.ndindex(grid.shape):
                self.assertEqual(grid[y, x], q[y, x])
            fixed, _ = solve(grid, (0, 0), (15, 15))
            adaptive, _ = solve(q, (0, 0), (15, 15))
            self.assertEqual(bool(fixed), bool(adaptive))
            self.assertGreaterEqual(len(adaptive), len(fixed))
            self.assertFalse(any(grid[y, x] for x, y in adaptive))
        self.assertEqual(len(solve(Quad(np.zeros((8, 8), dtype=np.uint8)),
                                   (1, 1), (6, 6))[0]), 11)

    def test_route(self):
        self.assertNotIn((0, 7), city()[(1, 7)])
        self.assertNotIn((16, 14), city(True)[(15, 14)])
        for incident in (True, False):
            for obj in ("distance", "time"):
                g = city(incident)
                costs = [route(g, (2, 9), (28, 9), obj, flag)[1] for flag in (True, False)]
                self.assertAlmostEqual(*costs)

    def test_hybrid(self):
        for name in ("perpendicular_hard", "parallel_hard"):
            scene = json.loads(Path(f"maps/graded/{name}.json").read_text(encoding="utf8"))
            worlds = [World(scene, flag) for flag in (False, True)]
            self.assertEqual(plan(scene, worlds[0], False, 0)[0], "budget")
            for adaptive in (False, True):
                result = [plan(scene, world, adaptive) for world in worlds]
                self.assertEqual(*result)
                self.assertEqual(result[0][0], "ok")
                path = replay(scene, result[0][2])
                self.assertFalse(any(collisions(scene, p) for p in path))
                self.assertTrue(is_park(*path[-1], box(scene["target_slot"])))
