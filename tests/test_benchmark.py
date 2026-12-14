import unittest

import numpy as np

from benchmark import METHODS, measure


class BenchmarkTests(unittest.TestCase):
    def test_rotation_and_validation(self):
        grid = np.zeros((3, 4), dtype=int)
        grid[1, 1:3] = 1
        rows = list(measure("test", ("detour", grid, (0, 1), (3, 1), 5), 4))
        self.assertEqual(len(rows), 16)
        self.assertEqual([r["method"] for r in rows[::4]], METHODS)
        self.assertTrue(all(r["valid"] and r["expanded"] > 0 for r in rows))

    def test_unreachable(self):
        grid = np.array([[0, 1, 0]])
        rows = list(measure("test", ("blocked", grid, (0, 0), (2, 0), None), 1))
        self.assertTrue(all(r["valid"] and r["steps"] is None and
                            r["expanded"] == 1 for r in rows))

    def test_invalid_reference(self):
        rows = measure("test", ("bad", np.zeros((1, 2)), (0, 0), (1, 0), 3), 1)
        self.assertFalse(any(r["valid"] for r in rows))
