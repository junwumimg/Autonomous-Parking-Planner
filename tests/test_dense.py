import unittest

from scene_checks import assert_scene_equal
import json
import csv
from pathlib import Path

import numpy as np

from extensions.dense import garage, lot, drivable, ROOT
from extensions.district import search, network
from extensions.hybrid import World, plan


class DenseTests(unittest.TestCase):
    def test_scene_files(self):
        for kind in ("perpendicular", "angled", "parallel"):
            for level in ("easy", "medium", "hard"):
                scene = garage(kind, level)
                self.assertGreater(len(scene["obstacles"]), 30)
                saved = json.loads((ROOT/(scene["id"]+".json")).read_text(encoding="utf8"))
                assert_scene_equal(self, scene, saved)
        results = [plan(scene, World(scene, flag), False) for flag in (False, True)]
        self.assertEqual(*results)
        self.assertEqual(results[0][0], "ok")

    def test_lot_paths(self):
        with Path("results/lots.csv").open(encoding="utf8") as f:
            rows = list(csv.DictReader(f))
        for i, level in enumerate(("easy", "medium", "hard")):
            raw, counts = lot(i)
            np.testing.assert_array_equal(raw, np.load(ROOT/(level+".npy")))
            mask = drivable(raw)
            for row in rows[2*i:2*i+2]:
                self.assertEqual(counts["cars"], int(row["cars"]))
                path = np.array(json.loads(row["path"]))
                self.assertFalse(mask[path[:, 1], path[:, 0]].any())
                self.assertTrue((abs(np.diff(path, axis=0)).sum(axis=1) == 1).all())
                self.assertEqual(path[[0,-1]].tolist(), [[256,10], [256,498]])

    def test_bridge(self):
        times = []
        for closed in (False, True):
            graph = network(closed)
            for mode in ("distance", "time"):
                a, d = [search(graph, mode, flag)[1] for flag in (True, False)]
                self.assertAlmostEqual(a, d)
            times.append(a)
        self.assertGreater(times[1], times[0])
