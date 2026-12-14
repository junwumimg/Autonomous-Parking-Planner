"""Measure Python allocation peaks separately to avoid disturbing timed trials."""
import csv
import gc
import json
import tracemalloc
from pathlib import Path

import numpy as np

from parking.scene import box
from parking.vehicle import vehicle_corners
from .hybrid import World, plan, replay
from .grid_run import maps, solve, Quad


def peak_bytes(fn):
    gc.collect()
    tracemalloc.start()
    try:
        fn()
        return tracemalloc.get_traced_memory()[1]
    finally:
        tracemalloc.stop()


def clearance(scene, path):
    """Vertex-to-edge distance in both directions for disjoint rectangles."""
    cars = np.array([vehicle_corners(*p) for p in path])
    obs = np.array([box(o) for o in scene["obstacles"]])

    def distance(p, q):
        edges = np.roll(q, -1, axis=-2)-q
        offset = p[..., :, None, :]-q[..., None, :, :]
        edges = edges[..., None, :, :]
        t = np.clip((offset*edges).sum(-1)/(edges**2).sum(-1), 0, 1)
        return np.sqrt(((offset-t[..., None]*edges)**2).sum(-1).min())
    return min(distance(cars[:, None], obs), distance(obs, cars[:, None]))


def main():
    rows = []
    for case, grid in maps():
        for method in ("B1", "B2"):
            def grid_trial():
                index = grid.copy() if method == "B1" else Quad(grid)
                end = len(grid)-2
                solve(index, (1, 1), (end, end))
            rows.append((case, method, peak_bytes(grid_trial), None))
        print(case, flush=True)
    with open("results/hybrid.csv", encoding="utf8") as f:
        for r in csv.DictReader(f):
            scene = json.loads(Path("maps/graded", r["case"]+".json").read_text(encoding="utf8"))
            i = int(r["config"][1])

            def parking_trial():
                return plan(scene, World(scene, i in (4, 6)), i in (5, 6))

            peak = peak_bytes(parking_trial)
            gap = None
            if r["status"] == "ok":
                gap = clearance(scene, replay(scene, json.loads(r["commands"])))
            rows.append((r["case"], r["config"], peak, gap))
            print(rows[-1], flush=True)
    with open("results/metrics.csv", "w", newline="", encoding="utf8") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(("case", "config", "traced_peak_bytes", "sampled_obstacle_gap_m"))
        w.writerows(rows)


if __name__ == "__main__":
    main()
