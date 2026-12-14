"""Load the bundled grid benchmarks for path-search experiments."""
import json
from pathlib import Path

import numpy as np

MAP_ROOT = Path(__file__).resolve().parent / "maps"


def _load_case(folder, case):
    rows = (folder / case["file"]).read_text(encoding="ascii").splitlines()
    grid = np.array([[cell == "#" for cell in row] for row in rows], dtype=np.uint8)
    return grid, tuple(case["start"]), tuple(case["goal"]), case["bfs_4_steps"]


def _read_manifest(folder):
    return json.loads((folder / "manifest.json").read_text(encoding="utf-8-sig"))


def load_grid(map_id, suite="mazes"):
    """Return (grid, start, goal, bfs_4_steps) for a map ID.

    Grid is a uint8 NumPy array with 0 for free and 1 for blocked. Pass it
    directly as A_star's occupancy_map. Start and goal are (x, y) pairs,
    so index cells as grid[y, x]. The reference distance is None when the
    goal is unreachable with four-direction movement.
    """
    folder = MAP_ROOT / suite
    for case in _read_manifest(folder):
        if case["id"] == map_id:
            return _load_case(folder, case)

    raise ValueError(f"Unknown map {map_id!r} in suite {suite!r}")


def iter_grids(suite):
    """Yield (map_id, grid, start, goal, bfs_4_steps) in manifest order."""
    folder = MAP_ROOT / suite
    for case in _read_manifest(folder):
        yield case["id"], *_load_case(folder, case)
