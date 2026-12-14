"""Build repeatable maze benchmarks in the search-map text format."""
from collections import deque
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from build_map_suite import save_json


def carve(width, height, rng, loop_fraction):
    walls = np.ones((height, width), dtype=bool)
    walls[1, 1] = False
    stack = [(1, 1)]
    while stack:
        x, y = stack[-1]
        neighbors = [
            (nx, ny) for nx, ny in ((x+2, y), (x-2, y), (x, y+2), (x, y-2))
            if 0 < nx < width-1 and 0 < ny < height-1 and walls[ny, nx]
        ]
        if not neighbors:
            stack.pop()
            continue
        nx, ny = neighbors[rng.integers(len(neighbors))]
        walls[(y+ny)//2, (x+nx)//2] = False
        walls[ny, nx] = False
        stack.append((nx, ny))

    candidates = [
        (x, y) for y in range(1, height-1) for x in range(1, width-1)
        if (x+y) % 2 and walls[y, x]
    ]
    for index in rng.choice(len(candidates), int(len(candidates)*loop_fraction), replace=False):
        x, y = candidates[index]
        walls[y, x] = False
    return walls


def distances(walls, start):
    queue = deque([start])
    steps = {start: 0}
    while queue:
        x, y = queue.popleft()
        for nx, ny in ((x+1, y), (x-1, y), (x, y+1), (x, y-1)):
            point = (nx, ny)
            if not walls[ny, nx] and point not in steps:
                steps[point] = steps[x, y] + 1
                queue.append(point)
    return steps


def main():
    dest = Path(__file__).resolve().parent / "mazes"
    dest.mkdir(exist_ok=True)
    cases = [
        ("deep_backtrack", 241, 181, 41, 0, False),
        ("long_detours", 321, 241, 47, 0, False),
        ("sparse_loops", 321, 241, 53, 0.004, False),
        ("braided_routes", 361, 261, 59, 0.045, False),
        ("large_branching", 481, 321, 61, 0.001, False),
        ("split_maze", 321, 241, 67, 0.01, True),
    ]
    fig, axes = plt.subplots(2, 3, figsize=(16, 9), constrained_layout=True)
    manifest = []
    for ax, (name, width, height, seed, fraction, split) in zip(axes.flat, cases):
        walls = carve(width, height, np.random.default_rng(seed), fraction)
        start = (1, 1)
        if split:
            walls[:, width//2] = True
            goal = (width-2, height-2)
            steps = distances(walls, start)
        else:
            steps = distances(walls, start)
            goal = max(steps, key=steps.get)
            assert len(steps) == np.count_nonzero(~walls)
        distance = steps.get(goal)
        assert not walls[start[1], start[0]] and not walls[goal[1], goal[0]]
        assert (distance is None) == split
        file = dest / f"{name}.txt"
        file.write_text("\n".join(
            "".join("#" if cell else "." for cell in row) for row in walls
        ) + "\n", encoding="ascii")
        manifest.append(dict(id=name, file=file.name, width=width, height=height,
                             seed=seed, start=start, goal=goal, bfs_4_steps=distance,
                             reachable_free_cells=len(steps)))
        print(name, width, height, distance)
        ax.imshow(walls, cmap="Greys", origin="lower", interpolation="nearest")
        ax.scatter([start[0], goal[0]], [start[1], goal[1]], c=["#257ac2", "#e45a29"], s=35)
        ax.set_title(f"{name} | {width} × {height}")
        ax.set_axis_off()
    save_json(dest / "manifest.json", manifest)
    fig.savefig(dest / "overview.png", dpi=175)
    plt.close(fig)


if __name__ == "__main__":
    main()
