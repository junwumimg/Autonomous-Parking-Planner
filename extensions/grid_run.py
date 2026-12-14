"""B1 vs B2: unit grid versus shared-edge quadtree leaf graph."""
import csv
from statistics import median
from time import perf_counter
import sys

import numpy as np

from .routing import astar
from .spatial import Quad


def maps():
    for n, name in [(64, "small"), (128, "garage"), (256, "large"),
                    (512, "open"), (128, "dense"), (128, "narrow")]:
        grid = np.zeros((n, n), dtype=np.uint8)
        if name == "dense":
            grid[:] = np.random.default_rng(42).random((n, n)) < .32
            grid[1, :] = grid[:, -2] = 0
        elif name == "narrow":
            for i, x in enumerate(range(8, n-5, 12)):
                grid[:, x:x+2] = 1
                y = n-6 if i % 2 == 0 else 3
                grid[y:y+3, x:x+2] = 0
        else:
            # Repeated parking rows with cross aisles. Sparse islands on the open map.
            spacing = 128 if name == "open" else 16
            for y in range(8, n-4, spacing):
                for x in range(6, n-8, spacing*2):
                    grid[y:y+4, x:x+20] = 1
        yield name, grid


def l1(p, q):
    return abs(p[0]-q[0])+abs(p[1]-q[1])


def neighbors(tree, u):
    x, y, s, _ = u
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        k = y if dx else x
        end = k+s
        while k < end:
            a = x+s if dx == 1 else x-1 if dx else k
            b = y+s if dy == 1 else y-1 if dy else k
            if not (0 <= a < tree.n and 0 <= b < tree.n):
                break
            v = tree.leaf(a, b)
            if not v[3]:
                yield v
            k = (v[1] if dx else v[0])+v[2]


def solve(index, start, goal):
    if index[start[1], start[0]] or index[goal[1], goal[0]]:
        return [], 0
    if not isinstance(index, Quad):
        n = len(index)

        def edges(p):
            x, y = p
            for a, b in ((x+1, y), (x-1, y), (x, y+1), (x, y-1)):
                if 0 <= a < n and 0 <= b < n and not index[b, a]:
                    yield (a, b), 1
        path, _, count = astar(start, goal, edges, lambda p: l1(p, goal))
        return path, count

    first, last = index.leaf(*start), index.leaf(*goal)

    def anchor(u):
        if u == first:
            return start
        if u == last:
            return goal
        return u[0]+u[2]//2, u[1]+u[2]//2

    def edges(u):
        for v in neighbors(index, u):
            yield v, l1(anchor(u), anchor(v))

    leaves, _, count = astar(first, last, edges, lambda u: l1(anchor(u), goal))
    if not leaves:
        return [], count
    path = [start]

    def walk(target):
        p = list(path[-1])
        for axis in (0, 1):
            while p[axis] != target[axis]:
                p[axis] += 1 if target[axis] > p[axis] else -1
                path.append(tuple(p))

    for u, v in zip(leaves, leaves[1:]):
        # Clamp the previous anchor into the new square. Walk to the shared
        # edge from within u before crossing, then stay within v.
        portal = tuple(min(max(path[-1][i], v[i]), v[i]+v[2]-1) for i in (0, 1))
        walk(tuple(min(max(portal[i], u[i]), u[i]+u[2]-1) for i in (0, 1)))
        walk(portal)
        walk(anchor(v))
    walk(goal)
    return path, count


def main():
    rows = []
    for label, grid in maps():
        n = len(grid)
        start, goal = (1, 1), (n-2, n-2)
        for method in ("B1", "B2"):
            builds, searches = [], []
            for _ in range(3):
                t = perf_counter()
                index = grid.copy() if method == "B1" else Quad(grid)
                builds.append((perf_counter()-t)*1000)
                t = perf_counter()
                path, expanded = solve(index, start, goal)
                searches.append((perf_counter()-t)*1000)
            if (not path or path[0] != start or path[-1] != goal or
                    any(grid[y, x] for x, y in path) or
                    any(l1(a, b) != 1 for a, b in zip(path, path[1:]))):
                raise ValueError(label)
            size = sys.getsizeof(index) if method == "B1" else index.storage
            rows.append(dict(case=label, side=n, method=method, bytes=size,
                             expanded=expanded, steps=len(path)-1,
                             build_ms=median(builds), search_ms=median(searches),
                             build_trials=builds, search_trials=searches))
            print(label, method, size, expanded, len(path)-1, round(median(searches), 2))
    with open("results/quad.csv", "w", encoding="utf8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    main()
