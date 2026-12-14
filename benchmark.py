"""Compare four search configurations on unit-cost grids."""
import argparse
import csv
from collections import deque
from pathlib import Path
from statistics import median
from time import perf_counter_ns

from Astar import A_star, Dijkstra, directions1, manhattan, reconstruct_path
from map_loader import iter_grids


def bfs(grid, start, goal, stats):
    """FIFO suffices when every edge has the same cost."""
    stats["expanded"] = 0
    height, width = grid.shape
    if grid[start[1], start[0]] or grid[goal[1], goal[0]]:
        return []
    queue = deque([start])
    parent = {start: None}
    while queue:
        x, y = queue.popleft()
        if (x, y) == goal:
            return reconstruct_path(parent, goal)
        stats["expanded"] += 1
        for nx, ny in ((x+1, y), (x, y+1), (x-1, y), (x, y-1)):
            if (0 <= nx < width and 0 <= ny < height and
                    not grid[ny, nx] and (nx, ny) not in parent):
                parent[nx, ny] = (x, y)
                queue.append((nx, ny))
    return []


METHODS = ["BFS", "Dijkstra", "A*-octile", "A*-Manhattan"]


def solve(name, grid, start, goal, stats):
    if name == "BFS":
        return bfs(grid, start, goal, stats)
    planner = Dijkstra if name == "Dijkstra" else A_star
    options = {"heuristic": manhattan} if name == "A*-Manhattan" else {}
    return planner(start, goal, (), max(grid.shape), 0, directions1,
                   occupancy_map=grid, stats=stats, **options)


def measure(suite, case, repeats):
    label, grid, start, goal, expected = case
    for trial in range(repeats):
        offset = trial % len(METHODS)
        for name in METHODS[offset:] + METHODS[:offset]:
            stats = {}
            begin = perf_counter_ns()
            path = solve(name, grid, start, goal, stats)
            elapsed = (perf_counter_ns() - begin) / 1e6
            steps = len(path) - 1 if path else None
            valid = steps == expected
            if path:
                h, w = grid.shape
                valid &= path[0] == start and path[-1] == goal
                valid &= all(0 <= x < w and 0 <= y < h and not grid[y, x] for x, y in path)
                valid &= all(manhattan(a, b) == 1 for a, b in zip(path, path[1:]))
            yield dict(suite=suite, case=label, trial=trial+1, method=name,
                       steps=steps, expected=expected, valid=bool(valid),
                       expanded=stats["expanded"], ms=round(elapsed, 6))


def summarize(rows):
    print("suite method correct/cases expanded sum_of_median_ms")
    for suite in ("mazes", "search", "all"):
        for method in METHODS:
            groups = {}
            for row in rows:
                if row["method"] == method and suite in ("all", row["suite"]):
                    groups.setdefault((row["suite"], row["case"]), []).append(row)
            correct = sum(all(r["valid"] for r in group) for group in groups.values())
            expanded = sum(median(r["expanded"] for r in g) for g in groups.values())
            ms = sum(median(r["ms"] for r in g) for g in groups.values())
            print(suite, method, f"{correct}/{len(groups)}", int(expanded), round(ms, 2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repeats", type=int, default=4)
    parser.add_argument("--out", type=Path, default=Path("benchmark.csv"))
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error("repeats must be positive")
    rows = []
    for suite in ("mazes", "search"):
        for case in iter_grids(suite):
            rows.extend(measure(suite, case, args.repeats))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", newline="", encoding="utf8") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    summarize(rows)
    if not all(row["valid"] for row in rows):
        raise SystemExit("Validation failed. Inspect the CSV.")


if __name__ == "__main__":
    main()
