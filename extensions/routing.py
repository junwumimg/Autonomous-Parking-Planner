"""Synthetic directed urban network. Units: km, hours, km/h."""
import argparse
import csv
from heapq import heappush, heappop
from math import dist
from time import perf_counter
from statistics import median
from pathlib import Path

from Astar import reconstruct_path


def astar(start, goal, edges, heuristic):
    queue = [(heuristic(start), 0, 0, start)]
    costs, parent = {start: 0}, {start: None}
    count = expanded = 0
    while queue:
        _, _, g, u = heappop(queue)
        if g != costs[u]:
            continue
        if u == goal:
            return reconstruct_path(parent, u), g, expanded
        expanded += 1
        for v, cost in edges(u):
            new = g + cost
            if new < costs.get(v, float("inf")):
                costs[v], parent[v] = new, u
                count += 1
                heappush(queue, (new+heuristic(v), count, new, v))
    return [], float("inf"), expanded


def city(incident=False):
    # A river divides the city. Three bridges, including a bypass at y=14.
    graph = {}
    for x in range(31):
        for y in range(19):
            u = x, y
            graph[u] = {}
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                a, b = x+dx, y+dy
                if not (0 <= a <= 30 and 0 <= b <= 18):
                    continue
                if {x, a} == {15, 16} and (y not in (4, 9, 14) or (incident and y == 14)):
                    continue
                if (dx and y in (7, 11) and dx != (1 if y == 7 else -1)):
                    continue
                if dy and x in (8, 22) and dy != (1 if x == 8 else -1):
                    continue
                speed = 25
                if dx and y == 9:
                    speed = 15
                if (dx and y == 14) or (dy and x in (2, 28)):
                    speed = 70
                if dx and y == 4:
                    speed = 50
                graph[u][a, b] = (0.5, speed)
    return graph


def route(graph, start, goal, objective, use_astar=True):
    def edges(u):
        for v, (length, speed) in graph[u].items():
            yield v, length if objective == "distance" else length/speed

    def estimate(u):
        lower = dist(u, goal)*.5
        return lower/(70 if objective == "time" else 1) if use_astar else 0

    return astar(start, goal, edges, estimate)


def run(start=(2, 9), goal=(28, 9), output=Path("results/city")):
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection

    output.parent.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(1, 3, figsize=(14, 4.3), layout="constrained")
    rows = []
    for ax, (title, objective, incident, color) in zip(axes, [
            ("Shortest distance", "distance", False, "#2967b0"),
            ("Fastest route", "time", False, "#007c69"),
            ("North bridge closed", "time", True, "#bf562a")]):
        graph = city(incident)
        if start not in graph or goal not in graph:
            raise ValueError("Use integer coordinates x=0..30, y=0..18")
        reference = None
        for algorithm in ("Dijkstra", "A*"):
            trials = []
            for _ in range(7):
                t = perf_counter()
                path, cost, expanded = route(graph, start, goal, objective, algorithm == "A*")
                trials.append((perf_counter()-t)*1000)
            if not path or (reference is not None and abs(cost-reference) > 1e-9):
                raise ValueError("unreachable or cost mismatch")
            reference = cost
            segments = [graph[u][v] for u, v in zip(path, path[1:])]
            km = sum(d for d, _ in segments)
            mins = 60*sum(d/v for d, v in segments)
            rows.append(dict(scenario=title, algorithm=algorithm, km=km, minutes=mins,
                             expanded=expanded, median_ms=median(trials), path=path, trials_ms=trials))
            print(title, algorithm, km, round(mins, 2), expanded)
        ax.axvspan(15.1, 15.9, color="#b7dcef")
        ax.add_collection(LineCollection([(u, v) for u in graph for v in graph[u]],
                                         colors="#c7d2db", linewidths=.85))
        ax.plot(*zip(*path), color=color, linewidth=3.3, zorder=3)
        ax.scatter(*zip(start, goal), s=80, c=["#142d43", color], edgecolors="white", zorder=4)
        if incident:
            ax.scatter(15.5, 14, color="#bd3722", marker="x", s=95, zorder=5)
        ax.set(xlim=(-1, 31), ylim=(-1, 19), aspect="equal")
        ax.axis("off")
        ax.set_title(f"{title}\n{km:g} km   /   {mins:.1f} min", loc="left", color=color, weight="bold")
    fig.savefig(output.with_suffix(".png"), dpi=140)
    plt.close(fig)
    with output.with_suffix(".csv").open("w", encoding="utf8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--start", nargs=2, type=int, default=(2, 9))
    parser.add_argument("--goal", nargs=2, type=int, default=(28, 9))
    parser.add_argument("--output", type=Path, default=Path("results/city"))
    args = parser.parse_args()
    run(tuple(args.start), tuple(args.goal), args.output)
