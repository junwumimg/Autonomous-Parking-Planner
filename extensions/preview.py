"""Compare raw and compressed spatial graphs and display planned parking paths."""
import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.patches import Polygon

from parking.scene import box
from parking.vehicle import vehicle_corners
from .grid_run import Quad, maps, solve
from .hybrid import replay


def main():
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.7), layout="constrained")
    grid = dict(maps())["small"]
    for ax, index, label in zip(axes, [grid, Quad(grid)], ["B1   Unit cells", "B2   Quadtree leaves"]):
        path, expanded = solve(index, (1, 1), (62, 62))
        ax.imshow(grid, origin="lower", cmap="Blues", interpolation="nearest")
        lines = []
        for y in range(64):
            for x in range(64):
                a, b, s, _ = index.leaf(x, y) if isinstance(index, Quad) else (x, y, 1, 0)
                if (x, y) == (a, b):
                    u, v = a-.5, b-.5
                    lines.append([(u, v), (u+s, v), (u+s, v+s), (u, v+s), (u, v)])
        ax.add_collection(LineCollection(lines, colors="#99b5cc", linewidths=.35))
        ax.plot(*zip(*path), color="#ef733c", lw=2)
        ax.set_title(f"{label}\n{expanded:,} expansions", loc="left")
    scene = json.loads(Path("maps/graded/parallel_hard.json").read_text(encoding="utf8"))
    ax = axes[2]
    for o in scene["obstacles"]:
        ax.add_patch(Polygon(box(o), fc="#8496ab"))
    ax.add_patch(Polygon(box(scene["target_slot"]), fc="#d9f3e9", ec="#00836c"))
    with open("results/hybrid.csv", encoding="utf8") as f:
        for r in csv.DictReader(f):
            if r["case"] != scene["id"] or r["config"] not in ("B3", "B5"):
                continue
            if r["status"] != "ok":
                continue
            path = replay(scene, json.loads(r["commands"]))
            x, y, _ = zip(*path)
            fixed = r["config"] == "B3"
            ax.plot(x, y, color="#d4622e" if fixed else "#087f75",
                    label="Fixed step" if fixed else "Adaptive step", lw=2)
            if not fixed:
                for p in (path[0], path[-1]):
                    ax.add_patch(Polygon(vehicle_corners(*p), fill=False, ec="#153353"))
    ax.set(xlim=(-5, 13), ylim=(-10, 8), aspect="equal")
    ax.legend(loc="lower center", ncol=2, frameon=False)
    ax.set_title("B3 / B5   Parallel parking\nHybrid A* rear-axle paths", loc="left")
    for ax in axes:
        ax.axis("off")
    fig.savefig("results/extension.png", dpi=140)


if __name__ == "__main__":
    main()
