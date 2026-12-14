"""Visualize measured paths, never the construction maneuvers."""
import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Polygon

from parking.scene import box
from parking.vehicle import vehicle_corners
from .hybrid import replay
import numpy as np
from .dense import ROOT, drivable


def read(name):
    with open(f"results/{name}.csv", encoding="utf8") as f:
        return list(csv.DictReader(f))


def main():
    fig, axes = plt.subplots(1, 3, figsize=(15, 6))
    fig.subplots_adjust(left=.01, right=.99, top=.80, bottom=.01, wspace=.04)
    rows = read("lots")
    for ax, label in zip(axes, ("easy", "medium", "hard")):
        grid = np.load(ROOT/(label+".npy"))
        ax.imshow(grid+drivable(grid), origin="lower", interpolation="nearest",
                  cmap=ListedColormap(["#f7f9fa", "#dbe6ed", "#455e71"]))
        for r in rows:
            if r["case"] != label:
                continue
            path = json.loads(r["path"])
            fixed = r["mode"] == "B1"
            if fixed:
                ax.set_title(f"{label.title()}   /   {r['cars']} cars, {r['posts']} posts\n"
                             f"Grid route   {int(r['steps'])*.25:g} m", loc="left", weight="bold")
            ax.plot(*zip(*path), color="#007c71" if fixed else "#e66a30",
                    ls="-" if fixed else "--", lw=2 if fixed else 1.4)
        ax.scatter([256, 256], [10, 498], color=["#193455", "#d63f20"], s=36, zorder=5)
        ax.axis("off")
    fig.suptitle("128 m × 128 m    /    Green: grid A*     Orange: quadtree A*     Pale blue: clearance buffer",
                 fontsize=13)
    fig.savefig("results/lots.png", dpi=185)
    plt.close(fig)
    fig, axes = plt.subplots(3, 1, figsize=(12, 12), layout="constrained")
    rows = read("filled")
    for ax, kind in zip(axes, ("perpendicular", "angled", "parallel")):
        name = kind+"_hard_filled"
        scene = json.loads((ROOT/(name+".json")).read_text(encoding="utf8"))
        ax.set_facecolor("#f1f5f8")
        for o in scene["obstacles"]:
            color = "#563947" if o["type"] == "pillar" else "#7a8e9d"
            ax.add_patch(Polygon(box(o), fc=color))
        ax.add_patch(Polygon(box(scene["target_slot"]), fc="#b1e7cd", ec="#137961"))
        for r in rows:
            if r["case"] != name or r["config"] not in ("B3", "B5") or r["status"] != "ok":
                continue
            path = replay(scene, json.loads(r["commands"]))
            x, y, _ = zip(*path)
            ax.plot(x, y, color="#e66a30" if r["config"] == "B3" else "#007c71", lw=2)
            if r["config"] == "B5":
                for p in path[::110]:
                    ax.add_patch(Polygon(vehicle_corners(*p), fill=False, ec="#007c71", alpha=.35))
                for p in (path[0], path[-1]):
                    ax.add_patch(Polygon(vehicle_corners(*p), fill=False, ec="#132845", lw=1.8))
        b = scene["bounds"]
        ax.set(xlim=(-24, 24), ylim=(b["y_min"], b["y_max"]), aspect="equal")
        ax.set_title(f"{kind.title()}   /   {len(scene['obstacles'])} obstacles", loc="left", weight="bold")
    fig.suptitle("Hybrid A*     /     Orange: fixed step     Green: adaptive step     Dimensions in metres")
    fig.savefig("results/filled.png", dpi=145)


if __name__ == "__main__":
    main()
