"""Plot the nine validated maneuvers, without invoking a path planner."""
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

from .scene import box
from .suite import cases, verify, ROOT
from .vehicle import vehicle_corners


def main():
    fig, axes = plt.subplots(3, 3, figsize=(15, 8), facecolor="#f3f6fa")
    fig.subplots_adjust(left=.03, right=.97, top=.85, bottom=.06, hspace=.28, wspace=.07)
    fig.text(.03, .94, "Reverse parking   /   Geometry checks", fontsize=22,
             weight="bold", color="#152841")
    fig.text(.03, .9, "Blue: start     •     Green: parked     •     Dotted line: rear axle     •     Orange: gear change     |     Dimensions in metres",
             fontsize=11, color="#405875")
    for ax, (scene, commands) in zip(axes.flat, cases()):
        path = verify(scene, commands)
        slot = scene["target_slot"]
        aisle = scene["aisle"]
        ax.set_aspect("equal")
        ax.set_xlim(-9, 14)
        ax.set_ylim(-13.6, 4)
        ax.axis("off")
        ax.fill_between([-9, 14], aisle["y_min"], aisle["y_max"], color="#e0e7ef")
        for item in scene["obstacles"]:
            ax.add_patch(Polygon(box(item), fc="#8394a8" if item["type"] == "parked_vehicle" else "#253952"))
        ax.add_patch(Polygon(box(slot), fc="#cbf3df", ec="#138465", ls="--"))
        for pose, color in [(path[0], "#2563bb"), (path[-1], "#088568")]:
            ax.add_patch(Polygon(vehicle_corners(*pose), fc=color))
        ax.plot(*path[:, :2].T, ":", color="#11233e", lw=1.8)
        if commands[-1][0] > 0:
            ax.plot(*path[path[:, 0].argmin(), :2], "o", color="#f48323", ms=5)
        ax.set_title(scene["id"].replace("_", "   /   ").title(), loc="left",
                     color="#152841", weight="bold", fontsize=12)
        ax.text(-9, -13.3, f"Slot {slot['length']} × {slot['width']}     Aisle {aisle['y_max'] - aisle['y_min']:.1f}",
                color="#405875", fontsize=10)
    fig.savefig(ROOT / "overview.png", dpi=140)


if __name__ == "__main__":
    main()
