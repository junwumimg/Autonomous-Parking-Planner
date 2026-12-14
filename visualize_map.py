"""Plot a parking scene from a JSON map."""
import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle
import numpy as np

from vehicle_model_demo import LB, LF, vehicle_corners


def rectangle_corners(center, length, width, yaw):
    forward = np.array([np.cos(yaw), np.sin(yaw)])
    left = np.array([-forward[1], forward[0]])
    signs = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]])
    return center + signs[:, :1] * length / 2 * forward + signs[:, 1:] * width / 2 * left


def plot_scene(scene):
    fig, ax = plt.subplots(figsize=(10, 6), layout="constrained")
    aisle = scene["aisle"]
    ax.add_patch(Rectangle(
        (aisle["x_min"], aisle["y_min"]),
        aisle["x_max"] - aisle["x_min"], aisle["y_max"] - aisle["y_min"],
        facecolor="#e9edf2", edgecolor="#a6b1bd", label="Driving aisle",
    ))

    slot = scene["target_slot"]
    center = np.array(slot["center"])
    slot_corners = rectangle_corners(
        center, slot["length"], slot["width"], np.deg2rad(slot["yaw"])
    )
    ax.add_patch(Polygon(slot_corners, fill=False, edgecolor="#187350",
                         linestyle="--", linewidth=2, label=f"Slot {slot['id']}"))

    obstacle_styles = {"parked_vehicle": ("#d97742", "Parked vehicles"), "wall": ("#475569", "Walls"), "pillar": ("#7c3aed", "Pillars"), "island": ("#73915d", "Islands")}
    shown = set()
    for obstacle in scene["obstacles"]:
        corners = rectangle_corners(
            np.array(obstacle["center"]), obstacle["length"], obstacle["width"],
            np.deg2rad(obstacle["yaw"]),
        )
        kind = obstacle["type"]
        color, label = obstacle_styles.get(kind, ("#64748b", kind))
        ax.add_patch(Polygon(corners, facecolor=color, alpha=0.8,
                             label=label if kind not in shown else None))
        shown.add(kind)

    start = scene["start_rear_axle_pose"]
    goal_yaw = np.deg2rad(scene["parking_heading"])
    goal = center - (LF - LB) / 2 * np.array([np.cos(goal_yaw), np.sin(goal_yaw)])
    poses = [
        (np.array([start["x"], start["y"]]), np.deg2rad(start["yaw"]), "#2354a4", "Start"),
        (goal, goal_yaw, "#187350", "Goal"),
    ]
    for rear, yaw, color, label in poses:
        ax.add_patch(Polygon(vehicle_corners(*rear, yaw), fill=False,
                             edgecolor=color, linewidth=1.6, label=label))
        ax.plot(*rear, marker="o", color=color, markersize=4)
        ax.quiver(*rear, np.cos(yaw), np.sin(yaw), angles="xy",
                  scale_units="xy", scale=0.7, color=color)

    bounds = scene["bounds"]
    ax.set(xlim=(bounds["x_min"], bounds["x_max"]),
           ylim=(bounds["y_min"], bounds["y_max"]),
           xlabel="X (m)", ylabel="Y (m)", title=scene["id"], aspect="equal")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.14), ncol=4)
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    default_map = Path(__file__).resolve().parent / "maps" / "angled_60.json"
    parser.add_argument("map", nargs="?", type=Path, default=default_map)
    parser.add_argument("--save", type=Path, help="Save the plot instead of opening a window.")
    args = parser.parse_args()

    with args.map.open(encoding="utf-8-sig") as file:
        scene = json.load(file)
    fig = plot_scene(scene)
    if args.save:
        fig.savefig(args.save, dpi=150)
        plt.close(fig)
    else:
        plt.show()


if __name__ == "__main__":
    main()

