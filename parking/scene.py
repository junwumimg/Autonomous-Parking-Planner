"""Static scene checks for the bundled rectangular maps."""
import json
from pathlib import Path

import numpy as np

from .vehicle import LF, LB, vehicle_corners, is_park


def rectangle_corners(center, length, width, yaw):
    forward = np.array([np.cos(yaw), np.sin(yaw)])
    left = np.array([-forward[1], forward[0]])
    signs = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]])
    return center + signs[:, :1] * length / 2 * forward + signs[:, 1:] * width / 2 * left


def goal_pose(scene):
    yaw = np.deg2rad(scene["parking_heading"])
    rear = np.array(scene["target_slot"]["center"]) - (LF - LB) / 2 * np.array(
        [np.cos(yaw), np.sin(yaw)])
    return (*rear, yaw)


def box(item):
    return rectangle_corners(np.array(item["center"]), item["length"],
                             item["width"], np.deg2rad(item["yaw"]))


def intersects(a, b):
    """SAT for ordered rectangle corners. Contact counts as collision."""
    for polygon in (a, b):
        for dx, dy in np.diff(polygon[:3], axis=0):
            axis = np.array([-dy, dx]) / np.hypot(dx, dy)
            u, v = a @ axis, b @ axis
            if u.max() < v.min() - 1e-9 or v.max() < u.min() - 1e-9:
                return False
    return True


def collisions(scene, pose):
    car = vehicle_corners(*pose)
    bounds = scene["bounds"]
    hits = []
    for i, axis in enumerate("xy"):
        if (car[:, i].min() < bounds[axis + "_min"] or
                car[:, i].max() > bounds[axis + "_max"]):
            hits.append("bounds")
            break
    return hits + [o["id"] for o in scene["obstacles"] if intersects(car, box(o))]


def audit(path):
    scene = json.loads(path.read_text(encoding="utf-8-sig"))
    start = scene["start_rear_axle_pose"]
    pose = start["x"], start["y"], np.deg2rad(start["yaw"])
    goal = goal_pose(scene)
    return dict(start=collisions(scene, pose), goal=collisions(scene, goal),
                inside=is_park(*goal, box(scene["target_slot"])))


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[1] / "maps"
    for path in [root / "angled_60.json", *sorted((root / "parking").glob("*.json"))]:
        print(path.stem, audit(path))
