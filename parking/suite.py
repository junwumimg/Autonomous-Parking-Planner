"""Deterministic reverse parking cases with constructive feasibility checks."""
import json
from math import acos, ceil, cos, radians, sin, tan
from pathlib import Path

import numpy as np

from .scene import box, collisions, goal_pose, intersects
from .vehicle import L, MAX_STEER, is_park, move

ROOT = Path(__file__).resolve().parents[1] / "maps" / "graded"
R = L / tan(MAX_STEER)


def obstacle(name, kind, x, y, length, width, yaw=0):
    return dict(id=name, type=kind, center=[x, y], length=length, width=width, yaw=yaw)


def build(kind, level):
    angle = {"parallel": 0, "angled": 120, "perpendicular": 90}[kind]
    parallel = angle == 0
    width = [3.1, 2.75, 2.45][level]
    length = ([8.2, 7.3, 6.6] if parallel else [5.8, 5.5, 5.2])[level]
    clearance = [1.0, 0.5, 0.2][level]
    aisle = ([5.6, 4.8, 4.1] if parallel else [8.5, 7.4, 6.5])[level]
    a = radians(angle)
    depth = (length * sin(a) + width * abs(cos(a))) / 2
    spacing = (length / 2 + 2.15 + clearance if parallel
               else (width / 2 + 0.9 + clearance) / sin(a))
    objects = [obstacle("curb", "wall", 0, depth + 0.25, 36, 0.3),
               obstacle("opposite", "wall", 0, -depth - aisle - 0.15, 36, 0.3)]
    for i in (-2, -1, 1, 2):
        objects.append(obstacle(f"neighbor_{i}", "parked_vehicle", i * spacing,
                                0, 4.3, 1.8, angle))
    name = kind + "_" + ["easy", "medium", "hard"][level]
    scene = dict(id=name, units=dict(distance="m", angle="deg"),
                 bounds=dict(x_min=-18, x_max=18, y_min=-depth-aisle-0.4, y_max=depth+0.5),
                 aisle=dict(x_min=-18, x_max=18, y_min=-depth-aisle, y_max=-depth),
                 target_slot=dict(id="P", center=[0, 0], length=length, width=width, yaw=angle),
                 parking_heading=0 if parallel else angle-180, obstacles=objects)
    # Invert a known reverse maneuver from the goal to construct a reachable start.
    if parallel:
        turn = R * acos(1 - 3.5 / (2 * R))
        commands = [(-2, 0), (-turn, MAX_STEER), (-turn, -MAX_STEER), (-0.9 if level == 0 else 1.15, 0)]
    else:
        commands = [(-2, 0), (-R * (np.pi - a), MAX_STEER), (-3.65 if angle == 120 else -2.6, 0)]
    pose = goal_pose(scene)
    for distance, steer in reversed(commands):
        pose = move(*pose, -distance, steer)
    scene["start_rear_axle_pose"] = dict(x=pose[0], y=pose[1], yaw=np.rad2deg(pose[2]))
    return scene, commands


def verify(scene, commands):
    start = scene["start_rear_axle_pose"]
    pose = start["x"], start["y"], radians(start["yaw"])
    obstacles = scene["obstacles"]
    for i, item in enumerate(obstacles):
        for other in [scene["target_slot"], *obstacles[:i]]:
            if intersects(box(item), box(other)):
                raise ValueError((item["id"], other["id"]))
    points = [pose]
    for distance, steer in commands:
        count = ceil(abs(distance) / 0.025)
        for _ in range(count):
            pose = move(*pose, distance / count, steer)
            points.append(pose)
    for pose in points:
        hits = collisions(scene, pose)
        if hits:
            raise ValueError((scene["id"], pose, hits))
    np.testing.assert_allclose(points[-1], goal_pose(scene), atol=1e-8)
    if not is_park(*points[-1], box(scene["target_slot"])):
        raise ValueError("vehicle outside slot")
    return np.array(points)


def cases():
    for kind in ("perpendicular", "angled", "parallel"):
        for level in range(3):
            yield build(kind, level)


if __name__ == "__main__":
    ROOT.mkdir(exist_ok=True)
    for scene, commands in cases():
        path = verify(scene, commands)
        print(scene["id"], len(path), "samples OK")
        (ROOT / (scene["id"] + ".json")).write_text(
            json.dumps(scene, indent=2) + "\n", encoding="utf8")
