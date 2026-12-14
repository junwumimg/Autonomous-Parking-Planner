"""Detailed parking scenes and vehicle-sized raster obstacles."""
import csv
import json
from itertools import combinations
from pathlib import Path

import numpy as np

from parking.scene import box, collisions, goal_pose, intersects
from parking.suite import obstacle
from .parking_run import evaluate
from .grid_run import solve
from .spatial import Quad

ROOT = Path("maps/dense")


def garage(kind, level):
    # Reuse the target dimensions only. Discard every old wall and neighbor.
    scene = json.loads(Path(f"maps/graded/{kind}_{level}.json").read_text(encoding="utf8"))
    scene["id"] = kind+"_"+level+"_filled"
    parallel = kind == "parallel"
    yaw = scene["target_slot"]["yaw"]
    depth = float(box(scene["target_slot"])[:, 1].max())
    aisle = {"easy": 7.6, "medium": 6.9, "hard": 6.2}[level]
    if parallel:
        aisle -= 1.2
    south = -depth-aisle
    scene["bounds"] = dict(x_min=-24, x_max=24, y_min=south-5.5, y_max=depth+.5)
    scene["aisle"] = dict(x_min=-24, x_max=24, y_min=south, y_max=-depth)
    scene["start_rear_axle_pose"]["x"] += dict(easy=1.3, medium=2.4, hard=3.6)[level]
    scene["start_rear_axle_pose"]["yaw"] = dict(easy=0, medium=2, hard=-3)[level]
    objects = scene["obstacles"] = []
    rng = np.random.default_rng(124)
    def add(kind, x, y, length, width, angle=0):
        objects.append(obstacle(f"{kind}_{len(objects)}", kind, x, y, length, width, angle))
    for sign in (-1, 1):
        pitch = 5.65 if parallel else 3.14 if yaw == 120 else 2.72
        off = scene["target_slot"]["length"]/2+2.45 if parallel else pitch
        for j, x in enumerate(np.arange(off, 21.4 if not parallel else 21, pitch)):
            if j == 4 and level == "easy":
                continue
            add("parked_vehicle", sign*float(x), 0, rng.uniform(4.1, 4.55),
                rng.uniform(1.72, 1.88), yaw+rng.uniform(-1.2, 1.2))
        if not parallel:
            for j in (1, 4, 7):
                if j*pitch < 22:
                    add("pillar", sign*(j-.5)*pitch, depth+.25, .36, .36)
    for j, x in enumerate(np.arange(-21.6, 22, 2.7)):
        if j in (3, 13) and level != "hard":
            continue
        add("parked_vehicle", float(x), south-2.55, rng.uniform(4.1, 4.8),
            rng.uniform(1.70, 1.93), 90+rng.uniform(-1.9, 1.9))
    for x in (-20.25, -12.15, -4.05, 4.05, 12.15, 20.25):
        add("pillar", x, south+.12, .4, .4)
    for x in (-22.9, 22.9):
        for y in (-depth-.35, south+.65):
            add("pillar", x, y, .32, .32)
    # Small posts and the physical boundary replace long artificial wall rectangles.
    for pair in combinations(objects+[scene["target_slot"]], 2):
        if intersects(*map(box, pair)):
            raise ValueError((scene["id"], pair))
    for o in objects:
        for i, axis in enumerate("xy"):
            lo, hi = (scene["bounds"][axis+k] for k in ("_min", "_max"))
            if not np.all((box(o)[:, i] >= lo) & (box(o)[:, i] <= hi)):
                raise ValueError((scene["id"], o))
    pose = scene["start_rear_axle_pose"]
    if collisions(scene, (pose["x"], pose["y"], np.deg2rad(pose["yaw"]))) or collisions(scene, goal_pose(scene)):
        raise ValueError("blocked endpoints")
    return scene


def lot(level):
    # 128 m square, 0.25 m per pixel. Seven double rows and alternating cross aisles.
    rng = np.random.default_rng(110+level)
    g = np.zeros((512, 512), dtype=np.uint8)
    counts = dict(cars=0, posts=0)
    for row in range(7):
        y = 27+70*row
        gap = [110, 385, 242][row % 3]
        for x in range(8, 500, 11):
            if abs(x-gap) < 18 or (level == 0 and abs(x-260) < 20):
                continue
            for dy in (0, 23):
                if rng.random() < [0.68, 0.85, 0.97][level]:
                    w, h = int(rng.integers(7, 9)), int(rng.integers(16, 20))
                    g[y+dy:y+dy+h, x:x+w] = 1
                    counts["cars"] += 1
            if x % 4 == 0:
                g[y+20:y+22, x+3:x+5] = 1
                counts["posts"] += 1
    return g, counts


def drivable(grid):
    # 4 x 0.25 m per side for a 1.8 m wide vehicle. Exclude perimeter service strips.
    from Astar import expand_obstacles
    blocked = expand_obstacles(grid, 3.99).astype(np.uint8)
    blocked[:, :9] = blocked[:, -10:] = 1
    blocked[:5, :] = blocked[-5:, :] = 1
    return blocked


def run_lots():
    ROOT.mkdir(exist_ok=True)
    rows = []
    for level, name in enumerate(("easy", "medium", "hard")):
        grid, counts = lot(level)
        np.save(ROOT/(name+".npy"), grid)
        raw = grid
        grid = drivable(raw)
        for mode in ("B1", "B2"):
            index = grid if mode == "B1" else Quad(grid)
            path, expanded = solve(index, (256, 10), (256, 498))
            if not path or any(grid[y, x] for x, y in path):
                raise ValueError(name)
            rows.append(dict(case=name, mode=mode, **counts, occupancy=float(raw.mean()),
                             expanded=expanded, steps=len(path)-1, path=json.dumps(path)))
            print(name, mode, counts, expanded, len(path)-1, flush=True)
    save("lots", rows)


def run_parking():
    rows = []
    for kind in ("perpendicular", "angled", "parallel"):
        for level in ("easy", "medium", "hard"):
            s = garage(kind, level)
            (ROOT/(s["id"]+".json")).write_text(json.dumps(s, indent=2)+"\n", encoding="utf8", newline="\n")
            for adaptive in (False, True):
                pair = [evaluate(s, tree, adaptive, repeats=1) for tree in (False, True)]
                if pair[0]["commands"] != pair[1]["commands"]:
                    raise ValueError("index mismatch")
                rows.extend(pair)
                print(s["id"], len(s["obstacles"]), pair[0]["config"], pair[0]["status"], flush=True)
    save("filled", rows)


def save(name, rows):
    with open(f"results/{name}.csv", "w", newline="", encoding="utf8") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    run_lots()
    run_parking()
