"""Factorial B3-B6 benchmark with independent dense replay."""
import csv
import json
from math import hypot, pi, radians
from pathlib import Path
from statistics import median
from time import perf_counter

from parking.scene import box, collisions, goal_pose
from parking.vehicle import is_park
from .hybrid import World, plan, replay


def evaluate(scene, tree, adaptive, repeats=3):
    build, search = [], []
    for _ in range(repeats):
        t = perf_counter()
        world = World(scene, tree)
        build.append((perf_counter()-t)*1000)
        t = perf_counter()
        status, expanded, path = plan(scene, world, adaptive)
        search.append((perf_counter()-t)*1000)
    length = switches = error = heading = None
    if status == "ok":
        points = replay(scene, path)
        gx, gy, gt = goal_pose(scene)
        x, y, t = points[-1]
        error = hypot(x-gx, y-gy)
        heading = abs((t-gt+pi) % (2*pi)-pi)
        if (error > .25 or heading > radians(5) or
                not is_park(*points[-1], box(scene["target_slot"])) or
                any(collisions(scene, p) for p in points)):
            status = "invalid_replay"
        length = round(sum(abs(d) for d, _ in path), 3)
        switches = sum(a[0]*b[0] < 0 for a, b in zip(path, path[1:]))
    return dict(case=scene["id"], config=f"B{3+tree+2*adaptive}", status=status,
                index_bytes=world.storage, build_ms=median(build), search_ms=median(search),
                expansions=expanded, pose_checks=world.checks, length_m=length,
                switches=switches, error_m=error, error_rad=heading,
                commands=json.dumps(path), build_trials=json.dumps(build),
                search_trials=json.dumps(search))


def main():
    rows = []
    for p in sorted(Path("maps/graded").glob("*.json")):
        scene = json.loads(p.read_text(encoding="utf8"))
        for adaptive in (False, True):
            pair = [evaluate(scene, tree, adaptive) for tree in (False, True)]
            rows.extend(pair)
            if pair[0]["commands"] != pair[1]["commands"]:
                raise ValueError("index changed solution")
        print(p.stem, [r["status"] for r in rows[-4:]], flush=True)
    with open("results/hybrid.csv", "w", newline="", encoding="utf8") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    for i in range(3, 7):
        group = [r for r in rows if r["config"] == f"B{i}"]
        print(i, {k: round(median(r[k] for r in group if r[k] is not None), 3) if any(r[k] is not None for r in group) else None
                  for k in ("index_bytes", "build_ms", "search_ms", "expansions", "length_m", "switches")})
    if any(r["status"] == "invalid_replay" for r in rows):
        raise SystemExit("failed fine validation")


if __name__ == "__main__":
    main()
