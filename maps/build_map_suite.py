"""Generate deterministic planning maps, validate endpoints, and render overviews."""
from collections import deque
import json
from pathlib import Path
import sys

import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from visualize_map import plot_scene


def search_map(kind, width, height, seed):
    rng = np.random.default_rng(seed)
    grid = np.zeros((height, width), dtype=bool)
    if kind == "warehouse":
        for y in range(12, height - 16, 32):
            for x in range(12, width - 16, 19):
                grid[y:y + 20, x:x + 8] = True
    elif kind == "city_blocks":
        for y in range(16, height - 20, 40):
            for x in range(16, width - 20, 44):
                grid[y:y + 23, x:x + 29] = True
                grid[y + 7:y + 17, x:x + 13] = False
    elif kind == "alternating_gates":
        for index, x in enumerate(range(24, width - 12, 26)):
            gate = height - 23 if index % 2 == 0 else 13
            grid[:, x:x + 3] = True
            grid[gate:gate + 10, x:x + 3] = False
    elif kind in ("rooms", "sealed_rooms"):
        for y in range(29, height - 5, 30):
            grid[y:y + 2, :] = True
            for x in range(10, width - 7, 30):
                grid[y:y + 2, x:x + 7] = False
        for x in range(29, width - 5, 30):
            grid[:, x:x + 2] = True
            for y in range(10, height - 7, 30):
                grid[y:y + 7, x:x + 2] = False
        if kind == "sealed_rooms":
            grid[:, width // 2] = True
    elif kind == "island_field":
        yy, xx = np.ogrid[:height, :width]
        for _ in range(70):
            x, y = rng.integers(14, width - 14), rng.integers(14, height - 14)
            radius = rng.integers(4, 12)
            grid |= (xx - x) ** 2 + (yy - y) ** 2 <= radius ** 2
    elif kind == "river_crossings":
        mid = width // 2
        for y in range(height):
            left = mid + int(14 * np.sin(y / 24))
            if not (24 <= y < 31 or height - 42 <= y < height - 30):
                grid[y, left - 8:left + 9] = True
    elif kind == "clutter":
        for _ in range(260):
            x, y = rng.integers(8, width - 14), rng.integers(8, height - 14)
            w, h = rng.integers(2, 10, size=2)
            grid[y:y + h, x:x + w] = True

    grid[[0, -1], :] = True
    grid[:, [0, -1]] = True
    return grid


def shortest_distance(grid, start, goal):
    height, width = grid.shape
    pending = deque([(start, 0)])
    visited = {start}
    while pending:
        (x, y), distance = pending.popleft()
        if (x, y) == goal:
            return distance
        for point in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
            nx, ny = point
            if (0 <= nx < width and 0 <= ny < height
                    and not grid[ny, nx] and point not in visited):
                visited.add(point)
                pending.append((point, distance + 1))
    return None


def save_json(path, value):
    path.write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")


def build_search_maps():
    dest = ROOT / "search"
    dest.mkdir(exist_ok=True)
    cases = [
        ("warehouse", 240, 160), ("city_blocks", 320, 220),
        ("alternating_gates", 220, 140), ("rooms", 240, 180),
        ("sealed_rooms", 240, 180), ("island_field", 260, 180),
        ("river_crossings", 300, 200), ("clutter", 280, 200),
    ]
    fig, axes = plt.subplots(2, 4, figsize=(16, 7), constrained_layout=True)
    manifest = []
    for ax, (name, width, height) in zip(axes.flat, cases):
        grid = search_map(name, width, height, seed=42)
        start, goal = (4, 4), (width - 5, height - 5)
        assert not grid[start[1], start[0]] and not grid[goal[1], goal[0]], name
        distance = shortest_distance(grid, start, goal)
        assert (distance is None) == (name == "sealed_rooms"), name
        grid_path = dest / f"{name}.txt"
        lines = ["".join("#" if blocked else "." for blocked in row) for row in grid]
        grid_path.write_text("\n".join(lines) + "\n", encoding="ascii")
        manifest.append(dict(id=name, file=grid_path.name, width=width, height=height,
                             start=start, goal=goal, bfs_4_steps=distance))
        ax.imshow(grid, cmap="Greys", origin="lower", interpolation="nearest")
        ax.scatter([start[0], goal[0]], [start[1], goal[1]], c=["#257ac2", "#e45a29"], s=24)
        ax.set_title(f"{name} | {width} x {height}")
        ax.set_axis_off()
    save_json(dest / "manifest.json", manifest)
    fig.savefig(dest / "overview.png", dpi=130)
    plt.close(fig)
    return manifest


def obstacle(name, kind, x, y, length, width, yaw=0):
    return dict(id=name, type=kind, center=[x, y], length=length, width=width, yaw=yaw)


def build_parking_maps():
    dest = ROOT / "parking"
    dest.mkdir(exist_ok=True)
    for name, angle, aisle_edge, pillar_x, blocked in [
        ("perpendicular_garage", 90, 26, 21, False),
        ("angled_garage", 60, 26, 24, False),
        ("parallel_curb", 0, 28, 19, False),
        ("narrow_garage", 90, 28, 32, False),
        ("occupied_goal", 60, 26, 24, True),
    ]:
        target_x, target_y = 38, 30
        spacing = 7 if angle == 0 else 4
        objects = [
            obstacle("north_wall", "wall", 36, 35, 68, 0.5),
            obstacle("west_wall", "wall", 2, 24, 0.5, 22),
            obstacle("east_wall", "wall", 70, 24, 0.5, 22),
            obstacle("island", "island", 47, 15, 16, 2),
            obstacle("column", "pillar", pillar_x, 23, 1, 1),
        ]
        for index, x in enumerate(range(8, 66, spacing)):
            if abs(x - target_x) < spacing:
                continue
            objects.append(obstacle(f"car_{index}", "parked_vehicle", x, target_y, 4.3, 1.8, angle))
        if blocked:
            objects.append(obstacle("occupied_slot", "parked_vehicle", target_x, target_y, 4.3, 1.8, angle))
        scene = dict(id=name, units=dict(distance="m", angle="deg"),
                     bounds=dict(x_min=0, x_max=72, y_min=12, y_max=36),
                     aisle=dict(x_min=2, x_max=70, y_min=17, y_max=aisle_edge),
                     start_rear_axle_pose=dict(x=8, y=20, yaw=0),
                     target_slot=dict(id="P02", center=[target_x, target_y],
                                      length=6.4 if angle == 0 else 5.4,
                                      width=2.4 if name == "narrow_garage" else 2.7,
                                      yaw=angle),
                     parking_heading=angle - 180, obstacles=objects)
        save_json(dest / f"{name}.json", scene)
        fig = plot_scene(scene)
        fig.savefig(dest / f"{name}.png", dpi=120)
        plt.close(fig)


if __name__ == "__main__":
    for case in build_search_maps():
        print(case["id"], case["bfs_4_steps"])
    build_parking_maps()
