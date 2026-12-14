import numpy as np
import heapq

from map_loader import iter_grids

MAP_SIZE = 1000

directions1 = np.array([[1, 0], [0, 1], [-1, 0], [0, -1]])
directions2 = np.array([[1, 0], [0, 1], [-1, 0], [0, -1], [1, 1], [-1, 1], [-1, -1], [1, -1]])

def distance(p1, p2):
    """计算两点之间的欧几里得距离"""
    return np.sqrt((p1[0] - p2[0]) ** 2 + (p1[1] - p2[1]) ** 2)

def manhattan(p1, goal):
    """Lower bound for unit-cost four-connected grids only."""
    return abs(p1[0] - goal[0]) + abs(p1[1] - goal[1])


def octile(p1, goal):
    """计算两点之间的八分距离（适用于8向移动的启发式函数）"""
    dx = abs(p1[0] - goal[0])
    dy = abs(p1[1] - goal[1])
    return max(dx, dy) + (np.sqrt(2) - 1) * min(dx, dy)

def reconstruct_path(parent, current):
    """从终点回溯重建路径"""
    path = []
    while current is not None:
        path.append(current)
        current = parent.get(current)
    path.reverse()
    return path

def is_collision(point, obstacles, robot_radius, grid_size, *, occupancy_map=None):
    """检查某个点是否发生碰撞或超出边界"""
    x, y = point
    if occupancy_map is not None:
        height, width = occupancy_map.shape
        if not (0 <= x < width and 0 <= y < height) or occupancy_map[y, x]:
            return True
    elif not (0 <= x <= grid_size and 0 <= y <= grid_size):
        return True
        
    # 2. 障碍物碰撞检查
    for obs in obstacles:
        if distance(point, obs) <= robot_radius:
            return True
    return False


def expand_obstacles(occupancy_map, robot_radius):
    """为路径上的机器人预留保守的方形安全缓冲区。"""
    if robot_radius <= 0:
        return occupancy_map

    # 相邻格共用边界，因此只要半径大于零，就至少保留一格缓冲。
    padding = int(np.floor(robot_radius)) + 1
    height, width = occupancy_map.shape
    rows = np.arange(height)
    cols = np.arange(width)
    top = np.maximum(rows - padding, 0)
    bottom = np.minimum(rows + padding + 1, height)
    left = np.maximum(cols - padding, 0)
    right = np.minimum(cols + padding + 1, width)

    # 积分图可一次计算每个格子周围缓冲区内的障碍数量。
    summed = np.pad(occupancy_map != 0, ((1, 0), (1, 0))).cumsum(0).cumsum(1)
    counts = (summed[bottom[:, None], right] - summed[top[:, None], right]
              - summed[bottom[:, None], left] + summed[top[:, None], left])
    return counts > 0


def A_star(start, goal, obstacles, grid_size, robot_radius, directions, *, occupancy_map=None, stats=None, heuristic=octile):
    """
    A* 路径规划，可传入按 [y, x] 索引的占用栅格，非零值表示障碍。
    """
    if stats is not None:
        stats["expanded"] = 0
    if occupancy_map is not None:
        occupancy_map = expand_obstacles(occupancy_map, robot_radius)
        if any(
            is_collision(point, obstacles, robot_radius, grid_size, occupancy_map=occupancy_map)
            for point in (start, goal)
        ):
            return []

    # 将 numpy 数组转换为元组，以便作为字典的键（可哈希）
    start_tuple = tuple(start)
    goal_tuple = tuple(goal)
    
    cost = {start_tuple: 0}
    parent = {start_tuple: None}
    heap = []
    
    # 引入一个计数器作为 tie-breaker，防止 heapq 比较 numpy 数组或元组时报错
    counter = 0 
    heapq.heappush(heap, (cost[start_tuple] + heuristic(start, goal), counter, start_tuple))
    
    while heap:
        # 弹出 f 值最小的节点
        _, _, current_tuple = heapq.heappop(heap)
        
        if current_tuple == goal_tuple:
            break
            
        if stats is not None:
            stats["expanded"] += 1
        current_np = np.array(current_tuple)
        
        for direction in directions:
            new_point_np = current_np + direction
            new_point_tuple = tuple(new_point_np)
            
            # 【核心修复】：加入碰撞检测和边界检查
            if is_collision(new_point_np, obstacles, robot_radius, grid_size,
                            occupancy_map=occupancy_map):
                continue

            # 斜向移动时，两个相邻的正交格也必须空闲，避免切过障碍的角。
            if occupancy_map is not None and direction[0] and direction[1]:
                x, y = current_tuple
                next_x, next_y = new_point_tuple
                if occupancy_map[y, next_x] or occupancy_map[next_y, x]:
                    continue
                
            # 计算移动代价（对角线移动代价为 sqrt(2)，直行代价为 1）
            step_cost = distance(current_np, new_point_np)
            new_cost = cost[current_tuple] + step_cost
            
            # 如果找到更短的路径，则更新代价和父节点
            if new_cost < cost.get(new_point_tuple, np.inf):
                cost[new_point_tuple] = new_cost
                parent[new_point_tuple] = current_tuple
                counter += 1 # 计数器递增，确保 heapq 比较的唯一性
                f_cost = new_cost + heuristic(new_point_np, goal)
                heapq.heappush(heap, (f_cost, counter, new_point_tuple))
                
    # 如果终点没有被访问过（即无法到达），则返回空路径
    if goal_tuple not in parent:
        return []
        
    path = reconstruct_path(parent, goal_tuple)
    return path

def Dijkstra(start, goal, obstacles, grid_size, robot_radius, directions, *, occupancy_map=None, stats=None):
    """
    Dijkstra 路径规划，可传入按 [y, x] 索引的占用栅格，非零值表示障碍。
    """
    if stats is not None:
        stats["expanded"] = 0
    if occupancy_map is not None:
        occupancy_map = expand_obstacles(occupancy_map, robot_radius)
        if any(
            is_collision(point, obstacles, robot_radius, grid_size, occupancy_map=occupancy_map)
            for point in (start, goal)
        ):
            return []

    # 将 numpy 数组转换为元组，以便作为字典的键（可哈希）
    start_tuple = tuple(start)
    goal_tuple = tuple(goal)
    
    cost = {start_tuple: 0}
    parent = {start_tuple: None}
    heap = []
    
    # 引入一个计数器作为 tie-breaker，防止 heapq 比较 numpy 数组或元组时报错
    counter = 0 
    heapq.heappush(heap, (cost[start_tuple], counter, start_tuple))
    
    while heap:
        # 弹出代价最小的节点
        _, _, current_tuple = heapq.heappop(heap)
        
        if current_tuple == goal_tuple:
            break
            
        if stats is not None:
            stats["expanded"] += 1
        current_np = np.array(current_tuple)
        
        for direction in directions:
            new_point_np = current_np + direction
            new_point_tuple = tuple(new_point_np)
            
            # 【核心修复】：加入碰撞检测和边界检查
            if is_collision(new_point_np, obstacles, robot_radius, grid_size,
                            occupancy_map=occupancy_map):
                continue

            # 斜向移动时，两个相邻的正交格也必须空闲，避免切过障碍的角。
            if occupancy_map is not None and direction[0] and direction[1]:
                x, y = current_tuple
                next_x, next_y = new_point_tuple
                if occupancy_map[y, next_x] or occupancy_map[next_y, x]:
                    continue
                
            # 计算移动代价（对角线移动代价为 sqrt(2)，直行代价为 1）
            step_cost = distance(current_np, new_point_np)
            new_cost = cost[current_tuple] + step_cost
            
            # 如果找到更短的路径，则更新代价和父节点
            if new_cost < cost.get(new_point_tuple, np.inf):
                cost[new_point_tuple] = new_cost
                parent[new_point_tuple] = current_tuple
                counter += 1 # 计数器递增，确保 heapq 比较的唯一性
                f_cost = new_cost 
                heapq.heappush(heap, (f_cost, counter, new_point_tuple))
                
    # 如果终点没有被访问过（即无法到达），则返回空路径
    if goal_tuple not in parent:
        return []
        
    path = reconstruct_path(parent, goal_tuple)
    return path


def make_occupancy_map(seed=None):
    """在 100 个分区中放置小障碍，再分散放置三个较大的障碍。"""
    rng = np.random.default_rng(seed)
    occupancy_map = np.zeros((MAP_SIZE, MAP_SIZE), dtype=np.uint8)
    regions_per_axis = 10
    region_size = MAP_SIZE // regions_per_axis
    margin = 12
    large_regions = {tuple(rng.integers(start, start + 2, size=2)) for start in (1, 4, 6)}

    # 分区边缘留空，避免障碍相连，也为分区交界处的起终点预留空间。
    for row, col in np.ndindex(regions_per_axis, regions_per_axis):
        left = col * region_size
        top = row * region_size
        small_right = region_size - margin
        if (row, col) in large_regions:
            # 左边保留小障碍的位置，右边放大障碍，中间留出通道。
            small_right = margin + 25
            large_width = rng.integers(38, 46)
            large_height = rng.integers(45, 66)
            x = left + rng.integers(small_right + 6, region_size - margin - large_width + 1)
            y = top + rng.integers(margin, region_size - margin - large_height + 1)
            occupancy_map[y:y + large_height, x:x + large_width] = 1

        width, height = rng.integers(10, 26, size=2)
        x = left + rng.integers(margin, small_right - width + 1)
        y = top + rng.integers(margin, region_size - margin - height + 1)
        occupancy_map[y:y + height, x:x + width] = 1

    return occupancy_map


def make_reference_map():
    """复现 PythonRobotics AStar/a_star.py 示例的占用栅格和起终点。"""
    resolution = 2
    robot_radius = 1
    min_position, max_position = -10, 60
    obstacles = (
        [(x, -10) for x in range(-10, 60)]
        + [(60, y) for y in range(-10, 60)]
        + [(x, 60) for x in range(-10, 61)]
        + [(-10, y) for y in range(-10, 61)]
        + [(20, y) for y in range(-10, 40)]
        + [(40, y) for y in range(60, 20, -1)]
    )
    coordinates = np.arange(min_position, max_position, resolution)
    xs, ys = np.meshgrid(coordinates, coordinates)
    grid = np.zeros(xs.shape, dtype=bool)
    for ox, oy in obstacles:
        grid |= (xs - ox) ** 2 + (ys - oy) ** 2 <= robot_radius ** 2

    start_index = (10 - min_position) // resolution
    goal_index = (50 - min_position) // resolution
    return grid, (start_index, start_index), (goal_index, goal_index)


def draw_result(ax, result, robot_radius):
    from matplotlib.colors import ListedColormap

    name, grid, start, goal, path, status = result
    display_grid = expand_obstacles(grid, robot_radius).astype(np.uint8)
    display_grid[grid != 0] = 2
    colors = ListedColormap(["white", "#cbd5e1", "#1e293b"])
    ax.imshow(display_grid, origin="lower", cmap=colors, vmin=0, vmax=2,
              interpolation="nearest")
    if path:
        xs, ys = np.array(path).T
        ax.plot(xs, ys, color="tab:blue", linewidth=0.8)
    ax.scatter(*start, color="tab:green", s=16)
    ax.scatter(*goal, color="tab:red", s=16)
    ax.set_title(f"{name}\n{status}")
    ax.set_xticks([])
    ax.set_yticks([])


def plot_results(results, robot_radius):
    import matplotlib.pyplot as plt

    columns = min(4, len(results))
    rows = (len(results) + columns - 1) // columns
    size = (9, 9) if len(results) == 1 else (4 * columns, 3 * rows)
    _, axes = plt.subplots(rows, columns, figsize=size, layout="constrained")
    axes = np.atleast_1d(axes).ravel()
    for ax, result in zip(axes, results):
        draw_result(ax, result, robot_radius)
    for ax in axes[len(results):]:
        ax.set_visible(False)
    plt.show()


def save_result(result, robot_radius, filename):
    from matplotlib.figure import Figure

    figure = Figure(figsize=(9, 7), layout="constrained")
    draw_result(figure.subplots(), result, robot_radius)
    filename.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(filename, dpi=160)


def main():
    import argparse
    from pathlib import Path

    parser = argparse.ArgumentParser(description="Run A* and Dijkstra on the bundled grid maps.")
    parser.add_argument("--random", action="store_true", help="Run the random map demo.")
    parser.add_argument("--seed", type=int, help="Run the random demo with this seed.")
    parser.add_argument("--reference-map", action="store_true",
                        help="Run the PythonRobotics A* example map.")
    parser.add_argument("--no-show", action="store_true", help="Skip the overview window.")
    parser.add_argument("--save", nargs="?", const="astar_results", type=Path, metavar="DIR",
                        help="Save one PNG per algorithm and map (default directory: astar_results).")
    args = parser.parse_args()

    random_demo = args.random or args.seed is not None
    if args.reference_map and random_demo:
        parser.error("--reference-map cannot be combined with --random or --seed")

    if args.reference_map:
        grid, start, goal = make_reference_map()
        cases = [("reference_map", grid, start, goal, None)]
        # 参考地图按 1 米半径生成占用栅格，无需再膨胀。
        robot_radius, directions = 0, directions2
    elif random_demo:
        seed = args.seed if args.seed is not None else np.random.SeedSequence().entropy
        print(f"Map seed: {seed}", flush=True)
        cases = [("random", make_occupancy_map(seed), (0, 0), (800, 800), None)]
        robot_radius, directions = 0.5, directions2
    else:
        cases = (
            (f"{suite}/{map_id}", grid, start, goal, expected)
            for suite in ("mazes", "search")
            for map_id, grid, start, goal, expected in iter_grids(suite)
        )
        robot_radius, directions = 0, directions1

    results = []
    for name, grid, start, goal, expected in cases:
        reference = ""
        if not (random_demo or args.reference_map):
            reference = f" (BFS: {expected if expected is not None else 'No path'})"
        for planner, suffix in ((A_star, ""), (Dijkstra, "_dijkstra")):
            result_name = f"{name}{suffix}"
            path = planner(start, goal, (), max(grid.shape), robot_radius, directions,
                           occupancy_map=grid)
            status = f"{len(path) - 1} steps" if path else "No path"
            print(f"{result_name}: {status}{reference}", flush=True)
            result = (result_name, grid, start, goal, path, status)
            if args.save is not None:
                save_result(result, robot_radius, args.save / f"{result_name}.png")
            if not args.no_show:
                results.append(result)

    if args.save is not None:
        print(f"Saved PNGs to {args.save.resolve()}", flush=True)
    if results:
        plot_results(results, robot_radius)


if __name__ == "__main__":
    main()
