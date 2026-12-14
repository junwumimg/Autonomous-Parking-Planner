# Autonomous Parking Planner

**English** · [简体中文](README.zh-CN.md)

[Grid benchmarks](#experiments) · [Parking and routing experiments](docs/extensions.en.md) · [Vehicle model](docs/model.en.md) · [Maps](maps/README.md) · [Development log](DEVELOPMENT.en.md) · [Roadmap](TASKS.en.md)

**Can a car follow the shortest path?** A grid search can find a corridor through a parking lot. A parking planner must also account for steering limits, vehicle dimensions and the final heading. A controller then has to follow the path and stop inside the bay.

This repository runs three independent simulations covering city routing, parking-lot search and local Hybrid A* maneuvers. Integration across scales and closed-loop control are still in development.

## A route through staggered parking rows

![Grid and quadtree routes through three increasingly dense lots](results/lots.png)

The lot on the right spans 128 × 128 m and contains 570 parked cars and 79 posts. Staggered openings force a detour. Quadtree A* expanded 9,294 leaves against 76,085 cells for grid A*. The quadtree route was 3 m longer. These routes establish corridor connectivity without testing the car's turning radius.

![Hybrid A* paths in dense perpendicular, angled and parallel bays](results/filled.png)

With the full vehicle footprint, fixed steps passed all nine dense cases. Adaptive steps passed eight and exhausted the search budget in the medium parallel case. The [experiment report](docs/extensions.en.md) includes the failed trial, collision checks and raw data.

After installation, run these commands from the repository root to regenerate the dense scenes, path plots and city routes. They overwrite the corresponding generated files.

~~~sh
python -m extensions.dense
python -m extensions.dense_preview
python -m extensions.district
~~~

![Shortest, fastest and rerouted journeys across a synthetic city](results/district.png)

<details>
<summary>Show the nine original geometry checks</summary>

![Constructed trajectories for the original nine cases](maps/graded/overview.png)

Blue marks the start, green the goal, dots the rear-axle trace and orange a gear change. These maneuvers were constructed in advance to test the geometry. Look at the lower-right parallel bay. Once the rear clears the neighboring vehicle, the car pulls forward to center itself. A sequence of grid cells alone does not specify that change of gear.

</details>

## Part 1 · Run the project and interpret its output

### 1. Set up Python

Run these commands in Windows PowerShell from the directory containing Astar.py and maps. Use Python 3.12 or later with pip. Only the separate PNP.py example requires OpenCV.

~~~powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
~~~

On Linux or macOS, use `python3 -m venv .venv` and `source .venv/bin/activate` for the first two commands. If PowerShell blocks activation, replace python in the remaining commands with `.\.venv\Scripts\python.exe`. Look for OK at the end of the test output.

### 2. Run one map and then the entire grid suite

~~~sh
python Astar.py --reference-map --no-show --save demo
python Astar.py --no-show
~~~

The first command writes `demo/reference_map.png` and `demo/reference_map_dijkstra.png`. Both solutions take 48 moves. Diagonal moves cost √2 on this map, so the number of moves alone cannot tell you the total cost.

The second command allows four directions. Look for 382 steps on `search/warehouse` and No path on `search/sealed_rooms`. Reporting the disconnected rooms as unreachable is a correct result.

### 3. Inspect a parking bay

~~~sh
python visualize_map.py maps/graded/parallel_hard.json --save scene.png
python -m parking.scene
~~~

Open scene.png to inspect the starting pose, goal and nearby obstacles. The second command checks the six original scenes separately. In `occupied_goal`, `inside=True` means all four corners fit in the bay, yet `goal=['occupied_slot']` indicates a collision. Checking containment alone would count this as successful parking.

Try angled_medium or perpendicular_easy in place of parallel_hard. Dimensions below are in metres.

|Geometry|Easy|Medium|Hard|
|---|---:|---:|---:|
|Bay width|3.10|2.75|2.45|
|Perpendicular and angled bay length|5.8|5.5|5.2|
|Perpendicular and angled aisle width|8.5|7.4|6.5|
|Parallel bay length|8.2|7.3|6.6|
|Parallel aisle width|5.6|4.8|4.1|
|Gap from bay edge to adjacent vehicle|1.0|0.5|0.2|

Difficulty describes the available space. The geometry checks sample the rear axle at most 2.5 cm apart and test the rotated vehicle against obstacles and map bounds. [Sample counts](results/graded.txt). A collision between samples can still be missed.

<details>
<summary>Modify a scene without changing the original</summary>

Copy [parallel_hard.json](maps/graded/parallel_hard.json) to the repository root as my_case.json. In start_rear_axle_pose, x and y locate the rear axle and yaw is in degrees. The bay center is target_slot.center. The desired vehicle heading is parking_heading. Run `python visualize_map.py my_case.json --save mine.png` and check both endpoints with the command below.

~~~sh
python -c "from pathlib import Path; from parking.scene import audit; print(audit(Path('my_case.json')))"
~~~

Clear endpoints do not establish a feasible maneuver. Editing a copy does not generate a new trajectory. Running `python -m parking.suite` replaces the nine standard JSON files in maps/graded. Running `python -m parking.preview` rebuilds the overview.

</details>

## Part 2 · Why these algorithms?

### Which node should the search expand next?

Imagine an exit six cells east and four north. With four directions, an empty map requires ten moves. Obstacles can only increase that cost. A* uses a lower bound on remaining cost to prioritize promising routes.

|Method|Priority|Best use here|Trade-off|
|---|---|---|---|
|BFS|FIFO queue|Minimum move count on unit-cost edges|Cannot directly optimize varying edge costs|
|Dijkstra|Cost so far, g|Nonnegative edge costs or a full distance field from the goal|May explore irrelevant directions for a single target|
|A*|g plus estimated remaining cost h|One destination and an informative lower bound|Evaluating h costs time, and walls can make it less informative|

Let dx and dy be the absolute coordinate differences. With h = 0, A* orders nodes as Dijkstra does.

- **Manhattan distance** is dx + dy. It gives 10 for the example, exactly the obstacle-free four-direction cost.
- **Octile distance** is max(dx,dy) + (√2 − 1) × min(dx,dy). It gives about 7.66, the cost of four diagonals and two straight moves. The original A* implementation defaults to this estimate to support eight directions.

Both are lower bounds under four-direction movement. Manhattan is tighter there but can overestimate the cost when a diagonal costs √2. Even a tight bound can produce many ties. This implementation breaks equal g + h scores by insertion order.

### Why Hybrid A* for parking?

A grid path can turn 90° at a cell. With a 2.8 m wheelbase and a 30° steering limit, the minimum rear-axle turning radius is about 4.85 m. The front overhang may still strike a post that the axle clears.

|Choice|Benefit|Cost or limitation|
|---|---|---|
|Hybrid A* vs 2D A*|Propagates continuous poses with forward and reverse arcs, grouping similar states in discrete bins|Heading increases the search space. Coarse bins can discard feasible paths|
|Reeds–Shepp vs Dubins|Both bound curvature. Reverse motion makes Reeds–Shepp useful for final approaches involving gear changes|Every segment still needs collision checks. Minimum length need not minimize shifts|
|Rectangular footprint vs a single bounding circle|Models overhangs and reduces false rejections in narrow bays|Requires additional projection tests|
|Pure Pursuit + PID vs MPC|Separates lateral and speed errors for an interpretable baseline|Lookahead and gear transitions need tuning. Joint constraints are harder to handle|

The prototype implements weighted Hybrid A* and rectangular collision checks. See the [model derivation](docs/model.en.md). Reeds–Shepp and closed-loop control remain planned work.

<a id="experiments"></a>

## Part 3 · Compare the algorithms

**BFS had the lowest elapsed time. Manhattan A* expanded the fewest nodes across the suite.** All four configurations correctly handled 12 reachable and two unreachable maps.

|Configuration|Correct maps|Expansion events|Sum of per-map median times|
|---|---:|---:|---:|
|BFS|14/14|542,870|1.597 s|
|Dijkstra|14/14|542,870|21.943 s|
|A* · Octile|14/14|530,766|24.053 s|
|A* · Manhattan|14/14|511,773|21.518 s|

![Expansion counts by map, with separate scales for the two panels](results/grid_comparison.png)

### What explains the results?

1. **Same expansions, different runtimes.** BFS and Dijkstra visit the same layers on these unit-cost maps. BFS uses a deque and integer coordinates. Dijkstra also pays for heap operations, NumPy conversions and per-edge distance calculations. The timing ratio depends on these implementations.
2. **Where does a heuristic help?** Switching only the A* heuristic from octile to Manhattan saved 18,993 expansions, about 3.58%. Against Dijkstra, Manhattan A* reduced expansions from 38,755 to 31,648 on rooms, but only from 21,597 to 21,592 on deep_backtrack. Geometry alone cannot reveal a long dead end.
3. **Can A* expand more?** On the unreachable split_maze, Manhattan A* expanded 17,894 times against 17,853 for Dijkstra. The original grid search processes some stale heap entries, and repeated expansions count. Skipping those entries is a separate optimization to test.

### Reproduce the benchmark

~~~sh
python benchmark.py --repeats 4 --out my_run.csv
python plot_benchmark.py my_run.csv
~~~

The first command prints grouped results and writes one row per trial. The second saves my_run.png next to the CSV. Use one repeat for a quick check. Compare valid, steps and expanded before comparing times.

- **Inputs.** [Six mazes](maps/mazes/manifest.json) and [eight search maps](maps/search/manifest.json) share the same endpoints across methods, neighbor order, unit edge costs and zero inflation. These tests use a point robot.
- **Measurement.** perf_counter_ns covers search and reconstruction, excluding loading, validation and plotting. Four rotated orders per map yield 224 rows. Medians are calculated per map and method, then summed across maps. An expansion counts an enumeration of neighbors, excluding the goal.
- **Validation.** Each path must match both endpoints, remain in bounds, avoid obstacles, use adjacent steps and match the reference shortest length. For unreachable goals, steps and expected are empty. Any failure produces a nonzero exit after the CSV is saved.
- **Environment.** Windows, Intel Core Ultra 5 336H, Python 3.15.2 and NumPy 2.5.5. Other local tests ran concurrently. Small timing differences are inconclusive.

[Raw data](results/grid_comparison.csv) · [Benchmark](benchmark.py) · [Search code](Astar.py) · [Regression tests](tests/test_benchmark.py)

### What should the next parking comparison measure?

Compare baseline Hybrid A*, a Reeds–Shepp connector and an additional obstacle-aware heuristic. Keep vehicle geometry, collision rules, start perturbations, tolerances and budgets fixed. Count collisions and timeouts in the denominator. Report success rate, median and P95 time, path length and gear changes. Use occupied_goal to test false acceptance. Closed-loop evaluations also need final position, heading and speed errors. This comparison is pending.

## Code and licensing

Follow [vehicle integration](parking/vehicle.py), [scene checks](parking/scene.py) and [constructed maneuvers](parking/suite.py). The reference grid reproduces a PythonRobotics example. See the [upstream MIT notice](third_party/PythonRobotics-LICENSE), [contribution history](DEVELOPMENT.en.md) and [Apache 2.0 project license](LICENSE).
