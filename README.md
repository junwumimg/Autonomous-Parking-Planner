# Autonomous Parking Planner

[中文](README.zh-CN.md) · [Development](DEVELOPMENT.md) · [Roadmap](TASKS.md)

Three independently tested simulations cover directed urban routing, grid and quadtree A* in large lots, and local Hybrid A* parking. Closed-loop control and integration across scales remain open.

![Dense parking lots](results/lots.png)

The hardest lot contains 570 parked vehicles and 79 posts. With a one-metre grid buffer, grid A* travelled 435.5 m and quadtree A* travelled 438.5 m. These are corridor routes without heading constraints.

![Local Hybrid A* paths](results/filled.png)

In nine dense local scenes, fixed steps passed 9/9 fine collision replays. Adaptive steps passed 8/9, exceeding the 1,200-expansion budget on the medium parallel case. [Raw results](results/filled.csv) · [Detailed report in Chinese](docs/extensions.md)

![Directed road network](results/district.png)

After setup, run the following from the repository root to regenerate the dense maps, local paths and district routes. These commands overwrite generated outputs.

~~~sh
python -m extensions.dense
python -m extensions.dense_preview
python -m extensions.district
~~~

Run from the repository root with Python and pip. OpenCV is optional for the separate PNP.py demo.

~~~sh
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
python Astar.py --no-show
python -m parking.scene
python visualize_map.py maps/graded/parallel_hard.json --save scene.png
~~~

To regenerate the nine JSON files and their overview, run python -m parking.suite then python -m parking.preview. These overwrite generated files in maps/graded. See [third-party notice](third_party/PythonRobotics-LICENSE). Project license pending owner approval.

## Reproduce the grid comparison

~~~sh
python benchmark.py --repeats 4 --out my_run.csv
python plot_benchmark.py my_run.csv
~~~

The first command saves one row per trial. The second creates my_run.png. All 224 recorded runs matched the shortest-path references or correctly reported an unreachable goal. Each method used the same four-connected unit-cost grid with zero inflation.

|Method|Correct maps|Expansion events|Sum of per-map median times|
|---|---:|---:|---:|
|BFS|14/14|542,870|1.597 s|
|Dijkstra|14/14|542,870|21.943 s|
|A* with octile distance|14/14|530,766|24.053 s|
|A* with Manhattan distance|14/14|511,773|21.518 s|

![Expansion counts](results/grid_comparison.png)

BFS uses a simple queue and integer coordinates. The heap-based implementations also pay for NumPy operations per edge. Manhattan distance is a tighter lower bound for these four-connected moves. Switching from octile to Manhattan reduced expansions by 3.58% in the same A* implementation. With diagonal moves costing √2, Manhattan distance can overestimate the remaining cost.

Counts include repeated expansions. Times include path reconstruction and exclude loading, validation and plotting. CPU load was uncontrolled. These measurements cover point robots only. A parking planner also needs to model heading, steering limits, reverse motion and footprint clearance. See the [raw CSV](results/grid_comparison.csv) and [Chinese guide](README.zh-CN.md#experiments).
