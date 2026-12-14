# Autonomous Parking Planner

[中文](README.zh-CN.md) · [Development](DEVELOPMENT.md) · [Roadmap](TASKS.md)

Simulation research in progress. The current baseline covers grid search, a bicycle model, rectangular footprint checks and nine graded parking cases. The illustrated trajectories are constructed feasibility checks. Hybrid A* and closed-loop control are pending.

![Nine parking cases](maps/graded/overview.png)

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
