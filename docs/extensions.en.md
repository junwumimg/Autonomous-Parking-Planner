# From urban routing to a parking bay

**English** · [简体中文](extensions.md) · [Project home](../README.md) · [Source](../extensions) · [Maps](../maps/dense)

A city route follows directed edges between junctions. A parking-lot route crosses free space on an occupancy grid. The final maneuver requires position, heading and gear. These experiments run independently. They do not yet hand off a continuous route from one scale to the next.

## Reproduce the experiments

Install requirements.txt and run from the repository root. The commands replace generated outputs with the same names. Use a separate checkout to preserve the recorded results.

~~~sh
python -m extensions.district
python -m extensions.dense
python -m extensions.dense_preview
python -m extensions.grid_run
python -m extensions.parking_run
python -m extensions.preview
python -m extensions.metrics
python -m unittest discover -s tests -v
~~~

For a custom origin and destination on the regular network, choose integer coordinates with x from 0 to 30 and y from 0 to 18. This writes demo.png and demo.csv. The irregular district below uses a separate synthetic network.

~~~sh
python -m extensions.routing --start 3 8 --goal 26 10 --output demo
~~~

## 1 · Which bridge saves time?

![Three journeys across the river](../results/district.png)

The [district generator](../extensions/district.py) uses a fixed seed to build 1,395 nodes and 3,595 directed edges with one-way streets, dead ends and three bridges. The 4,844 building outlines provide visual context. Only directed edges determine connectivity. Closing a bridge removes both directions. Fixed synthetic speeds omit queues, traffic lights, turn delays and real-time traffic.

|Objective|Distance km|Time min|Dijkstra expansions|A* expansions|
|---|---:|---:|---:|---:|
|Shortest distance|7.33|20.41|1,205|545|
|Fastest route|8.41|8.95|1,134|505|
|Fastest after south bridge closes|8.88|9.42|872|493|

For distance, edges cost their length and the A* lower bound is straight-line distance. For time, divide edge length by road speed and straight-line distance by the network maximum of 60 km/h. Dijkstra cross-checks each optimal cost. [Route nodes and measurements](../results/district.csv)

A quadtree can locate nearby roads. Routing also requires directional connectivity, grade separation and turn rules. Adjacent pixels alone cannot express them. Future large-network comparisons could include [OSRM contraction hierarchies and multi-level Dijkstra](https://project-osrm.org/docs/v26.4.0/tools). These experiments use synthetic data only.

## 2 · What does spatial compression cost?

![Measured routes through three dense parking lots](../results/lots.png)

Each 128 × 128 m lot uses 0.25 m cells. Seven double rows contain vehicles 4.00–4.75 m long and 1.75–2.00 m wide. Posts measure 0.50 × 0.50 m. Four cells of obstacle inflation and excluded perimeter strips prevent shortcuts through tiny gaps. The easy map leaves a central aisle. The other two stagger openings. Each level uses a single seed, and occupancy and openings vary together.

|Lot|Cars / posts|Raw occupancy|B1 expansions|B2 expansions|B1 / B2 length in m|
|---|---:|---:|---:|---:|---:|
|Easy|384 / 72|19.4%|488|780|122 / 135|
|Medium|498 / 79|25.0%|67,927|8,311|257 / 258.5|
|Hard|570 / 79|28.7%|76,085|9,294|435.5 / 438.5|

B1 searches four-connected unit cells. B2 combines homogeneous regions into quadtree leaves and connects leaves sharing an edge. A* charges Manhattan distance between anchors. Reconstruction crosses the common edge and checks every unit step. Using the center of a leaf as its anchor can introduce detours. Both configurations share an A* implementation. Expanding a leaf and expanding a cell have different costs. The routes verify connectivity without checking long-range vehicle curvature. [Point-by-point routes](../results/lots.csv)

### Why retain simple control maps?

The [six controls](../results/quad.csv) isolate extremes. On the sparse 512² map, index storage fell from 262,272 B to 1,692 B and expansions from 259,459 to 54. On a fragmented 128² map, storage grew from 16,512 B to 74,548 B and median search time grew from 3.29 ms to 61.40 ms. Fragmentation forces subdivision. The tree adapts at build time and must be rebuilt after map changes.

![Cell search, leaf search and rear-axle trajectories](../results/extension.png)

## 3 · Separate the index from the motion step

![Actual local plans for three dense parking layouts](../results/filled.png)

Each of nine additional scenes contains 31–47 separate rectangles in two rows. Vehicles vary in size and orientation, and posts are 0.32–0.40 m wide. Generation checks obstacle separation, the bay, bounds and endpoints. Starting distance and heading vary. The search reads only scene JSON and has no access to the original constructed commands.

The [Hybrid A* prototype](../extensions/hybrid.py) propagates continuous poses. Its state key uses 0.2 m position bins, 5° heading bins and gear. Steering takes values 0° and ±30°. Each shift adds 1.5 m of equivalent cost. Weighted distance, heading error and lateral offset guide the search. This heuristic can overestimate and offers no optimality guarantee. The budget is 1,200 expansions. Fixed steps are 0.8 m. Adaptive steps are 0.4 m below 2 m from the goal, 0.8 m from 2 to 6 m and 1.6 m beyond 6 m.

Both indexes store a candidate obstacle bit mask per 0.1 m cell, with up to 63 rectangles. A lookup at the body center selects candidates for the separating axis test. Changing the index leaves the motion primitives unchanged. Commands are compared for equality between B3 and B4 and between B5 and B6 on every map.

|Config|Index|Step|Original nine|Dense nine|Median expansions on original maps|Median / P95 search ms|
|---|---|---|---:|---:|---:|---:|
|B3|Array|Fixed|9/9|9/9|330|39.74 / 404.59|
|B4|Quadtree|Fixed|9/9|9/9|330|88.68 / 1012.60|
|B5|Array|Adaptive|9/9|8/9|227|45.53 / 191.41|
|B6|Quadtree|Adaptive|9/9|8/9|227|107.59 / 480.32|

For the original nine maps, each configuration ran three times per map. The median column takes the median of per-map medians. P95 pools all 27 search times per configuration. Building and replay are excluded. Dense maps ran once per configuration for functional validation. B5 and B6 both hit the budget on parallel_medium_filled. B3 and B4 found a feasible route there. [Original trials](../results/hybrid.csv) · [Dense trials](../results/filled.csv)

**Why can a smaller index still use more peak memory?** Median container size fell from 262,272 B to 26,336 B. Building the tree still requires the original mask, and the planner stores its queue and paths. Median peak tracked allocations during building and search reached 485,512 B for B5 and 527,757 B for B6. A separate tracemalloc run per map excluded input loading. These values do not measure total process RSS. [Peaks and minimum sampled clearance](../results/metrics.csv)

**How did a missed collision change the design?** In the [early trials](../results/hybrid_coarse.csv), fixed steps on parallel_hard passed checks spaced 10 cm apart. Replay at 2.5 cm found contact with the car ahead at zero-based samples 390 and 391. Search now checks every 5 cm with 4 cm added on each side. Independent replay uses the original footprint at 2.5 cm intervals. Acceptance also requires position error ≤0.25 m, heading error ≤5° and full containment. Across the original nine cases, minimum sampled obstacle gaps were about 6.3 cm for fixed and 4.3 cm for adaptive steps. Discrete checks cannot certify continuous clearance. This simulation is unsuitable for vehicle deployment.

Next, test shorter fallback steps and a Reeds–Shepp connection on the failed parallel case. Keep the map and budget fixed, then perturb starting poses to check generalization.
