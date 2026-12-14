# Planning maps

**English** · [简体中文](README.zh-CN.md) · [Project home](../README.md)

These are deterministic synthetic scenarios for algorithm experiments.

## Grid search

Each search/*.txt file is a rectangular ASCII grid: # is occupied, . is free.
Read start and goal from search/manifest.json. Coordinates are [x, y], with
x as the column and y as the row index. The preview uses origin="lower", so
the first row in each text file appears at the bottom of the figure.

In Python, load rows with path.read_text().splitlines(); test occupancy with
rows[y][x] == "#". bfs_4_steps is the shortest path length for four-connected
unit-cost moves, or null when unreachable. Compare eight-connected algorithms
with a separate reference using matching diagonal costs and corner rules.

## Parking

parking/*.json uses metres and degrees in a local Cartesian frame.
Obstacles are oriented rectangles, including walls, pillars, islands and cars.
The aisle is a marked region; obstacle rectangles determine collision geometry.
occupied_goal is a negative case. The other scenes have not been run through
Hybrid A* and have no verified reference trajectory.

From the project root:

    python visualize_map.py maps/parking/angled_garage.json
    python maps/build_map_suite.py

The generator rewrites the bundled map suite and PNG previews.

## High-difficulty mazes

mazes/ uses the same ASCII grid and coordinate rules as search/.
mazes/manifest.json includes seed, endpoints and measured four-neighbor BFS
distance. Solvable cases use the farthest cell by four-neighbor BFS distance
from the start. split_maze has a full dividing wall and no path.

    python maps/build_mazes.py

## Graded and dense scenes

- The nine JSON files in graded cover perpendicular, angled and parallel bays at three levels each. The overview shows constructed geometry checks.
- The nine JSON files in dense contain two rows of cars and small posts. Three additional 512 × 512 NumPy rasters use 0.25 m cells. Zero is free and one is occupied. Apply the experiment's obstacle inflation after loading.
- The [experiment report](../docs/extensions.en.md) distinguishes constructed replays, corridor searches and Hybrid A* plans.

Run these commands from the repository root. They replace generated maps, previews and results. Save custom variants separately.

~~~sh
python -m parking.suite
python -m parking.preview
python -m extensions.dense
python -m extensions.dense_preview
~~~
