# Development log

**English** · [简体中文](DEVELOPMENT.md) · [Project home](README.md) · [Roadmap](TASKS.en.md)

## 2026-12-14 · Phase 0 audit

The initial workspace contained empty work and outputs directories. The matching desktop project supplied the baseline. It had no root Git repository, dependency list, project license, CI or standalone tests. Only references/PythonRobotics had its own Git history. Commit ab4c47d preserved five top-level scripts, two map generators, maps, previews and the upstream license. The original directory was unchanged. Caches, old astar_results and the full upstream repository were excluded. No remote was configured at this stage.

### Environment and baseline runs

- Windows with Git 2.55.0. The default Python alias was unavailable. The launcher reported no registered interpreter. Python 3.12.14 managed by uv lacked NumPy and the Anaconda 3.9.13 environment lacked cv2.
- Local tests used Python 3.15.2 from micromamba, NumPy 2.5.5, Matplotlib 3.11.2, Pillow 13.0.0, OpenCV 5.0.0 and the Agg backend. Global dependencies were unchanged. The initial test framework was unittest.
- Astar.py --no-show ran six mazes and eight search maps. Each algorithm found 12 paths and correctly reported two unreachable cases. All 28 matched the manifests. [Raw output](results/grid.txt). Both eight-connected reference runs took 48 moves. Weighted distance is a separate measurement. The random large map and overwriting generators were skipped during the audit.
- vehicle_model_demo.py printed False and True with an Agg display warning. visualize_map.py saved a plot and initially printed True as an import side effect. PNP.py reported 0.3225348 px reprojection error on synthetic corners. This does not measure real camera accuracy.
- Existing functionality included grid A*, Dijkstra, integral-image inflation, loaders, synthetic cases, footprint corners, convex containment and plotting. PnP ran independently.
- Issues included duplicated loops, stale queue entries, Euler integration and import side effects. The historical simulate2 ignored total_distance and reset heading. It is excluded from validation.
- At baseline the project lacked its own Hybrid A*, Reeds–Shepp, speed profiles, bidirectional tracking, closed-loop simulation, parking benchmarks, GIF and release.

### Third-party attribution

The clean PythonRobotics checkout at [ef64608](https://github.com/AtsushiSakai/PythonRobotics/tree/ef64608ceb0012f2a0b3d532fddc80243e807cfa) carries an [MIT notice](third_party/PythonRobotics-LICENSE). The original make_reference_map credits its example. HybridAStar, ReedsSheppPath and pure_pursuit were identified as references. These modules were not copied. Record author, version, license and changes for any future adapted files.

## 2026-12-14 · Geometry

Extracted vehicle geometry, replaced Euler stepping with constant-steering integration, shared the rear-axle goal between plotting and checks, and added SAT, bounds, tests and CI. The default PNG hash was unchanged. The demo still reported False and True.

[Endpoint results](results/endpoints.txt) showed six clear starts and six contained goals. Only occupied_goal intersected occupied_slot. The other five passed static checks alone. The command python -m unittest discover -s tests -v passed 10 tests in 14.748 s.

## 2026-12-14 · Graded maps

Added three levels for each maneuver. The initial hard angled start intersected the opposite wall, and the medium parallel maneuver struck the car ahead. Changed the angled axis to 120°, used absolute projections for depth and added a final forward adjustment in the narrower parallel cases. Running python -m parking.suite checked obstacle separation, footprint, bounds and containment at intervals up to 0.025 m. [Sample counts](results/graded.txt). All 11 tests passed in 16.647 s, including replay from saved JSON. Geometry alone does not establish search difficulty.

## 2026-12-14 · Grid comparison

Added benchmark.py, plot_benchmark.py and regression tests. Astar.py retained the default octile heuristic and gained optional heuristics and expansion counters. Ran python benchmark.py --repeats 4 --out results/grid_comparison.csv and python plot_benchmark.py results/grid_comparison.csv. All 224 trials passed [validation](README.md#experiments). All 14 tests passed. Rechecked reference-map output and the difficult parallel preview. Future work should distinguish unique states from repeated expansions and isolate stale-entry filtering.

## 2026-12-14 · Multiscale experiments

Completed B1–B6, directed routing and dense local tests. Added three 512² grids, nine two-row scenes and an irregular district generator while retaining simple controls. See the [experiment report](docs/extensions.en.md) for methods, failures and CSVs.

An early local search missed contact. Preserved the original trials, tightened sampling and added a search margin. Initial lot routes slipped through narrow gaps. Added four-cell inflation and excluded perimeter strips. B3/B4 passed 9/9 dense scenes and B5/B6 passed 8/9. Both adaptive configurations exhausted their budgets on parallel_medium_filled. Buildings provide visual context and directed edges define connectivity. Live traffic and closed-loop control remain open.

All 20 tests passed locally in 41.466 s. Next steps include shorter fallback maneuvers, Reeds–Shepp connections, start perturbations and continuous clearance checks.

## 2026-12-14 · Publication and documentation

Merged the remote Apache 2.0 license and retained the upstream MIT notice. The first CI run failed. After allowing 1e-10 absolute tolerance for generated floating-point geometry and updating workflow diagnostics, [CI for bae8012](https://github.com/junwumimg/Autonomous-Parking-Planner/actions/runs/49256843096) passed on Python 3.12. Added paired English and Simplified Chinese documentation for the project, experiments, model, maps, development history and roadmap.
