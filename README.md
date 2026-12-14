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
