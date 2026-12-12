# Freespace Navigation in CoppeliaSim

A Robotnik Summit XL drives through an unknown maze to a goal, with no map at the start. It assumes unknown space is free, plans the shortest path with **D\* Lite**, senses walls with a ray LiDAR, votes them into an **occupancy grid**, and replans when its path is blocked.

This repository holds everything needed to repeat the CSCI 4490 experiments: the maze scene, the scripts, the experiment protocol and the reference results.

---

## ⚠️ Start here: loading the script

The scene ships with a **blank script** attached to the robot. The project code is not inside the scene. You paste it in yourself.

**Follow [`docs/LOADING_THE_SCRIPT.md`](docs/LOADING_THE_SCRIPT.md) step by step before pressing Play.** It covers:
- setting up Python for CoppeliaSim;
- opening the scene and pasting `src/drive_in_scene.py` into the blank script;
- a first run, with the result you should expect;
- changing the beam count or the start–goal pair;
- troubleshooting.

If you press Play without loading the script, nothing will happen.

---

## Quick start

Full details are in [`docs/LOADING_THE_SCRIPT.md`](docs/LOADING_THE_SCRIPT.md).

1. Install CoppeliaSim (EDU is fine) and Python 3.
2. Create a virtual environment and run `pip install -r requirements.txt`. Point CoppeliaSim at that Python.
3. Open `scenes/closedLoopv2_freespace.ttt`.
4. Double-click the blank `drive_in_scene` script under `RobotnikSummitXL` and paste in the whole of `src/drive_in_scene.py`.
5. Save the scene into a writable folder.
6. Press ▶. The robot should reach the goal in about 445–460 s of simulated time, with 0 collisions.

---

## What's in this folder

```
freespace-nav-coppeliasim/
├── README.md                      this file
├── LICENSE
├── THIRD_PARTY_LICENSES.md        PythonRobotics (MIT), Karim Amer occupancy grid template (MIT)
├── requirements.txt               numpy, pyzmq, cbor2 (+ matplotlib for plotting)
├── scenes/
│   └── closedLoopv2_freespace.ttt maze + Summit XL + 36-beam LiDAR + BLANK script
├── src/
│   ├── drive_in_scene.py          ← paste this into the blank script
│   ├── planner.py                 GridMap, FreespaceDStarLite
│   ├── occupancy.py               OccupancyGrid (log-odds voting)
│   ├── d_star_lite.py             from PythonRobotics
│   ├── step1_heading.py
│   └── pythonrobotics_utils.py    angle_mod, bresenham
├── tools/
│   ├── add_lidar.py               sets the beam count (run with simulation stopped)
│   ├── plan_in_scene.py           Steps 1–2 demo (robot stays still)
│   └── measure_robot.py           measures wheel track, radius, footprint
├── analysis/
│   ├── plot_results.py
│   └── results_template.csv
├── results/reference/             the original 21 runs: results.csv, maps, run notes
└── docs/
    ├── LOADING_THE_SCRIPT.md      ← how to load the script in a fresh instance
    ├── EXPERIMENT_PROTOCOL.md     what is fixed, what changes, what is recorded
    ├── DESIGN.md                  how the planner, mapping and driving work
    ├── RESULTS.md                 trends and conclusions
    └── KNOWN_ISSUES.md
```

---

## The experiment

Only the number of LiDAR beams changes: 8, 12, 16, 20, 24, 36 and 72 (multiples of 4, so there are always beams at exactly ±90°). Each count runs three start–goal pairs:

| Pair | Start → goal | Route |
|---|---|---|
| A | (−9.000, 1.050) → (9.025, −9.250) | two dead ends |
| B | (−9, −9) → (7, 9) | corridors only |
| C | (−9, 9) → (9, −1) | two dead ends |

Every run records:
- whether it reached the goal;
- time;
- distance driven;
- collisions;
- closest approach to a wall;
- escapes from the safety band;
- average D\* Lite time per reroute.

See [`docs/EXPERIMENT_PROTOCOL.md`](docs/EXPERIMENT_PROTOCOL.md) for the full method, and [`docs/LOADING_THE_SCRIPT.md`](docs/LOADING_THE_SCRIPT.md#changing-the-experiment) for how to set up each beam count and pair in the scene.

---

## Notes

- **Simulator:** tested with CoppeliaSim V4.10.0 (rev. 0) on macOS (Apple Silicon).
- **Pose:** the robot uses CoppeliaSim's true pose. There is no localisation.
- **Collision counting:** collisions are counted by a referee (`sim.checkCollision` against `/Maze`) that the robot never uses for driving.
- **Run-to-run variation:** physics varies a little between runs. In the original runs, the same setup varied by about ±10 s and ±1 m.

## Credits

- **PythonRobotics** (MIT): D\* Lite, `angle_mod`, `bresenham`, `pure_pursuit` target search, `HybridAStar/car.py` rectangle check, `ThetaStar` line of sight.
- **Karim Amer**, `mobile-robotics-occupancy-grid-mapping` (MIT).
- **Koenig & Likhachev**, D\* Lite (2002).
- **Thrun, Burgard & Fox**, *Probabilistic Robotics*, ch. 9.
