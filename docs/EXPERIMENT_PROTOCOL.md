# Experiment Protocol: Sensor-Count Test

How to repeat the experiment, or run your own version of it. For loading the script and setting up each scene, see [`LOADING_THE_SCRIPT.md`](LOADING_THE_SCRIPT.md).

---

## Question

How does the number of LiDAR beams affect a robot that drives through an unknown maze with D\* Lite under the freespace assumption?

**Prediction (made before the runs):**
- Below some beam count, results vary from run to run and are unreliable.
- Above that count, the robot reaches the goal every time.
- Adding beams beyond that point mostly makes the robot more certain about its surroundings. Any gain in time is small.

---

## What changes

**Only the number of LiDAR beams:** 8, 12, 16, 20, 24, 36 and 72.

These are all multiples of 4, so there are always beams at exactly ±90°. The corridor measurement needs those (see `KNOWN_ISSUES.md`, issue 6). Beams are spaced evenly, 360/N degrees apart.

Each beam count runs the same three start–goal pairs, so any difference on a pair comes from the beams.

| Pair | Robot start (X, Y), heading 0° | Goal disc (X, Y) | Straight line | Route type |
|---|---|---|---|---|
| A | (−9.000, 1.050) | (9.025, −9.250) | 20.8 m | Two dead ends; a long wall found late |
| B | (−9, −9) | (7, 9) | 24.1 m | Corridors only, no dead ends |
| C | (−9, 9) | (9, −1) | 20.6 m | Two dead ends: top corridor and a bottom pocket |

An optional pair D, not run in the reference results: start (1, −9), goal (−3, 1), a 10.8 m straight line into the boxed-in centre. Check that both tiles are open floor before using it.

---

## What stays fixed

| Setting | Value | Where |
|---|---|---|
| Maze | closedLoopv2 (20 × 20 m, corridors about 1.8 m wide) | scene |
| Robot | Robotnik Summit XL, true pose | scene |
| LiDAR range | 3.5 m | `MAX_RANGE` in `tools/add_lidar.py`, `LIDAR_RANGE` in the script |
| LiDAR height | 0.3 m above the robot origin | `HEIGHT` in `tools/add_lidar.py` |
| Scan interval | 0.2 s of simulated time | `SCAN_EVERY` |
| Grid | 100 × 100 cells of 0.2 m | `RES`, `MAZE_X`, `MAZE_Y` |
| Safety gap | 0.5 m in open space; 0.35 m minimum in tight spots | `INFLATE`, `INFLATE_MIN` |
| Speeds | 0.3 m/s normal, 0.15 m/s in tight spots and before bends | `V_MAX`, `V_TIGHT` |
| Goal tolerance | 0.3 m | `GOAL_TOL` |
| Time limit | 1,200 s of simulated time | `TIME_LIMIT` |
| Start heading | 0° | scene |
| Script | `src/drive_in_scene.py`, identical in every scene | scene |
| CoppeliaSim | V4.10.0 (rev. 0), physics settings as saved in the scene | — |

If you change any of these, change it in every scene and say so when you report results.

---

## Setting up the scenes

Make one scene copy for each beam count and pair: 7 × 3 = 21 scenes.

```
my_runs/
  N08/  A/  B/  C/
  N12/  A/  B/  C/
  ...
  N72/  A/  B/  C/
```

For each one:
1. Start from `scenes/closedLoopv2_freespace.ttt` with the script loaded.
2. Set the beam count with `tools/add_lidar.py` (simulation stopped).
3. Set the robot and goal positions for the pair by typing them into the position dialog. Don't drag them.
4. Save the scene into its folder. Each run's PNG map is saved next to its scene, so the folder keeps the run's map automatically.

If you change the script, paste the new version into **every** scene before running again.

---

## Running

1. Open a scene and press Play. Don't touch the scene while it runs.
2. The run ends by itself (goal reached, no path, or time limit).
3. Copy the `[Setup]` line and the four `[Result]` lines into that folder's `runs.md`.
4. If any `COLLISION` lines appeared, copy those too, together with the status line just before each one, which gives the position.
5. Note any rebuild lines (`rebuilt it from scratch`) and their times.

The reference results used one run per scene, which takes about 2 hours per pair. If you have time, repeat runs give you the run-to-run spread on each pair.

---

## Measures

All seven come from the end-of-run summary.

| # | Measure | From the `[Result]` lines |
|---|---|---|
| 1 | Reached the goal | `REACHED THE GOAL` |
| 2 | Time | `after … s` (simulated time) |
| 3 | Collisions | `Referee: … collisions` (also count incidents, see below) |
| 4 | Closest approach to a wall | `closest approach … m` |
| 5 | Escapes from the safety band (near misses) | `escapes from the safety band: …` |
| 6 | Distance driven | `driven … m` |
| 7 | D\* Lite time per reroute | total D\* Lite time ÷ reroutes |

**Also record:**
- planner rebuilds;
- the straight-line distance, so you can compute distance ÷ straight line and compare pairs;
- the map counts (wall, free and unseen cells).

**Collision incidents:** one scrape can produce several `COLLISION` lines. Count separate places and times as incidents, as well as the raw count.

---

## Pass / fail

A run **passes** if all of these hold:
- the robot reaches the goal within 1,200 s;
- the referee counts 0 collisions;
- the run doesn't end with "no path to the goal".

Escapes from the safety band are recorded as near misses, not failures.

---

## Comparing results

- **Within a pair:** look at how each measure changes with the beam count.
- **Across pairs:** routes have different lengths, so use ratios: distance ÷ straight line, and time ÷ straight line.
- **Noise:** with one run per setup, treat differences under about 10 s or 1 m as noise (see `KNOWN_ISSUES.md`, issue 4).
- **Planning time:** this is wall-clock time and depends on your computer. Compare its trend across beam counts, not the absolute values.

The reference results are in `results/reference/` and summarised in [`RESULTS.md`](RESULTS.md).
