# Design: How the Navigation Works

This explains what `src/drive_in_scene.py` does and why. Lecture references (for example "L06 s11") are to the CSCI 4490 slides: L06 s11 means Lecture 06, slide 11.

---

## The idea

The robot starts with **no map**. It assumes that any space it hasn't seen is free (the **freespace assumption**), plans the shortest path to the goal, and drives it. As the LiDAR finds walls, they go into a map. When a wall blocks the path, the robot **replans**. In short: plan through the unknown, replan when blocked (L06 s11).

The planner is **D\* Lite** (Koenig & Likhachev, 2002; L06 s23). It repairs only the part of its search that a map change affects, rather than planning again from scratch each time.

---

## The loop

**Every 0.2 s of simulated time (`SCAN_EVERY`):**

1. **Scan and map.** Read every LiDAR beam and vote the readings into the occupancy grid. Mapping is skipped while the robot is tilted more than 5°.
2. **Measure the corridor** from the side beams (±15° of straight left and right).
3. **Grow the walls** by the safety gap, so the planner can treat the robot as a point.
4. **Check the path.** If the current path crosses a newly blocked cell, D\* Lite repairs its plan, and the console logs a reroute.
5. **Recover if needed.** If the robot is inside the safety band, free space around it so it can plan a way out (an "escape"). If D\* Lite still reports no route, rebuild it from scratch (a "planner rebuild").
6. **Smooth the path.**
7. **Check the footprint** of the real robot along the next 4 m of path.
8. **Keep or switch routes.** Keep the current route unless it's blocked or a new one is at least 1.0 m shorter.
9. **Redraw** the map and path in the scene.

**Every simulation step:** steer toward a point a little ahead on the path and set the wheel speeds.

---

## Parts

### Step 1: heading and goal direction (`goal_polar`)

Computes the distance ρ to a target, its bearing, and α, how far the robot must turn to face it (L03 s33–34). α is wrapped into [−π, π) with `angle_mod`, so the robot never turns the long way round. The heading comes from the robot's object matrix (L02 s19, s21). The same α is reused by the path follower.

### Occupancy grid (`OccupancyGrid`)

- **Grid:** 100 × 100 cells of 0.2 m over the 20 × 20 m maze.
- **Log-odds voting** (Thrun, Burgard & Fox, *Probabilistic Robotics*, ch. 9), built on Karim Amer's template:
  - a beam hit adds **+2.20** to the cell it ends in (hit probability 0.9);
  - each cell a beam passes through gets **−0.41** (probability 0.4);
  - the 2 cells just before a hit get no "free" vote, so a beam grazing a wall doesn't wear it away.
- **Clamping:** scores stay within [−4, 4], so a mistaken cell can always be voted back. About 6 pass-throughs cancel one hit.
- **States:** a cell is a wall if its score is above 0, free if below 0, and unseen if exactly 0.

**Why these weights:** with the textbook hit weight (+0.85), grazing beams wore holes in thin walls. In offline tests, 8% of seen wall cells were wrongly marked free and the robot got stuck in 1 of 5 mazes. The chosen weights crossed 5 of 5 mazes with no false walls and no holes.

### Safety gap (`_grow_walls`, `_gap_for`)

- **Normal gap:** 0.5 m. That's half the robot's 0.604 m width plus a margin, enough to cover turning on the spot (L04 s19, s21; L06 s33).
- **Tight spots:** when the measured corridor is narrower than about 1.5 m, walls within 2 m of the robot use a smaller gap. It's the largest gap that still leaves a lane, never less than 0.35 m (half the worst-case width of 0.70 m). In tight mode, the robot drives at 0.15 m/s, aims 0.25 m ahead, and doesn't turn on the spot near a wall.

### Planner (`FreespaceDStarLite`)

Uses PythonRobotics' D\* Lite with three changes:
1. **Heuristic:** Chebyshev distance to the robot, max(|dx|, |dy|), in place of the original constant 1. It never overestimates on an 8-connected grid, so paths stay shortest, and the search is much faster (L06 s21).
2. **Neighbour updates:** when a cell changes, its neighbours are updated too, as in Koenig & Likhachev's pseudocode. The original updates only the changed cell, which misses walls once the heuristic is informative.
3. **Unblocking:** cells can be removed from the obstacle set as well as added, so the map can correct itself.

It was checked offline against Dijkstra: about 1,000 replans on 5 random mazes, every path matched; 1,000 random add/remove checks, no mismatches.

### Recovery

- **Escape rule:** if the robot has drifted into the safety band, every cell around it looks blocked. The script frees 0.4, 0.6 or 0.8 m around the robot, whichever is the smallest that works, so it can plan a way out. The walls themselves stay in the map.
- **Planner rebuild (Nov 24 fix):** see `KNOWN_ISSUES.md`, issue 1.

### Smoothing (`_smooth`)

String pulling (L06 s33): from each point, jump to the farthest later point that can be reached in a straight line without crossing a grown wall. The line-of-sight test follows PythonRobotics' Theta\* `line_of_sight` and uses `bresenham`. Straight segments are then filled back in cell by cell, so the follower always has points every 0.2 m.

### Footprint check (`_first_bad_pose`, `rectangle_check`)

Checks that the robot's real rectangle fits along the next 4 m of path:
- the rectangle is 0.33 m front, 0.33 m back and 0.70 m wide, plus a 0.05 m margin, checked against walls within 0.6 m (from PythonRobotics `HybridAStar/car.py`);
- at bends sharper than 35°, it also checks the 0.48 m circle the corners sweep when turning.

Where the robot doesn't fit, that spot is blocked and D\* Lite reroutes, up to 5 times per scan.

### Route stickiness

The robot switches to a new route only if the current one is blocked or the new one is at least 1.0 m shorter (`SWITCH_MARGIN`). Without this, it switched back and forth between two nearly equal routes.

### Path follower (`_follow`)

Pure-pursuit style. The target search comes from PythonRobotics `pure_pursuit.py`:
- aim at the path point 0.4 m ahead (`LOOKAHEAD`);
- turn rate = 1.5 × α, limited to ±0.8 rad/s;
- if α is over 45°, turn on the spot first, or creep forward at 0.05 m/s while turning if a wall is within 0.5 m;
- forward speed is 0.3 m/s × cos α, halved before sharp bends within the next 1 m and in tight spots.

### Wheels (`_set_wheels`)

The skid-steer Summit XL is driven as a differential drive (L03 s20): left and right wheel speeds are v ∓ ω × track / 2, divided by the wheel radius. Track (0.468 m) and wheel radius (0.1169 m) were measured from the model with `tools/measure_robot.py`.

### Safety nets

- **LiDAR bumper:** no forward motion if a beam within ±35° of straight ahead reads under 0.5 m.
- **Tilt guard:** no mapping while tilted more than 5°, because tilted beams hit the floor and leave false walls.

### Referee

`sim.checkCollision` and `sim.checkDistance` between the robot and the maze count wall contacts and record the closest approach. **The robot never uses this information.** It's only for measuring results.

---

## What's drawn

| Colour | Meaning |
|---|---|
| Green | First plan (freespace assumption) |
| Orange | Current plan |
| Purple | Path driven |
| Blue | Free cells |
| Red | Wall cells |
| Grey | Safety band (grown walls) |

At the end of a run, a PNG of the map is saved next to the scene: white free, black wall, dark grey unseen, purple driven, orange last plan.

---

## Why some choices were made

| Choice | Reason |
|---|---|
| Run inside the scene, not over the remote API | Simpler setup; the script runs in step with the simulation |
| D\* Lite, not replanning with Dijkstra or A\* | Repairs only what changed, which matters with about 150 replans per run |
| 36 beams as the default | Enough coverage in every direction without unnecessary computation |
| 0.5 m gap, raised from 0.4 m | Collisions in early runs at 0.4 m |
| Smoothing | The jagged grid path clipped corners |
| Route stickiness | The robot switched back and forth between near-equal routes |
| Tilt guard | The robot rode up a wall and mapped the floor as walls |

---

## Sources

- **PythonRobotics** (MIT), commit `ef64608`: D\* Lite (`PathPlanning/DStarLite`), `angle_mod`, `bresenham`, `pure_pursuit.py` target search, `HybridAStar/car.py` `rectangle_check`, `ThetaStar/theta_star.py` `line_of_sight`, and the ρ and α lines from `PathFinderController`.
- **Karim Amer**, `mobile-robotics-occupancy-grid-mapping` (MIT): `prob2logodds`, `logodds2prob`, `inv_sensor_model`, and the per-beam update loop.
- **Koenig, S. & Likhachev, M.** (2002). D\* Lite. *AAAI*.
- **Thrun, S., Burgard, W. & Fox, D.** *Probabilistic Robotics*, ch. 9.
- **CoppeliaSim user manual.**
