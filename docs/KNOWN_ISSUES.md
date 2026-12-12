# Known Issues and Limitations

Read this before comparing your results with the reference results, or before changing the code.

---

## 1. D\* Lite can wrongly report "no route" (handled by the Nov 24 fix)

**What happens:** PythonRobotics' D\* Lite repairs its search step by step as walls are found. Now and then this repair ends in a bad state and reports that the goal can't be reached, even though a route plainly exists. The map is mostly unexplored at that point, and the planner treats unexplored space as free.

**Where it was seen:** pair B, early in the run, near the start corner. With the old script, the 8-beam run stopped at 13.1 s and the 36-beam run at 25.1 s. In both, the current path was still clear when the planner gave up.

**How the current script handles it** (`src/drive_in_scene.py`, marked `Fix (Nov 24)`):
1. When the planner reports no route, it's rebuilt from scratch with every wall known so far, and planning runs again. The console prints `D* Lite found no route; rebuilt it from scratch: route found again.` and the end-of-run summary counts these as **planner rebuilds**.
2. If there is still no route but the current path is clear of every known wall, the robot keeps driving that path.

Both changes act only where the old script would have stopped the run. Runs that never hit the fault are unchanged.

**What to expect:** on pair B, rebuilds happened in 5 of 7 runs, 0–3 per run, all within the first 25 s. They don't follow the beam count. There were none on pair C.

**If you see "no path to the goal" with no rebuild line before it,** the scene is running an old copy of the script. Paste `src/drive_in_scene.py` in again.

**Root cause:** not found. A fresh plan with the same walls always found the route, so the fault is in the incremental repair, not in the map.

---

## 2. Collisions happen mostly while turning back in dead ends

**What happens:** when the robot finds that a corridor is a dead end, it turns round to drive back. Its corners swing out about 0.48 m from its centre, and in a narrow dead end they can scrape a wall.

**Evidence:**
- Both collisions whose position was logged happened during a turn-back: pair A at 24 beams, in the bottom-left dead end near (−3.8, −6.6), and pair C at 20 beams, in the top-corridor dead end near (3.1, 8.6).
- Pair B, which has no dead ends, had no collisions at any beam count and never came closer than 0.15 m.
- The same dead end on pair A is where the 36-beam baseline had most of its escapes from the safety band.

**What this means for results:** collisions don't fall steadily as beams are added. A collision at a given beam count may say more about how that one turn-back went than about the sensor.

**Possible improvement (not implemented):** slow down or rotate more carefully when a dead end is detected.

---

## 3. One scrape can count as several collisions

The referee counts a new collision each time contact starts again. On pair A at 24 beams, one scrape produced 5 `COLLISION` lines within 1.4 s.

**Advice:** record the time and position of each `COLLISION` line, and count **incidents** (separate places and times) as well as the raw number.

---

## 4. Results vary a little from run to run

CoppeliaSim's physics isn't perfectly repeatable. Two runs of the same setup (pair A, 36 beams) differed by 10 s, 1.1 m and 0.10 m of closest approach.

The reference results use **one run per beam count per pair**, so differences smaller than about 10 s or 1 m between beam counts can't be told apart from this noise. Repeat runs are the best way to tighten the conclusions.

---

## 5. Pair A ran on the pre-fix script

Pair A's reference runs (Nov 23) were made before the Nov 24 fix. The fault in issue 1 never appeared on pair A, and the fix only changes runs where it does, so pair A's numbers remain comparable with pairs B and C. A rerun of pair A with the current script should land within the run-to-run spread above.

---

## 6. Low beam counts disable some safety features

Some features use beams in particular directions, so with few beams they work less well or not at all:

- **Corridor measurement (tight-spot mode):** uses beams within ±15° of straight left and right. Use multiples of 4, so there are always beams at exactly ±90°. Other counts below 12 may have no beam there, so tight-spot mode can never switch on.
- **LiDAR bumper:** covers ±35° ahead, so it narrows as beams are removed. At 8 beams, it relies on the single forward beam.

---

## 7. Other limitations

- **True pose:** the robot uses CoppeliaSim's exact position and heading. There is no localisation, so results don't include position error.
- **Fixed map area:** the planner assumes the maze fits in a 20 × 20 m square centred on the origin (`MAZE_X`, `MAZE_Y`). A start or goal outside it gives `[Plan] No path even with an empty map`.
- **Tilt guard:** while the robot is tilted more than 5° (for example, riding up a wall), it stops mapping, because tilted beams hit the floor and would leave false walls.
- **Robot constants are hard-coded:** track width, wheel radius and footprint were measured once from the Summit XL model with `tools/measure_robot.py`. A different robot needs new values.
- **Timing measures depend on your computer:** D\* Lite time is wall-clock time, so per-reroute and total planning times will differ on other machines. Compare trends across beam counts, not absolute numbers.
- **Unused safety features:** in the reference runs, the adaptive safety gap and the footprint check rarely or never switched on. They are backups, not the reason runs passed.
