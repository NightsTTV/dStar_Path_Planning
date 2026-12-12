# Loading the Script into a Fresh CoppeliaSim Instance

This guide takes you from a fresh CoppeliaSim install to a robot driving through the maze. Follow the steps in order. Each one ends with a check, so you know it worked before you move on.

The scene file `scenes/closedLoopv2_freespace.ttt` ships with the maze, the Summit XL robot, a 36-beam LiDAR and a **blank Python script** already attached to the robot. The script is left empty on purpose. You paste the project code into it yourself, so you always know which version is running.

---

## What you need

| Item | Version / notes |
|---|---|
| CoppeliaSim (EDU is fine) | Tested with **V4.10.0 (rev. 0)** on macOS (Apple Silicon). Use **V4.7 or newer**: the script loads the API with `sim = require('sim')` and is created from the **Add → Script** menu, both of which belong to recent versions. |
| Python 3 | Any recent 3.x. CoppeliaSim runs Python scripts in a separate Python process, so it needs a Python it can find. |
| Python packages | `numpy` (used by the project), plus `pyzmq` and `cbor2` (used by CoppeliaSim to talk to Python scripts). All three are in `requirements.txt`. |
| This folder | Unzipped somewhere **writable**, because each run saves a PNG map next to the scene file. |

---

## Step 1: Set up the Python that CoppeliaSim will use

Use a virtual environment so the packages don't touch your system Python.

**macOS / Linux**

```bash
python3 -m venv ~/coppelia-venv
source ~/coppelia-venv/bin/activate
pip install -r requirements.txt      # numpy, pyzmq, cbor2
which python                         # copy this path for Step 2
```

**Windows (PowerShell)**

```powershell
py -m venv $HOME\coppelia-venv
$HOME\coppelia-venv\Scripts\Activate.ps1
pip install -r requirements.txt
(Get-Command python).Source          # copy this path for Step 2
```

**Check:** `python -c "import numpy, zmq, cbor2; print('ok')"` prints `ok`.

---

## Step 2: Point CoppeliaSim at that Python

CoppeliaSim uses the default Python on your system unless you tell it otherwise. If that Python doesn't have numpy, the script fails at start. To set it explicitly:

1. Quit CoppeliaSim.
2. Open the user settings file `usrset.txt`:
   - macOS / Linux: `~/.CoppeliaSim/usrset.txt`
   - Windows: `%AppData%\CoppeliaSim\usrset.txt`
3. Find the Python interpreter entry and set it to the path you copied in Step 1. The key's name depends on your version:
   - newer versions: `defaultInterpreters.python = /Users/you/coppelia-venv/bin/python`
   - older versions: `defaultPython = /Users/you/coppelia-venv/bin/python`

   Use whichever key already appears in your file. If neither does, add the one that matches your version.
4. Save the file and start CoppeliaSim again.

**Check:** CoppeliaSim starts without Python errors in the status bar at the bottom of the window.

---

## Step 3: Open the scene

1. **File → Open scene…**
2. Choose `scenes/closedLoopv2_freespace.ttt` from this folder.

**Check:** the **Scene hierarchy** on the left shows:

```
Maze
  ├─ startEnd      (start disc)
  └─ Goal          (goal disc)
RobotnikSummitXL
  ├─ lidar         (ray0 … ray35)
  └─ drive_in_scene   ← the blank script
```

The robot sits on the start disc at (−9.000, 1.050), facing 0°.

**Don't rename these objects.** The script finds them by these exact paths: `/RobotnikSummitXL`, `/RobotnikSummitXL/lidar`, `/Maze` and `/Maze/Goal`. It also finds the four wheel joints by name: `back_left_wheel`, `front_left_wheel`, `back_right_wheel` and `front_right_wheel`.

---

## Step 4: Open the blank script

1. In the scene hierarchy, find the script object **`drive_in_scene`** under `RobotnikSummitXL`. It has a script icon.
2. **Double-click the script icon** to open the script editor.

The editor shows a single comment line pointing to this guide. That is the placeholder.

> **The script is missing?** Go to "Creating the script yourself" at the end of this guide, then come back here.

---

## Step 5: Paste the project code

1. Open `src/drive_in_scene.py` from this folder in any text editor.
2. Select everything (**Cmd+A** / **Ctrl+A**) and copy it.
3. In the CoppeliaSim script editor, select everything there too, then paste. This replaces the placeholder comment completely.
4. Close the script editor. The changes are kept in the scene in memory.

**Rules for this step:**
- Paste the **whole** file, from the opening `"""` docstring to the MIT license comment at the end. Leave out nothing, and add nothing.
- The file is **self-contained**. PythonRobotics' D\* Lite, the occupancy grid, the planner and the Step 1 heading code are all copied into it, so no other file from `src/` needs to be loaded. The only outside package it uses is numpy.
- The file starts with a `#python` line. Leave it in. Older CoppeliaSim versions used it to pick the language; newer ones read it as an ordinary Python comment.
- Don't paste anything else into this script, such as `add_lidar.py` or `plan_in_scene.py`. Those are separate tools (see "Other scripts in this folder").

---

## Step 6: Save the scene somewhere writable

**File → Save scene as…** and save into a folder you can write to. A good choice is a new subfolder, for example `my_runs/N36_A/closedLoopv2_freespace.ttt`.

This matters because each run saves its map PNG **next to the scene file that is running**. An unsaved or read-only scene has nowhere to put it.

---

## Step 7: Press Play

1. Press **Start simulation** (the ▶ button in the toolbar).
2. Watch the console. If it isn't showing, open it from the **View** menu or the toolbar's console button.

**Check, within a few seconds.** The console should start like this (numbers for the shipped scene):

```
[Setup] 36 LiDAR beams; wheels: back_left_wheel, front_left_wheel, back_right_wheel, front_right_wheel; track 0.468 m, wheel radius 0.1169 m (hardcoded).
[Step 1] Goal 20.76 m away at bearing ... deg; robot faces +0.00 deg; turn ... deg.
[Plan] Freespace plan: 22.5 m straight toward the goal -> GREEN
```

In the scene:
- A **green** line (the first freespace plan) is drawn from the robot to the goal.
- The robot starts to move. As it scans, red (wall), blue (free) and grey (safety band) cells appear, the current plan is drawn in **orange**, and the driven path in **purple**.

While it drives, the console prints:
- a status line every 5 s of simulated time, with the position, the path left and the number of reroutes;
- a `Path blocked by a new wall … D* Lite rerouted` line each time it replans;
- a `Robot is inside the safety band` line for each escape;
- a `COLLISION with a wall (referee)` line if it touches a wall;
- a `D* Lite found no route; rebuilt it from scratch: route found again.` line if the planner falsely reports no route and is rebuilt (see `docs/KNOWN_ISSUES.md`). This is expected now and then, mostly in the first 25 s on pair B, and the run carries on normally.

The run ends by itself when one of these happens:
- the robot is within 0.3 m of the goal;
- the planner reports no path;
- 1,200 s of simulated time pass;
- you press Stop.

It then prints an end-of-run summary between two lines of `=` signs: four `[Result]` lines with the result, time, distance, reroutes, total D\* Lite time, bumper stops, escapes, footprint fixes, planner rebuilds, collisions, closest approach and map counts. It also saves `freespace_run_N36_<date_time>.png` next to the scene. Copy the `[Setup]` line and the `[Result]` lines into your run log.

**Expected result for the shipped scene (pair A, 36 beams):** the robot reaches the goal in roughly 445–460 s of simulated time and about 82 m driven, with 0 collisions. Physics varies a little between runs, so expect differences of around ±10 s and ±1 m. If your run falls in that range, your setup matches the original.

---

## Changing the experiment

Change only the thing you're testing, and save a copy of the scene for each setup (see `docs/EXPERIMENT_PROTOCOL.md` for the full method).

### Beam count

1. Stop the simulation.
2. Follow the instructions at the top of `tools/add_lidar.py`: set `N_RAYS` (use a multiple of 4, such as 8, 12, 16, 20, 24, 36 or 72) and run it with the simulation **stopped**. It removes the old LiDAR and adds the new one, with beams spaced 360/N degrees apart.
3. **Check:** the `lidar` object now holds `ray0` … `ray(N−1)`.
4. Save the scene as a new copy, such as `my_runs/N12_A/closedLoopv2_freespace.ttt`.
5. Press Play. The `[Setup]` line should print the new count.

You don't need to touch `drive_in_scene` for this. It finds whatever beams exist when the simulation starts.

### Start–goal pair

1. Stop the simulation.
2. Select the robot (`RobotnikSummitXL`), open the **position dialog** and **type** the X and Y values. Don't drag the robot, because dragging is imprecise. Leave Z and the orientation as they are (heading 0°).
3. Do the same for the goal disc (`Maze/Goal`).
4. Save the scene as a new copy.

| Pair | Robot start (X, Y) | Goal disc (X, Y) |
|---|---|---|
| A (shipped) | (−9.000, 1.050) | (9.025, −9.250) |
| B | (−9, −9) | (7, 9) |
| C | (−9, 9) | (9, −1) |

### After you change the code

If you edit `src/drive_in_scene.py`, paste it again (Step 5) into **every** scene copy you plan to run. Each copy stores its own copy of the script.

---

## Creating the script yourself

Use this only if the scene has no `drive_in_scene` script, or if the script was created in the wrong language.

1. Stop the simulation.
2. If a broken or Lua script is attached to the robot, select it in the hierarchy and delete it.
3. In the scene hierarchy, **right-click `RobotnikSummitXL` → Add → Script → Simulation script → Non-threaded → Python.** The new script appears as a child of the robot. If it appears at the top level instead, drag it onto `RobotnikSummitXL`.
4. Rename it `drive_in_scene` (double-click its name).
5. Go back to Step 4.

The script **must be non-threaded Python**. The project uses the non-threaded callbacks `sysCall_init`, `sysCall_sensing`, `sysCall_actuation` and `sysCall_cleanup`. A threaded script won't call them correctly.

---

## Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| `ModuleNotFoundError: No module named 'numpy'` | CoppeliaSim is using a different Python. Redo Step 2 and restart CoppeliaSim. |
| Errors mentioning `zmq` or `cbor2`, or Python scripts never start | Those packages are missing from the Python that CoppeliaSim uses. Run `pip install pyzmq cbor2` in that environment (Step 1). |
| Lua syntax errors after pasting | The script was created as a Lua script. Delete it and create a Python one ("Creating the script yourself"). |
| Nothing happens on Play and no `[Setup]` line appears | The script is still the blank placeholder, isn't attached to `RobotnikSummitXL`, or is threaded. Check the hierarchy, then recreate the script if needed. |
| `[Setup] No LiDAR found at /RobotnikSummitXL/lidar` | The `lidar` object is missing or was renamed. Run `tools/add_lidar.py` with the simulation stopped. |
| `[Setup] wheel joints not found: [...]` | A wheel joint was renamed or the robot model is different. The names must match those in Step 3. |
| `[Setup] Collision referee not available` | The run still works, but collisions and closest approach aren't measured. Check that the maze object is named `Maze` at the top level. |
| `[Plan] No path even with an empty map` | The robot or the goal is outside the 20 × 20 m square around the origin. Check their positions. |
| `[Result] Could not save the map PNG` | The scene is unsaved or in a read-only folder. Redo Step 6. |
| Robot stops early with "no path to the goal" in open space, and no `rebuilt it from scratch` line appears before it | The scene is running an old copy of the script, from before the Nov 24 fix. Paste the current `src/drive_in_scene.py` again (Step 5). The current version always prints `planner rebuilds:` in its `[Result]` summary, so you can check which one you have. |
| `rebuilt it from scratch: still no route.` | The robot really is boxed in by the walls it has seen, or the safety gap has closed a narrow opening. Check the saved PNG. |
| Edits to the script don't take effect | Changes apply when the simulation starts. Stop the simulation, then press Play again. |
| Python takes a long time to start the first time | Normal. CoppeliaSim launches a separate Python process for the script. |

---

## Other scripts in this folder

None of these go into `drive_in_scene`.

| File | What it is | How to use it |
|---|---|---|
| `tools/add_lidar.py` | Builds the LiDAR with `N_RAYS` beams | Run once with the simulation stopped (see "Beam count") |
| `tools/plan_in_scene.py` | Demo of Steps 1–2: the robot stays still, draws the first plan, scans once and draws the repaired plan | Paste into the blank script **in a separate copy of the scene**, in place of `drive_in_scene.py` |
| `tools/measure_robot.py` | Measures wheel track, wheel radius and footprint | Optional; same method as the demo |
| `src/planner.py`, `occupancy.py`, `d_star_lite.py`, … | Readable versions of the parts, for study and reuse | Not pasted into the scene |
