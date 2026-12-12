# Reference Results

21 runs on CoppeliaSim V4.10.0: three start–goal pairs × seven beam counts, one run each. The method is in [`EXPERIMENT_PROTOCOL.md`](EXPERIMENT_PROTOCOL.md). Full data: `results/reference/results.csv`. Maps: `results/reference/maps/`.

**Read these with the limits in mind:**
- One run per setup. Differences under about 10 s or 1 m are within the run-to-run spread (see `KNOWN_ISSUES.md`, issue 4).
- Pair A ran before the Nov 24 planner fix. That fault never appeared on pair A, so its numbers are still comparable.
- "Collisions" are the referee's raw count. One scrape can count several times.
- D\* Lite times are wall-clock times on the original computer (macOS, Apple Silicon).

---

## Charts

![Overview of all measures by beam count](../results/reference/charts/sensor_count_overview.png)

![Pair C: time of first dead end vs run time](../results/reference/charts/pairC_deadend_vs_time.png)

The charts are made by `analysis/plot_results.py`. Run it from a scratch folder: it writes `results.csv` and both PNGs into the folder it runs in.

---

## Pair A: (−9.000, 1.050) → (9.025, −9.250), straight line 20.8 m

| Beams | Passed | Time (s) | Collisions | Closest (m) | Escapes | Distance (m) | D\* Lite per reroute (s) |
|---|---|---|---|---|---|---|---|
| 8 | No | 537.5 | 2 | 0.00 | 1 | 99.0 | 0.18 |
| 12 | Yes | 503.7 | 0 | 0.06 | 2 | 94.6 | 0.20 |
| 16 | No | 473.9 | 4 | 0.00 | 2 | 92.0 | 0.22 |
| 20 | No | 458.5 | 1 | 0.00 | 2 | 83.5 | 0.22 |
| 24 | No (1 incident) | 447.9 | 5 | 0.00 | 4 | 83.7 | 0.22 |
| 36 | Yes | 456.5 | 0 | 0.06 | 3 | 82.9 | 0.24 |
| 72 | Yes | 443.3 | 0 | 0.12 | 2 | 81.1 | 0.25 |

An extra baseline run at 36 beams passed in 446.5 s and 81.8 m, with a 0.16 m closest approach.

## Pair B: (−9, −9) → (7, 9), straight line 24.1 m

| Beams | Passed | Time (s) | Collisions | Closest (m) | Escapes | Distance (m) | D\* Lite per reroute (s) | Planner rebuilds |
|---|---|---|---|---|---|---|---|---|
| 8 | Yes | 157.5 | 0 | 0.15 | 1 | 26.5 | 0.11 | 3 |
| 12 | Yes | 163.1 | 0 | 0.17 | 1 | 26.6 | 0.10 | 0 |
| 16 | Yes | 156.9 | 0 | 0.17 | 0 | 26.6 | 0.14 | 1 |
| 20 | Yes | 157.1 | 0 | 0.17 | 0 | 26.6 | 0.13 | 2 |
| 24 | Yes | 155.7 | 0 | 0.17 | 0 | 26.5 | 0.12 | 0 |
| 36 | Yes | 155.1 | 0 | 0.17 | 0 | 26.6 | 0.13 | 1 |
| 72 | Yes | 155.3 | 0 | 0.16 | 0 | 26.6 | 0.14 | 3 |

## Pair C: (−9, 9) → (9, −1), straight line 20.6 m

| Beams | Passed | Time (s) | Collisions | Closest (m) | Escapes | Distance (m) | D\* Lite per reroute (s) | Total D\* Lite (s) |
|---|---|---|---|---|---|---|---|---|
| 8 | Yes | 499.3 | 0 | 0.07 | 1 | 94.6 | 0.24 | 38.6 |
| 12 | Yes | 446.3 | 0 | 0.03 | 0 | 92.4 | 0.29 | 43.7 |
| 16 | Yes | 464.6 | 0 | 0.08 | 3 | 90.6 | 0.28 | 47.0 |
| 20 | No | 438.1 | 1 | 0.00 | 2 | 90.3 | 0.34 | 54.2 |
| 24 | Yes | 431.7 | 0 | 0.08 | 1 | 88.9 | 0.33 | 51.8 |
| 36 | Yes | 450.5 | 0 | 0.08 | 2 | 89.0 | 0.36 | 53.5 |
| 72 | Yes | 438.9 | 0 | 0.12 | 2 | 88.5 | 0.35 | 56.5 |

Pair C had no planner rebuilds.

---

## Trends

1. **Time and distance improve up to about 20–24 beams, then level off, but only on routes with dead ends.**
   - Pair A: 537 → 448 s from 8 to 24 beams; 36 and 72 beams add little.
   - Pair C: 499 → 432 s and 94.6 → 88.9 m; 36 and 72 beams are no better than 24.
   - Pair B: flat at every count (155–163 s, 1.10× the straight line). With no dead ends, 8 beams is enough.

2. **Planning cost is the one measure that rises with the beam count on every route.** Total D\* Lite time from 8 to 72 beams:

   | Pair | 8 beams | 72 beams | Change |
   |---|---|---|---|
   | A | 27.7 s | 43.7 s | +58 % |
   | B | 3.3 s | 6.9 s | +109 % |
   | C | 38.6 s | 56.5 s | +46 % |

   More beams see more wall cells, so there are more map changes to repair. The route matters as much as the beam count: pair C at 12 beams already costs as much planning time as pair A at 72.

3. **Collisions don't fall steadily with more beams.**
   - 8–24 beams: 5 of 15 runs had a collision (pair A at 8, 16, 20 and 24; pair C at 20).
   - 36 and 72 beams: no collisions in 7 runs, counting the 36-beam baseline.
   - Both collisions whose position was logged happened while the robot turned round in a dead end. Pair B, which has no dead ends, had none.

4. **On pair C, time follows how early the first dead end is seen** (r = 0.93 over 7 runs). The top dead end was noticed at 73 s with 8 beams and at 41 s with 24 and 72 beams. No beam count avoided either dead end.

5. **Planner rebuilds** happened only on pair B, all in the first 25 s, and didn't follow the beam count.

---

## Conclusions

- **The efficiency half of the prediction holds on routes with dead ends:** large gains up to about 20–24 beams, then small ones, while planning cost keeps rising. On a corridor route there's nothing to gain.
- **The reliability half holds only loosely.** Results at 8–24 beams vary, and 36+ beams had no collisions. But failures aren't ordered by beam count: 12 beams passed on pair A while 16–24 failed. The evidence points to turning back in tight dead ends as the cause of wall contact, not walls missed because of sparse beams.
- **A practical choice is about 24–36 beams:** past the point where time and distance stop improving, with no collisions seen at 36, and at moderate planning cost. 72 beams buys a little more clearance for the most planning time.
- **The beam count matters through the route.** It decides how early a dead end is seen. It doesn't change which route the freespace planner tries first.

## Next steps

- Repeat runs at a few counts (for example 12, 24 and 36) to measure the run-to-run spread on each pair and test whether 36+ beams is reliably collision-free.
- Log the position of every `COLLISION` line, so each failure can be tied to a turn-back or ruled out.
- Try a safer turn-back (slow down or rotate in place when a dead end is detected) and rerun the counts that failed.
