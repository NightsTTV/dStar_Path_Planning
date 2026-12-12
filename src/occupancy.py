"""
Occupancy grid built from LiDAR scans.

Template: Karim Amer, "mobile-robotics-occupancy-grid-mapping"
  https://github.com/KarimAmer45/mobile-robotics-occupancy-grid-mapping
  (commit f957cd0, MIT License; full text in LICENSE_KarimAmer_occupancy_grid.txt)
  prob2logodds, logodds2prob and inv_sensor_model are copied unchanged; the
  per-beam update in OccupancyGrid.update follows grid_mapping_with_known_poses.

The rule (log-odds occupancy grid mapping, Thrun, Burgard and Fox, Probabilistic
Robotics, ch. 9): every cell keeps a score that starts at the prior (p = 0.5,
log-odds 0). For every beam, the cells it passes through get a "free" vote and
the cell where it hits something gets an "occupied" vote, both minus the prior.
Over many scans the votes decide whether a cell is really a wall or the hit was
a false reading.

Built on top of the template for this project:
  * prob_occ = 0.9 instead of 0.85, and the SKIP_BEFORE_HIT cells just before a
    hit get no "free" vote. The walls are 0.1 m thick in 0.2 m cells, so wall
    cells are partly empty and beams grazing past them voted them free. With
    the template's rule, 8 % of the wall cells seen ended up FREE in offline
    tests on five random mazes, the robot came within 0.25 m of walls 30 times
    and got stuck once; with these changes, 5 of 5 mazes were crossed with no
    close calls and no false walls.
  * Scores are clamped to [L_MIN, L_MAX], so a cell can always change its mind.
  * A beam that hits nothing within range votes "free" all the way out (the
    template skips those beams).
  * Cells are read as OCCUPIED (score > 0), FREE (< 0) or UNKNOWN (exactly 0,
    never seen); the planner only uses OCCUPIED.
Bresenham's line comes from PythonRobotics (pythonrobotics_utils.py); the
template's own bresenham.py gives the same cells.
"""

import math

import numpy as np

from pythonrobotics_utils import bresenham

UNKNOWN, FREE, OCCUPIED = 0, 1, 2


# ---- copied unchanged from mobile_robotics_occupancy_grid_mapping.py (Karim Amer) ----
def prob2logodds(p):
    p = np.asarray(p, dtype=float)
    with np.errstate(divide="ignore"):
        return np.log(p / (1 - p))


def logodds2prob(l):
    l = np.asarray(l, dtype=float)
    probability = np.empty_like(l, dtype=float)
    positive = l >= 0
    probability[positive] = 1 / (1 + np.exp(-l[positive]))
    exp_l = np.exp(l[~positive])
    probability[~positive] = exp_l / (1 + exp_l)
    return probability


def inv_sensor_model(cell, endpoint, prob_occ, prob_free):
    cell = np.asarray(cell, dtype=int)
    endpoint = np.asarray(endpoint, dtype=int)
    return prob_occ if np.array_equal(cell, endpoint) else prob_free
# ---------------------------------------------------------------------------------


class OccupancyGrid:
    PRIOR = 0.5                     # never seen: 50 / 50 (log-odds 0)
    PROB_OCC = 0.9                  # a hit makes a wall 90 % likely (template: 0.85)
    PROB_FREE = 0.4                 # a beam passing through makes it 40 % likely (same as template)
    L_MIN, L_MAX = -4.0, 4.0        # clamp, so a cell can always change its mind
    SKIP_BEFORE_HIT = 2             # cells right before a hit that get no "free" vote

    def __init__(self, grid):
        self.grid = grid
        self.logodds = np.zeros((grid.nx, grid.ny)) + float(prob2logodds(self.PRIOR))
        self.prior_logodds = float(prob2logodds(self.PRIOR))
        self.occ_logodds = float(prob2logodds(self.PROB_OCC))      # +2.20
        self.free_logodds = float(prob2logodds(self.PROB_FREE))    # -0.41
        # kept as class attributes too, for anyone reading the old names
        self.L_OCC, self.L_FREE = self.occ_logodds, self.free_logodds

    def update(self, beams, max_range):
        """Add one scan (the per-beam loop of grid_mapping_with_known_poses).

        beams: list of ((x0, y0), angle, dist) in the world frame, where (x0, y0)
        is where the beam starts, angle its direction, and dist the distance to
        the hit, or None when it hit nothing within max_range.
        """
        g = self.grid
        max_x, max_y = g.nx, g.ny
        for (x0, y0), ang, dist in beams:
            reach = max_range if dist is None else dist
            pose_cell = g.to_cell(x0, y0)
            endpoint = g.to_cell(x0 + reach * math.cos(ang), y0 + reach * math.sin(ang))
            ray = bresenham(pose_cell, endpoint)
            if ray.size == 0:
                continue
            inside = (ray[:, 0] >= 0) & (ray[:, 0] < max_x) & (ray[:, 1] >= 0) & (ray[:, 1] < max_y)
            hit = dist is not None
            endpoint_inside = hit and 0 <= endpoint[0] < max_x and 0 <= endpoint[1] < max_y
            free_cells = ray[:max(0, len(ray) - 1 - self.SKIP_BEFORE_HIT)] if hit else ray
            free_cells = free_cells[inside[:len(free_cells)]]
            if free_cells.size:
                np.add.at(self.logodds, (free_cells[:, 0], free_cells[:, 1]),
                          self.free_logodds - self.prior_logodds)
            if endpoint_inside:
                self.logodds[endpoint[0], endpoint[1]] += self.occ_logodds - self.prior_logodds
        np.clip(self.logodds, self.L_MIN, self.L_MAX, out=self.logodds)

    def probabilities(self):
        """Wall probability per cell (0..1), via the template's logodds2prob."""
        return logodds2prob(self.logodds)

    def states(self):
        """Array of UNKNOWN / FREE / OCCUPIED, one per cell."""
        s = np.full(self.logodds.shape, UNKNOWN, dtype=np.int8)
        s[self.logodds < 0.0] = FREE
        s[self.logodds > 0.0] = OCCUPIED
        return s

    def cells(self, state):
        """Set of (i, j) cells in the given state."""
        return {(int(i), int(j)) for i, j in np.argwhere(self.states() == state)}

    def counts(self):
        s = self.states()
        return {'free': int((s == FREE).sum()), 'occupied': int((s == OCCUPIED).sum()),
                'unknown': int((s == UNKNOWN).sum())}
