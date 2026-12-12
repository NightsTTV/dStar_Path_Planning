"""
Grid map and D* Lite planner under the freespace assumption.

Freespace assumption (Lecture 06, slide 11): every cell the robot has not seen a
wall in is treated as free ("optimism: plan through the unknown, replan when
blocked"). The planner starts out knowing only the edge of the grid, plans the
shortest path to the goal, and replans whenever the LiDAR reveals walls. D* Lite
does that replanning by repairing its last search instead of starting over
(Lecture 06, slide 23).

The search is PythonRobotics' DStarLite (d_star_lite.py, unchanged). This file adds:

  GridMap             world metres <-> grid cells, and obstacle inflation: walls
                      are grown by the robot radius plus a margin so the robot can
                      be planned for as a point (Lecture 04, slides 19 and 21;
                      Lecture 06, slide 33).
  FreespaceDStarLite  a subclass of DStarLite with
                      - h(): Chebyshev distance to the robot instead of the
                        constant 1 in the original (see h() below);
                      - plan(), set_start(), set_obstacles(): the same steps as
                        DStarLite.main, but fed by the occupancy grid instead of
                        the demo's pre-scripted ("spoofed") obstacles, able to
                        remove obstacles as well as add them, and updating the
                        neighbours of each changed cell (see set_obstacles);
                      - path(): the same walk as compute_current_path, but it
                        returns None instead of looping forever when no path exists.
"""

import math

import d_star_lite as dsl
from d_star_lite import Node, compare_coordinates

dsl.show_animation = False   # the original draws with matplotlib; we draw in CoppeliaSim


class GridMap:
    """A square-cell grid over the rectangle [x_min, x_max] x [y_min, y_max] (metres)."""

    def __init__(self, x_min, x_max, y_min, y_max, res):
        self.x_min, self.y_min, self.res = x_min, y_min, res
        self.nx = int(round((x_max - x_min) / res))
        self.ny = int(round((y_max - y_min) / res))

    def to_cell(self, x, y):
        return (int(math.floor((x - self.x_min) / self.res)),
                int(math.floor((y - self.y_min) / self.res)))

    def to_world(self, cell):
        """Centre of a cell, in metres."""
        return (self.x_min + (cell[0] + 0.5) * self.res,
                self.y_min + (cell[1] + 0.5) * self.res)

    def inside(self, cell):
        return 0 <= cell[0] < self.nx and 0 <= cell[1] < self.ny

    def inflate(self, cells, radius):
        """Every grid cell within `radius` metres of any cell in `cells`.

        This is the C-space obstacle on a grid: grow each wall cell by the robot
        radius plus a safety margin, then plan for the robot's centre as a point.
        """
        r = radius / self.res
        reach = int(math.ceil(r))
        disc = [(di, dj) for di in range(-reach, reach + 1)
                for dj in range(-reach, reach + 1) if di * di + dj * dj <= r * r]
        grown = set()
        for (i, j) in cells:
            for di, dj in disc:
                c = (i + di, j + dj)
                if self.inside(c):
                    grown.add(c)
        return grown


class FreespaceDStarLite(dsl.DStarLite):
    """PythonRobotics' D* Lite on a GridMap, with nothing known but the grid's edge."""

    def __init__(self, grid):
        self.grid = grid
        # The only known obstacles: a ring of cells just outside the grid. DStarLite
        # sizes its search grid from the obstacle list, so the ring also sets the size.
        ox, oy = [], []
        for i in range(-1, grid.nx + 1):
            ox += [i, i]
            oy += [-1, grid.ny]
        for j in range(-1, grid.ny + 1):
            ox += [-1, grid.nx]
            oy += [j, j]
        super().__init__(ox, oy)
        self.last = None

    # -- heuristic ----------------------------------------------------------
    def h(self, s):
        """Chebyshev distance from s to the robot's cell.

        The original returns 1 for every cell, which gives no sense of direction,
        so the search spreads out like Dijkstra and is slow on a 100 x 100 grid.
        max(|dx|, |dy|) is the option the original leaves commented out. With
        straight moves costing 1 and diagonal moves sqrt(2) it never overestimates
        the true cost, so the path stays the shortest one (Lecture 06, slide 21:
        an admissible h gives the optimal path; h = 0 gives back Dijkstra).
        """
        return max(abs(self.start.x - s.x), abs(self.start.y - s.y))

    # -- conversions between grid cells and DStarLite's internal indices ---------
    def _node(self, cell):
        return Node(cell[0] - self.x_min_world, cell[1] - self.y_min_world)

    def _cell(self, node):
        return (node.x + self.x_min_world, node.y + self.y_min_world)

    # -- the steps of DStarLite.main, driven from outside ---------------------
    def plan(self, start_cell, goal_cell):
        """First plan. Returns the path as a list of grid cells, or None."""
        self.initialize(Node(*start_cell), Node(*goal_cell))   # initialize() offsets the cells itself
        self.compute_shortest_path()
        self.last = Node(self.start.x, self.start.y)
        return self.path()

    def set_start(self, cell):
        """Tell the planner where the robot is now (it moved)."""
        n = self._node(cell)
        self.start = Node(n.x, n.y)

    def set_obstacles(self, cells):
        """Make the planner's blocked cells exactly `cells` and repair the plan.

        Cells can be added (a wall was seen) or removed (later scans outvoted a
        reading). Cells outside the grid, or under the robot or the goal, are
        left free (the original skips start and goal too). Returns
        (cells added, cells removed).

        Same sequence as the "New obstacle detected" branch of DStarLite.main
        (km update, update the changed cells, compute_shortest_path), with one
        difference: D* Lite's pseudocode (Koenig and Likhachev, 2002) updates
        every cell whose edge costs changed, i.e. each changed cell AND its free
        neighbours, whose moves into it now cost infinity (or no longer do).
        The original updates only the obstacle cells. That works with its
        constant h, because the search then expands nearly every cell anyway,
        but misses walls with the Chebyshev h above. Checked against Dijkstra.
        """
        want = set()
        for cell in cells:
            n = self._node(cell)
            key = (n.x, n.y)
            if not self.is_valid(n) or key in self.obstacles_xy:
                continue
            if compare_coordinates(n, self.start) or compare_coordinates(n, self.goal):
                continue
            want.add(key)
        added = want - self.detected_obstacles_xy
        removed = self.detected_obstacles_xy - want
        if not added and not removed:
            return 0, 0
        self.km += self.h(self.last)
        self.last = Node(self.start.x, self.start.y)
        self.detected_obstacles_xy = want

        changed = {}
        for key in added | removed:
            u = Node(*key)
            if key in added:
                self.rhs[u.x][u.y] = math.inf
                self.g[u.x][u.y] = math.inf
            changed[key] = u
            for p in self.pred(u):
                pk = (p.x, p.y)
                if pk not in want and pk not in self.obstacles_xy:
                    changed[pk] = p
        for v in changed.values():
            self.update_vertex(v)
        self.compute_shortest_path()
        return len(added), len(removed)

    def add_obstacles(self, cells):
        """Add newly seen obstacle cells to the ones already known; returns how many were new."""
        return self.set_obstacles(self.blocked_cells() | set(cells))[0]

    def blocked_cells(self):
        """The cells the planner currently treats as obstacles (grid cells)."""
        return {self._cell(Node(*key)) for key in self.detected_obstacles_xy}

    def compute_shortest_path(self):
        # The original reads self.U[0] without checking the queue is non-empty.
        # An empty queue means there is nothing left to repair.
        try:
            super().compute_shortest_path()
        except IndexError:
            pass

    def path(self):
        """Current shortest path from the robot's cell to the goal, as grid cells.

        Same walk as compute_current_path (always step to the neighbour with the
        lowest cost-to-goal), but returns None when the goal cannot be reached.
        """
        if self.g[self.start.x][self.start.y] == math.inf:
            return None
        cur = Node(self.start.x, self.start.y)
        out = [self._cell(cur)]
        for _ in range(self.x_max * self.y_max):
            if compare_coordinates(cur, self.goal):
                return out
            nxt = min(self.succ(cur), key=lambda s: self.c(cur, s) + self.g[s.x][s.y])
            if self.c(cur, nxt) + self.g[nxt.x][nxt.y] == math.inf:
                return None
            cur = nxt
            out.append(self._cell(cur))
        return None

    def blocked(self, cell):
        n = self._node(cell)
        return (n.x, n.y) in self.detected_obstacles_xy or (n.x, n.y) in self.obstacles_xy


def path_length(cells, res):
    """Length in metres of a cell path (straight steps res, diagonal steps res*sqrt(2))."""
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(cells, cells[1:])) * res
