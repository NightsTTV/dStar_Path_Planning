#python
"""
CSCI 4490 - Freespace navigation in closedLoopv2, inside the scene.
Steps 1 and 2 in one simulation script (Python, non-threaded).

When you press Play:
  Step 1  (start)  Reads the robot and goal poses and prints how far away the
                   goal is and how far the robot must turn to face it
                   (Lecture 03, slides 33-34).
  Step 2a (start)  Plans on a grid where only the edge of the 20 x 20 m maze is
                   known; every other cell is assumed free (freespace
                   assumption, Lecture 06, slide 11). D* Lite returns the
                   straight line to the goal: drawn GREEN.
  Step 2b (first   Reads the LiDAR added by add_lidar.py into an occupancy
          step)    grid: cells each beam passed through vote "free", the cell
                   where it hit votes "wall" (log-odds, Probabilistic Robotics
                   ch. 9). Wall cells are grown by the robot radius plus a
                   margin (Lecture 04, slides 19 and 21; Lecture 06, slide 33)
                   and D* Lite repairs its plan (Lecture 06, slide 23).
                   Drawn: free cells BLUE, wall cells RED, the safety margin
                   GREY, the new path ORANGE.
The robot does not drive yet. Press Stop to clear the drawings.

Setup:
  - Run add_lidar.py once first (see its header).
  - CoppeliaSim's Python needs numpy:  ~/coppelia-venv/bin/python -m pip install numpy
  - Scene Hierarchy: right-click RobotnikSummitXL > Add > Script > Simulation
    script > Non-threaded > Python, then replace its contents with this file.

PythonRobotics' D* Lite, angle_mod and bresenham are copied unchanged below
(MIT License, full text at the end of this file). The rest is assembled from
step1_heading.py, occupancy.py and planner.py in the freespace folder, where
each piece is explained.
"""

import math
import random
import time

import numpy as np


# ===========================================================================
# PythonRobotics (unchanged), https://github.com/AtsushiSakai/PythonRobotics, commit ef64608
#   angle_mod  <- utils/angle.py
#   bresenham  <- Mapping/lidar_to_grid_map/lidar_to_grid_map.py (Erno Horvath, Csaba Hajdu)
# ===========================================================================

def angle_mod(x, zero_2_2pi=False, degree=False):
    """
    Angle modulo operation
    Default angle modulo range is [-pi, pi)

    Parameters
    ----------
    x : float or array_like
        A angle or an array of angles. This array is flattened for
        the calculation. When an angle is provided, a float angle is returned.
    zero_2_2pi : bool, optional
        Change angle modulo range to [0, 2pi)
        Default is False.
    degree : bool, optional
        If True, then the given angles are assumed to be in degrees.
        Default is False.

    Returns
    -------
    ret : float or ndarray
        an angle or an array of modulated angle.

    Examples
    --------
    >>> angle_mod(-4.0)
    2.28318531

    >>> angle_mod([-4.0])
    np.array(2.28318531)

    >>> angle_mod([-150.0, 190.0, 350], degree=True)
    array([-150., -170.,  -10.])

    >>> angle_mod(-60.0, zero_2_2pi=True, degree=True)
    array([300.])

    """
    if isinstance(x, float):
        is_float = True
    else:
        is_float = False

    x = np.asarray(x).flatten()
    if degree:
        x = np.deg2rad(x)

    if zero_2_2pi:
        mod_angle = x % (2 * np.pi)
    else:
        mod_angle = (x + np.pi) % (2 * np.pi) - np.pi

    if degree:
        mod_angle = np.rad2deg(mod_angle)

    if is_float:
        return mod_angle.item()
    else:
        return mod_angle


def bresenham(start, end):
    """
    Implementation of Bresenham's line drawing algorithm
    See en.wikipedia.org/wiki/Bresenham's_line_algorithm
    Bresenham's Line Algorithm
    Produces a np.array from start and end (original from roguebasin.com)
    >>> points1 = bresenham((4, 4), (6, 10))
    >>> print(points1)
    np.array([[4,4], [4,5], [5,6], [5,7], [5,8], [6,9], [6,10]])
    """
    # setup initial conditions
    x1, y1 = start
    x2, y2 = end
    dx = x2 - x1
    dy = y2 - y1
    is_steep = abs(dy) > abs(dx)  # determine how steep the line is
    if is_steep:  # rotate line
        x1, y1 = y1, x1
        x2, y2 = y2, x2
    # swap start and end points if necessary and store swap state
    swapped = False
    if x1 > x2:
        x1, x2 = x2, x1
        y1, y2 = y2, y1
        swapped = True
    dx = x2 - x1  # recalculate differentials
    dy = y2 - y1  # recalculate differentials
    error = int(dx / 2.0)  # calculate error
    y_step = 1 if y1 < y2 else -1
    # iterate over bounding box generating points between start and end
    y = y1
    points = []
    for x in range(x1, x2 + 1):
        coord = [y, x] if is_steep else (x, y)
        points.append(coord)
        error -= abs(dy)
        if error < 0:
            y += y_step
            error += dx
    if swapped:  # reverse the list if the coordinates were swapped
        points.reverse()
    points = np.array(points)
    return points

# ===========================================================================
# PythonRobotics, PathPlanning/DStarLite/d_star_lite.py (author vss2sn)
# The classes below are unchanged. The module's demo main() and its matplotlib
# import are left out, and show_animation is False because the drawing happens
# in CoppeliaSim instead.
# ===========================================================================

show_animation = False
pause_time = 0.001
p_create_random_obstacle = 0


class Node:
    def __init__(self, x: int = 0, y: int = 0, cost: float = 0.0):
        self.x = x
        self.y = y
        self.cost = cost


def add_coordinates(node1: Node, node2: Node):
    new_node = Node()
    new_node.x = node1.x + node2.x
    new_node.y = node1.y + node2.y
    new_node.cost = node1.cost + node2.cost
    return new_node


def compare_coordinates(node1: Node, node2: Node):
    return node1.x == node2.x and node1.y == node2.y


class DStarLite:

    # Please adjust the heuristic function (h) if you change the list of
    # possible motions
    motions = [
        Node(1, 0, 1),
        Node(0, 1, 1),
        Node(-1, 0, 1),
        Node(0, -1, 1),
        Node(1, 1, math.sqrt(2)),
        Node(1, -1, math.sqrt(2)),
        Node(-1, 1, math.sqrt(2)),
        Node(-1, -1, math.sqrt(2))
    ]

    def __init__(self, ox: list, oy: list):
        # Ensure that within the algorithm implementation all node coordinates
        # are indices in the grid and extend
        # from 0 to abs(<axis>_max - <axis>_min)
        self.x_min_world = int(min(ox))
        self.y_min_world = int(min(oy))
        self.x_max = int(abs(max(ox) - self.x_min_world))
        self.y_max = int(abs(max(oy) - self.y_min_world))
        self.obstacles = [Node(x - self.x_min_world, y - self.y_min_world)
                          for x, y in zip(ox, oy)]
        self.obstacles_xy = {(obstacle.x, obstacle.y) for obstacle in self.obstacles}
        self.start = Node(0, 0)
        self.goal = Node(0, 0)
        self.U = list()  # type: ignore
        self.km = 0.0
        self.kold = 0.0
        self.rhs = self.create_grid(float("inf"))
        self.g = self.create_grid(float("inf"))
        self.detected_obstacles_xy: set[tuple[int, int]] = set()
        self.xy = np.empty((0, 2))
        if show_animation:
            self.detected_obstacles_for_plotting_x = list()  # type: ignore
            self.detected_obstacles_for_plotting_y = list()  # type: ignore
        self.initialized = False

    def create_grid(self, val: float):
        return np.full((self.x_max, self.y_max), val)

    def is_obstacle(self, node: Node):
        is_in_obstacles = (node.x, node.y) in self.obstacles_xy
        is_in_detected_obstacles = (node.x, node.y) in self.detected_obstacles_xy
        return is_in_obstacles or is_in_detected_obstacles

    def c(self, node1: Node, node2: Node):
        if self.is_obstacle(node2):
            # Attempting to move from or to an obstacle
            return math.inf
        new_node = Node(node1.x-node2.x, node1.y-node2.y)
        detected_motion = list(filter(lambda motion:
                                      compare_coordinates(motion, new_node),
                                      self.motions))
        return detected_motion[0].cost

    def h(self, s: Node):
        # Cannot use the 2nd euclidean norm as this might sometimes generate
        # heuristics that overestimate the cost, making them inadmissible,
        # due to rounding errors etc (when combined with calculate_key)
        # To be admissible heuristic should
        # never overestimate the cost of a move
        # hence not using the line below
        # return math.hypot(self.start.x - s.x, self.start.y - s.y)

        # Below is the same as 1; modify if you modify the cost of each move in
        # motion
        # return max(abs(self.start.x - s.x), abs(self.start.y - s.y))
        return 1

    def calculate_key(self, s: Node):
        return (min(self.g[s.x][s.y], self.rhs[s.x][s.y]) + self.h(s)
                + self.km, min(self.g[s.x][s.y], self.rhs[s.x][s.y]))

    def is_valid(self, node: Node):
        if 0 <= node.x < self.x_max and 0 <= node.y < self.y_max:
            return True
        return False

    def get_neighbours(self, u: Node):
        return [add_coordinates(u, motion) for motion in self.motions
                if self.is_valid(add_coordinates(u, motion))]

    def pred(self, u: Node):
        # Grid, so each vertex is connected to the ones around it
        return self.get_neighbours(u)

    def succ(self, u: Node):
        # Grid, so each vertex is connected to the ones around it
        return self.get_neighbours(u)

    def initialize(self, start: Node, goal: Node):
        self.start.x = start.x - self.x_min_world
        self.start.y = start.y - self.y_min_world
        self.goal.x = goal.x - self.x_min_world
        self.goal.y = goal.y - self.y_min_world
        if not self.initialized:
            self.initialized = True
            print('Initializing')
            self.U = list()  # Would normally be a priority queue
            self.km = 0.0
            self.rhs = self.create_grid(math.inf)
            self.g = self.create_grid(math.inf)
            self.rhs[self.goal.x][self.goal.y] = 0
            self.U.append((self.goal, self.calculate_key(self.goal)))
            self.detected_obstacles_xy = set()

    def update_vertex(self, u: Node):
        if not compare_coordinates(u, self.goal):
            self.rhs[u.x][u.y] = min([self.c(u, sprime) +
                                      self.g[sprime.x][sprime.y]
                                      for sprime in self.succ(u)])
        if any([compare_coordinates(u, node) for node, key in self.U]):
            self.U = [(node, key) for node, key in self.U
                      if not compare_coordinates(node, u)]
            self.U.sort(key=lambda x: x[1])
        if self.g[u.x][u.y] != self.rhs[u.x][u.y]:
            self.U.append((u, self.calculate_key(u)))
            self.U.sort(key=lambda x: x[1])

    def compare_keys(self, key_pair1: tuple[float, float],
                     key_pair2: tuple[float, float]):
        return key_pair1[0] < key_pair2[0] or \
               (key_pair1[0] == key_pair2[0] and key_pair1[1] < key_pair2[1])

    def compute_shortest_path(self):
        self.U.sort(key=lambda x: x[1])
        has_elements = len(self.U) > 0
        start_key_not_updated = self.compare_keys(
            self.U[0][1], self.calculate_key(self.start)
        )
        rhs_not_equal_to_g = self.rhs[self.start.x][self.start.y] != \
            self.g[self.start.x][self.start.y]
        while has_elements and start_key_not_updated or rhs_not_equal_to_g:
            self.kold = self.U[0][1]
            u = self.U[0][0]
            self.U.pop(0)
            if self.compare_keys(self.kold, self.calculate_key(u)):
                self.U.append((u, self.calculate_key(u)))
                self.U.sort(key=lambda x: x[1])
            elif (self.g[u.x, u.y] > self.rhs[u.x, u.y]).any():
                self.g[u.x, u.y] = self.rhs[u.x, u.y]
                for s in self.pred(u):
                    self.update_vertex(s)
            else:
                self.g[u.x, u.y] = math.inf
                for s in self.pred(u) + [u]:
                    self.update_vertex(s)
            self.U.sort(key=lambda x: x[1])
            start_key_not_updated = self.compare_keys(
                self.U[0][1], self.calculate_key(self.start)
            )
            rhs_not_equal_to_g = self.rhs[self.start.x][self.start.y] != \
                self.g[self.start.x][self.start.y]

    def detect_changes(self):
        changed_vertices = list()
        if len(self.spoofed_obstacles) > 0:
            for spoofed_obstacle in self.spoofed_obstacles[0]:
                if compare_coordinates(spoofed_obstacle, self.start) or \
                   compare_coordinates(spoofed_obstacle, self.goal):
                    continue
                changed_vertices.append(spoofed_obstacle)
                self.detected_obstacles_xy.add((spoofed_obstacle.x, spoofed_obstacle.y))
                if show_animation:
                    self.detected_obstacles_for_plotting_x.append(
                        spoofed_obstacle.x + self.x_min_world)
                    self.detected_obstacles_for_plotting_y.append(
                        spoofed_obstacle.y + self.y_min_world)
                    plt.plot(self.detected_obstacles_for_plotting_x,
                             self.detected_obstacles_for_plotting_y, ".k")
                    plt.pause(pause_time)
            self.spoofed_obstacles.pop(0)

        # Allows random generation of obstacles
        random.seed()
        if random.random() > 1 - p_create_random_obstacle:
            x = random.randint(0, self.x_max - 1)
            y = random.randint(0, self.y_max - 1)
            new_obs = Node(x, y)
            if compare_coordinates(new_obs, self.start) or \
               compare_coordinates(new_obs, self.goal):
                return changed_vertices
            changed_vertices.append(Node(x, y))
            self.detected_obstacles_xy.add((x, y))
            if show_animation:
                self.detected_obstacles_for_plotting_x.append(x +
                                                              self.x_min_world)
                self.detected_obstacles_for_plotting_y.append(y +
                                                              self.y_min_world)
                plt.plot(self.detected_obstacles_for_plotting_x,
                         self.detected_obstacles_for_plotting_y, ".k")
                plt.pause(pause_time)
        return changed_vertices

    def compute_current_path(self):
        path = list()
        current_point = Node(self.start.x, self.start.y)
        while not compare_coordinates(current_point, self.goal):
            path.append(current_point)
            current_point = min(self.succ(current_point),
                                key=lambda sprime:
                                self.c(current_point, sprime) +
                                self.g[sprime.x][sprime.y])
        path.append(self.goal)
        return path

    def compare_paths(self, path1: list, path2: list):
        if len(path1) != len(path2):
            return False
        for node1, node2 in zip(path1, path2):
            if not compare_coordinates(node1, node2):
                return False
        return True

    def display_path(self, path: list, colour: str, alpha: float = 1.0):
        px = [(node.x + self.x_min_world) for node in path]
        py = [(node.y + self.y_min_world) for node in path]
        drawing = plt.plot(px, py, colour, alpha=alpha)
        plt.pause(pause_time)
        return drawing

    def main(self, start: Node, goal: Node,
             spoofed_ox: list, spoofed_oy: list):
        self.spoofed_obstacles = [[Node(x - self.x_min_world,
                                        y - self.y_min_world)
                                   for x, y in zip(rowx, rowy)]
                                  for rowx, rowy in zip(spoofed_ox, spoofed_oy)
                                  ]
        pathx = []
        pathy = []
        self.initialize(start, goal)
        last = self.start
        self.compute_shortest_path()
        pathx.append(self.start.x + self.x_min_world)
        pathy.append(self.start.y + self.y_min_world)

        if show_animation:
            current_path = self.compute_current_path()
            previous_path = current_path.copy()
            previous_path_image = self.display_path(previous_path, ".c",
                                                    alpha=0.3)
            current_path_image = self.display_path(current_path, ".c")

        while not compare_coordinates(self.goal, self.start):
            if self.g[self.start.x][self.start.y] == math.inf:
                print("No path possible")
                return False, pathx, pathy
            self.start = min(self.succ(self.start),
                             key=lambda sprime:
                             self.c(self.start, sprime) +
                             self.g[sprime.x][sprime.y])
            pathx.append(self.start.x + self.x_min_world)
            pathy.append(self.start.y + self.y_min_world)
            if show_animation:
                current_path.pop(0)
                plt.plot(pathx, pathy, "-r")
                plt.pause(pause_time)
            changed_vertices = self.detect_changes()
            if len(changed_vertices) != 0:
                print("New obstacle detected")
                self.km += self.h(last)
                last = self.start
                for u in changed_vertices:
                    if compare_coordinates(u, self.start):
                        continue
                    self.rhs[u.x][u.y] = math.inf
                    self.g[u.x][u.y] = math.inf
                    self.update_vertex(u)
                self.compute_shortest_path()

                if show_animation:
                    new_path = self.compute_current_path()
                    if not self.compare_paths(current_path, new_path):
                        current_path_image[0].remove()
                        previous_path_image[0].remove()
                        previous_path = current_path.copy()
                        current_path = new_path.copy()
                        previous_path_image = self.display_path(previous_path,
                                                                ".c",
                                                                alpha=0.3)
                        current_path_image = self.display_path(current_path,
                                                               ".c")
                        plt.pause(pause_time)
        print("Path found")
        return True, pathx, pathy


# ===========================================================================
# occupancy.py: occupancy grid. Template: Karim Amer, mobile-robotics-occupancy-grid-mapping
# (github.com/KarimAmer45/mobile-robotics-occupancy-grid-mapping, MIT); prob2logodds,
# logodds2prob, inv_sensor_model copied unchanged. See occupancy.py for what was added.
# ===========================================================================

UNKNOWN, FREE, OCCUPIED = 0, 1, 2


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


# ===========================================================================
# planner.py: grid map and D* Lite under the freespace assumption
# ===========================================================================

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


class FreespaceDStarLite(DStarLite):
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


# ===========================================================================
# step1_heading.py: heading and goal direction
# ===========================================================================

def goal_polar(robot_xy, theta, goal_xy):
    """Distance and angles from the robot to the goal (Lecture 03, slides 33-34).

    robot_xy, goal_xy: (x, y) in the world frame, metres
    theta:             robot heading in the world frame, radians
    Returns (rho, bearing, alpha) in metres and radians:
      rho     straight-line distance to the goal
      bearing direction of the goal in the world frame, atan2(dy, dx)
      alpha   how far the robot must turn to face the goal, in [-pi, pi);
              > 0 means turn left (counter-clockwise)

    The rho and alpha lines are the ones in PythonRobotics'
    PathFinderController.calc_control_command. angle_mod keeps alpha in
    [-pi, pi): without it, theta = 170 deg and bearing = -170 deg would give
    alpha = -340 deg, a near-full turn the wrong way, instead of +20 deg.

    At the goal itself (rho = 0) atan2(0, 0) has no real answer (slide 35);
    Step 4 stops the robot before that happens.
    """
    x_diff = goal_xy[0] - robot_xy[0]
    y_diff = goal_xy[1] - robot_xy[1]

    rho = np.hypot(x_diff, y_diff)                         # PythonRobotics
    alpha = angle_mod(np.arctan2(y_diff, x_diff) - theta)  # PythonRobotics
    bearing = np.arctan2(y_diff, x_diff)
    return float(rho), float(bearing), float(alpha)


def heading_from_matrix(m):
    """Robot heading (yaw) from CoppeliaSim's 3x4 object matrix.

    sim.getObjectMatrix returns 12 numbers, row by row:
        [Xx Yx Zx Px,  Xy Yy Zy Py,  Xz Yz Zz Pz]
    The first column (m[0], m[4], m[8]) is the body x-axis in world coordinates
    (Lecture 02, slides 19 and 21). Its angle in the ground plane is the heading.
    """
    return math.atan2(m[4], m[0])


def faces_away(alpha):
    """True when alpha is in I2, i.e. the robot's forward points away from the goal.

    Same test PythonRobotics uses to decide to back up instead of turning around
    (Lecture 03, slide 34: I1 = (-pi/2, pi/2), I2 = the rest of the circle).
    """
    return alpha > np.pi / 2 or alpha < -np.pi / 2


# ===========================================================================
# The scene script itself: Step 1 at the start, Step 2 after the first step
# ===========================================================================

ROBOT_PATH = '/RobotnikSummitXL'
GOAL_PATH = '/Maze/Goal'
LIDAR_PATH = '/RobotnikSummitXL/lidar'

# The closedLoopv2 maze fits in a 20 x 20 m square centred on the origin. This
# is the only thing the planner is told about the world before it starts.
MAZE_X = (-10.0, 10.0)
MAZE_Y = (-10.0, 10.0)
RES = 0.2          # grid cell size, m
INFLATE = 0.5      # robot half-width (~0.31 m) + ~0.19 m safety margin used to grow walls, m (author's choice, Nov 17; was 0.4)
LIDAR_RANGE = 3.5  # must match MAX_RANGE in add_lidar.py

GREEN, ORANGE = [0.1, 0.9, 0.1], [1.0, 0.55, 0.0]        # plan before / after the scan
RED, GREY, BLUE = [0.9, 0.0, 0.0], [0.45, 0.45, 0.45], [0.2, 0.5, 1.0]   # wall / margin / free cells


class _State:
    pass


ctx = _State()


def _robot_pose():
    x, y, z = sim.getObjectPosition(ctx.robot, sim.handle_world)
    theta = heading_from_matrix(sim.getObjectMatrix(ctx.robot, sim.handle_world))
    return x, y, z, theta


def _draw(kind, pts, z, color, size):
    """Add a drawing object holding all of pts (x, y) at height z."""
    h = sim.addDrawingObject(kind, size, 0, -1, max(1, len(pts)), color)
    flat = [v for x, y in pts for v in (x, y, z)]
    if not flat:
        return h
    try:
        # sim.handleflag_addmultiple adds every item in one call (much faster).
        sim.addDrawingObjectItem(h | sim.handleflag_addmultiple, flat)
    except Exception:
        for x, y in pts:
            sim.addDrawingObjectItem(h, [x, y, z])
    return h


def _draw_line(pts, z, color, width=3):
    return _draw(sim.drawing_linestrip, pts, z, color, width)


def _path_points(cells, start_xy, goal_xy):
    return [start_xy] + [ctx.grid.to_world(c) for c in cells[1:-1]] + [goal_xy]


def _find_lidar():
    """The beams added by add_lidar.py, with each beam's angle and origin in the robot frame."""
    lidar = sim.getObject(LIDAR_PATH, {'noError': True})
    if lidar == -1:
        return []
    rays = []
    for h in sim.getObjectsInTree(lidar, sim.sceneobject_proximitysensor, 1):
        m = sim.getObjectMatrix(h, ctx.robot)
        phi = math.atan2(m[6], m[2])          # beam = the sensor's z-axis, column 3
        rays.append((phi, h, m[3], m[7]))
    rays.sort()
    return rays


def _scan():
    """One LiDAR scan for the occupancy grid.

    Returns (beams, self_hits): beams is a list of ((x0, y0), angle, dist) in the
    world frame, dist None when the beam hit nothing within range. Beams that hit
    the robot itself carry no information about the maze and are left out.
    """
    x, y, _, theta = _robot_pose()
    c, s = math.cos(theta), math.sin(theta)
    beams, self_hits = [], 0
    for phi, h, ox, oy in ctx.rays:
        r = sim.readProximitySensor(h)
        res, dist, obj = r[0], r[1], r[3]
        if res > 0 and obj in ctx.robot_parts:
            self_hits += 1
            continue
        origin = (x + c * ox - s * oy, y + s * ox + c * oy)      # beam origin in the world
        beams.append((origin, theta + phi, dist if res > 0 else None))
    return beams, self_hits


def sysCall_init():
    global sim
    sim = require('sim')
    deg = math.degrees
    ctx.done = False
    ctx.robot = sim.getObject(ROBOT_PATH)
    ctx.goal = sim.getObject(GOAL_PATH)
    ctx.robot_parts = set(sim.getObjectsInTree(ctx.robot))
    ctx.rays = _find_lidar()

    # -- Step 1: where am I, where is the goal, how far must I turn? ----------
    x, y, z, theta = _robot_pose()
    gx, gy, _ = sim.getObjectPosition(ctx.goal, sim.handle_world)
    euler = sim.getObjectOrientation(ctx.robot, sim.handle_world)
    if abs(angle_mod(euler[2] - theta)) > math.radians(1.0):
        print('[Step 1] WARNING: Euler gamma and the matrix heading disagree '
              f'({deg(euler[2]):+.2f} vs {deg(theta):+.2f} deg): the robot base frame is tilted.')
    rho, bearing, alpha = goal_polar((x, y), theta, (gx, gy))
    side = 'none' if abs(alpha) < 1e-9 else ('left' if alpha > 0 else 'right')
    region = 'I2 (forward points away)' if faces_away(alpha) else 'I1 (forward points toward the goal)'
    print(f'[Step 1] Robot ({x:+.2f}, {y:+.2f}), heading {deg(theta):+.2f} deg. '
          f'Goal ({gx:+.2f}, {gy:+.2f}): {rho:.2f} m at bearing {deg(bearing):+.2f} deg. '
          f'Turn {deg(alpha):+.2f} deg ({side}); alpha in {region}.')

    # -- Step 2a: plan under the freespace assumption ---------------------------
    ctx.grid = GridMap(MAZE_X[0], MAZE_X[1], MAZE_Y[0], MAZE_Y[1], RES)
    start_cell, goal_cell = ctx.grid.to_cell(x, y), ctx.grid.to_cell(gx, gy)
    ctx.goal_xy = (gx, gy)
    if not (ctx.grid.inside(start_cell) and ctx.grid.inside(goal_cell)):
        print('[Step 2] Robot or goal is outside the 20 x 20 m maze square: check MAZE_X / MAZE_Y.')
        ctx.done = True
        return
    ctx.occ = OccupancyGrid(ctx.grid)
    ctx.planner = FreespaceDStarLite(ctx.grid)
    t0 = time.time()
    path = ctx.planner.plan(start_cell, goal_cell)
    if path is None:
        print('[Step 2] No path even with an empty map: check the start and goal cells.')
        ctx.done = True
        return
    print(f'[Step 2] Freespace plan (D* Lite): {len(path)} cells, {path_length(path, RES):.2f} m '
          f'(straight line {rho:.2f} m), {time.time() - t0:.2f} s -> GREEN')
    _draw_line(_path_points(path, (x, y), (gx, gy)), 0.15, GREEN)

    if not ctx.rays:
        print(f'[Step 2] No LiDAR found at {LIDAR_PATH}. Run add_lidar.py first (see its header).')
        ctx.done = True


def sysCall_sensing():
    # The proximity sensors are updated once per simulation step, before this
    # runs, so the first call is the first moment a scan can be read.
    if ctx.done:
        return
    ctx.done = True

    # -- Step 2b: look around once, update the occupancy grid, repair the plan --
    x, y, z, theta = _robot_pose()
    beams, self_hits = _scan()
    n_hit = sum(d is not None for _, _, d in beams)
    print(f'[Step 2] LiDAR: {len(ctx.rays)} beams, {n_hit} hit a wall, '
          f'{len(beams) - n_hit} saw nothing within {LIDAR_RANGE} m'
          + (f', {self_hits} hit the robot itself (ignored)' if self_hits else '') + '.')
    if not n_hit:
        print('[Step 2] No beam hit anything. If walls are within range, the beams may pass over or '
              'under them: change HEIGHT in add_lidar.py and run it again.')

    ctx.occ.update(beams, LIDAR_RANGE)
    walls = ctx.occ.cells(OCCUPIED)
    counts = ctx.occ.counts()
    print(f'[Step 2] Occupancy grid: {counts["occupied"]} wall cells, {counts["free"]} free cells, '
          f'{counts["unknown"]} not seen yet (of {ctx.grid.nx * ctx.grid.ny}).')

    blocked = ctx.grid.inflate(walls, INFLATE)
    ctx.planner.set_start(ctx.grid.to_cell(x, y))
    t0 = time.time()
    added, removed = ctx.planner.set_obstacles(blocked)
    t_replan = time.time() - t0
    print(f'[Step 2] Walls grown by {INFLATE:.2f} m (robot radius + margin): {len(blocked)} blocked cells '
          f'({added} new, {removed} cleared).')

    path = ctx.planner.path()
    if path is None:
        print('[Step 2] Replan: no path to the goal through cells not known to be blocked.')
    else:
        print(f'[Step 2] Replan (D* Lite): {len(path)} cells, {path_length(path, RES):.2f} m, '
              f'{t_replan:.2f} s -> ORANGE')
        _draw_line(_path_points(path, (x, y), ctx.goal_xy), 0.17, ORANGE)
    w = ctx.grid.to_world
    _draw(sim.drawing_points, [w(c) for c in ctx.occ.cells(FREE)], 0.11, BLUE, 3)
    _draw(sim.drawing_points, [w(c) for c in blocked - walls], 0.12, GREY, 4)
    _draw(sim.drawing_points, [w(c) for c in walls], 0.13, RED, 6)
    print('[Step 2] Done. Press Stop to clear the drawings.')


# ===========================================================================
# License of the PythonRobotics code above
# ---------------------------------------------------------------------------
# The MIT License (MIT)
#
# Copyright (c) 2016 - now Atsushi Sakai and other contributors:
# https://github.com/AtsushiSakai/PythonRobotics/contributors
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
