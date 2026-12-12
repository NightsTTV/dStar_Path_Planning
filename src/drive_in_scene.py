#python
"""
CSCI 4490 - Freespace navigation in closedLoopv2, inside the scene.
Step 3: drive to the goal, building the occupancy grid and replanning with
D* Lite whenever a newly seen wall blocks the path. Replaces plan_in_scene.py
as the scene's simulation script (Python, non-threaded).

Every SCAN_EVERY seconds:
  1. LiDAR scan -> occupancy grid (free / wall / not seen; log-odds voting,
     Probabilistic Robotics ch. 9).
  2. Wall cells grown by INFLATE (robot half-width + margin; Lecture 04,
     slides 19 and 21; Lecture 06, slide 33).
  3. Path check: does the current path cross a newly blocked cell? If so the
     console reports it as a reroute. D* Lite repairs only the part of its
     search the change affects (Lecture 06, slide 23).
Every step, the local planner aims at a point LOOKAHEAD m along the path,
turns on the spot if that point is more than 45 deg off, and turns (v, w)
into wheel speeds (Lecture 03, slide 20). A LiDAR "bumper" stops forward motion
if a front beam reads closer than BUMPER. A collision referee (CoppeliaSim's
exact collision check, robot vs maze) counts any wall contact and the closest
approach; the robot itself never uses it.

Drawn: first plan GREEN, current plan ORANGE, driven path PURPLE, free cells
BLUE, wall cells RED, safety band GREY (the map grows as the robot explores).
At the end (goal, no path, time limit or Stop) the console prints a summary and
a PNG of the map is saved next to the scene file.

The robot uses CoppeliaSim's true pose (no localisation in this project).

Setup: add_lidar.py run once; numpy in CoppeliaSim's Python; Scene Hierarchy:
right-click RobotnikSummitXL > Add > Script > Simulation script >
Non-threaded > Python, paste this file (or replace plan_in_scene.py with it).

PythonRobotics' D* Lite, angle_mod and bresenham are copied unchanged below
(MIT License, full text at the end of this file). The rest is assembled from
step1_heading.py, occupancy.py and planner.py in the freespace folder.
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
# The scene script itself: drive to the goal, mapping and replanning
# ===========================================================================

ROBOT_PATH = '/RobotnikSummitXL'
GOAL_PATH = '/Maze/Goal'
LIDAR_PATH = '/RobotnikSummitXL/lidar'
MAZE_PATH = '/Maze'          # walls, for the collision referee

# Map and planner
MAZE_X = (-10.0, 10.0)       # the maze fits in a 20 x 20 m square around the origin;
MAZE_Y = (-10.0, 10.0)       # the only thing the planner knows beforehand
RES = 0.2                    # grid cell size, m
INFLATE = 0.5                # normal safety gap in open space, m (covers turning on the spot)
INFLATE_MIN = 0.35           # smallest gap in tight spots: half the robot's worst-case width (0.70 m), m
NEAR_RADIUS = 2.0            # walls within this distance of the robot use the tight-spot gap, m
CELL_SLACK = 0.2             # map cells make walls look up to one cell thicker, m
SIDE_WINDOW = math.radians(15)   # side beams within 15 deg of straight left/right measure the corridor
LIDAR_RANGE = 3.5            # must match MAX_RANGE in add_lidar.py
SCAN_EVERY = 0.2             # seconds of simulated time between scans

# Robot constants, measured once with measure_robot.py (Nov 17)
TRACK = 0.4680                     # distance between left and right wheels, m
WHEEL_R = 0.1169                   # wheel radius, m
WHEELS = [                         # (joint name, side, spin sign)
    ('back_left_wheel', 'left', 1),
    ('front_left_wheel', 'left', 1),
    ('back_right_wheel', 'right', -1),
    ('front_right_wheel', 'right', -1),
]

# Local planner (path follower)
V_MAX = 0.3                  # forward speed, m/s
K_TURN = 1.5                 # turn rate per radian of heading error, 1/s
W_MAX = 0.8                  # largest turn rate, rad/s
LOOKAHEAD = 0.4              # follow the path point this far ahead, m
TURN_IN_PLACE = math.radians(45)   # bigger heading error than this: stop and turn first
TURN_CLEARANCE = 0.5         # no turning on the spot with a wall closer than this (corners reach ~0.48 m), m
V_TIGHT = 0.15               # forward speed in tight spots, m/s
LOOKAHEAD_TIGHT = 0.25       # aim-ahead distance in tight spots, m
GOAL_TOL = 0.3               # stop when the robot centre is this close to the goal, m
BUMPER = 0.5                 # front beam closer than this (from the robot centre): no forward motion, m
BUMPER_HALF_ANGLE = math.radians(35)
# Footprint check (PythonRobotics HybridAStar/car.py rectangle_check, with the Summit XL's size)
LF = 0.33                    # robot centre to front edge, m (footprint measured ~0.65 m long)
LB = 0.33                    # robot centre to back edge, m
W = 0.70                     # robot width, m (worst case from measure_robot.py)
FOOTPRINT_MARGIN = 0.05      # wall cells are stored as cell centres, up to 0.1 m off the real wall face
BUBBLE_R = 0.6               # only test wall cells this close to a pose (the car.py "bubble"), m
TURN_SWEEP_R = 0.48          # corners reach this far when turning on the spot, m
SHARP_TURN = math.radians(35)    # a bend sharper than this counts as a turn
CHECK_AHEAD = 4.0            # check the footprint this far along the path (about what the LiDAR has seen), m
SLOW_BEFORE_TURN = 1.0       # slow down this far before a sharp bend, m
SWITCH_MARGIN = 1.0          # only switch to a different route if it is at least this much shorter, m
MAX_TILT = math.radians(5)   # robot tipped more than this (e.g. riding up a wall): don't map, beams hit the floor
TIME_LIMIT = 1200.0          # give up after this much simulated time, s (raised from 600 on Nov 23 for the sensor-count test)

# Drawings
GREEN, ORANGE, PURPLE = [0.1, 0.9, 0.1], [1.0, 0.55, 0.0], [0.6, 0.2, 0.8]   # first plan / current plan / driven
RED, GREY, BLUE = [0.9, 0.0, 0.0], [0.45, 0.45, 0.45], [0.2, 0.5, 1.0]       # wall / margin / free cells


class _State:
    pass


ctx = _State()


# -- small helpers ----------------------------------------------------------

def _robot_pose():
    x, y, z = sim.getObjectPosition(ctx.robot, sim.handle_world)
    theta = heading_from_matrix(sim.getObjectMatrix(ctx.robot, sim.handle_world))
    return x, y, z, theta


def _draw(kind, pts, z, color, size):
    """Add a drawing object holding all of pts (x, y) at height z; returns its handle."""
    h = sim.addDrawingObject(kind, size, 0, -1, max(1, len(pts)), color)
    flat = [v for x, y in pts for v in (x, y, z)]
    if flat:
        try:
            sim.addDrawingObjectItem(h | sim.handleflag_addmultiple, flat)
        except Exception:
            for x, y in pts:
                sim.addDrawingObjectItem(h, [x, y, z])
    return h


def _clear(handles):
    for h in handles:
        sim.removeDrawingObject(h)
    return []


def _path_points(cells, start_xy):
    return [start_xy] + [ctx.grid.to_world(c) for c in cells[1:-1]] + [ctx.goal_xy]


def _find_lidar():
    """Beams added by add_lidar.py: (angle, handle, x, y) in the robot frame."""
    lidar = sim.getObject(LIDAR_PATH, {'noError': True})
    if lidar == -1:
        return []
    rays = []
    for h in sim.getObjectsInTree(lidar, sim.sceneobject_proximitysensor, 1):
        m = sim.getObjectMatrix(h, ctx.robot)
        rays.append((math.atan2(m[6], m[2]), h, m[3], m[7]))
    rays.sort()
    return rays


def _get_wheels():
    """Wheel joints by their saved names (handles change every run, sizes don't)."""
    by_name = {sim.getObjectAlias(j): j for j in sim.getObjectsInTree(ctx.robot, sim.sceneobject_joint, 1)}
    missing = [n for n, _, _ in WHEELS if n not in by_name]
    if missing:
        raise RuntimeError(f'wheel joints not found: {missing} (rerun measure_robot.py)')
    return [{'h': by_name[n], 'name': n, 'left': side == 'left', 'sign': sign} for n, side, sign in WHEELS]


def _set_wheels(v, w):
    """Unicycle (v, w) -> wheel speeds (Lecture 03, slide 20; skid steer treated as differential drive)."""
    v_left = v - w * TRACK / 2.0
    v_right = v + w * TRACK / 2.0
    for wh in ctx.wheels:
        side = v_left if wh['left'] else v_right
        sim.setJointTargetVelocity(wh['h'], wh['sign'] * side / WHEEL_R)


def _scan():
    """((x0, y0), angle, dist or None) per beam in the world frame, robot-hits removed,
    plus the shortest front reading (for the bumper)."""
    x, y, _, theta = _robot_pose()
    c, s = math.cos(theta), math.sin(theta)
    beams, front = [], math.inf
    for phi, h, ox, oy in ctx.rays:
        r = sim.readProximitySensor(h)
        res, dist, obj = r[0], r[1], r[3]
        if res > 0 and obj in ctx.robot_parts:
            continue
        d = dist if res > 0 else None
        beams.append(((x + c * ox - s * oy, y + s * ox + c * oy), theta + phi, d))
        if d is not None and abs(angle_mod(phi)) <= BUMPER_HALF_ANGLE:
            front = min(front, d + math.hypot(ox, oy))
    return beams, front


def _near_robot(cell, radius_cells=1):
    i, j = cell
    return {(i + di, j + dj) for di in range(-radius_cells, radius_cells + 1)
            for dj in range(-radius_cells, radius_cells + 1)}


def _redraw_map():
    ctx.map_drawings = _clear(ctx.map_drawings)
    w = ctx.grid.to_world
    ctx.map_drawings.append(_draw(sim.drawing_points, [w(c) for c in ctx.occ.cells(FREE)], 0.11, BLUE, 3))
    ctx.map_drawings.append(_draw(sim.drawing_points, [w(c) for c in ctx.blocked - ctx.walls], 0.12, GREY, 4))
    ctx.map_drawings.append(_draw(sim.drawing_points, [w(c) for c in ctx.walls], 0.13, RED, 6))


def _redraw_path(x, y):
    ctx.path_drawing = _clear(ctx.path_drawing)
    if ctx.path:
        ctx.path_drawing.append(_draw(sim.drawing_linestrip, _path_points(ctx.path, (x, y)), 0.17, ORANGE, 3))


# -- tight spots: measure the corridor and pick the safety gap ---------------------

def _corridor(beams, theta):
    """Corridor width from the side beams, and the nearest wall seen by any beam."""
    left, right, nearest = math.inf, math.inf, math.inf
    for _, ang, d in beams:
        if d is None:
            continue
        nearest = min(nearest, d)                          # closest wall in any direction
        phi = angle_mod(ang - theta)                       # beam angle relative to the robot
        if abs(phi - math.pi / 2) <= SIDE_WINDOW:
            left = min(left, d)                            # closest wall on the left
        elif abs(phi + math.pi / 2) <= SIDE_WINDOW:
            right = min(right, d)                          # closest wall on the right
    return left + right, nearest                           # inf if one side sees nothing


def _gap_for(width):
    """Largest safety gap that still leaves a lane through a corridor this wide (INFLATE_MIN..INFLATE)."""
    return max(INFLATE_MIN, min(INFLATE, width / 2.0 - CELL_SLACK - 0.05))


def _grow_walls(walls, x, y):
    """Walls near the robot grown by the tight-spot gap, the rest by the normal gap."""
    near_r = NEAR_RADIUS / RES
    ci, cj = ctx.grid.to_cell(x, y)
    near = {c for c in walls if (c[0] - ci) ** 2 + (c[1] - cj) ** 2 <= near_r * near_r}
    return ctx.grid.inflate(near, ctx.gap) | ctx.grid.inflate(walls - near, INFLATE)


# -- map update, path check and replanning ------------------------------------

def _update_map_and_plan():
    x, y, _, theta = _robot_pose()
    roll, pitch, _ = sim.getObjectOrientation(ctx.robot, sim.handle_world)
    if max(abs(roll), abs(pitch)) > MAX_TILT:
        return                                              # tipped: beams would hit the floor and draw fake walls
    beams, ctx.front = _scan()
    ctx.occ.update(beams, LIDAR_RANGE)
    ctx.walls = ctx.occ.cells(OCCUPIED)
    cell = ctx.grid.to_cell(x, y)
    # The robot is standing on its own cell and the ones touching it, so those
    # are never blocked (otherwise a robot inside the safety band could not
    # plan its way out).
    width, ctx.nearest = _corridor(beams, theta)
    ctx.gap = _gap_for(width)
    tight = ctx.gap < INFLATE
    if tight != ctx.tight:
        ctx.tight = tight
        print(f'[t={sim.getSimulationTime():6.1f}] ' + (f'Tight spot (corridor {width:.2f} m): safety gap {ctx.gap:.2f} m near the robot, driving slower.'
              if tight else 'Open space again: safety gap back to 0.50 m.'))
    ctx.blocked = _grow_walls(ctx.walls, x, y) - _near_robot(cell)
    ctx.planner.set_start(cell)

    # Check path validity: does the current path cross a newly blocked cell?
    hit = [c for c in (ctx.path or []) if c in ctx.blocked]
    t0 = time.time()
    added, removed = ctx.planner.set_obstacles(ctx.blocked)   # D* Lite repairs only what changed
    dt = time.time() - t0
    new_path = ctx.planner.path()
    if new_path is None:
        # The robot is inside the safety band (it drifted or cut a corner), so
        # every cell around it looks blocked. Free a slightly bigger patch around
        # it, up to 0.8 m, until it can plan a way out; the walls themselves stay.
        for r in (2, 3, 4):
            ctx.blocked = _grow_walls(ctx.walls, x, y) - _near_robot(cell, r)
            ctx.planner.set_obstacles(ctx.blocked)
            new_path = ctx.planner.path()
            if new_path is not None:
                ctx.escapes += 1
                print(f'[t={sim.getSimulationTime():6.1f}] Robot is inside the safety band: '
                      f'treating {r * RES:.1f} m around it as free to plan a way out.')
                break
    if new_path is None:
        # Fix (Nov 24): D* Lite's step-by-step repair can wrongly report "no route" when one
        # plainly exists (seen with pair B at 8 and 36 beams). Before giving up, rebuild the
        # planner from scratch with every wall known so far and plan again.
        ctx.planner = FreespaceDStarLite(ctx.grid)
        ctx.planner.plan(cell, ctx.grid.to_cell(*ctx.goal_xy))
        ctx.planner.set_obstacles(ctx.blocked)
        new_path = ctx.planner.path()
        ctx.rebuilds += 1
        print(f'[t={sim.getSimulationTime():6.1f}] D* Lite found no route; rebuilt it from scratch: '
              + ('route found again.' if new_path else 'still no route.'))
    if hit:
        ctx.reroutes += 1
        how = (f'{len(new_path)} cells, {path_length(new_path, RES):.1f} m' if new_path else 'NO PATH')
        print(f'[t={sim.getSimulationTime():6.1f}] Path blocked by a new wall ({len(hit)} cells): '
              f'D* Lite rerouted in {dt:.2f} s -> {how}')
    new_path = _smooth(new_path) if new_path else new_path
    # Footprint check: where the real rectangle would not fit, block that spot and replan
    # (up to 5 times), so tight turns are avoided while they are still metres away.
    for _ in range(5):
        bad = _first_bad_pose(new_path, x, y) if new_path else None
        if bad is None:
            break
        ctx.blocked |= _near_robot(bad) - _near_robot(cell)
        ctx.planner.set_obstacles(ctx.blocked)
        retry = ctx.planner.path()
        if retry is None:
            break                                           # no better route: keep the one we have
        new_path = _smooth(retry)
        ctx.footprint_fixes += 1
    # Stick with the current route unless it is blocked or the new one is clearly shorter,
    # so near-equal routes don't make the robot turn back and forth.
    old_ok = ctx.path and not any(c in ctx.blocked for c in ctx.path) \
        and all(_line_free(a, b) for a, b in zip(ctx.path, ctx.path[1:]))
    # Fix (Nov 24): if the planner has no route but the current path is still clear, keep driving it.
    if old_ok and (new_path is None or _remaining(new_path, x, y) > _remaining(ctx.path, x, y) - SWITCH_MARGIN):
        pts = [ctx.grid.to_world(c) for c in ctx.path]       # keep the current route, from the point nearest the robot on
        k = min(range(len(pts)), key=lambda i: (pts[i][0] - x) ** 2 + (pts[i][1] - y) ** 2)
        ctx.path = ctx.path[k:]
    else:
        ctx.path = new_path
    ctx.replan_time += dt
    _redraw_map()
    _redraw_path(x, y)


# -- footprint check: does the real robot rectangle fit along the path? ----------

def rectangle_check(x, y, yaw, ox, oy):
    """From PythonRobotics PathPlanning/HybridAStar/car.py. Changes: the robot size
    (LF, LB, W, plus FOOTPRINT_MARGIN) is the Summit XL's, and scipy's rot_mat_2d
    is replaced by the same 2x2 rotation written out, so no scipy is needed."""
    # transform obstacles to base link frame
    rot = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    lf, lb, w = LF + FOOTPRINT_MARGIN, LB + FOOTPRINT_MARGIN, W + 2 * FOOTPRINT_MARGIN
    for iox, ioy in zip(ox, oy):
        tx = iox - x
        ty = ioy - y
        converted_xy = np.stack([tx, ty]).T @ rot
        rx, ry = converted_xy[0], converted_xy[1]

        if not (rx > lf or rx < -lb or ry > w / 2.0 or ry < -w / 2.0):
            return False  # collision

    return True  # no collision


def _first_bad_pose(cells, x, y):
    """First path cell (within CHECK_AHEAD) where the robot rectangle, facing along the path,
    would overlap a wall, or where a sharp bend would swing its corners into one. None if all fit."""
    if not ctx.walls or len(cells) < 3:
        return None
    wall_xy = np.array([ctx.grid.to_world(c) for c in ctx.walls])
    pts = [ctx.grid.to_world(c) for c in cells]
    travelled = 0.0
    for i in range(2, len(pts) - 1):                       # skip the cells under the robot
        travelled += math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
        if travelled > CHECK_AHEAD:
            break
        px, py = pts[i]
        heading_in = math.atan2(py - pts[i - 1][1], px - pts[i - 1][0])
        heading_out = math.atan2(pts[i + 1][1] - py, pts[i + 1][0] - px)
        d2 = ((wall_xy - (px, py)) ** 2).sum(axis=1)
        near = wall_xy[d2 <= BUBBLE_R ** 2]                 # the car.py "bubble": only nearby walls
        if len(near) and not rectangle_check(px, py, heading_out, near[:, 0], near[:, 1]):
            return cells[i]                                 # rectangle overlaps a wall here
        if abs(angle_mod(heading_out - heading_in)) > SHARP_TURN \
                and d2.min() < (TURN_SWEEP_R + FOOTPRINT_MARGIN) ** 2:
            return cells[i]                                 # sharp bend with a wall inside the corner sweep
    return None


def _bend_ahead(x, y):
    """True if the path bends sharply within SLOW_BEFORE_TURN metres ahead."""
    pts = [(x, y)] + [ctx.grid.to_world(c) for c in (ctx.path or [])[1:]]
    dist = 0.0
    for i in range(1, len(pts) - 1):
        dist += math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
        if dist > SLOW_BEFORE_TURN:
            return False
        a = math.atan2(pts[i][1] - pts[i - 1][1], pts[i][0] - pts[i - 1][0])
        b = math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0])
        if dist > 0.05 and abs(angle_mod(b - a)) > SHARP_TURN:
            return True
    return False


# -- smoothing: pull the path taut through free space (Lecture 06, slide 33) -------

def _line_free(a, b):
    """True if the straight line between cells a and b crosses no blocked cell.
    Same test as line_of_sight in PythonRobotics PathPlanning/ThetaStar/theta_star.py,
    written with PythonRobotics' bresenham so it works on our cell sets."""
    return not any((int(i), int(j)) in ctx.blocked for i, j in bresenham(a, b))


def _smooth(cells):
    """String pulling: from each corner, jump to the farthest later cell still in straight view.
    (Theta* in PythonRobotics does this during the search; here it is done after D* Lite.)

    In open space this removes most bends; in a narrow corridor the grown walls
    block the shortcuts, so the path keeps to the free lane. The result never
    leaves cells the planner already treats as safe.
    """
    if not cells:
        return cells
    out, i = [cells[0]], 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not _line_free(cells[i], cells[j]):
            j -= 1                                          # farthest cell we can see in a straight line
        out.append(cells[j])
        i = j
    dense = [out[0]]                                        # refill the straight segments cell by cell,
    for a, b in zip(out, out[1:]):                          # so the follower still has points every 0.2 m
        dense += [(int(p[0]), int(p[1])) for p in bresenham(a, b)[1:]]
    return dense


def _remaining(cells, x, y):
    """Length still to drive along a path, from the point nearest the robot."""
    if not cells:
        return math.inf
    pts = [ctx.grid.to_world(c) for c in cells]
    k = min(range(len(pts)), key=lambda i: (pts[i][0] - x) ** 2 + (pts[i][1] - y) ** 2)
    rest = [(x, y)] + pts[k:]
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(rest, rest[1:]))


# -- local planner: follow the path ------------------------------------------------

def _follow(x, y, theta):
    """(v, w) toward a point LOOKAHEAD metres along the path (pure-pursuit style).

    Aiming at a point a little ahead, rather than at the next cell, smooths the
    grid's staircase; the path itself already keeps INFLATE metres from every
    wall seen, so cutting a 0.6 m corner of it stays inside the safe area.
    """
    pts = _path_points(ctx.path, (x, y))
    cx, cy = [p[0] for p in pts], [p[1] for p in pts]
    ahead = LOOKAHEAD_TIGHT if ctx.tight else LOOKAHEAD   # aim closer in tight spots
    # From PythonRobotics PathTracking/pure_pursuit/pure_pursuit.py, TargetCourse.search_target_index.
    # Changes: the robot's (x, y) instead of a State object, a fixed look-ahead (Lf) instead of
    # k * v + Lfc, and the nearest point searched fresh each step (skipping pts[0], which is the
    # robot itself) because the path is replanned every scan.
    d = np.hypot([x - icx for icx in cx[1:]], [y - icy for icy in cy[1:]])
    ind = int(np.argmin(d)) + 1
    Lf = ahead
    while Lf > math.hypot(cx[ind] - x, cy[ind] - y):
        if (ind + 1) >= len(cx):
            break  # not exceed goal
        ind += 1
    tx, ty = cx[ind], cy[ind]
    _, _, alpha = goal_polar((x, y), theta, (tx, ty))     # Step 1's alpha, toward the lookahead point
    w = max(-W_MAX, min(W_MAX, K_TURN * alpha))
    if abs(alpha) > TURN_IN_PLACE:
        if ctx.nearest < TURN_CLEARANCE and ctx.front >= BUMPER:
            return 0.05, w, (tx, ty)                       # wall too close for the corners: turn while creeping forward
        return 0.0, w, (tx, ty)                            # turn on the spot first
    v = (V_TIGHT if (ctx.tight or _bend_ahead(x, y)) else V_MAX) * math.cos(alpha)   # slow for tight spots and bends ahead
    if ctx.front < BUMPER:
        v = 0.0                                            # LiDAR bumper: something right in front
        ctx.bumper_stops += 1
    return v, w, (tx, ty)


# -- PNG of the map at the end of the run -------------------------------------------

def _save_png(path_file, scale=4):
    import struct
    import zlib
    st = ctx.occ.states()
    nx, ny = st.shape
    colors = {UNKNOWN: (150, 150, 150), FREE: (255, 255, 255), OCCUPIED: (0, 0, 0)}
    img = [[colors[int(st[i, ny - 1 - jj])] for i in range(nx)] for jj in range(ny)]   # row 0 = top (max y)

    def put(cell, rgb):
        i, j = cell
        if 0 <= i < nx and 0 <= j < ny:
            img[ny - 1 - j][i] = rgb
    for c in ctx.blocked - ctx.walls:
        if st[c] != OCCUPIED:
            put(c, (205, 205, 205) if st[c] == UNKNOWN else (225, 225, 240))
    for c in (ctx.path or []):
        put(c, (255, 140, 0))
    for (x, y) in ctx.driven:
        put(ctx.grid.to_cell(x, y), (130, 40, 200))
    put(ctx.grid.to_cell(*ctx.start_xy), (0, 170, 0))
    put(ctx.grid.to_cell(*ctx.goal_xy), (220, 0, 0))

    raw = b''
    for row in img:
        line = b''.join(bytes(p) * scale for p in row)
        raw += (b'\x00' + line) * scale
    w, h = nx * scale, ny * scale

    def chunk(tag, data):
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff)
    png = b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0)) \
        + chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b'')
    with open(path_file, 'wb') as f:
        f.write(png)


# -- CoppeliaSim callbacks ------------------------------------------------------

def sysCall_init():
    global sim
    sim = require('sim')
    deg = math.degrees
    ctx.ok = False
    ctx.robot = sim.getObject(ROBOT_PATH)
    ctx.goal = sim.getObject(GOAL_PATH)
    ctx.robot_parts = set(sim.getObjectsInTree(ctx.robot))
    ctx.rays = _find_lidar()
    ctx.map_drawings, ctx.path_drawing = [], []
    if not ctx.rays:
        print(f'[Setup] No LiDAR found at {LIDAR_PATH}. Run add_lidar.py first.')
        return
    try:
        ctx.wheels = _get_wheels()
    except RuntimeError as err:
        print(f'[Setup] {err}')
        return
    print(f'[Setup] {len(ctx.rays)} LiDAR beams; wheels: ' + ', '.join(w['name'] for w in ctx.wheels)
          + f'; track {TRACK} m, wheel radius {WHEEL_R} m (hardcoded).')

    # Collision referee: robot vs maze walls (uses the simulator's exact geometry,
    # which the robot itself never sees; it only records what happened).
    ctx.referee = None
    try:
        rc = sim.createCollection(0)
        sim.addItemToCollection(rc, sim.handle_tree, ctx.robot, 0)
        mc = sim.createCollection(0)
        sim.addItemToCollection(mc, sim.handle_tree, sim.getObject(MAZE_PATH), 0)
        ctx.referee = (rc, mc)
    except Exception as err:
        print(f'[Setup] Collision referee not available ({err}).')
    ctx.collisions, ctx.in_contact, ctx.min_clearance = 0, False, math.inf

    # Step 1 and the first plan
    x, y, z, theta = _robot_pose()
    gx, gy, _ = sim.getObjectPosition(ctx.goal, sim.handle_world)
    ctx.start_xy, ctx.goal_xy = (x, y), (gx, gy)
    rho, bearing, alpha = goal_polar((x, y), theta, (gx, gy))
    print(f'[Step 1] Goal {rho:.2f} m away at bearing {deg(bearing):+.2f} deg; '
          f'robot faces {deg(theta):+.2f} deg; turn {deg(alpha):+.2f} deg.')
    ctx.grid = GridMap(MAZE_X[0], MAZE_X[1], MAZE_Y[0], MAZE_Y[1], RES)
    ctx.occ = OccupancyGrid(ctx.grid)
    ctx.planner = FreespaceDStarLite(ctx.grid)
    ctx.path = ctx.planner.plan(ctx.grid.to_cell(x, y), ctx.grid.to_cell(gx, gy))
    if ctx.path is None:
        print('[Plan] No path even with an empty map: check MAZE_X / MAZE_Y.')
        return
    print(f'[Plan] Freespace plan: {path_length(ctx.path, RES):.1f} m straight toward the goal -> GREEN')
    _draw(sim.drawing_linestrip, _path_points(ctx.path, (x, y)), 0.15, GREEN, 2)
    ctx.walls, ctx.blocked, ctx.front = set(), set(), math.inf
    ctx.gap, ctx.tight, ctx.nearest = INFLATE, False, math.inf
    ctx.driven = [(x, y)]
    ctx.trail = _draw(sim.drawing_linestrip, [(x, y)], 0.19, PURPLE, 3)
    ctx.next_scan, ctx.next_report = 0.0, 5.0
    ctx.reroutes, ctx.replan_time, ctx.bumper_stops, ctx.escapes, ctx.footprint_fixes = 0, 0.0, 0, 0, 0
    ctx.rebuilds = 0                                        # planner rebuilt from scratch after a false "no route" (fix, Nov 24)
    ctx.done, ctx.result = False, 'stopped by user'
    ctx.ok = True


def sysCall_sensing():
    if not ctx.ok or ctx.done:
        return
    t = sim.getSimulationTime()
    if t >= ctx.next_scan:
        ctx.next_scan = t + SCAN_EVERY
        _update_map_and_plan()
    # referee
    if ctx.referee:
        try:
            res, _ = sim.checkCollision(*ctx.referee)
            if res > 0 and not ctx.in_contact:
                ctx.collisions += 1
                print(f'[t={t:6.1f}] COLLISION with a wall (referee).')
            ctx.in_contact = res > 0
            if int(t / 0.05) % 10 == 0:
                r, data, _ = sim.checkDistance(*ctx.referee)
                if r > 0:
                    ctx.min_clearance = min(ctx.min_clearance, data[6])
        except Exception:
            pass


def sysCall_actuation():
    if not ctx.ok or ctx.done:
        return
    x, y, _, theta = _robot_pose()
    t = sim.getSimulationTime()
    if math.hypot(x - ctx.driven[-1][0], y - ctx.driven[-1][1]) > 0.1:
        ctx.driven.append((x, y))
        sim.addDrawingObjectItem(ctx.trail, [x, y, 0.19])

    if math.hypot(ctx.goal_xy[0] - x, ctx.goal_xy[1] - y) < GOAL_TOL:
        ctx.done, ctx.result = True, 'REACHED THE GOAL'
    elif ctx.path is None:
        ctx.done, ctx.result = True, 'no path to the goal (every route the robot knows of is blocked)'
    elif t > TIME_LIMIT:
        ctx.done, ctx.result = True, f'time limit ({TIME_LIMIT:.0f} s)'
    if ctx.done:
        _set_wheels(0.0, 0.0)
        _finish()
        return

    v, w, _ = _follow(x, y, theta)
    _set_wheels(v, w)
    if t >= ctx.next_report:
        ctx.next_report = t + 5.0
        left = path_length(ctx.path, RES)
        print(f'[t={t:6.1f}] at ({x:+.2f}, {y:+.2f}), {left:.1f} m of path left, '
              f'map: {ctx.occ.counts()["occupied"]} wall cells, {ctx.reroutes} reroutes so far.')


def _driven_length():
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(ctx.driven, ctx.driven[1:]))


def _finish():
    if getattr(ctx, 'finished', False):
        return
    ctx.finished = True
    t = sim.getSimulationTime()
    c = ctx.occ.counts()
    print('=' * 70)
    print(f'[Result] {ctx.result} after {t:.1f} s, driven {_driven_length():.1f} m '
          f'(straight line was {math.hypot(ctx.goal_xy[0] - ctx.start_xy[0], ctx.goal_xy[1] - ctx.start_xy[1]):.1f} m).')
    print(f'[Result] Reroutes around new walls: {ctx.reroutes}; total D* Lite time {ctx.replan_time:.1f} s; '
          f'bumper stops (steps): {ctx.bumper_stops}; escapes from the safety band: {ctx.escapes}; '
          f'footprint fixes: {ctx.footprint_fixes}; planner rebuilds: {ctx.rebuilds}.')
    clear = f'{ctx.min_clearance:.2f} m' if ctx.min_clearance < math.inf else 'not measured'
    print(f'[Result] Referee: {ctx.collisions} collisions with walls; closest approach {clear}.')
    print(f'[Result] Map: {c["occupied"]} wall cells, {c["free"]} free, {c["unknown"]} not seen.')
    try:
        folder = sim.getStringParam(sim.stringparam_scene_path)
        name = f'freespace_run_N{len(ctx.rays):02d}_{time.strftime("%Y%m%d_%H%M%S")}.png'   # beam count in the name
        _save_png(f'{folder}/{name}')
        print(f'[Result] Map saved as {name} next to the scene file '
              '(white free, black wall, dark grey not seen, purple driven, orange last plan).')
    except Exception as err:
        print(f'[Result] Could not save the map PNG ({err}).')
    print('=' * 70)


def sysCall_cleanup():
    if getattr(ctx, 'ok', False):
        _set_wheels(0.0, 0.0)
        _finish()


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