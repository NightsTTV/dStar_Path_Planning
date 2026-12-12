"""
CSCI 4490 - Freespace navigation in closedLoopv2
Step 1: know the initial direction.

Reads the Summit XL's pose and the goal disc's position from CoppeliaSim through
the ZeroMQ Remote API, then prints how far away the goal is and how far the robot
must turn to face it. The robot does not move in this step.

Under the freespace assumption the robot treats the straight line to the goal as
clear (Lecture 06, slide 11: "plan through the unknown, replan when blocked"), so
the first thing it needs is the direction of that line and its own heading.

Math:
  Lecture 03, slides 33-34:  rho   = sqrt(dx^2 + dy^2)
                             alpha = -theta + atan2(dy, dx)
  Lecture 02, slides 19, 21: the columns of a rotation matrix are where the body
                             axes land, so column 1 is the robot's x-axis (forward)
                             in world coordinates.

Code reused from PythonRobotics (MIT License, see LICENSE_PythonRobotics.txt):
  angle_mod            utils/angle.py, copied into pythonrobotics_utils.py
  the rho/alpha lines  PathTracking/move_to_pose/move_to_pose.py,
                       PathFinderController.calc_control_command

Needs numpy in your venv (once):
    ~/coppelia-venv/bin/python -m pip install numpy

This is a ZeroMQ remote API client: run it from Terminal, not inside a CoppeliaSim
script. Have CoppeliaSim open with closedLoopv2_maze.ttt loaded (the simulation can
stay stopped; reading poses does not need it running):
    ~/coppelia-venv/bin/python step1_heading.py
If it hangs at "Connecting", CoppeliaSim is not open.
"""

import math

import numpy as np

from pythonrobotics_utils import angle_mod

ROBOT_PATH = '/RobotnikSummitXL'
GOAL_PATH = '/Maze/Goal'


# ---------------------------------------------------------------------------
# Pure math: no CoppeliaSim needed, so these can be tested on their own.
# ---------------------------------------------------------------------------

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


def self_test():
    """Check the math on cases with known answers before talking to the simulator."""
    d = math.radians

    def close(a, b, tol=1e-6):
        return abs(a - b) < tol

    # angle_mod: the examples from its own docstring in PythonRobotics
    assert close(angle_mod(-4.0), 2.28318531, tol=1e-8)
    assert np.allclose(angle_mod([-150.0, 190.0, 350], degree=True), [-150.0, -170.0, -10.0])

    # angle_mod: the wrap cases this step depends on. Its range is [-pi, pi),
    # so +180 deg comes back as -180 deg (the same direction).
    assert close(angle_mod(d(-340)), d(20)), 'wrap -340 deg should be +20 deg'
    assert close(angle_mod(d(190)), d(-170)), 'wrap 190 deg should be -170 deg'
    assert close(angle_mod(d(180)), d(-180)), '+180 deg comes back as -180 deg'
    assert close(angle_mod(d(725)), d(5)), 'two full turns plus 5 deg is 5 deg'

    # Robot at (0, 0) facing east, goal at (5, 5): 7.07 m at 45 deg, turn left 45 deg
    rho, bearing, alpha = goal_polar((0, 0), 0.0, (5, 5))
    assert close(rho, math.hypot(5, 5)) and close(bearing, d(45)) and close(alpha, d(45))
    assert not faces_away(alpha)

    # Lecture 03 slide 38, Q2: facing theta = 180 deg, goal at (3, 3): alpha = -135 deg, I2
    rho, bearing, alpha = goal_polar((0, 0), math.pi, (3, 3))
    assert close(rho, math.sqrt(18)) and close(alpha, d(-135))
    assert faces_away(alpha)

    # Matrix heading: body turned 90 deg CCW, so its x-axis points along world +y
    m = [0, -1, 0, 0,
         1,  0, 0, 0,
         0,  0, 1, 0]
    assert close(heading_from_matrix(m), d(90))

    print('Self-test passed.')


# ---------------------------------------------------------------------------
# CoppeliaSim part (ZeroMQ remote API client)
# ---------------------------------------------------------------------------

def get_handle(sim, path):
    try:
        return sim.getObject(path)
    except Exception as err:
        raise SystemExit(f'Could not find {path} in the scene. Check its name in the '
                         f'Scene Hierarchy. ({err})')


def main():
    # Imported here so self_test() runs even where the client is not installed.
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient

    print('Connecting to CoppeliaSim...')
    client = RemoteAPIClient()            # localhost, port 23000
    sim = client.require('sim')

    robot = get_handle(sim, ROBOT_PATH)
    goal = get_handle(sim, GOAL_PATH)

    # Positions in the world frame (sim.handle_world is -1)
    rx, ry, _ = sim.getObjectPosition(robot, sim.handle_world)
    gx, gy, _ = sim.getObjectPosition(goal, sim.handle_world)

    # Heading, two ways
    euler = sim.getObjectOrientation(robot, sim.handle_world)   # [alpha, beta, gamma]
    theta_euler = euler[2]                                       # yaw, if the robot sits flat
    theta_matrix = heading_from_matrix(sim.getObjectMatrix(robot, sim.handle_world))

    deg = math.degrees
    print(f'Robot  {ROBOT_PATH}: x = {rx:+.3f} m, y = {ry:+.3f} m')
    print(f'Goal   {GOAL_PATH}: x = {gx:+.3f} m, y = {gy:+.3f} m')
    print(f'Euler angles (deg): alpha = {deg(euler[0]):+.2f}, '
          f'beta = {deg(euler[1]):+.2f}, gamma = {deg(euler[2]):+.2f}')
    print(f'Heading from Euler gamma:  {deg(theta_euler):+.2f} deg')
    print(f'Heading from matrix:       {deg(theta_matrix):+.2f} deg')

    if abs(angle_mod(theta_euler - theta_matrix)) > math.radians(1.0):
        print('WARNING: the two headings disagree, so the robot base frame is tilted. '
              'Using the matrix heading.')
    theta = theta_matrix

    rho, bearing, alpha = goal_polar((rx, ry), theta, (gx, gy))
    if abs(alpha) < 1e-9:
        side = 'none'
    else:
        side = 'left' if alpha > 0 else 'right'
    region = 'I2 (forward points away from the goal)' if faces_away(alpha) \
        else 'I1 (forward points toward the goal)'

    print()
    print(f'Goal {rho:.2f} m away at bearing {deg(bearing):+.2f} deg. '
          f'I face {deg(theta):+.2f} deg. Turn {deg(alpha):+.2f} deg ({side}).')
    print(f'alpha is in {region}  [Lecture 03, slide 34]')
    print('Freespace assumption: the straight line to the goal is treated as clear, '
          f'so the robot will turn to {deg(bearing):+.2f} deg and drive.')


if __name__ == '__main__':
    self_test()
    main()
