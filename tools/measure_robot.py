#python
"""
Measure the Summit XL ONCE and print the constants to hardcode into the driving script.

How to use:
  1. Simulation stopped. Right-click RobotnikSummitXL > Add > Script >
     Customization script > Python, paste this file, click the red apply button.
  2. The console prints a block starting "# ---- robot constants". Copy it into
     the settings at the top of the driving script (replacing the placeholders).
  3. Delete this script. You never need it again unless you change robots.
"""

ROBOT_PATH = '/RobotnikSummitXL'


def sysCall_init():
    global sim
    sim = require('sim')                                          # CoppeliaSim API
    robot = sim.getObject(ROBOT_PATH)                             # the robot's base
    wheels = []                                                   # (path, sideways position, spin direction)
    for j in sim.getObjectsInTree(robot, sim.sceneobject_joint, 1):   # every joint under the robot
        m = sim.getObjectMatrix(j, robot)                         # joint frame seen from the robot
        a_y = m[6]                                                # sideways part of the spin axis
        if 'wheel' in sim.getObjectAlias(j).lower() and abs(a_y) > 0.5:   # a wheel joint
            path = sim.getObjectAlias(j)                          # its name, e.g. joint_front_left_wheel
            wheels.append((path, m[7], 1 if a_y > 0 else -1))     # sign: +1 or -1 depending how the joint was built
    left = [y for _, y, _ in wheels if y > 0]                     # left wheels sit at y > 0
    right = [y for _, y, _ in wheels if y < 0]                    # right wheels at y < 0
    track = sum(left) / len(left) - sum(right) / len(right)       # left-to-right wheel distance
    first = [j for j in sim.getObjectsInTree(robot, sim.sceneobject_joint, 1) if sim.getObjectAlias(j) == wheels[0][0]][0]
    shape = sim.getObjectsInTree(first, sim.sceneobject_shape, 1)[0]   # the first wheel's shape
    radius = max(sim.getShapeBB(shape)) / 2.0                     # half its diameter

    lines = ['# ---- robot constants (measured once with measure_robot.py) ----',
             f'TRACK = {track:.4f}            # distance between left and right wheels, m',
             f'WHEEL_R = {radius:.4f}          # wheel radius, m',
             'WHEELS = [                      # (joint name, side, spin sign)']
    for path, y, sign in wheels:
        lines.append(f"    ('{path}', '{'left' if y > 0 else 'right'}', {sign}),")
    lines.append(']')
    print('\n'.join(lines))                                       # copy this block into the driving script
