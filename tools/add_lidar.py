#python
"""
Permanently add a 2D LiDAR to the Summit XL in this scene.

Creates a dummy called "lidar" on top of /RobotnikSummitXL and N ray-type
proximity sensors under it ("ray0" ... "rayN-1"), one beam every 360/N degrees,
all lying flat at the same height. CoppeliaSim's manual describes the ray type
as suited to modelling a laser range finder, and it is the fastest sensor type.
Because they are created while the simulation is stopped, they become part of
the scene and are kept when you save it.

How to use (once):
  1. Simulation stopped. In the Scene Hierarchy, right-click RobotnikSummitXL
     > Add > Script > Customization script > Python.
  2. Open the new script, replace everything in it with this file, close the
     editor. Customization scripts run as soon as they are loaded, so the LiDAR
     appears straight away and the console prints "[add_lidar] Added ...".
  3. Delete this customization script (otherwise it rebuilds the LiDAR every
     time the scene loads), then save the scene.
To change the number of beams later: edit N_RAYS, run it again the same way.
It removes the old LiDAR before adding the new one.

How each beam is aimed (Lecture 02, slides 19 and 21): a proximity sensor looks
along its own z-axis, and the columns of a rotation matrix are where the axes
land. For a beam at angle phi the columns are
    x = (-sin phi, cos phi, 0),  y = (0, 0, 1),  z = (cos phi, sin phi, 0).
"""

import math

N_RAYS = 36          # beams, evenly spaced around 360 degrees
MAX_RANGE = 3.5      # metres
HEIGHT = 0.3         # beam height above the robot frame origin, metres
SHOW_BEAMS = True    # draw the beams in the scene

ROBOT_PATH = '/RobotnikSummitXL'


def ray_matrix(phi):
    """3x4 matrix, row by row [Vx0 Vy0 Vz0 P0, Vx1 Vy1 Vz1 P1, Vx2 Vy2 Vz2 P2]."""
    c, s = math.cos(phi), math.sin(phi)
    return [-s, 0.0, c, 0.0,
            c,  0.0, s, 0.0,
            0.0, 1.0, 0.0, 0.0]


def sysCall_init():
    global sim
    sim = require('sim')
    if sim.getSimulationState() != sim.simulation_stopped:
        print('[add_lidar] Stop the simulation first, then reload this script.')
        return

    robot = sim.getObject(ROBOT_PATH)
    old = sim.getObject(ROBOT_PATH + '/lidar', {'noError': True})
    if old != -1:
        sim.removeObjects(sim.getObjectsInTree(old))
        print('[add_lidar] Removed the old LiDAR.')

    lidar = sim.createDummy(0.05)
    sim.setObjectAlias(lidar, 'lidar')
    sim.setObjectParent(lidar, robot, True)
    # Same orientation as the robot, HEIGHT above its origin.
    sim.setObjectMatrix(lidar, [1.0, 0.0, 0.0, 0.0,
                                0.0, 1.0, 0.0, 0.0,
                                0.0, 0.0, 1.0, HEIGHT], robot)

    options = 0 if SHOW_BEAMS else 4          # bit 2 (4): do not show the detection volume
    float_params = [0.0] * 15
    float_params[1] = MAX_RANGE               # volume range
    float_params[12] = 0.02                   # size of the drawn detection point
    for k in range(N_RAYS):
        phi = 2.0 * math.pi * k / N_RAYS
        ray = sim.createProximitySensor(sim.proximitysensor_ray, 16, options, [0] * 8, float_params)
        sim.setObjectAlias(ray, f'ray{k}')
        sim.setObjectParent(ray, lidar, True)
        sim.setObjectMatrix(ray, ray_matrix(phi), lidar)

    print(f'[add_lidar] Added {ROBOT_PATH}/lidar with {N_RAYS} beams, one every '
          f'{360 / N_RAYS:g} deg, range {MAX_RANGE} m, {HEIGHT} m above the robot origin. '
          f'Now delete this script and save the scene.')
