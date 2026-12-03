"""
Hemisphere scan - WITHOUT scanner (bare flange).

The robot flange moves over a dome of points around an object on the table,
with the flange always pointing at the object's centre. No end effector is
modelled. Compare with sim_hemisphere_scanner.py.
"""
from pathlib import Path
import numpy as np
import spatialgeometry as sg
import spatialmath as sm
from inovo_sim import (bare_flange, load_robot, look_at_pose, keep_above_table,
                       solve_path, report, save_joint_angles, animate, TABLE_TOP_Z)

# ---------------- Settings (metres / degrees) ----------------
OBJECT_XY = (0.50, 0.0)                # where the object sits on the table
OBJECT_SIZE = (0.10, 0.10, 0.20)       # width (X), depth (Y), height (Z)
LOOK_AT_HEIGHT = 0.10                  # aim point, height above the table top

RADIUS = 0.20                          # flange distance from the aim point
ELEVATIONS = [10, 30, 50, 70]          # ring heights above horizontal (deg)
AZ_START, AZ_END = -90, 90             # sweep around the object (deg); 0 = far side
POINTS_PER_RING = 19
INCLUDE_TOP = True                     # finish directly above, looking down
BACKEND = "swift"                      # or "pyplot"
LOOP = False
# --------------------------------------------------------------

TOOL = bare_flange()
CENTRE = np.array([OBJECT_XY[0], OBJECT_XY[1], TABLE_TOP_Z + LOOK_AT_HEIGHT])


def hemisphere_points():
    pts = []
    for k, elev in enumerate(ELEVATIONS):
        az = np.linspace(AZ_START, AZ_END, POINTS_PER_RING)
        if k % 2:                      # alternate direction each ring
            az = az[::-1]
        e = np.radians(elev)
        for a in np.radians(az):
            pts.append(CENTRE + RADIUS * np.array([np.cos(e) * np.cos(a),
                                                   np.cos(e) * np.sin(a),
                                                   np.sin(e)]))
    if INCLUDE_TOP:
        pts.append(CENTRE + np.array([0, 0, RADIUS]))
    return pts


def object_shape():
    w, d, h = OBJECT_SIZE
    return sg.Cuboid(scale=[w, d, h],
                     pose=sm.SE3.Trans(OBJECT_XY[0], OBJECT_XY[1], TABLE_TOP_Z + h / 2),
                     color=(0.9, 0.75, 0.2, 1.0))


robot = load_robot(TOOL)
points = keep_above_table(hemisphere_points())
poses = [look_at_pose(p, CENTRE) for p in points]
qs, reached, stats = solve_path(robot, poses, TOOL)
report(robot, Path(__file__).stem, TOOL, qs, reached, stats)
save_joint_angles(qs, "hemisphere_joint_angles.csv")
animate(robot, qs, TOOL, markers=[T.t for T in reached], centre=CENTRE,
        backend=BACKEND, loop=LOOP, extra_shapes=[object_shape()])
