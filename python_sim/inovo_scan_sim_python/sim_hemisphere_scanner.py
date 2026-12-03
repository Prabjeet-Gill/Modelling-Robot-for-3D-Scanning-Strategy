"""
Hemisphere scan - WITH the Polyga scanner.

The scanner moves over a dome of viewpoints around an object on the table,
always aimed at the same point on the object and held at the scanner's
working distance. The scanner housing is included in the table collision
check. Compare with sim_hemisphere.py.
"""
from pathlib import Path
import numpy as np
import spatialgeometry as sg
import spatialmath as sm
from inovo_sim import (polyga_scanner, load_robot, scan_pose, solve_path, report,
                       save_joint_angles, animate, TABLE_TOP_Z)

# ---------------- Settings (metres / degrees) ----------------
OBJECT_XY = (0.50, 0.0)                # where the object sits on the table
OBJECT_SIZE = (0.10, 0.10, 0.20)       # width (X), depth (Y), height (Z)
LOOK_AT_HEIGHT = 0.10                  # scanner focus point, height above table

SCANNER_MODEL = "Compact S1"           # see SCANNER_MODELS in inovo_sim.py
ELEVATIONS = [10, 30, 50, 70]          # viewing angle above horizontal (deg)
AZ_START, AZ_END = -90, 90             # sweep around the object (deg); 0 = far side
POINTS_PER_RING = 19
INCLUDE_TOP = True                     # finish directly above, looking down
BACKEND = "swift"                      # or "pyplot"
LOOP = False
# --------------------------------------------------------------

TOOL = polyga_scanner(SCANNER_MODEL)
CENTRE = np.array([OBJECT_XY[0], OBJECT_XY[1], TABLE_TOP_Z + LOOK_AT_HEIGHT])


def hemisphere_scan_poses():
    poses = []
    for k, elev in enumerate(ELEVATIONS):
        az = np.linspace(AZ_START, AZ_END, POINTS_PER_RING)
        if k % 2:                      # alternate direction each ring
            az = az[::-1]
        e = np.radians(elev)
        for a in np.radians(az):
            outward = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
            poses.append(scan_pose(CENTRE, -outward))   # look inwards at the centre
    if INCLUDE_TOP:
        # keep the scanner's roll from the last view so it doesn't spin round
        roll = poses[-1].R[:, 0] if poses else (1, 0, 0)
        poses.append(scan_pose(CENTRE, (0, 0, -1), roll_ref=roll))
    return poses


def object_shape():
    w, d, h = OBJECT_SIZE
    return sg.Cuboid(scale=[w, d, h],
                     pose=sm.SE3.Trans(OBJECT_XY[0], OBJECT_XY[1], TABLE_TOP_Z + h / 2),
                     color=(0.9, 0.75, 0.2, 1.0))


robot = load_robot(TOOL)
poses = hemisphere_scan_poses()
qs, reached, stats = solve_path(robot, poses, TOOL)
report(robot, Path(__file__).stem, TOOL, qs, reached, stats)
save_joint_angles(qs, "hemisphere_scanner_joint_angles.csv")
viewpoints = [TOOL.front_point(T) for T in reached]   # where the lenses were
animate(robot, qs, TOOL, markers=viewpoints, centre=CENTRE, backend=BACKEND,
        loop=LOOP, extra_shapes=[object_shape()])
