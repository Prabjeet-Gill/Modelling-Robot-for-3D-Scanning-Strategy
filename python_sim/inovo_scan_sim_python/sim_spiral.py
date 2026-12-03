"""
Spiral - WITHOUT scanner (bare flange).

The flange follows an Archimedean spiral outwards from the centre, pointing
straight down. Set RISE_PER_TURN above 0 for a cone-shaped spiral.
Compare with sim_spiral_scanner.py.
"""
from pathlib import Path
import numpy as np
from inovo_sim import (bare_flange, load_robot, pointing_down_pose, keep_above_table,
                       solve_path, report, save_joint_angles, animate, TABLE_TOP_Z)

# ---------------- Settings (metres) ----------------
CENTRE_XY = (0.45, 0.0)                # spiral centre, from the robot base
HEIGHT_ABOVE_TABLE = 0.30              # starting flange height above the table
MAX_RADIUS = 0.20                      # outer radius
TURNS = 4
RISE_PER_TURN = 0.0                    # e.g. 0.02 = climb 2 cm per turn
NUM_POINTS = 300
BACKEND = "swift"                      # or "pyplot"
LOOP = False
# ----------------------------------------------------

TOOL = bare_flange()
CENTRE = np.array([CENTRE_XY[0], CENTRE_XY[1], TABLE_TOP_Z + HEIGHT_ABOVE_TABLE])

def spiral_points():
    theta = np.linspace(0, 2 * np.pi * TURNS, NUM_POINTS)
    r = MAX_RADIUS * theta / theta[-1]
    z = RISE_PER_TURN * theta / (2 * np.pi)
    return [CENTRE + np.array([ri * np.cos(t), ri * np.sin(t), zi])
            for ri, t, zi in zip(r, theta, z)]


robot = load_robot(TOOL)
points = keep_above_table(spiral_points())
poses = [pointing_down_pose(p) for p in points]
qs, reached, stats = solve_path(robot, poses, TOOL)
report(robot, Path(__file__).stem, TOOL, qs, reached, stats)
save_joint_angles(qs, "spiral_joint_angles.csv")
animate(robot, qs, TOOL, markers=[T.t for T in reached], centre=CENTRE,
        backend=BACKEND, loop=LOOP)
