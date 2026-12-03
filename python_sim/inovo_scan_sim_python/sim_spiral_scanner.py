"""
Spiral - WITH the Polyga scanner.

The scanner follows an Archimedean spiral outwards from the centre, looking
straight down at the table from its working distance. Set RISE_PER_TURN
above 0 for a cone-shaped spiral. Compare with sim_spiral.py.
"""
from pathlib import Path
import numpy as np
from inovo_sim import (polyga_scanner, load_robot, scanning_down_pose, solve_path,
                       report, save_joint_angles, animate, TABLE_TOP_Z)

# ---------------- Settings (metres) ----------------
CENTRE_XY = (0.45, 0.0)                # spiral centre, from the robot base
FOCUS_HEIGHT = 0.0                     # height of the scanned surface above the
                                       # table top (0 = flat sample on the table)
SCANNER_MODEL = "Compact S1"           # see SCANNER_MODELS in inovo_sim.py
MAX_RADIUS = 0.20                      # outer radius
TURNS = 4
RISE_PER_TURN = 0.0                    # e.g. 0.02 = climb 2 cm per turn
NUM_POINTS = 300
BACKEND = "swift"                      # or "pyplot"
LOOP = False
# ----------------------------------------------------

TOOL = polyga_scanner(SCANNER_MODEL)
CENTRE = np.array([CENTRE_XY[0], CENTRE_XY[1], TABLE_TOP_Z + FOCUS_HEIGHT])

def spiral_points():
    theta = np.linspace(0, 2 * np.pi * TURNS, NUM_POINTS)
    r = MAX_RADIUS * theta / theta[-1]
    z = RISE_PER_TURN * theta / (2 * np.pi)
    return [CENTRE + np.array([ri * np.cos(t), ri * np.sin(t), zi])
            for ri, t, zi in zip(r, theta, z)]


robot = load_robot(TOOL)
points = spiral_points()                             # scan focus points
poses = [scanning_down_pose(p) for p in points]
qs, reached, stats = solve_path(robot, poses, TOOL)
report(robot, Path(__file__).stem, TOOL, qs, reached, stats)
save_joint_angles(qs, "spiral_scanner_joint_angles.csv")
animate(robot, qs, TOOL, markers=[T.t for T in reached], centre=CENTRE,
        backend=BACKEND, loop=LOOP)
