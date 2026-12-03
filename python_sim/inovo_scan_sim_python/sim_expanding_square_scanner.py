"""
Expanding square - WITH the Polyga scanner.

The scanner traces a square spiral that grows outwards from the centre (each
pair of sides gets one step longer), looking straight down at the table from
its working distance. Compare with sim_expanding_square.py.
"""
from pathlib import Path
import numpy as np
from inovo_sim import (polyga_scanner, load_robot, scanning_down_pose, solve_path,
                       report, save_joint_angles, animate, TABLE_TOP_Z)

# ---------------- Settings (metres) ----------------
CENTRE_XY = (0.45, 0.0)                # where the square starts, from the base
FOCUS_HEIGHT = 0.0                     # height of the scanned surface above the
                                       # table top (0 = flat sample on the table)
SCANNER_MODEL = "Compact S1"           # see SCANNER_MODELS in inovo_sim.py
STEP = 0.03                            # how much longer each pair of sides gets
NUM_SIDES = 14                         # total straight segments
POINT_SPACING = 0.01                   # distance between waypoints along a side
BACKEND = "swift"                      # or "pyplot"
LOOP = False
# ----------------------------------------------------

TOOL = polyga_scanner(SCANNER_MODEL)
CENTRE = np.array([CENTRE_XY[0], CENTRE_XY[1], TABLE_TOP_Z + FOCUS_HEIGHT])

def expanding_square_points():
    directions = [(1, 0), (0, 1), (-1, 0), (0, -1)]   # +X, +Y, -X, -Y
    p = CENTRE.copy()
    pts = [p.copy()]
    for n in range(1, NUM_SIDES + 1):
        length = ((n + 1) // 2) * STEP                # 1,1,2,2,3,3... steps
        d = np.array([*directions[(n - 1) % 4], 0.0])
        k = max(1, int(round(length / POINT_SPACING)))
        for i in range(1, k + 1):
            pts.append(p + d * length * i / k)
        p = p + d * length
    return pts


robot = load_robot(TOOL)
points = expanding_square_points()                   # scan focus points
poses = [scanning_down_pose(p) for p in points]
qs, reached, stats = solve_path(robot, poses, TOOL)
report(robot, Path(__file__).stem, TOOL, qs, reached, stats)
save_joint_angles(qs, "expanding_square_scanner_joint_angles.csv")
animate(robot, qs, TOOL, markers=[T.t for T in reached], centre=CENTRE,
        backend=BACKEND, loop=LOOP)
