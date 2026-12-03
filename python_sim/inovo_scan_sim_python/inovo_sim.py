"""
Shared helpers for the Inovo 990 mm simulations (digital twin).

Keep this file in the same folder as the movement scripts. You don't run
this file directly.

Two tool set-ups are available so the results can be compared:
  * bare_flange()     - no end effector; paths are planned for the flange
  * polyga_scanner()  - Polyga Compact scanner on the flange; paths are planned
                        for the scanner's focus point at its working distance

Every run appends its results to comparison_results.csv.
"""
import csv
import itertools
import math
import time
import warnings
from datetime import datetime
from pathlib import Path

import numpy as np
import roboticstoolbox as rtb
import spatialmath as sm
from xacrodoc import packages

warnings.filterwarnings("ignore", category=DeprecationWarning)

HERE = Path(__file__).parent
RESULTS_FILE = HERE / "comparison_results.csv"

# --------------------------------------------------------------------------
# Scanner (metres / kg). Values from Polyga's published spec sheets.
#   width  = long side, across the two cameras (along the flange X axis)
#   height = thin side (along the flange Y axis)
#   depth  = front-to-back, from the mounting face to the lenses (flange Z)
#   standoff = clearance distance from the lenses to the scan focus point
# --------------------------------------------------------------------------
SCANNER_MODELS = {
    "Compact S1":   dict(width=0.270, height=0.058, depth=0.158, standoff=0.220, weight=2.0),
    "Compact L6":   dict(width=0.400, height=0.055, depth=0.129, standoff=0.680, weight=2.0),
    "Compact C210": dict(width=0.190, height=0.049, depth=0.146, standoff=0.164, weight=1.7),
    "Compact C506": dict(width=0.170, height=0.049, depth=0.136, standoff=0.087, weight=1.52),
    "Compact C504": dict(width=0.178, height=0.049, depth=0.152, standoff=0.0515, weight=1.77),
}
SCANNER_MODEL = "Compact S1"
MOUNT_PLATE_THICKNESS = 0.010   # adapter plate between flange and scanner
SCANNER_CLEARANCE = 0.02        # keep the scanner housing this far above the table
SHOW_SCAN_BEAM = True           # draw a line from the scanner to its focus point

# --------------------------------------------------------------------------
# Table (metres). The robot base is bolted to the table top at (0, 0, 0).
# --------------------------------------------------------------------------
TABLE_TOP_Z = 0.0            # height of the table surface
TABLE_SIZE = (1.6, 1.2)      # length (X) x width (Y)
TABLE_CENTRE_XY = (0.35, 0.0)  # table centre, offset so most of it is in front
TABLE_THICKNESS = 0.04
TABLE_LEG_HEIGHT = 0.70
CLEARANCE = 0.07             # keep every arm link at least this far above the table
                             # (about the radius of the arm's thickest links)
ELBOW_UP = True              # only accept poses with the elbow above the shoulder

# Links from the shoulder outwards, in order. The segments between them are
# checked against the table (the base and shoulder are fixed, so skipped).
ARM_LINKS = [
    "robot/j2_shoulder_output", "robot/j2_prdlink2", "robot/j3_elbow",
    "robot/j4_elbow_output", "robot/j4_forearm", "robot/j4_prdlink1",
    "robot/j5_jlink", "robot/j6_wrist_b", "robot/j6_prd1192", "robot",
]

# A comfortable "ready" pose (radians) used to seed the first IK solve:
# elbow up, wrist bent down towards the work area in front of the robot (+X).
READY_POSE = np.array([0.0, 0.3, 1.2, 0.0, 1.0, 0.0])

MAX_JOINT_SPEED = 0.8   # rad/s, used for the animation and timing
DT = 0.05               # s, animation time step


# --------------------------------------------------------------------------
# Tools (what is on the end of the robot)
# --------------------------------------------------------------------------
class Tool:
    """
    The end effector. The TCP (tool centre point) is the point paths are
    planned for: the flange itself for the bare robot, or the scanner's focus
    point when the scanner is fitted.
    """

    def __init__(self, name, flange_to_tcp=None, size=None, mount=0.0,
                 standoff=0.0, weight=0.0):
        self.name = name
        self.flange_to_tcp = sm.SE3() if flange_to_tcp is None else flange_to_tcp
        self.size = size              # (width, height, depth) of the housing, or None
        self.mount = mount
        self.standoff = standoff
        self.weight = weight
        if size is None:
            self.corners = None
        else:
            W, H, D = size
            self.corners = np.array([[sx * W / 2, sy * H / 2, mount + dz]
                                     for sx, sy, dz in itertools.product((-1, 1), (-1, 1), (0, D))])

    @property
    def has_body(self):
        return self.size is not None

    def flange_pose_for(self, tcp_pose):
        """Where the flange must be for the TCP to be at tcp_pose."""
        return tcp_pose * self.flange_to_tcp.inv()

    def front_point(self, tcp_pose):
        """Centre of the scanner's lens face (= the TCP for the bare flange)."""
        return (tcp_pose * sm.SE3.Tz(-self.standoff)).t


def bare_flange():
    """No end effector: the path is planned for the robot flange."""
    return Tool("Bare flange (no scanner)")


def polyga_scanner(model=SCANNER_MODEL):
    """Polyga scanner bolted in line with the flange, looking along flange Z."""
    s = SCANNER_MODELS[model]
    t = MOUNT_PLATE_THICKNESS
    return Tool(f"Polyga {model} scanner",
                flange_to_tcp=sm.SE3.Tz(t + s["depth"] + s["standoff"]),
                size=(s["width"], s["height"], s["depth"]), mount=t,
                standoff=s["standoff"], weight=s["weight"])


# --------------------------------------------------------------------------
# Robot
# --------------------------------------------------------------------------
def load_robot(tool):
    """Load the Inovo URDF with its meshes."""
    packages.update_package_cache({"inovo_description": str(HERE)})
    robot = rtb.Robot.URDF(str(HERE / "inovo_990mm_fixed.urdf"))
    extra = (f" (working distance {tool.standoff * 1000:.0f} mm, {tool.weight} kg)"
             if tool.has_body else "")
    print(f"Loaded {robot.name}: {robot.n} joints | tool: {tool.name}{extra}")
    return robot


# --------------------------------------------------------------------------
# Pose helpers
# --------------------------------------------------------------------------
def look_at_pose(point, target, ref=(1.0, 0.0, 0.0)):
    """
    TCP at `point`, with the tool Z axis pointing at `target`. `ref` fixes the
    roll so the tool doesn't spin between neighbouring waypoints.
    """
    p = np.asarray(point, float)
    z = np.asarray(target, float) - p
    z /= np.linalg.norm(z)
    ref = np.asarray(ref, float)
    x = ref - np.dot(ref, z) * z
    if np.linalg.norm(x) < 1e-6:  # ref parallel to view direction: pick another
        alt = np.array([0.0, 1.0, 0.0])
        x = alt - np.dot(alt, z) * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return sm.SE3.Rt(np.column_stack((x, y, z)), p)


def pointing_down_pose(point):
    """TCP at `point`, tool pointing straight down (-Z)."""
    p = np.asarray(point, float)
    return look_at_pose(p, p - np.array([0.0, 0.0, 1.0]))


def scan_pose(focus, view_dir, roll_ref=(1.0, 0.0, 0.0)):
    """
    Scanner focus (TCP) at `focus`, looking along `view_dir`.
    The scanner is kept level (cameras side by side horizontally) when looking
    sideways. When looking straight down, roll_ref sets the long side's direction.
    """
    z = np.asarray(view_dir, float)
    z /= np.linalg.norm(z)
    up = np.array([0.0, 0.0, 1.0])
    if abs(z @ up) < 0.99:
        x = np.cross(up, z)
    else:
        r = np.asarray(roll_ref, float)
        x = r - (r @ z) * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return sm.SE3.Rt(np.column_stack((x, y, z)), np.asarray(focus, float))


def scanning_down_pose(focus, roll_ref=(1.0, 0.0, 0.0)):
    """Scanner directly above `focus`, looking straight down at it."""
    return scan_pose(focus, (0.0, 0.0, -1.0), roll_ref)


def keep_above_table(points, label="waypoints"):
    """Drop TCP points closer than CLEARANCE to the table (bare-flange paths)."""
    points = [np.asarray(p, float) for p in points]
    min_z = TABLE_TOP_Z + CLEARANCE
    kept = [p for p in points if p[2] >= min_z]
    dropped = len(points) - len(kept)
    if dropped:
        print(f"Removed {dropped} {label} closer than {CLEARANCE} m to the table.")
    if not kept:
        raise RuntimeError("Every point is too close to the table - raise the path.")
    return kept


# --------------------------------------------------------------------------
# Table collision check (arm + tool)
# --------------------------------------------------------------------------
def link_positions(robot, q, names=None):
    """World position of each named link frame for joint angles q."""
    names = ARM_LINKS if names is None else names
    return {name: robot.fkine(q, end=name).t for name in names}


def _arm_samples(robot, q):
    """Points along every arm link (shoulder outwards)."""
    pos = link_positions(robot, q)
    pts = [pos[name] for name in ARM_LINKS]
    samples = [a + (b - a) * s for a, b in zip(pts[:-1], pts[1:])
               for s in np.linspace(0.0, 1.0, 6)]
    return pos, np.array(samples)


def _tool_corners(robot, q, tool):
    if not tool.has_body:
        return None
    F = robot.fkine(q).A
    return (F[:3, :3] @ tool.corners.T).T + F[:3, 3]


def table_gaps(robot, q, tool):
    """(lowest arm point, lowest tool corner or None) above the table, metres."""
    _, samples = _arm_samples(robot, q)
    corners = _tool_corners(robot, q, tool)
    arm_gap = samples[:, 2].min() - TABLE_TOP_Z
    tool_gap = None if corners is None else corners[:, 2].min() - TABLE_TOP_Z
    return arm_gap, tool_gap


def is_clear_of_table(robot, q, tool):
    """
    True if every arm link stays CLEARANCE above the table, the tool housing
    (if any) stays SCANNER_CLEARANCE above it, and (if ELBOW_UP) the elbow is
    above the shoulder.
    """
    pos, samples = _arm_samples(robot, q)
    if samples[:, 2].min() < TABLE_TOP_Z + CLEARANCE:
        return False
    corners = _tool_corners(robot, q, tool)
    if corners is not None and corners[:, 2].min() < TABLE_TOP_Z + SCANNER_CLEARANCE:
        return False
    if ELBOW_UP and pos["robot/j3_elbow"][2] < pos["robot/j2_shoulder_output"][2]:
        return False
    return True


# --------------------------------------------------------------------------
# Inverse kinematics along a path
# --------------------------------------------------------------------------
def _wrap_near(q, q_ref):
    """Shift each joint by ±2π so it is as close as possible to q_ref."""
    return q_ref + (q - q_ref + np.pi) % (2 * np.pi) - np.pi


def _solve_one(robot, T_flange, q_prev, tool, tries=40, rng=np.random.default_rng()):
    """
    IK for one flange pose that keeps the arm and tool clear of the table.
    Tries the previous joint angles first; if that answer hits the table (or
    fails), retries from nearby guesses and keeps the valid answer closest to
    the previous pose. Returns (q or None, number of IK attempts).
    """
    attempts = 1
    sol = robot.ikine_LM(T_flange, q0=q_prev, ilimit=100, slimit=1, joint_limits=False)
    if sol.success:
        q = _wrap_near(np.asarray(sol.q), q_prev)
        if is_clear_of_table(robot, q, tool):
            return q, attempts

    candidates = []
    for k in range(tries):
        attempts += 1
        guess = q_prev + rng.normal(0.0, 0.3 + 0.05 * k, robot.n)
        sol = robot.ikine_LM(T_flange, q0=guess, ilimit=100, slimit=1, joint_limits=False)
        if sol.success:
            q = _wrap_near(np.asarray(sol.q), q_prev)
            if is_clear_of_table(robot, q, tool):
                candidates.append(q)
                if len(candidates) >= 3:
                    break
    if not candidates:
        return None, attempts
    return min(candidates, key=lambda q: np.max(np.abs(q - q_prev))), attempts


def solve_path(robot, tcp_poses, tool, q_start=READY_POSE):
    """
    Solve IK for every TCP pose in order, seeding each solve with the previous
    answer so the arm moves smoothly, and rejecting answers that would put the
    arm or tool into the table.
    Returns (joint angles, TCP poses reached, stats dict).
    """
    q_prev = np.array(q_start, float)
    if not is_clear_of_table(robot, q_prev, tool):
        heights = {k: round(float(v[2]), 3) for k, v in link_positions(robot, q_prev).items()}
        print("Warning: READY_POSE itself is too close to the table. Link heights:", heights)

    qs, reached, failed = [], [], []
    attempts = 0
    t0 = time.perf_counter()
    for i, T in enumerate(tcp_poses):
        q, n = _solve_one(robot, tool.flange_pose_for(T), q_prev, tool)
        attempts += n
        if q is None:
            failed.append(i)
            continue
        qs.append(q)
        reached.append(T)
        q_prev = q
    ik_time = time.perf_counter() - t0

    print(f"IK solved {len(qs)}/{len(tcp_poses)} waypoints in {ik_time:.1f} s "
          f"(arm{' and scanner' if tool.has_body else ''} clear of the table)")
    if failed:
        print(f"  Skipped {len(failed)} waypoints that are unreachable or would "
              f"hit the table: {failed}")
    if not qs:
        raise RuntimeError("No waypoints were reachable - move the path closer "
                           "to the robot or higher above the table.")
    stats = dict(planned=len(tcp_poses), reached=len(qs), skipped=len(failed),
                 ik_time_s=ik_time, ik_attempts=attempts)
    return np.array(qs), reached, stats


def densify(qs, q_start=READY_POSE, max_joint_speed=MAX_JOINT_SPEED, dt=DT):
    """
    Interpolate between waypoints in joint space so no joint moves faster
    than max_joint_speed (rad/s). Starts from q_start so the robot first
    moves from its ready pose to the start of the path.
    """
    path = [np.array(q_start, float)]
    for q in qs:
        q0 = path[-1]
        jump = np.max(np.abs(q - q0))
        n = max(1, math.ceil(jump / (max_joint_speed * dt)))
        for k in range(1, n + 1):
            path.append(q0 + (q - q0) * k / n)
    return np.array(path)


# --------------------------------------------------------------------------
# Results for the comparison
# --------------------------------------------------------------------------
def save_joint_angles(qs, filename):
    """Save waypoint joint angles in degrees, one row per waypoint."""
    out = HERE / filename
    np.savetxt(out, np.degrees(qs), delimiter=",", fmt="%.2f",
               header="j1,j2,j3,j4,j5,j6 (degrees)")
    print(f"Joint angles saved to {out.name}")


def report(robot, run_name, tool, qs, reached, stats):
    """
    Print a summary of the run and append it to comparison_results.csv, so the
    with-scanner and without-scanner versions can be compared side by side.
    """
    traj = densify(qs)
    gaps = [table_gaps(robot, q, tool) for q in traj]
    arm_gap = min(g[0] for g in gaps)
    tool_gap = None if not tool.has_body else min(g[1] for g in gaps)
    collisions = sum(not is_clear_of_table(robot, q, tool) for q in traj)

    viewpoints = np.array([tool.front_point(T) for T in reached])
    flange = np.array([robot.fkine(q).t for q in qs])
    path_len = lambda p: float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0
    steps = np.degrees(np.abs(np.diff(qs, axis=0))) if len(qs) > 1 else np.zeros((1, robot.n))

    row = {
        "date_time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "run": run_name,
        "tool": tool.name,
        "waypoints_planned": stats["planned"],
        "waypoints_reached": stats["reached"],
        "waypoints_skipped": stats["skipped"],
        "reach_rate_%": round(100 * stats["reached"] / stats["planned"], 1),
        "ik_time_s": round(stats["ik_time_s"], 2),
        "ik_attempts": stats["ik_attempts"],
        "motion_time_s": round(len(traj) * DT, 1),
        "total_joint_travel_deg": round(float(np.degrees(np.abs(np.diff(traj, axis=0)).sum())), 1),
        "max_joint_step_deg": round(float(steps.max()), 1),
        "viewpoint_path_length_m": round(path_len(viewpoints), 3),
        "flange_path_length_m": round(path_len(flange), 3),
        "min_arm_gap_to_table_mm": round(arm_gap * 1000, 1),
        "min_tool_gap_to_table_mm": "" if tool_gap is None else round(tool_gap * 1000, 1),
        "frames_too_close_to_table": collisions,
    }

    print("\n---- Run summary ------------------------------------")
    for k, v in row.items():
        print(f"  {k:28s} {v}")
    print("-----------------------------------------------------\n")

    new_file = not RESULTS_FILE.exists()
    with open(RESULTS_FILE, "a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(row))
        if new_file:
            writer.writeheader()
        writer.writerow(row)
    print(f"Results added to {RESULTS_FILE.name}")
    return row


# --------------------------------------------------------------------------
# 3D display
# --------------------------------------------------------------------------
def add_table(env):
    """Draw the table top and four legs in the Swift scene."""
    import spatialgeometry as sg

    wood = (0.55, 0.40, 0.25, 1.0)
    metal = (0.35, 0.35, 0.38, 1.0)
    L, W = TABLE_SIZE
    cx, cy = TABLE_CENTRE_XY
    top_z = TABLE_TOP_Z - TABLE_THICKNESS / 2
    env.add(sg.Cuboid(scale=[L, W, TABLE_THICKNESS],
                      pose=sm.SE3.Trans(cx, cy, top_z), color=wood))
    leg = 0.05
    leg_z = TABLE_TOP_Z - TABLE_THICKNESS - TABLE_LEG_HEIGHT / 2
    for sx in (-1, 1):
        for sy in (-1, 1):
            x = cx + sx * (L / 2 - leg)
            y = cy + sy * (W / 2 - leg)
            env.add(sg.Cuboid(scale=[leg, leg, TABLE_LEG_HEIGHT],
                              pose=sm.SE3.Trans(x, y, leg_z), color=metal))


def make_tool_parts(tool):
    """
    Shapes for the tool, each with its pose relative to the flange.
    Scanner: adapter plate, housing, two camera lenses, a projector and
    (optionally) a beam to the focus point. Bare flange: nothing.
    """
    if not tool.has_body:
        return []
    import spatialgeometry as sg

    W, H, D = tool.size
    S, t = tool.standoff, tool.mount
    front = t + D
    parts = [
        (sg.Cuboid(scale=[0.09, 0.09, t], color=(0.6, 0.6, 0.62, 1.0)), sm.SE3.Tz(t / 2)),
        (sg.Cuboid(scale=[W, H, D], color=(0.12, 0.12, 0.14, 1.0)), sm.SE3.Tz(t + D / 2)),
    ]
    lens_r = min(0.014, H * 0.3)
    for x in (-0.38 * W, 0.38 * W):    # cameras near each end
        parts.append((sg.Cylinder(radius=lens_r, length=0.008, color=(0.1, 0.3, 0.6, 1.0)),
                      sm.SE3.Trans(x, 0, front + 0.004)))
    parts.append((sg.Cylinder(radius=lens_r * 1.2, length=0.008, color=(0.9, 0.9, 0.95, 1.0)),
                  sm.SE3.Tz(front + 0.004)))   # projector
    if SHOW_SCAN_BEAM:
        parts.append((sg.Cylinder(radius=0.002, length=S, color=(0.2, 1.0, 0.3, 0.6)),
                      sm.SE3.Tz(front + S / 2)))
    return parts


def animate(robot, qs, tool, markers=(), centre=None, backend="swift",
            loop=False, extra_shapes=()):
    """
    Animate the robot (and tool) through the waypoint joint angles `qs`.
    backend="swift"  -> 3D meshes in your web browser, with the tool, table
                        and waypoint markers
    backend="pyplot" -> simple stick-figure matplotlib window (no table or tool)
    extra_shapes     -> spatialgeometry shapes to show in the Swift scene
    """
    traj = densify(qs)
    print(f"Animating {len(traj)} frames ({len(traj) * DT:.0f} s)...")

    if backend == "pyplot":
        robot.plot(traj, backend="pyplot", dt=DT, loop=loop)
        return

    import swift
    import spatialgeometry as sg

    env = swift.Swift()
    env.launch(realtime=True)
    robot.q = traj[0]
    env.add(robot)
    add_table(env)
    for shape in extra_shapes:          # e.g. an object sitting on the table
        env.add(shape)

    tool_parts = make_tool_parts(tool)
    for shape, _ in tool_parts:
        env.add(shape)

    def move_tool(q):
        if not tool_parts:
            return
        flange = robot.fkine(q)
        for shape, offset in tool_parts:
            shape.T = (flange * offset).A

    move_tool(traj[0])

    # Small blue spheres at (up to ~120 of) the markers, red one at the centre
    markers = np.asarray(markers)
    if len(markers):
        step = max(1, len(markers) // 120)
        for p in markers[::step]:
            env.add(sg.Sphere(radius=0.006, pose=sm.SE3.Trans(p), color=(0.2, 0.5, 1.0, 1.0)))
    if centre is not None:
        env.add(sg.Sphere(radius=0.015, pose=sm.SE3.Trans(centre), color=(1.0, 0.2, 0.2, 1.0)))

    while True:
        for q in traj:
            robot.q = q
            move_tool(q)
            env.step(DT)
        if not loop:
            break
        traj = traj[::-1]  # play back the other way for a smooth loop

    print("Done - close the browser tab or press Ctrl+C here to finish.")
    env.hold()
