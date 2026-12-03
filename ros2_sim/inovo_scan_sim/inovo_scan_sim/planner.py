"""
Path planning for the Inovo digital twin: tool definitions, table collision
checks, IK along a path, interpolation and comparison metrics.

This is the ROS 2 port of inovo_sim.py from the Python (Robotics Toolbox)
version, using the same rules and numbers so the results are comparable.
"""
import csv
import itertools
import math
import os
import time
from datetime import datetime

import numpy as np

from .description import (SCANNER_MODELS, MOUNT_PLATE_THICKNESS, TABLE_TOP_Z, FLANGE_LINK)
from .kinematics import Chain, make_transform

CLEARANCE = 0.07             # every arm link stays this far above the table
SCANNER_CLEARANCE = 0.02     # scanner housing stays this far above the table
ELBOW_UP = True              # elbow must be above the shoulder
READY_POSE = np.array([0.0, 0.3, 1.2, 0.0, 1.0, 0.0])
MAX_JOINT_SPEED = 0.8        # rad/s
DT = 0.05                    # s per animation frame

ARM_LINKS = [
    "robot/j2_shoulder_output", "robot/j2_prdlink2", "robot/j3_elbow",
    "robot/j4_elbow_output", "robot/j4_forearm", "robot/j4_prdlink1",
    "robot/j5_jlink", "robot/j6_wrist_b", "robot/j6_prd1192", FLANGE_LINK,
]


# --------------------------------------------------------------------------
# Tools
# --------------------------------------------------------------------------
class Tool:
    """End effector. The TCP is the point paths are planned for."""

    def __init__(self, name, tcp_offset=0.0, size=None, mount=0.0, standoff=0.0, weight=0.0):
        self.name = name
        self.flange_to_tcp = make_transform(t=[0, 0, tcp_offset])
        self.tcp_to_flange = np.linalg.inv(self.flange_to_tcp)
        self.size, self.mount, self.standoff, self.weight = size, mount, standoff, weight
        if size is None:
            self.corners = None
        else:
            W, H, D = size
            self.corners = np.array([[sx * W / 2, sy * H / 2, mount + dz]
                                     for sx, sy, dz in itertools.product((-1, 1), (-1, 1), (0, D))])

    @property
    def has_body(self):
        return self.size is not None

    def flange_pose_for(self, T_tcp):
        return T_tcp @ self.tcp_to_flange

    def front_point(self, T_tcp):
        """Lens-face centre for the scanner; the TCP itself for the bare flange."""
        return (T_tcp @ make_transform(t=[0, 0, -self.standoff]))[:3, 3]


def bare_flange():
    return Tool("Bare flange (no scanner)")


def polyga_scanner(model="Compact S1"):
    s = SCANNER_MODELS[model]
    t = MOUNT_PLATE_THICKNESS
    return Tool(f"Polyga {model} scanner", tcp_offset=t + s["depth"] + s["standoff"],
                size=(s["width"], s["height"], s["depth"]), mount=t,
                standoff=s["standoff"], weight=s["weight"])


# --------------------------------------------------------------------------
# Pose helpers (4x4 numpy matrices)
# --------------------------------------------------------------------------
def _pose(x, z, p):
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    return make_transform(np.column_stack((x, y, z)), p)


def look_at_pose(point, target, ref=(1.0, 0.0, 0.0)):
    """TCP at `point`, tool Z axis pointing at `target`; `ref` fixes the roll."""
    p = np.asarray(point, float)
    z = np.asarray(target, float) - p
    z /= np.linalg.norm(z)
    ref = np.asarray(ref, float)
    x = ref - (ref @ z) * z
    if np.linalg.norm(x) < 1e-6:
        alt = np.array([0.0, 1.0, 0.0])
        x = alt - (alt @ z) * z
    return _pose(x, z, p)


def pointing_down_pose(point):
    p = np.asarray(point, float)
    return look_at_pose(p, p - np.array([0.0, 0.0, 1.0]))


def scan_pose(focus, view_dir, roll_ref=(1.0, 0.0, 0.0)):
    """Scanner focus at `focus`, looking along `view_dir`, kept level when looking sideways."""
    z = np.asarray(view_dir, float)
    z /= np.linalg.norm(z)
    up = np.array([0.0, 0.0, 1.0])
    if abs(z @ up) < 0.99:
        x = np.cross(up, z)
    else:
        r = np.asarray(roll_ref, float)
        x = r - (r @ z) * z
    return _pose(x, z, np.asarray(focus, float))


def scanning_down_pose(focus, roll_ref=(1.0, 0.0, 0.0)):
    return scan_pose(focus, (0.0, 0.0, -1.0), roll_ref)


def keep_above_table(points, log=print):
    pts = [np.asarray(p, float) for p in points]
    kept = [p for p in pts if p[2] >= TABLE_TOP_Z + CLEARANCE]
    if len(kept) < len(pts):
        log(f"Removed {len(pts) - len(kept)} points closer than {CLEARANCE} m to the table.")
    return kept


# --------------------------------------------------------------------------
# Planner
# --------------------------------------------------------------------------
class Planner:
    def __init__(self, urdf_xml, tool, log=print):
        self.chain = Chain(urdf_xml, base="world", tip=FLANGE_LINK)
        self.tool = tool
        self.log = log
        self.rng = np.random.default_rng()

    # ---- collision ---------------------------------------------------
    def _arm_samples(self, frames):
        pts = [frames[name][:3, 3] for name in ARM_LINKS]
        return np.array([a + (b - a) * s for a, b in zip(pts[:-1], pts[1:])
                         for s in np.linspace(0.0, 1.0, 6)])

    def _tool_corners(self, frames):
        if not self.tool.has_body:
            return None
        F = frames[FLANGE_LINK]
        return (F[:3, :3] @ self.tool.corners.T).T + F[:3, 3]

    def table_gaps(self, q):
        frames = self.chain.frames(q)
        arm = self._arm_samples(frames)[:, 2].min() - TABLE_TOP_Z
        c = self._tool_corners(frames)
        return arm, (None if c is None else c[:, 2].min() - TABLE_TOP_Z)

    def is_clear(self, q):
        frames = self.chain.frames(q)
        if self._arm_samples(frames)[:, 2].min() < TABLE_TOP_Z + CLEARANCE:
            return False
        c = self._tool_corners(frames)
        if c is not None and c[:, 2].min() < TABLE_TOP_Z + SCANNER_CLEARANCE:
            return False
        if ELBOW_UP and frames["robot/j3_elbow"][2, 3] < frames["robot/j2_shoulder_output"][2, 3]:
            return False
        return True

    # ---- IK ----------------------------------------------------------
    @staticmethod
    def _wrap_near(q, q_ref):
        return q_ref + (q - q_ref + np.pi) % (2 * np.pi) - np.pi

    def _solve_one(self, T_flange, q_prev, tries=40):
        attempts = 1
        q, ok = self.chain.ik(T_flange, q_prev)
        if ok:
            q = self._wrap_near(q, q_prev)
            if self.is_clear(q):
                return q, attempts
        candidates = []
        for k in range(tries):
            attempts += 1
            guess = q_prev + self.rng.normal(0.0, 0.3 + 0.05 * k, self.chain.n)
            q, ok = self.chain.ik(T_flange, guess)
            if ok:
                q = self._wrap_near(q, q_prev)
                if self.is_clear(q):
                    candidates.append(q)
                    if len(candidates) >= 3:
                        break
        if not candidates:
            return None, attempts
        return min(candidates, key=lambda c: np.max(np.abs(c - q_prev))), attempts

    def solve_path(self, tcp_poses, q_start=READY_POSE):
        q_prev = np.array(q_start, float)
        if not self.is_clear(q_prev):
            self.log("Warning: READY_POSE is too close to the table.")
        qs, reached, failed, attempts = [], [], [], 0
        t0 = time.perf_counter()
        for i, T in enumerate(tcp_poses):
            q, n = self._solve_one(self.tool.flange_pose_for(T), q_prev)
            attempts += n
            if q is None:
                failed.append(i)
                continue
            qs.append(q)
            reached.append(T)
            q_prev = q
        ik_time = time.perf_counter() - t0
        self.log(f"IK solved {len(qs)}/{len(tcp_poses)} waypoints in {ik_time:.1f} s")
        if failed:
            self.log(f"Skipped {len(failed)} unreachable/colliding waypoints: {failed}")
        if not qs:
            raise RuntimeError("No waypoints were reachable.")
        stats = dict(planned=len(tcp_poses), reached=len(qs), skipped=len(failed),
                     ik_time_s=ik_time, ik_attempts=attempts)
        return np.array(qs), reached, stats


def densify(qs, q_start=READY_POSE, max_joint_speed=MAX_JOINT_SPEED, dt=DT):
    """Joint-space interpolation limited to max_joint_speed, starting from q_start."""
    path = [np.array(q_start, float)]
    for q in qs:
        q0 = path[-1]
        n = max(1, math.ceil(np.max(np.abs(q - q0)) / (max_joint_speed * dt)))
        for k in range(1, n + 1):
            path.append(q0 + (q - q0) * k / n)
    return np.array(path)


# --------------------------------------------------------------------------
# Results
# --------------------------------------------------------------------------
def report(planner, run_name, qs, reached, stats, results_dir, log=print):
    """Summarise a run and append it to <results_dir>/comparison_results.csv."""
    tool = planner.tool
    traj = densify(qs)
    gaps = [planner.table_gaps(q) for q in traj]
    arm_gap = min(g[0] for g in gaps)
    tool_gap = None if not tool.has_body else min(g[1] for g in gaps)
    too_close = sum(not planner.is_clear(q) for q in traj)

    viewpoints = np.array([tool.front_point(T) for T in reached])
    flange = np.array([planner.chain.fk(q)[:3, 3] for q in qs])

    def path_len(p):
        return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0

    steps = np.degrees(np.abs(np.diff(qs, axis=0))) if len(qs) > 1 else np.zeros(1)
    row = {
        "date_time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "platform": "ROS 2",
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
        "frames_too_close_to_table": too_close,
    }
    log("Run summary:\n" + "\n".join(f"  {k:28s} {v}" for k, v in row.items()))

    os.makedirs(results_dir, exist_ok=True)
    path = os.path.join(results_dir, "comparison_results.csv")
    new = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)
    log(f"Results added to {path}")

    np.savetxt(os.path.join(results_dir, f"{run_name}_joint_angles.csv"), np.degrees(qs),
               delimiter=",", fmt="%.2f", header="j1,j2,j3,j4,j5,j6 (degrees)")
    return row
