"""
The three scan paths, each with a bare-flange and a scanner version.

Each builder returns a dict:
  poses   : list of 4x4 TCP poses to plan for
  centre  : the red centre point (x, y, z)
  object  : (centre xyz, size xyz) of the object on the table, or None
"""
import numpy as np

from .description import TABLE_TOP_Z
from .planner import (look_at_pose, pointing_down_pose, scan_pose, scanning_down_pose,
                      keep_above_table)

# Default settings - the same numbers as the Python version.
# Override any of them in config/scan_paths.yaml.
DEFAULTS = {
    "hemisphere": {
        "object_xy": [0.50, 0.0],
        "object_size": [0.10, 0.10, 0.20],
        "look_at_height": 0.10,          # aim/focus point above the table
        "radius": 0.20,                  # bare flange only: distance to aim point
        "elevations": [10.0, 30.0, 50.0, 70.0],
        "az_start": -90.0,
        "az_end": 90.0,
        "points_per_ring": 19,
        "include_top": True,
    },
    "square": {
        "centre_xy": [0.45, 0.0],
        "height_above_table": 0.30,      # bare flange only
        "focus_height": 0.0,             # scanner only: scanned surface height
        "step": 0.03,
        "num_sides": 14,
        "point_spacing": 0.01,
    },
    "spiral": {
        "centre_xy": [0.45, 0.0],
        "height_above_table": 0.30,      # bare flange only
        "focus_height": 0.0,             # scanner only
        "max_radius": 0.20,
        "turns": 4.0,
        "rise_per_turn": 0.0,
        "num_points": 300,
    },
}


def hemisphere(p, with_scanner, log=print):
    c = np.array([p["object_xy"][0], p["object_xy"][1], TABLE_TOP_Z + p["look_at_height"]])
    dirs = []
    for k, elev in enumerate(p["elevations"]):
        az = np.linspace(p["az_start"], p["az_end"], int(p["points_per_ring"]))
        if k % 2:
            az = az[::-1]
        e = np.radians(elev)
        for a in np.radians(az):
            dirs.append(np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)]))

    if with_scanner:
        poses = [scan_pose(c, -d) for d in dirs]
        if p["include_top"]:
            roll = poses[-1][:3, 0] if poses else (1, 0, 0)
            poses.append(scan_pose(c, (0, 0, -1), roll_ref=roll))
    else:
        pts = [c + p["radius"] * d for d in dirs]
        if p["include_top"]:
            pts.append(c + np.array([0, 0, p["radius"]]))
        poses = [look_at_pose(pt, c) for pt in keep_above_table(pts, log)]

    size = np.array(p["object_size"], float)
    obj_centre = np.array([p["object_xy"][0], p["object_xy"][1], TABLE_TOP_Z + size[2] / 2])
    return dict(poses=poses, centre=c, object=(obj_centre, size))


def _square_points(centre, step, num_sides, spacing):
    directions = [(1, 0), (0, 1), (-1, 0), (0, -1)]
    pt = centre.copy()
    pts = [pt.copy()]
    for n in range(1, int(num_sides) + 1):
        length = ((n + 1) // 2) * step
        d = np.array([*directions[(n - 1) % 4], 0.0])
        k = max(1, int(round(length / spacing)))
        for i in range(1, k + 1):
            pts.append(pt + d * length * i / k)
        pt = pt + d * length
    return pts


def square(p, with_scanner, log=print):
    h = p["focus_height"] if with_scanner else p["height_above_table"]
    c = np.array([p["centre_xy"][0], p["centre_xy"][1], TABLE_TOP_Z + h])
    pts = _square_points(c, p["step"], p["num_sides"], p["point_spacing"])
    if with_scanner:
        poses = [scanning_down_pose(pt) for pt in pts]
    else:
        poses = [pointing_down_pose(pt) for pt in keep_above_table(pts, log)]
    return dict(poses=poses, centre=c, object=None)


def spiral(p, with_scanner, log=print):
    h = p["focus_height"] if with_scanner else p["height_above_table"]
    c = np.array([p["centre_xy"][0], p["centre_xy"][1], TABLE_TOP_Z + h])
    theta = np.linspace(0, 2 * np.pi * p["turns"], int(p["num_points"]))
    r = p["max_radius"] * theta / theta[-1]
    z = p["rise_per_turn"] * theta / (2 * np.pi)
    pts = [c + np.array([ri * np.cos(t), ri * np.sin(t), zi]) for ri, t, zi in zip(r, theta, z)]
    if with_scanner:
        poses = [scanning_down_pose(pt) for pt in pts]
    else:
        poses = [pointing_down_pose(pt) for pt in keep_above_table(pts, log)]
    return dict(poses=poses, centre=c, object=None)


BUILDERS = {"hemisphere": hemisphere, "square": square, "spiral": spiral}
