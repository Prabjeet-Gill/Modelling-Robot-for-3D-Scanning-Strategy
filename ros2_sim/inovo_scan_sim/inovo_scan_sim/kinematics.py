"""
Forward and inverse kinematics read straight from the URDF (numpy only,
no MoveIt or extra installs needed).
"""
import xml.etree.ElementTree as ET

import numpy as np


# --------------------------------------------------------------------------
# Rotation helpers
# --------------------------------------------------------------------------
def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle_matrix(axis, angle):
    k = np.asarray(axis, float)
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


def rotation_log(R):
    """Rotation vector (axis * angle) of a rotation matrix."""
    c = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    th = np.arccos(c)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if th < 1e-9:
        return 0.5 * v
    if th > np.pi - 1e-6:
        A = (R + np.eye(3)) / 2
        i = int(np.argmax(np.diag(A)))
        axis = A[:, i] / np.sqrt(max(A[i, i], 1e-12))
        return th * axis
    return th / (2 * np.sin(th)) * v


def make_transform(R=None, t=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if t is not None:
        T[:3, 3] = t
    return T


# --------------------------------------------------------------------------
# Serial chain from URDF
# --------------------------------------------------------------------------
class Chain:
    """Kinematic chain from `base` link to `tip` link of a URDF."""

    def __init__(self, urdf_xml, base="world", tip="robot"):
        root = ET.fromstring(urdf_xml.encode() if isinstance(urdf_xml, str) else urdf_xml)
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
        chain, link = [], tip
        while link != base:
            j = by_child[link]
            chain.append(j)
            link = j.find("parent").get("link")
        chain.reverse()

        self.elements = []        # (origin 4x4, axis or None, child link name)
        self.joint_names = []
        for j in chain:
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            T = make_transform(rpy_matrix(*rpy), xyz)
            axis = None
            if j.get("type") in ("revolute", "continuous"):
                a = j.find("axis")
                axis = np.array([float(v) for v in (a.get("xyz") if a is not None else "1 0 0").split()])
                self.joint_names.append(j.get("name"))
            self.elements.append((T, axis, j.find("child").get("link")))
        self.n = len(self.joint_names)
        self.link_names = [e[2] for e in self.elements]

    def frames(self, q):
        """World pose (4x4) of every link in the chain, keyed by link name."""
        M = np.eye(4)
        out, i = {}, 0
        for T, axis, child in self.elements:
            M = M @ T
            if axis is not None:
                M = M @ make_transform(axis_angle_matrix(axis, q[i]))
                i += 1
            out[child] = M.copy()
        return out

    def fk(self, q):
        """World pose (4x4) of the tip link."""
        M = np.eye(4)
        i = 0
        for T, axis, _ in self.elements:
            M = M @ T
            if axis is not None:
                M = M @ make_transform(axis_angle_matrix(axis, q[i]))
                i += 1
        return M

    def fk_and_jacobian(self, q):
        M = np.eye(4)
        zs, ps, i = [], [], 0
        for T, axis, _ in self.elements:
            M = M @ T
            if axis is not None:
                zs.append(M[:3, :3] @ axis)
                ps.append(M[:3, 3].copy())
                M = M @ make_transform(axis_angle_matrix(axis, q[i]))
                i += 1
        pe = M[:3, 3]
        J = np.zeros((6, self.n))
        for k, (z, p) in enumerate(zip(zs, ps)):
            J[:3, k] = np.cross(z, pe - p)
            J[3:, k] = z
        return M, J

    def ik(self, T_target, q0, iters=200, tol_pos=1e-5, tol_rot=1e-4, damping=0.02):
        """
        Damped least-squares IK for a 4x4 target pose of the tip link.
        Returns (q, success).
        """
        q = np.array(q0, float)
        lam2 = damping ** 2
        for _ in range(iters):
            M, J = self.fk_and_jacobian(q)
            e_p = T_target[:3, 3] - M[:3, 3]
            e_r = rotation_log(T_target[:3, :3] @ M[:3, :3].T)
            if np.linalg.norm(e_p) < tol_pos and np.linalg.norm(e_r) < tol_rot:
                return q, True
            e = np.r_[e_p, e_r]
            dq = J.T @ np.linalg.solve(J @ J.T + lam2 * np.eye(6), e)
            step = np.max(np.abs(dq))
            if step > 0.3:          # limit the step size for stability
                dq *= 0.3 / step
            q += dq
        return q, False
