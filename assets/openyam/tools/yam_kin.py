"""Pure-numpy FK/IK for the generated OpenYAM URDF (no ROS, no trimesh). Used by validation and docs.

    from yam_kin import Chain
    ch = Chain("assets/openyam/urdf/openyam.urdf", tip="hand_tcp")
    T = ch.fk([0, 0.55, 0.573, 0.2, 0, 0])          # 4x4 in link0
    q = ch.ik(target_pos, target_R, q0)             # damped least squares, position + orientation
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import numpy as np


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(axis, a):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


class Chain:
    def __init__(self, urdf: str, tip: str = "hand_tcp", base: str | None = None):
        root = ET.parse(urdf).getroot()
        by_child = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            ax = j.find("axis")
            by_child[j.find("child").get("link")] = dict(
                name=j.get("name"), type=j.get("type"), parent=j.find("parent").get("link"),
                xyz=np.array([float(x) for x in o.get("xyz").split()]),
                R=_rpy(*[float(x) for x in o.get("rpy").split()]),
                axis=np.array([float(x) for x in ax.get("xyz").split()]) if ax is not None else None)
        chain = []
        link = tip
        while link in by_child and link != base:
            chain.append(by_child[link])
            link = by_child[link]["parent"]
        self.base = link
        self.joints = list(reversed(chain))
        self.active = [j for j in self.joints if j["type"] in ("revolute", "continuous") and "finger" not in j["name"]]
        self.names = [j["name"] for j in self.active]

    def fk(self, q):
        T = np.eye(4)
        k = 0
        for j in self.joints:
            M = np.eye(4)
            M[:3, :3] = j["R"]
            M[:3, 3] = j["xyz"]
            T = T @ M
            if j in self.active:
                Q = np.eye(4)
                Q[:3, :3] = _axis_angle(j["axis"], q[k])
                T = T @ Q
                k += 1
        return T

    def ik(self, pos, R=None, q0=None, iters=300, w_rot=0.3, lam=1e-3):
        q = np.array(q0 if q0 is not None else np.zeros(len(self.active)), float)
        for _ in range(iters):
            T = self.fk(q)
            e = np.r_[pos - T[:3, 3], np.zeros(3)]
            if R is not None:
                Re = R @ T[:3, :3].T
                ang = math.acos(max(-1.0, min(1.0, (np.trace(Re) - 1) / 2)))
                if ang > 1e-9:
                    w = np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]]) / (2 * math.sin(ang))
                    e[3:] = w * ang * w_rot
            if np.linalg.norm(e) < 1e-6:
                break
            J = np.zeros((6, len(q)))
            for i in range(len(q)):
                dq = q.copy()
                dq[i] += 1e-6
                Td = self.fk(dq)
                J[:3, i] = (Td[:3, 3] - T[:3, 3]) / 1e-6
                dR = Td[:3, :3] @ T[:3, :3].T
                J[3:, i] = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / 2e-6 * w_rot
            if R is None:
                J, e = J[:3], e[:3]
            q += J.T @ np.linalg.solve(J @ J.T + lam * np.eye(len(e)), e)
        return q
