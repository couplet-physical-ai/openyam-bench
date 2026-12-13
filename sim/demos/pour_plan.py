"""Pour task geometry + motion plan, numpy only (uses openyam_bench.control, the API's motion code).

World = bench frame (CONTRACT): Z up, robot faces +X, table top z = 0.75, arm bases at y = +-0.30, z = 0.90.
Right arm grasps the glass pitcher by its handle and pours; left arm grasps the tumbler and holds it under the spout.

Grasps (hand frame: +Z approach, +Y finger travel, TCP 0.13 m out on +Z between the fingertips):
  * pitcher: hand approaches the handle horizontally along world +X (from the robot side), the inner finger passes
    through the handle loop; fingers squeeze the vertical bar across its 12 mm thickness (pitcher-local X).
    Pouring = rolling the pitcher about the approach axis (wrist roll), pivoting about the spout lip.
  * tumbler: same approach direction, fingers squeeze the tumbler body across its diameter at mid-height.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, field

import numpy as np

from openyam_bench.control.kinematics import Chain
from openyam_bench.geometry import Pose

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
URDF = os.path.join(REPO, "openyam_bench", "models", "openyam_arm_kinematic.urdf")          # proxy kinematics
URDF_BIMANUAL = os.path.join(REPO, "assets", "openyam", "urdf", "openyam_bimanual.urdf")   # real arm
MOUNT = np.array([0.0, 0.0, 0.90])        # bench: bimanual root at the bracket mount (scenes/bench)
PREFIX = dict(left="follower_l_", right="follower_r_")

TABLE_Z = 0.75
BASE = dict(left=np.array([0.0, 0.30, 0.90]), right=np.array([0.0, -0.30, 0.90]))
GRASP_DEPTH = 0.030          # TCP is this far past the grasped feature along the approach axis
FINGER_Z = 0.057             # finger joint origin on the hand +Z
HOME = np.array([0.0, 0.55, 0.573, 0.2, 0.0, 0.0])      # Anvil ready pose (CONTRACT)

# pitcher geometry (must match sim/fluids/geom.pitcher_spec)
SPOUT_TIP = np.array([0.063, 0.0, 0.166])
HANDLE_BAR = np.array([-0.0869, 0.0, 0.0925])
CUP_GRASP_Z = 0.055


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def T(R=np.eye(3), p=(0, 0, 0)):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = p
    return M


def inv(M):
    Ri = M[:3, :3].T
    return T(Ri, -Ri @ M[:3, 3])


# ------------------------------------------------------------------------------- grasps (object frame -> TCP)
def hand_R(approach, finger):
    z = np.asarray(approach, float) / np.linalg.norm(approach)
    y = np.asarray(finger, float) / np.linalg.norm(finger)
    x = np.cross(y, z)
    return np.stack([x, y, z], 1)


def pitcher_grasp(finger_sign=+1.0, pitch=0.0):
    """TCP pose in the pitcher frame. Pitcher local: spout +X, handle -X, up +Z.

    The hand comes from pitcher-local +Y (robot side once the pitcher is yawed +90 deg) moving along -Y,
    pitched down by `pitch` rad about the finger axis (the pads stay flat on the vertical handle bar).
    """
    a = np.array([0.0, -math.cos(pitch), -math.sin(pitch)])
    R = hand_R(a, (finger_sign, 0, 0))
    p = HANDLE_BAR + GRASP_DEPTH * R[:, 2]
    return T(R, p)


def cup_grasp(finger_sign=+1.0, pitch=0.0):
    """TCP pose in the cup frame (cup local Z up; approach along world +X, pitched down by `pitch`)."""
    R = hand_R((math.cos(pitch), 0, -math.sin(pitch)), (0, finger_sign, 0))
    p = np.array([0.0, 0.0, CUP_GRASP_Z]) + GRASP_DEPTH * R[:, 2]
    return T(R, p)


# vendor joint ranges (reference only, NOT enforced anywhere - CONTRACT "no limits"); the choreography keeps
# every planned configuration inside them so the motion is one the real arm can make.
VENDOR_LO = np.array([-2.618, 0.0, 0.0, -1.693, -1.5708, -2.094])
VENDOR_HI = np.array([3.1416, 3.665, 3.1416, 1.5708, 1.5708, 2.094])


def in_vendor_range(q, tol=1e-3):
    q = np.asarray(q)[:6]
    return bool(np.all(q >= VENDOR_LO - tol) and np.all(q <= VENDOR_HI + tol))


# ------------------------------------------------------------------------------- bench stage facts
BENCH = os.path.join(REPO, "scenes", "bench", "openyam_bench.usda")


def bench_layout(path=BENCH):
    """Anchor positions + table top box from the bench stage (pure pxr, no payloads loaded)."""
    out = dict(pitcher=np.array([0.42, -0.20, 0.75]), cup=np.array([0.42, 0.20, 0.75]), mount=MOUNT.copy(),
               table_center=np.array([0.545, 0.0, 0.73]), table_half=np.array([0.375, 0.60, 0.02]), source="defaults")
    try:
        from pxr import Usd, UsdGeom
        mask = Usd.StagePopulationMask(["/World/Bench/table", "/World/Bench/left_arm"])  # not the room
        st = Usd.Stage.OpenMasked(path, mask, Usd.Stage.LoadNone)
        t = st.GetPrimAtPath("/World/Bench/table")
        vs = t.GetVariantSets()
        if "props" in vs.GetNames():
            vs.GetVariantSet("props").SetVariantSelection("pour_task")
        for k, n in (("pitcher", "pitcher_spawn"), ("cup", "cup_spawn")):
            p = st.GetPrimAtPath(f"/World/Bench/table/props/{n}")
            if p:
                m = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(0)
                out[k] = np.array(m.ExtractTranslation())
        top = st.GetPrimAtPath("/World/Bench/table/top")
        if top:
            bb = UsdGeom.BBoxCache(0, ["default", "render", "proxy", "guide"]).ComputeWorldBound(top).ComputeAlignedRange()
            lo, hi = np.array(bb.GetMin()), np.array(bb.GetMax())
            out["table_center"], out["table_half"] = (lo + hi) / 2, (hi - lo) / 2
        arm = st.GetPrimAtPath("/World/Bench/left_arm")
        mattr = arm.GetAttribute("xformOp:translate:mount") if arm else None
        if mattr and mattr.HasAuthoredValue():
            out["mount"] = np.array(mattr.Get(), dtype=float)
        out["source"] = path
    except Exception as e:  # pragma: no cover
        out["source"] = f"defaults ({e})"
    return out


# ------------------------------------------------------------------------------- arms
@dataclass
class Arm:
    name: str
    chain: Chain
    base: np.ndarray            # 4x4 world <- link0

    @classmethod
    def make(cls, name, urdf=URDF):
        ch = Chain.from_urdf(urdf, "link0", "hand_tcp")
        return cls(name, ch, T(np.eye(3), BASE[name]))

    @classmethod
    def make_asset(cls, name, urdf=URDF_BIMANUAL, mount=None):
        """Real arm: chain from the bimanual URDF's world (= bracket) to the TCP; base = bench mount."""
        ch = Chain.from_urdf(urdf, "world", PREFIX[name] + "hand_tcp", joint_prefix=PREFIX[name])
        return cls(name, ch, T(np.eye(3), MOUNT if mount is None else mount))

    def fk_world(self, q):
        return self.base @ self.chain.fk_matrix(q)

    def ik_world(self, M_world, seed):
        Mb = inv(self.base) @ M_world
        r = self.chain.ik(Pose.from_matrix(Mb), seed=seed, restarts=12)
        return r


PITCHER_YAW = math.pi / 2       # spout -> world +Y (towards the cup / left arm)


def pitcher_world(base_pos, tilt=0.0, yaw=PITCHER_YAW):
    """Pitcher frame in world for a pitcher whose base origin is at base_pos (upright when tilt=0)."""
    return T(rot_z(yaw) @ rot_y(tilt), base_pos)


def pitcher_about_spout(S, tilt, yaw=PITCHER_YAW):
    """Pitcher pose that keeps the spout tip at world S while tilted by `tilt` (rad) about its local Y."""
    R = rot_z(yaw) @ rot_y(tilt)
    return T(R, np.asarray(S) - R @ SPOUT_TIP)
