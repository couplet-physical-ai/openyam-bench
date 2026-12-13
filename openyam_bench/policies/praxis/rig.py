"""The OpenYAM bench <-> Praxis-1 bimanual YAM rig mapping. Pure numpy, no model.

Praxis-1 (``runwayml/praxis-1-yam``) was trained on the rig of ``praxis/bimanual.py`` and
``praxis_sim/yam_scene.py`` (praxis-1-oss, retrieved 2026-11-11):

* World frame: z up, +x over the table away from the arm bases, +y = the robot's left. The arm
  bases sit at ``RIG_MOUNTS`` with the identity rotation; the table top is at z = 0.311.
* Policy pose of an arm = its ``grasp_site`` (between the finger pads): ``[x y z qw qx qy qz]``;
  tool z out of the gripper, tool y along the fingers.
* Grip: 0 open, 1 closed (a closed empty gripper reads ~0.95).
* Views: 16:10 only (ZED-X 1920x1200), bounded to 416x260 by the client.

Our arm (``assets/openyam/urdf/openyam.urdf``, and the earlier ``openyam_arm_kinematic.urdf``) is the
same i2RT YAM chain as the Menagerie ``i2rt_yam`` model Praxis's sim uses: same joint zeros and axes.
Over 50 random configurations the Praxis ``grasp_site`` sits at a constant rotation Rz(+90 deg) and
~0.1355 m along z from our ``link6`` (J6 flange), within 5 mm (std; small link-length differences)
(``tools/praxis/check_rig.py``). The mapping therefore goes through the flange, not through our
``hand_tcp`` (whose offset and turn change with the gripper model):

    T_rig<-grasp = T_rig<-world @ T_world<-link6 @ T_FLANGE_GRASP

so a Praxis command maps back to the joint configuration Praxis's own YAM would take.

with ``T_rig<-world`` the rigid transform that puts the midpoint of our two arm bases on the
midpoint of the rig mounts (keeps the two arms consistent with each other and with the scene).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ...geometry import Pose, matrix_to_quat, quat_to_matrix

SIDES = ("left", "right")
RIG_MOUNTS = {"left": np.array([0.30, 0.305, 0.311]), "right": np.array([0.30, -0.305, 0.311])}
RIG_MID = 0.5 * (RIG_MOUNTS["left"] + RIG_MOUNTS["right"])
TABLE_TOP_Z = 0.311
FPS = 15.0  # action grid of the checkpoint
FIRST_CHUNK_ROWS = 21
CHUNK_ROWS = 24
STACK_ROWS = 25  # 24 executed frames + the current one
VIEW_W, VIEW_H = 416, 260  # 16:10, what the Praxis client sends

# The Praxis grasp site at q = 0 in the arm base frame (Menagerie i2rt_yam via praxis_sim, measured):
# tool z along the base +x, 0.245 m out and 0.164 m up. With the same joint zeros/axes (checked per
# URDF by tools/praxis/check_rig.py), T_link6<-grasp = FK_link6(0)^-1 @ GRASP_AT_ZERO for ANY link6
# frame convention (twin v1 = i2RT frames: Rz(+90 deg), ~0.1355 m; twin v2 = Anvil SDK frames).
GRASP_AT_ZERO = np.array([[0.0, 0.0, 1.0, 0.245], [0.0, 1.0, 0.0, 0.0], [-1.0, 0.0, 0.0, 0.164], [0.0, 0.0, 0.0, 1.0]])
R_TOOL = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])  # v1 link6 -> grasp (reference)
FLANGE_TO_GRASP_M = 0.1355  # v1 (reference)
FLANGE_LINK = "link6"

# Anvil gripper (finger_joint1, m per finger): 0.05 open .. -0.003 closed with squeeze.
FINGER_OPEN = 0.05
FINGER_SPAN = 0.053


def grip_from_finger(pos: float | np.ndarray) -> np.ndarray:
    """Anvil ``finger_joint1`` (m) -> Praxis grip (0 open, ~0.94 closed empty, 1 squeezed)."""
    return (FINGER_OPEN - np.asarray(pos, dtype=np.float64)) / FINGER_SPAN


def finger_from_grip(g: float | np.ndarray) -> np.ndarray:
    """Praxis target grip -> Anvil ``finger_joint1`` command (1 -> -0.003 squeeze, 0 -> 0.05 open)."""
    return FINGER_OPEN - FINGER_SPAN * np.asarray(g, dtype=np.float64)


def _T(R: np.ndarray, p: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


T_FLANGE_GRASP = _T(R_TOOL, np.array([0.0, 0.0, FLANGE_TO_GRASP_M]))  # v1 default


def flange_to_grasp(arm) -> np.ndarray:
    """``T_link6<-grasp`` for an arm description, from its URDF (works for any link6 convention)."""
    from ...control.kinematics import Chain

    l6 = Chain.from_urdf(arm.urdf, arm.base_link, FLANGE_LINK).fk_matrix(np.zeros(6))
    return np.linalg.inv(l6) @ GRASP_AT_ZERO


@dataclass
class RigFrame:
    """``T_rig<-world`` of one bench: built from the two arm base poses (world <- link0)."""

    T_rig_world: np.ndarray
    T_flange_grasp: dict | None = None  # side -> T_link6<-grasp (default: the v1 constant)

    def fg(self, side: str | None) -> np.ndarray:
        if self.T_flange_grasp and side in self.T_flange_grasp:
            return self.T_flange_grasp[side]
        return T_FLANGE_GRASP

    @classmethod
    def from_bases(cls, base_left: Pose | np.ndarray, base_right: Pose | np.ndarray) -> "RigFrame":
        Bl = base_left.matrix if isinstance(base_left, Pose) else np.asarray(base_left, float)
        Br = base_right.matrix if isinstance(base_right, Pose) else np.asarray(base_right, float)
        mid = 0.5 * (Bl[:3, 3] + Br[:3, 3])
        # Bench frame = the arm base orientation (both arms are mounted parallel), at the midpoint.
        T_world_bench = _T(Bl[:3, :3], mid)
        T_rig_bench = _T(np.eye(3), RIG_MID)
        return cls(T_rig_bench @ np.linalg.inv(T_world_bench))

    @classmethod
    def from_description(cls, description) -> "RigFrame":
        f = cls.from_bases(description.arms["left"].base, description.arms["right"].base)
        f.T_flange_grasp = {s: flange_to_grasp(description.arms[s]) for s in SIDES}
        return f

    @property
    def T_world_rig(self) -> np.ndarray:
        return np.linalg.inv(self.T_rig_world)

    # poses ----------------------------------------------------------------------------
    def grasp_from_flange(self, T_world_flange: np.ndarray, side: str | None = None) -> np.ndarray:
        """World link6 pose (4x4) -> rig grasp-site pose (4x4)."""
        return self.T_rig_world @ np.asarray(T_world_flange, float) @ self.fg(side)

    def flange_from_grasp(self, T_rig_grasp: np.ndarray, side: str | None = None) -> np.ndarray:
        """Rig grasp-site pose (4x4) -> world link6 target (4x4)."""
        return self.T_world_rig @ np.asarray(T_rig_grasp, float) @ np.linalg.inv(self.fg(side))

    def pose7(self, T_world_flange: np.ndarray, side: str | None = None) -> np.ndarray:
        """World link6 pose -> Praxis ``[x y z qw qx qy qz]`` of the grasp site (float32)."""
        T = self.grasp_from_flange(T_world_flange, side)
        qx, qy, qz, qw = matrix_to_quat(T[:3, :3])
        if qw < 0:  # one hemisphere, as the rig data
            qx, qy, qz, qw = -qx, -qy, -qz, -qw
        return np.array([*T[:3, 3], qw, qx, qy, qz], dtype=np.float32)

    @staticmethod
    def command_matrix(row12: np.ndarray) -> np.ndarray:
        """A Praxis command ``[xyz3, R_flat9 row-major]`` -> 4x4 rig grasp pose."""
        row12 = np.asarray(row12, float)
        R = row12[3:12].reshape(3, 3)
        # re-orthonormalize (the decode is exact, bf16 rounding is not)
        u, _, vt = np.linalg.svd(R)
        return _T(u @ vt, row12[:3])


def pose7_to_matrix(p7) -> np.ndarray:
    x, y, z, qw, qx, qy, qz = (float(v) for v in p7)
    return _T(quat_to_matrix((qx, qy, qz, qw)), np.array([x, y, z]))


# ---------------------------------------------------------------------------------------
# The Praxis-calibrated cameras (praxis_sim/yam_scene.py TopCameraConfig / WristCameraConfig)
# ---------------------------------------------------------------------------------------

def _K(fx, fy, cx, cy, w=1920, h=1200, out_w=VIEW_W, out_h=VIEW_H) -> np.ndarray:
    sx, sy = out_w / w, out_h / h
    return np.array([[fx * sx, 0, cx * sx], [0, fy * sy, cy * sy], [0, 0, 1.0]])


def _cv_frame(forward, right) -> np.ndarray:
    """Rotation with OpenCV camera axes as columns: x = image right, y = image down, z = view."""
    f = np.asarray(forward, float)
    f /= np.linalg.norm(f)
    r = np.asarray(right, float)
    r = r - f * (r @ f)
    r /= np.linalg.norm(r)
    d = np.cross(f, r)  # image down
    return np.stack([r, d, f], axis=1)


TOP_CAMERA = dict(pos=(0.2322, 0.037, 1.2015), forward=(0.555, 0.02, -0.832), right=(-0.003, -1.0, -0.027),
                  K=_K(750.0, 750.0, 985.0, 620.0))
# In the grasp-site frame of each arm (z = tool axis, y = finger axis).
WRIST_CAMERA = dict(pos=(-0.0829, 0.0, -0.0411), forward=(0.459, 0.0, 0.889), right=(0.0, -1.0, 0.0),
                    K=_K(672.0, 720.0, 935.0, 615.0))


def flange_to_hand(arm) -> np.ndarray:
    """``T_link6<-hand`` of an arm description (the gripper mount; differs between URDFs)."""
    from ...control.kinematics import Chain

    q0 = np.zeros(6)
    l6 = Chain.from_urdf(arm.urdf, arm.base_link, FLANGE_LINK).fk_matrix(q0)
    hand = Chain.from_urdf(arm.urdf, arm.base_link, "hand").fk_matrix(q0)
    return np.linalg.inv(l6) @ hand


def praxis_cameras(frame: RigFrame, description=None) -> dict[str, dict]:
    """The three Praxis views to render in the twin, as ``bench.cameras.add`` keyword sets.

    ``pose`` is the optical frame (+z forward, +x right, +y down) in the mount frame, as
    ``[x y z qx qy qz qw]``: world for the top view, ``follower_{l,r}_hand`` for the wrist views
    (placed relative to the Praxis grasp site, i.e. to our flange). Intrinsics are for 416 x 260
    (16:10), scaled from the ZED-X 1920 x 1200 calibration.
    """
    T_rig_cam = _T(_cv_frame(TOP_CAMERA["forward"], TOP_CAMERA["right"]), np.asarray(TOP_CAMERA["pos"]))
    T_world_cam = frame.T_world_rig @ T_rig_cam
    T_grasp_cam = _T(_cv_frame(WRIST_CAMERA["forward"], WRIST_CAMERA["right"]), np.asarray(WRIST_CAMERA["pos"]))

    def kw(K, mount, T):
        K = np.asarray(K)
        return dict(mount=mount, pose=Pose.from_matrix(T).to_list(), width=VIEW_W, height=VIEW_H,
                    fx=float(K[0, 0]), fy=float(K[1, 1]), cx=float(K[0, 2]), cy=float(K[1, 2]), fps=FPS, depth=False)

    out = {"praxis_top": kw(TOP_CAMERA["K"], "world", T_world_cam)}
    for side, s in (("left", "l"), ("right", "r")):
        T_l6_hand = flange_to_hand(description.arms[side]) if description is not None else np.eye(4)
        T_hand_cam = np.linalg.inv(T_l6_hand) @ frame.fg(side) @ T_grasp_cam
        out[f"praxis_wrist_{s}"] = kw(WRIST_CAMERA["K"], f"follower_{s}_hand", T_hand_cam)
    return out


def add_praxis_cameras(bench, frame: RigFrame | None = None) -> list[str]:
    """Add the Praxis-calibrated views to a running twin (``bench.cameras.add``); returns their names."""
    frame = frame or RigFrame.from_description(bench.description)
    have = set(getattr(bench.cameras, "names", []))
    names = []
    for name, kw in praxis_cameras(frame, bench.description).items():
        if name not in have:
            bench.cameras.add(name, **kw)
        names.append(name)
    return names


# ---------------------------------------------------------------------------------------
# Images
# ---------------------------------------------------------------------------------------

def to_view(img: np.ndarray, size: tuple[int, int] = (VIEW_W, VIEW_H)) -> np.ndarray:
    """Centre-crop an RGB frame to 16:10 and resize it to 416x260 (what the Praxis client sends)."""
    from PIL import Image

    img = np.asarray(img)
    if img.ndim == 3 and img.shape[2] == 4:
        img = img[..., :3]
    h, w = img.shape[:2]
    target = size[0] / size[1]
    if abs(w / h - target) > 1e-3:
        if w / h > target:  # too wide: crop width
            nw = int(round(h * target))
            x0 = (w - nw) // 2
            img = img[:, x0 : x0 + nw]
        else:  # too tall: crop height
            nh = int(round(w / target))
            y0 = (h - nh) // 2
            img = img[y0 : y0 + nh]
    if img.shape[1] != size[0] or img.shape[0] != size[1]:
        img = np.asarray(Image.fromarray(np.ascontiguousarray(img)).resize(size, Image.Resampling.LANCZOS))
    return np.ascontiguousarray(img, dtype=np.uint8)
