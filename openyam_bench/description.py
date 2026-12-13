"""Static description of the bench: arms, joints, grippers, cameras, frames, rates.

Every name here mirrors Anvil's real ROS2 stack (anvil-loader ``config/openyam_*.yaml``,
docs.anvil.bot technical reference). Every number (arm bases, TCP, camera frames, home path,
gains, gripper constants) is derived from ``specs/openyam.yaml`` and URDFs by
:mod:`openyam_bench.specs` (bundled snapshot outside a repo checkout), never typed in here.
One :class:`BenchDescription` is sent by the server in the ``hello`` handshake, so a client
always knows exactly what it is talking to.

Name mapping (SDK <-> ROS2 on the Devbox):

========================  ==========================================  ========================
SDK                       ROS2                                        LeRobot (Anvil converter)
========================  ==========================================  ========================
``bench.left``            prefix ``follower_l_``                      arm ``left``
``bench.right``           prefix ``follower_r_``                      arm ``right``
``joint1`` .. ``joint6``  ``follower_l_joint1`` ..                    ``left_joint1`` ..
gripper position (m)      ``follower_l_finger_joint1``                ``left_finger_joint1``
``cameras.wrist_l``       ``/cam_wrist_l/image_raw/compressed``       ``observation.images.wrist_l``
========================  ==========================================  ========================
"""

from __future__ import annotations

import os
from dataclasses import asdict, dataclass, field, fields
from functools import lru_cache
from pathlib import Path
from typing import Any

import numpy as np

from . import specs
from .control.kinematics import Chain
from .geometry import Pose

__all__ = [
    "ArmDescription",
    "GripperDescription",
    "CameraDescription",
    "BenchDescription",
    "default_description",
    "find_arm_urdf",
    "ARM_SIDES",
    "ARM_JOINTS",
    "GRIPPER_JOINT",
    "ros_prefix",
]

ARM_SIDES = ("left", "right")
ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
GRIPPER_JOINT = "finger_joint1"
GRIPPER_MIMIC_JOINT = "finger_joint2"
_SIDE_LETTER = {"left": "l", "right": "r"}


def ros_prefix(side: str) -> str:
    """``"left"`` -> ``"follower_l_"`` (Anvil's bimanual joint/link prefix)."""
    return f"follower_{_SIDE_LETTER[side]}_"


@dataclass
class GripperDescription:
    """Anvil customizable gripper on one arm.

    ``position`` is Anvil's ``finger_joint1`` command: per-finger travel in metres,
    ``-0.003`` = fully closed with squeeze force, ``0.05`` = fully open (Anvil docs,
    commanding-robot-movement). Jaw opening (``width``) = 2 x position. These are the values
    ``close()``/``open()`` send; nothing clamps other values (no limits, CONTRACT).

    Force model (specs ``gripper.squeeze_force_model``): one DM4310 drives both fingers through
    a rack and pinion of ``m_per_rad`` = 0.0174949 m/rad, so a motor torque ``tau`` is a
    generalized force ``tau / m_per_rad`` on ``finger_joint1`` (0.8 N*m -> 45.7 N) and a
    squeeze of half that on an object (22.9 N).
    """

    joint: str = GRIPPER_JOINT
    closed: float = -0.003  # what close() sends (Anvil: fully closed with squeeze)
    open: float = 0.05  # what open() sends (Anvil: fully open)
    feedforward_torque: float = 0.8  # N*m, Anvil default gripper_feedforward_torque
    m_per_rad: float = 0.0174949  # finger travel per motor radian (specs gripper.pinion_effective_radius)
    # generalized force on finger_joint1 per N*m of motor torque (= 1 / m_per_rad)
    force_per_torque: float = 1.0 / 0.0174949
    error_threshold: float = 0.003  # m, gripper_error_threshold


def _known(cls, d: dict[str, Any]) -> dict[str, Any]:
    """Keep only fields ``cls`` knows: descriptions from newer servers stay readable."""
    names = {f.name for f in fields(cls)}
    return {k: v for k, v in d.items() if k in names}


@dataclass
class ArmDescription:
    side: str
    joint_names: list[str]  # short names, command order (joint1..joint6)
    home: list[float]  # 6 arm joints: Anvil's ready pose (last homing waypoint)
    home_gripper: float
    base_pose: list[float]  # world (Anvil robot_mount) <- link0, [x y z qx qy qz qw]
    kp: list[float]  # Anvil teleop MIT gains, joints 1-6 + gripper
    kd: list[float]
    gripper: GripperDescription = field(default_factory=GripperDescription)
    home_waypoints: list[list[float]] = field(default_factory=list)  # Anvil homing path rows, 7 values (J1..J6, gripper)
    base_link: str = "link0"
    tcp_link: str = "hand_tcp"
    urdf: str = ""  # URDF text of ONE arm (unprefixed), for FK/IK on either side

    @property
    def prefix(self) -> str:
        return ros_prefix(self.side)

    @property
    def ros_joint_names(self) -> list[str]:
        """Command order, as in ``/follower_x_forward_position_controller/commands``."""
        return [self.prefix + j for j in self.joint_names] + [self.prefix + self.gripper.joint]

    @property
    def base(self) -> Pose:
        return Pose.from_list(self.base_pose)

    def chain(self) -> Chain:
        return _chain_from_urdf(self.urdf, self.base_link, self.tcp_link, tuple(self.home))

    def hand_chain(self) -> Chain:
        """Chain to the ``hand`` link (wrist camera mount; the TCP is ``hand_tcp``, 0.08 m along hand +Z)."""
        return _chain_from_urdf(self.urdf, self.base_link, "hand", tuple(self.home))

    def to_wire(self) -> dict[str, Any]:
        d = asdict(self)
        return d

    @classmethod
    def from_wire(cls, d: dict[str, Any]) -> "ArmDescription":
        d = _known(cls, d)
        d["gripper"] = GripperDescription(**_known(GripperDescription, d.get("gripper") or {}))
        return cls(**d)


@dataclass
class CameraDescription:
    """One camera. Real modules: Sony IMX678, MJPEG, up to 1080p60 (Anvil docs).

    ``topic`` is the real Devbox topic. ``depth`` is a simulator-only extra (the real
    modules are RGB only), so policies meant for the real robot must not use it.
    """

    name: str
    topic: str
    prim: str
    width: int = 640
    height: int = 480
    fps: float = 60.0
    hfov_deg: float = 82.0  # Anvil "standard" lens, 82 deg hFOV (rectilinear)
    depth: bool = True
    mount: str = ""  # "world" (bench frame) | "follower_l_hand" | "follower_r_hand"
    # explicit pinhole intrinsics (px); when set they override hfov_deg
    fx: float | None = None
    fy: float | None = None
    cx: float | None = None
    cy: float | None = None
    # optical frame (+z forward, +x right, +y down) in the mount frame (world, or the hand link)
    mount_pose: list[float] | None = None
    added: bool = False  # created at runtime with camera.add

    @property
    def intrinsics(self) -> np.ndarray:
        """3x3 pinhole K: explicit fx/fy/cx/cy if given, else square pixels from ``hfov_deg``."""
        f = (self.width / 2) / np.tan(np.radians(self.hfov_deg) / 2)
        fx = self.fx if self.fx is not None else f
        fy = self.fy if self.fy is not None else fx
        cx = self.cx if self.cx is not None else self.width / 2
        cy = self.cy if self.cy is not None else self.height / 2
        return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])

    def to_wire(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_wire(cls, d: dict[str, Any]) -> "CameraDescription":
        return cls(**_known(cls, d))


@dataclass
class BenchDescription:
    name: str = "openyam-bimanual"
    robot_type: str = "anvil_openyam_bimanual"
    backend: str = "mock"  # "isaac" | "mock" | "anvil"
    simulated: bool = True
    arms: dict[str, ArmDescription] = field(default_factory=dict)
    cameras: dict[str, CameraDescription] = field(default_factory=dict)
    control_hz: float = 500.0  # joint loop (real: 500 Hz CAN)
    state_hz: float = 100.0  # default state stream rate
    policy_hz: float = 30.0  # Anvil inference control_frequency / dataset fps
    world_frame: str = "world"  # Anvil robot_mount = bracket bottom face (bimanual URDF root); every SDK pose is in it
    stage_from_world: list[float] | None = None  # sim only: the bench "world" frame in the USD stage
    capabilities: list[str] = field(default_factory=list)
    sources: dict[str, str] = field(default_factory=dict)

    def to_wire(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "robot_type": self.robot_type,
            "backend": self.backend,
            "simulated": self.simulated,
            "arms": {k: v.to_wire() for k, v in self.arms.items()},
            "cameras": {k: v.to_wire() for k, v in self.cameras.items()},
            "control_hz": self.control_hz,
            "state_hz": self.state_hz,
            "policy_hz": self.policy_hz,
            "world_frame": self.world_frame,
            "stage_from_world": self.stage_from_world,
            "capabilities": list(self.capabilities),
            "sources": dict(self.sources),
        }

    @classmethod
    def from_wire(cls, d: dict[str, Any]) -> "BenchDescription":
        d = _known(cls, d)
        d["arms"] = {k: ArmDescription.from_wire(v) for k, v in d.get("arms", {}).items()}
        d["cameras"] = {k: CameraDescription.from_wire(v) for k, v in d.get("cameras", {}).items()}
        return cls(**d)

    # -- LeRobot / Anvil-converter vector layouts --------------------------------------
    def state_names(self) -> list[str]:
        """Names of ``observation.state`` / ``action`` entries, Anvil converter order.

        Anvil's ``mcap-convert`` + ``lerobot_control`` build the vector as
        ``[left arm..., right arm...]`` and, inside each arm, in the alphabetical order of
        ``/joint_states`` (``finger_joint1`` first, then ``joint1``..``joint6``).
        """
        out = []
        for side in ARM_SIDES:
            if side in self.arms:
                a = self.arms[side]
                for j in sorted([*a.joint_names, a.gripper.joint]):
                    out.append(f"{side}_{j}")
        return out


@lru_cache(maxsize=8)
def _chain_from_urdf(urdf: str, base: str, tip: str, home: tuple) -> Chain:
    c = Chain.from_urdf(urdf, base, tip)
    c.rest = np.array(home)
    return c


def find_arm_urdf() -> Path:
    """Locate the single-arm URDF.

    Search order: ``$OPENYAM_ARM_URDF``; ``assets/openyam/urdf/openyam.urdf`` in the
    repo checkout; the bundled kinematics-only copy of it (``models/openyam_arm_kinematic.urdf``,
    refreshed by ``yam specs --sync``).
    """
    env = os.environ.get("OPENYAM_ARM_URDF")
    if env:
        return Path(env)
    return Path(specs.load()[2])


def _top_camera(pose: list[float]) -> CameraDescription:
    """The pole-top scene camera. Its real topic name is not public: set
    ``OPENYAM_TOP_CAMERA`` (e.g. ``chest``) once read from ``ros2 topic list`` on the Devbox,
    so dataset keys (``observation.images.<name>``) match real recordings."""
    name = os.environ.get("OPENYAM_TOP_CAMERA", "top")
    return CameraDescription(name, f"/cam_{name}/image_raw/compressed", "/World/Bench/cam_top", mount="world", mount_pose=list(pose))


def default_description(backend: str = "mock", urdf: str | Path | None = None) -> BenchDescription:
    """The OpenYAM bimanual bench as shipped (2 arms, 2 grippers, 3 cameras).

    Geometry, home path, gains and gripper constants come from specs + URDFs
    (:func:`openyam_bench.specs.load`): the repo checkout when present, else the bundled snapshot.

    - Bench frame ``world`` = Anvil's ``robot_mount`` (lift top-plate surface on the column axis =
      bracket bottom face), +X toward the workspace, +Y robot left, Z up. Anvil publishes
      ``/ee_pose_*`` in its ``world`` frame; whether that equals ``robot_mount`` on the Devbox is
      an open question for Anvil.
    - Arm bases ``follower_{l,r}_link0`` (top face of the 10 mm base plate) from the bimanual URDF.
    - Home = the last row of Anvil's homing path (``anvil_home_b``, the asset's default ``pose``
      variant).
    """
    sp, kin_urdf, kin_path = specs.load()
    if urdf is not None or os.environ.get("OPENYAM_ARM_URDF"):
        urdf_path = Path(urdf) if urdf else find_arm_urdf()
        text = specs.kinematic_urdf(urdf_path.read_text())
    else:
        urdf_path, text = Path(kin_path), kin_urdf
    path = [list(map(float, r)) for r in sp["home_path"]]
    g = sp["gripper"]
    arms = {}
    for side in ARM_SIDES:
        arms[side] = ArmDescription(
            side=side,
            joint_names=list(ARM_JOINTS),
            home=path[-1][:6],
            home_gripper=path[-1][6],
            home_waypoints=[list(r) for r in path],
            base_pose=list(sp["arms"][side]["base_pose"]),
            kp=list(sp["kp"]),
            kd=list(sp["kd"]),
            gripper=GripperDescription(
                feedforward_torque=g["feedforward_torque"],
                m_per_rad=g["m_per_rad"],
                force_per_torque=1.0 / g["m_per_rad"],
                error_threshold=g["error_threshold"],
            ),
            urdf=text,
        )
    wrist = sp["wrist_camera_in_hand"]
    cams = {
        "wrist_l": CameraDescription("wrist_l", "/cam_wrist_l/image_raw/compressed", "/World/Bench/left_arm/hand/cam_wrist", mount="follower_l_hand",
                                    mount_pose=list(wrist)),
        "wrist_r": CameraDescription("wrist_r", "/cam_wrist_r/image_raw/compressed", "/World/Bench/right_arm/hand/cam_wrist", mount="follower_r_hand",
                                    mount_pose=list(wrist)),
    }
    top = _top_camera(sp["top_camera_pose"])  # on the bracket pole; real topic name TBD (docs/anvil-interface.md)
    cams[top.name] = top
    return BenchDescription(
        backend=backend,
        simulated=backend != "anvil",
        arms=arms,
        cameras=cams,
        world_frame=sp.get("world_frame", "world"),
        sources={
            "urdf": str(urdf_path.name),
            "specs": f"{sp['sources']['specs']} (retrieved {sp['sources'].get('retrieved', '?')}) via {sp.get('origin', '?')}",
            "frames": f"{sp['sources']['frames']}: world = {sp.get('frame', 'Anvil robot_mount')}",
            "home_gains": "anvil-loader config/openyam_quest_teleop.yaml @6851ec7 (specs poses + drives.anvil_teleop)",
            "topics": "docs.anvil.bot reference/technical-reference (retrieved 2026-11-11)",
        },
    )
