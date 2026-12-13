"""Value types returned by the SDK (all immutable snapshots, SI units)."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np

from .geometry import Pose

__all__ = ["GripperState", "ArmState", "RobotState", "CameraFrame", "PropState"]


@dataclass(frozen=True)
class GripperState:
    """``position`` is Anvil's ``finger_joint1`` (m per finger); ``width`` = jaw opening (m)."""

    position: float
    velocity: float
    effort: float
    target: float
    grasped: bool  # closing but stalled before reaching the target: something is in the jaws

    @property
    def width(self) -> float:
        return max(0.0, 2.0 * self.position)

    @classmethod
    def from_wire(cls, d: dict) -> "GripperState":
        return cls(float(d["position"]), float(d["velocity"]), float(d["effort"]), float(d["target"]), bool(d["grasped"]))

    def to_wire(self) -> dict:
        return {"position": self.position, "velocity": self.velocity, "effort": self.effort, "target": self.target, "grasped": self.grasped}


@dataclass(frozen=True)
class ArmState:
    """One arm: joints 1-6 (command order), TCP pose, gripper."""

    q: np.ndarray  # (6,) rad
    dq: np.ndarray  # (6,) rad/s
    tau: np.ndarray  # (6,) N*m measured
    q_target: np.ndarray  # (6,) last commanded position
    tcp: Pose  # follower_x_hand_tcp in the world frame (like /ee_pose_{left,right})
    tcp_base: Pose  # same, in the arm base frame (link0)
    gripper: GripperState
    mode: str  # "hold" | "servo" | "trajectory" | "velocity" | "effort"
    motion_id: int | None = None

    @classmethod
    def from_wire(cls, d: dict) -> "ArmState":
        return cls(
            q=np.asarray(d["q"], dtype=np.float64),
            dq=np.asarray(d["dq"], dtype=np.float64),
            tau=np.asarray(d["tau"], dtype=np.float64),
            q_target=np.asarray(d["q_target"], dtype=np.float64),
            tcp=Pose.from_list(d["tcp"]),
            tcp_base=Pose.from_list(d["tcp_base"]),
            gripper=GripperState.from_wire(d["gripper"]),
            mode=d["mode"],
            motion_id=d.get("motion_id"),
        )

    def to_wire(self) -> dict:
        return {
            "q": self.q, "dq": self.dq, "tau": self.tau, "q_target": self.q_target,
            "tcp": self.tcp.to_list(), "tcp_base": self.tcp_base.to_list(),
            "gripper": self.gripper.to_wire(), "mode": self.mode, "motion_id": self.motion_id,
        }

    @property
    def positions7(self) -> np.ndarray:
        """``[joint1..joint6, finger_joint1]`` (Anvil command order)."""
        return np.concatenate([self.q, [self.gripper.position]])


@dataclass(frozen=True)
class RobotState:
    t: float  # backend time, s (sim time in the twin, monotonic on the real robot)
    seq: int
    left: ArmState
    right: ArmState
    extra: dict[str, Any] = field(default_factory=dict)

    def arm(self, side: str) -> ArmState:
        return self.left if side == "left" else self.right

    @classmethod
    def from_wire(cls, d: dict) -> "RobotState":
        return cls(t=float(d["t"]), seq=int(d["seq"]), left=ArmState.from_wire(d["left"]), right=ArmState.from_wire(d["right"]), extra=d.get("extra", {}))

    def to_wire(self) -> dict:
        return {"t": self.t, "seq": self.seq, "left": self.left.to_wire(), "right": self.right.to_wire(), "extra": self.extra}


@dataclass(frozen=True)
class CameraFrame:
    """One camera image. ``rgb`` (H, W, 3) uint8; ``depth`` (H, W) float32 m or None."""

    name: str
    t: float
    rgb: np.ndarray
    depth: np.ndarray | None
    K: np.ndarray  # 3x3 intrinsics
    pose: Pose  # camera optical frame in the world (ROS optical: +z forward, +x right, +y down)

    @property
    def width(self) -> int:
        return int(self.rgb.shape[1])

    @property
    def height(self) -> int:
        return int(self.rgb.shape[0])

    def save(self, path: str) -> None:
        """Write the RGB image (PNG/JPEG by extension; needs pillow) or ``.npy``."""
        if path.endswith(".npy"):
            np.save(path, self.rgb)
            return
        from PIL import Image

        Image.fromarray(self.rgb).save(path)

    def point_cloud(self, stride: int = 1) -> np.ndarray:
        """(N, 3) points in the world frame from depth (sim only)."""
        if self.depth is None:
            raise ValueError("this camera has no depth (real Anvil cameras are RGB only)")
        d = self.depth[::stride, ::stride]
        h, w = d.shape
        v, u = np.mgrid[0:h, 0:w]
        u = u * stride
        v = v * stride
        fx, fy, cx, cy = self.K[0, 0], self.K[1, 1], self.K[0, 2], self.K[1, 2]
        z = d.reshape(-1)
        ok = np.isfinite(z) & (z > 0)
        x = (u.reshape(-1) - cx) / fx * z
        y = (v.reshape(-1) - cy) / fy * z
        pts = np.stack([x, y, z], axis=1)[ok]
        return self.pose.apply(pts)


@dataclass(frozen=True)
class PropState:
    """A movable object in the simulated world."""

    name: str
    kind: str  # "box" | "sphere" | "cylinder" | "usd" | "fixed"
    pose: Pose
    linear_velocity: np.ndarray
    angular_velocity: np.ndarray
    extra: dict[str, Any] = field(default_factory=dict)

    @classmethod
    def from_wire(cls, d: dict) -> "PropState":
        return cls(d["name"], d["kind"], Pose.from_list(d["pose"]), np.asarray(d.get("lin_vel", [0, 0, 0]), dtype=float), np.asarray(d.get("ang_vel", [0, 0, 0]), dtype=float), d.get("extra", {}))

    def to_wire(self) -> dict:
        return {"name": self.name, "kind": self.kind, "pose": self.pose.to_list(), "lin_vel": self.linear_velocity, "ang_vel": self.angular_velocity, "extra": self.extra}
