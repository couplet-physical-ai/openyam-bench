"""The backend contract: the only thing that differs between the twin and the real robot.

A backend is deliberately low level: read joints, write per-tick joint/gripper targets,
advance one control period, read cameras. Everything above it (trajectory planning, IK,
recording, the network protocol, ROS mirroring) is shared code in
:mod:`openyam_bench.server`, so the same motion logic runs on Isaac and on the Devbox.

Backends apply targets exactly as given: no clamps, bounds, rate limits or e-stops
(CONTRACT: no limits in the server, ever).

All backend methods are called from ONE thread (the server's control thread); backends
need no locking of their own.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from ..description import BenchDescription
from ..geometry import Pose
from ..types import CameraFrame, PropState

__all__ = ["Backend", "JointReading", "ArmCommand", "PropSpec", "Unsupported"]


class Unsupported(RuntimeError):
    """Raised by a backend for a capability it does not have (maps to error code ``unsupported``)."""


@dataclass
class JointReading:
    """Measured state of one arm: 6 arm joints + the gripper (``finger_joint1``)."""

    q: np.ndarray
    dq: np.ndarray
    tau: np.ndarray
    gripper_q: float
    gripper_dq: float
    gripper_tau: float


@dataclass
class ArmCommand:
    """What the controller asks one arm to do during the next control period."""

    mode: str  # "position" | "velocity" | "effort"
    q: np.ndarray  # position targets (always set; also the hold target)
    dq: np.ndarray  # velocity feed-forward / velocity target
    tau: np.ndarray | None  # effort, effort mode only (sim)
    gripper_q: float  # finger_joint1 target, m
    gripper_torque: float  # N*m, Anvil gripper_feedforward_torque semantics


@dataclass
class PropSpec:
    """A prop to spawn. ``kind`` box|sphere|cylinder|usd; ``size`` box (x,y,z) m,
    sphere (r,), cylinder (r, h). ``usd`` path for kind usd. ``mass`` kg (0 = static)."""

    name: str
    kind: str = "box"
    size: list[float] = field(default_factory=lambda: [0.05, 0.05, 0.05])
    pose: list[float] = field(default_factory=lambda: [0.4, 0.0, 0.05, 0, 0, 0, 1])
    mass: float = 0.1
    color: list[float] = field(default_factory=lambda: [0.8, 0.3, 0.2])
    usd: str | None = None
    friction: float = 0.8
    extra: dict[str, Any] = field(default_factory=dict)


class Backend(ABC):
    """Base class of every backend (``mock``, ``isaac``, ``anvil``)."""

    #: name used in ``BenchDescription.backend``
    kind: str = "abstract"
    #: subset of {"velocity", "effort", "depth", "world", "fluid", "sim", "gui"}
    capabilities: frozenset[str] = frozenset()

    def __init__(self, description: BenchDescription):
        self.description = description

    # lifecycle -----------------------------------------------------------------
    def start(self) -> None:
        """Bring the backend up (load stage / connect to the robot). Called once."""

    def close(self) -> None:
        """Release resources."""

    @property
    def dt(self) -> float:
        """Control period, s."""
        return 1.0 / self.description.control_hz

    @abstractmethod
    def now(self) -> float:
        """Backend time, s (sim time, or monotonic wall time on hardware)."""

    # joints --------------------------------------------------------------------
    @abstractmethod
    def read(self) -> dict[str, JointReading]:
        """Measured state of both arms, keyed ``left``/``right``."""

    @abstractmethod
    def write(self, commands: dict[str, ArmCommand]) -> None:
        """Apply targets for the next control period."""

    @abstractmethod
    def tick(self) -> None:
        """Advance one control period: step physics (sim) or wait for the next cycle (real)."""

    def set_joint_state(self, side: str, q: np.ndarray, gripper_q: float) -> None:
        """Teleport an arm (sim reset only)."""
        raise Unsupported(f"{self.kind} cannot teleport joints")

    # cameras -------------------------------------------------------------------
    def read_camera(self, name: str, depth: bool = False) -> CameraFrame:
        raise Unsupported(f"{self.kind} has no camera {name!r}")

    def add_camera(self, cd) -> None:
        """Create camera ``cd`` (a CameraDescription with ``mount``/``mount_pose``/intrinsics)."""
        raise Unsupported(f"{self.kind} cannot add cameras")

    def remove_camera(self, name: str) -> None:
        raise Unsupported(f"{self.kind} cannot remove cameras")

    def tcp_world(self, side: str, q: np.ndarray) -> Pose | None:
        """Optional ground-truth TCP pose from the backend (None = use model FK)."""
        return None

    # world (sim only) ----------------------------------------------------------
    def world_list(self) -> list[PropState]:
        return []

    def world_spawn(self, spec: PropSpec) -> PropState:
        raise Unsupported(f"{self.kind} has no world API")

    def world_remove(self, name: str) -> None:
        raise Unsupported(f"{self.kind} has no world API")

    def world_set_pose(self, name: str, pose: Pose) -> None:
        raise Unsupported(f"{self.kind} has no world API")

    def world_reset(self) -> None:
        raise Unsupported(f"{self.kind} has no world API")

    def world_fluid(self, container: str) -> dict[str, Any]:
        raise Unsupported(f"{self.kind} has no fluid simulation")

    # sim control ---------------------------------------------------------------
    def reset(self, seed: int | None = None) -> None:
        """Reset physics/world (sim). Arms are re-homed by the server."""
        raise Unsupported(f"{self.kind} cannot reset")

    def render(self) -> None:
        """Called by the server when a frame should be drawn (GUI/cameras); no-op by default."""
