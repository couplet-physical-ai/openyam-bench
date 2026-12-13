"""Input-device -> robot mapping shared by every teleop front end (pure, no I/O).

Mirrors Anvil's Quest teleop behaviour (docs.anvil.bot, user-guides/controlling-the-robots):
the grip button is a *clutch*: "while held, the robot mirrors your motion; release them, and
you can freely reposition the controller". The trigger closes the gripper. Positions are
scaled by ``TELEOP_POSITION_SCALE`` (anvil-loader ``.env.config``, default 1.0).

Frames: the robot ``world`` frame is z up, x forward (away from the robot base, towards
the workspace), y left. An operator standing behind the bench and facing the same way as
the robot drives it "like a mirror of their own hands".

NO LIMITS (CONTRACT): nothing here clamps, bounds or rate-limits a target or a gripper value.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..description import GripperDescription
from ..geometry import Pose, matrix_to_quat, rpy_to_matrix

__all__ = ["ClutchMapper", "WebXRFrame", "gripper_position", "WEBXR_TO_WORLD"]

# WebXR reference spaces are right-handed, y up, -z forward (the direction the user faced
# when the session started), x right, metres. Robot world: x forward, y left, z up.
WEBXR_TO_WORLD = np.array(
    [
        [0.0, 0.0, -1.0],  # world x = -webxr z (forward)
        [-1.0, 0.0, 0.0],  # world y = -webxr x (left)
        [0.0, 1.0, 0.0],  # world z = +webxr y (up)
    ]
)


def gripper_position(trigger: float, gripper: GripperDescription) -> float:
    """Trigger value (0 released .. 1 pressed) -> ``finger_joint1`` target in metres.

    ``open + (closed - open) * trigger``; with Anvil's values 0 -> 0.05 (open) and
    1 -> -0.003 (closed with squeeze). The value passes through unclamped.
    """
    return float(gripper.open + (gripper.closed - gripper.open) * float(trigger))


@dataclass
class WebXRFrame:
    """Convert WebXR poses (``local-floor`` space) into the robot world frame.

    ``yaw`` (rad) turns the mapping about world z: 0 means the operator faces +x (behind the
    robot, same heading); ``pi`` means the operator faces the robot (motions mirrored).
    """

    yaw: float = 0.0

    @property
    def R(self) -> np.ndarray:
        """3x3 rotation mapping WebXR vectors into world vectors."""
        return rpy_to_matrix(0.0, 0.0, self.yaw) @ WEBXR_TO_WORLD

    def vector(self, v) -> np.ndarray:
        """A WebXR direction/displacement in world axes."""
        return self.R @ np.asarray(v, dtype=float).reshape(3)

    def pose(self, pose: Pose | list[float]) -> Pose:
        """A WebXR pose (``[x, y, z, qx, qy, qz, qw]`` or :class:`Pose`) in the world frame.

        The rotation is conjugated (``R @ Rxr @ R.T``), so the controller's own axes are
        relabelled too: a relative controller rotation maps to the same physical rotation
        in the robot world.
        """
        p = pose if isinstance(pose, Pose) else Pose.from_list(pose)
        R = self.R
        return Pose(R @ p.position, matrix_to_quat(R @ p.rotation @ R.T))


@dataclass
class ClutchMapper:
    """Clutched (relative) pose mapping for one arm.

    On clutch press, capture the controller pose ``C0`` and the TCP pose ``T0`` (world).
    While held::

        target.position = T0.position + scale * R_align @ (C.position - C0.position)
        target.rotation = (R_align @ C.R @ C0.R^T @ R_align^T) @ T0.R

    ``R_align`` maps the input-device frame into the robot world frame. On release the
    target is held (the robot stays where it is) and the controller can be repositioned.
    After :meth:`reset` the clutch must be released once before it can re-engage (used by
    re-homing, so a still-held grip does not fight the homing motion).
    """

    scale: float = 1.0
    align: np.ndarray = field(default_factory=lambda: np.eye(3))
    rotation: bool = True
    engaged: bool = False
    target: Pose | None = None
    _c0: Pose | None = None
    _t0: Pose | None = None
    _armed: bool = True

    def update(self, clutch: bool, controller: Pose | None, tcp: Pose) -> Pose | None:
        """Advance one sample. Returns the target to command now, or None while disengaged.

        ``controller`` is the device pose in its own frame (None = tracking lost, which
        releases the clutch, as on the real kit); ``tcp`` is the current TCP in world.
        """
        if not clutch or controller is None:
            self.engaged = False
            self._armed = self._armed or not clutch
            return None
        if not self.engaged:
            if not self._armed:
                return None
            self._c0, self._t0, self.engaged = controller, tcp, True
        assert self._c0 is not None and self._t0 is not None
        A = np.asarray(self.align, dtype=float)
        pos = self._t0.position + self.scale * (A @ (controller.position - self._c0.position))
        if self.rotation:
            dR = A @ controller.rotation @ self._c0.rotation.T @ A.T
            quat = matrix_to_quat(dR @ self._t0.rotation)
        else:
            quat = self._t0.quat
        self.target = Pose(pos, quat)
        return self.target

    def reset(self) -> None:
        """Disengage; the clutch must be released before it engages again."""
        self.engaged = False
        self._armed = False
