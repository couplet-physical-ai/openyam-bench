"""Backend-independent arm controller: turns SDK commands into per-tick targets.

Runs on the server's control thread once per control period. For each arm the current
*mode* becomes an :class:`ArmCommand`:

- ``hold``        keep the last target
- ``servo``       the streamed joint (or IK-solved pose) target, applied as sent
- ``trajectory``  sample a time-parametrized :class:`Trajectory`
- ``velocity``    integrate a joint velocity command (until changed or its own timeout)
- ``effort``      joint torques passed through (simulation)

NO LIMITS (CONTRACT.md): nothing here clamps, rate-limits, bounds or
latches anything. Commands pass through exactly as sent; safety belongs to the controls
layer (the operator's controller or policy), never to the server.
"""

from __future__ import annotations

import itertools
from concurrent.futures import Future
from dataclasses import dataclass

import numpy as np

from ..control.kinematics import Chain
from ..control.trajectory import Trajectory
from ..description import ArmDescription
from ..geometry import Pose
from .backend import ArmCommand, JointReading

__all__ = ["ArmController", "MotionError"]

_motion_ids = itertools.count(1)


class MotionError(RuntimeError):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code


@dataclass
class _Motion:
    id: int
    traj: Trajectory
    t0: float
    future: Future


class ArmController:
    """Mode state machine for one arm. All methods run on the control thread."""

    def __init__(self, desc: ArmDescription):
        self.desc = desc
        self.side = desc.side
        self.chain: Chain = desc.chain()
        self.base: Pose = desc.base
        self.mode = "hold"
        self.q_target = np.asarray(desc.home, dtype=float)
        self.dq_target = np.zeros(6)
        self.vel_cmd = np.zeros(6)
        self.vel_deadline = np.inf
        self.tau_cmd: np.ndarray | None = None
        self.motion: _Motion | None = None
        self.gripper_target = float(desc.home_gripper)
        self.gripper_torque = float(desc.gripper.feedforward_torque)
        self.last: JointReading | None = None
        self._initialized = False

    # --- inputs (called via the server job queue) -----------------------------------
    def servo_joints(self, q: np.ndarray) -> None:
        q = np.asarray(q, dtype=float).reshape(6)
        self._preempt("servo")
        self.q_target = q.copy()
        self.dq_target = np.zeros(6)
        self.mode = "servo"

    def servo_pose(self, pose_world: Pose) -> np.ndarray:
        seed = self.q_target if self.mode == "servo" else (self.last.q if self.last is not None else self.q_target)
        r = self.chain.ik(self.base.inverse() @ pose_world, seed, restarts=0, max_iters=60)
        self.servo_joints(r.q)
        return r.q

    def set_velocity(self, dq: np.ndarray, now: float, timeout: float | None) -> None:
        self._preempt("velocity")
        if self.mode != "velocity" and self.last is not None:
            self.q_target = self.last.q.copy()
        self.vel_cmd = np.asarray(dq, dtype=float).reshape(6).copy()
        self.vel_deadline = now + timeout if timeout is not None else np.inf
        self.mode = "velocity"

    def set_effort(self, tau: np.ndarray) -> None:
        self._preempt("effort")
        self.tau_cmd = np.asarray(tau, dtype=float).reshape(6).copy()
        self.mode = "effort"

    def start_trajectory(self, traj: Trajectory, now: float) -> _Motion:
        if traj.dof != 6:
            raise MotionError("bad_request", f"trajectory must have 6 joints, got {traj.dof}")
        self._preempt("trajectory")
        m = _Motion(next(_motion_ids), traj, now, Future())
        m.future.set_running_or_notify_cancel()
        self.motion = m
        self.mode = "trajectory"
        return m

    def stop(self) -> None:
        """Hold the current measured position."""
        self._preempt("stop")
        self.mode = "hold"
        if self.last is not None:
            self.q_target = self.last.q.copy()

    def cancel(self, motion_id: int) -> bool:
        if self.motion is not None and self.motion.id == motion_id:
            self.stop()
            return True
        return False

    def set_gripper(self, position: float, torque: float | None = None) -> None:
        self.gripper_target = float(position)
        if torque is not None:
            self.gripper_torque = float(torque)

    def _preempt(self, why: str) -> None:
        if self.motion is not None:
            if not self.motion.future.done():
                self.motion.future.set_exception(MotionError("cancelled", f"motion {self.motion.id} preempted by {why}"))
            self.motion = None
        self.tau_cmd = None

    # --- per-tick update ------------------------------------------------------------
    def update(self, reading: JointReading, now: float, dt: float) -> ArmCommand:
        self.last = reading
        if not self._initialized:
            self.q_target = reading.q.copy()
            self.gripper_target = float(reading.gripper_q)
            self._initialized = True
        dq_ff = np.zeros(6)
        mode = "position"
        tau = None
        if self.mode == "trajectory" and self.motion is not None:
            m = self.motion
            q, dq = m.traj.sample(now - m.t0)
            self.q_target, dq_ff = q, dq
            if now - m.t0 >= m.traj.duration:
                self.motion = None
                self.mode = "hold"
                if not m.future.done():
                    m.future.set_result({"motion_id": m.id, "duration": m.traj.duration, "q": q.tolist()})
        elif self.mode == "velocity":
            if now > self.vel_deadline:
                self.vel_cmd = np.zeros(6)
                self.mode = "hold"
            self.q_target = self.q_target + self.vel_cmd * dt
            dq_ff = self.vel_cmd.copy()
            mode = "velocity"
        elif self.mode == "effort" and self.tau_cmd is not None:
            mode = "effort"
            tau = self.tau_cmd
            self.q_target = reading.q.copy()
        self.dq_target = dq_ff
        return ArmCommand(mode=mode, q=self.q_target.copy(), dq=dq_ff, tau=tau, gripper_q=self.gripper_target, gripper_torque=self.gripper_torque)

    # --- derived ----------------------------------------------------------------------
    def tcp_base(self, q: np.ndarray) -> Pose:
        return self.chain.fk(q)

    def tcp_world(self, q: np.ndarray) -> Pose:
        return self.base @ self.chain.fk(q)

    def grasped(self) -> bool:
        """Closing but stopped short of the target: something is between the fingers."""
        r = self.last
        if r is None:
            return False
        g = self.desc.gripper
        closing = self.gripper_target < r.gripper_q - g.error_threshold
        stalled = abs(r.gripper_dq) < 0.005
        return bool(closing and stalled and r.gripper_q > 0.002)
