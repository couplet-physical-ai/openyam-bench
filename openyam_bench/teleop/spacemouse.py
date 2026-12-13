"""3Dconnexion SpaceMouse teleop: integrate the 6-DoF twist into a TCP target, stream it.

Needs the optional ``pyspacemouse>=2`` package (``pip install 'openyam-bench[teleop]'``) and
read access to the HID device (udev rule on Linux). The device is opened in its ROS axis
convention (x forward, y left, z up), so with the operator standing behind the bench, pushing
the cap away moves the TCP forward (+x world). Left button toggles the gripper, right button
switches arm.

NO LIMITS (CONTRACT): targets are integrated and streamed as is; nothing clamps them.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from collections.abc import Sequence

import numpy as np

from ..description import ARM_SIDES
from ..geometry import Pose, axis_angle_to_matrix, matrix_to_quat
from .keyboard import Action

__all__ = ["SpaceMouseTeleop", "run_spacemouse"]


@dataclass
class SpaceMouseTeleop:
    """Twist -> TCP target integration and button logic for one active arm (pure).

    ``axes`` are ``(x, y, z, roll, pitch, yaw)`` in -1..1, world-aligned. ``deadband``
    filters the cap's rest noise (an input filter, not a robot limit).
    """

    targets: dict[str, Pose]
    arm: str = "left"
    lin_speed: float = 0.15  # m/s at full deflection
    ang_speed: float = 0.8  # rad/s at full deflection
    deadband: float = 0.03
    closed: dict[str, bool] = field(default_factory=lambda: {s: False for s in ARM_SIDES})
    _buttons: tuple[int, ...] = ()

    def step(self, axes: Sequence[float], buttons: Sequence[int], dt: float) -> list[Action]:
        """Advance by ``dt`` seconds; returns the actions to apply (move/gripper/select)."""
        actions: list[Action] = []
        b = tuple(int(x) for x in buttons)
        prev = self._buttons + (0,) * max(0, len(b) - len(self._buttons))
        self._buttons = b
        if len(b) > 0 and b[0] and not prev[0]:
            self.closed[self.arm] = not self.closed[self.arm]
            actions.append(Action("gripper", (self.arm,)))
        if len(b) > 1 and b[1] and not prev[1]:
            self.arm = "right" if self.arm == "left" else "left"
            actions.append(Action("select", (self.arm,)))
            return actions
        a = np.asarray(axes, dtype=float).reshape(6)
        a = np.where(np.abs(a) < self.deadband, 0.0, a)
        if not a.any():
            return actions
        p = self.targets[self.arm]
        w = a[3:] * self.ang_speed * dt
        R = axis_angle_to_matrix(w, float(np.linalg.norm(w))) @ p.rotation
        self.targets[self.arm] = Pose(p.position + a[:3] * self.lin_speed * dt, matrix_to_quat(R))
        actions.append(Action("move", (self.arm,)))
        return actions


def _open_device():
    try:
        import pyspacemouse
        from pyspacemouse import AxisConvention
    except ImportError as e:
        raise ImportError(
            "SpaceMouse teleop needs pyspacemouse>=2: pip install 'pyspacemouse>=2' "
            "(or 'openyam-bench[teleop]'), plus the hidapi system library and a udev rule for the device"
        ) from e
    return pyspacemouse.open(axis_convention=AxisConvention.ROS)


def run_spacemouse(bench, arm: str = "left", rate_hz: float = 60.0, lin_speed: float = 0.15, ang_speed: float = 0.8) -> None:
    """Drive ``bench`` (a sync :class:`~openyam_bench.Bench`) with a SpaceMouse until ctrl-c."""
    dev = _open_device()
    st = bench.refresh()
    tele = SpaceMouseTeleop({s: st.arm(s).tcp for s in ARM_SIDES}, arm=arm, lin_speed=lin_speed, ang_speed=ang_speed)
    for s in ARM_SIDES:
        g = bench.description.arms[s].gripper
        tele.closed[s] = st.arm(s).gripper.target < (g.open + g.closed) / 2
    period = 1.0 / rate_hz
    last = time.monotonic()
    try:
        while True:
            t0 = time.monotonic()
            state, seen = dev.read(), None
            for _ in range(32):  # drain queued HID reports so the twist is the newest one
                if state.t == seen:
                    break
                seen = state.t
                state = dev.read()
            dt, last = t0 - last, t0
            axes = (state.x, state.y, state.z, state.roll, state.pitch, state.yaw)
            for a in tele.step(axes, list(state.buttons), dt):
                s = a.arms[0]
                if a.kind == "move":
                    bench.arms[s].servo_to(tele.targets[s])
                elif a.kind == "gripper":
                    g = bench.description.arms[s].gripper
                    bench.arms[s].gripper.set(g.closed if tele.closed[s] else g.open, wait=False)
                elif a.kind == "select":
                    tele.targets[s] = bench.refresh().arm(s).tcp
                    print(f"spacemouse -> {s} arm", flush=True)
            time.sleep(max(0.0, period - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        dev.close()
