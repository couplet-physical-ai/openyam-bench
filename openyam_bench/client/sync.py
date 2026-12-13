"""Blocking SDK (the default): ``bench = openyam_bench.connect("gpu-box")``.

Thin wrappers around :mod:`openyam_bench.client.aio`; a private event loop runs on a
daemon thread, so this works in scripts, notebooks and inside other event loops alike.
State properties (``bench.left.q``, ``bench.left.tcp``, ``bench.right.gripper.width``) read
a local copy kept fresh by a background 100 Hz stream: no round trip per access.
"""

from __future__ import annotations

import asyncio
import contextlib
import threading
from typing import Any, Iterator, Sequence

import numpy as np

from ..control.trajectory import Trajectory
from ..geometry import Pose
from ..types import ArmState, CameraFrame, GripperState, PropState, RobotState
from .aio import AsyncArm, AsyncBench, AsyncCamera, AsyncGripper, Motion as _AMotion, PoseLike

__all__ = ["Bench", "Arm", "Gripper", "Camera", "Cameras", "World", "Sim", "Motion"]


class _Loop:
    def __init__(self):
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self.loop.run_forever, daemon=True, name="openyam-client")
        self.thread.start()

    def run(self, coro, timeout: float | None = None):
        return asyncio.run_coroutine_threadsafe(coro, self.loop).result(timeout)

    def stop(self):
        self.loop.call_soon_threadsafe(self.loop.stop)


class Motion:
    """Handle to a motion started with ``wait=False``: ``.wait()``, ``.cancel()``."""

    def __init__(self, loop: _Loop, m: _AMotion):
        self._l, self._m = loop, m
        self.id, self.arm, self.duration = m.id, m.arm, m.duration

    def wait(self, timeout: float | None = None) -> dict:
        return self._l.run(self._m.wait(timeout))

    def cancel(self) -> bool:
        return self._l.run(self._m.cancel())

    def __repr__(self) -> str:
        return repr(self._m)


def _wrap(loop: _Loop, r):
    return Motion(loop, r) if isinstance(r, _AMotion) else r


class Gripper:
    """``bench.left.gripper``: ``open()``, ``close(torque=…)``, ``set(position)``, ``set_width(w)``."""

    def __init__(self, loop: _Loop, g: AsyncGripper, arm: "Arm"):
        self._l, self._g, self._arm = loop, g, arm

    @property
    def state(self) -> GripperState:
        return self._arm.state.gripper

    @property
    def position(self) -> float:
        """``finger_joint1``, m per finger (Anvil command units)."""
        return self.state.position

    @property
    def width(self) -> float:
        """Jaw opening, m."""
        return self.state.width

    @property
    def grasped(self) -> bool:
        return self.state.grasped

    def open(self, *, wait: bool = True, timeout: float = 3.0) -> dict:
        return self._l.run(self._g.open(wait=wait, timeout=timeout))

    def close(self, *, torque: float | None = None, wait: bool = True, timeout: float = 3.0) -> dict:
        """Close with squeeze (Anvil -0.003). ``torque`` N*m caps the squeeze (default 0.8)."""
        return self._l.run(self._g.close(torque=torque, wait=wait, timeout=timeout))

    def set(self, position: float, *, torque: float | None = None, wait: bool = True, timeout: float = 3.0) -> dict:
        return self._l.run(self._g.set(position, torque=torque, wait=wait, timeout=timeout))

    def set_width(self, width: float, *, torque: float | None = None, wait: bool = True, timeout: float = 3.0) -> dict:
        return self._l.run(self._g.set_width(width, torque=torque, wait=wait, timeout=timeout))

    def __repr__(self) -> str:
        s = self.state
        return f"<Gripper {self._arm.side} width={s.width * 1000:.1f} mm target={2 * s.target * 1000:.1f} mm grasped={s.grasped}>"


class Arm:
    """``bench.left`` / ``bench.right``: one OpenYAM arm with its gripper."""

    def __init__(self, loop: _Loop, a: AsyncArm, bench: "Bench"):
        self._l, self._a, self._bench = loop, a, bench
        self.side = a.side
        self.gripper = Gripper(loop, a.gripper, self)

    # state (instant reads of the background-streamed state) -------------------------
    @property
    def state(self) -> ArmState:
        return self._bench.state.arm(self.side)

    @property
    def q(self) -> np.ndarray:
        """Joint positions ``joint1..joint6``, rad."""
        return self.state.q

    @property
    def dq(self) -> np.ndarray:
        return self.state.dq

    @property
    def tau(self) -> np.ndarray:
        return self.state.tau

    @property
    def tcp(self) -> Pose:
        """TCP (``follower_x_hand_tcp``) in the world frame, like ``/ee_pose_{left,right}``."""
        return self.state.tcp

    @property
    def joint_names(self) -> list[str]:
        return self._a.joint_names

    @property
    def description(self):
        return self._a.description

    @property
    def chain(self):
        return self._a.chain

    @property
    def base(self) -> Pose:
        return self._a.base

    def fk(self, q: Sequence[float], frame: str = "world") -> Pose:
        return self._a.fk(q, frame)

    def ik(self, pose: PoseLike, *, frame: str = "world", seed: Sequence[float] | None = None) -> dict:
        """Server-side IK (same solver as ``move_to``). Use ``chain.ik`` for local solves."""
        return self._l.run(self._a.ik(pose, frame=frame, seed=seed))

    # motion ----------------------------------------------------------------------------
    def move_joints(self, q: Sequence[float], *, duration: float | None = None, speed: float | None = None, accel: float | None = None, wait: bool = True) -> Motion | dict:
        """Smooth min-jerk joint move; blocks until done unless ``wait=False`` (returns a
        :class:`Motion`). ``duration`` s exactly, or peak ``speed`` rad/s (default 1.0)."""
        return _wrap(self._l, self._l.run(self._a.move_joints(q, duration=duration, speed=speed, accel=accel, wait=wait)))

    def move_to(self, pose: PoseLike, *, frame: str = "world", linear: bool = False, duration: float | None = None, speed: float | None = None, lin_speed: float | None = None, wait: bool = True) -> Motion | dict:
        """Move the TCP to ``pose`` (world frame by default). ``linear=True``: straight line
        at peak ``lin_speed`` m/s (default 0.2); otherwise a joint move at ``speed`` rad/s."""
        return _wrap(self._l, self._l.run(self._a.move_to(pose, frame=frame, linear=linear, duration=duration, speed=speed, lin_speed=lin_speed, wait=wait)))

    def move_by(self, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0, **kw) -> Motion | dict:
        """Relative TCP move in metres (world axes; ``tool=True`` for tool axes)."""
        return _wrap(self._l, self._l.run(self._a.move_by(dx, dy, dz, **kw)))

    def follow(self, trajectory: Trajectory, *, wait: bool = True, approach: bool = False) -> Motion | dict:
        """Execute a joint trajectory exactly as given (``approach=True`` adds a lead-in move)."""
        return _wrap(self._l, self._l.run(self._a.follow(trajectory, wait=wait, approach=approach)))

    def stop(self) -> None:
        self._l.run(self._a.stop())

    def servo(self, q: Sequence[float]) -> None:
        """Stream a joint target, applied as sent (teleop/policies, 30-500 Hz)."""
        self._l.run(self._a.servo(q))

    def servo_to(self, pose: PoseLike, *, frame: str = "world") -> np.ndarray:
        """Stream a TCP target; IK runs on the server near the current configuration."""
        return self._l.run(self._a.servo_to(pose, frame=frame))

    def set_velocity(self, dq: Sequence[float], *, timeout: float | None = None) -> None:
        self._l.run(self._a.set_velocity(dq, timeout=timeout))

    def set_effort(self, tau: Sequence[float]) -> None:
        self._l.run(self._a.set_effort(tau))

    def __repr__(self) -> str:
        s = self.state
        return f"<Arm {self.side} q={np.round(s.q, 3).tolist()} tcp={s.tcp} mode={s.mode}>"


class Camera:
    def __init__(self, loop: _Loop, c: AsyncCamera):
        self._l, self._c = loop, c
        self.name = c.name
        self.description = c.description

    @property
    def intrinsics(self) -> np.ndarray:
        return self._c.intrinsics

    def read(self, *, depth: bool = False, encoding: str = "raw") -> CameraFrame:
        """One frame: ``.rgb`` (H, W, 3) uint8, ``.depth`` (sim), ``.K``, ``.pose``, ``.t``."""
        return self._l.run(self._c.read(depth=depth, encoding=encoding))

    def stream(self, *, fps: float | None = None, depth: bool = False, encoding: str = "raw") -> Iterator[CameraFrame]:
        """Blocking iterator of the newest frames."""
        agen = self._c.stream(fps=fps, depth=depth, encoding=encoding)
        try:
            while True:
                yield self._l.run(agen.__anext__())
        except StopAsyncIteration:
            return
        finally:
            with contextlib.suppress(Exception):
                self._l.run(agen.aclose(), timeout=5)

    def __repr__(self) -> str:
        return repr(self._c)


class Cameras:
    """``bench.cameras.top``, ``bench.cameras["wrist_l"]``, ``bench.cameras.add(...)``."""

    def __init__(self, loop: _Loop, bench: AsyncBench):
        self._l = loop
        self._a = bench.cameras
        self._cams = {c.name: Camera(loop, c) for c in bench.cameras}

    def add(self, name: str, **kw) -> Camera:
        """Add a camera at runtime (sim): ``mount="world" | "follower_l_hand" | "follower_r_hand"``,
        ``pose`` (optical frame in the mount frame), ``width``, ``height``, ``fx``, ``fy``, ``cx``,
        ``cy`` (px) or ``hfov_deg``, ``fps``, ``depth``. See :meth:`AsyncCameras.add`."""
        cam = Camera(self._l, self._l.run(self._a.add(name, **kw)))
        self._cams[name] = cam
        return cam

    def remove(self, name: str) -> None:
        self._l.run(self._a.remove(name))
        self._cams.pop(name, None)

    def __getattr__(self, name: str) -> Camera:
        try:
            return self.__dict__["_cams"][name]
        except KeyError:
            raise AttributeError(f"no camera {name!r}; have {sorted(self.__dict__['_cams'])}") from None

    def __getitem__(self, name: str) -> Camera:
        return self._cams[name]

    def __iter__(self):
        return iter(self._cams.values())

    def __len__(self) -> int:
        return len(self._cams)

    @property
    def names(self) -> list[str]:
        return list(self._cams)

    def read_all(self, **kw) -> dict[str, CameraFrame]:
        return {n: c.read(**kw) for n, c in self._cams.items()}


class World:
    def __init__(self, loop: _Loop, b: AsyncBench):
        self._l, self._w = loop, b.world

    def list(self) -> list[PropState]:
        return self._l.run(self._w.list())

    def __getitem__(self, name: str) -> PropState:
        return self._l.run(self._w.get(name))

    def spawn(self, name: str, kind: str = "box", **kw) -> PropState:
        return self._l.run(self._w.spawn(name, kind, **kw))

    def remove(self, name: str) -> None:
        self._l.run(self._w.remove(name))

    def set_pose(self, name: str, pose: PoseLike) -> None:
        self._l.run(self._w.set_pose(name, pose))

    def reset(self) -> None:
        self._l.run(self._w.reset())

    def fluid(self, container: str) -> dict:
        return self._l.run(self._w.fluid(container))


class Sim:
    def __init__(self, loop: _Loop, b: AsyncBench):
        self._l, self._s = loop, b.sim

    def info(self) -> dict:
        return self._l.run(self._s.info())

    @property
    def time(self) -> float:
        return self._l.run(self._s.time())

    def pause(self) -> dict:
        return self._l.run(self._s.pause())

    def realtime(self, rate: float = 1.0) -> dict:
        return self._l.run(self._s.realtime(rate))

    def fast(self) -> dict:
        return self._l.run(self._s.fast())

    def step(self, n: int = 1) -> dict:
        return self._l.run(self._s.step(n))

    def reset(self, seed: int | None = None, *, home: bool = True) -> dict:
        return self._l.run(self._s.reset(seed, home=home))


class Bench:
    """The bench (sync). Attributes: ``left``, ``right``, ``cameras``, ``world``, ``sim``."""

    def __init__(self, loop: _Loop, abench: AsyncBench):
        self._l = loop
        self.aio = abench  # the async twin, for advanced use
        self.description = abench.description
        self.left = Arm(loop, abench.left, self)
        self.right = Arm(loop, abench.right, self)
        self.arms = {"left": self.left, "right": self.right}
        self.cameras = Cameras(loop, abench)
        self.world = World(loop, abench)
        self.sim = Sim(loop, abench)

    @property
    def backend(self) -> str:
        return self.aio.backend

    @property
    def simulated(self) -> bool:
        return self.aio.simulated

    @property
    def state(self) -> RobotState:
        """Latest :class:`RobotState` (background stream; ``refresh()`` for a fresh read)."""
        return self._l.run(self.aio.state())

    def refresh(self) -> RobotState:
        return self._l.run(self.aio.state(fresh=True))

    @property
    def state_names(self) -> list[str]:
        return self.aio.state_names

    def home(self, *, speed: float | None = None, path: bool = False, wait: bool = True) -> dict:
        """Both arms to Anvil's ready pose (``path=True``: along Anvil's homing waypoints)."""
        return self._l.run(self.aio.home(speed=speed, path=path, wait=wait))

    def dehome(self, *, speed: float | None = None, wait: bool = True) -> dict:
        """Anvil's dehoming: homing path backwards to all-zero joints."""
        return self._l.run(self.aio.dehome(speed=speed, wait=wait))

    def observe(self, **kw) -> dict[str, Any]:
        return self._l.run(self.aio.observe(**kw))

    def act(self, action) -> None:
        self._l.run(self.aio.act(action))

    def start_recording(self, root: str, **kw) -> dict:
        return self._l.run(self.aio.start_recording(root, **kw))

    def stop_recording(self, *, save: bool = True) -> dict:
        return self._l.run(self.aio.stop_recording(save=save))

    @contextlib.contextmanager
    def recording(self, root: str, **kw):
        """``with bench.recording("datasets/pour", task="pour water"): ...`` records one episode
        (keywords as :meth:`AsyncBench.start_recording`)."""
        self.start_recording(root, **kw)
        try:
            yield
        except BaseException:
            self.stop_recording(save=False)
            raise
        else:
            self.last_episode = self.stop_recording(save=True)

    def close(self) -> None:
        try:
            self._l.run(self.aio.close(), timeout=5)
        finally:
            self._l.stop()

    def __enter__(self) -> "Bench":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def __repr__(self) -> str:
        return repr(self.aio)
