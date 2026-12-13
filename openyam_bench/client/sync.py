"""Blocking SDK (the default): ``bench = openyam_bench.connect("gpu-box")``.

Thin wrappers around :mod:`openyam_bench.client.aio`; a private event loop runs on a
daemon thread, so this works in scripts, notebooks and inside other event loops alike.
State properties (``bench.left.q``, ``bench.left.tcp``, ``bench.right.gripper.width``) read
a local copy kept fresh by a background 100 Hz stream: no round trip per access.
"""

from __future__ import annotations

import asyncio
import concurrent.futures
import contextlib
import functools
import threading
import time
from typing import Any, Iterator, Sequence

import numpy as np

from ..control.trajectory import Trajectory
from ..geometry import Pose
from ..types import ArmState, CameraFrame, GripperState, PropState, RobotState
from .aio import AsyncArm, AsyncBench, AsyncCamera, AsyncGripper, Motion as _AMotion, PoseLike

__all__ = ["Bench", "Arm", "Gripper", "Camera", "Cameras", "World", "Sim", "Motion"]


def _discard(coro) -> None:
    """Close a coroutine that will never run, so it is not reported as never awaited."""
    with contextlib.suppress(Exception):
        coro.close()


class _Job:
    __slots__ = ("coro", "fut", "task")

    def __init__(self, coro):
        self.coro = coro
        self.fut: concurrent.futures.Future = concurrent.futures.Future()
        self.task: asyncio.Task | None = None  # set on the loop thread once the coroutine starts


class _Loop:
    """Private event loop on a daemon thread.

    ``run()``/``submit()`` hand a coroutine to the loop; ``stop()`` shuts it down: no new work
    is accepted, the loop thread cancels every task (waiting at most ``timeout``), closes the
    loop and exits, and ``stop()`` joins it (at most ``timeout`` + 1 s). Shutdown runs on the
    loop thread itself, and accepting work and stopping share one lock, so a call racing
    ``stop()`` from any thread always ends: it either finished before the stop or raises
    ``ConnectionError``. It never hangs, never gets ``RuntimeError: Event loop is closed``, and a
    coroutine that never started is closed rather than leaked. ``stop()`` is idempotent and safe
    from any thread, concurrently, including the loop thread. If the loop thread is stuck in a
    blocking callback, ``stop()`` still returns in time and releases every waiting caller. The
    loop then closes itself once the callback returns.
    """

    _JOIN_MARGIN = 1.0  # s on top of the cancel budget for the loop thread to close and exit

    def __init__(self):
        self.loop = asyncio.new_event_loop()
        self._lock = threading.RLock()
        self._jobs: set[_Job] = set()  # accepted, not yet settled
        self._stopped = False  # monotonic: once True, no new work is accepted
        self._draining = False  # loop thread only: shutdown in progress
        self._budget = 2.0  # s the loop thread waits for cancelled tasks to finish
        self.thread = threading.Thread(target=self._main, daemon=True, name="openyam-client")
        self.thread.start()

    # caller side -------------------------------------------------------------------------
    def submit(self, coro) -> concurrent.futures.Future:
        """Schedule ``coro`` on the loop and return its future without blocking. Raises
        ``ConnectionError`` (and closes ``coro``) once stopped. A future that is not done when
        the loop stops is cancelled. Cancelling the future cancels the task."""
        if not asyncio.iscoroutine(coro):
            raise TypeError(f"a coroutine object is required, got {type(coro).__name__}")
        with self._lock:
            if self._stopped or self.loop.is_closed():
                _discard(coro)
                raise ConnectionError("this bench connection is closed")
            job = _Job(coro)
            self._jobs.add(job)
            job.fut.add_done_callback(functools.partial(self._on_future_done, job))
            self.loop.call_soon_threadsafe(self._start, job)  # cannot fail: open, and close takes the lock
        return job.fut

    def run(self, coro, timeout: float | None = None):
        """Run ``coro`` on the loop and block for its result (``TimeoutError`` after ``timeout``
        s, which also cancels it). Raises ``ConnectionError`` if the loop is or gets stopped."""
        if threading.current_thread() is self.thread:
            _discard(coro)
            raise RuntimeError("a blocking bench call from the bench's own event loop would deadlock; await bench.aio instead")
        fut = self.submit(coro)
        try:
            return fut.result(timeout)
        except concurrent.futures.CancelledError:
            if self._stopped:  # cancelled by stop(): the connection is gone, say so
                raise ConnectionError("this bench connection was closed") from None
            raise
        except BaseException:
            fut.cancel()  # a timed-out (or interrupted) call must not keep running on its own
            raise

    def stop(self, timeout: float = 2.0) -> None:
        timeout = max(0.0, float(timeout))
        on_loop = threading.current_thread() is self.thread
        with self._lock:
            if not self._stopped:
                self._stopped = True
                self._budget = timeout
                if not self.loop.is_closed():
                    if on_loop:
                        self._halt()
                    else:
                        self.loop.call_soon_threadsafe(self._halt)
        if on_loop:  # cannot join ourselves: the loop thread shuts down once this callback returns
            return
        self.thread.join(timeout + self._JOIN_MARGIN)
        if self.thread.is_alive():  # stuck in a blocking callback: release every waiting caller now
            with self._lock:
                jobs = list(self._jobs)
            for job in jobs:
                job.fut.cancel()

    def _on_future_done(self, job: _Job, fut: concurrent.futures.Future) -> None:
        if not fut.cancelled():
            return
        if threading.current_thread() is self.thread:
            self._cancel_task(job)
            return
        with self._lock:
            if not self.loop.is_closed():
                self.loop.call_soon_threadsafe(self._cancel_task, job)

    # loop thread --------------------------------------------------------------------------
    def _main(self) -> None:
        try:
            self.loop.run_forever()
        finally:
            with self._lock:
                self._stopped = True  # also when run_forever died on its own
            self._draining = True
            try:
                self._drain(self._budget)
            finally:
                with self._lock:  # nothing new is accepted, and the loop runs no more callbacks
                    jobs, self._jobs = list(self._jobs), set()
                for job in jobs:  # outside the lock: cancel() runs the futures' done callbacks
                    if job.task is None:  # accepted but never started
                        _discard(job.coro)
                    job.fut.cancel()
                with self._lock:  # callers check is_closed() under the lock before scheduling
                    with contextlib.suppress(Exception):
                        self.loop.close()

    def _drain(self, budget: float) -> None:
        """Cancel every task, including ones started during the cancel, and wait (bounded)
        for them. Async generators are finalized next if time is left."""
        loop = self.loop
        deadline = time.monotonic() + budget

        async def cancel_rest():
            me = asyncio.current_task()
            while True:
                rest = [t for t in asyncio.all_tasks() if t is not me]
                if not rest:
                    return
                for t in rest:
                    t.cancel()
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    await asyncio.sleep(0)  # one pass so the cancelled tasks can unwind
                    return
                await asyncio.wait(rest, timeout=remaining)

        async def close_asyncgens():
            remaining = deadline - time.monotonic()
            if remaining > 0:
                t = loop.create_task(loop.shutdown_asyncgens())
                done, _ = await asyncio.wait({t}, timeout=remaining)
                if not done:
                    t.cancel()

        for step in (cancel_rest, close_asyncgens):
            try:
                loop.run_until_complete(step())
            except Exception:  # noqa: BLE001 - e.g. foreign code stopped the loop mid-drain
                pass

    def _halt(self) -> None:
        if not self._draining:
            self.loop.stop()

    def _start(self, job: _Job) -> None:
        if self._stopped or job.fut.cancelled():  # stop() or the caller won the race: never start
            with self._lock:
                self._jobs.discard(job)
            _discard(job.coro)
            job.fut.cancel()
            return
        job.task = self.loop.create_task(job.coro)
        job.task.add_done_callback(functools.partial(self._settle, job))

    def _settle(self, job: _Job, task: asyncio.Task) -> None:
        with self._lock:
            self._jobs.discard(job)
        if task.cancelled():
            job.fut.cancel()
            return
        exc = task.exception()
        if not job.fut.set_running_or_notify_cancel():  # the caller gave up
            return
        if exc is None:
            job.fut.set_result(task.result())
        else:
            job.fut.set_exception(exc)

    @staticmethod
    def _cancel_task(job: _Job) -> None:
        if job.task is not None and not job.task.done():
            job.task.cancel()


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
        self._close_lock = threading.Lock()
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
        """Close the connection and its loop thread. Idempotent and safe from any thread:
        concurrent calls wait (bounded) for the one that is closing, then return."""
        if threading.current_thread() is self._l.thread:  # from a loop callback: no graceful close
            self._l.stop()
            return
        with self._close_lock:
            try:
                if not self._l._stopped:
                    with contextlib.suppress(ConnectionError):  # the loop was stopped under us
                        self._l.run(self.aio.close(), timeout=5)
            finally:
                self._l.stop()  # idempotent; joins (bounded) a stop already in progress

    @property
    def closed(self) -> bool:
        """True once closed or once the server connection dropped (it never re-opens)."""
        return self._l._stopped or self.aio._t.closed.is_set()

    def __enter__(self) -> "Bench":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def __repr__(self) -> str:
        return repr(self.aio)
