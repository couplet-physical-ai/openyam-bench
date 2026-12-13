"""The bench server: one control thread driving a :class:`Backend`, one network thread
speaking ``openyam-bench/1`` over WebSocket.

Threading model (important for Isaac, whose stepping must stay on the main thread):

- :meth:`BenchServer.run` runs the **control loop on the calling thread**: drain queued
  jobs -> read backend -> controllers -> write backend -> ``backend.tick()`` -> publish a
  state snapshot -> render/publish camera frames that are due -> plugins (recorder, ROS).
- The asyncio WebSocket server runs on a daemon thread. Anything that touches the backend
  is shipped to the control thread with :meth:`BenchServer.call` (a thread-safe job queue);
  reads of the latest state never block.

Time modes: ``realtime`` (sim time tracks wall time x ``rate``), ``fast`` (as fast as
possible) and ``paused`` (only ``sim.step`` advances time). Real-robot backends are always
``realtime``.

Cameras: simulators (``"sim"`` in the backend capabilities) render on the control thread,
serialized with physics. Real backends (no ``"sim"``), and backends that set the class
attribute ``async_cameras = True`` (a thread-safe, non-blocking ``read_camera``, e.g. the MuJoCo
twin's own render thread), are read by one thread per camera (:class:`_CameraPump`), never by
the control thread, so a missing, slow or hung camera cannot delay a single control tick; a
frame is only forwarded when its ``t`` changed.

Access: ``BenchServer(token=...)`` requires ``Authorization: Bearer <token>`` on the
WebSocket handshake and rejects browser origins (see :class:`~.net.NetworkServer`); the
default (``token=None``) is the open SDK server, unchanged.

Freshness: a backend may define ``freshness() -> dict`` (cheap, JSON-able, e.g.
``{"joints_age_s": 0.004}``); its result travels in every state as ``extra["freshness"]``.
"""

from __future__ import annotations

import asyncio
import logging
import queue
import threading
import time
from concurrent.futures import Future
from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np

from .. import _version
from ..description import ARM_SIDES, BenchDescription
from ..geometry import Pose
from ..types import ArmState, GripperState, RobotState
from .backend import ArmCommand, Backend
from .controller import ArmController

log = logging.getLogger("openyam_bench.server")

__all__ = ["BenchServer", "Plugin"]


class Plugin:
    """Hook into the control loop (recorder, ROS bridges). Methods run on the control thread."""

    def start(self, server: "BenchServer") -> None: ...

    def on_tick(self, server: "BenchServer", state: RobotState, commands: dict[str, ArmCommand]) -> None: ...

    def close(self) -> None: ...


@dataclass
class _CamSub:
    name: str
    period: float
    next_t: float
    depth: bool
    callback: Callable[[Any], None]  # called on the control thread with a CameraFrame


@dataclass
class _StateSub:
    period: float
    next_t: float
    callback: Callable[[RobotState], None]


class _CameraPump:
    """Reads one camera of a real backend on its own thread and feeds its subscribers.

    ``backend.read_camera`` may block (waiting for the first image) or raise; that only
    delays this camera. Frames are forwarded once per change of ``frame.t`` (no repeats of a
    stale image), at most at each subscriber's rate (wall clock)."""

    def __init__(self, server: "BenchServer", name: str):
        self.server = server
        self.name = name
        self.lock = threading.Lock()  # one backend read of this camera at a time
        self.wake = threading.Event()
        self.stopped = threading.Event()
        self.latest: Any = None
        self.error: str = ""
        self._thread: threading.Thread | None = None

    def ensure_running(self) -> None:
        if self._thread is None and not self.stopped.is_set():
            self._thread = threading.Thread(target=self._run, daemon=True, name=f"openyam-camera-{self.name}")
            self._thread.start()
        self.wake.set()

    def read(self, depth: bool = False, timeout: float = 15.0):
        if not self.lock.acquire(timeout=timeout):
            raise TimeoutError(f"camera {self.name!r} is busy (a read is still waiting on the backend)")
        try:
            return self.server.backend.read_camera(self.name, depth=depth)
        finally:
            self.lock.release()

    def stop(self, timeout: float = 1.0) -> None:
        self.stopped.set()
        self.wake.set()
        if self._thread is not None:
            self._thread.join(timeout)

    def _run(self) -> None:
        last_t = None
        due: dict[int, float] = {}
        backoff = 0.05
        while not self.stopped.is_set():
            subs = {k: s for k, s in list(self.server._cam_subs.items()) if s.name == self.name}
            for k in [k for k in due if k not in subs]:
                del due[k]
            if not subs:
                self.wake.wait(0.25)
                self.wake.clear()
                continue
            period = min(s.period for s in subs.values())
            try:
                frame = self.read(depth=any(s.depth for s in subs.values()))
                backoff = 0.05
            except Exception as e:  # noqa: BLE001
                self.error = f"{type(e).__name__}: {e}"
                self.stopped.wait(backoff)
                backoff = min(1.0, backoff * 2)
                continue
            if frame is None or frame.t == last_t:
                self.stopped.wait(min(period / 2, 0.02))
                continue
            last_t = frame.t
            self.latest = frame
            self.error = ""
            now = time.monotonic()
            for k, s in subs.items():
                if now >= due.get(k, 0.0):
                    due[k] = max(due.get(k, now) + s.period, now)
                    try:
                        s.callback(frame)
                    except Exception:  # noqa: BLE001
                        log.exception("camera subscriber failed")
            wait = min(due.values()) - time.monotonic() if due else period
            self.stopped.wait(min(max(wait, 0.0), 0.25))


@dataclass
class SimClock:
    mode: str = "realtime"  # realtime | fast | paused
    rate: float = 1.0
    seed: int | None = None
    steps: int = 0
    pending_steps: int = 0
    step_futures: list = field(default_factory=list)


class BenchServer:
    def __init__(
        self,
        backend: Backend,
        *,
        host: str = "0.0.0.0",
        port: int = 8765,
        mode: str = "realtime",
        plugins: list[Plugin] | None = None,
        render_hz: float = 0.0,
        token: str | None = None,
        allowed_origins: tuple[str, ...] | list[str] | None = None,
    ):
        self.backend = backend
        #: handshake secret (None = open server, the SDK default); never logged
        self.token = token
        #: browser origins allowed on a protected server (None: none when ``token`` is set)
        self.allowed_origins = tuple(allowed_origins) if allowed_origins is not None else None
        #: cameras read off the control thread (see module docstring): real backends, and any
        #: backend that declares ``async_cameras = True`` (non-blocking, thread-safe read_camera)
        declared = getattr(backend, "async_cameras", None)
        self.async_cameras = bool(declared) if declared is not None else "sim" not in backend.capabilities
        self._pumps: dict[str, _CameraPump] = {}
        fr = getattr(backend, "freshness", None)
        self._freshness: Callable[[], dict] | None = fr if callable(fr) else None
        self._freshness_failed = False
        self.desc: BenchDescription = backend.description
        self.desc.backend = backend.kind
        self.desc.capabilities = sorted(backend.capabilities)
        self.host, self.port = host, port
        self.arms = {s: ArmController(self.desc.arms[s]) for s in ARM_SIDES}
        self.clock = SimClock(mode=mode if "sim" in backend.capabilities else "realtime")
        self.plugins: list[Plugin] = list(plugins or [])
        self.render_hz = render_hz  # GUI redraw rate when no camera is due (0 = only for cameras)
        self._jobs: "queue.SimpleQueue[tuple[Callable[[], Any], Future]]" = queue.SimpleQueue()
        self._state: RobotState | None = None
        self._state_ready = threading.Event()
        self._seq = 0
        self._stop = threading.Event()
        self._cam_subs: dict[int, _CamSub] = {}
        self._state_subs: dict[int, _StateSub] = {}
        self._sub_ids = 0
        self._last_commands: dict[str, ArmCommand] = {}
        self._next_render = 0.0
        self.net: Any = None  # NetworkServer, set by serve()
        self.events: list[Callable[[dict], None]] = []  # event listeners (network thread fan-out)
        # extra protocol ops registered by plugins: name -> async fn(net, conn, **args)
        self.extra_ops: dict[str, Callable[..., Any]] = {}

    # ------------------------------------------------------------------ public API
    @property
    def state(self) -> RobotState:
        if self._state is None:
            self._state_ready.wait(10.0)
        assert self._state is not None, "control loop not running"
        return self._state

    def call(self, fn: Callable[[], Any]) -> Future:
        """Run ``fn`` on the control thread at the next tick boundary; returns a Future."""
        fut: Future = Future()
        self._jobs.put((fn, fut))
        return fut

    def emit(self, event: dict) -> None:
        for cb in list(self.events):
            try:
                cb(event)
            except Exception:  # noqa: BLE001
                log.exception("event listener failed")

    def subscribe_state(self, hz: float, callback: Callable[[RobotState], None]) -> int:
        self._sub_ids += 1
        self._state_subs[self._sub_ids] = _StateSub(1.0 / max(hz, 1e-3), 0.0, callback)
        return self._sub_ids

    def subscribe_camera(self, name: str, hz: float, depth: bool, callback: Callable[[Any], None]) -> int:
        if name not in self.desc.cameras:
            raise KeyError(name)
        self._sub_ids += 1
        self._cam_subs[self._sub_ids] = _CamSub(name, 1.0 / max(hz, 1e-3), 0.0, depth, callback)
        if self.async_cameras:
            self._pump(name).ensure_running()
        return self._sub_ids

    def _pump(self, name: str) -> _CameraPump:
        p = self._pumps.get(name)
        if p is None:
            p = self._pumps.setdefault(name, _CameraPump(self, name))
        return p

    def read_camera(self, name: str, depth: bool = False):
        """One frame of a real backend's camera, read on the CALLING thread (never the
        control thread). Simulators use the control thread instead (see ``net``)."""
        if name not in self.desc.cameras:
            raise KeyError(name)
        return self._pump(name).read(depth=depth)

    def unsubscribe(self, sub_id: int) -> None:
        self._state_subs.pop(sub_id, None)
        self._cam_subs.pop(sub_id, None)

    def stop(self) -> None:
        self._stop.set()

    # ------------------------------------------------------------------ main loop
    def run(self, serve_network: bool = True, ready: threading.Event | None = None) -> None:
        """Start the backend (+ network thread) and run the control loop on this thread."""
        self.backend.start()
        try:
            # the backend may have refined the description (e.g. arm base poses read from the stage)
            for s in ARM_SIDES:
                self.arms[s].base = self.desc.arms[s].base
                self.arms[s].chain = self.desc.arms[s].chain()
            for p in self.plugins:
                p.start(self)
            if serve_network:
                from .net import NetworkServer

                self.net = NetworkServer(self, self.host, self.port)
                self.net.start()
            self._publish(self.backend.read())
            if ready is not None:
                ready.set()
            log.info("openyam-bench server: backend=%s mode=%s ws://%s:%d", self.backend.kind, self.clock.mode, self.host, self.port)
            wall0, sim0 = time.monotonic(), self.backend.now()
            while not self._stop.is_set():
                self._drain_jobs()
                c = self.clock
                if c.mode == "paused" and c.pending_steps <= 0:
                    self._resolve_steps()
                    time.sleep(0.002)
                    wall0, sim0 = time.monotonic(), self.backend.now()
                    continue
                self._tick()
                if c.mode == "paused":
                    c.pending_steps -= 1
                    if c.pending_steps <= 0:
                        self._resolve_steps()
                elif c.mode == "realtime" and self.backend.kind != "anvil":
                    ahead = (self.backend.now() - sim0) / max(c.rate, 1e-6) - (time.monotonic() - wall0)
                    if ahead > 0:
                        time.sleep(ahead)
                    elif ahead < -0.25:  # can't keep up: don't try to catch up in a burst
                        wall0, sim0 = time.monotonic(), self.backend.now()
        finally:
            for p in self.plugins:
                try:
                    p.close()
                except Exception:  # noqa: BLE001
                    log.exception("plugin close failed")
            if self.net is not None:
                self.net.stop()
            for pump in list(self._pumps.values()):
                pump.stop(0.5)
            self.backend.close()

    def run_in_thread(self, serve_network: bool = True) -> threading.Thread:
        """Run the control loop on a daemon thread (mock/anvil backends, tests). Not for Isaac."""
        ready = threading.Event()
        errors: list[BaseException] = []

        def target():
            try:
                self.run(serve_network=serve_network, ready=ready)
            except BaseException as e:  # noqa: BLE001
                errors.append(e)
                if ready.is_set():
                    log.exception("control loop stopped")

        th = threading.Thread(target=target, daemon=True, name="openyam-control")
        th.start()
        deadline = time.monotonic() + 30
        while not ready.wait(0.05):
            if not th.is_alive() or time.monotonic() > deadline:  # run() raised (or hangs): fail now
                err = errors[0] if errors else None
                raise RuntimeError(f"server failed to start: {err}" if err else "server failed to start") from err
        return th

    # ------------------------------------------------------------------ internals
    def _drain_jobs(self) -> None:
        while True:
            try:
                fn, fut = self._jobs.get_nowait()
            except queue.Empty:
                return
            if not fut.set_running_or_notify_cancel():
                continue
            try:
                fut.set_result(fn())
            except BaseException as e:  # noqa: BLE001
                fut.set_exception(e)

    def _resolve_steps(self) -> None:
        futs, self.clock.step_futures = self.clock.step_futures, []
        for f in futs:
            if not f.done():
                f.set_result({"t": self.backend.now(), "steps": self.clock.steps})

    def _tick(self) -> None:
        be = self.backend
        readings = be.read()
        now = be.now()
        dt = be.dt
        commands = {s: self.arms[s].update(readings[s], now, dt) for s in ARM_SIDES}
        be.write(commands)
        be.tick()
        self.clock.steps += 1
        self._last_commands = commands
        state = self._publish(be.read())
        t = be.now()
        # cameras due? (real backends: the camera pumps serve subscribers, not this thread)
        due = [] if self.async_cameras else [s for s in list(self._cam_subs.values()) if t >= s.next_t]
        rendered = False
        if due or (self.render_hz > 0 and t >= self._next_render):
            be.render()
            rendered = True
            self._next_render = t + (1.0 / self.render_hz if self.render_hz > 0 else 0.0)
        if due:
            frames: dict[tuple[str, bool], Any] = {}
            for s in due:
                key = (s.name, s.depth)
                if key not in frames:
                    try:
                        frames[key] = be.read_camera(s.name, depth=s.depth)
                    except Exception:  # noqa: BLE001
                        log.exception("camera %s failed", s.name)
                        frames[key] = None
                s.next_t = max(s.next_t + s.period, t)
                if frames[key] is not None:
                    try:
                        s.callback(frames[key])
                    except Exception:  # noqa: BLE001
                        log.exception("camera subscriber failed")
        del rendered
        for sub in list(self._state_subs.values()):
            if t >= sub.next_t:
                sub.next_t = max(sub.next_t + sub.period, t)
                try:
                    sub.callback(state)
                except Exception:  # noqa: BLE001
                    log.exception("state subscriber failed")
        for p in self.plugins:
            try:
                p.on_tick(self, state, commands)
            except Exception:  # noqa: BLE001
                log.exception("plugin %s failed", type(p).__name__)

    def _publish(self, readings) -> RobotState:
        arms = {}
        for s in ARM_SIDES:
            r = readings[s]
            c = self.arms[s]
            if c.last is None:
                c.last = r
            tcp_b = c.tcp_base(r.q)
            gt = self.backend.tcp_world(s, r.q)
            m = c.motion.id if c.motion is not None else None
            arms[s] = ArmState(
                q=r.q, dq=r.dq, tau=r.tau, q_target=c.q_target.copy(),
                tcp=gt if gt is not None else c.base @ tcp_b, tcp_base=tcp_b,
                gripper=GripperState(r.gripper_q, r.gripper_dq, r.gripper_tau, c.gripper_target, c.grasped()),
                mode=c.mode, motion_id=m,
            )
        self._seq += 1
        extra: dict[str, Any] = {"sim_mode": self.clock.mode, "steps": self.clock.steps}
        if self._freshness is not None:
            try:
                extra["freshness"] = self._freshness()
            except Exception as e:  # noqa: BLE001
                if not self._freshness_failed:
                    log.exception("backend freshness() failed")
                    self._freshness_failed = True
                extra["freshness"] = {"error": f"{type(e).__name__}: {e}"}
        st = RobotState(t=self.backend.now(), seq=self._seq, left=arms["left"], right=arms["right"], extra=extra)
        self._state = st
        self._state_ready.set()
        return st

    # ------------------------------------------------------------------ helpers used by ops
    def latest_commands(self) -> dict[str, ArmCommand]:
        return self._last_commands

    def home_targets(self) -> dict[str, tuple[np.ndarray, float]]:
        return {s: (np.asarray(self.desc.arms[s].home, dtype=float), float(self.desc.arms[s].home_gripper)) for s in ARM_SIDES}

    def world_to_base(self, side: str, pose: Pose) -> Pose:
        return self.arms[side].base.inverse() @ pose

    def info(self) -> dict:
        return {
            "server": _version.__version__,
            "t": self.backend.now(),
            "mode": self.clock.mode,
            "rate": self.clock.rate,
            "seed": self.clock.seed,
            "steps": self.clock.steps,
            "dt": self.backend.dt,
        }
