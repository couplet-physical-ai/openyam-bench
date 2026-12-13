"""The portal runtime: a supervised backend process, one process per camera, one SDK session.

``Runtime(root=..., mode="mock" | "mujoco" | "anvil", config=..., port=0)`` owns:

- a **backend worker** (:mod:`openyam_bench.portal.workers`): the bench server for the mode on
  ``127.0.0.1:<port>`` (``0`` = a free port), guarded by a per-run token and a browser-origin
  check, so neither web pages nor other local users can drive the robot around the portal;
- one **camera worker** per camera, each subscribing to its camera over the SDK socket and
  relaying JPEGs; a camera that stalls, crashes or never delivers affects only its own image;
- a sync :class:`~openyam_bench.client.sync.Bench` connected to the backend (:attr:`bench`), with
  the robot state kept fresh by the SDK's background stream.

A supervisor thread watches all of it: process exits, a startup deadline, worker heartbeats
(camera workers report every 0.5 s even while their camera is silent) and a ``portal.ping``
round trip through the backend's control thread. Failed workers are reaped and restarted with
capped exponential backoff, so the portal reconnects on its own when the robot comes back.
Every (re)connection gets a new random ``epoch``; nothing is replayed on reconnection (a new
backend never commands motion until asked, old :class:`Bench` objects are closed).
:meth:`reconnect` restarts the backend at once and re-reads the config (after the doctor fixed it).

Freshness: :meth:`frame`, :meth:`jpeg` and :meth:`sample` return only data younger than the
staleness bounds, delivered by a worker that is still alive in a session that is still open: a
camera worker's death or the end of the backend session drops its frames at once (reader threads
see the end of the stream the moment the process dies), not when they age out. When the backend
reports ``freshness()`` (real robot; core puts it in every state as ``extra["freshness"]``),
joint data older than the bound or a dropped robot link count as disconnected even though the
backend process is fine, a camera the backend calls stale or erroring is not live even if its
last frames still flow, robot faults reach ``detail``, and the whole report is ``snapshot()["health"]``.
Real-robot frames are aged from the backend's own receipt stamp (same host monotonic clock).

Process hygiene: children run in their own sessions, receive SIGTERM when the supervisor thread
dies (``PR_SET_PDEATHSIG``) and exit on stdin EOF; stopping is EOF + SIGTERM, then SIGKILL of the
process group, and every child is waited for (no zombies). ``root/workers.json`` lists the live
pids (``null`` for a worker that is down) for diagnostics and acceptance checks.

Nothing here adds motion limits, clamps, workspace bounds, rate limits or latches (CONTRACT);
physical safety lives in the operator controls layer, not in the runtime.
"""

from __future__ import annotations

import asyncio
import json
import logging
import math
import os
import random
import secrets
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any, Callable

import numpy as np

from .. import protocol as P
from .._version import __version__
from ..description import BenchDescription, default_description
from ..geometry import Pose
from ..types import CameraFrame, RobotState
from . import workers as W

__all__ = ["Runtime", "MODES", "CAMERA_ORDER", "default_description"]

log = logging.getLogger("openyam_bench.portal.runtime")

MODES = ("mock", "mujoco", "anvil")
CAMERA_ORDER = ("top", "wrist_l", "wrist_r")
_DEFAULT_CAMERA_HZ = {"mock": 15.0, "mujoco": 10.0, "anvil": 30.0}
_HEALTHY_RESET_S = 30.0  # a worker that stayed healthy this long forgets its past failures
_PKG_PARENT = str(Path(__file__).resolve().parents[2])


def _describe(e: BaseException) -> str:
    text = f"{type(e).__name__}: {e}" if str(e) else type(e).__name__
    return text[:500]


def _jsonable(x: Any) -> Any:
    """Plain JSON (ndarray -> lists, numpy scalars -> numbers, NaN/inf -> null)."""
    if isinstance(x, dict):
        return {str(k): _jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    if isinstance(x, np.ndarray):
        return _jsonable(x.tolist())
    if isinstance(x, np.generic):
        return _jsonable(x.item())
    if isinstance(x, float):
        return x if math.isfinite(x) else None
    if isinstance(x, (bytes, bytearray)):
        return None
    return x


class _Worker:
    """One child process and the threads that read its stdout (messages) and stderr (log)."""

    def __init__(self, role: str, argv: list[str], cfg: dict, env: dict, cwd: str,
                 on_message: Callable[["_Worker", dict], None], on_exit: Callable[["_Worker"], None] | None = None):
        self.role = role
        self.eof = False  # its message stream ended: the process is gone (or broken)
        self.proc = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                     env=env, cwd=cwd, start_new_session=True, close_fds=True)
        self.pid = self.proc.pid
        self.started = time.monotonic()
        self.last_msg = self.started
        self.ready_port: int | None = None
        self.detail = ""
        self.state = "starting"
        self.protocol_error: str | None = None
        self.first_frame: float | None = None
        self.stderr_tail: deque[str] = deque(maxlen=40)
        try:  # the config carries the token: pipe only, never argv/env/logs
            assert self.proc.stdin is not None
            self.proc.stdin.write((json.dumps(cfg) + "\n").encode())
            self.proc.stdin.flush()
        except (OSError, ValueError):
            pass  # died at once: poll() reports it
        self._threads = [
            threading.Thread(target=self._read_messages, args=(on_message, on_exit), daemon=True, name=f"portal-{role}-out"),
            threading.Thread(target=self._read_log, daemon=True, name=f"portal-{role}-err"),
        ]
        for t in self._threads:
            t.start()

    # -- readers ------------------------------------------------------------------------
    def _read_messages(self, on_message, on_exit) -> None:
        try:
            self._pump_messages(on_message)
        finally:
            self.eof = True
            if on_exit is not None:
                try:
                    on_exit(self)
                except Exception:  # noqa: BLE001
                    log.exception("handling the end of a %s worker failed", self.role)

    def _pump_messages(self, on_message) -> None:
        stream = self.proc.stdout
        try:
            while True:
                msg = W.read_message(stream)
                if msg is None:
                    return
                self.last_msg = time.monotonic()
                try:
                    on_message(self, msg)
                except Exception:  # noqa: BLE001
                    log.exception("handling a %s worker message failed", self.role)
        except ValueError as e:  # oversized / garbled: this worker is broken
            self.protocol_error = str(e)
            self.kill()
        except Exception as e:  # noqa: BLE001
            self.protocol_error = _describe(e)

    def _read_log(self) -> None:
        stream = self.proc.stderr
        try:
            while True:
                line = stream.readline(4096)
                if not line:
                    return
                text = line.decode("utf-8", "replace").rstrip()
                if text:
                    self.stderr_tail.append(text[:1000])
                    log.info("[%s %d] %s", self.role, self.pid, text[:1000])
        except Exception:  # noqa: BLE001
            return

    # -- lifecycle ----------------------------------------------------------------------
    @property
    def running(self) -> bool:
        return self.proc.poll() is None

    def _signal(self, sig: int) -> None:
        if self.proc.returncode is not None:  # reaped: the pid may belong to someone else now
            return
        try:
            os.killpg(self.proc.pid, sig)  # own session: pgid == pid; also takes grandchildren
        except ProcessLookupError:
            pass
        except PermissionError:
            try:
                self.proc.send_signal(sig)
            except Exception:  # noqa: BLE001
                pass

    def ask_stop(self) -> None:
        try:
            if self.proc.stdin is not None:
                self.proc.stdin.close()
        except Exception:  # noqa: BLE001
            pass
        self._signal(signal.SIGTERM)

    def kill(self) -> None:
        self._signal(signal.SIGKILL)

    def reap(self, timeout: float) -> bool:
        try:
            self.proc.wait(max(0.0, timeout))
            return True
        except subprocess.TimeoutExpired:
            return False

    def stop(self, grace: float, kill_wait: float = 2.0) -> bool:
        """EOF + SIGTERM, wait ``grace``; then SIGKILL the group and wait. True when reaped."""
        if grace > 0:
            self.ask_stop()
            if self.reap(grace):
                self.release()
                return True
        self.kill()
        ok = self.reap(kill_wait)
        if ok:
            self.release()
        return ok

    def release(self, timeout: float = 0.5) -> None:
        for t in self._threads:
            t.join(timeout)
        for s in (self.proc.stdin, self.proc.stdout, self.proc.stderr):
            try:
                if s is not None:
                    s.close()
            except Exception:  # noqa: BLE001
                pass

    def last_words(self) -> str:
        return self.stderr_tail[-1] if self.stderr_tail else ""


class _Camera:
    """Latest frame of one camera; survives worker restarts (``seq`` never goes back)."""

    def __init__(self, name: str, width: int, height: int):
        self.name = name
        self.width, self.height = int(width), int(height)
        self.lock = threading.Lock()
        self.seq = 0
        self.jpeg: bytes | None = None
        self.meta: dict | None = None
        self.rx: float | None = None  # time.monotonic() when the camera worker received it
        self.attached = False  # the worker that delivered ``jpeg`` is still the current one
        self.decoded: tuple[int, CameraFrame] | None = None
        self.bad: tuple[int, str] | None = None  # seq of an undecodable frame
        self.worker: _Worker | None = None
        self.failures = 0
        self.next_start = 0.0
        self.detail = "waiting for the backend"


class Runtime:
    """Supervised backend + camera processes and the SDK session the portal works through.

    ``root``: state directory (``workers.json``). ``mode``: ``mock`` | ``mujoco`` | ``anvil``.
    ``config``: the doctor's ``bench.json`` (anvil). ``port``: the internal SDK port on
    127.0.0.1 (0 = choose a free one). The other keywords tune rates and liveness bounds;
    ``backend_factory`` (``"module:callable"``, called as ``fn(config=Path, mode=str)``) replaces
    the backend built for ``mode`` (tests, custom rigs; never reachable from the web app).
    ``on_event(message)`` is called from the supervisor thread on connections, losses and restarts.
    """

    def __init__(
        self,
        *,
        root: Path,
        mode: str,
        config: Path,
        port: int = 0,
        camera_hz: float | None = None,
        jpeg_quality: int = 80,
        state_hz: float = 30.0,
        state_stale_s: float = 0.5,
        camera_stale_s: float | None = None,
        camera_stall_s: float = 5.0,
        start_timeout_s: float = 60.0,
        ping_interval_s: float = 1.0,
        ping_timeout_s: float = 3.0,
        ping_failures: int = 3,
        max_backoff_s: float = 15.0,
        backend_factory: str | None = None,
        python: str | None = None,
        on_event: Callable[[str], None] | None = None,
    ):
        if mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}, got {mode!r}")
        self.root = Path(root).expanduser().absolute()
        self.mode = mode
        self.config = Path(config).expanduser().absolute()
        self.port = int(port)
        self.camera_hz = float(camera_hz or _DEFAULT_CAMERA_HZ[mode])
        self.jpeg_quality = int(jpeg_quality)
        self.state_hz = float(state_hz)
        self.state_stale_s = float(state_stale_s)
        self.camera_stale_s = float(camera_stale_s) if camera_stale_s else max(1.0, 4.0 / self.camera_hz)
        self.camera_stall_s = float(camera_stall_s)
        self.start_timeout_s = float(start_timeout_s)
        self.ping_interval_s = float(ping_interval_s)
        self.ping_timeout_s = float(ping_timeout_s)
        self.ping_failures = int(ping_failures)
        self.max_backoff_s = float(max_backoff_s)
        self.backend_factory = backend_factory
        self.python = python or sys.executable
        self.on_event = on_event
        #: the bench description: the default one for the mode until the backend sends its own
        self.description: BenchDescription = default_description(mode)
        self._token = secrets.token_urlsafe(32)  # per run, memory + child stdin only
        self._lock = threading.RLock()
        self._shutdown_lock = threading.Lock()
        self._wake = threading.Event()
        self._closing = threading.Event()
        self._thread: threading.Thread | None = None
        self._started = False
        self._closed = False
        # backend
        self._backend: _Worker | None = None
        self._backend_failures = 0
        self._next_backend_start = 0.0
        self._connect_failures = 0
        self._detail = "not started"
        self._restart_requested = False
        self._restart_mark = 0  # _outcomes when the last restart request was carried out
        self._outcomes = 0  # sessions started + backend failures (start/reconnect wait on it)
        self._dead: list[_Worker] = []  # stopped but not reaped yet (retried every step)
        # session
        self._bench: Any = None
        self._epoch = ""
        self._session_started = 0.0
        self._ping: dict[str, Any] = {}
        self._seq_base = 0
        self._seq_last = 0
        self._port_live: int | None = None
        # cameras
        self._cams: dict[str, _Camera] = {}
        for name, cd in self.description.cameras.items():
            self._cams[name] = _Camera(name, cd.width, cd.height)
        self._pids_written: dict | None = None

    # ================================================================== public API
    @property
    def bench(self):
        """The connected sync :class:`~openyam_bench.client.sync.Bench`, or None (also the moment
        the session ends, before the supervisor has cleaned up)."""
        with self._lock:
            return self._bench if self._session_alive() else None

    @property
    def epoch(self) -> str:
        """Random id of the current backend session ("" while disconnected)."""
        return self._epoch

    def start(self, timeout: float | None = None) -> None:
        """Start supervising and wait (bounded) for the first connection or first failure.
        Never raises because hardware is missing: :meth:`snapshot` tells what is going on."""
        if self._closed:
            raise RuntimeError("this runtime is closed")
        if self._started:
            return
        self._started = True
        self.root.mkdir(parents=True, exist_ok=True)
        with self._lock:
            self._detail = f"starting the {self.mode} backend"
            outcomes = self._outcomes
        self._write_pids(force=True)
        self._start_supervisor()
        self._wait(lambda: self._outcomes != outcomes, timeout if timeout is not None else (60.0 if self.mode == "mujoco" else 30.0))

    def close(self, timeout: float = 15.0) -> None:
        """Stop everything (bounded): close the session, stop and reap every worker. Idempotent."""
        if self._closed:
            return
        self._closed = True
        self._closing.set()
        self._wake.set()
        if not self._started:
            return
        th = self._thread
        if th is not None and th is not threading.current_thread():
            th.join(timeout)
        if th is None or th.is_alive():
            self._shutdown()
        self._write_pids(force=True)

    def reconnect(self, timeout: float = 20.0) -> dict:
        """Restart the backend now (re-reading the config) and wait (bounded) for the result."""
        if self._closed:
            raise RuntimeError("this runtime is closed")
        with self._lock:
            self._restart_requested = True
            self._detail = "reconnecting"
        if not self._started:
            self.start(timeout=0)
        self._wake.set()
        self._wait(lambda: not self._restart_requested and self._outcomes != self._restart_mark, timeout)
        return self.snapshot()

    def snapshot(self) -> dict:
        """JSON-ready status: connection, arms (fresh only), cameras (ages, seq), and ``health``:
        the backend's ``freshness()`` report from the latest state (null without one)."""
        self._ensure_supervisor()
        now = time.monotonic()
        st, why = self._fresh_state(now)
        with self._lock:
            epoch = self._epoch
            detail = self._detail
            backend = self._backend
            bench = self._bench
            if st is not None:
                self._seq_last = max(self._seq_last, self._seq_base + st.seq)
            seq = self._seq_last
        report = self._health() if bench is not None and epoch else None
        health = _jsonable(report)  # the backend's own freshness report (robot link, faults, render rates)
        connected = st is not None and bool(epoch)
        if connected:
            arms = {"left": _jsonable(st.left.to_wire()), "right": _jsonable(st.right.to_wire())}
            pid = backend.pid if backend is not None else None
            detail = f"{self.mode} backend live (pid {pid})"
            faults = report.get("faults") if isinstance(report, dict) else None
            if faults:
                detail += "; robot faults: " + ", ".join(str(f) for f in list(faults)[:6])[:300]
        else:
            arms = {}
            if epoch and why:
                detail = why
        cams = []
        for name in self._camera_names():
            cam = self._cams.get(name)
            if cam is None:
                continue
            with cam.lock:
                live = self._cam_fresh(cam, now, report)
                age = None if cam.rx is None else round(max(0.0, now - cam.rx) * 1000.0, 1)
                w, h = (int(cam.meta["width"]), int(cam.meta["height"])) if cam.meta else (cam.width, cam.height)
                why_not = ""
                if not live:
                    ok, why_backend = self._backend_camera(name, report)
                    why_not = why_backend if not ok and why_backend else cam.detail
                cams.append({"name": name, "live": live, "age_ms": age, "seq": cam.seq, "width": w, "height": h,
                             "detail": why_not})
        return {"connected": connected, "mode": self.mode, "epoch": epoch if epoch else "", "detail": detail,
                "arms": arms, "seq": int(seq), "cameras": cams, "health": health}

    def frame(self, name: str) -> CameraFrame | None:
        """The newest frame of camera ``name`` if it is fresh, else None (decoded once per frame)."""
        cam = self._cams.get(name)
        if cam is None:
            return None
        with cam.lock:
            if not self._cam_fresh(cam, time.monotonic()) or cam.jpeg is None or cam.meta is None:
                return None
            if cam.decoded is not None and cam.decoded[0] == cam.seq:
                return cam.decoded[1]
            if cam.bad is not None and cam.bad[0] == cam.seq:
                return None
            try:
                frame = self._decode(name, cam.jpeg, cam.meta)
            except Exception as e:  # noqa: BLE001
                cam.bad = (cam.seq, _describe(e))
                cam.detail = f"undecodable frame: {_describe(e)}"
                return None
            cam.decoded = (cam.seq, frame)
            return frame

    def jpeg(self, name: str) -> bytes | None:
        """The newest JPEG of camera ``name`` if it is fresh, else None."""
        cam = self._cams.get(name)
        if cam is None:
            return None
        with cam.lock:
            if not self._cam_fresh(cam, time.monotonic()):
                return None
            return cam.jpeg

    def sample(self) -> tuple[RobotState, dict[str, CameraFrame]] | None:
        """Fresh robot state + a fresh frame of EVERY camera, or None (never stale filler)."""
        st, _ = self._fresh_state(time.monotonic())
        if st is None or not self._epoch:
            return None
        frames: dict[str, CameraFrame] = {}
        names = self._camera_names()
        if not names:
            return None
        for name in names:
            f = self.frame(name)
            if f is None:
                return None
            frames[name] = f
        with self._lock:
            self._seq_last = max(self._seq_last, self._seq_base + st.seq)
        return st, frames

    def diagnostics(self) -> dict:
        """Process-level detail for the doctor/CLI (pids, restarts, last worker words; no secrets)."""
        with self._lock:
            b = self._backend
            out = {"mode": self.mode, "port": self._port_live, "epoch": self._epoch, "detail": self._detail,
                   "backend": None if b is None else {"pid": b.pid, "running": b.running, "ready": b.ready_port is not None,
                                                       "failures": self._backend_failures, "detail": b.detail, "log": list(b.stderr_tail)[-5:]},
                   "cameras": {}}
        for name, cam in self._cams.items():
            w = cam.worker
            out["cameras"][name] = {"pid": None if w is None else w.pid, "state": None if w is None else w.state,
                                    "failures": cam.failures, "detail": cam.detail, "seq": cam.seq}
        return out

    def __enter__(self) -> "Runtime":
        self.start()
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def __repr__(self) -> str:
        return f"<Runtime mode={self.mode} epoch={self._epoch or '-'} root={self.root}>"

    # ================================================================== supervisor
    def _start_supervisor(self) -> None:
        self._thread = threading.Thread(target=self._supervise, daemon=True, name="portal-runtime")
        self._thread.start()

    def _ensure_supervisor(self) -> None:
        th = self._thread
        if self._started and not self._closing.is_set() and th is not None and not th.is_alive():
            log.error("runtime supervisor thread died; restarting it")
            self._start_supervisor()

    def _supervise(self) -> None:
        while not self._closing.is_set():
            try:
                self._step()
            except Exception:  # noqa: BLE001
                log.exception("runtime supervisor step failed")
            self._wake.wait(0.1)
            self._wake.clear()
        self._shutdown()

    def _wait(self, cond: Callable[[], bool], timeout: float) -> None:
        deadline = time.monotonic() + max(0.0, timeout)
        while not cond() and not self._closing.is_set() and time.monotonic() < deadline:
            time.sleep(0.02)

    def _event(self, message: str) -> None:
        log.info("%s", message)
        if self.on_event is not None:
            try:
                self.on_event(message)
            except Exception:  # noqa: BLE001
                log.exception("on_event callback failed")

    def _backoff(self, failures: int, base: float, cap: float) -> float:
        return min(cap, base * 2 ** max(0, failures - 1)) * random.uniform(0.85, 1.15)

    def _step(self) -> None:
        now = time.monotonic()
        self._reap_dead()
        if self._restart_requested:
            self._restart_backend("reconnect requested", failure=False, graceful=True)
            with self._lock:
                self._restart_requested = False
                self._restart_mark = self._outcomes
        b = self._backend
        if b is None:
            if now >= self._next_backend_start:
                self._spawn_backend()
        else:
            rc = b.proc.poll()
            if rc is not None:
                self._restart_backend(f"{self.mode} backend stopped: {self._why_exited(b, rc)}", failure=True, graceful=False)
            elif b.protocol_error:
                self._restart_backend(f"{self.mode} backend sent garbage: {b.protocol_error}", failure=True, graceful=False)
            elif b.ready_port is None:
                if now - b.started > self.start_timeout_s:
                    self._restart_backend(f"{self.mode} backend did not come up within {self.start_timeout_s:.0f} s",
                                          failure=True, graceful=False)
            elif self._bench is None:
                self._connect(b)
            else:
                self._watch_session(now)
        self._supervise_cameras(time.monotonic())
        self._write_pids()

    # -- backend --------------------------------------------------------------------------
    def _env(self) -> dict:
        # Simulator and camera children never need the portal's operator credentials,
        # model key, systemd notification socket, or proxy settings. Match exact names:
        # even an OPENYAM_* or PYTHON* prefix can include a credential.
        allowed = (
            "PATH", "HOME", "USER", "LOGNAME", "LANG", "LANGUAGE", "LC_ALL", "LC_CTYPE", "TZ",
            "TMPDIR", "TEMP", "TMP", "VIRTUAL_ENV", "LD_LIBRARY_PATH", "XDG_RUNTIME_DIR", "XDG_CACHE_HOME",
            "PYTHONPATH", "PYTHONDONTWRITEBYTECODE", "PYTHONUTF8", "PYTHONNOUSERSITE", "PYTHONPYCACHEPREFIX",
            "MUJOCO_GL", "MUJOCO_EGL_DEVICE_ID", "PYOPENGL_PLATFORM", "EGL_PLATFORM", "__EGL_VENDOR_LIBRARY_FILENAMES",
            "MESA_LOADER_DRIVER_OVERRIDE", "MESA_SHADER_CACHE_DIR", "LIBGL_ALWAYS_SOFTWARE", "GALLIUM_DRIVER",
            "LP_NUM_THREADS", "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "RAYON_NUM_THREADS",
            "OPENYAM_WORKER_LOG", "OPENYAM_REPO", "OPENYAM_SPECS", "OPENYAM_ACCEPTANCE_RUN",
        )
        env = {name: os.environ[name] for name in allowed if name in os.environ}
        env["PYTHONPATH"] = _PKG_PARENT + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
        env.setdefault("OPENBLAS_NUM_THREADS", "1")
        env.setdefault("OMP_NUM_THREADS", "1")
        env["PYTHONUNBUFFERED"] = "1"
        return env

    def _spawn(self, role: str, cfg: dict, on_message, on_exit=None) -> _Worker:
        cfg = {**cfg, "token": self._token, "parent": os.getpid()}
        argv = [self.python, "-m", "openyam_bench.portal.workers", "backend" if role == "backend" else "camera"]
        return _Worker(role, argv, cfg, self._env(), str(self.root), on_message, on_exit)

    def _spawn_backend(self) -> None:
        cfg = {"mode": self.mode, "config": str(self.config), "port": self.port, "factory": self.backend_factory}
        try:
            w = self._spawn("backend", cfg, self._on_backend_message, self._on_backend_exit)
        except Exception as e:  # noqa: BLE001
            self._fail_backend(f"cannot start the {self.mode} backend: {_describe(e)}")
            return
        with self._lock:
            self._backend = w
            self._connect_failures = 0
            self._detail = f"starting the {self.mode} backend"

    def _on_backend_message(self, w: _Worker, msg: dict) -> None:
        kind = msg.get("type")
        if kind == "ready":
            w.ready_port = int(msg.get("port") or 0) or None
            w.state = "ready"
            self._wake.set()
        elif kind == "error":
            w.detail = str(msg.get("detail") or "")[:500]

    def _fail_backend(self, reason: str) -> None:
        with self._lock:
            self._backend_failures += 1
            delay = self._backoff(self._backend_failures, 0.5, self.max_backoff_s)
            self._next_backend_start = time.monotonic() + delay
            self._detail = f"{reason}; retrying in {delay:.1f} s"
            self._outcomes += 1
        self._event(f"{reason} (retry in {delay:.1f} s)")

    def _restart_backend(self, reason: str, *, failure: bool, graceful: bool) -> None:
        had_session = bool(self._epoch)
        self._drop_session()
        self._stop_cameras("backend restarting")
        b = self._backend
        with self._lock:
            self._backend = None
            self._port_live = None
        if b is not None:
            self._retire(b, grace=3.0 if graceful else 0.0)
        if had_session and not failure:
            self._event(f"{self.mode} backend session closed: {reason}")
        if failure:
            self._fail_backend(reason)
        else:
            with self._lock:
                self._backend_failures = 0
                self._next_backend_start = 0.0
                self._detail = f"{reason}: starting the {self.mode} backend"

    def _retire(self, w: _Worker, grace: float) -> None:
        if not w.stop(grace=grace, kill_wait=2.0):
            log.error("%s worker %d did not exit after SIGKILL; will keep reaping", w.role, w.pid)
            self._dead.append(w)

    def _reap_dead(self) -> None:
        for w in list(self._dead):
            if w.proc.poll() is not None:
                w.release(0.1)
                self._dead.remove(w)
            else:
                w.kill()

    def _open_bench(self, port: int):
        from ..client.aio import AsyncBench
        from ..client.sync import Bench, _Loop
        from ..client.transport import Transport

        url = f"ws://127.0.0.1:{port}"
        loop = _Loop()

        async def go():
            tr = Transport(url, token=self._token, close_timeout=1.0)
            try:
                await tr.open(5.0)
                hello = await tr.request("hello", _timeout=5.0, protocol=P.PROTOCOL, client=f"openyam-portal/{__version__}")
                ab = AsyncBench(tr, hello)
                await asyncio.wait_for(ab.keep_state(self.state_hz), 5.0)
                return ab
            except BaseException:
                await tr.close()
                raise

        try:
            ab = loop.run(go(), 15.0)
        except BaseException:
            loop.stop()
            raise
        return Bench(loop, ab)

    def _connect(self, b: _Worker) -> None:
        try:
            bench = self._open_bench(int(b.ready_port))
        except Exception as e:  # noqa: BLE001
            self._connect_failures += 1
            if self._connect_failures >= 3:
                self._restart_backend(f"cannot connect to the {self.mode} backend: {_describe(e)}", failure=True, graceful=False)
            return
        with self._lock:
            if self._closing.is_set() or self._backend is not b:
                stale = True
            else:
                stale = False
                self._bench = bench
                self._epoch = secrets.token_hex(8)
                self._session_started = time.monotonic()
                self._seq_base = self._seq_last
                self._ping = {"fut": None, "sent": time.monotonic(), "failures": 0}
                self._connect_failures = 0
                self._port_live = b.ready_port
                self.description = bench.description
                cams: dict[str, _Camera] = {}
                for name, cd in bench.description.cameras.items():  # the backend's cameras, exactly
                    cam = self._cams.get(name) or _Camera(name, cd.width, cd.height)
                    cam.width, cam.height = int(cd.width), int(cd.height)
                    cams[name] = cam
                for name, cam in self._cams.items():
                    if name not in cams and cam.worker is not None:
                        w = self._detach(cam, "not a camera of this backend")
                        self._retire(w, grace=0.0)
                self._cams = cams
                self._detail = f"{self.mode} backend connected"
                self._outcomes += 1
        if stale:
            try:
                bench.close()
            except Exception:  # noqa: BLE001
                pass
            return
        self._event(f"{self.mode} backend connected (pid {b.pid}, epoch {self._epoch})")

    def _drop_session(self) -> None:
        with self._lock:
            bench, self._bench = self._bench, None
            self._epoch = ""
            fut = self._ping.get("fut")
            self._ping = {}
        if fut is not None:
            fut.cancel()
        if bench is not None:
            try:
                bench.close()
            except Exception:  # noqa: BLE001
                pass

    @staticmethod
    def _why_exited(w: _Worker | None, rc: int | None) -> str:
        """The worker's own last error, else how it ended (signal, or status + last log line)."""
        if w is not None and w.detail:
            return w.detail
        if rc is not None and rc < 0:
            try:
                return f"killed by {signal.Signals(-rc).name}"
            except ValueError:
                return f"killed by signal {-rc}"
        base = "exited" if rc is None else f"exited with status {rc}"
        tail = w.last_words() if w is not None else ""
        return f"{base}: {tail}" if tail else base

    def _watch_session(self, now: float) -> None:
        bench = self._bench
        if bench.closed:
            b = self._backend  # the socket closes a moment before the process can be waited for
            rc = None
            if b is not None:
                try:
                    rc = b.proc.wait(0.5)
                except subprocess.TimeoutExpired:
                    rc = None
            reason = f"{self.mode} backend stopped: {self._why_exited(b, rc)}" if rc is not None else "lost the connection to the backend"
            self._restart_backend(reason, failure=True, graceful=False)
            return
        p = self._ping
        fut = p.get("fut")
        if fut is not None:
            if fut.done():
                p["fut"] = None
                try:
                    p["result"] = fut.result()
                    p["failures"] = 0
                except BaseException as e:  # noqa: BLE001
                    p["failures"] += 1
                    p["error"] = _describe(e)
            elif now - p["sent"] > self.ping_timeout_s + 1.0:
                fut.cancel()
                p["fut"] = None
                p["failures"] += 1
                p["error"] = "no answer"
        if p.get("fut") is None and now - p.get("sent", 0.0) >= self.ping_interval_s:
            p["sent"] = now
            try:
                p["fut"] = asyncio.run_coroutine_threadsafe(bench.aio._t.request(W.PING_OP, _timeout=self.ping_timeout_s), bench._l.loop)
            except Exception as e:  # noqa: BLE001
                p["failures"] += 1
                p["error"] = _describe(e)
        if p["failures"] >= self.ping_failures:
            self._restart_backend(f"{self.mode} backend unresponsive ({p['failures']} missed pings: {p.get('error', '')})",
                                  failure=True, graceful=False)
            return
        if self._backend_failures and now - self._session_started > _HEALTHY_RESET_S:
            self._backend_failures = 0

    def _session_alive(self) -> bool:
        """A backend session exists and nothing says it ended (process exit and socket close are
        seen by reader threads the moment they happen, before the supervisor's next step)."""
        bench, b = self._bench, self._backend
        return bench is not None and bool(self._epoch) and b is not None and not b.eof and not bench.closed

    def _on_backend_exit(self, w: _Worker) -> None:
        if self._backend is w:  # the session's frames die with it, now
            for cam in list(self._cams.values()):
                with cam.lock:
                    cam.attached = False
                    cam.detail = "backend stopped"
        self._wake.set()

    def _fresh_state(self, now: float) -> tuple[RobotState | None, str]:
        with self._lock:
            bench = self._bench
            epoch = self._epoch
        if bench is None or not epoch:
            return None, ""
        if not self._session_alive():
            return None, "lost the backend session"
        st, rx = bench.aio.latest()
        if st is None or rx is None:
            return None, "waiting for robot state"
        age = now - rx
        if age > self.state_stale_s:
            return None, f"robot state stale ({age:.1f} s old)"
        fr = st.extra.get("freshness") if isinstance(st.extra, dict) else None
        if isinstance(fr, dict):
            if fr.get("connected") is False:
                return None, f"robot link down: {str(fr.get('error') or 'disconnected')[:300]}"
            key = "joints_age_s" if "joints_age_s" in fr else ("state_age_s" if "state_age_s" in fr else None)
            if key is not None:
                jage = fr.get(key)
                if jage is None:
                    return None, "no joint data from the robot yet"
                if isinstance(jage, (int, float)) and (not math.isfinite(jage) or jage > self.state_stale_s):
                    return None, f"joint data stale ({jage:.1f} s old)"
        return st, ""

    # -- cameras --------------------------------------------------------------------------
    def _camera_names(self) -> list[str]:
        names = list(self._cams)
        return sorted(names, key=lambda n: (CAMERA_ORDER.index(n) if n in CAMERA_ORDER else len(CAMERA_ORDER), n))

    def _cam_fresh(self, cam: _Camera, now: float, report: Any = False) -> bool:
        """Our newest frame is recent, its worker and the session are alive, and the backend's own
        report (real robot: age and error per camera) does not say the camera went stale."""
        if not (cam.attached and cam.rx is not None and cam.jpeg is not None and now - cam.rx <= self.camera_stale_s):
            return False
        w = cam.worker
        if w is None or w.eof or not self._session_alive():
            return False
        return self._backend_camera(cam.name, self._health() if report is False else report)[0]

    def _health(self) -> dict | None:
        """The backend's ``freshness()`` report carried by the newest state (None without one)."""
        bench = self._bench
        if bench is None:
            return None
        st, _ = bench.aio.latest()
        fr = st.extra.get("freshness") if st is not None and isinstance(st.extra, dict) else None
        return fr if isinstance(fr, dict) else None

    def _backend_camera(self, name: str, report: dict | None) -> tuple[bool, str]:
        """``(ok, why)`` for camera ``name`` according to the backend's report (ok when it says nothing)."""
        if not isinstance(report, dict):
            return True, ""
        if report.get("cameras_connected") is False:
            return False, f"camera stream down: {str(report.get('cameras_error') or 'disconnected')[:200]}"
        c = (report.get("cameras") or {}).get(name) if isinstance(report.get("cameras"), dict) else None
        if not isinstance(c, dict) or "age_s" not in c:
            return True, ""
        age, err = c.get("age_s"), c.get("error")
        note = f": {str(err)[:200]}" if err else ""
        if age is None:
            return False, f"no frame from this camera yet{note}"
        if not isinstance(age, (int, float)) or not math.isfinite(age) or age > self.camera_stale_s:
            return False, f"camera frames stale{f' ({age:.1f} s old)' if isinstance(age, (int, float)) and math.isfinite(age) else ''}{note}"
        if err:  # the backend says the camera is failing now: its last frame is not trusted as live
            return False, f"camera error{note}"
        return True, ""

    @staticmethod
    def _detach(cam: _Camera, reason: str) -> _Worker | None:
        """Unhook the camera's worker; its last frame stops counting as fresh at once."""
        with cam.lock:
            w, cam.worker = cam.worker, None
            cam.attached = False
            cam.detail = reason
        return w

    def _supervise_cameras(self, now: float) -> None:
        b = self._backend
        up = self._bench is not None and bool(self._epoch) and b is not None and b.ready_port is not None
        for cam in list(self._cams.values()):
            w = cam.worker
            if w is not None:
                rc = w.proc.poll()
                if rc is not None or w.protocol_error:
                    why = w.protocol_error or self._why_exited(w, rc)
                    self._retire_camera(cam, f"camera worker stopped: {why}", failure=up, grace=0.0)
                elif now - w.last_msg > self.camera_stall_s:
                    self._retire_camera(cam, f"camera worker unresponsive for {now - w.last_msg:.1f} s", failure=True, grace=0.0)
                elif not up:
                    self._retire_camera(cam, "waiting for the backend", failure=False, grace=1.0)
                elif cam.failures and w.first_frame is not None and now - w.first_frame > _HEALTHY_RESET_S:
                    cam.failures = 0
            if cam.worker is None and up and now >= cam.next_start and cam.name in self.description.cameras:
                self._spawn_camera(cam, int(b.ready_port))

    def _spawn_camera(self, cam: _Camera, port: int) -> None:
        cfg = {"name": cam.name, "url": f"ws://127.0.0.1:{port}", "hz": self.camera_hz, "quality": self.jpeg_quality}
        try:
            w = self._spawn(f"camera-{cam.name}", cfg, lambda wk, msg, cam=cam: self._on_camera_message(cam, wk, msg),
                            lambda wk, cam=cam: self._on_camera_exit(cam, wk))
        except Exception as e:  # noqa: BLE001
            cam.failures += 1
            cam.next_start = time.monotonic() + self._backoff(cam.failures, 0.25, 5.0)
            cam.detail = f"cannot start the camera worker: {_describe(e)}"
            return
        cam.worker = w
        cam.detail = "waiting for frames"

    def _retire_camera(self, cam: _Camera, reason: str, *, failure: bool, grace: float) -> None:
        w = self._detach(cam, reason)
        if w is not None:
            self._retire(w, grace=grace)
        if failure:
            cam.failures += 1
            cam.next_start = time.monotonic() + self._backoff(cam.failures, 0.25, 5.0)
            self._event(f"camera {cam.name}: {reason}; restarting")
        else:
            cam.next_start = 0.0

    def _stop_cameras(self, reason: str) -> None:
        ws = [(cam, cam.worker) for cam in self._cams.values() if cam.worker is not None]
        for cam, w in ws:
            self._detach(cam, reason)
            cam.next_start = 0.0
            w.ask_stop()
        deadline = time.monotonic() + 1.0
        for _, w in ws:
            if not w.reap(deadline - time.monotonic()):
                self._retire(w, grace=0.0)
            else:
                w.release(0.2)

    def _on_camera_exit(self, cam: _Camera, w: _Worker) -> None:
        with cam.lock:
            if cam.worker is w:  # its last frame stops counting as fresh the moment it dies
                cam.attached = False
                cam.detail = w.detail or "camera worker stopped"
        self._wake.set()

    def _on_camera_message(self, cam: _Camera, w: _Worker, msg: dict) -> None:
        kind = msg.get("type")
        if kind == "frame":
            if cam.worker is not w:
                return  # a retired worker's last words
            data = msg.get("frame") or {}
            jpeg = data.get("rgb")
            if not isinstance(jpeg, (bytes, bytearray)) or data.get("encoding") not in ("jpeg", "jpg") or bytes(jpeg[:2]) != b"\xff\xd8":
                cam.detail = "camera worker sent a frame that is not a JPEG"
                return
            now = time.monotonic()
            rx = msg.get("rx")
            if not isinstance(rx, (int, float)) or not (now - 60.0 <= rx <= now + 0.05):
                rx = now  # not comparable (another clock): use our own receipt time
            try:
                meta = {"t": float(data.get("t", 0.0)), "K": np.asarray(data.get("K"), dtype=float).reshape(3, 3).tolist(),
                        "pose": [float(v) for v in data.get("pose")], "width": int(data.get("width")), "height": int(data.get("height"))}
            except Exception as e:  # noqa: BLE001
                cam.detail = f"camera worker sent bad frame metadata: {_describe(e)}"
                return
            if self.mode == "anvil" and now - 60.0 <= meta["t"] <= rx + 0.05:
                # real backends stamp a frame with this host's monotonic clock when the JPEG arrived from
                # the robot: age it from there, not from when it reached the camera worker
                rx = min(float(rx), meta["t"])
            with cam.lock:
                if cam.worker is not w:
                    return
                cam.seq += 1
                cam.jpeg = bytes(jpeg)
                cam.meta = meta
                cam.rx = float(rx)
                cam.decoded = None
                cam.attached = True
                cam.detail = ""
            if w.first_frame is None:
                w.first_frame = now
            w.state = "streaming"
        elif kind == "hb":
            w.state = str(msg.get("state") or "")
            if w.state == "waiting" and cam.worker is w:
                cam.detail = "camera delivers no frames"
            elif msg.get("detail"):
                cam.detail = str(msg["detail"])[:300]
        elif kind == "error":
            w.detail = str(msg.get("detail") or "")[:500]

    @staticmethod
    def _decode(name: str, jpeg: bytes, meta: dict) -> CameraFrame:
        import io

        from PIL import Image

        with Image.open(io.BytesIO(jpeg)) as im:
            rgb = np.asarray(im.convert("RGB"))
        return CameraFrame(name=name, t=float(meta["t"]), rgb=rgb, depth=None, K=np.asarray(meta["K"], dtype=float),
                           pose=Pose.from_list(meta["pose"]))

    # -- shutdown & pid file --------------------------------------------------------------
    def _shutdown(self) -> None:
        with self._shutdown_lock:
            self._drop_session()
            workers = [w for w in (self._detach(cam, "stopped") for cam in self._cams.values()) if w is not None]
            with self._lock:
                b, self._backend = self._backend, None
                self._port_live = None
                self._detail = "stopped"
            if b is not None:
                workers.append(b)
            for w in workers:
                w.ask_stop()
            deadline = time.monotonic() + 3.0
            for w in workers:
                if w.reap(deadline - time.monotonic()):
                    w.release(0.2)
                else:
                    self._retire(w, grace=0.0)
            for _ in range(3):
                if not self._dead:
                    break
                self._reap_dead()
                time.sleep(0.05)
            self._write_pids(force=True)

    def _write_pids(self, force: bool = False) -> None:
        b = self._backend
        data = {
            "backend": b.pid if b is not None and b.proc.returncode is None else None,
            "cameras": {n: (c.worker.pid if c.worker is not None and c.worker.proc.returncode is None else None)
                        for n, c in sorted(self._cams.items())},
            "portal": os.getpid(),
            "port": self._port_live,
            "mode": self.mode,
        }
        if not force and data == self._pids_written:
            return
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            tmp = self.root / f".workers.json.{os.getpid()}.tmp"
            with open(tmp, "w") as f:
                json.dump(data, f)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, self.root / "workers.json")
            self._pids_written = data
        except OSError:
            log.exception("cannot write %s", self.root / "workers.json")
