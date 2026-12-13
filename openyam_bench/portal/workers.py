"""Supervised worker processes of the portal runtime (see :mod:`openyam_bench.portal.runtime`).

Two kinds, each its own OS process so a crash, hang or slow decode stays inside it:

- ``backend``: builds the backend for the portal mode (``mock`` -> :class:`MockBackend`,
  ``mujoco`` -> ``MujocoBackend(default_description("mujoco"))``, ``anvil`` ->
  :func:`openyam_bench.doctor.load_backend` on the doctor's config) and runs a
  :class:`~openyam_bench.server.core.BenchServer` on ``127.0.0.1`` with a per-run token: the
  socket refuses browser origins and callers without the token (no robot socket for web pages
  or other local users). It answers an extra ``portal.ping`` op that goes through the control
  thread, which is how the runtime tells a live control loop from a wedged one.
- ``camera``: one per camera. Connects to the backend with the SDK transport, subscribes to that
  camera as JPEG and relays the newest frame to the runtime, plus a heartbeat every 0.5 s (also
  while the camera delivers nothing), so the runtime can tell "camera silent" from "worker hung".

Protocol with the parent: the first stdin line is a JSON config (it carries the token, which is
therefore never on a command line, in the environment or in a log). stdin then stays open; EOF
means "shut down". Messages to the parent are length-prefixed msgpack maps (4-byte big-endian
length) on the ORIGINAL stdout; fd 1 is re-pointed at stderr so stray prints from libraries (EGL,
MuJoCo) cannot corrupt the stream.

Ending: every worker asks the kernel for SIGTERM when its parent thread dies
(``PR_SET_PDEATHSIG``), and a lifeline thread (:class:`_Lifeline`) ends it on SIGTERM/SIGINT,
stdin EOF or a changed parent pid: graceful stop first, ``os._exit`` after a bounded grace. The
signal handlers only record the signal (no locks), because a killed portal sends a burst of
parent-death signals and a handler that takes a lock can deadlock the main thread against
itself. So a killed portal leaves no orphans.

Exit codes: 0 asked to stop, 1 backend failed (detail sent first), 2 bad config, 3 lost the
backend connection (camera), 4 parent gone, 5 a stop request did not finish within the grace
(forced exit).

Nothing here limits motion: no clamps, bounds, rate limits or latches (CONTRACT).
"""

from __future__ import annotations

import asyncio
import ctypes
import importlib
import json
import logging
import os
import select
import signal
import struct
import sys
import threading
import time
from pathlib import Path
from typing import Any, BinaryIO, Callable

from .. import protocol as P

__all__ = ["FrameWriter", "read_message", "build_backend", "main", "MAX_MESSAGE", "PING_OP"]

log = logging.getLogger("openyam_bench.portal.workers")

#: largest message accepted from a worker (a 1080p JPEG is well under 1 MB)
MAX_MESSAGE = 16 * 2**20
#: extra protocol op answered by the backend worker through the control thread
PING_OP = "portal.ping"
#: control loop rate of the portal's mock twin (the SDK's ``mock://`` keeps its 500 Hz)
MOCK_CONTROL_HZ = 100.0
_HEADER = struct.Struct(">I")
HEARTBEAT_S = 0.5

EXIT_OK, EXIT_BACKEND, EXIT_CONFIG, EXIT_CONNECTION, EXIT_ORPHAN, EXIT_FORCED = 0, 1, 2, 3, 4, 5


# ---------------------------------------------------------------------------- framing
class FrameWriter:
    """Thread-safe writer of length-prefixed msgpack messages to a binary stream."""

    def __init__(self, stream: BinaryIO):
        self._stream = stream
        self._lock = threading.Lock()
        self.broken = False

    def send(self, msg: dict) -> bool:
        data = P.encode(msg)
        if len(data) > MAX_MESSAGE:
            raise ValueError(f"message of {len(data)} bytes exceeds {MAX_MESSAGE}")
        with self._lock:
            if self.broken:
                return False
            try:
                self._stream.write(_HEADER.pack(len(data)) + data)
                self._stream.flush()
                return True
            except (BrokenPipeError, OSError, ValueError):
                self.broken = True
                return False


def _read_exact(stream: BinaryIO, n: int) -> bytes | None:
    buf = bytearray()
    while len(buf) < n:
        chunk = stream.read(n - len(buf))
        if not chunk:
            return None
        buf += chunk
    return bytes(buf)


def read_message(stream: BinaryIO, max_len: int = MAX_MESSAGE) -> dict | None:
    """Next message, or None at a clean end of stream. Raises ``ValueError`` on an oversized,
    truncated or undecodable message (the sender is then broken and should be killed)."""
    hdr = _read_exact(stream, _HEADER.size)
    if hdr is None:
        return None
    (n,) = _HEADER.unpack(hdr)
    if n > max_len:
        raise ValueError(f"worker message of {n} bytes exceeds the {max_len} byte bound")
    payload = _read_exact(stream, n)
    if payload is None:
        raise ValueError("worker stream ended inside a message")
    try:
        msg = P.decode(payload)
    except Exception as e:  # noqa: BLE001
        raise ValueError(f"undecodable worker message: {e}") from e
    if not isinstance(msg, dict):
        raise ValueError("worker message is not a map")
    return msg


# ---------------------------------------------------------------------------- process hygiene
def _parent_death_signal(parent: int | None) -> None:
    """SIGTERM this process when the thread that spawned it dies (Linux), then make sure
    the parent did not die before the request took effect."""
    if sys.platform.startswith("linux"):
        try:
            libc = ctypes.CDLL(None, use_errno=True)
            libc.prctl(1, int(signal.SIGTERM), 0, 0, 0)  # PR_SET_PDEATHSIG
        except Exception:  # noqa: BLE001
            pass
    if parent and os.getppid() != parent:
        os._exit(EXIT_ORPHAN)


def _claim_stdout() -> BinaryIO:
    """Keep the real stdout for messages; send everything else written to fd 1 to stderr."""
    sys.stdout.flush()
    fd = os.dup(1)
    os.dup2(2, 1)
    sys.stdout = sys.stderr
    return os.fdopen(fd, "wb", buffering=0)


def _read_config(fd: int = 0, limit: int = 1 << 20) -> dict:
    """The first line of stdin, read straight from the fd (no buffered reader holds back bytes,
    so the lifeline's raw reads see the parent's EOF)."""
    buf = bytearray()
    while b"\n" not in buf:
        chunk = os.read(fd, 65536)
        if not chunk:
            break
        buf += chunk
        if len(buf) > limit:
            raise ValueError(f"config line longer than {limit} bytes")
    line = bytes(buf).split(b"\n", 1)[0]
    if not line.strip():
        raise SystemExit(EXIT_CONFIG)
    cfg = json.loads(line)
    if not isinstance(cfg, dict):
        raise ValueError("config must be a JSON object")
    return cfg


class _Lifeline:
    """Ends this worker when it is asked to (SIGTERM, SIGINT), when the parent closes our stdin
    (it exited or was killed) or when the parent process is gone, whatever the main thread is doing.

    The signal handlers only RECORD the signal. A Python handler runs on the main thread between
    any two bytecodes, also while that thread holds a lock (e.g. inside ``Event.set``), so a
    handler that takes a lock can deadlock against its own thread; and a dying multi-threaded
    portal delivers the parent-death signal once per exiting thread (the child is handed from
    thread to thread before init adopts it), so handlers also run back to back. Everything else
    happens on this daemon thread: the graceful stop request runs on its own thread (a stop that
    blocks cannot hold the exit), and ``os._exit`` follows ``grace_s`` later in any case."""

    POLL_S = 0.05

    def __init__(self, parent: int | None, grace_s: float, fd: int = 0):
        self.parent = parent
        self.grace_s = float(grace_s)
        self.fd = fd
        self.reason: str | None = None
        self._signum: int | None = None
        self._on_stop: Callable[[], None] | None = None

    def install(self) -> "_Lifeline":
        """Main thread only (``signal.signal``)."""
        signal.signal(signal.SIGTERM, self._record)
        signal.signal(signal.SIGINT, self._record)
        threading.Thread(target=self._run, daemon=True, name="portal-worker-lifeline").start()
        return self

    def arm(self, on_stop: Callable[[], None], grace_s: float | None = None) -> None:
        """From now on a stop request calls ``on_stop`` (from another thread) before the forced exit.
        Until armed, a stop request exits at once (nothing graceful runs yet)."""
        if grace_s is not None:
            self.grace_s = float(grace_s)
        self._on_stop = on_stop

    def _record(self, signum, frame) -> None:  # noqa: ARG002 - signal handler: no locks, no I/O
        if self._signum is None:
            self._signum = signum

    def _why(self, stdin_open: bool) -> tuple[str, int] | None:
        if self._signum is not None:
            try:
                return f"got {signal.Signals(self._signum).name}", EXIT_OK
            except ValueError:
                return f"got signal {self._signum}", EXIT_OK
        if self.parent and os.getppid() != self.parent:
            return "the portal process is gone", EXIT_ORPHAN
        if not stdin_open:
            return "the portal closed our stdin", EXIT_OK
        return None

    def _run(self) -> None:
        stdin_open = True
        while True:
            why = self._why(stdin_open)
            if why is not None:
                break
            if stdin_open:
                try:
                    ready, _, _ = select.select([self.fd], [], [], self.POLL_S)
                    if ready and not os.read(self.fd, 4096):
                        stdin_open = False
                except (OSError, ValueError):
                    stdin_open = False
            else:
                time.sleep(self.POLL_S)
        self.reason, code = why
        fn = self._on_stop
        if fn is None:
            os._exit(code)
        threading.Thread(target=self._call, args=(fn,), daemon=True, name="portal-worker-stop").start()
        time.sleep(self.grace_s)
        os._exit(EXIT_FORCED)  # the graceful stop did not finish in time

    @staticmethod
    def _call(fn: Callable[[], None]) -> None:
        try:
            fn()
        except Exception:  # noqa: BLE001
            pass


def _setup_logging() -> None:
    level = os.environ.get("OPENYAM_WORKER_LOG", "WARNING").upper()
    logging.basicConfig(level=getattr(logging, level, logging.WARNING), stream=sys.stderr,
                        format="%(levelname)s %(name)s: %(message)s")


def _describe(e: BaseException) -> str:
    text = f"{type(e).__name__}: {e}" if str(e) else type(e).__name__
    return text[:2000]


# ---------------------------------------------------------------------------- backend
def _load_factory(spec: str) -> Callable[..., Any]:
    mod, _, attr = spec.partition(":")
    if not mod or not attr:
        raise ValueError(f"backend factory must be 'module:callable', got {spec!r}")
    return getattr(importlib.import_module(mod), attr)


def build_backend(mode: str, config: Path, factory: str | None = None):
    """The UNSTARTED backend for a portal mode (``BenchServer.run`` starts it)."""
    from ..description import default_description

    if factory:
        return _load_factory(factory)(config=Path(config), mode=mode)
    if mode == "mock":
        from ..server.mock import MockBackend

        desc = default_description("mock")
        desc.control_hz = MOCK_CONTROL_HZ  # stand-in sim: a fifth of the CPU of the 500 Hz default
        return MockBackend(desc)
    if mode == "mujoco":
        try:
            from ..server.mujoco import MujocoBackend
        except ImportError as e:
            raise RuntimeError(f"the MuJoCo twin is not available here: {_describe(e)} (install the .[twin] extra)") from e
        return MujocoBackend(default_description("mujoco"))
    if mode == "anvil":
        try:
            from ..doctor import load_backend
        except ImportError as e:
            raise RuntimeError(f"the hardware doctor is not available: {_describe(e)}") from e
        return load_backend(Path(config))
    raise ValueError(f"mode must be mock | mujoco | anvil, got {mode!r}")


async def _ping(net, conn, **_):
    """Round trip through the control thread (a wedged loop never answers)."""
    srv = net.server

    def probe():
        be = srv.backend
        fr = getattr(be, "freshness", None)
        return {"t": be.now(), "steps": srv.clock.steps, "kind": be.kind, "pid": os.getpid(),
                "freshness": fr() if callable(fr) else None}

    return await net._call(probe, timeout=5.0)


def _backend_worker(cfg: dict, out: FrameWriter, lifeline: _Lifeline) -> int:
    from ..server.core import BenchServer

    mode = str(cfg.get("mode", "mock"))
    try:
        backend = build_backend(mode, Path(cfg.get("config") or "bench.json"), cfg.get("factory"))
        srv = BenchServer(backend, host="127.0.0.1", port=int(cfg.get("port") or 0), token=cfg["token"])
    except BaseException as e:  # noqa: BLE001
        out.send({"type": "error", "detail": _describe(e)})
        return EXIT_BACKEND
    srv.extra_ops[PING_OP] = _ping
    ready = threading.Event()
    done = threading.Event()

    def announce():
        while not done.is_set():
            if ready.wait(0.1):
                out.send({"type": "ready", "port": int(srv.net.bound_port), "kind": backend.kind, "pid": os.getpid()})
                return

    threading.Thread(target=announce, daemon=True, name="portal-worker-ready").start()
    lifeline.arm(srv.stop)  # a stop request now ends the control loop (forced exit 5 s later)
    try:
        srv.run(serve_network=True, ready=ready)
    except BaseException as e:  # noqa: BLE001
        done.set()
        out.send({"type": "error", "detail": _describe(e)})
        try:
            backend.close()
        except Exception:  # noqa: BLE001
            pass
        return EXIT_BACKEND
    done.set()
    return EXIT_OK


# ---------------------------------------------------------------------------- camera
def _ensure_jpeg(data: dict, quality: int) -> dict:
    """Frames must reach the runtime as JPEG; encode here if the server sent raw pixels."""
    if data.get("encoding") in ("jpeg", "jpg"):
        return data
    import io

    import numpy as np
    from PIL import Image

    buf = io.BytesIO()
    Image.fromarray(np.asarray(data["rgb"], dtype=np.uint8)).save(buf, format="JPEG", quality=quality)
    return {**data, "rgb": buf.getvalue(), "encoding": "jpeg"}


async def _camera_async(cfg: dict, out: FrameWriter, stop: asyncio.Event) -> int:
    from .._version import __version__
    from ..client.transport import Transport

    name = str(cfg["name"])
    hz = float(cfg.get("hz") or 15.0)
    quality = int(cfg.get("quality") or 80)
    tr = Transport(str(cfg["url"]), token=cfg.get("token"), close_timeout=1.0)
    try:
        await tr.open(5.0)
        await tr.request("hello", _timeout=5.0, protocol=P.PROTOCOL, client=f"openyam-portal-camera/{__version__}")
        r = await tr.request("subscribe", _timeout=10.0, stream="camera", name=name, hz=hz, encoding="jpeg", quality=quality)
    except BaseException as e:  # noqa: BLE001
        out.send({"type": "error", "detail": f"camera {name}: cannot subscribe: {_describe(e)}"})
        await tr.close()
        return EXIT_CONNECTION
    slot: dict[str, Any] = {}
    wake = asyncio.Event()

    def on(msg: dict) -> None:
        slot["frame"] = (msg.get("data") or {}, time.monotonic())
        wake.set()

    tr.on_event(int(r["sub"]), on)
    frames, last_frame, last_hb = 0, 0.0, 0.0
    try:
        while not stop.is_set():
            if tr.closed.is_set():
                out.send({"type": "error", "detail": f"camera {name}: backend connection closed"})
                return EXIT_CONNECTION
            try:
                await asyncio.wait_for(wake.wait(), HEARTBEAT_S)
            except asyncio.TimeoutError:
                pass
            wake.clear()
            item = slot.pop("frame", None)
            if item is not None:
                data, rx = item
                try:
                    data = _ensure_jpeg(data, quality)
                except Exception as e:  # noqa: BLE001
                    out.send({"type": "hb", "state": "error", "detail": f"camera {name}: bad frame: {_describe(e)}", "frames": frames})
                else:
                    if not out.send({"type": "frame", "rx": rx, "frame": data}):
                        return EXIT_ORPHAN
                    frames += 1
                    last_frame = rx
            now = time.monotonic()
            if now - last_hb >= HEARTBEAT_S:
                state = "streaming" if last_frame and now - last_frame < 2.0 else "waiting"
                if not out.send({"type": "hb", "state": state, "frames": frames, "detail": ""}):
                    return EXIT_ORPHAN
                last_hb = now
        return EXIT_OK
    finally:
        await tr.close()


def _camera_worker(cfg: dict, out: FrameWriter, lifeline: _Lifeline) -> int:
    loop = asyncio.new_event_loop()
    stop = asyncio.Event()

    def request_stop():  # from the lifeline's thread
        try:
            loop.call_soon_threadsafe(stop.set)
        except RuntimeError:  # the loop is already closed: main is on its way out
            pass

    lifeline.arm(request_stop)
    try:
        return loop.run_until_complete(_camera_async(cfg, out, stop))
    finally:
        loop.close()


# ---------------------------------------------------------------------------- entry point
def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    role = argv[0] if argv else ""
    if role not in ("backend", "camera"):
        print("usage: python -m openyam_bench.portal.workers backend|camera  (config JSON on stdin; started by the portal runtime)",
              file=sys.stderr)
        return EXIT_CONFIG
    out = _claim_stdout()
    _setup_logging()
    try:
        cfg = _read_config()
    except (ValueError, json.JSONDecodeError) as e:
        print(f"portal worker: bad config: {e}", file=sys.stderr)
        return EXIT_CONFIG
    parent = cfg.get("parent")
    _parent_death_signal(parent)
    lifeline = _Lifeline(parent if isinstance(parent, int) else None, grace_s=5.0 if role == "backend" else 3.0).install()
    writer = FrameWriter(out)
    if role == "backend":
        return _backend_worker(cfg, writer, lifeline)
    return _camera_worker(cfg, writer, lifeline)


if __name__ == "__main__":
    sys.exit(main())
