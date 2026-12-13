"""The champion library in its own short-lived process, so its CPU work never stalls the portal.

Why: the compiled ``jane_lib`` holds the interpreter lock while it loads and while ``make(sup)`` builds a library
instance (0.3-0.5 s measured on an x86_64 VM). Inside the portal process that froze every thread for as long; the
runtime then read the robot state as stale (older than its 0.5 s bound), the controls saw a disconnect, disarmed and
cancelled the job. Here the portal process never imports ``jane_lib``:

- one fresh child per Jane job (one shift: one ``make``, the library's memory lives in the child for the job) and one
  short-lived child for the identity probe, each started as ``python -m openyam_bench.jane.isolate``. After a
  library has started once, the next job's child is started ahead of time (a spare: imported, pins hashed,
  extension loaded, no library made), so a Run waits only for ``make``; a spare is used once, never reused;
- the child loads the champion with :func:`champion.load` (every pin hashed in the child, and checked again when a
  job claims it) and answers exactly the supervisor's questions: ``monitor``, ``hold``, ``decide``,
  ``default_decide``, ``take_errors``;
- the wire is an AF_UNIX socket pair: a length-prefixed JSON header plus raw ``uint8`` frame buffers. Nothing
  executable crosses it and nothing is unpickled; every size is bounded and checked before it is read;
- the child's environment is an allowlist (no gateway key, operator key or other credential), it inherits no other
  file descriptor (so no robot connection) and it has no bench: the one routine read the library's bridge makes for
  this routine family (the camera names, for ``describe``) is answered from the names the parent passes at start;
  any other bench access raises inside the child;
- lifetime: the child dies with its parent (parent-death signal, parent pid check, end of file on the socket). Every
  child is started from one long-lived keeper thread, because the parent-death signal follows the thread that
  started a process, not the process. The parent ends a child with ``bye``, then SIGTERM, then SIGKILL, every wait
  bounded, and always reaps it (also at interpreter exit);
- fail closed: a child that dies, misses its deadline or breaks the wire raises :class:`LibraryLost` and the shift
  stops the job (a running move is cancelled; the arm holds). An exception the library itself raises is still "no
  answer", as in the robot's supervisor.
"""

from __future__ import annotations

import argparse
import atexit
import collections
import contextlib
import json
import logging
import os
import queue
import re
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import weakref
from pathlib import Path
from typing import Any, Callable

from .supervisor import Cancelled, LibraryLost

__all__ = ["IsolatedChampion", "IsolatedLibrary", "LibraryLost", "RemoteError", "child_env", "probe", "live_pids",
           "check_key", "prepare_spare", "spare_pid", "discard_spare"]

log = logging.getLogger("openyam_bench.jane")

PROTOCOL = "openyam-jane-isolate/1"
CHILD_MODULE = "openyam_bench.jane.isolate"
MAGIC = b"OYJ1"
_HEAD = struct.Struct(">4sI")
MAX_HEADER = 1 << 20            # one JSON header (decide's history and sensors are a few kB)
MAX_FRAMES = 8
MAX_DIM = 16384
MAX_FRAME_BYTES = 64 << 20      # one HxWx(1..4) uint8 frame

INIT_TIMEOUT_S = 60.0           # spawn + import + hash every pin + load + make, on a slow machine
CALL_TIMEOUT_S = {"monitor": 5.0, "hold": 5.0, "decide": 15.0, "default_decide": 15.0, "take_errors": 5.0}
POLL_S = 0.05                   # how often a wait looks at ``cancelled``
BYE_S, TERM_S, KILL_S = 1.0, 1.0, 2.0
STDERR_LINES, STDERR_LOGGED = 20, 200

# What the child may see of the parent's environment: the interpreter's basics, the CPU thread settings and the
# library's own checker settings (jane_lib reads JL_CHECKER_DEVICE / _THREADS / _REUSE). Nothing else passes.
ENV_ALLOW = ("PATH", "LANG", "LC_ALL", "LC_CTYPE", "TZ", "TMPDIR", "OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS",
             "MKL_NUM_THREADS", "RAYON_NUM_THREADS", "JL_CHECKER_DEVICE", "JL_CHECKER_THREADS", "JL_CHECKER_REUSE")
_SECRETISH = re.compile(r"KEY|TOKEN|SECRET|PASS|AUTH|COOKIE|CRED|SESSION", re.IGNORECASE)
_LIBRARY_OPS = ("monitor", "hold", "decide", "default_decide", "take_errors")
_FRAMES_AT = {"monitor": 0, "hold": 0, "decide": 5}   # where the frames dict sits in each hook's arguments
_REMOTE = "__jane_remote__"


class RemoteError(RuntimeError):
    """The library raised inside the child; the supervisor reads it as "no answer", as an in-process raise."""


class _Interrupted(Exception):
    """A wait was given up because the job was cancelled."""


# ---------------------------------------------------------------------------------------------------- wire
def _jsonable(o: Any) -> Any:
    """``json.dumps`` default on both ends: numpy to lists and scalars; anything callable becomes a marker (the
    library's recovery code is never sent, it stays in the child); anything else its text."""
    try:
        import numpy as np

        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, np.generic):
            return o.item()
    except ImportError:  # pragma: no cover
        pass
    if callable(o):
        return {_REMOTE: "callable", "type": type(o).__name__}
    if isinstance(o, (set, frozenset)):
        return sorted(o, key=str)
    return str(o)


def _frame_parts(frames: dict | None) -> tuple[list[dict], list[memoryview]]:
    import numpy as np

    meta: list[dict] = []
    bufs: list[memoryview] = []
    if frames is None:
        return meta, bufs
    if not isinstance(frames, dict) or len(frames) > MAX_FRAMES:
        raise RemoteError(f"frames must be a dict of at most {MAX_FRAMES} images")
    for name, a in frames.items():
        a = np.ascontiguousarray(a)
        if a.dtype != np.uint8 or a.ndim != 3 or not (1 <= a.shape[2] <= 4) or a.nbytes > MAX_FRAME_BYTES \
                or max(a.shape[:2]) > MAX_DIM:
            raise RemoteError(f"frame {name!r} is not an HxWxC uint8 image within the bounds ({a.dtype}, {a.shape})")
        meta.append({"name": str(name)[:64], "shape": [int(x) for x in a.shape]})
        bufs.append(memoryview(a).cast("B"))
    return meta, bufs


def _send(sock: socket.socket, header: dict, frames: dict | None = None, deadline: float | None = None) -> None:
    meta, bufs = _frame_parts(frames)
    raw = json.dumps({**header, "frames": meta}, separators=(",", ":"), default=_jsonable).encode("utf-8")
    if len(raw) > MAX_HEADER:
        raise RemoteError(f"a {len(raw)} byte message header is over the {MAX_HEADER} byte bound")
    for part in (_HEAD.pack(MAGIC, len(raw)), raw, *bufs):
        if deadline is not None:
            left = deadline - time.monotonic()
            if left <= 0:
                raise TimeoutError("the library process did not take the request in time")
            sock.settimeout(left)
        sock.sendall(part)


def _recv_into(sock: socket.socket, buf, deadline: float | None, poll: Callable[[], bool] | None) -> None:
    view = memoryview(buf)
    got = 0
    while got < len(view):
        if deadline is not None:
            left = deadline - time.monotonic()
            if left <= 0:
                raise TimeoutError("the library process did not answer in time")
            sock.settimeout(min(left, POLL_S) if poll is not None else left)
        try:
            n = sock.recv_into(view[got:])
        except socket.timeout:
            if poll is not None and poll():
                raise _Interrupted() from None
            continue
        if n == 0:
            raise EOFError("the library process closed its end")
        got += n


def _check_frames(meta: Any) -> list[tuple[str, tuple[int, int, int], int]]:
    if not isinstance(meta, list) or len(meta) > MAX_FRAMES:
        raise ValueError("bad frame list")
    out = []
    for m in meta:
        if not isinstance(m, dict) or not isinstance(m.get("name"), str) or len(m["name"]) > 64:
            raise ValueError("bad frame entry")
        shape = m.get("shape")
        if not (isinstance(shape, list) and len(shape) == 3 and all(type(x) is int for x in shape)):
            raise ValueError("bad frame shape")
        h, w, c = shape
        if not (1 <= h <= MAX_DIM and 1 <= w <= MAX_DIM and 1 <= c <= 4) or h * w * c > MAX_FRAME_BYTES:
            raise ValueError("frame over the bounds")
        out.append((m["name"], (h, w, c), h * w * c))
    return out


def _recv(sock: socket.socket, deadline: float | None = None, poll: Callable[[], bool] | None = None, *,
          frames_ok: bool = True) -> tuple[dict, dict]:
    """One message -> (header, {name: HxWxC uint8 array}). Sizes are checked before anything is read; the header is
    plain JSON (no object construction beyond dict/list/str/number)."""
    head = bytearray(_HEAD.size)
    _recv_into(sock, head, deadline, poll)
    magic, n = _HEAD.unpack(head)
    if magic != MAGIC or n > MAX_HEADER:
        raise ValueError("not a library-process message")
    raw = bytearray(n)
    _recv_into(sock, raw, deadline, poll)
    header = json.loads(raw.decode("utf-8"))
    if not isinstance(header, dict):
        raise ValueError("the message header is not an object")
    meta = _check_frames(header.pop("frames", []))
    if meta and not frames_ok:
        raise ValueError("unexpected image data from the library process")
    frames: dict = {}
    if meta:
        import numpy as np

        for name, shape, nbytes in meta:
            buf = bytearray(nbytes)
            _recv_into(sock, buf, deadline, poll)
            frames[name] = np.frombuffer(buf, dtype=np.uint8).reshape(shape)
    return header, frames


# ---------------------------------------------------------------------------------------------------- parent side
def package_parent() -> Path:
    """The directory this ``openyam_bench`` package is imported from: the child imports the very same code."""
    return Path(__file__).resolve().parents[2]


def child_env(environ: dict | None = None) -> dict:
    """The child's whole environment: :data:`ENV_ALLOW` names that look like no credential, plus ``PYTHONPATH`` for
    this package. Gateway keys, the operator key, cloud and system credentials never pass."""
    src = os.environ if environ is None else environ
    env = {k: src[k] for k in ENV_ALLOW if k in src and not _SECRETISH.search(k)}
    env.setdefault("PATH", os.defpath)
    paths = [str(package_parent())]
    paths += [p for p in str(src.get("PYTHONPATH", "")).split(os.pathsep) if p and p not in paths]
    env["PYTHONPATH"] = os.pathsep.join(paths)
    env["PYTHONNOUSERSITE"] = "1"
    return env


_LIVE: "weakref.WeakSet[_Child]" = weakref.WeakSet()
_LIVE_LOCK = threading.Lock()


def live_pids() -> list[int]:
    """Pids of the library processes this process started and has not reaped yet."""
    with _LIVE_LOCK:
        return sorted(c.pid for c in list(_LIVE) if c.returncode is None)


class _Keeper:
    """The one long-lived thread that starts every library process. A child's parent-death signal fires when the
    THREAD that started it ends; started here, a child outlives the job or probe thread that asked for it (a spare
    waits for the next job) and still dies with the portal process."""

    def __init__(self):
        self._q: queue.Queue = queue.Queue()
        self._th: threading.Thread | None = None
        self._lock = threading.Lock()

    def _run(self) -> None:
        while True:
            fn, box, done = self._q.get()
            try:
                box["value"] = fn()
            except BaseException as e:  # noqa: BLE001 - handed to the caller
                box["error"] = e
            done.set()

    def call(self, fn: Callable[[], Any], timeout: float = 10.0) -> Any:
        with self._lock:
            if self._th is None or not self._th.is_alive():
                self._th = threading.Thread(target=self._run, daemon=True, name="jane-library-keeper")
                self._th.start()
        box: dict = {}
        done = threading.Event()
        self._q.put((fn, box, done))
        if not done.wait(timeout):
            raise OSError("the library process could not be started in time")
        if "error" in box:
            raise box["error"]
        return box["value"]


_KEEPER = _Keeper()


class _Child:
    """One child process and its socket: spawn (on the keeper thread), exchange, bounded close, reap."""

    def __init__(self, argv: list[str] | None = None, root: Path | str | None = None):
        self.lost: str | None = None
        self.closed = False
        self._lock = threading.Lock()
        self.stderr_tail: collections.deque[str] = collections.deque(maxlen=STDERR_LINES)
        mine, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            fd = theirs.fileno()
            base = list(argv) if argv else [sys.executable or "python3", "-m", CHILD_MODULE]
            cmd = [*base, "--fd", str(fd), "--parent", str(os.getpid())]
            if root is not None:
                cmd += ["--root", str(root)]
            env, cwd = child_env(), str(package_parent())
            self.proc = _KEEPER.call(lambda: subprocess.Popen(
                cmd, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, env=env, cwd=cwd,
                pass_fds=(fd,), close_fds=True))
        except BaseException:
            mine.close()
            raise
        finally:
            theirs.close()
        self.sock = mine
        self.pid = self.proc.pid
        self.started = time.monotonic()
        with _LIVE_LOCK:
            _LIVE.add(self)
        self._drain = threading.Thread(target=self._read_stderr, daemon=True, name=f"jane-lib-{self.pid}-stderr")
        self._drain.start()

    @property
    def returncode(self) -> int | None:
        return self.proc.poll()

    def _read_stderr(self) -> None:
        n = 0
        try:
            for raw in iter(self.proc.stderr.readline, b""):
                line = raw.decode("utf-8", "replace").rstrip()[:400]
                if not line:
                    continue
                self.stderr_tail.append(line)
                n += 1
                if n <= STDERR_LOGGED:
                    log.warning("Jane library process %d: %s", self.pid, line)
        except (OSError, ValueError):
            pass

    def _last_words(self) -> None:
        """A child that is going away: give its exit status and last stderr lines a moment to arrive (bounded)."""
        try:
            self.proc.wait(0.5)
        except subprocess.TimeoutExpired:
            return
        self._drain.join(0.5)

    def _why(self, what: str) -> str:
        rc = self.returncode
        state = "still running" if rc is None else f"ended by signal {-rc}" if rc < 0 else f"exited with code {rc}"
        tail = "; ".join(list(self.stderr_tail)[-3:])
        return f"Jane's library process {self.pid} {what} ({state}{'; ' + tail if tail else ''})"[:600]

    def exchange(self, header: dict, frames: dict | None, timeout: float,
                 cancelled: Callable[[], bool] | None = None) -> dict:
        """Send one request, wait for its reply. Raises LibraryLost (the child is then ended) or Cancelled."""
        with self._lock:
            if self.lost is not None or self.closed:
                raise LibraryLost(self.lost or "Jane's library process was already closed")
            deadline = time.monotonic() + float(timeout)
            try:
                _send(self.sock, header, frames, deadline)
                reply, _ = _recv(self.sock, deadline, cancelled, frames_ok=False)
            except RemoteError:
                raise
            except _Interrupted:
                self.lost = "the job was cancelled while the library process was busy"
                self._end()
                raise Cancelled() from None
            except TimeoutError:
                self.lost = self._why(f"did not answer {header.get('op')!r} within {timeout:.0f} s")
            except (OSError, EOFError, ValueError, UnicodeDecodeError) as e:
                self._last_words()
                self.lost = self._why(f"was lost during {header.get('op')!r}: {type(e).__name__}")
            except BaseException as e:   # anything else mid-exchange: the wire is out of step, end the child
                self.lost = self._why(f"was abandoned during {header.get('op')!r}: {type(e).__name__}")
                self._end()
                raise
            else:
                return reply
            self._end()
            raise LibraryLost(self.lost)

    def _end(self) -> None:
        """Stop the child now (SIGTERM, then SIGKILL) and reap it; bounded."""
        p = self.proc
        if p.poll() is None:
            with contextlib.suppress(OSError):
                p.terminate()
            try:
                p.wait(TERM_S)
            except subprocess.TimeoutExpired:
                with contextlib.suppress(OSError):
                    p.kill()
                with contextlib.suppress(subprocess.TimeoutExpired):
                    p.wait(KILL_S)
        self._release()

    def _release(self) -> None:
        with contextlib.suppress(OSError):
            self.sock.close()
        if self.proc.returncode is not None:
            self._drain.join(1.0)
            with contextlib.suppress(OSError):
                self.proc.stderr.close()
            with _LIVE_LOCK:
                _LIVE.discard(self)

    def close(self) -> None:
        """``bye`` (the child exits by itself), else SIGTERM, else SIGKILL; always reaped. Idempotent, bounded."""
        if self.closed:
            return
        got = self._lock.acquire(timeout=BYE_S)   # a request still in flight belongs to a thread that gave up
        try:
            self.closed = True
            if self.lost is None and self.proc.poll() is None:
                with contextlib.suppress(Exception):
                    _send(self.sock, {"op": "bye"}, None, time.monotonic() + BYE_S)
                    self.sock.shutdown(socket.SHUT_WR)
                try:
                    self.proc.wait(BYE_S)
                except subprocess.TimeoutExpired:
                    pass
            self._end()
        finally:
            if got:
                self._lock.release()


def _reap_all() -> None:
    with _LIVE_LOCK:
        kids = list(_LIVE)
    for c in kids:
        with contextlib.suppress(Exception):
            c.lost = c.lost or "the portal process is exiting"
            c._end()


atexit.register(_reap_all)


def check_key(check: dict) -> tuple:
    """What a spare must match to be used: the assets root, the library's files_sha and the extension's sha256."""
    return (str(check["root"]), (check.get("library") or {}).get("files_sha"),
            (check.get("extension") or {}).get("sha256"))


_SPARE_LOCK = threading.Lock()
_SPARE: tuple[tuple, _Child] | None = None


def prepare_spare(root: Path | str, key: tuple) -> None:
    """Start the next job's library process now (it imports, hashes the pins and loads the extension, then waits;
    it makes no library until a job claims it). At most one; a spare for other assets is ended."""
    global _SPARE
    with _SPARE_LOCK:
        cur = _SPARE
        if cur is not None and cur[0] == key and cur[1].returncode is None and cur[1].lost is None:
            return
        _SPARE = None
    if cur is not None:
        cur[1].close()
    child = _Child(None, root)
    with _SPARE_LOCK:
        if _SPARE is None:
            _SPARE = (key, child)
            return
    child.close()


def _take_spare(key: tuple) -> _Child | None:
    global _SPARE
    with _SPARE_LOCK:
        cur, _SPARE = _SPARE, None
    if cur is None:
        return None
    if cur[0] != key or cur[1].returncode is not None or cur[1].lost is not None:
        cur[1].close()
        return None
    return cur[1]


def spare_pid() -> int | None:
    with _SPARE_LOCK:
        return _SPARE[1].pid if _SPARE is not None else None


def discard_spare() -> None:
    """End the waiting spare, if any (bounded)."""
    global _SPARE
    with _SPARE_LOCK:
        cur, _SPARE = _SPARE, None
    if cur is not None:
        cur[1].close()


def _unmark(x: Any) -> Any:
    """Turn the child's callable markers into a stand-in that says where the code stayed."""
    if isinstance(x, dict):
        if x.get(_REMOTE) == "callable" and len(x) <= 2:
            return RemoteCode(str(x.get("type", "?")))
        return {k: _unmark(v) for k, v in x.items()}
    if isinstance(x, list):
        return [_unmark(v) for v in x]
    return x


class RemoteCode:
    """Recovery code the library returned: it stays in the library's process and is never run from the portal."""

    def __init__(self, kind: str):
        self.kind = kind

    def __call__(self, *a, **k):
        raise RemoteError("the library's recovery code stays in its own process and is not run from the portal")

    def __repr__(self) -> str:
        return f"<{self.kind} kept in Jane's library process>"


def _routine_of(sup) -> dict | None:
    """What the child's routine stand-in needs: the routine id and the bench's camera names (read here, once)."""
    st = getattr(sup, "stask", None)
    if st is None or not hasattr(st, "routine_id"):
        return None
    try:
        names = [str(n) for n in getattr(getattr(getattr(st, "bench", None), "cameras", None), "names", None) or []]
    except Exception:  # noqa: BLE001 - no names: the library's describe reports none, as for a bench without cameras
        names = []
    return {"id": str(st.routine_id), "cameras": names[:16]}


class IsolatedLibrary:
    """The library instance a shift talks to: the same hooks as the in-process ``jane_lib`` library, answered by the
    child that made it. ``version`` / ``build`` come from the child's ``make``."""

    def __init__(self, root: Path, *, task: str, ccfg: dict, routine: dict | None,
                 cancelled: Callable[[], bool] | None = None, argv: list[str] | None = None,
                 init_timeout: float = INIT_TIMEOUT_S, key: tuple | None = None):
        """``key`` (see :func:`check_key`): claim a matching spare if one waits, and after a good start prepare the
        spare for the next job. Without ``key`` (or with a custom ``argv``) a child is started for this call only."""
        self.cancelled = cancelled
        self.calls = collections.Counter()
        self.ready: dict = {}
        use_spare = key is not None and argv is None
        spare = _take_spare(key) if use_spare else None
        self.warm = spare is not None
        self.child = spare if spare is not None else _Child(argv, root)
        self.pid = self.child.pid
        t0 = time.monotonic()
        try:
            r = self.child.exchange({"op": "init", "protocol": PROTOCOL, "root": str(root), "task": str(task),
                                     "ccfg": ccfg, "routine": routine}, None, init_timeout, cancelled)
        except BaseException:
            self.close()
            raise
        self.init_s = round(time.monotonic() - t0, 3)
        if not r.get("ok"):
            self.close()
            from .champion import Unavailable

            raise Unavailable(str(r.get("unavailable") or r.get("error") or "the library process refused")[:500])
        self.ready = r.get("ready") if isinstance(r.get("ready"), dict) else {}
        self.version = str(self.ready.get("version", "?"))
        self.build = str(self.ready.get("build", "?"))
        if use_spare:
            try:
                prepare_spare(root, key)
            except Exception as e:  # noqa: BLE001 - no spare: the next job starts its process itself
                log.warning("no spare Jane library process: %s", e)

    def _call(self, op: str, *args) -> Any:
        frames = None
        at = _FRAMES_AT.get(op)
        if at is not None:
            args = list(args)
            frames = args.pop(at)
        self.calls[op] += 1
        r = self.child.exchange({"op": op, "args": list(args), "frames_at": at}, frames, CALL_TIMEOUT_S[op])
        if not r.get("ok"):
            raise RemoteError(str(r.get("error") or "the library raised")[:500])
        return _unmark(r.get("value"))

    def monitor(self, frames, sensors, stage):
        return self._call("monitor", frames, sensors, stage)

    def hold(self, frames, sensors, stage):
        return self._call("hold", frames, sensors, stage)

    def decide(self, task, verdict, att, history, sensors, frames, stage):
        return self._call("decide", task, verdict, att, history, sensors, frames, stage)

    def default_decide(self, task, verdict, att):
        return self._call("default_decide", task, verdict, att)

    def take_errors(self):
        return self._call("take_errors")

    def close(self) -> None:
        self.child.close()

    def describe(self) -> dict:
        """For the job's evidence: where the library ran and how its process ended."""
        rc = self.child.returncode
        return {"isolated": True, "pid": self.pid, "warm": self.warm, "init_s": getattr(self, "init_s", None),
                "load_s": self.ready.get("load_s"), "make_s": self.ready.get("make_s"), "calls": dict(self.calls),
                "exit_code": rc, "lost": self.child.lost}


class IsolatedChampion:
    """Stands where the in-process :class:`champion.Champion` stood for a shift: ``module`` and ``make(sup)``, with
    every library made in its own child. :meth:`close` ends them all (bounded)."""

    def __init__(self, check: dict, *, cancelled: Callable[[], bool] | None = None, argv: list[str] | None = None):
        from .champion import module_name

        self.root = Path(check["root"])
        self.verify = check
        self.module = module_name(check["manifest"])
        self.cancelled = cancelled
        self.argv = argv
        self.made: list[IsolatedLibrary] = []

    @property
    def files_sha(self) -> str:
        return self.verify["library"]["files_sha"]

    def make(self, sup) -> IsolatedLibrary:
        lib = IsolatedLibrary(self.root, task=str(getattr(sup, "task", "")), ccfg=dict(getattr(sup, "ccfg", {}) or {}),
                              routine=_routine_of(sup), cancelled=self.cancelled, argv=self.argv,
                              key=check_key(self.verify))
        self.made.append(lib)
        return lib

    @property
    def info(self) -> dict:
        """The loaded extension's facts, as the child reported them (empty before ``make``)."""
        return (self.made[-1].ready.get("info") or {}) if self.made else {}

    def close(self) -> None:
        for lib in self.made:
            with contextlib.suppress(Exception):
                lib.close()

    def describe(self) -> dict | None:
        return self.made[-1].describe() if self.made else None


def probe(root: Path, *, argv: list[str] | None = None, init_timeout: float = INIT_TIMEOUT_S,
          key: tuple | None = None) -> dict:
    """The identity probe in a child: load the champion, make one throwaway library (``Sup("probe", object(),
    {"l2": "off"})``), report its version and build. -> {version, build, info, pid, init_s} or {error}. With ``key``,
    a good probe also starts the spare for the first job."""
    try:
        lib = IsolatedLibrary(root, task="probe", ccfg={"l2": "off"}, routine=None, argv=argv,
                              init_timeout=init_timeout, key=key)
    except Exception as e:  # noqa: BLE001 - reported as not ready, never raised into the portal
        msg = str(e) if type(e).__name__ in ("Unavailable", "LibraryLost") else f"{type(e).__name__}: {e}"
        return {"error": msg[:400]}
    try:
        return {"version": lib.version, "build": lib.build, "info": lib.ready.get("info") or {}, "pid": lib.pid,
                "init_s": lib.init_s}
    finally:
        lib.close()


# ---------------------------------------------------------------------------------------------------- child side
class _CameraNames:
    def __init__(self, names: list[str]):
        self.names = list(names)


class _NoBench:
    """The bench as the library process sees it: the camera names and nothing else (it cannot read or move)."""

    def __init__(self, cameras: list[str]):
        self.cameras = _CameraNames(cameras)

    def __getattr__(self, name: str):
        raise AttributeError(f"bench.{name}: the bench is not reachable from Jane's library process")


class _Routine:
    """``sup.stask`` in the child: the routine's id, its notes (none: the portal's routines keep none) and a bench
    with camera names only. The library's bridge reads it as a routine of family ``other``, as in the portal."""

    def __init__(self, routine_id: str, cameras: list[str]):
        self.routine_id = routine_id
        self.events: list = []
        self.bench = _NoBench(cameras)


def _parent_watch(parent: int) -> None:
    """Die with the parent: PR_SET_PDEATHSIG (Linux), then make sure the parent did not die before it was set."""
    if sys.platform.startswith("linux"):
        try:
            import ctypes

            libc = ctypes.CDLL(None, use_errno=True)
            libc.prctl(1, int(signal.SIGKILL), 0, 0, 0)   # PR_SET_PDEATHSIG
        except (OSError, AttributeError):
            pass
    if os.getppid() != parent:
        os._exit(0)


def _reply(sock: socket.socket, msg: dict) -> None:
    _send(sock, msg, None, None)


def _serve(sock: socket.socket, root: str | None) -> int:
    """Load the champion from ``root`` at once (a spare does this before any job asks), then wait for ``init``."""
    sock.settimeout(None)
    from . import assets as A
    from . import champion as C
    from .supervisor import Sup

    t0 = time.monotonic()
    champ, why = None, "no assets root was given"
    if root is not None:
        try:
            champ = C.load(Path(root))
        except C.Unavailable as e:
            why = str(e)
        except Exception as e:  # noqa: BLE001
            why = f"{type(e).__name__}: {e}"
    t1 = time.monotonic()
    try:
        head, _ = _recv(sock, frames_ok=False)
    except (EOFError, OSError, ValueError):
        return 2
    if head.get("op") != "init" or head.get("protocol") != PROTOCOL:
        _reply(sock, {"ok": False, "error": f"expected an {PROTOCOL} init"})
        return 2
    if champ is not None and str(head.get("root")) != str(root):
        champ, why = None, "this library process was started for other assets"
    if champ is not None:   # the pins again, now that a job claims this process (cached hashes; size and time)
        v = A.verify(Path(root))
        if not v["ok"]:
            champ, why = None, "; ".join(v["problems"])
    if champ is None:
        _reply(sock, {"ok": False, "unavailable": str(why)[:500]})
        return 3
    t2 = time.monotonic()
    r = head.get("routine")
    stask = _Routine(str(r.get("id")), [str(c) for c in r.get("cameras") or []]) if isinstance(r, dict) else object()
    ccfg = head.get("ccfg") if isinstance(head.get("ccfg"), dict) else {}
    try:
        lib = champ.make(Sup(str(head.get("task")), stask, ccfg))
        version, build = str(lib.version), str(lib.build)
    except Exception as e:  # noqa: BLE001
        _reply(sock, {"ok": False, "unavailable": f"the champion loads but makes no library: {type(e).__name__}: {e}"
                      [:500]})
        return 3
    t3 = time.monotonic()
    _reply(sock, {"ok": True, "ready": {"version": version, "build": build, "module": champ.module, "info": champ.info,
                                        "files_sha": champ.files_sha, "pid": os.getpid(),
                                        "load_s": round(t1 - t0, 3), "make_s": round(t3 - t2, 3)}})
    while True:
        try:
            head, frames = _recv(sock)
        except (EOFError, OSError):
            return 0
        except ValueError as e:
            _reply(sock, {"ok": False, "error": f"bad request: {e}"[:300]})
            return 2
        op = head.get("op")
        if op == "bye":
            return 0
        if op not in _LIBRARY_OPS:
            _reply(sock, {"ok": False, "error": f"unknown request {op!r}"[:200]})
            continue
        args = head.get("args")
        args = list(args) if isinstance(args, list) else []
        at = _FRAMES_AT.get(op)
        if at is not None:
            args.insert(min(at, len(args)), frames)
        try:
            value = getattr(lib, op)(*args)
            out = {"ok": True, "value": value}
        except Exception as e:  # noqa: BLE001 - the library's own raise: "no answer" on the other side
            out = {"ok": False, "error": f"{type(e).__name__}: {e}"[:500]}
        _reply(sock, out)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m openyam_bench.jane.isolate",
                                 description="Jane's champion library for one portal job (started by the portal).")
    ap.add_argument("--fd", type=int, required=True)
    ap.add_argument("--parent", type=int, required=True)
    ap.add_argument("--root", default=None, help="the Jane assets directory to load")
    a = ap.parse_args(argv)
    _parent_watch(a.parent)
    signal.signal(signal.SIGINT, signal.SIG_IGN)   # the portal decides when this process ends
    logging.basicConfig(level=logging.WARNING, stream=sys.stderr, format="%(name)s: %(message)s")
    sock = socket.socket(fileno=a.fd)
    try:
        return _serve(sock, a.root)
    except (BrokenPipeError, ConnectionError):
        return 0
    finally:
        with contextlib.suppress(OSError):
            sock.close()


if __name__ == "__main__":
    sys.exit(main())
