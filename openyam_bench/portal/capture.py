"""Durable session recording and dataset management for the operator portal.

:class:`Capture` records what the runtime samples (measured joints, the commanded targets of
the same instant, and every camera frame) into ``root/datasets/<id>/`` and turns each session
into a LeRobotDataset v3.0 (``lerobot/``) and an Anvil Devbox MCAP session (``mcap/``) with
the bench's own record writers (:mod:`openyam_bench.record`), plus ``index.parquet`` (per-frame
timing) and ``manifest.json``.

Durability:

- Every captured frame is appended to a CRC-framed journal (:mod:`.capture_journal`) and
  flushed to the OS at once (``fsync`` about once a second). A crash, kill or power loss
  keeps every frame that reached the disk.
- ``stop()`` finishes the journal and returns; the dataset is built in the background
  (status ``saving``), verified by re-reading it, and only then marked ``complete`` and the
  journal deleted (:mod:`.capture_build`).
- On construction, sessions left ``recording``/``saving`` by a previous process are rebuilt
  from their journals (status ``recovering``) with interruption metadata (reason, time,
  detail). Recording itself never resumes on its own. Repeated failed recoveries stop after
  ``MAX_RECOVERY_ATTEMPTS`` so a bad journal cannot crash-loop the service; the journal is kept.

Honest data:

- A frame is recorded only when the sample has a robot state newer than the last one and a
  new frame from every session camera. Ticks without fresh data (disconnect, reconnect,
  stale or missing camera, bad media) are counted as gaps and never filled in; the frames
  on either side of a gap go to separate LeRobot/MCAP episodes, so timestamps stay true.
- ``observation.state`` / ``/joint_states`` are the measured values; ``action`` / the command
  topics are ``ArmState.q_target`` + ``gripper.target`` (what the arms were commanded).

Finite resources: one capture thread per session (no unbounded queues: late ticks become
gaps), a small JPEG pool, one background builder at reduced priority, a session duration cap
(``max_duration_s``), a gap cap (``max_gaps``: an unstable link stops the recording instead of
fragmenting it into thousands of episodes), free-disk guards before and during recording and
before saving, and at most ``keep_exports`` cached export ZIPs.
"""

from __future__ import annotations

import copy
import io
import json
import logging
import os
import re
import secrets
import shutil
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Any, Callable, Mapping

import numpy as np

from .._version import __version__
from ..description import ARM_SIDES, BenchDescription, CameraDescription, default_description
from ..record.features import IMAGE_SIZE, ROBOT_TYPE, converter_config, joint_state_names, lerobot_features
from ..types import CameraFrame, RobotState
from .capture_build import (JOURNAL, WORK, BuildCancelled, BuildError, build, estimate_build_bytes, export_zip, fsync_dir, tree_bytes,
                            write_json)
from .capture_journal import JournalReader, JournalWriter

__all__ = ["Capture", "DEFAULT_FPS_BY_MODE", "MAX_RECOVERY_ATTEMPTS"]

log = logging.getLogger("openyam_bench.portal.capture")

Sample = Callable[[], "tuple[RobotState, dict[str, CameraFrame]] | None"]

#: Capture rate per mode. A frame is only recorded when every camera and the robot state are
#: newer than in the previous frame, so the rate stays below what the runtime delivers fresh:
#: it relays the robot state at 30 Hz and cameras at 15 (mock), 10 (mujoco, CPU rendering) and
#: 30 Hz (anvil). 15 fps is half of Anvil's 30 fps dataset rate; pass ``fps=30`` once the
#: runtime relays state and cameras at 45 Hz or more.
DEFAULT_FPS_BY_MODE = {"anvil": 15, "mujoco": 5, "mock": 10}
MAX_RECOVERY_ATTEMPTS = 3
SESSION_FILE = "session.json"
ID_RE = re.compile(r"^\d{8}-\d{6}-[0-9a-f]{6}$")
MAX_TASK_CHARS = 500
MAX_IMAGE_PIXELS = 4096 * 4096
MIN_IMAGE_SIDE = 8
_HEARTBEAT_S = 1.0
_RETRY_S = 0.005
_LOCKED_ROOTS: set[str] = set()
_LOCKED_GUARD = threading.Lock()


def _free_bytes(path: Path) -> int:
    """Free bytes on the filesystem holding ``path`` (a seam for tests)."""
    return shutil.disk_usage(path).free


def _boot_id() -> str:
    try:
        return Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    except OSError:
        return ""


def _read_json(path: Path) -> dict[str, Any] | None:
    try:
        d = json.loads(path.read_text())
    except (OSError, ValueError):
        return None
    return d if isinstance(d, dict) else None


def _clean_task(task: Any) -> str:
    if not isinstance(task, str):
        raise TypeError("task must be a string")
    text = " ".join("".join(ch if ch.isprintable() else " " for ch in task).split())
    if not text:
        raise ValueError("describe the task before recording")
    if len(text) > MAX_TASK_CHARS:
        raise ValueError(f"the task description is longer than {MAX_TASK_CHARS} characters")
    return text


def _rgb(img: Any) -> np.ndarray:
    """Validate one camera image as HxWx3 uint8 (gray and RGBA are converted, nothing else)."""
    a = np.asarray(img)
    if a.dtype != np.uint8:
        raise ValueError(f"unsupported pixel type {a.dtype}")
    if a.ndim == 2:
        a = np.repeat(a[:, :, None], 3, axis=2)
    elif a.ndim == 3 and a.shape[2] == 1:
        a = np.repeat(a, 3, axis=2)
    elif a.ndim == 3 and a.shape[2] == 4:
        a = a[:, :, :3]
    if a.ndim != 3 or a.shape[2] != 3:
        raise ValueError(f"unsupported image shape {tuple(a.shape)}")
    h, w = a.shape[:2]
    if h < MIN_IMAGE_SIDE or w < MIN_IMAGE_SIDE:
        raise ValueError(f"image too small ({w}x{h})")
    if h * w > MAX_IMAGE_PIXELS:
        raise ValueError(f"image too large ({w}x{h})")
    return np.ascontiguousarray(a)


def _floats(v: Any, n: int, what: str, finite: bool) -> list[float]:
    a = np.asarray(v, dtype=np.float64).reshape(-1)
    if a.shape != (n,):
        raise ValueError(f"{what} has {a.size} values, expected {n}")
    if finite and not np.all(np.isfinite(a)):
        raise ValueError(f"{what} is not finite")
    return a.tolist()


def _arm_record(arm: Any, side: str) -> dict[str, Any]:
    """Measured (q/dq/tau, gripper last) and commanded (cmd = q_target + gripper target) values."""
    g = arm.gripper
    q = _floats(arm.q, 6, f"{side} q", True)
    qt = _floats(arm.q_target, 6, f"{side} q_target", True)
    grip = _floats([g.position, g.target], 2, f"{side} gripper", True)
    dq = _floats([*np.asarray(arm.dq, dtype=np.float64).reshape(-1), g.velocity], 7, f"{side} dq", False)
    tau = _floats([*np.asarray(arm.tau, dtype=np.float64).reshape(-1), g.effort], 7, f"{side} tau", False)
    tcp = _floats(arm.tcp.to_list(), 7, f"{side} tcp", True)
    return {"q": [*q, grip[0]], "dq": dq, "tau": tau, "cmd": [*qt, grip[1]], "tcp": tcp,
            "mode": str(arm.mode), "grasped": bool(g.grasped)}


def _jpeg(rgb: np.ndarray, quality: int) -> bytes:
    from PIL import Image

    buf = io.BytesIO()
    Image.fromarray(rgb, "RGB").save(buf, format="JPEG", quality=quality)
    return buf.getvalue()


def _new_id(now: float) -> str:
    return time.strftime("%Y%m%d-%H%M%S", time.gmtime(now)) + "-" + secrets.token_hex(3)


class _Session:
    """One recording (owned by its capture thread once started)."""

    def __init__(self, sid: str, directory: Path, task: str, mode: str, fps: int, cams: list[str]):
        self.id = sid
        self.dir = directory
        self.task = task
        self.mode = mode
        self.fps = fps
        self.cams = cams
        self.status = "recording"
        self.start_detail = ""
        self.frames = 0
        self.gaps = 0
        self.journal: JournalWriter | None = None
        self.thread: threading.Thread | None = None
        self.stop_event = threading.Event()
        self.stop_reason: tuple[str, bool, str] | None = None  # (reason, interrupted, detail)
        self.mono0 = 0.0
        self.wall0_ns = 0
        self.started_at = 0.0
        self.last_tick = 0
        self.last_seq: int | None = None
        self.last_stamp = 0  # stamp_ns of the last recorded frame (0 = none yet)
        self.last_cam_t: dict[str, float] = {}
        self.gap: dict[str, Any] | None = None
        self.last_gap_reason = ""

    def stamp_ns(self, mono: float) -> int:
        """Wall-clock nanoseconds on a monotonic timeline anchored at the first frame."""
        return self.wall0_ns + int(round((mono - self.mono0) * 1e9))

    def request_stop(self, reason: str, interrupted: bool, detail: str = "") -> None:
        if self.stop_reason is None:
            self.stop_reason = (reason, interrupted, detail)
        self.stop_event.set()


class Capture:
    """Record sessions from ``sample()`` and manage the datasets under ``root/datasets``.

    ``sample``: the runtime's ``sample()`` (fresh state and frames, or ``None``); ``mode``:
    ``mock`` | ``mujoco`` | ``anvil`` (stored with every dataset). Optional: ``fps`` (default
    :data:`DEFAULT_FPS_BY_MODE`), ``description`` (joint names, camera topics; default
    ``default_description(mode)``), ``camera_topics`` (name -> ROS topic for MCAP, a mapping or
    a callable read at each start, e.g. the doctor's camera mapping), ``image_size`` (LeRobot
    letterbox, Anvil's 640x480), ``jpeg_quality``, ``max_duration_s``, ``min_free_bytes``,
    ``max_gaps`` (each gap starts a new episode; the recording stops at this many).

    Only one ``Capture`` may own a root at a time (process-wide lock).
    """

    def __init__(self, root: str | os.PathLike, sample: Sample, *, mode: str, fps: int | None = None,
                 description: BenchDescription | None = None,
                 camera_topics: Mapping[str, str] | Callable[[], Mapping[str, str] | None] | None = None,
                 image_size: tuple[int, int] = IMAGE_SIZE, jpeg_quality: int = 90, max_duration_s: float = 1800.0,
                 min_free_bytes: int = 2 * 1024**3, max_gaps: int = 100, start_timeout_s: float = 2.0,
                 stop_timeout_s: float = 5.0, keep_exports: int = 3):
        if not callable(sample):
            raise TypeError("sample must be callable")
        self.root = Path(root).expanduser()
        self.mode = str(mode)
        self.fps = int(fps if fps is not None else DEFAULT_FPS_BY_MODE.get(self.mode, 10))
        if self.fps < 1 or self.fps > 120:
            raise ValueError(f"fps must be between 1 and 120, got {self.fps}")
        self.description = description or default_description(self.mode)
        self.camera_topics = camera_topics
        self.image_size = (int(image_size[0]), int(image_size[1]))
        self.jpeg_quality = int(jpeg_quality)
        self.max_duration_s = float(max_duration_s)
        self.min_free_bytes = int(min_free_bytes)
        self.max_gaps = max(1, int(max_gaps))
        self.start_timeout_s = float(start_timeout_s)
        self.stop_timeout_s = float(stop_timeout_s)
        self.keep_exports = max(1, int(keep_exports))
        self._sample = sample
        self.datasets_dir = self.root / "datasets"
        self.exports_dir = self.root / "exports"
        self.datasets_dir.mkdir(parents=True, exist_ok=True)

        self._lock = threading.RLock()  # in-memory state (snapshot is cheap under it)
        self._cv = threading.Condition(self._lock)
        self._ops = threading.Lock()  # serialises start / stop / close
        self._meta_lock = threading.Lock()  # session.json read-modify-write
        self._export_lock = threading.Lock()
        self._active: _Session | None = None
        self._stopping: list[_Session] = []
        self._jobs: deque[str] = deque()
        self._job_meta: dict[str, dict[str, Any]] = {}
        self._building: str | None = None
        self._build_detail = ""
        self._last_error: dict[str, Any] | None = None
        self._builder: threading.Thread | None = None
        self._pool: ThreadPoolExecutor | None = None
        self._closing = False
        self._closed = False
        self._meta_cache: dict[str, tuple[tuple[int, int], dict[str, Any]]] = {}
        self._lock_fd: int | None = None
        self._acquire_root()
        try:
            self._recover()
        except BaseException:
            self._release_root()
            raise

    # ================================================================== public API
    def start(self, task: str) -> dict[str, Any]:
        """Start recording ``task``; returns the session snapshot. Raises ``RuntimeError`` when
        already recording, with no fresh data or too little disk, ``ValueError`` for a bad task."""
        task = _clean_task(task)
        with self._ops:
            self._check_open()
            if self._active is not None:
                raise RuntimeError("already recording")
            free = _free_bytes(self.datasets_dir)
            if free < self.min_free_bytes:
                raise RuntimeError(f"not enough free disk space to record: {free / 1e9:.1f} GB free, "
                                   f"{self.min_free_bytes / 1e9:.1f} GB required")
            first, why, cams = self._first_sample()
            if first is None:
                raise RuntimeError(f"cannot start recording: {why}")
            sess = self._open_session(task, cams, first)
            with self._lock:
                self._active = sess
                self._last_error = None
            sess.thread = threading.Thread(target=self._run, args=(sess,), daemon=True, name=f"capture-{sess.id}")
            sess.thread.start()
            log.info("recording %s (%s, %d fps, cameras %s)", sess.id, self.mode, sess.fps, ",".join(cams) or "none")
            return self._snap_active(sess)

    def stop(self) -> dict[str, Any]:
        """Stop recording; returns the snapshot (``saving``: the dataset is built in the background)."""
        with self._ops:
            sess = self._active
            if sess is None:
                raise RuntimeError("not recording")
            sess.request_stop("operator", False)
            if sess.thread is not None:
                sess.thread.join(self.stop_timeout_s)
            with self._lock:
                if self._active is sess:  # capture thread stuck in sample(): it finishes on its own
                    self._active = None
                    self._stopping.append(sess)
                    sess.status = "saving"
            snap = self._session_snap(sess)
            snap["status"] = "saving" if snap["status"] == "recording" else snap["status"]
            return snap

    def snapshot(self) -> dict[str, Any] | None:
        """The current session (recording, else saving/recovering, else the last error) or ``None``."""
        with self._lock:
            if self._active is not None:
                return self._snap_active(self._active)
            if self._stopping:
                s = self._stopping[0]
                return {**self._base_snap(s), "status": "saving", "detail": "finishing capture"}
            sid = self._building or (self._jobs[0] if self._jobs else None)
            if sid is not None:
                m = self._job_meta.get(sid, {})
                return {"id": sid, "task": m.get("task", ""), "started_at": m.get("started_at", 0.0),
                        "frames": int(m.get("frames", 0)), "gaps": int(m.get("gaps", 0)),
                        "status": m.get("status", "saving") if m.get("status") in ("saving", "recovering") else "saving",
                        "detail": self._build_detail if sid == self._building else "waiting to save",
                        "mode": m.get("mode", self.mode), "fps": m.get("fps", self.fps)}
            if self._last_error is not None:
                return dict(self._last_error)
            return None

    def datasets(self) -> list[dict[str, Any]]:
        """Every session on disk, newest first."""
        out = []
        for d in self._dataset_dirs():
            out.append(self._entry(d))
        out.sort(key=lambda e: (e["started_at"], e["id"]), reverse=True)
        return out

    def archive(self, id: str, archived: bool) -> dict[str, Any]:  # noqa: A002 (contract name)
        """Mark a dataset archived (hidden by default in the UI) or not; returns its entry."""
        d = self._dataset_dir(id)
        self._update_meta(d, archived=bool(archived))
        return self._entry(d)

    def export(self, id: str) -> Path:  # noqa: A002 (contract name)
        """ZIP of a saved dataset (manifest, LeRobot v3, MCAP, index) under ``root/exports``."""
        d = self._dataset_dir(id)
        meta = self._meta(d) or {}
        status = meta.get("status")
        if status != "complete" or not (d / "manifest.json").is_file():
            raise RuntimeError(f"dataset {d.name} is {status or 'unreadable'}; only saved datasets can be exported")
        dest = self.exports_dir / f"openyam-{d.name}.zip"
        with self._export_lock:
            src_mtime = (d / "manifest.json").stat().st_mtime_ns
            if dest.is_file() and dest.stat().st_mtime_ns >= src_mtime:
                os.utime(dest)
                return dest
            need = int(meta.get("bytes") or tree_bytes(d)) + self.min_free_bytes // 4
            self.exports_dir.mkdir(parents=True, exist_ok=True)
            free = _free_bytes(self.exports_dir)
            if free < need:
                raise RuntimeError(f"not enough free disk space to export: {free / 1e9:.1f} GB free, {need / 1e9:.1f} GB needed")
            export_zip(d, dest)
            self._prune_exports(keep=dest)
        return dest

    def close(self) -> None:
        """Stop recording (marked interrupted: service stopped) and the builder; release the root.
        An unfinished save restarts from its journal on the next start."""
        with self._ops:
            if self._closed:
                return
            with self._lock:
                self._closing = True
                self._cv.notify_all()
            sess = self._active
            if sess is not None:
                sess.request_stop("service stopped", True, "the portal service was stopped while recording")
                if sess.thread is not None:
                    sess.thread.join(self.stop_timeout_s)
            b = self._builder
            if b is not None:
                b.join(max(self.stop_timeout_s, 10.0))
            if self._pool is not None:
                self._pool.shutdown(wait=False, cancel_futures=True)
            with self._lock:
                busy = [t for t in [b, *(s.thread for s in [sess, *self._stopping] if s is not None)] if t is not None and t.is_alive()]
            if busy:  # keep the root locked until they let go of it (a new Capture would rebuild under them)
                def release_later() -> None:
                    for t in busy:
                        t.join()
                    self._release_root()

                threading.Thread(target=release_later, daemon=True, name="capture-release").start()
            else:
                self._release_root()
            self._closed = True

    def wait_idle(self, timeout: float = 60.0) -> bool:
        """Block until nothing is recording, finishing or being saved (``True``) or ``timeout``."""
        deadline = time.monotonic() + timeout
        with self._lock:
            while self._active is not None or self._stopping or self._jobs or self._building:
                left = deadline - time.monotonic()
                if left <= 0:
                    return False
                self._cv.wait(min(left, 0.1))
        return True

    def __enter__(self) -> "Capture":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # ================================================================== root lock
    def _acquire_root(self) -> None:
        import errno
        import fcntl

        key = str(self.datasets_dir.resolve())
        with _LOCKED_GUARD:
            if key in _LOCKED_ROOTS:
                raise RuntimeError(f"{self.root} is already open by another Capture in this process")
            fd = os.open(self.datasets_dir / ".lock", os.O_RDWR | os.O_CREAT, 0o600)
            try:
                fcntl.lockf(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)  # POSIX lock: per process, not inherited by fork
            except OSError as e:
                os.close(fd)
                if e.errno in (errno.EAGAIN, errno.EACCES):
                    raise RuntimeError(f"{self.root} is in use by another portal process") from None
                raise RuntimeError(f"cannot lock {self.datasets_dir}: {e}") from None
            os.ftruncate(fd, 0)
            os.write(fd, f"{os.getpid()}\n".encode())
            self._lock_fd = fd
            self._lock_key = key
            _LOCKED_ROOTS.add(key)

    def _release_root(self) -> None:
        with _LOCKED_GUARD:
            if self._lock_fd is not None:
                os.close(self._lock_fd)  # releases the POSIX lock
                self._lock_fd = None
                _LOCKED_ROOTS.discard(self._lock_key)

    def _check_open(self) -> None:
        if self._closed or self._closing:
            raise RuntimeError("capture is closed")

    # ================================================================== sampling
    def _validate(self, res: Any, cams: list[str] | None, sess: _Session | None):
        """``(state, frames, arms, images)`` or a reason string."""
        if res is None:
            return "no fresh robot state and camera frames"
        try:
            state, frames = res
            if not isinstance(frames, Mapping):
                raise TypeError("frames")
            if cams is None:
                cams = self._order_cameras([c for c, f in frames.items() if f is not None])
            missing = [c for c in cams if frames.get(c) is None]
            seq = int(state.seq)
            cam_t = {c: float(frames[c].t) for c in cams if c not in missing}
        except Exception:  # noqa: BLE001
            return "the runtime returned an invalid sample"
        if missing:
            return f"camera {', '.join(missing)} missing"
        if sess is not None:
            if seq == sess.last_seq:
                return "robot state not updated"
            stale = [c for c in cams if cam_t[c] == sess.last_cam_t.get(c)]
            if stale:
                return f"camera {', '.join(stale)} not updated"
        try:
            arms = {s: _arm_record(state.arm(s), s) for s in ARM_SIDES}
        except Exception as e:  # noqa: BLE001
            return f"bad robot state: {e}"
        images = {}
        for c in cams:
            try:
                images[c] = _rgb(frames[c].rgb)
            except Exception as e:  # noqa: BLE001
                return f"bad image from camera {c}: {e}"
        return state, frames, arms, images, cams, seq, cam_t

    def _try_sample(self, cams: list[str] | None, sess: _Session | None):
        try:
            res = self._sample()
        except Exception as e:  # noqa: BLE001
            return f"sample failed: {type(e).__name__}: {e}"[:200]
        return self._validate(res, cams, sess)

    def _first_sample(self):
        deadline = time.monotonic() + self.start_timeout_s
        why = "no fresh robot state and camera frames"
        while True:
            r = self._try_sample(None, None)
            if not isinstance(r, str):
                return r, "", r[4]
            why = r
            if time.monotonic() >= deadline:
                return None, why, []
            time.sleep(0.05)

    def _order_cameras(self, names: list[str]) -> list[str]:
        known = [c for c in self.description.cameras if c in names]
        return known + sorted(c for c in names if c not in self.description.cameras)

    def _topics(self, cams: list[str]) -> dict[str, str]:
        mapping: Mapping[str, str] | None = None
        src = self.camera_topics
        try:
            mapping = src() if callable(src) else src
        except Exception:  # noqa: BLE001
            log.exception("camera_topics failed; using description topics")
        mapping = mapping or {}
        out = {}
        for c in cams:
            t = mapping.get(c) if isinstance(mapping.get(c), str) and mapping.get(c) else None
            if t is None:
                t = self.description.cameras[c].topic if c in self.description.cameras else f"/cam_{c}/image_raw/compressed"
            out[c] = t
        return out

    # ================================================================== recording
    def _open_session(self, task: str, cams: list[str], first) -> _Session:
        images = first[3]
        mono0, wall0 = time.monotonic(), time.time_ns()
        sid = _new_id(wall0 / 1e9)
        while (self.datasets_dir / sid).exists():
            sid = _new_id(wall0 / 1e9)
        d = self.datasets_dir / sid
        d.mkdir()
        sess = _Session(sid, d, task, self.mode, self.fps, cams)
        sess.mono0, sess.wall0_ns, sess.started_at = mono0, wall0, wall0 / 1e9
        missing = [c for c in self.description.cameras if c not in cams]
        if not cams:
            sess.start_detail = "recording without cameras (none available)"
        elif missing:
            sess.start_detail = f"camera {', '.join(missing)} not available; recording {', '.join(cams)}"
        try:
            topics = self._topics(cams)
            desc = copy.deepcopy(self.description)
            for c in cams:
                if c in desc.cameras:
                    desc.cameras[c].topic = topics[c]
                else:
                    desc.cameras[c] = CameraDescription(c, topics[c], "", width=images[c].shape[1], height=images[c].shape[0], depth=False)
            names = desc.state_names()
            layout = [[s, _index7(desc, s, j)] for s, j in (n.split("_", 1) for n in names)]
            js_names = joint_state_names(desc)
            js_layout = [[s, _index7(desc, s, n[len(desc.arms[s].prefix):])] for n in js_names for s in ARM_SIDES if n.startswith(desc.arms[s].prefix)]
            header = {
                "k": "h", "v": 1, "id": sid, "task": task, "mode": self.mode, "fps": self.fps, "started_ns": wall0,
                "cameras": [{"name": c, "topic": topics[c], "width": int(images[c].shape[1]), "height": int(images[c].shape[0])} for c in cams],
                "image_size": list(self.image_size), "state_names": names, "layout": layout, "js_names": js_names, "js_layout": js_layout,
                "features": lerobot_features(desc, cams, image_size=self.image_size, fps=self.fps),
                "converter_config": converter_config(desc, cams, image_size=self.image_size),
                "robot_type": ROBOT_TYPE, "software": __version__,
            }
            meta = {"id": sid, "task": task, "mode": self.mode, "fps": self.fps, "started_at": sess.started_at, "ended_at": None,
                    "status": "recording", "detail": sess.start_detail, "frames": 0, "gaps": 0, "episodes": 0, "bytes": 0,
                    "archived": False, "cameras": cams, "pid": os.getpid(), "boot_id": _boot_id(), "interruption": None,
                    "recovery_attempts": 0, "software": __version__}
            write_json(d / SESSION_FILE, meta)
            sess.journal = JournalWriter(d / JOURNAL)
            sess.journal.append(header)
            self._write_frame(sess, first, 0, wall0)
            sess.journal.sync()
            fsync_dir(d)
            fsync_dir(self.datasets_dir)
        except BaseException:
            if sess.journal is not None:
                try:
                    sess.journal.close()
                except OSError:
                    pass
            shutil.rmtree(d, ignore_errors=True)  # nothing was recorded yet
            raise
        return sess

    def _encode(self, images: dict[str, np.ndarray]) -> dict[str, bytes]:
        if len(images) <= 1:
            return {c: _jpeg(img, self.jpeg_quality) for c, img in images.items()}
        if self._pool is None:
            self._pool = ThreadPoolExecutor(max_workers=min(4, len(images)), thread_name_prefix="capture-jpeg")
        futs = {c: self._pool.submit(_jpeg, img, self.jpeg_quality) for c, img in images.items()}
        return {c: f.result() for c, f in futs.items()}

    def _write_frame(self, sess: _Session, fresh, tick: int, stamp: int) -> None:
        state, frames, arms, images, _cams, seq, cam_t = fresh
        jpegs = self._encode(images)
        j = sess.journal
        if sess.gap is not None:
            g = sess.gap
            j.append({"k": "g", "start": g["start"], "end": stamp, "missed": g["missed"], "reasons": g["reasons"]})
            sess.gap = None
        cams = {c: {"t": cam_t[c], "w": int(images[c].shape[1]), "h": int(images[c].shape[0]), "jpeg": jpegs[c]} for c in sess.cams}
        j.append({"k": "f", "n": sess.frames, "tick": tick, "w": stamp, "t": float(state.t), "seq": seq, "arms": arms, "cams": cams})
        sess.frames += 1
        sess.last_seq = seq
        sess.last_stamp = stamp
        sess.last_cam_t = dict(cam_t)

    def _miss(self, sess: _Session, tick: int, n: int, reason: str) -> None:
        if sess.gap is None:
            # The gap opens at the missed tick's slot, but never before the last recorded frame: that
            # frame is stamped when its (possibly slow) sample returned, which can be past the next
            # tick's slot, and a gap must not overlap a frame that was really recorded.
            start = max(sess.stamp_ns(sess.mono0 + tick / sess.fps), sess.last_stamp)
            sess.gap = {"start": start, "missed": 0, "reasons": {}, "since": time.monotonic()}
            sess.gaps += 1
            if sess.gaps >= self.max_gaps:  # every gap is a new episode: bound the fragmentation
                sess.request_stop("too many gaps", True, f"recording stopped after {sess.gaps} gaps without fresh data "
                                  f"(last: {reason}); check the robot and camera links")
        sess.gap["missed"] += n
        sess.gap["reasons"][reason] = sess.gap["reasons"].get(reason, 0) + n
        sess.last_gap_reason = reason

    def _run(self, sess: _Session) -> None:
        period = 1.0 / sess.fps
        next_hb = time.monotonic() + _HEARTBEAT_S
        try:
            while not sess.stop_event.is_set():
                due = sess.last_tick + 1
                delay = sess.mono0 + due * period - time.monotonic()
                if delay > 0 and sess.stop_event.wait(delay):
                    break
                now = time.monotonic()
                tick = max(due, int((now - sess.mono0) / period))
                if tick > due:
                    self._miss(sess, due, tick - due, "capture fell behind (system busy)")
                window = sess.mono0 + (tick + 0.5) * period
                while True:
                    r = self._try_sample(sess.cams, sess)
                    if not isinstance(r, str) or time.monotonic() + _RETRY_S >= window or sess.stop_event.is_set():
                        break
                    time.sleep(_RETRY_S)
                if isinstance(r, str):
                    self._miss(sess, tick, 1, r)
                else:
                    try:
                        self._write_frame(sess, r, tick, sess.stamp_ns(time.monotonic()))
                    except OSError as e:
                        sess.request_stop("disk error", True, f"writing the capture journal failed: {e}")
                        break
                    except Exception as e:  # noqa: BLE001  (e.g. an image the JPEG encoder rejects)
                        self._miss(sess, tick, 1, f"bad media: {type(e).__name__}: {e}"[:200])
                sess.last_tick = tick
                if time.monotonic() >= next_hb:
                    next_hb = time.monotonic() + _HEARTBEAT_S
                    self._housekeeping(sess)
        except Exception as e:  # noqa: BLE001
            log.exception("capture %s failed", sess.id)
            sess.request_stop("capture error", True, f"{type(e).__name__}: {e}"[:300])
        finally:
            self._finalize(sess)

    def _housekeeping(self, sess: _Session) -> None:
        try:
            sess.journal.sync()
        except OSError as e:
            sess.request_stop("disk error", True, f"syncing the capture journal failed: {e}")
            return
        try:
            self._update_meta(sess.dir, frames=sess.frames, gaps=sess.gaps, bytes=sess.journal.bytes)
        except OSError as e:
            sess.request_stop("disk error", True, f"updating session.json failed: {e}")
            return
        if time.monotonic() - sess.mono0 >= self.max_duration_s:
            sess.request_stop("duration limit", True, f"recording stopped automatically after {self.max_duration_s / 60:g} min (capture duration cap)")
            return
        need = self.min_free_bytes // 2 + estimate_build_bytes(sess.journal.bytes, sess.frames, len(sess.cams))
        free = _free_bytes(sess.dir)
        if free < need:
            sess.request_stop("disk space low", True, f"recording stopped to keep room to save it: {free / 1e9:.1f} GB free, "
                              f"{need / 1e9:.1f} GB needed")

    def _finalize(self, sess: _Session) -> None:
        reason, interrupted, detail = sess.stop_reason or ("capture error", True, "capture stopped unexpectedly")
        stamp = sess.stamp_ns(time.monotonic())
        try:
            if sess.gap is not None:
                g = sess.gap
                sess.journal.append({"k": "g", "start": g["start"], "end": stamp, "missed": g["missed"], "reasons": g["reasons"]})
                sess.gap = None
            sess.journal.append({"k": "x", "w": stamp, "reason": reason, "interrupted": interrupted, "detail": detail,
                                 "frames": sess.frames, "gaps": sess.gaps})
        except Exception:  # noqa: BLE001
            log.exception("capture %s: could not finish the journal (it is rebuilt from what reached the disk)", sess.id)
        finally:
            try:
                sess.journal.close()
            except OSError:
                log.exception("capture %s: closing the journal failed", sess.id)
        interruption = {"reason": reason, "at": stamp / 1e9, "detail": detail} if interrupted else None
        try:
            meta = self._update_meta(sess.dir, status="saving", ended_at=stamp / 1e9, frames=sess.frames, gaps=sess.gaps,
                                     bytes=sess.journal.bytes, interruption=interruption)
        except OSError:
            log.exception("capture %s: could not update session.json", sess.id)
            meta = {"id": sess.id, "task": sess.task, "started_at": sess.started_at, "frames": sess.frames, "gaps": sess.gaps,
                    "status": "saving", "mode": sess.mode, "fps": sess.fps}
        log.info("capture %s finished: %d frames, %d gaps (%s)", sess.id, sess.frames, sess.gaps, reason)
        with self._lock:
            sess.status = "saving"
            if self._active is sess:
                self._active = None
            if sess in self._stopping:
                self._stopping.remove(sess)
            self._enqueue(sess.id, meta)
            self._cv.notify_all()

    # ================================================================== snapshots
    def _base_snap(self, s: _Session) -> dict[str, Any]:
        return {"id": s.id, "task": s.task, "started_at": s.started_at, "frames": s.frames, "gaps": s.gaps,
                "mode": s.mode, "fps": s.fps}

    def _snap_active(self, s: _Session) -> dict[str, Any]:
        snap = self._base_snap(s)
        gap = s.gap
        if gap is not None:
            detail = f"waiting for fresh data ({time.monotonic() - gap['since']:.1f} s): {s.last_gap_reason}"
        elif s.gaps:
            detail = f"{s.gaps} gap{'s' if s.gaps != 1 else ''} so far; last: {s.last_gap_reason}"
        else:
            detail = s.start_detail
        snap.update(status=s.status, detail=detail)
        return snap

    def _session_snap(self, s: _Session) -> dict[str, Any]:
        with self._lock:
            if self._active is s:
                return self._snap_active(s)
            snap = self.snapshot()
            if snap is not None and snap["id"] == s.id:
                return snap
        meta = self._meta(s.dir) or {}  # already saved (or failed) by the time stop() returns
        return {**self._base_snap(s), "frames": int(meta.get("frames") or s.frames), "gaps": int(meta.get("gaps") or s.gaps),
                "status": meta.get("status", "saving"), "detail": meta.get("detail", "")}

    # ================================================================== saving / recovery
    def _enqueue(self, sid: str, meta: dict[str, Any]) -> None:
        """Queue a build (call with ``_lock`` held)."""
        self._job_meta[sid] = dict(meta)
        if sid not in self._jobs:
            self._jobs.append(sid)
        if self._closing:
            return
        if self._builder is None or not self._builder.is_alive():
            self._builder = threading.Thread(target=self._builder_loop, daemon=True, name="capture-builder")
            self._builder.start()
        self._cv.notify_all()

    def _builder_loop(self) -> None:
        try:
            os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 10)  # Linux: this thread only
        except (AttributeError, OSError):
            pass
        while True:
            with self._lock:
                if self._closing or not self._jobs:
                    if self._builder is threading.current_thread():
                        self._builder = None
                    self._cv.notify_all()
                    return
                sid = self._jobs[0]
                self._building = sid
                self._build_detail = "saving"
            try:
                self._build_one(sid)
            except BuildCancelled:
                pass
            except Exception:  # noqa: BLE001
                log.exception("capture builder: %s", sid)
            finally:
                with self._lock:
                    if self._jobs and self._jobs[0] == sid and not self._closing:
                        self._jobs.popleft()
                        self._job_meta.pop(sid, None)
                    self._building = None
                    self._cv.notify_all()

    def _build_one(self, sid: str) -> None:
        d = self.datasets_dir / sid
        meta = self._meta(d) or {"id": sid}
        recovering = meta.get("status") == "recovering"
        attempts = int(meta.get("recovery_attempts") or 0)
        if recovering:
            if attempts >= MAX_RECOVERY_ATTEMPTS:
                self._fail(d, meta, f"automatic recovery failed {attempts} times; the capture journal is kept in {d}")
                return
            meta = self._update_meta(d, recovery_attempts=attempts + 1)
        journal = d / JOURNAL
        jbytes = journal.stat().st_size if journal.is_file() else 0
        need = estimate_build_bytes(jbytes, int(meta.get("frames") or 0), len(meta.get("cameras") or [None, None, None]))
        free = _free_bytes(d)
        if free < need:
            self._fail(d, meta, f"not enough free disk space to save: {free / 1e9:.1f} GB free, {need / 1e9:.1f} GB needed; "
                                f"the capture journal is kept and saving is retried when the portal restarts", retry=True)
            if recovering:
                self._update_meta(d, recovery_attempts=attempts)
            return

        def progress(text: str) -> None:
            with self._lock:
                self._build_detail = text

        try:
            manifest = build(d, meta, cancelled=lambda: self._closing, progress=progress)
        except BuildCancelled:
            if recovering:
                self._update_meta(d, recovery_attempts=attempts)
            raise
        except BuildError as e:
            self._fail(d, meta, f"saving failed: {e}", retry=e.retry and journal.is_file())
            return
        except Exception as e:  # noqa: BLE001
            log.exception("saving %s failed", sid)
            self._fail(d, meta, f"saving failed: {type(e).__name__}: {e}"[:400], retry=journal.is_file())
            return
        parts = []
        if manifest["interruption"]:
            i = manifest["interruption"]
            parts.append(f"interrupted ({i['reason']}): {i['detail']}" if i.get("detail") else f"interrupted ({i['reason']})")
        if manifest["gaps"]:
            parts.append(f"{manifest['gaps']} gap{'s' if manifest['gaps'] != 1 else ''} without fresh data; "
                         f"saved as {manifest['episodes']} episode{'s' if manifest['episodes'] != 1 else ''}")
        if manifest["integrity"]["dropped_frames"]:
            parts.append(f"{len(manifest['integrity']['dropped_frames'])} damaged frame(s) skipped")
        size = tree_bytes(d / "lerobot") + tree_bytes(d / "mcap") + tree_bytes(d / "index.parquet") + tree_bytes(d / "manifest.json")
        self._update_meta(d, status="complete", detail="; ".join(parts), frames=manifest["frames"], gaps=manifest["gaps"],
                          episodes=manifest["episodes"], ended_at=manifest["ended_at"], interruption=manifest["interruption"],
                          bytes=size, task=manifest["task"])
        try:
            journal.unlink()
        except FileNotFoundError:
            pass
        log.info("saved %s: %d frames, %d episodes", sid, manifest["frames"], manifest["episodes"])

    def _fail(self, d: Path, meta: dict[str, Any], detail: str, retry: bool = False) -> None:
        log.error("capture %s: %s", d.name, detail)
        m = self._update_meta(d, status="error", detail=detail, retry=retry)
        with self._lock:
            self._last_error = {"id": d.name, "task": m.get("task", ""), "started_at": m.get("started_at", 0.0),
                                "frames": int(m.get("frames") or 0), "gaps": int(m.get("gaps") or 0), "status": "error",
                                "detail": detail, "mode": m.get("mode", self.mode), "fps": m.get("fps", self.fps)}

    def _recover(self) -> None:
        """Queue every session a previous process left unfinished."""
        boot = _boot_id()
        for d in self._dataset_dirs():
            journal = d / JOURNAL
            shutil.rmtree(d / WORK, ignore_errors=True)
            meta = self._meta(d)
            if meta is None:
                meta = self._rebuild_meta(d)
                if meta is None:
                    continue
            status = meta.get("status")
            if status == "complete":
                if journal.exists():
                    journal.unlink()  # crashed between commit and cleanup
                continue
            if not journal.is_file():
                if status != "error":
                    self._update_meta(d, status="error", detail="the capture journal is missing; nothing to recover")
                continue
            updates: dict[str, Any] = {"status": "recovering"}
            if status == "recording":
                if meta.get("boot_id") and boot and meta["boot_id"] != boot:
                    why = ("host restarted", "the computer restarted (reboot or power loss) while recording")
                else:
                    why = ("service interrupted", "the portal service stopped unexpectedly (crash or kill) while recording")
                updates["interruption"] = {"reason": why[0], "at": None, "detail": why[1]}
            elif status == "error":
                if not meta.get("retry") or int(meta.get("recovery_attempts") or 0) >= MAX_RECOVERY_ATTEMPTS:
                    continue
            elif status not in ("saving", "recovering"):
                continue
            meta = self._update_meta(d, **updates)
            log.warning("recovering capture session %s (%s)", d.name, status)
            with self._lock:
                self._enqueue(d.name, meta)

    def _rebuild_meta(self, d: Path) -> dict[str, Any] | None:
        """session.json lost or damaged: restore it from the manifest or the journal header."""
        man = _read_json(d / "manifest.json")
        if man is not None and man.get("id") == d.name:
            meta = {"id": d.name, "task": man.get("task", ""), "mode": man.get("mode", ""), "fps": man.get("fps"),
                    "started_at": man.get("started_at", 0.0), "ended_at": man.get("ended_at"), "status": "complete",
                    "detail": "", "frames": man.get("frames", 0), "gaps": man.get("gaps", 0), "episodes": man.get("episodes", 0),
                    "bytes": tree_bytes(d) - tree_bytes(d / SESSION_FILE), "archived": False,
                    "cameras": [c["name"] for c in man.get("cameras", [])], "interruption": man.get("interruption")}
            write_json(d / SESSION_FILE, meta)
            return meta
        if (d / JOURNAL).is_file():
            h = JournalReader(d / JOURNAL).header() or {}
            meta = {"id": d.name, "task": h.get("task", ""), "mode": h.get("mode", ""), "fps": h.get("fps"),
                    "started_at": int(h.get("started_ns", 0)) / 1e9, "ended_at": None, "status": "recording", "detail": "",
                    "frames": 0, "gaps": 0, "episodes": 0, "bytes": 0, "archived": False,
                    "cameras": [c["name"] for c in h.get("cameras", [])], "interruption": None, "recovery_attempts": 0}
            write_json(d / SESSION_FILE, meta)
            return meta
        return None

    # ================================================================== metadata
    def _dataset_dirs(self) -> list[Path]:
        try:
            return sorted(p for p in self.datasets_dir.iterdir() if p.is_dir() and ID_RE.match(p.name))
        except FileNotFoundError:
            return []

    def _dataset_dir(self, sid: Any) -> Path:
        if not isinstance(sid, str) or not ID_RE.match(sid):
            raise KeyError(f"no dataset {sid!r}")
        d = self.datasets_dir / sid
        if not d.is_dir():
            raise KeyError(f"no dataset {sid!r}")
        return d

    def _meta(self, d: Path) -> dict[str, Any] | None:
        p = d / SESSION_FILE
        try:
            st = p.stat()
        except OSError:
            return None
        key = (st.st_mtime_ns, st.st_size)
        hit = self._meta_cache.get(d.name)
        if hit is not None and hit[0] == key:
            return dict(hit[1])
        meta = _read_json(p)
        if meta is not None:
            self._meta_cache[d.name] = (key, meta)
            return dict(meta)
        return None

    def _update_meta(self, d: Path, **fields: Any) -> dict[str, Any]:
        with self._meta_lock:
            meta = _read_json(d / SESSION_FILE) or {"id": d.name}
            meta.update(fields)
            meta["updated_at"] = time.time()
            write_json(d / SESSION_FILE, meta)
            self._meta_cache.pop(d.name, None)
        with self._lock:
            if d.name in self._job_meta:
                self._job_meta[d.name].update(fields)
        return meta

    def _entry(self, d: Path) -> dict[str, Any]:
        meta = self._meta(d)
        if meta is None:
            return {"id": d.name, "task": "", "started_at": 0.0, "frames": 0, "gaps": 0, "bytes": tree_bytes(d), "status": "error",
                    "mode": "", "detail": "unreadable session metadata", "archived": False}
        e = {"id": d.name, "task": meta.get("task", ""), "started_at": float(meta.get("started_at") or 0.0),
             "frames": int(meta.get("frames") or 0), "gaps": int(meta.get("gaps") or 0), "bytes": int(meta.get("bytes") or 0),
             "status": meta.get("status", "error"), "mode": meta.get("mode", ""), "detail": meta.get("detail", ""),
             "archived": bool(meta.get("archived", False)), "fps": meta.get("fps"), "episodes": int(meta.get("episodes") or 0),
             "ended_at": meta.get("ended_at"), "interrupted": bool(meta.get("interruption"))}
        with self._lock:
            active = self._active if self._active is not None and self._active.id == d.name else None
            if active is not None:
                snap = self._snap_active(active)
                e.update(frames=active.frames, gaps=active.gaps, status="recording", detail=snap["detail"],
                         bytes=active.journal.bytes if active.journal is not None else 0)
            elif any(s.id == d.name for s in self._stopping):
                e.update(status="saving", detail="finishing capture")
            elif d.name == self._building:
                e.update(status=meta.get("status") if meta.get("status") in ("saving", "recovering") else "saving",
                         detail=self._build_detail)
            elif d.name in self._jobs:
                e.update(detail="waiting to save")
        if e["status"] != "complete" and active is None:
            e["bytes"] = tree_bytes(d)
        return e

    def _prune_exports(self, keep: Path) -> None:
        try:
            zips = sorted((p for p in self.exports_dir.glob("openyam-*.zip") if p != keep), key=lambda p: p.stat().st_mtime_ns, reverse=True)
        except OSError:
            return
        for p in zips[self.keep_exports - 1:]:
            try:
                p.unlink()
            except OSError:
                pass
        for p in self.exports_dir.glob(".openyam-*.zip.*.tmp"):
            try:
                if time.time() - p.stat().st_mtime > 3600:
                    p.unlink()
            except OSError:
                pass


def _index7(desc: BenchDescription, side: str, joint: str) -> int:
    """Index of ``joint`` in Anvil's command order ``[joint1..joint6, finger_joint1]``."""
    arm = desc.arms[side]
    return len(arm.joint_names) if joint == arm.gripper.joint else arm.joint_names.index(joint)
