"""Processes of one acceptance run: the portal it boots and the worker processes the portal spawns.

Nothing here ever signals a process it cannot prove belongs to this run:

- the portal is our own ``subprocess.Popen`` child (signalled through the ``Popen`` object, which
  refuses once the child has been reaped);
- a worker is signalled only after a pidfd pins the process and ``/proc`` shows that it (1) runs
  ``-m openyam_bench.portal.workers <role>`` with the expected role, (2) is a direct child of
  the portal pid we started (parentage), (3) carries this run's random marker in its
  environment, and (4) runs in this run's portal root (the runtime starts workers there);
- the end-of-run sweep only touches processes that carry the run marker AND run one of the
  portal modules (so an unrelated process can never qualify).

No ``pkill``, no process-group signals, no pid taken from a file without these checks.
"""

from __future__ import annotations

import json
import os
import select
import signal
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request
from dataclasses import asdict, dataclass, field
from pathlib import Path

__all__ = [
    "RUN_ENV",
    "ProcInfo",
    "IdentityError",
    "read_proc",
    "worker_role",
    "check_worker",
    "sigkill_verified",
    "wait_gone",
    "read_workers_json",
    "free_port",
    "Portal",
    "sweep_run_processes",
]

#: environment variable holding the run marker; inherited by the portal and its workers
RUN_ENV = "OPENYAM_ACCEPTANCE_RUN"
WORKERS_MODULE = "openyam_bench.portal.workers"
PORTAL_MODULE = "openyam_bench.portal"

# The portal is started through this tiny launcher: it asks the kernel for SIGTERM when the
# acceptance runner dies (PR_SET_PDEATHSIG survives execve), then execs the real portal, so
# the portal pid IS our Popen pid and a crashed runner never leaves a portal behind.
_LAUNCHER = (
    "import ctypes, os, signal, sys\n"
    "try:\n"
    "    ctypes.CDLL(None, use_errno=True).prctl(1, int(signal.SIGTERM), 0, 0, 0)\n"
    "except Exception:\n"
    "    pass\n"
    "if os.getppid() != int(sys.argv[1]):\n"
    "    sys.exit(4)\n"
    "os.execv(sys.executable, [sys.executable, '-m', 'openyam_bench.portal', *sys.argv[2:]])\n"
)


class IdentityError(RuntimeError):
    """The process is not the one we were asked to touch (or is gone): never signal it."""


@dataclass
class ProcInfo:
    pid: int
    ppid: int
    state: str
    start_ticks: int
    cmdline: list[str]
    cwd: str | None
    marker: str | None
    uid: int | None = None
    extra: dict = field(default_factory=dict)

    def to_dict(self) -> dict:
        return asdict(self)


def _read_bytes(path: str) -> bytes | None:
    try:
        with open(path, "rb") as f:
            return f.read()
    except OSError:
        return None


def parse_stat(text: str) -> tuple[str, int, int]:
    """(state, ppid, start time in clock ticks) from ``/proc/<pid>/stat``; the command name may
    hold spaces and parentheses, so fields are counted after its LAST ``)``."""
    rest = text[text.rindex(")") + 2:].split()
    # rest[0] = field 3 (state), rest[1] = field 4 (ppid), rest[19] = field 22 (starttime)
    return rest[0], int(rest[1]), int(rest[19])


def read_proc(pid: int) -> ProcInfo | None:
    """Identity facts of ``pid`` from /proc, or None when it does not exist (or is unreadable)."""
    raw = _read_bytes(f"/proc/{pid}/stat")
    if raw is None:
        return None
    try:
        state, ppid, start = parse_stat(raw.decode("utf-8", "replace"))
    except (ValueError, IndexError):
        return None
    cmd = _read_bytes(f"/proc/{pid}/cmdline") or b""
    cmdline = [c.decode("utf-8", "replace") for c in cmd.split(b"\0") if c]
    try:
        cwd = os.readlink(f"/proc/{pid}/cwd")
    except OSError:
        cwd = None
    marker = None
    env = _read_bytes(f"/proc/{pid}/environ")
    if env:
        prefix = (RUN_ENV + "=").encode()
        for item in env.split(b"\0"):
            if item.startswith(prefix):
                marker = item[len(prefix):].decode("utf-8", "replace")
                break
    try:
        uid = os.stat(f"/proc/{pid}").st_uid
    except OSError:
        uid = None
    return ProcInfo(pid=pid, ppid=ppid, state=state, start_ticks=start, cmdline=cmdline, cwd=cwd, marker=marker, uid=uid)


def worker_role(cmdline: list[str]) -> str | None:
    """``backend`` / ``camera`` for ``python -m openyam_bench.portal.workers <role>``, else None."""
    for i, arg in enumerate(cmdline[:-2] if len(cmdline) >= 3 else []):
        if arg == "-m" and cmdline[i + 1] == WORKERS_MODULE:
            role = cmdline[i + 2]
            return role if role in ("backend", "camera") else None
    return None


def runs_portal_module(cmdline: list[str]) -> bool:
    """True for ``python -m openyam_bench.portal ...`` and ``python -m openyam_bench.portal.workers ...``."""
    return any(a == "-m" and i + 1 < len(cmdline) and cmdline[i + 1] in (PORTAL_MODULE, WORKERS_MODULE)
               for i, a in enumerate(cmdline))


def check_worker(info: ProcInfo | None, *, role: str, portal_pid: int, run_id: str, root: Path) -> ProcInfo:
    """Raise :class:`IdentityError` unless ``info`` is a live ``role`` worker of OUR portal."""
    if info is None:
        raise IdentityError("process does not exist")
    if info.state in ("Z", "X"):
        raise IdentityError(f"pid {info.pid} is a zombie/dead process")
    got = worker_role(info.cmdline)
    if got != role:
        raise IdentityError(f"pid {info.pid} is not a portal {role} worker (cmdline {' '.join(info.cmdline)[:200]!r})")
    if info.ppid != portal_pid:
        raise IdentityError(f"pid {info.pid} has parent {info.ppid}, not the portal {portal_pid}")
    if info.marker != run_id:
        raise IdentityError(f"pid {info.pid} does not carry this run's marker")
    if info.cwd is None or Path(info.cwd).resolve() != Path(root).resolve():
        raise IdentityError(f"pid {info.pid} runs in {info.cwd}, not in the run's portal root {root}")
    if info.uid is not None and info.uid != os.getuid():
        raise IdentityError(f"pid {info.pid} belongs to uid {info.uid}")
    return info


def wait_gone(pid: int, timeout: float, *, start_ticks: int | None = None) -> bool:
    """True once ``pid`` no longer exists (or now belongs to a process started later)."""
    deadline = time.monotonic() + timeout
    while True:
        info = read_proc(pid)
        if info is None or info.state in ("Z", "X") or (start_ticks is not None and info.start_ticks != start_ticks):
            return True
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.05)


def sigkill_verified(pid: int, verify, *, wait_s: float = 10.0) -> dict:
    """SIGKILL ``pid`` only if ``verify(read_proc(pid))`` accepts it; returns what was done.

    A pidfd is opened FIRST, so the process that was verified is exactly the process that
    receives the signal (a recycled pid cannot be hit). ``verify`` raises IdentityError to refuse."""
    t0 = time.monotonic()
    fd = None
    if hasattr(os, "pidfd_open"):
        try:
            fd = os.pidfd_open(pid)
        except ProcessLookupError:
            raise IdentityError(f"pid {pid} does not exist") from None
        except OSError:
            fd = None
    try:
        info = verify(read_proc(pid))
        wall = time.time()
        if fd is not None:
            signal.pidfd_send_signal(fd, signal.SIGKILL)
        else:  # pragma: no cover - kernels without pidfd: re-verify right before the signal
            again = read_proc(pid)
            if again is None or again.start_ticks != info.start_ticks:
                raise IdentityError(f"pid {pid} changed identity before the signal")
            os.kill(pid, signal.SIGKILL)
        gone = False
        if fd is not None:
            p = select.poll()
            p.register(fd, select.POLLIN)
            gone = bool(p.poll(max(0, int(wait_s * 1000))))
        if not gone:
            gone = wait_gone(pid, max(0.0, wait_s - (time.monotonic() - t0)), start_ticks=info.start_ticks)
        return {"pid": pid, "ppid": info.ppid, "role": worker_role(info.cmdline), "start_ticks": info.start_ticks,
                "cmdline": info.cmdline, "cwd": info.cwd, "signal": "SIGKILL", "killed_at": wall,
                "exited": gone, "exit_wait_s": round(time.monotonic() - t0, 3)}
    finally:
        if fd is not None:
            os.close(fd)


def read_workers_json(root: Path) -> dict | None:
    """``root/workers.json`` (written atomically by the runtime), or None if missing/garbled."""
    try:
        data = json.loads((Path(root) / "workers.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def free_port(host: str = "127.0.0.1") -> int:
    """A port that was free on ``host`` a moment ago (the portal binds it right after)."""
    fam = socket.AF_INET6 if ":" in host else socket.AF_INET
    with socket.socket(fam, socket.SOCK_STREAM) as s:
        s.bind((host, 0))
        return int(s.getsockname()[1])


def port_is_free(host: str, port: int) -> bool:
    fam = socket.AF_INET6 if ":" in host else socket.AF_INET
    with socket.socket(fam, socket.SOCK_STREAM) as s:
        try:
            s.bind((host, port))
        except OSError:
            return False
    return True


class Portal:
    """One portal service process (``python -m openyam_bench.portal``) owned by this run."""

    def __init__(self, *, python: str, repo: Path, mode: str, host: str, port: int, root: Path, log_path: Path,
                 run_id: str, env: dict | None = None):
        self.python = python
        self.repo = Path(repo)
        self.mode = mode
        self.host = host
        self.port = int(port)
        self.root = Path(root)
        self.log_path = Path(log_path)
        self.run_id = run_id
        self.extra_env = dict(env or {})
        self.proc: subprocess.Popen | None = None
        self.starts: list[dict] = []
        self._log = None

    @property
    def base_url(self) -> str:
        h = f"[{self.host}]" if ":" in self.host else self.host
        return f"http://{h}:{self.port}"

    @property
    def pid(self) -> int | None:
        return self.proc.pid if self.proc is not None else None

    def env(self) -> dict:
        env = dict(os.environ)
        env.update(self.extra_env)
        env[RUN_ENV] = self.run_id
        pp = str(self.repo)
        env["PYTHONPATH"] = pp + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
        env["PYTHONUNBUFFERED"] = "1"
        for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS"):
            env.setdefault(k, "1")
        env.setdefault("LP_NUM_THREADS", "2")
        return env

    def argv(self) -> list[str]:
        argv = [self.python, "-c", _LAUNCHER, str(os.getpid()), "--mode", self.mode, "--host", self.host,
                "--port", str(self.port), "--root", str(self.root), "--log-level", "info"]
        if self.host not in ("127.0.0.1", "::1", "localhost"):  # e.g. 127.0.0.7: the portal checks Host
            argv += ["--allow-host", self.host]
        return argv

    def start(self) -> int:
        if self.proc is not None and self.proc.poll() is None:
            raise RuntimeError("portal already running")
        self.root.mkdir(parents=True, exist_ok=True)
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        if self._log is not None:
            self._log.close()
        self._log = open(self.log_path, "ab", buffering=0)  # noqa: SIM115 - kept for the process lifetime
        self._log.write(f"\n===== acceptance: starting portal at {time.strftime('%Y-%m-%dT%H:%M:%S%z')} =====\n".encode())
        self.proc = subprocess.Popen(self.argv(), cwd=str(self.repo), env=self.env(), stdin=subprocess.DEVNULL,
                                     stdout=self._log, stderr=subprocess.STDOUT, close_fds=True)
        self.starts.append({"pid": self.proc.pid, "at": time.time()})
        return self.proc.pid

    def alive(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def healthz(self, timeout: float = 2.0) -> dict | None:
        try:
            with urllib.request.urlopen(self.base_url + "/healthz", timeout=timeout) as r:  # noqa: S310 - loopback
                if r.status == 200:
                    return json.loads(r.read())
        except (OSError, ValueError, urllib.error.URLError):
            return None
        return None

    def wait_healthy(self, timeout: float) -> dict:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if not self.alive():
                raise RuntimeError(f"portal exited with status {self.proc.returncode if self.proc else '?'} "
                                   f"(see {self.log_path})")
            h = self.healthz()
            if h is not None:
                return h
            time.sleep(0.2)
        raise TimeoutError(f"portal not healthy within {timeout:.0f} s (see {self.log_path})")

    def kill_hard(self, wait_s: float = 15.0) -> dict:
        """SIGKILL our own portal child (the service crash case) and reap it."""
        if self.proc is None or self.proc.poll() is not None:
            raise IdentityError("the portal process is not running")
        pid = self.proc.pid
        info = read_proc(pid)
        if info is None or not runs_portal_module(info.cmdline) or info.marker != self.run_id or info.ppid != os.getpid():
            raise IdentityError(f"pid {pid} is not this run's portal")
        wall = time.time()
        self.proc.kill()  # Popen: never signals once reaped
        try:
            self.proc.wait(wait_s)
        except subprocess.TimeoutExpired:
            pass
        return {"pid": pid, "signal": "SIGKILL", "killed_at": wall, "returncode": self.proc.returncode,
                "cmdline": info.cmdline}

    def stop(self, grace: float = 25.0) -> int | None:
        """Graceful stop (SIGTERM, then SIGKILL after ``grace``) of our own child."""
        p = self.proc
        if p is None:
            return None
        if p.poll() is None:
            p.terminate()
            try:
                p.wait(grace)
            except subprocess.TimeoutExpired:
                p.kill()
                try:
                    p.wait(10)
                except subprocess.TimeoutExpired:
                    pass
        if self._log is not None:
            try:
                self._log.close()
            except OSError:
                pass
            self._log = None
        return p.returncode


def sweep_run_processes(run_id: str, *, kill: bool = True) -> list[dict]:
    """Processes still carrying this run's marker and running a portal module (after the
    portal stopped there should be none). With ``kill`` they are SIGKILLed through a pidfd
    after the same identity check. Returns what was found."""
    found = []
    me = os.getpid()
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid == me:
            continue
        info = read_proc(pid)
        if info is None or info.marker != run_id or not runs_portal_module(info.cmdline):
            continue
        if info.uid is not None and info.uid != os.getuid():
            continue
        rec = {"pid": pid, "ppid": info.ppid, "cmdline": info.cmdline, "killed": False}
        if kill:
            def verify(i: ProcInfo | None, want=info) -> ProcInfo:
                if i is None or i.start_ticks != want.start_ticks or i.marker != run_id or not runs_portal_module(i.cmdline):
                    raise IdentityError("changed identity")
                return i
            try:
                rec["killed"] = bool(sigkill_verified(pid, verify, wait_s=5.0)["exited"])
            except IdentityError as e:
                rec["detail"] = str(e)
        found.append(rec)
    return found


if __name__ == "__main__":  # pragma: no cover - manual diagnostics
    print(json.dumps(read_proc(int(sys.argv[1])).to_dict() if len(sys.argv) > 1 else None, indent=2))
