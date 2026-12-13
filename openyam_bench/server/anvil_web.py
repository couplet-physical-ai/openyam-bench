"""``anvil`` backend, CURRENT stack: the real OpenYAM bench through Anvil's web app (``anvil-web``, port 8026).

Since late November 2026 an Anvil Devbox runs the ``anvil-robotics`` SDK (proprietary, PyPI) under ``anvil-web``
(Apache-2.0, https://github.com/anvil-robotics/anvil-web), whose REST API "powers the Web App" and is meant for
"controlling the robot from your own services, even remotely" (docs.anvil.bot, Anvil SDK architecture overview).
This backend speaks only that public API; it neither imports nor needs the SDK:

- ``GET /api/v1/system``, ``/robot``, ``/workcell``, ``/workcell/urdf/joints`` once at start (identify the box, the
  robot's phase, the arms and the actuator of each joint, ``urdf = scale * q[actuator] + offset``);
- ``WS /api/v1/stream`` subscribed to ``state`` (60 Hz), ``robot`` (5 Hz) and ``events``; anvil-web sends a topic
  only when its data changed, so a ``flush`` every 0.1 s makes it resend every topic: a robot at rest still shows
  fresh state, and a loop that stopped (its ``t_ns`` frozen) shows up as stale data instead of silence;
- ``WS /api/v1/cameras/stream`` subscribed to the mapped cameras (binary: 4-byte length, JSON header, JPEG),
  acknowledged frame by frame so the server sends the newest frame, never a queue of old ones;
- commands: ``POST /api/v1/policy/command`` ``{"controller": "joint", "q_rad": [...], "grips": [...]}`` with every
  actuator in actuator order, only when a command changes, and only while Anvil says the POLICY drives the arms
  (``policy.driving == "policy"``, robot ``up``, homed, not paused). Who drives is the operator's choice in Anvil's
  own web app (mode Policy or Policy + teleop, then Activate); this backend never hands the arms over itself, so it
  never takes them from the Quest or any teleop driver.

Never sent by this backend: ``PUT /driving``, ``POST /robot`` (Activate), ``/robot/home``, ``/robot/rehome``,
``/robot/dehome``, ``DELETE /robot`` (dehomes), ``/robot/estop``, ``/robot/release``, settings, workcell, driver or
camera changes. Activating is the operator's, in Anvil's web app (http://<tower>:8026); its Activate button enables
the drives AND runs Anvil's homing (``POST /robot`` then ``/robot/home``), so the arms move.

Control continuity (:meth:`AnvilWebBackend.freshness` ``commandable``, ``command_epoch``, ``command_status``): every
time the arms stop or start being the policy's (teleop takes over or hands back, e-stop, phase change, reconnect) and
every time a command is not applied (202 while teleop drives), refused (409/422) or not delivered, the backend
forgets its targets and bumps ``command_epoch``: nothing is retried or replayed, and the next target is only a
reference. The controls layer must treat a new ``command_epoch`` as a break (disarm, hold the measured position,
re-arm) before it moves the arms again.

Units: our joint angles are the URDF joints of Anvil's OpenYAM v2 (the twin uses Anvil's own numbers), our gripper
is ``finger_joint1``, per-finger travel in m, so Anvil's jaw opening is ``2 * position``. Targets go out as planned:
no clamps, bounds, rate limits or e-stops here (CONTRACT: no limits in the server). Anvil's own stack enforces its
joint position and velocity limits and blocks stale commands on its side ("Safety on every tick", Anvil SDK docs);
an opening past the gripper's travel "is held at the end of it" (anvil.control.GripperCommand).

Commands leave on a sender thread through a one-slot mailbox: the control loop never waits on the network, and if
the network is slower than the loop only the newest target is sent (older ones are superseded, never queued or
replayed). A refused, not applied or undelivered command is a break (see above), never retried.
"""

from __future__ import annotations

import http.client
import json
import logging
import math
import threading
import time
from collections import deque
from typing import Any

import numpy as np

from .. import _version
from ..description import ARM_SIDES, BenchDescription
from ..geometry import Pose
from ..types import CameraFrame
from .anvil_common import CameraCache
from .backend import ArmCommand, Backend, JointReading

log = logging.getLogger("openyam_bench.anvil_web")

__all__ = ["AnvilWebBackend", "AnvilWebClient", "AnvilWebError", "DEFAULT_PORT", "LIVE_PHASES", "ARM_JOINTS",
           "resolve_arms"]

DEFAULT_PORT = 8026
API = "/api/v1"
#: phases in which the loop runs and streams state (anvil_web.models.Phase)
LIVE_PHASES = frozenset({"up", "homing", "estopped", "burning_in"})
#: Anvil's motor names for one arm, in our joint order; the gripper's motor is "gripper"
ARM_JOINTS = tuple(f"joint_{i}" for i in range(1, 7))
GRIPPER = "gripper"
FLUSH_S = 0.1  # state-stream heartbeat: anvil-web sends a topic only when it changed, a flush resends it
IDLE_RECONNECT_S = 2.0  # open a fresh HTTP connection for a command after this much idle (no stale keep-alive)


class AnvilWebError(RuntimeError):
    """A non-2xx answer from anvil-web: ``status``, its ``code`` and ``message`` (anvil-web's ErrorBody)."""

    def __init__(self, method: str, path: str, status: int, code: str, message: str):
        super().__init__(f"{method} {API}{path} -> {status} {code}: {message}")
        self.method, self.path, self.status, self.code, self.message = method, path, status, code, message


def url_host(host: str) -> str:
    return f"[{host}]" if ":" in host and not host.startswith("[") else host


class AnvilWebClient:
    """Minimal anvil-web REST client on stdlib ``http.client``: bounded timeouts, no ``Origin`` header (anvil-web
    lets scripts through and refuses foreign browser pages), JSON in and out. Thread-safe: each call opens its own
    connection unless ``keep`` is given."""

    def __init__(self, host: str, port: int = DEFAULT_PORT, timeout: float = 2.0):
        self.host, self.port, self.timeout = host, int(port), float(timeout)
        self.base = f"http://{url_host(host)}:{self.port}"

    def ws_url(self, path: str) -> str:
        return f"ws://{url_host(self.host)}:{self.port}{API}{path}"

    def _conn(self, timeout: float | None) -> http.client.HTTPConnection:
        return http.client.HTTPConnection(self.host.strip("[]"), self.port, timeout=self.timeout if timeout is None else timeout)

    def request(self, method: str, path: str, body: Any = None, timeout: float | None = None,
                conn: http.client.HTTPConnection | None = None) -> tuple[int, str, bytes]:
        """``(status, content_type, body)``. Network failures raise :class:`ConnectionError`."""
        headers = {"Accept": "application/json", "User-Agent": f"openyam-bench/{_version.__version__}"}
        data = None
        if body is not None:
            data = json.dumps(body, allow_nan=False).encode()
            headers["Content-Type"] = "application/json"
        own = conn is None
        c = self._conn(timeout) if own else conn
        try:
            c.request(method, API + path, body=data, headers=headers)
            r = c.getresponse()
            raw = r.read()
            return r.status, r.getheader("Content-Type", "") or "", raw
        except (OSError, http.client.HTTPException) as e:
            if not own:
                c.close()
            raise ConnectionError(f"{method} {self.base}{API}{path}: {type(e).__name__}: {e}") from e
        finally:
            if own:
                c.close()

    def call(self, method: str, path: str, body: Any = None, timeout: float | None = None,
             conn: http.client.HTTPConnection | None = None) -> tuple[int, Any]:
        """``(status, parsed JSON or None)`` for a 2xx; raises :class:`AnvilWebError` for anything else."""
        status, ctype, raw = self.request(method, path, body, timeout, conn)
        parsed: Any = None
        if raw and "json" in ctype:
            try:
                parsed = json.loads(raw)
            except ValueError:
                parsed = None
        if not 200 <= status < 300:
            code = parsed.get("code", "") if isinstance(parsed, dict) else ""
            msg = parsed.get("message", "") if isinstance(parsed, dict) else raw[:200].decode(errors="replace")
            raise AnvilWebError(method, path, status, code or str(status), msg or http.client.responses.get(status, ""))
        return status, parsed

    def get_json(self, path: str, timeout: float | None = None) -> Any:
        return self.call("GET", path, timeout=timeout)[1]

    def get_bytes(self, path: str, timeout: float | None = None) -> tuple[str, bytes]:
        status, ctype, raw = self.request("GET", path, timeout=timeout)
        if not 200 <= status < 300:
            try:
                b = json.loads(raw)
            except ValueError:
                b = {}
            b = b if isinstance(b, dict) else {}
            raise AnvilWebError("GET", path, status, b.get("code", str(status)), b.get("message", ""))
        return ctype, raw


def resolve_arms(workcell: dict) -> tuple[dict[str, str], list[str]]:
    """Our ``left``/``right`` -> the workcell's arm names: the follower arm whose ``side`` is that side (Anvil assigns
    sides from the drives' identity, and its robot page can swap them), else a side-less follower named after it.
    Returns ``(mapping, problems)``; a side with no arm or two arms is a problem, never a guess."""
    arms = [a for a in (workcell.get("robot") or {}).get("arms") or [] if isinstance(a, dict)]
    followers = [a for a in arms if (a.get("role") or "follower") == "follower"]
    names = [str(a.get("name")) for a in arms]
    out: dict[str, str] = {}
    problems: list[str] = []
    for side in ARM_SIDES:
        by_side = [str(a.get("name")) for a in followers if a.get("side") == side]
        if len(by_side) == 1:
            out[side] = by_side[0]
        elif by_side:
            problems.append(f"{len(by_side)} follower arms say they are the {side} arm ({', '.join(by_side)}): fix the "
                            "sides on the Anvil robot page")
        else:
            by_name = [str(a.get("name")) for a in followers if a.get("name") == side and not a.get("side")]
            if by_name:
                out[side] = by_name[0]
            else:
                problems.append(f"the Anvil workcell has no {side!r} arm (arms: {', '.join(names) or 'none'}): pick "
                                "the OpenYAM v2 bimanual preset on the Anvil robot page; the Devbox assigns left/right by "
                                "drive identity and the robot page can swap them")
    if len(out) == 2 and out["left"] == out["right"]:
        problems.append(f"one arm ({out['left']}) is both left and right")
    return out, problems


def parse_camera_frame(data: bytes) -> tuple[dict, bytes] | None:
    """One ``WS /cameras/stream`` binary message -> ``(header, jpeg)``; None if malformed."""
    if len(data) < 4:
        return None
    n = int.from_bytes(data[:4], "big")
    if n <= 0 or 4 + n > len(data):
        return None
    try:
        header = json.loads(data[4:4 + n])
    except ValueError:
        return None
    if not isinstance(header, dict):
        return None
    return header, data[4 + n:]


class _JointMap:
    """Where each of our joints is in Anvil's actuator order, from ``GET /workcell/urdf/joints``."""

    def __init__(self, urdf_joints: list[dict], workcell: dict, arms: dict[str, str]):
        self.arm_order = [a.get("name") for a in (workcell.get("robot") or {}).get("arms") or []]
        self.arms = dict(arms)
        found: dict[tuple[str, str], tuple[int, float, float]] = {}
        #: torque full scale per actuator, N*m: the stream's ``tau`` is a share of it (anvil_web.models.UrdfJoint)
        self.tau_max: dict[int, float] = {}
        n = 0
        for j in urdf_joints:
            a, jn, act = j.get("arm"), j.get("joint"), j.get("actuator")
            if act is None:
                continue
            n = max(n, int(act) + 1)
            key = (a, jn)
            if key not in found:
                found[key] = (int(act), float(j.get("scale", 1.0) or 1.0), float(j.get("offset", 0.0) or 0.0))
            if j.get("tau_max_nm") is not None:
                self.tau_max.setdefault(int(act), float(j["tau_max_nm"]))
        self.n_actuators = n
        missing = []
        self.joint: dict[str, list[tuple[int, float, float]]] = {}
        self.gripper: dict[str, int] = {}
        for side, name in self.arms.items():
            if name not in self.arm_order:
                missing.append(f"arm {name!r}")
                continue
            idx = []
            for jn in ARM_JOINTS:
                got = found.get((name, jn))
                if got is None:
                    missing.append(f"{name} {jn}")
                else:
                    idx.append(got)
            self.joint[side] = idx
            g = found.get((name, GRIPPER))
            if g is None:
                missing.append(f"{name} {GRIPPER}")
            else:
                self.gripper[side] = g[0]
        if missing:
            raise RuntimeError(
                f"the Anvil workcell lacks {', '.join(missing)} (arms {self.arm_order}, "
                f"joints {sorted({f'{a} {j}' for a, j in found})}): it is not an OpenYAM bimanual bench with grippers")
        self.side_of_arm = {name: side for side, name in self.arms.items()}


class AnvilWebBackend(Backend):
    """Drive the real bench through anvil-web. ``cameras`` maps our camera names to anvil-web camera names;
    ``arms`` maps our sides to anvil-web arm names (default ``left``/``right``)."""

    kind = "anvil"
    interface = "anvil-web"
    capabilities = frozenset({"velocity"})

    def __init__(self, description: BenchDescription, host: str, port: int = DEFAULT_PORT, control_hz: float = 50.0,
                 connect_timeout: float = 5.0, cameras: dict[str, str] | None = None, arms: dict[str, str] | None = None,
                 camera_hz: float = 30.0, http_timeout: float = 2.0, allow_sim: bool = False):
        super().__init__(description)
        description.control_hz = float(control_hz)
        description.simulated = False
        description.backend = self.kind
        self.cameras = {n: (cameras or {}).get(n) or n for n in description.cameras}
        for n, c in description.cameras.items():
            c.depth = False  # Anvil camera modules are RGB-only MJPEG
            c.topic = self.cameras[n]  # the source this camera reads, for display
        self.arm_names: dict[str, str] = dict(arms) if arms else {}  # resolved from the workcell at start when empty
        self.host, self.port = host, int(port)
        self.http = AnvilWebClient(host, port, http_timeout)
        self.url = self.http.base
        self.connect_timeout = float(connect_timeout)
        self.camera_hz = float(camera_hz)
        self.allow_sim = allow_sim
        self.system: dict = {}
        self.map: _JointMap | None = None
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._closed = threading.Event()
        # state stream
        self._state: dict | None = None
        self._state_t = 0.0  # time.monotonic() when a state with a new t_ns arrived
        self._state_tns: int | None = None
        self._state_n = 0
        self._state_epoch = 0  # stream epoch the newest state came in on
        # per actuator: the last finite measurement and when it came (a drive that goes silent keeps its last value,
        # and its age grows: joints_age_s is the oldest of our arms' joints, so stale joints are visible)
        self._q: list[float | None] = []
        self._qd: list[float] = []
        self._tau: list[float] = []
        self._q_t: list[float] = []
        self._grip_prev: dict[str, tuple[int, float]] = {}
        self._grip_dq: dict[str, float] = {s: 0.0 for s in ARM_SIDES}
        self._grip_last: dict[str, float] = {}
        self._grip_t: dict[str, float] = {}
        self._robot: dict = {}
        self._events: deque = deque(maxlen=20)
        self._ws_connected = False
        self._ws_epoch = 0
        self._ws_error: str | None = None
        self._have_state = threading.Event()
        self._have_robot = threading.Event()
        # commands
        self._sent: dict[str, np.ndarray] = {}
        self._commanded: dict[str, bool] = {}
        self._hold: tuple[list[float], list[dict | None]] | None = None
        self._pending: dict | None = None
        self._cmd_stats = {"sent": 0, "applied": 0, "not_applied": 0, "refused": 0, "failed": 0, "superseded": 0,
                           "blocked": 0}
        self._cmd_error: str | None = None
        self._cmd_note: str | None = None
        self._commandable = False
        self._blocked_reason: str | None = "not connected"
        self._cmd_epoch = 0
        self._cmd_status: dict = {"state": "idle", "detail": "", "t": 0.0, "seq": 0}
        # cameras
        self._anvil_cam = {v: k for k, v in self.cameras.items()}
        self._cams = CameraCache(list(description.cameras), {n: (c.width, c.height) for n, c in description.cameras.items()})
        self._cam_connected = False
        self._cam_error: str | None = None
        self._threads: list[threading.Thread] = []
        self._next_tick = 0.0

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> None:
        url = self.url
        try:
            self.system = self.http.get_json("/system", timeout=self.connect_timeout) or {}
        except ConnectionError as e:
            raise ConnectionError(f"cannot reach the Anvil web app at {url}: {e}") from e
        except AnvilWebError as e:
            raise RuntimeError(f"{url} answered, but not as the Anvil web app: {e}") from e
        if not isinstance(self.system, dict) or "anvil_version" not in self.system:
            raise RuntimeError(f"{url}/api/v1/system is not the Anvil web app's (no anvil_version)")
        robot = self.http.get_json("/robot", timeout=self.connect_timeout) or {}
        if robot.get("sim") and not self.allow_sim:
            raise RuntimeError(f"the Anvil web app at {url} runs its SIM, not the arms: choose the hardware there "
                               "(robot page, while the robot is down) or use the portal's simulation modes")
        phase = robot.get("phase")
        if phase not in LIVE_PHASES:
            raise RuntimeError(_phase_hint(phase, robot.get("error"), url))
        workcell = self.http.get_json("/workcell", timeout=self.connect_timeout) or {}
        joints = self.http.get_json("/workcell/urdf/joints", timeout=self.connect_timeout) or []
        resolved, problems = resolve_arms(workcell)
        if problems:
            raise RuntimeError("; ".join(problems))
        if self.arm_names and self.arm_names != resolved:
            raise RuntimeError(f"the Anvil workcell's arms are now {resolved}, not {self.arm_names} as the config says: "
                               "run the doctor again (python -m openyam_bench.doctor --fix)")
        self.arm_names = resolved
        self.map = _JointMap(joints, workcell, self.arm_names)
        q_rad = robot.get("q_rad")
        if q_rad is not None:
            unmeasured = [f"{self.arm_names[s]} {ARM_JOINTS[i]}" for s in ARM_SIDES
                          for i, (act, _, _) in enumerate(self.map.joint[s]) if act >= len(q_rad) or q_rad[act] is None]
            if unmeasured:
                raise RuntimeError(f"Anvil reports no measured position for {', '.join(unmeasured)}: those drives have "
                                   f"not answered since the robot came up (see the robot page at {url})")
        with self._lock:
            self._robot = robot
            ok, why = commandable(robot)
            self._blocked_reason = None if ok else why  # becomes commandable once the stream is up and says so
        self._cams.start()
        for target, name in ((self._state_loop, "state"), (self._camera_loop, "cameras"), (self._sender_loop, "sender")):
            th = threading.Thread(target=target, daemon=True, name=f"openyam-anvil-web-{name}")
            th.start()
            self._threads.append(th)
        if not (self._have_state.wait(self.connect_timeout) and self._have_robot.wait(self.connect_timeout)):
            err = self._ws_error
            self.close()
            raise RuntimeError(f"no state from {self.http.ws_url('/stream')} within {self.connect_timeout:.0f} s"
                               + (f": {err}" if err else ": is the robot's loop running?"))
        with self._lock:
            q = list(self._q)
            glast = dict(self._grip_last)
        short = [self.arm_names[s] for s in ARM_SIDES
                 if any(a >= len(q) or q[a] is None for a, _, _ in self.map.joint[s])]
        nogrip = [self.arm_names[s] for s in ARM_SIDES if s not in glast]
        if short or nogrip:
            self.close()
            raise RuntimeError(f"Anvil's state lacks {'joints of ' + ', '.join(short) if short else ''}"
                               f"{'; ' if short and nogrip else ''}{'a gripper opening for ' + ', '.join(nogrip) if nogrip else ''}"
                               f" (a gripper drive that did not answer comes up undriven; check the robot page at {url})")
        self._next_tick = time.monotonic()

    def close(self) -> None:
        self._closed.set()
        with self._cond:
            self._cond.notify_all()
        for th in self._threads:
            th.join(3)
        self._cams.close()

    def now(self) -> float:
        return time.monotonic()

    # ------------------------------------------------------------------ joints
    def read(self) -> dict[str, JointReading]:
        m = self.map
        with self._lock:
            q, qd, tau = list(self._q), list(self._qd), list(self._tau)
            gdq = dict(self._grip_dq)
            glast = dict(self._grip_last)
        if not q or m is None:
            raise RuntimeError("no state from the Anvil web app yet")
        tmax = m.tau_max
        out = {}
        for s in ARM_SIDES:
            idx = m.joint[s]
            qa = np.array([_num(q, a) * k + o for a, k, o in idx])
            dqa = np.array([_num(qd, a) * k for a, k, _ in idx])
            ta = np.array([_num(tau, a) * tmax.get(a, 1.0) / k for a, k, _ in idx])  # share of full scale -> N*m
            g = m.gripper[s]
            g_force = _num(tau, g) * tmax.get(g, 1.0) * self.description.arms[s].gripper.force_per_torque  # N on finger_joint1
            out[s] = JointReading(qa, dqa, ta, glast.get(s, 0.0), gdq.get(s, 0.0), g_force)
        return out

    def write(self, commands: dict[str, ArmCommand]) -> None:
        changed = False
        with self._lock:
            for s, cmd in commands.items():
                data = np.concatenate([np.asarray(cmd.q, dtype=float), [float(cmd.gripper_q)]])
                last = self._sent.get(s)
                self._sent[s] = data
                if last is None or np.array_equal(last, data):  # first tick after any break = a reference: never sent
                    continue
                self._commanded[s] = True
                changed = True
            if not changed:
                return
            if not self._commandable:  # not the policy's arms: nothing is sent, nothing is kept for later
                self._cmd_stats["blocked"] += 1
                self._commanded.clear()
                self._set_status_locked("blocked", self._blocked_reason or "the policy does not drive the arms")
                return
            payload = self._joint_target_locked()
            if payload is None:
                return
            if self._pending is not None:
                self._cmd_stats["superseded"] += 1
            self._pending = payload
            self._cond.notify_all()

    def _joint_target_locked(self) -> dict | None:
        """The full ``joint`` command (anvil-web commands every actuator). Arms we commanded since the last break go
        to their targets; every other actuator (an arm we have not commanded, the gripper motors, which ``joint`` does
        not read) holds where it measured at the first command after the break. That hold is frozen, not re-measured
        per command, so an idle arm neither jumps to an old target nor creeps with gravity sag."""
        m, st = self.map, self._state
        if m is None or st is None or self._state_epoch != self._ws_epoch:
            return None  # no state on this connection yet: nothing to hold against
        if self._hold is None:
            q = list(self._q)
            grip_acts = set(m.gripper.values())
            missing = [i for i in range(m.n_actuators) if (i >= len(q) or q[i] is None) and i not in grip_acts]
            if missing:
                self._cmd_error = (f"not sent: actuators {missing} have no measured position to hold "
                                   "(their drives have not answered)")
                return None
            holds: list[dict | None] = []
            for name in m.arm_order:
                side = m.side_of_arm.get(name)
                if side is not None and side in self._grip_last:
                    holds.append({"opening_m": 2.0 * self._grip_last[side]})
                else:
                    holds.append(None)  # an arm whose gripper the stack does not drive
            # a gripper motor's q_rad entry is not read by anvil-web; send its last value (or 0.0) in its place
            self._hold = ([float(q[i]) if i < len(q) and q[i] is not None else 0.0 for i in range(m.n_actuators)], holds)
        q_rad = list(self._hold[0])
        grips = list(self._hold[1])
        for s in ARM_SIDES:
            if not self._commanded.get(s) or s not in self._sent:
                continue
            data = self._sent[s]
            for i, (a, k, o) in enumerate(m.joint[s]):
                q_rad[a] = (float(data[i]) - o) / k
            grips[m.arm_order.index(self.arm_names[s])] = {"opening_m": 2.0 * float(data[6])}
        return {"controller": "joint", "q_rad": q_rad, "grips": grips}

    def tick(self) -> None:
        self._next_tick += self.dt
        delay = self._next_tick - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        elif delay < -self.dt:  # fell behind: re-phase instead of bursting
            self._next_tick = time.monotonic()

    def tcp_world(self, side: str, q: np.ndarray) -> Pose | None:
        return None  # model FK, in our world frame (Anvil's tool frames are in its workcell frame)

    # ------------------------------------------------------------------ cameras
    def read_camera(self, name: str, depth: bool = False) -> CameraFrame:
        """Newest frame of camera ``name``; never waits (raises ``TimeoutError`` while none has arrived)."""
        cd = self.description.cameras.get(name)
        if cd is None:
            raise KeyError(name)
        return self._cams.frame(cd, self.cameras[name])

    def latest_jpeg(self, name: str) -> tuple[float, int, bytes] | None:
        """``(t_monotonic, seq, jpeg)`` of camera ``name``'s newest frame, undecoded; None before the first."""
        return self._cams.latest_jpeg(name)

    # ------------------------------------------------------------------ health
    def freshness(self) -> dict:
        """How live this backend's data is (ages in s on this host's monotonic clock) and what Anvil says."""
        now = time.monotonic()
        with self._lock:
            robot = dict(self._robot)
            pol = robot.get("policy") or {}
            out = {
                "interface": self.interface,
                "url": self.url,
                "connected": self._ws_connected,
                "epoch": self._ws_epoch,
                "state_age_s": (now - self._state_t) if self._state_t else None,
                "joints_age_s": self._joints_age_locked(now),
                "state_messages": self._state_n,
                "phase": robot.get("phase"),
                "homed": robot.get("homed"),
                "sim": robot.get("sim"),
                "active": (self._state or {}).get("active", robot.get("active")),
                "driving": pol.get("driving"),
                "faults": [f"{f.get('arm')} {f.get('joint')}: {f.get('status')}" for f in robot.get("faults") or []],
                "unreachable_links": [f"{u.get('arm')} on {u.get('interface')}" for u in robot.get("unreachable_links") or []],
                "commandable": self._commandable,
                "blocked_reason": None if self._commandable else self._blocked_reason,
                "command_epoch": self._cmd_epoch,
                "command_status": {**self._cmd_status, "age_s": (now - self._cmd_status["t"]) if self._cmd_status["t"] else None},
                "commands": dict(self._cmd_stats),
                "command_error": self._cmd_error,
                "command_note": self._cmd_note,
                "events": list(self._events),
                "error": None if self._ws_connected else (self._ws_error or "disconnected"),
                "cameras_connected": self._cam_connected,
                "cameras_error": self._cam_error,
            }
        out["cameras"] = {n: {**v, "source": self.cameras[n]} for n, v in self._cams.freshness(now).items()}
        return out

    # ------------------------------------------------------------------ state stream thread
    def _state_loop(self) -> None:
        from websockets.sync.client import connect

        url = self.http.ws_url("/stream")
        while not self._closed.is_set():
            try:
                with connect(url, open_timeout=self.connect_timeout, close_timeout=1, max_size=None, compression=None,
                             user_agent_header=f"openyam-bench/{_version.__version__}") as ws:
                    ws.send(json.dumps({"subscribe": {"state": 60, "robot": 5, "events": True}}))
                    flush_id = 0
                    ws.send(json.dumps({"flush": flush_id}))
                    with self._lock:
                        self._ws_connected = True
                        self._ws_epoch += 1
                        self._ws_error = None
                        self._commandable = False  # until this connection's first robot status says so
                        self._blocked_reason = "waiting for the robot's status from the Anvil web app"
                        self._break_locked("connected to the Anvil web app")  # nothing from before is replayed
                    next_flush = time.monotonic() + FLUSH_S
                    while not self._closed.is_set():
                        now = time.monotonic()
                        if now >= next_flush:
                            flush_id += 1
                            ws.send(json.dumps({"flush": flush_id}))
                            next_flush = now + FLUSH_S
                        try:
                            raw = ws.recv(timeout=min(0.25, max(0.01, next_flush - now)))
                        except TimeoutError:
                            continue
                        self._on_stream(raw)
            except Exception as e:  # noqa: BLE001
                with self._lock:
                    self._ws_error = f"{type(e).__name__}: {e}"
                log.debug("anvil-web stream %s: %s", url, e)
            finally:
                with self._lock:
                    was = self._ws_connected
                    self._ws_connected = False
                    if was and self._ws_error is None:
                        self._ws_error = "state stream closed"
                    self._commandable = False
                    self._blocked_reason = f"the state stream to the Anvil web app is down ({self._ws_error})"
                    if was:
                        self._break_locked("the state stream to the Anvil web app dropped")
            self._closed.wait(1.0)

    def _on_stream(self, raw: str | bytes) -> None:
        try:
            msg = json.loads(raw)
        except (TypeError, ValueError):
            return
        if not isinstance(msg, dict):
            return
        topic, data, t_ns = msg.get("topic"), msg.get("data"), msg.get("t_ns")
        if topic == "state" and isinstance(data, dict):
            now = time.monotonic()
            with self._lock:
                self._state = data
                self._state_epoch = self._ws_epoch
                if t_ns is not None and t_ns != self._state_tns:
                    self._state_tns = t_ns
                    self._state_t = now
                    self._state_n += 1
                    self._merge_locked(data, now)
                    self._update_grips_locked(data, int(t_ns))
            if t_ns is not None:
                self._have_state.set()
        elif topic == "robot" and isinstance(data, dict):
            with self._lock:
                self._robot = data
                self._update_commandable_locked()
            self._have_robot.set()
        elif topic == "events" and isinstance(data, dict):
            with self._lock:
                self._events.append({"kind": data.get("kind"), "message": data.get("message"), "at": data.get("at")})

    def _update_commandable_locked(self) -> None:
        ok, why = commandable(self._robot)
        if not self._ws_connected:
            ok, why = False, "the state stream to the Anvil web app is down"
        self._blocked_reason = None if ok else why
        if ok != self._commandable:
            self._commandable = ok
            self._break_locked("the policy now drives the arms" if ok else why)

    def _break_locked(self, why: str) -> None:
        """A break in control continuity: forget every target, drop what is pending, start a new command epoch."""
        self._sent.clear()
        self._commanded.clear()
        self._hold = None
        if self._pending is not None:
            self._cmd_stats["superseded"] += 1
        self._pending = None
        self._cmd_epoch += 1
        self._set_status_locked("break", why)

    def _set_status_locked(self, state: str, detail: str) -> None:
        self._cmd_status = {"state": state, "detail": detail, "t": time.monotonic(), "seq": self._cmd_status["seq"] + 1}

    def _merge_locked(self, st: dict, now: float) -> None:
        q, qd, tau = st.get("q") or [], st.get("qd") or [], st.get("tau") or []
        n = len(q)
        if len(self._q) != n:
            self._q, self._qd, self._tau, self._q_t = [None] * n, [0.0] * n, [0.0] * n, [0.0] * n
        for i, v in enumerate(q):
            if isinstance(v, (int, float)) and math.isfinite(v):
                self._q[i] = float(v)
                self._q_t[i] = now
                self._qd[i] = _num(qd, i)
                self._tau[i] = _num(tau, i)

    def _joints_age_locked(self, now: float) -> float | None:
        """Age of the oldest measurement among our arms' joints and grippers (None until each was measured)."""
        m = self.map
        if m is None or not self._q_t:
            return None
        acts = [a for s in ARM_SIDES for a, _, _ in m.joint[s]] + [m.gripper[s] for s in ARM_SIDES]
        ts = [self._q_t[a] if a < len(self._q_t) else 0.0 for a in acts]
        gts = [self._grip_t.get(s, 0.0) for s in ARM_SIDES]
        oldest = min(ts + gts)
        return None if oldest <= 0.0 else now - oldest

    def _update_grips_locked(self, st: dict, t_ns: int) -> None:
        m = self.map
        if m is None:
            return
        grips = st.get("grip_m") or []
        for s in ARM_SIDES:
            g = m.gripper.get(s)
            if g is None or g >= len(grips) or grips[g] is None:
                continue  # not measured on this tick: keep the last measured opening
            pos = float(grips[g]) / 2.0
            prev = self._grip_prev.get(s)
            if prev is not None and t_ns > prev[0]:
                self._grip_dq[s] = (pos - prev[1]) / ((t_ns - prev[0]) * 1e-9)
            self._grip_prev[s] = (t_ns, pos)
            self._grip_last[s] = pos
            self._grip_t[s] = time.monotonic()

    # ------------------------------------------------------------------ camera stream thread
    def _camera_loop(self) -> None:
        from websockets.sync.client import connect

        url = self.http.ws_url("/cameras/stream")
        want = {self.cameras[n]: self.camera_hz for n in self.description.cameras}
        while not self._closed.is_set():
            try:
                with connect(url, open_timeout=self.connect_timeout, close_timeout=1, max_size=None, compression=None,
                             user_agent_header=f"openyam-bench/{_version.__version__}") as ws:
                    ws.send(json.dumps({"subscribe": want}))
                    with self._lock:
                        self._cam_connected, self._cam_error = True, None
                    while not self._closed.is_set():
                        try:
                            raw = ws.recv(timeout=0.25)
                        except TimeoutError:
                            continue
                        if isinstance(raw, bytes):
                            parsed = parse_camera_frame(raw)
                            if parsed is not None:
                                header, jpeg = parsed
                                ours = self._anvil_cam.get(header.get("camera"))
                                if ours is not None:
                                    seq = header.get("sequence")
                                    self._cams.put(ours, jpeg, int(seq) if isinstance(seq, int) else None)
                            ws.send(json.dumps({"ack": 1}))
                        else:
                            try:
                                said = json.loads(raw)
                            except ValueError:
                                continue
                            ours = self._anvil_cam.get(said.get("camera")) if isinstance(said, dict) else None
                            if ours is not None:
                                self._cams.set_error(ours, str(said.get("error") or "stopped"))
            except Exception as e:  # noqa: BLE001
                with self._lock:
                    self._cam_error = f"{type(e).__name__}: {e}"
                log.debug("anvil-web cameras %s: %s", url, e)
            finally:
                with self._lock:
                    self._cam_connected = False
                self._cams.reset()
            self._closed.wait(1.0)

    # ------------------------------------------------------------------ command sender thread
    def _sender_loop(self) -> None:
        conn: http.client.HTTPConnection | None = None
        conn_epoch = -1
        last_used = 0.0
        while not self._closed.is_set():
            with self._cond:
                while self._pending is None and not self._closed.is_set():
                    self._cond.wait(0.5)
                if self._closed.is_set():
                    break
                payload, self._pending = self._pending, None
                epoch, ws_epoch = self._cmd_epoch, self._ws_epoch
                if not self._commandable:  # changed since write(): drop it
                    self._cmd_stats["blocked"] += 1
                    continue
                self._cmd_stats["sent"] += 1
            if conn is None or ws_epoch != conn_epoch or time.monotonic() - last_used > IDLE_RECONNECT_S:
                if conn is not None:  # never reuse a keep-alive connection from before a reconnect or a long idle
                    conn.close()
                conn = self.http._conn(None)
                conn_epoch = ws_epoch
            try:
                status, body = self.http.call("POST", "/policy/command", payload, conn=conn)
                with self._lock:
                    if status == 202:  # taken while teleop drives, not applied: a break, never replayed later
                        self._cmd_stats["not_applied"] += 1
                        self._cmd_note = (body or {}).get("message") or "teleop has the arms: command taken, not applied"
                        if epoch == self._cmd_epoch:
                            self._break_locked(f"not applied: {self._cmd_note}")
                        self._set_status_locked("not_applied", self._cmd_note)
                    else:
                        self._cmd_stats["applied"] += 1
                        self._cmd_note = None
                        self._cmd_error = None
                        if epoch == self._cmd_epoch:
                            self._set_status_locked("applied", "")
            except AnvilWebError as e:
                with self._lock:
                    self._cmd_stats["refused"] += 1
                    self._cmd_error = f"Anvil refused the command: {e.code}: {e.message}"
                    if epoch == self._cmd_epoch:
                        self._break_locked(self._cmd_error)
                    self._set_status_locked("refused", self._cmd_error)
                log.warning("%s", e)
            except ConnectionError as e:
                conn = None
                with self._lock:
                    self._cmd_stats["failed"] += 1
                    self._cmd_error = f"command not delivered: {e}"
                    if epoch == self._cmd_epoch:
                        self._break_locked(self._cmd_error)
                    self._set_status_locked("failed", self._cmd_error)
                log.warning("anvil-web command not delivered: %s", e)
            last_used = time.monotonic()
        if conn is not None:
            conn.close()


def commandable(robot: dict) -> tuple[bool, str]:
    """Whether Anvil applies a policy command now, from ``GET /robot`` / the ``robot`` topic, and why not."""
    phase = robot.get("phase")
    pol = robot.get("policy") or {}
    if phase != "up":
        return False, f"the Anvil robot is {phase or 'unknown'}, not up"
    if not robot.get("homed"):
        return False, "the Anvil robot is not homed (Anvil refuses commands until it is)"
    if pol.get("driving") != "policy":
        who = "teleop" if pol.get("driving") == "teleop" or not pol else str(pol.get("driving"))
        return False, (f"{who} drives the arms, not the policy: in the Anvil web app choose Policy (or Policy + teleop) "
                       "as what drives them; the portal never takes the arms from the Quest or another driver")
    if pol.get("paused"):
        return False, "an Anvil motion has the policy paused"
    return True, ""


def _num(values: list, i: int) -> float:
    v = values[i] if i < len(values) else None
    return float(v) if isinstance(v, (int, float)) and math.isfinite(v) else 0.0


def _phase_hint(phase: str | None, error: str | None, url: str) -> str:
    if phase == "down":
        return (f"the Anvil robot at {url} is down: in the Anvil web app ({url}) choose what drives the arms (Policy, or "
                "Policy + teleop, for the portal) and press Activate. Activate enables the drives and runs Anvil's "
                "homing, so the arms MOVE: clear the workspace first. The portal never activates or homes on its own; "
                "reconnect once the robot is up")
    if phase in ("starting", "stopping", "homing"):
        return f"the Anvil robot at {url} is {phase}: wait for it to finish, then reconnect"
    if phase == "failed":
        return (f"the Anvil robot at {url} stopped on a fault ({error or 'no detail'}): support the arms, bring the "
                f"robot down and Activate it again in the Anvil web app ({url}); Activate homes, so the arms move")
    return f"the Anvil robot at {url} is {phase!r}, not running its control loop"
