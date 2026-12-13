"""Operator controls: the only portal code that commands robot motion.

Everything physical the browser or Jane can cause goes through :class:`Controls`:

- **Arm per connection epoch.** Motion needs an explicit ``arm`` for the runtime's current
  connection ``epoch``. A reconnect (new epoch), a lost connection or a process restart (the
  state is in memory only) disarms. Nothing re-arms on its own and nothing homes on its own.
- **Controls lease.** Arming starts a lease that the operator's page renews with
  ``heartbeat`` about once a second. If the lease runs out, any motion in progress is stopped
  (holding the measured position), a running Jane task is cancelled and the controls disarm.
  The lease guards motion only. Recording does not need it.
- **Stop.** ``stop`` works at any time, with or without an epoch. It cancels a running Jane
  task, rejects commands that are still being dispatched (a generation counter plus the
  dispatch lock, then a second stop after any in-flight send), holds the measured joint
  position and freezes a moving gripper that holds nothing (a gripper holding an object keeps
  its grip). Stop latches until ``reset``, and reset leaves the controls disarmed. This is a
  **software** stop. It is not a safety-rated emergency stop.
- **No blind commands.** Jog steps start from a fresh measured state. One step per press,
  no queueing and no retries. A repeated ``request_id`` is answered from memory instead of
  being executed twice, and a ``client`` id bound at arm time keeps a reloaded or second page
  from driving the robot without arming again.
- **Jane.** A task runs only through :meth:`Controls.run_jane` (an explicit Run) and gets a
  :class:`GuardedBench`. Every motion it sends passes the same gate as an operator
  command, so after a stop, cancel, lease loss or disconnect the task's next command fails
  with :class:`TaskCancelled` instead of reaching the robot.

The jog step size and speeds below are operator-side settings of this controls layer. The
server, backends and models stay free of limits (CONTRACT: NO LIMITS outside the controls).
"""

from __future__ import annotations

import logging
import math
import threading
import time
import uuid
from collections import OrderedDict, deque
from dataclasses import dataclass, field
from typing import Any, Callable

from .events import EventLog

__all__ = [
    "Controls",
    "ControlError",
    "TaskCancelled",
    "GuardedBench",
    "STOP_NOTICE",
    "LEASE_TTL_S",
    "JOG_MAX_STEP_RAD",
]

log = logging.getLogger("openyam_bench.portal.controls")

SIDES = ("left", "right")
LEASE_TTL_S = 3.0  # heartbeat every ~1 s; about two missed beats lose the lease
JOG_MAX_STEP_RAD = 0.5  # one press moves one joint at most this far (operator-side setting)
JOG_PEAK_SPEED = 0.5  # rad/s peak joint speed of a jog step
JOG_MIN_DURATION = 0.4  # s
HOME_PEAK_SPEED = 0.5  # rad/s peak joint speed of an operator home move
DISPATCH_TIMEOUT_S = 5.0
STOP_TIMEOUT_S = 2.0
WATCH_PERIOD_S = 0.1
RECENT_TTL_S = 600.0
GRIPPER_HOLD_TOL = 0.002  # m: farther than this from its target and not grasping = moving
STATE_LAG_S = 0.3  # a just-dispatched motion counts as moving until the live state shows it

STOP_NOTICE = "This is a software stop, not a safety-rated emergency stop. Use the hardware E-stop in an emergency."


class ControlError(Exception):
    """A refused or failed control request: ``status`` is the HTTP status for the API."""

    def __init__(self, status: int, detail: str):
        super().__init__(detail)
        self.status = int(status)
        self.detail = str(detail)


class TaskCancelled(RuntimeError):
    """Raised inside a Jane task when a stop, cancel, lease loss or disconnect revoked it."""


def _call_bounded(fn: Callable[[], Any], timeout: float, what: str) -> Any:
    """Run ``fn`` on a daemon thread and wait at most ``timeout`` s for it.

    SDK calls have no client-side timeout; a hung link must never hold the controls (or a
    stop) forever. On timeout the call may still complete later: the caller reports that."""
    box: dict[str, Any] = {}
    done = threading.Event()

    def run() -> None:
        try:
            box["value"] = fn()
        except BaseException as e:  # noqa: BLE001
            box["error"] = e
        finally:
            done.set()

    threading.Thread(target=run, daemon=True, name=f"portal-{what}").start()
    if not done.wait(timeout):
        raise TimeoutError(f"{what} did not finish within {timeout:.1f} s")
    if "error" in box:
        raise box["error"]
    return box.get("value")


@dataclass
class Job:
    """One Jane task run."""

    id: str
    task: str
    gen: int
    started_at: float
    status: str = "running"  # running | succeeded | failed | cancelled
    detail: str = "Starting"
    log: deque = field(default_factory=lambda: deque(maxlen=500))
    evidence: dict | None = None
    finished_at: float | None = None
    cancel: threading.Event = field(default_factory=threading.Event)

    @property
    def running(self) -> bool:
        return self.status == "running"

    def add_log(self, line: str) -> None:
        self.log.append(" ".join(str(line).split())[:2000])

    def to_wire(self) -> dict:
        d: dict[str, Any] = {
            "id": self.id,
            "task": self.task,
            "status": self.status,
            "detail": self.detail,
            "log": list(self.log),
            "started_at": self.started_at,
            "finished_at": self.finished_at,
            "cancel_requested": self.cancel.is_set(),
        }
        if self.evidence is not None:
            d["evidence"] = self.evidence
        return d


def _finite(x: Any, name: str) -> float:
    if isinstance(x, bool) or not isinstance(x, (int, float)):
        raise ControlError(400, f"{name} must be a number")
    v = float(x)
    if not math.isfinite(v):
        raise ControlError(400, f"{name} must be finite")
    return v


def _opt_id(x: Any, name: str) -> str | None:
    if x is None or x == "":
        return None
    if not isinstance(x, str) or len(x) > 128:
        raise ControlError(400, f"{name} must be a string of at most 128 characters")
    return x


class Controls:
    """Operator controls over a runtime.

    ``runtime`` needs ``snapshot() -> dict`` (``connected``, ``epoch``, ``mode``, ``arms``),
    a ``bench`` property (sync :class:`~openyam_bench.client.sync.Bench` or ``None``) and
    ``frame(name)``. ``jane`` (optional) needs ``catalog()`` and ``run(task, bench, frame,
    cancelled, emit)``.
    """

    def __init__(
        self,
        runtime: Any,
        *,
        events: EventLog | None = None,
        jane: Any = None,
        preview: bool = False,
        clock: Callable[[], float] = time.monotonic,
        wall: Callable[[], float] = time.time,
        lease_ttl: float = LEASE_TTL_S,
        dispatch_timeout: float = DISPATCH_TIMEOUT_S,
        stop_timeout: float = STOP_TIMEOUT_S,
    ):
        self._runtime = runtime
        self.events = events if events is not None else EventLog()
        self.jane = jane
        self.preview = bool(preview)
        self._clock = clock
        self._wall = wall
        self.lease_ttl = float(lease_ttl)
        self._dispatch_timeout = float(dispatch_timeout)
        self._stop_timeout = float(stop_timeout)
        self._lock = threading.RLock()  # quick state changes only; never held across I/O
        self._dispatch = threading.Lock()  # serializes sending motion to the bench
        self._armed = False
        self._armed_epoch: str | None = None
        self._client: str | None = None
        self._lease_until = 0.0
        self._stopped = False
        self._gen = 0
        self._job: Job | None = None
        self._moving_until: dict[str, float] = {}
        self._recent: OrderedDict[tuple[str, str], tuple[float, Any]] = OrderedDict()
        self._inflight: set[tuple[str, str]] = set()
        self._closing = threading.Event()
        self._watch: threading.Thread | None = None

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> None:
        """Start the watchdog (lease expiry, epoch change, disconnect)."""
        if self._watch is not None:
            return
        self._closing.clear()
        self._watch = threading.Thread(target=self._watch_loop, daemon=True, name="portal-controls-watchdog")
        self._watch.start()

    def close(self) -> None:
        """Service shutdown: cancel a task, stop motion in progress, disarm. Bounded."""
        self._closing.set()
        snap = self._snapshot()
        with self._lock:
            busy = self._busy_locked(snap)
            self._gen += 1
            self._armed = False
            self._lease_until = 0.0
            self._client = None
            if self._job is not None and self._job.running:
                self._job.cancel.set()
                self._job.detail = "Service shutting down"
        if busy:
            self._halt(hold_grippers=True)
        if self._watch is not None:
            self._watch.join(timeout=1.0)
            self._watch = None

    def _watch_loop(self) -> None:
        while not self._closing.wait(WATCH_PERIOD_S):
            try:
                self.check()
            except Exception:  # noqa: BLE001
                log.exception("controls watchdog step failed")

    # ------------------------------------------------------------------ runtime access
    def _snapshot(self) -> dict:
        try:
            snap = self._runtime.snapshot() if self._runtime is not None else None
        except Exception as e:  # noqa: BLE001
            return {"connected": False, "epoch": None, "mode": None, "arms": {}, "detail": f"runtime error: {type(e).__name__}"}
        return snap if isinstance(snap, dict) else {"connected": False, "epoch": None, "arms": {}}

    def _bench(self) -> Any:
        try:
            return self._runtime.bench if self._runtime is not None else None
        except Exception:  # noqa: BLE001
            return None

    # ------------------------------------------------------------------ state
    def _side_moving_locked(self, side: str, snap: dict) -> bool:
        if self._moving_until.get(side, 0.0) > self._clock():
            return True
        arm = (snap.get("arms") or {}).get(side) or {}
        return arm.get("mode") == "trajectory"

    def _busy_locked(self, snap: dict) -> bool:
        if self._job is not None and self._job.running:
            return True
        return any(self._side_moving_locked(s, snap) for s in SIDES)

    def status(self, snap: dict | None = None) -> dict:
        snap = self._snapshot() if snap is None else snap
        with self._lock:
            now = self._clock()
            lease_ms = max(0.0, (self._lease_until - now) * 1000.0) if self._armed else None
            return {
                "armed": self._armed,
                "stopped": self._stopped,
                "busy": self._busy_locked(snap),
                "epoch": self._armed_epoch if self._armed else None,
                "lease_ms": None if lease_ms is None else round(lease_ms),
                "lease_ttl_ms": round(self.lease_ttl * 1000.0),
                "client": self._client if self._armed else None,
                "jog_max_step_rad": JOG_MAX_STEP_RAD,
                "notice": STOP_NOTICE,
            }

    def job(self) -> dict | None:
        with self._lock:
            return self._job.to_wire() if self._job is not None else None

    # ------------------------------------------------------------------ dedupe
    def _once(self, kind: str, request_id: Any, fn: Callable[[], dict]) -> dict:
        rid = _opt_id(request_id, "request_id")
        if rid is None:
            return fn()
        key = (kind, rid)
        now = self._clock()
        with self._lock:
            while self._recent:
                k, (t, _) = next(iter(self._recent.items()))
                if now - t <= RECENT_TTL_S and len(self._recent) <= 512:
                    break
                self._recent.pop(k)
            if key in self._recent:
                seen = self._recent[key][1]
                if isinstance(seen, ControlError):
                    raise ControlError(seen.status, seen.detail)
                # answered from memory, never executed again; the controls status is today's
                return {**seen, **self.status(), "duplicate": True}
            if key in self._inflight:
                raise ControlError(409, "This request is already being processed")
            self._inflight.add(key)
        outcome: Any = None
        try:
            outcome = fn()
            return outcome
        except ControlError as e:
            outcome = e
            raise
        finally:
            with self._lock:
                self._inflight.discard(key)
                if outcome is not None:  # a result or a refusal: never execute this id again
                    self._recent[key] = (self._clock(), outcome)

    # ------------------------------------------------------------------ gate
    def _require_armed_locked(self, epoch: Any, client: str | None, snap: dict) -> None:
        if self._stopped:
            raise ControlError(409, "Stopped. Press Reset, check the bench, then Arm again.")
        if not self._armed:
            raise ControlError(409, "Not armed. Confirm the physical checklist and press Arm.")
        if self._clock() > self._lease_until:
            self._revoke_locked("lease", snap, halt=True)
            raise ControlError(409, "Controls lease expired (no heartbeat). Disarmed: Arm again to move.")
        if not snap.get("connected"):
            self._revoke_locked("disconnected", snap, halt=False)
            raise ControlError(409, "Bench not connected. Disarmed.")
        if snap.get("epoch") != self._armed_epoch:
            self._revoke_locked("epoch", snap, halt=True)
            raise ControlError(409, "The connection changed since you armed. Disarmed: check the bench and Arm again.")
        if self.preview and snap.get("mode") == "anvil":
            raise ControlError(409, "Preview never drives hardware.")
        if not isinstance(epoch, str) or epoch != snap.get("epoch"):
            raise ControlError(409, "Stale connection epoch: refresh the state and try again.")
        if self._client is not None and client != self._client:
            raise ControlError(409, "Controls are armed from another page. Arm again here to take over.")

    _REVOKE_EVENTS = {
        "lease": ("Controls lease expired (no heartbeat): disarmed.",
                  "Controls lease expired during motion (no heartbeat): stopped, holding position, disarmed."),
        "disconnected": ("Bench connection lost: disarmed. Nothing will move until you Arm again.",) * 2,
        "epoch": ("Connection changed (reconnect): disarmed. Check the bench and Arm again.",) * 2,
    }

    def _revoke_locked(self, reason: str, snap: dict, *, halt: bool) -> bool:
        """Disarm, cancel a running task and invalidate in-flight dispatches.

        With ``halt`` and motion in progress, a stop is sent from a separate thread (the
        caller holds the state lock). Returns whether motion was in progress."""
        busy = self._busy_locked(snap)
        self._gen += 1
        self._armed = False
        self._lease_until = 0.0
        self._client = None
        self._moving_until.clear()
        if self._job is not None and self._job.running:
            self._job.cancel.set()
            self._job.detail = {
                "lease": "Controls lease lost; cancelling",
                "disconnected": "Connection lost; cancelling",
                "epoch": "Connection changed; cancelling",
            }.get(reason, "Cancelling")
        if reason in self._REVOKE_EVENTS:
            self.events.add(self._REVOKE_EVENTS[reason][1 if busy else 0], level=logging.WARNING)
        if halt and busy:
            threading.Thread(target=self._halt, kwargs={"hold_grippers": True}, daemon=True, name="portal-halt").start()
        return busy

    def _dispatch_motion(self, epoch: Any, client: str | None, send: Callable[[Any], dict],
                         precheck: Callable[[dict], None] | None = None, what: str = "command") -> dict:
        snap = self._snapshot()
        if not self._dispatch.acquire(timeout=self._dispatch_timeout):
            raise ControlError(409, "Another command is still being sent. Try again.")
        try:
            with self._lock:
                self._require_armed_locked(epoch, client, snap)
                if precheck is not None:
                    precheck(snap)
                bench = self._bench()
                if bench is None:
                    raise ControlError(409, "Bench not connected.")
            try:
                return _call_bounded(lambda: send(bench), self._dispatch_timeout, what)
            except TimeoutError:
                raise ControlError(504, f"The bench did not acknowledge the {what} in time; it may still arrive. Press Stop if unsure.") from None
            except ControlError:
                raise
            except Exception as e:  # noqa: BLE001
                raise ControlError(502, f"The bench rejected the {what}: {e}") from None
        finally:
            self._dispatch.release()

    # ------------------------------------------------------------------ halting
    def _send_stop(self, bench: Any) -> bool:
        results: dict[str, bool] = {}

        def one(side: str) -> None:
            try:
                _call_bounded(lambda: getattr(bench, side).stop(), self._stop_timeout, f"stop-{side}")
                results[side] = True
            except Exception as e:  # noqa: BLE001
                log.warning("stop %s failed: %s", side, e)
                results[side] = False

        threads = [threading.Thread(target=one, args=(s,), daemon=True) for s in SIDES]
        for t in threads:
            t.start()
        for t in threads:
            t.join(self._stop_timeout + 0.5)
        return all(results.get(s, False) for s in SIDES)

    def _hold_grippers(self, bench: Any) -> None:
        try:
            st = _call_bounded(lambda: bench.state, self._stop_timeout, "gripper-state")
        except Exception as e:  # noqa: BLE001
            log.warning("gripper hold skipped: %s", e)
            return
        for side in SIDES:
            try:
                g = st.arm(side).gripper
                if not g.grasped and abs(g.position - g.target) > GRIPPER_HOLD_TOL:
                    pos = float(g.position)
                    _call_bounded(lambda side=side, pos=pos: getattr(bench, side).gripper.set(pos, wait=False), self._stop_timeout, f"gripper-hold-{side}")
            except Exception as e:  # noqa: BLE001
                log.warning("gripper hold %s failed: %s", side, e)

    def _halt(self, *, hold_grippers: bool) -> tuple[bool, str]:
        """Stop both arms now; again after any in-flight dispatch; freeze moving grippers."""
        bench = self._bench()
        if bench is None:
            return False, "Not connected: no stop command could be sent."
        first = self._send_stop(bench)
        got = self._dispatch.acquire(timeout=self._stop_timeout)
        try:
            bench2 = self._bench() or bench
            second = self._send_stop(bench2)
            if hold_grippers:
                self._hold_grippers(bench2)
        finally:
            if got:
                self._dispatch.release()
        if first or second:
            return True, "Motion halted; holding the measured position."
        return False, "The stop command could not be confirmed by the bench."

    # ------------------------------------------------------------------ operator commands
    def arm(self, *, epoch: Any, client: Any = None, checklist: Any = None, request_id: Any = None) -> dict:
        client = _opt_id(client, "client")
        return self._once("arm", request_id, lambda: self._arm(epoch, client, checklist))

    def _arm(self, epoch: Any, client: str | None, checklist: Any) -> dict:
        snap = self._snapshot()
        with self._lock:
            if self._stopped:
                raise ControlError(409, "Stopped. Press Reset first, then Arm.")
            if not snap.get("connected"):
                raise ControlError(409, "Bench not connected. Connect first.")
            if self.preview and snap.get("mode") == "anvil":
                raise ControlError(409, "Preview never drives hardware.")
            cur = snap.get("epoch")
            if not isinstance(epoch, str) or not cur or epoch != cur:
                raise ControlError(409, "The connection epoch changed. Review the live state and Arm again.")
            if not snap.get("arms"):
                raise ControlError(409, "No arm state yet. Wait for live joint readings.")
            if self._bench() is None:
                raise ControlError(409, "Bench not connected.")
            if self._job is not None and self._job.running:
                raise ControlError(409, "A Jane task is still finishing. Wait for it to end.")
            self._armed = True
            self._armed_epoch = cur
            self._client = client
            self._lease_until = self._clock() + self.lease_ttl
        n = len(checklist) if isinstance(checklist, (list, tuple, dict)) else 0
        ack = f", {n} checklist items acknowledged" if n else ", checklist acknowledged"
        self.events.add(f"Armed for connection {str(cur)[:12]}{ack}. Keep the hardware E-stop within reach.")
        return self.status(snap)

    def disarm(self, *, epoch: Any = None, client: Any = None, reason: str = "operator") -> dict:
        snap = self._snapshot()
        with self._lock:
            was = self._armed
            busy = self._revoke_locked(reason, snap, halt=False)
        detail = ""
        if busy:
            _, detail = self._halt(hold_grippers=True)
        if was or busy:
            self.events.add("Disarmed" + (f": {detail}" if detail else "."))
        return {**self.status(), "detail": detail or "Disarmed."}

    def stop(self, *, reason: str = "operator", **_: Any) -> dict:
        with self._lock:
            self._gen += 1
            self._stopped = True
            self._armed = False
            self._lease_until = 0.0
            self._client = None
            self._moving_until.clear()
            job = self._job if self._job is not None and self._job.running else None
            if job is not None:
                job.cancel.set()
                job.detail = "Stop requested; waiting for the task to end"
        sent, detail = self._halt(hold_grippers=True)
        what = "operator" if reason == "operator" else reason
        self.events.add(f"Software stop ({what}): {detail} Not a safety-rated E-stop.", level=logging.WARNING)
        return {**self.status(), "sent": sent, "detail": f"{detail} {STOP_NOTICE}"}

    def reset(self, *, epoch: Any = None, client: Any = None, **_: Any) -> dict:
        with self._lock:
            was = self._stopped
            self._stopped = False
        if was:
            self.events.add("Stop cleared. Still disarmed: confirm the checklist and Arm to move.")
        return {**self.status(), "detail": "Stop cleared; still disarmed." if was else "Not stopped; still disarmed."}

    def heartbeat(self, *, epoch: Any, client: Any = None, **_: Any) -> dict:
        client = _opt_id(client, "client")
        snap = self._snapshot()
        with self._lock:
            if not self._armed:
                raise ControlError(409, "Not armed.")
            self._require_armed_locked(epoch, client, snap)
            self._lease_until = self._clock() + self.lease_ttl
        return self.status(snap)

    def check(self) -> None:
        """One watchdog step: lease expiry, disconnect, epoch change."""
        snap = self._snapshot()
        reason = None
        busy = False
        with self._lock:
            if self._armed:
                if self._clock() > self._lease_until:
                    reason = "lease"
                elif not snap.get("connected"):
                    reason = "disconnected"
                elif snap.get("epoch") != self._armed_epoch:
                    reason = "epoch"
                if reason is not None:
                    busy = self._revoke_locked(reason, snap, halt=False)
        if reason is not None and reason != "disconnected" and busy:
            self._halt(hold_grippers=True)

    def jog(self, *, epoch: Any, side: Any, joint: Any, delta: Any, client: Any = None, request_id: Any = None, **_: Any) -> dict:
        if side not in SIDES:
            raise ControlError(400, "side must be 'left' or 'right'")
        if isinstance(joint, bool) or not isinstance(joint, int) or not 1 <= joint <= 6:
            raise ControlError(400, "joint must be an integer 1..6")
        d = _finite(delta, "delta")
        if d == 0.0:
            raise ControlError(400, "delta must be non-zero")
        if abs(d) > JOG_MAX_STEP_RAD:
            raise ControlError(400, f"delta must be within +/-{JOG_MAX_STEP_RAD} rad per press")
        client = _opt_id(client, "client")
        return self._once("jog", request_id, lambda: self._jog(epoch, client, side, joint, d))

    def _no_task_and_still(self, sides: tuple[str, ...]) -> Callable[[dict], None]:
        def check(snap: dict) -> None:
            if self._job is not None and self._job.running:
                raise ControlError(409, "A Jane task is running. Cancel it first.")
            for s in sides:
                if self._side_moving_locked(s, snap):
                    raise ControlError(409, f"The {s} arm is still moving. Press again when it stops.")
        return check

    def _jog(self, epoch: Any, client: str | None, side: str, joint: int, d: float) -> dict:
        def send(bench: Any) -> dict:
            st = bench.refresh()  # fresh measured state, never a cached or browser-supplied one
            q = [float(v) for v in st.arm(side).q]
            q[joint - 1] += d
            dur = max(JOG_MIN_DURATION, 1.875 * abs(d) / JOG_PEAK_SPEED)
            m = getattr(bench, side).move_joints(q, duration=dur, wait=False)
            return {"motion_id": getattr(m, "id", None), "duration": float(getattr(m, "duration", dur) or dur), "target": q}

        r = self._dispatch_motion(epoch, client, send, self._no_task_and_still((side,)), what="jog")
        with self._lock:
            self._moving_until[side] = self._clock() + min(r["duration"], STATE_LAG_S)
        self.events.add(f"Jog {side} joint{joint} {d:+.3f} rad.")
        return {**self.status(), "motion": {side: r}}

    def home(self, *, epoch: Any, side: Any, client: Any = None, request_id: Any = None, **_: Any) -> dict:
        if side not in ("both", "left", "right"):
            raise ControlError(400, "side must be 'both', 'left' or 'right'")
        client = _opt_id(client, "client")
        sides = SIDES if side == "both" else (side,)
        return self._once("home", request_id, lambda: self._home(epoch, client, sides))

    def _home(self, epoch: Any, client: str | None, sides: tuple[str, ...]) -> dict:
        def send(bench: Any) -> dict:
            out = {}
            for s in sides:
                d = bench.description.arms[s]
                arm = getattr(bench, s)
                arm.gripper.set(float(d.home_gripper), wait=False)
                m = arm.move_joints([float(v) for v in d.home], speed=HOME_PEAK_SPEED, wait=False)
                out[s] = {"motion_id": getattr(m, "id", None), "duration": float(getattr(m, "duration", 0.0) or 0.0), "target": [float(v) for v in d.home]}
            return out

        r = self._dispatch_motion(epoch, client, send, self._no_task_and_still(sides), what="home move")
        with self._lock:
            for s, m in r.items():
                self._moving_until[s] = self._clock() + min(m["duration"], STATE_LAG_S)
        self.events.add(f"Home {' and '.join(sides)} (operator request).")
        return {**self.status(), "motion": r}

    def gripper(self, *, epoch: Any, side: Any, action: Any, client: Any = None, request_id: Any = None, **_: Any) -> dict:
        if side not in SIDES:
            raise ControlError(400, "side must be 'left' or 'right'")
        if action not in ("open", "close"):
            raise ControlError(400, "action must be 'open' or 'close'")
        client = _opt_id(client, "client")
        return self._once("gripper", request_id, lambda: self._gripper(epoch, client, side, action))

    def _gripper(self, epoch: Any, client: str | None, side: str, action: str) -> dict:
        def precheck(snap: dict) -> None:
            if self._job is not None and self._job.running:
                raise ControlError(409, "A Jane task is running. Cancel it first.")

        def send(bench: Any) -> dict:
            g = getattr(bench, side).gripper
            r = g.open(wait=False) if action == "open" else g.close(wait=False)
            return {"target": (r or {}).get("target") if isinstance(r, dict) else None}

        r = self._dispatch_motion(epoch, client, send, precheck, what="gripper command")
        self.events.add(f"Gripper {side} {action}.")
        return {**self.status(), "gripper": {side: {"action": action, **r}}}

    # ------------------------------------------------------------------ Jane tasks
    def run_jane(self, *, task: Any, epoch: Any, client: Any = None, request_id: Any = None, **_: Any) -> dict:
        if not isinstance(task, str) or not task.strip() or len(task) > 200:
            raise ControlError(400, "task must be a Jane task id")
        client = _opt_id(client, "client")
        return self._once("jane", request_id, lambda: self._run_jane(task, epoch, client))

    def _run_jane(self, task: str, epoch: Any, client: str | None) -> dict:
        jane = self.jane
        if jane is None:
            raise ControlError(503, "Jane is not installed.")
        try:
            catalog = list(jane.catalog())
        except Exception as e:  # noqa: BLE001
            raise ControlError(503, f"Jane catalog unavailable: {type(e).__name__}: {e}") from None
        entry = next((t for t in catalog if isinstance(t, dict) and t.get("id") == task), None)
        if entry is None:
            raise ControlError(404, f"Unknown Jane task {task!r}")
        if not entry.get("available", False):
            raise ControlError(409, f"Task {task!r} is not available: {entry.get('reason') or 'no reason given'}")
        snap = self._snapshot()
        with self._lock:
            self._require_armed_locked(epoch, client, snap)
            self._no_task_and_still(SIDES)(snap)
            job = Job(id=uuid.uuid4().hex, task=task, gen=self._gen, started_at=float(self._wall()))
            self._job = job
        threading.Thread(target=self._job_main, args=(job, jane), daemon=True, name=f"portal-jane-{job.id[:8]}").start()
        self.events.add(f"Jane task started: {entry.get('title') or task} (explicit Run).")
        return job.to_wire()

    def cancel_jane(self) -> dict:
        with self._lock:
            job = self._job
            if job is None or not job.running:
                return {"job": job.to_wire() if job is not None else None, "detail": "No task is running."}
            job.cancel.set()
            job.detail = "Cancel requested; waiting for the task to end"
            self._gen += 1
            self._moving_until.clear()
        _, detail = self._halt(hold_grippers=True)
        self.events.add(f"Jane task cancel requested: {detail}")
        return {"job": job.to_wire(), "detail": detail}

    def _job_ok_locked(self, job: Job) -> bool:
        return (not job.cancel.is_set() and job.gen == self._gen and self._armed and not self._stopped
                and self._clock() <= self._lease_until and self._job is job)

    def job_cancelled(self, job: Job) -> bool:
        with self._lock:
            return not self._job_ok_locked(job)

    def _job_dispatch(self, job: Job, send: Callable[[Any], Any], what: str) -> Any:
        """Gate + send one motion command for a running task (raises TaskCancelled)."""
        snap = self._snapshot()
        if not self._dispatch.acquire(timeout=self._dispatch_timeout):
            raise TimeoutError("another command is still being sent")
        try:
            with self._lock:
                if not self._job_ok_locked(job):
                    raise TaskCancelled("Task cancelled: stopped, disarmed or cancelled by the operator")
                if not snap.get("connected") or snap.get("epoch") != self._armed_epoch:
                    raise TaskCancelled("Task cancelled: the bench connection changed")
                bench = self._bench()
                if bench is None:
                    raise TaskCancelled("Task cancelled: bench not connected")
            return _call_bounded(lambda: send(bench), self._dispatch_timeout, what)
        finally:
            self._dispatch.release()

    def _job_main(self, job: Job, jane: Any) -> None:
        guarded = GuardedBench(self, job)

        def cancelled() -> bool:
            return self.job_cancelled(job)

        def emit(message: str) -> None:
            job.add_log(str(message))

        def frame(name: str) -> Any:
            try:
                return self._runtime.frame(name)
            except Exception:  # noqa: BLE001
                return None

        status, detail, evidence = "failed", "", None
        try:
            result = jane.run(job.task, guarded, frame, cancelled, emit)
            if not isinstance(result, dict):
                status, detail = "failed", "Jane returned an invalid result"
            else:
                status = "succeeded" if bool(result.get("success")) else "failed"
                detail = str(result.get("detail", ""))
                ev = result.get("evidence")
                evidence = ev if isinstance(ev, dict) else None
        except TaskCancelled as e:
            status, detail = "cancelled", str(e)
        except Exception as e:  # noqa: BLE001
            status, detail = "failed", f"{type(e).__name__}: {e}"
            log.exception("Jane task %s failed", job.task)
        with self._lock:
            if job.cancel.is_set() or job.gen != self._gen:
                if status != "cancelled":
                    detail = f"Cancelled by the operator. {detail}".strip()
                status = "cancelled"
            job.status = status
            job.detail = detail[:2000]
            job.evidence = evidence
            job.finished_at = float(self._wall())
        self.events.add(f"Jane task {job.task} {status}" + (f": {detail[:200]}" if detail else "."))


# ---------------------------------------------------------------------- guarded SDK view
_BLOCKED = "not available to Jane tasks"


def _sdk_classes() -> dict[str, type]:
    from ..client import sync

    return {"Bench": sync.Bench, "Arm": sync.Arm, "Gripper": sync.Gripper}


class _GuardedMotion:
    """A motion handle whose wait is bounded and reports operator cancellation."""

    def __init__(self, controls: Controls, job: Job, motion: Any):
        self._c, self._job, self._m = controls, job, motion
        self.id = getattr(motion, "id", None)
        self.arm = getattr(motion, "arm", None)
        self.duration = float(getattr(motion, "duration", 0.0) or 0.0)

    def wait(self, timeout: float | None = None) -> dict:
        bound = float(timeout) if timeout is not None else self.duration * 3.0 + 10.0
        try:
            return _call_bounded(lambda: self._m.wait(bound), bound + 2.0, "motion-wait")
        except Exception as e:
            if self._c.job_cancelled(self._job):
                raise TaskCancelled("Task cancelled: motion stopped by the operator") from e
            raise

    def cancel(self) -> bool:
        return bool(_call_bounded(self._m.cancel, self._c._stop_timeout, "motion-cancel"))

    def __repr__(self) -> str:
        return f"GuardedMotion(id={self.id}, arm={self.arm!r}, duration={self.duration:.2f}s)"


class GuardedGripper:
    def __init__(self, arm: "GuardedArm"):
        self._arm = arm

    @property
    def __class__(self):  # noqa: D401 - isinstance(..., Gripper) for task code
        return _sdk_classes()["Gripper"]

    def _real(self) -> Any:
        return self._arm._real().gripper

    @property
    def state(self):
        return self._real().state

    @property
    def position(self) -> float:
        return self._real().position

    @property
    def width(self) -> float:
        return self._real().width

    @property
    def grasped(self) -> bool:
        return self._real().grasped

    def _command(self, position_fn: Callable[[Any], float], torque: float | None, wait: bool, timeout: float) -> dict:
        c, job, side = self._arm._c, self._arm._job, self._arm.side

        def send(bench: Any) -> dict:
            g = getattr(bench, side).gripper
            pos = float(position_fn(bench))
            return g.set(pos, torque=torque, wait=False)

        r = c._job_dispatch(job, send, f"gripper-{side}")
        if not wait:
            return r
        deadline = time.monotonic() + float(timeout)
        still_since = None
        time.sleep(0.05)
        while True:
            if c.job_cancelled(job):
                raise TaskCancelled("Task cancelled while the gripper was moving")
            g = self.state
            thr = getattr(getattr(self._arm.description, "gripper", None), "error_threshold", 0.002)
            if abs(g.position - g.target) < thr:
                return {"target": g.target, "position": g.position, "grasped": g.grasped}
            still_since = (still_since or time.monotonic()) if abs(g.velocity) < 0.002 else None
            if still_since is not None and time.monotonic() - still_since > 0.2:
                return {"target": g.target, "position": g.position, "grasped": g.grasped}
            if time.monotonic() > deadline:
                return {"target": g.target, "position": g.position, "grasped": g.grasped, "timeout": True}
            time.sleep(0.01)

    def set(self, position: float, *, torque: float | None = None, wait: bool = True, timeout: float = 3.0) -> dict:
        p = float(position)
        return self._command(lambda b: p, torque, wait, timeout)

    def set_width(self, width: float, *, torque: float | None = None, wait: bool = True, timeout: float = 3.0) -> dict:
        p = float(width) / 2.0
        return self._command(lambda b: p, torque, wait, timeout)

    def open(self, *, wait: bool = True, timeout: float = 3.0) -> dict:
        side = self._arm.side
        return self._command(lambda b: b.description.arms[side].gripper.open, None, wait, timeout)

    def close(self, *, torque: float | None = None, wait: bool = True, timeout: float = 3.0) -> dict:
        side = self._arm.side
        return self._command(lambda b: b.description.arms[side].gripper.closed, torque, wait, timeout)

    def __repr__(self) -> str:
        return f"<GuardedGripper {self._arm.side}>"


class GuardedArm:
    _MOTIONS = ("move_joints", "move_to", "move_by", "follow")
    _STREAMS = ("servo", "servo_to", "set_velocity", "set_effort")
    _READS = ("state", "q", "dq", "tau", "tcp", "joint_names", "description", "chain", "base")

    def __init__(self, controls: Controls, job: Job, side: str):
        self._c, self._job, self.side = controls, job, side
        self.gripper = GuardedGripper(self)

    @property
    def __class__(self):
        return _sdk_classes()["Arm"]

    def _real(self) -> Any:
        b = self._c._bench()
        if b is None:
            raise TaskCancelled("Task cancelled: bench not connected")
        return getattr(b, self.side)

    def __getattr__(self, name: str) -> Any:
        if name in GuardedArm._READS:
            return getattr(self._real(), name)
        if name in ("fk", "ik"):  # kinematics, no motion
            return getattr(self._real(), name)
        if name in GuardedArm._MOTIONS:
            return self._motion(name)
        if name in GuardedArm._STREAMS:
            return self._stream(name)
        raise AttributeError(f"Arm.{name} is {_BLOCKED}")

    def _motion(self, name: str) -> Callable[..., Any]:
        def call(*args: Any, wait: bool = True, **kw: Any) -> Any:
            side = self.side
            m = self._c._job_dispatch(self._job, lambda bench: getattr(getattr(bench, side), name)(*args, wait=False, **kw), f"{name}-{side}")
            gm = _GuardedMotion(self._c, self._job, m)
            return gm.wait() if wait else gm

        call.__name__ = name
        return call

    def _stream(self, name: str) -> Callable[..., Any]:
        def call(*args: Any, **kw: Any) -> Any:
            side = self.side
            return self._c._job_dispatch(self._job, lambda bench: getattr(getattr(bench, side), name)(*args, **kw), f"{name}-{side}")

        call.__name__ = name
        return call

    def stop(self) -> None:
        """Always allowed: hold the measured position."""
        _call_bounded(lambda: self._real().stop(), self._c._stop_timeout, f"task-stop-{self.side}")

    def __repr__(self) -> str:
        return f"<GuardedArm {self.side}>"


class _GuardedCameras:
    def __init__(self, controls: Controls):
        self._c = controls

    def _real(self) -> Any:
        b = self._c._bench()
        if b is None:
            raise TaskCancelled("Task cancelled: bench not connected")
        return b.cameras

    def __getattr__(self, name: str) -> Any:
        if name in ("add", "remove") or name.startswith("_"):
            raise AttributeError(f"cameras.{name} is {_BLOCKED}")
        return getattr(self._real(), name)

    def __getitem__(self, name: str) -> Any:
        return self._real()[name]

    def __iter__(self):
        return iter(self._real())

    def __len__(self) -> int:
        return len(self._real())


class _GuardedWorld:
    def __init__(self, controls: Controls, job: Job):
        self._c, self._job = controls, job

    def _real(self) -> Any:
        b = self._c._bench()
        if b is None:
            raise TaskCancelled("Task cancelled: bench not connected")
        return b.world

    def list(self):
        return self._real().list()

    def __getitem__(self, name: str):
        return self._real()[name]

    def fluid(self, container: str) -> dict:
        return self._real().fluid(container)

    def _gated(self, name: str, *args: Any, **kw: Any) -> Any:
        return self._c._job_dispatch(self._job, lambda bench: getattr(bench.world, name)(*args, **kw), f"world-{name}")

    def spawn(self, *args: Any, **kw: Any):
        return self._gated("spawn", *args, **kw)

    def remove(self, *args: Any, **kw: Any):
        return self._gated("remove", *args, **kw)

    def set_pose(self, *args: Any, **kw: Any):
        return self._gated("set_pose", *args, **kw)

    def reset(self, *args: Any, **kw: Any):
        return self._gated("reset", *args, **kw)


class _GuardedSim:
    def __init__(self, controls: Controls, job: Job):
        self._c, self._job = controls, job

    def info(self) -> dict:
        b = self._c._bench()
        if b is None:
            raise TaskCancelled("Task cancelled: bench not connected")
        return b.sim.info()

    @property
    def time(self) -> float:
        b = self._c._bench()
        if b is None:
            raise TaskCancelled("Task cancelled: bench not connected")
        return b.sim.time

    def reset(self, *args: Any, **kw: Any) -> dict:
        return self._c._job_dispatch(self._job, lambda bench: bench.sim.reset(*args, **kw), "sim-reset")

    def __getattr__(self, name: str) -> Any:
        raise AttributeError(f"sim.{name} is {_BLOCKED} (the portal owns the clock)")


class GuardedBench:
    """What a Jane task gets instead of the runtime's :class:`Bench`.

    Same public surface for reading state, kinematics and cameras. Every motion command
    passes the controls gate first; ``aio``, recording, camera add/remove, sim clock control
    and ``close`` are not available to tasks. ``wait=True`` motions are sent without waiting
    and then awaited outside the dispatch lock, so a stop is never queued behind a motion."""

    def __init__(self, controls: Controls, job: Job):
        self._c, self._job = controls, job
        self.left = GuardedArm(controls, job, "left")
        self.right = GuardedArm(controls, job, "right")
        self.arms = {"left": self.left, "right": self.right}
        self.cameras = _GuardedCameras(controls)
        self.world = _GuardedWorld(controls, job)
        self.sim = _GuardedSim(controls, job)

    @property
    def __class__(self):
        return _sdk_classes()["Bench"]

    def _real(self) -> Any:
        b = self._c._bench()
        if b is None:
            raise TaskCancelled("Task cancelled: bench not connected")
        return b

    @property
    def description(self):
        return self._real().description

    @property
    def backend(self) -> str:
        return self._real().backend

    @property
    def simulated(self) -> bool:
        return self._real().simulated

    @property
    def state(self):
        return self._real().state

    def refresh(self):
        return self._real().refresh()

    @property
    def state_names(self) -> list[str]:
        return self._real().state_names

    def observe(self, **kw: Any) -> dict:
        return self._real().observe(**kw)

    def act(self, action: Any) -> None:
        self._c._job_dispatch(self._job, lambda bench: bench.act(action), "act")

    def _home(self, op: str, speed: float | None, wait: bool, **kw: Any) -> dict:
        r = self._c._job_dispatch(self._job, lambda bench: getattr(bench, op)(speed=speed, wait=False, **kw), op)
        if not wait:
            return r
        ids = {s: (r.get(s) or {}).get("motion_id") for s in SIDES} if isinstance(r, dict) else {}
        dur = max([float((r.get(s) or {}).get("duration", 0.0) or 0.0) for s in SIDES] + [0.0]) if isinstance(r, dict) else 0.0
        deadline = time.monotonic() + dur * 3.0 + 10.0
        while True:
            if self._c.job_cancelled(self._job):
                raise TaskCancelled(f"Task cancelled during {op}")
            st = self.state
            if all(ids.get(s) is None or st.arm(s).motion_id != ids[s] for s in SIDES):
                return r
            if time.monotonic() > deadline:
                raise TimeoutError(f"{op} did not finish in time")
            time.sleep(0.02)

    def home(self, *, speed: float | None = None, path: bool = False, wait: bool = True) -> dict:
        return self._home("home", speed, wait, path=path)

    def dehome(self, *, speed: float | None = None, wait: bool = True) -> dict:
        return self._home("dehome", speed, wait)

    def start_recording(self, *a: Any, **kw: Any) -> dict:
        raise PermissionError("recording is owned by the portal's capture; " + _BLOCKED)

    def stop_recording(self, *a: Any, **kw: Any) -> dict:
        raise PermissionError("recording is owned by the portal's capture; " + _BLOCKED)

    def recording(self, *a: Any, **kw: Any):
        raise PermissionError("recording is owned by the portal's capture; " + _BLOCKED)

    def close(self) -> None:
        """No-op: the runtime owns the connection."""

    def __enter__(self) -> "GuardedBench":
        return self

    def __exit__(self, *exc: Any) -> None:
        return None

    def __getattr__(self, name: str) -> Any:
        raise AttributeError(f"Bench.{name} is {_BLOCKED}")

    def __repr__(self) -> str:
        return "<GuardedBench (Jane task view)>"
