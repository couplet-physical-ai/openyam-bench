"""Read-mostly HTTP access to the portal under test, and a background state sampler.

The suite drives the bench through the UI. This module only READS ``/api/state`` (the measured
truth every UI assertion is checked against), fetches camera JPEGs and dataset lists, and sends
the few refusal probes the suite needs (a control request that must be refused). It never
sends motion that is expected to execute.
"""

from __future__ import annotations

import json
import threading
import time
import urllib.error
import urllib.request
from collections import deque
from collections.abc import Callable
from typing import Any

__all__ = ["Api", "Sampler", "compact", "max_dev", "WaitTimeout"]


class WaitTimeout(AssertionError):
    """A bounded wait ran out (an assertion failure of the suite)."""


class Api:
    def __init__(self, base_url: str, timeout: float = 5.0):
        self.base = base_url.rstrip("/")
        self.timeout = timeout

    def request(self, method: str, path: str, body: Any = None, timeout: float | None = None) -> tuple[int, dict, bytes]:
        data = None
        headers = {"Accept": "application/json"}
        if method != "GET":
            data = json.dumps(body if body is not None else {}).encode()
            headers["Content-Type"] = "application/json"
        req = urllib.request.Request(self.base + path, data=data, method=method, headers=headers)
        try:
            with urllib.request.urlopen(req, timeout=timeout or self.timeout) as r:  # noqa: S310 - loopback only
                return r.status, {k.lower(): v for k, v in r.headers.items()}, r.read()
        except urllib.error.HTTPError as e:
            try:
                payload = e.read()
            except OSError:
                payload = b""
            return e.code, {k.lower(): v for k, v in (e.headers or {}).items()}, payload
        except (OSError, urllib.error.URLError) as e:
            return 0, {}, str(e).encode()

    def json(self, method: str, path: str, body: Any = None, timeout: float | None = None) -> tuple[int, Any]:
        status, _, raw = self.request(method, path, body, timeout)
        try:
            return status, json.loads(raw) if raw else None
        except ValueError:
            return status, {"raw": raw[:200].decode("utf-8", "replace")}

    def state(self, timeout: float = 3.0) -> dict | None:
        status, data = self.json("GET", "/api/state", timeout=timeout)
        return data if status == 200 and isinstance(data, dict) else None

    def datasets(self) -> list[dict]:
        status, data = self.json("GET", "/api/datasets", timeout=10.0)
        return data if status == 200 and isinstance(data, list) else []

    def camera_jpeg(self, name: str) -> tuple[int, dict, bytes]:
        return self.request("GET", f"/api/cameras/{name}.jpg", timeout=5.0)


def _vec(x: Any) -> list[float] | None:
    if not isinstance(x, list):
        return None
    try:
        return [float(v) if v is not None else float("nan") for v in x]
    except (TypeError, ValueError):
        return None


def compact(state: dict | None, t: float, wall: float) -> dict:
    """The measured facts of one ``/api/state`` answer the suite asserts on."""
    if state is None:
        return {"t": t, "wall": wall, "ok": False}
    arms = state.get("arms") or {}
    out: dict[str, Any] = {
        "t": t, "wall": wall, "ok": True,
        "connected": bool(state.get("connected")), "epoch": state.get("epoch") or "", "mode": state.get("mode"),
        "armed": bool(state.get("armed")), "stopped": bool(state.get("stopped")), "busy": bool(state.get("busy")),
        "detail": str(state.get("detail") or "")[:200],
        "q": {}, "qt": {}, "dq": {}, "grip": {}, "grip_target": {}, "arm_mode": {},
    }
    for side in ("left", "right"):
        a = arms.get(side) or {}
        if not a:
            continue
        out["q"][side] = _vec(a.get("q"))
        out["qt"][side] = _vec(a.get("q_target"))
        out["dq"][side] = _vec(a.get("dq"))
        g = a.get("gripper") or {}
        out["grip"][side] = g.get("position")
        out["grip_target"][side] = g.get("target")
        out["arm_mode"][side] = a.get("mode")
    out["cams"] = {c.get("name"): {"seq": int(c.get("seq") or 0), "live": bool(c.get("live")), "w": c.get("width"),
                                   "h": c.get("height"), "age_ms": c.get("age_ms")}
                   for c in state.get("cameras") or [] if isinstance(c, dict)}
    s = state.get("session")
    out["session"] = None if not isinstance(s, dict) else {k: s.get(k) for k in ("id", "status", "frames", "gaps", "detail")}
    jane = state.get("jane") or {}
    job = jane.get("job") if isinstance(jane, dict) else None
    out["job"] = None if not isinstance(job, dict) else {k: job.get(k) for k in ("id", "task", "status", "detail")}
    ctl = state.get("controls") or {}
    out["lease_ms"] = ctl.get("lease_ms") if isinstance(ctl, dict) else None
    ev = state.get("events") or []
    out["events_n"] = len(ev)
    out["last_event"] = (ev[-1] or {}).get("message") if ev and isinstance(ev[-1], dict) else None
    return out


def max_dev(a: list[float] | None, b: list[float] | None) -> float:
    if not a or not b:
        return float("nan")
    return max(abs(x - y) for x, y in zip(a, b))


class Sampler:
    """Polls ``/api/state`` on a thread at ``hz``; keeps compact samples and the last full state."""

    def __init__(self, api: Api, hz: float = 8.0, keep: int = 200_000):
        self.api = api
        self.period = 1.0 / hz
        self.samples: deque[dict] = deque(maxlen=keep)
        self.full: dict | None = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.t0 = time.monotonic()

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, daemon=True, name="acceptance-sampler")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(5.0)

    def _run(self) -> None:
        while not self._stop.is_set():
            t = time.monotonic()
            st = self.api.state(timeout=2.0)
            c = compact(st, round(t - self.t0, 3), time.time())
            with self._lock:
                self.samples.append(c)
                if st is not None:
                    self.full = st
            self._stop.wait(max(0.0, self.period - (time.monotonic() - t)))

    def now(self) -> float:
        return round(time.monotonic() - self.t0, 3)

    def latest(self) -> dict | None:
        with self._lock:
            return self.samples[-1] if self.samples else None

    def latest_ok(self) -> dict | None:
        with self._lock:
            for s in reversed(self.samples):
                if s.get("ok"):
                    return s
        return None

    def since(self, t: float) -> list[dict]:
        with self._lock:
            return [s for s in self.samples if s["t"] >= t]

    def between(self, t0: float, t1: float) -> list[dict]:
        with self._lock:
            return [s for s in self.samples if t0 <= s["t"] <= t1]

    def all(self) -> list[dict]:
        with self._lock:
            return list(self.samples)

    def full_state(self) -> dict | None:
        with self._lock:
            return self.full

    def wait(self, pred: Callable[[dict], bool], timeout: float, what: str, pump: Callable[[float], None],
             after: float | None = None, ok_only: bool = True) -> dict:
        """First sample (taken after ``after``) for which ``pred`` holds; raises WaitTimeout.

        ``pump(seconds)`` waits while letting the browser deliver its events (page.wait_for_timeout)."""
        deadline = time.monotonic() + timeout
        start = self.now() if after is None else after
        while True:
            for s in self.since(start):
                if (s.get("ok") or not ok_only) and pred(s):
                    return s
                start = max(start, s["t"] + 1e-6)
            if time.monotonic() >= deadline:
                last = self.latest()
                raise WaitTimeout(f"timed out after {timeout:.0f} s waiting for {what}; last sample: "
                                  f"{json.dumps(_short(last))[:600]}")
            pump(0.1)


def _short(s: dict | None) -> dict | None:
    if s is None:
        return None
    return {k: s.get(k) for k in ("t", "ok", "connected", "armed", "stopped", "busy", "epoch", "arm_mode", "session", "job", "detail")}
