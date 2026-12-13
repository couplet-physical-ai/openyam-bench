"""One Jane shift on the portal: the champion library answers first, the harness decides when Jane is asked.

This is the portal's counterpart of the floor's supervisor stack (physical-ai-lab ``learning/novel/crystal.py``
CrystalSupervisor on ``learning/vla/jev/supervisor.py`` JevSupervisor, jane-hegemon ``floor/escalation.py``), reduced
to what a bench routine on the OpenYAM SDK needs:

- inputs are the robot's own: fresh camera frames (``top``, ``wrist_l``, ``wrist_r`` as HxWx3 uint8), the sensor block
  in the floor's keys, the routine's caption, its failure text and the attempt history;
- ``monitor`` (every ``period_s`` while the routine runs): the library's sure answer applies through the supervisor's
  own gates (PAUSE needs P(PAUSE) >= pause_gate and hand >= hand_gate; a clear vote needs both < clear_gate);
- ``hold_until_clear``: the library's ``hold`` every period until ``clear_k`` clear votes in a row, at most
  ``max_hold_s``; the arms are not commanded while it holds;
- ``decide`` (after a failed attempt): the library's typed answer (or its ``default_decide`` when it has none), then
  the harness's trigger; when the trigger fires and a language model is configured, Jane (realtime skill) answers and
  her typed step replaces the fast layer's; otherwise the fast layer's answer stands (fail open, as on the floor).

Every question and answer is recorded in ``trace`` with its inputs (frame times and sizes, sensors, caption), the
answer, who answered (``champion`` / ``jane``) and the wall latency.
"""

from __future__ import annotations

import time
from collections import Counter
from typing import Callable

import numpy as np

from . import harness as H

# physical-ai-lab learning/vla/jev/supervisor.py DEFAULTS (origin/main 14c0bfd): the supervisor the library answers
SUPERVISOR = {
    "period_s": 1 / 3,
    "cams": ("top", "wrist_l", "wrist_r"),
    "pause_gate": 0.5,
    "hand_gate": 0.65,
    "k_pause": 1,
    "clear_k": 2,
    "clear_gate": 0.3,
    "max_hold_s": 8.0,
    "max_attempts": 3,
    "instant_s": 0.5,
}
TRACE_MAX = 600


class Cancelled(Exception):
    """The operator stopped or cancelled the job."""


class LibraryLost(RuntimeError):
    """The champion's library process ended, missed its deadline or broke the wire (:mod:`.isolate`). Unlike an
    exception the library raises ("no answer"), this stops the job: fail closed, the arm holds."""


class Sup:
    """What ``make(sup)`` and the library's bridge read from the supervisor: ``task``, ``ccfg``, ``stask``."""

    def __init__(self, task: str, routine, ccfg: dict):
        self.task = task
        self.stask = routine
        self.ccfg = ccfg


def _r(x, n=4):
    return None if x is None else round(float(x), n)


class Shift:
    def __init__(self, champion, harness: H.Harness, *, task: str, routine, bench, frame: Callable, cancelled: Callable,
                 emit: Callable, job_id: str, station: str, procedure: str, gateway: H.Gateway | None = None):
        self.task, self.routine, self.bench = task, routine, bench
        self.frame_fn, self.cancelled_fn, self.emit_fn = frame, cancelled, emit
        self.job_id, self.station, self.procedure = job_id, station, procedure
        self.cfg = dict(SUPERVISOR)
        self.harness = harness
        self.rt = H.Realtime(harness, gateway)
        self.sup = Sup(task, routine, {"library": champion.module, "l2": "on" if self.rt.gw.configured() else "off"})
        self.lib = champion.make(self.sup)
        self.version, self.build = str(self.lib.version), str(self.lib.build)
        self.t0 = time.monotonic()
        self.trace: list[dict] = []
        self.dropped = 0
        self.q = Counter()          # questions by "<hook>:<who answered>"
        self.attempts: list[dict] = []
        self.jane: list[dict] = []
        self.hand_seen: list[dict] = []
        self.l1_ms: list[float] = []

    # ------------------------------------------------------------------ plumbing
    def t(self) -> float:
        return round(time.monotonic() - self.t0, 3)

    def emit(self, msg: str) -> None:
        try:
            self.emit_fn(msg)
        except Exception:  # noqa: BLE001 - a log sink never stops the job
            pass

    def check(self) -> None:
        if self.cancelled_fn():
            raise Cancelled()

    def sleep(self, seconds: float) -> None:
        """Wait in small steps so a stop is seen within ~50 ms."""
        end = time.monotonic() + max(0.0, seconds)
        while True:
            self.check()
            left = end - time.monotonic()
            if left <= 0:
                return
            time.sleep(min(0.05, left))

    def record(self, rec: dict) -> dict:
        rec = {"t": self.t(), **rec}
        if len(self.trace) < TRACE_MAX:
            self.trace.append(rec)
        else:
            self.dropped += 1
        return rec

    # ------------------------------------------------------------------ inputs (the robot's own)
    def frames(self) -> tuple[dict, dict]:
        """Fresh frames only -> ({cam: rgb}, {cam: {t, w, h}}); a camera without a fresh frame is left out."""
        out, meta = {}, {}
        for c in self.cfg["cams"]:
            try:
                f = self.frame_fn(c)
            except Exception:  # noqa: BLE001 - a camera error is a missing frame
                f = None
            if f is None or getattr(f, "rgb", None) is None:
                continue
            rgb = np.ascontiguousarray(np.asarray(f.rgb)[..., :3], dtype=np.uint8)
            if rgb.ndim != 3 or rgb.shape[0] < 2 or rgb.shape[1] < 2:
                continue
            out[c] = rgb
            meta[c] = {"t": _r(getattr(f, "t", None), 3), "w": int(rgb.shape[1]), "h": int(rgb.shape[0])}
        return out, meta

    def sensors(self) -> dict:
        """JevSupervisor._sensors: per arm gripper opening (mm, both fingers), effort, closed on an object, moving."""
        st = self.bench.state
        out = {}
        for sd in ("left", "right"):
            a = getattr(st, sd)
            g = a.gripper
            out[f"{sd}_gripper_opening_mm"] = round(2e3 * float(g.position), 1)
            out[f"{sd}_gripper_effort"] = round(float(getattr(g, "effort", 0.0) or 0.0), 2)
            out[f"{sd}_gripper_closed_on_object"] = bool(getattr(g, "grasped", False))
            dq = np.asarray(getattr(a, "dq", np.zeros(6)), float)
            out[f"{sd}_arm_moving"] = bool(np.max(np.abs(dq)) > 0.02) if dq.size else False
        return {k: (None if isinstance(v, float) and not np.isfinite(v) else v) for k, v in out.items()}

    def _timed(self, fn, *a):
        t0 = time.perf_counter()
        err = None
        try:
            r = fn(*a)
        except LibraryLost:
            raise   # no library at all: the job stops (fail closed), it does not go on unwatched
        except Exception as e:  # noqa: BLE001 - a library error is "no answer" (crystal.py _timed)
            r, err = None, f"{type(e).__name__}: {e}"[:200]
        ms = 1e3 * (time.perf_counter() - t0)
        self.l1_ms.append(ms)
        return r, round(ms, 2), err

    # ------------------------------------------------------------------ monitor and hold
    def monitor(self, stage: str) -> dict:
        """One monitor tick -> {"pause": bool, "clear": bool, "hand": p|None, "answered": bool, "frames": bool}."""
        frames, meta = self.frames()
        sensors = self.sensors()
        if "top" not in frames:
            self.q["monitor:no_frame"] += 1
            self.record({"hook": "monitor", "stage": stage, "frames": meta, "answer": None,
                         "note": "no fresh top camera frame: the champion's hand checker has nothing to read"})
            return {"pause": False, "clear": False, "hand": None, "answered": False, "frames": False}
        j, ms, err = self._timed(self.lib.monitor, frames, sensors, stage)
        probs = {k: float(v) for k, v in ((j or {}).get("probs") or {}).items()}
        hand = None if j is None or j.get("hand") is None else float(j["hand"])
        p_pause = probs.get("PAUSE", 0.0)
        pause = j is not None and p_pause >= self.cfg["pause_gate"] and (hand is None or hand >= self.cfg["hand_gate"])
        clear = j is not None and p_pause < self.cfg["clear_gate"] and (hand is None or hand < self.cfg["clear_gate"])
        choice = max(probs, key=probs.get) if probs else None
        self.q["monitor:champion" if j is not None else "monitor:unsure"] += 1
        rec = {"hook": "monitor", "who": "champion", "stage": stage, "frames": meta, "sensors": sensors,
               "answer": None if j is None else {"choice": choice, "probs": {k: _r(v) for k, v in probs.items()},
                                                 "hand": _r(hand), "confident": bool(j.get("confident"))},
               "latency_ms": ms,
               "applied": "pause" if pause else "clear" if clear else "continue" if j is not None else
               "no answer (the champion was not sure); with no slower layer on the monitor the routine goes on"}
        if err:
            rec["error"] = err
        self.record(rec)
        if pause:
            self.hand_seen.append({"t": self.t(), "stage": stage, "hand": _r(hand), "p_pause": _r(p_pause)})
        return {"pause": pause, "clear": clear, "hand": hand, "answered": j is not None, "frames": True}

    def hold_until_clear(self, stage: str, reason: str) -> dict:
        """The arms are not commanded; the library's hold answers every period until clear_k clear votes in a row,
        at most max_hold_s. -> {"clear": bool, "held_s": float, "looks": int}."""
        t0 = time.monotonic()
        clear = looks = 0
        self.emit(f"Jane holds: {reason}")
        while time.monotonic() - t0 < float(self.cfg["max_hold_s"]):
            self.sleep(float(self.cfg["period_s"]))
            frames, meta = self.frames()
            sensors = self.sensors()
            j, ms, err = (None, 0.0, None) if "top" not in frames else self._timed(self.lib.hold, frames, sensors, stage)
            h = None if j is None else j.get("hand")
            looks += 1
            # crystal.py with L2 off: an unsure hold answer applies as it reads; no answer at all is not clear here
            # (the floor's "no judge, no LLM" branch read it as clear; the portal never resumes on a missing reading)
            ok = j is not None and (h is None or float(h) < self.cfg["clear_gate"])
            clear = clear + 1 if ok else 0
            self.q["hold:champion" if j is not None else "hold:no_answer"] += 1
            rec = {"hook": "hold", "who": "champion", "stage": stage, "frames": meta,
                   "answer": None if j is None else {"hand": _r(h), "confident": bool(j.get("confident"))},
                   "latency_ms": ms, "applied": "clear vote" if ok else "keep holding"}
            if "top" not in frames:
                rec["note"] = "no fresh top camera frame"
            if err:
                rec["error"] = err
            self.record(rec)
            if clear >= int(self.cfg["clear_k"]):
                held = round(time.monotonic() - t0, 2)
                self.emit(f"Jane: work area clear again after {held:.1f} s")
                return {"clear": True, "held_s": held, "looks": looks}
        held = round(time.monotonic() - t0, 2)
        self.emit(f"Jane: the work area did not clear in {held:.1f} s")
        return {"clear": False, "held_s": held, "looks": looks}

    # ------------------------------------------------------------------ decision point
    def history(self) -> list:
        """crystal.py's history rows for the attempts before the current one."""
        return [{"attempt": x["n"], "result": "ok" if x["success"] else "failed", "reason": x["reason"][:120],
                 "jev_next": (x.get("next") or {}).get("action")} for x in self.attempts[:-1]]

    def decide(self, stage: str, verdict: dict, att: dict) -> dict:
        """-> {"action", "who", "reflex", "confident", "trigger", ...}; ``att`` is appended to the attempts first."""
        self.attempts.append(att)
        hist = self.history()
        frames, meta = self.frames()
        sensors = self.sensors()
        l1, ms, err = self._timed(self.lib.decide, self.task, verdict, att, hist, sensors, frames, stage)
        rec = {"hook": "decide", "who": "champion", "stage": stage, "frames": meta, "sensors": sensors,
               "failure": att["reason"], "attempt": att["n"], "history": hist, "latency_ms": ms,
               "answer": None if l1 is None else {k: l1.get(k) for k in ("action", "reflex", "confident", "p")}}
        if err:
            rec["error"] = err
        if l1 is not None and callable(l1.get("run")):
            rec["note"] = "the answer carried recovery code; this routine family carries none, it was not run"
        act = None if l1 is None else {"action": l1["action"], "who": "champion", "reflex": l1.get("reflex"),
                                       "confident": bool(l1.get("confident", True))}
        self.q["decide:champion" if l1 is not None else "decide:no_answer"] += 1
        trig = H.decide_trigger(self.harness.settings, l1, self.attempts)
        rec["harness"] = {"trigger": trig}
        if trig is not None:
            rec["harness"].update(self._ask_jane(stage, att, hist, sensors, frames, l1, trig))
            j = rec["harness"]
            if j.get("ok"):
                act = {"action": j["action"], "who": "jane", "why": j.get("why"), "reflex": None,
                       "champion": None if l1 is None else {"action": l1.get("action"), "reflex": l1.get("reflex")}}
        if act is None:
            d = self.lib.default_decide(self.task, verdict, att)
            act = {"action": d["action"], "who": "champion (default)", "reflex": d.get("reflex"), "confident": None}
            rec["default"] = {"action": d["action"], "reflex": d.get("reflex")}
        rec["applied"] = act["action"]
        self.record(rec)
        att["next"] = {"action": act["action"], "who": act["who"]}
        return act

    def _ask_jane(self, stage, att, hist, sensors, frames, l1, trig) -> dict:
        s = self.harness.settings
        images = H.encode_images(frames, side=int(s["image_side"]), max_images=int(s["max_images"])) if frames else []
        text = H.decide_message(work_order=H.work_order_id(self.job_id), station=self.station,
                                procedure=self.procedure, stage=stage, failure=att["reason"], history=hist,
                                sensors=sensors, l1=l1, trigger=trig, attempt_n=int(att["n"]),
                                cams=[c for c, _ in images])
        if self.rt.gw.configured() and self.rt.n_calls < int(s["max_calls_per_shift"]):
            self.emit("Jane (realtime) is asked: " + {"repeat": "the same failure came back"}.get(
                trig, H._WHY.get(trig, trig)))
        self.check()
        res = self.rt.ask(text, images, H.DECIDE_ACTIONS)
        out = {k: res.get(k) for k in ("sent", "ok", "action", "why", "skipped", "error", "latency_ms", "usage",
                                        "model", "parsed") if res.get(k) is not None}
        if res.get("sent"):
            self.q["decide:jane" if res.get("ok") else "decide:jane_failed"] += 1
            self.jane.append({"t": self.t(), "trigger": trig, **out})
            if res.get("ok"):
                self.emit(f"Jane: {res['action']} ({res.get('why') or 'no reason given'})")
            else:
                self.emit("Jane did not answer; the champion's answer stands")
            if not res.get("ok") and res.get("text"):
                out["reply_text"] = str(res["text"])[:600]
        if "latency_ms" in out:
            out["latency_ms"] = round(float(out["latency_ms"]), 1)
        return out

    # ------------------------------------------------------------------ results
    def summary(self) -> dict:
        lat = sorted(self.l1_ms)
        p = (lambda q: round(lat[min(len(lat) - 1, int(q * (len(lat) - 1) + 0.5))], 2)) if lat else (lambda q: None)
        try:
            errors = {str(k): int(v) for k, v in dict(self.lib.take_errors()).items()}
        except Exception:  # noqa: BLE001
            errors = {}
        return {"library_version": self.version, "library_build": self.build, "questions": dict(self.q),
                "champion_ms_p50": p(0.5), "champion_ms_p95": p(0.95), "library_errors": errors,
                "hand_seen": self.hand_seen[:20],
                "harness": {"llm": self.rt.gw.describe(), "calls": self.rt.n_calls, "skips": dict(self.rt.skips),
                            "budget": int(self.harness.settings["max_calls_per_shift"]), "jane": self.jane},
                "trace_dropped": self.dropped}
