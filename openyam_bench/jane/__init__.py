"""Jane on the OpenYAM portal: the lineage-14 champion library and its harness, answering live on the bench.

Public API (synchronous; see portal-assets/jane/README.md):

- :func:`catalog` -> ``[{id, title, description, available, reason}]``
- :func:`identity` -> ``{library, harness, ready, detail, ...}``
- :func:`run` (task, bench, frame, cancelled, emit) -> ``{success, detail, evidence}``: one worker job
- :func:`reply` (message, context) -> str: chat, never motion

What answers what:

- the CHAMPION (L1, ``jhlib_3c8b1959.library.r6``, the seed library retained as lineage 14's champion) answers the
  supervisor's questions on live inputs: is a person's hand in the work area (``monitor`` / ``hold``: its hand checker
  on the top camera) and what to do after a failed attempt (``decide``: its failure taxonomy and recovery ladder);
- the HARNESS (``55be0610``) decides when Jane herself is asked (its escalation settings) and, with a language model
  configured, Jane answers with her realtime skill as on the floor;
- the MOTION is an operator-provided bench routine (:mod:`openyam_bench.jane.routines`), labelled as such in every
  result; neither the champion nor Jane invents motion here.

Assets: ``portal-assets/jane`` (or ``$OPENYAM_JANE_ASSETS``), verified against MANIFEST.json before anything loads.

Isolation: the portal process checks the pins but never imports the compiled library. The identity probe and every
job run the champion in a short-lived child process (:mod:`openyam_bench.jane.isolate`), so loading it and making a
library instance (which hold the interpreter lock for up to half a second) never stall the portal's controls, state
or camera threads. A lost library process stops the job (fail closed).
"""

from __future__ import annotations

import math
import threading
import time
import uuid
from pathlib import Path
from typing import Callable

__all__ = ["catalog", "identity", "run", "reply"]

JANE_STATION = "OpenYAM bench, two arms"
IDENTITY_WAIT_S = 2.5     # identity() returns within about this long (the portal bounds the call at 3 s)
PROBE_RETRY_S = 60.0      # a failed probe is tried again after this long (a new process each time)
_probe_lock = threading.Lock()
_probe: dict | None = None   # {"key", "done": Event, "result": dict | None, "at": monotonic}


def _manifest_ids(m: dict | None = None) -> tuple[str, str, str]:
    from . import assets as A

    try:
        m = m if m is not None else A.load_manifest()
        c = m.get("champion") or {}
        return (f"{c.get('package', 'jhlib_?')}.library.{c.get('loader', 'r?')}",
                str((m.get("harness") or {}).get("files_sha", "?")), str(c.get("files_sha", "?")))
    except (OSError, ValueError):
        return ("jhlib_3c8b1959.library.r6", "55be0610", "3c8b1959")


def _probe_key(check: dict) -> tuple:
    from .isolate import check_key

    return check_key(check)


def _probe_main(p: dict, check: dict) -> None:
    from . import isolate

    try:
        res = isolate.probe(Path(check["root"]), key=p["key"])
    except Exception as e:  # noqa: BLE001
        res = {"error": f"{type(e).__name__}: {e}"[:300]}
    p["result"], p["at"] = res, time.monotonic()
    p["done"].set()


def _probe_build(check: dict, wait_s: float = 0.0, *, start: bool = True) -> dict | None:
    """The library's own build string on this machine (device, threads), read once from a throwaway instance made in
    a child process. None while that probe runs (or, with ``start=False``, before one ran)."""
    global _probe
    key = _probe_key(check)
    with _probe_lock:
        p = _probe
        stale = p is None or p["key"] != key or (
            p["result"] is not None and "error" in p["result"] and time.monotonic() - p["at"] >= PROBE_RETRY_S)
        if stale:
            if not start:
                return None
            p = {"key": key, "done": threading.Event(), "result": None, "at": time.monotonic()}
            _probe = p
            threading.Thread(target=_probe_main, args=(p, check), daemon=True, name="jane-identity-probe").start()
    if wait_s > 0:
        p["done"].wait(wait_s)
    return p["result"]


def identity(wait_s: float = IDENTITY_WAIT_S) -> dict:
    """Who answers, and whether she can. The first call starts the identity probe in a child process; the call
    returns within about ``wait_s`` (counted from its start), and until the probe reports Jane is "starting" (not
    ready). A one-time startup check that must see the settled answer passes a longer ``wait_s``."""
    from . import champion as C
    from . import harness as H

    t0 = time.monotonic()
    check, why = C.check()
    lib_id, harn_id, files_sha = _manifest_ids(check["manifest"] if check is not None else None)
    llm = H.Gateway().describe()
    if check is None:
        return {"library": lib_id, "harness": harn_id, "ready": False, "detail": f"Jane is not available: {why}",
                "llm": llm}
    probe = _probe_build(check, max(0.0, float(wait_s) - (time.monotonic() - t0)))
    if probe is None:
        return {"library": lib_id, "harness": harn_id, "ready": False, "starting": True, "llm": llm,
                "detail": "Jane is starting: the champion library is loading in its own process"}
    if "error" in probe:
        return {"library": lib_id, "harness": harn_id, "ready": False, "llm": llm,
                "detail": f"the champion does not make a library here: {probe['error']}"}
    ext = check["extension"]
    detail = (f"L14 champion g0-jane-harness-seed: seed library {files_sha} (loader {lib_id.rsplit('.', 1)[-1]}, "
              f"build {probe['build']}) with harness {harn_id}; jane_lib {ext['detail']}, in its own process; "
              f"language model {llm}")
    info = probe.get("info") or {}
    return {"library": lib_id, "harness": harn_id, "ready": True, "detail": detail, "llm": llm,
            "build": probe["build"], "platform": info.get("platform"), "extension_sha256": ext.get("sha256")}


def catalog() -> list[dict]:
    from . import champion as C
    from .routines import TASKS

    check, why = C.check()
    if check is not None:
        probe = _probe_build(check, start=False)
        if probe is not None and "error" in probe:
            check, why = None, f"the champion does not make a library here: {probe['error']}"
    out = []
    for t in TASKS.values():
        reason = "" if check is not None else f"Jane is not available: {why}"
        out.append({"id": t.id, "title": t.title, "description": t.description, "available": check is not None,
                    "reason": reason, "motion": t.motion})
    return out


def _plain(x, depth: int = 0):
    """JSON-safe copy: numpy to lists/scalars, non-finite floats to None, unknown objects to str."""
    if depth > 30:
        return str(x)
    if x is None or isinstance(x, (bool, str, int)):
        return x
    if isinstance(x, float):
        return x if math.isfinite(x) else None
    if isinstance(x, dict):
        return {str(k): _plain(v, depth + 1) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_plain(v, depth + 1) for v in x]
    try:
        import numpy as np

        if isinstance(x, np.ndarray):
            return _plain(x.tolist(), depth + 1)
        if isinstance(x, np.generic):
            return _plain(x.item(), depth + 1)
    except ImportError:  # pragma: no cover
        pass
    return str(x)


def run(task: str, bench, frame: Callable, cancelled: Callable[[], bool], emit: Callable[[str], None]) -> dict:
    """One Jane job on the bench. Returns ``{success, detail, evidence}`` (JSON); never raises."""
    from . import assets as A
    from . import champion as C
    from . import harness as H
    from . import isolate
    from .routines import AUTHOR, TASKS, BenchRoutine
    from .supervisor import Cancelled, LibraryLost, Shift

    t_wall = time.time()
    job_id = uuid.uuid4().hex[:12]
    t = TASKS.get(task)
    if t is None:
        return {"success": False, "detail": f"unknown Jane task {task!r}", "evidence": {"task": task}}
    check, why = C.check()
    probe = _probe_build(check, start=False) if check is not None else None
    if probe is not None and "error" in probe:
        check, why = None, f"the champion does not make a library here: {probe['error']}"
    if check is None:
        return {"success": False, "detail": f"Jane is not available: {why}", "evidence": {"task": task}}
    if bench is None:
        return {"success": False, "detail": "no bench connection", "evidence": {"task": task}}
    try:
        harness = H.load(Path(check["root"]))
    except (OSError, ValueError) as e:
        return {"success": False, "detail": f"the harness does not load: {e}", "evidence": {"task": task}}
    champ = isolate.IsolatedChampion(check, cancelled=cancelled)
    sim = bool(getattr(bench, "simulated", False))
    backend = str(getattr(bench, "backend", "?"))
    station = JANE_STATION   # Jane-facing: the same words for a real or a simulated bench (the Veil)
    routine = BenchRoutine(bench, f"{t.id}/1")
    ev: dict = {
        "task": t.id, "job": job_id, "started_at": round(t_wall, 3), "backend": backend, "simulated": sim,
        "routine": {"id": routine.routine_id, "author": AUTHOR, "motion": t.motion, "procedure": t.procedure,
                    "family_seen_by_library": "other"},
        "champion": {"module": champ.module, "files_sha": champ.files_sha, "label": "g0-jane-harness-seed (L14)",
                     # files_sha is None when the pinned x86_64 binary is absent and a build from the pinned sources
                     # stands in (every other file still matched its pin): "absent" names it
                     "absent": list((check.get("library") or {}).get("absent") or []),
                     "extension": {k: check["extension"].get(k) for k in ("sha256", "origin", "detail")},
                     "platform": A.platform_tag(), "build_info": None},
        "harness": {"files_sha": harness.files_sha, "settings": harness.raw_settings},
    }
    shift = None
    try:
        try:
            shift = Shift(champ, harness, task=t.id, routine=routine, bench=bench, frame=frame, cancelled=cancelled,
                          emit=emit, job_id=job_id, station=station, procedure=t.procedure)
            ev["champion"]["build_info"] = champ.info.get("build_info")
            ev["champion"]["library_version"], ev["champion"]["library_build"] = shift.version, shift.build
            emit(f"Jane: champion {champ.module} ({shift.build}), harness {harness.files_sha}; routine "
                 f"{routine.routine_id} (operator-provided)")
            res = t.run(shift, bench, ev)
        except Cancelled:
            stage = (shift.trace[-1].get("stage") if shift and shift.trace else None) or "the job"
            res = {"success": False,
                   "detail": f"stopped by the operator during {stage}; Jane sent no further commands"}
            ev["cancelled"] = True
        except LibraryLost as e:   # fail closed: no library, no supervision, so the job ends and the arms hold
            res = {"success": False, "detail": f"{e}; the job stopped and Jane sent no further commands"[:700]}
            ev["error"] = f"LibraryLost: {e}"[:1000]
        except C.Unavailable as e:
            res = {"success": False, "detail": f"Jane is not available: {e}"[:500]}
            ev["error"] = f"Unavailable: {e}"[:1000]
        except Exception as e:  # noqa: BLE001 - a failed job is a result, never an exception into the worker
            if type(e).__name__ == "TaskCancelled":   # the portal's controls revoked the job (stop, lease, disconnect)
                res = {"success": False, "detail": f"{e}; Jane sent no further commands"[:500]}
                ev["cancelled"] = True
            else:
                res = {"success": False, "detail": f"the job failed: {type(e).__name__}: {e}"[:500]}
                ev["error"] = f"{type(e).__name__}: {e}"[:1000]
        if shift is not None:
            ev["attempts"] = shift.attempts
            ev["decisions"] = shift.trace
            ev["shift"] = shift.summary()
    finally:
        champ.close()   # bye, else SIGTERM, else SIGKILL; reaped (bounded)
    ev["champion"]["process"] = champ.describe()
    ev["duration_s"] = round(time.time() - t_wall, 3)
    return {"success": bool(res.get("success")), "detail": str(res.get("detail", "")), "evidence": _plain(ev)}


def reply(message: str, context: dict) -> str:
    """Chat about the bench and the last job; never moves the robot."""
    from . import champion as C
    from . import chat
    from . import harness as H

    ident = identity()
    tasks = catalog()
    harness = None
    check, _ = C.check()
    if check is not None:
        try:
            harness = H.load(Path(check["root"]))
        except (OSError, ValueError):
            harness = None
    try:
        return chat.reply(message, context, ident, tasks, harness=harness)
    except Exception as e:  # noqa: BLE001
        return f"Jane could not answer: {type(e).__name__}: {e}"[:400]
