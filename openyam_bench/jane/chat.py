"""Jane's chat on the portal: answers questions about the bench and her last job. It never moves the robot.

With a language model configured (``JANE_LLM_API`` and ``JANE_LLM_API_KEY``, see harness.py) the reply comes from Jane's model with her harness's
notes (AGENT.md + the realtime skill) as the system prompt and the portal state as context. Without one, the reply is
built from the portal state by fixed rules and says so; the champion library itself has no chat.
"""

from __future__ import annotations

import json

from . import harness as H
from . import veil

CHAT_TIMEOUT_S = 25.0   # shorter than the harness's 45 s decide timeout: the chat request blocks the operator's page
CHAT_NOTE = """

---

# Bench chat

Right now you are not deciding a step: the bench operator is asking you something in the bench's chat. You cannot
move the robot from the chat: the robot only moves when the operator starts a task, and the motion of every task is
the operator's own routine, which your fast layer and you supervise. Answer in plain words from the bench state you
are given; say so when it does not show something. Never claim a task was done unless the state shows it."""


def _arm_line(name: str, a: dict) -> str:
    if not isinstance(a, dict) or not a:
        return f"{name}: no reading"
    q = a.get("q") or []
    g = a.get("gripper") or {}
    qs = ", ".join(f"{float(x):+.2f}" for x in q[:6]) if q else "?"
    pos = g.get("position")
    grip = f"gripper {2e3 * float(pos):.0f} mm open" if isinstance(pos, (int, float)) else "gripper ?"
    return f"{name}: q [{qs}] rad, {grip}, mode {a.get('mode', '?')}"


def _job_lines(job: dict | None) -> list[str]:
    if not job:
        return ["No Jane job has run in this session."]
    out = [f"Last job: {job.get('task')} is {job.get('status')}: {job.get('detail') or 'no detail'}."]
    ev = job.get("evidence") or {}
    sh = ev.get("shift") or {}
    q = sh.get("questions") or {}
    if q:
        out.append("Questions the champion answered: " + ", ".join(f"{k} {v}" for k, v in sorted(q.items())) + ".")
    decs = [d for d in (ev.get("decisions") or []) if d.get("hook") == "decide"]
    for d in decs[-3:]:
        who = "Jane" if (d.get("harness") or {}).get("ok") else "the champion"
        out.append(f"After '{d.get('failure')}', {who} chose {d.get('applied')}.")
    hs = sh.get("hand_seen") or []
    if hs:
        out.append(f"A hand was seen {len(hs)} time(s), first at {hs[0].get('t')} s into the job.")
    return out


def offline_reply(message: str, context: dict, ident: dict, tasks: list) -> str:
    ctx = context if isinstance(context, dict) else {}
    msg = (message or "").lower()
    jane = ctx.get("jane") or {}
    job = jane.get("job")
    lines = []
    status = [f"Bench: {'connected' if ctx.get('connected') else 'not connected'}, mode {ctx.get('mode', '?')}"
              + (", preview (simulation only)" if ctx.get("preview") else "")
              + (", armed" if ctx.get("armed") else ", disarmed") + (", STOPPED" if ctx.get("stopped") else "")
              + (", busy" if ctx.get("busy") else "") + "."]
    arms = ctx.get("arms") or {}
    status += [_arm_line(s, arms.get(s)) for s in ("left", "right") if s in arms]
    cams = ctx.get("cameras") or []
    if cams:
        status.append("Cameras: " + ", ".join(f"{c.get('name')} {'live' if c.get('live') else 'stale'}" for c in cams)
                      + ".")
    ready = ident.get("ready")
    me = (f"Champion {ident.get('library')} with harness {ident.get('harness')} is "
          + ("ready." if ready else f"not ready: {ident.get('detail')}."))
    if any(w in msg for w in ("task", "can you", "what can", "help", "do for")):
        lines.append(me)
        lines += [f"- {t['id']}: {t['title']}" + ("" if t.get("available") else f" (unavailable: {t.get('reason')})")
                  for t in tasks]
        lines.append("Pick one and press Run; I only move the robot through a task the operator runs.")
    elif any(w in msg for w in ("last", "job", "run", "why", "result", "happen", "fail", "hand")):
        lines += _job_lines(job)
    else:
        lines.append(me)
        lines += status
        lines += _job_lines(job)
    lines.append("(No language model is configured, so this answer is assembled from the portal state by fixed rules; "
                 "chat never moves the robot.)")
    return "\n".join(lines)


def _procedure(task_id: str) -> str:
    from .routines import TASKS

    t = TASKS.get(task_id)
    return t.procedure if t else ""


def _watch(o) -> dict | None:
    """A work-area check's outcome in Jane's words (the evidence's keys name the portal's own bookkeeping)."""
    if not isinstance(o, dict):
        return None
    return {"looks": o.get("looks"), "looks_answered_by_your_fast_layer": o.get("champion_answered"),
            "hands_seen": o.get("hands_seen"), "at_the_end": o.get("final")}


def jane_view(context: dict, tasks: list) -> dict:
    """What Jane is told about the bench in chat: built field by field from the portal state (never the raw state,
    which names the backend, paths and the library), then scrubbed; the caller lints the final text (fail closed)."""
    ctx = context if isinstance(context, dict) else {}
    arms = {}
    for side, a in (ctx.get("arms") or {}).items():
        if isinstance(a, dict) and side in ("left", "right"):
            g = a.get("gripper") or {}
            pos = g.get("position")
            arms[side] = {"joints_rad": [round(float(x), 3) for x in (a.get("q") or [])[:6]],
                          "gripper_opening_mm": round(2e3 * float(pos), 1) if isinstance(pos, (int, float)) else None,
                          "holding_something": bool(g.get("grasped")) if "grasped" in g else None,
                          "moving": a.get("mode") == "trajectory"}
    view = {"robot_connected": bool(ctx.get("connected")), "operator_armed": bool(ctx.get("armed")),
            "stopped_by_operator": bool(ctx.get("stopped")), "busy": bool(ctx.get("busy")), "arms": arms,
            "cameras": {str(c.get("name")): ("live" if c.get("live") else "no fresh image")
                        for c in (ctx.get("cameras") or []) if isinstance(c, dict)},
            "tasks": [{"id": t["id"], "what": _procedure(t["id"])} for t in tasks if t.get("available")]}
    job = (ctx.get("jane") or {}).get("job") or None
    if isinstance(job, dict):
        ev = job.get("evidence") or {}
        decs = [d for d in (ev.get("decisions") or []) if isinstance(d, dict) and d.get("hook") == "decide"]
        view["last_task"] = {
            "task": job.get("task"), "status": job.get("status"),
            "attempts": [{"attempt": a.get("n"), "stage": a.get("stage"), "result": "ok" if a.get("success") else
                          "failed", "reason": a.get("reason") or None} for a in (ev.get("attempts") or [])][-8:],
            "decisions": [{"after": d.get("failure"), "next_step": d.get("applied"),
                           "decided_by": "you" if (d.get("harness") or {}).get("ok") else "your fast layer"}
                          for d in decs][-6:],
            "hands_seen": len(((ev.get("shift") or {}).get("hand_seen")) or []),
            "watch": _watch(ev.get("outcome"))}
    return veil.scrub_obj(view)


def reply(message: str, context: dict, ident: dict, tasks: list, gateway: H.Gateway | None = None,
          harness: H.Harness | None = None) -> str:
    gw = gateway or H.Gateway()
    if not gw.configured() or harness is None:
        return offline_reply(message, context, ident, tasks)
    state = json.dumps(jane_view(context, tasks), ensure_ascii=False)[:16000]
    text = ("The bench operator asks:\n\n" + str(message)[:4000] + "\n\nBench state (JSON):\n" + state)
    system = harness.system + CHAT_NOTE
    hits = veil.lint(system + "\n" + text)
    if hits:   # fail closed: nothing that names what Jane must not see is sent (the operator's own words included)
        return (offline_reply(message, context, ident, tasks)
                + f"\n(Not sent to Jane's language model: the message or the state carries words she is never shown "
                  f"({', '.join(hits[:6])}).)")
    res = gw.ask(system, text, [], timeout_s=min(CHAT_TIMEOUT_S, float(harness.settings["timeout_s"])),
                 max_tokens=int(harness.settings["max_tokens"]))
    if res.get("ok") and str(res.get("text") or "").strip():
        return str(res["text"]).strip()
    return (offline_reply(message, context, ident, tasks)
            + f"\n(Jane's language model did not answer: {res.get('error') or 'empty reply'}.)")
