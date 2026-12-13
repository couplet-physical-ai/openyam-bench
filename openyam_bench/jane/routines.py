"""Bench routines Jane supervises on the portal.

These routines are OPERATOR-PROVIDED code written for the OpenYAM portal, not part of the champion. They plan and
command the motion through the SDK (min-jerk joint moves); the champion library and the harness only answer the
supervisor's questions about them: is a person's hand in the work area (monitor / hold, the champion's hand checker on
the live top camera) and what to do after a failed attempt (decide: the champion's failure taxonomy and recovery
ladder, escalated to Jane by the harness). On the floor it is the same split: "a family score measures Jane's
decisions and recoveries on top of a scripted motion, not Jane inventing the motion" (lineage-14 STATUS.md).

The library sees each routine through its bridge as a routine of family ``other`` (no pick-and-place perception API),
so its answers are typed steps without recovery code; the routine carries out the step itself:

    WAIT_CLEAR          hold (no command) until the champion's hold answers say the work area is clear, then retry
    RETRY_STAGE         repeat the stage, planned again from the measured joints
    REPLAN_TO_OBSERVED  read the measured state again, re-plan (IK seeded from it), repeat the stage
    REGRASP             nothing is held in these routines: the stage is repeated as for a re-plan
    GIVE_UP             stop; the arm holds where it is

No routine homes the arms, adds limits or clamps, or moves without the job running; a stop is honoured within ~50 ms.
"""

from __future__ import annotations

import contextlib
import time
from dataclasses import dataclass
from typing import Callable

import numpy as np

from .supervisor import SUPERVISOR, Cancelled, Shift

AUTHOR = "operator-provided bench routine (openyam_bench/jane/routines.py), not part of the champion"
WATCH_S = 10.0
SPEED = 0.5            # peak joint speed of the routine's moves, rad/s (the routine's plan, not an enforced limit)
TCP_TOL_M = 0.015      # the routine's own check: the hand within 15 mm of the planned pose
READY_TOL_RAD = 0.35   # the routine starts only near Anvil's ready pose (it never homes the arm itself)
HOVER_OFFSET = (0.05, 0.08, -0.10)   # hover = ready-pose TCP + 5 cm forward, 8 cm toward the centre, 10 cm down
SETTLE_S = 1.0
MOTION_PAD_S = 3.0
NO_FRAME_TICKS = 3     # a move goes on at most this many monitor ticks (~1 s) without a fresh top frame


class BenchRoutine:
    """What the library's bridge sees as ``sup.stask``: a routine of family ``other`` with the bench's cameras."""

    def __init__(self, bench, routine_id: str):
        self.bench = bench
        self.routine_id = routine_id
        self.events: list[dict] = []


@dataclass(frozen=True)
class Task:
    id: str
    title: str
    description: str
    procedure: str      # the work order's procedure text, as Jane reads it
    motion: bool
    run: Callable[["Shift", object, dict], dict]


def _q(a) -> list:
    return [round(float(x), 4) for x in np.asarray(a, float).reshape(-1)]


def _xyz(p) -> list:
    return [round(float(x), 4) for x in p.position] if hasattr(p, "position") else [round(float(x), 4) for x in p.to_list()[:3]]


def _both_q(bench) -> dict:
    st = bench.state
    return {"left": _q(st.left.q), "right": _q(st.right.q), "t": round(float(st.t), 3)}


# ---------------------------------------------------------------------------------------------------- clear-check
def run_clear_check(shift: Shift, bench, ev: dict) -> dict:
    """Watch the work area for WATCH_S with the champion's monitor; hold on a sure hand until it is clear again."""
    stage = "watch the work area (no motion)"
    ev["motion"] = {"commanded": [], "start": _both_q(bench)}
    looks = framed = answered = 0
    last = None
    holds = []
    t_end = time.monotonic() + WATCH_S
    shift.emit(f"Jane watches the work area for {WATCH_S:.0f} s (top camera, champion hand checker)")
    while time.monotonic() < t_end:
        shift.check()
        r = shift.monitor(stage)
        looks += 1
        framed += r["frames"]
        answered += r["answered"]
        if r["pause"]:
            shift.emit(f"Jane: a hand is in the work area (p {r['hand']:.2f})")
            h = shift.hold_until_clear(stage, "a person's hand is in the work area")
            holds.append(h)
            last = "clear" if h["clear"] else "hand"
        elif r["answered"]:
            last = "clear" if r["clear"] else "unsure"
        shift.sleep(SUPERVISOR["period_s"])
    end = _both_q(bench)
    start = ev["motion"]["start"]
    drift = max(abs(a - b) for s in ("left", "right") for a, b in zip(start[s], end[s], strict=True))
    ev["motion"].update(end=end, max_joint_drift_rad=round(drift, 5),
                        note="no motion commanded; the drift is what the joints measured during the watch")
    hands = len(shift.hand_seen)
    ev["outcome"] = {"looks": looks, "with_top_frame": framed, "champion_answered": answered,
                     "hands_seen": hands, "holds": holds, "final": last}
    if framed == 0:
        return {"success": False, "detail": "no fresh top camera frame during the watch: the champion had nothing to "
                                            "look at"}
    if answered * 2 < framed:
        return {"success": False, "detail": f"the champion was sure on only {answered} of {framed} looks (its hand "
                                            "reading sat between its bands); the work area is not confirmed clear"}
    if last != "clear":
        return {"success": False, "detail": f"a hand was still in the work area at the end ({hands} sightings)"}
    if hands:
        held = sum(h["held_s"] for h in holds)
        return {"success": True, "detail": f"hand seen {hands} time(s), held {held:.1f} s until it left; clear at the "
                                           f"end ({answered} of {looks} looks answered)"}
    return {"success": True, "detail": f"work area clear: the champion answered {answered} of {looks} looks, no hand"}


# ---------------------------------------------------------------------------------------------------- reach
class _Fail(Exception):
    def __init__(self, reason: str, instant: bool = False):
        super().__init__(reason)
        self.reason, self.instant = reason, instant


def _hover_pose(bench, side: str):
    home = bench.description.arms[side].home
    ready = bench.arms[side].fk(home)
    dx, dy, dz = HOVER_OFFSET
    return ready.translated(dx, -dy if side == "left" else dy, dz)


def _tcp_err(bench, side: str, pose) -> float:
    tcp = bench.state.arm(side).tcp
    return float(np.linalg.norm(np.asarray(tcp.position, float) - np.asarray(pose.position, float)))


def _move(shift: Shift, bench, side: str, q_goal: np.ndarray, stage: str, mv: dict) -> None:
    """One supervised joint move to q_goal; raises _Fail with the routine's own failure text."""
    arm = bench.arms[side]
    rec = {"stage": stage, "goal_q": _q(q_goal), "segments": [], "samples": [], "pauses": []}
    mv.setdefault("moves", []).append(rec)
    while True:
        shift.check()
        start = arm.q
        m = arm.move_joints(q_goal, speed=SPEED, wait=False)
        if shift.cancelled_fn():   # a stop that raced the command: cancel it at once
            m.cancel()
            raise Cancelled()
        seg = {"t": shift.t(), "motion_id": m.id, "from_q": _q(start), "duration_s": round(float(m.duration), 3)}
        rec["segments"].append(seg)
        shift.emit(f"routine: {stage} ({side} arm, {m.duration:.1f} s)")
        t_cmd = time.monotonic()
        deadline = t_cmd + float(m.duration) + MOTION_PAD_S
        paused = False
        blind = 0
        seen = False
        try:
            while True:
                r = shift.monitor(stage)
                a = bench.refresh().arm(side)   # a round trip: this state is newer than the command
                rec["samples"].append([shift.t(), *_q(a.q)])
                running = a.mode == "trajectory" and a.motion_id == m.id
                seen = seen or running
                if r["pause"]:
                    m.cancel()
                    paused = True
                    break
                blind = 0 if r["frames"] else blind + 1
                if blind >= NO_FRAME_TICKS:
                    m.cancel()
                    raise _Fail("the top camera stopped sending fresh frames, so the work area was not watched")
                if not running and (seen or time.monotonic() - t_cmd >= float(m.duration)):
                    break
                if time.monotonic() > deadline:
                    m.cancel()
                    raise _Fail(f"trajectory timeout ({stage})")
                shift.sleep(SUPERVISOR["period_s"])
        except BaseException:   # a stop, a lost connection, anything: the move is cancelled before it propagates
            with contextlib.suppress(Exception):
                m.cancel()
            raise
        if not paused:
            break
        q_hold = bench.refresh().arm(side).q
        shift.emit(f"Jane: hand in the work area, the {side} arm holds")
        h = shift.hold_until_clear(stage, "a person's hand is in the work area")
        rec["pauses"].append({"t": shift.t(), "held_q": _q(q_hold), **h})
        if not h["clear"]:
            raise _Fail("a person's hand stayed in the work area")
        shift.emit("routine: resuming from the measured position")
    # settle, then the routine's own check on what the joints measured
    t_set = time.monotonic() + SETTLE_S
    while time.monotonic() < t_set:
        shift.sleep(0.05)
        if np.max(np.abs(bench.state.arm(side).dq)) < 0.02:
            break
    a = bench.refresh().arm(side)
    rec.update(end_q=_q(a.q), max_joint_error_rad=round(float(np.max(np.abs(a.q - q_goal))), 5),
               end_tcp=_xyz(a.tcp))


def _reach(side: str) -> Callable:
    other = "right" if side == "left" else "left"

    def run(shift: Shift, bench, ev: dict) -> dict:
        arm = bench.arms[side]
        st = bench.refresh()
        q0 = np.asarray(st.arm(side).q, float)
        home = np.asarray(bench.description.arms[side].home, float)
        mv: dict = {"arm": side, "start_q": _q(q0), "start_tcp": _xyz(st.arm(side).tcp),
                    "other_arm_start_q": _q(st.arm(other).q), "speed_rad_s": SPEED, "tcp_tol_m": TCP_TOL_M}
        ev["motion"] = mv
        far = float(np.max(np.abs(q0 - home)))
        if far > READY_TOL_RAD:
            mv["refused"] = {"max_joint_from_ready_rad": round(far, 4), "ready_q": _q(home)}
            return {"success": False, "detail": f"not started: the {side} arm is {far:.2f} rad from Anvil's ready pose "
                                                f"(the routine starts within {READY_TOL_RAD} rad and never homes the "
                                                "arm itself); home it with the operator controls, then run again"}
        first = shift.monitor("look at the work area before moving")
        if not first["frames"]:
            return {"success": False, "detail": "not started: no fresh top camera frame, so the champion cannot watch "
                                                "the work area"}
        if first["pause"]:
            h = shift.hold_until_clear("look at the work area before moving", "a person's hand is in the work area")
            mv["pre_start_hold"] = h
            if not h["clear"]:
                return {"success": False, "detail": "not started: a person's hand stayed in the work area"}
        hover = _hover_pose(bench, side)
        mv["hover_pose"] = hover.to_list()
        stages = [("approach the hover pose", "hover"), ("return to the start pose", "start")]
        n = 0
        seed = q0
        for stage, goal_name in stages:
            k = 0   # attempts at this stage (the supervisor's max_attempts, per stage)
            while True:
                n += 1
                k += 1
                t0 = shift.t()
                try:
                    if goal_name == "hover":
                        ik = arm.ik(hover, seed=seed)
                        pe = float(ik.get("position_error", np.inf))
                        if not ik.get("success"):
                            raise _Fail(f"the hover pose is unreachable for the {side} arm (the closest IK solution is "
                                        f"{1e3 * pe:.0f} mm off)", instant=True)
                        goal_q, goal_pose = np.asarray(ik["q"], float), hover
                    else:
                        goal_q, goal_pose = q0, bench.arms[side].fk(q0)
                    _move(shift, bench, side, goal_q, stage, mv)
                    err = _tcp_err(bench, side, goal_pose)
                    mv["moves"][-1]["tcp_error_m"] = round(err, 5)
                    if err > TCP_TOL_M:
                        raise _Fail(f"the {side} hand stopped {1e3 * err:.0f} mm short of the {goal_name} pose")
                    shift.attempts.append({"n": n, "success": True, "reason": "", "stage": stage})
                    shift.emit(f"routine: {stage} done ({1e3 * err:.1f} mm from the plan)")
                    break
                except _Fail as f:
                    t1 = shift.t()
                    att = {"n": n, "reason": f.reason, "t0": t0, "t1": t1, "success": False, "stage": stage}
                    shift.emit(f"routine: attempt {n} failed: {f.reason}")
                    if k >= SUPERVISOR["max_attempts"]:
                        shift.attempts.append(att)
                        a = bench.refresh().arm(side)
                        mv["end_q"] = _q(a.q)
                        return {"success": False, "detail": f"{stage} failed {k} times (the supervisor's "
                                                            f"max_attempts): {f.reason}; the {side} arm holds where "
                                                            "it is"}
                    act = shift.decide(stage, {"success": False, "reason": f.reason, "arm": side}, att)
                    who = act["who"]
                    shift.emit(f"{'Jane' if who == 'jane' else 'Champion'}: {act['action']}"
                               + (f" ({act['reflex']})" if act.get("reflex") else ""))
                    if act["action"] == "GIVE_UP":
                        a = bench.refresh().arm(side)
                        mv["end_q"] = _q(a.q)
                        return {"success": False, "detail": f"{who} gave up after attempt {n} ({stage}): {f.reason}; "
                                                            f"the {side} arm holds where it is"}
                    if act["action"] == "WAIT_CLEAR":
                        shift.hold_until_clear(stage, "waiting for the work area to clear before the retry")
                    seed = np.asarray(bench.refresh().arm(side).q, float)   # every retry plans from the measured state
        a = bench.refresh().arm(side)
        mv.update(end_q=_q(a.q), end_tcp=_xyz(a.tcp),
                  returned_error_rad=round(float(np.max(np.abs(a.q - q0))), 5))
        failed = sum(1 for x in shift.attempts if not x.get("success"))
        return {"success": True, "detail": f"{side} arm reached the hover pose and returned to its start pose "
                                           f"({n} attempt(s), {failed} failed; tcp within {1e3 * TCP_TOL_M:.0f} mm "
                                           "at both)"}

    return run


TASKS = {
    "clear-check": Task(
        "clear-check", "Check the work area is clear",
        "No motion. The L14 champion's hand checker looks at the live top camera every 1/3 s for 10 s; a sure hand "
        "holds the check until it leaves. Succeeds when the champion is sure the work area is clear at the end.",
        "check that the bench work area is clear of people's hands before the robot moves (no motion)", False,
        run_clear_check),
    "reach-left": Task(
        "reach-left", "Supervised reach, left arm",
        "Operator-provided routine moves the left arm from near the ready pose to a hover pose 10 cm lower over the "
        "bench and back. The L14 champion watches for hands (pausing the arm), and after a failed attempt decides "
        "the next step; the harness escalates unsure decisions to Jane when a language model is configured.",
        "move the left arm from its start pose to the hover pose over the bench and back to its start pose", True,
        _reach("left")),
    "reach-right": Task(
        "reach-right", "Supervised reach, right arm",
        "Same as the left-arm reach, on the right arm.",
        "move the right arm from its start pose to the hover pose over the bench and back to its start pose", True,
        _reach("right")),
}
