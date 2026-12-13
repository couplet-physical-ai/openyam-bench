"""Operator controls: arming per epoch, lease, stop (incl. dispatch races), jog/home/gripper,
request dedupe, client binding, and Jane task gating. Unit level: test doubles from
tests/test_portal_app_support.py plus one in-process mock-server check."""

from __future__ import annotations

import threading
import time

import numpy as np
import pytest

from openyam_bench.portal.controls import (
    JOG_MAX_STEP_RAD,
    STOP_NOTICE,
    ControlError,
    Controls,
    GuardedBench,
    TaskCancelled,
)

from .test_portal_app_support import HOME, HOME_GRIPPER, Clock, FakeJane, FakeRuntime, wait_for


def make(**kw):
    clock = Clock()
    rt = FakeRuntime()
    jane = kw.pop("jane", None)
    c = Controls(rt, clock=clock, jane=jane, **kw)
    return c, rt, rt.fake_bench, clock


def armed(**kw):
    c, rt, bench, clock = make(**kw)
    c.arm(epoch=rt.epoch)
    return c, rt, bench, clock


def code(excinfo) -> int:
    return excinfo.value.status


# ------------------------------------------------------------------ arming
def test_starts_disarmed_and_refuses_motion():
    c, rt, bench, _ = make()
    st = c.status()
    assert st["armed"] is False and st["stopped"] is False and st["busy"] is False
    with pytest.raises(ControlError) as e:
        c.jog(epoch=rt.epoch, side="left", joint=1, delta=0.05)
    assert code(e) == 409 and "Not armed" in e.value.detail
    with pytest.raises(ControlError):
        c.home(epoch=rt.epoch, side="both")
    with pytest.raises(ControlError):
        c.gripper(epoch=rt.epoch, side="left", action="open")
    assert bench.motion_calls() == []


def test_arm_needs_connection_and_the_current_epoch():
    c, rt, bench, _ = make()
    with pytest.raises(ControlError) as e:
        c.arm(epoch="stale-epoch")
    assert code(e) == 409
    with pytest.raises(ControlError):
        c.arm(epoch=None)
    rt.connected = False
    with pytest.raises(ControlError) as e:
        c.arm(epoch="epoch-1")
    assert "not connected" in e.value.detail.lower()
    rt.connected = True
    st = c.arm(epoch=rt.epoch, checklist=["clear", "estop"])
    assert st["armed"] is True and st["epoch"] == rt.epoch and st["lease_ms"] > 0
    assert any("Armed" in ev["message"] for ev in c.events.list())


def test_new_controls_after_process_restart_are_disarmed():
    c, rt, _, _ = armed()
    assert c.status()["armed"]
    c2 = Controls(rt)  # a restarted service: nothing persists
    assert c2.status()["armed"] is False


def test_epoch_change_disarms_and_old_epoch_is_refused():
    c, rt, bench, _ = armed()
    rt.epoch = "epoch-2"  # runtime reconnected
    c.check()
    assert c.status()["armed"] is False
    assert any("Connection changed" in ev["message"] for ev in c.events.list())
    with pytest.raises(ControlError):
        c.jog(epoch="epoch-1", side="left", joint=1, delta=0.05)
    with pytest.raises(ControlError):
        c.jog(epoch="epoch-2", side="left", joint=1, delta=0.05)
    assert bench.motion_calls() == []


def test_disconnect_disarms():
    c, rt, _, _ = armed()
    rt.connected = False
    c.check()
    st = c.status()
    assert st["armed"] is False
    assert any("connection lost" in ev["message"].lower() for ev in c.events.list())


def test_epoch_mismatch_in_gate_disarms_without_watchdog():
    c, rt, bench, _ = armed()
    rt.epoch = "epoch-9"
    with pytest.raises(ControlError) as e:
        c.jog(epoch="epoch-9", side="left", joint=1, delta=0.05)
    assert "changed" in e.value.detail
    assert c.status()["armed"] is False
    assert bench.motion_calls() == []


def test_preview_refuses_hardware_runtime():
    c, rt, _, _ = make(preview=True)
    rt.mode = "anvil"
    with pytest.raises(ControlError) as e:
        c.arm(epoch=rt.epoch)
    assert "Preview" in e.value.detail


# ------------------------------------------------------------------ lease
def test_heartbeat_renews_and_missed_lease_disarms():
    c, rt, bench, clock = armed(lease_ttl=3.0)
    clock.advance(2.0)
    c.heartbeat(epoch=rt.epoch)
    clock.advance(2.5)
    c.check()
    assert c.status()["armed"] is True  # renewed 2.5 s ago
    clock.advance(1.0)
    c.check()
    assert c.status()["armed"] is False
    assert any("lease expired" in ev["message"].lower() for ev in c.events.list())
    assert "stop" not in bench.names()  # nothing was moving: no command sent
    with pytest.raises(ControlError):
        c.heartbeat(epoch=rt.epoch)


def test_lease_loss_during_motion_stops_and_holds():
    c, rt, bench, clock = armed(lease_ttl=3.0)
    c.jog(epoch=rt.epoch, side="left", joint=1, delta=0.1)
    assert rt.snapshot()["arms"]["left"]["mode"] == "trajectory"
    clock.advance(3.5)
    c.check()
    assert c.status()["armed"] is False
    assert bench.names().count("stop") >= 2  # both arms
    assert bench.arm_state["left"]["mode"] == "hold"
    assert any("during motion" in ev["message"] for ev in c.events.list())


def test_heartbeat_after_expiry_is_refused_and_halts_motion():
    c, rt, bench, clock = armed(lease_ttl=3.0)
    c.jog(epoch=rt.epoch, side="right", joint=2, delta=-0.1)
    clock.advance(4.0)
    with pytest.raises(ControlError) as e:
        c.heartbeat(epoch=rt.epoch)
    assert "lease" in e.value.detail.lower()
    assert wait_for(lambda: bench.names().count("stop") >= 2)
    assert c.status()["armed"] is False


def test_heartbeat_requires_arming_and_matching_epoch():
    c, rt, _, _ = make()
    with pytest.raises(ControlError):
        c.heartbeat(epoch=rt.epoch)
    c.arm(epoch=rt.epoch)
    with pytest.raises(ControlError):
        c.heartbeat(epoch="nope")
    assert c.heartbeat(epoch=rt.epoch)["armed"] is True


# ------------------------------------------------------------------ stop / reset
def test_stop_without_epoch_latches_and_reset_leaves_disarmed():
    c, rt, bench, _ = armed()
    c.jog(epoch=rt.epoch, side="left", joint=3, delta=0.2)
    r = c.stop()
    assert r["stopped"] is True and r["armed"] is False and r["sent"] is True
    assert "not a safety-rated" in r["detail"]
    stops = [x for x in bench.calls if x[0] == "stop"]
    assert {x[1] for x in stops} == {"left", "right"} and len(stops) >= 4  # immediate + after dispatch lock
    assert bench.arm_state["left"]["mode"] == "hold"
    with pytest.raises(ControlError) as e:
        c.arm(epoch=rt.epoch)
    assert "Reset" in e.value.detail
    r = c.reset()
    assert r["stopped"] is False and r["armed"] is False
    with pytest.raises(ControlError):
        c.jog(epoch=rt.epoch, side="left", joint=1, delta=0.05)
    assert c.arm(epoch=rt.epoch)["armed"] is True


def test_stop_works_disconnected_and_never_claims_estop():
    c, rt, bench, _ = make()
    rt.connected = False
    r = c.stop()
    assert r["stopped"] is True and r["sent"] is False
    assert STOP_NOTICE in r["detail"]
    assert "not a safety-rated" in STOP_NOTICE
    for ev in c.events.list():
        low = ev["message"].lower()
        assert "e-stop" not in low or "not a safety-rated e-stop" in low


def test_stop_freezes_a_moving_gripper_but_keeps_a_grasp():
    c, rt, bench, _ = armed()
    bench.grip["left"].update(position=0.03, target=-0.003, grasped=False)  # closing, nothing held yet
    bench.grip["right"].update(position=0.02, target=-0.003, grasped=True)  # holding an object
    c.stop()
    sets = [x for x in bench.calls if x[0] == "gripper.set"]
    assert [(x[1], x[2]) for x in sets] == [("left", 0.03)]
    assert bench.grip["right"]["target"] == -0.003


def test_stop_beats_a_dispatch_in_flight():
    """A jog whose send is still in flight when stop arrives must be preempted by a later stop,
    and nothing may be dispatched after the stop."""
    c, rt, bench, _ = armed(dispatch_timeout=5.0)
    bench.move_gate = threading.Event()
    result = {}

    def jog():
        try:
            result["jog"] = c.jog(epoch=rt.epoch, side="left", joint=1, delta=0.1)
        except ControlError as e:
            result["jog"] = e

    t = threading.Thread(target=jog)
    t.start()
    assert bench.move_entered.wait(2.0)
    stopper = threading.Thread(target=lambda: result.setdefault("stop", c.stop()))
    stopper.start()
    assert wait_for(lambda: "stop" in bench.names())  # first stop goes out immediately
    bench.move_gate.set()  # the in-flight send now lands
    t.join(5)
    stopper.join(5)
    names = bench.names()
    last_move = max(i for i, n in enumerate(names) if n == "move_joints")
    last_stop_left = max(i for i, x in enumerate(bench.calls) if x[0] == "stop" and x[1] == "left")
    assert last_stop_left > last_move, names
    assert bench.arm_state["left"]["mode"] == "hold"
    with pytest.raises(ControlError):
        c.jog(epoch=rt.epoch, side="left", joint=1, delta=0.1)
    assert names.count("move_joints") == 1


# ------------------------------------------------------------------ jog / home / gripper
def test_jog_starts_from_fresh_measured_state():
    c, rt, bench, _ = armed()
    bench.arm_state["left"]["q"] = [0.5, -0.2, 0.3, 0.0, 0.1, 0.0]
    r = c.jog(epoch=rt.epoch, side="left", joint=2, delta=0.05)
    assert "refresh" in bench.names()
    mv = [x for x in bench.calls if x[0] == "move_joints"][0]
    assert mv[1] == "left"
    assert np.allclose(mv[2], [0.5, -0.15, 0.3, 0.0, 0.1, 0.0])
    assert mv[3]["wait"] is False and mv[3]["duration"] >= 0.4
    assert r["motion"]["left"]["target"] == pytest.approx(mv[2])
    assert r["busy"] is True


@pytest.mark.parametrize("kw", [
    dict(side="middle", joint=1, delta=0.1),
    dict(side="left", joint=0, delta=0.1),
    dict(side="left", joint=7, delta=0.1),
    dict(side="left", joint=True, delta=0.1),
    dict(side="left", joint=1.0, delta=0.1),
    dict(side="left", joint=1, delta=0.0),
    dict(side="left", joint=1, delta=float("nan")),
    dict(side="left", joint=1, delta="0.1"),
    dict(side="left", joint=1, delta=JOG_MAX_STEP_RAD + 0.01),
])
def test_jog_validation(kw):
    c, rt, bench, _ = armed()
    with pytest.raises(ControlError) as e:
        c.jog(epoch=rt.epoch, **kw)
    assert code(e) == 400
    assert bench.motion_calls() == []


def test_one_step_per_press_while_the_arm_moves():
    c, rt, bench, _ = armed()
    c.jog(epoch=rt.epoch, side="left", joint=1, delta=0.05)
    with pytest.raises(ControlError) as e:
        c.jog(epoch=rt.epoch, side="left", joint=1, delta=0.05)
    assert "still moving" in e.value.detail
    c.jog(epoch=rt.epoch, side="right", joint=1, delta=0.05)  # other arm is free
    assert bench.names().count("move_joints") == 2


def test_home_is_explicit_and_per_side():
    c, rt, bench, clock = armed()
    c.home(epoch=rt.epoch, side="left")
    calls = [x for x in bench.calls if x[0] in ("move_joints", "gripper.set")]
    assert [(x[0], x[1]) for x in calls] == [("gripper.set", "left"), ("move_joints", "left")]
    assert calls[0][2] == HOME_GRIPPER and calls[1][2] == HOME and calls[1][3]["speed"] == 0.5
    bench.finish("left")
    clock.advance(0.5)
    c.home(epoch=rt.epoch, side="both")
    sides = [x[1] for x in bench.calls if x[0] == "move_joints"]
    assert sides == ["left", "left", "right"]
    with pytest.raises(ControlError) as e:
        c.home(epoch=rt.epoch, side="up")
    assert code(e) == 400


def test_gripper_open_close():
    c, rt, bench, _ = armed()
    c.gripper(epoch=rt.epoch, side="right", action="close")
    c.gripper(epoch=rt.epoch, side="left", action="open")
    assert [(x[0], x[1]) for x in bench.calls if x[0].startswith("gripper.") and x[0] != "gripper.set"] == [
        ("gripper.close", "right"), ("gripper.open", "left")]
    with pytest.raises(ControlError) as e:
        c.gripper(epoch=rt.epoch, side="left", action="squeeze")
    assert code(e) == 400


def test_request_id_executes_once():
    c, rt, bench, _ = armed()
    r1 = c.gripper(epoch=rt.epoch, side="left", action="open", request_id="press-1")
    r2 = c.gripper(epoch=rt.epoch, side="left", action="open", request_id="press-1")
    assert r2["duplicate"] is True and "duplicate" not in r1
    assert bench.names().count("gripper.open") == 1
    # a refused request is not retried under the same id either
    with pytest.raises(ControlError):
        c.jog(epoch="bad", side="left", joint=1, delta=0.1, request_id="press-2")
    with pytest.raises(ControlError):
        c.jog(epoch=rt.epoch, side="left", joint=1, delta=0.1, request_id="press-2")
    assert bench.names().count("move_joints") == 0


def test_client_binding_keeps_other_pages_out():
    c, rt, bench, _ = make()
    c.arm(epoch=rt.epoch, client="page-A")
    with pytest.raises(ControlError) as e:
        c.jog(epoch=rt.epoch, side="left", joint=1, delta=0.05, client="page-B")
    assert "another page" in e.value.detail
    with pytest.raises(ControlError):
        c.heartbeat(epoch=rt.epoch)  # no client id = not the arming page
    c.heartbeat(epoch=rt.epoch, client="page-A")
    c.jog(epoch=rt.epoch, side="left", joint=1, delta=0.05, client="page-A")
    c.arm(epoch=rt.epoch, client="page-B")  # explicit re-arm takes over
    with pytest.raises(ControlError):
        c.heartbeat(epoch=rt.epoch, client="page-A")


def test_disarm_stops_motion_in_progress():
    c, rt, bench, _ = armed()
    c.jog(epoch=rt.epoch, side="left", joint=1, delta=0.1)
    r = c.disarm()
    assert r["armed"] is False and r["stopped"] is False
    assert bench.names().count("stop") >= 2


def test_dispatch_timeout_is_reported_not_retried():
    c, rt, bench, _ = armed(dispatch_timeout=0.2)
    bench.move_gate = threading.Event()  # never released: the bench does not answer
    with pytest.raises(ControlError) as e:
        c.jog(epoch=rt.epoch, side="left", joint=1, delta=0.1)
    assert code(e) == 504 and "Stop" in e.value.detail
    bench.move_gate.set()
    assert bench.names().count("move_joints.begin") == 1


# ------------------------------------------------------------------ Jane tasks
def test_jane_run_needs_arming_and_a_known_available_task():
    jane = FakeJane()
    c, rt, bench, _ = make(jane=jane)
    with pytest.raises(ControlError) as e:
        c.run_jane(task="wave", epoch=rt.epoch)
    assert code(e) == 409
    c.arm(epoch=rt.epoch)
    with pytest.raises(ControlError) as e:
        c.run_jane(task="nope", epoch=rt.epoch)
    assert code(e) == 404
    with pytest.raises(ControlError) as e:
        c.run_jane(task="pour", epoch=rt.epoch)
    assert code(e) == 409 and "props missing" in e.value.detail
    assert jane.runs == []


def test_jane_without_module_is_503():
    c, rt, _, _ = armed(jane=None)
    with pytest.raises(ControlError) as e:
        c.run_jane(task="wave", epoch=rt.epoch)
    assert code(e) == 503


def test_jane_run_succeeds_through_the_guarded_bench():
    jane = FakeJane()
    c, rt, bench, _ = armed(jane=jane)
    job = c.run_jane(task="wave", epoch=rt.epoch)
    assert job["status"] == "running" and job["task"] == "wave"
    assert wait_for(lambda: c.job()["status"] != "running")
    j = c.job()
    assert j["status"] == "succeeded", j
    assert j["log"] == ["starting wave", "moved"]
    assert j["evidence"]["motion"]["motion_id"] >= 1
    mv = [x for x in bench.calls if x[0] == "move_joints"]
    assert len(mv) == 1 and mv[0][3]["wait"] is False  # wait=True became send-then-wait outside the lock
    assert isinstance(jane.bench_seen, GuardedBench)


def test_guarded_bench_surface():
    from openyam_bench.client.sync import Arm, Bench, Gripper

    jane = FakeJane()
    jane.behavior = "block"
    c, rt, bench, _ = armed(jane=jane)
    c.run_jane(task="wave", epoch=rt.epoch)
    assert jane.started.wait(2)
    g = jane.bench_seen
    assert isinstance(g, Bench) and isinstance(g.left, Arm) and isinstance(g.left.gripper, Gripper)
    with pytest.raises(AttributeError):
        g.aio
    with pytest.raises(AttributeError):
        g.left._a
    with pytest.raises(PermissionError):
        g.start_recording("/tmp/x")
    with pytest.raises(AttributeError):
        g.cameras.add("evil")
    with pytest.raises(AttributeError):
        g.sim.pause()
    g.close()
    assert bench.closed is False
    assert g.left.q == bench.arm_state["left"]["q"]
    jane.release.set()
    assert wait_for(lambda: c.job()["status"] == "succeeded")


def test_stop_cancels_a_task_and_refuses_its_later_commands():
    jane = FakeJane()
    jane.behavior = "loop_until_cancel"
    c, rt, bench, _ = armed(jane=jane)
    c.run_jane(task="wave", epoch=rt.epoch)
    assert jane.started.wait(2)
    assert wait_for(lambda: bench.names().count("move_joints") >= 3)
    with pytest.raises(ControlError):
        c.jog(epoch=rt.epoch, side="right", joint=1, delta=0.05)  # no operator jog during a task
    c.stop()
    assert wait_for(lambda: c.job()["status"] != "running")
    j = c.job()
    assert j["status"] == "cancelled", j
    assert any(isinstance(e, TaskCancelled) for e in jane.errors)
    names = bench.names()
    last_stop = max(i for i, n in enumerate(names) if n == "stop")
    assert all(n != "move_joints" for n in names[last_stop:]), names
    assert all(x[2] != [9.0] * 6 for x in bench.calls if x[0] == "move_joints")


def test_cancel_task_halts_but_stays_armed():
    jane = FakeJane()
    jane.behavior = "loop_until_cancel"
    c, rt, bench, _ = armed(jane=jane)
    c.run_jane(task="wave", epoch=rt.epoch)
    assert jane.started.wait(2)
    r = c.cancel_jane()
    assert r["job"]["cancel_requested"] is True
    assert wait_for(lambda: c.job()["status"] == "cancelled")
    st = c.status()
    assert st["armed"] is True and st["stopped"] is False
    assert "stop" in bench.names()
    assert c.cancel_jane()["detail"] == "No task is running."


def test_lease_loss_cancels_a_task():
    jane = FakeJane()
    jane.behavior = "loop_until_cancel"
    c, rt, bench, clock = armed(jane=jane, lease_ttl=3.0)
    c.run_jane(task="wave", epoch=rt.epoch)
    assert jane.started.wait(2)
    clock.advance(5.0)
    c.check()
    assert wait_for(lambda: c.job()["status"] == "cancelled")
    assert c.status()["armed"] is False
    assert "stop" in bench.names()


def test_task_errors_and_bad_results_are_failures():
    jane = FakeJane()
    c, rt, bench, _ = armed(jane=jane)
    jane.behavior = "raise"
    c.run_jane(task="wave", epoch=rt.epoch)
    assert wait_for(lambda: c.job()["status"] == "failed")
    assert "planner exploded" in c.job()["detail"]
    jane.behavior = "bad_result"
    c.run_jane(task="wave", epoch=rt.epoch)
    assert wait_for(lambda: c.job()["status"] == "failed")
    assert "invalid result" in c.job()["detail"]


def test_second_run_refused_while_one_runs():
    jane = FakeJane()
    jane.behavior = "block"
    c, rt, _, _ = armed(jane=jane)
    c.run_jane(task="wave", epoch=rt.epoch, request_id="run-1")
    assert jane.started.wait(2)
    dup = c.run_jane(task="wave", epoch=rt.epoch, request_id="run-1")
    assert dup["duplicate"] is True
    with pytest.raises(ControlError) as e:
        c.run_jane(task="wave", epoch=rt.epoch, request_id="run-2")
    assert code(e) == 409
    assert jane.runs == ["wave"]
    jane.release.set()
    assert wait_for(lambda: c.job()["status"] == "succeeded")


def test_close_cancels_and_halts():
    jane = FakeJane()
    jane.behavior = "loop_until_cancel"
    c, rt, bench, _ = armed(jane=jane)
    c.start()
    c.run_jane(task="wave", epoch=rt.epoch)
    assert jane.started.wait(2)
    c.close()
    assert wait_for(lambda: c.job()["status"] == "cancelled")
    assert c.status()["armed"] is False
    assert "stop" in bench.names()


# ------------------------------------------------------------------ against the real mock server
class _MockRuntime:
    """Minimal runtime over an in-process mock server (test only)."""

    def __init__(self, bench):
        self.b = bench

    def snapshot(self):
        st = self.b.state
        return {"connected": True, "mode": "mock", "epoch": "mock-epoch",
                "arms": {"left": st.left.to_wire(), "right": st.right.to_wire()}}

    @property
    def bench(self):
        return self.b

    def frame(self, name):
        return None


def test_jog_and_stop_on_the_mock_server():
    import openyam_bench as yam

    bench = yam.connect("mock://")
    try:
        c = Controls(_MockRuntime(bench))
        q0 = bench.refresh().left.q.copy()
        c.arm(epoch="mock-epoch")
        r = c.jog(epoch="mock-epoch", side="left", joint=1, delta=0.1)
        time.sleep(r["motion"]["left"]["duration"] + 0.3)
        q1 = bench.refresh().left.q
        assert q1[0] == pytest.approx(q0[0] + 0.1, abs=5e-3)
        assert np.allclose(q1[1:], q0[1:], atol=5e-3)
        # a long move, stopped half-way: the arm holds where it was measured
        c.heartbeat(epoch="mock-epoch")
        c.jog(epoch="mock-epoch", side="left", joint=2, delta=0.45)
        time.sleep(0.5)
        c.stop()
        time.sleep(0.2)
        held = bench.refresh().left
        assert held.mode == "hold"
        assert np.allclose(held.q_target, held.q, atol=5e-3)
        assert 0.01 < held.q[1] - q0[1] < 0.44  # stopped part-way, not at the goal
        time.sleep(0.3)
        assert np.allclose(bench.refresh().left.q, held.q, atol=2e-3)
    finally:
        bench.close()
