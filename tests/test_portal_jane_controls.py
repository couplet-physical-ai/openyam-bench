"""Jane through the portal's real controls layer (openyam_bench.portal.controls): the GuardedBench the worker hands
to ``jane.run``, the explicit Arm, the lease heartbeat and the operator stop. The runtime here is a small stand-in
around an in-process mock bench (the runtime module is another owner's); everything Jane touches is real."""

from __future__ import annotations

import threading
import time

import numpy as np
import pytest

import openyam_bench as yam
from openyam_bench import jane
from openyam_bench.jane import champion as C

controls_mod = pytest.importorskip("openyam_bench.portal.controls")
CHAMP, WHY = C.status()
pytestmark = pytest.mark.skipif(CHAMP is None, reason=f"Jane payload not installed here: {WHY}")


class _Runtime:
    """Stand-in for the portal runtime: snapshot / bench / frame over one mock bench."""

    def __init__(self):
        self.b = yam.connect("mock://")
        self.b.home()
        time.sleep(0.3)

    def snapshot(self) -> dict:
        st = self.b.state
        return {"connected": True, "mode": "mock", "epoch": "e1", "detail": "",
                "arms": {"left": st.left.to_wire(), "right": st.right.to_wire()}, "seq": 1, "cameras": []}

    @property
    def bench(self):
        return self.b

    def frame(self, name: str):
        return self.b.cameras[name].read()


@pytest.fixture
def rig():
    rt = _Runtime()
    c = controls_mod.Controls(rt, jane=jane)
    c.start()
    stop_beat = threading.Event()

    def beat():
        while not stop_beat.wait(0.5):
            try:
                c.heartbeat(epoch="e1", client="qa")
            except Exception:  # noqa: BLE001 - disarmed after a stop: nothing to renew
                pass

    th = threading.Thread(target=beat, daemon=True)
    th.start()
    yield rt, c
    stop_beat.set()
    c.close()
    rt.b.close()


def _wait_job(c, timeout=40.0) -> dict:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        j = c.job()
        if j and j["status"] != "running":
            return j
        time.sleep(0.1)
    raise AssertionError(f"job still running: {c.job()}")


def test_reach_left_runs_through_the_guarded_bench(rig):
    rt, c = rig
    c.arm(epoch="e1", client="qa")
    q0 = rt.b.refresh().left.q.copy()
    c.run_jane(task="reach-left", epoch="e1", client="qa")
    j = _wait_job(c)
    assert j["status"] == "succeeded", j
    ev = j.get("evidence") or {}
    assert ev["champion"]["files_sha"] in ("493ea8b6", None) and len(ev["motion"]["moves"]) == 2
    assert all(m["tcp_error_m"] < 0.015 for m in ev["motion"]["moves"])
    assert np.allclose(rt.b.refresh().left.q, q0, atol=2e-3)
    assert any("champion" in line for line in j["log"])


def test_operator_stop_cancels_the_job_and_holds(rig):
    rt, c = rig
    c.arm(epoch="e1", client="qa")
    c.run_jane(task="reach-left", epoch="e1", client="qa")
    time.sleep(1.5)
    c.stop()
    j = _wait_job(c)
    assert j["status"] == "cancelled", j
    st = rt.b.refresh()
    assert st.left.mode == "hold" and st.left.motion_id is None
    q1 = st.left.q.copy()
    time.sleep(0.5)
    assert np.allclose(rt.b.refresh().left.q, q1, atol=1e-3)
