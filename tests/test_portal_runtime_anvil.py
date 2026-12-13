"""Runtime slice on the REAL anvil path: Runtime(mode="anvil") -> backend worker ->
doctor.load_backend(bench.json) -> AnvilWebBackend, against the hardware slice's local fake
anvil-web (FastAPI on 127.0.0.1, ``tests/test_portal_anvil_fakes.py``). No hardware, no probes
beyond loopback. Checks that the backend's freshness() report drives the runtime: stale joints,
a dead camera, a dropped robot link, and that nothing is sent to the robot on (re)connection."""

from __future__ import annotations

import json
import os
import signal
import time

import pytest

pytest.importorskip("fastapi")
pytest.importorskip("uvicorn")
doctor = pytest.importorskip("openyam_bench.doctor")
fakes = pytest.importorskip("tests.test_portal_anvil_fakes")

from openyam_bench.portal.runtime import Runtime  # noqa: E402

CAMS = {"top": "pole_cam", "wrist_l": "left_wrist_cam", "wrist_r": "right_wrist_cam"}
FAST = dict(camera_stall_s=2.0, ping_interval_s=0.25, ping_timeout_s=1.0, ping_failures=3, max_backoff_s=1.0, start_timeout_s=30.0)


def wait_for(cond, timeout: float = 20.0, what: str = ""):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        v = cond()
        if v:
            return v
        time.sleep(0.05)
    raise AssertionError(f"timed out after {timeout:.0f} s waiting for {what or cond}")


def cam(snap: dict, name: str) -> dict:
    return next(c for c in snap["cameras"] if c["name"] == name)


def all_live(rt: Runtime):
    s = rt.snapshot()
    return s if s["connected"] and all(c["live"] for c in s["cameras"]) else None


@pytest.fixture
def fake():
    f = fakes.FakeAnvilWeb().start()
    yield f
    f.stop()


@pytest.fixture
def runtime(tmp_path, fake):
    cfg = tmp_path / "bench.json"
    doctor.write_config(cfg, {"version": doctor.CONFIG_VERSION, "interface": "anvil-web", "host": "127.0.0.1",
                              "port": fake.port, "cameras": CAMS, "arms": {"left": "left", "right": "right"}})
    rt = Runtime(root=tmp_path / "root", mode="anvil", config=cfg, port=0, **FAST)
    yield rt
    rt.close()


def test_anvil_web_session_end_to_end(fake, runtime):
    rt = runtime
    rt.start(timeout=30)
    s = wait_for(lambda: all_live(rt), 30, "a live anvil-web bench")
    json.dumps(s, allow_nan=False)
    assert s["mode"] == "anvil" and rt.bench.backend == "anvil"
    assert s["health"]["interface"] == "anvil-web" and s["health"]["connected"] is True
    assert s["health"]["joints_age_s"] is not None and s["health"]["joints_age_s"] < 0.5
    assert list(s["arms"]["left"]["q"]) == pytest.approx(fake.q[0:6])
    assert all(c["age_ms"] is not None and c["age_ms"] < 1000 for c in s["cameras"])
    assert rt.jpeg("top")[:2] == b"\xff\xd8"
    wait_for(rt.sample, 5, "a full sample")
    time.sleep(0.5)
    assert fake.mutating_requests() == [] and fake.commands == []  # connecting moved nothing

    # a dead camera: the backend's own reason, at once; motion and the other cameras carry on
    fake.camera_frames["right_wrist_cam"] = "dead"
    s = wait_for(lambda: (x := rt.snapshot()) and not cam(x, "wrist_r")["live"] and x, 10, "wrist_r not live")
    assert cam(s, "wrist_r")["detail"]
    assert rt.frame("wrist_r") is None and rt.sample() is None
    wait_for(lambda: (x := rt.snapshot())["connected"] and cam(x, "top")["live"] and cam(x, "wrist_l")["live"], 10,
             "the session and the other cameras still live")
    target = [v + 0.02 for v in fake.q[0:6]]
    rt.bench.left.servo(target)
    wait_for(lambda: fake.commands and fake.commands[-1]["q_rad"][0:6] == pytest.approx(target), 5, "the servo target at Anvil")
    fake.camera_frames["right_wrist_cam"] = "live"
    wait_for(lambda: all_live(rt), 10, "wrist_r back")

    # the vendor's loop stops (same t_ns forever): joints go stale -> not connected, same session
    epoch = rt.epoch
    fake.frozen_state = True
    s = wait_for(lambda: (x := rt.snapshot()) and not x["connected"] and x, 10, "stale joints")
    assert "stale" in s["detail"] and s["arms"] == {} and s["epoch"] == epoch and rt.sample() is None
    fake.frozen_state = False
    s = wait_for(lambda: rt.snapshot()["connected"] and rt.snapshot(), 10, "fresh joints again")
    assert s["epoch"] == epoch  # no restart was needed


def test_anvil_web_link_drop_reports_and_never_replays(fake, runtime):
    rt = runtime
    rt.start(timeout=30)
    wait_for(lambda: all_live(rt), 30)
    epoch = rt.epoch
    port = fake.port
    fake.stop()
    s = wait_for(lambda: (x := rt.snapshot()) and not x["connected"] and x, 10, "the link drop")
    assert "link down" in s["detail"] or "stale" in s["detail"]
    wait_for(lambda: not any(c["live"] for c in rt.snapshot()["cameras"]), 10, "cameras not live")
    fake2 = fakes.FakeAnvilWeb().start(port=port)
    try:
        s = wait_for(lambda: all_live(rt), 30, "the bench back")
        assert s["epoch"] == epoch  # the backend reconnected underneath; the session stayed
        time.sleep(0.5)
        assert fake2.mutating_requests() == [] and fake2.commands == []  # nothing queued during the drop was replayed
    finally:
        fake2.stop()


def test_anvil_backend_crash_reconnects_without_commands(fake, runtime):
    rt = runtime
    rt.start(timeout=30)
    s0 = wait_for(lambda: all_live(rt), 30)
    pid = json.loads((rt.root / "workers.json").read_text())["backend"]
    os.kill(pid, signal.SIGKILL)
    s1 = wait_for(lambda: (x := all_live(rt)) and x["epoch"] != s0["epoch"] and x, 30, "a new session")
    assert s1["connected"]
    time.sleep(0.5)
    assert fake.mutating_requests() == [] and fake.commands == []  # a new backend never commands on its own


def _quiet_ports() -> dict[str, int]:
    """Default-port stand-ins nothing listens on: the doctor never touches a real 8026/9090 here."""
    return {"anvil-web": fakes.closed_port(), "rosbridge": fakes.closed_port()}


def _settled(fake, seconds: float = 1.0) -> tuple[int, list[float]]:
    """Commands the fake received and its joint positions, after ``seconds`` with no new command."""
    n, q = len(fake.commands), list(fake.q)
    time.sleep(seconds)
    return n, q


def test_doctor_to_anvil_web_runtime_recovers_without_replay(tmp_path):
    """The real first-connection path, end to end on loopback: the doctor probes a (fake) Anvil web app
    and writes bench.json; Runtime(mode="anvil") loads it in the backend worker (doctor.load_backend ->
    AnvilWebBackend) and goes live. Then three recoveries, none of which replays motion:
    a backend crash mid-motion (new session, the arm holds where it was), an Anvil web app restart
    (same session; a target set during the drop is never sent), and the app moving to another port
    (the doctor fixes the config, reconnect() picks it up)."""
    fake = fakes.FakeAnvilWeb().start()
    fake2 = fake3 = None
    root = tmp_path / "root"
    cfg = root / "bench.json"
    rt = Runtime(root=root, mode="anvil", config=cfg, port=0, **FAST)
    try:
        # -- doctor: read-only probe, then the config is written (fix) and nothing was sent to the robot
        r = doctor.diagnose(config=cfg, host=f"127.0.0.1:{fake.port}", fix=True, ports=_quiet_ports())  # default window
        assert r["ready"] is True and r["config_written"], [c for c in r["checks"] if c["status"] != "ok"]
        assert r["interface"] == "anvil-web" and r["port"] == fake.port and r["cameras"] == CAMS
        saved = json.loads(cfg.read_text())
        assert saved["interface"] == "anvil-web" and saved["port"] == fake.port
        assert fake.mutating_requests() == []

        # -- the runtime on that config: AnvilWebBackend inside the backend worker
        rt.start(timeout=30)
        s0 = wait_for(lambda: all_live(rt), 30, "a live bench from the doctor's config")
        assert s0["mode"] == "anvil" and rt.bench.backend == "anvil"
        assert s0["health"]["interface"] == "anvil-web" and s0["health"]["url"].endswith(f":{fake.port}")
        assert list(s0["arms"]["left"]["q"]) == pytest.approx(fake.q[0:6])
        wait_for(rt.sample, 5, "a full sample (state + all three cameras)")
        assert fake.mutating_requests() == [] and fake.commands == []  # connecting moved nothing

        # -- an explicit command reaches Anvil through the policy command path only
        target = [v + 0.05 for v in fake.q[0:6]]
        rt.bench.left.servo(target)
        wait_for(lambda: fake.commands and fake.commands[-1]["q_rad"][0:6] == pytest.approx(target), 5, "the target at Anvil")
        assert {(m, p) for m, p, _ in fake.mutating_requests()} == {("POST", "/api/v1/policy/command")}

        # -- 1: the backend worker crashes mid-motion
        goal = [v + 0.6 for v in fake.q[0:6]]
        rt.bench.left.move_joints(goal, duration=8.0, wait=False)
        wait_for(lambda: len(fake.commands) > 3 and fake.q[0] > target[0] + 0.01, 5, "the motion under way")
        old = rt.bench
        os.kill(json.loads((root / "workers.json").read_text())["backend"], signal.SIGKILL)
        s1 = wait_for(lambda: (x := all_live(rt)) and x["epoch"] != s0["epoch"] and x, 30, "a new session after the crash")
        n, q = _settled(fake)
        assert len(fake.commands) == n and fake.q == q  # the new backend never resumes the old motion
        assert fake.q[0] < goal[0] - 0.1  # it stopped part way: nothing drove it on to the goal
        assert list(rt.snapshot()["arms"]["left"]["q"]) == pytest.approx(fake.q[0:6])  # holds where it was
        assert rt.bench is not old and old.closed
        with pytest.raises(Exception):  # the old session fails fast instead of replaying
            old.left.servo(goal)
        assert {(m, p) for m, p, _ in fake.mutating_requests()} == {("POST", "/api/v1/policy/command")}

        # -- 2: the Anvil web app restarts on the same port; a target set during the drop is dropped
        port = fake.port
        fake.stop()
        s = wait_for(lambda: (x := rt.snapshot()) and not x["connected"] and x, 10, "the link drop")
        assert "link down" in s["detail"] or "stale" in s["detail"]
        wait_for(lambda: not any(c["live"] for c in rt.snapshot()["cameras"]), 10, "cameras not live")
        assert rt.frame("top") is None and rt.sample() is None
        rt.bench.left.servo([v - 0.2 for v in fake.q[0:6]])  # the operator's target while the link is down
        fake2 = fakes.FakeAnvilWeb().start(port=port)
        fake2.q = list(fake.q)  # the arms did not move while the app restarted
        s2 = wait_for(lambda: all_live(rt), 30, "the bench back after the app restart")
        assert s2["epoch"] == s1["epoch"]  # the backend reconnected underneath; same session
        _settled(fake2)
        assert fake2.commands == [] and fake2.mutating_requests() == []  # the drop-time target was never sent
        target3 = [v + 0.03 for v in fake2.q[0:6]]
        rt.bench.left.servo(target3)  # a NEW explicit command after recovery is applied
        wait_for(lambda: fake2.commands and fake2.commands[-1]["q_rad"][0:6] == pytest.approx(target3), 5, "the new target")

        # -- 3: the app now answers on another port: the doctor fixes the config, reconnect() reloads it
        fake2.stop()
        fake3 = fakes.FakeAnvilWeb().start()
        fake3.q = list(fake2.q)
        r = doctor.diagnose(config=cfg, host=f"127.0.0.1:{fake3.port}", fix=True, ports=_quiet_ports())
        assert r["config_written"] and r["cameras"] == CAMS, [c for c in r["checks"] if c["status"] != "ok"]
        assert json.loads(cfg.read_text())["port"] == fake3.port
        s3 = rt.reconnect(timeout=30)
        s3 = wait_for(lambda: (x := all_live(rt)) and x["epoch"] not in (s1["epoch"], "") and x, 30, "live on the new port")
        assert s3["health"]["url"].endswith(f":{fake3.port}")
        assert list(s3["arms"]["left"]["q"]) == pytest.approx(fake3.q[0:6])
        _settled(fake3)
        assert fake3.commands == [] and fake3.mutating_requests() == []  # target3 was not replayed either
    finally:
        rt.close()
        for f in (fake, fake2, fake3):
            if f is not None:
                f.stop()
    p = json.loads((root / "workers.json").read_text())
    assert p["backend"] is None and all(v is None for v in p["cameras"].values())
