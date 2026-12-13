"""Runtime slice: the supervised backend and camera worker PROCESSES, end to end on the mock
twin and on mock-based fake robots (``tests/test_portal_runtime_fakes.py``). No hardware, no
network beyond 127.0.0.1, every wait bounded."""

from __future__ import annotations

import json
import os
import signal
import threading
import time
from pathlib import Path

import numpy as np
import pytest

from openyam_bench.portal.runtime import Runtime
from openyam_bench.types import CameraFrame, RobotState

FAKES = "tests.test_portal_runtime_fakes:make_backend"
FAST = dict(camera_stall_s=1.5, ping_interval_s=0.25, ping_timeout_s=0.75, ping_failures=2, max_backoff_s=1.0, start_timeout_s=30.0)
GOAL = [0.3, 0.8, 0.6, -0.2, 0.2, 0.5]
CAMS = ["top", "wrist_l", "wrist_r"]


def wait_for(cond, timeout: float = 20.0, what: str = ""):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        v = cond()
        if v:
            return v
        time.sleep(0.05)
    raise AssertionError(f"timed out after {timeout:.0f} s waiting for {what or cond}")


def pids(rt: Runtime) -> dict:
    return json.loads((rt.root / "workers.json").read_text())


def cam(snap: dict, name: str) -> dict:
    return next(c for c in snap["cameras"] if c["name"] == name)


def all_live(rt: Runtime):
    s = rt.snapshot()
    return s if s["connected"] and all(c["live"] for c in s["cameras"]) else None


def reaped(pid: int) -> bool:
    """True when ``pid`` is not a zombie child of ours (gone, or reused by someone else)."""
    try:
        stat = Path(f"/proc/{pid}/stat").read_text()
    except OSError:
        return True
    fields = stat.rsplit(")", 1)[1].split()
    state, ppid = fields[0], int(fields[1])
    return not (ppid == os.getpid() or state == "Z")


def alive(pid: int) -> bool:
    try:
        return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0] != "Z"
    except OSError:
        return False


@pytest.fixture
def make(tmp_path):
    made: list[Runtime] = []

    def _make(mode: str = "mock", config: dict | None = None, **kw) -> Runtime:
        root = tmp_path / f"rt{len(made)}"
        root.mkdir()
        cfg = root / "bench.json"
        if config is not None:
            cfg.write_text(json.dumps(config))
        rt = Runtime(root=root, mode=mode, config=cfg, port=0, **{**FAST, **kw})
        made.append(rt)
        return rt

    yield _make
    for rt in made:
        rt.close()


def _handshake(port: int, headers: dict) -> int:
    from websockets.exceptions import InvalidStatus
    from websockets.sync.client import connect

    try:
        with connect(f"ws://127.0.0.1:{port}", additional_headers=headers, open_timeout=5, close_timeout=1):
            return 101
    except InvalidStatus as e:
        return e.response.status_code


def test_mock_runtime_end_to_end(make):
    events: list[str] = []
    rt = make(on_event=events.append)
    t0 = time.monotonic()
    rt.start()
    assert time.monotonic() - t0 < 30
    s = wait_for(lambda: all_live(rt), 20, "a live mock bench")
    json.dumps(s, allow_nan=False)
    assert set(s) >= {"connected", "mode", "epoch", "detail", "arms", "seq", "cameras"}
    assert s["mode"] == "mock" and len(s["epoch"]) == 16 and s["epoch"] == rt.epoch
    left = s["arms"]["left"]
    assert len(left["q"]) == 6 and all(isinstance(v, float) for v in left["q"])
    assert len(left["dq"]) == 6 and len(left["tau"]) == 6 and len(left["tcp"]) == 7
    assert {"position", "target", "grasped"} <= set(left["gripper"]) and left["mode"] == "hold"
    assert [c["name"] for c in s["cameras"]] == CAMS
    assert all(c["width"] == 640 and c["height"] == 480 and c["age_ms"] is not None for c in s["cameras"])
    seq1 = {c["name"]: c["seq"] for c in s["cameras"]}
    wait_for(lambda: all(c["seq"] > seq1[c["name"]] for c in rt.snapshot()["cameras"]), 5, "camera seq to rise")
    assert rt.snapshot()["seq"] >= s["seq"]

    assert wait_for(lambda: rt.jpeg("top"), 5)[:2] == b"\xff\xd8"
    f = wait_for(lambda: rt.frame("wrist_l"), 5)
    assert isinstance(f, CameraFrame) and f.rgb.shape == (480, 640, 3) and f.rgb.dtype == np.uint8 and f.K.shape == (3, 3)
    assert rt.frame("wrist_l") is f or rt.frame("wrist_l").t >= f.t  # decoded once per frame
    assert rt.frame("nope") is None and rt.jpeg("nope") is None
    st, frames = wait_for(rt.sample, 5, "a full sample")
    assert isinstance(st, RobotState) and sorted(frames) == CAMS
    assert all(isinstance(v, CameraFrame) for v in frames.values())

    p = pids(rt)
    assert p["mode"] == "mock" and p["portal"] == os.getpid() and isinstance(p["port"], int)
    assert isinstance(p["backend"], int) and sorted(p["cameras"]) == CAMS
    assert all(isinstance(v, int) and alive(v) for v in [p["backend"], *p["cameras"].values()])
    assert len(set([p["backend"], *p["cameras"].values()])) == 4  # four separate processes

    rt.bench.left.move_joints(GOAL, duration=0.3)
    wait_for(lambda: np.allclose(rt.snapshot()["arms"]["left"]["q"], GOAL, atol=5e-3), 5, "the arm at the goal")

    # the per-run token never leaves memory and the child pipes
    token = rt._token
    blobs = [json.dumps(rt.snapshot()), (rt.root / "workers.json").read_text(), json.dumps(rt.diagnostics()), repr(rt), *events]
    assert not any(token in b for b in blobs)
    for pid in [p["backend"], *p["cameras"].values()]:
        assert token.encode() not in Path(f"/proc/{pid}/cmdline").read_bytes()
        assert token.encode() not in Path(f"/proc/{pid}/environ").read_bytes()
    assert any("connected" in e for e in events)


def test_backend_socket_refuses_browsers_and_strangers(make):
    rt = make()
    rt.start()
    wait_for(lambda: all_live(rt), 20)
    port = pids(rt)["port"]
    assert _handshake(port, {}) == 401
    assert _handshake(port, {"Origin": "http://127.0.0.1:8787"}) == 403
    assert _handshake(port, {"Origin": "http://127.0.0.1:8787", "Authorization": f"Bearer {rt._token}"}) == 403
    assert _handshake(port, {"Authorization": "Bearer guess"}) == 401


def test_backend_crash_recovers_without_replay(make):
    events: list[str] = []
    rt = make(on_event=events.append)
    rt.start()
    s0 = wait_for(lambda: all_live(rt), 20)
    p0 = pids(rt)
    old = rt.bench
    old.left.move_joints(GOAL, duration=8.0, wait=False)  # a long motion, then the backend dies mid-way
    time.sleep(0.3)
    os.kill(p0["backend"], signal.SIGKILL)
    wait_for(lambda: not rt.snapshot()["connected"], 5, "the loss to show")
    s1 = wait_for(lambda: (x := all_live(rt)) and x["epoch"] != s0["epoch"] and x, 30, "a new session")
    p1 = pids(rt)
    assert p1["backend"] != p0["backend"]
    assert all(p1["cameras"][n] != p0["cameras"][n] for n in CAMS)  # cameras follow the new backend
    assert s1["seq"] >= s0["seq"]
    wait_for(lambda: all(reaped(pid) for pid in [p0["backend"], *p0["cameras"].values()]), 10, "old workers reaped")
    # no motion replay: for a full second the new backend holds where it started (the mock starts at home).
    # EVERY fresh sample must show it; an instant without fresh state (CPU starvation) carries no arm data.
    home = rt.bench.description.arms["left"].home
    fresh = []
    end = time.monotonic() + 1.0
    while time.monotonic() < end:
        s = rt.snapshot()
        if s["connected"]:
            fresh.append(s)
        time.sleep(0.05)
    assert len(fresh) >= 3, (rt.snapshot()["detail"], events, rt.diagnostics())
    for s2 in fresh:
        assert s2["arms"]["left"]["mode"] == "hold" and np.allclose(s2["arms"]["left"]["q"], home, atol=1e-3), s2["arms"]["left"]
    assert rt.bench is not old and old.closed
    t0 = time.monotonic()
    with pytest.raises(Exception):  # the old session fails fast, it does not hang or replay
        old.left.move_joints(GOAL, duration=0.2)
    assert time.monotonic() - t0 < 3
    assert any("stopped" in e for e in events)


def test_camera_crash_is_isolated(make):
    rt = make()
    rt.start()
    s0 = wait_for(lambda: all_live(rt), 20)
    p0 = pids(rt)
    m = rt.bench.left.move_joints(GOAL, duration=1.5, wait=False)
    os.kill(p0["cameras"]["top"], signal.SIGKILL)
    before = {c["name"]: c["seq"] for c in rt.snapshot()["cameras"]}
    mid = wait_for(lambda: (x := rt.snapshot()) and cam(x, "wrist_l")["seq"] > before["wrist_l"]
                   and cam(x, "wrist_r")["seq"] > before["wrist_r"] and x, 5, "the other cameras to keep streaming")
    assert mid["epoch"] == s0["epoch"] and pids(rt)["backend"] == p0["backend"]
    r = m.wait(timeout=10)  # the motion finished regardless
    assert r["duration"] == pytest.approx(1.5)
    wait_for(lambda: pids(rt)["cameras"]["top"] not in (None, p0["cameras"]["top"]), 15, "a new top worker")
    s1 = wait_for(lambda: all_live(rt), 15)
    assert s1["epoch"] == s0["epoch"] and pids(rt)["backend"] == p0["backend"]
    assert cam(s1, "top")["seq"] > cam(s0, "top")["seq"]  # seq never goes back across workers
    wait_for(lambda: reaped(p0["cameras"]["top"]), 5)


def test_hung_camera_worker_is_replaced(make):
    rt = make()
    rt.start()
    s0 = wait_for(lambda: all_live(rt), 20)
    p0 = pids(rt)
    os.kill(p0["cameras"]["wrist_r"], signal.SIGSTOP)
    t0 = time.monotonic()
    try:
        wait_for(lambda: pids(rt)["cameras"]["wrist_r"] not in (None, p0["cameras"]["wrist_r"]), 15, "the hung worker replaced")
    finally:
        if not reaped(p0["cameras"]["wrist_r"]):
            os.kill(p0["cameras"]["wrist_r"], signal.SIGCONT)
    assert time.monotonic() - t0 < FAST["camera_stall_s"] + 6
    wait_for(lambda: reaped(p0["cameras"]["wrist_r"]), 5)
    s1 = wait_for(lambda: all_live(rt), 15)
    assert s1["epoch"] == s0["epoch"] and pids(rt)["backend"] == p0["backend"]
    assert pids(rt)["cameras"]["top"] == p0["cameras"]["top"]


def test_hung_backend_is_replaced(make):
    rt = make()
    rt.start()
    s0 = wait_for(lambda: all_live(rt), 20)
    p0 = pids(rt)
    os.kill(p0["backend"], signal.SIGSTOP)
    try:
        wait_for(lambda: not rt.snapshot()["connected"], 5, "stale state to show")
        s1 = wait_for(lambda: (x := all_live(rt)) and x["epoch"] != s0["epoch"] and x, 30, "a new session")
    finally:
        if not reaped(p0["backend"]):
            os.kill(p0["backend"], signal.SIGCONT)
    assert pids(rt)["backend"] != p0["backend"] and s1["connected"]
    wait_for(lambda: reaped(p0["backend"]), 5)


def test_silent_camera_never_blocks_controls(make):
    rt = make(mode="anvil", config={"real": True, "silent": ["top"], "block_s": 30}, backend_factory=FAKES)
    rt.start()
    s = wait_for(lambda: (x := rt.snapshot())["connected"] and cam(x, "wrist_l")["live"] and cam(x, "wrist_r")["live"] and x, 20)
    top = cam(s, "top")
    assert top["live"] is False and top["age_ms"] is None and top["seq"] == 0
    assert s["health"]["connected"] is True and s["health"]["state_age_s"] == 0.01  # the backend's own report
    assert s["health"]["cameras"]["top"]["error"] == "no image on /cam_top"
    assert "no frame" in top["detail"] and "/cam_top" in top["detail"]  # the backend's reason, verbatim
    assert rt.frame("top") is None and rt.jpeg("top") is None and rt.sample() is None  # never stale filler
    assert rt.frame("wrist_l") is not None
    t0 = time.monotonic()
    rt.bench.left.move_joints(GOAL, duration=0.3)
    rt.bench.right.gripper.close(wait=False)
    assert time.monotonic() - t0 < 3.0  # a 0.3 s move; the silent camera blocks for 30 s per read
    # the silent camera's worker is alive and heartbeating: no restart churn
    p = pids(rt)
    time.sleep(FAST["camera_stall_s"] * 2)
    s2 = rt.snapshot()
    assert pids(rt)["cameras"]["top"] == p["cameras"]["top"] and s2["epoch"] == s["epoch"]
    assert "no frame" in cam(s2, "top")["detail"]


def test_backend_camera_report_and_faults(make):
    """The backend's freshness report is authoritative: a camera it calls stale is not live even
    while its frames keep flowing, and robot faults reach the detail line."""
    rt = make(mode="anvil", backend_factory=FAKES,
              config={"real": True, "camera_report": {"wrist_r": {"age_s": 5.0, "error": "USB reset"},
                                                      "wrist_l": {"age_s": 0.02, "error": "decode failed"}},
                      "faults": ["left joint3: overheated"]})
    rt.start()
    s = wait_for(lambda: (x := rt.snapshot())["connected"] and cam(x, "top")["live"] and all(c["seq"] > 0 for c in x["cameras"]) and x, 20)
    wl = cam(s, "wrist_l")  # recent frames, but the backend reports an error now: not live
    assert wl["live"] is False and wl["detail"] == "camera error: decode failed" and rt.jpeg("wrist_l") is None
    wr = cam(s, "wrist_r")
    assert wr["live"] is False and wr["seq"] > 0  # frames arrive, the report still says stale
    assert "stale" in wr["detail"] and "5.0 s" in wr["detail"] and "USB reset" in wr["detail"]
    assert rt.frame("wrist_r") is None and rt.jpeg("wrist_r") is None and rt.sample() is None
    assert rt.frame("top") is not None
    assert "robot faults: left joint3: overheated" in s["detail"]

    (rt.root / "bench.json").write_text(json.dumps({"real": True}))  # camera recovered, faults cleared
    rt.reconnect()
    s = wait_for(lambda: all_live(rt), 20)
    assert "faults" not in s["detail"]
    wait_for(rt.sample, 5, "a full sample")


def test_dead_worker_or_session_invalidates_frames_at_once(make):
    """Frames die with the process that delivered them or with the session, without waiting for
    them to age out (staleness bounds set far longer than the checks)."""
    rt = make(camera_stale_s=30.0, state_stale_s=30.0)
    rt.start()
    wait_for(lambda: all_live(rt), 20)
    wait_for(rt.sample, 5, "a full sample")
    p0 = pids(rt)
    os.kill(p0["cameras"]["top"], signal.SIGKILL)
    t0 = time.monotonic()
    wait_for(lambda: rt.frame("top") is None and rt.jpeg("top") is None, 2, "the dead camera's frame to be dropped")
    assert time.monotonic() - t0 < 1.0
    assert rt.sample() is None and not cam(rt.snapshot(), "top")["live"]
    assert rt.frame("wrist_l") is not None and rt.jpeg("wrist_r") is not None  # the others are untouched
    wait_for(lambda: all_live(rt), 15, "the camera back")

    epoch = rt.epoch
    os.kill(pids(rt)["backend"], signal.SIGKILL)
    t0 = time.monotonic()
    wait_for(lambda: all(rt.frame(n) is None and rt.jpeg(n) is None for n in CAMS) and not rt.snapshot()["connected"], 2,
             "the closed session's frames and state to be dropped")
    assert time.monotonic() - t0 < 1.0
    assert rt.sample() is None and rt.snapshot()["arms"] == {}
    wait_for(lambda: (x := all_live(rt)) and x["epoch"] != epoch, 30, "a new session")


def test_stale_joint_data_is_not_connected(make):
    rt = make(mode="anvil", config={"real": True, "joints_age_s": 2.0}, backend_factory=FAKES)
    rt.start()
    s = wait_for(lambda: (x := rt.snapshot())["epoch"] and "stale" in x["detail"] and x, 20, "stale joints reported")
    assert s["connected"] is False and s["arms"] == {} and rt.sample() is None
    (rt.root / "bench.json").write_text(json.dumps({"real": True, "joints_age_s": None}))
    s = rt.reconnect()
    s = wait_for(lambda: (x := rt.snapshot())["epoch"] and "no joint data" in x["detail"] and x, 20)
    assert s["connected"] is False
    (rt.root / "bench.json").write_text(json.dumps({"real": True}))
    s = rt.reconnect()
    assert wait_for(lambda: rt.snapshot()["connected"], 10)


def test_reconnect_reloads_config(make):
    rt = make(mode="anvil", config={"fail": "robot unreachable at 10.9.9.9"}, backend_factory=FAKES)
    t0 = time.monotonic()
    rt.start(timeout=20)
    assert time.monotonic() - t0 < 20
    s = rt.snapshot()
    assert not s["connected"] and s["epoch"] == "" and s["arms"] == {} and rt.bench is None
    assert "robot unreachable at 10.9.9.9" in s["detail"] and rt._token not in s["detail"]
    assert all(not c["live"] for c in s["cameras"]) and all(v is None for v in pids(rt)["cameras"].values())
    json.dumps(s, allow_nan=False)
    # it keeps retrying with backoff while the robot is away, reaping each attempt
    first = pids(rt)["backend"]
    time.sleep(2.5)
    assert not rt.snapshot()["connected"]

    (rt.root / "bench.json").write_text(json.dumps({"real": True}))  # the doctor fixed the config
    s1 = rt.reconnect(timeout=20)
    assert s1["connected"] and s1["epoch"]
    b1 = pids(rt)["backend"]
    assert first is None or reaped(first)
    s2 = rt.reconnect(timeout=20)
    assert s2["connected"] and s2["epoch"] != s1["epoch"] and pids(rt)["backend"] != b1
    wait_for(lambda: reaped(b1), 5)
    assert wait_for(lambda: all_live(rt), 15)


def test_startup_deadline_kills_and_retries(make):
    rt = make(backend_factory="tests.test_portal_runtime_fakes:sleepy_backend", start_timeout_s=1.5)
    rt.start(timeout=0)
    first = wait_for(lambda: pids(rt)["backend"], 10, "a backend pid")
    wait_for(lambda: "did not come up" in rt.snapshot()["detail"], 10, "the deadline to fire")
    wait_for(lambda: pids(rt)["backend"] not in (None, first), 10, "a retry")
    wait_for(lambda: reaped(first), 5)


def test_restarts_leak_no_threads_or_fds(make):
    rt = make()
    rt.start()
    wait_for(lambda: all_live(rt), 20)
    time.sleep(0.5)
    threads0 = threading.active_count()
    fds0 = len(os.listdir("/proc/self/fd"))
    for _ in range(3):
        epoch = rt.epoch
        os.kill(pids(rt)["backend"], signal.SIGKILL)
        wait_for(lambda: (x := all_live(rt)) and x["epoch"] != epoch, 30, "recovery")
    time.sleep(0.5)
    assert threading.active_count() <= threads0 + 2
    assert len(os.listdir("/proc/self/fd")) <= fds0 + 4


def test_close_is_bounded_and_leaves_nothing(make):
    rt = make()
    rt.start()
    wait_for(lambda: all_live(rt), 20)
    p = pids(rt)
    t0 = time.monotonic()
    rt.close()
    assert time.monotonic() - t0 < 10
    for pid in [p["backend"], *p["cameras"].values()]:
        assert reaped(pid) and not alive(pid)
    q = pids(rt)
    assert q["backend"] is None and all(v is None for v in q["cameras"].values())
    rt.close()  # idempotent
    with pytest.raises(RuntimeError):
        rt.start()
    s = rt.snapshot()
    assert not s["connected"] and rt.bench is None and rt.frame("top") is None


_PORTAL_SCRIPT = """
import sys, time
from pathlib import Path
from openyam_bench.portal.runtime import Runtime
root = Path(sys.argv[1])
rt = Runtime(root=root, mode="mock", config=root / "bench.json", port=0)
rt.start()
print("started", flush=True)
time.sleep(600)
"""


def test_killed_portal_leaves_no_orphans(tmp_path):
    """SIGKILL the portal process itself: every worker notices (parent-death signal, stdin EOF) and exits."""
    import subprocess
    import sys

    root = tmp_path / "portal"
    root.mkdir()
    env = {**os.environ, "PYTHONPATH": str(Path(__file__).resolve().parents[1])}
    proc = subprocess.Popen([sys.executable, "-c", _PORTAL_SCRIPT, str(root)], stdin=subprocess.DEVNULL,
                            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, env=env)
    try:
        def all_pids():
            try:
                p = json.loads((root / "workers.json").read_text())
            except (OSError, ValueError):
                return None
            got = [p["backend"], *p["cameras"].values()]
            return got if all(got) else None

        workers = wait_for(all_pids, 30, "the portal's workers")
        assert all(alive(pid) for pid in workers)
    finally:
        proc.kill()
        proc.wait(10)
        proc.stdout.close()
    wait_for(lambda: not any(alive(pid) for pid in workers), 15, "orphaned workers to exit")


def _spawn_worker(argv: list[str], cfg: dict):
    """A worker process the way the runtime starts one (config line on stdin, stdin kept open)."""
    import subprocess

    env = {**os.environ, "PYTHONPATH": str(Path(__file__).resolve().parents[1])}
    proc = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, env=env,
                            start_new_session=True)
    proc.stdin.write((json.dumps(cfg) + "\n").encode())
    proc.stdin.flush()
    return proc


def _next_message(proc, want: tuple[str, ...], timeout: float = 30.0) -> dict:
    import select

    from openyam_bench.portal import workers as W

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        ready, _, _ = select.select([proc.stdout], [], [], max(0.0, deadline - time.monotonic()))
        if not ready:
            break
        msg = W.read_message(proc.stdout)
        assert msg is not None, "the worker ended before saying anything"
        if msg.get("type") in want:
            return msg
    raise AssertionError(f"no {want} message within {timeout:.0f} s")


def _finish(proc, bound: float) -> float:
    """Seconds until ``proc`` exits; kills it and fails past ``bound`` (a hung stop)."""
    import subprocess

    t0 = time.monotonic()
    try:
        proc.wait(bound)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(5)
        raise AssertionError(f"process {proc.pid} still running {bound:.0f} s after it was asked to stop") from None
    finally:
        try:
            proc.stdin.close()
        except OSError:
            pass
    return time.monotonic() - t0


def _ask_to_stop(proc, how: str) -> None:
    if how == "sigterm":  # twice back to back: a dying multi-threaded portal sends one per exiting thread
        os.kill(proc.pid, signal.SIGTERM)
        os.kill(proc.pid, signal.SIGTERM)
    else:
        proc.stdin.close()  # what the parent's death (or Runtime stop) looks like on the pipe


_LIFELINE_SCRIPT = """
import os, sys, threading, time
from openyam_bench.portal import workers as W
held = sys.argv[1] == "held"
lock = threading.Lock()
done = threading.Event()
where = []
def stop():
    where.append(threading.current_thread() is threading.main_thread())
    lock.acquire()
    done.set()
lf = W._Lifeline(os.getppid(), grace_s=0.5).install()
lf.arm(stop)
if held:
    lock.acquire()  # the main thread holds a lock the stop needs (as inside Event.set() when a signal lands)
    print("ready", flush=True)
    time.sleep(60)
else:
    print("ready", flush=True)
    done.wait(60)
    print("stopped", "on-main" if where[0] else "off-main", lf.reason, flush=True)
"""


def _lifeline_proc(mode: str):
    import select
    import subprocess
    import sys

    env = {**os.environ, "PYTHONPATH": str(Path(__file__).resolve().parents[1])}
    proc = subprocess.Popen([sys.executable, "-c", _LIFELINE_SCRIPT, mode], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                            stderr=subprocess.DEVNULL, env=env, start_new_session=True)
    ready, _, _ = select.select([proc.stdout], [], [], 30)
    assert ready and proc.stdout.readline() == b"ready\n"
    return proc


@pytest.mark.parametrize("how", ["sigterm", "stdin"])
def test_lifeline_stop_runs_off_the_main_thread(how):
    """The stop request never runs inside a signal handler: it runs on another thread, so it works
    whatever the main thread holds, and repeated signals change nothing."""
    import select

    proc = _lifeline_proc("free")
    _ask_to_stop(proc, how)
    ready, _, _ = select.select([proc.stdout], [], [], 10)
    out = proc.stdout.readline().decode() if ready else ""
    assert _finish(proc, 10.0) < 10.0
    proc.stdout.close()
    assert proc.returncode == 0, out
    assert out.startswith("stopped off-main") and ("SIGTERM" in out if how == "sigterm" else "stdin" in out)


@pytest.mark.parametrize("how", ["sigterm", "stdin"])
def test_lifeline_exit_is_bounded_when_the_stop_blocks(how):
    """Regression (killed-portal orphans): the main thread held the lock the stop needed, a nested
    SIGTERM handler waited for it forever and so did the stdin watcher before its forced exit. Now
    a stop that blocks still ends the process: forced exit (code 5) after the grace."""
    from openyam_bench.portal import workers as W

    proc = _lifeline_proc("held")
    t0 = time.monotonic()
    _ask_to_stop(proc, how)
    assert _finish(proc, 10.0) < 10.0
    proc.stdout.close()
    assert proc.returncode == W.EXIT_FORCED
    assert time.monotonic() - t0 >= 0.5  # the stop got its grace first


@pytest.mark.parametrize("how", ["sigterm", "stdin"])
def test_workers_stop_gracefully(tmp_path, how):
    """Real backend and camera workers end cleanly (exit 0, not the forced exit) on a SIGTERM pair
    or on stdin EOF, well within their grace."""
    import sys

    base = {"config": str(tmp_path / "bench.json"), "token": f"stop-{how}", "parent": os.getpid()}
    argv = [sys.executable, "-m", "openyam_bench.portal.workers"]
    backend = _spawn_worker([*argv, "backend"], {**base, "mode": "mock", "port": 0})
    camera = None
    drains: list[threading.Thread] = []
    try:
        port = int(_next_message(backend, ("ready",))["port"])
        camera = _spawn_worker([*argv, "camera"], {**base, "name": "top", "url": f"ws://127.0.0.1:{port}", "hz": 15.0})
        _next_message(camera, ("frame",))
        for p in (camera, backend):  # keep reading, as the runtime does: a full pipe would stall the worker
            th = threading.Thread(target=lambda p=p: [None for _ in iter(lambda: p.stdout.read(65536), b"")], daemon=True)
            th.start()
            drains.append(th)
        for p in (camera, backend):
            _ask_to_stop(p, how)
            assert _finish(p, 10.0) < 10.0
            assert p.returncode == 0, "camera" if p is camera else "backend"
    finally:
        for p in (camera, backend):
            if p is not None and p.poll() is None:
                p.kill()
                p.wait(5)
        for th in drains:
            th.join(5)  # EOF once the process is gone
        for p in (camera, backend):
            if p is not None:
                p.stdout.close()


def test_mujoco_twin_through_the_runtime(make):
    """The worker instantiates the twin directly; its own render thread feeds the camera workers."""
    pytest.importorskip("mujoco")
    try:
        import openyam_bench.server.mujoco  # noqa: F401
    except ImportError as e:
        pytest.skip(f"MuJoCo twin not importable: {e}")
    rt = make(mode="mujoco", start_timeout_s=90.0)
    rt.start(timeout=90)
    s = wait_for(lambda: all_live(rt), 90, "a live MuJoCo bench")
    assert s["mode"] == "mujoco" and rt.bench.backend == "mujoco"
    t0 = time.monotonic()
    rt.bench.left.move_joints(GOAL, duration=0.4)
    assert time.monotonic() - t0 < 5
    st, frames = wait_for(rt.sample, 10, "a full sample")
    assert sorted(frames) == CAMS and all(f.rgb.ndim == 3 for f in frames.values())


def test_rejects_unknown_mode(tmp_path):
    with pytest.raises(ValueError):
        Runtime(root=tmp_path, mode="isaac", config=tmp_path / "bench.json", port=0)
