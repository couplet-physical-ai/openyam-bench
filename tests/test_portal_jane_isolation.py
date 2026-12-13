"""Jane's champion library in its own process (openyam_bench.jane.isolate): the portal process never loads it, so its
CPU work cannot stall the controls; the child answers exactly what the in-process library answers; it sees no secret,
no robot and no other file descriptor; it is cleaned up on every exit path; and a lost child stops the job.

TEST DOUBLES here: a small fake child (``FAKE_CHILD``) that speaks the wire but holds no library, used only for the
failure paths a real library cannot be made to take on demand (slow start, crash, hang, garbage, a raised error).
Everything else runs the real pinned champion, on the mock bench through the SDK over loopback, and once through the
real portal service on a loopback port.
"""

from __future__ import annotations

import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np
import pytest

import openyam_bench as yam
from openyam_bench import jane
from openyam_bench.jane import champion as C
from openyam_bench.jane import isolate as I
from openyam_bench.jane import routines as R
from openyam_bench.jane.supervisor import Cancelled, LibraryLost, Shift, Sup

ROOT = Path(__file__).resolve().parents[1]
CHECK, WHY = C.check()
needs_payload = pytest.mark.skipif(CHECK is None, reason=f"Jane payload not installed here: {WHY}")
SECRETS = {"JANE_LLM_API_KEY": "gw-secret-for-test", "LLM_API_KEY": "llm-secret-for-test",
           "ANTHROPIC_API_KEY": "anthropic-secret-for-test", "AWS_SECRET_ACCESS_KEY": "aws-secret-for-test",
           "GH_TOKEN": "gh-secret-for-test", "OPENYAM_PORTAL_OPERATOR_KEY": "operator-secret-for-test"}
ENV = {**os.environ, "TMPDIR": os.environ.get("TMPDIR", "/tmp"), "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1"}

FAKE_CHILD = r'''
import argparse, os, signal, socket, sys, time
import numpy as np
from openyam_bench.jane import isolate as I
ap = argparse.ArgumentParser()
ap.add_argument("mode")
ap.add_argument("--fd", type=int, required=True)
ap.add_argument("--parent", type=int, required=True)
ap.add_argument("--root")
a = ap.parse_args()
I._parent_watch(a.parent)   # what the real child does first
sock = socket.socket(fileno=a.fd)
head, _ = I._recv(sock)
if a.mode == "slow-init":
    end, x = time.monotonic() + 2.0, 0
    while time.monotonic() < end:   # pure Python: holds THIS process's interpreter lock for 2 s
        x += 1
if a.mode == "init-fails":
    I._reply(sock, {"ok": False, "unavailable": "jane_lib does not load here: test double"})
    sys.exit(3)
I._reply(sock, {"ok": True, "ready": {"version": "fake", "build": "fake-child", "info": {}, "pid": os.getpid()}})
if a.mode == "busy":   # never reads the socket again: only the parent-death signal can end it
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    while True:
        pass
while True:
    try:
        head, frames = I._recv(sock)
    except (EOFError, OSError):
        sys.exit(0)
    op = head.get("op")
    if op == "bye":
        sys.exit(0)
    if a.mode == "crash":
        print("fake child: crashing on purpose", file=sys.stderr, flush=True)
        os._exit(3)
    if a.mode == "hang":
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        time.sleep(600)
    if a.mode == "garbage":
        sock.sendall(b"NOPE\x00\x00\x00\x04null")
        time.sleep(600)
    if a.mode == "frames":
        I._send(sock, {"ok": True, "value": None}, {"x": np.zeros((2, 2, 3), np.uint8)})
        continue
    if a.mode == "raise":
        I._reply(sock, {"ok": False, "error": "ValueError: the library raised (test double)"})
        continue
    I._reply(sock, {"ok": True, "value": {"op": op, "args": head.get("args"),
                                          "frames": {k: [list(v.shape), int(v.sum())] for k, v in frames.items()},
                                          "env": sorted(os.environ)}})
'''


@pytest.fixture(scope="module")
def fake(tmp_path_factory) -> list[str]:
    p = tmp_path_factory.mktemp("jane-iso") / "fake_child.py"
    p.write_text(FAKE_CHILD)
    return [sys.executable, str(p)]


@pytest.fixture(scope="module")
def bench():
    b = yam.connect("mock://")
    b.home()
    time.sleep(0.3)
    yield b
    b.close()


def _alive(pid: int) -> bool:
    try:
        st = Path(f"/proc/{pid}/stat").read_text()
    except OSError:
        return False
    return st.rsplit(")", 1)[1].split()[0] != "Z"


def _wait_gone(pid: int, timeout: float = 8.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if not _alive(pid):
            return True
        time.sleep(0.05)
    return False


def _kill_if_alive(pid: int, needle: str) -> None:
    """Test cleanup only: SIGKILL a pid we started, after checking its command line."""
    try:
        if needle in Path(f"/proc/{pid}/cmdline").read_bytes().decode(errors="replace"):
            os.kill(pid, signal.SIGKILL)
    except OSError:
        pass


def _fd_kinds(pid: int) -> list[str]:
    out = []
    for fd in Path(f"/proc/{pid}/fd").iterdir():
        try:
            out.append(os.readlink(fd))
        except OSError:
            pass
    return out


def _ours() -> list[int]:
    """Library processes this test process started, but the spare waiting for the next job."""
    spare = I.spare_pid()
    return [p for p in I.live_pids() if p != spare]


def _fake_check(tmp_path: Path) -> dict:
    return {"root": str(tmp_path), "manifest": {"champion": {"files_sha": "fake0000", "package": "jhlib_fake0000"}},
            "library": {"files_sha": "fake0000"}, "extension": {"sha256": "0" * 64}}


class _Ticker:
    """A 5 ms ticker thread: the longest gap is how long this process's interpreter lock was unavailable (plus
    whatever the OS scheduler adds on a loaded machine)."""

    def __init__(self):
        self.gaps: list[tuple[float, float]] = []
        self.stop = threading.Event()
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def _run(self):
        last = time.perf_counter()
        while not self.stop.is_set():
            time.sleep(0.005)
            now = time.perf_counter()
            self.gaps.append((now - last, now))
            last = now

    def worst(self, t0: float, t1: float) -> float:
        return max([g for g, at in self.gaps if t0 <= at <= t1 + 0.05] or [0.0])


# ---------------------------------------------------------------------------------------------------- the wire
def test_wire_carries_json_and_frames_and_checks_bounds():
    a, b = socket.socketpair()
    try:
        top = np.random.default_rng(1).integers(0, 255, (48, 64, 3), dtype=np.uint8)
        frames = {"top": top, "wrist_l": np.zeros((4, 5, 3), np.uint8)}
        I._send(a, {"op": "monitor", "args": [{"x": float("nan"), "y": np.float32(0.5)}, "stage"]}, frames)
        head, got = I._recv(b, time.monotonic() + 5)
        assert head["op"] == "monitor" and head["args"][1] == "stage" and head["args"][0]["y"] == 0.5
        assert np.isnan(head["args"][0]["x"])
        assert list(got) == ["top", "wrist_l"] and np.array_equal(got["top"], top) and got["top"].flags.writeable
        # a callable never crosses: it becomes a marker, and comes back as a stand-in that refuses to run
        I._send(a, {"ok": True, "value": {"action": "REGRASP", "run": lambda: None}})
        head, _ = I._recv(b, time.monotonic() + 5, frames_ok=False)
        code = I._unmark(head["value"])["run"]
        assert isinstance(code, I.RemoteCode) and callable(code)
        with pytest.raises(I.RemoteError):
            code()
        # a reply with image data, a bad magic and an oversized header are refused before anything is allocated
        I._send(a, {"ok": True}, {"x": np.zeros((2, 2, 3), np.uint8)})
        with pytest.raises(ValueError, match="unexpected image"):
            I._recv(b, time.monotonic() + 5, frames_ok=False)
        b.recv(1 << 16)
        a.sendall(I._HEAD.pack(b"EVIL", 10))
        with pytest.raises(ValueError):
            I._recv(b, time.monotonic() + 5)
        a.sendall(I._HEAD.pack(I.MAGIC, I.MAX_HEADER + 1))
        with pytest.raises(ValueError):
            I._recv(b, time.monotonic() + 5)
        for bad in ([{"name": "x", "shape": [1 << 20, 1 << 20, 3]}], [{"name": "x", "shape": [2, 2, 9]}],
                    [{"name": "x", "shape": [2, 2]}], [{"name": 3, "shape": [2, 2, 3]}], "x"):
            with pytest.raises(ValueError):
                I._check_frames(bad)
        with pytest.raises(I.RemoteError):   # only HxWxC uint8 images are sent
            I._frame_parts({"top": np.zeros((4, 4, 3), np.float32)})
        with pytest.raises(TimeoutError):
            I._recv(b, time.monotonic() + 0.2)
    finally:
        a.close()
        b.close()


def test_child_environment_is_an_allowlist(monkeypatch):
    for k, v in SECRETS.items():
        monkeypatch.setenv(k, v)
    monkeypatch.setenv("JL_CHECKER_THREADS", "2")
    monkeypatch.setenv("MY_PASSWORD_FILE", "x")
    env = I.child_env()
    assert not set(SECRETS) & set(env) and "MY_PASSWORD_FILE" not in env
    assert env["JL_CHECKER_THREADS"] == "2" and env["PYTHONPATH"].split(os.pathsep)[0] == str(ROOT)
    assert set(env) <= set(I.ENV_ALLOW) | {"PYTHONPATH", "PYTHONNOUSERSITE"}
    assert not any(v in json.dumps(env) for v in SECRETS.values())


# ---------------------------------------------------------------------------------------------------- the real child
@needs_payload
def test_child_has_no_secret_no_robot_and_no_inherited_descriptor(bench, monkeypatch):
    """A real library process, started while this process holds a live robot connection and a listening socket."""
    for k, v in SECRETS.items():
        monkeypatch.setenv(k, v)
    srv = socket.create_server(("127.0.0.1", 0))
    I.discard_spare()   # this job's process is started now, while this process holds the secrets and the sockets
    champ = I.IsolatedChampion(CHECK)
    try:
        lib = champ.make(Sup("reach-left", R.BenchRoutine(bench, "t/1"), {"library": champ.module, "l2": "off"}))
        assert lib.warm is False and I.spare_pid() not in (None, lib.pid)   # the next job's spare is on its way
        for pid in (lib.pid, I.spare_pid()):
            env = Path(f"/proc/{pid}/environ").read_bytes().decode(errors="replace")
            assert not any(k in env or v in env for k, v in SECRETS.items())
            fds = _fd_kinds(pid)
            assert sum(x.startswith("socket:") for x in fds) == 1, fds   # its end of the pair: no robot, no listener
        maps = Path(f"/proc/{lib.pid}/maps").read_text()
        assert CHECK["extension"]["path"] in maps    # the pinned extension, loaded in the child
        assert lib.ready["files_sha"] in ("493ea8b6", None) and lib.ready["info"]["extension"]["sha256"] == \
            CHECK["extension"]["sha256"]
    finally:
        champ.close()
        srv.close()
    assert lib.child.returncode == 0 and lib.pid not in I.live_pids()


@needs_payload
def test_isolated_answers_equal_the_in_process_library(bench):
    """No shortcut: the child's hand checker, hold and decisions answer bit for bit what jane_lib answers in process
    (this test process loads it only as the reference)."""
    champ_in, why = C.status()
    assert champ_in is not None, why
    rng = np.random.default_rng(7)
    live = {n: bench.cameras[n].read().rgb for n in ("top", "wrist_l", "wrist_r")}
    noisy = {**live, "top": rng.integers(0, 255, live["top"].shape, dtype=np.uint8)}
    skin = {**live, "top": np.full_like(live["top"], (205, 150, 125))}
    sensors = {"left_gripper_opening_mm": 88.0, "left_arm_moving": True, "right_gripper_opening_mm": 88.0}
    reasons = ["trajectory timeout (approach the hover pose)",
               "the hover pose is unreachable for the left arm (the closest IK solution is 1500 mm off)",
               "the left hand stopped 31 mm short of the hover pose",
               "the top camera stopped sending fresh frames, so the work area was not watched"]

    def script(lib) -> list:
        out = [lib.version, lib.build]
        for fr in (live, noisy, skin, {"top": live["top"]}):
            out.append(lib.monitor(fr, sensors, "approach the hover pose"))
            out.append(lib.hold(fr, sensors, "approach the hover pose"))
        hist: list = []
        for n, why_ in enumerate(reasons, 1):
            att = {"n": n, "reason": why_, "t0": 0.0, "t1": 3.0, "success": False, "stage": "approach"}
            d = lib.decide("reach-left", {"success": False, "reason": why_, "arm": "left"}, att, hist, sensors, live,
                           "approach the hover pose")
            out.append({k: v for k, v in (d or {}).items() if k != "run"})
            out.append(lib.default_decide("reach-left", {"success": False, "reason": why_, "arm": "left"}, att))
            hist.append({"attempt": n, "result": "failed", "reason": why_[:120], "jev_next": (d or {}).get("action")})
        out.append(lib.take_errors())
        return out

    routine = R.BenchRoutine(bench, "t/1")
    ref = script(champ_in.make(Sup("reach-left", routine, {"library": champ_in.module, "l2": "off"})))
    iso = I.IsolatedChampion(CHECK)
    try:
        got = script(iso.make(Sup("reach-left", routine, {"library": iso.module, "l2": "off"})))
        calls = dict(iso.made[0].calls)
    finally:
        iso.close()
    assert got == ref
    assert ref[1].startswith("generic-rs-3+") and ref[2]["confident"] is True
    assert calls == {"monitor": 4, "hold": 4, "decide": 4, "default_decide": 4, "take_errors": 1}


@needs_payload
def test_portal_process_never_loads_the_library_and_stays_responsive():
    """In a fresh process (this test process loaded jane_lib as a reference elsewhere): identity, catalog and two jobs
    leave no trace of jane_lib, no live child, and no long stall of a 5 ms ticker thread."""
    code = r'''
import json, sys, threading, time
gaps, stop = [], False
def tick():
    last = time.perf_counter()
    while not stop:
        time.sleep(0.005); now = time.perf_counter(); gaps.append(now - last); last = now
import openyam_bench as yam
from openyam_bench import jane
from openyam_bench.jane import isolate, routines as R
R.WATCH_S = 2.0
b = yam.connect("mock://"); b.home(); time.sleep(0.3)
threading.Thread(target=tick, daemon=True).start(); time.sleep(0.05)
ident = jane.identity(wait_s=30)
cat = jane.catalog()
frame = lambda n: b.cameras[n].read()
res = [jane.run(t, b, frame, lambda: False, lambda m: None) for t in ("clear-check", "reach-left")]
stop = True
print(json.dumps({"ident": ident, "cat": cat, "res": [{"success": r["success"], "detail": r["detail"],
      "process": r["evidence"]["champion"]["process"]} for r in res], "worst": max(gaps),
      "modules": [k for k in sys.modules if "jane_lib" in k or k.startswith("jhlib")],
      "mapped": "jane_lib" in open("/proc/self/maps").read(), "live": isolate.live_pids(),
      "spare": isolate.spare_pid()}))
isolate.discard_spare()
assert isolate.live_pids() == []
b.close()
'''
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=180, env=ENV,
                       cwd=str(ROOT), check=False)
    assert r.returncode == 0, r.stderr[-2000:]
    out = json.loads(r.stdout.strip().splitlines()[-1])
    assert out["ident"]["ready"] is True and out["ident"]["build"].startswith("generic-rs-3+"), out["ident"]
    assert "in its own process" in out["ident"]["detail"]
    assert all(t["available"] for t in out["cat"])
    for res in out["res"]:
        assert res["success"], res["detail"]
        p = res["process"]
        assert p["isolated"] and p["exit_code"] == 0 and p["lost"] is None and p["calls"]["monitor"] >= 3
        assert p["warm"] is True   # started ahead of the job (after the identity probe / the previous job)
    assert out["modules"] == [] and out["mapped"] is False and out["live"] == [out["spare"]]
    # in process, make() alone held the lock 0.13 s here and 0.3-0.5 s on an x86_64 VM; what is left is scheduling
    assert out["worst"] < 0.25, out["worst"]


# ---------------------------------------------------------------------------------------------------- failure paths
def test_slow_library_start_does_not_stall_this_process_and_can_be_cancelled(fake, tmp_path):
    t = _Ticker()
    try:
        t0 = time.perf_counter()
        lib = I.IsolatedLibrary(tmp_path, task="probe", ccfg={}, routine=None, argv=[*fake, "slow-init"])
        t1 = time.perf_counter()
        assert lib.build == "fake-child" and t1 - t0 >= 1.9
        assert t.worst(t0, t1) < 0.25, t.worst(t0, t1)   # the child held its own lock for 2 s, not ours
        lib.close()
        assert lib.child.returncode == 0
        # cancelled while the child is still starting: the wait gives up within a poll, the child is ended and reaped
        stop_at = time.monotonic() + 0.3
        t0 = time.monotonic()
        with pytest.raises(Cancelled):
            I.IsolatedLibrary(tmp_path, task="probe", ccfg={}, routine=None, argv=[*fake, "slow-init"],
                              cancelled=lambda: time.monotonic() > stop_at)
        assert time.monotonic() - t0 < 2.0 + I.TERM_S
        assert _ours() == []
    finally:
        t.stop.set()


def test_requests_carry_frames_and_the_child_sees_only_the_allowlist(fake, tmp_path, monkeypatch):
    for k, v in SECRETS.items():
        monkeypatch.setenv(k, v)
    lib = I.IsolatedLibrary(tmp_path, task="reach-left", ccfg={"l2": "off"}, routine={"id": "t/1", "cameras": []},
                            argv=[*fake, "echo"])
    try:
        top = np.full((6, 8, 3), 2, np.uint8)
        r = lib.monitor({"top": top}, {"left_arm_moving": True}, "approach")
        assert r["op"] == "monitor" and r["args"] == [{"left_arm_moving": True}, "approach"]
        assert r["frames"] == {"top": [[6, 8, 3], int(top.sum())]}
        assert not set(SECRETS) & set(r["env"]) and set(r["env"]) <= set(I.ENV_ALLOW) | {"PYTHONPATH",
                                                                                         "PYTHONNOUSERSITE", "LC_CTYPE"}
        d = lib.decide("reach-left", {"reason": "x"}, {"n": 1}, [], {}, {"top": top}, "approach")
        assert d["args"] == ["reach-left", {"reason": "x"}, {"n": 1}, [], {}, "approach"] and "top" in d["frames"]
    finally:
        lib.close()
    assert lib.child.returncode == 0


@pytest.mark.parametrize("mode, expect", [("crash", "exited with code 3"), ("garbage", "was lost during"),
                                          ("frames", "was lost during"), ("hang", "did not answer")])
def test_a_lost_child_raises_library_lost_and_is_reaped(fake, tmp_path, monkeypatch, mode, expect):
    monkeypatch.setitem(I.CALL_TIMEOUT_S, "monitor", 0.5)
    lib = I.IsolatedLibrary(tmp_path, task="t", ccfg={}, routine=None, argv=[*fake, mode])
    pid = lib.pid
    t0 = time.monotonic()
    with pytest.raises(LibraryLost, match=expect) as ei:
        lib.monitor({"top": np.zeros((4, 4, 3), np.uint8)}, {}, "approach")
    # bounded: deadline + SIGTERM grace + SIGKILL (the hang mode ignores SIGTERM)
    assert time.monotonic() - t0 < 0.5 + I.TERM_S + I.KILL_S + 1.0
    if mode == "crash":
        assert "crashing on purpose" in str(ei.value)
    if mode == "hang":
        assert lib.child.returncode == -signal.SIGKILL
    assert not _alive(pid) and pid not in I.live_pids()
    with pytest.raises(LibraryLost):   # every later call fails closed at once
        lib.take_errors()
    lib.close()


def test_a_library_error_is_no_answer_but_a_lost_child_stops_the_shift(fake, tmp_path, bench):
    """L14 semantics: the library's own raise is "no answer" (the routine goes on); a lost process is fail closed."""
    from openyam_bench.jane import harness as H

    if CHECK is None:
        pytest.skip(f"Jane payload not installed here: {WHY}")
    harness = H.load(Path(CHECK["root"]))

    def shift(mode):
        champ = I.IsolatedChampion(_fake_check(tmp_path), argv=[*fake, mode])
        s = Shift(champ, harness, task="reach-left", routine=R.BenchRoutine(bench, "t/1"), bench=bench,
                  frame=lambda n: bench.cameras[n].read(), cancelled=lambda: False, emit=lambda m: None, job_id="t",
                  station="test", procedure="test")
        return champ, s

    champ, s = shift("raise")
    try:
        r = s.monitor("approach")
        assert r == {"pause": False, "clear": False, "hand": None, "answered": False, "frames": True}
        assert "the library raised" in s.trace[-1]["error"] and s.q["monitor:unsure"] == 1
    finally:
        champ.close()
    champ, s = shift("crash")
    try:
        with pytest.raises(LibraryLost):
            s.monitor("approach")
        with pytest.raises(LibraryLost):
            s.hold_until_clear("approach", "test")
    finally:
        champ.close()
    assert _ours() == []


@needs_payload
def test_init_failure_in_the_child_is_unavailable(fake, tmp_path):
    with pytest.raises(C.Unavailable, match="does not load here"):
        I.IsolatedLibrary(tmp_path, task="t", ccfg={}, routine=None, argv=[*fake, "init-fails"])
    bad = tmp_path / "empty"
    bad.mkdir()
    out = I.probe(bad)   # the real child refuses assets that do not verify
    assert "manifest" in out["error"]
    assert _ours() == []


@needs_payload
def test_killing_the_library_mid_move_fails_closed_and_the_arm_holds(bench):
    bench.home()
    time.sleep(0.4)
    box: dict = {}
    th = threading.Thread(target=lambda: box.setdefault("r", jane.run("reach-left", bench,
                                                                      lambda n: bench.cameras[n].read(),
                                                                      lambda: False, lambda m: None)))
    th.start()
    end = time.monotonic() + 30
    pid = None
    while time.monotonic() < end:
        st = bench.refresh()
        if st.left.mode == "trajectory" and _ours():
            pid = _ours()[0]
            break
        time.sleep(0.02)
    assert pid is not None, "the move never started"
    time.sleep(0.6)   # well into the move
    os.kill(pid, signal.SIGKILL)
    th.join(30)
    r = box["r"]
    assert not r["success"] and "library process" in r["detail"] and "no further commands" in r["detail"]
    ev = r["evidence"]
    assert ev["error"].startswith("LibraryLost") and ev["champion"]["process"]["exit_code"] == -signal.SIGKILL
    seg = ev["motion"]["moves"][0]["segments"][-1]
    # the move was cancelled on the way out: the arm holds (the mock's state is the last physics tick's, so allow one
    # tick) long before the move could have ended by itself
    end = time.monotonic() + 1.0
    while (st := bench.refresh()).left.mode != "hold" and time.monotonic() < end:
        time.sleep(0.01)
    assert st.left.mode == "hold" and st.left.motion_id is None, (st.left.mode, seg)
    q1 = st.left.q.copy()
    time.sleep(0.5)
    st2 = bench.refresh()
    assert st2.left.mode == "hold" and st2.left.motion_id is None and np.allclose(st2.left.q, q1, atol=1e-3)
    assert not np.allclose(q1, bench.description.arms["left"].home, atol=1e-3)   # stopped mid-move, held there
    goal = np.asarray(ev["motion"]["moves"][0]["goal_q"])
    assert not np.allclose(q1, goal, atol=1e-2)                                   # and short of its goal
    assert pid not in I.live_pids() and not _alive(pid)
    bench.home()


@pytest.mark.parametrize("how, mode", [("sigkill", "busy"), ("sigkill", "echo"), ("exit", "echo")])
def test_the_child_dies_with_its_parent(fake, tmp_path, how, mode):
    """The parent process dies (SIGKILL: the parent-death signal ends even a child that never reads again; end of
    file ends an idle one) or exits without closing it (atexit): no orphan either way."""
    code = f'''
import os, signal, sys
from openyam_bench.jane import isolate as I
lib = I.IsolatedLibrary(sys.argv[1], task="t", ccfg={{}}, routine=None, argv={[*fake, mode]!r})
print(lib.pid, flush=True)
if {how!r} == "sigkill":
    os.kill(os.getpid(), signal.SIGKILL)
'''
    p = subprocess.Popen([sys.executable, "-c", code, str(tmp_path)], stdout=subprocess.PIPE, text=True, env=ENV,
                         cwd=str(ROOT))
    try:
        out, _ = p.communicate(timeout=60)
        pid = int(out.split()[0])
    finally:
        if p.poll() is None:
            p.kill()
            p.wait(10)
    try:
        assert _wait_gone(pid), f"library process {pid} outlived its parent ({how})"
    finally:
        _kill_if_alive(pid, "fake_child.py")


# ---------------------------------------------------------------------------------------------------- identity probe
def test_identity_is_starting_until_the_probe_reports_and_a_failed_probe_blocks_runs(monkeypatch, bench):
    if CHECK is None:
        pytest.skip(f"Jane payload not installed here: {WHY}")
    gate = threading.Event()
    answer: dict = {"version": "r6", "build": "generic-rs-3+cpu+threads=2+reuse=exact", "info": {"platform": "p"}}

    def slow_probe(root, **kw):
        gate.wait(10)
        return dict(answer)

    monkeypatch.setattr(I, "probe", slow_probe)
    monkeypatch.setattr(jane, "_probe", None)
    t0 = time.monotonic()
    ident = jane.identity(wait_s=0.2)
    assert time.monotonic() - t0 < 1.0   # bounded: the state poll is never held for the probe
    assert ident["ready"] is False and ident.get("starting") and "starting" in ident["detail"]
    assert all(t["available"] for t in jane.catalog())   # pins verified; the probe is still running
    gate.set()
    ident = jane.identity(wait_s=5)
    assert ident["ready"] is True and ident["build"] == answer["build"]
    # a probe that fails makes Jane not ready, her tasks unavailable and a run refused, with the reason
    answer.clear()
    answer["error"] = "jane_lib does not load here: test"
    monkeypatch.setattr(jane, "_probe", None)
    ident = jane.identity(wait_s=5)
    assert ident["ready"] is False and "does not load here" in ident["detail"]
    cat = jane.catalog()
    assert not any(t["available"] for t in cat) and "does not load here" in cat[0]["reason"]
    r = jane.run("clear-check", bench, lambda n: bench.cameras[n].read(), lambda: False, lambda m: None)
    assert not r["success"] and "does not load here" in r["detail"]
    monkeypatch.setattr(jane, "_probe", None)


# ---------------------------------------------------------------------------------------------------- the portal
def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _http(method: str, url: str, body: dict | None = None, origin: str | None = None, timeout: float = 10.0):
    data = None if body is None else json.dumps(body).encode()
    headers = {"Content-Type": "application/json"} if body is not None else {}
    if origin:
        headers["Origin"] = origin
    req = urllib.request.Request(url, data=data, method=method, headers=headers)
    t0 = time.monotonic()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, json.loads(r.read() or b"null"), time.monotonic() - t0
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b"null"), time.monotonic() - t0


def _jane_children(ppid: int) -> list[int]:
    out = []
    for d in Path("/proc").iterdir():
        if not d.name.isdigit():
            continue
        try:
            stat = (d / "stat").read_text()
            cmd = (d / "cmdline").read_bytes().decode(errors="replace")
        except OSError:
            continue
        fields = stat.rsplit(")", 1)[1].split()
        if int(fields[1]) == ppid and fields[0] != "Z" and I.CHILD_MODULE in cmd:
            out.append(int(d.name))
    return out


@needs_payload
def test_portal_on_loopback_keeps_the_controls_while_jane_runs(tmp_path):
    """The field failure: the real portal service (mock bench) on a loopback port, armed, running Jane's clear-check
    with the browser's heartbeat. Every state poll during the job stays connected and armed on one epoch, the job
    succeeds, the portal process never maps jane_lib, and the job's library process ran without the secrets the
    service holds and was reaped."""
    port = _free_port()
    base = f"http://127.0.0.1:{port}"
    root = tmp_path / "portal"
    env = {**ENV, **SECRETS, "JANE_LLM_API": "openai", "JANE_LLM_BASE_URL": "https://127.0.0.1:9/v1",
           "PYTHONPATH": str(ROOT)}
    log = (tmp_path / "portal.log").open("wb")
    proc = subprocess.Popen([sys.executable, "-m", "openyam_bench.portal", "--mode", "mock", "--host", "127.0.0.1",
                             "--port", str(port), "--root", str(root), "--log-level", "warning"],
                            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, env=env, cwd=str(ROOT))
    try:
        st: dict = {}
        end = time.monotonic() + 120
        while time.monotonic() < end:
            try:
                code, st, _ = _http("GET", f"{base}/api/state")
                if code == 200 and st.get("connected") and (st.get("jane") or {}).get("ready") and st.get("arms"):
                    break
            except OSError:
                pass
            time.sleep(0.25)
        assert st.get("connected") and st["jane"]["ready"], (st.get("detail"), (st.get("jane") or {}).get("detail"))
        assert "in its own process" in st["jane"]["detail"]
        epoch = st["epoch"]
        code, body, _ = _http("POST", f"{base}/api/controls/arm", {"epoch": epoch, "client": "iso-test",
                                                                   "checklist": ["isolation-test"]}, origin=base)
        assert code == 200 and body["armed"], body
        code, job, _ = _http("POST", f"{base}/api/jane/run", {"task": "clear-check", "epoch": epoch,
                                                              "client": "iso-test"}, origin=base)
        assert code == 200, job
        samples, kids, beat = [], set(), 0.0
        end = time.monotonic() + 60
        while time.monotonic() < end:
            if time.monotonic() - beat >= 0.5:
                _http("POST", f"{base}/api/controls/heartbeat", {"epoch": epoch, "client": "iso-test"}, origin=base)
                beat = time.monotonic()
            for pid in _jane_children(proc.pid):
                if pid not in kids:
                    try:
                        envb = Path(f"/proc/{pid}/environ").read_bytes().decode(errors="replace")
                    except OSError:
                        continue
                    kids.add(pid)
                    assert not any(k in envb or v in envb for k, v in SECRETS.items())
            code, s, lat = _http("GET", f"{base}/api/state")
            j = (s.get("jane") or {}).get("job") or {}
            samples.append((s.get("connected"), s.get("armed"), s.get("epoch"), lat))
            if j.get("id") == job["id"] and j.get("status") != "running":
                break
            time.sleep(0.1)
        assert j.get("status") == "succeeded", (j.get("status"), j.get("detail"))
        assert len(samples) >= 20 and all(c and a and e == epoch for c, a, e, _ in samples), samples
        assert kids, "no library process was seen during the job"
        proc_ev = j["evidence"]["champion"]["process"]
        assert proc_ev["isolated"] and proc_ev["exit_code"] == 0 and proc_ev["lost"] is None
        assert proc_ev["pid"] in kids and proc_ev["warm"] is True   # the spare the identity probe left ready
        assert "jane_lib" not in Path(f"/proc/{proc.pid}/maps").read_text()
        left = _jane_children(proc.pid)   # the job's process is reaped; only the next job's spare may wait
        assert not _alive(proc_ev["pid"]) and len(left) <= 1 and proc_ev["pid"] not in left
        _http("POST", f"{base}/api/controls/disarm", {"epoch": epoch, "client": "iso-test"}, origin=base)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGTERM)
            try:
                proc.wait(30)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(10)
        log.close()
        try:
            workers = json.loads((root / "workers.json").read_text())
            pids = [workers.get("backend"), *(workers.get("cameras") or {}).values()]
        except (OSError, ValueError):
            pids = []
        for pid in [p for p in pids if p]:
            if not _wait_gone(int(pid), 15):
                _kill_if_alive(int(pid), "openyam_bench")
