"""Self-tests of the process identity rules: the suite may only ever SIGKILL its own portal's workers.

Every process here is started by this test (a real ``python -m openyam_bench.portal.workers
camera`` that waits for its config on stdin), so nothing outside the test is ever signalled.
"""

from __future__ import annotations

import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import acc_procs as P  # noqa: E402

pytestmark = pytest.mark.skipif(not sys.platform.startswith("linux"), reason="/proc and pidfd are Linux only")


def _spawn(cwd: Path, marker: str | None, argv: list[str] | None = None) -> subprocess.Popen:
    env = dict(os.environ, PYTHONPATH=str(REPO))
    env.pop(P.RUN_ENV, None)
    if marker is not None:
        env[P.RUN_ENV] = marker
    argv = argv or [sys.executable, "-m", "openyam_bench.portal.workers", "camera"]
    p = subprocess.Popen(argv, cwd=str(cwd), env=env, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:  # the exec'd cmdline is visible once python started
        info = P.read_proc(p.pid)
        if info and (P.worker_role(info.cmdline) or argv[1] != "-m"):
            break
        time.sleep(0.05)
    return p


@pytest.fixture
def worker(tmp_path):
    p = _spawn(tmp_path, "run-123")
    yield p, tmp_path
    if p.poll() is None:
        p.kill()
    p.wait(10)


def test_parse_stat_handles_odd_command_names():
    text = "4242 (we(ird) name) S 17 4242 4242 0 -1 4194560 1 0 0 0 0 0 0 0 20 0 1 0 987654 1 2 3"
    assert P.parse_stat(text) == ("S", 17, 987654)


def test_worker_role():
    assert P.worker_role(["/usr/bin/python3", "-m", "openyam_bench.portal.workers", "backend"]) == "backend"
    assert P.worker_role(["python", "-m", "openyam_bench.portal.workers", "camera"]) == "camera"
    assert P.worker_role(["python", "-m", "openyam_bench.portal.workers", "other"]) is None
    assert P.worker_role(["python", "-m", "openyam_bench.portal", "--mode", "mock"]) is None
    assert P.runs_portal_module(["python", "-m", "openyam_bench.portal", "--mode", "mock"])
    assert not P.runs_portal_module(["python", "-c", "openyam_bench.portal"])


def test_check_worker_accepts_only_our_child(worker):
    p, root = worker
    info = P.read_proc(p.pid)
    ok = P.check_worker(info, role="camera", portal_pid=os.getpid(), run_id="run-123", root=root)
    assert ok.ppid == os.getpid() and ok.marker == "run-123"
    bad = [
        dict(role="backend", portal_pid=os.getpid(), run_id="run-123", root=root),
        dict(role="camera", portal_pid=os.getppid(), run_id="run-123", root=root),
        dict(role="camera", portal_pid=os.getpid(), run_id="someone-else", root=root),
        dict(role="camera", portal_pid=os.getpid(), run_id="run-123", root=root.parent),
    ]
    for kw in bad:
        with pytest.raises(P.IdentityError):
            P.check_worker(info, **kw)
    with pytest.raises(P.IdentityError):
        P.check_worker(None, role="camera", portal_pid=os.getpid(), run_id="run-123", root=root)


def test_refused_kill_leaves_the_process_alone(worker):
    p, root = worker
    with pytest.raises(P.IdentityError):
        P.sigkill_verified(p.pid, lambda i: P.check_worker(i, role="camera", portal_pid=os.getpid(), run_id="other", root=root))
    time.sleep(0.2)
    assert p.poll() is None


def test_verified_kill(worker):
    p, root = worker
    res = P.sigkill_verified(p.pid, lambda i: P.check_worker(i, role="camera", portal_pid=os.getpid(), run_id="run-123", root=root))
    assert res["exited"] and res["role"] == "camera" and res["ppid"] == os.getpid() and res["signal"] == "SIGKILL"
    assert p.wait(5) == -9


def test_kill_of_a_missing_pid_is_refused(worker):
    p, root = worker
    p.kill()
    p.wait(5)
    with pytest.raises(P.IdentityError):
        P.sigkill_verified(p.pid, lambda i: P.check_worker(i, role="camera", portal_pid=os.getpid(), run_id="run-123", root=root))


def test_sweep_kills_only_marked_portal_processes(tmp_path):
    ours = _spawn(tmp_path, "sweep-run")
    unmarked = _spawn(tmp_path, None)
    not_portal = _spawn(tmp_path, "sweep-run", [sys.executable, "-c", "import time; time.sleep(60)"])
    try:
        found = P.sweep_run_processes("sweep-run")
        assert [f["pid"] for f in found] == [ours.pid] and found[0]["killed"]
        assert ours.wait(5) == -9
        assert unmarked.poll() is None and not_portal.poll() is None
    finally:
        for p in (ours, unmarked, not_portal):
            if p.poll() is None:
                p.kill()
            p.wait(10)


def test_launcher_execs_the_portal_in_place():
    portal = P.Portal(python=sys.executable, repo=REPO, mode="mock", host="127.0.0.1", port=1, root=Path("/nonexistent"),
                      log_path=Path("/dev/null"), run_id="x")
    argv = portal.argv()
    assert argv[:2] == [sys.executable, "-c"] and argv[3] == str(os.getpid())
    env = portal.env()
    assert env[P.RUN_ENV] == "x" and env["PYTHONPATH"].split(os.pathsep)[0] == str(REPO)
    r = subprocess.run(argv[:4] + ["--version"], env=env, capture_output=True, text=True, timeout=60, check=False)
    assert r.returncode == 0 and "openyam-portal" in r.stdout
    r = subprocess.run(argv[:3] + ["1", "--version"], env=env, capture_output=True, text=True, timeout=60, check=False)
    assert r.returncode == 4  # refuses to run for a parent that is not the one named


def test_free_port_is_loopback_and_free():
    port = P.free_port("127.0.0.1")
    assert 0 < port < 65536 and P.port_is_free("127.0.0.1", port)
