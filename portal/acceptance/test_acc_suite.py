"""Self-tests of the suite's pure parts: CLI defaults, UI predicates, state compaction, results files."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import acc_api as A  # noqa: E402
import acc_report as R  # noqa: E402
import acc_ui as U  # noqa: E402
import run  # noqa: E402


# ------------------------------------------------------------------ CLI
def test_defaults_manual_is_mujoco_ci_is_mock():
    a = run.resolve(run.build_parser().parse_args([]))
    assert a.mode == "mujoco" and a.playwright_trace and a.viewport == (1440, 900) and a.dwell == 0.0 and a.portal_restart
    c = run.resolve(run.build_parser().parse_args(["--ci"]))
    assert c.mode == "mock" and not c.playwright_trace
    cap = run.resolve(run.build_parser().parse_args(["--capture", "--mode", "mock"]))
    assert cap.viewport == (1920, 1080) and cap.dwell == 1.0 and cap.mode == "mock"
    s = run.resolve(run.build_parser().parse_args(["--ci", "--no-portal-restart", "--skip", "chat"]))
    assert set(s.skip) == {"chat", "portal-restart"}


def test_hardware_and_non_loopback_are_refused():
    with pytest.raises(SystemExit):
        run.build_parser().parse_args(["--mode", "anvil"])
    with pytest.raises(SystemExit):
        run.resolve(run.build_parser().parse_args(["--host", "0.0.0.0"]))
    with pytest.raises(SystemExit):
        run.resolve(run.build_parser().parse_args(["--host", "192.168.1.5"]))
    assert run.resolve(run.build_parser().parse_args(["--host", "127.0.0.7"])).host == "127.0.0.7"


def test_phase_names_cover_the_scenario():
    import acc_scenario as S

    for name in run.PHASES:
        if name not in ("boot", "connected"):
            assert hasattr(S.Scenario, "phase_" + name.replace("-", "_")), name


# ------------------------------------------------------------------ UI predicates
def test_connected_from():
    assert U.connected_from({"state": "connected", "text": "Connected", "visible": True})
    assert U.connected_from({"state": "live", "text": "", "visible": True})
    assert not U.connected_from({"state": "connecting", "text": "Connecting", "visible": True})
    assert not U.connected_from({"state": "disconnected", "text": "Connected 3 s ago", "visible": True})
    assert not U.connected_from({"state": "offline", "text": "Offline", "visible": True})
    assert U.connected_from({"state": "", "text": "Connected · mock", "visible": True})
    assert not U.connected_from({"state": "", "text": "Disconnected", "visible": True})
    assert not U.connected_from({"state": "", "text": "Not connected", "visible": True})
    assert not U.connected_from({"state": "connected", "text": "Connected", "visible": False})
    assert not U.connected_from(None)


def test_armed_from():
    assert U.armed_from({"state": "armed", "text": "Armed"})
    assert not U.armed_from({"state": "disarmed", "text": "Disarmed"})
    assert not U.armed_from({"state": "", "text": "Disarmed"})
    assert U.armed_from({"state": "", "text": "Armed · lease 2 s"})
    assert not U.armed_from({"state": "unknown", "text": "Armed"})


def test_camera_live_from():
    live = {"exists": True, "visible": True, "complete": True, "naturalWidth": 640, "naturalHeight": 480, "state": "", "msgVisible": False}
    assert U.camera_live_from(live)
    assert not U.camera_live_from({**live, "visible": False})
    assert not U.camera_live_from({**live, "naturalWidth": 0})
    assert not U.camera_live_from({**live, "state": "stale"})
    assert not U.camera_live_from({**live, "msgVisible": True})
    assert not U.camera_live_from({"exists": False})


def test_pick_step():
    opts = [{"value": str(v), "label": f"{v}°"} for v in (0.1, 0.5, 1, 2, 5, 10)]
    assert U.pick_step(opts, 10.0)["value"] == "10"
    assert U.pick_step(opts, 7.0)["value"] == "5"
    rad = [{"value": "0.0017", "label": "0.0017 rad"}, {"value": "0.1745", "label": ""}]
    assert U.pick_step(rad, 10.0)["value"] == "0.1745"
    assert U.pick_step([], 10.0) is None
    assert U.jog_selector("left", 1, True) == '[data-testid="jog-left-1-plus"]'


# ------------------------------------------------------------------ state compaction
def test_compact_state():
    st = {"connected": True, "epoch": "e1", "mode": "mock", "armed": True, "stopped": False, "busy": False,
          "arms": {"left": {"q": [0.1] * 6, "q_target": [0.1] * 6, "dq": [0.0] * 6, "mode": "hold",
                            "gripper": {"position": 0.04, "target": 0.044}},
                   "right": {"q": [0.2] * 6, "q_target": [0.2] * 6, "dq": [0.0] * 6, "mode": "hold",
                             "gripper": {"position": 0.04, "target": 0.044}}},
          "cameras": [{"name": "top", "seq": 7, "live": True, "width": 640, "height": 480, "age_ms": 30}],
          "session": {"id": "s", "status": "recording", "frames": 3, "gaps": 0, "detail": ""},
          "jane": {"job": {"id": "j", "task": "reach-left", "status": "running", "detail": ""}},
          "controls": {"lease_ms": 2500}, "events": [{"at": 1.0, "message": "Armed"}]}
    c = A.compact(st, 1.5, 100.0)
    assert c["ok"] and c["q"]["left"] == [0.1] * 6 and c["grip"]["right"] == 0.04 and c["cams"]["top"]["seq"] == 7
    assert c["session"]["status"] == "recording" and c["job"]["status"] == "running" and c["lease_ms"] == 2500
    assert c["last_event"] == "Armed"
    assert A.compact(None, 1.0, 2.0) == {"t": 1.0, "wall": 2.0, "ok": False}
    assert A.max_dev([0, 1], [0.5, 1]) == 0.5


def test_sampler_wait_times_out_with_context():
    class Dead(A.Api):
        def state(self, timeout=3.0):
            return None

    s = A.Sampler(Dead("http://127.0.0.1:9"), hz=50)
    s.start()
    try:
        with pytest.raises(A.WaitTimeout, match="never"):
            s.wait(lambda x: True, 0.3, "never", lambda sec: __import__("time").sleep(sec))
        x = s.wait(lambda x: not x["ok"], 2, "an unanswered poll", lambda sec: __import__("time").sleep(sec), ok_only=False)
        assert x["ok"] is False
    finally:
        s.stop()


# ------------------------------------------------------------------ results files
def test_recorder_writes_results(tmp_path):
    rec = R.Recorder(tmp_path, {"run_id": "r1", "mode": "mock", "base_url": "http://127.0.0.1:1"})
    p = rec.begin_phase("boot")
    rec.check("portal answers", True, "ok")
    rec.check("a | pipe", False, "bad | detail")
    rec.end_phase(p, "failed", "1 failed")
    rec.kills.append({"phase": "boot", "target": "camera worker top", "pid": 1, "ppid": 2, "exited": True, "verified": "x"})
    rec.artifact("screenshots", tmp_path / "screenshots" / "a.png")
    assert rec.finish() == "failed"
    rec.write([{"t": 0.0, "ok": False}])
    res = json.loads((tmp_path / "results.json").read_text())
    assert res["verdict"] == "failed" and res["counts"] == {"checks": 2, "passed": 1, "failed": 1}
    md = (tmp_path / "results.md").read_text()
    assert "FAILED" in md and "a \\| pipe" in md and "screenshots/a.png" in md and "camera worker top" in md
    tr = json.loads((tmp_path / "trace.json").read_text())
    assert tr["samples"] == [{"t": 0.0, "ok": False}] and any(e["kind"] == "check" for e in tr["events"])


def test_page_scripts_parse(tmp_path):
    """The JavaScript the suite evaluates in the page is valid (checked with node when available)."""
    import shutil
    import subprocess

    import acc_scenario  # noqa: F401 - imports cleanly

    node = shutil.which("node")
    if node is None:
        pytest.skip("node is not installed")
    for i, js in enumerate([U.JS_CAMERA, U.JS_CHIP, U.JS_ATTR]):
        f = tmp_path / f"s{i}.js"
        f.write_text(f"const f = {js};\n")
        r = subprocess.run([node, "--check", str(f)], capture_output=True, text=True, timeout=30, check=False)
        assert r.returncode == 0, r.stderr
