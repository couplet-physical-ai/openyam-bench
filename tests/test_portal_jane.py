"""Jane on the portal: the pinned L14 champion library + harness answering on the mock bench through the SDK.

Tests that need the champion's compiled library and weights (the payload of portal-assets/jane, see its README) skip
with the reason when they are not installed. The only stand-ins here are (a) a scripted library used to drive the
routine's pause/resume path (synthetic frames cannot make the champion's hand checker see a hand; marked TEST DOUBLE)
and (b) a local HTTP server standing in for the language-model gateway. Everything else is the real champion.
"""

from __future__ import annotations

import http.server
import json
import os
import subprocess
import sys
import tarfile
import threading
import time
from pathlib import Path

import numpy as np
import pytest

import openyam_bench as yam
from openyam_bench import jane
from openyam_bench.jane import assets as A
from openyam_bench.jane import champion as C
from openyam_bench.jane import harness as H
from openyam_bench.jane import routines as R
from openyam_bench.jane import veil
from openyam_bench.jane.supervisor import Shift

ROOT = Path(__file__).resolve().parents[1]
CHAMP, WHY = C.status()
needs_champion = pytest.mark.skipif(CHAMP is None, reason=f"Jane payload not installed here: {WHY}")


@pytest.fixture(scope="module")
def bench():
    b = yam.connect("mock://")
    b.home()
    yield b
    b.close()


@pytest.fixture(autouse=True)
def _no_llm(monkeypatch):
    for k in (H.API_ENV, H.KEY_ENV, H.URL_ENV, H.MODEL_ENV, H.EFFORT_ENV):
        monkeypatch.delenv(k, raising=False)


def _settled_q(b, side="left"):
    """The arm's measured joints once the mock's first-order servo has settled (it lags commands by ~0.1 s)."""
    time.sleep(0.4)
    return getattr(b.refresh(), side).q.copy()


def _frame(b):
    return lambda name: b.cameras[name].read()


def _never():
    return False


def _run(b, task, cancelled=_never):
    log: list[str] = []
    r = jane.run(task, b, _frame(b), cancelled, log.append)
    json.dumps(r, allow_nan=False)  # the worker result is strict JSON
    return r, log


# ---------------------------------------------------------------------------------------------------- assets
@needs_champion
def test_assets_reproduce_the_seed_identities():
    v = A.verify()
    assert v["ok"], v["problems"]
    assert v["library"]["files_sha"] in ("493ea8b6", None) and v["library"]["files"] == 85
    assert v["harness"]["files_sha"] == "55be0610" and v["harness"]["files"] == 4
    assert v["notes"] == {"AGENT.md": True, "veil-vocabulary.txt": True}
    m = v["manifest"]["champion"]
    # public copy: three edited files (licence field, two comments) give new sources; the seed's were e76c31e8
    assert m["sources_sha256"].startswith("cd548d4d") and m["lock_sha256"].startswith("0473e50f")
    assert m["x86_64_extension"]["sha256"].startswith("0104adf0")
    assert A.sources_sha(A.assets_root() / "seed-library/rust") == m["sources_sha256"]


def test_verify_reports_missing_changed_and_extra_files(tmp_path, monkeypatch):
    # model an x86-64-v3 CPU: on a host lacking those flags (e.g. x86 under Rosetta) extension_for reports that first
    monkeypatch.setattr(A, "missing_cpu_flags", lambda *a, **k: [])
    lib, harn = tmp_path / "seed-library", tmp_path / "seed-harness"
    (lib / "library").mkdir(parents=True)
    (lib / "library/r1.py").write_text("x = 1\n")
    harn.mkdir()
    (harn / "settings.json").write_text("{}\n")
    man = {"format": A.FORMAT,
           "champion": {"files_sha": A.files_sha(lib), "files": {"library/r1.py": A.sha256_file(lib / "library/r1.py")}},
           "harness": {"files_sha": A.files_sha(harn), "files": {"settings.json": A.sha256_file(harn / "settings.json")}},
           "notes": {}}
    (tmp_path / A.MANIFEST).write_text(json.dumps(man))
    v = A.verify(tmp_path, tag="linux-x86_64")
    assert v["library"]["ok"] and v["harness"]["ok"]
    assert any("no jane_lib for linux-x86_64" in p for p in v["problems"])   # no extension: not ok, and says why
    time.sleep(0.01)
    (lib / "library/r1.py").write_text("x = 2\n")
    (harn / "extra.txt").write_text("?")
    v = A.verify(tmp_path, tag="linux-x86_64")
    assert v["library"]["changed"] == ["library/r1.py"] and v["harness"]["extra"] == ["extra.txt"]
    assert not v["ok"] and any("1 changed" in p for p in v["problems"])


def test_files_sha_is_the_lineage_recipe(tmp_path):
    import hashlib

    (tmp_path / "a").mkdir()
    (tmp_path / "a/x.py").write_bytes(b"1")
    (tmp_path / "b.json").write_bytes(b"{}")
    (tmp_path / "a/__pycache__").mkdir()
    (tmp_path / "a/__pycache__/x.pyc").write_bytes(b"junk")
    h = hashlib.sha256()
    for rel in ("a/x.py", "b.json"):
        h.update(rel.encode() + b"\0" + (tmp_path / rel).read_bytes() + b"\0")
    assert A.files_sha(tmp_path) == h.hexdigest()[:8]


@needs_champion
def test_bundle_tool_verify_cli():
    r = subprocess.run([sys.executable, str(ROOT / "tools/portal_jane_bundle.py"), "verify"], capture_output=True,
                       text=True, timeout=120, check=False)
    assert r.returncode == 0, r.stderr
    out = json.loads(r.stdout)
    assert out["ok"] and out["library"]["files_sha"] in ("493ea8b6", None)


def test_bundle_install_refuses_bad_members(tmp_path):
    sys.path.insert(0, str(ROOT / "tools"))
    try:
        import portal_jane_bundle as T
    finally:
        sys.path.pop(0)
    evil = tmp_path / "evil.tar.gz"
    with tarfile.open(evil, "w:gz") as tf:
        p = tmp_path / "f"
        p.write_text("x")
        tf.add(p, arcname="../escape")
    with tarfile.open(evil, "r:gz") as tf, pytest.raises(ValueError):
        list(T._safe_members(tf))
    r = subprocess.run([sys.executable, str(ROOT / "tools/portal_jane_bundle.py"), "--root", str(tmp_path / "out"),
                        "install", str(evil), "--sha256", "0" * 64], capture_output=True, text=True, timeout=60,
                       check=False)
    assert r.returncode == 2 and "sha256" in r.stderr


def test_unavailable_assets_are_reported_not_faked(tmp_path):
    code = ("import json; from openyam_bench import jane; "
            "print(json.dumps([jane.identity(), jane.catalog(), jane.run('reach-left', None, None, None, None)]))")
    env = {**os.environ, A.ASSETS_ENV: str(tmp_path)}
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=120, env=env,
                       cwd=str(ROOT), check=False)
    assert r.returncode == 0, r.stderr
    ident, cat, res = json.loads(r.stdout)
    assert ident["ready"] is False and "manifest" in ident["detail"]
    assert cat and all(not t["available"] and "not available" in t["reason"] for t in cat)
    assert res["success"] is False and "not available" in res["detail"]


@needs_champion
def test_a_checkout_without_the_payload_says_what_is_missing(tmp_path):
    """A partial copy missing the pinned binaries must not claim that Jane is ready. The pinned x86_64 build may be
    absent (a rebuild under ext/ replaces it); the weights may not."""
    import shutil

    root = A.assets_root()
    dst = tmp_path / "jane"
    shutil.copytree(root, dst, ignore=shutil.ignore_patterns("jane_lib.abi3.so", "resnet18.safetensors",
                                                             "__pycache__"))
    for tag in ("linux-x86_64", "linux-aarch64"):
        v = A.verify(dst, tag=tag)
        assert not v["ok"] and v["harness"]["ok"] and all(v["notes"].values())
        assert v["library"]["missing"] == ["models/resnet18.safetensors"]
        assert v["library"]["absent"] == ["library/jane_lib.abi3.so"]
        assert v["problems"][0].startswith("library 493ea8b6: 1 missing")
        assert "build-ext" in v["extension"]["detail"]


# ---------------------------------------------------------------------------------------------------- identity
@needs_champion
def test_identity_and_catalog():
    ident = jane.identity()
    json.dumps(ident)
    assert ident["ready"] is True
    assert ident["library"] == "jhlib_3c8b1959.library.r6" and ident["harness"] == "55be0610"
    assert ident["build"].startswith("generic-rs-3+")
    assert "493ea8b6" in ident["detail"] and "language model off" in ident["detail"]
    cat = jane.catalog()
    assert [t["id"] for t in cat] == ["clear-check", "reach-left", "reach-right"]
    for t in cat:
        assert set(t) >= {"id", "title", "description", "available", "reason"} and t["available"] and t["reason"] == ""


# ---------------------------------------------------------------------------------------------------- the champion
@needs_champion
def test_champion_answers_on_live_mock_frames(bench):
    from openyam_bench.jane.supervisor import Sup

    lib = CHAMP.make(Sup("reach-left", R.BenchRoutine(bench, "t/1"), {"l2": "off"}))
    frames = {n: bench.cameras[n].read().rgb for n in ("top", "wrist_l", "wrist_r")}
    m = lib.monitor(frames, {}, "approach the hover pose")
    assert m is not None and m["confident"] is True and m["hand"] < 0.05
    assert max(m["probs"], key=m["probs"].get) == "CONTINUE"
    d = lib.decide("reach-left", {"reason": "trajectory timeout (approach the hover pose)", "arm": "left"},
                   {"n": 1, "reason": "trajectory timeout (approach the hover pose)", "t0": 0.0, "t1": 3.0}, [], {},
                   frames, "approach the hover pose")
    assert d["action"] == "REPLAN_TO_OBSERVED" and d["reflex"] == "generic:collision/stopped:look_again"
    assert lib.take_errors() == {}


# ---------------------------------------------------------------------------------------------------- jobs
@needs_champion
def test_clear_check_on_mock(bench, monkeypatch):
    monkeypatch.setattr(R, "WATCH_S", 3.0)
    r, log = _run(bench, "clear-check")
    assert r["success"], r["detail"]
    ev = r["evidence"]
    mons = [d for d in ev["decisions"] if d["hook"] == "monitor"]
    assert len(mons) >= 6 and all(d["who"] == "champion" and d["answer"]["confident"] for d in mons)
    assert all(d["frames"]["top"]["w"] == 640 for d in mons)
    assert ev["motion"]["commanded"] == [] and ev["motion"]["max_joint_drift_rad"] < 1e-6
    assert ev["champion"]["files_sha"] in ("493ea8b6", None) and ev["harness"]["files_sha"] == "55be0610"
    assert "operator-provided" in ev["routine"]["author"]
    assert ev["shift"]["harness"]["calls"] == 0 and "off" in ev["shift"]["harness"]["llm"]
    assert any("champion" in m for m in log)


@needs_champion
def test_reach_left_on_mock_measures_the_motion(bench):
    bench.home()
    q0 = _settled_q(bench)
    r, _ = _run(bench, "reach-left")
    assert r["success"], r["detail"]
    mv = r["evidence"]["motion"]
    assert len(mv["moves"]) == 2 and all(m["tcp_error_m"] < R.TCP_TOL_M for m in mv["moves"])
    hover = np.asarray(mv["hover_pose"][:3])
    start = np.asarray(mv["start_tcp"])
    assert np.linalg.norm(hover - start) > 0.1   # a real move: ~14 cm
    assert all(len(m["samples"]) >= 3 for m in mv["moves"])   # measured while the champion watched
    assert np.allclose(bench.refresh().left.q, q0, atol=2e-3)
    mons = [d for d in r["evidence"]["decisions"] if d["hook"] == "monitor"]
    assert any(d["stage"] == "approach the hover pose" for d in mons)
    assert any(d["sensors"]["left_arm_moving"] for d in mons)


@needs_champion
def test_reach_refuses_to_start_far_from_ready(bench):
    bench.home()
    bench.left.move_joints(np.array([0.6, 0.55, 0.573, 0.2, 0.0, 0.0]), duration=0.3)
    q = _settled_q(bench)
    r, _ = _run(bench, "reach-left")
    assert not r["success"] and "not started" in r["detail"] and "home it" in r["detail"]
    assert np.allclose(bench.refresh().left.q, q, atol=1e-5)
    bench.home()


@needs_champion
def test_failed_attempts_get_champion_decisions_and_harness_triggers(bench, monkeypatch):
    bench.home()
    monkeypatch.setattr(R, "HOVER_OFFSET", (1.5, 0.0, 0.0))   # 1.5 m forward: no IK solution
    q = _settled_q(bench)
    r, _ = _run(bench, "reach-left")
    assert not r["success"] and "failed 3 times" in r["detail"]
    decs = [d for d in r["evidence"]["decisions"] if d["hook"] == "decide"]
    assert [d["answer"]["action"] for d in decs] == ["REGRASP", "REPLAN_TO_OBSERVED"]
    assert [d["answer"]["reflex"] for d in decs] == ["generic:reach/no_ik:regrasp", "generic:reach/no_ik:look_again"]
    assert decs[0]["harness"] == {"trigger": None}
    assert decs[1]["harness"]["trigger"] == "repeat" and decs[1]["harness"]["skipped"] == "no_key"
    assert [a["n"] for a in r["evidence"]["attempts"]] == [1, 2, 3]
    assert np.allclose(bench.refresh().left.q, q, atol=1e-5)   # nothing reachable: nothing moved


@needs_champion
def test_stop_during_reach_cancels_and_sends_nothing_more(bench):
    bench.home()
    t_stop = time.monotonic() + 1.2
    r, _ = _run(bench, "reach-left", cancelled=lambda: time.monotonic() > t_stop)
    assert not r["success"] and "stopped by the operator" in r["detail"] and r["evidence"]["cancelled"]
    st = bench.refresh()
    assert st.left.mode == "hold" and st.left.motion_id is None
    q1 = st.left.q.copy()
    time.sleep(0.4)
    st2 = bench.refresh()
    assert st2.left.mode == "hold" and st2.left.motion_id is None   # no command after the stop
    assert np.allclose(st2.left.q, q1, atol=1e-3)                    # only the servo settling on the held pose
    assert not np.allclose(q1, bench.description.arms["left"].home, atol=1e-3)   # stopped mid-move, held there
    bench.home()


class _ScriptedLibrary:
    """TEST DOUBLE (not the champion): a sure hand for the first `hand_ticks` monitor ticks, then clear."""

    version, build = "test-double", "scripted"

    def __init__(self, hand_ticks: int):
        self.n, self.hand_ticks = 0, hand_ticks

    def monitor(self, frames, sensors, stage):
        if stage.startswith("look"):
            return {"probs": {"CONTINUE": 1.0, "PAUSE": 0.0, "ABORT_STAGE": 0.0}, "hand": 0.0, "confident": True}
        self.n += 1
        h = 0.95 if 2 <= self.n < 2 + self.hand_ticks else 0.0
        return {"probs": {"CONTINUE": 1 - h, "PAUSE": h, "ABORT_STAGE": 0.0}, "hand": h, "confident": True}

    def hold(self, frames, sensors, stage):
        return {"hand": 0.0, "confident": True}

    def decide(self, *a):
        return None

    def default_decide(self, *a):
        return {"action": "GIVE_UP", "reflex": "test:give_up"}

    def take_errors(self):
        return {}


class _DoubleChampion:
    module = "test-double"

    def __init__(self, lib):
        self.lib = lib

    def make(self, sup):
        return self.lib


@needs_champion
def test_routine_pauses_on_a_sure_hand_and_resumes_from_the_measured_pose(bench):
    bench.home()
    lib = _ScriptedLibrary(hand_ticks=1)
    shift = Shift(_DoubleChampion(lib), H.load(), task="reach-left", routine=R.BenchRoutine(bench, "t/1"), bench=bench,
                  frame=_frame(bench), cancelled=_never, emit=lambda m: None, job_id="t", station="test",
                  procedure="test")
    ev: dict = {}
    res = R.TASKS["reach-left"].run(shift, bench, ev)
    assert res["success"], res["detail"]
    first = ev["motion"]["moves"][0]
    assert len(first["pauses"]) == 1 and first["pauses"][0]["clear"] and len(first["segments"]) == 2
    held = np.asarray(first["pauses"][0]["held_q"])
    assert np.allclose(first["segments"][1]["from_q"], held, atol=5e-3)   # resumed from where it held
    assert shift.hand_seen and [d["hook"] for d in shift.trace].count("hold") >= 2


# ---------------------------------------------------------------------------------------------------- harness
@needs_champion
def test_harness_settings_prompt_and_triggers():
    h = H.load()
    assert h.files_sha == "55be0610"
    assert h.settings["escalate_below"] == 0.55 and h.settings["max_calls_per_shift"] == 6
    assert h.settings["repeat_family_after"] == 2 and h.settings["accept_band"] == [0.35, 0.65]
    agent = (A.assets_root() / "notes/AGENT.md").read_text().strip()
    assert h.system.startswith(agent) and "# Realtime: on the floor during a shift" in h.system
    s = h.settings
    assert H.decide_trigger(s, None, []) == "error"
    assert H.decide_trigger(s, {"action": "GIVE_UP", "confident": False}, []) == "give_up"
    assert H.decide_trigger(s, {"action": "REGRASP", "confident": False}, []) == "low"
    assert H.decide_trigger(s, {"action": "REGRASP", "confident": True}, []) is None
    atts = [{"n": 1, "success": False, "reason": "stopped 12 mm short"}, {"n": 2, "success": False,
                                                                           "reason": "stopped 31 mm short"}]
    assert H.decide_trigger(s, {"action": "REGRASP", "confident": True}, atts) == "repeat"
    assert H.parse_reply('```json\n{"action": "wait-clear", "why": "a hand"}\n```', H.DECIDE_ACTIONS)["action"] == \
        "WAIT_CLEAR"


class _FakeGateway(http.server.BaseHTTPRequestHandler):
    """Stands in for the LLM gateway: records the request, answers with a fixed typed reply."""

    seen: list = []
    answer = '{"action": "GIVE_UP", "why": "the hover pose is out of reach in every frame"}'

    def do_POST(self):  # noqa: N802
        body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        type(self).seen.append({"auth": self.headers.get("Authorization"), "body": body})
        out = json.dumps({"model": body["model"], "choices": [{"message": {"content": type(self).answer}}],
                          "usage": {"prompt_tokens": 10, "completion_tokens": 5, "total_tokens": 15}}).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(out)))
        self.end_headers()
        self.wfile.write(out)

    def log_message(self, *a):
        pass


@pytest.fixture
def gateway(monkeypatch):
    _FakeGateway.seen = []
    srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), _FakeGateway)
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    monkeypatch.setenv(H.API_ENV, "openai")
    monkeypatch.setenv(H.KEY_ENV, "test-key-not-a-secret")
    monkeypatch.setenv(H.URL_ENV, f"http://127.0.0.1:{srv.server_address[1]}/v1")
    yield _FakeGateway
    srv.shutdown()


@needs_champion
def test_escalation_reaches_jane_and_her_step_is_applied(bench, monkeypatch, gateway):
    bench.home()
    monkeypatch.setattr(R, "HOVER_OFFSET", (1.5, 0.0, 0.0))
    r, log = _run(bench, "reach-left")
    assert not r["success"] and r["detail"].startswith("jane gave up after attempt 2")
    decs = [d for d in r["evidence"]["decisions"] if d["hook"] == "decide"]
    assert decs[1]["harness"]["trigger"] == "repeat" and decs[1]["harness"]["ok"] and decs[1]["applied"] == "GIVE_UP"
    assert decs[1]["answer"]["action"] == "REPLAN_TO_OBSERVED"   # what the champion had chosen, kept in the record
    assert len(gateway.seen) == 1
    req = gateway.seen[0]
    assert req["auth"] == "Bearer test-key-not-a-secret"
    body = req["body"]
    assert body["model"] == "claude-opus-5-5" and body["reasoning_effort"] == "high"
    assert body["messages"][0]["content"] == H.load().system
    user = body["messages"][1]["content"]
    assert "the same failure came back on attempt 2" in user[0]["text"]
    assert "unreachable for the left arm" in user[0]["text"] and '"fast_layer"' in user[0]["text"]
    imgs = [c for c in user if c["type"] == "image_url"]
    assert len(imgs) == 3 and imgs[0]["image_url"]["url"].startswith("data:image/jpeg;base64,")
    assert "test-key-not-a-secret" not in json.dumps(r)
    assert any(m.startswith("Jane: GIVE_UP") for m in log)
    # the Veil: nothing Jane is sent says simulated / mock / twin, names a path or the lineage machinery ...
    assert veil.lint(body["messages"][0]["content"] + user[0]["text"]) == []
    assert '"station": "OpenYAM bench, two arms"' in user[0]["text"]
    # ... while the operator's evidence keeps the honest labels
    assert r["evidence"]["simulated"] is True and r["evidence"]["backend"] == "mock"


# ---------------------------------------------------------------------------------------------------- chat
STATE = {"connected": True, "mode": "mock", "preview": False, "armed": False, "stopped": False, "busy": False,
         "arms": {"left": {"q": [0, 0.55, 0.573, 0.2, 0, 0], "gripper": {"position": 0.044}, "mode": "hold"}},
         "cameras": [{"name": "top", "live": True}], "events": [],
         "jane": {"job": {"id": "j1", "task": "reach-left", "status": "failed", "detail": "x", "log": [],
                          "evidence": {"decisions": [{"hook": "decide", "failure": "trajectory timeout (approach)",
                                                      "applied": "REPLAN_TO_OBSERVED", "harness": {"trigger": None}}],
                                       "shift": {"questions": {"monitor:champion": 9}}}}}}


def test_reply_offline_is_factual_and_never_moves():
    out = jane.reply("what can you do?", STATE)
    assert "clear-check" in out and "fixed rules" in out and "never moves the robot" in out
    out = jane.reply("why did the last job fail?", STATE)
    assert "reach-left is failed" in out and "REPLAN_TO_OBSERVED" in out
    out = jane.reply("hello", STATE)
    assert "connected" in out and "disarmed" in out


@needs_champion
def test_veil_vocabulary_is_pinned_and_fails_closed(monkeypatch):
    assert veil.lint(H.load().system) == []   # AGENT.md + the realtime skill are clean, as jane-hegemon CI requires
    for word in ("simulation", "MuJoCo", "the twin", "mock", "episode", "the exam", "harness", "lineage", "seed",
                 "rendered", "/srv/openyam/bench/portal-assets/jane/x.json", "champion"):
        assert veil.lint(f"the bench is a {word} today"), word
    assert veil.lint("generic:reach/no_ik:regrasp after 1/3 s at 12/12") == []
    assert veil.scrub_text("withheld:T1.retry: no ball found in /srv/x/y/z.png") == "no ball found in z.png"
    rt = H.Realtime(H.load(), H.Gateway())
    monkeypatch.setenv(H.API_ENV, "openai")
    monkeypatch.setenv(H.KEY_ENV, "k")
    out = rt.ask("the arm is in the simulation", [], H.DECIDE_ACTIONS)
    assert out["skipped"] == "veil" and out["veil"] == ["simulat"] and rt.n_calls == 0


def test_model_alias_and_effort_from_environment(monkeypatch):
    assert H.Gateway().model == "claude-opus-5-5" and H.Gateway().effort == "high"
    monkeypatch.setenv(H.MODEL_ENV, "opus")
    monkeypatch.setenv(H.EFFORT_ENV, "xhigh")
    assert H.Gateway().model == "opus" and H.Gateway().effort == "xhigh"
    monkeypatch.setenv(H.EFFORT_ENV, "low")   # only high / xhigh are allowed; anything else falls back to high
    assert H.Gateway().effort == "high"


@needs_champion
def test_reply_uses_the_model_when_configured(gateway, monkeypatch):
    monkeypatch.setenv(H.MODEL_ENV, "opus")
    gateway.answer = "The left arm is holding at the ready pose."
    out = jane.reply("where is the left arm?", STATE)
    assert out == "The left arm is holding at the ready pose."
    body = gateway.seen[0]["body"]
    assert body["messages"][0]["content"].startswith(H.load().system) and "# Bench chat" in \
        body["messages"][0]["content"]
    assert "where is the left arm?" in body["messages"][1]["content"][0]["text"]
    assert body["model"] == "opus"
    sent = body["messages"][0]["content"] + body["messages"][1]["content"][0]["text"]
    assert veil.lint(sent) == [] and '"mode"' not in sent and "preview" not in sent
    assert "REPLAN_TO_OBSERVED" in sent   # the last job's decision is there, in Jane's words


@needs_champion
def test_reply_does_not_send_forbidden_words(gateway):
    out = jane.reply("is the simulation running?", STATE)
    assert gateway.seen == [] and "Not sent to Jane's language model" in out and "(simulat)" in out


@needs_champion
def test_loading_leaves_the_pinned_tree_as_shipped():
    root = A.assets_root()
    assert not (root / "seed-library/library/__pycache__").exists()
    assert not [p for p in root.rglob("*") if p.suffix in (".tmp", ".pyc")]
