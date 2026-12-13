"""Portal web app: auth, request guards, every endpoint of the contract, late binding, the
service CLI. FastAPI TestClient with test doubles (tests/test_portal_app_support.py)."""

from __future__ import annotations

import io
import json
import logging
import os
import stat
import sys
import zipfile

import numpy as np
import pytest
from fastapi.testclient import TestClient

from openyam_bench.portal.app import PortalConfig, create_app, load_operator_key, operator_link

from .test_portal_app_support import FakeCapture, FakeDoctor, FakeJane, FakeRuntime, wait_for

BASE = "http://127.0.0.1:8787"
JSON = {"content-type": "application/json"}
KEY = "k" * 43


def build(tmp_path, *, mode="mock", preview=False, host="127.0.0.1", key=None, web_dir=None, **kw):
    cfg = PortalConfig(mode=mode, preview=preview, host=host, root=tmp_path / "root", allow_hosts=kw.pop("allow_hosts", ()))
    rt = kw.pop("runtime", None) or FakeRuntime(mode=mode)
    cap = kw.pop("capture", None) or FakeCapture(tmp_path)
    jane = kw.pop("jane", None) or FakeJane()
    doctor = kw.pop("doctor", None) or FakeDoctor()
    app = create_app(cfg, runtime=rt, capture=cap, jane=jane, doctor=doctor, operator_key=key,
                     web_dir=web_dir if web_dir is not None else tmp_path / "no-web", **kw)
    return app, rt, cap, jane, doctor


@pytest.fixture
def sim(tmp_path):
    app, rt, cap, jane, doctor = build(tmp_path)
    with TestClient(app, base_url=BASE) as c:
        assert wait_for(lambda: c.get("/api/state").json()["connected"])
        yield c, rt, cap, jane, doctor


@pytest.fixture
def hw(tmp_path):
    app, rt, cap, jane, doctor = build(tmp_path, mode="anvil", key=KEY)
    with TestClient(app, base_url=BASE) as c:
        yield c, rt, cap, jane, doctor


def post(c, path, body=None, **kw):
    return c.post(path, content=json.dumps({} if body is None else body), headers={**JSON, **kw.pop("headers", {})}, **kw)


def login(c, key=KEY):
    r = post(c, "/api/login", {"key": key})
    assert r.status_code == 200, r.text
    return r


# ------------------------------------------------------------------ health / state
def test_healthz_is_public_and_bland(hw):
    c, *_ = hw
    r = c.get("/healthz")
    assert r.status_code == 200
    body = r.json()
    assert body["ok"] is True and set(body) == {"ok", "service", "version", "uptime_s"}
    assert c.get("/healthz", headers={"host": "evil.example"}).status_code == 200


def test_state_shape(sim):
    c, rt, cap, jane, _ = sim
    s = c.get("/api/state").json()
    for k in ("connected", "mode", "epoch", "detail", "arms", "seq", "cameras", "preview", "armed", "stopped", "busy",
              "session", "jane", "doctor", "events"):
        assert k in s, k
    assert s["connected"] is True and s["mode"] == "mock" and s["epoch"] == rt.epoch
    assert s["preview"] is False and s["armed"] is False and s["stopped"] is False and s["busy"] is False
    assert s["session"] is None and s["doctor"] is None
    assert set(s["arms"]) == {"left", "right"} and len(s["arms"]["left"]["q"]) == 6 and len(s["arms"]["left"]["tcp"]) == 7
    assert {"library", "harness", "ready", "detail", "tasks", "job"} <= set(s["jane"])
    assert s["jane"]["ready"] is True and [t["id"] for t in s["jane"]["tasks"]] == ["wave", "pour"] and s["jane"]["job"] is None
    assert [cam["name"] for cam in s["cameras"]] == ["top", "wrist_l", "wrist_r"]
    assert s["events"] and s["events"][-1]["at"] >= s["events"][0]["at"]
    assert s["services"]["runtime"]["available"] is True
    assert s["controls"]["lease_ttl_ms"] == 3000
    assert c.get("/api/state").headers["cache-control"] == "no-store"


def test_state_is_strict_json(tmp_path):
    rt = FakeRuntime()
    rt.extra = {"detail": "numpy", "seq": np.int64(5), "weird": np.array([1.0, np.nan, np.inf])}
    app, *_ = build(tmp_path, runtime=rt)
    with TestClient(app, base_url=BASE) as c:
        raw = c.get("/api/state").text
    assert "NaN" not in raw and "Infinity" not in raw
    s = json.loads(raw)
    assert s["weird"] == [1.0, None, None] and s["seq"] == 5


# ------------------------------------------------------------------ auth
def test_operator_key_required_for_anvil(hw):
    c, *_ = hw
    assert c.get("/api/state").status_code == 401
    assert c.get("/api/datasets").status_code == 401
    assert c.get("/api/cameras/top.jpg").status_code == 401
    assert post(c, "/api/controls/stop").status_code == 401
    assert c.get("/api/auth").json() == {"required": True, "authenticated": False, "preview": False}
    r = post(c, "/api/login", {"key": "wrong-key-wrong-key"})
    assert r.status_code == 401 and r.json() == {"detail": "Wrong operator key"}
    r = login(c)
    cookie = r.headers["set-cookie"].lower()
    assert "httponly" in cookie and "samesite=strict" in cookie and "path=/" in cookie
    assert KEY not in r.headers["set-cookie"]
    assert c.get("/api/state").status_code == 200
    assert c.get("/api/auth").json()["authenticated"] is True
    assert post(c, "/api/logout").status_code == 200
    assert c.get("/api/state").status_code == 401


def test_bearer_key_for_scripts(hw):
    c, *_ = hw
    assert c.get("/api/state", headers={"authorization": f"Bearer {KEY}"}).status_code == 200
    assert c.get("/api/state", headers={"authorization": "Bearer nope"}).status_code == 401


def test_key_file_created_0600_and_reused(tmp_path):
    cfg = PortalConfig(mode="anvil", root=tmp_path / "r")
    k1 = load_operator_key(cfg)
    path = tmp_path / "r" / "operator.key"
    assert path.read_text().strip() == k1 and len(k1) >= 32
    assert stat.S_IMODE(path.stat().st_mode) == 0o600
    assert load_operator_key(cfg) == k1
    app = create_app(cfg, runtime=FakeRuntime(mode="anvil"), capture=FakeCapture(tmp_path), jane=FakeJane(), doctor=FakeDoctor())
    with TestClient(app, base_url=BASE) as c:
        assert c.get("/api/state").status_code == 401
        assert c.get("/api/state", headers={"authorization": f"Bearer {k1}"}).status_code == 200


def test_token_file(tmp_path):
    tf = tmp_path / "tok"
    tf.write_text("s3cret-s3cret-s3cret\n")
    os.chmod(tf, 0o600)
    cfg = PortalConfig(mode="anvil", root=tmp_path / "r", token_file=tf)
    assert load_operator_key(cfg) == "s3cret-s3cret-s3cret"
    assert not (tmp_path / "r" / "operator.key").exists()
    tf.write_text("short")
    with pytest.raises(ValueError):
        load_operator_key(cfg)


def test_auth_matrix(tmp_path):
    assert PortalConfig(mode="mock").auth_required is False
    assert PortalConfig(mode="mujoco", host="localhost").auth_required is False
    assert PortalConfig(mode="anvil").auth_required is True
    assert PortalConfig(mode="mock", host="0.0.0.0").auth_required is True
    assert PortalConfig(mode="mock", host="0.0.0.0", preview=True).auth_required is False
    with pytest.raises(ValueError):
        PortalConfig(mode="anvil", preview=True)
    with pytest.raises(ValueError):
        PortalConfig(mode="isaac")


def test_preview_is_sim_only_and_keyless(tmp_path):
    app, rt, *_ = build(tmp_path, preview=True, host="0.0.0.0")
    with TestClient(app, base_url="http://portal.preview.internal") as c:
        s = c.get("/api/state").json()
        assert s["preview"] is True
        r = post(c, "/api/doctor", {"fix": False})
        assert r.status_code == 403 and "discovery" in r.json()["detail"]
        rt.mode = "anvil"  # a misconfigured runtime must never surface in preview
        s = c.get("/api/state").json()
        assert s["connected"] is False and s["arms"] == {}
        assert post(c, "/api/controls/arm", {"epoch": rt.epoch}).status_code == 409
    cfg = PortalConfig(mode="mock", preview=True)
    cfg.mode = "anvil"  # even a config mutated after validation is refused
    with pytest.raises(ValueError):
        create_app(cfg, runtime=rt)


# ------------------------------------------------------------------ request guards
def test_post_requires_json(sim):
    c, *_ = sim
    assert c.post("/api/controls/stop", content="{}", headers={"content-type": "text/plain"}).status_code == 415
    assert c.post("/api/controls/stop", data={"a": "b"}).status_code == 415
    assert c.post("/api/controls/stop").status_code == 415
    r = c.post("/api/controls/arm", content="{not json", headers=JSON)
    assert r.status_code == 400 and isinstance(r.json()["detail"], str)
    r = c.post("/api/controls/arm", content="[1,2]", headers=JSON)
    assert r.status_code == 400 and r.json()["detail"] == "Body must be a JSON object"
    assert post(c, "/api/controls/stop").status_code == 200


def test_cross_origin_posts_refused(sim):
    c, *_ = sim
    r = post(c, "/api/controls/stop", headers={"origin": "http://evil.example"})
    assert r.status_code == 403 and r.json()["detail"] == "Cross-origin request refused"
    assert post(c, "/api/controls/stop", headers={"sec-fetch-site": "cross-site"}).status_code == 403
    assert post(c, "/api/controls/stop", headers={"sec-fetch-site": "same-site"}).status_code == 403
    assert post(c, "/api/controls/stop", headers={"origin": "null"}).status_code == 403
    ok = post(c, "/api/controls/stop", headers={"origin": BASE, "sec-fetch-site": "same-origin"})
    assert ok.status_code == 200


def test_dns_rebinding_host_refused_on_loopback(sim):
    c, *_ = sim
    r = c.get("/api/state", headers={"host": "evil.example:8787"})
    assert r.status_code == 403
    assert c.get("/api/state", headers={"host": "localhost:8787"}).status_code == 200


def test_allow_host_for_a_proxy(tmp_path):
    app, *_ = build(tmp_path, allow_hosts=("portal.lab.internal",))
    with TestClient(app, base_url="http://portal.lab.internal") as c:
        assert c.get("/api/state").status_code == 200
        assert post(c, "/api/controls/stop", headers={"origin": "https://portal.lab.internal"}).status_code == 200


def test_get_never_mutates(sim):
    c, rt, cap, jane, doctor = sim
    for path in ("/api/controls/stop", "/api/controls/arm", "/api/controls/jog", "/api/session/start", "/api/session/stop",
                 "/api/reconnect", "/api/doctor", "/api/jane/run", "/api/jane/chat", "/api/datasets/ds-1/archive"):
        assert c.get(path).status_code in (404, 405), path
    s = c.get("/api/state").json()
    assert s["stopped"] is False and cap.calls == [] and doctor.calls == [] and jane.runs == [] and rt.reconnects == 0
    assert rt.fake_bench.motion_calls() == []


def test_cross_origin_websocket_refused(sim):
    from starlette.websockets import WebSocketDisconnect

    c, *_ = sim
    with pytest.raises(WebSocketDisconnect) as e:
        with c.websocket_connect("/ws", headers={"origin": "http://evil.example"}):
            pass
    assert e.value.code == 1008


def test_security_headers_and_static_ui(tmp_path):
    web = tmp_path / "web"
    web.mkdir()
    (web / "index.html").write_text("<!doctype html><title>ui</title>")
    (web / "app.js").write_text("console.log(1)")
    app, *_ = build(tmp_path, web_dir=web)
    with TestClient(app, base_url=BASE) as c:
        r = c.get("/")
        assert r.status_code == 200 and "<title>ui</title>" in r.text
        assert "script-src 'self'" in r.headers["content-security-policy"]
        assert r.headers["x-content-type-options"] == "nosniff" and r.headers["referrer-policy"] == "no-referrer"
        assert c.get("/app.js").status_code == 200
        r = c.get("/api/nope")
        assert r.status_code == 404 and r.json() == {"detail": "Not found"}
        assert c.get("/api/state").status_code == 200


def test_fallback_page_without_ui(sim):
    c, *_ = sim
    r = c.get("/")
    assert r.status_code == 200 and "not installed" in r.text


# ------------------------------------------------------------------ cameras
def test_camera_jpeg_fresh_stale_unknown(sim):
    c, rt, *_ = sim
    r = c.get("/api/cameras/top.jpg")
    assert r.status_code == 200 and r.headers["content-type"] == "image/jpeg" and r.content.startswith(b"\xff\xd8")
    assert r.headers["cache-control"] == "no-store" and r.headers["x-camera-seq"] == "7"
    rt.fresh["wrist_l"] = False
    r = c.get("/api/cameras/wrist_l.jpg")
    assert r.status_code == 503 and "no fresh frame" in r.json()["detail"]
    assert c.get("/api/cameras/../../etc/passwd.jpg").status_code == 404
    assert c.get("/api/cameras/side.jpg").status_code == 404


# ------------------------------------------------------------------ controls over HTTP
def test_controls_flow_over_http(sim):
    c, rt, *_ = sim
    assert post(c, "/api/controls/jog", {"epoch": rt.epoch, "side": "left", "joint": 1, "delta": 0.05}).status_code == 409
    r = post(c, "/api/controls/arm", {"epoch": rt.epoch, "client": "tab-1"})
    assert r.status_code == 200 and r.json()["armed"] is True
    r = post(c, "/api/controls/heartbeat", {"epoch": rt.epoch, "client": "tab-1"})
    assert r.status_code == 200 and r.json()["lease_ms"] > 0
    r = post(c, "/api/controls/jog", {"epoch": rt.epoch, "side": "left", "joint": 1, "delta": 0.05, "client": "tab-1", "request_id": "p1"})
    assert r.status_code == 200 and r.json()["motion"]["left"]["target"]
    r = post(c, "/api/controls/jog", {"epoch": rt.epoch, "side": "left", "joint": 9, "delta": 0.05, "client": "tab-1"})
    assert r.status_code == 400 and isinstance(r.json()["detail"], str)
    s = c.get("/api/state").json()
    assert s["armed"] is True and s["busy"] is True
    r = post(c, "/api/controls/stop")  # no epoch needed
    assert r.status_code == 200 and r.json()["stopped"] is True and "not a safety-rated" in r.json()["detail"]
    s = c.get("/api/state").json()
    assert s["stopped"] is True and s["armed"] is False
    r = post(c, "/api/controls/reset", {"epoch": rt.epoch})
    assert r.json()["stopped"] is False and r.json()["armed"] is False
    assert post(c, "/api/controls/home", {"epoch": rt.epoch, "side": "both"}).status_code == 409
    assert post(c, "/api/controls/teleport", {"epoch": rt.epoch}).status_code == 404


def test_gripper_and_home_over_http(sim):
    c, rt, *_ = sim
    post(c, "/api/controls/arm", {"epoch": rt.epoch})
    assert post(c, "/api/controls/gripper", {"epoch": rt.epoch, "side": "right", "action": "close"}).status_code == 200
    assert post(c, "/api/controls/home", {"epoch": rt.epoch, "side": "left"}).status_code == 200
    assert post(c, "/api/controls/disarm", {}).json()["armed"] is False
    names = rt.fake_bench.names()
    assert "gripper.close" in names and "move_joints" in names


def test_reconnect_disarms_and_reconnects(sim):
    c, rt, *_ = sim
    post(c, "/api/controls/arm", {"epoch": rt.epoch})
    r = post(c, "/api/reconnect")
    assert r.status_code == 200 and rt.reconnects == 1
    s = r.json()
    assert s["armed"] is False and s["epoch"] == "epoch-2"
    assert any("Reconnect" in e["message"] for e in s["events"])


# ------------------------------------------------------------------ sessions and datasets
def test_recording_session_and_datasets(sim, tmp_path):
    c, rt, cap, *_ = sim
    assert post(c, "/api/session/start", {"task": ""}).status_code == 400
    r = post(c, "/api/session/start", {"task": "pour water"})
    assert r.status_code == 200 and r.json()["status"] == "recording"
    assert c.get("/api/state").json()["session"]["task"] == "pour water"
    r = post(c, "/api/session/start", {"task": "again"})
    assert r.status_code == 409 and "already recording" in r.json()["detail"]
    assert post(c, "/api/session/stop").json()["status"] == "saving"
    assert post(c, "/api/session/stop").status_code == 409
    ds = c.get("/api/datasets").json()
    assert ds[0]["id"] == "ds-1"
    r = post(c, "/api/datasets/ds-1/archive", {"archived": True})
    assert r.status_code == 200 and cap.items["ds-1"]["archived"] is True
    assert post(c, "/api/datasets/ds-1/archive", {"archived": "yes"}).status_code == 400
    assert post(c, "/api/datasets/missing/archive", {"archived": True}).status_code == 404
    r = c.get("/api/datasets/ds-1/export")
    assert r.status_code == 200 and r.headers["content-type"] == "application/zip"
    assert "ds-1.zip" in r.headers["content-disposition"]
    assert zipfile.ZipFile(io.BytesIO(r.content)).read("manifest.json")
    assert c.get("/api/datasets/missing/export").status_code == 404
    assert c.get("/api/datasets/..%2F..%2Fetc/export").status_code in (400, 404)
    assert c.get("/api/datasets/.hidden/export").status_code == 400
    assert rt.fake_bench.motion_calls() == []  # recording never needs or causes motion


# ------------------------------------------------------------------ doctor
def test_doctor_probe_and_fix(sim):
    c, rt, cap, jane, doctor = sim
    assert post(c, "/api/doctor", {"host": "8.8.8.8", "fix": False}).status_code == 400
    assert post(c, "/api/doctor", {"host": "anvil.example.com", "fix": False}).status_code == 400
    assert post(c, "/api/doctor", {"host": "192.168.1.20", "fix": "yes"}).status_code == 400
    assert post(c, "/api/doctor", {"fix": True, "mapping": {"side": "/x"}}).status_code == 400
    r = post(c, "/api/doctor", {"host": "192.168.1.20", "fix": True, "mapping": {"top": "/cam_top/image_raw/compressed"}})
    assert r.status_code == 200 and r.json()["ready"] is False
    call = doctor.calls[-1]
    assert call["scan"] is False and call["fix"] is True and call["host"] == "192.168.1.20"
    assert call["mapping"] == {"top": "/cam_top/image_raw/compressed"}
    assert str(call["config"]).endswith("bench.json")
    s = c.get("/api/state").json()
    assert s["doctor"]["checks"][0]["status"] == "error"
    assert any("Doctor fix: not ready" in e["message"] for e in s["events"])
    assert rt.fake_bench.motion_calls() == []


# ------------------------------------------------------------------ Jane
def test_jane_chat_cannot_move(sim):
    c, rt, cap, jane, _ = sim
    assert post(c, "/api/jane/chat", {"message": ""}).status_code == 400
    r = post(c, "/api/jane/chat", {"message": "move the left arm up"})
    assert r.status_code == 200 and r.json() == {"reply": "echo: move the left arm up"}
    msg, ctx = jane.replies[-1]
    assert ctx["connected"] is True and "jane" in ctx and "arms" in ctx
    assert all(not hasattr(v, "move_joints") for v in ctx.values())
    assert rt.fake_bench.motion_calls() == [] and jane.runs == []


def test_jane_run_requires_explicit_arm_and_reports_job(sim):
    c, rt, cap, jane, _ = sim
    r = post(c, "/api/jane/run", {"task": "wave", "epoch": rt.epoch})
    assert r.status_code == 409 and jane.runs == []
    post(c, "/api/controls/arm", {"epoch": rt.epoch})
    r = post(c, "/api/jane/run", {"task": "wave", "epoch": rt.epoch})
    assert r.status_code == 200 and r.json()["status"] == "running"
    assert wait_for(lambda: c.get("/api/state").json()["jane"]["job"]["status"] == "succeeded")
    job = c.get("/api/state").json()["jane"]["job"]
    assert job["log"] == ["starting wave", "moved"] and "evidence" in job
    r = post(c, "/api/jane/cancel")
    assert r.status_code == 200 and r.json()["detail"] == "No task is running."


def test_jane_cancel_over_http(sim):
    c, rt, cap, jane, _ = sim
    jane.behavior = "loop_until_cancel"
    post(c, "/api/controls/arm", {"epoch": rt.epoch})
    post(c, "/api/jane/run", {"task": "wave", "epoch": rt.epoch})
    assert jane.started.wait(2)
    post(c, "/api/controls/heartbeat", {"epoch": rt.epoch})
    assert post(c, "/api/jane/cancel").status_code == 200
    assert wait_for(lambda: c.get("/api/state").json()["jane"]["job"]["status"] == "cancelled")


# ------------------------------------------------------------------ late binding
def test_missing_modules_degrade_honestly(tmp_path, monkeypatch):
    for name in ("openyam_bench.portal.runtime", "openyam_bench.portal.capture", "openyam_bench.jane", "openyam_bench.doctor"):
        monkeypatch.setitem(sys.modules, name, None)  # import raises ImportError
    cfg = PortalConfig(mode="mock", root=tmp_path / "root")
    app = create_app(cfg, web_dir=tmp_path / "no-web")
    with TestClient(app, base_url=BASE) as c:
        assert c.get("/healthz").status_code == 200
        assert wait_for(lambda: c.get("/api/state").json()["services"]["capture"]["state"] == "unavailable")
        s = c.get("/api/state").json()
        assert s["connected"] is False and "runtime unavailable" in s["detail"]
        assert s["services"]["runtime"]["available"] is False
        assert s["jane"]["ready"] is False and s["jane"]["tasks"] == [] and s["services"]["jane"]["available"] is False
        assert s["services"]["doctor"]["available"] is False
        assert post(c, "/api/controls/arm", {"epoch": ""}).status_code == 409
        assert post(c, "/api/controls/stop").json()["sent"] is False
        assert post(c, "/api/session/start", {"task": "x"}).status_code == 503
        assert post(c, "/api/jane/chat", {"message": "hi"}).status_code == 503
        assert post(c, "/api/doctor", {"fix": False}).status_code == 503
        assert c.get("/api/cameras/top.jpg").status_code == 503
        assert post(c, "/api/reconnect").status_code == 503


def test_runtime_factory_is_used_and_closed(tmp_path):
    made = []

    def factory(cfg):
        rt = FakeRuntime(mode=cfg.mode)
        made.append(rt)
        return rt

    cfg = PortalConfig(mode="mujoco", root=tmp_path / "root")
    app = create_app(cfg, runtime_factory=factory, capture=FakeCapture(tmp_path), jane=FakeJane(), doctor=FakeDoctor(),
                     web_dir=tmp_path / "no-web")
    with TestClient(app, base_url=BASE) as c:
        assert wait_for(lambda: c.get("/api/state").json()["connected"])
        assert made[0].started == 1
    assert made[0].closed == 1


def test_jane_placeholder_module_is_not_ready(tmp_path, monkeypatch):
    import types

    monkeypatch.setitem(sys.modules, "openyam_bench.jane", types.ModuleType("openyam_bench.jane"))
    cfg = PortalConfig(mode="mock", root=tmp_path / "root")
    app = create_app(cfg, runtime=FakeRuntime(), capture=FakeCapture(tmp_path), doctor=FakeDoctor(), web_dir=tmp_path / "no-web")
    with TestClient(app, base_url=BASE) as c:
        s = c.get("/api/state").json()
        assert s["jane"]["ready"] is False and "not ready" in s["jane"]["detail"]


# ------------------------------------------------------------------ secrets never logged
def test_operator_key_never_logged(tmp_path, caplog):
    caplog.set_level(logging.DEBUG)
    cfg = PortalConfig(mode="anvil", root=tmp_path / "root")
    app = create_app(cfg, runtime=FakeRuntime(mode="anvil"), capture=FakeCapture(tmp_path), jane=FakeJane(), doctor=FakeDoctor(),
                     web_dir=tmp_path / "no-web")
    key = (tmp_path / "root" / "operator.key").read_text().strip()
    with TestClient(app, base_url=BASE) as c:
        post(c, "/api/login", {"key": "bad-bad-bad-bad-bad"})
        login(c, key)
        s = c.get("/api/state").json()
        post(c, "/api/controls/stop")
    assert key not in caplog.text
    assert key not in json.dumps(s)


# ------------------------------------------------------------------ CLI
def test_cli_parser_defaults():
    from openyam_bench.portal.__main__ import build_parser

    a = build_parser().parse_args([])
    assert (a.mode, a.preview, a.host, a.port, a.token_file) == ("mock", False, "127.0.0.1", 8787, None)
    assert str(a.root).endswith(".local/share/openyam-portal")


def test_cli_print_link(tmp_path, capsys):
    from openyam_bench.portal.__main__ import main

    root = tmp_path / "root"
    assert main(["--mode", "anvil", "--root", str(root), "--print-link"]) == 0
    out = capsys.readouterr().out.strip()
    key = (root / "operator.key").read_text().strip()
    assert out == f"http://127.0.0.1:8787/#key={key}"
    assert stat.S_IMODE(root.stat().st_mode) == 0o700
    assert main(["--mode", "anvil", "--root", str(root), "--print-link"]) == 0
    assert capsys.readouterr().out.strip() == out  # reused
    assert main(["--mode", "mock", "--preview", "--root", str(tmp_path / "p"), "--print-link"]) == 0
    assert capsys.readouterr().out.strip() == "http://127.0.0.1:8787/"
    assert not (tmp_path / "p" / "operator.key").exists()


def test_cli_rejects_preview_on_hardware(tmp_path, capsys):
    from openyam_bench.portal.__main__ import main

    assert main(["--mode", "anvil", "--preview", "--root", str(tmp_path)]) == 2
    assert "simulator only" in capsys.readouterr().err
    with pytest.raises(SystemExit):
        main(["--mode", "isaac"])


def test_operator_link_hosts():
    assert operator_link(PortalConfig(host="0.0.0.0", port=9000), "abc") == "http://127.0.0.1:9000/#key=abc"
    assert operator_link(PortalConfig(host="::1"), None) == "http://[::1]:8787/"


def test_cli_serves_and_stops(tmp_path):
    """The real entrypoint: binds, answers /healthz, exits 0 on SIGTERM. The runtime and capture
    modules are blocked so no backend workers start (unit scope); the service must still serve."""
    import signal
    import socket
    import subprocess
    import time
    import urllib.request

    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    env = {**os.environ, "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1"}
    code = ("import sys\n"
            "sys.modules['openyam_bench.portal.runtime'] = None\n"
            "sys.modules['openyam_bench.portal.capture'] = None\n"
            "from openyam_bench.portal.__main__ import main\n"
            f"sys.exit(main(['--mode', 'mock', '--port', '{port}', '--root', {str(tmp_path / 'root')!r}]))\n")
    p = subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env)
    try:
        body = None
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline and p.poll() is None:
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{port}/healthz", timeout=2) as r:
                    body = json.loads(r.read())
                    break
            except OSError:
                time.sleep(0.2)
        assert body is not None and body["ok"] is True, p.stdout.read().decode() if p.poll() is not None else "no answer"
        p.send_signal(signal.SIGTERM)
        rc = p.wait(timeout=40)
    finally:
        if p.poll() is None:
            p.kill()
            p.wait(5)
    out = p.stdout.read().decode()
    assert rc in (0, -signal.SIGTERM), out  # uvicorn re-raises SIGTERM after a graceful stop
    assert "listening on 127.0.0.1" in out and "Application shutdown complete" in out
    assert "#key=" not in out
