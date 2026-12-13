"""Hardware doctor and discovery against local fake vendor endpoints (loopback only, no real probes or scans)."""

from __future__ import annotations

import ipaddress
import json
import os
import subprocess
from pathlib import Path

import pytest

pytest.importorskip("PIL")
pytest.importorskip("fastapi")
pytest.importorskip("uvicorn")

from openyam_bench import discovery as D  # noqa: E402
from openyam_bench import doctor  # noqa: E402
from openyam_bench.server.anvil import AnvilBackend  # noqa: E402
from openyam_bench.server.anvil_web import AnvilWebBackend  # noqa: E402

from .test_portal_anvil_fakes import FakeAnvilWeb, closed_port, fake_rosbridge  # noqa: E402

CONTRACT_KEYS = {"ready", "host", "port", "arms", "cameras", "topics", "checks", "candidates"}
WINDOW = 0.8


@pytest.fixture
def fake():
    f = FakeAnvilWeb().start()
    yield f
    f.stop()


@pytest.fixture
def cfg(tmp_path) -> Path:
    return tmp_path / "root" / "bench.json"


def quiet_ports() -> dict[str, int]:
    """Default-port stand-ins that nothing listens on, so no test ever touches a real 8026/9090."""
    return {"anvil-web": closed_port(), "rosbridge": closed_port()}


def run(cfg: Path, fake: FakeAnvilWeb | None = None, **kw) -> dict:
    if fake is not None and "host" not in kw:
        kw["host"] = f"127.0.0.1:{fake.port}"
    kw.setdefault("ports", quiet_ports())
    kw.setdefault("window_s", WINDOW)
    return doctor.diagnose(config=cfg, **kw)


def check(r: dict, name: str) -> dict:
    found = [c for c in r["checks"] if c["name"] == name]
    assert found, f"no check {name!r} in {[c['name'] for c in r['checks']]}"
    return found[-1]


def errors(r: dict) -> list[str]:
    return [f"{c['name']}: {c['detail']}" for c in r["checks"] if c["status"] == "error"]


# -- targets ---------------------------------------------------------------------------
@pytest.mark.parametrize("host", ["192.168.1.20", "10.0.0.5", "172.16.4.2", "100.101.102.103", "127.0.0.1",
                                  "169.254.10.1", "::1", "fd00::5", "[fe80::1]", " 192.168.1.20 "])
def test_trusted_targets(host):
    assert ipaddress.ip_address(D.check_target(host))


@pytest.mark.parametrize("host, match", [
    ("devbox.local", "not an IP address"), ("example.com", "not an IP address"), ("", "no host"),
    ("8.8.8.8", "not a private"), ("1.1.1.1", "not a private"), ("2001:4860::8888", "not a private"),
    ("224.0.0.1", "multicast"), ("0.0.0.0", "unspecified"), ("255.255.255.255", "broadcast"),
    ("192.168.1.300", "not an IP address"),
])
def test_untrusted_targets_refused(host, match):
    with pytest.raises(ValueError, match=match):
        D.check_target(host)


def test_split_host_port():
    assert doctor.split_host_port("192.168.1.20") == ("192.168.1.20", None)
    assert doctor.split_host_port("192.168.1.20:8030") == ("192.168.1.20", 8030)
    assert doctor.split_host_port("[fd00::5]:8026") == ("fd00::5", 8026)
    assert doctor.split_host_port("fd00::5") == ("fd00::5", None)
    with pytest.raises(ValueError):
        doctor.split_host_port("192.168.1.20:http")


# -- scan helpers (no network) -----------------------------------------------------------
def test_scan_hosts_bounded_and_skips_own_address():
    hosts = D.scan_hosts([ipaddress.ip_interface("192.168.7.33/24")])
    assert len(hosts) == 253 and "192.168.7.33" not in hosts and hosts[0] == "192.168.7.1"
    wide = D.scan_hosts([ipaddress.ip_interface("10.20.30.40/8")])  # narrowed to the /24 around the address
    assert len(wide) == 253 and all(h.startswith("10.20.30.") for h in wide)
    assert len(D.scan_hosts(["192.168.1.5/24", "192.168.2.5/24"], max_hosts=300)) == 300


def test_local_networks_only_private_physical(monkeypatch):
    links = [
        {"ifname": "lo", "flags": ["LOOPBACK", "UP"], "addr_info": [{"family": "inet", "local": "127.0.0.1", "prefixlen": 8}]},
        {"ifname": "enp3s0", "flags": ["UP", "LOWER_UP"], "addr_info": [{"family": "inet", "local": "192.168.1.7", "prefixlen": 24}]},
        {"ifname": "eno2", "flags": ["UP"], "addr_info": [{"family": "inet", "local": "203.0.113.9", "prefixlen": 24}]},
        {"ifname": "wlp1", "flags": ["BROADCAST"], "addr_info": [{"family": "inet", "local": "10.1.1.2", "prefixlen": 24}]},
        {"ifname": "docker0", "flags": ["UP"], "addr_info": [{"family": "inet", "local": "172.17.0.1", "prefixlen": 16}]},
        {"ifname": "tailscale0", "flags": ["UP"], "addr_info": [{"family": "inet", "local": "100.64.1.2", "prefixlen": 32}]},
        {"ifname": "br-1234", "flags": ["UP"], "addr_info": [{"family": "inet", "local": "172.18.0.1", "prefixlen": 16}]},
        {"ifname": "enx001122", "flags": ["UP"], "addr_info": [{"family": "inet", "local": "10.42.0.1", "prefixlen": 24}]},
    ]
    calls = []

    def fake_run(cmd, **kw):
        calls.append((cmd, kw))
        return subprocess.CompletedProcess(cmd, 0, stdout=json.dumps(links), stderr="")

    monkeypatch.setattr(D.subprocess, "run", fake_run)
    nets = D.local_networks()
    assert [(n, str(i)) for n, i in nets] == [("enp3s0", "192.168.1.7/24"), ("enx001122", "10.42.0.1/24")]
    assert calls[0][0][:3] == ["ip", "-j", "-4"] and calls[0][1]["timeout"] <= 5


def test_neighbors_private_and_link_local_only(monkeypatch):
    rows = [
        {"dst": "192.168.1.20", "dev": "enp3s0", "lladdr": "aa:bb", "state": ["REACHABLE"]},
        {"dst": "169.254.33.7", "dev": "enx001122", "lladdr": "cc:dd", "state": ["STALE"]},
        {"dst": "192.168.1.99", "dev": "enp3s0", "state": ["FAILED"]},
        {"dst": "172.17.0.2", "dev": "docker0", "lladdr": "02:42", "state": ["REACHABLE"]},
        {"dst": "100.100.1.1", "dev": "tailscale0", "state": ["REACHABLE"]},
        {"dst": "8.8.8.8", "dev": "enp3s0", "state": ["REACHABLE"]},
    ]
    monkeypatch.setattr(D.subprocess, "run", lambda cmd, **kw: subprocess.CompletedProcess(cmd, 0, json.dumps(rows), ""))
    assert D.neighbors() == ["169.254.33.7", "192.168.1.20"]


def test_scan_extra_hosts(fake):
    found = D.scan(networks=[], extra_hosts=["127.0.0.1"], ports={"anvil-web": fake.port, "rosbridge": closed_port()})
    assert [(f["host"], f["port"], f["interface"]) for f in found] == [("127.0.0.1", fake.port, "anvil-web")]
    assert found[0]["identity"]["anvil_version"] == "2.2.0"
    with pytest.raises(ValueError):
        D.scan(networks=[], extra_hosts=["8.8.8.8"])
    assert fake.mutating_requests() == []


def test_local_hardware_reads_sysfs(tmp_path):
    net = tmp_path / "class" / "net"
    for name, typ, state, dev in (("can0", "280", "up", "devices/pci0000:00/0000:00:1c.0"),
                                  ("can1", "280", "down", "devices/pci0000:00/usb1/1-2"),
                                  ("eth0", "1", "up", "devices/pci0000:00/0000:00:1f.6")):
        d = net / name
        d.mkdir(parents=True)
        (d / "type").write_text(typ + "\n")
        (d / "operstate").write_text(state + "\n")
        target = tmp_path / dev
        target.mkdir(parents=True, exist_ok=True)
        os.symlink(target, d / "device")
    v4l = tmp_path / "class" / "video4linux" / "video0"
    v4l.mkdir(parents=True)
    (v4l / "name").write_text("Anvil 60FPS Camera\n")
    usbdev = tmp_path / "devices" / "pci0000:00" / "usb2" / "2-1"
    usbdev.mkdir(parents=True)
    os.symlink(usbdev, v4l / "device")
    hw = D.local_hardware(tmp_path)
    assert hw["can"] == [{"name": "can0", "state": "up", "bus": "pci"}, {"name": "can1", "state": "down", "bus": "usb"}]
    assert hw["video"] == [{"device": "/dev/video0", "name": "Anvil 60FPS Camera", "usb": True}]
    assert D.local_hardware(tmp_path / "missing") == {"can": [], "video": []}


@pytest.mark.parametrize("sources, mapping, ambiguous", [
    ({"pole_cam": {"role": "scene"}, "left_wrist_cam": {"role": "wrist", "link": "left_wrist_cam"},
      "right_wrist_cam": {"role": "wrist", "link": "right_wrist_cam"}},
     {"top": "pole_cam", "wrist_l": "left_wrist_cam", "wrist_r": "right_wrist_cam"}, {}),
    ({"chest": {"role": "scene"}, "head": {"role": "scene"}, "a": {"role": "wrist", "link": "left_link6"},
      "b": {"role": "wrist", "link": "right_link6"}},
     {"top": None, "wrist_l": "a", "wrist_r": "b"}, {"top": ["chest", "head"]}),
    ({"chest": {"role": "scene"}, "top_cam": {"role": "scene"}, "w1": {"role": "wrist"}, "w2": {"role": "wrist"}},
     {"top": "top_cam", "wrist_l": None, "wrist_r": None}, {"wrist_l": ["w1", "w2"], "wrist_r": ["w1", "w2"]}),
    ({"/cam_pole/image_raw/compressed": {}, "/cam_wrist_l/image_raw/compressed": {},
      "/cam_wrist_r/image_raw/compressed": {}},
     {"top": "/cam_pole/image_raw/compressed", "wrist_l": "/cam_wrist_l/image_raw/compressed",
      "wrist_r": "/cam_wrist_r/image_raw/compressed"}, {}),
])
def test_auto_map(sources, mapping, ambiguous):
    assert D.auto_map(sources) == (mapping, ambiguous)


# -- diagnose on the current stack (anvil-web) -------------------------------------------
def test_ready_bench_fix_writes_config_and_sends_nothing(fake, cfg):
    r = run(cfg, fake, fix=True)
    assert CONTRACT_KEYS <= set(r)
    assert r["ready"] is True, errors(r)
    assert r["host"] == "127.0.0.1" and r["port"] == fake.port and r["interface"] == "anvil-web"
    assert r["arms"] == {"left": True, "right": True}
    assert r["cameras"] == {"top": "pole_cam", "wrist_l": "left_wrist_cam", "wrist_r": "right_wrist_cam"}
    assert r["camera_live"] == {"top": True, "wrist_l": True, "wrist_r": True}
    assert sorted(r["topics"]) == ["left_wrist_cam", "pole_cam", "right_wrist_cam"]
    assert r["config_written"] and check(r, "controller")["status"] == "ok"
    assert check(r, "joint state")["status"] == "ok"
    saved = json.loads(cfg.read_text())
    assert saved["interface"] == "anvil-web" and saved["host"] == "127.0.0.1" and saved["port"] == fake.port
    assert saved["cameras"] == r["cameras"] and saved["manual"] == {"host": True, "cameras": []}
    assert saved["verified"]["ready"] is True and saved["verified"]["anvil_version"] == "2.2.0"
    assert [p.name for p in cfg.parent.iterdir()] == ["bench.json"]  # atomic: no temp file left
    assert fake.mutating_requests() == []  # discovery and checks are reads only
    json.dumps(r)  # JSON-ready


def test_port_keyword_and_bad_port(fake, cfg):
    r = run(cfg, host="127.0.0.1", port=fake.port)
    assert r["ready"] and r["port"] == fake.port, errors(r)
    r = run(cfg, host="127.0.0.1", port=70000)
    assert not r["ready"] and "not a TCP port" in check(r, "target")["detail"]


def test_config_drives_the_next_run_and_load_backend(fake, cfg):
    assert run(cfg, fake, fix=True)["config_written"]
    r = run(cfg)  # no host: the config's host, port and interface
    assert r["ready"], errors(r)
    assert r["host"] == "127.0.0.1" and r["port"] == fake.port
    be = doctor.load_backend(cfg)
    assert isinstance(be, AnvilWebBackend) and be.kind == "anvil"
    assert list(be.description.cameras)[:3] == ["top", "wrist_l", "wrist_r"]
    assert be.cameras == {"top": "pole_cam", "wrist_l": "left_wrist_cam", "wrist_r": "right_wrist_cam"}
    be.start()
    try:
        assert be.read()["left"].q[1] == pytest.approx(fake.q[1])
    finally:
        be.close()
    assert fake.mutating_requests() == []


def test_load_backend_errors(cfg):
    with pytest.raises(FileNotFoundError, match="doctor"):
        doctor.load_backend(cfg)
    cfg.parent.mkdir(parents=True)
    cfg.write_text("{not json")
    with pytest.raises(ValueError, match="not JSON"):
        doctor.load_backend(cfg)
    cfg.write_text(json.dumps({"version": 1, "interface": "anvil-web", "host": "8.8.8.8", "port": 8026,
                               "cameras": {"top": "a", "wrist_l": "b", "wrist_r": "c"}}))
    with pytest.raises(ValueError, match="not a private"):
        doctor.load_backend(cfg)
    cfg.write_text(json.dumps({"version": 1, "interface": "anvil-web", "host": "10.0.0.5", "port": 8026,
                               "cameras": {"top": "a", "wrist_l": "a", "wrist_r": "c"}}))
    with pytest.raises(ValueError, match="same source"):
        doctor.load_backend(cfg)


def test_ambiguous_cameras_need_a_choice_and_it_is_kept(cfg):
    cams = [{"name": "chest_cam", "role": "scene"}, {"name": "head_cam", "role": "scene"},
            {"name": "left_wrist_cam", "role": "wrist", "link": "left_wrist_cam"},
            {"name": "right_wrist_cam", "role": "wrist", "link": "right_wrist_cam"}]
    f = FakeAnvilWeb(cameras=cams).start()
    try:
        r = run(cfg, f, fix=True)
        assert not r["ready"] and r["cameras"]["top"] is None and not r["config_written"]
        assert "chest_cam" in check(r, "camera top")["detail"] and "head_cam" in check(r, "camera top")["detail"]
        assert "not written" in check(r, "config")["detail"] and not cfg.exists()
        r = run(cfg, f, fix=True, mapping={"top": "head_cam"})
        assert r["ready"], errors(r)
        assert r["cameras"]["top"] == "head_cam" and r["config_written"]
        assert json.loads(cfg.read_text())["manual"]["cameras"] == ["top"]
        r = run(cfg, fix=True)  # later runs keep the earlier manual choice
        assert r["ready"] and r["cameras"]["top"] == "head_cam"
        assert json.loads(cfg.read_text())["manual"]["cameras"] == ["top"]
        assert f.mutating_requests() == []
    finally:
        f.stop()


def test_invalid_mapping_rejected_and_config_untouched(fake, cfg):
    assert run(cfg, fake, fix=True)["config_written"]
    before = cfg.read_text()
    r = run(cfg, fake, fix=True, mapping={"top": "nope_cam"})
    assert not r["ready"] and not r["config_written"] and "nope_cam" in check(r, "camera top")["detail"]
    assert cfg.read_text() == before
    r = run(cfg, fake, fix=True, mapping={"top": "left_wrist_cam"})  # one source for two cameras
    assert not r["config_written"] and "several cameras" in check(r, "cameras")["detail"]
    r = run(cfg, fake, fix=True, mapping={"front": "pole_cam"})
    assert not r["config_written"] and "unknown camera" in check(r, "mapping")["detail"]
    assert cfg.read_text() == before


@pytest.mark.parametrize("host", ["8.8.8.8", "devbox.local", "224.0.0.9", "127.0.0.1:99999"])
def test_unsafe_target_refused_without_probe(fake, cfg, host, monkeypatch):
    monkeypatch.setattr(D, "probe", lambda *a, **k: pytest.fail("probed an unsafe target"))
    r = run(cfg, host=host, fix=True)
    assert not r["ready"] and not r["config_written"] and check(r, "target")["status"] == "error"
    assert not cfg.exists()


def test_robot_down_says_activate_but_config_is_kept(fake, cfg):
    fake.robot["phase"] = "down"
    r = run(cfg, fake, fix=True)
    assert not r["ready"]
    assert "Activate" in check(r, "controller")["detail"]
    assert check(r, "arm left")["status"] == "warn" and r["arms"] == {"left": False, "right": False}
    assert r["config_written"]  # target and mapping are valid: written, not ready
    assert json.loads(cfg.read_text())["verified"]["ready"] is False
    assert fake.mutating_requests() == []  # the doctor never activates


@pytest.mark.parametrize("change, name, match", [
    ({"homed": False}, "controller", "not homed"),
    ({"phase": "estopped"}, "controller", "e-stop"),
    ({"faults": [{"actuator": 3, "arm": "left", "joint": "joint_4", "status": "CommunicationLoss"}]}, "controller", "CommunicationLoss"),
    ({"unreachable_links": [{"arm": "right", "interface": "can1"}]}, "controller", "can1"),
    ({"sim": True}, "hardware", "SIM"),
    ({"phase": "failed", "error": "overcurrent"}, "controller", "overcurrent"),
])
def test_unready_robot_is_explained(fake, cfg, change, name, match):
    fake.robot.update(change)
    r = run(cfg, fake)
    assert not r["ready"] and match in check(r, name)["detail"], errors(r)


@pytest.mark.parametrize("driving", ["teleop", None])
def test_teleop_driving_is_a_warning_and_never_changed(fake, cfg, driving):
    fake.driving = driving
    r = run(cfg, fake)
    d = check(r, "driving")
    assert d["status"] == "warn" and "Policy" in d["detail"] and "never takes the arms" in d["detail"]
    assert r["ready"], errors(r)  # watching and recording work; commands wait for the operator's handover
    assert fake.mutating_requests() == []


def test_activate_hint_says_the_arms_move(fake, cfg):
    fake.robot["phase"] = "down"
    detail = check(run(cfg, fake), "controller")["detail"]
    assert "Activate" in detail and "MOVE" in detail and "nothing moves" not in detail.lower()


def test_missing_arm_named(cfg):
    f = FakeAnvilWeb(arms=("left",)).start()
    try:
        r = run(cfg, f)
        assert not r["ready"] and r["arms"] == {"left": True, "right": False}
        assert "no 'right' arm" in check(r, "arm right")["detail"]
    finally:
        f.stop()


def test_renamed_arms_mapped_by_side(cfg):
    f = FakeAnvilWeb(arms=("yam_a", "yam_b"), sides=("right", "left")).start()
    try:
        r = run(cfg, f, fix=True)
        assert r["ready"], errors(r)
        assert "'yam_b'" in check(r, "arm left")["detail"]
        assert json.loads(cfg.read_text())["arms"] == {"left": "yam_b", "right": "yam_a"}
        be = doctor.load_backend(cfg)
        be.start()
        try:
            assert be.read()["left"].q == pytest.approx(f.q[7:13])
        finally:
            be.close()
    finally:
        f.stop()


def test_unmeasured_joint_is_not_an_arm(fake, cfg):
    orig = fake.robot_status

    def status():
        st = orig()
        st["q_rad"][9] = None
        return st

    fake.robot_status = status
    r = run(cfg, fake)
    assert not r["ready"] and r["arms"]["right"] is False and "joint_3" in check(r, "arm right")["detail"]


def test_stale_and_missing_state(fake, cfg):
    fake.frozen_state = True
    r = run(cfg, fake)
    assert not r["ready"] and "STALE" in check(r, "joint state")["detail"]
    fake.frozen_state, fake.silent_state = False, True
    r = run(cfg, fake)
    assert not r["ready"] and check(r, "joint state")["status"] == "error"


@pytest.mark.parametrize("mode, match", [("dead", "stopped delivering"), ("frozen", "not live")])
def test_dead_or_frozen_camera_not_live(fake, cfg, mode, match):
    fake.camera_frames["left_wrist_cam"] = mode
    r = run(cfg, fake)
    assert not r["ready"] and r["camera_live"]["wrist_l"] is False and r["camera_live"]["top"] is True
    assert match in check(r, "camera wrist_l")["detail"]


def test_nothing_answers_is_readable(cfg):
    r = run(cfg, host=f"127.0.0.1:{closed_port()}")
    assert not r["ready"] and r["interface"] is None
    assert "nothing Anvil answers" in check(r, "reach")["detail"]


def test_not_anvil_on_the_port(cfg):
    import http.server
    import threading

    class H(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(404)
            self.end_headers()

        def log_message(self, *a):
            pass

    srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), H)
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    try:
        r = run(cfg, host=f"127.0.0.1:{srv.server_address[1]}")
        assert not r["ready"] and "not anvil-web" in check(r, "reach")["detail"]
    finally:
        srv.shutdown()


def test_local_tower_without_host(fake, cfg, tmp_path):
    r = run(cfg, ports={"anvil-web": fake.port, "rosbridge": closed_port()}, local_root=tmp_path, fix=True)
    assert r["ready"], errors(r)
    assert r["host"] == "127.0.0.1" and r["local"] == {"can": [], "video": []}
    assert json.loads(cfg.read_text())["manual"]["host"] is False
    r = run(cfg, ports=quiet_ports(), local_root=tmp_path)  # config now names the host
    assert r["host"] == "127.0.0.1"


def test_no_target_anywhere(cfg, tmp_path):
    r = run(cfg, local_root=tmp_path)
    assert not r["ready"] and r["host"] is None
    assert "--host" in check(r, "target")["detail"]


def test_scan_only_when_asked(fake, cfg, monkeypatch):
    monkeypatch.setattr(D, "scan", lambda *a, **k: pytest.fail("scanned without scan=True"))
    run(cfg, fake)
    run(cfg, host=None, local_root="/nonexistent")


def test_scan_finds_the_one_bench(fake, cfg):
    r = run(cfg, scan=True, networks=[ipaddress.ip_network("127.0.0.1/32")],
            ports={"anvil-web": fake.port, "rosbridge": closed_port()}, fix=True)
    assert r["candidates"] == ["127.0.0.1"] and r["ready"], errors(r)
    assert json.loads(cfg.read_text())["manual"]["host"] is False
    assert fake.mutating_requests() == []


def test_scan_with_two_benches_asks(fake, cfg):
    second = FakeAnvilWeb().start("127.0.0.2", fake.port)
    try:
        r = run(cfg, scan=True, networks=[ipaddress.ip_network("127.0.0.0/30")],
                ports={"anvil-web": fake.port, "rosbridge": closed_port()}, fix=True)
        assert r["candidates"] == ["127.0.0.1", "127.0.0.2"] and not r["ready"] and not r["config_written"]
        assert "pick one" in check(r, "target")["detail"]
        r = run(cfg, host=f"127.0.0.2:{fake.port}", fix=True)  # the operator picks
        assert r["ready"] and r["host"] == "127.0.0.2"
    finally:
        second.stop()


def test_cli_json_and_exit_codes(fake, cfg, capsys):
    rc = doctor.main(["--config", str(cfg), "--host", f"127.0.0.1:{fake.port}", "--fix", "--json", "--window", "0.8"])
    out = json.loads(capsys.readouterr().out)
    assert rc == 0 and out["ready"] and cfg.exists()
    fake.robot["homed"] = False
    rc = doctor.main(["--config", str(cfg), "--window", "0.8"])
    text = capsys.readouterr().out
    assert rc == 1 and "NOT READY" in text and "not homed" in text
    with pytest.raises(SystemExit):
        doctor.main(["--config", str(cfg), "--map", "top"])


# -- diagnose on the legacy stack (rosbridge) ----------------------------------------------
@pytest.fixture(scope="module")
def devbox():
    srv, fac = fake_rosbridge()
    yield srv, fac
    srv.stop()


def test_legacy_rosbridge_bench(devbox, cfg):
    _, fac = devbox
    r = run(cfg, host=f"127.0.0.1:{fac.bound_port}", fix=True, window_s=1.5)
    assert r["interface"] == "rosbridge" and r["port"] == fac.bound_port
    assert r["ready"], errors(r)
    assert r["cameras"] == {"top": "/cam_pole/image_raw/compressed", "wrist_l": "/cam_wrist_l/image_raw/compressed",
                            "wrist_r": "/cam_wrist_r/image_raw/compressed"}
    be = doctor.load_backend(cfg)
    assert isinstance(be, AnvilBackend) and be.description.cameras["top"].topic == "/cam_pole/image_raw/compressed"
    be.client.close()
