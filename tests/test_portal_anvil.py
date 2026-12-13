"""Real-robot backends against local fake vendor endpoints: the anvil-web backend (current Anvil stack) against
:class:`FakeAnvilWeb`, the legacy rosbridge backend against the repo's rosbridge facade, and the rosbridge client.

Everything runs on loopback; nothing here reaches a real robot or network."""

from __future__ import annotations

import io
import time

import numpy as np
import pytest

pytest.importorskip("PIL")
pytest.importorskip("fastapi")
pytest.importorskip("uvicorn")

from openyam_bench.description import default_description  # noqa: E402
from openyam_bench.doctor import _description  # noqa: E402
from openyam_bench.ros import messages as M  # noqa: E402
from openyam_bench.ros.rosbridge_client import RosbridgeClient  # noqa: E402
from openyam_bench.server.anvil import AnvilBackend  # noqa: E402
from openyam_bench.server.anvil_common import CameraCache, NoFrame, decode_jpeg_size  # noqa: E402
from openyam_bench.server.anvil_web import AnvilWebBackend, AnvilWebClient, parse_camera_frame  # noqa: E402
from openyam_bench.server.backend import ArmCommand  # noqa: E402
from openyam_bench.server.core import BenchServer  # noqa: E402

from .test_portal_anvil_fakes import N_PER_ARM, FakeAnvilWeb, closed_port, fake_rosbridge  # noqa: E402

CAMS = {"top": "pole_cam", "wrist_l": "left_wrist_cam", "wrist_r": "right_wrist_cam"}


def wait_for(pred, timeout: float = 5.0, step: float = 0.01):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        v = pred()
        if v:
            return v
        time.sleep(step)
    raise AssertionError("condition not met in time")


def jpeg(size=(80, 60), color=(10, 200, 30)) -> bytes:
    from PIL import Image

    buf = io.BytesIO()
    Image.new("RGB", size, color).save(buf, format="JPEG")
    return buf.getvalue()


@pytest.fixture
def fake():
    f = FakeAnvilWeb().start()
    yield f
    f.stop()


def make_backend(fake: FakeAnvilWeb, **kw) -> AnvilWebBackend:
    opts = {"cameras": CAMS, "connect_timeout": 3.0, "control_hz": 100.0} | kw
    return AnvilWebBackend(_description(), "127.0.0.1", fake.port, **opts)


@pytest.fixture
def backend(fake):
    be = make_backend(fake)
    be.start()
    yield be
    be.close()


def cmd(q, g) -> ArmCommand:
    q = np.asarray(q, dtype=float)
    return ArmCommand(mode="position", q=q, dq=np.zeros(6), tau=None, gripper_q=float(g), gripper_torque=None)


# -- shared pieces ---------------------------------------------------------------------
def test_decode_jpeg_size_and_frame_parsing():
    assert decode_jpeg_size(jpeg((80, 60))) == (80, 60)
    assert decode_jpeg_size(b"not a jpeg") is None
    assert decode_jpeg_size(b"\xff\xd8\xff") is None
    header = b'{"camera": "pole_cam", "sequence": 3}'
    msg = len(header).to_bytes(4, "big") + header + b"JPEG"
    assert parse_camera_frame(msg) == ({"camera": "pole_cam", "sequence": 3}, b"JPEG")
    assert parse_camera_frame(b"\x00\x00\x00\x50{}") is None  # length past the end
    assert parse_camera_frame(b"\x00\x00") is None
    assert parse_camera_frame((2).to_bytes(4, "big") + b"[]") is None  # header not an object


def test_camera_cache_never_waits_and_serves_newest():
    desc = default_description("anvil")
    cd = desc.cameras["wrist_l"]
    cache = CameraCache(["wrist_l"], {"wrist_l": (cd.width, cd.height)})
    cache.start()
    try:
        t0 = time.monotonic()
        with pytest.raises(NoFrame, match="no frame received yet"):
            cache.frame(cd, "left_wrist_cam")
        assert time.monotonic() - t0 < 0.1  # raised at once, no wait for the network
        assert isinstance(NoFrame("x"), TimeoutError)
        cache.put("wrist_l", jpeg((80, 60), (200, 10, 10)), remote_seq=7)
        f = cache.frame(cd, "left_wrist_cam")
        assert f.rgb.shape == (60, 80, 3) and f.depth is None and int(f.rgb[5, 5, 0]) > 150
        # intrinsics follow the streamed size
        assert f.K[0, 2] == pytest.approx(cd.intrinsics[0, 2] * 80 / cd.width)
        t_first = f.t
        cache.put("wrist_l", jpeg((80, 60), (10, 10, 200)))
        f2 = wait_for(lambda: (lambda fr: fr if fr.t > t_first else None)(cache.frame(cd, "left_wrist_cam")))
        assert int(f2.rgb[5, 5, 2]) > 150
        t, seq, raw = cache.latest_jpeg("wrist_l")
        assert seq == 2 and raw[:2] == b"\xff\xd8" and t == f2.t
        fr = cache.freshness()["wrist_l"]
        assert fr["seq"] == 2 and fr["size"] == (80, 60) and fr["age_s"] < 1.0 and fr["error"] is None
        cache.set_error("wrist_l", "the device stopped delivering frames")
        assert cache.freshness()["wrist_l"]["error"] == "the device stopped delivering frames"
        cache.reset()  # after a reconnect nothing older than the new connection is served
        assert cache.latest_jpeg("wrist_l") is None
        with pytest.raises(NoFrame):
            cache.frame(cd, "left_wrist_cam")
        cache.put("wrist_l", b"\xff\xd8garbage")
        with pytest.raises(NoFrame, match="cannot decode"):
            cache.frame(cd, "left_wrist_cam")
        with pytest.raises(KeyError):
            cache.frame(desc.cameras["wrist_r"], "x")
    finally:
        cache.close()


# -- anvil-web backend -----------------------------------------------------------------
def test_connect_reads_mapped_joints_and_sends_nothing(fake, backend):
    assert backend.kind == "anvil" and backend.interface == "anvil-web"
    assert backend.description.simulated is False and backend.description.backend == "anvil"
    r = backend.read()
    assert r["left"].q == pytest.approx(fake.q[0:6]) and r["right"].q == pytest.approx(fake.q[7:13])
    assert r["left"].gripper_q == pytest.approx(fake.grip_m[6] / 2)  # Anvil jaw opening = 2 x finger_joint1
    assert r["right"].gripper_q == pytest.approx(fake.grip_m[13] / 2)
    assert r["left"].tau[0] == pytest.approx(0.05 * 28.0)  # share of the motor's full scale -> N*m
    fr = backend.freshness()
    assert fr["connected"] and fr["interface"] == "anvil-web" and fr["phase"] == "up" and fr["homed"]
    assert fr["joints_age_s"] is not None and fr["joints_age_s"] < 0.5
    assert fr["state_age_s"] < 0.5 and fr["error"] is None
    # first tick: the measured state, which is never sent; an unchanged target is never sent either
    meas = backend.read()
    for _ in range(3):
        backend.write({s: cmd(meas[s].q, meas[s].gripper_q) for s in meas})
    time.sleep(0.3)
    assert fake.mutating_requests() == []
    assert {p for _, p, _ in fake.requests} <= {"/api/v1/system", "/api/v1/robot", "/api/v1/workcell",
                                                "/api/v1/workcell/urdf/joints"}


def idle(be):
    """The first write after a break: the measured state, a reference that is never sent."""
    meas = be.read()
    be.write({s: cmd(meas[s].q, meas[s].gripper_q) for s in meas})
    return meas


def test_command_sends_full_joint_target_without_any_handover(fake, backend):
    fr = backend.freshness()
    assert fr["commandable"] and fr["blocked_reason"] is None and fr["driving"] == "policy"
    meas = idle(backend)
    q_left = meas["left"].q + 0.05
    backend.write({"left": cmd(q_left, 0.02), "right": cmd(meas["right"].q, meas["right"].gripper_q)})
    wait_for(lambda: fake.commands)
    assert [(m, p) for m, p, _ in fake.mutating_requests()] == [("POST", "/api/v1/policy/command")]  # no PUT /driving
    body = fake.commands[0]
    assert body["controller"] == "joint" and len(body["q_rad"]) == 2 * N_PER_ARM
    assert body["q_rad"][0:6] == pytest.approx(list(q_left))
    assert body["q_rad"][7:13] == pytest.approx(list(meas["right"].q))  # idle arm holds where it measured
    assert body["grips"][0] == {"opening_m": pytest.approx(0.04)}
    assert body["grips"][1] == {"opening_m": pytest.approx(2 * meas["right"].gripper_q)}
    wait_for(lambda: np.allclose(backend.read()["left"].q, q_left, atol=1e-9))  # the fake applies it
    # targets are sent exactly as given: nothing clamps a far target
    far = np.array([9.0, -9.0, 9.0, -9.0, 9.0, -9.0])
    backend.write({"left": cmd(far, -0.003), "right": cmd(meas["right"].q, meas["right"].gripper_q)})
    wait_for(lambda: len(fake.commands) >= 2)
    assert fake.commands[-1]["q_rad"][0:6] == pytest.approx(list(far))
    assert fake.commands[-1]["grips"][0] == {"opening_m": pytest.approx(-0.006)}
    fr = backend.freshness()
    assert fr["commands"]["applied"] >= 2 and fr["commands"]["refused"] == 0 and fr["command_status"]["state"] == "applied"
    assert all(p == "/api/v1/policy/command" for _, p, _ in fake.mutating_requests())


@pytest.mark.parametrize("driving", ["teleop", None])
def test_never_takes_the_arms_from_teleop(fake, driving):
    fake.driving = driving  # the Quest (or nobody) has the arms
    be = make_backend(fake)
    be.start()
    try:
        fr = be.freshness()
        assert not fr["commandable"] and "Policy" in fr["blocked_reason"] and "Quest" in fr["blocked_reason"]
        meas = idle(be)
        be.write({"left": cmd(meas["left"].q + 0.1, 0.02), "right": cmd(meas["right"].q, meas["right"].gripper_q)})
        time.sleep(0.3)
        assert fake.mutating_requests() == []  # no handover, no command
        fr = be.freshness()
        assert fr["command_status"]["state"] == "blocked" and fr["commands"]["blocked"] >= 1
        # the operator hands the arms to the policy in Anvil's app: a new epoch, and the old target is not replayed
        epoch = fr["command_epoch"]
        fake.driving = "policy"
        wait_for(lambda: be.freshness()["commandable"])
        assert be.freshness()["command_epoch"] > epoch
        time.sleep(0.2)
        assert fake.commands == []
        m2 = idle(be)
        be.write({"left": cmd(m2["left"].q + 0.02, 0.02), "right": cmd(m2["right"].q, m2["right"].gripper_q)})
        wait_for(lambda: fake.commands)
        assert fake.commands[0]["q_rad"][0] == pytest.approx(m2["left"].q[0] + 0.02)
        # teleop takes over mid-operation: commands stop at once, a break the controls must see
        epoch = be.freshness()["command_epoch"]
        fake.driving = "teleop"
        wait_for(lambda: not be.freshness()["commandable"])
        assert be.freshness()["command_epoch"] > epoch
        n = len(fake.commands)
        be.write({"left": cmd(m2["left"].q + 0.04, 0.02), "right": cmd(m2["right"].q, m2["right"].gripper_q)})
        time.sleep(0.3)
        assert len(fake.commands) == n and not any(p == "/api/v1/driving" for _, p, _ in fake.requests)
    finally:
        be.close()


def test_idle_arm_hold_is_frozen_not_resampled(fake, backend):
    meas = idle(backend)
    backend.write({"left": cmd(meas["left"].q + 0.01, 0.03), "right": cmd(meas["right"].q, meas["right"].gripper_q)})
    wait_for(lambda: fake.commands)
    with fake.lock:  # the right arm sags (or someone pushes it) after the first command
        fake.q[7] -= 0.2
    wait_for(lambda: backend.read()["right"].q[0] < meas["right"].q[0] - 0.1)
    backend.write({"left": cmd(meas["left"].q + 0.02, 0.03), "right": cmd(meas["right"].q, meas["right"].gripper_q)})
    wait_for(lambda: len(fake.commands) >= 2)
    assert fake.commands[-1]["q_rad"][7] == pytest.approx(meas["right"].q[0])  # held, not re-measured


@pytest.mark.parametrize("how, state", [("refuse", "refused"), ("teleop202", "not_applied")])
def test_rejected_command_is_a_break_never_retried(fake, backend, how, state):
    meas = idle(backend)
    epoch = backend.freshness()["command_epoch"]
    if how == "refuse":
        fake.refuse_command = "nothing_driving"
    else:
        fake.not_applied = True  # Anvil answers 202 before its robot topic says teleop took over
    backend.write({"left": cmd(meas["left"].q + 0.1, 0.02), "right": cmd(meas["right"].q, meas["right"].gripper_q)})
    wait_for(lambda: backend.freshness()["command_status"]["state"] == state)
    fr = backend.freshness()
    assert fr["command_epoch"] > epoch
    if how == "refuse":
        assert "nothing_driving" in fr["command_error"] and fr["commands"]["refused"] == 1
    else:
        assert "teleop" in fr["command_note"]
    time.sleep(0.3)
    posts = [r for r in fake.mutating_requests() if r[1] == "/api/v1/policy/command"]
    assert len(posts) == 1  # never retried
    # the same target again is not resent: after the break it is only a reference
    backend.write({"left": cmd(meas["left"].q + 0.1, 0.02), "right": cmd(meas["right"].q, meas["right"].gripper_q)})
    time.sleep(0.2)
    assert len([r for r in fake.mutating_requests() if r[1] == "/api/v1/policy/command"]) == 1


def test_not_homed_blocks_commands_but_connects(fake):
    fake.robot["homed"] = False
    be = make_backend(fake)
    be.start()  # connecting needs no homing: only commands do
    try:
        fr = be.freshness()
        assert not fr["commandable"] and "not homed" in fr["blocked_reason"]
        meas = idle(be)
        be.write({"left": cmd(meas["left"].q + 0.1, 0.02), "right": cmd(meas["right"].q, meas["right"].gripper_q)})
        time.sleep(0.3)
        assert fake.mutating_requests() == []
    finally:
        be.close()


@pytest.mark.parametrize("change, match", [
    ({"phase": "down"}, "press Activate"),
    ({"phase": "failed", "error": "joint_3 overheated"}, "joint_3 overheated"),
    ({"phase": "starting"}, "wait for it"),
    ({"sim": True}, "SIM"),
])
def test_start_refuses_unusable_robot_readably(fake, change, match):
    fake.robot.update(change)
    be = make_backend(fake)
    with pytest.raises(RuntimeError, match=match):
        be.start()
    assert fake.mutating_requests() == []


def test_start_names_a_missing_arm():
    f = FakeAnvilWeb(arms=("left",)).start()
    try:
        with pytest.raises(RuntimeError, match="no 'right' arm"):
            make_backend(f).start()
    finally:
        f.stop()


def test_arms_resolved_by_side_not_name():
    f = FakeAnvilWeb(arms=("yam_a", "yam_b"), sides=("right", "left")).start()
    try:
        be = make_backend(f)
        be.start()
        try:
            assert be.arm_names == {"left": "yam_b", "right": "yam_a"}
            r = be.read()  # yam_b owns actuators 7..13
            assert r["left"].q == pytest.approx(f.q[7:13]) and r["right"].q == pytest.approx(f.q[0:6])
        finally:
            be.close()
        with pytest.raises(RuntimeError, match="run the doctor again"):
            make_backend(f, arms={"left": "left", "right": "right"}).start()
    finally:
        f.stop()
    f = FakeAnvilWeb(sides=("left", "left")).start()
    try:
        with pytest.raises(RuntimeError, match="2 follower arms say they are the left arm"):
            make_backend(f).start()
    finally:
        f.stop()


def test_start_unreachable_and_not_anvil():
    with pytest.raises(ConnectionError, match="cannot reach the Anvil web app"):
        AnvilWebBackend(_description(), "127.0.0.1", closed_port(), connect_timeout=1.0).start()


def test_stale_state_is_visible(fake, backend):
    wait_for(lambda: backend.freshness()["joints_age_s"] < 0.3)
    fake.frozen_state = True  # the loop stopped: flushes still answer, with the same t_ns
    wait_for(lambda: backend.freshness()["joints_age_s"] > 0.6, timeout=3)
    fr = backend.freshness()
    assert fr["connected"] and fr["state_age_s"] > 0.6
    fake.frozen_state = False
    wait_for(lambda: backend.freshness()["joints_age_s"] < 0.3, timeout=3)
    fake.silent_state = True
    wait_for(lambda: backend.freshness()["state_age_s"] > 0.6, timeout=3)


def test_silent_joint_keeps_last_value_and_ages(fake, backend):
    wait_for(lambda: backend.freshness()["joints_age_s"] < 0.3)
    good = backend.read()["left"].q[2]
    with fake.lock:
        fake.q[2] = float("nan")  # a drive gone silent: no measured position
    wait_for(lambda: backend.freshness()["joints_age_s"] > 0.6, timeout=3)
    assert backend.read()["left"].q[2] == pytest.approx(good)  # never a made-up 0.0


def test_cameras_live_mapped_and_never_blocking(fake, backend):
    for name in CAMS:
        f = wait_for(lambda n=name: _try_frame(backend, n), timeout=5)
        assert f.rgb.ndim == 3 and f.depth is None and f.name == name
    t, seq, raw = backend.latest_jpeg("top")
    assert raw[:2] == b"\xff\xd8" and seq >= 1
    fr = backend.freshness()["cameras"]
    assert fr["top"]["source"] == "pole_cam" and fr["wrist_l"]["source"] == "left_wrist_cam"
    assert all(v["age_s"] is not None and v["age_s"] < 1.0 for v in fr.values())
    subs = [m for k, m in fake.ws_messages if k == "cameras" and "subscribe" in m]
    assert set(subs[0]["subscribe"]) == set(CAMS.values())


def test_dead_camera_says_why_at_once(fake):
    fake.camera_frames["right_wrist_cam"] = "dead"
    be = make_backend(fake)
    be.start()
    try:
        wait_for(lambda: be.freshness()["cameras"]["wrist_r"]["error"])
        t0 = time.monotonic()
        with pytest.raises(TimeoutError, match="stopped delivering"):
            be.read_camera("wrist_r")
        assert time.monotonic() - t0 < 0.2
        wait_for(lambda: _try_frame(be, "wrist_l"))
    finally:
        be.close()


def test_link_drop_is_visible_and_nothing_replays(fake):
    be = make_backend(fake)
    be.start()
    try:
        meas = be.read()
        be.write({s: cmd(meas[s].q, meas[s].gripper_q) for s in meas})
        be.write({"left": cmd(meas["left"].q + 0.01, 0.02), "right": cmd(meas["right"].q, meas["right"].gripper_q)})
        wait_for(lambda: len(fake.commands) == 1)
        port = fake.port
        fake.stop()
        wait_for(lambda: not be.freshness()["connected"], timeout=5)
        assert be.freshness()["error"]
        # a target while the link is down is never queued for later
        be.write({"left": cmd(meas["left"].q + 0.5, 0.02), "right": cmd(meas["right"].q, meas["right"].gripper_q)})
        fake2 = FakeAnvilWeb().start(port=port)
        try:
            wait_for(lambda: be.freshness()["connected"], timeout=8)
            time.sleep(0.4)
            assert fake2.commands == [] and fake2.mutating_requests() == []
            # after the reconnection the first target is again only a reference
            m2 = be.read()
            be.write({s: cmd(m2[s].q, m2[s].gripper_q) for s in m2})
            be.write({"left": cmd(m2["left"].q + 0.03, 0.02), "right": cmd(m2["right"].q, m2["right"].gripper_q)})
            wait_for(lambda: fake2.commands)
            assert fake2.commands[0]["q_rad"][0] == pytest.approx(m2["left"].q[0] + 0.03)
        finally:
            fake2.stop()
    finally:
        be.close()


def test_bench_server_on_anvil_web_backend(fake):
    """The shared server runs on the backend: state flows, freshness travels in the state, servo reaches Anvil."""
    be = make_backend(fake)
    srv = BenchServer(be, host="127.0.0.1", port=0)
    srv.run_in_thread(serve_network=False)
    try:
        st = wait_for(lambda: srv.state if srv.state is not None and srv.state.extra.get("freshness") else None)
        assert st.extra["freshness"]["interface"] == "anvil-web"
        assert list(st.arm("left").q) == pytest.approx(fake.q[0:6])
        time.sleep(0.3)
        assert fake.mutating_requests() == []  # a running, idle server sends nothing
        target = np.array(fake.q[0:6]) + 0.02
        srv.call(lambda: srv.arms["left"].servo_joints(target)).result(5)
        wait_for(lambda: fake.commands)
        assert fake.commands[-1]["q_rad"][0:6] == pytest.approx(list(target))
    finally:
        srv.stop()


def test_rest_client_errors_are_readable(fake):
    c = AnvilWebClient("127.0.0.1", fake.port, timeout=2)
    from openyam_bench.server.anvil_web import AnvilWebError

    fake.driving = None
    with pytest.raises(AnvilWebError) as e:
        c.call("POST", "/policy/command", {"controller": "joint", "q_rad": [], "grips": []})
    assert e.value.status == 409 and e.value.code == "no_policy" and "never handed" in str(e.value)
    with pytest.raises(ConnectionError):
        AnvilWebClient("127.0.0.1", closed_port(), timeout=1).get_json("/system")
    assert AnvilWebClient("fd00::5", 8026).ws_url("/stream") == "ws://[fd00::5]:8026/api/v1/stream"


def _try_frame(be, name):
    try:
        return be.read_camera(name)
    except TimeoutError:
        return None


# -- legacy rosbridge backend ----------------------------------------------------------
@pytest.fixture(scope="module")
def devbox():
    srv, fac = fake_rosbridge()
    yield srv, fac
    srv.stop()


def legacy_cams():
    return {"top": "/cam_pole/image_raw/compressed", "wrist_l": "/cam_wrist_l/image_raw/compressed",
            "wrist_r": "/cam_wrist_r/image_raw/compressed"}


def test_legacy_backend_connects_maps_and_publishes_only_changes(devbox):
    srv, fac = devbox
    be = AnvilBackend(_description(), "127.0.0.1", fac.bound_port, cameras=legacy_cams(), connect_timeout=5)
    sent: list = []
    orig = be.client.publish
    be.client.publish = lambda topic, msg: (sent.append((topic, msg)), orig(topic, msg))[1]
    be.start()
    try:
        assert be.interface == "rosbridge" and be.description.cameras["top"].topic == "/cam_pole/image_raw/compressed"
        r = be.read()
        assert r["left"].q == pytest.approx(srv.state.arm("left").q, abs=1e-6)
        meas = {s: cmd(r[s].q, r[s].gripper_q) for s in r}
        be.write(meas)
        be.write(meas)
        assert sent == []  # connection and unchanged targets publish nothing
        be.write({"left": cmd(r["left"].q + 0.01, r["left"].gripper_q), "right": meas["right"]})
        assert [t for t, _ in sent] == ["/follower_l_forward_position_controller/commands"]
        assert sent[0][1]["data"][:6] == pytest.approx(list(r["left"].q + 0.01))
        f = wait_for(lambda: _try_frame(be, "top"), timeout=8)
        assert f.rgb.shape[2] == 3
        fr = be.freshness()
        assert fr["connected"] and fr["joints_age_s"] < 0.5 and fr["cameras"]["top"]["seq"] >= 1
    finally:
        be.close()


def test_legacy_backend_stale_stamps_do_not_count():
    be = AnvilBackend(default_description("anvil"), "127.0.0.1", 1)
    msg = M.joint_state(["follower_l_joint1"], [0.1], [0.0], [0.0], 5.0)
    be._on_joints(msg)
    n1, t1 = be._joints_n, be._joints_t
    time.sleep(0.02)
    be._on_joints(msg)  # the same sample again
    assert be._joints_n == n1 and be._joints_t == t1
    be.client.close()


def test_legacy_backend_unreachable_is_readable():
    be = AnvilBackend(_description(), "127.0.0.1", closed_port(), connect_timeout=1)
    with pytest.raises(ConnectionError, match="cannot reach rosbridge"):
        be.start()


# -- rosbridge client --------------------------------------------------------------------
def test_rosbridge_client_never_queues_while_disconnected(devbox):
    _, fac = devbox
    events: list[str] = []
    c = RosbridgeClient(f"ws://127.0.0.1:{fac.bound_port}", on_connect=lambda: events.append("up"),
                        on_disconnect=lambda: events.append("down"))
    assert c.publish("/x", {"data": 1}) is False  # not started: dropped
    with pytest.raises(ConnectionError):
        c.call_service("/rosapi/topics", timeout=1)
    c.connect(5)
    assert c.connected and c.epoch == 1 and events == ["up"]
    topics = c.call_service("/rosapi/topics", timeout=5)["topics"]
    assert "/joint_states" in topics
    t0 = time.monotonic()
    c.close()
    assert time.monotonic() - t0 < 3 and not c.connected
    assert events == ["up", "down"]
    assert c.publish("/x", {"data": 1}) is False


def test_rosbridge_client_connect_timeout_is_bounded():
    c = RosbridgeClient(f"ws://127.0.0.1:{closed_port()}", open_timeout=0.5)
    t0 = time.monotonic()
    with pytest.raises(ConnectionError, match="cannot reach rosbridge"):
        c.connect(1.0)
    assert time.monotonic() - t0 < 3
    c.close()
