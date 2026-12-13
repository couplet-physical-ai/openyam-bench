"""ROS layer: rosbridge facade on the mock bench, rosbridge client, and the anvil backend
driven against a fake Devbox (mock bench + facade) - "sim as real" loopback."""

from __future__ import annotations

import time
import xml.etree.ElementTree as ET

import numpy as np
import pytest

pytest.importorskip("PIL")

import openyam_bench as yam  # noqa: E402
from openyam_bench.description import default_description  # noqa: E402
from openyam_bench.geometry import Pose  # noqa: E402
from openyam_bench.ros import RosbridgeClient, RosbridgeFacade, ServiceError, anvil_topics  # noqa: E402
from openyam_bench.ros import messages as M  # noqa: E402
from openyam_bench.server.core import BenchServer  # noqa: E402
from openyam_bench.server.mock import MockBackend  # noqa: E402

CMD_L = "/follower_l_forward_position_controller/commands"


def wait_for(pred, timeout: float = 5.0, step: float = 0.01):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        v = pred()
        if v:
            return v
        time.sleep(step)
    raise AssertionError("condition not met in time")


@pytest.fixture(scope="module")
def devbox():
    """A fake Devbox: mock bench + rosbridge facade on a free port."""
    fac = RosbridgeFacade(host="127.0.0.1", port=0)
    srv = BenchServer(MockBackend(default_description()), host="127.0.0.1", port=0, plugins=[fac])
    srv.run_in_thread(serve_network=False)
    yield srv, fac
    srv.stop()


@pytest.fixture(scope="module")
def client(devbox):
    c = RosbridgeClient(f"ws://127.0.0.1:{devbox[1].bound_port}").connect(5)
    yield c
    c.close()


def latest(c: RosbridgeClient, topic: str, typ: str | None = None, **kw):
    box: dict = {}
    sid = c.subscribe(topic, typ, lambda m: box.__setitem__("m", m), **kw)
    try:
        return wait_for(lambda: box.get("m"))
    finally:
        c.unsubscribe(sid)


# -- messages --------------------------------------------------------------------------
def test_messages_roundtrip():
    assert M.ros_time(12.25) == {"sec": 12, "nanosec": 250_000_000}
    assert M.to_seconds(M.ros_time(3.999999999)) == pytest.approx(3.999999999)
    p = Pose.from_xyz_rpy(0.1, -0.2, 0.3, 0.4, -0.5, 0.6)
    assert M.parse_pose(M.pose(p)).is_close(p)
    q, g, frame = M.parse_commanded_ee_pose(M.commanded_ee_pose(p, 0.02, 1.0))
    assert q.is_close(p) and g == 0.02 and frame == "world"
    assert M.float64_multi_array([1, 2]) == {"layout": {"dim": [], "data_offset": 0}, "data": [1.0, 2.0]}
    rgb = np.zeros((48, 64, 3), np.uint8)
    rgb[:, :32] = 200
    wire = __import__("json").loads(M.to_json(M.compressed_image(M.encode_jpeg(rgb), 0.0, "cam")))
    assert isinstance(wire["data"], str)  # rosbridge: uint8[] as base64
    back = M.decode_jpeg(M.message_bytes(wire["data"]))
    assert back.shape == rgb.shape and abs(int(back[10, 5, 0]) - 200) < 10


def test_topic_table():
    d = default_description()
    t = {s.name: s for s in anvil_topics(d)}
    assert t["/joint_states"].type == "sensor_msgs/msg/JointState" and t["/joint_states"].direction == "out"
    assert t[CMD_L].direction == "in" and t["/commanded_ee_right"].direction == "in"
    assert t["/robot_description"].latched and t["/tf_static"].latched
    for c in d.cameras.values():
        assert t[c.topic].camera == c.name and t[c.topic].type == "sensor_msgs/msg/CompressedImage"


# -- facade ----------------------------------------------------------------------------
def test_joint_states_alphabetical_and_equal_to_state(devbox, client):
    srv, _ = devbox
    m = latest(client, "/joint_states", "sensor_msgs/msg/JointState")
    names = m["name"]
    assert len(names) == 14 and names == sorted(names)
    assert names[0] == "follower_l_finger_joint1" and names[7] == "follower_r_finger_joint1"
    js = M.parse_joint_state(m)
    st = srv.state  # arms idle: values are steady
    for side, p in (("left", "follower_l_"), ("right", "follower_r_")):
        a = st.arm(side)
        assert [js[f"{p}joint{i + 1}"][0] for i in range(6)] == pytest.approx(list(a.q), abs=1e-6)
        assert js[f"{p}finger_joint1"][0] == pytest.approx(a.gripper.position, abs=1e-6)
    assert len(m["velocity"]) == 14 and len(m["effort"]) == 14


def test_camera_topic_is_jpeg(client):
    m = latest(client, "/cam_wrist_l/image_raw/compressed", "sensor_msgs/msg/CompressedImage")
    assert m["format"] == "jpeg"
    assert M.decode_jpeg(M.message_bytes(m["data"])).shape == (480, 640, 3)


def test_robot_description_and_tf(devbox, client):
    srv, _ = devbox
    urdf = ET.fromstring(latest(client, "/robot_description")["data"])
    links = {lk.attrib["name"] for lk in urdf.findall("link")}
    assert {"world", "follower_l_link0", "follower_r_hand_tcp"} <= links
    joints = {j.attrib["name"] for j in urdf.findall("joint")}
    assert {"follower_l_joint1", "follower_r_finger_joint1", "follower_l_base_joint"} <= joints
    # world -> link0 (static) -> link1..6 (tf) -> hand -> hand_tcp (static) == the bench TCP
    tfs = {t["child_frame_id"]: t for t in latest(client, "/tf_static")["transforms"]}
    tf = {t["child_frame_id"]: t for t in latest(client, "/tf")["transforms"]}

    def pose_of(t):
        tr = t["transform"]
        return M.parse_pose({"position": tr["translation"], "orientation": tr["rotation"]})

    T = pose_of(tfs["follower_r_link0"])
    for i in range(1, 7):
        T = T @ pose_of(tf[f"follower_r_link{i}"])
    T = T @ pose_of(tfs["follower_r_hand"]) @ pose_of(tfs["follower_r_hand_tcp"])
    assert tfs["follower_r_link0"]["header"]["frame_id"] == "world"
    assert T.is_close(srv.state.right.tcp, 1e-5, 1e-4)


def test_ee_pose_topic(devbox, client):
    srv, _ = devbox
    p, g, frame = M.parse_commanded_ee_pose(latest(client, "/ee_pose_left"))
    assert frame == "world" and p.is_close(srv.state.left.tcp, 1e-5, 1e-4)
    assert g == pytest.approx(srv.state.left.gripper.position, abs=1e-6)


def test_throttle_rate(client):
    n = []
    sid = client.subscribe("/joint_states", None, lambda m: n.append(1), throttle_rate=200)
    time.sleep(1.0)
    client.unsubscribe(sid)
    assert 3 <= len(n) <= 7  # 500 Hz source throttled to 5 Hz


def test_rosapi_services(client):
    v = client.call_service("/rosapi/topics")
    assert "/joint_states" in v["topics"] and len(v["topics"]) == len(v["types"])
    assert client.call_service("/rosapi/topic_type", {"topic": CMD_L})["type"] == "std_msgs/msg/Float64MultiArray"
    with pytest.raises(ServiceError):
        client.call_service("/arms_resetter/reset")


def test_joint_command_moves_arm(devbox, client):
    srv, _ = devbox
    goal = [0.3, 0.8, 0.6, -0.2, 0.2, 0.5, 0.01]
    client.advertise(CMD_L, "std_msgs/msg/Float64MultiArray")
    client.publish(CMD_L, M.float64_multi_array(goal))
    wait_for(lambda: np.allclose(srv.state.left.q, goal[:6], atol=1e-3) and abs(srv.state.left.gripper.position - 0.01) < 1e-3)


def test_commanded_ee_moves_tcp(devbox, client):
    srv, _ = devbox
    target = srv.state.right.tcp.translated(0.02, 0.01, -0.03)
    client.advertise("/commanded_ee_right", "anvil_msgs/msg/CommandedEEPose")
    client.publish("/commanded_ee_right", M.commanded_ee_pose(target, 0.03, time.time()))
    wait_for(lambda: srv.state.right.tcp.is_close(target, 1e-3, 1e-2) and abs(srv.state.right.gripper.position - 0.03) < 1e-3)


# -- anvil backend against the fake Devbox ---------------------------------------------
def test_sim_as_real_loopback(devbox, client):
    srv, fac = devbox
    spy: list = []
    client.subscribe(CMD_L, None, lambda m: spy.append(m["data"]))
    bench = yam.connect(f"anvil://127.0.0.1:{fac.bound_port}")
    try:
        assert bench.backend == "anvil" and not bench.simulated
        assert bench.description.control_hz == 100.0
        assert all(not c.depth for c in bench.description.cameras.values())
        time.sleep(0.3)
        assert spy == []  # idle SDK publishes nothing (does not fight teleop)
        goal = np.array([-0.2, 0.6, 0.7, 0.1, -0.3, 0.4])
        done = bench.left.move_joints(goal, speed=2.0)
        wait_for(lambda: np.allclose(srv.state.left.q, goal, atol=2e-3))
        # The trajectory's last sample, compared exactly: the motion resolves in the same tick that
        # publishes it, so the client can return before it arrives, and the samples just before it lie
        # within allclose's default rtol (1e-5) of the goal. Not bit-equal to goal (q0 + 1.0 * (goal - q0)).
        final = [float(v) for v in done["q"]]
        assert np.allclose(final, goal, rtol=0, atol=1e-12)
        wait_for(lambda: spy and list(spy[-1][:6]) == final)
        n = len(spy)
        assert all(a != b for a, b in zip(spy, spy[1:]))  # published only on change
        time.sleep(0.3)
        assert len(spy) == n  # holding: no republish
        bench.right.gripper.close()
        wait_for(lambda: srv.state.right.gripper.position < 0.0)
        assert np.allclose(bench.refresh().left.q, srv.state.left.q, atol=2e-3)
        assert bench.refresh().left.tcp.is_close(srv.state.left.tcp, 1e-3, 1e-2)  # from /ee_pose_left
        f = bench.cameras.wrist_l.read()
        assert f.rgb.shape == (480, 640, 3) and f.depth is None
    finally:
        bench.close()


def test_anvil_unreachable_fails_fast():
    from openyam_bench.server.anvil import AnvilBackend

    be = AnvilBackend(default_description("anvil"), "127.0.0.1", port=1, connect_timeout=1.0)
    with pytest.raises(ConnectionError):
        be.start()
    be.close()
