"""End-to-end through the real WebSocket server with the in-process mock backend."""

import asyncio

import numpy as np
import pytest

import openyam_bench as yam
from openyam_bench.control.trajectory import min_jerk


@pytest.fixture(scope="module")
def bench():
    b = yam.connect("mock://")
    yield b
    b.close()


def test_hello_description(bench):
    d = bench.description
    assert bench.backend == "mock" and bench.simulated
    assert set(d.arms) == {"left", "right"}
    assert set(bench.cameras.names) == {"wrist_l", "wrist_r", "top"}
    assert d.arms["left"].prefix == "follower_l_"
    assert len(bench.state_names) == 14


def test_home_and_joint_move(bench):
    bench.home()
    assert np.allclose(bench.left.q, bench.description.arms["left"].home, atol=2e-3)
    goal = np.array([0.3, 0.8, 0.6, -0.2, 0.2, 0.5])
    r = bench.left.move_joints(goal, speed=2.0)
    assert r["duration"] > 0
    assert np.allclose(bench.refresh().left.q, goal, atol=2e-3)


def test_move_to_and_move_by(bench):
    bench.home()
    start = bench.left.tcp
    target = start.translated(0.03, 0.0, -0.04)
    bench.left.move_to(target, linear=True)
    st = bench.refresh()
    assert st.left.tcp.is_close(target, 2e-3, 1e-2)
    z0 = bench.refresh().right.tcp.z
    bench.right.move_by(dz=0.02)
    st = bench.refresh()
    assert st.right.tcp.z == pytest.approx(z0 + 0.02, abs=2e-3)
    assert st.right.tcp.is_close(bench.right.fk(st.right.q), 1e-9, 1e-9)


def test_async_motion_handle_and_cancel(bench):
    bench.home()
    m = bench.left.move_joints([0.8, 1.0, 0.8, 0, 0, 0], speed=0.2, wait=False)
    assert isinstance(m, yam.Motion) and m.duration > 1
    assert m.cancel() is True
    assert bench.refresh().left.mode == "hold"


def test_follow_trajectory(bench):
    bench.home()
    q0 = bench.left.q
    tr = min_jerk(q0, q0 + np.array([0.2, 0.1, -0.1, 0, 0.1, 0.2]), peak_vel=0.5)
    bench.left.follow(tr)
    assert np.allclose(bench.refresh().left.q, tr.positions[-1], atol=2e-3)


def test_servo_stream(bench):
    bench.home()
    q = bench.right.q.copy()
    for k in range(30):
        q[0] += 0.002
        bench.right.servo(q)
    import time

    time.sleep(0.2)
    assert bench.refresh().right.q[0] == pytest.approx(q[0], abs=5e-3)


def test_no_limits_commands_pass_through_unclamped(bench):
    """CONTRACT: the server never clamps, rate-limits or rejects a command."""
    bench.home()
    wild = np.array([4.0, -2.0, 5.5, 3.1, -3.0, 7.0])  # far outside every vendor range
    bench.left.servo(wild)
    st = bench.refresh()
    assert np.array_equal(st.left.q_target, wild)  # target exactly as sent, same tick
    import time

    time.sleep(0.3)
    assert np.allclose(bench.refresh().left.q, wild, atol=1e-3)  # and the joints go there
    # gripper beyond Anvil's -0.003..0.05 command range
    bench.left.gripper.set(0.2, torque=25.0, wait=False)
    time.sleep(0.05)
    assert bench.refresh().left.gripper.target == 0.2
    time.sleep(0.4)
    assert bench.refresh().left.gripper.position == pytest.approx(0.2, abs=1e-3)  # no slew/stroke limit
    # a 10 ms trajectory over a large move is executed as given, not stretched
    r = bench.left.move_joints(np.zeros(6), duration=0.01)
    assert r["duration"] == pytest.approx(0.01)
    # huge velocity and effort commands are accepted
    bench.left.set_velocity([50.0, 0, 0, 0, 0, 0], timeout=0.02)
    bench.left.set_effort([500.0, 0, 0, 0, 0, 0])
    bench.left.stop()
    # no safety API exists at all
    for name in ("estop", "release", "limits"):
        assert not hasattr(bench, name)
    for op in ("robot.estop", "robot.release", "robot.limits"):
        with pytest.raises(yam.RemoteError) as e:
            bench._l.run(bench.aio._t.request(op))
        assert e.value.code == "unknown_op"
    bench.home()


def test_gripper(bench):
    bench.left.gripper.open()
    assert bench.refresh().left.gripper.position == pytest.approx(0.05, abs=0.003)
    r = bench.left.gripper.close(torque=1.0)
    assert r["position"] < 0.003
    bench.left.gripper.set_width(0.04)
    assert bench.refresh().left.gripper.width == pytest.approx(0.04, abs=0.006)


def test_home_path_and_dehome(bench):
    bench.dehome()
    assert np.allclose(bench.refresh().left.q, 0, atol=2e-3)
    bench.home(path=True)
    assert np.allclose(bench.refresh().right.q, bench.description.arms["right"].home, atol=2e-3)


def test_cameras(bench):
    f = bench.cameras.top.read(depth=True)
    assert f.rgb.shape == (480, 640, 3) and f.rgb.dtype == np.uint8
    assert f.depth.shape == (480, 640)
    assert (f.rgb.sum(axis=2) > 200).sum() > 300  # arms drawn
    assert f.K[0, 2] == 320
    frames = []
    for fr in bench.cameras.wrist_l.stream(fps=30):
        frames.append(fr)
        if len(frames) == 3:
            break
    assert frames[2].t > frames[0].t


def test_observe_act(bench):
    bench.home()
    obs = bench.observe()
    s = obs["observation.state"]
    assert s.shape == (14,)
    assert obs["observation.images.top"].shape == (480, 640, 3)
    a = s.astype(float).copy()
    a[1] += 0.05  # left_joint1
    bench.act(a)
    import time

    time.sleep(0.3)
    assert bench.refresh().left.q[0] == pytest.approx(a[1], abs=3e-3)


def test_world_and_sim(bench):
    bench.world.spawn("cup", "cylinder", size=[0.04, 0.1], pose=[0.4, 0.0, 0.05, 0, 0, 0, 1])
    assert bench.world["cup"].pose.x == pytest.approx(0.4)
    bench.world.set_pose("cup", [0.5, 0.1, 0.05, 0, 0, 0, 1])
    assert bench.world["cup"].pose.y == pytest.approx(0.1)
    bench.world.reset()
    assert bench.world["cup"].pose.x == pytest.approx(0.4)
    assert bench.world.fluid("cup")["inside"] == 0
    bench.sim.pause()
    t0 = bench.sim.time
    bench.sim.step(50)
    assert bench.sim.time == pytest.approx(t0 + 50 / 500, abs=1e-6)
    bench.sim.fast()
    bench.sim.realtime()
    bench.sim.reset(seed=3)
    bench.world.remove("cup")
    assert bench.world.list() == []


async def test_async_api():
    async with await yam.connect_async("mock://") as b:
        await b.home()
        st = await b.state()
        assert st.left.mode == "hold"
        m = await b.left.move_by(dz=-0.02, wait=False)
        await m.wait()
        n = 0
        async for s in b.stream_state(hz=50):
            n += 1
            if n == 3:
                break
        frame = await b.cameras.top.read()
        assert frame.rgb.shape[0] == 480


def test_runtime_camera_add(bench):
    from openyam_bench import Pose

    cam = bench.cameras.add("praxis_wrist", mount="follower_r_hand", pose=Pose.from_xyz_rpy(0, -0.05, 0.02),
                            width=416, height=260, fx=300.0, fy=301.0, cx=210.0, cy=128.0, fps=15)
    f = cam.read(depth=True)
    assert f.rgb.shape == (260, 416, 3) and f.depth.shape == (260, 416)
    assert f.K[0, 0] == 300.0 and f.K[1, 1] == 301.0 and f.K[0, 2] == 210.0 and f.K[1, 2] == 128.0
    # mounted: the camera moves with the hand
    p0 = f.pose
    bench.right.move_by(dz=0.03)
    assert np.linalg.norm(cam.read().pose.position - p0.position) > 0.02
    world = bench.cameras.add("praxis_top", pose=Pose.from_xyz_rpy(0.3, 0, 1.6, roll=np.pi), width=416, height=260, hfov_deg=90)
    assert world.read().pose.is_close(Pose.from_xyz_rpy(0.3, 0, 1.6, roll=np.pi))
    obs = bench.observe()
    assert obs["observation.images.praxis_wrist"].shape == (260, 416, 3)
    bench.cameras.remove("praxis_wrist")
    bench.cameras.remove("praxis_top")
    assert "praxis_wrist" not in bench.cameras.names
    with pytest.raises(yam.RemoteError):
        bench.cameras.remove("top")  # bench cameras are not removable
