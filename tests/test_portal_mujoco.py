"""MuJoCo twin (``openyam_bench.server.mujoco``): physics, kinematics, gripper, cameras, world API, server path.

CPU only. The camera tests need headless OpenGL (Mesa EGL / llvmpipe, or OSMesa); they skip when neither exists.
Keep it light: ``LP_NUM_THREADS=2`` (set by the backend when unset).
"""

from __future__ import annotations

import os
import socket
import threading
import time
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from openyam_bench.control.trajectory import retime  # noqa: E402
from openyam_bench.description import ARM_SIDES, CameraDescription, default_description, ros_prefix  # noqa: E402
from openyam_bench.geometry import Pose  # noqa: E402
from openyam_bench.server.backend import PropSpec  # noqa: E402
from openyam_bench.server.controller import ArmController  # noqa: E402
from openyam_bench.server.mujoco import MujocoBackend, required_assets  # noqa: E402


def _gl_available() -> bool:
    from openyam_bench.server.mujoco import _gl_context

    try:
        _name, ctx = _gl_context(64, 64, None)
        ctx.free()
        return True
    except Exception:  # noqa: BLE001
        return False


needs_gl = pytest.mark.skipif(not _gl_available(), reason="no headless OpenGL (EGL/OSMesa)")


class _Loop:
    """The server's per-tick loop without the network: controllers -> backend."""

    def __init__(self, be: MujocoBackend):
        self.be = be
        self.arms = {s: ArmController(be.description.arms[s]) for s in ARM_SIDES}
        self.step()  # controllers latch the measured state, as on the server's first tick

    def step(self, n: int = 1, record=None):
        be = self.be
        for _ in range(n):
            r = be.read()
            be.write({s: self.arms[s].update(r[s], be.now(), be.dt) for s in ARM_SIDES})
            be.tick()
            if record is not None:
                record(be)

    def run(self, seconds: float, record=None):
        self.step(int(round(seconds / self.be.dt)), record)

    def move(self, side: str, goal, vel: float = 1.0, settle: float = 0.6):
        q0 = self.be.read()[side].q
        tr = retime(np.vstack([q0, np.asarray(goal, float)]), peak_vel=vel, peak_acc=3.0)
        self.arms[side].start_trajectory(tr, self.be.now())
        self.run(tr.duration + settle)
        return tr


@pytest.fixture()
def be():
    b = MujocoBackend(default_description(), render=False)
    yield b
    b.close()


# ----------------------------------------------------------------------------- model
def test_assets_exist_and_description(be):
    missing = [str(p) for p in required_assets() if not p.exists()]
    assert not missing, missing
    d = be.description
    assert be.kind == "mujoco" and {"sim", "world", "cameras", "depth", "effort", "velocity"} <= be.capabilities
    assert set(d.cameras) == {"top", "wrist_l", "wrist_r"}
    for cd in d.cameras.values():
        assert (cd.width, cd.height) == (640, 480)
        assert cd.fps == be.render_hz
    assert be.dt == pytest.approx(1 / d.control_hz) and be.m.opt.timestep == pytest.approx(0.002)
    # starts at Anvil's ready pose (last homing row), gripper at the ready opening
    r = be.read()
    for s in ARM_SIDES:
        assert np.allclose(r[s].q, d.arms[s].home, atol=1e-12)
        assert r[s].gripper_q == pytest.approx(d.arms[s].home_gripper)


def test_no_limits_anywhere(be):
    m = be.m
    assert not m.jnt_limited.any(), "no joint ranges (CONTRACT: NO LIMITS)"
    assert not m.actuator_ctrllimited.any() and not m.actuator_forcelimited.any() and not m.actuator_actlimited.any()
    assert not m.jnt_actfrclimited.any()
    # a target far outside any vendor range is followed, not clamped
    lp = _Loop(be)
    goal = np.array(be.description.arms["left"].home, float)
    goal[0] = 3.6  # past +pi
    lp.move("left", goal, vel=3.0, settle=1.0)
    assert be.read()["left"].q[0] == pytest.approx(3.6, abs=0.02)


def test_fk_matches_sdk_both_arms(be):
    """MuJoCo's hand_tcp site == the SDK chain FK at the description's base (same Anvil numbers)."""
    rng = np.random.default_rng(7)
    m, d = be.m, be.d
    for _ in range(40):
        for s in ARM_SIDES:
            q = rng.uniform(-2.5, 2.5, 6)
            be.set_joint_state(s, q, 0.02)
            site = m.site(ros_prefix(s) + "hand_tcp").id
            a = be.description.arms[s]
            T = a.base @ a.chain().fk(q)
            assert np.allclose(d.site_xpos[site], T.position, atol=1e-9)
            assert np.allclose(d.site_xmat[site].reshape(3, 3), T.rotation, atol=1e-9)


def test_wrist_camera_is_the_mjcf_and_spec_frame(be):
    """Camera pose used for rendering (hand x description mount_pose) == the MJCF's cam_wrist (optical = MuJoCo camera
    frame with y and z flipped)."""
    m, d = be.m, be.d
    be.set_joint_state("left", np.array([0.3, 0.9, 0.7, -0.4, 0.5, -0.8]), 0.03)
    for s, cam in (("left", "wrist_l"), ("right", "wrist_r")):
        cid = m.camera(ros_prefix(s) + "cam_wrist").id
        R_opt = d.cam_xmat[cid].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])
        p = be.camera_pose(cam)
        assert np.allclose(p.position, d.cam_xpos[cid], atol=1e-9)
        assert np.allclose(p.rotation, R_opt, atol=1e-9)
    top = be.camera_pose("top")
    assert np.allclose(top.position, [0.1441, 0.0, 0.7248], atol=1e-6)
    # pole camera looks 60 deg below the horizon toward +X
    assert np.degrees(np.arcsin(-top.rotation[2, 2])) == pytest.approx(60.0, abs=0.01)
    assert top.rotation[0, 2] > 0


# ----------------------------------------------------------------------------- physics
def test_hold_is_still_and_stable(be):
    """Measured stability: the ready pose holds with no drift or chatter for 5 s (gravity compensated like Anvil)."""
    lp = _Loop(be)
    home = np.array(be.description.arms["left"].home)
    vmax = []
    lp.run(5.0, record=lambda b: vmax.append(np.abs(b.d.qvel).max()))
    r = be.read()
    for s in ARM_SIDES:
        assert np.abs(r[s].q - home).max() < 1e-6
    assert max(vmax[-500:]) < 1e-6
    assert be._instabilities == 0 and np.isfinite(be.d.qpos).all()
    # the motor torque reading carries the gravity feed-forward (shoulder/elbow loaded, base yaw not)
    tau = r["left"].tau
    assert abs(tau[0]) < 1e-3 and abs(tau[2]) > 1.0


def test_jog_every_joint_and_home(be):
    """Per-joint jogs (+/-0.1 rad) land within the friction band; home returns to Anvil's ready pose."""
    lp = _Loop(be)
    home = np.array(be.description.arms["left"].home)
    for side in ARM_SIDES:
        for j in range(6):
            for delta in (0.1, -0.1):
                q0 = be.read()[side].q
                goal = q0.copy()
                goal[j] += delta
                lp.move(side, goal)
                q = be.read()[side].q
                assert abs(q[j] - goal[j]) < 0.01, (side, j, delta, q[j] - goal[j])
                others = [k for k in range(6) if k != j]
                assert np.abs(q[others] - goal[others]).max() < 0.01
        lp.move(side, home)
        assert np.abs(be.read()[side].q - home).max() < 0.01
    assert be._instabilities == 0


def test_tracking_a_fast_motion_stays_bounded(be):
    """Both arms swing through a 1.5 s, 0.6 rad excursion and back; tracking error stays bounded, nothing diverges."""
    lp = _Loop(be)
    home = np.array(be.description.arms["left"].home)
    away = home + np.array([0.6, 0.4, -0.4, 0.6, 0.6, 0.6])
    err = []

    def rec(b):
        for s in ARM_SIDES:
            err.append(np.abs(lp.arms[s].q_target - b.read()[s].q).max())

    for side in ARM_SIDES:
        lp.arms[side].start_trajectory(retime(np.vstack([home, away, home]), peak_vel=1.5, peak_acc=6.0), be.now())
    lp.run(4.0, record=rec)
    assert max(err) < 0.15 and np.mean(err) < 0.03
    for s in ARM_SIDES:
        assert np.abs(be.read()[s].q - home).max() < 0.01
    assert be._instabilities == 0 and np.isfinite(be.d.qacc).all()


def test_effort_mode_and_back(be):
    lp = _Loop(be)
    lp.arms["left"].set_effort(np.array([0.4, 0, 0, 0, 0, 0]))
    lp.run(0.5)
    assert be._idx["left"].effort
    assert be.read()["left"].dq[0] > 0.05  # the commanded torque drives the joint
    assert be.read()["left"].tau[0] == pytest.approx(0.4, abs=1e-6)
    lp.arms["left"].stop()  # back to position hold at the measured pose
    lp.run(0.3)
    assert not be._idx["left"].effort
    q_hold = be.read()["left"].q.copy()
    lp.run(1.0)
    assert np.abs(be.read()["left"].q - q_hold).max() < 0.01
    assert be.m.actuator_gainprm[be._idx["left"].act[0], 0] == pytest.approx(be.description.arms["left"].kp[0])


def test_gripper_law_mimic_and_grasp(be):
    """Anvil gripper law on finger_joint1, finger_joint2 follows through the mimic equality: a 30 mm cube is grasped,
    lifted 12 cm and held with no phantom finger motion (the FF is applied every physics step)."""
    lp = _Loop(be)
    d = be.description.arms["left"]
    ai = be._idx["left"]
    trace = []

    def rec(b):
        trace.append((b.d.qpos[ai.f1_q], b.d.qpos[ai.f2_q], b.d.qvel[ai.f1_d]))

    # open fully from the ready opening (44 mm per finger -> 50 mm)
    lp.arms["left"].set_gripper(d.gripper.open)
    lp.run(2.0, record=rec)
    assert be.read()["left"].gripper_q == pytest.approx(0.05, abs=1e-3)
    cube = np.array([0.40, 0.30, -0.092 + 0.015])
    be.world_spawn(PropSpec(name="cube", kind="box", size=[0.03, 0.03, 0.03], pose=[*cube, 0, 0, 0, 1], mass=0.05, friction=0.8))
    lp.run(0.3)
    down = Pose(cube, [0, 1, 0, 0])  # TCP z down, fingers along world y
    chain, base = d.chain(), d.base
    q = be.read()["left"].q
    for dz in (0.10, 0.005):
        q = chain.ik(base.inverse() @ down.translated(0, 0, dz), q).q
        lp.move("left", q)
    trace.clear()
    lp.arms["left"].set_gripper(d.gripper.closed)
    lp.run(1.5, record=rec)
    r = be.read()["left"]
    assert r.gripper_q == pytest.approx(0.015, abs=0.002)  # stopped on the cube faces
    assert lp.arms["left"].grasped()
    # motor torque: the 0.8 N*m closing feed-forward + the PD toward -3 mm (0.1 N*m/rad x 0.018 m / r = 0.10 N*m)
    assert r.gripper_tau == pytest.approx(-0.9, abs=0.05)
    tr = np.array(trace)
    assert np.abs(tr[:, 0] - tr[:, 1]).max() < 1e-3  # mimic follower within 1 mm, even while closing
    q = chain.ik(base.inverse() @ down.translated(0, 0, 0.12), q).q
    lp.move("left", q)
    trace.clear()
    lp.run(1.5, record=rec)
    c = be.world_list()[0]
    assert c.pose.z > cube[2] + 0.10
    tr = np.array(trace)
    assert np.abs(tr[:, 2]).max() < 2e-3  # no phantom finger velocity under a firm grip
    assert np.abs(tr[:, 0] - tr[:, 1]).max() < 1e-3
    assert np.linalg.norm(c.linear_velocity) < 0.01
    assert be._instabilities == 0


@pytest.mark.parametrize("torque", [0.8, 3.0])
def test_off_centre_pinch_on_a_fixed_plate_is_stable(be, torque):
    """openyam-bench#1 shape: a rigid 6 mm plate 20 mm off the hand axis, so the mimic follower finger meets it first,
    closed at Anvil's default 0.8 N*m and at the documented safe maximum 3 N*m. The compliant arm centres on the plate,
    the pads stop on its faces, the follower stays on the leader and nothing pumps energy (GPU PhysX threw parts here)."""
    lp = _Loop(be)
    d = be.description.arms["left"]
    ai = be._idx["left"]
    lp.arms["left"].set_gripper(d.gripper.open)
    lp.run(1.5)
    q = d.chain().ik(d.base.inverse() @ Pose([0.40, 0.25, 0.008], [0, 1, 0, 0]), be.read()["left"].q).q
    lp.move("left", q)
    tcp = d.base @ d.chain().fk(be.read()["left"].q)
    lf = be.d.xpos[be.m.body("follower_l_left_finger").id]
    rf = be.d.xpos[be.m.body("follower_l_right_finger").id]
    axis = (lf - rf) / np.linalg.norm(lf - rf)  # toward the follower (finger_joint2) finger
    assert abs(axis[1]) > 0.99  # hand down, fingers along world y: the plate is a y-thin box
    c = tcp.position + 0.020 * axis
    be.world_spawn(PropSpec(name="plate", kind="box", size=[0.04, 0.006, 0.06], pose=[*c, 0, 0, 0, 1], mass=0.0))
    tr = []
    lp.arms["left"].set_gripper(d.gripper.closed, torque=torque)
    lp.run(2.0, record=lambda b: tr.append((b.d.qpos[ai.f1_q], b.d.qpos[ai.f2_q], b.d.qvel[ai.f1_d], b.d.qvel[ai.f2_d])))
    tr = np.array(tr)
    assert be._instabilities == 0 and np.isfinite(be.d.qpos).all()
    assert tr[-1, 0] == pytest.approx(0.003, abs=0.001) and tr[-1, 1] == pytest.approx(0.003, abs=0.001)  # pads on the faces
    assert np.abs(tr[:, 0] - tr[:, 1]).max() < 0.5e-3  # follower within 0.5 mm of the leader throughout
    assert np.abs(tr[-250:, 2:]).max() < 2e-3  # fingers at rest under the full close: no pump
    assert np.abs(be.d.qvel[ai.dadr]).max() < 0.05


# ----------------------------------------------------------------------------- world API
def test_physics_rate_survives_world_edits():
    be = MujocoBackend(default_description(), render=False, physics_hz=1000.0)
    assert be._substeps == 2 and be.m.opt.timestep == pytest.approx(0.001)
    be.world_spawn(PropSpec(name="b", kind="box", size=[0.03, 0.03, 0.03], pose=[0.5, 0, 0.1, 0, 0, 0, 1], mass=0.05))
    assert be.m.opt.timestep == pytest.approx(0.001)
    t0 = be.now()
    be.write({})
    be.tick()
    assert be.now() - t0 == pytest.approx(be.dt)


def test_world_spawn_set_pose_remove_reset_keeps_arm_state(be):
    lp = _Loop(be)
    q = np.array([0.2, 0.8, 0.7, -0.3, 0.1, 0.2])
    lp.move("right", q)
    q_before = be.read()["right"].q.copy()
    p = be.world_spawn(PropSpec(name="ball", kind="sphere", size=[0.02], pose=[0.6, 0.0, 0.2, 0, 0, 0, 1], mass=0.03))
    assert p.name == "ball" and p.pose.z == pytest.approx(0.2)
    be.world_spawn(PropSpec(name="post", kind="cylinder", size=[0.02, 0.1], pose=[0.5, -0.2, -0.042, 0, 0, 0, 1], mass=0.0))
    assert np.allclose(be.read()["right"].q, q_before, atol=1e-9)  # recompile kept the arms
    lp.run(1.0)
    ball = {s.name: s for s in be.world_list()}["ball"]
    assert ball.pose.z == pytest.approx(-0.092 + 0.02, abs=2e-3)  # fell onto the table
    be.world_set_pose("post", Pose([0.55, -0.25, -0.042]))
    assert {s.name: s for s in be.world_list()}["post"].pose.x == pytest.approx(0.55)
    be.world_reset()
    w = {s.name: s for s in be.world_list()}
    assert w["ball"].pose.z == pytest.approx(0.2) and w["post"].pose.x == pytest.approx(0.5)
    be.world_remove("ball")
    assert [s.name for s in be.world_list()] == ["post"]
    lp.run(0.2)
    assert np.abs(be.read()["right"].q - q_before).max() < 0.01


# ----------------------------------------------------------------------------- cameras
@needs_gl
def test_cameras_render_fresh_exact_and_never_block():
    be = MujocoBackend(default_description(), render_hz=10.0)
    try:
        be.start()
        lp = _Loop(be)
        frames = {n: be.read_camera(n) for n in ("top", "wrist_l", "wrist_r")}
        for n, f in frames.items():
            cd = be.description.cameras[n]
            assert f.rgb.shape == (cd.height, cd.width, 3) and f.rgb.dtype == np.uint8
            assert f.rgb.std() > 10  # a real image, not a flat fill
            assert np.allclose(f.K, cd.intrinsics)
        assert be.status()["render"]["gl"] in ("egl", "osmesa")
        # read_camera returns immediately (rendering is on its own thread)
        t0 = time.perf_counter()
        for _ in range(200):
            be.read_camera("top")
        assert (time.perf_counter() - t0) / 200 < 1e-3
        # fresh: after motion, new frames show the new state and carry its sim time
        lp.move("left", np.array([0.0, 1.2, 0.9, -0.6, 0.0, 0.0]), vel=2.0, settle=0.2)
        t_state = be.now()
        deadline = time.time() + 10
        while time.time() < deadline:
            fs = {n: be.read_camera(n) for n in frames}
            if all(f.t >= t_state for f in fs.values()):
                break
            time.sleep(0.02)
        assert all(f.t >= t_state for f in fs.values())
        assert np.abs(fs["wrist_l"].rgb.astype(int) - frames["wrist_l"].rgb.astype(int)).mean() > 5  # it moved
        assert fs["wrist_l"].pose.is_close(be.camera_pose("wrist_l"), 1e-6, 1e-6)
        # idle: nothing moves -> the exact image is re-issued with the current time, not re-rendered
        # settle exactly on the held targets (MuJoCo's soft friction loss would otherwise let J2/J3 creep for seconds)
        for s in ARM_SIDES:
            be.set_joint_state(s, lp.arms[s].q_target, be.read()[s].gripper_q)
        lp.run(0.2)
        t_rest = be.now()
        deadline = time.time() + 10
        while time.time() < deadline and min(be.read_camera(n).t for n in frames) < t_rest:
            time.sleep(0.02)
        n_frames = be._renderer.info["frames"]
        lp.run(0.4)
        t_idle = be.now()
        deadline = time.time() + 5
        while time.time() < deadline and be.read_camera("top").t < t_idle:
            time.sleep(0.02)
        assert be.read_camera("top").t == pytest.approx(t_idle)
        assert be._renderer.info["frames"] == n_frames and be._renderer.info["reissued"] > 0
        fr = be.freshness()
        assert set(fr["cameras"]) >= {"top", "wrist_l", "wrist_r"} and fr["render"]["gl"] in ("egl", "osmesa")
        # rendering yields to physics: Mesa's raster threads run niced below the control thread (the render thread not)
        tasks = Path(f"/proc/{os.getpid()}/task")
        if tasks.exists():
            nice = {}
            for d in tasks.iterdir():
                try:
                    stat = d.joinpath("stat").read_text().rsplit(") ", 1)[1].split()
                    nice[int(d.name)] = (d.joinpath("comm").read_text().strip(), int(stat[16]))
                except (OSError, ValueError, IndexError):
                    continue
            base = nice[threading.get_native_id()][1]
            assert nice[be._renderer.native_id][1] == base
            raster = [n for c, n in nice.values() if c.startswith("llvmpipe")]
            assert all(n == min(19, base + 10) for n in raster)
    finally:
        be.close()


def test_wireframe_fallback_without_opengl():
    """No usable GL (or gl="wireframe"): cameras still deliver frames with the real pinhole and pose, never block."""
    be = MujocoBackend(default_description(), gl="wireframe", render_hz=10.0)
    try:
        be.start()
        f = be.read_camera("top")
        assert be.status()["render"]["gl"] == "wireframe" and be.status()["render"]["error"] is None
        assert f.rgb.shape == (480, 640, 3) and f.rgb.std() > 5
        assert f.pose.is_close(be.camera_pose("top"), 1e-6, 1e-6)
    finally:
        be.close()


@needs_gl
def test_pinhole_projection_and_depth_match_the_description():
    """A marker sphere lands on the pixel the description's K and pose predict (any principal point), depth is metric."""
    desc = default_description()
    top = desc.cameras["top"]
    desc.cameras["probe"] = CameraDescription("probe", "/probe", "/probe", width=800, height=450, mount="world",
                                              mount_pose=list(top.mount_pose), fx=420.0, fy=420.0, cx=440.0, cy=200.0)
    be = MujocoBackend(desc, render_hz=10.0)
    pts = [(0.45, 0.25, -0.07), (0.70, -0.30, -0.07)]
    for i, p in enumerate(pts):
        be.world_spawn(PropSpec(name=f"m{i}", kind="sphere", size=[0.012], pose=[*p, 0, 0, 0, 1], mass=0.0, color=[1, 0, 0]))
    try:
        be.start()
        for name in ("top", "probe"):
            f = None
            deadline = time.time() + 10
            while time.time() < deadline:
                f = be.read_camera(name, depth=True)
                if f.depth is not None:
                    break
                time.sleep(0.05)
            assert f is not None and f.depth is not None and f.depth.shape == f.rgb.shape[:2]
            img = f.rgb.astype(int)
            red = (img[:, :, 0] - np.maximum(img[:, :, 1], img[:, :, 2])) > 40  # lit and shaded sides of the red marker
            ys, xs = np.nonzero(red)
            W2C = f.pose.inverse()
            for p in pts:
                c = W2C.apply(np.array(p))
                u, v = f.K[0, 0] * c[0] / c[2] + f.K[0, 2], f.K[1, 1] * c[1] / c[2] + f.K[1, 2]
                sel = (np.abs(xs - u) < 40) & (np.abs(ys - v) < 40)
                assert sel.sum() > 20, (name, p)
                assert abs(xs[sel].mean() - u) < 1.5 and abs(ys[sel].mean() - v) < 1.5, (name, p, xs[sel].mean() - u, ys[sel].mean() - v)
                z = f.depth[int(round(v)), int(round(u))]
                assert z == pytest.approx(c[2] - 0.012, abs=0.004)  # sphere surface toward the camera
    finally:
        be.close()


@needs_gl
def test_control_loop_keeps_realtime_while_cameras_stream():
    """BenchServer in realtime with all three cameras subscribed while both arms move: physics keeps wall-clock pace."""
    from openyam_bench.server.core import BenchServer

    be = MujocoBackend(default_description(), render_hz=10.0)
    srv = BenchServer(be, host="127.0.0.1", port=_free_port(), mode="realtime")
    got: dict[str, list[float]] = {n: [] for n in be.description.cameras}
    th = srv.run_in_thread(serve_network=False)
    try:
        for n in got:
            srv.subscribe_camera(n, 10.0, False, lambda f, n=n: got[n].append(f.t))
        home = np.array(be.description.arms["left"].home)
        away = home + np.array([0.5, 0.3, -0.3, 0.5, 0.5, 0.5])

        def go():
            for s in ARM_SIDES:
                srv.arms[s].start_trajectory(retime(np.vstack([home, away, home]), peak_vel=0.8, peak_acc=3.0), be.now())

        srv.call(go).result(5)
        w0, s0 = time.monotonic(), be.now()
        time.sleep(3.0)
        rate = (be.now() - s0) / (time.monotonic() - w0)
        assert rate > 0.85, f"sim ran at {rate:.2f} x realtime while rendering"
        for n, ts in got.items():
            assert len(set(ts)) >= 6, (n, len(set(ts)))  # fresh frames kept coming (about 10 Hz target)
    finally:
        srv.stop()
        th.join(10)


@needs_gl
def test_home_and_jog_through_the_sdk():
    """End to end through the WebSocket server and the sync client: jog (move_joints by a delta) and home()."""
    import openyam_bench as yam
    from openyam_bench.server.core import BenchServer

    port = _free_port()
    be = MujocoBackend(default_description(), render_hz=5.0)
    srv = BenchServer(be, host="127.0.0.1", port=port, mode="realtime")
    th = srv.run_in_thread(serve_network=True)
    bench = yam.connect(f"ws://127.0.0.1:{port}", timeout=20)
    try:
        assert bench.backend == "mujoco" and bench.simulated
        assert set(bench.cameras.names) == {"top", "wrist_l", "wrist_r"}
        home = np.array(bench.description.arms["left"].home)
        q0 = bench.left.q
        goal = q0.copy()
        goal[0] += 0.15
        bench.left.move_joints(goal, speed=1.0)
        time.sleep(0.4)
        assert np.abs(bench.refresh().left.q - goal).max() < 0.01
        bench.right.gripper.set(0.05, wait=False)
        bench.home()
        time.sleep(0.4)
        st = bench.refresh()
        assert np.abs(st.left.q - home).max() < 0.01 and np.abs(st.right.q - home).max() < 0.01
        f = bench.cameras["top"].read()
        assert f.rgb.shape == (480, 640, 3)
    finally:
        bench.close()
        srv.stop()
        th.join(10)


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]
