"""Isaac Sim regression tests. Run on the GPU box inside the Isaac venv:

    source ~/isaaclab3/env.sh && cd <repo> && python -m pytest -q -m isaac tests/test_isaac.py

Skipped anywhere ``isaacsim`` is not importable (a workstation, CI).
"""

import os

import numpy as np
import pytest

isaacsim = pytest.importorskip("isaacsim")

from openyam_bench.description import default_description  # noqa: E402
from openyam_bench.geometry import Pose  # noqa: E402
from openyam_bench.server.backend import ArmCommand, PropSpec  # noqa: E402

pytestmark = pytest.mark.isaac


@pytest.fixture(scope="module")
def be():
    from openyam_bench.server.isaac import IsaacBackend

    b = IsaacBackend(default_description("isaac"))
    b.start()
    os.environ["OPENYAM_ISAAC_STARTED"] = "1"  # tests/conftest.py exits with pytest's status after the summary
    yield b
    # no b.close(): Kit's fast shutdown would exit the process with 0 before pytest reports


def _hold(be, q, steps=240):
    cmd = ArmCommand("position", np.asarray(q, float), np.zeros(6), None, 0.05, 0.8)
    be.write({"left": cmd, "right": cmd})
    for _ in range(steps):
        be.tick()
    return be.read()


def test_world_remove_keeps_server_alive(be):
    home = be.description.arms["left"].home
    _hold(be, home)
    names = [f"box{i}" for i in range(7)]
    for i, n in enumerate(names):
        be.world_spawn(PropSpec(name=n, kind="box", size=[0.04, 0.04, 0.04], pose=Pose((0.35, -0.15 + 0.05 * i, 0.3)).to_list(), mass=0.1))
    _hold(be, home, 120)
    assert len([p for p in be.world_list() if p.name.startswith("box")]) == 7
    for n in names:
        be.world_remove(n)
        be.tick()
    r = _hold(be, home)  # joints still readable and the arm still tracks
    assert np.abs(r["left"].q - np.asarray(home)).max() < 0.01
    assert not [p for p in be.world_list() if p.name.startswith("box")]
    # same name again after removal
    be.world_spawn(PropSpec(name="box0", kind="box", size=[0.04, 0.04, 0.04], pose=Pose((0.35, 0.0, 0.3)).to_list(), mass=0.1))
    _hold(be, home, 60)
    assert any(p.name == "box0" for p in be.world_list())
    be.world_remove("box0")
    r = _hold(be, home, 60)
    assert np.isfinite(r["right"].q).all()


def test_gravity_feedforward_holds(be):
    q = np.array([0.3, 1.0, 0.8, -0.3, 0.4, 0.5])
    r = _hold(be, q, 720)
    assert np.abs(r["left"].q - q).max() < 0.01


def _raw_fingers(be, side):
    a = be._arms[side]
    names = list(a.view.dof_names)
    q = a.view.get_dof_positions().numpy().reshape(-1)
    return {n.rsplit("_", 2)[-2] + "_" + n.rsplit("_", 1)[-1]: float(q[i]) for i, n in enumerate(names) if "finger_joint" in n}


def test_geometry_matches_specs(be):
    """Arm bases read from the stage and the top camera sit at URDF frames (twin v2)."""
    spec = default_description("isaac")
    for side in ("left", "right"):
        got = Pose.from_list(be.description.arms[side].base_pose)
        assert got.is_close(Pose.from_list(spec.arms[side].base_pose), 1e-3, 1e-3), (side, got)
    fr = be.read_camera("top")
    assert fr.pose.is_close(Pose.from_list(spec.cameras["top"].mount_pose), 2e-3, 1e-2)
    fr = be.read_camera("wrist_l", depth=True)
    hand = spec.arms["left"].base @ spec.arms["left"].hand_chain().fk(be.read()["left"].q)
    assert fr.pose.is_close(hand @ Pose.from_list(spec.cameras["wrist_l"].mount_pose), 3e-3, 2e-2)
    # the wrist camera must not see its own lens barrel (a black disc ~12 mm away)
    assert float(np.nanmedian(fr.depth)) > 0.05, np.nanpercentile(fr.depth, [5, 50, 95])


def test_gripper_mimic_close_open(be):
    home = np.asarray(be.description.arms["right"].home)
    a = be._arms["right"]
    assert len(a.grip_idx) == 1, "finger_joint2 follows finger_joint1 (mimic): only the leader is driven"
    cmd = ArmCommand("position", home, np.zeros(6), None, -0.003, 0.8)
    be.write({"left": cmd, "right": cmd})
    for _ in range(240):
        be.tick()
    f = _raw_fingers(be, "right")
    assert f["finger_joint1"] < 0.004
    assert abs(f["finger_joint1"] - f["finger_joint2"]) < 1e-3
    cmd = ArmCommand("position", home, np.zeros(6), None, 0.05, 0.8)
    be.write({"left": cmd, "right": cmd})
    for _ in range(480):
        be.tick()
    r = be.read()["right"]
    assert r.gripper_q > 0.045
    assert abs(_raw_fingers(be, "right")["finger_joint2"] - r.gripper_q) < 1e-3


def test_gripper_squeezes_with_anvil_feedforward(be):
    """Close on a 30 mm static cylinder between the left fingers: stops at the radius, squeezes ~50 N."""
    side = "left"
    arm = be.description.arms[side]
    home = np.asarray(arm.home)
    open_ = ArmCommand("position", home, np.zeros(6), None, 0.05, 0.8)
    be.write({"left": open_, "right": open_})
    for _ in range(480):
        be.tick()
    tcp = arm.base @ arm.chain().fk(be.read()[side].q)
    # cylinder axis along the TCP x axis: the fingers (TCP y) see its 30 mm diameter
    ry = Pose.from_xyz_rpy(pitch=np.pi / 2)
    be.world_spawn(PropSpec(name="jaw_cyl", kind="cylinder", size=[0.015, 0.06], pose=(tcp @ ry).to_list(), mass=0.0))
    close = ArmCommand("position", home, np.zeros(6), None, -0.003, 0.8)
    be.write({"left": close, "right": open_})
    for _ in range(360):
        be.tick()
    r = be.read()[side]
    f = _raw_fingers(be, side)
    be.world_remove("jaw_cyl")
    assert 0.010 < r.gripper_q < 0.017, r.gripper_q
    assert abs(f["finger_joint1"] - f["finger_joint2"]) < 1e-3
    # motor torque (N*m, like the real MIT feedback) = Anvil feed-forward 0.8 + PD kp*(err)/m_per_rad, opposed by the object
    g = arm.gripper
    want = 0.8 + arm.kp[6] * (r.gripper_q - (-0.003)) / g.m_per_rad
    assert -r.gripper_tau == pytest.approx(want, rel=0.15), (r.gripper_tau, want)
