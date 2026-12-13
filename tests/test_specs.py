"""The SDK's geometry and gains come from specs + URDFs, not constants."""

import numpy as np
import pytest

from openyam_bench import specs
from openyam_bench.control.gripper import finger_gains, gripper_feedforward, gripper_force
from openyam_bench.control.kinematics import Chain
from openyam_bench.description import default_description
from openyam_bench.geometry import Pose

REPO = specs.repo_root()
needs_repo = pytest.mark.skipif(REPO is None, reason="needs the openyam-bench checkout (specs/ + assets/)")


@pytest.fixture(scope="module")
def desc():
    return default_description()


@needs_repo
def test_bundled_snapshot_is_current():
    assert specs.main(["--check"]) == 0, "bundled snapshot is stale: run `yam specs --sync`"


@needs_repo
def test_bases_tcp_and_cameras_come_from_the_bimanual_urdf(desc):
    bim = (REPO / specs.BIMANUAL_URDF).read_text()
    for side, p in (("left", "follower_l_"), ("right", "follower_r_")):
        arm = desc.arms[side]
        assert np.allclose(arm.base_pose, specs.fixed_transform(bim, "world", p + "link0").to_list(), atol=1e-9)
        # TCP world pose: base @ single-arm chain == bimanual URDF chain world -> follower_x_hand_tcp
        full = Chain.from_urdf(bim, "world", p + "hand_tcp", joint_prefix=p)
        for q in (np.array(arm.home), np.array([0.3, 1.0, 0.8, -0.3, 0.4, 0.5])):
            assert (arm.base @ arm.chain().fk(q)).is_close(full.fk(q), 1e-9, 1e-9)
    top = Pose.from_list(desc.cameras["top"].mount_pose)
    assert top.is_close(specs.fixed_transform(bim, "world", "cam_top_optical"), 1e-8, 1e-8)
    arm_urdf = (REPO / specs.ARM_URDF).read_text()
    wrist = Pose.from_list(desc.cameras["wrist_l"].mount_pose)
    assert wrist.is_close(specs.fixed_transform(arm_urdf, "hand", "cam_wrist_optical"), 1e-8, 1e-8)


def test_v2_geometry(desc):
    """Twin v2 (yam-model b67b39f): Anvil robot_mount frame, bases at x 0.07974, z 0.04001."""
    left, right = desc.arms["left"], desc.arms["right"]
    assert left.base.position == pytest.approx([0.07974, 0.3055, 0.04001], abs=1e-6)
    assert right.base.position == pytest.approx([0.07974, -0.3045, 0.04001], abs=1e-6)
    assert left.home == pytest.approx([0.0, 0.55, 0.573, 0.2, 0.0, 0.0])  # anvil_home_b
    assert left.home_gripper == pytest.approx(0.044)
    # hand_tcp is 0.08 m along hand +Z
    hand = left.hand_chain().fk(np.array(left.home))
    tcp = left.chain().fk(np.array(left.home))
    assert (hand.inverse() @ tcp).position == pytest.approx([0, 0, 0.08], abs=1e-9)


def test_bundled_snapshot_gives_the_same_description(monkeypatch, desc):
    monkeypatch.setenv("OPENYAM_SPECS", "bundled")
    b = default_description()
    assert "bundled" in b.sources["specs"]
    for side in ("left", "right"):
        assert np.allclose(b.arms[side].base_pose, desc.arms[side].base_pose)
        assert b.arms[side].home_waypoints == desc.arms[side].home_waypoints
        q = np.array([0.2, 0.7, 0.6, -0.1, 0.3, -0.2])
        assert b.arms[side].chain().fk(q).is_close(desc.arms[side].chain().fk(q), 1e-12, 1e-12)
    assert b.cameras["top"].mount_pose == desc.cameras["top"].mount_pose


def test_description_round_trips_on_the_wire(desc):
    from openyam_bench.description import BenchDescription

    d2 = BenchDescription.from_wire(desc.to_wire())
    assert d2.arms["left"].gripper.m_per_rad == pytest.approx(0.0174949)
    assert d2.arms["right"].base_pose == desc.arms["right"].base_pose


def test_gripper_law_matches_anvil_and_yam_model(desc):
    g = desc.arms["left"].gripper
    kp, kd = finger_gains(desc.arms["left"].kp[6], desc.arms["left"].kd[6], g.m_per_rad)
    assert kp == pytest.approx(326.7, abs=0.1)  # yam-model anvil_teleop finger drive
    assert kd == pytest.approx(130.7, abs=0.1)
    full = gripper_feedforward(0.015, -0.003, 0.8, g.force_per_torque, g.error_threshold)
    assert full == pytest.approx(-45.7276, abs=1e-3)  # yam-model GRIP_FF_N
    assert gripper_feedforward(-0.003 + g.error_threshold / 2, -0.003, 0.8, g.force_per_torque, g.error_threshold) == pytest.approx(full / 2)
    assert gripper_feedforward(0.01, 0.05, 0.8, g.force_per_torque, g.error_threshold) == 0.0  # opening: PD only
    assert gripper_force(0.02, 0.0, 0.05, 0.8, kp=kp, kd=kd, force_per_torque=g.force_per_torque, threshold=g.error_threshold) == pytest.approx(kp * 0.03)
