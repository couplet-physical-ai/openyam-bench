import numpy as np
import pytest

from openyam_bench.geometry import Pose, matrix_to_quat, quat_slerp, quat_to_matrix, rotation_error, rpy_to_matrix


def test_rpy_roundtrip():
    rng = np.random.default_rng(0)
    for _ in range(200):
        r, p, y = rng.uniform(-3, 3), rng.uniform(-1.5, 1.5), rng.uniform(-3, 3)
        R = rpy_to_matrix(r, p, y)
        q = matrix_to_quat(R)
        assert np.allclose(quat_to_matrix(q), R, atol=1e-9)
        assert np.allclose(Pose.from_xyz_rpy(0, 0, 0, r, p, y).rpy, [r, p, y], atol=1e-7)


def test_quaternion_order_is_xyzw():
    # +90 deg about z
    p = Pose.from_xyz_rpy(yaw=np.pi / 2)
    assert np.allclose(p.quat, [0, 0, np.sqrt(0.5), np.sqrt(0.5)])
    assert np.allclose(p.apply([1, 0, 0]), [0, 1, 0])


def test_compose_inverse():
    a = Pose.from_xyz_rpy(0.1, -0.2, 0.3, 0.4, -0.5, 0.6)
    b = Pose.from_xyz_rpy(-0.3, 0.2, 0.1, -0.1, 0.2, -0.3)
    assert (a @ a.inverse()).is_close(Pose.identity(), 1e-12, 1e-7)
    assert np.allclose((a @ b).matrix, a.matrix @ b.matrix)
    assert Pose.from_list(a.to_list()).is_close(a)


def test_translated_and_rotated():
    p = Pose.from_xyz_rpy(1, 2, 3, yaw=np.pi / 2)
    assert np.allclose(p.translated(dx=1).position, [2, 2, 3])
    assert np.allclose(p.translated(dx=1, local=True).position, [1, 3, 3])
    assert np.allclose(p.rotated(yaw=-np.pi / 2).rpy, [0, 0, 0], atol=1e-9)


def test_slerp_and_rotation_error():
    a = Pose.from_xyz_rpy(yaw=0.0)
    b = Pose.from_xyz_rpy(yaw=1.0)
    mid = quat_slerp(a.quat, b.quat, 0.5)
    assert np.allclose(Pose((0, 0, 0), mid).rpy, [0, 0, 0.5])
    e = rotation_error(a.rotation, b.rotation)
    assert np.allclose(e, [0, 0, 1.0])


def test_bad_inputs():
    with pytest.raises(ValueError):
        Pose((0, 0), (0, 0, 0, 1))
    with pytest.raises(ValueError):
        Pose.from_list([0, 0, 0])
