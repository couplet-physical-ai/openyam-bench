import numpy as np
import pytest

from openyam_bench.control.kinematics import Chain, IKError
from openyam_bench.control.trajectory import Trajectory, cartesian_line, min_jerk, min_jerk_duration, retime
from openyam_bench.description import ARM_JOINTS, default_description
from openyam_bench.geometry import Pose, rotation_error


@pytest.fixture(scope="module")
def desc():
    return default_description()


@pytest.fixture(scope="module")
def chain(desc):
    return desc.arms["left"].chain()


def test_chain_matches_anvil_names(chain, desc):
    assert chain.joint_names == list(ARM_JOINTS)
    assert chain.dof == 6
    assert desc.arms["left"].ros_joint_names[0] == "follower_l_joint1"
    assert desc.arms["right"].ros_joint_names[-1] == "follower_r_finger_joint1"


def test_state_names_follow_anvil_converter(desc):
    names = desc.state_names()
    assert len(names) == 14
    assert names[0] == "left_finger_joint1" and names[1] == "left_joint1"
    assert names[7] == "right_finger_joint1" and names[-1] == "right_joint6"


def test_jacobian_matches_finite_difference(chain):
    q = np.array([0.1, 0.6, 0.7, -0.2, 0.3, -0.4])
    J = chain.jacobian(q)
    eps = 1e-6
    T0 = chain.fk_matrix(q)
    for i in range(6):
        dq = np.zeros(6)
        dq[i] = eps
        T1 = chain.fk_matrix(q + dq)
        assert np.allclose(J[:3, i], (T1[:3, 3] - T0[:3, 3]) / eps, atol=1e-5)
        assert np.allclose(J[3:, i], rotation_error(T0[:3, :3], T1[:3, :3]) / eps, atol=1e-5)


# i2RT YAM reference ranges, used ONLY to sample test configurations (never enforced)
LO = np.array([-2.5, 0.1, 0.1, -1.6, -1.5, -2.0])
HI = np.array([3.0, 3.5, 3.0, 1.5, 1.5, 2.0])


def test_no_limits_in_chain(chain):
    assert not any(hasattr(j, "lower") or hasattr(j, "upper") for j in chain.joints)
    assert not hasattr(chain, "clamp")
    # far outside any vendor range: FK and IK still just work
    q = np.array([5.0, -4.0, 6.0, 3.0, -3.0, 9.0])
    r = chain.ik(chain.fk(q), q + 0.05, restarts=0)
    assert r.success and chain.fk(r.q).is_close(chain.fk(q), 1e-4, 1e-3)
    assert np.allclose(r.q, q, atol=1e-2)  # stays on the seed's branch, unclamped


def test_ik_roundtrip_near_seed(chain):
    rng = np.random.default_rng(3)
    for _ in range(50):
        q = rng.uniform(LO, HI)
        r = chain.ik(chain.fk(q), q + rng.normal(0, 0.1, 6), restarts=0)
        assert r.success, (q, r)
        assert chain.fk(r.q).is_close(chain.fk(q), 1e-4, 1e-3)


def test_ik_global_mostly_succeeds(chain):
    rng = np.random.default_rng(4)
    ok = 0
    for _ in range(30):
        q = rng.uniform(LO, HI)
        ok += chain.ik(chain.fk(q), np.array([0, 0.55, 0.573, 0.2, 0, 0])).success
    assert ok >= 27


def test_ik_unreachable_raises(chain):
    with pytest.raises(IKError):
        chain.ik(Pose((3.0, 0, 0)), restarts=1, raise_on_fail=True)


def test_min_jerk_timing_is_exact():
    q0, q1 = np.zeros(6), np.array([1.0, -0.5, 0.2, 0, 0, 2.0])
    tr = min_jerk(q0, q1, peak_vel=1.0, peak_acc=3.0, rate_hz=500)
    assert np.allclose(tr.positions[0], q0) and np.allclose(tr.positions[-1], q1)
    assert tr.duration == pytest.approx(min_jerk_duration(q0, q1, 1.0, 3.0))
    assert np.max(np.abs(tr.velocities)) == pytest.approx(1.0, rel=0.02)  # nominal peak reached
    # a requested duration is used EXACTLY, however fast (no limits, no stretching)
    fast = min_jerk(q0, q1, 0.01, rate_hz=10000)
    assert fast.duration == pytest.approx(0.01)
    assert np.max(np.abs(fast.sample(0.005)[1])) > 300


def test_trajectory_sampling_is_c1():
    tr = retime([[0, 0], [1, 0.5], [0.5, 1.0], [0, 0]], peak_vel=1.0, peak_acc=2.0)
    q, dq = tr.sample(-1)
    assert np.allclose(q, [0, 0]) and np.allclose(dq, 0)
    q, dq = tr.sample(tr.duration + 1)
    assert np.allclose(q, [0, 0])
    for t in tr.times[1:-1]:
        a, va = tr.sample(t - 1e-7)
        b, vb = tr.sample(t + 1e-7)
        assert np.allclose(a, b, atol=1e-5) and np.allclose(va, vb, atol=1e-3)
    rs = tr.resample(30)
    assert rs.times[1] == pytest.approx(1 / 30, rel=0.2)
    w = Trajectory.from_wire(tr.to_wire())
    assert np.allclose(w.positions, tr.positions)


def test_cartesian_line_is_straight(chain):
    q0 = np.array([0.0, 0.55, 0.573, 0.2, 0.0, 0.0])
    start = chain.fk(q0)
    goal = start.translated(0.05, 0.03, -0.04)
    tr = cartesian_line(chain, q0, goal, rate_hz=100)
    assert chain.fk(tr.positions[-1]).is_close(goal, 2e-4, 2e-3)
    assert cartesian_line(chain, q0, goal, duration=0.05).duration == pytest.approx(0.05)
    d = goal.position - start.position
    for q in tr.positions[:: max(1, len(tr.positions) // 10)]:
        p = chain.fk(q).position - start.position
        off = p - np.dot(p, d) / np.dot(d, d) * d
        assert np.linalg.norm(off) < 1e-3
