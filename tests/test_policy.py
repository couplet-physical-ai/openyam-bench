"""PolicyRunner with plain-Python policies against the mock bench."""

import numpy as np
import pytest

import openyam_bench as yam
from openyam_bench.policy import Policy, PolicyRunner, load_policy


class ChunkPolicy:
    """Returns 24-row chunks nudging left_joint1 (index 1), like a 15 Hz chunked VLA."""

    fps = 15.0

    def __init__(self, rows: int = 24):
        self.rows = rows
        self.calls = 0
        self.resets = 0
        self.seen_keys: set = set()

    def reset(self):
        self.resets += 1

    def select_action(self, obs):
        self.calls += 1
        self.seen_keys |= set(obs)
        s = np.asarray(obs["observation.state"], dtype=float)
        chunk = np.repeat(s[None], self.rows, axis=0)
        chunk[:, 1] += 0.002 * np.arange(1, self.rows + 1)
        return chunk


@pytest.fixture(scope="module")
def bench():
    b = yam.connect("mock://")
    yield b
    b.close()


def test_protocol_check():
    assert isinstance(ChunkPolicy(), Policy)


def test_chunked_policy_sim_sync(bench):
    bench.home()
    pol = ChunkPolicy()
    q0 = bench.left.q[0]
    r = PolicyRunner(bench, pol, task="pour", sync="sim").run(steps=48)
    assert r["steps"] == 48 and pol.calls == 2 and pol.resets == 1
    assert {"observation.state", "observation.images.top", "task", "timestamp"} <= pol.seen_keys
    assert bench.refresh().left.q[0] == pytest.approx(q0 + 2 * 0.048, abs=0.02)


def test_n_action_steps_and_async(bench):
    bench.home()
    pol = ChunkPolicy()
    r = PolicyRunner(bench, pol, n_action_steps=8, fps=50, async_inference=True, requery_at=2).run(steps=40)
    assert r["steps"] == 40 and pol.calls >= 5


def test_bad_width_raises(bench):
    class Bad:
        def reset(self):
            pass

        def select_action(self, obs):
            return np.zeros(7)

    with pytest.raises(ValueError):
        PolicyRunner(bench, Bad(), sync="sim").run(steps=1)


def test_load_policy_spec():
    pol = load_policy("tests.test_policy:ChunkPolicy", rows=4)
    assert isinstance(pol, ChunkPolicy) and pol.rows == 4
