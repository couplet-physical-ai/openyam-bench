import numpy as np

from openyam_bench import protocol as P
from openyam_bench.geometry import Pose


def test_msgpack_ndarray_roundtrip():
    msg = {"id": 1, "op": "x", "args": {"a": np.arange(12, dtype=np.float32).reshape(3, 4), "img": np.zeros((4, 5, 3), np.uint8), "s": "hi", "b": b"\x00\x01"}}
    out = P.decode(P.encode(msg))
    assert out["args"]["a"].dtype == np.float32 and out["args"]["a"].shape == (3, 4)
    assert np.array_equal(out["args"]["a"], msg["args"]["a"])
    assert out["args"]["img"].shape == (4, 5, 3)
    assert out["args"]["b"] == b"\x00\x01"


def test_json_roundtrip_bytes_and_poses():
    msg = {"pose": Pose.from_xyz_rpy(1, 2, 3), "b": b"abc", "a": np.array([1.0, 2.0])}
    out = P.decode_json(P.encode_json(msg))
    assert out["b"] == b"abc"
    assert Pose.from_list(out["pose"]).is_close(msg["pose"])
    assert out["a"] == [1.0, 2.0]


def test_ops_table_has_docs():
    assert P.PROTOCOL == "openyam-bench/1"
    for op, doc in P.OPS.items():
        assert "." in op or op in ("hello", "subscribe", "unsubscribe")
        assert doc
