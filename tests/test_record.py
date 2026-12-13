"""Recording: LeRobot v3 datasets and Anvil MCAP sessions, checked against Anvil's real pipeline."""

from __future__ import annotations

import json
import os
import subprocess
import time
from pathlib import Path

import numpy as np
import pytest

pa = pytest.importorskip("pyarrow")
pq = pytest.importorskip("pyarrow.parquet")
av = pytest.importorskip("av")

import openyam_bench as yam  # noqa: E402
from openyam_bench.description import default_description  # noqa: E402
from openyam_bench.record.features import converter_config, joint_state_names, lerobot_features  # noqa: E402

CONVENV = Path("/tmp/yam-api-research/anvil/convenv")
GOAL = [0.4, 0.8, 0.7, -0.1, 0.2, 0.3]

# meta/info.json features of a real `mcap-convert --robot-type anvil_yam` run on OpenYAM-shaped
# data (ANVIL-INTERFACE.md 4.2.2, artifacts/info.openyam_bimanual.SYNTHETIC.json), verbatim.
_NAMES = [f"{s}_{j}" for s in ("left", "right") for j in ("finger_joint1", "joint1", "joint2", "joint3", "joint4", "joint5", "joint6")]
_VIDEO = {
    "dtype": "video", "shape": [3, 480, 640], "names": ["channel", "height", "width"],
    "info": {"video.height": 480, "video.width": 640, "video.codec": "h264", "video.pix_fmt": "yuv420p",
             "video.is_depth_map": False, "video.fps": 30, "video.channels": 3, "has_audio": False},
}
ANVIL_FEATURES = {
    "observation.images.wrist_l": _VIDEO,
    "observation.images.wrist_r": _VIDEO,
    "observation.images.top": _VIDEO,
    "observation.state": {"dtype": "float32", "shape": [14], "names": _NAMES},
    "action": {"dtype": "float32", "shape": [14], "names": _NAMES},
    "timestamp": {"dtype": "float32", "shape": [1], "names": None},
    "frame_index": {"dtype": "int64", "shape": [1], "names": None},
    "episode_index": {"dtype": "int64", "shape": [1], "names": None},
    "index": {"dtype": "int64", "shape": [1], "names": None},
    "task_index": {"dtype": "int64", "shape": [1], "names": None},
}


def _anvil_keys(features: dict, cameras: list[str]) -> dict:
    """Rename our camera keys to the converter run's (wrist_l, wrist_r, top), keeping order."""
    ren = {f"observation.images.{c}": f"observation.images.{a}" for c, a in zip(cameras, ("wrist_l", "wrist_r", "top"), strict=False)}
    return {ren.get(k, k): v for k, v in features.items()}


def _table(root: Path, rel: str):
    return pq.read_table(root / rel)


def _video_frames(path: Path) -> int:
    with av.open(str(path)) as c:
        return sum(1 for _ in c.demux(c.streams.video[0]) if _.size)


@pytest.fixture(scope="module")
def bench():
    b = yam.connect("mock://")
    yield b
    b.close()


@pytest.fixture(scope="module")
def rig():
    """In-process server (for formats the client API does not expose yet) + a client."""
    from openyam_bench.server.core import BenchServer
    from openyam_bench.server.mock import MockBackend
    from openyam_bench.record.recorder import Recorder

    srv = BenchServer(MockBackend(default_description("mock")), host="127.0.0.1", port=0)
    rec = Recorder()
    srv.plugins.append(rec)
    srv.run_in_thread()
    b = yam.connect(f"ws://127.0.0.1:{srv.net.bound_port}")
    yield srv, rec, b
    b.close()
    srv.stop()


def _record_paused(srv, rec, b, steps: int, **begin) -> dict:
    """Record ``steps`` control ticks in paused mode (deterministic), moving the left arm."""
    b.sim.pause()
    try:
        out = srv.call(lambda: rec.begin(**begin)).result(30)
        b.left.move_joints(GOAL, speed=1.5, wait=False)
        b.sim.step(steps)
        res = srv.call(lambda: rec.end(save=True)).result(30).result(120)
    finally:
        b.sim.realtime()
    assert res["saved"]
    return {**out, **res}


# ------------------------------------------------------------------------------ static
def test_features_match_anvil_converter():
    d = default_description()
    cams = list(d.cameras)
    feats = lerobot_features(d)
    assert list(_anvil_keys(feats, cams)) == list(ANVIL_FEATURES)
    assert _anvil_keys(feats, cams) == ANVIL_FEATURES
    extra = lerobot_features(d, extras=True)
    assert list(extra)[len(cams) + 2 : len(cams) + 4] == ["observation.velocity", "observation.effort"]


def test_topic_table_and_config_file(monkeypatch):
    monkeypatch.delenv("OPENYAM_TOP_CAMERA", raising=False)
    d = default_description()
    names = joint_state_names(d)
    assert names[:2] == ["follower_l_finger_joint1", "follower_l_joint1"] and names[7] == "follower_r_finger_joint1"
    cfg = Path(yam.__file__).parent / "record" / "configs" / "openyam_bimanual_quest.yaml"
    assert cfg.read_text() == converter_config(d)


def test_letterbox_geometry():
    from openyam_bench.record.lerobot_v3 import letterbox

    img = np.full((720, 1280, 3), 200, np.uint8)
    out = letterbox(img, (640, 480))
    assert out.shape == (480, 640, 3)
    assert (out[:60] == 0).all() and (out[-60:] == 0).all() and (out[60:420] == 200).all()  # 640x360 centred
    same = np.zeros((480, 640, 3), np.uint8)
    assert letterbox(same, (640, 480)) is same


# ------------------------------------------------------------------------------ LeRobot via the client
def test_record_lerobot_episode_and_append(bench, tmp_path):
    root = tmp_path / "ds"
    cams = list(bench.description.cameras)
    names = bench.description.state_names()
    bench.home()
    with bench.recording(str(root), task="test"):
        bench.left.move_joints(GOAL, speed=1.5, wait=False)
        time.sleep(2.5)  # 30 fps; a loaded CI runner drops a few frames, so the bounds are wide
    ep0 = bench.last_episode
    n0 = ep0["frames"]
    assert ep0["episode_index"] == 0 and 50 <= n0 <= 90

    info = json.loads((root / "meta/info.json").read_text())
    assert info["codebase_version"] == "v3.0" and info["robot_type"] == "anvil_yam" and info["fps"] == 30
    assert _anvil_keys(info["features"], cams) == ANVIL_FEATURES
    assert info["total_episodes"] == 1 and info["total_frames"] == n0 and info["splits"] == {"train": "0:1"}
    for rel in ["meta/stats.json", "meta/tasks.parquet", "meta/episodes/chunk-000/file-000.parquet",
                "data/chunk-000/file-000.parquet", "conversion_config.yaml"] + [
                f"videos/observation.images.{c}/chunk-000/file-000.mp4" for c in cams]:
        assert (root / rel).is_file(), rel
    stats = json.loads((root / "meta/stats.json").read_text())
    assert set(stats) == set(info["features"])
    assert set(stats["observation.state"]) == {"min", "max", "mean", "std", "count", "q01", "q10", "q50", "q90", "q99"}
    assert np.array(stats[f"observation.images.{cams[0]}"]["mean"]).shape == (3, 1, 1)

    data = _table(root, "data/chunk-000/file-000.parquet")
    assert data.column_names == ["observation.state", "action", "timestamp", "frame_index", "episode_index", "index", "task_index"]
    assert data.schema.field("observation.state").type == pa.list_(pa.float32(), 14)
    assert data.schema.field("action").type == pa.list_(pa.float32(), 14)
    assert data.schema.field("timestamp").type == pa.float32()
    assert all(data.schema.field(k).type == pa.int64() for k in ["frame_index", "episode_index", "index", "task_index"])
    hf = json.loads(data.schema.metadata[b"huggingface"])["info"]["features"]
    assert hf["observation.state"] == {"feature": {"dtype": "float32", "_type": "Value"}, "length": 14, "_type": "List"}
    ts = data.column("timestamp").to_numpy()
    assert np.all(np.diff(ts) > 0) and np.allclose(ts, np.arange(n0, dtype=np.float32) / 30)

    state = np.stack(data.column("observation.state").to_numpy(zero_copy_only=False))
    action = np.stack(data.column("action").to_numpy(zero_copy_only=False))
    home = bench.description.arms["left"]
    i_fl, i_j1 = names.index("left_finger_joint1"), names.index("left_joint1")
    assert names[0] == "left_finger_joint1" and names[7] == "right_finger_joint1"
    assert state[0, i_fl] == pytest.approx(home.home_gripper, abs=1e-3)  # finger first, alphabetical
    assert np.allclose(state[0, i_j1 : i_j1 + 6], home.home, atol=1e-2)
    assert np.allclose(state[-1, i_j1 : i_j1 + 6], GOAL, atol=1e-2) and np.allclose(action[-1, i_j1 : i_j1 + 6], GOAL, atol=1e-3)
    assert np.abs(action[:, 1:7] - state[:, 1:7]).max() > 1e-3  # commanded targets lead the measured state
    assert np.allclose(state[:, 7:], state[0, 7:], atol=1e-6)  # right arm untouched

    # second episode appends to the same files
    bench.home()
    with bench.recording(str(root), task="second"):
        time.sleep(1.0)
    n1 = bench.last_episode["frames"]
    assert bench.last_episode["episode_index"] == 1
    info = json.loads((root / "meta/info.json").read_text())
    assert info["total_episodes"] == 2 and info["total_frames"] == n0 + n1 and info["total_tasks"] == 2
    data = _table(root, "data/chunk-000/file-000.parquet")
    assert data.column("index").to_pylist() == list(range(n0 + n1))
    assert data.column("episode_index").to_pylist() == [0] * n0 + [1] * n1
    assert data.column("task_index").to_pylist() == [0] * n0 + [1] * n1
    assert _table(root, "meta/tasks.parquet").column("task").to_pylist() == ["test", "second"]
    eps = _table(root, "meta/episodes/chunk-000/file-000.parquet").to_pylist()
    assert [e["length"] for e in eps] == [n0, n1] and [e["tasks"] for e in eps] == [["test"], ["second"]]
    assert eps[1]["dataset_from_index"] == n0 and eps[1]["dataset_to_index"] == n0 + n1
    for c in cams:
        k = f"videos/observation.images.{c}"
        assert eps[0][f"{k}/from_timestamp"] == 0.0
        assert eps[1][f"{k}/from_timestamp"] == pytest.approx(eps[0][f"{k}/to_timestamp"]) == pytest.approx(n0 / 30)
        assert _video_frames(root / f"videos/observation.images.{c}/chunk-000/file-000.mp4") == n0 + n1


# ------------------------------------------------------------------------------ MCAP session
def test_record_mcap_session(rig, tmp_path):
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory

    srv, rec, b = rig
    b.home()
    r = _record_paused(srv, rec, b, 500, root=str(tmp_path), task="t", format="mcap", session="s1")
    ep = tmp_path / "s1" / "0001"
    assert r["mcap"] == str(ep) and r["frames"] == 30
    assert sorted(p.name for p in ep.iterdir()) == ["0001_0.mcap", "metadata.json", "metadata.yaml"]
    meta = json.loads((ep / "metadata.json").read_text())
    assert meta == {"version": 1, "status": "success", "note": None, "duration": 1}
    y = (ep / "metadata.yaml").read_text()
    for line in ["rosbag2_bagfile_information:", "  ros_distro: jazzy", "  storage_identifier: mcap", "  version: 9",
                 "      name: /joint_states", "      type: sensor_msgs/msg/JointState", "  - 0001_0.mcap"]:
        assert line + "\n" in y, line

    d = srv.desc
    with open(ep / "0001_0.mcap", "rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        summary = reader.get_summary()
        counts = {summary.channels[c].topic: n for c, n in summary.statistics.channel_message_counts.items()}
        msgs = {}
        for _, ch, _, m in reader.iter_decoded_messages():
            msgs.setdefault(ch.topic, m)
    cam_topics = [d.cameras[c].topic for c in d.cameras]
    assert counts["/joint_states"] == 500 and all(counts[t] == 30 for t in cam_topics)
    assert counts["/follower_l_forward_position_controller/commands"] == counts["/follower_r_forward_position_controller/commands"] == 500
    assert counts["/ee_pose_left"] == 500
    js = msgs["/joint_states"]
    assert list(js.name) == joint_state_names(d) and len(js.position) == len(js.velocity) == len(js.effort) == 14
    assert js.position[0] == pytest.approx(d.arms["left"].home_gripper, abs=1e-3)
    cmd = msgs["/follower_r_forward_position_controller/commands"]
    assert np.allclose(cmd.data, [*d.arms["right"].home, d.arms["right"].home_gripper], atol=1e-3)  # finger LAST
    img = msgs[cam_topics[0]]
    assert img.format == "jpeg"
    from PIL import Image
    import io

    assert Image.open(io.BytesIO(bytes(img.data))).size == (640, 480)

    r2 = _record_paused(srv, rec, b, 50, root=str(tmp_path), task="t", format="mcap", session="s1", cameras=[])
    assert r2["mcap_episode"] == 2 and (tmp_path / "s1" / "0002" / "0002_0.mcap").is_file()


def test_discard_and_errors(rig, tmp_path):
    srv, rec, b = rig
    srv.call(lambda: rec.begin(root=str(tmp_path / "x"), format="both", cameras=[])).result(30)
    with pytest.raises(RuntimeError):
        srv.call(lambda: rec.begin(root=str(tmp_path / "y"))).result(30)
    time.sleep(0.2)
    res = srv.call(lambda: rec.end(save=False)).result(30).result(60)
    assert res["saved"] is False and not (tmp_path / "x_mcap" / "session" / "0001").exists()
    assert not (tmp_path / "x" / "data").exists()
    with pytest.raises(RuntimeError):
        srv.call(lambda: rec.end()).result(30)


# ------------------------------------------------------------------------------ Anvil's own tools
def _convenv(*args: str, timeout: float) -> subprocess.CompletedProcess:
    env = dict(os.environ, HF_HUB_OFFLINE="1", GIT_TERMINAL_PROMPT="0", PYTHONWARNINGS="ignore")
    return subprocess.run(list(args), capture_output=True, text=True, timeout=timeout, env=env, stdin=subprocess.DEVNULL)


_LOAD = r"""
import json, sys
from lerobot.datasets.lerobot_dataset import LeRobotDataset
out = {}
for root in sys.argv[1:]:
    ds = LeRobotDataset("local/x", root=root)
    item = ds[len(ds) // 2]
    out[root] = {"fps": ds.fps, "len": len(ds), "episodes": ds.num_episodes, "robot_type": ds.meta.robot_type,
                 "features": ds.meta.features, "task": item["task"],
                 "shapes": {k: list(v.shape) for k, v in item.items() if hasattr(v, "shape")},
                 "pixel_mean": float(item[ds.meta.video_keys[0]].mean())}
print("JSON" + json.dumps(out))
"""


@pytest.mark.lerobot
@pytest.mark.skipif(not (CONVENV / "bin" / "mcap-convert").exists(), reason="Anvil converter venv not available")
def test_anvil_mcap_convert_equivalence(rig, tmp_path):
    """Our MCAP session -> Anvil mcap-valid + mcap-convert == our direct LeRobot dataset."""
    srv, rec, b = rig
    b.home()
    rec.jpeg_frames = True  # direct frames see the same JPEG round trip as the converter
    try:
        r = _record_paused(srv, rec, b, 1000, root=str(tmp_path / "ds"), task="pour", format="both", session="sess")
    finally:
        rec.jpeg_frames = False
    session = tmp_path / "ds_mcap" / "sess"
    v = _convenv(str(CONVENV / "bin" / "mcap-valid"), "-i", str(session), timeout=180)
    assert v.returncode == 0, v.stdout[-2000:] + v.stderr[-2000:]
    report = json.loads((session / "mcap_valid_reports" / "report.json").read_text())
    assert "critical" not in json.dumps(report).replace('"critical": 0', "")
    out = tmp_path / "conv"
    c = _convenv(str(CONVENV / "bin" / "mcap-convert"), "-i", str(session), "--config", str(tmp_path / "ds" / "conversion_config.yaml"),
                 "--output-path", str(out), "--robot-type", "anvil_yam", "--task", "pour", "--hf-user", "local", timeout=600)
    assert c.returncode == 0, c.stdout[-3000:] + c.stderr[-3000:]

    ours, theirs = tmp_path / "ds", out
    assert json.loads((ours / "meta/info.json").read_text()) == json.loads((theirs / "meta/info.json").read_text())
    assert json.loads((ours / "meta/stats.json").read_text()) == json.loads((theirs / "meta/stats.json").read_text())
    a, t = _table(ours, "data/chunk-000/file-000.parquet"), _table(theirs, "data/chunk-000/file-000.parquet")
    assert a.schema.remove_metadata() == t.schema.remove_metadata() and a.to_pylist() == t.to_pylist()
    ea, et = _table(ours, "meta/episodes/chunk-000/file-000.parquet"), _table(theirs, "meta/episodes/chunk-000/file-000.parquet")
    assert ea.schema == et.schema and ea.to_pylist() == et.to_pylist()
    assert r["frames"] == a.num_rows == 60

    ld = _convenv(str(CONVENV / "bin" / "python"), "-c", _LOAD, str(ours), str(theirs), timeout=300)
    assert ld.returncode == 0, ld.stderr[-3000:]
    res = json.loads(ld.stdout.split("JSON", 1)[1])
    A, T = res[str(ours)], res[str(theirs)]
    assert A == T
    assert A["fps"] == 30 and A["robot_type"] == "anvil_yam" and A["task"] == "pour"
    assert A["shapes"]["observation.state"] == [14] and all(A["shapes"][k] == [3, 480, 640] for k in A["shapes"] if "images" in k)
    assert A["pixel_mean"] > 0


@pytest.mark.parametrize("lengths", [[5, 1, 5], [2, 1, 3], [1, 30, 1, 1, 7], [3, 1, 1, 2, 1, 40, 1]])
def test_short_episodes_append_exactly(tmp_path, lengths):
    """A 1-frame episode (a gap edge on a loaded machine) must not break the next append: the save used to fail
    (EINVAL from the muxer) or repeat a frame at the boundary. Every episode starts exactly at its first frame."""
    from openyam_bench.record.lerobot_v3 import LeRobotV3Writer

    key = "observation.images.top"
    feats = {"observation.state": {"dtype": "float32", "shape": [2], "names": None},
             "action": {"dtype": "float32", "shape": [2], "names": None},
             key: {"dtype": "video", "shape": [3, 480, 640], "names": ["channel", "height", "width"]}}
    fps = 10
    w = LeRobotV3Writer(tmp_path / "ds", "t/short", fps, feats)
    k = 0
    for n in lengths:
        for _ in range(n):
            img = np.full((480, 640, 3), (k * 37) % 250, np.uint8)
            k += 1
            w.add_frame({"observation.state": np.zeros(2, np.float32), "action": np.zeros(2, np.float32), key: img}, "t")
        w.save_episode()
    w.close()
    eps = pq.read_table(next((tmp_path / "ds" / "meta" / "episodes").rglob("*.parquet"))).to_pylist()
    (video,) = list((tmp_path / "ds" / "videos").rglob("*.mp4"))
    with av.open(str(video)) as c:
        frames = [(f.time, int(f.to_ndarray(format="gray").mean())) for f in c.decode(video=0)]
    assert len(frames) == sum(lengths)
    values = [v for _, v in frames]
    assert all(a != b for a, b in zip(values, values[1:])), "a frame repeats"
    i = 0
    for e, n in zip(eps, lengths, strict=True):
        f0, t1 = e[f"videos/{key}/from_timestamp"], e[f"videos/{key}/to_timestamp"]
        assert f0 == pytest.approx(frames[i][0], abs=1e-3) and t1 - f0 == pytest.approx(n / fps, abs=1e-3), e
        i += n
