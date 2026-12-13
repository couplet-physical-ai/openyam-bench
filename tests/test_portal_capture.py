"""Portal capture: durable sessions decoded back from LeRobot v3 and MCAP.

Every session here is recorded from a real mock bench (in-process ``BenchServer`` +
``MockBackend``, sampled through the sync client the way the portal runtime does), then
decoded: LeRobot parquet + H.264 videos and the Anvil MCAP are compared frame by frame
with the robot states and camera frames the sampler actually returned. Faults (reconnects,
stale/missing cameras, bad media, damaged journals, a SIGKILLed service, low disk) are
injected around that real data; nothing is synthesised.
"""

from __future__ import annotations

import dataclasses
import hashlib
import io
import json
import os
import queue
import subprocess
import sys
import threading
import time
import zipfile
from collections import defaultdict
from pathlib import Path

import numpy as np
import pytest

pa = pytest.importorskip("pyarrow")
pq = pytest.importorskip("pyarrow.parquet")
av = pytest.importorskip("av")
pytest.importorskip("mcap_ros2")
from PIL import Image  # noqa: E402

import openyam_bench as yam  # noqa: E402
from openyam_bench.description import default_description  # noqa: E402
from openyam_bench.portal import capture as capture_mod  # noqa: E402
from openyam_bench.portal.capture import MAX_RECOVERY_ATTEMPTS, Capture  # noqa: E402
from openyam_bench.portal.capture_journal import JournalReader, JournalWriter  # noqa: E402
from openyam_bench.record.features import joint_state_names  # noqa: E402

GOAL = [0.4, 0.8, 0.7, -0.1, 0.2, 0.3]
REPO = Path(__file__).resolve().parents[1]
SNAP_KEYS = {"id", "task", "started_at", "frames", "gaps", "status", "detail"}
ENTRY_KEYS = {"id", "task", "started_at", "frames", "gaps", "bytes", "status", "mode", "detail", "archived"}
DESC = default_description("mock")
CAMS = list(DESC.cameras)


# ============================================================================ real bench source
class Live:
    """A mock bench reached through the SDK client. ``sample()`` = fresh state + every camera
    frame, or ``None`` while the server is down (what the runtime's ``sample()`` returns).
    With ``keep=True`` every returned state (by seq) and camera frame (by camera, t) is kept so
    tests can compare the decoded datasets with what was really sampled."""

    def __init__(self, keep: bool = False):
        self.keep = keep
        self.states: dict[tuple[int, int], object] = {}
        self.frames: dict[tuple[str, float], np.ndarray] = {}
        self.boots = 0
        self.srv = None
        self.bench = None
        self.boot()

    def boot(self) -> None:
        from openyam_bench.server.core import BenchServer
        from openyam_bench.server.mock import MockBackend

        srv = BenchServer(MockBackend(default_description("mock")), host="127.0.0.1", port=0)
        srv.run_in_thread()
        self.boots += 1
        self.srv, self.bench = srv, yam.connect(f"ws://127.0.0.1:{srv.net.bound_port}")

    def drop(self) -> None:
        """The robot server goes away (process died, link lost)."""
        srv, b = self.srv, self.bench
        self.srv = self.bench = None
        srv.stop()
        try:
            b.close()
        except Exception:  # noqa: BLE001
            pass

    def sample(self):
        b = self.bench
        if b is None:
            return None
        try:
            st, fr = b.refresh(), b.cameras.read_all()
        except Exception:  # noqa: BLE001
            return None
        if self.keep:
            self.states[(self.boots, st.seq)] = st
            for c, f in fr.items():
                self.frames[(c, float(f.t))] = f.rgb.copy()
        return st, fr

    def close(self) -> None:
        if self.srv is not None:
            self.drop()


@pytest.fixture(scope="module")
def live():
    src = Live()
    yield src
    src.close()


# ============================================================================ decoding helpers
def _sha256(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def _layout(names: list[str]) -> list[tuple[str, int]]:
    """(side, index in [joint1..joint6, finger_joint1]) of each dataset / joint_states entry."""
    out = []
    for n in names:
        n = n.removeprefix("follower_l_").removeprefix("follower_r_") if n.startswith("follower_") else n
        side, j = (n.split("_", 1) if n.startswith(("left_", "right_")) else (None, n))
        out.append((side, 6 if j == "finger_joint1" else int(j[-1]) - 1))
    return out


def _js_layout() -> list[tuple[str, int]]:
    return [("left" if n.startswith("follower_l_") else "right", i) for n, (_, i) in zip(joint_state_names(DESC), _layout(joint_state_names(DESC)), strict=True)]


def _video(path: Path) -> list[np.ndarray]:
    with av.open(str(path)) as c:
        return [f.to_ndarray(format="rgb24") for f in c.decode(video=0)]


def _mcap(path: Path) -> dict[str, list]:
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory

    out: dict[str, list] = defaultdict(list)
    with open(path, "rb") as f:
        for _s, ch, msg, dec in make_reader(f, decoder_factories=[DecoderFactory()]).iter_decoded_messages():
            out[ch.topic].append((msg.log_time, dec))
    return out


def _jpeg(data) -> np.ndarray:
    with Image.open(io.BytesIO(bytes(data))) as im:
        assert im.format == "JPEG"
        return np.asarray(im.convert("RGB"))


def _mad(a: np.ndarray, b: np.ndarray) -> float:
    return float(np.abs(a.astype(np.int16) - b.astype(np.int16)).mean())


def check_dataset(d: Path) -> dict:
    """Decode everything in a saved dataset and check LeRobot, MCAP, index and manifest agree."""
    man = json.loads((d / "manifest.json").read_text())
    assert man["format"] == "openyam-portal-capture/1"
    for f in man["files"]:
        p = d / f["path"]
        assert p.stat().st_size == f["bytes"] and _sha256(p) == f["sha256"], f["path"]
    n, fps = man["frames"], man["fps"]
    cams = [c["name"] for c in man["cameras"]]
    lr = d / "lerobot"
    info = json.loads((lr / "meta/info.json").read_text())
    assert info["codebase_version"] == "v3.0" and info["robot_type"] == "anvil_yam" and info["fps"] == fps
    assert info["total_frames"] == n and info["total_episodes"] == man["episodes"] == len(man["segments"])
    assert (lr / "conversion_config.yaml").is_file()
    for c in cams:
        ft = info["features"][f"observation.images.{c}"]
        assert ft["dtype"] == "video" and ft["shape"] == [3, 480, 640] and ft["info"]["video.codec"] == "h264"
    data = pq.read_table(lr / "data/chunk-000/file-000.parquet")
    assert data.column_names == ["observation.state", "action", "timestamp", "frame_index", "episode_index", "index", "task_index"]
    assert data.num_rows == n and data.column("index").to_pylist() == list(range(n))
    eps = pq.read_table(lr / "meta/episodes/chunk-000/file-000.parquet").to_pylist()
    assert [e["length"] for e in eps] == [s["frames"] for s in man["segments"]]
    assert all(e["tasks"] == [man["task"]] for e in eps)
    assert pq.read_table(lr / "meta/tasks.parquet").column("task").to_pylist() == [man["task"]]
    state = np.stack(data.column("observation.state").to_numpy(zero_copy_only=False))
    action = np.stack(data.column("action").to_numpy(zero_copy_only=False))
    ts = data.column("timestamp").to_numpy()
    fi = np.asarray(data.column("frame_index").to_pylist())
    assert np.allclose(ts, fi / fps)  # frame-accurate timestamps restart per episode
    idx = pq.read_table(d / "index.parquet").to_pydict()
    assert idx["frame"] == list(range(n)) and idx["episode_index"] == data.column("episode_index").to_pylist()
    assert idx["frame_index"] == fi.tolist()
    stamps = np.asarray(idx["stamp_ns"])
    assert np.all(np.diff(stamps) > 0)
    for c in cams:  # never the same camera frame twice: no stale filler
        assert np.all(np.diff(np.asarray(idx[f"camera_t.{c}"])) != 0), c
    ep = np.asarray(idx["episode_index"])
    for e in range(man["episodes"]):
        seq = np.asarray(idx["state_seq"])[ep == e]
        assert np.all(np.diff(seq) > 0)
        ticks = np.asarray(idx["tick"])[ep == e]
        assert np.all(np.diff(ticks) == 1)  # an episode is a run of consecutive capture ticks
    videos = {c: _video(lr / f"videos/observation.images.{c}/chunk-000/file-000.mp4") for c in cams}
    for c in cams:
        assert len(videos[c]) == n and videos[c][0].shape == (480, 640, 3), c
    names = man["state_names"]
    lay, js_lay = _layout(names), _js_layout()
    js_names = joint_state_names(DESC)
    assert man["joint_state_names"] == js_names
    mcaps = {}
    for s in man["segments"]:
        ep_dir = d / "mcap" / s["mcap_episode"]
        assert sorted(p.name for p in ep_dir.iterdir()) == [f"{s['mcap_episode']}_0.mcap", "metadata.json", "metadata.yaml"]
        md = json.loads((ep_dir / "metadata.json").read_text())
        assert md["version"] == 1 and md["status"] == "success"
        msgs = mcaps[s["mcap_episode"]] = _mcap(ep_dir / f"{s['mcap_episode']}_0.mcap")
        rows = range(s["from_index"], s["to_index"])
        want_stamps = stamps[s["from_index"]:s["to_index"]].tolist()
        topics = ["/joint_states", "/follower_l_forward_position_controller/commands", "/follower_r_forward_position_controller/commands",
                  "/ee_pose_left", "/ee_pose_right"] + [c["topic"] for c in man["cameras"]]
        for t in topics:
            assert [m[0] for m in msgs[t]] == want_stamps, t  # one stamp per frame on every topic
        cmd = {"left": msgs["/follower_l_forward_position_controller/commands"], "right": msgs["/follower_r_forward_position_controller/commands"]}
        for k, row in enumerate(rows):
            js = msgs["/joint_states"][k][1]
            assert list(js.name) == js_names
            pos7 = {"left": [None] * 7, "right": [None] * 7}
            for (side, i), v in zip(js_lay, js.position, strict=True):
                pos7[side][i] = v
            np.testing.assert_array_equal(state[row], np.float32([pos7[sd][i] for sd, i in lay]))
            np.testing.assert_array_equal(action[row], np.float32([cmd[sd][k][1].data[i] for sd, i in lay]))
        for cam in man["cameras"]:
            for k, row in enumerate(rows):
                img = _jpeg(msgs[cam["topic"]][k][1].data)
                assert img.shape == (cam["height"], cam["width"], 3)
                if k in (0, len(rows) - 1):
                    assert _mad(img, videos[cam["name"]][row]) < 6, (cam["name"], row)
    return {"manifest": man, "index": idx, "state": state, "action": action, "videos": videos, "mcap": mcaps, "info": info}


def _only(cap: Capture) -> dict:
    ds = cap.datasets()
    assert len(ds) == 1, ds
    return ds[0]


def _wait(pred, timeout: float, what: str) -> None:
    deadline = time.monotonic() + timeout
    while not pred():
        assert time.monotonic() < deadline, f"timed out waiting for {what}"
        time.sleep(0.05)


def _capture_threads() -> list[threading.Thread]:
    return [t for t in threading.enumerate() if t.name.startswith("capture-") and t.is_alive()]


# ============================================================================ tests
def test_session_decodes_to_the_sampled_states_targets_and_frames(tmp_path):
    src = Live(keep=True)
    cap = Capture(tmp_path, src.sample, mode="mock")
    try:
        assert cap.snapshot() is None and cap.datasets() == []
        src.bench.home()
        snap = cap.start("  pick up the\ncup ")
        assert set(snap) >= SNAP_KEYS and snap["status"] == "recording" and snap["task"] == "pick up the cup"
        assert snap["frames"] >= 1 and snap["gaps"] == 0 and abs(snap["started_at"] - time.time()) < 5
        src.bench.left.move_joints(GOAL, speed=1.5, wait=False)
        time.sleep(2.5)
        mid = cap.snapshot()
        assert mid["status"] == "recording" and mid["frames"] >= 10
        row = cap.datasets()[0]
        assert row["status"] == "recording" and row["bytes"] > 0
        out = cap.stop()
        assert out["id"] == snap["id"] and out["status"] in ("saving", "complete")
        with pytest.raises(RuntimeError, match="not recording"):
            cap.stop()
        assert cap.wait_idle(60)
        assert cap.snapshot() is None
        e = _only(cap)
        assert set(e) >= ENTRY_KEYS
        assert e["status"] == "complete" and e["mode"] == "mock" and not e["archived"]
        d = tmp_path / "datasets" / e["id"]
        assert not (d / "journal.oyj").exists() and not (d / ".build").exists()
        r = check_dataset(d)
        man, idx = r["manifest"], r["index"]
        assert man["frames"] == e["frames"] >= 15 and man["interruption"] is None and man["ended_by"] == "operator"
        assert man["gaps"] == e["gaps"] and man["episodes"] == man["gaps"] + 1
        for g in man["gap_list"]:  # only a busy host may cost a tick here, never missing or bad data
            assert all(r.startswith("capture fell behind") or r.endswith("not updated") for r in g["reasons"]), g
        assert (e["detail"] == "") == (man["gaps"] == 0)
        assert man["task"] == "pick up the cup" and man["fps"] == 10 and man["mode"] == "mock" and man["simulated"] is True
        assert [c["name"] for c in man["cameras"]] == CAMS
        assert {c["topic"] for c in man["cameras"]} == {DESC.cameras[c].topic for c in CAMS}
        assert e["bytes"] == sum(f["bytes"] for f in man["files"]) + (d / "manifest.json").stat().st_size
        ep = np.asarray(idx["episode_index"])
        dt = np.diff(np.asarray(idx["stamp_ns"]))[np.diff(ep) == 0] / 1e9
        assert 0.08 < np.median(dt) < 0.12 and dt.max() < 0.35  # 10 Hz on real time

        # state / action are exactly the measured joints and the commanded targets that were sampled
        lay = _layout(man["state_names"])
        for k, seq in enumerate(idx["state_seq"]):
            st = src.states[(1, seq)]
            meas = {s: st.arm(s).positions7 for s in ("left", "right")}
            cmd = {s: np.append(st.arm(s).q_target, st.arm(s).gripper.target) for s in ("left", "right")}
            np.testing.assert_array_equal(r["state"][k], np.float32([meas[s][i] for s, i in lay]))
            np.testing.assert_array_equal(r["action"][k], np.float32([cmd[s][i] for s, i in lay]))
        i_j1 = man["state_names"].index("left_joint1")
        assert np.allclose(r["action"][-1, i_j1:i_j1 + 6], GOAL, atol=1e-3)
        assert np.abs(r["action"][:, i_j1:i_j1 + 6] - r["state"][:, i_j1:i_j1 + 6]).max() > 1e-3  # targets lead the arm (not a copy of the state)
        # images are the camera frames that were sampled (JPEG q90 in MCAP, H.264 in LeRobot)
        for c in CAMS:
            topic = DESC.cameras[c].topic
            for k in range(man["frames"]):
                seg = next(s for s in man["segments"] if s["from_index"] <= k < s["to_index"])
                msg = r["mcap"][seg["mcap_episode"]][topic][k - seg["from_index"]][1]
                orig = src.frames[(c, idx[f"camera_t.{c}"][k])]
                assert _mad(_jpeg(msg.data), orig) < 2.0, (c, k)
                if k % 5 == 0:
                    assert _mad(r["videos"][c][k], orig) < 6.0, (c, k)
            assert float(np.std(r["videos"][c][-1])) > 3  # a rendered scene, not a blank frame
        md = json.loads((d / "mcap/0001/metadata.json").read_text())
        assert (md["note"] is None) == (man["episodes"] == 1)

        # export: one ZIP with manifest + LeRobot + MCAP + index, checksums intact, cached
        z = cap.export(e["id"])
        assert z.parent == tmp_path / "exports" and z.name == f"openyam-{e['id']}.zip"
        with zipfile.ZipFile(z) as zf:
            assert zf.testzip() is None
            names = set(zf.namelist())
            assert {f"{e['id']}/manifest.json", f"{e['id']}/index.parquet", f"{e['id']}/lerobot/meta/info.json",
                    f"{e['id']}/mcap/0001/0001_0.mcap"} <= names
            zman = json.loads(zf.read(f"{e['id']}/manifest.json"))
            assert zman == man
            for f in man["files"]:
                assert hashlib.sha256(zf.read(f"{e['id']}/{f['path']}")).hexdigest() == f["sha256"]
            assert zf.getinfo(f"{e['id']}/mcap/0001/0001_0.mcap").compress_type == zipfile.ZIP_STORED
        m0 = z.stat().st_mtime_ns
        assert cap.export(e["id"]) == z and z.stat().st_mtime_ns >= m0
    finally:
        cap.close()
        src.close()


def test_listing_archive_and_ids(live, tmp_path):
    cap = Capture(tmp_path, live.sample, mode="mock", keep_exports=1)
    try:
        ids = []
        for task in ("first", "second"):
            cap.start(task)
            time.sleep(0.5)
            ids.append(cap.stop()["id"])
            assert cap.wait_idle(60)
        ds = cap.datasets()
        assert [x["id"] for x in ds] == ids[::-1]  # newest first
        assert [x["task"] for x in ds] == ["second", "first"]
        out = cap.archive(ids[0], True)
        assert out["archived"] is True and out["id"] == ids[0]
        assert {x["id"]: x["archived"] for x in cap.datasets()} == {ids[0]: True, ids[1]: False}
        assert cap.archive(ids[0], False)["archived"] is False
        for bad in ("nope", "../datasets", "20990101-000000-zzzzzz", "", None, "20990101-000000-abcdef"):
            with pytest.raises(KeyError):
                cap.archive(bad, True)
            with pytest.raises(KeyError):
                cap.export(bad)
        z1 = cap.export(ids[0])
        z2 = cap.export(ids[1])
        assert z2.is_file() and not z1.exists()  # keep_exports=1: older ZIPs are pruned
        check_dataset(tmp_path / "datasets" / ids[1])
    finally:
        cap.close()


def test_start_validation_and_no_fresh_data(live, tmp_path):
    cap = Capture(tmp_path, lambda: None, mode="mock", start_timeout_s=0.3)
    try:
        for bad in ("", "   ", "\n\t"):
            with pytest.raises(ValueError):
                cap.start(bad)
        with pytest.raises(ValueError):
            cap.start("x" * 501)
        with pytest.raises(TypeError):
            cap.start(None)  # type: ignore[arg-type]
        t0 = time.monotonic()
        with pytest.raises(RuntimeError, match="no fresh robot state"):
            cap.start("nothing to record")
        assert time.monotonic() - t0 < 2.0
        assert cap.datasets() == [] and cap.snapshot() is None
        with pytest.raises(RuntimeError, match="not recording"):
            cap.stop()
    finally:
        cap.close()
    with pytest.raises(RuntimeError, match="closed"):
        cap.start("after close")
    cap2 = Capture(tmp_path, live.sample, mode="mock")
    try:
        cap2.start("one")
        with pytest.raises(RuntimeError, match="already recording"):
            cap2.start("two")
        cap2.stop()
        assert cap2.wait_idle(60)
        assert _only(cap2)["status"] == "complete"
    finally:
        cap2.close()


def test_reconnect_is_a_gap_and_a_new_episode_never_filled(tmp_path):
    src = Live()
    cap = Capture(tmp_path, src.sample, mode="mock")
    try:
        cap.start("reconnect")
        time.sleep(1.0)
        _wait(lambda: "waiting for fresh data" not in cap.snapshot()["detail"], 5, "fresh data before the drop")
        t_drop = time.time()
        src.drop()
        time.sleep(1.0)
        snap = cap.snapshot()
        assert snap["status"] == "recording" and snap["gaps"] >= 1 and "waiting for fresh data" in snap["detail"], snap
        frames_during = snap["frames"]
        time.sleep(0.3)
        assert cap.snapshot()["frames"] == frames_during  # nothing recorded while disconnected
        src.boot()  # a new server process: new state seq, new sim clock
        t_back = time.time()
        _wait(lambda: cap.snapshot()["frames"] > frames_during, 10, "frames after the reconnect")
        cap.stop()
        assert cap.wait_idle(60)
        e = _only(cap)
        assert e["status"] == "complete" and e["gaps"] >= 1 and "gap" in e["detail"]
        r = check_dataset(tmp_path / "datasets" / e["id"])
        man, idx = r["manifest"], r["index"]
        assert man["episodes"] == man["gaps"] + 1 and man["interruption"] is None
        (g,) = [g for g in man["gap_list"] if g["start"] < t_back and g["end"] > t_drop]  # the disconnect: one gap
        assert g["start"] >= t_drop - 1.0 and g["end"] >= t_back - 0.1 and g["end"] - max(g["start"], t_drop) >= 0.9
        assert g["missed"] >= 8 and set(g["reasons"]) & {"no fresh robot state and camera frames"}
        stamps = np.asarray(idx["stamp_ns"]) / 1e9
        assert not np.any((stamps > g["start"] + 1e-3) & (stamps < g["end"] - 1e-3))  # no frame inside the gap
        ep = np.asarray(idx["episode_index"])
        seq = np.asarray(idx["state_seq"])
        after = int(np.flatnonzero(stamps >= g["end"] - 1e-3)[0])
        assert ep[after] == ep[after - 1] + 1 and seq[after] < seq[after - 1]  # a new episode, really a new server
        assert r["state"].shape[0] == man["frames"] == sum(s["frames"] for s in man["segments"])
        for s in man["segments"]:
            note = json.loads((tmp_path / "datasets" / e["id"] / "mcap" / s["mcap_episode"] / "metadata.json").read_text())["note"]
            assert f"segment {s['episode_index'] + 1} of {man['episodes']}" in note
    finally:
        cap.close()
        src.close()


class Faults:
    """Wrap a real sampler and degrade what it returns, one fault at a time."""

    def __init__(self, src: Live):
        self.src = src
        self.mode: str | None = None
        self.held = None
        self.windows: dict[str, tuple[int, int]] = {}

    def sample(self):
        r = self.src.sample()
        if r is None:
            return None
        st, fr = r
        fr = dict(fr)
        m = self.mode
        if m is None:
            self.held = fr
        elif m == "stale_top":
            fr["top"] = self.held["top"]  # the camera stopped delivering: same frame again
        elif m == "float_image":
            fr["wrist_l"] = dataclasses.replace(fr["wrist_l"], rgb=fr["wrist_l"].rgb.astype(np.float32) / 255)
        elif m == "missing_top":
            del fr["top"]
        elif m == "nan_state":
            st = dataclasses.replace(st, left=dataclasses.replace(st.left, q=np.full(6, np.nan)))
        elif m == "tiny_image":
            fr["wrist_r"] = dataclasses.replace(fr["wrist_r"], rgb=fr["wrist_r"].rgb[:4, :4])
        elif m == "gray_wrist_r":
            fr["wrist_r"] = dataclasses.replace(fr["wrist_r"], rgb=fr["wrist_r"].rgb.mean(axis=2).astype(np.uint8))
        return st, fr

    def run(self, mode: str | None, seconds: float) -> None:
        self.mode = mode
        t0 = time.time_ns()
        time.sleep(seconds)
        if mode is not None:
            self.windows[mode] = (t0, time.time_ns())
        self.mode = None


def test_stale_missing_and_bad_media_are_gaps_not_filler(live, tmp_path):
    f = Faults(live)
    cap = Capture(tmp_path, f.sample, mode="mock")
    try:
        cap.start("faults")
        f.run(None, 0.7)
        for mode in ("stale_top", "float_image", "missing_top", "nan_state", "tiny_image"):
            f.run(mode, 0.7)
            f.run(None, 0.7)
        f.run("gray_wrist_r", 0.7)  # converted, recorded
        f.run(None, 0.7)
        cap.stop()
        assert cap.wait_idle(60)
        e = _only(cap)
        d = tmp_path / "datasets" / e["id"]
        r = check_dataset(d)
        man, idx = r["manifest"], r["index"]
        reasons = defaultdict(int)
        for g in man["gap_list"]:
            for k, v in g["reasons"].items():
                reasons[k] += v
        expect = ["camera top not updated", "bad image from camera wrist_l: unsupported pixel type float32", "camera top missing",
                  "bad robot state: left q is not finite", "bad image from camera wrist_r: image too small (4x4)"]
        for want in expect:
            assert reasons[want] >= 2, (want, dict(reasons))
        assert e["gaps"] == man["gaps"] >= 5 and man["episodes"] == man["gaps"] + 1
        stamps = np.asarray(idx["stamp_ns"])
        for mode, (a, b) in f.windows.items():
            inside = (stamps > a + 150e6) & (stamps < b - 150e6)
            if mode == "gray_wrist_r":
                assert inside.sum() >= 3
                msgs = {**r["mcap"]}
                for k in np.flatnonzero(inside):
                    seg = next(s for s in man["segments"] if s["from_index"] <= k < s["to_index"])
                    m = msgs[seg["mcap_episode"]][DESC.cameras["wrist_r"].topic][k - seg["from_index"]][1]
                    img = _jpeg(m.data).astype(int)
                    assert np.abs(img[..., 0] - img[..., 1]).max() <= 4 and img.std() > 3  # gray, 3 channels, real content
            else:
                assert not inside.any(), mode  # nothing recorded while the data was bad
    finally:
        cap.close()


def test_damaged_journal_keeps_every_intact_frame(live, tmp_path):
    cap = Capture(tmp_path, live.sample, mode="mock")
    cap.start("damaged media")
    time.sleep(2.0)
    cap.close()  # service stopped mid-recording: journal finished, save deferred to the next start
    with pytest.raises(RuntimeError):
        cap.start("closed")
    (d,) = [p for p in (tmp_path / "datasets").iterdir() if p.is_dir()]
    meta = json.loads((d / "session.json").read_text())
    assert meta["status"] == "saving" and meta["interruption"]["reason"] == "service stopped"
    j = d / "journal.oyj"
    recs = list(JournalReader(j))
    frames = [r for r in recs if r["k"] == "f"]
    assert recs[0]["k"] == "h" and recs[-1]["k"] == "x" and recs[-1]["interrupted"] is True
    n0 = len(frames)
    assert n0 >= 15
    # one frame with a truncated (undecodable) JPEG but a valid record CRC
    frames[4]["cams"]["top"]["jpeg"] = frames[4]["cams"]["top"]["jpeg"][:2000]
    tmp = d / "rewritten.oyj"
    w = JournalWriter(tmp)
    offsets = []
    for r in recs:
        offsets.append(w.bytes)
        w.append(r)
    w.close()
    raw = bytearray(tmp.read_bytes())
    i_flip = recs.index(frames[9])
    for k in range(offsets[i_flip] + 200, offsets[i_flip] + 260):
        raw[k] ^= 0xFF  # bit rot inside frame 9: CRC mismatch
    i_last = recs.index(frames[-1])
    cut = offsets[i_last] + (offsets[i_last + 1] - offsets[i_last]) // 2
    raw = raw[:cut]  # crash mid-write: half of the last frame, no end marker
    raw[offsets[2]:offsets[2]] = b"garbage between records " * 3  # junk between frame 0 and frame 1 (costs no frame)
    tmp.unlink()
    j.write_bytes(bytes(raw))
    lost = {4, 9, len(frames) - 1}
    kept = [k for k in range(len(frames)) if k not in lost]
    episodes = 1 + sum(1 for a, b in zip(kept, kept[1:], strict=False) if b != a + 1 or frames[b]["tick"] != frames[a]["tick"] + 1)

    cap2 = Capture(tmp_path, lambda: None, mode="mock")
    try:
        snap = cap2.snapshot()
        assert snap is not None and snap["status"] == "recovering" and snap["id"] == d.name
        assert cap2.wait_idle(60)
        e = _only(cap2)
        assert e["status"] == "complete", e
        r = check_dataset(d)
        man = r["manifest"]
        integ = man["integrity"]
        assert integ["corrupt_regions"] == 2 and integ["truncated_bytes"] > 0
        assert len(integ["dropped_frames"]) == 1 and "undecodable image" in integ["dropped_frames"][0]["reason"]
        assert man["frames"] == n0 - len(lost)
        reasons = {k for g in man["gap_list"] for k in g["reasons"]}
        assert {"undecodable camera image", "frames lost (damaged journal)"} <= reasons
        assert man["episodes"] == episodes >= 3
        assert man["interruption"]["reason"] == "service stopped" and man["ended_by"] == "interrupted"
        assert "interrupted (service stopped)" in e["detail"] and "damaged frame" in e["detail"]
        assert not (d / "journal.oyj").exists()
        for s in man["segments"]:
            md = json.loads((d / "mcap" / s["mcap_episode"] / "metadata.json").read_text())
            assert "session interrupted: service stopped" in md["note"]
    finally:
        cap2.close()


def test_close_during_save_resumes_on_next_start(live, tmp_path, monkeypatch):
    from openyam_bench.record import lerobot_v3

    slow = threading.Event()
    real_add = lerobot_v3.LeRobotV3Writer.add_frame

    def slow_add(self, frame, task):
        slow.set()
        time.sleep(0.1)
        return real_add(self, frame, task)

    monkeypatch.setattr(lerobot_v3.LeRobotV3Writer, "add_frame", slow_add)
    cap = Capture(tmp_path, live.sample, mode="mock")
    cap.start("saved after a restart")
    time.sleep(1.5)
    sid = cap.stop()["id"]
    assert slow.wait(10)
    t0 = time.monotonic()
    cap.close()  # the builder stops at the next frame; nothing half-built is left behind
    assert time.monotonic() - t0 < 5
    d = tmp_path / "datasets" / sid
    meta = json.loads((d / "session.json").read_text())
    assert meta["status"] == "saving" and (d / "journal.oyj").is_file()
    assert not (d / ".build").exists() and not (d / "lerobot").exists()
    monkeypatch.undo()
    cap2 = Capture(tmp_path, lambda: None, mode="mock")
    try:
        assert cap2.snapshot()["status"] == "recovering"
        assert cap2.wait_idle(60)
        e = _only(cap2)
        assert e["status"] == "complete" and e["frames"] == meta["frames"]
        man = check_dataset(d)["manifest"]
        assert man["interruption"] is None and man["ended_by"] == "operator"
        assert json.loads((d / "session.json").read_text())["recovery_attempts"] == 1
    finally:
        cap2.close()


def test_recovery_attempts_are_bounded(live, tmp_path):
    cap = Capture(tmp_path, live.sample, mode="mock")
    cap.start("crash loop")
    time.sleep(0.5)
    cap.close()
    (d,) = [p for p in (tmp_path / "datasets").iterdir() if p.is_dir()]
    meta = json.loads((d / "session.json").read_text())
    meta.update(status="recovering", recovery_attempts=MAX_RECOVERY_ATTEMPTS)  # as if three recoveries crashed the service
    (d / "session.json").write_text(json.dumps(meta))
    for _ in range(2):
        cap2 = Capture(tmp_path, lambda: None, mode="mock")
        try:
            assert cap2.wait_idle(30)
            e = _only(cap2)
            assert e["status"] == "error" and "automatic recovery failed" in e["detail"]
            assert (d / "journal.oyj").is_file()  # kept for manual recovery
            with pytest.raises(RuntimeError, match="only saved datasets"):
                cap2.export(e["id"])
        finally:
            cap2.close()


def test_finite_resources_stop_cleanly(live, tmp_path, monkeypatch):
    cap = Capture(tmp_path, live.sample, mode="mock", max_duration_s=1.0)
    try:
        sid = cap.start("duration cap")["id"]
        _wait(lambda: (cap.snapshot() or {}).get("status") != "recording", 6, "the duration cap")
        assert cap.wait_idle(60)
        e = {x["id"]: x for x in cap.datasets()}[sid]
        man = check_dataset(tmp_path / "datasets" / sid)["manifest"]
        assert man["interruption"]["reason"] == "duration limit" and 3 <= man["frames"] <= 30
        assert e["status"] == "complete" and "duration limit" in e["detail"]

        real = capture_mod._free_bytes
        state = {"low": False}

        def fake(path):
            if state["low"]:
                state["low"] = False
                return 0
            return real(path)

        monkeypatch.setattr(capture_mod, "_free_bytes", fake)
        cap.max_duration_s = 60
        sid2 = cap.start("disk fills up")["id"]
        time.sleep(0.6)
        state["low"] = True
        _wait(lambda: (cap.snapshot() or {}).get("status") != "recording", 4, "the disk guard")
        assert cap.wait_idle(60)
        man2 = check_dataset(tmp_path / "datasets" / sid2)["manifest"]
        assert man2["interruption"]["reason"] == "disk space low" and man2["frames"] >= 3

        monkeypatch.setattr(capture_mod, "_free_bytes", lambda path: 10 * 1024**2)
        with pytest.raises(RuntimeError, match="disk space"):
            cap.start("no room")
        with pytest.raises(RuntimeError, match="disk space"):
            cap.export(sid)
    finally:
        cap.close()
    monkeypatch.undo()  # the real free-space probe again

    # a flapping link: every gap is a new episode, so the gap cap ends the recording
    t0 = time.monotonic()

    def flapping():
        return None if int((time.monotonic() - t0) / 0.4) % 2 else live.sample()

    cap = Capture(tmp_path, flapping, mode="mock", max_gaps=3)
    try:
        sid3 = cap.start("flapping link")["id"]
        _wait(lambda: (cap.snapshot() or {}).get("status") != "recording", 8, "the gap cap")
        assert cap.wait_idle(60)
        man3 = check_dataset(tmp_path / "datasets" / sid3)["manifest"]
        assert man3["interruption"]["reason"] == "too many gaps" and man3["gaps"] == 3 and man3["episodes"] == 3
        assert "check the robot and camera links" in man3["interruption"]["detail"]
    finally:
        cap.close()
    _wait(lambda: not _capture_threads(), 5, "capture threads to exit")


def test_stop_is_bounded_when_the_sampler_hangs(live, tmp_path):
    gate = threading.Event()
    gate.set()

    def sample():
        gate.wait(30)
        return live.sample()

    cap = Capture(tmp_path, sample, mode="mock", stop_timeout_s=0.5)
    try:
        cap.start("hung runtime")
        time.sleep(0.6)
        gate.clear()
        time.sleep(0.3)
        t0 = time.monotonic()
        snap = cap.stop()
        assert time.monotonic() - t0 < 1.5
        assert snap["status"] == "saving" and cap.snapshot()["detail"] == "finishing capture"
        assert cap.datasets()[0]["status"] == "saving"
        gate.set()
        assert cap.wait_idle(60)
        e = _only(cap)
        assert e["status"] == "complete"
        assert check_dataset(tmp_path / "datasets" / e["id"])["manifest"]["interruption"] is None
    finally:
        gate.set()
        cap.close()


def test_camera_topics_follow_the_doctor_mapping(live, tmp_path):
    mapping = {"top": "/cam_chest/image_raw/compressed", "wrist_l": 7}  # non-string entries are ignored
    cap = Capture(tmp_path, live.sample, mode="anvil", fps=10, camera_topics=lambda: mapping)
    try:
        cap.start("mapped topics")
        time.sleep(0.6)
        cap.stop()
        assert cap.wait_idle(60)
        e = _only(cap)
        d = tmp_path / "datasets" / e["id"]
        man = check_dataset(d)["manifest"]
        topics = {c["name"]: c["topic"] for c in man["cameras"]}
        assert topics == {"wrist_l": "/cam_wrist_l/image_raw/compressed", "wrist_r": "/cam_wrist_r/image_raw/compressed",
                          "top": "/cam_chest/image_raw/compressed"}
        assert man["mode"] == "anvil" and man["simulated"] is False and e["mode"] == "anvil"
        cfg = (d / "lerobot/conversion_config.yaml").read_text()
        assert '"/cam_chest/image_raw/compressed": "top"' in cfg and "/cam_top/" not in cfg
    finally:
        cap.close()


def test_records_from_the_portal_runtime_through_a_reconnect(tmp_path):
    """The real portal runtime (supervised mock backend + camera worker processes): the default
    rate gets a fresh state and frame on every tick, and ``reconnect()`` becomes one gap."""
    runtime = pytest.importorskip("openyam_bench.portal.runtime")
    rt = runtime.Runtime(root=tmp_path, mode="mock", config=tmp_path / "bench.json", port=0)
    cap = None
    try:
        rt.start()
        _wait(lambda: rt.sample() is not None, 60, "the runtime")
        cap = Capture(tmp_path, rt.sample, mode="mock")
        cap.start("runtime")
        time.sleep(1.5)
        t_rc = time.time()
        rt.reconnect()
        _wait(lambda: rt.sample() is not None, 30, "the runtime to come back")
        time.sleep(1.5)
        cap.stop()
        assert cap.wait_idle(60)
        e = _only(cap)
        r = check_dataset(tmp_path / "datasets" / e["id"])
        man = r["manifest"]
        assert e["status"] == "complete" and man["gaps"] >= 1 and man["episodes"] == man["gaps"] + 1
        rc = [g for g in man["gap_list"] if "no fresh robot state and camera frames" in g["reasons"] and g["end"] > t_rc]
        assert rc and rc[0]["start"] >= t_rc - 1.0
        assert man["frames"] >= 20
    finally:
        if cap is not None:
            cap.close()
        rt.close()


def test_one_capture_per_root(tmp_path):
    cap = Capture(tmp_path, lambda: None, mode="mock")
    try:
        with pytest.raises(RuntimeError, match="already open"):
            Capture(tmp_path, lambda: None, mode="mock")
        code = f"from openyam_bench.portal.capture import Capture\nCapture({str(tmp_path)!r}, lambda: None, mode='mock')"
        p = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=120, cwd=REPO,
                           env=dict(os.environ, GIT_TERMINAL_PROMPT="0"), stdin=subprocess.DEVNULL)
        assert p.returncode != 0 and "in use by another portal process" in p.stderr
    finally:
        cap.close()
    Capture(tmp_path, lambda: None, mode="mock").close()


# ============================================================================ crash (SIGKILL) recovery
_CHILD = r"""
import sys, time, threading
import openyam_bench as yam
from openyam_bench.description import default_description
from openyam_bench.server.core import BenchServer
from openyam_bench.server.mock import MockBackend
from openyam_bench.portal.capture import Capture
import openyam_bench.portal.capture_build as cb

srv = BenchServer(MockBackend(default_description("mock")), host="127.0.0.1", port=0)
srv.run_in_thread()
bench = yam.connect(f"ws://127.0.0.1:{srv.net.bound_port}")
cap = Capture(sys.argv[1], lambda: (bench.refresh(), bench.cameras.read_all()), mode="mock")

a = cap.start("session A")["id"]
bench.left.move_joints([0.3, 0.6, 0.5, 0.0, 0.1, 0.2], speed=1.5, wait=False)
time.sleep(1.0)
cap.stop()
assert cap.wait_idle(60)
print("A", a, flush=True)

def stuck_verify(*args, **kw):
    print("B-VERIFY", flush=True)
    time.sleep(3600)
cb._verify = stuck_verify
b = cap.start("session B")["id"]
time.sleep(1.0)
cap.stop()
print("B", b, flush=True)

c = cap.start("session C")["id"]
print("C", c, flush=True)
bench.right.move_joints([-0.3, 0.6, 0.5, 0.0, -0.1, 0.2], speed=1.5, wait=False)
while True:
    print("FRAMES", cap.snapshot()["frames"] if cap.snapshot()["id"] == c else -1, flush=True)
    time.sleep(0.1)
"""


def test_sigkill_loses_no_saved_or_flushed_session(tmp_path):
    root = tmp_path / "portal"
    err = open(tmp_path / "child.err", "w")
    proc = subprocess.Popen([sys.executable, "-c", _CHILD, str(root)], stdout=subprocess.PIPE, stderr=err, text=True,
                            cwd=REPO, env=dict(os.environ, GIT_TERMINAL_PROMPT="0", PYTHONUNBUFFERED="1"), stdin=subprocess.DEVNULL)
    err.close()
    lines: "queue.Queue[str]" = queue.Queue()
    threading.Thread(target=lambda: [lines.put(x.strip()) for x in proc.stdout], daemon=True).start()
    seen: dict[str, str] = {}
    frames_c = 0
    try:
        deadline = time.monotonic() + 120
        while frames_c < 12 or "B-VERIFY" not in seen:
            assert proc.poll() is None, (tmp_path / "child.err").read_text()[-3000:]
            try:
                line = lines.get(timeout=max(0.1, deadline - time.monotonic()))
            except queue.Empty:
                pytest.fail("child made no progress")
            key, _, val = line.partition(" ")
            if key == "FRAMES":
                frames_c = max(frames_c, int(val))
            else:
                seen[key] = val
            assert time.monotonic() < deadline, seen
        proc.kill()  # SIGKILL: no cleanup of any kind
        proc.wait(30)
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait(30)
    ds_dir = root / "datasets"
    a, b, c = seen["A"], seen["B"], seen["C"]
    assert json.loads((ds_dir / a / "session.json").read_text())["status"] == "complete"
    assert json.loads((ds_dir / b / "session.json").read_text())["status"] == "saving"
    assert json.loads((ds_dir / c / "session.json").read_text())["status"] == "recording"
    assert (ds_dir / b / ".build").is_dir()  # killed while verifying B's half-installed build
    a_files = {f["path"]: f["sha256"] for f in json.loads((ds_dir / a / "manifest.json").read_text())["files"]}

    cap = Capture(root, lambda: None, mode="mock")
    try:
        snap = cap.snapshot()
        assert snap is not None and snap["status"] == "recovering" and snap["id"] in (b, c)
        assert cap.wait_idle(120)
        assert cap.snapshot() is None
        ds = {e["id"]: e for e in cap.datasets()}
        assert set(ds) == {a, b, c} and all(e["status"] == "complete" for e in ds.values()), ds
        ra = check_dataset(ds_dir / a)
        assert {f["path"]: f["sha256"] for f in ra["manifest"]["files"]} == a_files  # saved session untouched
        rb = check_dataset(ds_dir / b)
        assert rb["manifest"]["interruption"] is None and rb["manifest"]["ended_by"] == "operator"  # its save was redone
        rc = check_dataset(ds_dir / c)
        man = rc["manifest"]
        assert man["frames"] >= frames_c  # every frame flushed before the kill survived
        assert man["interruption"]["reason"] == "service interrupted" and "crash or kill" in man["interruption"]["detail"]
        assert abs(man["interruption"]["at"] - rc["index"]["stamp_ns"][-1] / 1e9) < 1e-6
        assert ds[c]["detail"].startswith("interrupted (service interrupted)")
        i_r1 = man["state_names"].index("right_joint1")
        assert np.abs(rc["action"][:, i_r1:i_r1 + 6] - rc["state"][:, i_r1:i_r1 + 6]).max() > 1e-3  # real commanded motion
        for sid in (a, b, c):
            assert not (ds_dir / sid / "journal.oyj").exists() and not (ds_dir / sid / ".build").exists()
    finally:
        cap.close()
