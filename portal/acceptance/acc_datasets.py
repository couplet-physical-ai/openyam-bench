"""Decode and verify one exported portal dataset ZIP (manifest + LeRobot v3 + MCAP + index).

Everything is read back with independent decoders (zipfile, pyarrow, PyAV, mcap + mcap-ros2,
Pillow), never with the portal's own writers: the ZIP must hold what the manifest promises,
the LeRobot parquet rows, the three camera videos and the MCAP messages (with their headers)
must agree on the frame count and timing, a gap must split episodes (never filled in), and no
frame may repeat (no stale filler, no replay).

:func:`verify_export` returns ``(checks, summary)``: ``checks`` is a list of
``{"name", "ok", "detail", "data"}`` and ``summary`` the facts worth reporting.
"""

from __future__ import annotations

import hashlib
import io
import json
import math
import traceback
import zipfile
from pathlib import Path
from typing import Any

__all__ = ["verify_export", "state_to_js_name"]

CAMERAS = ("top", "wrist_l", "wrist_r")


def state_to_js_name(name: str) -> str:
    """``left_joint1`` -> ``follower_l_joint1`` (dataset order name -> /joint_states name)."""
    side, _, rest = name.partition("_")
    return f"follower_{side[:1]}_{rest}" if side in ("left", "right") else name


class _Checks:
    def __init__(self, prefix: str):
        self.prefix = prefix
        self.items: list[dict] = []

    def add(self, name: str, ok: bool, detail: str = "", **data: Any) -> bool:
        self.items.append({"name": f"{self.prefix}{name}", "ok": bool(ok), "detail": detail, "data": data})
        return bool(ok)

    def fail(self, name: str, detail: str, **data: Any) -> bool:
        return self.add(name, False, detail, **data)


def _strictly_increasing(xs: list[float]) -> tuple[bool, int | None]:
    for i in range(1, len(xs)):
        if not xs[i] > xs[i - 1]:
            return False, i
    return True, None


def _sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def verify_export(zip_path: Path, *, extract_dir: Path, dataset_id: str | None = None,
                  camera_sizes: dict[str, tuple[int, int]] | None = None, fps: int | None = None,
                  min_frames: int = 1, min_gaps: int = 0, min_episodes: int = 1,
                  expect_interrupted: bool | None = None, motion_side: str | None = None,
                  motion_min_rad: float | None = None, still_side: str | None = None,
                  frames_after_wall: float | None = None, label: str = "") -> tuple[list[dict], dict]:
    """Verify ``zip_path``; see the module docstring. ``camera_sizes`` = native camera
    (width, height) from the live runtime (the MCAP keeps native JPEGs)."""
    c = _Checks(f"dataset{('[' + label + ']') if label else ''}: ")
    summary: dict[str, Any] = {"zip": str(zip_path), "bytes": Path(zip_path).stat().st_size if Path(zip_path).exists() else 0}
    try:
        _verify(Path(zip_path), Path(extract_dir), c, summary, dataset_id=dataset_id, camera_sizes=camera_sizes, fps=fps,
                min_frames=min_frames, min_gaps=min_gaps, min_episodes=min_episodes, expect_interrupted=expect_interrupted,
                motion_side=motion_side, motion_min_rad=motion_min_rad, still_side=still_side,
                frames_after_wall=frames_after_wall)
    except Exception as e:  # noqa: BLE001 - a decode crash is a failed check, never a crashed run
        tb = traceback.extract_tb(e.__traceback__)[-1]
        c.fail("decode", f"verification stopped at {Path(tb.filename).name}:{tb.lineno}: {type(e).__name__}: {e}"[:600])
    return c.items, summary


def _verify(zip_path: Path, extract_dir: Path, c: _Checks, summary: dict, *, dataset_id, camera_sizes, fps, min_frames,
            min_gaps, min_episodes, expect_interrupted, motion_side, motion_min_rad, still_side, frames_after_wall) -> None:
    import av
    import numpy as np
    import pyarrow.parquet as pq
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    from PIL import Image

    # ------------------------------------------------------------------ ZIP + manifest
    if not c.add("zip opens", zipfile.is_zipfile(zip_path), str(zip_path)):
        return
    with zipfile.ZipFile(zip_path) as zf:
        bad = zf.testzip()
        c.add("zip CRCs", bad is None, f"first corrupt member: {bad}" if bad else "all members pass CRC")
        names = zf.namelist()
        prefixes = {n.split("/", 1)[0] for n in names}
        if not c.add("single dataset folder", len(prefixes) == 1, f"top-level folders: {sorted(prefixes)}"):
            return
        prefix = prefixes.pop()
        summary["id"] = prefix
        if dataset_id is not None:
            c.add("dataset id", prefix == dataset_id, f"zip folder {prefix!r}, expected {dataset_id!r}")
        extract_dir.mkdir(parents=True, exist_ok=True)
        zf.extractall(extract_dir)
        sizes = {n: zf.getinfo(n).file_size for n in names}
    root = extract_dir / prefix
    mpath = root / "manifest.json"
    if not c.add("manifest present", mpath.is_file(), "manifest.json"):
        return
    man = json.loads(mpath.read_text())
    frames, episodes, gaps = int(man.get("frames", -1)), int(man.get("episodes", -1)), int(man.get("gaps", -1))
    segs = man.get("segments") or []
    cams = [x["name"] for x in man.get("cameras") or []]
    topics = {x["name"]: x.get("topic") for x in man.get("cameras") or []}
    native = {x["name"]: (int(x.get("width", 0)), int(x.get("height", 0))) for x in man.get("cameras") or []}
    img_w, img_h = (list(man.get("image_size") or [0, 0]) + [0, 0])[:2]
    m_fps = int(man.get("fps") or 0)
    summary.update(frames=frames, episodes=episodes, gaps=gaps, fps=m_fps, mode=man.get("mode"), task=man.get("task"),
                   interruption=man.get("interruption"), ended_by=man.get("ended_by"), duration_s=man.get("duration_s"),
                   gap_list=man.get("gap_list"), cameras=cams, image_size=[img_w, img_h])
    c.add("frames recorded", frames >= min_frames, f"{frames} frames (need at least {min_frames})", frames=frames)
    c.add("three cameras", sorted(cams) == sorted(CAMERAS), f"cameras {cams}")
    if camera_sizes:
        c.add("camera native sizes", all(tuple(native.get(k, (0, 0))) == tuple(v) for k, v in camera_sizes.items()),
              f"manifest {native}, live {camera_sizes}")
    if fps is not None:
        c.add("fps", m_fps == fps, f"manifest fps {m_fps}, expected {fps}")
    c.add("segments = episodes", len(segs) == episodes, f"{len(segs)} segments, {episodes} episodes")
    c.add("segment frames add up", sum(int(s.get("frames", 0)) for s in segs) == frames,
          f"sum {sum(int(s.get('frames', 0)) for s in segs)} vs {frames}")
    c.add("gap list", len(man.get("gap_list") or []) == gaps, f"{len(man.get('gap_list') or [])} listed, {gaps} counted")
    c.add("gaps recorded", gaps >= min_gaps, f"{gaps} gaps (need at least {min_gaps})", gaps=gaps)
    c.add("episodes split at gaps", episodes >= min_episodes, f"{episodes} episodes (need at least {min_episodes})")
    if gaps:
        c.add("frames advance after the last gap", bool(segs) and int(segs[-1].get("frames", 0)) > 0,
              f"last segment has {segs[-1].get('frames') if segs else None} frames")
    if expect_interrupted is not None:
        got = man.get("interruption") is not None
        c.add("interruption recorded" if expect_interrupted else "clean operator stop", got == expect_interrupted,
              f"interruption={man.get('interruption')}, ended_by={man.get('ended_by')}")
    integ = man.get("integrity") or {}
    c.add("journal integrity", not integ.get("corrupt_regions") and not integ.get("dropped_frames"),
          f"corrupt regions {integ.get('corrupt_regions')}, dropped {len(integ.get('dropped_frames') or [])}")
    files = man.get("files") or []
    bad_files = []
    for f in files:
        p = root / f["path"]
        member = f"{prefix}/{f['path']}"
        if member not in sizes or not p.is_file() or p.stat().st_size != int(f["bytes"]):
            bad_files.append(f"{f['path']}: missing or size differs")
        elif _sha256(p.read_bytes()) != f.get("sha256"):
            bad_files.append(f"{f['path']}: sha256 differs")
    c.add("files match manifest (size + sha256)", bool(files) and not bad_files,
          f"{len(files)} files" + (f"; {bad_files[:5]}" if bad_files else ""))

    # ------------------------------------------------------------------ index.parquet
    idx = pq.read_table(root / "index.parquet").to_pydict()
    n_idx = len(idx.get("frame", []))
    c.add("index rows", n_idx == frames, f"{n_idx} rows, {frames} frames")
    stamps = [int(x) for x in idx.get("stamp_ns", [])]
    ok, at = _strictly_increasing(stamps)
    c.add("index stamps strictly increasing", ok, "" if ok else f"not increasing at row {at}")
    ep = [int(x) for x in idx.get("episode_index", [])]
    fi = [int(x) for x in idx.get("frame_index", [])]
    by_ep: dict[int, list[int]] = {}
    for i, e in enumerate(ep):
        by_ep.setdefault(e, []).append(i)
    fi_ok = all([fi[i] for i in rows] == list(range(len(rows))) for rows in by_ep.values())
    c.add("frame_index restarts per episode", fi_ok and sorted(by_ep) == list(range(len(by_ep))),
          f"episodes {sorted(by_ep)[:20]}")
    repeat: list[str] = []
    for e, rows in by_ep.items():
        st = [float(idx["state_t"][i]) for i in rows]
        ok_s, at_s = _strictly_increasing(st)
        if not ok_s:
            repeat.append(f"episode {e}: robot state time repeats/goes back at frame {at_s}")
        for cam in cams:
            ct = [float(idx[f"camera_t.{cam}"][i]) for i in rows]
            ok_c, at_c = _strictly_increasing(ct)
            if not ok_c:
                repeat.append(f"episode {e}: camera {cam} frame repeats at frame {at_c}")
    c.add("no repeated state or camera frame within an episode (no filler, no replay)", not repeat, "; ".join(repeat[:5]))
    if frames_after_wall is not None:
        late = sum(1 for s in stamps if s / 1e9 > frames_after_wall)
        c.add("frames recorded after the fault recovered", late > 0, f"{late} frames after {frames_after_wall:.3f}")
    summary["episode_frames"] = {e: len(r) for e, r in sorted(by_ep.items())}

    # ------------------------------------------------------------------ LeRobot v3
    lr = root / "lerobot"
    info = json.loads((lr / "meta" / "info.json").read_text())
    c.add("lerobot codebase v3.0", str(info.get("codebase_version")) == "v3.0", f"codebase_version {info.get('codebase_version')}")
    c.add("lerobot totals", info.get("total_frames") == frames and info.get("total_episodes") == episodes,
          f"info frames {info.get('total_frames')} episodes {info.get('total_episodes')}")
    c.add("lerobot fps", int(info.get("fps") or 0) == m_fps, f"info fps {info.get('fps')}")
    feats = info.get("features") or {}
    vid_feats = {k: v for k, v in feats.items() if k.startswith("observation.images.")}
    c.add("lerobot video features", sorted(vid_feats) == sorted(f"observation.images.{k}" for k in cams),
          f"{sorted(vid_feats)}")
    state_names = list((feats.get("observation.state") or {}).get("names") or [])
    c.add("lerobot state/action features", bool(state_names) and (feats.get("action") or {}).get("names") == state_names,
          f"{len(state_names)} names")
    data_files = sorted((lr / "data").glob("chunk-*/file-*.parquet"))
    tables = [pq.read_table(p) for p in data_files]
    import pyarrow as pa

    data = pa.concat_tables(tables).to_pydict() if tables else {}
    rows = len(data.get("frame_index", []))
    c.add("lerobot data rows", rows == frames, f"{rows} rows in {len(data_files)} file(s)")
    need_cols = {"observation.state", "action", "timestamp", "frame_index", "episode_index", "index", "task_index"}
    c.add("lerobot data columns", need_cols <= set(data), f"missing {sorted(need_cols - set(data))}")
    if rows and m_fps:
        ts_bad = sum(1 for t, f in zip(data["timestamp"], data["frame_index"]) if abs(float(t) - int(f) / m_fps) > 1e-4)
        c.add("lerobot timestamp = frame_index / fps", ts_bad == 0, f"{ts_bad} rows off")
        c.add("lerobot episode_index matches the index", [int(x) for x in data["episode_index"]] == ep, "")
        states = np.asarray(data["observation.state"], dtype=float)
        actions = np.asarray(data["action"], dtype=float)
        c.add("lerobot state/action finite", bool(np.isfinite(states).all() and np.isfinite(actions).all()),
              f"state {states.shape}, action {actions.shape}")
        summary["state_shape"] = list(states.shape)
        if motion_side and motion_min_rad is not None and state_names:
            cols = [i for i, n in enumerate(state_names) if n.startswith(f"{motion_side}_joint")]
            rng = float(np.max(np.ptp(states[:, cols], axis=0))) if cols else float("nan")
            summary["motion_range_rad"] = {motion_side: rng}
            c.add(f"recorded {motion_side} arm motion", rng >= motion_min_rad,
                  f"largest {motion_side} joint range in observation.state {rng:.4f} rad (need {motion_min_rad})")
        if still_side and state_names:
            cols = [i for i, n in enumerate(state_names) if n.startswith(f"{still_side}_joint")]
            summary.setdefault("motion_range_rad", {})[still_side] = float(np.max(np.ptp(states[:, cols], axis=0))) if cols else None
    ep_files = sorted((lr / "meta" / "episodes").glob("chunk-*/file-*.parquet"))
    ep_rows = sum(pq.ParquetFile(p).metadata.num_rows for p in ep_files)
    c.add("lerobot episodes metadata", ep_rows == episodes, f"{ep_rows} rows")
    tasks_p = lr / "meta" / "tasks.parquet"
    if tasks_p.is_file():
        flat = json.dumps(pq.read_table(tasks_p).to_pydict(), default=str)
        c.add("lerobot task text", str(man.get("task", "")) in flat, f"task {man.get('task')!r}")
    else:
        c.fail("lerobot task text", "meta/tasks.parquet missing")

    # videos: one stream per camera, frame count, size, codec, decodable pixels
    vids: dict[str, Any] = {}
    n_files = 0
    for cam in cams:
        paths = sorted((lr / "videos" / f"observation.images.{cam}").glob("chunk-*/file-*.mp4"))
        n_files += len(paths)
        total, codec, size, rate, pix = 0, None, None, None, None
        first = last = None
        for p in paths:
            with av.open(str(p)) as cont:
                vs = cont.streams.video[0]
                cc = vs.codec_context
                codec, size, pix = cc.name, (cc.width, cc.height), cc.format.name if cc.format else None
                rate = float(vs.average_rate) if vs.average_rate else None
                for fr in cont.decode(vs):
                    total += 1
                    if first is None:
                        first = fr.to_ndarray(format="rgb24")
                    last = fr
        lastarr = last.to_ndarray(format="rgb24") if last is not None else None
        vids[cam] = {"files": [str(p.relative_to(root)) for p in paths], "frames": total, "codec": codec, "size": size,
                     "fps": rate, "pix_fmt": pix}
        c.add(f"video {cam} decodes all frames", total == frames, f"{total} decoded frames, {frames} expected; {len(paths)} file(s)")
        c.add(f"video {cam} header", size == (img_w, img_h) and codec in ("h264", "hevc", "av1", "libdav1d", "libsvtav1")
              and (rate is None or not m_fps or abs(rate - m_fps) < 0.51),
              f"codec {codec}, {size}, {rate} fps, {pix}")
        c.add(f"video {cam} has image content", first is not None and float(np.std(first)) > 1.0 and lastarr is not None
              and float(np.std(lastarr)) > 1.0, "first/last frame pixel std > 1")
    c.add("three video files", n_files >= len(cams) == 3 and all(v["files"] for v in vids.values()), f"{n_files} mp4 files")
    summary["videos"] = vids

    # ------------------------------------------------------------------ MCAP (+ headers)
    js_names_m = list(man.get("joint_state_names") or [])
    mcap_sum: dict[str, Any] = {}
    stamps_by_ep = {e: [stamps[i] for i in r] for e, r in by_ep.items()}
    state_rows = {e: r for e, r in by_ep.items()}
    for n_seg, seg in enumerate(segs):
        epname = seg.get("mcap_episode")
        p = root / "mcap" / str(epname) / f"{epname}_0.mcap"
        if not c.add(f"mcap {epname} present", p.is_file(), str(p.relative_to(root)) if p.exists() else str(p)):
            continue
        meta_ok = (p.parent / "metadata.yaml").is_file() and (p.parent / "metadata.json").is_file()
        c.add(f"mcap {epname} rosbag2 metadata", meta_ok, "metadata.yaml + metadata.json")
        per_topic: dict[str, list[int]] = {}
        header_bad: list[str] = []
        js_rows: list[tuple[int, list[float], list[str]]] = []
        jpeg_checked: dict[str, int] = {}
        jpeg_bad: list[str] = []
        cam_topics = {topics[k]: k for k in cams}
        with open(p, "rb") as f:
            reader = make_reader(f, decoder_factories=[DecoderFactory()])
            msgs = list(reader.iter_decoded_messages())
        by_topic_counts: dict[str, int] = {}
        for _schema, channel, message, ros in msgs:
            topic = channel.topic
            by_topic_counts[topic] = by_topic_counts.get(topic, 0) + 1
            hdr = getattr(ros, "header", None)
            if hdr is not None:
                ns = int(hdr.stamp.sec) * 1_000_000_000 + int(hdr.stamp.nanosec)
                if ns != int(message.log_time):
                    header_bad.append(f"{topic}: header stamp {ns} != log_time {message.log_time}")
                per_topic.setdefault(topic, []).append(ns)
            if topic == "/joint_states":
                js_rows.append((int(message.log_time), list(ros.position), list(ros.name)))
            if topic in cam_topics:
                cam = cam_topics[topic]
                jpeg = bytes(ros.data)
                if ros.format.lower() not in ("jpeg", "jpg") or jpeg[:2] != b"\xff\xd8":
                    jpeg_bad.append(f"{cam}: format {ros.format!r}, magic {jpeg[:2]!r}")
                k = jpeg_checked.get(cam, 0)
                total_cam = seg.get("frames", 0)
                if k in (0, total_cam // 2) or by_topic_counts[topic] == total_cam:
                    with Image.open(io.BytesIO(jpeg)) as im:
                        im.load()
                        if camera_sizes and tuple(im.size) != tuple(camera_sizes.get(cam, im.size)):
                            jpeg_bad.append(f"{cam}: JPEG {im.size}, live camera {camera_sizes.get(cam)}")
                        elif tuple(im.size) != tuple(native.get(cam, im.size)):
                            jpeg_bad.append(f"{cam}: JPEG {im.size}, manifest {native.get(cam)}")
                jpeg_checked[cam] = k + 1
        want = {"/joint_states": seg.get("frames"), **{topics[k]: seg.get("frames") for k in cams}}
        miss = {t: (by_topic_counts.get(t), n) for t, n in want.items() if by_topic_counts.get(t) != n}
        c.add(f"mcap {epname} message counts", not miss, f"{by_topic_counts}" if not miss else f"mismatch {miss}")
        mono_bad = [t for t, xs in per_topic.items() if not _strictly_increasing([float(x) for x in xs])[0]]
        c.add(f"mcap {epname} header stamps", not header_bad and not mono_bad,
              "; ".join(header_bad[:3] + [f"{t}: stamps not strictly increasing" for t in mono_bad[:3]]))
        c.add(f"mcap {epname} camera JPEGs", not jpeg_bad, "; ".join(jpeg_bad[:5]) or "jpeg format, magic and size")
        names_ok = all(r[2] == js_names_m for r in js_rows) and all(len(r[1]) == len(r[2]) for r in js_rows)
        c.add(f"mcap {epname} /joint_states names", names_ok and bool(js_rows), f"{len(js_rows)} messages")
        # same frames as the index (episode number = segment order) and same measured state as LeRobot
        e = n_seg
        if e in stamps_by_ep:
            c.add(f"mcap {epname} stamps = index stamps", [r[0] for r in js_rows] == stamps_by_ep[e],
                  f"{len(js_rows)} vs {len(stamps_by_ep[e])}")
            if rows and state_names and js_rows:
                order = [js_names_m.index(state_to_js_name(n)) if state_to_js_name(n) in js_names_m else None for n in state_names]
                if None not in order:
                    worst = 0.0
                    for k, i in enumerate(state_rows[e]):
                        pos = js_rows[k][1] if k < len(js_rows) else None
                        if pos is None:
                            worst = math.inf
                            break
                        lrs = data["observation.state"][i]
                        worst = max(worst, max(abs(float(lrs[j]) - float(pos[o])) for j, o in enumerate(order)))
                    c.add(f"mcap {epname} /joint_states = lerobot observation.state", worst < 1e-4, f"max diff {worst:.2e}")
        mcap_sum[str(epname)] = {"messages": by_topic_counts, "frames": seg.get("frames")}
    summary["mcap"] = mcap_sum
