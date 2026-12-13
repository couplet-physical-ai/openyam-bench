"""Rebuild a capture journal into the session deliverables, verify them, and export ZIPs.

Input: ``<dataset>/journal.oyj`` (see :mod:`.capture_journal`). Output, built under
``<dataset>/.build/`` and moved into place only after verification::

    lerobot/   LeRobotDataset v3.0 (``record.LeRobotV3Writer``, as Anvil's mcap-convert writes it)
    mcap/      Anvil Devbox session, one ``NNNN/NNNN_0.mcap`` episode per segment (``record.AnvilMcapWriter``)
    index.parquet  one row per frame: episode, wall-clock stamp, robot state time/seq, camera times
    manifest.json  what was recorded, gaps, interruption, integrity, file sizes + SHA-256

A *segment* is a run of consecutive capture ticks. Ticks without fresh data (disconnects,
stale cameras, bad media) are never filled in: they end the segment, and the next fresh
frame starts a new LeRobot episode and a new MCAP episode, so every LeRobot timestamp
(``frame_index / fps``) stays true. Frame stamps are shared by all messages of a frame, so
running Anvil's ``mcap-convert`` on ``mcap/`` aligns to exactly the same state and action.

``observation.state`` = measured joints + gripper position; ``action`` = the commanded
targets of that instant (``ArmState.q_target`` + ``gripper.target``, what the robot receives
on ``/follower_x_forward_position_controller/commands``), both in Anvil's dataset order.
"""

from __future__ import annotations

import hashlib
import io
import json
import os
import shutil
import sys
import time
import zipfile
from pathlib import Path
from typing import Any, Callable

import numpy as np

from .._version import __version__
from .capture_journal import JournalReader

__all__ = ["BuildError", "BuildCancelled", "JOURNAL", "build", "estimate_build_bytes", "export_zip", "fsync_dir", "tree_bytes", "write_json"]

JOURNAL = "journal.oyj"
WORK = ".build"
DERIVED = ("lerobot", "mcap", "index.parquet", "manifest.json")
MANIFEST_FORMAT = "openyam-portal-capture/1"
# lerobot image-stats samples kept on disk while an episode is encoded (640x480 -> 160x120x3)
_STATS_BYTES_PER_FRAME = 160 * 120 * 3
_STORED = (".mp4", ".mcap", ".parquet", ".jpg", ".png")


class BuildError(RuntimeError):
    """The journal cannot be turned into a valid dataset (the journal is kept). ``retry``:
    whether another attempt could succeed (``False`` when the journal holds nothing usable)."""

    def __init__(self, message: str, retry: bool = True):
        super().__init__(message)
        self.retry = retry


class BuildCancelled(RuntimeError):
    """The service is shutting down; the build restarts from the journal next time."""


def write_json(path: Path, obj: Any) -> None:
    """Atomic, durable JSON write (tmp + fsync + rename)."""
    tmp = path.with_name(f".{path.name}.tmp")
    with open(tmp, "w") as f:
        json.dump(obj, f, indent=2, ensure_ascii=False)
        f.write("\n")
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)
    fsync_dir(path.parent)


def tree_bytes(path: Path) -> int:
    """Total size of the regular files under ``path`` (0 if missing)."""
    total = 0
    if path.is_file():
        return path.stat().st_size
    for dirpath, _dirs, files in os.walk(path):
        for name in files:
            try:
                total += os.lstat(os.path.join(dirpath, name)).st_size
            except OSError:
                pass
    return total


def estimate_build_bytes(journal_bytes: int, frames: int, cameras: int) -> int:
    """Disk the build needs on top of the journal: MCAP copy of the JPEGs, H.264 videos and
    the temporary lerobot image-stats samples of the longest possible episode."""
    return int(journal_bytes * 1.1) + frames * cameras * (_STATS_BYTES_PER_FRAME + 16_000) + 64 * 1024**2


# ----------------------------------------------------------------------------- build
def _decode_jpeg(data: bytes, width: int, height: int) -> np.ndarray:
    from PIL import Image

    with Image.open(io.BytesIO(bytes(data))) as im:
        if im.format != "JPEG":
            raise ValueError(f"not a JPEG ({im.format})")
        im.load()
        rgb = np.asarray(im.convert("RGB"))
    if rgb.shape[:2] != (height, width):
        raise ValueError(f"decoded {rgb.shape[1]}x{rgb.shape[0]}, recorded as {width}x{height}")
    return rgb


def _vec(arms: dict, layout: list, key: str) -> list[float]:
    return [float(arms[side][key][i]) for side, i in layout]


class _Segment:
    def __init__(self, number: int, from_index: int, mcap_writer: Any):
        self.number = number  # 1-based, = MCAP episode number = LeRobot episode_index + 1
        self.from_index = from_index
        self.mcap = mcap_writer
        self.frames = 0
        self.start_ns = 0
        self.end_ns = 0


def build(ds_dir: Path, meta: dict[str, Any], *, cancelled: Callable[[], bool] = lambda: False,
          progress: Callable[[str], None] = lambda _s: None) -> dict[str, Any]:
    """Build, verify and install the deliverables of one session; returns the manifest.

    ``meta``: the session record (``session.json``); its ``interruption`` is used when the
    journal has no end marker. Raises :class:`BuildError` (nothing usable, verification
    failed) or :class:`BuildCancelled`; the journal is never modified.
    """
    ds_dir = Path(ds_dir)
    journal = ds_dir / JOURNAL
    if not journal.is_file():
        raise BuildError("the capture journal is missing")
    work = ds_dir / WORK
    shutil.rmtree(work, ignore_errors=True)
    work.mkdir()
    try:
        manifest = _build_into(work, journal, meta, cancelled, progress)
    except BaseException:
        shutil.rmtree(work, ignore_errors=True)
        raise
    _install(ds_dir, work)
    manifest["files"] = _file_list(ds_dir)
    write_json(ds_dir / "manifest.json", manifest)
    return manifest


def _build_into(work: Path, journal: Path, meta: dict[str, Any], cancelled: Callable[[], bool],
                progress: Callable[[str], None]) -> dict[str, Any]:
    from ..record.features import ROBOT_TYPE
    from ..record.lerobot_v3 import LeRobotV3Writer
    from ..record.mcap_writer import AnvilMcapWriter

    reader = JournalReader(journal)
    records = iter(reader)
    header = next(records, None)
    if header is None or header.get("k") != "h":
        raise BuildError("the capture journal has no readable header (nothing was captured)", retry=False)
    cams = [c["name"] for c in header["cameras"]]
    topics = {c["name"]: c["topic"] for c in header["cameras"]}
    layout = [tuple(x) for x in header["layout"]]
    js_layout = [tuple(x) for x in header["js_layout"]]
    js_names = list(header["js_names"])
    fps = int(header["fps"])
    task = header["task"]
    total_expected = max(1, int(meta.get("frames") or 0))

    lr_root = work / "lerobot"
    writer = LeRobotV3Writer(lr_root, f"openyam-portal/{header['id']}", fps, header["features"], robot_type=header.get("robot_type", ROBOT_TYPE))
    (lr_root / "conversion_config.yaml").write_text(header["converter_config"])
    mcap_root = work / "mcap"
    mcap_root.mkdir()

    index: dict[str, list] = {k: [] for k in ("frame", "episode_index", "frame_index", "tick", "stamp_ns", "state_t", "state_seq",
                                              "mode.left", "mode.right", "grasped.left", "grasped.right")}
    for c in cams:
        index[f"camera_t.{c}"] = []
    gaps: list[dict[str, Any]] = []
    dropped: list[dict[str, Any]] = []
    segments: list[dict[str, Any]] = []
    seg: _Segment | None = None
    end: dict[str, Any] | None = None
    last_tick: int | None = None
    last_stamp: int | None = None
    gap_since_last = False
    force_break = False
    total = 0

    def close_segment() -> None:
        nonlocal seg
        if seg is None:
            return
        r = writer.save_episode()
        mcap_dir = seg.mcap.close()
        segments.append({
            "episode_index": r["episode_index"], "mcap_episode": Path(mcap_dir).name, "frames": seg.frames,
            "from_index": r["dataset_from_index"], "to_index": r["dataset_to_index"],
            "start": seg.start_ns / 1e9, "end": seg.end_ns / 1e9,
        })
        seg = None

    open_drop: dict[str, Any] | None = None  # gap made of consecutive frames dropped here

    def drop(reason: str, stamp: int | None) -> None:
        nonlocal open_drop
        at = (stamp if stamp is not None else (last_stamp or 0)) / 1e9
        if open_drop is None:
            open_drop = {"start": at, "end": at, "missed": 0, "reasons": {}}
            gaps.append(open_drop)
        open_drop["missed"] += 1
        open_drop["reasons"][reason] = open_drop["reasons"].get(reason, 0) + 1
        open_drop["end"] = max(open_drop["end"], at)

    try:
        for rec in records:
            if cancelled():
                raise BuildCancelled("service shutting down")
            kind = rec.get("k")
            if kind == "g":
                gaps.append({"start": int(rec["start"]) / 1e9, "end": int(rec["end"]) / 1e9, "missed": int(rec["missed"]),
                             "reasons": dict(rec.get("reasons") or {})})
                gap_since_last = True
                continue
            if kind == "x":
                end = rec
                continue
            if kind != "f":
                continue
            try:
                tick, stamp = int(rec["tick"]), int(rec["w"])
                arms = rec["arms"]
                state = _vec(arms, layout, "q")
                action = _vec(arms, layout, "cmd")
                js = (_vec(arms, js_layout, "q"), _vec(arms, js_layout, "dq"), _vec(arms, js_layout, "tau"))
                cmd = {s: [float(v) for v in arms[s]["cmd"]] for s in ("left", "right")}
                ee = {s: ([float(v) for v in arms[s]["tcp"]], float(arms[s]["q"][6])) for s in ("left", "right")}
                if not all(len(cmd[s]) == 7 and len(ee[s][0]) == 7 for s in cmd):
                    raise ValueError("bad vector length")
                camrec = rec["cams"]
            except (KeyError, IndexError, TypeError, ValueError) as e:
                w = rec.get("w") if isinstance(rec.get("w"), int) else None
                dropped.append({"frame": rec.get("n"), "stamp": w, "reason": f"malformed frame record: {e!r}"[:200]})
                drop("malformed frame record", w)
                force_break = True
                continue
            images: dict[str, np.ndarray] = {}
            bad = ""
            for c in cams:
                try:
                    cr = camrec[c]
                    images[c] = _decode_jpeg(cr["jpeg"], int(cr["w"]), int(cr["h"]))
                except Exception as e:  # noqa: BLE001
                    bad = f"camera {c}: {type(e).__name__}: {e}"[:200]
                    break
            if bad:
                dropped.append({"frame": rec.get("n"), "stamp": stamp, "reason": f"undecodable image ({bad})"})
                drop("undecodable camera image", stamp)
                force_break = True
                continue
            if seg is not None and (force_break or last_tick is None or tick != last_tick + 1):
                if not force_break and not gap_since_last:
                    # ticks missing without a gap record: frames lost to journal damage
                    n = max(1, tick - (last_tick if last_tick is not None else tick) - 1)
                    gaps.append({"start": (last_stamp or stamp) / 1e9, "end": stamp / 1e9, "missed": n,
                                 "reasons": {"frames lost (damaged journal)": n}})
                close_segment()
            if seg is None:
                if cancelled():
                    raise BuildCancelled("service shutting down")
                seg = _Segment(len(segments) + 1, total, AnvilMcapWriter(mcap_root, episode=len(segments) + 1))
                seg.start_ns = stamp
            force_break = gap_since_last = False
            if open_drop is not None:
                open_drop["end"] = stamp / 1e9
                open_drop = None
            m = seg.mcap
            m.write_joint_states(stamp, js_names, *js)
            for s in ("left", "right"):
                m.write_command(s, stamp, cmd[s])
            for s in ("left", "right"):
                m.write_ee_pose(s, stamp, ee[s][0], ee[s][1])
            for c in cams:
                m.write_image(topics[c], stamp, bytes(camrec[c]["jpeg"]))
            frame = {"observation.state": np.asarray(state, np.float32), "action": np.asarray(action, np.float32)}
            frame.update({f"observation.images.{c}": images[c] for c in cams})
            writer.add_frame(frame, task)
            index["frame"].append(total)
            index["episode_index"].append(seg.number - 1)
            index["frame_index"].append(seg.frames)
            index["tick"].append(tick)
            index["stamp_ns"].append(stamp)
            index["state_t"].append(float(rec.get("t", float("nan"))))
            index["state_seq"].append(int(rec.get("seq", -1)))
            for s in ("left", "right"):
                index[f"mode.{s}"].append(str(arms[s].get("mode", "")))
                index[f"grasped.{s}"].append(bool(arms[s].get("grasped", False)))
            for c in cams:
                index[f"camera_t.{c}"].append(float(camrec[c].get("t", float("nan"))))
            seg.frames += 1
            seg.end_ns = stamp
            total += 1
            last_tick, last_stamp = tick, stamp
            if total % 50 == 0:
                progress(f"saving: frame {total} of {total_expected}")
        if total == 0:
            raise BuildError("no usable frames in the capture journal", retry=False)
        close_segment()
    except BaseException:
        if seg is not None:
            try:
                seg.mcap.abort()
            except Exception:  # noqa: BLE001
                pass
        writer.close()
        raise

    # ------------------------------------------------------------------ outcome
    started_ns = int(header["started_ns"])
    if end is not None and end.get("interrupted"):
        interruption = {"reason": end.get("reason", "interrupted"), "at": int(end["w"]) / 1e9, "detail": end.get("detail", "")}
    elif end is None:
        prior = dict(meta.get("interruption") or {})
        interruption = {"reason": prior.get("reason", "interrupted"), "at": last_stamp / 1e9,
                        "detail": prior.get("detail") or "the session ended without a clean stop"}
    else:
        interruption = None
    ended_at = int(end["w"]) / 1e9 if end is not None else last_stamp / 1e9
    if interruption is not None or len(segments) > 1:
        for i, s in enumerate(segments):
            note = f"openyam portal session {header['id']}, segment {i + 1} of {len(segments)}"
            if interruption is not None:
                note += f"; session interrupted: {interruption['reason']}"
            p = mcap_root / s["mcap_episode"] / "metadata.json"
            md = json.loads(p.read_text())
            md["note"] = note
            p.write_text(json.dumps(md, indent=2) + "\n")

    import pyarrow as pa
    import pyarrow.parquet as pq

    types = {"mode.": pa.string(), "grasped.": pa.bool_(), "camera_t.": pa.float64(), "state_t": pa.float64()}
    pq.write_table(pa.table({k: pa.array(v, next((t for p, t in types.items() if k.startswith(p)), pa.int64())) for k, v in index.items()}),
                   work / "index.parquet")
    progress("saving: verifying")
    _verify(work, cams, topics, segments, total)

    manifest: dict[str, Any] = {
        "format": MANIFEST_FORMAT,
        "id": header["id"],
        "task": task,
        "mode": header["mode"],
        "simulated": header["mode"] != "anvil",
        "started_at": started_ns / 1e9,
        "ended_at": ended_at,
        "duration_s": round(ended_at - started_ns / 1e9, 3),
        "fps": fps,
        "frames": total,
        "episodes": len(segments),
        "gaps": len(gaps),
        "gap_list": gaps,
        "segments": segments,
        "ended_by": "operator" if interruption is None else "interrupted",
        "interruption": interruption,
        "cameras": header["cameras"],
        "image_size": header["image_size"],
        "state_names": header["state_names"],
        "joint_state_names": js_names,
        "fields": {
            "observation.state": "measured joint positions (rad) and gripper finger_joint1 position (m), Anvil dataset order",
            "action": "commanded targets at the same instant: ArmState.q_target (rad) and gripper.target (m), Anvil dataset order",
            "mcap": "/joint_states (measured), /follower_{l,r}_forward_position_controller/commands (commanded), "
                    "/ee_pose_{left,right} (measured TCP), camera CompressedImage JPEG at native resolution",
        },
        "integrity": {
            "journal_records": reader.records,
            "corrupt_regions": reader.corrupt,
            "skipped_bytes": reader.skipped_bytes,
            "truncated_bytes": reader.truncated_bytes,
            "dropped_frames": dropped,
        },
        "software": {"openyam_bench": __version__, "lerobot_codebase": "v3.0", "python": sys.version.split()[0]},
        "built_at": time.time(),
    }
    return manifest


def _verify(work: Path, cams: list[str], topics: dict[str, str], segments: list[dict], total: int) -> None:
    """Re-read what was written: MCAP summaries and LeRobot info/data/video frame counts."""
    import av
    import pyarrow.parquet as pq
    from mcap.reader import make_reader

    for s in segments:
        p = work / "mcap" / s["mcap_episode"] / f"{s['mcap_episode']}_0.mcap"
        with open(p, "rb") as f:
            summary = make_reader(f).get_summary()
        if summary is None or summary.statistics is None:
            raise BuildError(f"{p.name}: MCAP has no summary")
        counts = {summary.channels[c].topic: n for c, n in summary.statistics.channel_message_counts.items()}
        want = {"/joint_states": s["frames"], **{topics[c]: s["frames"] for c in cams}}
        for topic, n in want.items():
            if counts.get(topic) != n:
                raise BuildError(f"{p.name}: {topic} has {counts.get(topic)} messages, expected {n}")
    lr = work / "lerobot"
    info = json.loads((lr / "meta/info.json").read_text())
    if info["total_frames"] != total or info["total_episodes"] != len(segments):
        raise BuildError(f"LeRobot info: {info['total_frames']} frames / {info['total_episodes']} episodes, expected {total} / {len(segments)}")
    rows = sum(pq.ParquetFile(p).metadata.num_rows for p in sorted((lr / "data").glob("chunk-*/file-*.parquet")))
    if rows != total:
        raise BuildError(f"LeRobot data has {rows} rows, expected {total}")
    for c in cams:
        packets = 0
        for p in sorted((lr / "videos" / f"observation.images.{c}").glob("chunk-*/file-*.mp4")):
            with av.open(str(p)) as v:
                packets += sum(1 for pkt in v.demux(v.streams.video[0]) if pkt.size)
        if packets != total:
            raise BuildError(f"LeRobot video {c}: {packets} frames, expected {total}")


def _install(ds_dir: Path, work: Path) -> None:
    for name in DERIVED:
        p = ds_dir / name
        if p.is_dir():
            shutil.rmtree(p)
        elif p.exists():
            p.unlink()
    for name in ("lerobot", "mcap", "index.parquet"):
        os.replace(work / name, ds_dir / name)
    shutil.rmtree(work, ignore_errors=True)
    fsync_dir(ds_dir)


def fsync_dir(path: Path) -> None:
    """Make renames and new entries in ``path`` durable (best effort)."""
    try:
        fd = os.open(path, os.O_RDONLY)
    except OSError:
        return
    try:
        os.fsync(fd)
    except OSError:
        pass
    finally:
        os.close(fd)


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(4 * 1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def _file_list(ds_dir: Path) -> list[dict[str, Any]]:
    out = []
    for top in ("lerobot", "mcap", "index.parquet"):
        base = ds_dir / top
        paths = [base] if base.is_file() else sorted(p for p in base.rglob("*") if p.is_file())
        for p in paths:
            out.append({"path": p.relative_to(ds_dir).as_posix(), "bytes": p.stat().st_size, "sha256": _sha256(p)})
    return out


# ----------------------------------------------------------------------------- export
def export_zip(ds_dir: Path, dest: Path) -> Path:
    """ZIP of ``manifest.json``, ``index.parquet``, ``lerobot/`` and ``mcap/`` under ``<id>/``
    (media stored, metadata deflated); written to a temp name and renamed when complete."""
    ds_dir = Path(ds_dir)
    manifest = json.loads((ds_dir / "manifest.json").read_text())
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = dest.with_name(f".{dest.name}.{os.getpid()}.tmp")
    prefix = ds_dir.name
    try:
        with zipfile.ZipFile(tmp, "w", allowZip64=True) as zf:
            zf.write(ds_dir / "manifest.json", f"{prefix}/manifest.json", compress_type=zipfile.ZIP_DEFLATED)
            for f in manifest["files"]:
                p = ds_dir / f["path"]
                if not p.is_file() or p.stat().st_size != f["bytes"]:
                    raise BuildError(f"{f['path']} is missing or changed since the dataset was saved")
                ctype = zipfile.ZIP_STORED if p.suffix in _STORED else zipfile.ZIP_DEFLATED
                zf.write(p, f"{prefix}/{f['path']}", compress_type=ctype)
        with open(tmp, "rb+") as fh:
            os.fsync(fh.fileno())
        os.replace(tmp, dest)
    except BaseException:
        try:
            tmp.unlink()
        except OSError:
            pass
        raise
    return dest
