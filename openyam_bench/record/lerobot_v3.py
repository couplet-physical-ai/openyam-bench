"""LeRobotDataset v3.0 writer without the ``lerobot`` package (pyarrow + PyAV only).

Writes byte-for-byte the same layout, schemas and statistics as lerobot 0.5.1's
``LeRobotDataset.create`` / ``add_frame`` / ``save_episode`` / ``finalize`` (the path Anvil's
``mcap-convert`` takes), so the result loads with ``LeRobotDataset(repo_id, root=...)`` and
trains with ``anvil-trainer`` unchanged::

    meta/info.json  meta/stats.json  meta/tasks.parquet
    meta/episodes/chunk-000/file-000.parquet
    data/chunk-000/file-000.parquet
    videos/<video_key>/chunk-000/file-000.mp4   (episodes concatenated, from/to timestamps)

Ported from lerobot 0.5.1 (``datasets/dataset_writer.py``, ``dataset_metadata.py``,
``compute_stats.py``, ``video_utils.py``); deliberate differences are listed on
:class:`LeRobotV3Writer`.
"""

from __future__ import annotations

import json
import os
import shutil
import tempfile
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

from .features import DEFAULT_FEATURES, ROBOT_TYPE

__all__ = ["LeRobotV3Writer", "letterbox", "CODEBASE_VERSION"]

CODEBASE_VERSION = "v3.0"
CHUNKS_SIZE = 1000
DATA_FILES_SIZE_IN_MB = 100
VIDEO_FILES_SIZE_IN_MB = 200
DATA_PATH = "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet"
VIDEO_PATH = "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4"
EPISODES_PATH = "meta/episodes/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet"
INFO_PATH = "meta/info.json"
STATS_PATH = "meta/stats.json"
TASKS_PATH = "meta/tasks.parquet"
QUANTILES = (0.01, 0.10, 0.50, 0.90, 0.99)
QUANTILE_KEYS = tuple(f"q{int(q * 100):02d}" for q in QUANTILES)


# ----------------------------------------------------------------------------- images
def letterbox(img: np.ndarray, size: tuple[int, int]) -> np.ndarray:
    """Aspect-preserving resize onto a black ``size`` = (width, height) canvas.

    Same geometry as Anvil ``mcap_converter/utils/image_utils.py::resize_image`` (scale =
    min ratio, ``int()`` sizes, centred with ``//``). Uses ``cv2.INTER_LINEAR`` when OpenCV is
    installed (bit-exact); otherwise a numpy port of it (half-pixel bilinear, may differ by 1 LSB).
    Same-size frames are returned unchanged.
    """
    tw, th = size
    sh, sw = img.shape[:2]
    if (sw, sh) == (tw, th):
        return img
    scale = min(tw / sw, th / sh)
    nw, nh = int(sw * scale), int(sh * scale)
    try:
        import cv2

        resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    except ImportError:
        resized = _resize_bilinear(img, nw, nh)
    canvas = np.zeros((th, tw, *img.shape[2:]), dtype=img.dtype)
    ox, oy = (tw - nw) // 2, (th - nh) // 2
    canvas[oy : oy + nh, ox : ox + nw] = resized
    return canvas


def _resize_bilinear(img: np.ndarray, nw: int, nh: int) -> np.ndarray:
    sh, sw = img.shape[:2]

    def axis(n_out: int, n_in: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        x = np.clip((np.arange(n_out) + 0.5) * (n_in / n_out) - 0.5, 0, n_in - 1)
        i0 = np.floor(x).astype(np.intp)
        return i0, np.minimum(i0 + 1, n_in - 1), x - i0

    y0, y1, ay = axis(nh, sh)
    x0, x1, ax = axis(nw, sw)
    f = img.astype(np.float32)
    ay = ay[:, None, None] if img.ndim == 3 else ay[:, None]
    ax = ax[None, :, None] if img.ndim == 3 else ax[None, :]
    top = f[y0][:, x0] * (1 - ax) + f[y0][:, x1] * ax
    bot = f[y1][:, x0] * (1 - ax) + f[y1][:, x1] * ax
    out = top * (1 - ay) + bot * ay
    return np.clip(np.rint(out), 0, 255).astype(img.dtype) if img.dtype == np.uint8 else out.astype(img.dtype)


def _stats_downsample_factor(width: int, height: int) -> int:
    """lerobot ``compute_stats.auto_downsample_height_width`` stride (1 = none)."""
    if max(width, height) < 300:
        return 1
    return int(width / 150) if width > height else int(height / 150)


# ----------------------------------------------------------------------------- stats (lerobot 0.5.1 port)
def _running_quantile_stats(batch: np.ndarray, num_bins: int = 5000) -> dict[str, np.ndarray]:
    """``RunningQuantileStats().update(batch); get_statistics()`` (single batch), dtype-exact."""
    batch = batch.reshape(-1, batch.shape[-1])
    count, dims = batch.shape
    mean = np.mean(batch, axis=0)
    mean_sq = np.mean(batch**2, axis=0)  # uint8 images wrap here exactly like lerobot
    vmin, vmax = np.min(batch, axis=0), np.max(batch, axis=0)
    edges = [np.linspace(vmin[i] - 1e-10, vmax[i] + 1e-10, num_bins + 1) for i in range(dims)]
    hists = [np.histogram(batch[:, i], bins=edges[i])[0].astype(np.float64) for i in range(dims)]
    stats = {
        "min": vmin.copy(),
        "max": vmax.copy(),
        "mean": mean.copy(),
        "std": np.sqrt(np.maximum(0, mean_sq - mean**2)),
        "count": np.array([count]),
    }
    for q, key in zip(QUANTILES, QUANTILE_KEYS, strict=True):
        stats[key] = np.array([_hist_quantile(h, e, q * count) for h, e in zip(hists, edges, strict=True)])
    return stats


def _hist_quantile(hist: np.ndarray, edges: np.ndarray, target: float) -> float:
    cumsum = np.cumsum(hist)
    idx = np.searchsorted(cumsum, target)
    if idx == 0:
        return edges[0]
    if idx >= len(cumsum):
        return edges[-1]
    before = cumsum[idx - 1]
    inbin = cumsum[idx] - before
    if inbin == 0:
        return edges[idx]
    return edges[idx] + (target - before) / inbin * (edges[idx + 1] - edges[idx])


def _feature_stats(array: np.ndarray, image: bool) -> dict[str, np.ndarray]:
    """lerobot ``get_feature_stats`` for axis (0,2,3)+keepdims (images) or axis 0 (vectors)."""
    if image:
        b, c = array.shape[:2]
        reshaped, n = array.transpose(0, 2, 3, 1).reshape(-1, c), b
    else:
        reshaped, n = (array.reshape(-1, 1) if array.ndim == 1 else array), array.shape[0]
    if reshaped.shape[0] < 2:
        s = {"min": np.min(reshaped, axis=0), "max": np.max(reshaped, axis=0), "mean": np.mean(reshaped, axis=0),
             "std": np.std(reshaped, axis=0), "count": np.array([n])}
        for k in QUANTILE_KEYS:
            s[k] = s["mean"].copy()
    else:
        s = _running_quantile_stats(reshaped)
        s["count"] = np.array([n])
    for k, v in s.items():
        if k == "count":
            continue
        if image and v.ndim == 1:
            s[k] = np.squeeze(v.reshape(1, -1, 1, 1) / 255.0, axis=0)
        elif not image and array.ndim == 1 and v.ndim > 0:
            s[k] = v.reshape(1)
    return s


def _aggregate_stats(stats_list: list[dict[str, dict[str, np.ndarray]]]) -> dict[str, dict[str, np.ndarray]]:
    """lerobot ``aggregate_stats`` (count-weighted means/variances/quantiles)."""
    out: dict[str, dict[str, np.ndarray]] = {}
    keys = list(dict.fromkeys(k for s in stats_list for k in s))
    for key in keys:
        fl = [s[key] for s in stats_list if key in s]
        means = np.stack([s["mean"] for s in fl])
        variances = np.stack([s["std"] ** 2 for s in fl])
        counts = np.stack([s["count"] for s in fl])
        total = counts.sum(axis=0)
        while counts.ndim < means.ndim:
            counts = np.expand_dims(counts, axis=-1)
        mean = (means * counts).sum(axis=0) / total
        var = ((variances + (means - mean) ** 2) * counts).sum(axis=0) / total
        agg = {
            "min": np.min(np.stack([s["min"] for s in fl]), axis=0),
            "max": np.max(np.stack([s["max"] for s in fl]), axis=0),
            "mean": mean,
            "std": np.sqrt(var),
            "count": total,
        }
        for q in [k for k in fl[0] if k.startswith("q") and k[1:].isdigit()]:
            if all(q in s for s in fl):
                agg[q] = (np.stack([s[q] for s in fl]) * counts).sum(axis=0) / total
        out[key] = agg
    return out


# ----------------------------------------------------------------------------- video (PyAV)
def _codec_options(vcodec: str, g: int = 2, crf: int = 30) -> dict[str, str]:
    """lerobot ``_get_codec_options`` defaults for software encoders (g=2, crf=30), plus no B-frames for x264/x265.

    Episodes are appended to one video file per chunk. With B-frames a file's decode times start one frame before
    its presentation times, except in a 1-frame file; mixing the two put the next episode on the same time as the
    last frame (a repeated frame, or a refused mux). Without B-frames decode time equals presentation time in every
    file, so every append lands exactly one frame after the last."""
    opts = {"g": str(g), "crf": str(crf)}
    if vcodec in ("h264", "libx264", "hevc", "libx265"):
        opts["bf"] = "0"
    if vcodec == "libsvtav1":
        opts["preset"] = "12"
    return opts


def _video_info(path: Path) -> dict[str, Any]:
    """lerobot ``get_video_info`` (video + audio presence)."""
    import av

    with av.open(str(path), "r") as f:
        s = f.streams.video[0]
        info = {
            "video.height": s.height,
            "video.width": s.width,
            "video.codec": s.codec.canonical_name,
            "video.pix_fmt": s.pix_fmt,
            "video.is_depth_map": False,
            "video.fps": s.base_rate.numerator // s.base_rate.denominator,
            "video.channels": 3,
            "has_audio": len(f.streams.audio) > 0,
        }
    return info


def _video_duration(path: Path) -> float:
    """lerobot ``get_video_duration_in_s``."""
    import av

    with av.open(str(path)) as c:
        s = c.streams.video[0]
        if s.duration is not None:
            return float(s.duration * s.time_base)
        return float(c.duration / av.time_base)


def _concatenate_videos(inputs: list[Path], output: Path) -> None:
    """lerobot ``concatenate_video_files``: ffconcat demux + stream-copy remux, faststart."""
    import av

    with tempfile.NamedTemporaryFile("w", suffix=".ffconcat", delete=False) as lst:
        lst.write("ffconcat version 1.0\n")
        for p in inputs:
            lst.write(f"file '{Path(p).resolve()}'\n")
        list_path = lst.name
    with tempfile.NamedTemporaryFile(suffix=".mp4", delete=False, dir=output.parent) as tmp:
        tmp_path = tmp.name
    src = av.open(list_path, mode="r", format="concat", options={"safe": "0"})
    dst = av.open(tmp_path, mode="w", options={"movflags": "faststart"})
    try:
        smap = {}
        for st in src.streams:
            if st.type in ("video", "audio", "subtitle"):
                smap[st.index] = dst.add_stream_from_template(template=st, opaque=True)
                smap[st.index].time_base = st.time_base
        last_dts: dict[int, int] = {}
        for pkt in src.demux():
            i = pkt.stream.index
            if i not in smap or pkt.dts is None:
                continue
            # A file whose first DTS equals its first PTS (a 1-frame episode: no B-frame delay) ends one tick later
            # in decode time than the concat offset assumes, so the next file's first DTS can repeat the previous
            # one and the muxer refuses it (EINVAL). Nudge such a DTS forward by one tick, as ffmpeg does; PTS (the
            # frame times the episode index points at) never change.
            if i in last_dts and pkt.dts <= last_dts[i]:
                pkt.dts = last_dts[i] + 1
                if pkt.pts is not None and pkt.pts < pkt.dts:
                    pkt.pts = pkt.dts
            last_dts[i] = pkt.dts
            pkt.stream = smap[i]
            dst.mux(pkt)
    finally:
        src.close()
        dst.close()
        os.unlink(list_path)
    shutil.move(tmp_path, output)


class _EpisodeVideo:
    """One camera of the episode being recorded: streaming encoder + stats samples on disk."""

    def __init__(self, path: Path, width: int, height: int, fps: int, vcodec: str):
        import av

        self.path = path
        self.size = (width, height)
        self._c = av.open(str(path), "w")
        self._s = self._c.add_stream(vcodec, fps, options=_codec_options(vcodec))
        self._s.pix_fmt = "yuv420p"
        self._s.width, self._s.height = width, height
        self._step = _stats_downsample_factor(width, height)
        self._samples_path = path.with_suffix(".stats.u8")
        self._samples = open(self._samples_path, "wb")
        self.frames = 0
        self._fps = int(fps)

    def _mux(self, pkt) -> None:
        # Every packet lasts one frame. Encoders leave the duration at 0, so a 1-frame episode file had no length:
        # the ffconcat demuxer then started the NEXT episode at the same time as that frame (EINVAL on mux, or a
        # repeated frame at the episode boundary). With durations, every file is exactly frames / fps long.
        if not pkt.duration and pkt.time_base:
            pkt.duration = max(1, round(1 / (self._fps * pkt.time_base)))
        self._c.mux(pkt)

    def add(self, rgb: np.ndarray) -> None:
        import av

        for pkt in self._s.encode(av.VideoFrame.from_ndarray(np.ascontiguousarray(rgb), format="rgb24")):
            self._mux(pkt)
        self._samples.write(np.ascontiguousarray(rgb[:: self._step, :: self._step]).tobytes())
        self.frames += 1

    def finish(self) -> np.ndarray:
        """Flush the encoder; return the frames lerobot's ``sample_images`` would load, (k, 3, h, w)."""
        for pkt in self._s.encode():
            self._mux(pkt)
        self._c.close()
        self._samples.close()
        w, h = self.size
        s = self._step
        hh, ww = len(range(0, h, s)), len(range(0, w, s))
        allf = np.memmap(self._samples_path, dtype=np.uint8, mode="r", shape=(self.frames, hh, ww, 3))
        idx = _sample_indices(self.frames)
        out = np.ascontiguousarray(allf[idx].transpose(0, 3, 1, 2))
        del allf
        self._samples_path.unlink()
        return out

    def abort(self) -> None:
        try:
            self._c.close()
        except Exception:  # noqa: BLE001
            pass
        self._samples.close()


def _sample_indices(n: int) -> list[int]:
    """lerobot ``compute_stats.sample_indices`` / ``estimate_num_samples``."""
    lo = n if n < 100 else 100
    k = max(lo, min(int(n**0.75), 10_000))
    return np.round(np.linspace(0, n - 1, k)).astype(int).tolist()


# ----------------------------------------------------------------------------- parquet helpers
def _hf_feature(ft: dict[str, Any]) -> dict[str, Any]:
    shape = list(ft["shape"])
    if shape == [1]:
        return {"dtype": ft["dtype"], "_type": "Value"}
    if len(shape) == 1:
        return {"feature": {"dtype": ft["dtype"], "_type": "Value"}, "length": shape[0], "_type": "List"}
    raise ValueError(f"unsupported feature shape {shape} (only 1-D vectors and videos)")


def _arrow_type(ft: dict[str, Any]) -> pa.DataType:
    t = {"float32": pa.float32(), "float64": pa.float64(), "int64": pa.int64(), "int32": pa.int32(), "bool": pa.bool_()}[ft["dtype"]]
    shape = list(ft["shape"])
    return t if shape == [1] else pa.list_(t, shape[0])


def _tasks_table(tasks: list[str]) -> pa.Table:
    """``meta/tasks.parquet`` as lerobot 0.5.1 writes it: ``pandas.DataFrame({"task_index": ...},
    index=Index(tasks, name="task")).to_parquet()`` (pandas 3.1 metadata, so ``read_parquet``
    restores the ``task`` index)."""
    meta = {
        "index_columns": ["task"],
        "column_indexes": [{"name": None, "field_name": None, "pandas_type": "unicode", "numpy_type": "str", "metadata": {"encoding": "UTF-8"}}],
        "columns": [
            {"name": "task_index", "field_name": "task_index", "pandas_type": "int64", "numpy_type": "int64", "metadata": None},
            {"name": "task", "field_name": "task", "pandas_type": "object", "numpy_type": "str", "metadata": None},
        ],
        "attributes": {},
        "creator": {"library": "pyarrow", "version": pa.__version__},
        "pandas_version": "3.1.1",
    }
    schema = pa.schema([("task_index", pa.int64()), ("task", pa.large_string())], metadata={b"pandas": json.dumps(meta).encode()})
    return pa.table({"task_index": pa.array(range(len(tasks)), pa.int64()), "task": pa.array(tasks, pa.large_string())}, schema=schema)


def _append_parquet(path: Path, table: pa.Table) -> None:
    """Write ``table`` as new row group(s) after the existing ones (atomic rewrite)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    if path.exists():
        old = pq.ParquetFile(path)
        schema = old.schema_arrow
        with pq.ParquetWriter(tmp, schema=schema, compression="snappy", use_dictionary=True) as w:
            for i in range(old.num_row_groups):
                w.write_table(old.read_row_group(i))
            w.write_table(table.cast(schema))
        old.close()
    else:
        with pq.ParquetWriter(tmp, schema=table.schema, compression="snappy", use_dictionary=True) as w:
            w.write_table(table)
    os.replace(tmp, path)


def _write_json(obj: Any, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "w") as f:
        json.dump(obj, f, indent=4, ensure_ascii=False)
    os.replace(tmp, path)


def _next_file(chunk: int, file: int, chunks_size: int) -> tuple[int, int]:
    return (chunk + 1, 0) if file == chunks_size - 1 else (chunk, file + 1)


def _strip_info(features: dict[str, Any]) -> dict[str, Any]:
    return {k: {kk: (list(vv) if kk == "shape" else vv) for kk, vv in v.items() if kk != "info"} for k, v in features.items()}


# ----------------------------------------------------------------------------- writer
class LeRobotV3Writer:
    """Write (or append to) a LeRobotDataset v3.0 at ``root``.

    ``features`` as from :func:`~openyam_bench.record.features.lerobot_features` (lerobot's
    default features are appended if missing). Re-opening an existing ``root`` appends
    episodes; its fps/features must match.

    Differences from lerobot 0.5.1, all invisible to readers:

    - frames are encoded to MP4 while the episode is recorded (no temporary PNGs); image
      stats are taken from the same letterboxed frames lerobot would have written as PNG;
    - every ``save_episode`` leaves the dataset complete on disk (parquet files are rewritten
      with one row group per episode instead of kept open until ``finalize``), and a dataset
      re-opened later keeps filling the same data/video/episodes files up to the size caps,
      exactly like a single-pass ``mcap-convert`` (lerobot's ``resume`` starts new files).
    """

    def __init__(
        self,
        root: str | os.PathLike,
        repo_id: str,
        fps: int,
        features: dict[str, dict[str, Any]],
        robot_type: str = ROBOT_TYPE,
        vcodec: str = "h264",
    ):
        self.root = Path(root)
        self.repo_id = repo_id
        self.vcodec = vcodec
        if int(fps) != fps:
            raise ValueError(f"LeRobot fps must be an integer, got {fps}")
        feats = _strip_info({**features, **DEFAULT_FEATURES})
        info_path = self.root / INFO_PATH
        if info_path.exists():
            self.info = json.loads(info_path.read_text())
            if self.info["fps"] != int(fps):
                raise ValueError(f"{self.root}: dataset fps {self.info['fps']} != {fps}")
            if _strip_info(self.info["features"]) != feats:
                raise ValueError(f"{self.root}: features differ from the existing dataset")
            self.stats = self._load_stats()
            self.tasks = pq.read_table(self.root / TASKS_PATH).column("task").to_pylist() if (self.root / TASKS_PATH).exists() else []
            self._last = self._last_episode()
        else:
            self.root.mkdir(parents=True, exist_ok=True)
            self.info = {
                "codebase_version": CODEBASE_VERSION,
                "robot_type": robot_type,
                "total_episodes": 0,
                "total_frames": 0,
                "total_tasks": 0,
                "chunks_size": CHUNKS_SIZE,
                "data_files_size_in_mb": DATA_FILES_SIZE_IN_MB,
                "video_files_size_in_mb": VIDEO_FILES_SIZE_IN_MB,
                "fps": int(fps),
                "splits": {},
                "data_path": DATA_PATH,
                "video_path": VIDEO_PATH,
                "features": feats,
            }
            _write_json(self.info, info_path)
            self.stats = None
            self.tasks = []
            self._last = None
        self.fps = int(fps)
        self.features: dict[str, dict[str, Any]] = self.info["features"]
        self.video_keys = [k for k, v in self.features.items() if v["dtype"] == "video"]
        self._vector_keys = [k for k, v in self.features.items() if v["dtype"] != "video" and k not in DEFAULT_FEATURES]
        self._reset_buffer()

    # ------------------------------------------------------------------ public API
    @property
    def total_episodes(self) -> int:
        return int(self.info["total_episodes"])

    @property
    def num_frames(self) -> int:
        """Frames in the episode being recorded."""
        return len(self._tasks)

    def add_frame(self, frame: dict[str, Any], task: str) -> None:
        """Add one frame: every non-default feature (images HxWx3 uint8, any size: letterboxed)."""
        missing = (set(self.video_keys) | set(self._vector_keys)) - set(frame)
        extra = set(frame) - set(self.video_keys) - set(self._vector_keys)
        if missing or extra:
            raise ValueError(f"frame keys mismatch: missing {sorted(missing)}, extra {sorted(extra)}")
        for key in self._vector_keys:
            ft = self.features[key]
            v = np.asarray(frame[key], dtype=ft["dtype"]).reshape(ft["shape"])
            self._vectors[key].append(v if ft["shape"] != [1] else v[0])
        for key in self.video_keys:
            _, h, w = self.features[key]["shape"]
            img = np.asarray(frame[key])
            if img.ndim != 3 or img.dtype != np.uint8:
                raise ValueError(f"{key}: expected an HxWx3 uint8 image, got {img.shape} {img.dtype}")
            if img.shape[0] == 3 and img.shape[2] != 3:
                img = img.transpose(1, 2, 0)
            if key not in self._videos:
                if self._tmpdir is None:
                    self._tmpdir = Path(tempfile.mkdtemp(dir=self.root))
                path = self._tmpdir / f"{key}_{self.total_episodes:03d}.mp4"
                self._videos[key] = _EpisodeVideo(path, w, h, self.fps, self.vcodec)
            self._videos[key].add(letterbox(img, (w, h)))
        self._tasks.append(task)

    def save_episode(self) -> dict[str, Any]:
        """Write the buffered episode; returns its index, length and file paths."""
        n = self.num_frames
        if n == 0:
            raise ValueError("no frames to save")
        ep = self.total_episodes
        tasks = list(self._tasks)
        ep_tasks = list(set(tasks))
        new = [t for t in ep_tasks if t not in self.tasks]
        if new:
            self.tasks += new
            pq.write_table(_tasks_table(self.tasks), self.root / TASKS_PATH)
        start = int(self.info["total_frames"])
        cols: dict[str, np.ndarray] = {}
        for key in self.features:
            if key in self._vectors:
                cols[key] = np.stack(self._vectors[key])
            elif key == "timestamp":
                cols[key] = np.stack([i / self.fps for i in range(n)])
            elif key == "frame_index":
                cols[key] = np.stack(list(range(n)))
            elif key == "episode_index":
                cols[key] = np.full((n,), ep)
            elif key == "index":
                cols[key] = np.arange(start, start + n)
            elif key == "task_index":
                cols[key] = np.array([self.tasks.index(t) for t in tasks])
        ep_stats: dict[str, dict[str, np.ndarray]] = {}
        samples = {k: v.finish() for k, v in self._videos.items()}
        for key, ft in self.features.items():
            ep_stats[key] = _feature_stats(samples[key], image=True) if ft["dtype"] == "video" else _feature_stats(cols[key], image=False)

        meta: dict[str, Any] = {"episode_index": ep, "tasks": ep_tasks, "length": n}
        meta.update(self._save_data(cols, n, start))
        paths = [str(self.root / DATA_PATH.format(chunk_index=meta["data/chunk_index"], file_index=meta["data/file_index"]))]
        for key in self.video_keys:
            vm = self._save_video(key, ep)
            meta.update(vm)
            paths.append(str(self.root / VIDEO_PATH.format(video_key=key, chunk_index=vm[f"videos/{key}/chunk_index"], file_index=vm[f"videos/{key}/file_index"])))
        for key, st in ep_stats.items():
            for sk, sv in st.items():
                meta[f"stats/{key}/{sk}"] = sv
        meta.update(self._episodes_file(n))
        self._write_episode_meta(meta)
        paths.append(str(self.root / EPISODES_PATH.format(chunk_index=meta["meta/episodes/chunk_index"], file_index=meta["meta/episodes/file_index"])))

        self.info["total_episodes"] = ep + 1
        self.info["total_frames"] = start + n
        self.info["total_tasks"] = len(self.tasks)
        self.info["splits"] = {"train": f"0:{ep + 1}"}
        _write_json(self.info, self.root / INFO_PATH)
        self.stats = _aggregate_stats([self.stats, ep_stats]) if self.stats is not None else ep_stats
        _write_json({k: {sk: sv.tolist() for sk, sv in v.items()} for k, v in self.stats.items()}, self.root / STATS_PATH)
        self._last = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in meta.items() if not k.startswith("stats/")}
        self._discard_tmp()
        self._reset_buffer()
        return {"episode_index": ep, "length": n, "dataset_from_index": start, "dataset_to_index": start + n, "paths": paths}

    def discard_episode(self) -> None:
        """Drop the frames buffered since the last save."""
        for v in self._videos.values():
            v.abort()
        self._discard_tmp()
        self._reset_buffer()

    def close(self) -> None:
        """Discard any unsaved frames (saved episodes are already complete on disk)."""
        self.discard_episode()

    # ------------------------------------------------------------------ internals
    def _reset_buffer(self) -> None:
        self._vectors: dict[str, list[np.ndarray]] = {k: [] for k in self._vector_keys}
        self._tasks: list[str] = []
        self._videos: dict[str, _EpisodeVideo] = {}
        self._tmpdir: Path | None = None

    def _discard_tmp(self) -> None:
        if self._tmpdir is not None:
            shutil.rmtree(self._tmpdir, ignore_errors=True)
            self._tmpdir = None

    def _load_stats(self) -> dict[str, dict[str, np.ndarray]] | None:
        """Stats from disk. After one episode they are restored to the dtypes lerobot keeps in
        memory (e.g. float32 means of float32 features), so the next aggregation is bit-identical
        to a single-pass write (lerobot's own ``resume`` loads float64 and drifts by ~1e-9)."""
        p = self.root / STATS_PATH
        if not p.exists():
            return None
        stats = {k: {sk: np.array(sv) for sk, sv in v.items()} for k, v in json.loads(p.read_text()).items()}
        if self.info["total_episodes"] == 1:
            for key, st in stats.items():
                ft = self.info["features"][key]
                if ft["dtype"] == "video":
                    probe = _feature_stats(np.zeros((2, 3, 2, 2), np.uint8), image=True)
                else:
                    shape = (2,) if list(ft["shape"]) == [1] else (2, *ft["shape"])
                    dtype = "float64" if key == "timestamp" else ft["dtype"]  # lerobot stacks python floats
                    probe = _feature_stats(np.zeros(shape, dtype), image=False)
                for sk in st:
                    st[sk] = st[sk].astype(probe[sk].dtype)
        return stats

    def _last_episode(self) -> dict[str, Any] | None:
        files = sorted((self.root / "meta/episodes").glob("chunk-*/file-*.parquet"))
        if not files:
            return None
        pf = pq.ParquetFile(files[-1])
        cols = [c for c in pf.schema_arrow.names if not c.startswith("stats/")]
        rows = pf.read(columns=cols).to_pylist()
        return rows[-1] if rows else None

    def _save_data(self, cols: dict[str, np.ndarray], n: int, start: int) -> dict[str, Any]:
        hf = {k: v for k, v in self.features.items() if v["dtype"] != "video"}
        arrays = []
        for key, ft in hf.items():
            t = _arrow_type(ft)
            a = cols[key]
            if pa.types.is_fixed_size_list(t):
                arrays.append(pa.FixedSizeListArray.from_arrays(pa.array(a.reshape(-1).astype(ft["dtype"])), t.list_size))
            else:
                arrays.append(pa.array(a.astype(ft["dtype"]), t))
        hf_meta = {"info": {"features": {k: _hf_feature(v) for k, v in hf.items()}}, "fingerprint": os.urandom(8).hex()}
        schema = pa.schema([pa.field(k, a.type) for k, a in zip(hf, arrays, strict=True)], metadata={b"huggingface": json.dumps(hf_meta).encode()})
        table = pa.Table.from_arrays(arrays, schema=schema)
        chunk, file = 0, 0
        if self._last is not None:
            chunk, file = int(self._last["data/chunk_index"]), int(self._last["data/file_index"])
            path = self.root / DATA_PATH.format(chunk_index=chunk, file_index=file)
            size_mb = path.stat().st_size / 1024**2 if path.exists() else 0.0
            in_file = pq.ParquetFile(path).metadata.num_rows if path.exists() else 0
            per_frame = size_mb / in_file if in_file else 0.0
            if size_mb + per_frame * n >= self.info["data_files_size_in_mb"]:
                chunk, file = _next_file(chunk, file, self.info["chunks_size"])
        _append_parquet(self.root / DATA_PATH.format(chunk_index=chunk, file_index=file), table)
        return {"data/chunk_index": chunk, "data/file_index": file, "dataset_from_index": start, "dataset_to_index": start + n}

    def _save_video(self, key: str, ep: int) -> dict[str, Any]:
        tmp = self._videos[key].path
        ep_mb = tmp.stat().st_size / 1024**2
        ep_dur = _video_duration(tmp)
        last = self._last
        if last is None or f"videos/{key}/chunk_index" not in last:
            chunk, file, t0 = 0, 0, 0.0
            dst = self.root / VIDEO_PATH.format(video_key=key, chunk_index=chunk, file_index=file)
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.move(str(tmp), str(dst))
        else:
            chunk, file = int(last[f"videos/{key}/chunk_index"]), int(last[f"videos/{key}/file_index"])
            dst = self.root / VIDEO_PATH.format(video_key=key, chunk_index=chunk, file_index=file)
            t0 = float(last[f"videos/{key}/to_timestamp"])
            if dst.stat().st_size / 1024**2 + ep_mb >= self.info["video_files_size_in_mb"]:
                chunk, file = _next_file(chunk, file, self.info["chunks_size"])
                dst = self.root / VIDEO_PATH.format(video_key=key, chunk_index=chunk, file_index=file)
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.move(str(tmp), str(dst))
                t0 = 0.0
            else:
                _concatenate_videos([dst, tmp], dst)
        if ep == 0 and not self.features[key].get("info"):
            self.features[key]["info"] = _video_info(dst)
        return {
            f"videos/{key}/chunk_index": chunk,
            f"videos/{key}/file_index": file,
            f"videos/{key}/from_timestamp": t0,
            f"videos/{key}/to_timestamp": t0 + ep_dur,
        }

    def _episodes_file(self, n: int) -> dict[str, int]:
        chunk, file = 0, 0
        if self._last is not None:
            chunk, file = int(self._last["meta/episodes/chunk_index"]), int(self._last["meta/episodes/file_index"])
            p = self.root / EPISODES_PATH.format(chunk_index=chunk, file_index=file)
            if p.exists() and p.stat().st_size / 1024**2 >= self.info["data_files_size_in_mb"]:
                chunk, file = _next_file(chunk, file, self.info["chunks_size"])
        return {"meta/episodes/chunk_index": chunk, "meta/episodes/file_index": file}

    def _write_episode_meta(self, meta: dict[str, Any]) -> None:
        row = {k: [v.tolist() if isinstance(v, np.ndarray) else v] for k, v in meta.items()}
        path = self.root / EPISODES_PATH.format(chunk_index=meta["meta/episodes/chunk_index"], file_index=meta["meta/episodes/file_index"])
        _append_parquet(path, pa.Table.from_pydict(row))
