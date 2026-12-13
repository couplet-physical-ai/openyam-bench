"""Server-side episode recorder: LeRobot v3 (as ``mcap-convert`` makes it) and/or Anvil MCAP.

Runs inside the bench server as a :class:`~openyam_bench.server.core.Plugin`. Capture happens on
the control thread in :meth:`Recorder.on_tick`, timed by **backend time** (exact in fast and
paused sim modes); all encoding and file IO runs on one background writer thread, so the control
loop never waits for JPEG/H.264 encoding in realtime mode.

Per frame (every ``1/fps`` of backend time): ``observation.state`` = measured positions, ``action``
= the commanded targets of that control tick (``ArmCommand.q`` + ``gripper_q``, what the real
robot receives on ``/follower_x_forward_position_controller/commands``), both in Anvil's dataset
order (:meth:`BenchDescription.state_names`), plus one image per camera (rendered once).

MCAP (Devbox layout, see :mod:`.mcap_writer`): ``/joint_states``, both command topics and
``/ee_pose_{left,right}`` every control tick by default (the real ``/joint_states`` runs at the
500 Hz control rate) and always on frame ticks, cameras as JPEG ``CompressedImage`` at ``fps``.
Converting that session with ``mcap-convert`` reproduces the directly written LeRobot frames:
images and their joint/command samples share one timestamp, so the converter's nearest-neighbour
alignment picks exactly the same state and action.
"""

from __future__ import annotations

import io
import logging
import queue
import threading
import time
from concurrent.futures import Future, ThreadPoolExecutor
from pathlib import Path
from typing import Any

import numpy as np

from ..description import ARM_SIDES
from ..server.core import Plugin
from .features import ROBOT_TYPE, converter_config, joint_state_names, lerobot_features

__all__ = ["Recorder", "FORMATS"]

log = logging.getLogger("openyam_bench.record")

FORMATS = ("lerobot", "mcap", "both")


def _decode_jpeg(data: bytes) -> np.ndarray:
    from PIL import Image

    with Image.open(io.BytesIO(data)) as im:
        return np.asarray(im.convert("RGB"))


def _index7(arm, joint: str) -> int:
    """Index of ``joint`` in Anvil's command order ``[joint1..joint6, finger_joint1]``."""
    return len(arm.joint_names) if joint == arm.gripper.joint else arm.joint_names.index(joint)


class Recorder(Plugin):
    """Record episodes on the server.

    ``ros_hz``: rate of ``/joint_states``, commands and EE poses in MCAP (``None`` = every
    control tick, like the real 500 Hz stack); ``ee_pose``: also write ``/ee_pose_{left,right}``;
    ``jpeg_quality``: MCAP camera JPEG quality; ``jpeg_frames``: pass LeRobot images through the
    same JPEG encode/decode as the camera topics (the real cameras stream MJPEG, and this is what
    ``mcap-convert`` decodes), so direct datasets match converted ones pixel for pixel;
    ``extras``: add sim-only ``observation.velocity`` and ``observation.effort`` to LeRobot
    datasets; ``max_backlog``: frames the writer may lag behind before fast/paused sims wait for
    it (realtime never waits).
    """

    def __init__(self, *, ros_hz: float | None = None, ee_pose: bool = True, jpeg_quality: int = 90,
                 jpeg_frames: bool = False, extras: bool = False, max_backlog: int = 64):
        self.ros_hz = ros_hz
        self.ee_pose = ee_pose
        self.jpeg_quality = jpeg_quality
        self.jpeg_frames = jpeg_frames
        self.extras = extras
        self.max_backlog = max_backlog
        self.server: Any = None
        self._q: "queue.SimpleQueue[tuple | None]" = queue.SimpleQueue()
        self._thread: threading.Thread | None = None
        self._pool: ThreadPoolExecutor | None = None
        self._backlog = 0
        self._cv = threading.Condition()
        self._ep: dict[str, Any] | None = None  # active episode (control thread)
        self._saving: Future | None = None

    # ------------------------------------------------------------------ plugin hooks
    def start(self, server) -> None:
        self.server = server

    def close(self) -> None:
        if self._ep is not None:
            self.end(save=False)
        if self._thread is not None:
            self._q.put(None)
            self._thread.join(timeout=60)
            self._thread = None
        if self._pool is not None:
            self._pool.shutdown(wait=False)

    # ------------------------------------------------------------------ control-thread API
    def begin(self, root: str, task: str = "", fps: float | None = None, repo_id: str = "local/openyam_bench",
              cameras: list[str] | None = None, format: str = "lerobot", session: str = "session",
              mcap_root: str | None = None) -> dict[str, Any]:
        """Start an episode (call on the control thread, e.g. via ``server.call``).

        ``format``: ``"lerobot"`` (dataset at ``root``, appended), ``"mcap"`` (Devbox session
        ``<mcap_root or root>/<session>/<NNNN>/``) or ``"both"`` (dataset at ``root``, session under
        ``mcap_root`` or ``<root>_mcap``). ``cameras``: names (default all; ``[]`` = none).
        """
        srv = self.server
        if self._ep is not None:
            raise RuntimeError("already recording")
        if self._saving is not None and not self._saving.done():
            raise RuntimeError("the previous episode is still being saved")
        if format not in FORMATS:
            raise ValueError(f"format must be one of {FORMATS}")
        desc = srv.desc
        fps_f = float(fps or desc.policy_hz)
        if fps_f != int(fps_f) or fps_f <= 0:
            raise ValueError(f"fps must be a positive integer (LeRobot), got {fps_f}")
        fps_i = int(fps_f)
        cams = list(desc.cameras) if cameras is None else list(cameras)
        unknown = [c for c in cams if c not in desc.cameras]
        if unknown:
            raise KeyError(f"unknown cameras {unknown}; have {list(desc.cameras)}")
        if cams:
            srv.backend.render()
            for c in cams:
                srv.backend.read_camera(c)  # fail now, not mid-episode
        self._ensure_thread()

        ep: dict[str, Any] = {"format": format, "task": task, "fps": fps_i, "cams": cams, "root": str(root),
                              "frames": 0, "t_first": None, "next_frame": 0.0, "next_ros": 0.0, "lerobot": None, "mcap": None}
        out: dict[str, Any] = {"root": str(root), "format": format, "fps": fps_i, "cameras": cams, "task": task}
        try:
            if format in ("lerobot", "both"):
                from .lerobot_v3 import LeRobotV3Writer

                feats = lerobot_features(desc, cams, fps=fps_i, extras=self.extras)
                w = LeRobotV3Writer(root, repo_id, fps_i, feats, robot_type=ROBOT_TYPE)
                cfg = Path(root) / "conversion_config.yaml"
                if not cfg.exists():
                    cfg.write_text(converter_config(desc, cams, extras=self.extras))
                ep["lerobot"] = w
                out["episode_index"] = w.total_episodes
            if format in ("mcap", "both"):
                from .mcap_writer import AnvilMcapWriter

                base = mcap_root or (root if format == "mcap" else f"{root}_mcap")
                m = AnvilMcapWriter(Path(base) / session)
                ep["mcap"] = m
                out["mcap"] = str(m.dir)
                out["mcap_episode"] = m.episode
                out.setdefault("episode_index", m.episode)
        except BaseException:
            if ep["mcap"] is not None:
                ep["mcap"].abort()
            raise
        # (side, index into [joint1..joint6, finger_joint1]) of every dataset / joint_states entry
        ep["layout"] = [(side, _index7(desc.arms[side], j)) for side, j in (n.split("_", 1) for n in desc.state_names())]
        ep["js_names"] = joint_state_names(desc)
        ep["js_layout"] = [(s, _index7(desc.arms[s], n[len(desc.arms[s].prefix):]))
                           for n in ep["js_names"] for s in ARM_SIDES if n.startswith(desc.arms[s].prefix)]
        ep["topics"] = {c: desc.cameras[c].topic for c in cams}
        self._ep = ep
        return out

    def end(self, save: bool = True) -> Future:
        """Stop capturing; the returned Future resolves once the episode is fully written."""
        ep, self._ep = self._ep, None
        if ep is None:
            raise RuntimeError("not recording")
        fut: Future = Future()
        self._saving = fut
        self._q.put(("end", ep, save, fut))
        return fut

    def status(self) -> dict[str, Any]:
        ep = self._ep
        if ep is None:
            return {"recording": False, "pending": self._backlog}
        t = 0.0 if ep["t_first"] is None else self.server.backend.now() - ep["t_first"]
        return {"recording": True, "format": ep["format"], "root": ep["root"], "frames": ep["frames"],
                "t": t, "fps": ep["fps"], "pending": self._backlog}

    def on_tick(self, server, state, commands) -> None:
        ep = self._ep
        if ep is None:
            return
        t = state.t
        dt = server.backend.dt
        if ep["t_first"] is None:
            ep["t_first"] = t
            ep["epoch_ns"] = time.time_ns()
        t_rel = t - ep["t_first"]
        # Frame k is due at k/fps (+ half a control tick for k > 0, so a tick-quantised stamp
        # never sits exactly on mcap-convert's float frame grid, where rounding drops frames).
        frame = t_rel >= ep["next_frame"]
        ros = ep["mcap"] is not None and (frame or self.ros_hz is None or t_rel >= ep["next_ros"])
        if not (frame or ros):
            return
        stamp = ep["epoch_ns"] + int(round(t_rel * 1e9))
        arms = {s: state.arm(s) for s in ARM_SIDES}
        pos = {s: arms[s].positions7 for s in ARM_SIDES}
        cmd = {s: np.append(commands[s].q, commands[s].gripper_q) for s in ARM_SIDES}
        vel = {s: np.append(arms[s].dq, arms[s].gripper.velocity) for s in ARM_SIDES}
        eff = {s: np.append(arms[s].tau, arms[s].gripper.effort) for s in ARM_SIDES}
        if ros:
            lay = ep["js_layout"]
            js = ([pos[s][i] for s, i in lay], [vel[s][i] for s, i in lay], [eff[s][i] for s, i in lay])
            ee = {s: (arms[s].tcp.to_list(), arms[s].gripper.position) for s in ARM_SIDES} if self.ee_pose else {}
            self._put(("ros", ep, stamp, js, {s: cmd[s].tolist() for s in ARM_SIDES}, ee), frame=False)
            if self.ros_hz and t_rel >= ep["next_ros"]:
                ep["next_ros"] = max(ep["next_ros"] + 1.0 / self.ros_hz, t_rel)
        if frame:
            images = {}
            if ep["cams"]:
                server.backend.render()
                images = {c: np.array(server.backend.read_camera(c).rgb, dtype=np.uint8, copy=True) for c in ep["cams"]}
            lay = ep["layout"]
            vec = {"observation.state": np.array([pos[s][i] for s, i in lay], np.float32),
                   "action": np.array([cmd[s][i] for s, i in lay], np.float32)}
            if self.extras:
                vec["observation.velocity"] = np.array([vel[s][i] for s, i in lay], np.float32)
                vec["observation.effort"] = np.array([eff[s][i] for s, i in lay], np.float32)
            ep["frames"] += 1
            ep["next_frame"] = ep["frames"] / ep["fps"] + 0.5 * dt
            self._put(("frame", ep, stamp, vec, images), frame=True)

    # ------------------------------------------------------------------ writer thread
    def _ensure_thread(self) -> None:
        if self._thread is None:
            self._pool = ThreadPoolExecutor(max_workers=4, thread_name_prefix="openyam-jpeg")
            self._thread = threading.Thread(target=self._run, daemon=True, name="openyam-recorder")
            self._thread.start()

    def _put(self, item: tuple, frame: bool) -> None:
        if frame:
            with self._cv:
                self._backlog += 1
                if self.server.clock.mode != "realtime":
                    self._cv.wait_for(lambda: self._backlog <= self.max_backlog, timeout=60)
        self._q.put(item)

    def _run(self) -> None:
        while True:
            item = self._q.get()
            if item is None:
                return
            kind, ep = item[0], item[1]
            try:
                if kind == "end":
                    self._finish(ep, item[2], item[3])
                elif "error" not in ep:
                    (self._write_frame if kind == "frame" else self._write_ros)(ep, *item[2:])
            except Exception as e:  # noqa: BLE001
                log.exception("recorder %s failed", kind)
                ep.setdefault("error", e)
            finally:
                if kind == "frame":
                    with self._cv:
                        self._backlog -= 1
                        self._cv.notify_all()

    def _write_ros(self, ep: dict, stamp: int, js: tuple, cmd: dict, ee: dict) -> None:
        m = ep["mcap"]
        m.write_joint_states(stamp, ep["js_names"], *js)
        for s in ARM_SIDES:
            m.write_command(s, stamp, cmd[s])
        for s, (pose, grip) in ee.items():
            m.write_ee_pose(s, stamp, pose, grip)

    def _write_frame(self, ep: dict, stamp: int, vec: dict, images: dict) -> None:
        if images and (ep["mcap"] is not None or self.jpeg_frames):
            jpegs = {c: f.result() for c, f in [(c, self._pool.submit(self._jpeg, img)) for c, img in images.items()]}
            if ep["mcap"] is not None:
                for c, data in jpegs.items():
                    ep["mcap"].write_image(ep["topics"][c], stamp, data)
            if self.jpeg_frames:
                images = {c: f.result() for c, f in [(c, self._pool.submit(_decode_jpeg, d)) for c, d in jpegs.items()]}
        if ep["lerobot"] is not None:
            frame = dict(vec)
            frame.update({f"observation.images.{c}": img for c, img in images.items()})
            ep["lerobot"].add_frame(frame, ep["task"])

    def _jpeg(self, rgb: np.ndarray) -> bytes:
        from PIL import Image

        buf = io.BytesIO()
        Image.fromarray(rgb).save(buf, format="JPEG", quality=self.jpeg_quality)
        return buf.getvalue()

    def _finish(self, ep: dict, save: bool, fut: Future) -> None:
        w, m = ep["lerobot"], ep["mcap"]
        try:
            if not save or "error" in ep:
                if w is not None:
                    w.discard_episode()
                if m is not None:
                    m.abort()
                if "error" in ep:
                    raise RuntimeError(f"recording failed: {ep['error']!r}") from ep["error"]
                fut.set_result({"saved": False, "root": ep["root"], "frames": ep["frames"]})
                return
            if ep["frames"] == 0:
                raise ValueError("no frames recorded")
            res: dict[str, Any] = {"saved": True, "root": ep["root"], "format": ep["format"], "frames": ep["frames"],
                                   "duration": ep["frames"] / ep["fps"], "paths": []}
            if m is not None:
                res["mcap"] = m.close()
                res["mcap_episode"] = res["episode_index"] = m.episode
                res["paths"] += [str(m.path), str(m.dir / "metadata.yaml"), str(m.dir / "metadata.json")]
            if w is not None:
                r = w.save_episode()
                res["episode_index"] = r["episode_index"]
                res["paths"] = r["paths"] + res["paths"]
            fut.set_result(res)
        except BaseException as e:  # noqa: BLE001
            if not fut.done():
                fut.set_exception(e)
