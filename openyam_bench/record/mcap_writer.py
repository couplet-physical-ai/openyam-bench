"""Anvil Devbox episode recordings: ROS 2 bags in MCAP, same layout as the Anvil Web App.

``<session>/<NNNN>/<NNNN>_0.mcap`` + rosbag2 ``metadata.yaml`` (version 9, ``ros_distro: jazzy``,
``storage_identifier: mcap``) + ``metadata.json`` (``{"version": 1, "status": "success", ...}``),
as in anvil-embodied-ai ``tests/smoke/fixtures/test-session/000N/``. A session written here
goes straight through Anvil's ``mcap-valid`` and ``mcap-convert``.

Messages are CDR-encoded with ``mcap-ros2-support`` (pure Python, no ROS install). Schema names
use rosbag2's ``pkg/msg/Type`` form; definitions are the standard ROS 2 Jazzy ones.
"""

from __future__ import annotations

import json
import os
import re
from pathlib import Path
from typing import Sequence

from .features import EE_POSE_TYPE, JOINT_STATES_TOPIC, command_topic

__all__ = ["AnvilMcapWriter", "MSG_DEFINITIONS"]

_SEP = "\n" + "=" * 80 + "\n"
_HEADER = "MSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id"
_TIME = "MSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec"
_POSE = "MSG: geometry_msgs/Pose\nPoint position\nQuaternion orientation"
_POINT = "MSG: geometry_msgs/Point\nfloat64 x\nfloat64 y\nfloat64 z"
_QUAT = "MSG: geometry_msgs/Quaternion\nfloat64 x 0\nfloat64 y 0\nfloat64 z 0\nfloat64 w 1"

#: ROS 2 message definitions (rosbag2/MCAP ``ros2msg`` schema text), by type
MSG_DEFINITIONS: dict[str, str] = {
    "sensor_msgs/msg/JointState": _SEP.join(
        ["std_msgs/Header header\nstring[] name\nfloat64[] position\nfloat64[] velocity\nfloat64[] effort\n", _HEADER, _TIME]
    ),
    "std_msgs/msg/Float64MultiArray": _SEP.join(
        [
            "std_msgs/MultiArrayLayout layout\nfloat64[] data\n",
            "MSG: std_msgs/MultiArrayLayout\nstd_msgs/MultiArrayDimension[] dim\nuint32 data_offset",
            "MSG: std_msgs/MultiArrayDimension\nstring label\nuint32 size\nuint32 stride",
        ]
    ),
    "sensor_msgs/msg/CompressedImage": _SEP.join(["std_msgs/Header header\nstring format\nuint8[] data\n", _HEADER, _TIME]),
    # Anvil CommandedEEPose (docs "custom messages"): pose of follower_x_hand_tcp + gripper (m)
    EE_POSE_TYPE: _SEP.join(["std_msgs/Header header\ngeometry_msgs/Pose pose\nfloat64 gripper\n", _HEADER, _TIME, _POSE, _POINT, _QUAT]),
}


def _stamp(t_ns: int) -> dict[str, int]:
    return {"sec": t_ns // 1_000_000_000, "nanosec": t_ns % 1_000_000_000}


class AnvilMcapWriter:
    """Write one episode of a session: ``<session_dir>/<NNNN>/<NNNN>_0.mcap`` (+ metadata).

    ``episode``: 1-based episode number; ``None`` = one past the highest existing ``NNNN``.
    Every ``t`` is POSIX time in integer nanoseconds (the MCAP/ROS unit, no float rounding); it
    is both the MCAP log/publish time and ``header.stamp`` (the converter reads ``header.stamp``,
    or the log time for headerless types such as the commands).
    """

    def __init__(self, session_dir: str | os.PathLike, episode: int | None = None):
        from mcap_ros2.writer import Writer

        self.session_dir = Path(session_dir)
        self.session_dir.mkdir(parents=True, exist_ok=True)
        if episode is None:
            nums = [int(p.name) for p in self.session_dir.iterdir() if p.is_dir() and re.fullmatch(r"\d{4,}", p.name)]
            episode = max(nums, default=0) + 1
        self.episode = int(episode)
        self.dir = self.session_dir / f"{self.episode:04d}"
        self.dir.mkdir(parents=True, exist_ok=False)
        self.path = self.dir / f"{self.episode:04d}_0.mcap"
        self._f = open(self.path, "wb")
        self._w = Writer(self._f)
        self._schemas: dict[str, object] = {}
        self._topics: dict[str, list] = {}  # topic -> [type, count] in first-write order
        self._t0: int | None = None
        self._t1: int | None = None
        self._closed = False

    # ------------------------------------------------------------------ messages
    def write(self, topic: str, msg_type: str, t: int, message: dict) -> None:
        """Write any message whose type is in :data:`MSG_DEFINITIONS`."""
        schema = self._schemas.get(msg_type)
        if schema is None:
            schema = self._schemas[msg_type] = self._w.register_msgdef(msg_type, MSG_DEFINITIONS[msg_type])
        t_ns = int(t)
        self._w.write_message(topic, schema, message, log_time=t_ns, publish_time=t_ns)
        rec = self._topics.setdefault(topic, [msg_type, 0])
        rec[1] += 1
        self._t0 = t_ns if self._t0 is None else min(self._t0, t_ns)
        self._t1 = t_ns if self._t1 is None else max(self._t1, t_ns)

    def write_joint_states(self, t: int, names: Sequence[str], pos: Sequence[float], vel: Sequence[float], eff: Sequence[float]) -> None:
        """``/joint_states`` (``sensor_msgs/msg/JointState``)."""
        msg = {"header": {"stamp": _stamp(int(t)), "frame_id": ""}, "name": list(names),
               "position": [float(x) for x in pos], "velocity": [float(x) for x in vel], "effort": [float(x) for x in eff]}
        self.write(JOINT_STATES_TOPIC, "sensor_msgs/msg/JointState", t, msg)

    def write_command(self, side: str, t: int, data7: Sequence[float]) -> None:
        """``/follower_{l,r}_forward_position_controller/commands``: ``[joint1..joint6, finger_joint1]``."""
        msg = {"layout": {"dim": [], "data_offset": 0}, "data": [float(x) for x in data7]}
        self.write(command_topic(side), "std_msgs/msg/Float64MultiArray", t, msg)

    def write_image(self, camera_topic: str, t: int, jpeg_bytes: bytes) -> None:
        """``/cam_<name>/image_raw/compressed`` (``sensor_msgs/msg/CompressedImage``, ``format: jpeg``)."""
        msg = {"header": {"stamp": _stamp(int(t)), "frame_id": ""}, "format": "jpeg", "data": jpeg_bytes}
        self.write(camera_topic, "sensor_msgs/msg/CompressedImage", t, msg)

    def write_ee_pose(self, side: str, t: int, pose7: Sequence[float], gripper: float, frame_id: str = "world") -> None:
        """``/ee_pose_{left,right}``: TCP ``[x y z qx qy qz qw]`` in ``frame_id`` + gripper (m)."""
        x, y, z, qx, qy, qz, qw = (float(v) for v in pose7)
        msg = {
            "header": {"stamp": _stamp(int(t)), "frame_id": frame_id},
            "pose": {"position": {"x": x, "y": y, "z": z}, "orientation": {"x": qx, "y": qy, "z": qz, "w": qw}},
            "gripper": float(gripper),
        }
        self.write(f"/ee_pose_{side}", EE_POSE_TYPE, t, msg)

    # ------------------------------------------------------------------ finish
    @property
    def duration(self) -> float:
        return 0.0 if self._t0 is None else (self._t1 - self._t0) / 1e9

    def close(self) -> str:
        """Finish the MCAP and write ``metadata.yaml`` / ``metadata.json``; returns the episode dir."""
        if not self._closed:
            self._w.finish()
            self._f.close()
            self._closed = True
            (self.dir / "metadata.yaml").write_text(self._metadata_yaml())
            meta = {"version": 1, "status": "success", "note": None, "duration": round(self.duration)}
            (self.dir / "metadata.json").write_text(json.dumps(meta, indent=2) + "\n")
        return str(self.dir)

    def abort(self) -> None:
        """Stop and delete this episode."""
        import shutil

        if not self._closed:
            try:
                self._w.finish()
            finally:
                self._f.close()
                self._closed = True
        shutil.rmtree(self.dir, ignore_errors=True)

    def _metadata_yaml(self) -> str:
        """rosbag2 ``rosbag2_bagfile_information`` v9 (field order/format of the Anvil fixtures)."""
        dur = 0 if self._t0 is None else self._t1 - self._t0
        start = self._t0 or 0
        total = sum(c for _, c in self._topics.values())
        name = self.path.name
        lines = [
            "rosbag2_bagfile_information:",
            "  compression_format: ''",
            "  compression_mode: ''",
            "  custom_data: null",
            "  duration:",
            f"    nanoseconds: {dur}",
            "  files:",
            "  - duration:",
            f"      nanoseconds: {dur}",
            f"    message_count: {total}",
            f"    path: {name}",
            "    starting_time:",
            f"      nanoseconds_since_epoch: {start}",
            f"  message_count: {total}",
            "  relative_file_paths:",
            f"  - {name}",
            "  ros_distro: jazzy",
            "  starting_time:",
            f"    nanoseconds_since_epoch: {start}",
            "  storage_identifier: mcap",
            "  topics_with_message_count:",
        ]
        for topic, (msg_type, count) in self._topics.items():
            lines += [
                f"  - message_count: {count}",
                "    topic_metadata:",
                f"      name: {topic}",
                "      offered_qos_profiles: []",
                "      serialization_format: cdr",
                f"      type: {msg_type}",
                "      type_description_hash: ''",
            ]
        lines.append("  version: 9")
        return "\n".join(lines) + "\n"
