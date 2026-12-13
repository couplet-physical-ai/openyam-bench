"""ROS 2 messages as plain dicts (the rosbridge v2 JSON shape), builders and parsers.

Field names follow ROS 2 Jazzy (``builtin_interfaces/Time`` is ``{sec, nanosec}``;
``sensor_msgs/CameraInfo`` uses lowercase ``d k r p``). Builders keep ``uint8[]`` fields
as ``bytes``; :func:`to_json` turns them into base64 strings the way rosbridge does, and
:func:`message_bytes` accepts either form back. The same dicts feed ``rclpy`` through
``rosidl_runtime_py.set_message_fields`` (see :mod:`openyam_bench.ros.rclpy_bridge`).
"""

from __future__ import annotations

import base64
import io
import json
import math
from typing import Any, Iterable, Sequence

import numpy as np

from ..geometry import Pose

__all__ = [
    "ros_time", "to_seconds", "header", "pose", "parse_pose", "pose_stamped", "parse_pose_stamped",
    "commanded_ee_pose", "parse_commanded_ee_pose", "joint_state", "parse_joint_state",
    "float64_multi_array", "parse_float64_multi_array", "compressed_image", "message_bytes",
    "encode_jpeg", "decode_jpeg", "transform_stamped", "tf_message", "string", "camera_info",
    "to_json",
]


# -- time / header ---------------------------------------------------------------------
def ros_time(t: float) -> dict[str, int]:
    """Float seconds -> ``builtin_interfaces/Time``."""
    sec = math.floor(t)
    nanosec = int(round((t - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec, nanosec = sec + 1, nanosec - 1_000_000_000
    return {"sec": int(sec), "nanosec": nanosec}


def to_seconds(stamp: dict[str, Any]) -> float:
    """``builtin_interfaces/Time`` (ROS 2 ``nanosec`` or ROS 1 ``nsecs``) -> float seconds."""
    return float(stamp.get("sec", stamp.get("secs", 0))) + 1e-9 * float(stamp.get("nanosec", stamp.get("nsecs", 0)))


def header(t: float, frame_id: str = "") -> dict[str, Any]:
    return {"stamp": ros_time(t), "frame_id": frame_id}


# -- geometry ----------------------------------------------------------------------------
def pose(p: Pose) -> dict[str, Any]:
    """:class:`Pose` -> ``geometry_msgs/Pose``."""
    x, y, z = (float(v) for v in p.position)
    qx, qy, qz, qw = (float(v) for v in p.quat)
    return {"position": {"x": x, "y": y, "z": z}, "orientation": {"x": qx, "y": qy, "z": qz, "w": qw}}


def parse_pose(d: dict[str, Any]) -> Pose:
    p, o = d.get("position", {}), d.get("orientation", {})
    return Pose(
        (p.get("x", 0.0), p.get("y", 0.0), p.get("z", 0.0)),
        (o.get("x", 0.0), o.get("y", 0.0), o.get("z", 0.0), o.get("w", 1.0)),
    )


def pose_stamped(p: Pose, t: float, frame_id: str = "world") -> dict[str, Any]:
    return {"header": header(t, frame_id), "pose": pose(p)}


def parse_pose_stamped(d: dict[str, Any]) -> tuple[Pose, str, float]:
    """-> ``(pose, frame_id, stamp_seconds)``."""
    h = d.get("header", {})
    return parse_pose(d.get("pose", {})), h.get("frame_id", ""), to_seconds(h.get("stamp", {}))


def commanded_ee_pose(p: Pose, gripper: float, t: float, frame_id: str = "world") -> dict[str, Any]:
    """Anvil ``CommandedEEPose``: ``header``, ``pose`` (of ``follower_x_hand_tcp``), ``gripper`` (m)."""
    return {"header": header(t, frame_id), "pose": pose(p), "gripper": float(gripper)}


def parse_commanded_ee_pose(d: dict[str, Any]) -> tuple[Pose, float, str]:
    """-> ``(pose, gripper_m, frame_id)``."""
    return parse_pose(d.get("pose", {})), float(d.get("gripper", 0.0)), d.get("header", {}).get("frame_id", "")


def transform_stamped(parent: str, child: str, p: Pose, t: float) -> dict[str, Any]:
    """``geometry_msgs/TransformStamped`` (``p`` = child frame in the parent frame)."""
    m = pose(p)
    return {
        "header": header(t, parent),
        "child_frame_id": child,
        "transform": {"translation": m["position"], "rotation": m["orientation"]},
    }


def tf_message(transforms: Iterable[dict[str, Any]]) -> dict[str, Any]:
    """``tf2_msgs/TFMessage``."""
    return {"transforms": list(transforms)}


# -- joints / arrays -----------------------------------------------------------------
def joint_state(
    names: Sequence[str], position: Sequence[float], velocity: Sequence[float], effort: Sequence[float], t: float, frame_id: str = ""
) -> dict[str, Any]:
    """``sensor_msgs/JointState``."""
    return {
        "header": header(t, frame_id),
        "name": list(names),
        "position": [float(v) for v in position],
        "velocity": [float(v) for v in velocity],
        "effort": [float(v) for v in effort],
    }


def parse_joint_state(d: dict[str, Any]) -> dict[str, tuple[float, float, float]]:
    """-> ``{name: (position, velocity, effort)}`` (missing velocity/effort read as 0)."""
    names = d.get("name", [])
    pos, vel, eff = d.get("position") or [], d.get("velocity") or [], d.get("effort") or []
    return {
        n: (float(pos[i]) if i < len(pos) else 0.0, float(vel[i]) if i < len(vel) else 0.0, float(eff[i]) if i < len(eff) else 0.0)
        for i, n in enumerate(names)
    }


def float64_multi_array(data: Sequence[float]) -> dict[str, Any]:
    """``std_msgs/Float64MultiArray`` with an empty layout (what Anvil's tools send)."""
    return {"layout": {"dim": [], "data_offset": 0}, "data": [float(v) for v in data]}


def parse_float64_multi_array(d: dict[str, Any]) -> np.ndarray:
    return np.asarray(d.get("data", []), dtype=float)


def string(s: str) -> dict[str, str]:
    """``std_msgs/String``."""
    return {"data": s}


# -- images --------------------------------------------------------------------------
def compressed_image(data: bytes, t: float, frame_id: str = "", fmt: str = "jpeg") -> dict[str, Any]:
    """``sensor_msgs/CompressedImage`` (``data`` stays bytes until :func:`to_json`)."""
    return {"header": header(t, frame_id), "format": fmt, "data": bytes(data)}


def message_bytes(data: Any) -> bytes:
    """A ``uint8[]`` field as bytes, whether base64 (rosbridge JSON), bytes or a list of ints."""
    if isinstance(data, str):
        return base64.b64decode(data)
    return bytes(data)


def encode_jpeg(rgb: np.ndarray, quality: int = 90) -> bytes:
    from PIL import Image

    buf = io.BytesIO()
    Image.fromarray(np.ascontiguousarray(rgb)).save(buf, format="JPEG", quality=quality)
    return buf.getvalue()


def decode_jpeg(data: bytes) -> np.ndarray:
    """JPEG (or any pillow-readable image) -> (H, W, 3) uint8 RGB."""
    from PIL import Image

    with Image.open(io.BytesIO(data)) as im:
        return np.asarray(im.convert("RGB"))


def camera_info(K: np.ndarray, width: int, height: int, t: float, frame_id: str = "") -> dict[str, Any]:
    """``sensor_msgs/CameraInfo`` for an undistorted pinhole camera."""
    K = np.asarray(K, dtype=float)
    P = np.zeros((3, 4))
    P[:, :3] = K
    return {
        "header": header(t, frame_id),
        "height": int(height),
        "width": int(width),
        "distortion_model": "plumb_bob",
        "d": [0.0] * 5,
        "k": K.reshape(-1).tolist(),
        "r": np.eye(3).reshape(-1).tolist(),
        "p": P.reshape(-1).tolist(),
        "binning_x": 0,
        "binning_y": 0,
        "roi": {"x_offset": 0, "y_offset": 0, "height": 0, "width": 0, "do_rectify": False},
    }


# -- wire --------------------------------------------------------------------------------
def _json_default(o: Any) -> Any:
    if isinstance(o, (bytes, bytearray, memoryview)):
        return base64.b64encode(bytes(o)).decode("ascii")
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, np.generic):
        return o.item()
    raise TypeError(f"not JSON serializable: {type(o).__name__}")


def to_json(obj: Any) -> str:
    """Serialize a rosbridge op (``bytes`` -> base64, numpy -> lists)."""
    return json.dumps(obj, separators=(",", ":"), default=_json_default)
