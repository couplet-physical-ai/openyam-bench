"""Wire protocol ``openyam-bench/1``: WebSocket frames carrying msgpack (or JSON) maps.

Why WebSocket + msgpack: one port, works from Python, browsers (the Quest WebXR teleop
page) and through SSH tunnels; binary-safe for camera frames; no code generation; the
schema below is small enough to version by hand.

No limits: the server never clamps, rate-limits, bounds or rejects a command for safety
reasons (CONTRACT); safety belongs to the caller's controls layer.

Frames
------
Every frame is a map. Binary WebSocket frames are msgpack, text frames are JSON (same
schema; numpy arrays become nested lists, bytes become base64 strings).

- request   ``{"id": 7, "op": "arm.move_joints", "args": {...}}``
- response  ``{"id": 7, "ok": true, "result": ...}`` or
            ``{"id": 7, "ok": false, "error": {"code": "ik_failed", "message": "..."}}``
- event     ``{"ev": "state", "seq": 123, "data": {...}}`` (subscriptions; no id)

The first request on a connection must be ``hello`` (``{"protocol": "openyam-bench/1"}``);
its result carries the :class:`~openyam_bench.description.BenchDescription`.

numpy arrays travel as msgpack ext type 1: ``dtype-str \\0 shape-json \\0 raw-bytes``.
"""

from __future__ import annotations

import base64
import json
from typing import Any

import msgpack
import numpy as np

PROTOCOL = "openyam-bench/1"
PROTOCOL_MAJOR = 1
DEFAULT_PORT = 8765
_EXT_NDARRAY = 1

__all__ = ["PROTOCOL", "DEFAULT_PORT", "encode", "decode", "encode_json", "decode_json", "RemoteError", "ERROR_CODES", "OPS"]

# Every op the server understands, with one-line semantics (docs/api.md has the full table).
OPS: dict[str, str] = {
    "hello": "handshake; returns description, server version, sim state",
    "state.get": "latest RobotState snapshot",
    "subscribe": "start an event stream: state | camera | events",
    "unsubscribe": "stop a stream by subscription id",
    "arm.servo_joints": "stream joint position targets, applied as sent (no planning)",
    "arm.servo_pose": "stream a TCP pose target (IK each tick, near the current config)",
    "arm.set_velocity": "joint velocity command (held until timeout_s)",
    "arm.set_effort": "joint effort command, N*m (sim only; real robot reports unsupported)",
    "arm.move_joints": "planned min-jerk move to a joint target",
    "arm.move_pose": "planned move to a TCP pose (IK; linear=True for a straight line)",
    "arm.trajectory": "execute a time-parametrized joint trajectory",
    "arm.stop": "stop motion and hold the current position",
    "arm.ik": "solve IK on the server",
    "gripper.command": "gripper position target (m, Anvil finger_joint1) and torque",
    "motion.wait": "wait for a motion id to finish",
    "motion.cancel": "cancel a motion id",
    "robot.home": "move both arms to Anvil's ready pose (optionally along Anvil's homing path)",
    "action.send": "apply one LeRobot action vector/dict (Anvil layout) to both arms",
    "observation.get": "one LeRobot observation (state + optional images)",
    "camera.read": "one frame: rgb (+ depth), intrinsics, pose, timestamp",
    "camera.add": "add a camera at runtime: world-fixed or on follower_{l,r}_hand, pose, fx/fy/cx/cy, resolution",
    "camera.remove": "remove a camera added with camera.add",
    "world.list": "list props with poses",
    "world.spawn": "spawn a primitive or USD prop",
    "world.remove": "remove a prop",
    "world.set_pose": "teleport a prop",
    "world.reset": "reset props to their initial poses",
    "world.fluid": "count fluid particles inside a container prop",
    "sim.info": "time, mode, step, seed",
    "sim.step": "advance N control ticks (paused mode)",
    "sim.mode": "realtime | fast | paused, with optional rate",
    "sim.reset": "reset robot + world, optional seed",
    "record.start": "start a LeRobot v3 episode recording on the server",
    "record.stop": "finish (save) or discard the current episode",
    "record.status": "recording state",
}

ERROR_CODES = {
    "bad_request": "malformed request or arguments",
    "unknown_op": "op not supported by this server/backend",
    "protocol": "protocol version mismatch",
    "ik_failed": "no IK solution",
    "cancelled": "motion was cancelled or preempted",
    "timeout": "operation timed out",
    "unsupported": "the backend cannot do this (e.g. effort control on the real robot)",
    "not_found": "unknown prop, camera or motion",
    "internal": "server-side failure",
}


class RemoteError(RuntimeError):
    """An error returned by the server; ``code`` is one of :data:`ERROR_CODES`."""

    def __init__(self, code: str, message: str):
        super().__init__(f"[{code}] {message}")
        self.code = code
        self.message = message


def _default(obj: Any) -> Any:
    if isinstance(obj, np.ndarray):
        a = np.ascontiguousarray(obj)
        header = f"{a.dtype.str}\0{json.dumps(list(a.shape))}\0".encode()
        return msgpack.ExtType(_EXT_NDARRAY, header + a.tobytes())
    if isinstance(obj, np.generic):
        return obj.item()
    if hasattr(obj, "to_wire"):
        return obj.to_wire()
    if hasattr(obj, "to_list"):
        return obj.to_list()
    raise TypeError(f"cannot encode {type(obj).__name__}")


def _ext_hook(code: int, data: bytes) -> Any:
    if code == _EXT_NDARRAY:
        dt, shape, raw = data.split(b"\0", 2)
        return np.frombuffer(raw, dtype=np.dtype(dt.decode())).reshape(json.loads(shape)).copy()
    return msgpack.ExtType(code, data)


def encode(msg: dict) -> bytes:
    return msgpack.packb(msg, default=_default, use_bin_type=True)


def decode(data: bytes) -> dict:
    return msgpack.unpackb(data, ext_hook=_ext_hook, raw=False, strict_map_key=False)


def _json_default(obj: Any) -> Any:
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, np.generic):
        return obj.item()
    if isinstance(obj, (bytes, bytearray)):
        return {"__b64__": base64.b64encode(bytes(obj)).decode()}
    if hasattr(obj, "to_wire"):
        return obj.to_wire()
    if hasattr(obj, "to_list"):
        return obj.to_list()
    raise TypeError(f"cannot encode {type(obj).__name__}")


def _json_hook(d: dict) -> Any:
    if len(d) == 1 and "__b64__" in d:
        return base64.b64decode(d["__b64__"])
    return d


def encode_json(msg: dict) -> str:
    return json.dumps(msg, default=_json_default, separators=(",", ":"))


def decode_json(text: str) -> dict:
    return json.loads(text, object_hook=_json_hook)
