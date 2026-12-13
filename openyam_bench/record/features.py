"""Dataset features and ROS topic table, exactly as Anvil's pipeline produces them.

Anvil records ROS 2 bags (MCAP) on the Devbox and converts them offline with
``mcap-convert`` (anvil-embodied-ai ``packages/mcap_converter``) into a LeRobotDataset v3.0
(lerobot 0.5.1). This module mirrors both ends:

- :func:`lerobot_features`: the ``features`` block of ``meta/info.json`` written by
  ``mcap_converter/core/writer.py::_define_features`` + ``LeRobotDataset.create`` (images first,
  then ``observation.state``, ``action``, optional extras, then lerobot's default features).
  Verified against a real ``mcap-convert --robot-type anvil_yam`` run (ANVIL-INTERFACE.md 4.2.2).
- :func:`mcap_topics` / :func:`joint_state_names` / :func:`command_topic`: the Devbox topics.
- :func:`converter_config`: the ``mcap-convert --config`` YAML for this bench (also written
  next to recorded datasets as ``conversion_config.yaml``, like the converter does).
"""

from __future__ import annotations

from typing import Any

from ..description import ARM_SIDES, BenchDescription

__all__ = [
    "ROBOT_TYPE",
    "DEFAULT_FPS",
    "IMAGE_SIZE",
    "DEFAULT_FEATURES",
    "JOINT_STATES_TOPIC",
    "EE_POSE_TYPE",
    "lerobot_features",
    "video_info",
    "joint_state_names",
    "command_topic",
    "ee_pose_topic",
    "mcap_topics",
    "converter_config",
]

#: ``mcap-convert --robot-type`` for OpenYAM (``cli/convert.py`` choices: anvil_openarm | anvil_yam)
ROBOT_TYPE = "anvil_yam"
#: dataset fps (converter docs ``--fps 30``; inference ``control_frequency`` 30)
DEFAULT_FPS = 30
#: converter ``image_resolution`` default, (width, height)
IMAGE_SIZE = (640, 480)

#: lerobot 0.5.1 ``datasets/utils.py::DEFAULT_FEATURES`` (appended after the user features)
DEFAULT_FEATURES: dict[str, dict[str, Any]] = {
    "timestamp": {"dtype": "float32", "shape": [1], "names": None},
    "frame_index": {"dtype": "int64", "shape": [1], "names": None},
    "episode_index": {"dtype": "int64", "shape": [1], "names": None},
    "index": {"dtype": "int64", "shape": [1], "names": None},
    "task_index": {"dtype": "int64", "shape": [1], "names": None},
}

JOINT_STATES_TOPIC = "/joint_states"
#: ``/ee_pose_{left,right}`` type. The fields are Anvil's documented ``CommandedEEPose``
#: (header, pose, gripper); its ROS package name is NOT PUBLIC, ``anvil_msgs`` is assumed.
EE_POSE_TYPE = "anvil_msgs/msg/CommandedEEPose"
_SIDE_LETTER = {"left": "l", "right": "r"}


def video_info(width: int, height: int, fps: int, codec: str = "h264") -> dict[str, Any]:
    """``features[<video>]["info"]`` as lerobot's ``get_video_info`` reports it for our encodes."""
    return {
        "video.height": height,
        "video.width": width,
        "video.codec": codec,
        "video.pix_fmt": "yuv420p",
        "video.is_depth_map": False,
        "video.fps": int(fps),
        "video.channels": 3,
        "has_audio": False,
    }


def lerobot_features(
    desc: BenchDescription,
    cameras: list[str] | None = None,
    image_size: tuple[int, int] = IMAGE_SIZE,
    extras: bool = False,
    fps: int = DEFAULT_FPS,
    vcodec: str = "h264",
) -> dict[str, dict[str, Any]]:
    """The ``features`` of an Anvil-converted OpenYAM dataset (as stored in ``meta/info.json``).

    ``cameras``: camera names (default: all of ``desc.cameras``, in order); ``image_size``:
    (width, height) of the letterboxed frames; ``extras``: add the sim-only
    ``observation.velocity`` / ``observation.effort`` (the converter's optional
    ``observation_feature_mapping.others``; off by default so datasets stay identical).
    """
    cams = list(desc.cameras) if cameras is None else list(cameras)
    w, h = image_size
    names = desc.state_names()
    feats: dict[str, dict[str, Any]] = {}
    for cam in cams:
        feats[f"observation.images.{cam}"] = {
            "dtype": "video",
            "shape": [3, h, w],
            "names": ["channel", "height", "width"],
            "info": video_info(w, h, fps, vcodec),
        }
    vec = {"dtype": "float32", "shape": [len(names)], "names": list(names)}
    feats["observation.state"] = dict(vec, names=list(names))
    feats["action"] = dict(vec, names=list(names))
    if extras:
        feats["observation.velocity"] = dict(vec, names=list(names))
        feats["observation.effort"] = dict(vec, names=list(names))
    for k, v in DEFAULT_FEATURES.items():
        feats[k] = dict(v)
    return feats


# --------------------------------------------------------------------------- ROS topics
def joint_state_names(desc: BenchDescription) -> list[str]:
    """``/joint_states`` names: per arm (left, right) alphabetical, ``finger_joint1`` first
    (Anvil ``fake_hardware_node.py`` order; consumers index by name anyway)."""
    out = []
    for side in ARM_SIDES:
        a = desc.arms[side]
        out += [a.prefix + j for j in sorted([*a.joint_names, a.gripper.joint])]
    return out


def command_topic(side: str) -> str:
    """``/follower_{l,r}_forward_position_controller/commands`` (Float64MultiArray, data =
    ``[joint1..joint6, finger_joint1]``)."""
    return f"/follower_{_SIDE_LETTER[side]}_forward_position_controller/commands"


def ee_pose_topic(side: str) -> str:
    return f"/ee_pose_{side}"


def mcap_topics(desc: BenchDescription, cameras: list[str] | None = None, ee_pose: bool = True) -> dict[str, str]:
    """Topic -> ROS 2 type of everything the recorder writes to an MCAP episode."""
    cams = list(desc.cameras) if cameras is None else list(cameras)
    t = {JOINT_STATES_TOPIC: "sensor_msgs/msg/JointState"}
    for side in ARM_SIDES:
        t[command_topic(side)] = "std_msgs/msg/Float64MultiArray"
    if ee_pose:
        for side in ARM_SIDES:
            t[ee_pose_topic(side)] = EE_POSE_TYPE
    for c in cams:
        t[desc.cameras[c].topic] = "sensor_msgs/msg/CompressedImage"
    return t


def converter_config(
    desc: BenchDescription, cameras: list[str] | None = None, extras: bool = False, image_size: tuple[int, int] = IMAGE_SIZE
) -> str:
    """``mcap-convert --config`` YAML for this bench (OpenYAM bimanual, Quest teleop).

    Adapted from Anvil's ``configs/mcap_converter/openarm_bimanual_quest.yaml`` (no official
    OpenYAM config is public): 6 joints + ``finger_joint1`` per arm, actions from the
    forward-position-controller command topics, ``desc``'s camera topics (the first camera is
    the converter's time axis). The top camera's real topic is not public: it follows
    ``OPENYAM_TOP_CAMERA`` through :func:`~openyam_bench.description.default_description`.
    """
    cams = list(desc.cameras) if cameras is None else list(cameras)
    order = ", ".join(f'"{j}"' for j in [*desc.arms["left"].joint_names, desc.arms["left"].gripper.joint])
    lines = [
        "# OpenYAM bimanual (Quest teleop) -> LeRobot v3: mcap-convert config.",
        "# Generated by openyam_bench.record.features.converter_config; adapted from Anvil's",
        "# configs/mcap_converter/openarm_bimanual_quest.yaml (no official OpenYAM config is public).",
        "# The scene camera's real topic is not public: set OPENYAM_TOP_CAMERA and regenerate.",
        f'robot_state_topic: "{JOINT_STATES_TOPIC}"',
        "joint_names:",
        '  separator: "_"',
        "  source: {follower: observation}",
        "  arms: {r: right, l: left}",
        "action_topics:",
    ]
    for side in ARM_SIDES:
        lines += [f'  "{command_topic(side)}":', f'    arm: "{side}"', f"    joint_order: [{order}]"]
    lines.append("camera_topics:")
    lines += [f'  - "{desc.cameras[c].topic}"' for c in cams]
    lines.append("camera_topic_mapping:")
    lines += [f'  "{desc.cameras[c].topic}": "{c}"' for c in cams]
    others = '["velocity", "effort"]' if extras else "[]"
    lines += [
        f"image_resolution: [{image_size[0]}, {image_size[1]}]",
        f'observation_feature_mapping: {{state: "position", others: {others}}}',
        'action_feature_mapping: {state: "position", others: []}',
    ]
    return "\n".join(lines) + "\n"
