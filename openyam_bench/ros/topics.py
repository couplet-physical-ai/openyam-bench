"""The ONE table of Anvil ROS topics the bench mirrors (rosbridge facade and rclpy bridge).

Names, types and directions follow the real Devbox (docs/anvil-interface.md, from
docs.anvil.bot technical-reference [D-query]/[D-cmd]/[D-msg] and anvil-embodied-ai [E]).
``direction`` is from the bench's point of view: ``out`` = the bench publishes (robot
state), ``in`` = the bench subscribes (commands sent by ROS clients).

Inbound commands are applied exactly as sent (NO LIMITS, CONTRACT): a forward-position
command becomes ``servo_joints`` + ``set_gripper``, a ``CommandedEEPose`` becomes
``servo_pose`` (shared IK) + ``set_gripper``.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from concurrent.futures import Future
from dataclasses import dataclass
from functools import cached_property
from typing import Any, Callable

import numpy as np

from ..control.kinematics import JointSpec
from ..description import ARM_SIDES, BenchDescription
from ..geometry import Pose, rpy_to_matrix
from ..types import CameraFrame, RobotState
from . import messages as M

__all__ = [
    "TopicSpec", "RobotModel", "RateGate", "anvil_topics", "joint_command_topic", "commanded_ee_topic", "ee_pose_topic",
    "camera_info_topic", "COMMANDED_EE_POSE_TYPE",
]

#: Anvil's custom message; its ROS package name is NOT PUBLIC ([D-msg]), this one is a stand-in.
COMMANDED_EE_POSE_TYPE = "anvil_msgs/msg/CommandedEEPose"
_SIDE_WORD = {"left": "left", "right": "right"}


def joint_command_topic(side: str) -> str:
    return f"/follower_{side[0]}_forward_position_controller/commands"


def commanded_ee_topic(side: str) -> str:
    return f"/commanded_ee_{_SIDE_WORD[side]}"


def ee_pose_topic(side: str) -> str:
    return f"/ee_pose_{_SIDE_WORD[side]}"


def camera_info_topic(image_topic: str) -> str:
    """``/cam_x/image_raw/compressed`` -> ``/cam_x/camera_info``."""
    return image_topic.split("/image_raw")[0] + "/camera_info"


@dataclass(frozen=True)
class TopicSpec:
    """One mirrored topic.

    - ``out`` + ``camera``: ``build(model, CameraFrame, stamp)``, driven by camera frames
    - ``out`` + ``rate_hz == 0``: latched, ``build(model, None, stamp)`` once per subscriber
    - ``out`` otherwise: ``build(model, RobotState, stamp)`` at ``rate_hz``
    - ``in``: ``handle(server, msg_dict)`` ships the command to the control thread (returns its Future)
    """

    name: str
    type: str
    direction: str  # "out" | "in"
    rate_hz: float = 0.0
    build: Callable[["RobotModel", Any, float], dict] | None = None
    handle: Callable[[Any, dict], Future] | None = None
    camera: str | None = None

    @property
    def latched(self) -> bool:
        return self.direction == "out" and self.camera is None and self.rate_hz <= 0


class RateGate:
    """Per-topic publish schedule on backend time (keeps phase; re-syncs after lag or a clock reset)."""

    def __init__(self) -> None:
        self._next: dict[str, float] = {}

    def due(self, key: str, rate_hz: float, t: float) -> bool:
        nxt, period, te = self._next.get(key), 1.0 / rate_hz, t + 1e-6
        if nxt is not None and nxt - period < te < nxt:
            return False
        self._next[key] = nxt + period if nxt is not None and nxt <= te < nxt + period else t + period
        return True


@dataclass(frozen=True)
class _UJoint:
    spec: JointSpec  # name, type, origin (parent -> joint at q=0), axis
    parent: str
    child: str
    mimic: tuple[str, float, float] | None  # (joint, multiplier, offset)


def _floats(s: str | None, default: str) -> list[float]:
    return [float(v) for v in (s or default).split()]


def _urdf_joints(urdf: str) -> list[_UJoint]:
    out = []
    for j in ET.fromstring(urdf).findall("joint"):
        o, ax, mi = j.find("origin"), j.find("axis"), j.find("mimic")
        T = np.eye(4)
        T[:3, :3] = rpy_to_matrix(*_floats(o.attrib.get("rpy") if o is not None else None, "0 0 0"))
        T[:3, 3] = _floats(o.attrib.get("xyz") if o is not None else None, "0 0 0")
        axis = np.asarray(_floats(ax.attrib.get("xyz") if ax is not None else None, "1 0 0"))
        mimic = (mi.attrib["joint"], float(mi.attrib.get("multiplier", 1)), float(mi.attrib.get("offset", 0))) if mi is not None else None
        out.append(_UJoint(JointSpec(j.attrib["name"], j.attrib["type"], T, axis / np.linalg.norm(axis)),
                           j.find("parent").attrib["link"], j.find("child").attrib["link"], mimic))
    return out


class RobotModel:
    """What the topic builders need from a :class:`BenchDescription`: joint names in
    ``/joint_states`` order, the URDF joint tree (robot_state_publisher semantics: fixed
    joints on ``/tf_static``, movable ones on ``/tf``) and the bimanual URDF text."""

    def __init__(self, desc: BenchDescription):
        self.desc = desc
        self.world = desc.world_frame
        self.joints = {s: _urdf_joints(desc.arms[s].urdf) for s in ARM_SIDES}
        #: ``/joint_states`` names: alphabetical like Anvil's fakes/converter ([E] fake_hardware_node.py)
        self.joint_names = sorted(n for s in ARM_SIDES for n in desc.arms[s].ros_joint_names)

    # -- state topics ----------------------------------------------------------------
    def joint_state(self, state: RobotState, t: float) -> dict:
        pos, vel, eff = {}, {}, {}
        for s in ARM_SIDES:
            a, arm = state.arm(s), self.desc.arms[s]
            names = arm.ros_joint_names
            for n, q, dq, tau in zip(names, [*a.q, a.gripper.position], [*a.dq, a.gripper.velocity], [*a.tau, a.gripper.effort]):
                pos[n], vel[n], eff[n] = q, dq, tau
        n = self.joint_names
        return M.joint_state(n, [pos[k] for k in n], [vel[k] for k in n], [eff[k] for k in n], t)

    def ee_pose(self, side: str, state: RobotState, t: float) -> dict:
        a = state.arm(side)
        return M.commanded_ee_pose(a.tcp, a.gripper.position, t, self.world)

    def _q(self, side: str, state: RobotState) -> dict[str, float]:
        a, arm = state.arm(side), self.desc.arms[side]
        return dict(zip([*arm.joint_names, arm.gripper.joint], [*map(float, a.q), float(a.gripper.position)]))

    def tf(self, state: RobotState, t: float) -> dict:
        """Movable URDF joints of both arms (``parent -> child`` at the measured q)."""
        out = []
        for s in ARM_SIDES:
            q, p = self._q(s, state), self.desc.arms[s].prefix
            for j in self.joints[s]:
                if j.spec.type == "fixed":
                    continue
                v = q[j.mimic[0]] * j.mimic[1] + j.mimic[2] if j.mimic else q.get(j.spec.name, 0.0)
                out.append(M.transform_stamped(p + j.parent, p + j.child, Pose.from_matrix(j.spec.origin @ j.spec.motion(v)), t))
        return M.tf_message(out)

    def tf_static(self, t: float) -> dict:
        """``world -> follower_x_link0`` (bracket mounting) plus every fixed URDF joint."""
        out = []
        for s in ARM_SIDES:
            arm = self.desc.arms[s]
            out.append(M.transform_stamped(self.world, arm.prefix + arm.base_link, arm.base, t))
            for j in self.joints[s]:
                if j.spec.type == "fixed":
                    out.append(M.transform_stamped(arm.prefix + j.parent, arm.prefix + j.child, Pose.from_matrix(j.spec.origin), t))
        return M.tf_message(out)

    @cached_property
    def urdf(self) -> str:
        """Bimanual URDF: each single-arm URDF prefixed ``follower_l_``/``follower_r_``, under ``world``."""
        robot = ET.Element("robot", name=self.desc.robot_type)
        ET.SubElement(robot, "link", name=self.world)
        for s in ARM_SIDES:
            arm = self.desc.arms[s]
            p = arm.prefix
            root = ET.fromstring(arm.urdf)
            for el in root:
                if el.tag == "link":
                    el.set("name", p + el.attrib["name"])
                elif el.tag == "joint":
                    el.set("name", p + el.attrib["name"])
                    for tag in ("parent", "child"):
                        el.find(tag).set("link", p + el.find(tag).attrib["link"])
                    if el.find("mimic") is not None:
                        el.find("mimic").set("joint", p + el.find("mimic").attrib["joint"])
                elif el.tag == "transmission" or el.tag.startswith("ros2_control"):
                    continue
                robot.append(el)
            b = arm.base
            j = ET.SubElement(robot, "joint", name=f"{p}base_joint", type="fixed")
            ET.SubElement(j, "origin", xyz=" ".join(f"{v:.9g}" for v in b.position), rpy=" ".join(f"{v:.9g}" for v in b.rpy))
            ET.SubElement(j, "parent", link=self.world)
            ET.SubElement(j, "child", link=p + arm.base_link)
        ET.indent(robot)
        return '<?xml version="1.0"?>\n' + ET.tostring(robot, encoding="unicode") + "\n"

    def camera_info(self, name: str, t: float) -> dict:
        c = self.desc.cameras[name]
        return M.camera_info(c.intrinsics, c.width, c.height, t, _camera_frame(c.topic))


def _camera_frame(topic: str) -> str:
    """``/cam_wrist_l/image_raw/compressed`` -> ``cam_wrist_l`` (real frame id NOT PUBLIC)."""
    return topic.strip("/").split("/")[0]


# -- inbound handlers ---------------------------------------------------------------------
def _joint_command(side: str) -> Callable[[Any, dict], Future]:
    def handle(server, msg: dict) -> Future:
        data = M.parse_float64_multi_array(msg)
        if data.size < 6:
            raise ValueError(f"{joint_command_topic(side)} needs [joint1..joint6, finger_joint1], got {data.size} values")
        q, g = data[:6].copy(), (float(data[6]) if data.size > 6 else None)

        def apply() -> None:
            c = server.arms[side]
            c.servo_joints(q)
            if g is not None:
                c.set_gripper(g)

        return server.call(apply)

    return handle


def _pose_command(side: str, with_gripper: bool) -> Callable[[Any, dict], Future]:
    def handle(server, msg: dict) -> Future:
        if with_gripper:
            p, g, frame = M.parse_commanded_ee_pose(msg)
        else:
            (p, frame, _), g = M.parse_pose_stamped(msg), None
        arm = server.desc.arms[side]
        if frame in ("", server.desc.world_frame):
            world = p
        elif frame == arm.prefix + arm.base_link:
            world = arm.base @ p
        else:
            raise ValueError(f"unsupported frame_id {frame!r} (use {server.desc.world_frame!r} or {arm.prefix + arm.base_link!r})")

        def apply() -> None:
            c = server.arms[side]
            c.servo_pose(world)
            if g is not None:
                c.set_gripper(g)

        return server.call(apply)

    return handle


# -- the table ---------------------------------------------------------------------------
def anvil_topics(desc: BenchDescription) -> list[TopicSpec]:
    """Every mirrored Anvil topic for this bench (cameras from ``desc.cameras[*].topic``)."""
    t: list[TopicSpec] = [
        # [D-query]; 500 Hz [E] docs/inference.md
        TopicSpec("/joint_states", "sensor_msgs/msg/JointState", "out", 500.0, lambda m, st, ts: m.joint_state(st, ts)),
        # rate of robot_state_publisher-style TF on the Devbox is NOT PUBLIC
        TopicSpec("/tf", "tf2_msgs/msg/TFMessage", "out", 100.0, lambda m, st, ts: m.tf(st, ts)),
        TopicSpec("/tf_static", "tf2_msgs/msg/TFMessage", "out", 0.0, lambda m, _, ts: m.tf_static(ts)),
        TopicSpec("/robot_description", "std_msgs/msg/String", "out", 0.0, lambda m, _, ts: M.string(m.urdf)),
    ]
    for s in ARM_SIDES:
        # /ee_pose_* rate NOT PUBLIC [D-query]
        t.append(TopicSpec(ee_pose_topic(s), COMMANDED_EE_POSE_TYPE, "out", 100.0, lambda m, st, ts, s=s: m.ee_pose(s, st, ts)))
    for s in ARM_SIDES:
        t.append(TopicSpec(joint_command_topic(s), "std_msgs/msg/Float64MultiArray", "in", handle=_joint_command(s)))  # [D-cmd]
        t.append(TopicSpec(commanded_ee_topic(s), COMMANDED_EE_POSE_TYPE, "in", handle=_pose_command(s, True)))  # [D-cmd]/[D-msg]
        # INFERRED: a PoseStamped here feeds the same IK as the Quest bridge [D-query]
        t.append(TopicSpec(f"/quest_teleop/{_SIDE_WORD[s]}_target_pose", "geometry_msgs/msg/PoseStamped", "in", handle=_pose_command(s, False)))
    for name, c in desc.cameras.items():
        frame = _camera_frame(c.topic)
        # sensor_msgs/CompressedImage, format "jpeg" [E] fake_hardware_node.py
        t.append(TopicSpec(c.topic, "sensor_msgs/msg/CompressedImage", "out", c.fps,
                           lambda m, f, ts, fr=frame: M.compressed_image(_jpeg(f), ts, fr), camera=name))
        t.append(TopicSpec(camera_info_topic(c.topic), "sensor_msgs/msg/CameraInfo", "out", c.fps,
                           lambda m, _, ts, n=name: m.camera_info(n, ts)))
    return t


def _jpeg(frame: CameraFrame, quality: int = 85) -> bytes:
    return M.encode_jpeg(frame.rgb, quality)
