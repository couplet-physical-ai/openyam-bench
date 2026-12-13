"""Native ROS 2 bridge: the same Anvil topic table as the rosbridge facade, over rclpy/DDS.

Use on a machine with ROS 2 Jazzy sourced (``source /opt/ros/jazzy/setup.bash``) to make the
twin appear on the ROS graph exactly like a Devbox (``ros2 topic echo /joint_states``,
``lerobot_control``'s inference node, rviz). Messages are built as dicts by
:mod:`openyam_bench.ros.topics` and filled with ``rosidl_runtime_py.set_message_fields``,
so both bridges publish identical content. Topics whose message package is not installed
(e.g. Anvil's ``CommandedEEPose``, package NOT PUBLIC) are skipped with a warning.
"""

from __future__ import annotations

import logging
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from typing import Any

from ..server.core import BenchServer, Plugin
from ..types import CameraFrame, RobotState
from .topics import RateGate, RobotModel, TopicSpec, anvil_topics

log = logging.getLogger("openyam_bench.ros2")

__all__ = ["Ros2Bridge"]


class Ros2Bridge(Plugin):
    def __init__(self, node_name: str = "openyam_bench", *, wall_clock: bool = True):
        try:
            import rclpy  # noqa: F401
            import rosidl_runtime_py  # noqa: F401
        except ImportError as e:
            raise ImportError(
                "Ros2Bridge needs ROS 2 (rclpy + rosidl_runtime_py): source /opt/ros/jazzy/setup.bash "
                "in a Python matching ROS (3.12 on Jazzy), or use RosbridgeFacade, which needs no ROS"
            ) from e
        self.node_name = node_name
        self.wall_clock = wall_clock
        self.server: BenchServer | None = None
        self.model: RobotModel | None = None
        self._node: Any = None
        self._executor: Any = None
        self._pubs: dict[str, tuple[TopicSpec, type, Any]] = {}
        self._subs: list[Any] = []
        self._gate = RateGate()
        self._cam_subs: dict[str, int] = {}
        self._encoder = ThreadPoolExecutor(max_workers=1, thread_name_prefix="openyam-ros2-jpeg")
        self._encoding: set[str] = set()
        self._thread: threading.Thread | None = None

    def start(self, server: BenchServer) -> None:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message

        self.server, self.model = server, RobotModel(server.desc)
        if not rclpy.ok():
            rclpy.init()
        node = self._node = rclpy.create_node(self.node_name)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for spec in anvil_topics(server.desc):
            try:
                cls = get_message(spec.type)
            except (AttributeError, ModuleNotFoundError, ValueError):
                log.warning("skipping %s: message type %s is not installed", spec.name, spec.type)
                continue
            if spec.direction == "in":
                self._subs.append(node.create_subscription(cls, spec.name, lambda m, s=spec: self._on_command(s, m), 10))
                continue
            qos = latched if spec.latched else (qos_profile_sensor_data if spec.camera else 10)
            pub = node.create_publisher(cls, spec.name, qos)
            self._pubs[spec.name] = (spec, cls, pub)
            if spec.latched:
                pub.publish(self._msg(cls, spec.build(self.model, None, self._stamp(server.backend.now()))))
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True, name="openyam-ros2")
        self._thread.start()

    def on_tick(self, server: BenchServer, state: RobotState, commands) -> None:
        stamp = self._stamp(state.t)
        wanted = set()
        for name, (spec, cls, pub) in self._pubs.items():
            if spec.latched or pub.get_subscription_count() == 0:
                continue
            if spec.camera:
                wanted.add(spec.camera)
            elif self._gate.due(name, spec.rate_hz, state.t):
                pub.publish(self._msg(cls, spec.build(self.model, state, stamp)))
        for cam in wanted - self._cam_subs.keys():
            spec = next(s for s, _, _ in self._pubs.values() if s.camera == cam)
            self._cam_subs[cam] = server.subscribe_camera(cam, spec.rate_hz, False, lambda f, s=spec: self._on_frame(s, f))
        for cam in set(self._cam_subs) - wanted:
            server.unsubscribe(self._cam_subs.pop(cam))

    def close(self) -> None:
        if self._executor is not None:
            self._executor.shutdown()
        if self._node is not None:
            self._node.destroy_node()
        self._encoder.shutdown(wait=False)

    # ------------------------------------------------------------------ internals
    def _stamp(self, t: float) -> float:
        return time.time() if self.wall_clock else t

    @staticmethod
    def _msg(cls: type, d: dict) -> Any:
        from rosidl_runtime_py.set_message import set_message_fields

        m = cls()
        set_message_fields(m, d)
        return m

    def _on_frame(self, spec: TopicSpec, frame: CameraFrame) -> None:
        """Control thread: JPEG-encode off-thread, dropping frames while the encoder is busy."""
        if spec.name in self._encoding:
            return
        self._encoding.add(spec.name)
        _, cls, pub = self._pubs[spec.name]
        stamp = self._stamp(frame.t)

        def work() -> None:
            try:
                pub.publish(self._msg(cls, spec.build(self.model, frame, stamp)))
            except Exception:  # noqa: BLE001
                log.exception("camera %s publish failed", spec.camera)
            finally:
                self._encoding.discard(spec.name)

        self._encoder.submit(work)

    def _on_command(self, spec: TopicSpec, msg: Any) -> None:
        from rosidl_runtime_py.convert import message_to_ordereddict

        try:
            fut = spec.handle(self.server, message_to_ordereddict(msg))
        except Exception as e:  # noqa: BLE001
            log.error("%s: %s", spec.name, e)
            return
        fut.add_done_callback(lambda f: f.exception() and log.error("%s: %s", spec.name, f.exception()))
