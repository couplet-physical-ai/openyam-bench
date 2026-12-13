"""ROS compatibility: the bench speaks Anvil's Devbox topics.

- :class:`RosbridgeFacade` - server plugin serving the Anvil topic set over rosbridge v2
  (``ws://<host>:9090``), no ROS install needed
- :class:`Ros2Bridge` - the same table over native ROS 2 (needs rclpy, Jazzy)
- :class:`RosbridgeClient` - small rosbridge v2 client (used by the ``anvil`` backend)
- :mod:`.topics` - the one topic table; :mod:`.messages` - message dict builders/parsers
"""

from .rclpy_bridge import Ros2Bridge
from .rosbridge_client import RosbridgeClient, ServiceError
from .rosbridge_server import RosbridgeFacade
from .topics import RobotModel, TopicSpec, anvil_topics

__all__ = ["RosbridgeFacade", "Ros2Bridge", "RosbridgeClient", "ServiceError", "RobotModel", "TopicSpec", "anvil_topics"]
