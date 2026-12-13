"""Episode recording: LeRobotDataset v3.0 (as Anvil's ``mcap-convert`` writes it) and Anvil
Devbox MCAP sessions, from the bench server (:class:`Recorder`) or standalone writers."""

from .features import DEFAULT_FPS, ROBOT_TYPE, converter_config, lerobot_features, mcap_topics
from .lerobot_v3 import LeRobotV3Writer, letterbox

__all__ = [
    "ROBOT_TYPE",
    "DEFAULT_FPS",
    "lerobot_features",
    "mcap_topics",
    "converter_config",
    "LeRobotV3Writer",
    "AnvilMcapWriter",
    "Recorder",
    "letterbox",
]


def __getattr__(name: str):
    # lazy: mcap_writer needs mcap-ros2-support, recorder imports the server
    if name == "AnvilMcapWriter":
        from .mcap_writer import AnvilMcapWriter

        return AnvilMcapWriter
    if name == "Recorder":
        from .recorder import Recorder

        return Recorder
    raise AttributeError(name)
