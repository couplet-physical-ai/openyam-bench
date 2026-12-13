"""Teleoperation front ends: terminal keyboard, 3Dconnexion SpaceMouse, Quest 3S (WebXR).

- :func:`run_keyboard` / :func:`run_spacemouse` drive a connected :class:`~openyam_bench.Bench`.
- :class:`QuestTeleop` is a server plugin: ``BenchServer(..., plugins=[QuestTeleop()])``, then
  open ``http://<server>:8765/teleop`` in the Quest Browser (see that page for setup).
- :mod:`.mapping` holds the pure clutch / frame / gripper math shared by all of them.
"""

from .keyboard import KeyboardTeleop, run_keyboard
from .mapping import ClutchMapper, WebXRFrame, gripper_position
from .quest import QuestTeleop
from .spacemouse import SpaceMouseTeleop, run_spacemouse

__all__ = [
    "ClutchMapper",
    "WebXRFrame",
    "gripper_position",
    "KeyboardTeleop",
    "run_keyboard",
    "SpaceMouseTeleop",
    "run_spacemouse",
    "QuestTeleop",
]
