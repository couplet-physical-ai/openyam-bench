"""Runway Praxis-1 (open-weight world action model, bimanual YAM checkpoint) on the OpenYAM bench.

The bridge server is tools/praxis/praxis_bridge.py (runs next to the model on a GPU box). ``PraxisPolicy`` maps the bench observation (3 cameras + 14-dim joint state)
to Praxis's YAM rig input and its 15 Hz Cartesian action chunks back to 14-dim joint targets.
"""

from .client import PraxisClient, health
from .policy import ChunkRecord, PraxisPolicy
from .rig import RigFrame, add_praxis_cameras, finger_from_grip, grip_from_finger, praxis_cameras, to_view

__all__ = ["PraxisPolicy", "PraxisClient", "ChunkRecord", "RigFrame", "add_praxis_cameras", "praxis_cameras", "grip_from_finger",
           "finger_from_grip", "to_view", "health"]
