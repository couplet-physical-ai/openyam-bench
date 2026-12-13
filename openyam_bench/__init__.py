"""openyam_bench: one interface for the Anvil Robotics OpenYAM bimanual bench.

The same code drives the Isaac Sim digital twin and the real robot::

    import openyam_bench as yam

    bench = yam.connect("gpu-box")            # or "anvil://<devbox-ip>" for the real robot
    bench.home()
    bench.left.move_to(bench.left.tcp.translated(dz=-0.05))
    bench.right.gripper.close(torque=0.8)
    frame = bench.cameras.top.read()

See docs/quickstart.md and docs/api.md.
"""

from ._version import __version__
from .client import Arm, AsyncBench, Bench, Camera, Gripper, Motion, connect, connect_async
from .control.trajectory import Trajectory
from .description import BenchDescription
from .geometry import Pose
from .protocol import PROTOCOL, RemoteError
from .types import ArmState, CameraFrame, GripperState, PropState, RobotState

__all__ = [
    "__version__",
    "connect",
    "connect_async",
    "Bench",
    "AsyncBench",
    "Arm",
    "Gripper",
    "Camera",
    "Motion",
    "Pose",
    "Trajectory",
    "RobotState",
    "ArmState",
    "GripperState",
    "CameraFrame",
    "PropState",
    "BenchDescription",
    "RemoteError",
    "PROTOCOL",
]
