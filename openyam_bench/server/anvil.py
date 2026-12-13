"""``anvil`` backend: the REAL OpenYAM bench, through the Devbox's rosbridge (ws://<devbox>:9090).

``openyam_bench.connect("anvil://<devbox-ip>")`` runs an in-process :class:`BenchServer` on
this backend, so the SDK, planners, IK, recorder and policy runner are the very same code
as on the twin. Everything above the backend runs here, on your machine; the Devbox only
sees the standard Anvil topics:

- reads ``/joint_states`` (indexed by name: ``follower_{l,r}_{joint1..6,finger_joint1}``),
  ``/ee_pose_{left,right}`` (TCP in ``world``) and, on demand, ``/cam_<name>/image_raw/compressed``
- writes ``/follower_{l,r}_forward_position_controller/commands`` (Float64MultiArray
  ``[joint1..joint6, finger_joint1]``, absolute rad + gripper m) only when that arm's
  command changes: ros2_control forward controllers hold the last command, and an idle SDK
  must not fight Quest teleop or another publisher.

Commands are sent exactly as planned: no clamps, rate limits or e-stops here (CONTRACT: no
limits in the server). Anvil itself "imposes minimal safety constraints over robot movement
when the system is being controlled programmatically" ([D-cmd]); safety is the caller's job.

Devbox setup (sources: docs/anvil-interface.md, anvil-loader @6851ec7 = [L], docs.anvil.bot = [D-*]):

1. Log in to the Devbox (the default account from Anvil's docs), ``cd ~/anvil-loader`` ([D-start]).
2. In ``.env.config`` pick a forward-position config, e.g.
   ``ARMS_CONTROL_CONFIG_FILE=openyam_quest_teleop.yaml`` or ``openyam_inference.yaml``
   (``control_mode: follower_arms_forward_position_control``; leader-follower mode ignores
   these command topics, [D-ik]/[L] ``config/``). When scripting, ``ENABLE_VR_TELEOP=false``
   is recommended so the Quest bridge does not publish competing commands ([L] ``.env.config``).
3. ``docker compose up``; the arms home ([D-start]). The ``ros2`` container uses
   ``network_mode: host`` and the web app reaches it at ``ws://...:9090`` ([L]
   ``docker-compose.yml`` L18-50, L63), the rosbridge port this backend uses (rosbridge v2
   JSON is INFERRED, docs/anvil-interface.md section 1.1). Open TCP 9090 to your machine.
4. ``ROS_DOMAIN_ID`` / RMW / CycloneDDS settings do not matter: rosbridge is plain
   WebSocket, no DDS discovery crosses the network ([L] ``.env.config``).
5. ``yam.connect("anvil://<devbox-ip>")`` (or ``anvil://<ip>:<port>``).

Unknowns: the real ``/joint_states`` order (handled: by name), whether ``/ee_pose_*`` is
published on every build (falls back to model FK), the mast camera's topic
(``OPENYAM_TOP_CAMERA``), and the gripper torque, which only the Devbox config sets
(``gripper_feedforward_torque``), so ``ArmCommand.gripper_torque`` is not transmitted.
"""

from __future__ import annotations

import logging
import threading
import time

import numpy as np

from ..description import ARM_SIDES, BenchDescription
from ..geometry import Pose
from ..ros import messages as M
from ..ros.rosbridge_client import RosbridgeClient
from ..ros.topics import ee_pose_topic, joint_command_topic
from ..types import CameraFrame
from .backend import ArmCommand, Backend, JointReading

log = logging.getLogger("openyam_bench.anvil")

__all__ = ["AnvilBackend"]


class AnvilBackend(Backend):
    """Drive the real bench over rosbridge. ``control_hz`` = rate of the local control loop."""

    kind = "anvil"
    # velocity is integrated into position targets by the shared controller; no effort/depth
    capabilities = frozenset({"velocity"})

    def __init__(self, description: BenchDescription, host: str, port: int = 9090, control_hz: float = 100.0,
                 connect_timeout: float = 10.0, camera_timeout: float = 5.0):
        super().__init__(description)
        description.control_hz = float(control_hz)
        description.simulated = False
        description.backend = self.kind
        for c in description.cameras.values():
            c.depth = False  # real modules are RGB-only MJPEG ([D-cam])
        self.url = f"ws://{host}:{port}"
        self.connect_timeout = connect_timeout
        self.camera_timeout = camera_timeout
        self.client = RosbridgeClient(self.url)
        self._lock = threading.Lock()
        self._joints: dict[str, tuple[float, float, float]] = {}
        self._have_joints = threading.Event()
        self._ee: dict[str, Pose] = {}
        self._cams: dict[str, tuple[float, bytes] | None] = {}  # name -> (t, jpeg)
        self._cam_events: dict[str, threading.Event] = {}
        self._decoded: dict[str, tuple[float, np.ndarray]] = {}
        self._sent: dict[str, np.ndarray] = {}
        self._next_tick = 0.0

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> None:
        c = self.client
        try:
            c.connect(self.connect_timeout)
        except ConnectionError:
            c.close()
            raise
        c.subscribe("/joint_states", "sensor_msgs/msg/JointState", self._on_joints)
        for s in ARM_SIDES:
            c.subscribe(ee_pose_topic(s), None, lambda m, s=s: self._on_ee(s, m))  # custom type: let the Devbox name it
            c.advertise(joint_command_topic(s), "std_msgs/msg/Float64MultiArray")
        if not self._have_joints.wait(self.connect_timeout):
            c.close()
            raise RuntimeError(f"no /joint_states from {self.url} within {self.connect_timeout:.0f} s: is the Anvil stack up (docker compose up)?")
        missing = [n for s in ARM_SIDES for n in self.description.arms[s].ros_joint_names if n not in self._joints]
        if missing:
            c.close()
            raise RuntimeError(f"/joint_states from {self.url} lacks {missing} (got {sorted(self._joints)})")
        self._next_tick = time.monotonic()

    def close(self) -> None:
        self.client.close()

    def now(self) -> float:
        return time.monotonic()

    # ------------------------------------------------------------------ joints
    def _on_joints(self, msg: dict) -> None:
        js = M.parse_joint_state(msg)
        with self._lock:
            self._joints.update(js)
        self._have_joints.set()

    def _on_ee(self, side: str, msg: dict) -> None:
        p, _, frame = M.parse_commanded_ee_pose(msg)
        if frame in ("", self.description.world_frame):
            self._ee[side] = p

    def read(self) -> dict[str, JointReading]:
        with self._lock:
            j = dict(self._joints)
        out = {}
        for s in ARM_SIDES:
            a = self.description.arms[s]
            v = np.array([j[a.prefix + n] for n in a.joint_names])
            g = j[a.prefix + a.gripper.joint]
            out[s] = JointReading(v[:, 0].copy(), v[:, 1].copy(), v[:, 2].copy(), g[0], g[1], g[2])
        return out

    def write(self, commands: dict[str, ArmCommand]) -> None:
        for s, cmd in commands.items():
            data = np.concatenate([np.asarray(cmd.q, dtype=float), [float(cmd.gripper_q)]])
            last = self._sent.get(s)
            self._sent[s] = data
            if last is None or np.array_equal(last, data):  # first tick = measured state: never sent
                continue
            self.client.publish(joint_command_topic(s), M.float64_multi_array(data))

    def tick(self) -> None:
        self._next_tick += self.dt
        delay = self._next_tick - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        elif delay < -self.dt:  # fell behind: re-phase instead of bursting
            self._next_tick = time.monotonic()

    def tcp_world(self, side: str, q: np.ndarray) -> Pose | None:
        return self._ee.get(side)

    # ------------------------------------------------------------------ cameras
    def read_camera(self, name: str, depth: bool = False) -> CameraFrame:
        cd = self.description.cameras.get(name)
        if cd is None:
            raise KeyError(name)
        if name not in self._cam_events:
            self._cam_events[name] = threading.Event()
            self.client.subscribe(cd.topic, "sensor_msgs/msg/CompressedImage", lambda m, n=name: self._on_image(n, m))
        if not self._cam_events[name].wait(self.camera_timeout):
            raise TimeoutError(f"no image on {cd.topic} from {self.url} within {self.camera_timeout:.0f} s")
        with self._lock:
            t, jpeg = self._cams[name]
        cached = self._decoded.get(name)
        if cached is None or cached[0] != t:
            cached = (t, M.decode_jpeg(jpeg))
            self._decoded[name] = cached
        rgb = cached[1]
        h, w = rgb.shape[:2]
        K = cd.intrinsics.copy()
        K[0] *= w / cd.width  # the Devbox may stream another resolution than described
        K[1] *= h / cd.height
        return CameraFrame(name=name, t=t, rgb=rgb, depth=None, K=K, pose=Pose.identity())

    def _on_image(self, name: str, msg: dict) -> None:
        data = M.message_bytes(msg.get("data", b""))
        with self._lock:
            self._cams[name] = (time.monotonic(), data)
        self._cam_events[name].set()
