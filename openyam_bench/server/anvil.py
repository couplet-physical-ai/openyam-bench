"""``anvil`` backend, LEGACY stack: the real OpenYAM bench through the Devbox's rosbridge (ws://<devbox>:9090).

Anvil moved its software to the ``anvil-robotics`` SDK + ``anvil-web`` app in late November 2026 and now files the
ROS 2 stack under "Legacy Software Reference" (docs.anvil.bot). A Devbox still running anvil-loader (``docker compose
up``) is driven by this backend; a Devbox on the current stack by :class:`~openyam_bench.server.anvil_web.AnvilWebBackend`.
:func:`openyam_bench.doctor.load_backend` picks one from the doctor's config; ``openyam_bench.connect("anvil://<ip>")``
still means this one.

``connect("anvil://<devbox-ip>")`` runs an in-process :class:`BenchServer` on this backend, so the SDK, planners,
IK, recorder and policy runner are the very same code as on the twin. The Devbox only sees the standard Anvil topics:

- reads ``/joint_states`` (indexed by name: ``follower_{l,r}_{joint1..6,finger_joint1}``),
  ``/ee_pose_{left,right}`` (TCP in ``world``) and every described camera's ``/cam_<name>/image_raw/compressed``
  (subscribed at start, throttled to ``camera_hz``, decoded on demand off the control thread)
- writes ``/follower_{l,r}_forward_position_controller/commands`` (Float64MultiArray
  ``[joint1..joint6, finger_joint1]``, absolute rad + gripper m) only when that arm's
  command changes: ros2_control forward controllers hold the last command, and an idle SDK
  must not fight Quest teleop or another publisher. Nothing is published on connection or
  reconnection: the first command after either is the measured state and is never sent, and
  nothing queued during a drop is replayed.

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
5. ``yam.connect("anvil://<devbox-ip>")`` (or ``anvil://<ip>:<port>``), or the portal with the doctor's config.

Unknowns: the real ``/joint_states`` order (handled: by name), whether ``/ee_pose_*`` is
published on every build (falls back to model FK), the mast camera's topic (the doctor maps it;
``OPENYAM_TOP_CAMERA`` for plain ``connect``), and the gripper torque, which only the Devbox config sets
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
from .anvil_common import CameraCache
from .backend import ArmCommand, Backend, JointReading

log = logging.getLogger("openyam_bench.anvil")

__all__ = ["AnvilBackend"]


class AnvilBackend(Backend):
    """Drive the real bench over rosbridge. ``control_hz`` = rate of the local control loop.

    ``cameras`` maps described camera names to the topics to read (default: each description's ``topic``).
    ``camera_hz`` throttles each camera subscription on the Devbox side (bandwidth only; 0 = every frame).
    """

    kind = "anvil"
    interface = "rosbridge"
    # velocity is integrated into position targets by the shared controller; no effort/depth
    capabilities = frozenset({"velocity"})

    def __init__(self, description: BenchDescription, host: str, port: int = 9090, control_hz: float = 100.0,
                 connect_timeout: float = 10.0, camera_timeout: float = 5.0, cameras: dict[str, str] | None = None,
                 camera_hz: float = 30.0):
        super().__init__(description)
        description.control_hz = float(control_hz)
        description.simulated = False
        description.backend = self.kind
        for name, c in description.cameras.items():
            c.depth = False  # real modules are RGB-only MJPEG ([D-cam])
            if cameras and cameras.get(name):
                c.topic = cameras[name]
        self.host, self.port = host, int(port)
        self.url = f"ws://{_url_host(host)}:{int(port)}"
        self.connect_timeout = connect_timeout
        self.camera_timeout = camera_timeout  # kept for callers; reads never wait any more
        self.camera_hz = float(camera_hz)
        self.client = RosbridgeClient(self.url, on_connect=self._on_connect, on_disconnect=self._on_disconnect)
        self._lock = threading.Lock()
        self._joints: dict[str, tuple[float, float, float]] = {}
        self._joints_t = 0.0  # time.monotonic() of the last /joint_states
        self._joints_n = 0
        self._joints_stamp = -1.0
        self._have_joints = threading.Event()
        self._ee: dict[str, tuple[float, Pose]] = {}
        self._cams = CameraCache(list(description.cameras),
                                 {n: (c.width, c.height) for n, c in description.cameras.items()})
        self._topic_cam: dict[str, str] = {}
        self._sent: dict[str, np.ndarray] = {}
        self._dropped = 0  # commands that could not be handed to the socket (disconnected)
        self._next_tick = 0.0
        self._started = False

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> None:
        c = self.client
        try:
            c.connect(self.connect_timeout)
        except ConnectionError:
            c.close()
            raise
        self._cams.start()
        c.subscribe("/joint_states", "sensor_msgs/msg/JointState", self._on_joints)
        for s in ARM_SIDES:
            c.subscribe(ee_pose_topic(s), None, lambda m, s=s: self._on_ee(s, m))  # custom type: let the Devbox name it
        throttle = int(round(1000.0 / self.camera_hz)) if self.camera_hz > 0 else 0
        for name, cd in self.description.cameras.items():
            self._topic_cam[cd.topic] = name
            c.subscribe(cd.topic, "sensor_msgs/msg/CompressedImage", lambda m, n=name: self._on_image(n, m),
                        throttle_rate=throttle)
        for s in ARM_SIDES:
            c.advertise(joint_command_topic(s), "std_msgs/msg/Float64MultiArray")  # registers; publishes nothing
        if not self._have_joints.wait(self.connect_timeout):
            self.close()
            raise RuntimeError(f"no /joint_states from {self.url} within {self.connect_timeout:.0f} s: is the Anvil stack up (docker compose up)?")
        missing = [n for s in ARM_SIDES for n in self.description.arms[s].ros_joint_names if n not in self._joints]
        if missing:
            got = sorted(self._joints)
            self.close()
            raise RuntimeError(f"/joint_states from {self.url} lacks {missing} (got {got})")
        self._next_tick = time.monotonic()
        self._started = True

    def close(self) -> None:
        self.client.close()
        self._cams.close()

    def now(self) -> float:
        return time.monotonic()

    def _on_connect(self) -> None:
        # a (re)connection starts from scratch: nothing cached from before it is served or compared against
        with self._lock:
            self._sent.clear()

    def _on_disconnect(self) -> None:
        with self._lock:
            self._sent.clear()
            self._ee.clear()
        self._cams.reset()

    # ------------------------------------------------------------------ joints
    def _on_joints(self, msg: dict) -> None:
        js = M.parse_joint_state(msg)
        stamp = M.to_seconds((msg.get("header") or {}).get("stamp") or {})
        with self._lock:
            self._joints.update(js)
            # fresh = a new sample: a republished message with the same header stamp is not new data
            if stamp == 0.0 or stamp != self._joints_stamp:
                self._joints_stamp = stamp
                self._joints_t = time.monotonic()
                self._joints_n += 1
        self._have_joints.set()

    def _on_ee(self, side: str, msg: dict) -> None:
        p, _, frame = M.parse_commanded_ee_pose(msg)
        if frame in ("", self.description.world_frame):
            with self._lock:
                self._ee[side] = (time.monotonic(), p)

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
            with self._lock:
                last = self._sent.get(s)
                self._sent[s] = data
            if last is None or np.array_equal(last, data):  # first tick (after any (re)connect) = measured state: never sent
                continue
            if not self.client.publish(joint_command_topic(s), M.float64_multi_array(data)):
                self._dropped += 1

    def tick(self) -> None:
        self._next_tick += self.dt
        delay = self._next_tick - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        elif delay < -self.dt:  # fell behind: re-phase instead of bursting
            self._next_tick = time.monotonic()

    def tcp_world(self, side: str, q: np.ndarray) -> Pose | None:
        with self._lock:
            got = self._ee.get(side)
        return None if got is None else got[1]

    # ------------------------------------------------------------------ cameras
    def read_camera(self, name: str, depth: bool = False) -> CameraFrame:
        """Newest frame of camera ``name``; never waits (raises ``TimeoutError`` while none has arrived)."""
        cd = self.description.cameras.get(name)
        if cd is None:
            raise KeyError(name)
        return self._cams.frame(cd, cd.topic)

    def latest_jpeg(self, name: str) -> tuple[float, int, bytes] | None:
        """``(t_monotonic, seq, jpeg)`` of camera ``name``'s newest frame, undecoded; None before the first."""
        return self._cams.latest_jpeg(name)

    def _on_image(self, name: str, msg: dict) -> None:
        self._cams.put(name, M.message_bytes(msg.get("data", b"")))

    # ------------------------------------------------------------------ health
    def freshness(self) -> dict:
        """What this backend knows about how live its data is. Ages are seconds on this host's monotonic clock."""
        now = time.monotonic()
        with self._lock:
            jt, jn = self._joints_t, self._joints_n
            ee = {s: now - t for s, (t, _) in self._ee.items()}
        return {
            "interface": self.interface,
            "url": self.url,
            "connected": self.client.connected,
            "epoch": self.client.epoch,
            "state_age_s": (now - jt) if jt else None,
            "joints_age_s": (now - jt) if jt else None,
            "state_messages": jn,
            "ee_pose_age_s": ee,
            "cameras": {n: {**v, "source": self.description.cameras[n].topic} for n, v in self._cams.freshness(now).items()},
            "commands_dropped": self._dropped,
            # the legacy stack has no notion of who drives: commands go out while connected, and a reconnection is a
            # break (targets dropped, nothing replayed). It cannot see a Quest bridge publishing the same topics.
            "commandable": self.client.connected,
            "blocked_reason": None if self.client.connected else "rosbridge is not connected",
            "command_epoch": self.client.epoch,
            "error": None if self.client.connected else (self.client.last_error or "disconnected"),
        }


def _url_host(host: str) -> str:
    return f"[{host}]" if ":" in host and not host.startswith("[") else host
