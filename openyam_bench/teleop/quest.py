"""Quest 3S teleop over WebXR: a :class:`~openyam_bench.server.core.Plugin` adding protocol ops.

Anvil's kit streams controller poses at 90 Hz from a private native APK over TCP through the
USB-ADB bridge (protocol not public). Here the Quest Browser runs ``/teleop`` (WebXR, served
by the bench server on the same port) and streams ``teleop.quest`` requests instead. The
behaviour mirrors Anvil's documented controls (docs.anvil.bot user-guides/controlling-the-robots):

- grip (squeeze) = clutch: while held the TCP mirrors the controller motion; release to
  reposition the controller freely (:class:`~openyam_bench.teleop.mapping.ClutchMapper`)
- trigger = gripper (pressed closes, released opens; analog here)
- A / B (right controller) = start / stop episode recording; Y (left) = re-home
- ``controllers`` = Anvil's per-arm ``vr_controller: left/right``; ``scale`` =
  ``TELEOP_POSITION_SCALE`` (1.0)

The controller pose "transformed into robot space" is the arm's TCP target (``last_targets``,
what a ROS bridge publishes as ``/quest_teleop/{left,right}_target_pose`` for
``follower_{l,r}_hand_tcp``); IK then turns it into joint commands (``servo_pose``).

NO LIMITS (CONTRACT): targets and gripper values are applied exactly as computed.
"""

from __future__ import annotations

import asyncio
import logging
import time
from typing import Any

from ..description import ARM_SIDES
from ..geometry import Pose
from ..server.core import BenchServer, Plugin
from .mapping import ClutchMapper, WebXRFrame, gripper_position

__all__ = ["QuestTeleop"]

log = logging.getLogger("openyam_bench.teleop.quest")

_BUTTON_ACTIONS = {("right", "a"): "record_start", ("right", "b"): "record_stop", ("left", "y"): "home"}


class QuestTeleop(Plugin):
    """Registers ``teleop.quest`` (one controller sample) and ``teleop.status``.

    ``teleop.quest`` args: ``{"left": {"pose": [x,y,z,qx,qy,qz,qw] (WebXR local-floor),
    "grip": 0..1, "trigger": 0..1, "buttons": {"a","b","x","y": bool}}, "right": {...},
    "t": client time}``. A missing or null ``pose`` means the controller is not tracked.
    """

    def __init__(
        self,
        *,
        scale: float = 1.0,
        controllers: dict[str, str] | None = None,
        frame: WebXRFrame | None = None,
        record_root: str | None = None,
        task: str = "",
        clutch_threshold: float = 0.5,
    ):
        self.scale = scale
        self.controllers = dict(controllers or {s: s for s in ARM_SIDES})  # arm -> vr_controller
        self.frame = frame or WebXRFrame()
        self.record_root = record_root
        self.task = task
        self.clutch_threshold = clutch_threshold
        self.mappers = {s: ClutchMapper(scale=scale, align=self.frame.R) for s in ARM_SIDES}
        self.last_targets: dict[str, Pose] = {}  # arm -> TCP target (world), for /quest_teleop/*_target_pose
        self.last_controller_poses: dict[str, Pose] = {}  # controller -> pose in world axes
        self.server: BenchServer | None = None
        self._grippers: dict[str, float] = {}
        self._buttons: dict[tuple[str, str], bool] = {}
        self._frames = 0
        self._rate = 0.0
        self._last_rx: float | None = None
        self._last_event: dict[str, Any] | None = None
        self._tasks: set[asyncio.Task] = set()

    # ------------------------------------------------------------------ plugin hooks
    def start(self, server: BenchServer) -> None:
        self.server = server
        server.extra_ops["teleop.quest"] = self._op_quest
        server.extra_ops["teleop.status"] = self._op_status

    def close(self) -> None:
        for t in list(self._tasks):
            t.cancel()

    # ------------------------------------------------------------------ ops
    async def _op_quest(self, net, conn, left: dict | None = None, right: dict | None = None, t: float | None = None, **_) -> dict:
        rx = time.monotonic()
        if self._last_rx is not None and rx > self._last_rx:
            self._rate += 0.1 * (1.0 / (rx - self._last_rx) - self._rate)
        self._last_rx = rx
        self._frames += 1
        samples = {"left": left or {}, "right": right or {}}
        self._handle_buttons(net, conn, samples)
        result = await net._call(lambda: self._apply(samples))
        result["t"] = t
        result["server_ms"] = (time.monotonic() - rx) * 1000.0
        return result

    async def _op_status(self, net, conn, **_) -> dict:
        age = None if self._last_rx is None else time.monotonic() - self._last_rx
        return {
            "engaged": {s: m.engaged for s, m in self.mappers.items()},
            "targets": {s: p.to_list() for s, p in self.last_targets.items()},
            "gripper": dict(self._grippers),
            "controllers": dict(self.controllers),
            "scale": self.scale,
            "frames": self._frames,
            "rate_hz": self._rate,
            "last_frame_age_s": age,
            "recording_root": self.record_root,
            "last_event": self._last_event,
        }

    # ------------------------------------------------------------------ control thread
    def _apply(self, samples: dict[str, dict]) -> dict:
        srv = self.server
        assert srv is not None
        state = srv.state
        for hand, d in samples.items():
            if d.get("pose") is not None:
                self.last_controller_poses[hand] = self.frame.pose(d["pose"])
        for arm, hand in self.controllers.items():
            d = samples.get(hand) or {}
            ctrl = srv.arms[arm]
            pose = Pose.from_list(d["pose"]) if d.get("pose") is not None else None
            clutch = float(d.get("grip", 0.0)) >= self.clutch_threshold
            target = self.mappers[arm].update(clutch, pose, state.arm(arm).tcp)
            if target is not None:
                ctrl.servo_pose(target)
                self.last_targets[arm] = target
            if d.get("trigger") is not None:
                g = gripper_position(float(d["trigger"]), ctrl.desc.gripper)
                if self._grippers.get(arm) is None or abs(g - self._grippers[arm]) > 1e-4:
                    ctrl.set_gripper(g)
                    self._grippers[arm] = g
        return {
            "engaged": {s: m.engaged for s, m in self.mappers.items()},
            "gripper": dict(self._grippers),
        }

    # ------------------------------------------------------------------ buttons (network loop)
    def _handle_buttons(self, net, conn, samples: dict[str, dict]) -> None:
        for hand, d in samples.items():
            for name, pressed in (d.get("buttons") or {}).items():
                key = (hand, str(name).lower())
                was, self._buttons[key] = self._buttons.get(key, False), bool(pressed)
                action = _BUTTON_ACTIONS.get(key)
                if pressed and not was and action is not None:
                    task = asyncio.ensure_future(self._button_action(action, net, conn))
                    self._tasks.add(task)
                    task.add_done_callback(self._tasks.discard)

    async def _button_action(self, action: str, net, conn) -> None:
        event: dict[str, Any] = {"type": "teleop", "action": action, "ok": True}
        try:
            if action == "home":
                # a still-held grip must not fight the homing motion (mappers live on the control thread)
                await net._call(lambda: [m.reset() for m in self.mappers.values()])
                event["result"] = await net.op_robot_home(conn, wait=False)
            elif self.record_root is None:
                event.update(ok=False, error="recording disabled: QuestTeleop(record_root=...) not set")
            elif action == "record_start":
                event["result"] = await net.op_record_start(conn, root=self.record_root, task=self.task)
            else:
                event["result"] = await net.op_record_stop(conn)
        except asyncio.CancelledError:
            raise
        except Exception as e:  # noqa: BLE001
            log.warning("teleop %s failed: %s", action, e)
            event.update(ok=False, error=f"{type(e).__name__}: {e}")
        self._last_event = {k: v for k, v in event.items() if k != "result"}
        if self.server is not None:
            self.server.emit(event)
