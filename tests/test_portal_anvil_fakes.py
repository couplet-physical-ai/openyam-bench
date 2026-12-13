"""Local fake vendor endpoints for the hardware tests (no tests here).

- :class:`FakeAnvilWeb`: the parts of Anvil's web app (``anvil-web``, REST + WebSocket under ``/api/v1``) the doctor
  and :class:`~openyam_bench.server.anvil_web.AnvilWebBackend` use, shaped after anvil-web's Apache-2.0 source
  (``app.py``, ``stream.py``, ``camera_stream.py``, ``models.py``). FastAPI + uvicorn on 127.0.0.1, an OS-picked port.
  Every HTTP request and WebSocket message it receives is logged in ``requests`` / ``ws_messages`` so a test can prove
  that nothing but reads and the policy command path was sent.
- :func:`fake_rosbridge`: the legacy Devbox, the repo's own rosbridge facade over the mock bench.

Nothing here touches a real network beyond loopback.
"""

from __future__ import annotations

import asyncio
import io
import json
import socket
import threading
import time
from typing import Any

from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect  # dev extra; callers importorskip("fastapi")
from fastapi.responses import JSONResponse, Response

N_PER_ARM = 7  # joint_1..joint_6 + gripper


def _jpeg(color: tuple[int, int, int], size: tuple[int, int] = (64, 48)) -> bytes:
    from PIL import Image

    buf = io.BytesIO()
    Image.new("RGB", size, color).save(buf, format="JPEG", quality=80)
    return buf.getvalue()


class FakeAnvilWeb:
    """A fake anvil-web. Change ``robot``/``workcell``/``cameras`` or the knobs between probes:

    - ``frozen_state``: the loop stopped; every state carries the same ``t_ns`` (flushes still answer)
    - ``silent_state``: no state message at all
    - ``camera_frames``: {anvil camera name: "live" | "frozen" | "dead" | "error"}
    - ``driving``: who Anvil says drives the arms: "policy" (default), "teleop", or None (never handed to the policy)
    - ``refuse_command``: the 409 code ``POST /policy/command`` answers with, e.g. ``nothing_driving``
    - ``not_applied``: ``POST /policy/command`` answers 202 (taken while teleop drives, not applied)
    - ``apply_commands``: a joint command moves the fake arms to its target at once
    """

    def __init__(self, arms: tuple[str, ...] = ("left", "right"), cameras: list[dict] | None = None,
                 sides: tuple[str | None, ...] | None = None):
        self.lock = threading.Lock()
        self.arm_names = list(arms)
        n = N_PER_ARM * len(arms)
        self.q = [0.1 * (i % N_PER_ARM) + (0.01 if i >= N_PER_ARM else 0.0) for i in range(n)]
        self.grip_m = [None] * n
        for k in range(len(arms)):
            self.grip_m[k * N_PER_ARM + 6] = 0.06 + 0.01 * k
        self.system = {"anvil_version": "2.2.0", "backend_version": "2.2.0", "hostname": "anvil-devbox",
                       "python": "3.12.9", "platform": "Linux-6.8.0-rt-x86_64", "update": None}
        self.robot: dict[str, Any] = {
            "phase": "up", "homed": True, "sim": False, "hardware_unsupported": None, "cameras_unsupported": None,
            "active": "joint", "controllers": ["joint", "joint_trajectory", "ee_pose"], "faults": [],
            "unreachable_links": [], "error": None, "policy": None, "t_ns": 1,
        }
        self.workcell: dict[str, Any] = {
            "robot": {"arms": [{"name": a, "side": side, "bus": f"follower_{(side or a)[0]}", "role": "follower"}
                               for a, side in zip(arms, sides or arms, strict=True)]},
            "cameras": cameras if cameras is not None else [
                {"name": "pole_cam", "device": "/dev/v4l/by-id/usb-Anvil_pole", "role": "scene", "link": None},
                {"name": "left_wrist_cam", "device": "/dev/v4l/by-id/usb-Anvil_l", "role": "wrist", "link": "left_wrist_cam"},
                {"name": "right_wrist_cam", "device": "/dev/v4l/by-id/usb-Anvil_r", "role": "wrist", "link": "right_wrist_cam"},
            ],
        }
        self.frozen_state = False
        self.silent_state = False
        self.camera_frames: dict[str, str] = {}
        self.refuse_command: str | None = None
        self.not_applied = False  # answer 202 (teleop took over) before the robot topic says so
        self.apply_commands = True
        self.driving: str | None = "policy"  # the operator chose Policy in Anvil's app and pressed Activate
        self.requests: list[tuple[str, str, Any]] = []
        self.ws_messages: list[tuple[str, Any]] = []
        self.commands: list[dict] = []
        self._t_ns = 1_000_000_000
        self._jpegs: dict[str, bytes] = {}
        self._server = None
        self._thread: threading.Thread | None = None
        self.port = 0

    # ------------------------------------------------------------------ fixtures
    def urdf_joints(self) -> list[dict]:
        out = []
        for k, a in enumerate(self.arm_names):
            for j in range(N_PER_ARM):
                act = k * N_PER_ARM + j
                joint = f"joint_{j + 1}" if j < 6 else "gripper"
                if j < 6:
                    out.append({"name": f"{a}_joint{j + 1}", "actuator": act, "arm": a, "joint": joint,
                                "scale": 1.0, "offset": 0.0, "tau_max_nm": 28.0 if j < 3 else 10.0,
                                "travel_rad": [-3.0, 3.0]})
                else:
                    out.append({"name": f"{a}_finger_joint1", "actuator": act, "arm": a, "joint": joint,
                                "scale": 0.0175, "offset": 0.0, "tau_max_nm": 10.0, "travel_rad": [-0.1, 2.9]})
                    out.append({"name": f"{a}_finger_joint2", "actuator": act, "arm": a, "joint": joint,
                                "scale": -0.0175, "offset": 0.0, "tau_max_nm": 10.0, "travel_rad": [-0.1, 2.9]})
        return out

    def state(self) -> dict:
        with self.lock:
            if not self.frozen_state:
                self._t_ns += 5_000_000
            n = len(self.q)
            return {"t_ns": self._t_ns, "data": {
                "q": list(self.q), "qd": [0.0] * n, "tau": [0.05] * n, "grip_m": list(self.grip_m),
                "active": self.robot.get("active"), "achieved_hz": 500.0}}

    def robot_status(self) -> dict:
        with self.lock:
            r = dict(self.robot)
            live = r["phase"] in ("up", "homing", "estopped", "burning_in")
            r["q_rad"] = list(self.q) if live else None
            if self.driving:
                r["policy"] = {"driving": self.driving, "client": None, "controller": "joint",
                               "commands": len(self.commands), "blocked": 0, "since_last_sent_s": None, "paused": False}
            return r

    def jpeg(self, name: str) -> bytes:
        if name not in self._jpegs:
            k = sum(map(ord, name)) % 200
            self._jpegs[name] = _jpeg((k, 255 - k, 90), (64 + 16 * (len(name) % 3), 48))
        return self._jpegs[name]

    def mutating_requests(self) -> list[tuple[str, str, Any]]:
        return [r for r in self.requests if r[0] not in ("GET", "HEAD", "OPTIONS")]

    # ------------------------------------------------------------------ app
    def app(self):
        app = FastAPI()
        fake = self

        def err(status: int, code: str, message: str) -> JSONResponse:
            return JSONResponse(status_code=status, content={"code": code, "message": message})

        @app.middleware("http")
        async def log_requests(request: Request, call_next):
            body = await request.body()
            try:
                parsed = json.loads(body) if body else None
            except ValueError:
                parsed = body
            with fake.lock:
                fake.requests.append((request.method, request.url.path, parsed))
            return await call_next(request)

        @app.get("/api/v1/system")
        def system():
            return fake.system

        @app.get("/api/v1/robot")
        def robot():
            return fake.robot_status()

        @app.get("/api/v1/workcell")
        def workcell():
            return fake.workcell

        @app.get("/api/v1/workcell/urdf/joints")
        def joints():
            return fake.urdf_joints()

        @app.get("/api/v1/cameras")
        def cameras():
            out = []
            for c in fake.workcell["cameras"]:
                mode = fake.camera_frames.get(c["name"], "live")
                out.append({"name": c["name"], "device": c.get("device"), "link": c.get("link"),
                            "error": "the device stopped delivering frames" if mode in ("dead", "error") else None,
                            "achieved_fps": 30.0 if mode == "live" else 0.0, "width_px": 64, "height_px": 48})
            return out

        @app.get("/api/v1/cameras/{name}/frame")
        def frame(name: str):
            return Response(fake.jpeg(name), media_type="image/jpeg")

        @app.put("/api/v1/driving")
        async def driving(request: Request):
            body = await request.json()
            if fake.robot["phase"] != "up":
                return err(409, "no_robot", "the robot is not up")
            if not fake.robot.get("homed"):
                return err(409, "not_homed", "home the robot first")
            fake.driving = body.get("by")
            return {"driving": fake.driving, "client": None, "controller": None, "commands": 0, "blocked": 0,
                    "since_last_sent_s": None, "paused": False}

        @app.post("/api/v1/policy/command")
        async def command(request: Request):
            body = await request.json()
            if fake.robot["phase"] == "estopped":
                return err(409, "estopped", "released first")
            if fake.refuse_command:
                return err(409, fake.refuse_command, "refused by the fake")
            if fake.driving is None:
                return err(409, "no_policy", "the policy was never handed the arms")
            if fake.driving != "policy" or fake.not_applied:
                return JSONResponse(status_code=202, content={"driving": "teleop", "message": "teleop has the arms"})
            n = len(fake.q)
            if body.get("controller") != "joint" or len(body.get("q_rad") or []) != n or len(body.get("grips") or []) != len(fake.arm_names):
                return err(422, "invalid", f"expected {n} q_rad and {len(fake.arm_names)} grips")
            with fake.lock:
                fake.commands.append(body)
                if fake.apply_commands:
                    for i, v in enumerate(body["q_rad"]):
                        if i % N_PER_ARM != 6:
                            fake.q[i] = float(v)
                    for k, g in enumerate(body["grips"]):
                        if g is not None:
                            fake.grip_m[k * N_PER_ARM + 6] = float(g["opening_m"])
            return Response(status_code=204)

        @app.websocket("/api/v1/stream")
        async def stream(ws: WebSocket):
            await ws.accept()
            rates: dict[str, float] = {}
            next_due: dict[str, float] = {}
            last_sent: dict[str, Any] = {}

            async def reader():
                while True:
                    msg = json.loads(await ws.receive_text())
                    with fake.lock:
                        fake.ws_messages.append(("stream", msg))
                    if "subscribe" in msg:
                        rates.clear()
                        rates.update({k: float(v) for k, v in msg["subscribe"].items() if k != "events" and v})
                    if "flush" in msg and not fake.silent_state:
                        for topic in rates:
                            await send(topic, force=True)
                        await ws.send_text(json.dumps({"topic": "flushed", "data": msg["flush"]}))

            async def send(topic: str, force: bool = False):
                if topic == "state":
                    st = fake.state()
                    payload = {"topic": "state", "t_ns": st["t_ns"], "data": st["data"]}
                elif topic == "robot":
                    payload = {"topic": "robot", "t_ns": fake._t_ns, "data": fake.robot_status()}
                else:
                    return
                key = json.dumps(payload["data"], sort_keys=True, default=str)
                if not force and last_sent.get(topic) == key:
                    return  # anvil-web sends a topic only when its data changed
                last_sent[topic] = key
                await ws.send_text(json.dumps(payload))

            task = asyncio.create_task(reader())
            try:
                while not task.done():
                    now = time.monotonic()
                    if not fake.silent_state:
                        for topic, hz in list(rates.items()):
                            if now >= next_due.get(topic, 0.0):
                                next_due[topic] = now + 1.0 / min(hz, 60.0)
                                await send(topic)
                    await asyncio.sleep(0.005)
            except (WebSocketDisconnect, RuntimeError):
                pass
            finally:
                task.cancel()

        @app.websocket("/api/v1/cameras/stream")
        async def camera_stream(ws: WebSocket):
            await ws.accept()
            rates: dict[str, float] = {}
            seq: dict[str, int] = {}
            due: dict[str, float] = {}
            said: set[str] = set()
            frozen_sent: set[str] = set()

            async def reader():
                while True:
                    msg = json.loads(await ws.receive_text())
                    with fake.lock:
                        fake.ws_messages.append(("cameras", msg))
                    if "subscribe" in msg:
                        rates.clear()
                        rates.update({k: float(v) for k, v in msg["subscribe"].items() if v})

            task = asyncio.create_task(reader())
            names = {c["name"] for c in fake.workcell["cameras"]}
            try:
                while not task.done():
                    now = time.monotonic()
                    for name, hz in list(rates.items()):
                        mode = fake.camera_frames.get(name, "live")
                        if name not in names or mode in ("dead", "error"):
                            if name not in said:
                                said.add(name)
                                why = "no such camera" if name not in names else "the device stopped delivering frames"
                                await ws.send_text(json.dumps({"camera": name, "error": why}))
                            continue
                        if mode == "frozen" and name in frozen_sent:
                            continue
                        if now < due.get(name, 0.0):
                            continue
                        due[name] = now + 1.0 / max(hz, 0.1)
                        seq[name] = seq.get(name, 0) + 1
                        jpeg = fake.jpeg(name)
                        header = json.dumps({"camera": name, "t_ns": time.monotonic_ns(), "sequence": seq[name],
                                             "width_px": 64, "height_px": 48}).encode()
                        await ws.send_bytes(len(header).to_bytes(4, "big") + header + jpeg)
                        frozen_sent.add(name)
                    await asyncio.sleep(0.005)
            except (WebSocketDisconnect, RuntimeError):
                pass
            finally:
                task.cancel()

        return app

    # ------------------------------------------------------------------ server
    def start(self, host: str = "127.0.0.1", port: int = 0) -> "FakeAnvilWeb":
        """Serve on ``host:port`` (loopback; ``port=0`` lets the OS pick one, see :attr:`port`)."""
        import uvicorn

        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((host, port))
        self.port = sock.getsockname()[1]
        config = uvicorn.Config(self.app(), log_level="error", ws="websockets-sansio", lifespan="off",
                                timeout_graceful_shutdown=1)
        self._server = uvicorn.Server(config)
        self._thread = threading.Thread(target=self._server.run, kwargs={"sockets": [sock]}, daemon=True,
                                        name="fake-anvil-web")
        self._thread.start()
        end = time.monotonic() + 10
        while not self._server.started:
            if time.monotonic() > end:
                raise RuntimeError("fake anvil-web did not start")
            time.sleep(0.01)
        return self

    def stop(self) -> None:
        if self._server is not None:
            self._server.should_exit = True
            self._server.force_exit = True
        if self._thread is not None:
            self._thread.join(5)


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def closed_port() -> int:
    """A loopback port nothing listens on (bound then released)."""
    return free_port()


def fake_rosbridge(top_topic: str = "/cam_pole/image_raw/compressed", cameras: bool = True):
    """The legacy Devbox: the mock bench behind the repo's rosbridge facade on a free loopback port.
    Returns ``(server, facade)``; ``facade.bound_port`` is the port. Stop with ``server.stop()``."""
    from openyam_bench.description import default_description
    from openyam_bench.ros import RosbridgeFacade
    from openyam_bench.server.core import BenchServer
    from openyam_bench.server.mock import MockBackend

    desc = default_description("mock")
    for c in desc.cameras.values():
        if c.mount == "world":
            c.topic = top_topic
    if not cameras:
        desc.cameras = {}
    fac = RosbridgeFacade(host="127.0.0.1", port=0)
    srv = BenchServer(MockBackend(desc), host="127.0.0.1", port=0, plugins=[fac])
    srv.run_in_thread(serve_network=False)
    return srv, fac
