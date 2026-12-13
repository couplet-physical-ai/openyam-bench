"""rosbridge v2 facade: the bench looks like an Anvil Devbox on ``ws://<host>:9090``.

Anvil's web app reaches the robot stack through ``ROS_WS_ENDPOINT=ws://...:9090``
(anvil-loader ``docker-compose.yml`` L63; rosbridge v2 JSON INFERRED from the port and the
``/client_count``/``/connected_clients`` topics, docs/anvil-interface.md section 1.1), so
any roslibjs / roslibpy / Foxglove-rosbridge tool written against the Devbox works on the
twin unchanged. Topics come from :func:`openyam_bench.ros.topics.anvil_topics`.

Supported ops: ``advertise``, ``unadvertise``, ``publish`` (known command topics drive the
arms; every publish is also relayed to subscribers of that topic), ``subscribe``
(``throttle_rate`` ms, ``queue_length``; latest-only by default), ``unsubscribe``,
``call_service`` (``/rosapi/topics``, ``/rosapi/topic_type``; others answer
``result: false``), ``set_level``; errors come back as ``status`` ops. JSON only (no CBOR).

Threading: the WebSocket server runs on its own asyncio loop/thread; :meth:`on_tick` (control
thread) builds due messages and hands them over with ``call_soon_threadsafe``; commands go to
the control thread through ``server.call``.
"""

from __future__ import annotations

import asyncio
import json
import logging
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any

from ..server.core import BenchServer, Plugin
from ..types import CameraFrame, RobotState
from . import messages as M
from .topics import RateGate, RobotModel, TopicSpec, anvil_topics

log = logging.getLogger("openyam_bench.ros")

__all__ = ["RosbridgeFacade"]


@dataclass
class _Sub:
    topic: str
    id: str | None
    throttle: float  # s
    queue: deque
    last_sent: float = -1e9


@dataclass(eq=False)
class _Client:
    ws: Any
    subs: list[_Sub] = field(default_factory=list)
    advertised: dict[str, str] = field(default_factory=dict)
    wake: asyncio.Event = field(default_factory=asyncio.Event)
    timer: asyncio.TimerHandle | None = None


class RosbridgeFacade(Plugin):
    """Serve the Anvil topic set over rosbridge v2. ``port=0`` picks a free port (see :attr:`bound_port`).

    ``wall_clock``: stamp messages with ``time.time()`` (what ROS tools expect) instead of
    backend time.
    """

    def __init__(self, host: str = "0.0.0.0", port: int = 9090, *, wall_clock: bool = True):
        self.host, self.port = host, port
        self.wall_clock = wall_clock
        self.bound_port: int | None = None
        self.server: BenchServer | None = None
        self.model: RobotModel | None = None
        self.topics: dict[str, TopicSpec] = {}
        self.loop: asyncio.AbstractEventLoop | None = None
        self._clients: set[_Client] = set()
        self._subscribed: frozenset[str] = frozenset()  # swapped atomically by the loop thread
        self._gate = RateGate()  # control thread
        self._cam_subs: dict[str, int] = {}  # control thread: camera -> server subscription
        self._encoding: set[str] = set()  # loop thread: cameras with a JPEG encode in flight
        self._thread: threading.Thread | None = None
        self._ready = threading.Event()
        self._stop: asyncio.Event | None = None
        self._error: BaseException | None = None

    # ------------------------------------------------------------------ Plugin
    def start(self, server: BenchServer) -> None:
        self.server = server
        self.model = RobotModel(server.desc)
        self.topics = {t.name: t for t in anvil_topics(server.desc)}
        self._thread = threading.Thread(target=self._run, daemon=True, name="openyam-rosbridge")
        self._thread.start()
        if not self._ready.wait(15) or self._error is not None:
            raise RuntimeError(f"rosbridge facade failed to start on {self.host}:{self.port}: {self._error}")
        log.info("rosbridge facade on ws://%s:%d", self.host, self.bound_port)

    def on_tick(self, server: BenchServer, state: RobotState, commands) -> None:
        subscribed = self._subscribed
        stamp = time.time() if self.wall_clock else state.t
        for name in subscribed:
            spec = self.topics.get(name)
            if spec is None or spec.direction != "out" or spec.latched or spec.camera:
                continue
            if self._gate.due(name, spec.rate_hz, state.t):
                self._post(name, spec.build(self.model, state, stamp))
        # cameras are rendered only while someone listens
        wanted = {self.topics[n].camera for n in subscribed if n in self.topics and self.topics[n].camera}
        for cam in wanted - self._cam_subs.keys():
            spec = next(t for t in self.topics.values() if t.camera == cam)
            self._cam_subs[cam] = server.subscribe_camera(cam, spec.rate_hz, False, lambda f, s=spec: self._post_frame(s, f))
        for cam in set(self._cam_subs) - wanted:
            server.unsubscribe(self._cam_subs.pop(cam))

    def close(self) -> None:
        if self.loop is not None and self._stop is not None:
            self.loop.call_soon_threadsafe(self._stop.set)
        if self._thread is not None:
            self._thread.join(5)

    # ------------------------------------------------------------------ hand-off (any thread -> loop)
    def _post(self, topic: str, msg: dict) -> None:
        if self.loop is not None:
            self.loop.call_soon_threadsafe(self._deliver, topic, msg)

    def _post_frame(self, spec: TopicSpec, frame: CameraFrame) -> None:
        if self.loop is not None:
            self.loop.call_soon_threadsafe(self._encode_frame, spec, frame, time.time() if self.wall_clock else frame.t)

    def _encode_frame(self, spec: TopicSpec, frame: CameraFrame, stamp: float) -> None:
        if spec.name in self._encoding:  # encoder busy: drop (latest-only)
            return
        self._encoding.add(spec.name)
        fut = self.loop.run_in_executor(None, spec.build, self.model, frame, stamp)

        def done(f: asyncio.Future) -> None:
            self._encoding.discard(spec.name)
            if f.exception() is not None:
                log.error("camera %s encode failed: %s", spec.camera, f.exception())
            else:
                self._deliver(spec.name, f.result())

        fut.add_done_callback(done)

    # ------------------------------------------------------------------ loop thread
    def _run(self) -> None:
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        try:
            self.loop.run_until_complete(self._main())
        except BaseException as e:  # noqa: BLE001
            self._error = e
            self._ready.set()

    async def _main(self) -> None:
        from websockets.asyncio.server import serve

        self._stop = asyncio.Event()
        async with serve(self._handle, self.host, self.port, max_size=None, compression=None) as srv:
            self.bound_port = next(iter(srv.sockets)).getsockname()[1]
            self._ready.set()
            await self._stop.wait()

    def _deliver(self, topic: str, msg: dict) -> None:
        text: str | None = None
        for c in self._clients:
            for s in c.subs:
                if s.topic == topic:
                    text = text or M.to_json({"op": "publish", "topic": topic, "msg": msg})
                    s.queue.append(text)
                    c.wake.set()

    def _refresh_subscribed(self) -> None:
        self._subscribed = frozenset(s.topic for c in self._clients for s in c.subs)

    async def _handle(self, ws) -> None:
        c = _Client(ws)
        self._clients.add(c)
        sender = asyncio.create_task(self._sender(c))
        try:
            async for raw in ws:
                msg: dict = {}
                try:
                    msg = json.loads(raw)
                    op = msg.get("op")
                    fn = getattr(self, f"_op_{op}", None) if isinstance(op, str) else None
                    if fn is None:
                        raise ValueError(f"unsupported op {op!r}")
                    await fn(c, msg)
                except Exception as e:  # noqa: BLE001
                    await self._status(c, "error", f"{type(e).__name__}: {e}", msg.get("id") if isinstance(msg, dict) else None)
        except Exception:  # noqa: BLE001  (abnormal close)
            pass
        finally:
            sender.cancel()
            self._clients.discard(c)
            self._refresh_subscribed()

    async def _sender(self, c: _Client) -> None:
        """Flush each subscription's queue, respecting ``throttle_rate``."""
        while True:
            await c.wake.wait()
            c.wake.clear()
            now = time.monotonic()
            soonest = None
            for s in list(c.subs):
                if not s.queue:
                    continue
                due = s.last_sent + s.throttle
                if now >= due:
                    s.last_sent = now
                    while s.queue:
                        await c.ws.send(s.queue.popleft())
                else:
                    soonest = due if soonest is None else min(soonest, due)
            if soonest is not None and c.timer is None:
                def fire() -> None:
                    c.timer = None
                    c.wake.set()

                c.timer = self.loop.call_later(soonest - now, fire)

    async def _send(self, c: _Client, op: dict) -> None:
        await c.ws.send(M.to_json(op))

    async def _status(self, c: _Client, level: str, text: str, id_: Any = None) -> None:
        op = {"op": "status", "level": level, "msg": text}
        if id_ is not None:
            op["id"] = id_
        try:
            await self._send(c, op)
        except Exception:  # noqa: BLE001
            pass

    # ------------------------------------------------------------------ ops
    async def _op_set_level(self, c: _Client, msg: dict) -> None:
        return None

    async def _op_advertise(self, c: _Client, msg: dict) -> None:
        c.advertised[msg["topic"]] = msg.get("type", "")

    async def _op_unadvertise(self, c: _Client, msg: dict) -> None:
        c.advertised.pop(msg["topic"], None)

    async def _op_publish(self, c: _Client, msg: dict) -> None:
        topic, body = msg["topic"], msg.get("msg", {})
        spec = self.topics.get(topic)
        if spec is not None and spec.direction == "in":
            fut = spec.handle(self.server, body)
            loop = self.loop

            def done(f) -> None:
                if f.exception() is not None:
                    err = f"{topic}: {type(f.exception()).__name__}: {f.exception()}"
                    loop.call_soon_threadsafe(asyncio.ensure_future, self._status(c, "error", err, msg.get("id")))

            fut.add_done_callback(done)
        self._deliver(topic, body)

    async def _op_subscribe(self, c: _Client, msg: dict) -> None:
        topic = msg["topic"]
        spec = self.topics.get(topic)
        want = msg.get("type")
        if spec is not None and want and want.replace("/msg/", "/") != spec.type.replace("/msg/", "/"):
            raise ValueError(f"{topic} has type {spec.type}, not {want}")
        s = _Sub(topic, msg.get("id"), float(msg.get("throttle_rate", 0) or 0) / 1000.0, deque(maxlen=max(1, int(msg.get("queue_length", 1) or 1))))
        if s.id is not None:  # re-subscribing with the same id updates that subscription
            c.subs = [o for o in c.subs if not (o.topic == topic and o.id == s.id)]
        c.subs.append(s)
        self._refresh_subscribed()
        if spec is not None and spec.latched:
            stamp = time.time() if self.wall_clock else self.server.state.t
            s.queue.append(M.to_json({"op": "publish", "topic": topic, "msg": spec.build(self.model, None, stamp)}))
            c.wake.set()

    async def _op_unsubscribe(self, c: _Client, msg: dict) -> None:
        topic, id_ = msg["topic"], msg.get("id")
        c.subs = [s for s in c.subs if not (s.topic == topic and (id_ is None or s.id == id_))]
        self._refresh_subscribed()

    async def _op_call_service(self, c: _Client, msg: dict) -> None:
        service, args = msg.get("service", ""), msg.get("args") or {}
        types = {n: t.type for n, t in self.topics.items()}
        for cl in self._clients:
            for n, t in cl.advertised.items():
                types.setdefault(n, t)
        result, values = True, {}
        if service == "/rosapi/topics":
            names = sorted(types)
            values = {"topics": names, "types": [types[n] for n in names]}
        elif service == "/rosapi/topic_type":
            values = {"type": types.get(args.get("topic", ""), "")}
        else:
            result, values = False, f"service {service!r} is not available on the openyam-bench rosbridge facade"
        op = {"op": "service_response", "service": service, "values": values, "result": result}
        if msg.get("id") is not None:
            op["id"] = msg["id"]
        await self._send(c, op)
