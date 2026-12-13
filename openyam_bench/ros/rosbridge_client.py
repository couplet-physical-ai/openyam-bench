"""Small rosbridge v2 (JSON) client with its own asyncio loop thread.

All methods are thread-safe and non-async; subscription callbacks run on the client's
loop thread (keep them short). The connection re-opens on its own after a drop and
restores advertisements and subscriptions.

>>> c = RosbridgeClient("ws://10.0.0.5:9090"); c.connect()
>>> c.subscribe("/joint_states", "sensor_msgs/msg/JointState", print, throttle_rate=100)
"""

from __future__ import annotations

import asyncio
import itertools
import json
import logging
import threading
from concurrent.futures import Future
from typing import Any, Callable

from . import messages as M

log = logging.getLogger("openyam_bench.ros.client")

__all__ = ["RosbridgeClient", "ServiceError"]


class ServiceError(RuntimeError):
    """A ``call_service`` answered ``result: false`` (or the server reported an error)."""


class RosbridgeClient:
    def __init__(self, url: str, *, reconnect_delay: float = 1.0):
        self.url = url
        self.reconnect_delay = reconnect_delay
        self.loop: asyncio.AbstractEventLoop | None = None
        self._lock = threading.Lock()
        self._ids = itertools.count(1)
        self._subs: dict[int, tuple[str, str | None, Callable[[dict], None], int, int]] = {}
        self._adverts: dict[str, str] = {}
        self._calls: dict[str, Future] = {}
        self._out: asyncio.Queue | None = None
        self._connected = threading.Event()
        self._closed = False
        self._last_error: BaseException | None = None
        self._thread: threading.Thread | None = None

    # ------------------------------------------------------------------ lifecycle
    @property
    def connected(self) -> bool:
        return self._connected.is_set()

    def connect(self, timeout: float = 10.0) -> "RosbridgeClient":
        """Start the loop thread and wait (bounded) for the first connection."""
        if self._thread is None:
            ready = threading.Event()
            self._thread = threading.Thread(target=self._run, args=(ready,), daemon=True, name="openyam-rosbridge-client")
            self._thread.start()
            ready.wait(5)
        if not self._connected.wait(timeout):
            raise ConnectionError(f"cannot reach rosbridge at {self.url} within {timeout:.0f} s: {self._last_error}")
        return self

    def close(self) -> None:
        self._closed = True
        if self.loop is not None and self._out is not None:
            self.loop.call_soon_threadsafe(self._out.put_nowait, None)
        if self._thread is not None:
            self._thread.join(5)

    # ------------------------------------------------------------------ API
    def subscribe(self, topic: str, type: str | None, callback: Callable[[dict], None], throttle_rate: int = 0, queue_length: int = 1) -> int:
        """Call ``callback(msg_dict)`` for every message on ``topic`` (``type`` None = server decides).
        ``throttle_rate`` ms between messages; returns an id for :meth:`unsubscribe`."""
        with self._lock:
            sid = next(self._ids)
            first = all(s[0] != topic for s in self._subs.values())
            self._subs[sid] = (topic, type, callback, int(throttle_rate), int(queue_length))
        if first:
            self._send(self._subscribe_op(topic))
        return sid

    def unsubscribe(self, sub_id: int) -> None:
        with self._lock:
            topic = self._subs.pop(sub_id, (None,))[0]
            last = topic is not None and all(s[0] != topic for s in self._subs.values())
        if last:
            self._send({"op": "unsubscribe", "topic": topic, "id": f"sub:{topic}"})

    def advertise(self, topic: str, type: str) -> None:
        with self._lock:
            self._adverts[topic] = type
        self._send({"op": "advertise", "topic": topic, "type": type, "id": f"adv:{topic}"})

    def unadvertise(self, topic: str) -> None:
        with self._lock:
            self._adverts.pop(topic, None)
        self._send({"op": "unadvertise", "topic": topic, "id": f"adv:{topic}"})

    def publish(self, topic: str, msg: dict) -> None:
        """Fire-and-forget (dropped while disconnected). ``advertise`` the topic first."""
        self._send({"op": "publish", "topic": topic, "msg": msg})

    def call_service(self, service: str, args: dict | None = None, timeout: float = 5.0) -> Any:
        """Call a ROS service through rosbridge and return its ``values``."""
        cid = f"call:{next(self._ids)}"
        fut: Future = Future()
        with self._lock:
            self._calls[cid] = fut
        self._send({"op": "call_service", "service": service, "args": args or {}, "id": cid})
        try:
            return fut.result(timeout)
        finally:
            with self._lock:
                self._calls.pop(cid, None)

    # ------------------------------------------------------------------ internals
    def _subscribe_op(self, topic: str) -> dict:
        subs = [s for s in self._subs.values() if s[0] == topic]
        op: dict[str, Any] = {
            "op": "subscribe", "topic": topic, "id": f"sub:{topic}",
            "throttle_rate": min(s[3] for s in subs), "queue_length": max(s[4] for s in subs),
        }
        typ = next((s[1] for s in subs if s[1]), None)
        if typ:
            op["type"] = typ
        return op

    def _send(self, op: dict) -> None:
        if self.loop is None or self._out is None or not self._connected.is_set():
            return
        self.loop.call_soon_threadsafe(self._out.put_nowait, M.to_json(op))

    def _run(self, ready: threading.Event) -> None:
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        self._out = asyncio.Queue()
        ready.set()
        self.loop.run_until_complete(self._main())

    async def _main(self) -> None:
        from websockets.asyncio.client import connect

        while not self._closed:
            try:
                async with connect(self.url, max_size=None, compression=None, open_timeout=10) as ws:
                    self._out = asyncio.Queue()
                    with self._lock:
                        restore = [{"op": "advertise", "topic": t, "type": ty, "id": f"adv:{t}"} for t, ty in self._adverts.items()]
                        restore += [self._subscribe_op(t) for t in {s[0] for s in self._subs.values()}]
                        self._connected.set()  # under the lock: later subscribe()s send their own op
                    for op in restore:
                        self._out.put_nowait(M.to_json(op))
                    writer = asyncio.create_task(self._writer(ws))
                    try:
                        async for raw in ws:
                            self._dispatch(json.loads(raw))
                    finally:
                        writer.cancel()
            except Exception as e:  # noqa: BLE001
                self._last_error = e
                log.debug("rosbridge %s: %s", self.url, e)
            finally:
                self._connected.clear()
                with self._lock:
                    calls, self._calls = self._calls, {}
                for f in calls.values():
                    if not f.done():
                        f.set_exception(ConnectionError(f"rosbridge connection to {self.url} lost"))
            if not self._closed:
                await asyncio.sleep(self.reconnect_delay)

    async def _writer(self, ws) -> None:
        while True:
            text = await self._out.get()
            if text is None:
                await ws.close()
                return
            await ws.send(text)

    def _dispatch(self, msg: dict) -> None:
        op = msg.get("op")
        if op == "publish":
            topic = msg.get("topic")
            with self._lock:
                cbs = [s[2] for s in self._subs.values() if s[0] == topic]
            for cb in cbs:
                try:
                    cb(msg.get("msg", {}))
                except Exception:  # noqa: BLE001
                    log.exception("subscriber callback for %s failed", topic)
        elif op == "service_response":
            with self._lock:
                fut = self._calls.get(msg.get("id", ""))
            if fut is not None and not fut.done():
                if msg.get("result", True):
                    fut.set_result(msg.get("values"))
                else:
                    fut.set_exception(ServiceError(f"{msg.get('service')}: {msg.get('values')}"))
        elif op == "status":
            with self._lock:
                fut = self._calls.get(msg.get("id") or "")
            if fut is not None and msg.get("level") == "error" and not fut.done():
                fut.set_exception(ServiceError(msg.get("msg", "")))
            else:
                log.warning("rosbridge %s: %s", msg.get("level"), msg.get("msg"))
