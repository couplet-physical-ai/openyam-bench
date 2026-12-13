"""Low-level client transport: one WebSocket, request/response by id, event streams."""

from __future__ import annotations

import asyncio
import itertools
import logging
import os
import shutil
import socket
import subprocess
import time
from dataclasses import dataclass
from typing import Any, Callable
from urllib.parse import urlparse

from .. import protocol as P

log = logging.getLogger("openyam_bench.client")

__all__ = ["Transport", "resolve_target", "Target"]


@dataclass
class Target:
    kind: str  # "ws" | "mock" | "anvil" | "ssh"
    url: str = ""
    host: str = ""
    port: int = P.DEFAULT_PORT
    options: dict | None = None


def resolve_target(target: str | None) -> Target:
    """Parse what the user passed to :func:`openyam_bench.connect`.

    - ``None`` / ``""``                  -> ``$OPENYAM_BENCH`` or ``mock://``
    - ``"mock://"`` / ``"mock"``          -> in-process simulator stand-in (no GPU)
    - ``"anvil://10.0.0.5"``             -> in-process server driving the REAL robot through
                                            the Devbox rosbridge (ws://10.0.0.5:9090)
    - ``"ssh://gpu-box"``             -> SSH-tunnel to a server on that host
    - ``"gpu-box"``, ``"host:8765"``,
      ``"ws://host:8765"``               -> remote server (bare names fall back to an SSH
                                            tunnel when the port is not reachable directly)
    """
    target = target or os.environ.get("OPENYAM_BENCH", "") or "mock://"
    if target in ("mock", "mock://"):
        return Target("mock")
    u = urlparse(target if "://" in target else f"bare://{target}")
    if u.scheme == "mock":
        return Target("mock")
    if u.scheme == "anvil":
        return Target("anvil", host=u.hostname or "localhost", port=u.port or 9090)
    if u.scheme == "ssh":
        return Target("ssh", host=u.hostname or "", port=u.port or P.DEFAULT_PORT)
    if u.scheme in ("ws", "wss"):
        return Target("ws", url=target, host=u.hostname or "", port=u.port or P.DEFAULT_PORT)
    host, port = u.hostname or "localhost", u.port or P.DEFAULT_PORT
    return Target("bare", url=f"ws://{host}:{port}", host=host, port=port)


def _port_open(host: str, port: int, timeout: float = 1.5) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class SSHTunnel:
    """``ssh -N -L local:localhost:port host`` (BatchMode, never prompts)."""

    def __init__(self, host: str, port: int):
        if not shutil.which("ssh"):
            raise RuntimeError("ssh not found for the tunnel")
        self.local = _free_port()
        self.proc = subprocess.Popen(
            ["ssh", "-N", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10", "-o", "ExitOnForwardFailure=yes",
             "-o", "ServerAliveInterval=15", "-L", f"127.0.0.1:{self.local}:127.0.0.1:{port}", host],
            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
        )
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                err = self.proc.stderr.read().decode(errors="replace") if self.proc.stderr else ""
                raise ConnectionError(f"ssh tunnel to {host} failed: {err.strip()}")
            if _port_open("127.0.0.1", self.local, 0.3):
                return
            time.sleep(0.1)
        self.close()
        raise ConnectionError(f"ssh tunnel to {host} did not come up")

    @property
    def url(self) -> str:
        return f"ws://127.0.0.1:{self.local}"

    def close(self) -> None:
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(3)
            except subprocess.TimeoutExpired:
                self.proc.kill()


class Transport:
    """Async request/response + event dispatch over one WebSocket.

    ``token``: shared secret of a server started with ``BenchServer(token=...)``, sent as
    ``Authorization: Bearer <token>`` in the WebSocket handshake (browsers cannot set this
    header, so a protected server is out of reach of web pages). ``None`` (default) sends no
    credentials, as before. ``close_timeout`` bounds the closing handshake (s; ``None`` keeps
    the websockets default).
    """

    def __init__(self, url: str, *, token: str | None = None, close_timeout: float | None = None):
        self.url = url
        self._token = token
        self.close_timeout = close_timeout
        self.ws = None
        self._ids = itertools.count(1)
        self._pending: dict[int, asyncio.Future] = {}
        self._handlers: dict[int, Callable[[dict], None]] = {}
        self._reader: asyncio.Task | None = None
        self.closed = asyncio.Event()

    async def open(self, timeout: float = 10.0) -> None:
        from websockets.asyncio.client import connect

        kw: dict[str, Any] = {}
        if self._token is not None:
            kw["additional_headers"] = {"Authorization": f"Bearer {self._token}"}
        if self.close_timeout is not None:
            kw["close_timeout"] = self.close_timeout
        self.ws = await asyncio.wait_for(connect(self.url, max_size=64 * 2**20, compression=None, open_timeout=timeout, **kw), timeout + 1)
        self._reader = asyncio.create_task(self._read())

    def __repr__(self) -> str:  # never show the token
        return f"<Transport {self.url}{' (token)' if self._token is not None else ''}>"

    async def close(self) -> None:
        if self.ws is not None:
            await self.ws.close()
        if self._reader is not None:
            self._reader.cancel()
        self.closed.set()

    async def request(self, op: str, _timeout: float | None = None, **args: Any) -> Any:
        """Send one op and await its result. ``_timeout`` bounds the wait on this side;
        every other keyword is an op argument (e.g. a server-side ``timeout``)."""
        if self.ws is None:
            raise ConnectionError("not connected")
        rid = next(self._ids)
        fut = asyncio.get_running_loop().create_future()
        self._pending[rid] = fut
        try:
            await self.ws.send(P.encode({"id": rid, "op": op, "args": args}))
            msg = await (asyncio.wait_for(fut, _timeout) if _timeout else fut)
        finally:
            self._pending.pop(rid, None)
        if msg.get("ok"):
            return msg.get("result")
        err = msg.get("error") or {}
        raise P.RemoteError(err.get("code", "internal"), err.get("message", "unknown error"))

    def on_event(self, sub: int, handler: Callable[[dict], None]) -> None:
        self._handlers[sub] = handler

    def off_event(self, sub: int) -> None:
        self._handlers.pop(sub, None)

    async def _read(self) -> None:
        try:
            async for raw in self.ws:
                msg = P.decode(raw) if isinstance(raw, (bytes, bytearray)) else P.decode_json(raw)
                if "ev" in msg:
                    h = self._handlers.get(msg.get("sub"))
                    if h is not None:
                        try:
                            h(msg)
                        except Exception:  # noqa: BLE001
                            log.exception("event handler failed")
                    continue
                fut = self._pending.get(msg.get("id"))
                if fut is not None and not fut.done():
                    fut.set_result(msg)
        except Exception as e:  # noqa: BLE001
            log.debug("reader stopped: %s", e)
        finally:
            for fut in self._pending.values():
                if not fut.done():
                    fut.set_exception(ConnectionError("connection to the bench server closed"))
            self.closed.set()
