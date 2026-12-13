"""Client SDK: :func:`connect` (blocking) and :func:`connect_async`."""

from __future__ import annotations

import asyncio
import logging

from .. import protocol as P
from .._version import __version__
from .aio import AsyncArm, AsyncBench, AsyncCamera, AsyncGripper, Motion as AsyncMotion
from .sync import Arm, Bench, Camera, Gripper, Motion, _Loop
from .transport import SSHTunnel, Transport, _port_open, resolve_target

log = logging.getLogger("openyam_bench.client")

__all__ = ["connect", "connect_async", "Bench", "Arm", "Gripper", "Camera", "Motion", "AsyncBench", "AsyncArm", "AsyncGripper", "AsyncCamera", "AsyncMotion"]


def _local_server(kind: str, host: str = "", port: int = 0, **opts):
    """Start an in-process server (mock twin or real-robot adapter) on a free localhost port."""
    from ..description import default_description
    from ..server.core import BenchServer

    if kind == "mock":
        from ..server.mock import MockBackend

        backend = MockBackend(default_description("mock"))
    elif kind == "anvil":
        from ..server.anvil import AnvilBackend

        backend = AnvilBackend(default_description("anvil"), host=host, port=port or 9090, **opts)
    else:
        raise ValueError(kind)
    srv = BenchServer(backend, host="127.0.0.1", port=0)
    srv.run_in_thread()
    url = f"ws://127.0.0.1:{srv.net.bound_port}"
    return url, srv.stop


async def connect_async(target: str | None = None, *, state_hz: float = 100.0, timeout: float = 15.0, token: str | None = None, **opts) -> AsyncBench:
    """Connect and return an :class:`AsyncBench`. See :func:`connect` for ``target`` and ``token``."""
    t = resolve_target(target)
    cleanup = []
    if t.kind in ("mock", "anvil"):
        url, stop = _local_server(t.kind, t.host, t.port, **opts)
        cleanup.append(stop)
    elif t.kind == "ssh":
        tun = SSHTunnel(t.host, t.port)
        url = tun.url
        cleanup.append(tun.close)
    elif t.kind == "bare" and not _port_open(t.host, t.port):
        log.info("%s:%d not reachable directly; trying an SSH tunnel", t.host, t.port)
        tun = SSHTunnel(t.host, t.port)
        url = tun.url
        cleanup.append(tun.close)
    else:
        url = t.url
    tr = Transport(url, token=token)
    try:
        await tr.open(timeout)
        hello = await tr.request("hello", _timeout=timeout, protocol=P.PROTOCOL, client=f"openyam_bench/{__version__}")
        bench = AsyncBench(tr, hello, cleanup)
        if state_hz > 0:
            await asyncio.wait_for(bench.keep_state(state_hz), timeout)
    except BaseException:
        await tr.close()
        for fn in cleanup:
            fn()
        raise
    return bench


def connect(target: str | None = None, *, state_hz: float = 100.0, timeout: float = 15.0, token: str | None = None, **opts) -> Bench:
    """Connect to a bench and return a blocking :class:`Bench`.

    ``target``:

    - ``"gpu-box"`` / ``"host:8765"`` / ``"ws://host:8765"``: a running ``yam serve``
      (bare names fall back to an SSH tunnel if the port is closed)
    - ``"ssh://gpu-box"``: always tunnel over SSH
    - ``"mock://"``: in-process stand-in simulator (no GPU), great for tests
    - ``"anvil://<devbox-ip>"``: the REAL robot, through the Devbox rosbridge (port 9090)
    - ``None``: ``$OPENYAM_BENCH`` or ``mock://``

    ``token``: secret of a server started with ``BenchServer(token=...)`` (the portal's
    supervised backend); omit for ordinary servers.
    """
    loop = _Loop()
    try:
        ab = loop.run(connect_async(target, state_hz=state_hz, timeout=timeout, token=token, **opts), timeout + 30)
    except BaseException:
        loop.stop()
        raise
    return Bench(loop, ab)
