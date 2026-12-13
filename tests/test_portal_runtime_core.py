"""Runtime slice, in-process parts: protected bench socket, camera reads off the control thread,
fast network start failures, client loop cleanup and the worker message framing."""

from __future__ import annotations

import asyncio
import io
import socket
import struct
import threading
import time

import numpy as np
import pytest

import openyam_bench as yam
from openyam_bench import protocol as P
from openyam_bench.client.sync import _Loop
from openyam_bench.description import default_description
from openyam_bench.portal import workers as W
from openyam_bench.server.core import BenchServer
from openyam_bench.server.mock import MockBackend

from .test_portal_runtime_fakes import RealishMock

TOKEN = "t0k3n-for-tests-only"


def _serve(backend, **kw) -> tuple[BenchServer, str]:
    srv = BenchServer(backend, host="127.0.0.1", port=0, **kw)
    srv.run_in_thread()
    return srv, f"ws://127.0.0.1:{srv.net.bound_port}"


@pytest.fixture
def protected():
    srv, url = _serve(MockBackend(default_description("mock")), token=TOKEN)
    yield srv, url
    srv.stop()


def _handshake(url: str, headers: dict | None = None) -> int:
    """HTTP status of a raw WebSocket handshake (101 = accepted)."""
    from websockets.exceptions import InvalidStatus
    from websockets.sync.client import connect

    try:
        with connect(url, additional_headers=headers or {}, open_timeout=5, close_timeout=1):
            return 101
    except InvalidStatus as e:
        return e.response.status_code


def test_protected_socket_rejects_browsers_and_strangers(protected):
    _, url = protected
    assert _handshake(url) == 401  # no token
    assert _handshake(url, {"Authorization": "Bearer wrong"}) == 401
    # a web page cannot set Authorization, but even with it a browser Origin is refused
    assert _handshake(url, {"Authorization": f"Bearer {TOKEN}", "Origin": "http://127.0.0.1:8787"}) == 403
    assert _handshake(url, {"Origin": "https://evil.example"}) == 403
    assert _handshake(url, {"Authorization": f"Bearer {TOKEN}"}) == 101


def test_protected_socket_http_surface(protected):
    import urllib.error
    import urllib.request

    _, url = protected
    base = url.replace("ws://", "http://")
    assert urllib.request.urlopen(base + "/healthz", timeout=5).read() == b"ok\n"
    with pytest.raises(urllib.error.HTTPError) as e:  # no teleop page (a browser client) on a protected socket
        urllib.request.urlopen(base + "/", timeout=5)
    assert e.value.code in (401, 404)


def test_sdk_with_token_drives_the_protected_server(protected):
    _, url = protected
    with pytest.raises(Exception):
        yam.connect(url, timeout=3)
    b = yam.connect(url, token=TOKEN, timeout=5)
    try:
        assert TOKEN not in repr(b.aio._t)
        r = b.left.move_joints([0.1, 0.7, 0.6, 0.0, 0.0, 0.0], duration=0.2)
        assert r["duration"] == pytest.approx(0.2)
        st, rx = b.aio.latest()
        assert st is not None and rx is not None and time.monotonic() - rx < 1.0
    finally:
        b.close()
    b.close()  # idempotent
    assert b.closed
    with pytest.raises(ConnectionError):  # a closed bench fails fast, never hangs
        b.left.move_joints([0, 0, 0, 0, 0, 0])


def test_open_server_default_unchanged():
    srv, url = _serve(MockBackend(default_description("mock")))
    try:
        assert _handshake(url, {"Origin": "http://anything.example"}) == 101  # SDK default stays open
        b = yam.connect(url, timeout=5)
        b.close()
    finally:
        srv.stop()


def test_missing_camera_never_blocks_motion():
    """A real backend whose camera read blocks: motion and the other cameras carry on."""
    be = RealishMock(default_description("mock"), silent={"top"}, block_s=30.0)
    srv, url = _serve(be)
    b = yam.connect(url, timeout=5)
    try:
        assert srv.async_cameras
        got: dict[str, list[float]] = {"top": [], "wrist_l": []}

        def stream(name):
            for f in b.cameras[name].stream(fps=20, encoding="jpeg"):
                got[name].append(f.t)
                if len(got[name]) >= 5:
                    return

        threading.Thread(target=stream, args=("top",), daemon=True).start()
        th = threading.Thread(target=stream, args=("wrist_l",), daemon=True)
        th.start()
        time.sleep(0.2)  # the top pump is now stuck inside read_camera
        t0 = time.monotonic()
        r = b.left.move_joints([0.3, 0.8, 0.6, -0.2, 0.2, 0.5], duration=0.4)
        elapsed = time.monotonic() - t0
        assert r["duration"] == pytest.approx(0.4)
        assert elapsed < 3.0, f"motion took {elapsed:.2f} s with a camera read hung for 30 s"
        assert np.allclose(b.refresh().left.q, [0.3, 0.8, 0.6, -0.2, 0.2, 0.5], atol=5e-3)
        th.join(5)
        assert len(got["wrist_l"]) >= 5 and got["top"] == []
        assert len(set(got["wrist_l"])) == len(got["wrist_l"]), "a frame was sent twice"
        # a one-off camera.read of the silent camera does not hold the control loop either
        fut = b.aio._t.request("camera.read", _timeout=0.5, name="top")
        with pytest.raises(Exception):
            b._l.run(fut, timeout=2)
        t0 = time.monotonic()
        b.right.move_joints([0.1, 0.5, 0.5, 0.0, 0.0, 0.0], duration=0.2)
        assert time.monotonic() - t0 < 3.0
    finally:
        b.close()
        srv.stop()


def test_network_start_failure_is_fast():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    s.listen()
    port = s.getsockname()[1]
    try:
        srv = BenchServer(MockBackend(default_description("mock")), host="127.0.0.1", port=port)
        t0 = time.monotonic()
        with pytest.raises(RuntimeError):
            srv.run_in_thread()
        assert time.monotonic() - t0 < 5.0
    finally:
        s.close()


def test_freshness_hook_travels_in_state():
    """core._publish merges backend.freshness() (link, joint age, per-camera age/error, faults) into
    every state, streamed ones included; a raising freshness() becomes an error entry, not a crash."""
    be = RealishMock(default_description("mock"), joints_age_s=0.02, silent={"top"},
                     camera_report={"wrist_r": {"age_s": 4.0, "error": "USB reset"}}, faults=["left joint3: overheated"])
    srv, url = _serve(be, token=TOKEN)
    b = yam.connect(url, token=TOKEN, timeout=5)
    try:
        fr = b.refresh().extra["freshness"]
        assert fr["connected"] is True and fr["state_age_s"] == 0.02 and fr["error"] is None
        assert fr["cameras"]["top"] == {"age_s": None, "seq": 0, "error": "no image on /cam_top"}
        assert fr["cameras"]["wrist_r"]["age_s"] == 4.0 and fr["cameras"]["wrist_r"]["error"] == "USB reset"
        assert fr["faults"] == ["left joint3: overheated"]
        streamed = b.aio.latest()[0].extra
        assert streamed["freshness"]["state_age_s"] == 0.02  # the background stream carries it too
        be.joints_age_s = 3.5  # changes show up in the very next states
        time.sleep(0.1)
        assert b.refresh().extra["freshness"]["state_age_s"] == 3.5

        def broken():
            raise RuntimeError("link table corrupt")

        srv._freshness = broken
        time.sleep(0.05)
        fr = b.refresh().extra["freshness"]
        assert fr == {"error": "RuntimeError: link table corrupt"}
        assert b.left.move_joints([0.1, 0.6, 0.6, 0, 0, 0], duration=0.1)["duration"] == pytest.approx(0.1)
    finally:
        b.close()
        srv.stop()


def test_client_loop_stop_releases_thread_and_loop():
    before = threading.active_count()
    loops = []
    for _ in range(5):
        lp = _Loop()

        async def hang():
            await asyncio.sleep(3600)

        lp.loop.call_soon_threadsafe(lambda lp=lp: lp.loop.create_task(hang()))
        with pytest.raises(TimeoutError):
            lp.run(asyncio.sleep(10), timeout=0.05)
        lp.stop()
        loops.append(lp)
    assert all(lp.loop.is_closed() and not lp.thread.is_alive() for lp in loops)
    assert threading.active_count() <= before
    with pytest.raises(ConnectionError):
        loops[0].run(asyncio.sleep(0))


# ------------------------------------------------------------------ worker framing
def test_framing_roundtrip_and_bounds():
    buf = io.BytesIO()
    w = W.FrameWriter(buf)
    assert w.send({"type": "frame", "rx": 1.5, "frame": {"rgb": b"\xff\xd8jpeg", "K": np.eye(3)}})
    assert w.send({"type": "hb"})
    buf.seek(0)
    m = W.read_message(buf)
    assert m["type"] == "frame" and m["frame"]["rgb"] == b"\xff\xd8jpeg" and np.allclose(m["frame"]["K"], np.eye(3))
    assert W.read_message(buf) == {"type": "hb"}
    assert W.read_message(buf) is None  # clean end

    with pytest.raises(ValueError, match="exceeds"):
        W.read_message(io.BytesIO(struct.pack(">I", W.MAX_MESSAGE + 1)))
    with pytest.raises(ValueError, match="inside a message"):
        W.read_message(io.BytesIO(struct.pack(">I", 10) + b"abc"))
    with pytest.raises(ValueError):
        W.read_message(io.BytesIO(struct.pack(">I", 3) + b"\xc1\xc1\xc1"))
    with pytest.raises(ValueError, match="not a map"):
        data = P.encode([1, 2])  # type: ignore[arg-type]
        W.read_message(io.BytesIO(struct.pack(">I", len(data)) + data))


def test_framing_writer_survives_a_closed_pipe():
    class Broken(io.RawIOBase):
        def write(self, b):
            raise BrokenPipeError

    w = W.FrameWriter(Broken())
    assert w.send({"type": "hb"}) is False
    assert w.broken and w.send({"type": "hb"}) is False


def test_build_backend_modes(tmp_path, monkeypatch):
    import sys
    import types

    assert W.build_backend("mock", tmp_path / "bench.json").kind == "mock"
    with pytest.raises(ValueError):
        W.build_backend("bogus", tmp_path / "bench.json")
    # anvil goes through the doctor's load_backend with the config path, nothing else
    seen = {}
    fake = types.ModuleType("openyam_bench.doctor")

    def load_backend(config):
        seen["config"] = config
        return MockBackend(default_description("mock"))

    fake.load_backend = load_backend
    monkeypatch.setitem(sys.modules, "openyam_bench.doctor", fake)
    assert W.build_backend("anvil", tmp_path / "bench.json").kind == "mock"
    assert seen["config"] == tmp_path / "bench.json"
    # and a missing doctor is a clear error, not a crash
    monkeypatch.setitem(sys.modules, "openyam_bench.doctor", None)
    with pytest.raises(RuntimeError, match="doctor"):
        W.build_backend("anvil", tmp_path / "bench.json")
    # test factories
    be = W.build_backend("anvil", tmp_path / "bench.json", "tests.test_portal_runtime_fakes:make_backend")
    assert be.kind == "mock"
    with pytest.raises(ValueError):
        W.build_backend("mock", tmp_path / "bench.json", "no-colon")
