"""Backends the runtime tests start inside real worker processes (``backend_factory``).

No tests here. ``make_backend(config=..., mode=...)`` reads the JSON file at ``config`` (when
present) so a test can change behavior between backend restarts, like the doctor rewriting
``bench.json``:

- ``"fail": "text"`` + ``"fail_at": "build" | "start"``: raise ``RuntimeError(text)`` there
  (a robot that is unreachable).
- ``"real": true``: behave like a real robot backend (no ``"sim"`` capability, so the server
  reads cameras off the control thread, plus a ``freshness()`` report).
- ``"silent": ["top"]``: those cameras never deliver; each read blocks ``block_s`` seconds and
  then raises, as the old Anvil backend did while waiting for a first image.
- ``"joints_age_s"``: value ``freshness()`` reports (default 0.01; null = no joint data yet).
- ``"camera_report"``: ``{camera: {"age_s": s, "error": text}}`` overrides what ``freshness()`` says
  about a camera (its frames keep flowing: the backend's report alone must mark it stale).
- ``"faults"``: list of fault strings ``freshness()`` reports.
"""

from __future__ import annotations

import json
import threading
import time
from pathlib import Path

from openyam_bench.description import default_description
from openyam_bench.server.mock import MockBackend


def _load(config: Path) -> dict:
    try:
        return json.loads(Path(config).read_text())
    except (OSError, ValueError):
        return {}


class RealishMock(MockBackend):
    """The mock twin dressed as a real robot: no ``sim`` capability, blocking silent cameras."""

    kind = "fake-real"
    capabilities = frozenset({"velocity"})

    def __init__(self, description, *, silent=(), block_s: float = 5.0, joints_age_s=0.01, fail_start: str | None = None,
                 camera_report: dict | None = None, faults: list | None = None):
        super().__init__(description)
        description.simulated = False
        # a real robot backend's LOCAL loop rate (legacy rosbridge backend 100 Hz, anvil-web 50 Hz; the vendor's
        # 500 Hz-1 kHz joint loop runs on the robot), not the twin's 500 Hz: the fake costs what the real one does
        description.control_hz = 100.0
        self.silent = set(silent)
        self.block_s = float(block_s)
        self.joints_age_s = joints_age_s
        self.fail_start = fail_start
        self.camera_report = dict(camera_report or {})
        self.faults = list(faults or [])
        self._closed = threading.Event()

    def start(self) -> None:
        if self.fail_start:
            raise RuntimeError(self.fail_start)

    def close(self) -> None:
        self._closed.set()

    def read_camera(self, name: str, depth: bool = False):
        if name in self.silent:
            self._closed.wait(self.block_s)
            raise TimeoutError(f"no image on /cam_{name} within {self.block_s:.0f} s")
        return super().read_camera(name, depth=False)

    def freshness(self) -> dict:
        cams = {}
        for name in self.description.cameras:
            if name in self.silent:
                cams[name] = {"age_s": None, "seq": 0, "error": f"no image on /cam_{name}"}
            else:
                cams[name] = {"age_s": 0.01, "seq": 1, "error": None, **self.camera_report.get(name, {})}
        out = {"connected": True, "state_age_s": self.joints_age_s, "error": None, "cameras": cams}
        if self.faults:
            out["faults"] = self.faults
        return out


class FailingMock(MockBackend):
    def __init__(self, description, message: str):
        super().__init__(description)
        self.message = message

    def start(self) -> None:
        raise RuntimeError(self.message)


def make_backend(*, config: Path, mode: str):
    cfg = _load(config)
    fail = cfg.get("fail")
    if fail and cfg.get("fail_at", "start") == "build":
        raise RuntimeError(fail)
    desc = default_description("mock")
    if cfg.get("real"):
        return RealishMock(desc, silent=cfg.get("silent", ()), block_s=cfg.get("block_s", 5.0),
                           joints_age_s=cfg.get("joints_age_s", 0.01), fail_start=fail,
                           camera_report=cfg.get("camera_report"), faults=cfg.get("faults"))
    if fail:
        return FailingMock(desc, fail)
    return MockBackend(desc)


def sleepy_backend(*, config: Path, mode: str):
    """A backend whose start() never finishes (startup deadline test)."""

    class Sleepy(MockBackend):
        def start(self) -> None:
            time.sleep(3600)

    return Sleepy(default_description("mock"))
