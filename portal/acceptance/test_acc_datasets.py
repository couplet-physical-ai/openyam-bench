"""Self-test of the dataset verifier against a REAL portal capture (no browser, no portal process).

A mock bench runs in-process (``BenchServer`` + ``MockBackend``), the portal's ``Capture``
records it, the bench drops out once (a real gap) and comes back, the session is exported, and
:func:`datasets.verify_export` must pass it. A tampered ZIP (one video missing) must fail.
"""

from __future__ import annotations

import sys
import time
import zipfile
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
for p in (str(HERE), str(REPO)):
    if p not in sys.path:
        sys.path.insert(0, p)

pytest.importorskip("pyarrow")
pytest.importorskip("av")
pytest.importorskip("mcap_ros2")

import acc_datasets as D  # noqa: E402


class _Live:
    def __init__(self):
        self.srv = self.bench = None
        self.boot()

    def boot(self):
        import openyam_bench as yam
        from openyam_bench.description import default_description
        from openyam_bench.server.core import BenchServer
        from openyam_bench.server.mock import MockBackend

        srv = BenchServer(MockBackend(default_description("mock")), host="127.0.0.1", port=0)
        srv.run_in_thread()
        self.srv, self.bench = srv, yam.connect(f"ws://127.0.0.1:{srv.net.bound_port}")

    def drop(self):
        srv, b = self.srv, self.bench
        self.srv = self.bench = None
        srv.stop()
        try:
            b.close()
        except Exception:  # noqa: BLE001
            pass

    def sample(self):
        b = self.bench
        if b is None:
            return None
        try:
            return b.refresh(), b.cameras.read_all()
        except Exception:  # noqa: BLE001
            return None


def _wait(pred, timeout, what):
    deadline = time.monotonic() + timeout
    while not pred():
        assert time.monotonic() < deadline, f"timed out waiting for {what}"
        time.sleep(0.05)


@pytest.fixture(scope="module")
def exported(tmp_path_factory):
    from openyam_bench.portal.capture import Capture

    root = tmp_path_factory.mktemp("cap")
    live = _Live()
    cap = Capture(root, live.sample, mode="mock", min_free_bytes=1)
    try:
        snap = cap.start("acceptance self-test")
        sid = snap["id"]
        _wait(lambda: (cap.snapshot() or {}).get("frames", 0) >= 8, 30, "first frames")
        live.bench.left.move_joints([0.3, 0.55, 0.573, 0.2, 0.0, 0.0], duration=0.8, wait=True)
        live.drop()
        _wait(lambda: (cap.snapshot() or {}).get("gaps", 0) >= 1, 20, "a gap")
        t_back = time.time()
        live.boot()
        f0 = (cap.snapshot() or {}).get("frames", 0)
        _wait(lambda: (cap.snapshot() or {}).get("frames", 0) >= f0 + 6, 30, "frames after the gap")
        cap.stop()
        _wait(lambda: any(d["id"] == sid and d["status"] == "complete" for d in cap.datasets()), 120, "saved dataset")
        zp = cap.export(sid)
        cams = {n: (c.width, c.height) for n, c in live.bench.description.cameras.items()}
        yield {"zip": Path(zp), "id": sid, "cams": cams, "t_back": t_back, "tmp": tmp_path_factory.mktemp("x")}
    finally:
        cap.close()
        live.drop() if live.srv is not None else None


def test_real_capture_export_verifies(exported):
    checks, summary = D.verify_export(exported["zip"], extract_dir=exported["tmp"] / "ok", dataset_id=exported["id"],
                                      camera_sizes=exported["cams"], fps=10, min_frames=10, min_gaps=1, min_episodes=2,
                                      expect_interrupted=False, motion_side="left", motion_min_rad=0.1, still_side="right",
                                      frames_after_wall=exported["t_back"])
    failed = [c for c in checks if not c["ok"]]
    assert not failed, failed
    assert summary["episodes"] >= 2 and summary["gaps"] >= 1
    assert set(summary["videos"]) == {"top", "wrist_l", "wrist_r"}
    assert summary["motion_range_rad"]["left"] >= 0.1
    names = {c["name"] for c in checks}
    assert any("header stamps" in n for n in names) and any("decodes all frames" in n for n in names)


def test_tampered_export_fails(exported, tmp_path):
    bad = tmp_path / "bad.zip"
    with zipfile.ZipFile(exported["zip"]) as src, zipfile.ZipFile(bad, "w") as dst:
        dropped = None
        for item in src.infolist():
            if dropped is None and "/videos/observation.images.wrist_r/" in item.filename:
                dropped = item.filename
                continue
            dst.writestr(item, src.read(item.filename))
    assert dropped
    checks, _ = D.verify_export(bad, extract_dir=tmp_path / "x", dataset_id=exported["id"], camera_sizes=exported["cams"])
    failed = {c["name"] for c in checks if not c["ok"]}
    assert any("files match manifest" in n for n in failed)
    assert any("video wrist_r" in n for n in failed)


def test_wrong_expectations_fail(exported, tmp_path):
    checks, _ = D.verify_export(exported["zip"], extract_dir=tmp_path / "y", dataset_id="nope", fps=30, min_gaps=50,
                                expect_interrupted=True, camera_sizes={"top": (1, 1)})
    failed = {c["name"].split(": ", 1)[1] for c in checks if not c["ok"]}
    assert {"dataset id", "fps", "gaps recorded", "interruption recorded", "camera native sizes"} <= failed


def test_state_name_mapping():
    assert D.state_to_js_name("left_joint1") == "follower_l_joint1"
    assert D.state_to_js_name("right_finger_joint1") == "follower_r_finger_joint1"
