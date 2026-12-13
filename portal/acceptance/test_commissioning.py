"""First use of a key-protected tower, with the vendor API on a private loopback test socket.

This test complements the motion/fault scenarios. Nothing here can address a real tower:
the portal starts without a config, discovery is pinned to our ephemeral fake and no motion
is requested, even from the fake. No screenshots or traces of the one-time key are saved.
"""
from __future__ import annotations

import json
import secrets
import socket
import threading
import time

import pytest
import uvicorn

from openyam_bench import doctor
from openyam_bench.portal.app import PortalConfig, create_app
from tests.test_portal_anvil_fakes import FakeAnvilWeb


def test_first_connect_to_loopback_vendor(tmp_path):
    pw = pytest.importorskip("playwright.sync_api")
    fake = FakeAnvilWeb().start()
    probes = []

    def local_only(*, host, config, scan, fix, mapping):
        assert host == "127.0.0.1" and not scan and fake.port > 0
        probes.append(fix)
        return doctor.diagnose(config=config, host=host, port=fake.port, scan=False, fix=fix, mapping=mapping,
                               local_root=tmp_path / "no-hardware")

    key = secrets.token_urlsafe(32)
    try:
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
            cfg = PortalConfig(mode="anvil", root=tmp_path, port=port)
            app = create_app(cfg, operator_key=key, doctor=local_only)
            server = uvicorn.Server(uvicorn.Config(app, ws="none", access_log=False, log_level="error"))
            thread = threading.Thread(target=server.run, kwargs={"sockets": [sock]}, daemon=True)
            thread.start()
            try:
                deadline = time.monotonic() + 15
                while not server.started and thread.is_alive() and time.monotonic() < deadline:
                    time.sleep(0.05)
                assert server.started
                base = f"http://127.0.0.1:{port}"
                with pw.sync_playwright() as playwright:
                    browser = playwright.chromium.launch()
                    try:
                        page = browser.new_page()
                        page.set_default_timeout(15000)
                        assert page.request.get(base + "/api/state").status == 401
                        page.goto(base + "/#key=" + key)
                        field = page.get_by_test_id("doctor-host")
                        field.wait_for(state="visible")
                        assert "#key=" not in page.url
                        assert not cfg.config_path.exists()
                        field.fill("127.0.0.1")
                        page.get_by_test_id("setup-auto-mode").click()
                        page.get_by_test_id("setup-auto").click()
                        page.get_by_test_id("setup-auto-log").get_by_text("Connected with live joint readings.").wait_for(timeout=45000)
                        checks = page.get_by_test_id("joint-checks").locator('li[data-status="ok"]')
                        pw.expect(checks).to_have_count(4, timeout=20000)
                        assert probes == [False, True]
                        saved = json.loads(cfg.config_path.read_text())
                        assert (saved["interface"], saved["host"], saved["port"]) == ("anvil-web", "127.0.0.1", fake.port)
                        assert saved["cameras"] == {"top": "pole_cam", "wrist_l": "left_wrist_cam", "wrist_r": "right_wrist_cam"}
                        state = page.request.get(base + "/api/state").json()
                        assert state["connected"] and not state["armed"] and not state["preview"]
                        assert all(len(state["arms"][side]["q"]) == 6 for side in ("left", "right"))
                        assert len(state["cameras"]) == 3 and all(cam["live"] for cam in state["cameras"])
                        assert page.get_by_test_id("setup-arm").is_disabled()
                        assert not fake.commands and not fake.mutating_requests()
                    finally:
                        browser.close()
            finally:
                server.should_exit = True
                thread.join(timeout=35)
                assert not thread.is_alive()
    finally:
        fake.stop()
