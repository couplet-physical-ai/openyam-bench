"""The Jane CPU fallback in the acceptance suite fires only on a real x86-64-v3 shortfall."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import acc_scenario as S  # noqa: E402
from openyam_bench.jane import assets  # noqa: E402

DETAIL = "Jane is not available: the champion's x86_64 build needs x86-64-v3 (this CPU lacks abm, xsave)"


class _Rec:
    def __init__(self):
        self.events, self.checks = [], []

    def event(self, name, **kw):
        self.events.append((name, kw))


def _scenario(run_disabled: bool = True, still: bool = True):
    sc = S.Scenario.__new__(S.Scenario)
    sc.rec = _Rec()
    sc.T = {"ui": 0.5}
    sc.checks = []
    sc.check = lambda name, ok, detail="", **_: sc.checks.append((name, bool(ok))) or bool(ok)

    class _Loc:
        first = None

        def is_disabled(self):
            return run_disabled

    loc = _Loc()
    loc.first = loc
    sc.page = type("Page", (), {"locator": lambda self, _sel: loc})()
    sc.wait_ui = lambda fn, timeout, what: fn() or None
    sc.sampler = type("Sampler", (), {"now": lambda self: 0.0})()
    sc.pump = lambda seconds: None
    sc.no_motion_window = lambda t0, t1, label: sc.check(label, still)
    return sc


@pytest.fixture
def x86(monkeypatch):
    monkeypatch.setattr(assets, "platform_tag", lambda: "linux-x86_64")


def test_fallback_needs_missing_flags_on_this_machine(monkeypatch, x86):
    monkeypatch.setattr(assets, "missing_cpu_flags", lambda *a, **k: [])
    sc = _scenario()
    assert sc._jane_cpu_unsupported({"ready": False, "detail": DETAIL}) is False
    assert sc.checks == []


def test_fallback_needs_the_cpu_reason(monkeypatch, x86):
    monkeypatch.setattr(assets, "missing_cpu_flags", lambda *a, **k: ["abm", "xsave"])
    sc = _scenario()
    assert sc._jane_cpu_unsupported({"ready": False, "detail": "Jane is not available: 3 missing"}) is False


def test_fallback_never_on_aarch64(monkeypatch):
    monkeypatch.setattr(assets, "platform_tag", lambda: "linux-aarch64")
    monkeypatch.setattr(assets, "missing_cpu_flags", lambda *a, **k: ["abm"])
    assert _scenario()._jane_cpu_unsupported({"ready": False, "detail": DETAIL}) is False


def test_fallback_checks_the_portal_fails_closed(monkeypatch, x86):
    monkeypatch.setattr(assets, "missing_cpu_flags", lambda *a, **k: ["abm", "xsave"])
    sc = _scenario()
    assert sc._jane_cpu_unsupported({"ready": False, "detail": DETAIL}) is True
    assert all(ok for _, ok in sc.checks) and len(sc.checks) == 4
    assert sc.rec.events[0][0] == "jane-cpu-unsupported"


def test_fallback_fails_when_run_stays_enabled_or_arms_move(monkeypatch, x86):
    monkeypatch.setattr(assets, "missing_cpu_flags", lambda *a, **k: ["abm"])
    for kw in ({"run_disabled": False}, {"still": False}):
        sc = _scenario(**kw)
        sc._jane_cpu_unsupported({"ready": False, "detail": DETAIL})
        assert not all(ok for _, ok in sc.checks)
