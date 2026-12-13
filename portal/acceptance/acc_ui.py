"""How the suite finds and reads the operator console (``openyam_bench/portal/web``).

Every selector lives here. The ``data-testid`` names marked CONTRACT are the portal's UI
contract (stable test ids); the others come from ``web/index.html`` and the UI notes
and have fallbacks, so a renamed secondary control fails one
check with a clear message instead of the whole run.

The pure predicates (``connected_from``, ``camera_live_from``, ``armed_from``) are unit tested.
"""

from __future__ import annotations

import re
from typing import Any

__all__ = [
    "tid", "CONNECTED_STATES", "connected_from", "armed_from", "armed_here_from", "camera_live_from", "read_attr",
    "read_connection", "read_arm_chip", "read_camera", "read_cameras", "first_visible", "click_testid", "gripper_selectors",
    "jog_selector", "step_options", "pick_step", "JS_CAMERA",
]

# CONTRACT test ids
CONNECTION, ARM, STOP, RESET, HOME = "connection", "arm", "stop", "reset", "home"
RECORD_TASK, RECORD_START, RECORD_STOP = "record-task", "record-start", "record-stop"
JANE_TASK, JANE_RUN, JANE_CHAT, JANE_SEND = "jane-task", "jane-run", "jane-chat", "jane-send"
DATASETS, EXPORT = "datasets", "export"
CAMERAS = ("top", "wrist_l", "wrist_r")

# index.html / UI notes (with fallbacks where it matters)
ARM_DIALOG, ARM_CONFIRM, ARM_STATE = "arm-dialog", "arm-confirm", "arm-state"
JOG_STEP, MODE_LABEL, RECORD_STATE = "jog-step", "mode", "record-state"
JANE_JOB, JANE_TRANSCRIPT, TELEOP_TOGGLE, TELEOP_PAD = "jane-job", "jane-transcript", "teleop-toggle", "teleop-pad"

CONNECTED_STATES = frozenset({"connected", "live", "online", "ok", "ready"})
ARMED_STATES = frozenset({"armed", "armed-here", "live"})
STALE_STATES = frozenset({"stale", "off", "down", "offline", "error", "waiting", "lost", "disconnected", "none", "missing"})
_NOT_CONNECTED_TEXT = re.compile(r"\b(dis|not |un)connected\b|\boffline\b|\breconnecting\b|\bconnecting\b|\blost\b|\bstale\b", re.I)
_CONNECTED_TEXT = re.compile(r"\bconnected\b|\blive\b", re.I)


def tid(name: str) -> str:
    return f'[data-testid="{name}"]'


def connected_from(info: dict | None) -> bool:
    """Does the connection indicator SAY connected? ``info`` = {"state": data-state, "text": text}."""
    if not info or not info.get("visible", True):
        return False
    state = (info.get("state") or "").strip().lower()
    if state:
        return state in CONNECTED_STATES
    text = info.get("text") or ""
    return bool(_CONNECTED_TEXT.search(text)) and not _NOT_CONNECTED_TEXT.search(text)


def armed_here_from(info: dict | None) -> bool:
    """Armed by THIS page (ui-notes: arm-state data-state ``armed``; ``armed-elsewhere`` is another page)."""
    if not info:
        return False
    state = (info.get("state") or "").strip().lower()
    if state:
        return state == "armed"
    return armed_from(info)


def armed_from(info: dict | None) -> bool:
    """Armed at all (by this page or another one)."""
    if not info:
        return False
    state = (info.get("state") or "").strip().lower()
    if state:
        return state in ARMED_STATES or (state.startswith("armed") and "dis" not in state)
    text = (info.get("text") or "").lower()
    return "armed" in text and "disarmed" not in text and "not armed" not in text


def camera_live_from(info: dict | None) -> bool:
    """The page shows a live image: visible, decoded, and not flagged stale."""
    if not info or not info.get("exists"):
        return False
    state = (info.get("state") or "").strip().lower()
    return (bool(info.get("visible")) and int(info.get("naturalWidth") or 0) > 0 and bool(info.get("complete"))
            and state not in STALE_STATES and not info.get("msgVisible"))


JS_CAMERA = """(name) => {
  const img = document.querySelector(`[data-testid="camera-${name}"]`);
  if (!img) return {exists: false};
  const fig = img.closest('[data-camera]') || img.parentElement;
  const msg = fig ? fig.querySelector('.feed-msg') : null;
  const vis = (el) => !!el && !el.hidden && el.getClientRects().length > 0 && getComputedStyle(el).visibility !== 'hidden'
      && getComputedStyle(el).display !== 'none' && parseFloat(getComputedStyle(el).opacity || '1') > 0.05;
  const r = img.getBoundingClientRect();
  return {exists: true, visible: vis(img), complete: !!img.complete, naturalWidth: img.naturalWidth || 0,
          naturalHeight: img.naturalHeight || 0, src: img.currentSrc || img.src || '',
          state: (fig && fig.classList.contains('is-off')) ? 'off' : (fig && fig.classList.contains('is-stale')) ? 'stale'
              : ((fig && fig.dataset.state) || img.dataset.state || ''),
          msgVisible: vis(msg) && !!(msg && msg.textContent.trim()), msg: msg ? msg.textContent.trim().slice(0, 160) : '',
          box: [Math.round(r.width), Math.round(r.height)]};
}"""

JS_CHIP = """(sel) => {
  const el = document.querySelector(sel);
  if (!el) return null;
  const vis = !el.hidden && el.getClientRects().length > 0;
  return {state: el.dataset.state || '', text: (el.innerText || el.textContent || '').trim().slice(0, 200), visible: vis};
}"""


# Latch every state the connection chip renders, so a short outage the page did show is not missed between samples:
# JS_WATCH_CHIP installs a MutationObserver that records each data-state / text; JS_WATCHED reads them back.
JS_WATCH_CHIP = """(sel) => {
  const el = document.querySelector(sel);
  window.__oyChip = [];
  if (!el) return false;
  const rec = () => window.__oyChip.push({state: el.dataset.state || '',
                                          text: (el.innerText || el.textContent || '').trim().slice(0, 200)});
  if (window.__oyChipObs) window.__oyChipObs.disconnect();
  window.__oyChipObs = new MutationObserver(rec);
  window.__oyChipObs.observe(el, {attributes: true, childList: true, subtree: true, characterData: true});
  rec();
  return true;
}"""
JS_WATCHED = """() => { const v = window.__oyChip || []; if (window.__oyChipObs) window.__oyChipObs.disconnect(); return v; }"""


def watch_connection(page) -> bool:
    return bool(page.evaluate(JS_WATCH_CHIP, tid(CONNECTION)))


def connection_history(page) -> list[dict]:
    return page.evaluate(JS_WATCHED) or []


JS_ATTR = """([sel, attr]) => { const el = document.querySelector(sel); return el ? (el.getAttribute(attr) || '') : null; }"""


def read_attr(page, testid: str, attr: str) -> str | None:
    """``data-state`` / ``data-status`` etc. of a test id (None when the element is missing)."""
    return page.evaluate(JS_ATTR, [tid(testid), attr])


def read_connection(page) -> dict | None:
    return page.evaluate(JS_CHIP, tid(CONNECTION))


def read_arm_chip(page) -> dict | None:
    return page.evaluate(JS_CHIP, tid(ARM_STATE))


def read_camera(page, name: str) -> dict:
    return page.evaluate(JS_CAMERA, name)


def read_cameras(page) -> dict[str, dict]:
    return {n: read_camera(page, n) for n in CAMERAS}


def first_visible(page, selectors: list[str], timeout_ms: int = 0):
    """The first locator among ``selectors`` that is visible now (or within ``timeout_ms``)."""
    import time

    deadline = time.monotonic() + timeout_ms / 1000.0
    while True:
        for sel in selectors:
            loc = page.locator(sel).first
            try:
                if loc.count() and loc.is_visible():
                    return loc
            except Exception:  # noqa: BLE001
                continue
        if time.monotonic() >= deadline:
            return None
        page.wait_for_timeout(100)


def click_testid(page, name: str, timeout_ms: int = 5000) -> None:
    page.locator(tid(name)).first.click(timeout=timeout_ms)


def gripper_selectors(side: str, action: str) -> list[str]:
    a = action.capitalize()
    return [
        tid(f"gripper-{side}-{action}"),
        f'[data-grip="{side}"] [data-action="{action}"]',
        f'[data-grip="{side}"] [data-gripper="{action}"]',
        f'[data-grip="{side}"] button:has-text("{a}")',
    ]


def jog_selector(side: str, joint: int, plus: bool) -> str:
    return tid(f"jog-{side}-{joint}-{'plus' if plus else 'minus'}")


def step_options(page) -> list[dict[str, Any]]:
    return page.evaluate("""(sel) => { const s = document.querySelector(sel); if (!s) return [];
      return Array.from(s.options).map(o => ({value: o.value, label: (o.label || o.textContent || '').trim(), disabled: o.disabled})); }""",
                         tid(JOG_STEP))


def pick_step(options: list[dict[str, Any]], want_deg: float) -> dict | None:
    """The jog-step option for ``want_deg`` degrees (by label like ``10°`` or a numeric value)."""
    best = None
    for o in options:
        if o.get("disabled"):
            continue
        m = re.search(r"([0-9]*\.?[0-9]+)\s*(°|deg)", o.get("label") or "")
        deg = float(m.group(1)) if m else None
        if deg is None:
            try:
                v = float(o.get("value"))
                deg = v if v > 0.75 else v * 57.29577951308232  # small values are radians
            except (TypeError, ValueError):
                continue
        if abs(deg - want_deg) < 1e-6:
            return o
        if deg <= want_deg + 1e-9 and (best is None or deg > best[0]):
            best = (deg, o)
    return best[1] if best else None
