"""Jane's harness (seed harness ``55be0610``) on the portal: escalation settings, the realtime skill, and the optional
language-model call that answers an escalated decision.

Semantics follow jane-hegemon ``floor/realtime.py`` and ``floor/escalation.py`` (origin/main 13332111):

- system prompt = ``AGENT.md`` + ``skills/realtime/SKILL.md`` (identical concatenation);
- settings = ``settings.json`` flattened over the realtime defaults (``escalation`` block wins);
- the model is configured from the environment (the same names as the other Jane repositories): ``JANE_LLM_API``
  (``openai`` = OpenAI-compatible Chat Completions, ``anthropic`` = Anthropic Messages API), ``JANE_LLM_BASE_URL``,
  ``JANE_LLM_API_KEY``, ``JANE_LLM_MODEL`` (default ``claude-opus-5-5``: on the floor Jane is Claude Opus 5.5) and
  ``JANE_LLM_EFFORT`` (``high``, the floor's, or ``xhigh``). Without ``JANE_LLM_API`` nothing is sent and every answer
  comes from the fast layer (the offline mode tests and CI use). The key is read per call and never logged, stored or
  echoed;
- one shift (one portal job) has ``max_calls_per_shift`` calls; an error, timeout or unparseable reply fails open to
  the fast layer's answer;
- the reply is typed JSON ``{"action", "why"}`` parsed the same way.

Every Jane-facing byte passes the Veil (:mod:`openyam_bench.jane.veil`, jane-hegemon AGENTS.md): no word of the
forbidden vocabulary (simulation, bookkeeping, grading, machinery), no file path; a message that still lints is not
sent (fail closed). The operator's UI and the job evidence keep their honest labels; they never reach the model.

What differs on the portal, on purpose (see portal-assets/jane/README.md, "Decisions"):

- there is no Jev (the lab's vision service between the fast layer and Jane). The triggers that fired on Jev's answer
  fire on the fast layer's own answer instead: no answer -> ``error``, GIVE_UP -> ``give_up``, not confident (or p
  below ``escalate_below``) -> ``low``; plus the harness's ``repeat_family_after`` trigger (floor/escalation.py, the L1
  path). Never on the monitor or a hold, as on the floor;
- the station is "OpenYAM bench" and the clock is the real local time, for a real or a simulated bench alike (the
  Veil: Jane is never told whether the bench is simulated).
"""

from __future__ import annotations

import base64
import datetime as dt
import hashlib
import io
import json
import os
import re
import time
import urllib.error
import urllib.request
from dataclasses import dataclass
from pathlib import Path

from . import assets as A
from . import veil

API_ENV = "JANE_LLM_API"            # "openai" (Chat Completions) or "anthropic" (Messages API); unset = off
URL_ENV = "JANE_LLM_BASE_URL"        # default: the provider's public endpoint below
KEY_ENV = "JANE_LLM_API_KEY"
MODEL_ENV = "JANE_LLM_MODEL"
EFFORT_ENV = "JANE_LLM_EFFORT"
APIS = ("openai", "anthropic")
DEFAULT_BASE_URLS = {"openai": "https://api.openai.com/v1", "anthropic": "https://api.anthropic.com"}
ANTHROPIC_VERSION = "2023-06-01"
MODEL = "claude-opus-5-5"   # floor/realtime.py MODEL: Jane is Opus 5.5
EFFORTS = ("high", "xhigh")  # floor/realtime.py uses "high"; xhigh is the only other effort allowed here

# floor/realtime.py DEFAULTS
DEFAULTS = {"escalate_below": 0.55, "on_give_up": True, "on_error": True, "accept_band": [0.35, 0.65],
            "max_calls_per_shift": 6, "timeout_s": 45, "max_images": 3, "image_side": 512, "max_tokens": 8000}
DECIDE_ACTIONS = ("RETRY_STAGE", "REGRASP", "REPLAN_TO_OBSERVED", "WAIT_CLEAR", "GIVE_UP")
CAM_ORDER = ("top", "wrist_l", "wrist_r")
REPEAT_WHY_L1 = "the same failure came back on attempt {n}, though the robot's own routine still suggests a step"
_WHY = {"give_up": "the fast layer chose to give up on this order",
        "low": "the fast layer is not confident about the next step",
        "error": "the fast layer had no answer"}


@dataclass(frozen=True)
class Harness:
    root: Path
    files_sha: str
    raw_settings: dict
    settings: dict
    system: str
    realtime_skill: str
    agent_notes: str


def flatten_settings(s: dict | None) -> dict:
    """floor/realtime.py flatten_settings: top-level scalars, then ``realtime``, then ``escalation``, over DEFAULTS."""
    s = s or {}
    flat = {k: v for k, v in s.items() if not isinstance(v, dict)}
    return {**DEFAULTS, **flat, **(s.get("realtime") or {}), **(s.get("escalation") or {})}


def system_prompt(agent: str, skill: str) -> str:
    """floor/realtime.py system_prompt: AGENT.md + '---' + the realtime skill."""
    return agent.strip() + "\n\n---\n\n" + skill.strip() + "\n"


def load(root: Path | None = None) -> Harness:
    """The harness from the verified asset tree (raises OSError / ValueError when it is not there)."""
    root = Path(root) if root is not None else A.assets_root()
    d = root / A.HARNESS_DIR
    raw = json.loads((d / "settings.json").read_text())
    skill = (d / "skills" / "realtime" / "SKILL.md").read_text()
    agent = (root / A.NOTES_DIR / "AGENT.md").read_text()
    return Harness(root=d, files_sha=A.files_sha(d), raw_settings=raw, settings=flatten_settings(raw),
                   system=system_prompt(agent, skill), realtime_skill=skill, agent_notes=agent)


# ---------------------------------------------------------------------------------------------------- triggers
def failure_kind(reason: str) -> str:
    """jane-hegemon veil/logs.py failure_kind without the Veil scrub: lowercase, numbers -> '#', spaces folded."""
    r = str(reason or "").lower()
    r = re.sub(r"[-+]?\d+(\.\d+)?", "#", r)
    r = re.sub(r"\s+", " ", r).strip()
    return r[:70] or "(no reason)"


def repeat_after(s: dict) -> int:
    try:
        return max(0, int(s.get("repeat_family_after") or 0))
    except (TypeError, ValueError):
        return 0


def repeat_trigger(s: dict, attempts: list) -> str | None:
    """floor/escalation.py repeat_trigger: the last attempt (n >= repeat_family_after) failed like the one before."""
    n_after = repeat_after(s)
    if n_after <= 0 or len(attempts) < 2:
        return None
    cur, prev = attempts[-1], attempts[-2]
    if cur.get("success") or prev.get("success"):
        return None
    if int(cur.get("n") or len(attempts)) < n_after:
        return None
    return "repeat" if failure_kind(cur.get("reason") or "") == failure_kind(prev.get("reason") or "") else None


def decide_trigger(s: dict, l1: dict | None, attempts: list) -> str | None:
    """The portal's decide trigger (no Jev): the fast layer's own answer stands where Jev's did on the floor."""
    if l1 is None:
        return "error" if s.get("on_error", True) else None
    if l1.get("action") == "GIVE_UP" and s.get("on_give_up", True):
        return "give_up"
    p = l1.get("p")
    if l1.get("confident") is False or (p is not None and float(p) < float(s["escalate_below"])):
        return "low"
    return repeat_trigger(s, attempts)


# ---------------------------------------------------------------------------------------------------- messages
def work_order_id(job_id: str) -> str:
    """floor/realtime.py work_order_id for an opaque id: WO-<4 digits> by hash."""
    return f"WO-{1000 + int(hashlib.sha256(str(job_id).encode()).hexdigest()[:8], 16) % 9000}"


def _reply_spec(allowed) -> str:
    return ('Reply with one JSON object and nothing else: {"action": "<' + " | ".join(allowed)
            + '>", "why": "<one plain sentence naming what you saw>"}')


def decide_message(*, work_order: str, station: str, procedure: str, stage: str, failure: str, history: list,
                   sensors: dict, l1: dict | None, trigger: str, attempt_n: int, cams: list, now: str | None = None) -> str:
    """floor/realtime.py decide_message in floor/escalation.py l1_message's form (the ``fast_layer`` block)."""
    why = REPEAT_WHY_L1.format(n=attempt_n) if trigger == "repeat" else _WHY.get(trigger, "the robot asked for help")
    state = {"work_order": work_order, "station": station,
             "local_time": now or dt.datetime.now().strftime("%A %d %B %Y, %H:%M:%S"),
             "procedure": procedure, "stage": stage or "(starting)",
             "failure": failure or "the robot's own check failed", "history": history, "sensors": sensors,
             "fast_layer": ({"answer": l1.get("action"), "recovery": l1.get("reflex"),
                             "confident": bool(l1.get("confident", True))} if l1 else {"answer": None}),
             "images": [f"cameras.{c}" for c in cams]}
    state = veil.scrub_obj(state)
    return ("The robot stopped after a failed attempt and needs the next step: " + why + ".\n\n"
            + json.dumps(state, indent=1, ensure_ascii=False) + "\n\n"
            + "Images are attached in the order listed under `images`.\n" + _reply_spec(DECIDE_ACTIONS))


def encode_images(frames: dict, side: int = 512, max_images: int = 3, quality: int = 85) -> list:
    """floor/realtime.py encode_images: [(cam, data URL)] in camera order, longest side <= side."""
    import numpy as np
    from PIL import Image

    out = []
    for cam in [c for c in CAM_ORDER if c in frames] + [c for c in frames if c not in CAM_ORDER]:
        if len(out) >= int(max_images):
            break
        im = Image.fromarray(np.ascontiguousarray(np.asarray(frames[cam])[..., :3]).astype(np.uint8))
        s = float(side) / max(im.size)
        if s < 1:
            im = im.resize((max(1, int(round(im.size[0] * s))), max(1, int(round(im.size[1] * s)))), Image.BILINEAR)
        b = io.BytesIO()
        im.convert("RGB").save(b, "JPEG", quality=quality)
        out.append((cam, "data:image/jpeg;base64," + base64.b64encode(b.getvalue()).decode("ascii")))
    return out


def _norm(a) -> str:
    return re.sub(r"[\s\-]+", "_", str(a or "").strip().upper())


def parse_reply(text, allowed) -> dict:
    """floor/realtime.py parse_reply: typed JSON {"action", "why"} (fenced or bare), else exactly one allowed token."""
    s = text if isinstance(text, str) else ""
    allowed = tuple(allowed)
    dec = json.JSONDecoder()
    for i in [m.start() for m in re.finditer(r"\{", s)]:
        try:
            obj, _ = dec.raw_decode(s, i)
        except ValueError:
            continue
        if not isinstance(obj, dict):
            continue
        a = _norm(obj.get("action") or obj.get("answer") or obj.get("next") or obj.get("choice"))
        if a in allowed:
            return {"action": a, "why": str(obj.get("why") or obj.get("reason") or "").strip()[:400], "parsed": "json"}
    up = s.upper()
    hits = {a for a in allowed if re.search(r"(?<![A-Z_])" + a + r"(?![A-Z_])", up)}
    if len(hits) == 1:
        return {"action": hits.pop(), "why": "", "parsed": "token"}
    raise ValueError(f"no typed answer in reply ({len(s)} chars)")


# ---------------------------------------------------------------------------------------------------- the gateway
def _anthropic_image(url: str) -> dict:
    """A ``data:<type>;base64,<data>`` URL as an Anthropic image block (other URLs as a URL source)."""
    if url.startswith("data:") and ";base64," in url:
        head, data = url[5:].split(";base64,", 1)
        return {"type": "image", "source": {"type": "base64", "media_type": head or "image/jpeg", "data": data}}
    return {"type": "image", "source": {"type": "url", "url": url}}


def _content_text(msg: dict) -> str:
    c = (msg or {}).get("content")
    if isinstance(c, list):
        return "".join(p.get("text", "") for p in c if isinstance(p, dict))
    return c or ""


def _api() -> str:
    return (os.environ.get(API_ENV) or "").strip().lower()


class Gateway:
    """One synchronous model call (floor/realtime.py Gateway). Never raises; the configuration and key are read per
    call. ``openai``: POST {base}/chat/completions; ``anthropic``: POST {base}/v1/messages."""

    def __init__(self, url: str | None = None, model: str | None = None, effort: str | None = None,
                 api: str | None = None):
        self._api = (api or "").strip().lower() or None
        self._url = url
        self.model = model or os.environ.get(MODEL_ENV) or MODEL
        e = (effort or os.environ.get(EFFORT_ENV) or "high").strip().lower()
        self.effort = e if e in EFFORTS else "high"
        self.effort_param = "reasoning_effort"

    @property
    def api(self) -> str:
        return self._api or _api()

    @property
    def url(self) -> str:
        api = self.api
        base = (self._url or os.environ.get(URL_ENV) or DEFAULT_BASE_URLS.get(api, "")).rstrip("/")
        if api == "anthropic":
            return base + "/messages" if base.endswith("/v1") else base + "/v1/messages"
        return base + "/chat/completions" if base and not base.endswith("/chat/completions") else base

    def configured(self) -> bool:
        """On when JANE_LLM_API names a supported API and there is a key (or a base URL of a server that needs none)."""
        return self.api in APIS and bool(os.environ.get(KEY_ENV) or self._url or os.environ.get(URL_ENV))

    def describe(self) -> str:
        if self.api and self.api not in APIS:
            return f"off ({API_ENV}={self.api!r} is not one of {', '.join(APIS)})"
        if not self.configured():
            return f"off ({API_ENV} / {KEY_ENV} not set: escalations are recorded, not sent)"
        host = self.url.split("://", 1)[-1].split("/", 1)[0]
        return f"on ({self.api}, {self.model}, effort {self.effort}, {host})"

    def _effort(self) -> dict:
        if self.api == "anthropic" or self.effort_param != "reasoning_effort":
            return {"thinking": {"type": "adaptive"}, "output_config": {"effort": self.effort}}
        return {"reasoning_effort": self.effort}

    def _post(self, body: dict, key: str, timeout_s: float):
        headers = {"Content-Type": "application/json", "User-Agent": "openyam-portal-jane/1"}
        if self.api == "anthropic":
            headers["anthropic-version"] = ANTHROPIC_VERSION
            if key:
                headers["x-api-key"] = key
        elif key:
            headers["Authorization"] = f"Bearer {key}"
        req = urllib.request.Request(self.url, data=json.dumps(body).encode(), method="POST", headers=headers)
        try:
            with urllib.request.urlopen(req, timeout=max(1.0, timeout_s)) as r:
                return r.status, r.read()
        except urllib.error.HTTPError as e:
            try:
                raw = e.read()
            except Exception:  # noqa: BLE001
                raw = b""
            finally:
                e.close()
            return e.code, raw

    def ask(self, system: str, text: str, images: list, *, timeout_s: float = 45.0, max_tokens: int = 8000) -> dict:
        """-> {"ok", "text", "latency_ms", "usage", "error"}."""
        key = os.environ.get(KEY_ENV, "")
        t0 = time.perf_counter()
        if not self.configured():
            return {"ok": False, "error": "not_configured", "latency_ms": 0.0}
        hits = veil.lint(system + "\n" + text)
        if hits:   # fail closed: a Jane-facing message that names what she must not see is never sent
            return {"ok": False, "error": "veil", "veil": hits, "latency_ms": 0.0}

        def clean(s: str) -> str:
            s = re.sub(r"(?i)bearer\s+\S+", "Bearer ***", str(s))
            return (s.replace(key, "***") if key else s)[:300]

        anthropic = self.api == "anthropic"
        if anthropic:
            content = [{"type": "text", "text": text}] + [_anthropic_image(u) for _, u in images]
            body = {"model": self.model, "max_tokens": int(max_tokens), "system": system,
                    "messages": [{"role": "user", "content": content}]}
        else:
            content = [{"type": "text", "text": text}] + [{"type": "image_url", "image_url": {"url": u}} for _, u in images]
            body = {"model": self.model, "max_tokens": int(max_tokens),
                    "messages": [{"role": "system", "content": system}, {"role": "user", "content": content}]}
        status, raw = None, b""
        for _ in range(2):
            left = float(timeout_s) - (time.perf_counter() - t0)
            if left <= 0:
                break
            try:
                status, raw = self._post({**body, **self._effort()}, key, left)
            except Exception as e:  # noqa: BLE001 - timeout, DNS, TLS, reset: fail open
                return {"ok": False, "error": clean(f"{type(e).__name__}: {e}"),
                        "latency_ms": 1e3 * (time.perf_counter() - t0)}
            if status == 400 and not anthropic and self.effort_param == "reasoning_effort" and b"reasoning_effort" in raw:
                self.effort_param = "output_config"   # floor/realtime.py: the native effort form
                continue
            break
        lat = 1e3 * (time.perf_counter() - t0)
        if status != 200:
            return {"ok": False, "error": clean(f"http_{status}: {raw[:300].decode('utf-8', 'replace')}"),
                    "latency_ms": lat}
        try:
            d = json.loads(raw)
            usage = d.get("usage") or {}
            if anthropic:
                msg = {"content": [b for b in d.get("content") or [] if isinstance(b, dict) and b.get("type") == "text"]}
                usage = {"prompt_tokens": usage.get("input_tokens"), "completion_tokens": usage.get("output_tokens"),
                         "total_tokens": (usage.get("input_tokens") or 0) + (usage.get("output_tokens") or 0)}
            else:
                msg = (d.get("choices") or [{}])[0].get("message") or {}
        except Exception as e:  # noqa: BLE001
            return {"ok": False, "error": clean(f"bad_json: {e}"), "latency_ms": lat}
        return {"ok": True, "text": _content_text(msg), "latency_ms": lat, "model": d.get("model"),
                "usage": {k: usage.get(k) for k in ("prompt_tokens", "completion_tokens", "total_tokens")}}


class Realtime:
    """Jane realtime for one shift (one portal job): budget, the call and its record (floor/realtime.py Realtime)."""

    def __init__(self, harness: Harness, gateway: Gateway | None = None):
        self.h = harness
        self.s = harness.settings
        self.gw = gateway or Gateway()
        self.n_calls = 0
        self.skips = {"budget": 0, "no_key": 0}

    def ask(self, text: str, images: list, allowed) -> dict:
        """-> {"sent", "ok", "action"?, "why"?, "latency_ms", "error"?, "skipped"?}."""
        if self.n_calls >= int(self.s["max_calls_per_shift"]):
            self.skips["budget"] += 1
            return {"sent": False, "ok": False, "skipped": "budget", "latency_ms": 0.0}
        hits = veil.lint(self.h.system + "\n" + text)
        if hits:
            self.skips["veil"] = self.skips.get("veil", 0) + 1
            return {"sent": False, "ok": False, "skipped": "veil", "veil": hits, "latency_ms": 0.0}
        if not self.gw.configured():
            self.skips["no_key"] += 1
            return {"sent": False, "ok": False, "skipped": "no_key", "latency_ms": 0.0}
        self.n_calls += 1
        res = self.gw.ask(self.h.system, text, images, timeout_s=float(self.s["timeout_s"]),
                          max_tokens=int(self.s["max_tokens"]))
        out = {"sent": True, **res}
        if res.get("ok"):
            try:
                out.update(parse_reply(res.get("text"), allowed))
            except ValueError as e:
                out.update(ok=False, error=f"unparsed: {e}")
        if "text" in out:
            out["text"] = str(out["text"])[:2000]
        return out
