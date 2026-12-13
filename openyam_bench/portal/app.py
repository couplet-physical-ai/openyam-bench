"""The portal web app: :func:`create_app` builds the FastAPI application.

The app is a thin, synchronous JSON API over four independently owned modules, all bound
late (looked up when used) so each can land, fail or be missing on its own:

- ``openyam_bench.portal.runtime.Runtime``: supervised backend + camera consumers
- ``openyam_bench.portal.capture.Capture``: recording sessions and datasets
- ``openyam_bench.jane``: task catalog, task runs and chat
- ``openyam_bench.doctor.diagnose``: hardware checks and config fixes

Motion only goes through :mod:`openyam_bench.portal.controls`. Security model:

- ``--preview`` runs the simulator only (never ``anvil``), never discovers hardware and needs
  no operator key (run it behind your own access control).
- Otherwise a non-loopback bind or ``anvil`` mode needs the local operator key, from
  ``--token-file`` or ``root/operator.key`` (created 0600 on first use). ``POST /api/login``
  exchanges it for an HttpOnly, SameSite=Strict cookie; ``Authorization: Bearer <key>``
  also works for scripts. Keys and cookies are never logged.
- GET never mutates. Every POST must be ``application/json`` and same-origin
  (``Origin``/``Sec-Fetch-Site``); a loopback bind also checks ``Host`` (DNS rebinding).
  No WebSocket endpoints are served (the CLI also starts uvicorn with ``ws="none"``).
"""

from __future__ import annotations

import hashlib
import hmac
import importlib
import ipaddress
import json
import logging
import math
import os
import re
import secrets
import threading
import time
from contextlib import asynccontextmanager
from dataclasses import asdict, dataclass, field, is_dataclass
from pathlib import Path
from typing import Any, Callable
from urllib.parse import urlsplit

from fastapi import Depends, FastAPI, HTTPException, Request
from fastapi.exceptions import RequestValidationError
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, Response
from starlette.concurrency import run_in_threadpool
from starlette.datastructures import MutableHeaders
from starlette.exceptions import HTTPException as StarletteHTTPException
from starlette.staticfiles import StaticFiles

from .._version import __version__
from .controls import ControlError, Controls, _call_bounded
from .events import EventLog

__all__ = [
    "create_app",
    "PortalConfig",
    "load_operator_key",
    "operator_link",
    "is_loopback_host",
    "MODES",
    "CAMERAS",
    "DEFAULT_ROOT",
]

log = logging.getLogger("openyam_bench.portal")

MODES = ("mock", "mujoco", "anvil")
SIM_MODES = ("mock", "mujoco")
CAMERAS = ("top", "wrist_l", "wrist_r")
DEFAULT_ROOT = Path("~/.local/share/openyam-portal")
KEY_FILE = "operator.key"
CONFIG_FILE = "bench.json"
COOKIE = "openyam_portal"
COOKIE_MAX_AGE = 30 * 24 * 3600
WEB_DIR = Path(__file__).resolve().parent / "web"
MAX_BODY = 1 << 20
_LOOPBACK_NAMES = frozenset({"127.0.0.1", "localhost", "::1"})
_DATASET_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")
_CONTROL_CHARS = re.compile(r"[\x00-\x1f\x7f]")

CSP = ("default-src 'self'; img-src 'self' blob: data:; style-src 'self' 'unsafe-inline'; script-src 'self'; "
       "connect-src 'self'; object-src 'none'; base-uri 'none'; frame-ancestors 'none'; form-action 'self'")
SECURITY_HEADERS = {
    "x-content-type-options": "nosniff",
    "referrer-policy": "no-referrer",
    "x-frame-options": "DENY",
    "content-security-policy": CSP,
    "permissions-policy": "camera=(), microphone=(), geolocation=()",
    "cross-origin-opener-policy": "same-origin",
}


# ---------------------------------------------------------------------- configuration
def is_loopback_host(host: str) -> bool:
    h = (host or "").strip().strip("[]").lower()
    if h == "localhost":
        return True
    try:
        return ipaddress.ip_address(h).is_loopback
    except ValueError:
        return False


@dataclass
class PortalConfig:
    """Service settings (the CLI flags)."""

    mode: str = "mock"
    preview: bool = False
    host: str = "127.0.0.1"
    port: int = 8787
    root: Path = field(default_factory=lambda: DEFAULT_ROOT.expanduser())
    token_file: Path | None = None
    sdk_port: int = 0  # internal 127.0.0.1 SDK WebSocket port for the runtime (0 = any free)
    allow_hosts: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.mode not in MODES:
            raise ValueError(f"mode must be one of {', '.join(MODES)}")
        if self.preview and self.mode not in SIM_MODES:
            raise ValueError("--preview runs the simulator only (mock or mujoco), never anvil hardware")
        self.root = Path(self.root).expanduser()
        if self.token_file is not None:
            self.token_file = Path(self.token_file).expanduser()
        self.allow_hosts = tuple(h.strip().strip("[]").lower() for h in self.allow_hosts if h and h.strip())
        if not 0 <= int(self.port) <= 65535 or not 0 <= int(self.sdk_port) <= 65535:
            raise ValueError("ports must be 0..65535")

    @property
    def loopback(self) -> bool:
        return is_loopback_host(self.host)

    @property
    def auth_required(self) -> bool:
        return (not self.preview) and (self.mode == "anvil" or not self.loopback)

    @property
    def config_path(self) -> Path:
        return self.root / CONFIG_FILE

    def allowed_hosts(self) -> frozenset[str] | None:
        """``Host`` header names accepted, or ``None`` for any (auth or preview proxy)."""
        if self.loopback and not self.preview:
            return _LOOPBACK_NAMES | frozenset(self.allow_hosts)
        if self.allow_hosts:
            extra = {self.host.strip("[]").lower()} if not self.preview else set()
            return _LOOPBACK_NAMES | frozenset(self.allow_hosts) | frozenset(extra)
        return None


def ensure_root(root: Path) -> Path:
    root = Path(root).expanduser()
    root.mkdir(parents=True, exist_ok=True, mode=0o700)
    return root


def load_operator_key(cfg: PortalConfig, *, create: bool = True) -> str:
    """The local operator secret: ``--token-file`` if given, else ``root/operator.key``
    (created with mode 0600 if missing, reused otherwise). Never logged."""
    if cfg.token_file is not None:
        p = cfg.token_file
        try:
            text = p.read_text(encoding="utf-8").strip()
        except OSError as e:
            raise ValueError(f"cannot read --token-file {p}: {e.strerror or e}") from None
        if len(text) < 16:
            raise ValueError(f"--token-file {p} must hold a secret of at least 16 characters")
        try:
            if p.stat().st_mode & 0o077:
                log.warning("token file %s is readable by other users; chmod 600 it", p)
        except OSError:
            pass
        return text
    root = ensure_root(cfg.root)
    path = root / KEY_FILE
    if path.exists():
        text = path.read_text(encoding="utf-8").strip()
        if len(text) >= 16:
            return text
        if not create:
            raise ValueError(f"{path} is empty")
        path.unlink()
    elif not create:
        raise FileNotFoundError(str(path))
    key = secrets.token_urlsafe(32)
    tmp = root / f".{KEY_FILE}.{os.getpid()}.{secrets.token_hex(4)}.tmp"
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(key + "\n")
            f.flush()
            os.fsync(f.fileno())
        try:
            os.link(tmp, path)  # atomic create-if-absent: a concurrent creator wins cleanly
        except FileExistsError:
            return path.read_text(encoding="utf-8").strip()
    finally:
        tmp.unlink(missing_ok=True)
    log.info("created a new operator key file %s (mode 0600)", path)
    return key


def operator_link(cfg: PortalConfig, key: str | None) -> str:
    """The local operator link (``/#key=...`` when a key is needed). Print it once to a
    terminal only; never write it to the service log."""
    host = cfg.host.strip("[]")
    if host in ("", "0.0.0.0", "::"):
        host = "127.0.0.1"
    if ":" in host:
        host = f"[{host}]"
    base = f"http://{host}:{cfg.port}/"
    return f"{base}#key={key}" if key else base


# ---------------------------------------------------------------------- JSON
def jsonable(o: Any) -> Any:
    """Plain JSON values: numpy arrays/scalars to lists/numbers, NaN/inf to null."""
    if o is None or isinstance(o, (str, bool, int)):
        return o
    if isinstance(o, float):
        return o if math.isfinite(o) else None
    if isinstance(o, dict):
        return {str(k): jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple, set, frozenset)):
        return [jsonable(v) for v in o]
    if isinstance(o, Path):
        return str(o)
    if hasattr(o, "tolist"):
        return jsonable(o.tolist())
    if is_dataclass(o) and not isinstance(o, type):
        return jsonable(asdict(o))
    if hasattr(o, "to_wire"):
        return jsonable(o.to_wire())
    return str(o)


class PortalJSON(JSONResponse):
    def render(self, content: Any) -> bytes:
        return json.dumps(jsonable(content), ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode("utf-8")


def _err(status: int, detail: str, headers: dict | None = None) -> PortalJSON:
    return PortalJSON({"detail": str(detail)}, status_code=status, headers=headers)


# ---------------------------------------------------------------------- auth
class Auth:
    def __init__(self, key: str | None, required: bool):
        if required and not key:
            raise ValueError("an operator key is required for this configuration")
        self.required = bool(required)
        self._key = key or ""

    def session_value(self) -> str:
        return hmac.new(self._key.encode("utf-8"), b"openyam-portal/session/v1", hashlib.sha256).hexdigest()

    def check_key(self, candidate: Any) -> bool:
        if not isinstance(candidate, str) or not candidate or not self._key:
            return False
        return hmac.compare_digest(candidate.strip().encode("utf-8"), self._key.encode("utf-8"))

    def authenticated(self, request: Request) -> bool:
        if not self.required:
            return True
        cookie = request.cookies.get(COOKIE)
        if cookie and hmac.compare_digest(cookie.encode("utf-8", "ignore"), self.session_value().encode("utf-8")):
            return True
        authz = request.headers.get("authorization", "")
        if authz[:7].lower() == "bearer " and self.check_key(authz[7:]):
            return True
        return False


# ---------------------------------------------------------------------- request guard
def _split_host(value: str, default_port: int | None) -> tuple[str, int | None]:
    v = (value or "").strip().lower()
    if v.startswith("["):
        end = v.find("]")
        host, rest = v[1:end], v[end + 1:]
        port = int(rest[1:]) if rest.startswith(":") and rest[1:].isdigit() else default_port
        return host, port
    if v.count(":") == 1:
        host, _, p = v.partition(":")
        return host, int(p) if p.isdigit() else default_port
    return v, default_port


def _same_origin(origin: str, host_header: str, extra_hosts: tuple[str, ...]) -> bool:
    try:
        o = urlsplit(origin)
    except ValueError:
        return False
    if o.scheme not in ("http", "https") or not o.hostname:
        return False
    default = 443 if o.scheme == "https" else 80
    try:
        o_port = o.port or default
    except ValueError:
        return False
    h_host, h_port = _split_host(host_header, default)
    if o.hostname.lower() == h_host and o_port == h_port:
        return True
    return o.hostname.lower() in extra_hosts


class GuardMiddleware:
    """Host / origin / content-type checks and security headers (pure ASGI)."""

    def __init__(self, app: Any, *, allowed_hosts: frozenset[str] | None, extra_origins: tuple[str, ...] = (), max_body: int = MAX_BODY):
        self.app = app
        self.allowed_hosts = allowed_hosts
        self.extra_origins = extra_origins
        self.max_body = max_body

    async def _reject(self, scope: dict, send: Callable, status: int, detail: str) -> None:
        if scope["type"] == "websocket":
            await send({"type": "websocket.close", "code": 1008})
            return
        body = json.dumps({"detail": detail}).encode()
        headers = [(b"content-type", b"application/json"), (b"content-length", str(len(body)).encode())]
        headers += [(k.encode(), v.encode()) for k, v in SECURITY_HEADERS.items()]
        await send({"type": "http.response.start", "status": status, "headers": headers})
        await send({"type": "http.response.body", "body": body})

    async def __call__(self, scope: dict, receive: Callable, send: Callable) -> None:
        kind = scope["type"]
        if kind not in ("http", "websocket"):
            await self.app(scope, receive, send)
            return
        headers = {k.decode("latin-1").lower(): v.decode("latin-1") for k, v in scope.get("headers", [])}
        path = scope.get("path", "")
        host = headers.get("host", "")
        if self.allowed_hosts is not None and path != "/healthz":
            if _split_host(host, None)[0] not in self.allowed_hosts:
                await self._reject(scope, send, 403, "Host not allowed")
                return
        if kind == "websocket":
            origin = headers.get("origin")
            if not origin or not _same_origin(origin, host, self.extra_origins):
                await self._reject(scope, send, 403, "Cross-origin WebSocket refused")
                return
            await self.app(scope, receive, send)
            return
        method = scope.get("method", "GET").upper()
        if method not in ("GET", "HEAD", "OPTIONS"):
            site = headers.get("sec-fetch-site")
            if site is not None and site not in ("same-origin", "none"):
                await self._reject(scope, send, 403, "Cross-site request refused")
                return
            origin = headers.get("origin")
            if origin is not None and not _same_origin(origin, host, self.extra_origins):
                await self._reject(scope, send, 403, "Cross-origin request refused")
                return
            ctype = headers.get("content-type", "").split(";", 1)[0].strip().lower()
            if ctype != "application/json":
                await self._reject(scope, send, 415, "Content-Type must be application/json")
                return
            cl = headers.get("content-length")
            if cl is not None and (not cl.isdigit() or int(cl) > self.max_body):
                await self._reject(scope, send, 413, "Request body too large")
                return

        async def send_with_headers(message: dict) -> None:
            if message["type"] == "http.response.start":
                h = MutableHeaders(scope=message)
                for k, v in SECURITY_HEADERS.items():
                    if k not in h:
                        h[k] = v
                if path.startswith("/api/") and "cache-control" not in h:
                    h["cache-control"] = "no-store"
            await send(message)

        await self.app(scope, receive, send_with_headers)


class WebFiles(StaticFiles):
    """The UI's static files (owned by the UI slice): no caching, JSON 404 under /api."""

    async def get_response(self, path: str, scope: dict) -> Response:
        if path == "api" or path.startswith("api/"):
            return _err(404, "Not found")
        resp = await super().get_response(path, scope)
        resp.headers.setdefault("cache-control", "no-cache")
        return resp


# ---------------------------------------------------------------------- services
class ServiceUnavailable(Exception):
    pass


def _placeholder_snapshot(mode: str, detail: str) -> dict:
    return {
        "connected": False,
        "mode": mode,
        "epoch": "",
        "detail": detail,
        "arms": {},
        "seq": 0,
        "cameras": [{"name": n, "live": False, "age_ms": None, "seq": 0, "width": 0, "height": 0} for n in CAMERAS],
    }


def _real_runtime(cfg: PortalConfig, on_event: Callable[[str], Any] | None = None) -> Any:
    from .runtime import Runtime  # late-bound: owned by the runtime slice

    kw: dict[str, Any] = {"on_event": on_event} if on_event is not None else {}
    return Runtime(root=cfg.root, mode=cfg.mode, config=cfg.config_path, port=cfg.sdk_port, **kw)


def _config_camera_topics(path: Path) -> Callable[[], dict | None]:
    """The doctor's camera mapping (ROS topics only), read at each recording start."""

    def read() -> dict | None:
        try:
            cams = json.loads(Path(path).read_text(encoding="utf-8")).get("cameras") or {}
        except (OSError, ValueError, AttributeError):
            return None
        out = {k: v for k, v in cams.items() if k in CAMERAS and isinstance(v, str) and v.startswith("/")}
        return out or None

    return read


def _real_capture(cfg: PortalConfig, sample: Callable[[], Any]) -> Any:
    from .capture import Capture  # late-bound: owned by the capture slice

    if cfg.mode == "anvil":
        return Capture(cfg.root, sample, mode=cfg.mode, camera_topics=_config_camera_topics(cfg.config_path))
    return Capture(cfg.root, sample, mode=cfg.mode)


class RuntimeHost:
    """Owns the runtime: builds it late, starts it off the request path, reports honestly
    when it is missing or failed. Controls and the API talk to this object."""

    def __init__(self, cfg: PortalConfig, events: EventLog, *, inner: Any = None, factory: Callable[[PortalConfig], Any] | None = None):
        self.cfg = cfg
        self.events = events
        self.inner = inner
        self._factory = factory or (lambda c: _real_runtime(c, on_event=lambda m: events.add(f"Runtime: {m}")))
        self.state = "idle"  # idle | starting | running | failed | unavailable | closed
        self.detail = "Not started"
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None

    def _ensure_inner(self) -> Any:
        if self.inner is None:
            try:
                self.inner = self._factory(self.cfg)
            except Exception as e:  # noqa: BLE001
                self.state, self.detail = "unavailable", f"runtime unavailable: {type(e).__name__}: {e}"
                self.events.add(f"Runtime unavailable: {type(e).__name__}: {e}", level=logging.ERROR)
                return None
        return self.inner

    def start(self) -> None:
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self.state, self.detail = "starting", "Starting the runtime"
            self._thread = threading.Thread(target=self._start_main, daemon=True, name="portal-runtime-start")
            self._thread.start()

    def _start_main(self) -> None:
        inner = self._ensure_inner()
        if inner is None:
            return
        try:
            inner.start()
            self.state, self.detail = "running", ""
        except Exception as e:  # noqa: BLE001
            self.state, self.detail = "failed", f"runtime failed to start: {type(e).__name__}: {e}"
            self.events.add(f"Runtime failed to start: {type(e).__name__}: {e}", level=logging.ERROR)
            log.exception("runtime start failed")

    def wait_started(self, timeout: float) -> None:
        t = self._thread
        if t is not None:
            t.join(timeout)

    def snapshot(self) -> dict:
        inner = self.inner
        if inner is None or self.state in ("unavailable", "idle"):
            return _placeholder_snapshot(self.cfg.mode, self.detail)
        try:
            snap = inner.snapshot()
        except Exception as e:  # noqa: BLE001
            return _placeholder_snapshot(self.cfg.mode, f"runtime snapshot failed: {type(e).__name__}: {e}")
        if not isinstance(snap, dict):
            return _placeholder_snapshot(self.cfg.mode, "runtime returned an invalid snapshot")
        if self.state in ("starting", "failed") and not snap.get("detail"):
            snap = {**snap, "detail": self.detail}
        if self.cfg.preview and snap.get("mode") not in SIM_MODES:
            # defense in depth: preview never presents (or lets anyone drive) hardware
            return _placeholder_snapshot(self.cfg.mode, "preview refused a non-simulator runtime")
        return snap

    @property
    def bench(self) -> Any:
        inner = self.inner
        if inner is None:
            return None
        if self.cfg.preview:
            try:
                if inner.snapshot().get("mode") not in SIM_MODES:
                    return None
            except Exception:  # noqa: BLE001
                return None
        try:
            return inner.bench
        except Exception:  # noqa: BLE001
            return None

    def frame(self, name: str) -> Any:
        inner = self.inner
        return inner.frame(name) if inner is not None else None

    def jpeg(self, name: str) -> bytes | None:
        inner = self.inner
        return inner.jpeg(name) if inner is not None else None

    def sample(self) -> Any:
        inner = self.inner
        return inner.sample() if inner is not None else None

    def reconnect(self) -> None:
        inner = self._ensure_inner()
        if inner is None:
            raise ServiceUnavailable(self.detail)
        if self.state in ("failed", "idle"):
            self.state, self.detail = "starting", "Starting the runtime"
            try:
                inner.start()
                self.state, self.detail = "running", ""
            except Exception as e:  # noqa: BLE001
                self.state, self.detail = "failed", f"runtime failed to start: {type(e).__name__}: {e}"
                raise
            return
        inner.reconnect()

    def info(self) -> dict:
        return {"available": self.state not in ("unavailable",), "state": self.state, "detail": self.detail}

    def close(self) -> None:
        inner = self.inner
        self.state = "closed"
        if inner is not None:
            try:
                _call_bounded(inner.close, 20.0, "runtime-close")
            except Exception as e:  # noqa: BLE001
                log.warning("runtime close: %s", e)


class CaptureHost:
    """Owns the capture module (built late, off the request path)."""

    def __init__(self, cfg: PortalConfig, runtime: RuntimeHost, events: EventLog, *, inner: Any = None,
                 factory: Callable[[PortalConfig, Callable[[], Any]], Any] | None = None):
        self.cfg = cfg
        self.runtime = runtime
        self.events = events
        self.inner = inner
        self._factory = factory or _real_capture
        self.state = "ready" if inner is not None else "idle"
        self.detail = ""
        self._lock = threading.Lock()

    def start(self) -> None:
        if self.inner is not None:
            self.state = "ready"
            return
        self.state, self.detail = "starting", "Capture is starting"
        threading.Thread(target=self._build, daemon=True, name="portal-capture-start").start()

    def _build(self) -> None:
        try:
            self.inner = self._factory(self.cfg, self.runtime.sample)
            self.state, self.detail = "ready", ""
        except Exception as e:  # noqa: BLE001
            self.state, self.detail = "unavailable", f"capture unavailable: {type(e).__name__}: {e}"
            self.events.add(f"Capture unavailable: {type(e).__name__}: {e}", level=logging.ERROR)

    def _need(self) -> Any:
        if self.inner is None:
            raise ServiceUnavailable(self.detail or "Capture is not ready")
        return self.inner

    def snapshot(self) -> dict | None:
        inner = self.inner
        if inner is None:
            return None
        try:
            return inner.snapshot()
        except Exception as e:  # noqa: BLE001
            log.warning("capture snapshot failed: %s", e)
            return None

    def start_session(self, task: str) -> dict:
        with self._lock:
            return self._need().start(task)

    def stop_session(self) -> dict:
        with self._lock:
            return self._need().stop()

    def datasets(self) -> list:
        return list(self._need().datasets())

    def archive(self, dataset_id: str, archived: bool) -> Any:
        return self._need().archive(dataset_id, archived)

    def export(self, dataset_id: str) -> Path:
        return Path(self._need().export(dataset_id))

    def info(self) -> dict:
        return {"available": self.inner is not None, "state": self.state, "detail": self.detail}

    def close(self) -> None:
        inner = self.inner
        if inner is not None:
            try:
                _call_bounded(inner.close, 30.0, "capture-close")
            except Exception as e:  # noqa: BLE001
                log.warning("capture close: %s", e)


class JaneService:
    """Late-bound view of ``openyam_bench.jane`` with short caches for the state poll."""

    CACHE_S = 5.0
    RETRY_S = 30.0
    CALL_TIMEOUT_S = 3.0
    REPLY_TIMEOUT_S = 60.0

    def __init__(self, module: Any = None, *, clock: Callable[[], float] = time.monotonic):
        self._module = module
        self._error = ""
        self._tried = -1e9
        self._clock = clock
        self._lock = threading.Lock()
        self._cache: dict[str, tuple[float, Any]] = {}
        self._refreshing: set[str] = set()

    API = ("catalog", "identity", "run", "reply")

    def module(self) -> Any:
        if self._module is not None:
            return self._module
        now = self._clock()
        with self._lock:
            if self._module is None and now - self._tried >= self.RETRY_S:
                self._tried = now
                try:
                    mod = importlib.import_module("openyam_bench.jane")
                    missing = [n for n in self.API if not callable(getattr(mod, n, None))]
                    if missing:
                        self._error = f"Jane is not ready: openyam_bench.jane has no {', '.join(missing)}"
                    else:
                        self._module, self._error = mod, ""
                except Exception as e:  # noqa: BLE001
                    self._error = f"Jane is not installed: {type(e).__name__}: {e}"
        return self._module

    def _fresh(self, name: str, fn: Callable[[], Any]) -> Any:
        value = _call_bounded(fn, self.CALL_TIMEOUT_S, f"jane-{name}")
        self._cache[name] = (self._clock(), value)
        return value

    def _cached(self, name: str, fn: Callable[[], Any]) -> Any:
        """For the state poll: a cached value; a stale one is refreshed in the background so a
        slow Jane call never holds up ``/api/state``. A failed refresh drops the cache, so the
        next poll asks again and reports the error."""
        hit = self._cache.get(name)
        if hit is None:
            return self._fresh(name, fn)
        if self._clock() - hit[0] >= self.CACHE_S:
            with self._lock:
                start = name not in self._refreshing
                self._refreshing.add(name)
            if start:
                def refresh() -> None:
                    try:
                        self._fresh(name, fn)
                    except Exception as e:  # noqa: BLE001
                        log.warning("Jane %s refresh failed: %s", name, e)
                        self._cache.pop(name, None)
                    finally:
                        with self._lock:
                            self._refreshing.discard(name)

                threading.Thread(target=refresh, daemon=True, name=f"portal-jane-{name}").start()
        return hit[1]

    def identity(self) -> dict:
        mod = self.module()
        if mod is None:
            return {"library": "", "harness": "", "ready": False, "detail": self._error or "Jane is not installed"}
        try:
            ident = self._cached("identity", mod.identity)
            return dict(ident) if isinstance(ident, dict) else {"library": "", "harness": "", "ready": False, "detail": "invalid identity"}
        except Exception as e:  # noqa: BLE001
            return {"library": "", "harness": "", "ready": False, "detail": f"Jane identity failed: {type(e).__name__}: {e}"}

    def catalog(self) -> list[dict]:
        """Fresh catalog (used before a Run)."""
        mod = self.module()
        if mod is None:
            raise ServiceUnavailable(self._error or "Jane is not installed")
        return [dict(t) for t in self._fresh("catalog", mod.catalog) if isinstance(t, dict)]

    def catalog_safe(self) -> list[dict]:
        """Cached catalog for the state poll ([] when Jane is missing or failing)."""
        mod = self.module()
        if mod is None:
            return []
        try:
            return [dict(t) for t in self._cached("catalog", mod.catalog) if isinstance(t, dict)]
        except Exception:  # noqa: BLE001
            return []

    def run(self, task: str, bench: Any, frame: Callable, cancelled: Callable, emit: Callable) -> Any:
        mod = self.module()
        if mod is None:
            raise ServiceUnavailable(self._error or "Jane is not installed")
        return mod.run(task, bench, frame, cancelled, emit)

    def reply(self, message: str, context: dict) -> str:
        mod = self.module()
        if mod is None:
            raise ServiceUnavailable(self._error or "Jane is not installed")
        return str(_call_bounded(lambda: mod.reply(message, context), self.REPLY_TIMEOUT_S, "jane-reply"))

    def info(self) -> dict:
        mod = self.module()
        return {"available": mod is not None, "detail": "" if mod is not None else self._error}


class DoctorService:
    """Late-bound ``openyam_bench.doctor.diagnose``; never scans, never in preview."""

    TIMEOUT_S = 90.0

    def __init__(self, cfg: PortalConfig, *, fn: Callable[..., dict] | None = None):
        self.cfg = cfg
        self._fn = fn
        self.last: dict | None = None
        self._lock = threading.Lock()
        self._error = ""

    def _resolve(self) -> Callable[..., dict] | None:
        if self._fn is None:
            try:
                self._fn = importlib.import_module("openyam_bench.doctor").diagnose
                self._error = ""
            except Exception as e:  # noqa: BLE001
                self._error = f"doctor not installed: {type(e).__name__}: {e}"
        return self._fn

    def diagnose(self, *, host: str | None, fix: bool, mapping: dict | None) -> dict:
        if self.cfg.preview:
            raise PermissionError("Preview has no hardware discovery")
        fn = self._resolve()
        if fn is None:
            raise ServiceUnavailable(self._error)
        if not self._lock.acquire(blocking=False):
            raise ControlError(409, "The doctor is already running")
        try:
            result = _call_bounded(lambda: fn(config=self.cfg.config_path, host=host, scan=False, fix=fix, mapping=mapping), self.TIMEOUT_S, "doctor")
        finally:
            self._lock.release()
        result = jsonable(result if isinstance(result, dict) else {"ready": False, "checks": [], "detail": "invalid doctor result"})
        self.last = result
        return result

    def info(self) -> dict:
        if self.cfg.preview:
            return {"available": False, "detail": "Preview has no hardware discovery"}
        fn = self._resolve()
        return {"available": fn is not None, "detail": "" if fn is not None else self._error}


class Services:
    """Everything one portal process runs."""

    def __init__(self, cfg: PortalConfig, *, runtime: RuntimeHost, capture: CaptureHost, jane: JaneService,
                 doctor: DoctorService, controls: Controls, events: EventLog):
        self.cfg, self.runtime, self.capture, self.jane, self.doctor, self.controls, self.events = cfg, runtime, capture, jane, doctor, controls, events
        self.started_at = time.monotonic()

    def start(self) -> None:
        self.events.add(f"Portal started in {self.cfg.mode} mode" + (" (preview: simulator only)." if self.cfg.preview else "."))
        self.runtime.start()
        self.capture.start()
        self.controls.start()

    def close(self) -> None:
        self.controls.close()
        self.capture.close()
        self.runtime.close()

    def state(self) -> dict:
        snap = self.runtime.snapshot()
        ctl = self.controls.status(snap)
        out = dict(snap)
        out.update(
            preview=self.cfg.preview,
            armed=ctl["armed"],
            stopped=ctl["stopped"],
            busy=ctl["busy"],
            controls=ctl,
            session=self.capture.snapshot(),
            jane={**self.jane.identity(), "tasks": self.jane.catalog_safe(), "job": self.controls.job()},
            doctor=self.doctor.last,
            events=self.events.list(),
            services={
                "runtime": self.runtime.info(),
                "capture": self.capture.info(),
                "jane": self.jane.info(),
                "doctor": self.doctor.info(),
            },
        )
        out.setdefault("mode", self.cfg.mode)
        return out


# ---------------------------------------------------------------------- validation
def _private_host(host: Any) -> str | None:
    if host is None or host == "":
        return None
    if not isinstance(host, str) or len(host) > 64:
        raise HTTPException(400, "host must be an IP address literal")
    try:
        ip = ipaddress.ip_address(host.strip().strip("[]"))
    except ValueError:
        raise HTTPException(400, "host must be a private IP address literal (no names, no scanning)") from None
    if not (ip.is_private or ip.is_loopback or ip.is_link_local) or ip.is_multicast or ip.is_unspecified:
        raise HTTPException(400, "host must be a private, loopback or link-local address")
    return str(ip)


def _mapping(m: Any) -> dict | None:
    if m is None:
        return None
    if not isinstance(m, dict) or not m:
        raise HTTPException(400, "mapping must be an object of camera -> topic")
    out = {}
    for k, v in m.items():
        if k not in CAMERAS:
            raise HTTPException(400, f"mapping key must be one of {', '.join(CAMERAS)}")
        if v is not None and (not isinstance(v, str) or len(v) > 200 or _CONTROL_CHARS.search(v)):
            raise HTTPException(400, f"mapping[{k}] must be a camera source name (at most 200 characters)")
        out[k] = v
    return out


def _dataset_id(dataset_id: str) -> str:
    if not _DATASET_ID.match(dataset_id or "") or ".." in dataset_id:
        raise HTTPException(400, "invalid dataset id")
    return dataset_id


def _text(body: dict, key: str, limit: int) -> str:
    v = body.get(key)
    if not isinstance(v, str) or not v.strip():
        raise HTTPException(400, f"{key} must be a non-empty string")
    if len(v) > limit:
        raise HTTPException(400, f"{key} must be at most {limit} characters")
    return v.strip()


async def _body(request: Request) -> dict:
    raw = await request.body()
    if len(raw) > MAX_BODY:
        raise HTTPException(413, "Request body too large")
    if not raw.strip():
        return {}
    try:
        data = json.loads(raw)
    except ValueError:
        raise HTTPException(400, "Body must be valid JSON") from None
    if not isinstance(data, dict):
        raise HTTPException(400, "Body must be a JSON object")
    return data


def _service_error(e: Exception, what: str) -> HTTPException:
    if isinstance(e, HTTPException):
        return e
    if isinstance(e, ControlError):
        return HTTPException(e.status, e.detail)
    if isinstance(e, ServiceUnavailable):
        return HTTPException(503, str(e) or f"{what} unavailable")
    if isinstance(e, PermissionError):
        return HTTPException(403, str(e))
    if isinstance(e, TimeoutError):
        return HTTPException(504, f"{what} timed out")
    if isinstance(e, (KeyError, FileNotFoundError)):
        return HTTPException(404, f"{what}: not found")
    if isinstance(e, ValueError):
        return HTTPException(400, f"{what}: {e}"[:400])
    if isinstance(e, RuntimeError):
        return HTTPException(409, f"{what}: {e}"[:400])
    log.exception("%s failed", what)
    return HTTPException(500, f"{what} failed: {type(e).__name__}")


def _fallback_page() -> str:
    return ("<!doctype html><meta charset=utf-8><title>OpenYAM portal</title>"
            "<body style=\"font-family:system-ui;margin:2rem;max-width:40rem\">"
            "<h1>OpenYAM portal</h1><p>The web UI files are not installed in this checkout "
            "(<code>openyam_bench/portal/web/</code>). The API is running: "
            "<code>/healthz</code>, <code>/api/state</code>.</p></body>")


# ---------------------------------------------------------------------- the app
def create_app(
    config: PortalConfig | None = None,
    *,
    runtime: Any = None,
    capture: Any = None,
    jane: Any = None,
    doctor: Callable[..., dict] | None = None,
    operator_key: str | None = None,
    runtime_factory: Callable[[PortalConfig], Any] | None = None,
    capture_factory: Callable[[PortalConfig, Callable[[], Any]], Any] | None = None,
    clock: Callable[[], float] = time.monotonic,
    lease_ttl: float | None = None,
    web_dir: Path | None = None,
) -> FastAPI:
    """Build the portal app.

    With only ``config``, the real runtime, capture, Jane and doctor modules are bound late
    (imported when the service starts or when first used). Tests inject objects with the
    same interfaces instead. ``operator_key`` defaults to :func:`load_operator_key` when the
    configuration needs one."""
    cfg = config or PortalConfig()
    if cfg.preview and cfg.mode not in SIM_MODES:
        raise ValueError("--preview runs the simulator only")
    if cfg.auth_required and operator_key is None:
        operator_key = load_operator_key(cfg)
    auth = Auth(operator_key, cfg.auth_required)
    events = EventLog()
    rt = RuntimeHost(cfg, events, inner=runtime, factory=runtime_factory)
    cap = CaptureHost(cfg, rt, events, inner=capture, factory=capture_factory)
    jn = JaneService(jane, clock=clock)
    doc = DoctorService(cfg, fn=doctor)
    ctl_kw: dict[str, Any] = {"events": events, "jane": jn, "preview": cfg.preview, "clock": clock}
    if lease_ttl is not None:
        ctl_kw["lease_ttl"] = lease_ttl
    controls = Controls(rt, **ctl_kw)
    services = Services(cfg, runtime=rt, capture=cap, jane=jn, doctor=doc, controls=controls, events=events)

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        await run_in_threadpool(services.start)
        try:
            yield
        finally:
            await run_in_threadpool(services.close)

    app = FastAPI(title="OpenYAM portal", version=__version__, lifespan=lifespan, default_response_class=PortalJSON,
                  docs_url=None, redoc_url=None, openapi_url=None)
    app.state.config = cfg
    app.state.services = services
    app.state.auth = auth
    app.add_middleware(GuardMiddleware, allowed_hosts=cfg.allowed_hosts(), extra_origins=cfg.allow_hosts)

    @app.exception_handler(ControlError)
    async def _control_error(request: Request, exc: ControlError):
        return _err(exc.status, exc.detail)

    @app.exception_handler(RequestValidationError)
    async def _validation_error(request: Request, exc: RequestValidationError):
        parts = []
        for e in exc.errors():
            loc = ".".join(str(x) for x in e.get("loc", ()) if x != "body")
            parts.append(f"{loc}: {e.get('msg', 'invalid')}" if loc else str(e.get("msg", "invalid")))
        return _err(400, "; ".join(parts) or "invalid request")

    @app.exception_handler(StarletteHTTPException)
    async def _http_error(request: Request, exc: StarletteHTTPException):
        return _err(exc.status_code, exc.detail if isinstance(exc.detail, str) else "error", getattr(exc, "headers", None))

    @app.exception_handler(Exception)
    async def _unhandled(request: Request, exc: Exception):
        log.exception("unhandled error on %s %s", request.method, request.url.path)
        return _err(500, "Internal error")

    def require_operator(request: Request) -> None:
        if not auth.authenticated(request):
            raise HTTPException(401, "Operator key required")

    op = [Depends(require_operator)]

    # ---- health and auth
    @app.get("/healthz")
    def healthz():
        return {"ok": True, "service": "openyam-portal", "version": __version__, "uptime_s": round(time.monotonic() - services.started_at, 1)}

    @app.get("/api/auth")
    def auth_info(request: Request):
        return {"required": auth.required, "authenticated": auth.authenticated(request), "preview": cfg.preview}

    @app.post("/api/login")
    async def login(request: Request):
        body = await _body(request)
        if not auth.required:
            return {"ok": True, "required": False}
        if not auth.check_key(body.get("key")):
            events.add("Operator login refused (wrong key).", level=logging.WARNING)
            raise HTTPException(401, "Wrong operator key")
        resp = PortalJSON({"ok": True, "required": True})
        resp.set_cookie(COOKIE, auth.session_value(), max_age=COOKIE_MAX_AGE, path="/", httponly=True, samesite="strict",
                        secure=request.url.scheme == "https")
        return resp

    @app.post("/api/logout")
    async def logout(request: Request):
        await _body(request)
        resp = PortalJSON({"ok": True})
        resp.delete_cookie(COOKIE, path="/", httponly=True, samesite="strict")
        return resp

    # ---- state and cameras
    # Responses built from other modules' data go out as PortalJSON directly: FastAPI's own
    # encoder would choke on numpy values and emit NaN; PortalJSON writes strict JSON.
    @app.get("/api/state", dependencies=op)
    def state():
        return PortalJSON(services.state())

    @app.get("/api/cameras/{name}.jpg", dependencies=op)
    def camera(name: str):
        snap = rt.snapshot()
        cams = {c.get("name"): c for c in snap.get("cameras") or [] if isinstance(c, dict)}
        if name not in CAMERAS and name not in cams:
            raise HTTPException(404, f"Unknown camera {name!r}")
        try:
            data = rt.jpeg(name)
        except Exception as e:  # noqa: BLE001
            log.warning("camera %s jpeg failed: %s", name, e)
            data = None
        if not data:
            raise HTTPException(503, f"Camera {name} has no fresh frame")
        headers = {"cache-control": "no-store"}
        c = cams.get(name) or {}
        if c.get("seq") is not None:
            headers["x-camera-seq"] = str(c.get("seq"))
        return Response(content=bytes(data), media_type="image/jpeg", headers=headers)

    # ---- doctor and connection
    @app.post("/api/doctor", dependencies=op)
    async def doctor_endpoint(request: Request):
        body = await _body(request)
        if cfg.preview:
            raise HTTPException(403, "Preview has no hardware discovery")
        host = _private_host(body.get("host"))
        fix = body.get("fix", False)
        if not isinstance(fix, bool):
            raise HTTPException(400, "fix must be true or false")
        mapping = _mapping(body.get("mapping"))
        try:
            result = await run_in_threadpool(doc.diagnose, host=host, fix=fix, mapping=mapping)
        except Exception as e:  # noqa: BLE001
            raise _service_error(e, "doctor") from None
        n_err = sum(1 for c in result.get("checks") or [] if isinstance(c, dict) and c.get("status") == "error")
        verdict = "ready" if result.get("ready") else f"not ready ({n_err} error{'s' if n_err != 1 else ''})"
        events.add(f"Doctor {'fix' if fix else 'check'}: {verdict}.")
        return result

    @app.post("/api/reconnect", dependencies=op)
    async def reconnect(request: Request):
        await _body(request)
        await run_in_threadpool(controls.disarm, reason="reconnect")
        events.add("Reconnect requested. Arm again once the bench is live.")
        try:
            await run_in_threadpool(lambda: _call_bounded(rt.reconnect, 60.0, "reconnect"))
        except Exception as e:  # noqa: BLE001
            events.add(f"Reconnect failed: {type(e).__name__}: {e}", level=logging.WARNING)
            raise _service_error(e, "reconnect") from None
        return PortalJSON(await run_in_threadpool(services.state))

    # ---- operator controls (motion lives in controls.py only)
    def _control(action: str, body: dict) -> dict:
        b = body.get
        if action == "arm":
            return controls.arm(epoch=b("epoch"), client=b("client"), checklist=b("checklist"), request_id=b("request_id"))
        if action == "disarm":
            return controls.disarm(epoch=b("epoch"), client=b("client"))
        if action == "stop":
            return controls.stop()
        if action == "reset":
            return controls.reset(epoch=b("epoch"), client=b("client"))
        if action == "heartbeat":
            return controls.heartbeat(epoch=b("epoch"), client=b("client"))
        if action == "jog":
            return controls.jog(epoch=b("epoch"), side=b("side"), joint=b("joint"), delta=b("delta"), client=b("client"), request_id=b("request_id"))
        if action == "home":
            return controls.home(epoch=b("epoch"), side=b("side"), client=b("client"), request_id=b("request_id"))
        if action == "gripper":
            return controls.gripper(epoch=b("epoch"), side=b("side"), action=b("action"), client=b("client"), request_id=b("request_id"))
        raise HTTPException(404, f"Unknown control {action!r}")

    @app.post("/api/controls/{action}", dependencies=op)
    async def control(action: str, request: Request):
        body = await _body(request)
        return PortalJSON(await run_in_threadpool(_control, action, body))

    # ---- recording sessions and datasets
    @app.post("/api/session/start", dependencies=op)
    async def session_start(request: Request):
        task = _text(await _body(request), "task", 200)
        try:
            r = await run_in_threadpool(cap.start_session, task)
        except Exception as e:  # noqa: BLE001
            raise _service_error(e, "recording") from None
        events.add(f"Recording started: {task}")
        return PortalJSON(r if r is not None else {"ok": True})

    @app.post("/api/session/stop", dependencies=op)
    async def session_stop(request: Request):
        await _body(request)
        try:
            r = await run_in_threadpool(cap.stop_session)
        except Exception as e:  # noqa: BLE001
            raise _service_error(e, "recording") from None
        events.add("Recording stopped.")
        return PortalJSON(r if r is not None else {"ok": True})

    @app.get("/api/datasets", dependencies=op)
    def datasets():
        try:
            return PortalJSON(cap.datasets())
        except Exception as e:  # noqa: BLE001
            raise _service_error(e, "datasets") from None

    @app.post("/api/datasets/{dataset_id}/archive", dependencies=op)
    async def archive(dataset_id: str, request: Request):
        did = _dataset_id(dataset_id)
        body = await _body(request)
        archived = body.get("archived")
        if not isinstance(archived, bool):
            raise HTTPException(400, "archived must be true or false")
        try:
            await run_in_threadpool(cap.archive, did, archived)
        except Exception as e:  # noqa: BLE001
            raise _service_error(e, "dataset") from None
        events.add(f"Dataset {did} {'archived' if archived else 'restored'}.")
        return {"id": did, "archived": archived}

    @app.get("/api/datasets/{dataset_id}/export", dependencies=op)
    def export(dataset_id: str):
        did = _dataset_id(dataset_id)
        try:
            path = cap.export(did)
        except Exception as e:  # noqa: BLE001
            raise _service_error(e, "dataset export") from None
        if not path.is_file():
            raise HTTPException(404, "dataset export: not found")
        return FileResponse(path, media_type="application/zip", filename=f"{did}.zip", headers={"cache-control": "no-store"})

    # ---- Jane (chat never moves anything; Run goes through controls)
    @app.post("/api/jane/chat", dependencies=op)
    async def jane_chat(request: Request):
        message = _text(await _body(request), "message", 4000)
        context = await run_in_threadpool(services.state)
        try:
            reply = await run_in_threadpool(jn.reply, message, context)
        except Exception as e:  # noqa: BLE001
            raise _service_error(e, "Jane chat") from None
        return {"reply": reply}

    @app.post("/api/jane/run", dependencies=op)
    async def jane_run(request: Request):
        b = (await _body(request)).get
        return PortalJSON(await run_in_threadpool(lambda: controls.run_jane(task=b("task"), epoch=b("epoch"), client=b("client"), request_id=b("request_id"))))

    @app.post("/api/jane/cancel", dependencies=op)
    async def jane_cancel(request: Request):
        await _body(request)
        return PortalJSON(await run_in_threadpool(controls.cancel_jane))

    # ---- the UI (static files owned by the UI slice)
    wd = Path(web_dir) if web_dir is not None else WEB_DIR
    if (wd / "index.html").is_file():
        app.mount("/", WebFiles(directory=str(wd), html=True), name="web")
    else:
        @app.get("/", response_class=HTMLResponse)
        def fallback_index():
            return HTMLResponse(_fallback_page(), headers={"cache-control": "no-cache"})

    return app
