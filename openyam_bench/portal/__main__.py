"""``python -m openyam_bench.portal``: run the operator portal as a supervised service.

Single uvicorn worker, no WebSocket protocol, no access log (nothing secret could ever land
in a request line, but the service log stays minimal anyway). With ``NOTIFY_SOCKET`` set
(systemd ``Type=notify``) it reports ``READY=1`` once the socket is listening and
``STOPPING=1`` on shutdown. ``--print-link`` prints the one local operator link to the
terminal and exits; the running service never prints or logs the key.

Exit: SIGTERM/SIGINT shut down gracefully (controls stop motion in progress and disarm,
capture and runtime close), then uvicorn re-raises the signal, which systemd counts as a
clean stop. Exit code 1 = startup/bind failure, 2 = bad arguments or configuration.
"""

from __future__ import annotations

import argparse
import logging
import os
import socket
import sys
from pathlib import Path

from .._version import __version__

__all__ = ["main", "build_parser"]

log = logging.getLogger("openyam_bench.portal")


def build_parser() -> argparse.ArgumentParser:
    from .app import DEFAULT_ROOT, MODES

    p = argparse.ArgumentParser(
        prog="python -m openyam_bench.portal",
        description="OpenYAM bench operator portal (local web app around the SDK).",
    )
    p.add_argument("--mode", choices=MODES, default="mock",
                   help="mock (stand-in sim), mujoco (CPU twin) or anvil (the real bench). Default: mock")
    p.add_argument("--preview", action="store_true",
                   help="public preview: simulator only, no hardware discovery, no operator key (put your own access control in front of it)")
    p.add_argument("--host", default="127.0.0.1", help="bind address (default 127.0.0.1)")
    p.add_argument("--port", type=int, default=8787, help="HTTP port (default 8787)")
    p.add_argument("--root", type=Path, default=DEFAULT_ROOT,
                   help="state directory: bench.json, operator.key, datasets/ (default ~/.local/share/openyam-portal)")
    p.add_argument("--token-file", type=Path, default=None,
                   help="file holding the operator secret (default: root/operator.key, created on first use)")
    p.add_argument("--allow-host", action="append", default=[], metavar="NAME",
                   help="extra Host/Origin name to accept (e.g. a reverse proxy name); repeatable")
    p.add_argument("--sdk-port", type=int, default=0, help="internal 127.0.0.1 SDK port for the runtime (0 = any free)")
    p.add_argument("--print-link", action="store_true",
                   help="create/reuse the operator key, print the local operator link once, and exit")
    p.add_argument("--log-level", default="info", choices=["debug", "info", "warning", "error"])
    p.add_argument("--version", action="version", version=f"openyam-portal {__version__}")
    return p


def _sd_notify(message: str) -> None:
    addr = os.environ.get("NOTIFY_SOCKET")
    if not addr:
        return
    if addr.startswith("@"):
        addr = "\0" + addr[1:]
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as s:
            s.connect(addr)
            s.sendall(message.encode())
    except OSError as e:
        log.debug("sd_notify failed: %s", e)


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    from .app import PortalConfig, create_app, ensure_root, load_operator_key, operator_link

    try:
        cfg = PortalConfig(mode=args.mode, preview=args.preview, host=args.host, port=args.port, root=args.root,
                           token_file=args.token_file, sdk_port=args.sdk_port, allow_hosts=tuple(args.allow_host))
    except ValueError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2

    if args.print_link:
        try:
            ensure_root(cfg.root)
            key = load_operator_key(cfg) if cfg.auth_required else None
        except (OSError, ValueError) as e:
            print(f"error: {e}", file=sys.stderr)
            return 2
        print(operator_link(cfg, key))
        return 0

    logging.basicConfig(level=getattr(logging, args.log_level.upper()), stream=sys.stderr,
                        format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    try:
        ensure_root(cfg.root)
        key = load_operator_key(cfg) if cfg.auth_required else None
        app = create_app(cfg, operator_key=key)
    except (OSError, ValueError) as e:
        log.error("configuration error: %s", e)
        return 2

    import uvicorn

    class _Server(uvicorn.Server):
        async def startup(self, sockets=None) -> None:  # type: ignore[override]
            await super().startup(sockets)
            if self.started:
                _sd_notify("READY=1\nSTATUS=serving")

        async def shutdown(self, sockets=None) -> None:  # type: ignore[override]
            _sd_notify("STOPPING=1")
            await super().shutdown(sockets)

    config = uvicorn.Config(
        app,
        host=cfg.host,
        port=cfg.port,
        log_config=None,
        log_level=args.log_level,
        access_log=False,
        server_header=False,
        proxy_headers=False,
        ws="none",
        lifespan="on",
        timeout_graceful_shutdown=5,
    )
    log.info("openyam-portal %s: mode=%s preview=%s listening on %s:%d, operator key %s",
             __version__, cfg.mode, cfg.preview, cfg.host, cfg.port,
             "required" if cfg.auth_required else "not required")
    server = _Server(config)
    try:
        server.run()
    except SystemExit as e:  # uvicorn exits on startup failure (e.g. port in use)
        return int(e.code or 1) if isinstance(e.code, int) else 1
    return 0 if server.started else 1


if __name__ == "__main__":
    sys.exit(main())
