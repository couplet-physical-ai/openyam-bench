#!/usr/bin/env python3
"""OpenYAM portal acceptance suite (Python, sync Playwright).

Boots the real portal (``python -m openyam_bench.portal``) as a subprocess on a fresh loopback port
with a fresh root, drives the operator console in headless Chromium, checks every claim against
the measured state, kills the portal's own camera and backend workers (identity verified from
``root/workers.json`` + /proc parentage) and optionally the portal itself, then decodes the
exported datasets. Simulation only: ``--mode mock`` (CI) or ``--mode mujoco`` (default by hand).

    python portal/acceptance/run.py                       # MuJoCo twin, results under portal/acceptance/out/
    python portal/acceptance/run.py --ci                  # mock backend, CI defaults
    python portal/acceptance/run.py --capture             # also a raw Playwright WebM plate of the desktop page

Outputs (local files only, nothing is uploaded): ``results.md``, ``results.json``, ``trace.json``,
``screenshots/`` (clean raw plates: desktop, tablet, mobile), ``failures/``, ``datasets/`` (the
downloaded ZIPs, decoded copies and summaries), ``jane-job.json``, ``portal.log``,
``playwright-trace.zip`` (unless ``--no-playwright-trace``) and with ``--capture``
``capture/desktop-plate-<run>.webm``. Exit status: 0 passed, 1 failed, 2 bad arguments or
environment, 3 deadline exceeded.
"""

from __future__ import annotations

import argparse
import ipaddress
import os
import secrets
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import acc_procs as P  # noqa: E402
from acc_report import Recorder  # noqa: E402

PHASES = ("boot", "connected", "cameras", "controls", "chat", "record-jane", "camera-faults", "backend-fault", "reload",
          "offline", "record-export", "arm-reconnect", "portal-restart", "viewports", "hygiene")
DEADLINES = {"mock": 1800.0, "mujoco": 4200.0}


def _size(text: str) -> tuple[int, int]:
    try:
        w, h = (int(x) for x in text.lower().split("x"))
    except ValueError:
        raise argparse.ArgumentTypeError("use WIDTHxHEIGHT, e.g. 1440x900") from None
    if not (320 <= w <= 3840 and 320 <= h <= 2160):
        raise argparse.ArgumentTypeError("viewport must be between 320x320 and 3840x2160")
    return w, h


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="portal/acceptance/run.py", description=__doc__.split("\n\n")[0],
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--mode", choices=("mock", "mujoco"), default=None,
                   help="simulated backend (default: mujoco, or mock with --ci). Hardware (anvil) is never used.")
    p.add_argument("--ci", action="store_true", help="CI defaults: mock backend, no Playwright trace")
    p.add_argument("--out", type=Path, default=None, help="output directory (default portal/acceptance/out/<time>-<mode>-<run>)")
    p.add_argument("--host", default="127.0.0.1", help="loopback address for the portal (default 127.0.0.1)")
    p.add_argument("--port", type=int, default=0, help="portal port (default: a free one)")
    p.add_argument("--python", default=sys.executable, help="interpreter that runs the portal (default: this one)")
    p.add_argument("--jane-task", default="reach-left", help="pinned Jane task id to run (default reach-left)")
    p.add_argument("--no-portal-restart", dest="portal_restart", action="store_false",
                   help="skip the phase that SIGKILLs and restarts the portal itself")
    p.add_argument("--skip", action="append", default=[], choices=PHASES[2:-1], metavar="PHASE",
                   help=f"skip a phase (repeatable): {', '.join(PHASES[2:-1])}")
    p.add_argument("--capture", action="store_true",
                   help="record the desktop page as a raw Playwright WebM plate (no stitching; edit in Orb Cut Lite)")
    p.add_argument("--dwell", type=float, default=None, help="seconds to hold after each UI action while capturing (default 1.0)")
    p.add_argument("--viewport", type=_size, default=None, help="desktop viewport WxH (default 1440x900; 1920x1080 with --capture)")
    p.add_argument("--color-scheme", choices=("light", "dark"), default="light",
                   help="browser color scheme for the page, screenshots and plate (default light, the console's default)")
    p.add_argument("--headed", action="store_true", help="show the browser (needs a display)")
    p.add_argument("--playwright-trace", dest="playwright_trace", action="store_true", default=None,
                   help="keep playwright-trace.zip (default on, off with --ci)")
    p.add_argument("--no-playwright-trace", dest="playwright_trace", action="store_false")
    p.add_argument("--timeout-scale", type=float, default=1.0, help="multiply every wait bound (slow machines)")
    p.add_argument("--deadline", type=float, default=None, help="hard cap for the whole run in seconds")
    return p


def resolve(args: argparse.Namespace) -> argparse.Namespace:
    if args.mode is None:
        args.mode = "mock" if args.ci else "mujoco"
    if args.playwright_trace is None:
        args.playwright_trace = not args.ci
    if args.viewport is None:
        args.viewport = (1920, 1080) if args.capture else (1440, 900)
    if args.dwell is None:
        args.dwell = 1.0 if args.capture else 0.0
    if args.deadline is None:
        args.deadline = DEADLINES[args.mode] * max(1.0, args.timeout_scale)
    try:
        if not ipaddress.ip_address(args.host).is_loopback:
            raise ValueError
    except ValueError:
        raise SystemExit(f"error: --host must be a loopback address (got {args.host!r}); the suite never serves a network") from None
    if not (0.25 <= args.timeout_scale <= 20):
        raise SystemExit("error: --timeout-scale must be between 0.25 and 20")
    if not args.portal_restart:
        args.skip.append("portal-restart")
    return args


def git_head(repo: Path) -> str | None:
    try:
        r = subprocess.run(["git", "-C", str(repo), "rev-parse", "--short=12", "HEAD"], capture_output=True, text=True, timeout=10,
                           env={**os.environ, "GIT_TERMINAL_PROMPT": "0"}, stdin=subprocess.DEVNULL)
        return r.stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        return None


def main(argv: list[str] | None = None) -> int:
    args = resolve(build_parser().parse_args(argv))
    try:
        from importlib.metadata import version
        from playwright.sync_api import sync_playwright

        pw_version = version("playwright")
    except ImportError as e:
        print(f"error: Playwright for Python is not installed ({e}); pip install playwright && python -m playwright install chromium",
              file=sys.stderr)
        return 2
    run_id = secrets.token_hex(6)
    stamp = time.strftime("%Y%m%d-%H%M%S", time.gmtime())
    out = (args.out or HERE / "out" / f"{stamp}-{args.mode}-{run_id}").resolve()
    out.mkdir(parents=True, exist_ok=True)
    port = args.port or P.free_port(args.host)
    if not P.port_is_free(args.host, port):
        print(f"error: {args.host}:{port} is in use", file=sys.stderr)
        return 2
    root = out / "root"
    portal = P.Portal(python=args.python, repo=REPO, mode=args.mode, host=args.host, port=port, root=root,
                      log_path=out / "portal.log", run_id=run_id)
    meta = {"run_id": run_id, "mode": args.mode, "ci": args.ci, "base_url": portal.base_url, "repo": str(REPO),
            "git_head": git_head(REPO), "python": args.python, "playwright": pw_version, "root": str(root), "out": str(out),
            "jane_task": args.jane_task, "capture": args.capture, "color_scheme": args.color_scheme,
            "viewport": list(args.viewport), "argv": sys.argv[1:],
            "deadline_s": args.deadline, "timeout_scale": args.timeout_scale, "skip": sorted(set(args.skip))}
    rec = Recorder(out, meta)
    print(f"openyam portal acceptance {run_id}: mode {args.mode}, portal {portal.base_url}, output {out}", flush=True)

    from acc_scenario import Scenario, run_phases  # noqa: E402 (after sys.path)

    sc = Scenario(args=args, rec=rec, portal=portal, out=out, repo=REPO, run_id=run_id)
    done = threading.Event()

    def watchdog() -> None:
        if done.wait(args.deadline):
            return
        print(f"error: deadline of {args.deadline:.0f} s exceeded; stopping the portal and writing results", file=sys.stderr, flush=True)
        try:
            rec.check("run finished within the deadline", False, f"{args.deadline:.0f} s")
            rec.finish("deadline")
            rec.write(sc.sampler.all())
        finally:
            try:
                if portal.proc is not None and portal.proc.poll() is None:
                    portal.proc.kill()
                    portal.proc.wait(10)
                P.sweep_run_processes(run_id)
            finally:
                os._exit(3)

    threading.Thread(target=watchdog, daemon=True, name="acceptance-deadline").start()

    def on_signal(signum, _frame):
        raise KeyboardInterrupt(f"signal {signum}")

    signal.signal(signal.SIGTERM, on_signal)
    code = 1
    try:
        with sync_playwright() as pw:
            exe = pw.chromium.executable_path
            # Headless Playwright selects chromium_headless_shell, not executable_path
            # (the headed Chromium binary). A --only-shell install is sufficient.
            if args.headed and not Path(exe).exists():
                rec.check("Chromium for Playwright installed", False, f"{exe} missing: python -m playwright install chromium")
            else:
                def connected() -> None:
                    sc.open_browser(pw)
                    sc.phase_connected()

                phases = [
                    ("boot", sc.phase_boot, True),
                    ("connected", connected, True),
                    ("cameras", sc.phase_cameras, False),
                    ("controls", sc.phase_controls, False),
                    ("chat", sc.phase_chat, False),
                    ("record-jane", sc.phase_record_jane, False),
                    ("camera-faults", sc.phase_camera_faults, False),
                    ("backend-fault", sc.phase_backend_fault, False),
                    ("reload", sc.phase_reload, False),
                    ("offline", sc.phase_offline, False),
                    ("record-export", sc.phase_record_export, False),
                    ("arm-reconnect", sc.phase_arm_reconnect, False),
                    ("portal-restart", sc.phase_portal_restart, False),
                    ("viewports", sc.phase_viewports, False),
                    ("hygiene", sc.phase_hygiene, False),
                ]
                try:
                    run_phases(sc, phases, set(args.skip))
                finally:
                    try:
                        sc.close_browser()
                    except Exception as e:  # noqa: BLE001
                        rec.event("browser-close-failed", error=str(e)[:300])
    except KeyboardInterrupt as e:
        rec.check("run was not interrupted", False, str(e) or "interrupted")
    finally:
        sc.sampler.stop()
        p = rec.begin_phase("teardown")
        rc = portal.stop()
        rec.check("portal stops cleanly", rc is not None, f"exit status {rc}")
        if (root / "workers.json").exists():
            wj = P.read_workers_json(root) or {}
            live = [v for v in [wj.get("backend"), *(wj.get("cameras") or {}).values()] if v]
            rec.check("workers.json lists no live workers after stop", not live, f"{wj}")
        left = P.sweep_run_processes(run_id)
        rec.check("no process of this run left behind", not left, f"{left}")
        rec.end_phase(p, "passed" if all(c["ok"] for c in rec.checks if c["phase"] == "teardown") else "failed")
        rec.artifact("portal log", out / "portal.log")
        verdict = rec.finish()
        rec.write(sc.sampler.all())
        done.set()
        code = 0 if verdict == "passed" else 1
        r = rec.results()
        print(f"\n{verdict.upper()}: {r['counts']['passed']} passed, {r['counts']['failed']} failed ({r['duration_s']} s)")
        for c in r["failed"][:40]:
            print(f"  FAIL [{c['phase']}] {c['name']}: {c['detail'][:200]}")
        print(f"results: {out / 'results.md'}\n         {out / 'results.json'}\n trace:  {out / 'trace.json'}"
              f"\nscreenshots: {out / 'screenshots'}" + (f"\ncapture: {out / 'capture'}" if args.capture else ""), flush=True)
    return code


if __name__ == "__main__":
    sys.exit(main())
