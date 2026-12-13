"""Hardware doctor: find the real bench, check it read-only, and keep the portal's hardware config.

    python -m openyam_bench.doctor --config ~/.local/share/openyam-portal/bench.json [--host 192.168.1.20] [--scan] [--fix] [--json]

:func:`diagnose` looks at one bench without moving anything: which Anvil interface answers (the current
``anvil-web`` app on port 8026, or the legacy rosbridge on 9090), both arms by name, the joint state (live, not a
frozen stream), the controller (Anvil's robot up, homed, no faults; or the legacy forward-position controllers), and
the three cameras (mapped to ``top``, ``wrist_l``, ``wrist_r`` and delivering new frames). With ``fix`` it writes the
config atomically when the target and mapping are valid, keeping earlier manual decisions; it refuses invalid,
ambiguous or unsafe targets (anything but a private/loopback/link-local/CGNAT IP literal).

:func:`load_backend` turns that config into an unstarted ``anvil`` backend for the portal's runtime.

Where the target comes from, in order: ``host`` (manual), the config's host, else this machine (the portal running on
the tower itself, arms and cameras on its own CAN and USB). The LAN scan runs only with ``scan=True`` (``--scan``),
the installer's explicit opt-in. Never on a machine that is not on the bench's network.
"""

from __future__ import annotations

import argparse
import ipaddress
import json
import os
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

from . import discovery as D

__all__ = ["diagnose", "load_backend", "read_config", "write_config", "CONFIG_VERSION", "main"]

CONFIG_VERSION = 1
CONFIG_KIND = "openyam-bench/anvil"
LOOPBACK = "127.0.0.1"


# ---------------------------------------------------------------------------------------------- config
def read_config(path: Path) -> dict:
    """The validated config at ``path``. ``FileNotFoundError`` when missing, ``ValueError`` when not valid."""
    path = Path(path).expanduser()
    try:
        raw = path.read_text()
    except FileNotFoundError:
        raise FileNotFoundError(
            f"no hardware config at {path}: run `python -m openyam_bench.doctor --config {path} --host <tower-ip> --fix` "
            "or the portal's first-connection page") from None
    try:
        cfg = json.loads(raw)
    except ValueError as e:
        raise ValueError(f"{path} is not JSON ({e}): fix it or run the doctor with --fix") from None
    return validate_config(cfg, where=str(path))


def validate_config(cfg: Any, where: str = "config") -> dict:
    if not isinstance(cfg, dict):
        raise ValueError(f"{where}: not a JSON object")
    if cfg.get("version") != CONFIG_VERSION:
        raise ValueError(f"{where}: version {cfg.get('version')!r}, expected {CONFIG_VERSION}")
    iface = cfg.get("interface")
    if iface not in D.INTERFACES:
        raise ValueError(f"{where}: interface {iface!r}, expected one of {sorted(D.INTERFACES)}")
    host = D.check_target(cfg.get("host") or "")
    port = cfg.get("port", D.INTERFACES[iface])
    if not isinstance(port, int) or not 0 < port < 65536:
        raise ValueError(f"{where}: port {port!r} is not a TCP port")
    cams = cfg.get("cameras") or {}
    if not isinstance(cams, dict) or any(not isinstance(cams.get(c), str) or not cams.get(c) for c in D.CAMERAS):
        raise ValueError(f"{where}: cameras must map each of {', '.join(D.CAMERAS)} to a source")
    if len({cams[c] for c in D.CAMERAS}) != len(D.CAMERAS):
        raise ValueError(f"{where}: two cameras map to the same source ({cams})")
    arms = cfg.get("arms") or {"left": "left", "right": "right"}
    if not isinstance(arms, dict) or set(arms) != {"left", "right"} or not all(isinstance(v, str) and v for v in arms.values()):
        raise ValueError(f"{where}: arms must map left and right to the vendor's arm names")
    manual = cfg.get("manual") or {}
    return {
        "version": CONFIG_VERSION,
        "kind": CONFIG_KIND,
        "interface": iface,
        "host": host,
        "port": port,
        "arms": {"left": arms["left"], "right": arms["right"]},
        "cameras": {c: cams[c] for c in D.CAMERAS},
        "manual": {"host": bool(manual.get("host")), "cameras": sorted(c for c in manual.get("cameras") or [] if c in D.CAMERAS)},
        "verified_at": cfg.get("verified_at"),
        "verified": cfg.get("verified") or {},
    }


def write_config(path: Path, cfg: dict) -> None:
    """Write ``cfg`` atomically (temp file in the same directory, fsync, rename). Validates first."""
    path = Path(path).expanduser()
    data = validate_config(cfg, where="new config")
    data["verified_at"] = cfg.get("verified_at")
    data["verified"] = cfg.get("verified") or {}
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w") as f:
            json.dump(data, f, indent=2, sort_keys=True)
            f.write("\n")
            f.flush()
            os.fsync(f.fileno())
        os.chmod(tmp, 0o644)
        os.replace(tmp, path)
        try:
            dfd = os.open(str(path.parent), os.O_RDONLY)
            try:
                os.fsync(dfd)
            finally:
                os.close(dfd)
        except OSError:
            pass
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def _load_existing(path: Path, checks: list[D.Check]) -> dict | None:
    try:
        return read_config(path)
    except FileNotFoundError:
        return None
    except ValueError as e:
        checks.append(D.Check("config", "warn", f"existing config ignored: {e}"))
        return None


# ---------------------------------------------------------------------------------------------- diagnose
def split_host_port(text: str) -> tuple[str, int | None]:
    """``"192.168.1.20"`` / ``"192.168.1.20:8030"`` / ``"[fd00::5]:8026"`` / ``"fd00::5"`` -> ``(host, port)``."""
    t = text.strip()
    if t.startswith("["):
        h, sep, rest = t[1:].partition("]")
        if not sep:
            raise ValueError(f"{text!r}: unbalanced [ ]")
        if not rest:
            return h, None
        if not rest.startswith(":") or not rest[1:].isdigit():
            raise ValueError(f"{text!r}: expected [address]:port")
        return h, int(rest[1:])
    if t.count(":") == 1:
        h, _, p = t.partition(":")
        if not p.isdigit():
            raise ValueError(f"{text!r}: the port must be a number")
        return h, int(p)
    return t, None


def diagnose(*, config: Path, host: str | None = None, scan: bool = False, fix: bool = False,
             mapping: dict | None = None, port: int | None = None, window_s: float = 1.5, timeout: float = 2.0,
             networks: list | None = None, ports: dict[str, int] | None = None,
             local_root: str | Path = "/sys") -> dict:
    """Probe the bench read-only and return the diagnosis (CONTRACT shape plus ``interface``, ``camera_live``,
    ``config_written``, ``local``, ``state``, ``identity``). ``fix`` writes the config when valid.

    ``host`` is an IP literal, optionally with a port (``192.168.1.20:8030``, ``[fd00::5]:8026``) for an Anvil web
    app saved on another port; ``port`` says the same. ``networks`` / ``ports`` override what ``scan`` covers and
    which ports the local and scan probes try (tests); nothing is scanned unless ``scan`` is true."""
    config = Path(config).expanduser()
    checks: list[D.Check] = []
    cfg = _load_existing(config, checks)
    result: dict[str, Any] = {
        "ready": False, "host": None, "port": D.ANVIL_WEB_PORT, "interface": None,
        "arms": {"left": False, "right": False}, "cameras": {c: None for c in D.CAMERAS},
        "camera_live": {c: False for c in D.CAMERAS}, "topics": [], "checks": [], "candidates": [],
        "config_written": False, "config": str(config), "local": None, "state": {}, "identity": {},
        "checked_at": time.time(),
    }

    def finish() -> dict:
        result["checks"] = [c.to_dict() for c in checks]
        result["ready"] = bool(result["ready"]) and not any(c.status == "error" for c in checks)
        return result

    # mapping keys are ours to check before anything is probed
    if mapping is not None:
        if not isinstance(mapping, dict):
            checks.append(D.Check("mapping", "error", "mapping must be an object {top, wrist_l, wrist_r: source}"))
            return finish()
        bad = [k for k in mapping if k not in D.CAMERAS]
        if bad:
            checks.append(D.Check("mapping", "error", f"unknown camera(s) {bad}: the cameras are {', '.join(D.CAMERAS)}"))
            return finish()
        mapping = {k: v for k, v in mapping.items() if v not in (None, "")}
        if any(not isinstance(v, str) for v in mapping.values()):
            checks.append(D.Check("mapping", "error", "each mapped source must be a string"))
            return finish()

    # ---- which host
    given_port = port  # the caller's; `port` below is the one probed first
    manual_host = False
    target: str | None = None
    port = None
    interface: str | None = None
    if host is not None and str(host).strip():
        try:
            target, host_port = split_host_port(str(host))
            target = D.check_target(target)
        except ValueError as e:
            checks.append(D.Check("target", "error", str(e)))
            return finish()
        manual_host = True
        given_port = given_port or host_port
    elif cfg is not None:
        target, manual_host = cfg["host"], cfg["manual"]["host"]
    if cfg is not None and target == cfg["host"]:
        port, interface = cfg["port"], cfg["interface"]
    if given_port is not None:
        if not isinstance(given_port, int) or not 0 < given_port < 65536:
            checks.append(D.Check("target", "error", f"port {given_port!r} is not a TCP port"))
            return finish()
        port = given_port
        if cfg is None or target != cfg["host"] or port != cfg["port"]:
            interface = None  # identify whatever answers on that port

    found: list[dict] = []
    if scan:
        found = D.scan(networks=networks, ports=ports)
        hosts = sorted({f["host"] for f in found}, key=ipaddress.ip_address)
        result["candidates"] = hosts
        checks.append(D.Check("scan", "ok" if found else "warn",
                              f"LAN scan found {len(hosts)} Anvil host(s): {', '.join(hosts) or 'none'}"))
        if target is None:
            if len(hosts) == 1:
                target = hosts[0]
                f0 = next(f for f in found if f["host"] == target)
                port, interface = f0["port"], f0["interface"]
            elif len(hosts) > 1:
                checks.append(D.Check("target", "error", f"{len(hosts)} Anvil hosts answer on this network "
                                      f"({', '.join(hosts)}): pick one with --host (or in the portal)"))
                return finish()
            else:
                checks.append(D.Check("target", "error", "no Anvil host answered the scan: is the tower on, on this "
                                      "network, with the Anvil web app running? Or pass --host <tower-private-ip>"))
                return finish()
        elif target not in hosts and found:
            checks.append(D.Check("scan", "warn", f"the chosen host {target} did not answer the scan"))
    pr: D.Probe | None = None
    if target is None:
        # the portal on the tower itself: the arms and cameras are this machine's own CAN and USB devices
        result["local"] = D.local_hardware(local_root)
        pr = D.probe(LOOPBACK, window_s=window_s, timeout=timeout, ports=ports)
        if pr.interface is None:
            loc = result["local"]
            checks.append(D.Check("target", "error",
                                  "no bench configured and nothing Anvil answers on this machine "
                                  f"(local CAN links: {len(loc['can'])}, video devices: {len(loc['video'])}): pass "
                                  "--host <tower-private-ip>, or let the installer --scan the local network"))
            return finish()
        target = LOOPBACK
    elif target in (LOOPBACK, "::1"):
        result["local"] = D.local_hardware(local_root)
    result["host"] = target

    # ---- probe
    if pr is None:
        pr = D.probe(target, port=port, interface=interface, window_s=window_s, timeout=timeout, ports=ports)
    checks.extend(pr.checks)
    result["port"] = pr.port
    result["interface"] = pr.interface
    result["identity"] = pr.identity
    result["state"] = pr.state
    if pr.interface is None:
        return finish()
    result["arms"] = dict(pr.arms)
    result["topics"] = list(pr.sources)
    if pr.interface == "rosbridge":
        result["all_topics"] = list(pr.topics)
    if result["local"] is not None:
        loc = result["local"]
        can = ", ".join("%s (%s, %s)" % (c["name"], c["state"], c["bus"]) for c in loc["can"]) or "none"
        usb = sum(1 for v in loc["video"] if v["usb"])
        checks.append(D.Check("local hardware", "ok" if loc["can"] else "warn",
                              f"this machine: CAN {can}; video devices {len(loc['video'])} ({usb} USB)"))

    # ---- camera mapping: new manual > retained manual > automatic
    same_bench = cfg is not None and cfg["host"] == target and cfg["interface"] == pr.interface
    final: dict[str, str | None] = {}
    manual_cams: set[str] = set()
    invalid = False
    for cam in D.CAMERAS:
        if mapping and cam in mapping:
            src = mapping[cam]
            if src not in pr.sources:
                checks.append(D.Check(f"camera {cam}", "error", f"{cam} -> {src!r} rejected: not a camera on {target} "
                                      f"(available: {', '.join(pr.sources) or 'none'})"))
                final[cam] = None
                invalid = True
                continue
            final[cam] = src
            manual_cams.add(cam)
        elif same_bench and cam in cfg["manual"]["cameras"]:
            src = cfg["cameras"][cam]
            manual_cams.add(cam)
            if src not in pr.sources:
                checks.append(D.Check(f"camera {cam}", "error", f"your earlier choice {cam} -> {src!r} is no longer a "
                                      f"camera on {target} (available: {', '.join(pr.sources) or 'none'}): choose again"))
                final[cam] = None
                invalid = True
                continue
            final[cam] = src
        else:
            src = pr.auto_mapping.get(cam)
            if src is None:
                if cam in pr.ambiguous:
                    checks.append(D.Check(f"camera {cam}", "error", f"which camera is {cam}? candidates: "
                                          f"{', '.join(pr.ambiguous[cam])}: pick one (mapping)"))
                else:
                    checks.append(D.Check(f"camera {cam}", "error", f"no camera found for {cam} on {target} "
                                          f"(cameras: {', '.join(pr.sources) or 'none'})"))
            final[cam] = src
    used = [s for s in final.values() if s]
    dup = sorted({s for s in used if used.count(s) > 1})
    if dup:
        checks.append(D.Check("cameras", "error", f"one source mapped to several cameras: {', '.join(dup)}"))
        invalid = True
    result["cameras"] = final
    for cam, src in final.items():
        if not src or src in dup:
            continue
        info = pr.source_info.get(src, {})
        live = bool(info.get("live"))
        result["camera_live"][cam] = live
        size = info.get("size")
        size_s = f"{size[0]}x{size[1]}" if size and all(size) else "size unknown"
        age = info.get("age_s")
        how = "chosen" if cam in manual_cams else "auto"
        if live:
            checks.append(D.Check(f"camera {cam}", "ok", f"{cam} <- {src} ({how}): live, {size_s}, newest frame "
                                  f"{age * 1000:.0f} ms old"))
        else:
            why = info.get("error") or info.get("status_error") or (
                f"{info.get('frames', 0)} frames in the window" + (f", newest {age:.1f} s old" if age is not None else ""))
            checks.append(D.Check(f"camera {cam}", "error", f"{cam} <- {src} ({how}): not live ({why})"))

    result["ready"] = (all(pr.arms.values()) and bool(pr.state.get("fresh")) and bool(pr.controller.get("ok"))
                       and all(result["camera_live"].values()))

    # ---- fix: write the config when valid
    if fix:
        reasons = []
        if invalid:
            reasons.append("a camera choice is invalid")
        if any(v is None for v in final.values()):
            reasons.append("not every camera is mapped")
        if reasons:
            checks.append(D.Check("config", "error", f"not written to {config}: {'; '.join(reasons)}"))
        else:
            new = {
                "version": CONFIG_VERSION, "interface": pr.interface, "host": target, "port": pr.port,
                "arms": {"left": pr.arm_names.get("left", "left"), "right": pr.arm_names.get("right", "right")},
                "cameras": final, "manual": {"host": manual_host, "cameras": sorted(manual_cams)},
                "verified_at": time.time(),
                "verified": {"ready": bool(result["ready"] and not any(c.status == "error" for c in checks)),
                             "anvil_version": pr.identity.get("anvil_version"),
                             "backend_version": pr.identity.get("backend_version")},
            }
            try:
                write_config(config, new)
                result["config_written"] = True
                checks.append(D.Check("config", "ok", f"written to {config}"))
            except (OSError, ValueError) as e:
                checks.append(D.Check("config", "error", f"not written to {config}: {e}"))
    return finish()


# ---------------------------------------------------------------------------------------------- backend
def load_backend(config: Path, **options: Any):
    """An unstarted ``anvil`` backend for the bench in ``config`` (written by :func:`diagnose` with ``fix``).

    Raises ``FileNotFoundError`` when there is no config (run the doctor first) and ``ValueError`` when it is not
    valid. ``options`` go to the backend (e.g. ``control_hz``, ``camera_hz``, ``connect_timeout``)."""
    cfg = read_config(Path(config))
    desc = _description()
    if cfg["interface"] == "anvil-web":
        from .server.anvil_web import AnvilWebBackend

        return AnvilWebBackend(desc, cfg["host"], cfg["port"], cameras=cfg["cameras"], arms=cfg["arms"], **options)
    from .server.anvil import AnvilBackend

    return AnvilBackend(desc, cfg["host"], cfg["port"], cameras=cfg["cameras"], **options)


def _description():
    """The bench description for the real robot, cameras named ``top``/``wrist_l``/``wrist_r`` whatever
    ``OPENYAM_TOP_CAMERA`` says (the doctor's mapping, not the name, picks the real source)."""
    from .description import default_description

    desc = default_description("anvil")
    cams = {}
    for name, cd in desc.cameras.items():
        if name not in ("wrist_l", "wrist_r") and cd.mount == "world":
            cd.name = "top"
            name = "top"
        cams[name] = cd
    missing = [c for c in D.CAMERAS if c not in cams]
    if missing:
        raise ValueError(f"the bench description lacks cameras {missing}")
    desc.cameras = {c: cams[c] for c in D.CAMERAS} | {k: v for k, v in cams.items() if k not in D.CAMERAS}
    return desc


# ---------------------------------------------------------------------------------------------- CLI
_GLYPH = {"ok": "ok   ", "warn": "warn ", "error": "ERROR"}


def _human(r: dict) -> str:
    head = f"openyam doctor: {r['host'] or 'no bench'}"
    if r.get("interface"):
        head += f" ({r['interface']} :{r['port']})"
    head += " - READY" if r["ready"] else " - NOT READY"
    lines = [head]
    for c in r["checks"]:
        lines.append(f"  {_GLYPH.get(c['status'], c['status'])}  {c['name']:<14} {c['detail']}")
    if r.get("candidates"):
        lines.append(f"  candidates: {', '.join(r['candidates'])}")
    if r.get("topics"):
        lines.append(f"  camera sources: {', '.join(r['topics'])}")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m openyam_bench.doctor", description=__doc__.split("\n\n")[0])
    ap.add_argument("--config", required=True, type=Path, help="the portal's hardware config (root/bench.json)")
    ap.add_argument("--host", default=None, help="the tower's private IP literal (default: the config's, else this machine)")
    ap.add_argument("--scan", action="store_true", help="scan this machine's private LAN for Anvil hosts (explicit opt-in)")
    ap.add_argument("--fix", action="store_true", help="write the config when the target and mapping are valid (moves nothing)")
    ap.add_argument("--map", action="append", default=[], metavar="CAMERA=SOURCE",
                    help="choose a camera's source, e.g. --map top=pole_cam (repeatable)")
    ap.add_argument("--json", action="store_true", help="print the diagnosis as JSON")
    ap.add_argument("--window", type=float, default=1.5, help="seconds to watch state and cameras (default 1.5)")
    args = ap.parse_args(argv)
    mapping = None
    if args.map:
        mapping = {}
        for m in args.map:
            k, sep, v = m.partition("=")
            if not sep or not k or not v:
                ap.error(f"--map {m!r}: expected CAMERA=SOURCE")
            mapping[k.strip()] = v.strip()
    r = diagnose(config=args.config, host=args.host, scan=args.scan, fix=args.fix, mapping=mapping, window_s=args.window)
    print(json.dumps(r, indent=2, default=str) if args.json else _human(r))
    return 0 if r["ready"] else 1


if __name__ == "__main__":
    sys.exit(main())
