"""Find and check the real bench: target validation, the opt-in LAN scan, local USB/CAN evidence and read-only probes.

Everything here only READS. A probe never publishes a command, never activates, homes, dehomes or stops the robot,
never changes a setting; the only things it sends are subscriptions, ``rosapi`` queries and HTTP GETs (and, on
anvil-web, the frame acknowledgements its camera stream asks for). Opening a camera stream on anvil-web opens those
cameras on the box until nobody watches them, as Anvil's own page does; nothing moves.

Two interfaces are recognized (see docs/anvil-interface.md):

- ``anvil-web`` (current Anvil stack, ``anvil-robotics`` SDK under the Apache-2.0 web app): REST + WebSocket on
  ``http://<tower>:8026/api/v1``;
- ``rosbridge`` (legacy anvil-loader ROS 2 stack): rosbridge v2 JSON on ``ws://<devbox>:9090``.

Targets are trusted only as IP literals on private, loopback, link-local or carrier-grade-NAT (e.g. Tailscale)
ranges: hostnames are refused so a DNS answer cannot redirect a probe, and public addresses are refused outright.
The LAN scan (:func:`scan`) runs only when a caller asks for it explicitly (the installer's or the doctor CLI's
``--scan``), only over RFC 1918 networks of this machine's own physical interfaces (VLAN sub-interfaces and USB
Ethernet adapters included; containers, bridges and VPN tunnels never), at most one /24 per interface, plus the
private or link-local neighbors the kernel already knows (a tower on a direct cable). It reads ``ip -j``; it never
changes an address, route or interface.
"""

from __future__ import annotations

import ipaddress
import json
import os
import socket
import subprocess
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable

from .server.anvil_common import decode_jpeg_size
from .server.anvil_web import ARM_JOINTS, DEFAULT_PORT as ANVIL_WEB_PORT, LIVE_PHASES, AnvilWebClient, AnvilWebError
from .server.anvil_web import commandable, parse_camera_frame, resolve_arms

__all__ = [
    "ANVIL_WEB_PORT", "ROSBRIDGE_PORT", "INTERFACES", "CAMERAS", "Probe", "Check", "check_target", "local_networks", "neighbors",
    "scan_hosts", "scan", "local_hardware", "probe", "probe_anvil_web", "probe_rosbridge", "auto_map",
]

ROSBRIDGE_PORT = 9090
INTERFACES = {"anvil-web": ANVIL_WEB_PORT, "rosbridge": ROSBRIDGE_PORT}
CAMERAS = ("top", "wrist_l", "wrist_r")
SIDES = ("left", "right")
STATE_FRESH_S = 0.5  # newest joint state no older than this at the end of the window (flushes come every 0.2 s)
CAMERA_FRESH_S = 1.0  # newest frame no older than this at the end of the window

_TRUSTED = [ipaddress.ip_network(n) for n in (
    "10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16",  # RFC 1918
    "100.64.0.0/10",  # carrier-grade NAT (RFC 6598), e.g. Tailscale
    "169.254.0.0/16", "127.0.0.0/8",  # link-local, loopback
    "fc00::/7", "fe80::/10", "::1/128",  # IPv6 unique-local, link-local, loopback
)]
_SCANNABLE = [ipaddress.ip_network(n) for n in ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")]
_LINK_LOCAL = ipaddress.ip_network("169.254.0.0/16")
# interfaces never scanned: containers, bridges, VPN/overlay tunnels, CAN
_VIRTUAL_PREFIXES = ("lo", "docker", "br-", "veth", "virbr", "vnet", "tailscale", "tun", "tap", "wg", "zt", "cni",
                     "flannel", "cali", "vxlan", "lxc", "lxd", "podman", "kube", "can", "vcan", "dummy")
MAX_SCAN_HOSTS = 1024


@dataclass
class Check:
    name: str
    status: str  # ok | warn | error
    detail: str

    def to_dict(self) -> dict:
        return {"name": self.name, "status": self.status, "detail": self.detail}


@dataclass
class Probe:
    """What one read-only look at one host found."""

    host: str
    port: int
    interface: str | None = None  # None: nothing Anvil answered
    reachable: bool = False
    identity: dict = field(default_factory=dict)
    arms: dict = field(default_factory=lambda: {s: False for s in SIDES})
    arm_names: dict = field(default_factory=lambda: {s: s for s in SIDES})  # our side -> the vendor's arm name
    sources: list = field(default_factory=list)  # every camera source id (anvil-web camera name / ROS topic)
    source_info: dict = field(default_factory=dict)  # source -> {live, frames, age_s, size, role, link, error}
    auto_mapping: dict = field(default_factory=lambda: {c: None for c in CAMERAS})
    ambiguous: dict = field(default_factory=dict)  # our camera -> [candidate sources]
    state: dict = field(default_factory=dict)  # {fresh, messages, age_s, detail}
    controller: dict = field(default_factory=dict)  # {ok, detail}
    checks: list = field(default_factory=list)
    topics: list = field(default_factory=list)  # every ROS topic (legacy) or stream topic names

    def add(self, name: str, status: str, detail: str) -> None:
        self.checks.append(Check(name, status, detail))


# ---------------------------------------------------------------------------------------------- target validation
def check_target(host: str) -> str:
    """A trusted probe target as a normalized IP literal, else ``ValueError`` saying why."""
    if not isinstance(host, str) or not host.strip():
        raise ValueError("no host given: use the tower's private IP address, e.g. 192.168.1.20")
    h = host.strip()
    if h.startswith("[") and h.endswith("]"):
        h = h[1:-1]
    try:
        ip = ipaddress.ip_address(h)
    except ValueError:
        raise ValueError(f"{host!r} is not an IP address: give the tower's private IP literal (e.g. 192.168.1.20); "
                         "hostnames are refused so a DNS answer cannot send the probe elsewhere") from None
    if ip.is_multicast or ip.is_unspecified or (ip.version == 4 and ip == ipaddress.ip_address("255.255.255.255")):
        raise ValueError(f"{h} is a multicast, broadcast or unspecified address, not a machine")
    if not any(ip in n for n in _TRUSTED):
        raise ValueError(f"{h} is not a private, loopback, link-local or CGNAT address: the portal only talks to a "
                         "bench on its own network")
    return str(ip)


# ---------------------------------------------------------------------------------------------- local networks
def local_networks() -> list[tuple[str, ipaddress.IPv4Interface]]:
    """``(ifname, address/prefix)`` of this machine's RFC 1918 IPv4 addresses on physical interfaces (read-only:
    ``ip -j -4 address show``)."""
    try:
        out = subprocess.run(["ip", "-j", "-4", "address", "show"], capture_output=True, text=True, timeout=3,
                             check=False, stdin=subprocess.DEVNULL).stdout
        links = json.loads(out or "[]")
    except (OSError, ValueError, subprocess.SubprocessError):
        return []
    nets = []
    for link in links:
        name = link.get("ifname", "")
        if any(name.startswith(p) for p in _VIRTUAL_PREFIXES) or "UP" not in (link.get("flags") or []):
            continue
        for a in link.get("addr_info") or []:
            if a.get("family") != "inet":
                continue
            try:
                iface = ipaddress.ip_interface(f"{a['local']}/{a['prefixlen']}")
            except (KeyError, ValueError):
                continue
            if any(iface.ip in n for n in _SCANNABLE):
                nets.append((name, iface))
    return nets


def neighbors() -> list[str]:
    """IPv4 neighbors this machine already knows on its physical interfaces (read-only: ``ip -j -4 neigh show``):
    private or link-local addresses only, e.g. a tower on a direct cable that got a 169.254.x.x address."""
    try:
        out = subprocess.run(["ip", "-j", "-4", "neigh", "show"], capture_output=True, text=True, timeout=3,
                             check=False, stdin=subprocess.DEVNULL).stdout
        rows = json.loads(out or "[]")
    except (OSError, ValueError, subprocess.SubprocessError):
        return []
    found = []
    for r in rows:
        dev = r.get("dev", "")
        if any(dev.startswith(p) for p in _VIRTUAL_PREFIXES):
            continue
        if any(st in (r.get("state") or []) for st in ("FAILED", "INCOMPLETE")):
            continue
        try:
            ip = ipaddress.ip_address(r.get("dst", ""))
        except ValueError:
            continue
        if ip.version == 4 and (any(ip in n for n in _SCANNABLE) or ip in _LINK_LOCAL):
            found.append(str(ip))
    return sorted(set(found), key=lambda h: ipaddress.ip_address(h))


def scan_hosts(networks: Iterable[ipaddress.IPv4Interface | ipaddress.IPv4Network | str], max_hosts: int = MAX_SCAN_HOSTS) -> list[str]:
    """Host addresses to try: each network, narrowed to the /24 around its address when wider."""
    hosts: list[str] = []
    seen = set()
    for n in networks:
        if isinstance(n, str):
            n = ipaddress.ip_interface(n)
        if isinstance(n, ipaddress.IPv4Interface):
            net = n.network if n.network.prefixlen >= 24 else ipaddress.ip_network(f"{n.ip}/24", strict=False)
            own = n.ip
        else:
            net = n if n.prefixlen >= 24 else ipaddress.ip_network(f"{n.network_address}/24", strict=False)
            own = None
        for h in (net.hosts() if net.num_addresses > 2 else net):
            if h == own or h in seen:
                continue
            seen.add(h)
            hosts.append(str(h))
            if len(hosts) >= max_hosts:
                return hosts
    return hosts


def _port_open(host: str, port: int, timeout: float) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def identify(host: str, port: int, interface: str, timeout: float = 1.5) -> dict | None:
    """Whether ``host:port`` speaks ``interface``: anvil-web's ``GET /api/v1/system`` (with ``anvil_version``) or a
    rosbridge WebSocket answering ``/rosapi/topics``. Returns what identified it, else None. Read-only."""
    if interface == "anvil-web":
        try:
            sysinfo = AnvilWebClient(host, port, timeout).get_json("/system")
        except (ConnectionError, AnvilWebError):
            return None
        return sysinfo if isinstance(sysinfo, dict) and "anvil_version" in sysinfo else None
    from .ros.rosbridge_client import RosbridgeClient

    c = RosbridgeClient(f"ws://{_url_host(host)}:{port}", open_timeout=timeout, reconnect_delay=30)
    try:
        c.connect(timeout, once=True)
    except ConnectionError:
        c.close()
        return None
    try:
        try:
            v = c.call_service("/rosapi/topics", timeout=timeout)
            return {"rosapi": True, "topics": len((v or {}).get("topics") or [])}
        except Exception:  # noqa: BLE001  rosbridge without rosapi still answered the WebSocket handshake
            return {"rosapi": False}
    finally:
        c.close()


def scan(networks: Iterable[Any] | None = None, ports: dict[str, int] | None = None, connect_timeout: float = 0.3,
         workers: int = 64, max_hosts: int = MAX_SCAN_HOSTS, extra_hosts: Iterable[str] | None = None) -> list[dict]:
    """Opt-in LAN scan. Returns ``[{host, port, interface, identity}]`` for every host that answered as Anvil.
    ``networks`` defaults to :func:`local_networks` and ``extra_hosts`` to :func:`neighbors` (both only when
    ``networks`` is None); ``ports`` to ``INTERFACES``. TCP connects first, then one identifying read per open port.
    Bounded: ``max_hosts`` hosts, ``connect_timeout`` per connection."""
    if networks is None:
        nets = [n for _, n in local_networks()]
        extra = list(neighbors()) if extra_hosts is None else list(extra_hosts)
    else:
        nets, extra = list(networks), list(extra_hosts or [])
    ports = dict(ports or INTERFACES)
    hosts = [check_target(h) for h in extra]
    hosts += [h for h in scan_hosts(nets, max_hosts) if h not in hosts]
    hosts = hosts[:max_hosts]
    jobs = [(h, iface, p) for h in hosts for iface, p in ports.items()]
    if not jobs:
        return []
    with ThreadPoolExecutor(max_workers=max(1, min(workers, len(jobs)))) as ex:
        open_ = [j for j, ok in zip(jobs, ex.map(lambda j: _port_open(j[0], j[2], connect_timeout), jobs), strict=True) if ok]
        ids = list(ex.map(lambda j: identify(j[0], j[2], j[1]), open_))
    found = [{"host": h, "port": p, "interface": iface, "identity": ident} for (h, iface, p), ident in zip(open_, ids, strict=True) if ident]
    found.sort(key=lambda d: (ipaddress.ip_address(d["host"]), d["interface"] != "anvil-web"))
    return found


# ---------------------------------------------------------------------------------------------- local USB / CAN
def local_hardware(sys_root: str | Path = "/sys") -> dict:
    """CAN links and video devices attached to THIS machine (read-only sysfs): evidence when the portal runs on the
    tower itself, where the arms come in over CAN (PCIe card or USB adapters) and the cameras over USB."""
    root = Path(sys_root)
    can = []
    net = root / "class" / "net"
    for d in sorted(net.iterdir()) if net.is_dir() else []:
        try:
            if (d / "type").read_text().strip() != "280":  # ARPHRD_CAN
                continue
            state = (d / "operstate").read_text().strip() if (d / "operstate").exists() else "unknown"
            dev = os.path.realpath(d / "device") if (d / "device").exists() else ""
        except OSError:
            continue
        can.append({"name": d.name, "state": state, "bus": "usb" if "/usb" in dev else "pci" if "/pci" in dev else "other"})
    video = []
    v4l = root / "class" / "video4linux"
    for d in sorted(v4l.iterdir()) if v4l.is_dir() else []:
        try:
            name = (d / "name").read_text().strip()
            dev = os.path.realpath(d / "device") if (d / "device").exists() else ""
        except OSError:
            continue
        video.append({"device": f"/dev/{d.name}", "name": name, "usb": "/usb" in dev})
    return {"can": can, "video": video}


# ---------------------------------------------------------------------------------------------- probes
def probe(host: str, port: int | None = None, interface: str | None = None, window_s: float = 1.5,
          timeout: float = 2.0, ports: dict[str, int] | None = None) -> Probe:
    """Identify what answers on ``host`` and look at it for ``window_s``: arms, joint-state freshness, controller,
    cameras. Read-only. ``port`` with ``interface``: try that first; ``port`` alone: identify whatever answers on
    it (anvil-web, then rosbridge); otherwise the default ports (``ports`` overrides them)."""
    defaults = dict(ports or INTERFACES)
    if port and interface in INTERFACES:
        attempts = [(interface, port)] + [(i, p) for i, p in defaults.items() if (i, p) != (interface, port)]
    elif port:
        attempts = [(i, port) for i in INTERFACES]
    else:
        attempts = [(interface, defaults[interface])] if interface in defaults else []
        attempts += [(i, p) for i, p in defaults.items() if i != interface]
    tried = []
    closed: set[int] = set()
    for iface, p in attempts:
        if p in closed:
            continue
        if not _port_open(host, p, min(timeout, 1.0)):
            tried.append(f":{p} closed")
            closed.add(p)
            continue
        ident = identify(host, p, iface, timeout)
        if ident is None:
            tried.append(f":{p} open but not {iface}")
            continue
        fn = probe_anvil_web if iface == "anvil-web" else probe_rosbridge
        return fn(host, p, window_s=window_s, timeout=timeout, identity=ident)
    pr = Probe(host=host, port=port or defaults.get("anvil-web", ANVIL_WEB_PORT))
    pr.add("reach", "error", f"nothing Anvil answers on {host} ({'; '.join(tried)}): is the tower on and on this "
           f"network, and is the Anvil web app (port {ANVIL_WEB_PORT}) or the legacy rosbridge ({ROSBRIDGE_PORT}) running?")
    return pr


def auto_map(sources: dict[str, dict]) -> tuple[dict, dict]:
    """Map our cameras to sources: ``sources`` = {source: {role, link}} (anvil-web) or {topic: {}} (rosbridge).
    Returns ``(mapping, ambiguous)``; a camera with several equally good candidates is left None and listed."""
    mapping: dict[str, str | None] = {c: None for c in CAMERAS}
    amb: dict[str, list[str]] = {}

    def side_of(src: str, info: dict) -> str | None:
        text = f"{info.get('link') or ''} {src}".lower().replace("-", "_")
        left = any(k in text for k in ("left", "wrist_l", "_l_", "follower_l"))
        right = any(k in text for k in ("right", "wrist_r", "_r_", "follower_r"))
        return "l" if left and not right else "r" if right and not left else None

    wrist = {"l": [], "r": []}
    scene = []
    for src, info in sources.items():
        role = (info.get("role") or "").lower()
        is_wrist = role == "wrist" or (not role and "wrist" in src.lower())
        if is_wrist:
            s = side_of(src, info)
            if s:
                wrist[s].append(src)
            else:
                amb.setdefault("wrist_l", []).append(src)
                amb.setdefault("wrist_r", []).append(src)
        else:
            scene.append(src)
    for s, name in (("l", "wrist_l"), ("r", "wrist_r")):
        if len(wrist[s]) == 1 and name not in amb:
            mapping[name] = wrist[s][0]
        elif wrist[s]:
            amb[name] = sorted(set(wrist[s]) | set(amb.get(name, [])))
    if len(scene) == 1:
        mapping["top"] = scene[0]
    elif scene:
        preferred = [s for s in scene if any(k in s.lower() for k in ("top", "pole", "mast"))]
        if len(preferred) == 1:
            mapping["top"] = preferred[0]
        else:
            amb["top"] = sorted(scene)
    return mapping, amb


def probe_anvil_web(host: str, port: int = ANVIL_WEB_PORT, window_s: float = 1.5, timeout: float = 2.0,
                    identity: dict | None = None) -> Probe:
    pr = Probe(host=host, port=port, interface="anvil-web", reachable=True)
    http = AnvilWebClient(host, port, timeout)
    url = http.base
    try:
        pr.identity = identity or http.get_json("/system") or {}
        robot = http.get_json("/robot") or {}
        workcell = http.get_json("/workcell") or {}
    except (ConnectionError, AnvilWebError) as e:
        pr.add("anvil-web", "error", f"{url} stopped answering: {e}")
        return pr
    pr.add("anvil-web", "ok", f"Anvil web app {pr.identity.get('backend_version', '?')} on {pr.identity.get('hostname', host)} "
           f"(SDK {pr.identity.get('anvil_version', '?')}) at {url}")
    try:
        joints = http.get_json("/workcell/urdf/joints") or []
    except (ConnectionError, AnvilWebError) as e:
        joints = []
        pr.add("joints", "warn", f"cannot read the workcell's joints: {e}")
    try:
        cam_status = http.get_json("/cameras") or []
    except (ConnectionError, AnvilWebError):
        cam_status = []

    # hardware, not Anvil's sim
    if robot.get("sim"):
        pr.add("hardware", "error", f"the Anvil web app at {url} runs its SIM, not the arms; on its robot page choose "
               "the hardware (while the robot is down). Use the portal's mock or MuJoCo mode for simulation")
    elif robot.get("hardware_unsupported"):
        pr.add("hardware", "error", f"Anvil says this host cannot drive the arms: {robot['hardware_unsupported']}")

    # arms: our left/right are the followers Anvil says are on that side
    arms = [a for a in (workcell.get("robot") or {}).get("arms") or []]
    resolved, problems = resolve_arms(workcell)
    pr.arm_names = resolved
    motors = {(j.get("arm"), j.get("joint")) for j in joints if j.get("actuator") is not None}
    q_rad = robot.get("q_rad")
    for side in SIDES:
        name = resolved.get(side)
        if name is None:
            why = [p for p in problems if f"{side} arm" in p or f"{side!r} arm" in p] or problems
            pr.add(f"arm {side}", "error", "; ".join(why))
            continue
        a = next((x for x in arms if x.get("name") == name), {})
        need = [*ARM_JOINTS, "gripper"]
        lacking = [j for j in need if (name, j) not in motors] if motors else []
        unmeasured = []
        if q_rad is not None and motors:
            acts = {j.get("joint"): j.get("actuator") for j in joints if j.get("arm") == name and j.get("actuator") is not None}
            unmeasured = [j for j in need if j in acts and (acts[j] >= len(q_rad) or q_rad[acts[j]] is None)]
        label = f"arm {side}" + (f" ({name!r})" if name != side else "")
        bus = a.get("bus") or "?"
        if lacking:
            pr.add(f"arm {side}", "error", f"{label} on bus {bus} lacks {', '.join(lacking)}")
        elif unmeasured:
            pr.add(f"arm {side}", "error", f"{label} on bus {bus}: no measured position from {', '.join(unmeasured)} "
                   "(those drives have not answered since the robot came up)")
        elif q_rad is None:
            pr.add(f"arm {side}", "warn", f"{label} on bus {bus}: joint_1..joint_6 + gripper configured, not measured "
                   "(the robot is not up)")
        else:
            pr.arms[side] = True
            pr.add(f"arm {side}", "ok", f"{label} on bus {bus}: joint_1..joint_6 + gripper measured")
    for p in problems:
        if not any(f"{s} arm" in p or f"{s!r} arm" in p for s in SIDES):
            pr.add("arms", "error", p)
    # controller / phase / who drives
    phase = robot.get("phase")
    activate = (f"in the Anvil web app ({url}) choose Policy (or Policy + teleop) as what drives the arms and press "
                "Activate. Activate enables the drives and runs Anvil's homing, so the arms MOVE: clear the workspace "
                "first. The portal never activates, homes or takes the arms over on its own")
    if phase not in LIVE_PHASES:
        hint = {"down": activate,
                "failed": f"stopped on a fault ({robot.get('error') or 'no detail'}): support the arms, bring the robot "
                          f"down and Activate again ({url}); Activate homes, so the arms move"}.get(
                              phase, "wait for it to finish, then retry")
        pr.controller = {"ok": False, "detail": f"robot is {phase}"}
        pr.add("controller", "error", f"the Anvil robot is {phase}: {hint}")
    else:
        problems = []
        if phase == "estopped":
            problems.append(f"Anvil's software e-stop holds the arms: Release it in the Anvil web app ({url})")
        if phase == "homing":
            problems.append("Anvil is homing the arms: wait for it to finish")
        if not robot.get("homed"):
            problems.append(f"the robot is not homed: Anvil refuses commands until it is; home it from the Anvil web "
                            f"app ({url}). Homing moves the arms; the portal never homes on its own")
        faults = robot.get("faults") or []
        if faults:
            problems.append("drive faults: " + ", ".join(f"{f.get('arm')} {f.get('joint')} {f.get('status')}" for f in faults))
        links = robot.get("unreachable_links") or []
        if links:
            problems.append("CAN link down: " + ", ".join(f"{u.get('arm')} on {u.get('interface')}" for u in links))
        if "joint" not in (robot.get("controllers") or []):
            problems.append(f"no joint controller (controllers: {robot.get('controllers')})")
        pr.controller = {"ok": not problems, "detail": "; ".join(problems) or f"phase {phase}, active {robot.get('active')}"}
        if problems:
            pr.add("controller", "error", "; ".join(problems))
        else:
            pr.add("controller", "ok", f"robot {phase}, homed, controllers {', '.join(robot.get('controllers') or [])}"
                   f" (active {robot.get('active')}); commands go through Anvil's joint controller")
            ok, why = commandable(robot)
            pr.controller["commandable"] = ok
            if ok:
                pr.add("driving", "ok", "the policy drives the arms: the portal's commands are applied")
            else:
                pr.add("driving", "warn", f"{why}. The portal can watch and record, but its commands are not sent "
                       "until then")

    # cameras: configured in the workcell, live by stream
    cams = {c.get("name"): {"role": c.get("role"), "link": c.get("link"), "device": c.get("device")}
            for c in workcell.get("cameras") or [] if c.get("name")}
    for st in cam_status:
        if st.get("name") in cams:
            cams[st["name"]].update({"achieved_fps": st.get("achieved_fps"), "status_error": st.get("error"),
                                     "width": st.get("width_px"), "height": st.get("height_px")})
    if robot.get("cameras_unsupported"):
        pr.add("cameras", "error", f"Anvil says no camera opens on this host: {robot['cameras_unsupported']}")
    pr.sources = sorted(cams)
    pr.auto_mapping, pr.ambiguous = auto_map(cams)

    # one window: state stream + camera stream side by side
    st_res: dict = {}
    cam_res: dict = {}
    threads = [threading.Thread(target=_watch_state, args=(http, window_s, timeout, st_res), daemon=True)]
    if cams:
        threads.append(threading.Thread(target=_watch_cameras, args=(http, sorted(cams), window_s, timeout, cam_res), daemon=True))
    for t in threads:
        t.start()
    for t in threads:
        t.join(window_s + timeout + 2)
    pr.state = _state_verdict(st_res, window_s)
    if phase in LIVE_PHASES:
        pr.add("joint state", "ok" if pr.state["fresh"] else "error", pr.state["detail"])
    for name, info in cams.items():
        got = cam_res.get(name, {})
        frames = got.get("frames", 0)
        age = got.get("age_s")
        live = frames >= 2 and got.get("advancing", False) and age is not None and age <= CAMERA_FRESH_S
        info.update({"live": live, "frames": frames, "age_s": age, "size": got.get("size"), "error": got.get("error")})
    if cam_res.get("_error"):
        for info in cams.values():
            info.setdefault("error", cam_res["_error"])
    pr.source_info = cams
    pr.topics = sorted(cams)
    return pr


def _watch_state(http: AnvilWebClient, window_s: float, timeout: float, out: dict) -> None:
    from websockets.sync.client import connect

    stamps: list[tuple[float, int]] = []
    try:
        with connect(http.ws_url("/stream"), open_timeout=timeout, close_timeout=1, max_size=None, compression=None) as ws:
            ws.send(json.dumps({"subscribe": {"state": 20, "robot": 2}}))
            ws.send(json.dumps({"flush": 0}))
            end = time.monotonic() + window_s
            next_flush = time.monotonic() + 0.2
            while (now := time.monotonic()) < end:
                if now >= next_flush:
                    ws.send(json.dumps({"flush": int(now * 1000)}))
                    next_flush = now + 0.2
                try:
                    raw = ws.recv(timeout=min(0.2, end - now))
                except TimeoutError:
                    continue
                try:
                    msg = json.loads(raw)
                except (TypeError, ValueError):
                    continue
                if isinstance(msg, dict) and msg.get("topic") == "state" and msg.get("t_ns") is not None:
                    stamps.append((time.monotonic(), int(msg["t_ns"])))
                    out["last"] = msg.get("data")
    except Exception as e:  # noqa: BLE001
        out["error"] = f"{type(e).__name__}: {e}"
    out["stamps"] = stamps
    out["end"] = time.monotonic()


def _state_verdict(res: dict, window_s: float) -> dict:
    stamps = res.get("stamps") or []
    distinct = []
    for t, ns in stamps:
        if not distinct or ns != distinct[-1][1]:
            distinct.append((t, ns))
    end = res.get("end", time.monotonic())
    age = (end - distinct[-1][0]) if distinct else None
    fresh = len(distinct) >= 2 and distinct[-1][1] > distinct[0][1] and age is not None and age <= STATE_FRESH_S
    if fresh:
        detail = f"joint state live: {len(distinct)} new samples in {window_s:.1f} s, newest {age * 1000:.0f} ms old"
    elif res.get("error") and not stamps:
        detail = f"no joint state stream: {res['error']}"
    elif stamps and len(distinct) <= 1:
        detail = f"joint state STALE: {len(stamps)} messages in {window_s:.1f} s, all with the same timestamp (the loop is not ticking)"
    elif distinct:
        detail = f"joint state STALE: newest sample {age:.2f} s old at the end of a {window_s:.1f} s window"
    else:
        detail = f"no joint state in {window_s:.1f} s"
    return {"fresh": fresh, "messages": len(stamps), "samples": len(distinct), "age_s": age, "detail": detail}


def _watch_cameras(http: AnvilWebClient, names: list[str], window_s: float, timeout: float, out: dict) -> None:
    from websockets.sync.client import connect

    try:
        with connect(http.ws_url("/cameras/stream"), open_timeout=timeout, close_timeout=1, max_size=None,
                     compression=None) as ws:
            ws.send(json.dumps({"subscribe": {n: 5 for n in names}}))
            end = time.monotonic() + window_s + 0.5  # cameras may need a moment to open
            while (now := time.monotonic()) < end:
                try:
                    raw = ws.recv(timeout=min(0.2, end - now))
                except TimeoutError:
                    continue
                if isinstance(raw, bytes):
                    parsed = parse_camera_frame(raw)
                    if parsed is None:
                        continue
                    header, jpeg = parsed
                    name = header.get("camera")
                    d = out.setdefault(name, {"frames": 0, "seqs": []})
                    d["frames"] += 1
                    d["seqs"].append(header.get("sequence"))
                    d["t"] = time.monotonic()
                    d["size"] = decode_jpeg_size(jpeg) or (header.get("width_px"), header.get("height_px"))
                    ws.send(json.dumps({"ack": 1}))
                else:
                    try:
                        said = json.loads(raw)
                    except ValueError:
                        continue
                    if isinstance(said, dict) and said.get("camera"):
                        out.setdefault(said["camera"], {"frames": 0, "seqs": []})["error"] = str(said.get("error"))
    except Exception as e:  # noqa: BLE001
        out["_error"] = f"{type(e).__name__}: {e}"
    end_t = time.monotonic()
    for name, d in out.items():
        if name.startswith("_") or not isinstance(d, dict):
            continue
        seqs = [s for s in d.get("seqs", []) if isinstance(s, int)]
        d["advancing"] = len(seqs) >= 2 and seqs[-1] > seqs[0] if seqs else d.get("frames", 0) >= 2
        d["age_s"] = (end_t - d["t"]) if "t" in d else None


def probe_rosbridge(host: str, port: int = ROSBRIDGE_PORT, window_s: float = 1.5, timeout: float = 2.0,
                    identity: dict | None = None) -> Probe:
    from .ros import messages as M
    from .ros.rosbridge_client import RosbridgeClient
    from .ros.topics import joint_command_topic

    pr = Probe(host=host, port=port, interface="rosbridge", reachable=True, identity=dict(identity or {}))
    url = f"ws://{_url_host(host)}:{port}"
    c = RosbridgeClient(url, open_timeout=timeout, reconnect_delay=30)
    try:
        c.connect(timeout, once=True)
    except ConnectionError as e:
        c.close()
        pr.add("rosbridge", "error", str(e))
        return pr
    try:
        types: dict[str, str] = {}
        try:
            v = c.call_service("/rosapi/topics", timeout=timeout) or {}
            types = dict(zip(v.get("topics") or [], v.get("types") or [], strict=False))
            pr.add("rosbridge", "ok", f"rosbridge at {url} (legacy Anvil ROS 2 stack), {len(types)} topics")
        except Exception as e:  # noqa: BLE001
            pr.add("rosbridge", "warn", f"rosbridge at {url} answers, but /rosapi/topics does not ({e}): topics are guessed")
        pr.topics = sorted(types)
        cam_topics = sorted(t for t, ty in types.items()
                            if t.endswith("/compressed") and "Depth" not in t and (not ty or "CompressedImage" in ty))
        if not types:
            cam_topics = ["/cam_wrist_l/image_raw/compressed", "/cam_wrist_r/image_raw/compressed",
                          *[f"/cam_{n}/image_raw/compressed" for n in ("top", "pole", "chest", "head", "waist")]]
        lock = threading.Lock()
        joints: list[tuple[float, dict, float]] = []
        frames: dict[str, dict] = {}

        def on_js(m: dict) -> None:
            stamp = M.to_seconds((m.get("header") or {}).get("stamp") or {})
            with lock:
                joints.append((time.monotonic(), M.parse_joint_state(m), stamp))

        def on_img(t: str, m: dict) -> None:
            data = M.message_bytes(m.get("data", b""))
            with lock:
                d = frames.setdefault(t, {"frames": 0})
                d["frames"] += 1
                d["t"] = time.monotonic()
                d["size"] = decode_jpeg_size(data)

        c.subscribe("/joint_states", "sensor_msgs/msg/JointState", on_js)
        for t in cam_topics:
            c.subscribe(t, "sensor_msgs/msg/CompressedImage", lambda m, t=t: on_img(t, m), throttle_rate=200)
        time.sleep(window_s)
        end = time.monotonic()
        with lock:
            js = list(joints)
            fr = {k: dict(v) for k, v in frames.items()}
    finally:
        c.close()

    names: set[str] = set()
    for _, d, _ in js:
        names |= set(d)
    for side, pre in (("left", "follower_l_"), ("right", "follower_r_")):
        need = [f"{pre}joint{i}" for i in range(1, 7)] + [f"{pre}finger_joint1"]
        lacking = [n for n in need if n not in names]
        if not js:
            pr.add(f"arm {side}", "error", f"no /joint_states from {url}: is the Anvil stack up (docker compose up)?")
        elif lacking:
            pr.add(f"arm {side}", "error", f"/joint_states lacks {', '.join(lacking)} (has {len(names)} joints)")
        else:
            pr.arms[side] = True
            pr.add(f"arm {side}", "ok", f"{pre}joint1..6 + {pre}finger_joint1 on /joint_states")
    stamps = [(t, s) for t, _, s in js]
    distinct = []
    for t, s in stamps:
        if not distinct or s != distinct[-1][1] or s == 0.0:
            distinct.append((t, s))
    age = (end - js[-1][0]) if js else None
    fresh = len(distinct) >= 2 and age is not None and age <= STATE_FRESH_S
    pr.state = {"fresh": fresh, "messages": len(js), "samples": len(distinct), "age_s": age,
                "detail": (f"joint state live: {len(js)} messages in {window_s:.1f} s, newest {age * 1000:.0f} ms old" if fresh
                           else f"joint state STALE or missing: {len(js)} messages in {window_s:.1f} s"
                           + (f", newest {age:.2f} s old" if age is not None else ""))}
    if js:
        pr.add("joint state", "ok" if fresh else "error", pr.state["detail"])
    cmd = [joint_command_topic(s) for s in SIDES]
    if types:
        missing = [t for t in cmd if t not in types]
        pr.controller = {"ok": not missing, "detail": "forward position controllers present" if not missing else f"missing {missing}"}
        pr.add("controller", "ok" if not missing else "error",
               "forward position controller topics present: " + ", ".join(cmd) if not missing else
               f"{', '.join(missing)} absent: the Devbox does not run a forward-position config "
               "(ARMS_CONTROL_CONFIG_FILE=openyam_quest_teleop.yaml or openyam_inference.yaml; leader-follower ignores commands)")
    else:
        pr.controller = {"ok": False, "detail": "topic list unavailable"}
        pr.add("controller", "warn", "cannot list topics, so the forward position controllers are unconfirmed")
    infos = {}
    for t in cam_topics:
        d = fr.get(t, {})
        age_c = (end - d["t"]) if "t" in d else None
        live = d.get("frames", 0) >= 2 and age_c is not None and age_c <= CAMERA_FRESH_S
        if not types and not d:
            continue  # guessed topic with no publisher: not a source
        infos[t] = {"live": live, "frames": d.get("frames", 0), "age_s": age_c, "size": d.get("size"), "error": None}
    pr.sources = sorted(infos)
    pr.source_info = infos
    pr.auto_mapping, pr.ambiguous = auto_map({t: {} for t in infos})
    return pr


def _url_host(host: str) -> str:
    return f"[{host}]" if ":" in host and not host.startswith("[") else host
