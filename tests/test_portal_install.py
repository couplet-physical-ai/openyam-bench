"""Installer slice: portal/install.sh and portal/ops/.

Everything runs in an isolated temporary HOME with stub ``systemctl``, ``loginctl``, ``sudo``, ``curl``,
``uv`` and ``gh`` first on PATH, so no real service, user manager, network or package index is touched.

The ``systemctl`` stub models what matters for updates and rollbacks: ``daemon-reload`` loads the unit files as
they are then, ``start``/``restart`` runs the release ``current`` points at on the port of the LOADED unit, and the
``curl`` stub answers ``/healthz`` only on that port, only while the service runs and only if that release is not
marked ``BROKEN``. Enable state and the health timer's state are kept in the stub state directory too.
Port checks use the real ``ss`` (or a bind test) against real sockets on a free loopback port.

The installer refuses root. CI runners are root, so there (and only there) an ``id`` stub gives the installer an
unprivileged identity; the refusal itself is tested in both directions (``test_installer_refuses_root``). The base
interpreter is the one running the tests (CI images may have no /usr/bin/python3).
"""

from __future__ import annotations

import hashlib
import http.server
import json
import os
import pwd
import re
import runpy
import shutil
import socket
import stat
import subprocess
import sys
import tarfile
import threading
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
INSTALL = REPO / "portal" / "install.sh"
OPS = REPO / "portal" / "ops"


def _base_python() -> str:
    """The interpreter behind the one running pytest (outside any venv), >= 3.10 by pyproject."""
    for cand in (getattr(sys, "_base_executable", ""), os.path.realpath(sys.executable), sys.executable):
        if cand and os.path.isfile(cand) and os.access(cand, os.X_OK):
            return cand
    raise RuntimeError("no usable Python interpreter for the installer tests")


REAL_PY = _base_python()
IS_ROOT = os.geteuid() == 0

STUBS = {
    "systemctl": r"""#!/bin/bash
echo "systemctl $*" >>"$STUB_LOG"
args=" $* "
unit="${@: -1}"
units="${XDG_CONFIG_HOME:-$HOME/.config}/systemd/user"
case "$unit" in *.timer) run=timer_active ;; *) run=active ;; esac
say() { [[ "$args" == *" --quiet "* ]] || echo "$1"; }
# fail_once holds a command (e.g. "daemon-reload"): its next call fails, once
if [[ -f "$STUB_STATE/fail_once" && "$args" == *" $(cat "$STUB_STATE/fail_once") "* ]]; then
  rm -f "$STUB_STATE/fail_once"; echo "stub: failing systemctl $*" >&2; exit 1
fi
start() {
  touch "$STUB_STATE/$run"
  [[ $run == active ]] || return 0
  sed -nE 's/^ExecStart=.* --port ([0-9]+).*/\1/p' "$STUB_STATE/loaded/openyam-portal.service" >"$STUB_STATE/run_port" 2>/dev/null
  readlink -f "$STUB_PREFIX/current" >"$STUB_STATE/run_release" 2>/dev/null
  return 0
}
case "$args" in
  *" show-environment "*) exit 0 ;;
  *" daemon-reload "*)
    rm -rf "$STUB_STATE/loaded"; mkdir -p "$STUB_STATE/loaded"
    cp "$units"/openyam-portal* "$STUB_STATE/loaded/" 2>/dev/null; exit 0 ;;
  *" is-active "*)
    [[ -f "$STUB_STATE/$run" ]] && { say active; exit 0; }
    [[ $run == active && -f "$STUB_STATE/state" ]] && { say "$(cat "$STUB_STATE/state")"; exit 3; }
    say inactive; exit 3 ;;
  *" is-enabled "*) [[ -f "$STUB_STATE/enabled.$unit" ]] && { say enabled; exit 0; }; say disabled; exit 1 ;;
  *" restart "*|*" start "*) start; exit 0 ;;
  *" stop "*) rm -f "$STUB_STATE/$run"; exit 0 ;;
  *" enable "*) touch "$STUB_STATE/enabled.$unit"; [[ "$args" != *" --now "* ]] || start; exit 0 ;;
  *" disable "*) rm -f "$STUB_STATE/enabled.$unit"; [[ "$args" != *" --now "* ]] || rm -f "$STUB_STATE/$run"; exit 0 ;;
esac
exit 0
""",
    "loginctl": r"""#!/bin/bash
echo "loginctl $*" >>"$STUB_LOG"
case "$1" in
  show-user) cat "$STUB_STATE/linger" 2>/dev/null || echo no ;;
  enable-linger) echo yes >"$STUB_STATE/linger" ;;
esac
exit 0
""",
    "sudo": r"""#!/bin/bash
echo "sudo $*" >>"$STUB_LOG"
exit 1
""",
    "curl": r"""#!/bin/bash
echo "curl $*" >>"$STUB_LOG"
for a in "$@"; do
  if [[ "$a" == */healthz ]]; then
    [[ -f "$STUB_STATE/health_fail" ]] && exit 22
    [[ -f "$STUB_STATE/active" ]] || exit 7
    port="${a##*:}"; port="${port%%/*}"
    [[ "$port" == "$(cat "$STUB_STATE/run_port" 2>/dev/null)" ]] || exit 7
    run="$(cat "$STUB_STATE/run_release" 2>/dev/null)"
    [[ -n "$run" && -f "$run/BROKEN" ]] && exit 22
    exit 0
  fi
  # robot probe (preflight): answers only when the test says the robot is up; nothing leaves this host
  if [[ "$a" == http://*:8026/ || "$a" == http://*:9090/ ]]; then
    [[ -f "$STUB_STATE/robot_up" ]] && exit 0
    exit 7
  fi
done
exit 6
""",
    "uv": r"""#!/bin/bash
echo "uv $*" >>"$STUB_LOG"
if [[ "$1" == venv ]]; then
  dir="${@: -1}"
  mkdir -p "$dir/bin" && ln -sf "$STUB_REAL_PY" "$dir/bin/python"
fi
exit 0
""",
    "gh": r"""#!/bin/bash
echo "gh $*" >>"$STUB_LOG"
case "$*" in
  "auth status"*) exit 0 ;;
  *"/commits/"*) echo 0123456789abcdef0123456789abcdef01234567 ;;
  *"/tarball/"*) cat "$STUB_TARBALL" ;;
  "api repos/"*) echo "couplet-physical-ai/openyam-bench" ;;
esac
exit 0
""",
}

# Identity stub: only installed when the test needs another identity than the real one (see module docstring).
ID_STUB = r"""#!/bin/bash
case "$*" in
  -u|"-u -r"|"-ur") echo "$STUB_UID" ;;
  -g|"-g -r"|"-gr") echo "$STUB_GID" ;;
  -un|-nu|"-u -n"|"-n -u") echo "$STUB_USER" ;;
  -gn|-ng|"-g -n"|"-n -g") echo "$STUB_GROUP" ;;
  "") echo "uid=$STUB_UID($STUB_USER) gid=$STUB_GID($STUB_GROUP) groups=$STUB_GID($STUB_GROUP)" ;;
  *) echo "id stub: unsupported arguments: $*" >&2; exit 2 ;;
esac
"""

FAKE_MAIN = '''import argparse, sys, time
p = argparse.ArgumentParser(prog="openyam_bench.portal")
for a in ("--mode", "--host", "--port", "--root", "--token-file"):
    p.add_argument(a)
p.add_argument("--preview", action="store_true")
p.parse_args()
'''

FAKE_DOCTOR = '''import argparse, json, os
p = argparse.ArgumentParser()
p.add_argument("--config"); p.add_argument("--host"); p.add_argument("--json", action="store_true")
p.add_argument("--fix", action="store_true"); p.add_argument("--scan", action="store_true")
a = p.parse_args()
with open(os.environ["STUB_LOG"], "a") as f:
    f.write("doctor host=%s fix=%s scan=%s\\n" % (a.host, a.fix, a.scan))
if a.fix and a.host:
    with open(a.config, "w") as f:
        json.dump({"host": a.host}, f)
print(json.dumps({"ready": False, "host": a.host, "port": 9090, "arms": {"left": False, "right": False},
                  "cameras": {}, "topics": [], "candidates": [],
                  "checks": [{"name": "rosbridge", "status": "warn", "detail": "not reachable"}]}))
'''


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def make_source(path: Path, *, broken: bool = False, extras: str = "portal = []\ntwin = []\n") -> Path:
    """A minimal openyam-bench checkout: fake portal + doctor, the real installer files."""
    (path / "openyam_bench" / "portal").mkdir(parents=True)
    (path / "pyproject.toml").write_text(
        '[project]\nname = "openyam-bench"\nversion = "0"\n\n[project.optional-dependencies]\n' + extras)
    (path / "openyam_bench" / "__init__.py").write_text("")
    (path / "openyam_bench" / "portal" / "__init__.py").write_text("")
    (path / "openyam_bench" / "portal" / "__main__.py").write_text(FAKE_MAIN)
    (path / "openyam_bench" / "doctor.py").write_text(FAKE_DOCTOR)
    # the real installer files only (not whatever else lives under portal/ in this checkout)
    shutil.copytree(REPO / "portal" / "ops", path / "portal" / "ops", ignore=shutil.ignore_patterns("__pycache__"))
    shutil.copy2(INSTALL, path / "portal" / "install.sh")
    for junk in ("renders/big.bin", ".git/HEAD", "openyam_bench/__pycache__/x.pyc", ".venv/bin/python"):
        (path / junk).parent.mkdir(parents=True, exist_ok=True)
        (path / junk).write_text("junk")
    if broken:
        (path / "BROKEN").write_text("health stub fails while this release is current")
    return path


class Env:
    def __init__(self, tmp: Path, *, as_root: bool = False):
        self.tmp = tmp
        self.home = tmp / "home"
        self.home.mkdir()
        self.stubs = tmp / "stubs"
        self.stubs.mkdir()
        self.state = tmp / "stub-state"
        self.state.mkdir()
        self.log = tmp / "stub.log"
        self.log.write_text("")
        self.prefix = self.home / ".local/lib/openyam-portal"
        self.root = self.home / ".local/share/openyam-portal"
        self.conf = self.home / ".config/openyam-portal/portal.env"
        self.units = self.home / ".config/systemd/user"
        self.port = free_port()
        stubs = dict(STUBS)
        self.identity: dict[str, str] = {}
        if as_root and not IS_ROOT:
            self.identity = {"STUB_UID": "0", "STUB_GID": "0", "STUB_USER": "root", "STUB_GROUP": "root"}
        elif IS_ROOT and not as_root:  # CI runs as root: give the installer an unprivileged identity
            self.identity = {"STUB_UID": "1000", "STUB_GID": "1000", "STUB_USER": "openyam-ci", "STUB_GROUP": "openyam-ci"}
        if self.identity:
            stubs["id"] = ID_STUB
        self.user = self.identity.get("STUB_USER") or pwd.getpwuid(os.getuid()).pw_name
        for name, body in stubs.items():
            f = self.stubs / name
            f.write_text(body)
            f.chmod(f.stat().st_mode | stat.S_IXUSR)

    def env(self, **extra: str) -> dict:
        e = {
            "HOME": str(self.home), "USER": "operator", "PATH": f"{self.stubs}:/usr/bin:/bin",
            "TMPDIR": str(self.tmp), "LANG": "C.UTF-8", "XDG_RUNTIME_DIR": str(self.tmp / "run"),
            "STUB_LOG": str(self.log), "STUB_STATE": str(self.state), "STUB_PREFIX": str(self.prefix),
            "STUB_REAL_PY": REAL_PY, "GIT_TERMINAL_PROMPT": "0", **self.identity,
        }
        e.update(extra)
        return e

    def run(self, *args: str, script: Path = INSTALL, timeout: int = 120, **extra: str):
        return subprocess.run(["bash", str(script), *args], env=self.env(**extra), capture_output=True,
                              text=True, timeout=timeout, stdin=subprocess.DEVNULL, cwd=self.tmp)

    def install(self, source: Path, *args: str, **extra: str):
        return self.run("--source", str(source), "--python", REAL_PY, "--port", str(self.port),
                        "--health-timeout", "5", *args, **extra)

    def add_stub(self, name: str, body: str) -> None:
        f = self.stubs / name
        f.write_text(body)
        f.chmod(f.stat().st_mode | stat.S_IXUSR)

    def calls(self) -> str:
        return self.log.read_text()

    def files(self) -> set[str]:
        # Rosetta (x86_64 CI containers on an Apple-silicon engine) writes its translation cache to
        # $HOME/.cache/rosetta for each x86 binary the test starts: the emulator's file, not the installer's.
        got = {str(p.relative_to(self.home)) for p in self.home.rglob("*")}
        got = {f for f in got if f != ".cache/rosetta" and not f.startswith(".cache/rosetta/")}
        if ".cache" in got and not any(f.startswith(".cache/") for f in got):
            got.discard(".cache")
        return got


@pytest.fixture
def env(tmp_path: Path) -> Env:
    return Env(tmp_path)


# ---------------------------------------------------------------------------------------------
# static checks
# ---------------------------------------------------------------------------------------------

@pytest.mark.parametrize("script", [INSTALL, OPS / "openyam-portal", OPS / "build-archive.sh"])
def test_scripts_parse(script: Path):
    assert os.access(script, os.X_OK), f"{script} is not executable"
    subprocess.run(["bash", "-n", str(script)], check=True, timeout=30)
    if shutil.which("shellcheck"):
        r = subprocess.run(["shellcheck", "-S", "warning", str(script)], capture_output=True, text=True, timeout=60)
        assert r.returncode == 0, r.stdout


def test_installer_has_no_motion_network_or_scan_side_effects():
    text = INSTALL.read_text()
    for forbidden in ("ip route", "ip addr", "iptables", "nft ", "ufw ", "tailscale", "nmcli", "docker", "podman",
                      "pkill", "killall", "home(", "/api/controls"):
        assert forbidden not in text, forbidden
    # --scan reaches the doctor only when given explicitly
    assert '[[ $SCAN -eq 1 ]] && DOCTOR_ARGS+=(--scan)' in text


def test_help(env: Env):
    r = env.run("--help")
    assert r.returncode == 0
    assert "--archive" in r.stdout and "--github" in r.stdout and "--host" in r.stdout


# ---------------------------------------------------------------------------------------------
# validation
# ---------------------------------------------------------------------------------------------

@pytest.mark.parametrize("args,needle", [
    (["--mode", "real"], "--mode must be"),
    (["--preview"], "simulation only"),
    (["--mode", "mock", "--scan"], "--scan only applies"),
    (["--port", "80"], "--port must be"),
    (["--archive", "http://example.invalid/bench.tar.gz"], "https"),
    (["--github", "not a repo"], "OWNER/REPO"),
    (["--root", "/tmp/has space"], "must be absolute"),
    (["--extras", "portal;rm"], "--extras"),
    (["--bogus"], "unknown option"),
])
def test_rejects_bad_arguments(env: Env, args, needle):
    r = env.run("--dry-run", *args)
    assert r.returncode != 0
    assert needle in r.stderr
    assert not env.prefix.exists()


@pytest.mark.parametrize("host,ok", [("10.20.0.5", True), ("192.168.1.10", True), ("127.0.0.1", True),
                                     ("8.8.8.8", False), ("tower.local", False), ("10.0.0.1;id", False)])
def test_robot_host_must_be_private_literal(env: Env, tmp_path: Path, host: str, ok: bool):
    src = make_source(tmp_path / "src")
    r = env.install(src, "--dry-run", "--host", host)
    assert (r.returncode == 0) == ok, r.stderr
    if not ok:
        assert "robot" in r.stderr
    else:  # probed once per port through the curl stub (robot down here), never directly
        assert "answers on neither 8026" in r.stderr
        assert [c for c in env.calls().splitlines() if c.startswith("curl ")][-2:] == [
            f"curl -s -o /dev/null --noproxy * --proto =http --connect-timeout 3 --max-time 5 http://{host}:{p}/"
            for p in (8026, 9090)]


# ---------------------------------------------------------------------------------------------
# dry run
# ---------------------------------------------------------------------------------------------

def test_dry_run_against_this_checkout_changes_nothing(env: Env):
    (env.state / "robot_up").write_text("")
    r = env.run("--dry-run", "--python", REAL_PY, "--port", str(env.port), "--host", "10.20.0.5")
    assert r.returncode == 0, r.stderr
    out = r.stderr
    assert f"copy checkout {REPO}" in out
    assert "10.20.0.5:8026 answers (anvil-web)" in out
    assert "--noproxy * --proto =http --connect-timeout 3 --max-time 5 http://10.20.0.5:8026/" in env.calls()
    assert "openyam_bench.doctor --config" in out and "--host 10.20.0.5 --fix" in out
    assert "Restart=always" in out and "--mode anvil" in out and f"--token-file {env.root}/operator.key" in out
    assert "--scan" not in out.split("Plan (dry run")[1].split("---")[0]
    assert "systemctl --user daemon-reload" in out
    assert env.files() == set(), env.files()
    mutating = [c for c in env.calls().splitlines() if c.startswith(("systemctl", "loginctl"))
                and not any(k in c for k in ("show-environment", "is-active", "show-user"))]
    assert mutating == []


def test_check_reports_preflight(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    r = env.install(src, "--check")
    assert r.returncode == 0, r.stderr
    assert "Preflight: 0 error(s)" in r.stderr
    assert "linger" in r.stderr and "not enabled yet" in r.stderr
    assert env.files() == set()


REAL_SS = shutil.which("ss", path="/usr/bin:/bin")
BROKEN_SS = '#!/bin/bash\necho "ss $*" >>"$STUB_LOG"\nexit 1\n'  # an ss that cannot answer: bind-test fallback


def _port_probe(env: Env, probe: str) -> None:
    """probe 'ss': the real ss decides; 'bind': ss fails and the installer falls back to a bind test."""
    if probe == "ss" and REAL_SS is None:
        pytest.skip("no ss in /usr/bin or /bin")
    if probe == "bind":
        env.add_stub("ss", BROKEN_SS)


def _listener(port: int) -> socket.socket:
    """A real listening socket on 127.0.0.1:port, set up like any asyncio server (SO_REUSEADDR)."""
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("127.0.0.1", port))
    s.listen()
    return s


def _leave_time_wait(port: int) -> None:
    """Leave only a TIME-WAIT socket on 127.0.0.1:port, as a portal that served a request and stopped does."""
    with _listener(port) as srv, socket.create_connection(("127.0.0.1", port), timeout=5) as cli:
        conn, _ = srv.accept()
        conn.close()  # the server side closes first, so it is the side left in TIME-WAIT
        assert cli.recv(1) == b""
    deadline = time.monotonic() + 5
    while REAL_SS and time.monotonic() < deadline:
        out = subprocess.run([REAL_SS, "-Htan", "state", "time-wait", f"sport = :{port}"], capture_output=True,
                             text=True, timeout=10).stdout
        if out.strip():
            break
        time.sleep(0.05)
    # the old preflight's test (a plain bind) fails on this port although nothing listens there
    with socket.socket() as s, pytest.raises(OSError):
        s.bind(("127.0.0.1", port))
    if REAL_SS:
        out = subprocess.run([REAL_SS, "-Htan", f"sport = :{port}"], capture_output=True, text=True, timeout=10).stdout
        assert "TIME-WAIT" in out and "LISTEN" not in out, out


@pytest.mark.parametrize("probe", ["ss", "bind"])
def test_preflight_fails_when_port_taken(env: Env, tmp_path: Path, probe: str):
    _port_probe(env, probe)
    src = make_source(tmp_path / "src")
    with _listener(env.port):
        r = env.install(src, "--check")
    assert r.returncode != 0
    assert f"{env.port} is already in use by another program" in r.stderr
    if probe == "ss":
        assert f"listening on 127.0.0.1:{env.port}" in r.stderr
    else:
        assert f"ss -Hltn sport = :{env.port}" in env.calls()


@pytest.mark.parametrize("probe", ["ss", "bind"])
def test_reinstall_after_uninstall_with_a_time_wait_port(env: Env, tmp_path: Path, probe: str):
    """VM evidence 20-22: after uninstall only a TIME-WAIT socket is left on the port; that port is free."""
    _port_probe(env, probe)
    src = make_source(tmp_path / "src")
    assert env.install(src, "--mode", "mock", "--no-link").returncode == 0
    key = (env.root / "operator.key").read_text()
    r = env.run("--uninstall")
    assert r.returncode == 0, r.stderr
    assert "lingering stays enabled" in r.stderr
    _leave_time_wait(env.port)
    r = env.install(src, "--no-link")
    assert r.returncode == 0, r.stderr
    assert f"ok    port           {env.port} free" in r.stderr
    assert (env.prefix / "current" / "RELEASE.json").is_file() and (env.root / "operator.key").read_text() == key


def test_port_preflight_knows_the_running_service(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    assert env.install(src, "--mode", "mock", "--no-link").returncode == 0
    with _listener(env.port):
        # the installed service is still stopping on its own port: that listener is ours
        (env.state / "active").unlink()
        (env.state / "state").write_text("deactivating\n")
        r = env.run("--check")
        assert r.returncode == 0, r.stderr
        assert f"{env.port} in use by the running openyam-portal service" in r.stderr
        # once it is stopped, whatever listens there is another program
        (env.state / "state").unlink()
        r = env.run("--check")
        assert r.returncode != 0 and f"{env.port} is already in use by another program" in r.stderr
    # the running service is set to env.port: it does not make another port ours
    (env.state / "active").touch()
    other = free_port()
    with _listener(other):
        r = env.run("--check", "--port", str(other))
    assert r.returncode != 0 and f"{other} is already in use by another program" in r.stderr


def test_system_scope_needs_passwordless_sudo(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    r = env.install(src, "--system", "--dry-run")
    assert r.returncode != 0
    assert "passwordless sudo" in r.stderr


def test_preview_requires_simulation_and_drops_key(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    r = env.install(src, "--dry-run", "--mode", "mujoco", "--preview")
    assert r.returncode == 0, r.stderr
    assert "--mode mujoco --preview" in r.stderr and "--token-file" not in r.stderr
    assert "portal,twin" in r.stderr


# ---------------------------------------------------------------------------------------------
# full install flow against stubs
# ---------------------------------------------------------------------------------------------

def test_install_update_preserves_data_and_rolls_back(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    r = env.install(src, "--host", "10.20.0.5")
    assert r.returncode == 0, r.stderr

    cur = env.prefix / "current"
    assert cur.is_symlink() and (cur / "RELEASE.json").is_file()
    rel = json.loads((cur / "RELEASE.json").read_text())
    assert rel["source_kind"] == "local" and rel["mode"] == "anvil"
    # copy left out VCS data, environments, media and caches; venv was created by the stub
    assert not (cur / "renders").exists() and not (cur / ".git").exists()
    assert not (cur / "openyam_bench" / "__pycache__" / "x.pyc").exists()
    assert (cur / ".venv" / "bin" / "python").exists()

    unit = (env.units / "openyam-portal.service").read_text()
    assert f"ExecStart={env.prefix}/current/.venv/bin/python -m openyam_bench.portal --mode anvil" in unit
    assert f"--host 127.0.0.1 --port {env.port} --root {env.root} --token-file {env.root}/operator.key" in unit
    assert "Restart=always" in unit and "WantedBy=default.target" in unit and "NoNewPrivileges=yes" in unit
    health = (env.units / "openyam-portal-health.service").read_text()
    assert f"http://127.0.0.1:{env.port}/healthz" in health and "systemctl --user restart" in health
    assert "OnUnitActiveSec=1min" in (env.units / "openyam-portal-health.timer").read_text()

    key_file = env.root / "operator.key"
    key = key_file.read_text().strip()
    assert len(key) >= 32 and stat.S_IMODE(key_file.stat().st_mode) == 0o600
    assert stat.S_IMODE(env.conf.stat().st_mode) == 0o600
    assert "OPENYAM_ROBOT_HOST=10.20.0.5" in env.conf.read_text()
    # one link on stdout, key nowhere else
    assert r.stdout.count(f"http://127.0.0.1:{env.port}/#key={key}") == 1
    assert key not in r.stderr
    log = (env.home / ".local/state/openyam-portal/install.log").read_text()
    assert key not in log and key not in unit and key not in env.conf.read_text()
    # doctor ran read-only-on-robot with the explicit host and saved bench.json
    assert "doctor host=10.20.0.5 fix=True scan=False" in env.calls()
    assert json.loads((env.root / "bench.json").read_text()) == {"host": "10.20.0.5"}
    assert f"loginctl enable-linger --no-ask-password {env.user}" in env.calls()
    assert "systemctl --user --no-ask-password enable --now openyam-portal-health.timer" in env.calls()
    assert (env.home / ".local/bin/openyam-portal").resolve() == (cur / "portal/ops/openyam-portal").resolve()
    first = cur.resolve()

    # recordings survive updates; settings are remembered (no flags needed)
    (env.root / "datasets" / "rec1").mkdir(parents=True)
    (env.root / "datasets" / "rec1" / "frames.bin").write_bytes(b"x" * 10)
    r = env.run("--health-timeout", "5")
    assert r.returncode == 0, r.stderr
    second = cur.resolve()
    assert second != first and (env.prefix / "previous").resolve() == first
    # the update re-read bench.json instead of re-applying the install-time --host
    assert env.calls().count("doctor host=None fix=False scan=False") == 1
    assert key_file.read_text().strip() == key
    assert (env.root / "datasets" / "rec1" / "frames.bin").read_bytes() == b"x" * 10

    # a release that fails /healthz is rolled back automatically
    (src / "BROKEN").write_text("x")
    r = env.run("--health-timeout", "5")
    assert r.returncode != 0
    assert "rolled back" in r.stderr
    assert cur.resolve() == second and (env.prefix / "previous").resolve() == first
    assert len([p for p in (env.prefix / "releases").iterdir() if not p.name.startswith(".")]) == 2
    (src / "BROKEN").unlink()

    # explicit rollback swaps current and previous
    r = env.run("--rollback", "--health-timeout", "5")
    assert r.returncode == 0, r.stderr
    assert cur.resolve() == first and (env.prefix / "previous").resolve() == second

    # pruning keeps --keep releases
    for _ in range(3):
        assert env.run("--health-timeout", "5", "--no-link").returncode == 0
    releases = [p for p in (env.prefix / "releases").iterdir() if not p.name.startswith(".")]
    assert len(releases) == 3

    # uninstall removes code and units, keeps data and config
    r = env.run("--uninstall")
    assert r.returncode == 0, r.stderr
    assert not env.prefix.exists() and not (env.units / "openyam-portal.service").exists()
    assert key_file.read_text().strip() == key and (env.root / "datasets/rec1/frames.bin").exists()
    assert env.conf.exists()


def test_failed_build_leaves_running_release_alone(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    assert env.install(src).returncode == 0
    before = (env.prefix / "current").resolve()
    (src / "openyam_bench" / "portal" / "__main__.py").write_text("raise SystemExit(1)\n")
    r = env.run("--health-timeout", "5")
    assert r.returncode != 0 and "cannot start the portal" in r.stderr
    assert (env.prefix / "current").resolve() == before
    assert sorted(p.name for p in (env.prefix / "releases").iterdir()) == [before.name]


def test_missing_extras_are_skipped_with_warning(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src", extras="")
    r = env.install(src, "--mode", "mock")
    assert r.returncode == 0, r.stderr
    assert "no [portal] extra" in r.stderr
    pip = [c for c in env.calls().splitlines() if c.startswith("uv pip install")]
    assert pip and pip[0].endswith(str((env.prefix / "current").resolve()))
    assert "doctor host" not in env.calls()  # simulation never runs the hardware doctor


class _Portal(http.server.BaseHTTPRequestHandler):
    state: dict = {}
    seen: list = []

    def log_message(self, *a):  # quiet
        pass

    def do_POST(self):
        body = self.rfile.read(int(self.headers.get("Content-Length", 0)))
        _Portal.seen.append(("POST", self.path, self.headers.get("Content-Type"), self.headers.get("Origin"), body))
        self.send_response(200)
        self.send_header("Set-Cookie", "portal=s3ss; HttpOnly; SameSite=Strict; Path=/")
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(b"{}")

    def do_GET(self):
        _Portal.seen.append(("GET", self.path, self.headers.get("Cookie")))
        data = json.dumps(_Portal.state).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(data)


def test_update_refuses_while_armed_or_recording(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    assert env.install(src).returncode == 0
    before = (env.prefix / "current").resolve()
    key = (env.root / "operator.key").read_text().strip()
    srv = http.server.ThreadingHTTPServer(("127.0.0.1", env.port), _Portal)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        _Portal.state = {"armed": True, "busy": False, "session": {"status": "recording"}, "jane": {"job": None}}
        r = env.run("--health-timeout", "5")
        assert r.returncode != 0 and "busy" in r.stderr and "arms are armed" in r.stderr
        assert "recording session is recording" in r.stderr
        assert (env.prefix / "current").resolve() == before
        login = [s for s in _Portal.seen if s[0] == "POST"][0]
        assert login[1] == "/api/login" and login[2] == "application/json"
        assert login[3] == f"http://127.0.0.1:{env.port}" and json.loads(login[4]) == {"key": key}
        assert [s for s in _Portal.seen if s[0] == "GET"][0][2] == "portal=s3ss"
        assert key not in r.stderr

        r = env.run("--health-timeout", "5", "--force", "--no-link")
        assert r.returncode == 0, r.stderr
        assert (env.prefix / "current").resolve() != before

        _Portal.state = {"armed": False, "busy": False, "session": None, "jane": {"job": None}}
        r = env.run("--health-timeout", "5", "--no-link")
        assert r.returncode == 0 and "is idle" in r.stderr
    finally:
        srv.shutdown()
        srv.server_close()


# ---------------------------------------------------------------------------------------------
# transactional update and rollback (VM evidence 13-16)
# ---------------------------------------------------------------------------------------------

def _settings(env: Env) -> dict[str, str]:
    """portal.env and the three unit files, as text."""
    out = {"portal.env": env.conf.read_text()}
    out.update({p.name: p.read_text() for p in sorted(env.units.glob("openyam-portal*")) if p.is_file()})
    return out


def _running(env: Env) -> tuple[str, str]:
    """(release dir, port) the stub service runs: set at its last start, from the units loaded at daemon-reload."""
    return ((env.state / "run_release").read_text().strip(), (env.state / "run_port").read_text().strip())


def _releases(env: Env) -> list[str]:
    return sorted(p.name for p in (env.prefix / "releases").iterdir())


def test_failed_update_with_new_port_rolls_back_port_source_and_units(env: Env, tmp_path: Path):
    good = make_source(tmp_path / "good")
    broken = make_source(tmp_path / "broken", broken=True)
    r = env.install(good, "--host", "10.20.0.5", "--no-link")
    assert r.returncode == 0, r.stderr
    first = (env.prefix / "current").resolve()
    before = _settings(env)
    assert len(before) == 4
    bench = (env.root / "bench.json").read_text()
    new_port = free_port()

    r = env.run("--source", str(broken), "--port", str(new_port), "--host", "10.20.0.6", "--health-timeout", "5",
                "--no-link")
    assert r.returncode != 0
    assert f"rolled back to {first.name} with its settings; healthy again at http://127.0.0.1:{env.port}/healthz" in r.stderr
    # portal.env (port, source, robot host and every other flag) and all three units are back byte for byte
    assert _settings(env) == before
    conf = env.conf.read_text()
    assert f"OPENYAM_PORT={env.port}\n" in conf and f"OPENYAM_SOURCE={good}\n" in conf
    assert "OPENYAM_ROBOT_HOST=10.20.0.5\n" in conf and str(new_port) not in "".join(before.values())
    # so is the bench.json the doctor had rewritten for 10.20.0.6
    assert (env.root / "bench.json").read_text() == bench
    # the old release is current again (it had no previous); the failed release is gone
    assert (env.prefix / "current").resolve() == first and not (env.prefix / "previous").exists()
    assert _releases(env) == [first.name]
    # systemd reloaded the restored units, then restarted: the old release runs on its old port
    assert (env.state / "loaded" / "openyam-portal.service").read_text() == before["openyam-portal.service"]
    assert (env.state / "loaded" / "openyam-portal-health.service").read_text() == before["openyam-portal-health.service"]
    assert _running(env) == (str(first), str(env.port))
    assert (env.state / "timer_active").exists() and (env.state / "enabled.openyam-portal.service").exists()
    health = [c for c in env.calls().splitlines() if c.startswith("curl ") and c.endswith("/healthz")]
    assert health[-1].endswith(f" http://127.0.0.1:{env.port}/healthz")
    # nothing of the failed attempt is left; the ops CLI reaches the portal where it runs
    assert not list((env.home / ".local/state/openyam-portal").glob(".txn.*"))
    r = _cli(env, "health")
    assert r.returncode == 0, r.stdout + r.stderr


@pytest.mark.parametrize("fail", ["daemon-reload", "enable --now openyam-portal-health.timer"])
def test_an_error_half_way_through_an_update_puts_everything_back(env: Env, tmp_path: Path, fail: str):
    """Not only a failed /healthz: any error after the first change (here before and after the restart) undoes it."""
    src = make_source(tmp_path / "src")
    assert env.install(src, "--mode", "mock", "--no-link").returncode == 0
    first, before = (env.prefix / "current").resolve(), _settings(env)
    (env.state / "fail_once").write_text(fail)
    r = env.run("--port", str(free_port()), "--health-timeout", "5", "--no-link")
    assert r.returncode != 0 and "putting back what this run changed" in r.stderr, r.stderr
    assert not (env.state / "fail_once").exists()
    assert _settings(env) == before and (env.prefix / "current").resolve() == first
    assert _releases(env) == [first.name] and not (env.prefix / "previous").exists()
    assert (env.state / "loaded" / "openyam-portal.service").read_text() == before["openyam-portal.service"]
    assert _running(env) == (str(first), str(env.port))
    assert (env.state / "active").exists() and (env.state / "timer_active").exists()
    assert not list((env.home / ".local/state/openyam-portal").glob(".txn.*"))


def test_plain_update_after_a_failed_update_uses_the_last_good_source(env: Env, tmp_path: Path):
    good = make_source(tmp_path / "good")
    broken = make_source(tmp_path / "broken", broken=True)
    assert env.install(good, "--mode", "mock", "--no-link").returncode == 0
    r = env.run("--source", str(broken), "--health-timeout", "5", "--no-link")
    assert r.returncode != 0 and "rolled back" in r.stderr
    assert f"OPENYAM_SOURCE={good}\n" in env.conf.read_text()
    r = _cli(env, "update", "--health-timeout", "5", "--no-link")  # what an operator runs next
    assert r.returncode == 0, r.stderr
    assert f"copying checkout {good}" in r.stderr and str(broken) not in r.stderr
    assert json.loads((env.prefix / "current" / "RELEASE.json").read_text())["source"] == str(good)


def test_failed_update_of_a_stopped_portal_leaves_it_stopped(env: Env, tmp_path: Path):
    good = make_source(tmp_path / "good")
    broken = make_source(tmp_path / "broken", broken=True)
    assert env.install(good, "--mode", "mock", "--no-link").returncode == 0
    first = (env.prefix / "current").resolve()
    before = _settings(env)
    assert _cli(env, "stop").returncode == 0
    r = env.run("--source", str(broken), "--port", str(free_port()), "--health-timeout", "5", "--no-link")
    assert r.returncode != 0 and "left stopped, as before" in r.stderr
    assert not (env.state / "active").exists()
    assert _settings(env) == before and (env.prefix / "current").resolve() == first and _releases(env) == [first.name]
    assert (env.state / "timer_active").exists()  # the timer runs as before; it leaves a stopped portal alone


def test_update_to_another_port_asks_the_running_portal_first(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    assert env.install(src, "--host", "10.20.0.5", "--no-link").returncode == 0
    before, bench = _settings(env), (env.root / "bench.json").read_text()
    srv = http.server.ThreadingHTTPServer(("127.0.0.1", env.port), _Portal)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        _Portal.state = {"armed": True, "busy": False, "session": None, "jane": {"job": None}}
        _Portal.seen = []
        r = env.run("--port", str(free_port()), "--host", "10.20.0.6", "--health-timeout", "5")
    finally:
        srv.shutdown()
        srv.server_close()
    assert r.returncode != 0 and "arms are armed" in r.stderr
    assert [s[1] for s in _Portal.seen] == ["/api/login", "/api/state"]  # asked where it runs, not the new port
    # a refused update changes nothing, not even the bench.json the doctor wrote for the new host
    assert _settings(env) == before and (env.root / "bench.json").read_text() == bench
    assert len(_releases(env)) == 1


def test_rollback_restores_the_settings_of_that_release(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    assert env.install(src, "--mode", "mock", "--no-link").returncode == 0
    cur, prev = env.prefix / "current", env.prefix / "previous"
    first, first_settings = cur.resolve(), _settings(env)
    p2 = free_port()
    assert env.run("--port", str(p2), "--health-timeout", "5", "--no-link").returncode == 0
    second, second_settings = cur.resolve(), _settings(env)
    assert f"OPENYAM_PORT={p2}\n" in second_settings["portal.env"] and _running(env) == (str(second), str(p2))
    # every release keeps the settings it was installed with, owner-only
    saved = first / ".openyam-install"
    assert (saved / "portal.env").read_text() == first_settings["portal.env"]
    assert {p.name: p.read_text() for p in (saved / "units").iterdir()} == {
        k: v for k, v in first_settings.items() if k != "portal.env"}
    assert stat.S_IMODE(saved.stat().st_mode) == 0o700 and stat.S_IMODE((saved / "portal.env").stat().st_mode) == 0o600

    key = (env.root / "operator.key").read_text().strip()
    r = _cli(env, "rollback", "--health-timeout", "5")
    assert r.returncode == 0, r.stderr
    assert cur.resolve() == first and prev.resolve() == second
    assert _settings(env) == first_settings and _running(env) == (str(first), str(env.port))
    assert r.stdout.strip() == f"Open the portal on this machine (private link, it carries the operator key):\n  " \
                               f"http://127.0.0.1:{env.port}/#key={key}"
    assert (env.state / "timer_active").exists()
    # and forward again, to the second release's port
    r = _cli(env, "rollback", "--health-timeout", "5")
    assert r.returncode == 0, r.stderr
    assert cur.resolve() == second and _settings(env) == second_settings and _running(env) == (str(second), str(p2))


def test_rollback_to_an_unhealthy_release_goes_back(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    assert env.install(src, "--mode", "mock", "--no-link").returncode == 0
    cur, prev = env.prefix / "current", env.prefix / "previous"
    first = cur.resolve()
    p2 = free_port()
    assert env.run("--port", str(p2), "--health-timeout", "5", "--no-link").returncode == 0
    second, second_settings = cur.resolve(), _settings(env)
    (first / "BROKEN").write_text("x")
    r = env.run("--rollback", "--health-timeout", "5")
    assert r.returncode != 0 and f"still on {second.name} with its settings" in r.stderr
    assert cur.resolve() == second and prev.resolve() == first
    assert _settings(env) == second_settings and _running(env) == (str(second), str(p2))
    assert (env.state / "timer_active").exists() and _releases(env) == sorted([first.name, second.name])


def test_scope_or_prefix_change_needs_uninstall_first(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    assert env.install(src, "--mode", "mock", "--no-link").returncode == 0
    before = _settings(env)
    r = env.run("--system", "--check")
    assert r.returncode != 0 and "installed as a user unit, not a system unit" in r.stderr
    assert "run --uninstall first" in r.stderr
    r = env.run("--prefix", str(env.home / "elsewhere"), "--health-timeout", "5")
    assert r.returncode != 0 and f"installed under {env.prefix}" in r.stderr and "nothing was changed" in r.stderr
    for action in ("--rollback", "--uninstall"):
        r = env.run(action, "--system")
        assert r.returncode != 0 and "installed as a user unit" in r.stderr, r.stderr
    assert _settings(env) == before and (env.prefix / "current").is_symlink()
    assert not (env.home / "elsewhere").exists()


# ---------------------------------------------------------------------------------------------
# archive and GitHub sources
# ---------------------------------------------------------------------------------------------

def _build(src: Path, out: Path, *args: str, env: Env, worktree: bool = True, **extra: str) -> subprocess.CompletedProcess:
    mode = ["--worktree"] if worktree else []
    return subprocess.run(["bash", str(src / "portal/ops/build-archive.sh"), "--src", str(src), "--out", str(out),
                           "--python", REAL_PY, *mode, *args], env=env.env(PATH="/usr/bin:/bin", **extra),
                          capture_output=True, text=True, timeout=300, stdin=subprocess.DEVNULL, check=False)


def test_build_archive_and_install_from_it(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    out = tmp_path / "bundle"
    r = _build(src, out, "--base-url", "https://downloads.example.org/bench", env=env)
    assert r.returncode == 0, r.stderr
    archive = out / "bench.tar.gz"
    digest = hashlib.sha256(archive.read_bytes()).hexdigest()
    assert (out / "bench.tar.gz.sha256").read_text().split()[0] == digest
    names = tarfile.open(archive).getnames()
    assert all(n == "openyam-bench" or n.startswith("openyam-bench/") for n in names)
    assert not any("/renders" in n or "/.git/" in n or n.endswith("/.git") or "/.venv" in n or n.endswith(".pyc")
                   for n in names)
    stamped = (out / "install.sh").read_text()
    assert ('OPENYAM_DEFAULT_ARCHIVE_URL="${OPENYAM_ARCHIVE_URL:-https://downloads.example.org/bench/'
            'bench.tar.gz}"') in stamped
    # reproducible for the same tree
    r2 = _build(src, tmp_path / "bundle2", env=env)
    assert r2.returncode == 0
    assert hashlib.sha256((tmp_path / "bundle2" / "bench.tar.gz").read_bytes()).hexdigest() == digest

    # served copy run outside any checkout defaults to its stamped archive (dry run)
    served = tmp_path / "served-install.sh"
    shutil.copy(out / "install.sh", served)
    r = env.run("--dry-run", "--python", REAL_PY, "--port", str(env.port), script=served)
    assert "downloads.example.org/bench/bench.tar.gz" in r.stderr

    # install from the local archive file, checksum taken from the .sha256 next to it
    r = env.run("--archive", str(archive), "--python", REAL_PY, "--port", str(env.port), "--health-timeout", "5",
                "--mode", "mock", script=served)
    assert r.returncode == 0, r.stderr
    assert "checksum verified" in r.stderr
    rel = json.loads((env.prefix / "current" / "RELEASE.json").read_text())
    assert rel["source_kind"] == "archive" and rel["sha256"] == digest
    assert (env.prefix / "current" / "openyam_bench" / "portal" / "__main__.py").is_file()

    # a wrong checksum is refused and nothing switches
    before = (env.prefix / "current").resolve()
    r = env.run("--sha256", "0" * 64, "--health-timeout", "5")
    assert r.returncode != 0 and "checksum mismatch" in r.stderr
    assert (env.prefix / "current").resolve() == before


def test_served_one_liner_prefers_its_archive_over_saved_source(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    assert env.install(src, "--no-link").returncode == 0  # saved config: local source
    out = tmp_path / "bundle"
    assert _build(src, out, "--base-url", "https://mirror.example.org/oy", env=env).returncode == 0
    r = subprocess.run(["bash", "-c", f"cat {out / 'install.sh'} | bash -s -- --dry-run"], env=env.env(),
                       capture_output=True, text=True, timeout=120)
    assert "fetch archive https://mirror.example.org/oy/bench.tar.gz" in r.stderr
    # the installed copy (openyam-portal update) keeps using the saved source
    r = env.run("--dry-run", script=env.prefix / "current" / "portal" / "install.sh")
    assert r.returncode == 0, r.stderr
    assert f"copy checkout {src}" in r.stderr


def test_archive_with_path_traversal_is_refused(env: Env, tmp_path: Path):
    bad = tmp_path / "bad.tar.gz"
    with tarfile.open(bad, "w:gz") as tf:
        data = tmp_path / "p"
        data.write_text("[project]\n")
        tf.add(data, arcname="openyam-bench/pyproject.toml")
        tf.add(data, arcname="openyam-bench/../../evil")
    r = env.run("--archive", str(bad), "--python", REAL_PY, "--port", str(env.port), "--health-timeout", "5",
                "--mode", "mock")
    assert r.returncode != 0 and "unsafe archive member" in r.stderr
    assert not (tmp_path / "evil").exists()
    assert not (env.prefix / "current").exists()
    assert [p for p in (env.prefix / "releases").iterdir()] == []


def test_piped_one_liner_reads_whole_script(env: Env, tmp_path: Path):
    """`curl ... | bash -s -- ARGS`: stdin is the script itself; with no source anywhere it installs the latest
    GitHub Release's archive."""
    cmd = f"cat {INSTALL} | bash -s -- --dry-run --python {REAL_PY} --port {env.port} --mode mock"
    r = subprocess.run(["bash", "-c", cmd], env=env.env(), capture_output=True, text=True, timeout=120)
    # (the stub curl reaches nothing, so the preflight reports the release unreachable; the plan is still printed)
    assert ("fetch archive https://github.com/couplet-physical-ai/openyam-bench/releases/latest/download/bench.tar.gz"
            in r.stderr)
    assert "keep the newest 3 releases" in r.stderr and env.files() == set()


def test_release_flag_picks_that_release(env: Env, tmp_path: Path):
    cmd = f"cat {INSTALL} | bash -s -- --dry-run --python {REAL_PY} --port {env.port} --mode mock --release v1.2.3"
    r = subprocess.run(["bash", "-c", cmd], env=env.env(), capture_output=True, text=True, timeout=120)
    assert "https://github.com/couplet-physical-ai/openyam-bench/releases/download/v1.2.3/bench.tar.gz" in r.stderr
    bad = subprocess.run(["bash", "-c", f"cat {INSTALL} | bash -s -- --dry-run --release 'v1;x'"], env=env.env(),
                         capture_output=True, text=True, timeout=120)
    assert bad.returncode != 0 and "--release expects a tag name" in bad.stderr


def test_github_source_uses_gh_tarball(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    tarball = tmp_path / "gh.tar.gz"
    with tarfile.open(tarball, "w:gz") as tf:
        tf.add(src, arcname="example-org-openyam-bench-0123456")
    piped = tmp_path / "piped-install.sh"  # as if fetched with gh api ... | bash (not inside a checkout)
    shutil.copy(INSTALL, piped)
    r = env.run("--github", "--python", REAL_PY, "--port", str(env.port), "--health-timeout", "5", "--mode", "mock",
                script=piped, STUB_TARBALL=str(tarball))
    assert r.returncode == 0, r.stderr
    calls = env.calls()
    assert "gh api repos/couplet-physical-ai/openyam-bench/commits/main --jq .sha" in calls
    assert "gh api repos/couplet-physical-ai/openyam-bench/tarball/0123456789abcdef0123456789abcdef01234567" in calls
    rel = json.loads((env.prefix / "current" / "RELEASE.json").read_text())
    assert rel["source_kind"] == "github" and rel["revision"] == "0123456789ab" and rel["ref"] == "main"
    assert not (env.prefix / "current" / "renders").exists()  # media left out of the release


# ---------------------------------------------------------------------------------------------
# ops CLI
# ---------------------------------------------------------------------------------------------

def test_ops_cli_status_link_and_health(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    assert env.install(src, "--no-link").returncode == 0
    cli = env.home / ".local/bin/openyam-portal"
    key = (env.root / "operator.key").read_text().strip()
    r = subprocess.run([str(cli), "link"], env=env.env(), capture_output=True, text=True, timeout=30)
    assert r.returncode == 0 and r.stdout.strip() == f"http://127.0.0.1:{env.port}/#key={key}"
    r = subprocess.run([str(cli), "status"], env=env.env(), capture_output=True, text=True, timeout=30)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "health    ok" in r.stdout and "linger    yes" in r.stdout and key not in r.stdout
    r = subprocess.run([str(cli), "health"], env=env.env(), capture_output=True, text=True, timeout=30)
    assert r.returncode == 0
    r = subprocess.run([str(cli), "doctor"], env=env.env(), capture_output=True, text=True, timeout=60)
    assert r.returncode == 0 and json.loads(r.stdout)["port"] == 9090


# ---------------------------------------------------------------------------------------------
# root refusal (real on a root CI runner, through the id stub elsewhere)
# ---------------------------------------------------------------------------------------------

def test_installer_refuses_root(tmp_path: Path):
    env = Env(tmp_path, as_root=True)
    src = make_source(tmp_path / "src")
    r = env.install(src, "--check")
    assert r.returncode != 0 and "not root" in r.stderr
    r = env.install(src, "--host", "10.20.0.5")
    assert r.returncode != 0 and "nothing was changed" in r.stderr
    assert not env.prefix.exists() and not env.units.exists() and not env.root.exists()
    assert not [c for c in env.calls().splitlines() if c.startswith(("uv ", "doctor"))]


# ---------------------------------------------------------------------------------------------
# Jane gateway key: user-owned secrets.env loaded by systemd, never in units, settings, logs or output
# ---------------------------------------------------------------------------------------------

JANE_KEY = "sk-test-not-a-real-key-for-tests"


def _cli(env: Env, *args: str, stdin: str | None = None) -> subprocess.CompletedProcess:
    return subprocess.run([str(env.home / ".local/bin/openyam-portal"), *args], env=env.env(), capture_output=True,
                          text=True, timeout=60, input=stdin if stdin is not None else "", check=False)


def test_jane_key_secrets_file(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    secrets = env.home / ".config/openyam-portal/secrets.env"
    r = env.install(src, "--no-link")
    assert r.returncode == 0, r.stderr
    unit = (env.units / "openyam-portal.service").read_text()
    assert f"EnvironmentFile=-{secrets}\n" in unit
    assert "fast layer only" in r.stderr and not secrets.exists()

    # set through the ops CLI from stdin: 0600, value never echoed; other lines survive set and clear
    secrets.parent.mkdir(parents=True, exist_ok=True)
    secrets.write_text("JANE_LLM_BASE_URL=https://llm.example.com/v1\n")
    secrets.chmod(0o600)
    r = _cli(env, "jane-key", "set", stdin=JANE_KEY + "\n")
    assert r.returncode == 0, r.stderr
    assert JANE_KEY not in r.stdout + r.stderr
    assert stat.S_IMODE(secrets.stat().st_mode) == 0o600
    lines = secrets.read_text().splitlines()
    assert f"JANE_LLM_API_KEY={JANE_KEY}" in lines and lines[0].startswith("JANE_LLM_BASE_URL=")
    r = _cli(env, "jane-key", "status")
    assert r.returncode == 0 and "set in" in r.stdout and JANE_KEY not in r.stdout
    r = _cli(env, "status")
    assert "jane-key  set" in r.stdout and JANE_KEY not in r.stdout + r.stderr
    assert _cli(env, "jane-key", "set", stdin="has space\n").returncode != 0

    # an update sees the key, tightens loose permissions, and the key appears nowhere else
    secrets.chmod(0o644)
    r = env.run("--dry-run", "--health-timeout", "5")
    assert r.returncode == 0, r.stderr
    assert "readable by others" in r.stderr and f"chmod 0600 {secrets}" in r.stderr
    assert stat.S_IMODE(secrets.stat().st_mode) == 0o644  # dry run changed nothing
    r = env.run("--health-timeout", "5", "--no-link")
    assert r.returncode == 0, r.stderr
    assert "JANE_LLM_API_KEY set in" in r.stderr
    assert stat.S_IMODE(secrets.stat().st_mode) == 0o600
    log = (env.home / ".local/state/openyam-portal/install.log").read_text()
    places = [r.stdout, r.stderr, log, env.conf.read_text(), env.calls()]
    places += [p.read_text() for p in env.units.iterdir() if p.is_file()]
    places += [p.read_text() for p in (env.prefix / "current").glob("*.json")]
    assert not [p for p in places if JANE_KEY in p]

    # a preview has no operator key: say that the key is reachable through it
    r = env.run("--dry-run", "--mode", "mock", "--preview")
    assert r.returncode == 0, r.stderr
    assert "anyone who reaches it" in r.stderr and f"EnvironmentFile=-{secrets}" in r.stderr

    # a symlinked secrets file is refused (installer and CLI)
    real = tmp_path / "elsewhere.env"
    real.write_text(secrets.read_text())
    secrets.unlink()
    secrets.symlink_to(real)
    r = env.run("--check")
    assert r.returncode != 0 and "is a symlink" in r.stderr
    assert _cli(env, "jane-key", "set", stdin=JANE_KEY + "\n").returncode != 0
    assert real.read_text().count(JANE_KEY) == 1
    secrets.unlink()
    secrets.write_text(real.read_text())
    secrets.chmod(0o600)

    r = _cli(env, "jane-key", "clear")
    assert r.returncode == 0, r.stderr
    assert JANE_KEY not in secrets.read_text() and "JANE_LLM_BASE_URL=" in secrets.read_text()

    # uninstall keeps the secrets file with the rest of the configuration
    assert env.run("--uninstall").returncode == 0
    assert secrets.exists()


@pytest.mark.skipif(not IS_ROOT, reason="needs root to give the file another owner")
def test_foreign_secrets_file_is_refused(env: Env, tmp_path: Path):
    src = make_source(tmp_path / "src")
    secrets = env.home / ".config/openyam-portal/secrets.env"
    secrets.parent.mkdir(parents=True)
    secrets.write_text(f"JANE_LLM_API_KEY={JANE_KEY}\n")
    secrets.chmod(0o600)
    os.chown(secrets, 65534, 65534)
    r = env.install(src, "--check")
    assert r.returncode != 0 and "is not owned by" in r.stderr and JANE_KEY not in r.stderr


# ---------------------------------------------------------------------------------------------
# archive contents: --slim, credentials and logs, Jane's pinned assets, same rules for --worktree and git
# ---------------------------------------------------------------------------------------------

def _sha(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


JANE_FILES = {
    "seed-library/library/__init__.py": b"",
    "seed-library/library/jane_lib.abi3.so": b"\x7fELF large pinned library",
    "seed-library/models/resnet18.safetensors": b"large pinned weights",
    "seed-harness/settings.json": b'{"escalation": {}}\n',
    "notes/AGENT.md": b"notes\n",
    "ext/linux-aarch64/jane_lib.abi3.so": b"\x7fELF aarch64 build",
    "ext/linux-aarch64/build.json": b"{}\n",
}
JANE_LARGE = ("seed-library/library/jane_lib.abi3.so", "seed-library/models/resnet18.safetensors",
              "ext/linux-aarch64/jane_lib.abi3.so")


def make_bench_source(path: Path) -> Path:
    """make_source plus the rest of a checkout: docs, media, scenes, credentials, logs and Jane's pinned assets."""
    make_source(path)
    files = {
        "README.md": "readme", "CONTRACT.md": "contract", "docs/quickstart.md": "quickstart", "docs/api.md": "api",
        "specs/openyam.yaml": "specs: {}\n", "specs/research/notes.md": "notes",
        "assets/openyam/urdf/openyam.urdf": "<robot/>", "assets/openyam/urdf/openyam_bimanual.urdf": "<robot/>",
        "assets/openyam/urdf/openyam_follower_l.urdf": "<robot/>", "assets/openyam/usd/arm.usda": "#usda",
        "assets/openyam/mjcf/openyam.xml": '<mujoco><asset><mesh file="visual/link0.obj"/></asset></mujoco>',
        "assets/openyam/meshes/visual/link0.obj": "v 0 0 0", "assets/openyam/meshes/collision/link0_c0.obj": "v 0 0 0",
        "assets/kit/usd/kit.usda": "#usda", "scenes/bench/bench.usda": "#usda", "sim/run.py": "",
        "orb/anvil-openyam/meshes/openyam/LICENSE": "MIT (i2rt) + CERN-OHL-S-2.0", "orb/anvil-openyam/arm.orb": "orb",
        "tools/portal_jane_bundle.py": "", "tools/praxis/make_clips.py": "", "tests/test_x.py": "",
        "portal/acceptance/acc_api.py": "",
        "openyam_bench/models/mujoco/bench_scene.xml": "<mujoco/>", "openyam_bench/portal/web/index.html": "<html>",
        # credentials and logs: never shipped
        ".env": "JANE_LLM_API_KEY=x", "openyam_bench/portal/operator.key": "k", "docs/id_ed25519": "k",
        "specs/.netrc": "machine x", ".pgpass": "*:*:*:*:pw", "logs/run.txt": "log", "openyam_bench/debug.log": "log",
        "portal/ops/secrets.env": "K=v", "openyam_bench/creds/aws-credentials.json": "{}",
    }
    for rel, text in files.items():
        (path / rel).parent.mkdir(parents=True, exist_ok=True)
        (path / rel).write_text(text)
    jane = path / "portal-assets/jane"
    for rel, data in JANE_FILES.items():
        (jane / rel).parent.mkdir(parents=True, exist_ok=True)
        (jane / rel).write_bytes(data)
    pins = {k: _sha(v) for k, v in JANE_FILES.items()}
    manifest = {
        "format": "openyam-jane-assets/1",
        "champion": {"files_sha": "00000000", "files": {k.split("/", 1)[1]: v for k, v in pins.items()
                                                          if k.startswith("seed-library/")}},
        "harness": {"files_sha": "00000000", "files": {"settings.json": pins["seed-harness/settings.json"]}},
        "notes": {"AGENT.md": {"sha256": pins["notes/AGENT.md"]}},
        "extensions": {"linux-aarch64": {"path": "ext/linux-aarch64/jane_lib.abi3.so",
                                         "sha256": pins["ext/linux-aarch64/jane_lib.abi3.so"],
                                         "build_json_sha256": pins["ext/linux-aarch64/build.json"]}},
        "large_files": list(JANE_LARGE[:2]),
    }
    (jane / "MANIFEST.json").write_text(json.dumps(manifest, indent=1))
    (jane / ".gitignore").write_text("".join(f"/{p}\n" for p in JANE_LARGE))
    return path


SLIM_EXPECTED = {
    "SOURCE_REVISION", "pyproject.toml", "docs/quickstart.md",
    "openyam_bench/__init__.py", "openyam_bench/doctor.py", "openyam_bench/portal/__init__.py",
    "openyam_bench/portal/__main__.py", "openyam_bench/portal/web/index.html", "openyam_bench/models/mujoco/bench_scene.xml",
    "specs/openyam.yaml", "assets/openyam/urdf/openyam.urdf", "assets/openyam/urdf/openyam_bimanual.urdf",
    "assets/openyam/mjcf/openyam.xml", "assets/openyam/meshes/visual/link0.obj",
    "assets/openyam/meshes/collision/link0_c0.obj", "orb/anvil-openyam/meshes/openyam/LICENSE",
    "tools/portal_jane_bundle.py", "portal-assets/jane/MANIFEST.json", "portal-assets/jane/.gitignore",
    *(f"portal-assets/jane/{k}" for k in JANE_FILES),
}
LEAKS = (".env", "operator.key", "id_ed25519", ".netrc", ".pgpass", "logs/", ".log", "secrets.env", "credentials")


def _members(archive: Path) -> dict[str, bytes]:
    with tarfile.open(archive) as tf:
        return {m.name.split("/", 1)[1]: tf.extractfile(m).read() for m in tf.getmembers()
                if m.isfile() and "/" in m.name}


def _portal_files() -> set[str]:
    """What --slim keeps of portal/: the installer and ops/ (acceptance tooling and the like stay home)."""
    return {"portal/install.sh"} | {str(p.relative_to(REPO)) for p in (REPO / "portal/ops").rglob("*")
                                     if p.is_file() and "__pycache__" not in p.parts}


def test_slim_archive_ships_only_what_the_portal_needs(env: Env, tmp_path: Path):
    src = make_bench_source(tmp_path / "src")
    r = _build(src, tmp_path / "out", "--slim", env=env)
    assert r.returncode == 0, r.stderr
    files = _members(tmp_path / "out" / "bench.tar.gz")
    assert set(files) == SLIM_EXPECTED | _portal_files(), sorted(set(files) ^ (SLIM_EXPECTED | _portal_files()))
    assert files["portal-assets/jane/seed-library/library/jane_lib.abi3.so"] == JANE_FILES[
        "seed-library/library/jane_lib.abi3.so"]
    assert "Jane assets: 7 pinned files verified" in r.stderr
    assert "left out" in r.stderr and "operator.key" in r.stderr  # names only, never contents

    # the full archive keeps docs, scenes and the rest, but still no credentials, logs, media or caches
    r = _build(src, tmp_path / "full", env=env)
    assert r.returncode == 0, r.stderr
    full = _members(tmp_path / "full" / "bench.tar.gz")
    assert {"docs/api.md", "scenes/bench/bench.usda", "assets/kit/usd/kit.usda", "tests/test_x.py",
            "portal/acceptance/acc_api.py"} <= set(full)
    assert SLIM_EXPECTED <= set(full)
    for files_ in (files, full):
        assert not [n for n in files_ if any(x in n for x in LEAKS)], [n for n in files_ if any(x in n for x in LEAKS)]
        assert not [n for n in files_ if n.startswith(("renders/", ".git/", ".venv/")) or n.endswith(".pyc")]

    # --no-jane leaves Jane out entirely
    r = _build(src, tmp_path / "nojane", "--slim", "--no-jane", env=env)
    assert r.returncode == 0, r.stderr
    nojane = _members(tmp_path / "nojane" / "bench.tar.gz")
    assert set(nojane) == {n for n in files if not n.startswith(("portal-assets/", "tools/"))}


def test_archive_refuses_bad_jane_assets(env: Env, tmp_path: Path):
    src = make_bench_source(tmp_path / "src")
    jane = src / "portal-assets/jane"
    lib = jane / "seed-library/library/jane_lib.abi3.so"
    lib.write_bytes(b"tampered")
    r = _build(src, tmp_path / "o1", "--slim", env=env)
    assert r.returncode != 0 and "does not match" in r.stderr and not (tmp_path / "o1" / "bench.tar.gz").exists()
    lib.unlink()
    # a large file (MANIFEST.json large_files) that is not there is left out with a note, never invented
    r = _build(src, tmp_path / "o2", "--slim", env=env)
    assert r.returncode == 0 and "not included (seed-library/library/jane_lib.abi3.so)" in r.stderr
    with tarfile.open(tmp_path / "o2" / "bench.tar.gz") as tf:
        assert not any(n.endswith("seed-library/library/jane_lib.abi3.so") for n in tf.getnames())
    # any other pinned file must be there
    notes = next(p for p in (jane / "notes").iterdir() if p.is_file())
    keep = notes.read_bytes()
    notes.unlink()
    r = _build(src, tmp_path / "o2b", "--slim", env=env)
    assert r.returncode != 0 and f"{notes.name} is missing" in r.stderr
    notes.write_bytes(keep)
    lib.write_bytes(JANE_FILES["seed-library/library/jane_lib.abi3.so"])
    (jane / "seed-library/library/extra.py").write_text("")
    r = _build(src, tmp_path / "o3", "--slim", env=env)
    assert r.returncode != 0 and "not pinned" in r.stderr
    (jane / "seed-library/library/extra.py").unlink()
    assert _build(src, tmp_path / "o4", "--slim", env=env).returncode == 0


def test_archive_refuses_a_configured_key_in_the_source(env: Env, tmp_path: Path):
    src = make_bench_source(tmp_path / "src")
    (src / "openyam_bench/portal/settings_note.py").write_text(f'KEY = "{JANE_KEY}"\n')
    r = _build(src, tmp_path / "o", "--slim", env=env, JANE_LLM_API_KEY=JANE_KEY)
    assert r.returncode != 0 and "settings_note.py contains a credential value" in r.stderr
    assert JANE_KEY not in r.stdout + r.stderr and not (tmp_path / "o" / "bench.tar.gz").exists()
    # the builder's own secrets.env counts as configured too
    secrets = env.home / ".config/openyam-portal/secrets.env"
    secrets.parent.mkdir(parents=True)
    secrets.write_text(f"JANE_LLM_API_KEY={JANE_KEY}\n")
    r = _build(src, tmp_path / "o", "--slim", env=env)
    assert r.returncode != 0 and "contains a credential value" in r.stderr


@pytest.mark.skipif(shutil.which("git", path="/usr/bin:/bin") is None, reason="needs git in /usr/bin")
@pytest.mark.parametrize("slim", [True, False])
def test_worktree_and_commit_archives_hold_the_same_paths(env: Env, tmp_path: Path, slim: bool):
    src = make_bench_source(tmp_path / "src")
    shutil.rmtree(src / ".git")
    genv = env.env(GIT_CONFIG_NOSYSTEM="1", GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.invalid",
                   GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.invalid")

    def git(*a: str) -> None:
        subprocess.run(["git", "-C", str(src), "-c", "commit.gpgsign=false", *a], env=genv, check=True,
                       capture_output=True, timeout=60)

    git("init", "-q")
    git("add", "-A")  # Jane's large files stay out through their .gitignore, as in the real repo
    git("commit", "-q", "-m", "fixture")
    tracked = subprocess.run(["git", "-C", str(src), "ls-files"], env=genv, capture_output=True, text=True,
                             timeout=60, check=True).stdout
    assert "jane_lib.abi3.so" not in tracked and ".env" in tracked and "renders/big.bin" in tracked
    args = ["--slim"] if slim else []
    a = _build(src, tmp_path / "wt", *args, env=env)
    b = _build(src, tmp_path / "git", *args, env=env, worktree=False)
    assert a.returncode == 0 and b.returncode == 0, a.stderr + b.stderr
    wt, gt = _members(tmp_path / "wt" / "bench.tar.gz"), _members(tmp_path / "git" / "bench.tar.gz")
    assert set(wt) == set(gt)
    assert {k: v for k, v in wt.items() if k != "SOURCE_REVISION"} == {k: v for k, v in gt.items()
                                                                       if k != "SOURCE_REVISION"}
    assert "taken from the worktree" in b.stderr


def _repo_jane_ready() -> bool:
    jane_pins = runpy.run_path(str(OPS / "archive_select.py"))["jane_pins"]  # no __pycache__ in the checkout
    root = REPO / "portal-assets/jane"
    if not (root / "MANIFEST.json").is_file():
        return False
    pins = jane_pins(json.loads((root / "MANIFEST.json").read_text()))
    return all((root / rel).is_file() for rel in pins)


@pytest.mark.skipif(not _repo_jane_ready(), reason="this checkout has no complete portal-assets/jane (large files)")
def test_slim_archive_of_this_checkout_runs_jane_and_the_twin(env: Env, tmp_path: Path):
    """Build only (no install, no network): the slim archive of this worktree holds every Jane and MuJoCo asset."""
    r = _build(REPO, tmp_path / "out", "--slim", env=env)
    assert r.returncode == 0, r.stderr
    archive = tmp_path / "out" / "bench.tar.gz"
    with tarfile.open(archive) as tf:
        names = [m.name.split("/", 1)[1] for m in tf.getmembers() if m.isfile()]
        if hasattr(tarfile, "data_filter"):
            tf.extractall(tmp_path / "x", filter="data")
        else:
            tf.extractall(tmp_path / "x")
    tree = tmp_path / "x" / "openyam-bench"
    allowed = ("pyproject.toml", "SOURCE_REVISION", "docs/quickstart.md", "openyam_bench/", "portal/install.sh", "portal/ops/", "specs/openyam.yaml",
               "assets/openyam/urdf/openyam.urdf", "assets/openyam/urdf/openyam_bimanual.urdf", "assets/openyam/mjcf/",
               "assets/openyam/meshes/", "orb/anvil-openyam/meshes/openyam/LICENSE", "portal-assets/jane/",
               "tools/portal_jane_bundle.py")
    assert not [n for n in names if not n.startswith(allowed)]
    assert not [n for n in names if any(x in n for x in LEAKS) or "__pycache__" in n]

    # Jane: the archive verifies exactly as well as the checkout it came from
    from openyam_bench.jane import assets as A
    got, want = A.verify(tree / "portal-assets/jane"), A.verify(REPO / "portal-assets/jane")
    assert got["library"]["ok"] and got["harness"]["ok"] and all(got["notes"].values()), got["problems"]
    assert got["extension"]["ok"] == want["extension"]["ok"]

    # MuJoCo twin: every mesh the arm MJCF names, plus the bracket parts and the scene, is in the archive
    mjcf = (tree / "assets/openyam/mjcf/openyam.xml").read_text()
    meshes = set(re.findall(r'file="([^"]+)"', mjcf))
    assert meshes and all((tree / "assets/openyam/meshes" / m).is_file() for m in meshes)
    for n in ("bracket", "bracket_metal"):
        assert (tree / f"assets/openyam/meshes/visual/{n}.obj").is_file()
    for n in range(4):
        assert (tree / f"assets/openyam/meshes/collision/bracket_c{n}.obj").is_file()
    assert (tree / "openyam_bench/models/mujoco/bench_scene.xml").is_file()
    from openyam_bench import specs
    assert all((tree / p).is_file() for p in (specs.SPECS_YAML, specs.ARM_URDF, specs.BIMANUAL_URDF))
    try:
        from openyam_bench.server import mujoco as twin
    except ImportError:
        return
    for p in twin.required_assets(repo=tree):
        p = Path(p)
        rel = p.relative_to(tree) if p.is_relative_to(tree) else p.relative_to(REPO)
        assert (tree / rel).is_file(), rel
