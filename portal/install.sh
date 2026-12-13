#!/usr/bin/env bash
# OpenYAM bench portal installer.
#
# Installs the portal (python -m openyam_bench.portal) as an unprivileged systemd service on the
# operator's Linux machine (the tower next to the bench, or a laptop on the authorized robot VLAN).
#
#   Latest GitHub Release (no GitHub account needed):
#     curl -fsSL https://github.com/couplet-physical-ai/openyam-bench/releases/latest/download/install.sh \
#       | bash -s -- --host 192.0.2.20
#   Local checkout:
#     bash portal/install.sh --host 192.0.2.20
#
# Run `install.sh --help` for every option. The installer never commands robot motion, never starts
# vendor processes, never changes the host network and never scans the network unless --scan is given.
set -Eeuo pipefail

# Served copies of this script (portal/ops/build-archive.sh --base-url) stamp the archive URL here.
OPENYAM_DEFAULT_ARCHIVE_URL="${OPENYAM_ARCHIVE_URL:-}"

DEFAULT_REPO="couplet-physical-ai/openyam-bench"
# With no source given anywhere: the newest GitHub Release of DEFAULT_REPO (release.yml attaches bench.tar.gz and
# bench.tar.gz.sha256 to every v* tag).
RELEASES_URL="https://github.com/$DEFAULT_REPO/releases"
DEFAULT_REF="main"
SERVICE="openyam-portal"
HEALTH="openyam-portal-health"
VERSION_TAG="installer/1"

export GIT_TERMINAL_PROMPT=0 GH_PROMPT_DISABLED=1 PIP_NO_INPUT=1 PIP_DISABLE_PIP_VERSION_CHECK=1 \
  SYSTEMD_PAGER=cat PAGER=cat DEBIAN_FRONTEND=noninteractive

# ---------------------------------------------------------------------------------------------
# output helpers
# ---------------------------------------------------------------------------------------------
LOG_FILE=""
DRY_RUN=0
_ts() { date -u +%Y-%m-%dT%H:%M:%SZ; }
_tolog() { if [[ -n "$LOG_FILE" && $DRY_RUN -eq 0 ]]; then printf '%s %s\n' "$(_ts)" "$*" >>"$LOG_FILE" 2>/dev/null || true; fi; }
say() { printf '%s\n' "$*" >&2; _tolog "$*"; }
info() { say "[openyam-portal] $*"; }
warn() { say "[openyam-portal] warning: $*"; }
die() { say "[openyam-portal] error: $*"; exit 1; }
plan() { say "  would: $*"; }

usage() {
  cat <<'EOF'
OpenYAM bench portal installer (Linux, systemd, unprivileged)

Usage: install.sh [options]

Source (first that applies: flag, saved config, the checkout holding this script,
the archive URL stamped into a release copy, the latest GitHub Release):
  --source DIR           install from a local checkout of openyam-bench
  --release TAG          install the bench.tar.gz of that GitHub Release (default: the latest release)
  --archive URL|FILE     install from a source archive (bench.tar.gz); URLs must be https
  --sha256 HEX           expected archive SHA-256 (default: read URL.sha256 next to it)
  --github [OWNER/REPO]  install a commit through the GitHub CLI (gh auth; default couplet-physical-ai/openyam-bench)
  --ref REF              branch, tag or commit for --github (default main)
  OPENYAM_ARCHIVE_TOKEN  env: bearer token sent only to the archive host (never logged or saved)

Robot and mode:
  --mode MODE            anvil (default), mock or mujoco (simulation; mujoco adds the [twin] extra)
  --host IP              private IP of the robot devbox/tower for anvil mode (literal IP only)
  --scan                 let the doctor scan this host's local network for the robot (opt-in)
  --skip-doctor          skip the read-only preflight doctor
  --preview              hosted preview: simulation only, no hardware or discovery (mock/mujoco)

Service:
  --listen ADDR          address the portal binds (default 127.0.0.1; others need the operator key)
  --port N               portal port (default 8787)
  --root DIR             data dir for recordings, operator key, bench.json (default ~/.local/share/openyam-portal)
  --prefix DIR           code dir for releases (default ~/.local/lib/openyam-portal)
  --system               system-level unit that still runs as you; needs passwordless sudo (sudo -n)
  --no-linger            do not enable lingering for the user unit (service then stops at logout)
  --no-start             install and enable, but do not start or restart now
  --health-timeout SEC   seconds to wait for /healthz after start (default 120)
  --keep N               releases to keep on disk (default 3)
  --force                update/rollback/uninstall even while armed, busy or recording
  --no-link              do not print the operator link

Jane's language model (optional):
  The service loads ~/.config/openyam-portal/secrets.env (EnvironmentFile=, read by systemd; mode 0600, owned
  by you). Jane calls a model only when JANE_LLM_API is set there (openai = OpenAI-compatible Chat Completions,
  anthropic = Anthropic Messages API), with JANE_LLM_MODEL, optional JANE_LLM_BASE_URL, and JANE_LLM_API_KEY, which
  `openyam-portal jane-key set` writes (reads stdin). The installer never takes the key as a flag and never writes
  it to units, settings, logs or the terminal.

Python:
  --python PATH          base interpreter (>= 3.10; default newest python3.1x found)
  --installer uv|pip     dependency installer (default uv when present, else pip)
  --index-url URL        package index (e.g. a PyPI mirror)
  --find-links DIR|URL   extra wheel location; a wheels/ dir in the source is used automatically
  --offline              no package index: wheels only from --find-links / wheels/
  --extras LIST          extra pyproject extras, comma separated (portal is always included)

Actions:
  --check                run the read-only preflight and exit
  --dry-run              print the plan, change nothing
  --rollback             switch back to the previous release and the settings it ran with
  --uninstall            remove the service and code; keeps recordings, key and config
  -h, --help             this help
EOF
}

# ---------------------------------------------------------------------------------------------
# arguments
# ---------------------------------------------------------------------------------------------
A_SOURCE_KIND="" A_SOURCE="" A_SHA256="" A_REF="" A_MODE="" A_HOST="" A_LISTEN="" A_PORT="" A_ROOT=""
A_PREFIX="" A_SCOPE="" A_PYTHON="" A_INSTALLER="" A_INDEX="" A_FINDLINKS="" A_EXTRAS="" A_PREVIEW=""
A_OFFLINE="" SCAN=0 SKIP_DOCTOR=0 NO_LINGER=0 NO_START=0 FORCE=0 NO_LINK=0 ACTION=install
HEALTH_TIMEOUT=120 KEEP=3

need_arg() { [[ $# -ge 2 && -n "$2" && "$2" != --* ]] || die "$1 needs a value"; }

parse_args() {
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --source) need_arg "$@"; A_SOURCE_KIND=local; A_SOURCE="$2"; shift ;;
      --archive) need_arg "$@"; A_SOURCE_KIND=archive; A_SOURCE="$2"; shift ;;
      --release)
        need_arg "$@"; [[ "$2" =~ ^[A-Za-z0-9._-]+$ ]] || die "--release expects a tag name such as v0.1.0"
        A_SOURCE_KIND=archive; A_SOURCE="$RELEASES_URL/download/$2/bench.tar.gz"; shift ;;
      --sha256) need_arg "$@"; A_SHA256="$2"; shift ;;
      --github)
        A_SOURCE_KIND=github
        if [[ $# -ge 2 && -n "$2" && "$2" != --* ]]; then A_SOURCE="$2"; shift; else A_SOURCE="$DEFAULT_REPO"; fi ;;
      --ref) need_arg "$@"; A_REF="$2"; shift ;;
      --mode) need_arg "$@"; A_MODE="$2"; shift ;;
      --host) need_arg "$@"; A_HOST="$2"; shift ;;
      --scan) SCAN=1 ;;
      --skip-doctor) SKIP_DOCTOR=1 ;;
      --preview) A_PREVIEW=1 ;;
      --listen) need_arg "$@"; A_LISTEN="$2"; shift ;;
      --port) need_arg "$@"; A_PORT="$2"; shift ;;
      --root) need_arg "$@"; A_ROOT="$2"; shift ;;
      --prefix) need_arg "$@"; A_PREFIX="$2"; shift ;;
      --system) A_SCOPE=system ;;
      --user) A_SCOPE=user ;;
      --no-linger) NO_LINGER=1 ;;
      --no-start) NO_START=1 ;;
      --health-timeout) need_arg "$@"; HEALTH_TIMEOUT="$2"; shift ;;
      --keep) need_arg "$@"; KEEP="$2"; shift ;;
      --force) FORCE=1 ;;
      --no-link) NO_LINK=1 ;;
      --python) need_arg "$@"; A_PYTHON="$2"; shift ;;
      --installer) need_arg "$@"; A_INSTALLER="$2"; shift ;;
      --index-url) need_arg "$@"; A_INDEX="$2"; shift ;;
      --find-links) need_arg "$@"; A_FINDLINKS="$2"; shift ;;
      --offline) A_OFFLINE=1 ;;
      --extras) need_arg "$@"; A_EXTRAS="$2"; shift ;;
      --check) ACTION=check ;;
      --dry-run) DRY_RUN=1 ;;
      --rollback) ACTION=rollback ;;
      --uninstall) ACTION=uninstall ;;
      -h|--help) usage; exit 0 ;;
      *) die "unknown option: $1 (see --help)" ;;
    esac
    shift
  done
}

# ---------------------------------------------------------------------------------------------
# saved config (KEY=VALUE, parsed, never sourced)
# ---------------------------------------------------------------------------------------------
declare -A CFG=()
CONF_KEYS=(OPENYAM_MODE OPENYAM_ROBOT_HOST OPENYAM_LISTEN OPENYAM_PORT OPENYAM_ROOT OPENYAM_PREFIX OPENYAM_SCOPE
  OPENYAM_PREVIEW OPENYAM_SOURCE_KIND OPENYAM_SOURCE OPENYAM_REF OPENYAM_PYTHON OPENYAM_INSTALLER OPENYAM_INDEX_URL
  OPENYAM_FIND_LINKS OPENYAM_OFFLINE OPENYAM_EXTRAS)

load_config() {
  [[ -f "$CONF" ]] || return 0
  local line k v
  while IFS= read -r line || [[ -n "$line" ]]; do
    [[ "$line" =~ ^([A-Z][A-Z0-9_]*)=(.*)$ ]] || continue
    k="${BASH_REMATCH[1]}" v="${BASH_REMATCH[2]}"
    case " ${CONF_KEYS[*]} " in *" $k "*) CFG[$k]="$v" ;; esac
  done <"$CONF"
}

cfg() { local v="${CFG[$1]:-}"; printf '%s' "$v"; }

pick() { # pick FLAGVALUE CONFIGKEY DEFAULT
  if [[ -n "$1" ]]; then printf '%s' "$1"; elif [[ -n "$(cfg "$2")" ]]; then cfg "$2"; else printf '%s' "$3"; fi
}

# ---------------------------------------------------------------------------------------------
# environment
# ---------------------------------------------------------------------------------------------
setup_paths() {
  [[ -n "${HOME:-}" && "$HOME" == /* ]] || die "HOME is not set to an absolute path"
  XDG_CONFIG="${XDG_CONFIG_HOME:-$HOME/.config}"
  XDG_DATA="${XDG_DATA_HOME:-$HOME/.local/share}"
  XDG_STATE="${XDG_STATE_HOME:-$HOME/.local/state}"
  CONF_DIR="$XDG_CONFIG/openyam-portal"
  CONF="$CONF_DIR/portal.env"
  SECRETS="$CONF_DIR/secrets.env"
  STATE_DIR="$XDG_STATE/openyam-portal"
  BIN_DIR="$HOME/.local/bin"
  USER_UNIT_DIR="$XDG_CONFIG/systemd/user"
  SYSTEM_UNIT_DIR="/etc/systemd/system"
  USER_NAME="$(id -un)"
  GROUP_NAME="$(id -gn)"
  SCRIPT_PATH=""
  if [[ -n "${BASH_SOURCE[0]:-}" && -f "${BASH_SOURCE[0]}" ]]; then
    SCRIPT_PATH="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/$(basename "${BASH_SOURCE[0]}")"
  fi
}

resolve_settings() {
  MODE="$(pick "$A_MODE" OPENYAM_MODE anvil)"
  PREVIEW="$(pick "$A_PREVIEW" OPENYAM_PREVIEW 0)"
  ROBOT_HOST="$(pick "$A_HOST" OPENYAM_ROBOT_HOST "")"
  LISTEN="$(pick "$A_LISTEN" OPENYAM_LISTEN 127.0.0.1)"
  PORT="$(pick "$A_PORT" OPENYAM_PORT 8787)"
  ROOT="$(pick "$A_ROOT" OPENYAM_ROOT "$XDG_DATA/openyam-portal")"
  PREFIX="$(pick "$A_PREFIX" OPENYAM_PREFIX "$HOME/.local/lib/openyam-portal")"
  SCOPE="$(pick "$A_SCOPE" OPENYAM_SCOPE user)"
  PY_REQ="$(pick "$A_PYTHON" OPENYAM_PYTHON "")"
  INSTALLER="$(pick "$A_INSTALLER" OPENYAM_INSTALLER auto)"
  INDEX_URL="$(pick "$A_INDEX" OPENYAM_INDEX_URL "")"
  FIND_LINKS="$(pick "$A_FINDLINKS" OPENYAM_FIND_LINKS "")"
  OFFLINE="$(pick "$A_OFFLINE" OPENYAM_OFFLINE 0)"
  EXTRAS_USER="$(pick "$A_EXTRAS" OPENYAM_EXTRAS "")"
  # Mode changes drop a robot host that only made sense for anvil.
  [[ "$MODE" == anvil ]] || ROBOT_HOST=""

  if [[ -n "$A_SOURCE_KIND" ]]; then
    SOURCE_KIND="$A_SOURCE_KIND" SOURCE="$A_SOURCE"
  elif [[ -n "$OPENYAM_DEFAULT_ARCHIVE_URL" && -z "$SCRIPT_PATH" ]]; then
    # the served one-liner (curl .../install.sh | bash) always installs its own archive
    SOURCE_KIND=archive SOURCE="$OPENYAM_DEFAULT_ARCHIVE_URL"
  elif [[ -n "$(cfg OPENYAM_SOURCE_KIND)" ]]; then
    SOURCE_KIND="$(cfg OPENYAM_SOURCE_KIND)" SOURCE="$(cfg OPENYAM_SOURCE)"
  elif [[ -n "$SCRIPT_PATH" && -f "$(dirname "$(dirname "$SCRIPT_PATH")")/pyproject.toml" ]] \
       && [[ "$SCRIPT_PATH" != "$PREFIX"/* ]]; then
    SOURCE_KIND=local SOURCE="$(dirname "$(dirname "$SCRIPT_PATH")")"
  elif [[ -n "$OPENYAM_DEFAULT_ARCHIVE_URL" ]]; then
    SOURCE_KIND=archive SOURCE="$OPENYAM_DEFAULT_ARCHIVE_URL"
  else
    SOURCE_KIND=archive SOURCE="$RELEASES_URL/latest/download/bench.tar.gz"
  fi
  REF="$(pick "$A_REF" OPENYAM_REF "$DEFAULT_REF")"
  [[ "$SOURCE_KIND" == github ]] || REF=""
  if [[ "$SOURCE_KIND" == local && -d "$SOURCE" ]]; then SOURCE="$(cd "$SOURCE" && pwd)"; fi
  if [[ "$SOURCE_KIND" == archive && "$SOURCE" != https://* && "$SOURCE" != http://* && -f "$SOURCE" ]]; then
    SOURCE="$(cd "$(dirname "$SOURCE")" && pwd)/$(basename "$SOURCE")"
  fi
}

# Paths end up in unit files and argument lists: keep them to a safe character set.
safe_path() { [[ "$1" == /* && "$1" =~ ^[A-Za-z0-9._/+@:-]+$ && "$1" != *..* ]]; }

redact_url() { printf '%s' "$1" | sed -E 's#(://)[^/@]*@#\1***@#'; }

validate_settings() {
  case "$MODE" in anvil|mock|mujoco) ;; *) die "--mode must be anvil, mock or mujoco (got '$MODE')" ;; esac
  case "$SCOPE" in user|system) ;; *) die "invalid scope '$SCOPE'" ;; esac
  case "$INSTALLER" in auto|uv|pip) ;; *) die "--installer must be uv or pip" ;; esac
  [[ "$PREVIEW" == 0 || "$PREVIEW" == 1 ]] || die "invalid preview flag"
  [[ "$OFFLINE" == 0 || "$OFFLINE" == 1 ]] || die "invalid offline flag"
  if [[ "$PREVIEW" == 1 && "$MODE" == anvil ]]; then die "--preview runs simulation only: use --mode mock or --mode mujoco"; fi
  if [[ $SCAN -eq 1 && "$MODE" != anvil ]]; then die "--scan only applies to --mode anvil"; fi
  if [[ $SCAN -eq 1 && "$PREVIEW" == 1 ]]; then die "--preview never discovers hardware; drop --scan"; fi
  if ! [[ "$PORT" =~ ^[0-9]+$ ]] || ((PORT < 1024 || PORT > 65535)); then die "--port must be 1024..65535"; fi
  if ! [[ "$HEALTH_TIMEOUT" =~ ^[0-9]+$ ]] || ((HEALTH_TIMEOUT < 5)); then die "--health-timeout must be >= 5"; fi
  if ! [[ "$KEEP" =~ ^[0-9]+$ ]] || ((KEEP < 2)); then die "--keep must be >= 2"; fi
  [[ -z "$EXTRAS_USER" || "$EXTRAS_USER" =~ ^[a-z0-9_,-]+$ ]] || die "--extras must be a comma separated list of names"
  [[ -z "$REF" || "$REF" =~ ^[A-Za-z0-9._/-]+$ ]] || die "--ref has unexpected characters"
  [[ -z "$A_SHA256" || "$A_SHA256" =~ ^[0-9a-fA-F]{64}$ ]] || die "--sha256 must be 64 hex characters"
  for p in "$ROOT" "$PREFIX" "$SECRETS"; do
    safe_path "$p" || die "path '$p' must be absolute and use only letters, digits and ._/+@:-"
  done
  case "$PREFIX/" in "$ROOT"/*) die "--prefix must not be inside --root" ;; esac
  case "$ROOT/" in "$PREFIX"/*) die "--root must not be inside --prefix" ;; esac
  case "$SOURCE_KIND" in
    local) [[ -n "$SOURCE" ]] || die "--source needs a directory" ;;
    archive)
      if [[ "$SOURCE" == http://* ]]; then die "archive URLs must use https"; fi
      [[ -n "$SOURCE" ]] || die "--archive needs a URL or file" ;;
    github) [[ "$SOURCE" =~ ^[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+$ ]] || die "--github expects OWNER/REPO" ;;
    *) die "unknown source kind '$SOURCE_KIND'" ;;
  esac
  for u in "$INDEX_URL" "$FIND_LINKS" "$SOURCE"; do
    [[ "$u" != *[[:space:]\"\'\`\$\\]* ]] || die "URLs and paths may not contain whitespace, quotes, \$ or backslashes"
  done
}

UV_BIN="" PY_BASE="" PY_VERSION=""
find_python() {
  local c v
  local cands=()
  if [[ -n "$PY_REQ" ]]; then cands=("$PY_REQ"); else cands=(python3.12 python3.11 python3.10 python3.13 python3); fi
  for c in "${cands[@]}"; do
    command -v "$c" >/dev/null 2>&1 || [[ -x "$c" ]] || continue
    v="$(timeout 20 "$c" -c 'import sys; print("%d.%d" % sys.version_info[:2]); sys.exit(0 if sys.version_info >= (3, 10) else 3)' </dev/null 2>/dev/null)" || continue
    PY_BASE="$(command -v "$c" 2>/dev/null || printf '%s' "$c")" PY_VERSION="$v"
    return 0
  done
  return 1
}

find_uv() {
  local c
  for c in uv "$HOME/.local/bin/uv" "$HOME/.cargo/bin/uv"; do
    if command -v "$c" >/dev/null 2>&1; then UV_BIN="$(command -v "$c")"; return 0; fi
  done
  return 1
}

sc_ro() { # read-only systemctl query in the right scope
  if [[ "$SCOPE" == system ]]; then timeout 30 systemctl --no-pager "$@" </dev/null
  else timeout 30 systemctl --user --no-pager "$@" </dev/null; fi
}

sc() { # mutating systemctl call
  if [[ $DRY_RUN -eq 1 ]]; then plan "systemctl ${SCOPE/user/--user} $*"; return 0; fi
  if [[ "$SCOPE" == system ]]; then timeout 120 sudo -n systemctl --no-ask-password "$@" </dev/null
  else timeout 120 systemctl --user --no-ask-password "$@" </dev/null; fi
}

ensure_user_bus() {
  if [[ -z "${XDG_RUNTIME_DIR:-}" && -d "/run/user/$(id -u)" ]]; then XDG_RUNTIME_DIR="/run/user/$(id -u)"; export XDG_RUNTIME_DIR; fi
}

service_active() { sc_ro is-active --quiet "$SERVICE.service" 2>/dev/null; }

health_host() { # health_host [LISTEN]: how this machine reaches a portal bound to LISTEN
  local l="${1-$LISTEN}"
  case "$l" in 0.0.0.0|::|127.0.0.1|localhost|"") printf '127.0.0.1' ;; ::1) printf '[::1]' ;; *:*) printf '[%s]' "$l" ;; *) printf '%s' "$l" ;; esac
}
base_url() { printf 'http://%s:%s' "$(health_host)" "$PORT"; }

healthz_once() { timeout 10 curl -fsS --max-time 5 -o /dev/null "$(base_url)/healthz" </dev/null 2>/dev/null; }

# The installed service unit, read back: what the running portal was started with.
unit_exec() { # the ExecStart command line of the installed service unit ("" when there is none)
  local f; f="$(unit_dir)/$SERVICE.service"
  [[ -r "$f" ]] || return 0
  awk 'sub(/^ExecStart=/, "") {print; exit}' "$f"
}
exec_opt() { # exec_opt CMDLINE OPTION -> the value after OPTION ("" when absent)
  local re=" $2 ([^ ]+)"
  if [[ " $1 " =~ $re ]]; then printf '%s' "${BASH_REMATCH[1]}"; fi
}

RUN_BASE="" RUN_KEY=""
running_target() { # RUN_BASE, RUN_KEY: URL and operator key file of the installed (running) portal
  local ex p
  ex="$(unit_exec)"; p="$(exec_opt "$ex" --port)"
  if [[ -z "$p" ]]; then
    RUN_BASE="$(base_url)" RUN_KEY=""
    [[ "$PREVIEW" == 1 ]] || RUN_KEY="$ROOT/operator.key"
    return 0
  fi
  RUN_BASE="http://$(health_host "$(exec_opt "$ex" --host)"):$p" RUN_KEY="$(exec_opt "$ex" --token-file)"
}

unit_holds_port() { # unit_holds_port PORT: the installed service is up, starting or stopping, and set to PORT
  case "$(sc_ro is-active "$SERVICE.service" 2>/dev/null || true)" in
    active|activating|deactivating|reloading|refreshing) [[ "$(exec_opt "$(unit_exec)" --port)" == "$1" ]] ;;
    *) return 1 ;;
  esac
}

# ---------------------------------------------------------------------------------------------
# preflight (read-only; never prompts)
# ---------------------------------------------------------------------------------------------
PF_ERRORS=0 PF_WARNINGS=0
pf() { # pf ok|warn|error NAME DETAIL
  local glyph
  case "$1" in ok) glyph="ok   " ;; warn) glyph="warn " ; PF_WARNINGS=$((PF_WARNINGS + 1)) ;; *) glyph="ERROR"; PF_ERRORS=$((PF_ERRORS + 1)) ;; esac
  say "  $glyph $(printf '%-14s' "$2") $3"
}

ip_class() { # prints ok|public|invalid for a literal IP (robot target: private, loopback or link-local only)
  "$PY_BASE" - "$1" <<'PY' 2>/dev/null || printf 'invalid'
import ipaddress, sys
try:
    a = ipaddress.ip_address(sys.argv[1])
except ValueError:
    print("invalid"); sys.exit(0)
bad = a.is_unspecified or a.is_multicast or a.is_reserved or a.is_global
print("public" if bad else "ok")
PY
}

# port_state HOST PORT -> "free", or "busy" plus the listening addresses. Only a listening socket counts:
# the TIME-WAIT leftovers of a portal that just stopped, and closed ports, are free (the portal binds with
# SO_REUSEADDR, like any asyncio server).
port_state() {
  local out
  if command -v ss >/dev/null 2>&1 && out="$(timeout 10 ss -Hltn "sport = :$2" </dev/null 2>/dev/null)"; then
    out="$(printf '%s\n' "$out" | awk 'NF >= 4 {print $4}' | sort -u | paste -sd' ' -)"
    if [[ -n "$out" ]]; then printf 'busy %s' "$out"; else printf 'free'; fi
    return 0
  fi
  # no usable ss: a bind with SO_REUSEADDR succeeds over TIME-WAIT and fails against a listener
  "$PY_BASE" - "$1" "$2" <<'PY' 2>/dev/null || printf 'busy'
import socket, sys
host, port = sys.argv[1], int(sys.argv[2])
fam = socket.AF_INET6 if ":" in host else socket.AF_INET
s = socket.socket(fam, socket.SOCK_STREAM)
try:
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind((host, port)); print("free")
except OSError:
    print("busy")
finally:
    s.close()
PY
}

# robot_probe HOST PORT -> exit 0 when something answers there: one plain HTTP GET / through curl, direct (no
# proxy), 3 s to connect. anvil-web (8026) and rosbridge (9090) both answer HTTP. Never a scan.
robot_probe() {
  local host="$1" rc=0
  [[ "$host" == *:* ]] && host="[$host]"
  timeout 10 curl -s -o /dev/null --noproxy '*' --proto '=http' --connect-timeout 3 --max-time 5 \
    "http://$host:$2/" </dev/null 2>/dev/null || rc=$?
  case $rc in 0|52|56) return 0 ;; *) return 1 ;; esac  # 52/56: connected, the reply was not HTTP
}

free_mb() { local d="$1"; while [[ ! -d "$d" ]]; do d="$(dirname "$d")"; done; df -Pm "$d" 2>/dev/null | awk 'NR==2 {print $4}'; }

pyproject_extras() { # list extras defined by a pyproject.toml
  "$PY_BASE" - "$1" <<'PY' 2>/dev/null
import re, sys
text = open(sys.argv[1], encoding="utf-8").read()
try:
    import tomllib
    data = tomllib.loads(text)
    print(" ".join(sorted(data.get("project", {}).get("optional-dependencies", {}))))
except ModuleNotFoundError:
    m = re.search(r"^\[project\.optional-dependencies\]\s*$(.*?)(^\[|\Z)", text, re.M | re.S)
    names = re.findall(r"^([A-Za-z0-9_-]+)\s*=", m.group(1), re.M) if m else []
    print(" ".join(sorted(names)))
PY
}

current_release() { if [[ -L "$PREFIX/current" ]]; then readlink "$PREFIX/current"; fi; }

# An installed portal keeps its unit scope and code prefix: changing either in place would leave the old
# unit (or release tree) running next to the new one. Prints the problem, or nothing.
relocation_problem() {
  local s p
  s="$(cfg OPENYAM_SCOPE)" p="$(cfg OPENYAM_PREFIX)"
  if [[ -n "$s" && "$s" != "$SCOPE" && -L "${p:-$PREFIX}/current" ]]; then
    printf 'the portal is installed as a %s unit, not a %s unit' "$s" "$SCOPE"
  elif [[ -n "$p" && "$p" != "$PREFIX" && -L "$p/current" ]]; then
    printf 'the portal is installed under %s, not %s' "$p" "$PREFIX"
  fi
}

preflight() {
  say "Preflight (read-only):"
  if [[ "$(uname -s)" == Linux ]]; then pf ok os "Linux $(uname -r)"; else pf error os "Linux with systemd is required (found $(uname -s))"; fi
  if [[ "$(id -u)" -eq 0 ]]; then pf error user "run as the operator's normal account, not root (use --system for a system-level unit)"
  else pf ok user "$USER_NAME"; fi
  local t
  for t in timeout tar curl sha256sum; do
    if command -v "$t" >/dev/null 2>&1; then :; else pf error tools "missing '$t'"; fi
  done
  command -v flock >/dev/null 2>&1 || pf warn tools "flock missing: concurrent installs are not locked out"

  if find_python; then pf ok python "$PY_BASE ($PY_VERSION)"; else
    pf error python "need Python >= 3.10 (pass --python PATH)"; return 0
  fi
  if [[ "$INSTALLER" != pip ]] && find_uv; then
    INSTALLER_EFFECTIVE=uv; pf ok installer "uv ($UV_BIN)"
  elif [[ "$INSTALLER" == uv ]]; then
    pf error installer "--installer uv but uv is not on PATH"
  else
    INSTALLER_EFFECTIVE=pip
    if timeout 20 "$PY_BASE" -c 'import venv, ensurepip' </dev/null >/dev/null 2>&1; then pf ok installer "python -m venv + pip"
    else pf error installer "python venv/ensurepip missing: install the distro's python3-venv package or uv"; fi
  fi

  if [[ "$SCOPE" == system ]]; then
    if command -v systemctl >/dev/null 2>&1 && [[ -d /run/systemd/system ]]; then pf ok systemd "system manager"
    else pf error systemd "systemd is not running"; fi
    if timeout 10 sudo -n true </dev/null >/dev/null 2>&1; then pf ok sudo "passwordless sudo available for the unit files"
    else pf error sudo "--system needs passwordless sudo now (sudo -n true failed); use the default user unit instead"; fi
  else
    ensure_user_bus
    if timeout 15 systemctl --user show-environment </dev/null >/dev/null 2>&1; then pf ok systemd "user manager reachable"
    else pf error systemd "systemctl --user is not reachable (log in on a session with a user manager, or use --system)"; fi
    if [[ $NO_LINGER -eq 1 ]]; then pf warn linger "--no-linger: the service stops when you log out"
    elif [[ "$(timeout 10 loginctl show-user "$USER_NAME" -p Linger --value </dev/null 2>/dev/null)" == yes ]]; then pf ok linger "enabled (service runs without a login and after boot)"
    else pf warn linger "not enabled yet; the installer will run 'loginctl enable-linger' without prompting"; fi
  fi

  local mb; mb="$(free_mb "$PREFIX")"
  if [[ -z "$mb" ]]; then pf warn disk "could not read free space for $PREFIX"
  elif ((mb < 1024)); then pf error disk "${mb} MB free under $PREFIX (need >= 1 GB)"
  elif ((mb < 3072)); then pf warn disk "${mb} MB free under $PREFIX (3 GB recommended)"
  else pf ok disk "${mb} MB free under $PREFIX"; fi

  case "$(ip_class "${LISTEN/localhost/127.0.0.1}")" in
    invalid) pf error listen "--listen must be a literal IP address" ;;
    *) case "$LISTEN" in
         127.*|::1|localhost) pf ok listen "$LISTEN:$PORT (loopback)" ;;
         *) pf warn listen "$LISTEN:$PORT is reachable from the network; the portal requires the operator key" ;;
       esac ;;
  esac
  local pstate; pstate="$(port_state "${LISTEN/localhost/127.0.0.1}" "$PORT")"
  if [[ "$pstate" == free ]]; then pf ok port "$PORT free"
  elif unit_holds_port "$PORT"; then pf ok port "$PORT in use by the running $SERVICE service"
  else pf error port "$PORT is already in use by another program$([[ -n "${pstate#busy}" ]] && printf ' (listening on%s)' "${pstate#busy}") (pick --port)"; fi
  local reloc; reloc="$(relocation_problem)"
  if [[ -n "$reloc" ]]; then pf error install "$reloc; to change that, run --uninstall first, then install again"; fi

  if [[ "$MODE" == anvil ]]; then
    if [[ -n "$ROBOT_HOST" ]]; then
      case "$(ip_class "$ROBOT_HOST")" in
        ok) if robot_probe "$ROBOT_HOST" 8026; then pf ok robot "$ROBOT_HOST:8026 answers (anvil-web)"
            elif robot_probe "$ROBOT_HOST" 9090; then pf ok robot "$ROBOT_HOST:9090 answers (legacy rosbridge)"
            else pf warn robot "$ROBOT_HOST answers on neither 8026 (anvil-web) nor 9090 (rosbridge) now; robot off or not on this VLAN? The portal guides first connection"; fi ;;
        public) pf error robot "--host $ROBOT_HOST is not a private address; the robot must be on a private VLAN" ;;
        *) pf error robot "--host must be a literal IP address (got '$ROBOT_HOST')" ;;
      esac
    elif [[ $SCAN -eq 1 ]]; then pf ok robot "doctor will scan this host's local network (--scan)"
    else pf warn robot "no --host: the doctor uses saved bench.json, else the portal guides first connection"; fi
  else
    pf ok mode "$MODE (simulation$([[ "$PREVIEW" == 1 ]] && printf ', preview'))"
  fi

  case "$SOURCE_KIND" in
    local)
      if [[ -f "$SOURCE/pyproject.toml" && -d "$SOURCE/openyam_bench" ]]; then pf ok source "checkout $SOURCE"
        check_source_extras "$SOURCE/pyproject.toml"
        [[ -d "$SOURCE/openyam_bench/portal" ]] || pf warn source "this checkout has no openyam_bench/portal yet"
      else pf error source "$SOURCE is not an openyam-bench checkout (no pyproject.toml/openyam_bench)"; fi ;;
    archive)
      if [[ "$SOURCE" == https://* ]]; then
        if curl_get "$SOURCE" /dev/null --range 0-0 --retry 0 --max-time 30; then pf ok source "archive $(redact_url "$SOURCE") reachable"
        else pf error source "archive $(redact_url "$SOURCE") not reachable"; fi
      elif [[ -f "$SOURCE" ]]; then pf ok source "archive file $SOURCE"
      else pf error source "archive file $SOURCE not found"; fi ;;
    github)
      if ! command -v gh >/dev/null 2>&1; then pf error source "gh (GitHub CLI) not installed; use --archive or --source"
      elif ! timeout 30 gh auth status --hostname github.com </dev/null >/dev/null 2>&1; then pf error source "gh is not signed in (gh auth login), or use --archive"
      elif ! timeout 30 gh api "repos/$SOURCE" --jq .full_name </dev/null >/dev/null 2>&1; then pf error source "no access to github.com/$SOURCE with this gh account"
      else pf ok source "github.com/$SOURCE@$REF via gh"; fi ;;
  esac

  secrets_preflight

  local cur; cur="$(current_release)"
  if [[ -n "$cur" ]]; then pf ok existing "release $(basename "$cur") installed; this is an update"; else pf ok existing "fresh install"; fi
  if [[ -f "$ROOT/operator.key" ]]; then pf ok data "$ROOT (operator key and recordings kept)"; else pf ok data "$ROOT"; fi
  say "Preflight: $PF_ERRORS error(s), $PF_WARNINGS warning(s)"
}

# ---------------------------------------------------------------------------------------------
# secrets.env: systemd reads it (EnvironmentFile=-, optional). Checked without printing any value.
# ---------------------------------------------------------------------------------------------
SECRETS_FIX=0
secrets_state() { # prints missing|link|foreign|notfile|open|ok
  if [[ -L "$SECRETS" ]]; then printf link
  elif [[ ! -e "$SECRETS" ]]; then printf missing
  elif [[ ! -f "$SECRETS" ]]; then printf notfile
  elif [[ ! -O "$SECRETS" ]]; then printf foreign
  elif (( 8#$(stat -c %a "$SECRETS" 2>/dev/null || echo 777) & 8#077 )); then printf open
  else printf ok; fi
}

secrets_has_key() { grep -Eq '^[[:space:]]*JANE_LLM_API_KEY=[^[:space:]]' "$SECRETS" 2>/dev/null; }

secrets_preflight() {
  case "$(secrets_state)" in
    missing) pf ok jane-key "no $SECRETS: Jane answers from her fast layer only (optional: openyam-portal jane-key set)"; return 0 ;;
    link) pf error jane-key "$SECRETS is a symlink; make it a regular file owned by you (mode 0600)"; return 0 ;;
    notfile) pf error jane-key "$SECRETS is not a regular file"; return 0 ;;
    foreign) pf error jane-key "$SECRETS is not owned by $USER_NAME; recreate it as yours (mode 0600)"; return 0 ;;
    open) SECRETS_FIX=1; pf warn jane-key "$SECRETS is readable by others; the installer sets it to 0600" ;;
  esac
  if secrets_has_key; then
    pf ok jane-key "JANE_LLM_API_KEY set in $SECRETS (loaded by systemd, value not shown)"
    if [[ "$PREVIEW" == 1 ]]; then pf warn jane-key "preview has no operator key: anyone who reaches it can make Jane's model calls with this key"; fi
  else
    pf ok jane-key "$SECRETS has no JANE_LLM_API_KEY: Jane answers from her fast layer only"
  fi
}

wanted_extras() {
  local e="portal"
  [[ "$MODE" == mujoco ]] && e="$e,twin"
  [[ -n "$EXTRAS_USER" ]] && e="$e,$EXTRAS_USER"
  printf '%s' "$e" | tr ',' '\n' | awk 'NF && !seen[$0]++' | paste -sd, -
}

check_source_extras() { # warn about extras the source does not define (yet)
  local have e
  have=" $(pyproject_extras "$1") "
  for e in $(wanted_extras | tr ',' ' '); do
    [[ "$have" == *" $e "* ]] || pf warn extras "pyproject.toml has no [$e] extra yet; dependencies may be missing"
  done
}

# curl wrapper: never prompts, bounded, sends OPENYAM_ARCHIVE_TOKEN only via stdin config.
curl_get() { # curl_get URL OUTFILE [extra curl args...]
  local url="$1" out="$2"; shift 2
  local args=(-fsSL --proto '=https' --tlsv1.2 --connect-timeout 10 --retry 2 --max-time 1800 -o "$out" "$@")
  if [[ -n "${OPENYAM_ARCHIVE_TOKEN:-}" ]]; then
    printf 'header = "Authorization: Bearer %s"\n' "$OPENYAM_ARCHIVE_TOKEN" | timeout 1900 curl -K - "${args[@]}" "$url"
  else
    timeout 1900 curl "${args[@]}" "$url" </dev/null
  fi
}

# ---------------------------------------------------------------------------------------------
# source -> release directory
# ---------------------------------------------------------------------------------------------
# Copy a checkout or extract an archive into a new release dir, leaving out VCS data, local
# environments and large media. Archive members are checked: no absolute paths, no "..", no
# links that leave the tree, regular files/dirs/symlinks only. One top-level dir is stripped.
tree_tool() { # tree_tool copy|extract SRC DST
  "$PY_BASE" - "$@" <<'PY'
import os, shutil, sys, tarfile

mode, src, dst = sys.argv[1:4]
TOP = {".git", ".venv", "venv", "renders", "site", "tmp", "node_modules"}
ANY = {"__pycache__", ".pytest_cache", ".mypy_cache", ".ruff_cache", ".git", "node_modules"}

def skip(parts):
    if not parts:
        return False
    if parts[0] in TOP:
        return True
    if any(p in ANY or p.endswith(".egg-info") for p in parts):
        return True
    return parts[-1].endswith(".pyc")

if mode == "copy":
    def ignore(d, names):
        rel = os.path.relpath(d, src)
        parts = [] if rel == "." else rel.split(os.sep)
        return {n for n in names if skip(parts + [n])}
    shutil.copytree(src, dst, symlinks=True, ignore=ignore)
    sys.exit(0)

tf = tarfile.open(src, "r:*")
members = tf.getmembers()
def parts_of(name):
    return [p for p in name.split("/") if p not in ("", ".")]
tops = {parts_of(m.name)[0] for m in members if parts_of(m.name)}
strip = 1 if len(tops) == 1 and any(len(parts_of(m.name)) > 1 for m in members) else 0
chosen = []
for m in members:
    if m.name.startswith("/") or ".." in m.name.split("/"):
        sys.exit("unsafe archive member: %r" % m.name)
    if not (m.isfile() or m.isdir() or m.issym() or m.islnk()):
        sys.exit("unsupported archive member type: %r" % m.name)
    parts = parts_of(m.name)[strip:]
    if not parts or skip(parts):
        continue
    if m.issym():
        target = os.path.normpath(os.path.join(os.path.dirname("/".join(parts)), m.linkname))
        if m.linkname.startswith("/") or target == ".." or target.startswith("../"):
            sys.exit("archive symlink leaves the tree: %r" % m.name)
    if m.islnk():
        lparts = parts_of(m.linkname)[strip:]
        if not lparts or ".." in lparts:
            sys.exit("unsafe hard link: %r" % m.name)
        m.linkname = "/".join(lparts)
    m.name = "/".join(parts)
    chosen.append(m)
os.makedirs(dst)
if hasattr(tarfile, "data_filter"):
    tf.extractall(dst, members=chosen, filter="data")
else:
    tf.extractall(dst, members=chosen)
if not os.path.isfile(os.path.join(dst, "pyproject.toml")):
    sys.exit("archive has no pyproject.toml at its top level")
PY
}

sha256_of() { sha256sum "$1" | awk '{print $1}'; }

SRC_REV="" SRC_DESC="" SRC_SHA256=""
fetch_source() { # populate $1 (must not exist)
  local rel="$1" tmp
  case "$SOURCE_KIND" in
    local)
      SRC_REV="local"
      if command -v git >/dev/null 2>&1 && timeout 20 git -C "$SOURCE" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
        SRC_REV="$(timeout 20 git -C "$SOURCE" rev-parse --short=12 HEAD 2>/dev/null || echo local)"
        [[ -z "$(timeout 60 git -C "$SOURCE" status --porcelain --untracked-files=no 2>/dev/null)" ]] || SRC_REV="$SRC_REV-dirty"
      fi
      SRC_DESC="checkout $SOURCE ($SRC_REV)"
      info "copying $SRC_DESC"
      tree_tool copy "$SOURCE" "$rel" ;;
    archive)
      local want="$A_SHA256" file="$SOURCE"
      if [[ "$SOURCE" == https://* ]]; then
        tmp="$PREFIX/.download-$$.tar.gz"; CLEANUP+=("$tmp" "$tmp.sha256")
        info "downloading $(redact_url "$SOURCE")"
        curl_get "$SOURCE" "$tmp" || die "download failed: $(redact_url "$SOURCE")"
        if [[ -z "$want" ]]; then
          curl_get "$SOURCE.sha256" "$tmp.sha256" --retry 0 --max-time 60 \
            || die "no checksum at $(redact_url "$SOURCE").sha256 (serve it next to the archive, or pass --sha256)"
          want="$(awk 'NR==1 {print $1}' "$tmp.sha256")"
        fi
        file="$tmp"
      elif [[ -z "$want" && -f "$SOURCE.sha256" ]]; then
        want="$(awk 'NR==1 {print $1}' "$SOURCE.sha256")"
      fi
      SRC_SHA256="$(sha256_of "$file")"
      if [[ -n "$want" ]]; then
        [[ "${want,,}" == "$SRC_SHA256" ]] || die "archive checksum mismatch (expected $want, got $SRC_SHA256)"
        info "archive checksum verified ($SRC_SHA256)"
      else
        warn "local archive has no .sha256 next to it and no --sha256: not verified"
      fi
      SRC_REV="${SRC_SHA256:0:12}"
      SRC_DESC="archive $(redact_url "$SOURCE") (sha256 $SRC_SHA256)"
      tree_tool extract "$file" "$rel" || die "could not unpack the archive"
      # build-archive.sh records the commit it packed
      if [[ -f "$rel/SOURCE_REVISION" ]] && [[ "$(head -n1 "$rel/SOURCE_REVISION")" =~ ^[0-9a-f]{40}$ ]]; then
        SRC_REV="$(head -c 12 "$rel/SOURCE_REVISION")"
        SRC_DESC="$SRC_DESC, commit $(head -n1 "$rel/SOURCE_REVISION")"
      fi ;;
    github)
      local sha
      sha="$(timeout 60 gh api "repos/$SOURCE/commits/$REF" --jq .sha 2>/dev/null)" || die "cannot resolve $SOURCE@$REF with gh"
      [[ "$sha" =~ ^[0-9a-f]{40}$ ]] || die "unexpected commit id from gh: $sha"
      tmp="$PREFIX/.download-$$.tar.gz"; CLEANUP+=("$tmp")
      info "downloading github.com/$SOURCE@${sha:0:12}"
      timeout 1800 gh api "repos/$SOURCE/tarball/$sha" >"$tmp" 2>>"${LOG_FILE:-/dev/null}" || die "gh tarball download failed"
      SRC_REV="${sha:0:12}" SRC_DESC="github.com/$SOURCE@$REF ($sha)"
      tree_tool extract "$tmp" "$rel" || die "could not unpack the GitHub tarball" ;;
  esac
}

# ---------------------------------------------------------------------------------------------
# python environment
# ---------------------------------------------------------------------------------------------
install_deps() { # install_deps RELEASE_DIR
  local rel="$1" venv="$1/.venv" have want e extras="" args=()
  have=" $(pyproject_extras "$rel/pyproject.toml") "
  for e in $(wanted_extras | tr ',' ' '); do
    if [[ "$have" == *" $e "* ]]; then extras="${extras:+$extras,}$e"; else warn "source has no [$e] extra; skipping it"; fi
  done
  want="$rel"; [[ -n "$extras" ]] && want="${rel}[${extras}]"
  [[ -n "$INDEX_URL" ]] && args+=(--index-url "$INDEX_URL")
  [[ -n "$FIND_LINKS" ]] && args+=(--find-links "$FIND_LINKS")
  [[ -d "$rel/wheels" ]] && args+=(--find-links "$rel/wheels")
  [[ "$OFFLINE" == 1 ]] && args+=(--no-index)
  info "creating Python environment ($INSTALLER_EFFECTIVE, Python $PY_VERSION), extras: ${extras:-none}"
  if [[ "$INSTALLER_EFFECTIVE" == uv ]]; then
    timeout 600 "$UV_BIN" venv --quiet --python "$PY_BASE" "$venv" >>"$LOG_FILE" 2>&1 || die "uv venv failed (see $LOG_FILE)"
    timeout 3600 "$UV_BIN" pip install --python "$venv/bin/python" "${args[@]}" -e "$want" >>"$LOG_FILE" 2>&1 \
      || die "dependency install failed (see $LOG_FILE)"
  else
    timeout 600 "$PY_BASE" -m venv "$venv" >>"$LOG_FILE" 2>&1 || die "python -m venv failed (see $LOG_FILE)"
    timeout 3600 "$venv/bin/python" -m pip install --no-input "${args[@]}" -e "$want" >>"$LOG_FILE" 2>&1 \
      || die "dependency install failed (see $LOG_FILE)"
  fi
  info "smoke test: python -m openyam_bench.portal --help"
  (cd "$rel" && timeout 120 "$venv/bin/python" -m openyam_bench.portal --help) >>"$LOG_FILE" 2>&1 \
    || die "the new release cannot start the portal (python -m openyam_bench.portal --help failed; see $LOG_FILE)"
  if [[ "$MODE" == mujoco ]]; then
    (cd "$rel" && timeout 120 "$venv/bin/python" -c 'import mujoco') >>"$LOG_FILE" 2>&1 \
      || die "mujoco is not importable in the new release (see $LOG_FILE)"
  fi
}

# ---------------------------------------------------------------------------------------------
# read-only doctor (anvil mode). It never commands motion. With --host/--scan it may write
# root/bench.json atomically (the doctor's --fix) so the portal knows the robot target.
# ---------------------------------------------------------------------------------------------
# Only a --host/--scan given on THIS run is applied (--fix): updates never overwrite a target the
# operator later chose in the portal; without them the doctor just reads the saved bench.json.
doctor_args() {
  DOCTOR_ARGS=(--config "$ROOT/bench.json" --json)
  [[ -n "$A_HOST" && "$MODE" == anvil ]] && DOCTOR_ARGS+=(--host "$A_HOST")
  [[ $SCAN -eq 1 ]] && DOCTOR_ARGS+=(--scan)
  if [[ -n "$A_HOST" || $SCAN -eq 1 ]]; then DOCTOR_ARGS+=(--fix); fi
  return 0
}

run_doctor() { # run_doctor RELEASE_DIR
  local rel="$1" py="$1/.venv/bin/python" out
  [[ "$MODE" == anvil && "$PREVIEW" != 1 ]] || return 0
  if [[ $SKIP_DOCTOR -eq 1 ]]; then info "doctor skipped (--skip-doctor)"; return 0; fi
  if ! (cd "$rel" && timeout 60 "$py" -c 'import importlib.util as u, sys; sys.exit(u.find_spec("openyam_bench.doctor") is None)') >/dev/null 2>&1; then
    warn "this release has no openyam_bench.doctor; skipping the preflight doctor"; return 0
  fi
  doctor_args
  info "doctor (read-only, no motion): python -m openyam_bench.doctor ${DOCTOR_ARGS[*]}"
  out="$(cd "$rel" && timeout 240 "$py" -m openyam_bench.doctor "${DOCTOR_ARGS[@]}" 2>>"$LOG_FILE")" || true
  if [[ -z "$out" ]]; then warn "doctor produced no result (see $LOG_FILE); the portal guides first connection"; return 0; fi
  (umask 077; printf '%s\n' "$out" >"$STATE_DIR/doctor-last.json")
  printf '%s' "$out" | "$PY_BASE" -c '
import json, sys
try:
    d = json.load(sys.stdin)
except ValueError:
    print("  doctor: unreadable output"); sys.exit(0)
arms = d.get("arms") or {}
print("  doctor: ready=%s host=%s arms left=%s right=%s" % (d.get("ready"), d.get("host"), arms.get("left"), arms.get("right")))
for c in d.get("checks") or []:
    if c.get("status") != "ok":
        print("    %-5s %s: %s" % (c.get("status"), c.get("name"), c.get("detail")))
' >&2 || true
  _tolog "doctor result saved to $STATE_DIR/doctor-last.json"
}

ensure_root() {
  install -d -m 0700 "$ROOT"
  if [[ "$PREVIEW" != 1 && ! -s "$ROOT/operator.key" ]]; then
    (umask 077; "$PY_BASE" -c 'import secrets; print(secrets.token_urlsafe(32))' >"$ROOT/.operator.key.tmp")
    mv -f "$ROOT/.operator.key.tmp" "$ROOT/operator.key"
    info "created a new operator key in $ROOT/operator.key"
  fi
  [[ -f "$ROOT/operator.key" ]] && chmod 0600 "$ROOT/operator.key"
  return 0
}

# ---------------------------------------------------------------------------------------------
# config and units
# ---------------------------------------------------------------------------------------------
atomic_write() { # atomic_write PATH MODE  (content on stdin); non-zero on failure
  local dst="$1" mode="$2" tmp
  install -d "$(dirname "$dst")" || return 1
  tmp="$(mktemp "$(dirname "$dst")/.$(basename "$dst").XXXXXX")" || return 1
  if cat >"$tmp" && chmod "$mode" "$tmp" && mv -f "$tmp" "$dst"; then return 0; fi
  rm -f -- "$tmp"
  return 1
}

render_config() {
  cat <<EOF
# OpenYAM bench portal installer settings (written by portal/install.sh; rerun it to change them).
OPENYAM_MODE=$MODE
OPENYAM_PREVIEW=$PREVIEW
OPENYAM_ROBOT_HOST=$ROBOT_HOST
OPENYAM_LISTEN=$LISTEN
OPENYAM_PORT=$PORT
OPENYAM_ROOT=$ROOT
OPENYAM_PREFIX=$PREFIX
OPENYAM_SCOPE=$SCOPE
OPENYAM_SOURCE_KIND=$SOURCE_KIND
OPENYAM_SOURCE=$SOURCE
OPENYAM_REF=$REF
OPENYAM_PYTHON=$PY_REQ
OPENYAM_INSTALLER=$INSTALLER
OPENYAM_INDEX_URL=$INDEX_URL
OPENYAM_FIND_LINKS=$FIND_LINKS
OPENYAM_OFFLINE=$OFFLINE
OPENYAM_EXTRAS=$EXTRAS_USER
EOF
}

exec_start() {
  local s="$PREFIX/current/.venv/bin/python -m openyam_bench.portal --mode $MODE"
  [[ "$PREVIEW" == 1 ]] && s="$s --preview"
  s="$s --host $LISTEN --port $PORT --root $ROOT"
  [[ "$PREVIEW" == 1 ]] || s="$s --token-file $ROOT/operator.key"
  printf '%s' "$s"
}

render_service() {
  printf '# Generated by openyam-bench portal/install.sh (%s). Rerun the installer to change it.\n' "$VERSION_TAG"
  printf '[Unit]\nDescription=OpenYAM bench portal (%s mode)\nDocumentation=../docs/index.md\n' "$MODE"
  if [[ "$SCOPE" == system ]]; then printf 'After=network-online.target\nWants=network-online.target\n'; fi
  printf 'StartLimitIntervalSec=0\n\n[Service]\nType=simple\n'
  if [[ "$SCOPE" == system ]]; then printf 'User=%s\nGroup=%s\n' "$USER_NAME" "$GROUP_NAME"; fi
  printf 'WorkingDirectory=%s\n' "$ROOT"
  printf 'Environment=PYTHONUNBUFFERED=1\n'
  printf 'EnvironmentFile=-%s\n' "$SECRETS"
  printf 'ExecStart=%s\n' "$(exec_start)"
  printf 'Restart=always\nRestartSec=3\nTimeoutStopSec=30\nKillMode=mixed\n'
  printf 'NoNewPrivileges=yes\nUMask=0077\nLimitCORE=0\nSyslogIdentifier=%s\n' "$SERVICE"
  if [[ "$SCOPE" == system ]]; then printf 'PrivateTmp=yes\nProtectSystem=full\n'; fi
  printf '\n[Install]\nWantedBy=%s\n' "$([[ "$SCOPE" == system ]] && echo multi-user.target || echo default.target)"
}

render_health_service() {
  local scflag="systemctl"; [[ "$SCOPE" == user ]] && scflag="systemctl --user"
  printf '# Generated by openyam-bench portal/install.sh (%s).\n' "$VERSION_TAG"
  printf '[Unit]\nDescription=OpenYAM bench portal health check (restart after 3 failed /healthz probes)\n\n'
  printf '[Service]\nType=oneshot\n'
  printf "ExecStart=/bin/sh -c '%s is-active --quiet %s.service || exit 0; for i in 1 2 3; do curl -fsS --max-time 5 -o /dev/null %s/healthz && exit 0; sleep 10; done; echo \"%s: /healthz failed 3 times, restarting\"; %s restart %s.service'\n" \
    "$scflag" "$SERVICE" "$(base_url)" "$SERVICE" "$scflag" "$SERVICE"
}

render_health_timer() {
  printf '# Generated by openyam-bench portal/install.sh (%s).\n' "$VERSION_TAG"
  printf '[Unit]\nDescription=Periodic OpenYAM bench portal health check\n\n'
  printf '[Timer]\nOnBootSec=3min\nOnUnitActiveSec=1min\nAccuracySec=15s\n\n[Install]\nWantedBy=timers.target\n'
}

unit_dir() { if [[ "$SCOPE" == system ]]; then printf '%s' "$SYSTEM_UNIT_DIR"; else printf '%s' "$USER_UNIT_DIR"; fi; }

write_unit() { # write_unit NAME (content on stdin); non-zero on failure (also used while rolling back)
  local name="$1" tmp rc=0
  if [[ "$SCOPE" == system ]]; then
    tmp="$(mktemp)" || return 1
    { cat >"$tmp" && timeout 30 sudo -n install -m 0644 -o root -g root "$tmp" "$SYSTEM_UNIT_DIR/$name" </dev/null; } || rc=1
    rm -f -- "$tmp"
    return $rc
  fi
  atomic_write "$USER_UNIT_DIR/$name" 0644
}

remove_unit() { # remove_unit NAME
  if [[ "$SCOPE" == system ]]; then
    [[ ! -e "$SYSTEM_UNIT_DIR/$1" ]] || timeout 30 sudo -n rm -f "$SYSTEM_UNIT_DIR/$1" </dev/null
  else
    rm -f -- "$USER_UNIT_DIR/$1"
  fi
}

write_units() {
  render_service | write_unit "$SERVICE.service" || die "could not write $(unit_dir)/$SERVICE.service"
  render_health_service | write_unit "$HEALTH.service" || die "could not write $(unit_dir)/$HEALTH.service"
  render_health_timer | write_unit "$HEALTH.timer" || die "could not write $(unit_dir)/$HEALTH.timer"
}

ensure_linger() {
  [[ "$SCOPE" == user && $NO_LINGER -eq 0 ]] || return 0
  [[ "$(timeout 10 loginctl show-user "$USER_NAME" -p Linger --value 2>/dev/null)" == yes ]] && return 0
  if timeout 20 loginctl enable-linger --no-ask-password "$USER_NAME" >/dev/null 2>&1 \
     && [[ "$(timeout 10 loginctl show-user "$USER_NAME" -p Linger --value 2>/dev/null)" == yes ]]; then
    info "lingering enabled: the portal keeps running after logout and starts at boot"
  else
    warn "could not enable lingering without a password; the portal stops at logout until an admin runs: sudo loginctl enable-linger $USER_NAME"
  fi
}

install_ops_cli() {
  local cli="$PREFIX/current/portal/ops/openyam-portal"
  [[ -f "$cli" ]] || return 0
  install -d "$BIN_DIR"
  ln -sfn "$cli" "$BIN_DIR/.openyam-portal.tmp" && mv -Tf "$BIN_DIR/.openyam-portal.tmp" "$BIN_DIR/openyam-portal"
}

# ---------------------------------------------------------------------------------------------
# running-portal safety: never restart under an armed, busy or recording portal unless --force
# ---------------------------------------------------------------------------------------------
portal_idle_check() { # portal_idle_check BASE KEYFILE -> exit 0 idle, 3 active (reasons on stdout), 2 unknown
  "$PY_BASE" - "$1" "$2" <<'PY'
import json, os, sys, urllib.request
base, keyfile = sys.argv[1], sys.argv[2]
try:
    headers = {"Origin": base}
    if keyfile and os.path.isfile(keyfile):
        with open(keyfile, encoding="utf-8") as f:
            key = f.read().strip()
        req = urllib.request.Request(base + "/api/login", data=json.dumps({"key": key}).encode(), method="POST",
                                     headers={"Content-Type": "application/json", "Origin": base})
        with urllib.request.urlopen(req, timeout=5) as r:
            cookies = r.headers.get_all("Set-Cookie") or []
        if cookies:
            headers["Cookie"] = "; ".join(c.split(";", 1)[0] for c in cookies)
    with urllib.request.urlopen(urllib.request.Request(base + "/api/state", headers=headers), timeout=5) as r:
        st = json.load(r)
except Exception as exc:  # the message may carry URLs; print only the type
    print("portal state unreadable (%s)" % type(exc).__name__)
    sys.exit(2)
reasons = []
if st.get("armed"):
    reasons.append("arms are armed")
if st.get("busy"):
    reasons.append("a command or task is running")
session = st.get("session") or {}
if session.get("status") in ("recording", "saving", "recovering"):
    reasons.append("recording session is %s" % session.get("status"))
job = (st.get("jane") or {}).get("job") or {}
if job.get("status") == "running":
    reasons.append("Jane task %s is running" % job.get("task"))
print("; ".join(reasons))
sys.exit(3 if reasons else 0)
PY
}

require_idle() { # require_idle WHAT
  service_active || return 0
  if [[ $FORCE -eq 1 ]]; then warn "--force: not checking whether the running portal is idle"; return 0; fi
  # ask the portal that runs now (its installed unit's port and key), not the one this run would install
  running_target
  local out rc=0
  out="$(portal_idle_check "$RUN_BASE" "$RUN_KEY")" || rc=$?
  case $rc in
    0) info "running portal is idle (disarmed, no task, not recording)" ;;
    3) die "the running portal is busy: $out. Stop, disarm and finish recording first, or pass --force to $1 anyway" ;;
    *) warn "$out; continuing (the portal never resumes motion after a restart)" ;;
  esac
}

wait_healthy() {
  local deadline=$((SECONDS + HEALTH_TIMEOUT))
  while ((SECONDS < deadline)); do
    if healthz_once; then return 0; fi
    sleep 2
  done
  return 1
}

switch_link() { # switch_link NAME TARGET  (atomic symlink replace inside PREFIX)
  ln -sfn "$2" "$PREFIX/.$1.tmp" && mv -Tf "$PREFIX/.$1.tmp" "$PREFIX/$1"
}

prune_releases() {
  local cur prev d n=0
  cur="$(readlink -f "$PREFIX/current" 2>/dev/null || true)"
  prev="$(readlink -f "$PREFIX/previous" 2>/dev/null || true)"
  while IFS= read -r d; do
    [[ -n "$d" ]] || continue
    if [[ ! -f "$d/RELEASE.json" ]]; then [[ "$d" == "$BUILDING" ]] || rm -rf -- "$d"; continue; fi
    if [[ "$d" == "$cur" || "$d" == "$prev" ]] || ((n < KEEP)); then n=$((n + 1)); continue; fi
    info "removing old release $(basename "$d")"
    rm -rf -- "$d"
  done < <(find "$PREFIX/releases" -mindepth 1 -maxdepth 1 -type d ! -name '.*' 2>/dev/null | sort -r)
}

print_link() {
  if [[ $NO_LINK -eq 1 ]]; then info "operator link not printed (--no-link); show it later with: openyam-portal link"; return 0; fi
  if [[ "$PREVIEW" == 1 ]]; then printf '\nOpen the portal: %s/\n\n' "$(base_url)"; return 0; fi
  [[ -s "$ROOT/operator.key" ]] || { warn "no operator key at $ROOT/operator.key"; return 0; }
  local key; key="$(head -n1 "$ROOT/operator.key")"
  # stdout only: never written to the install log or the journal.
  printf '\nOpen the portal on this machine (private link, it carries the operator key):\n  %s/#key=%s\n\n' "$(base_url)" "$key"
  _tolog "operator link printed to the terminal (key not logged)"
}

write_release_json() { # write_release_json DIR ID
  "$PY_BASE" - "$1/RELEASE.json" "$2" "$SOURCE_KIND" "$(redact_url "$SOURCE")" "$REF" "$SRC_REV" "$SRC_SHA256" \
    "$MODE" "$PY_VERSION" "$VERSION_TAG" <<'PY'
import json, sys, time
path, rid, kind, src, ref, rev, sha, mode, py, tag = sys.argv[1:11]
doc = {"id": rid, "source_kind": kind, "source": src, "ref": ref or None, "revision": rev, "sha256": sha or None,
       "mode": mode, "python": py, "installer": tag, "installed_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
with open(path + ".tmp", "w", encoding="utf-8") as f:
    json.dump(doc, f, indent=2)
    f.write("\n")
import os
os.replace(path + ".tmp", path)
PY
}

acquire_lock() {
  install -d -m 0700 "$STATE_DIR"
  if command -v flock >/dev/null 2>&1; then
    exec 9>>"$STATE_DIR/install.lock"
    flock -n 9 || die "another install/update is running (lock $STATE_DIR/install.lock)"
  fi
}

# ---------------------------------------------------------------------------------------------
# transactions: an update or rollback either finishes, or puts back everything it changed. Before
# changing anything it saves portal.env, the three units, the current/previous links, the service's
# enable and run state, the health timer's state and bench.json; a failure (a release that never
# answers /healthz, or any error on the way) restores them all, reloads systemd, brings the previous
# release back up on its own port (or leaves it stopped, if it was) and removes the failed release.
# Every release also keeps the portal.env and units it was installed with (<release>/.openyam-install),
# and --rollback to it restores them.
# ---------------------------------------------------------------------------------------------
UNITS=("$SERVICE.service" "$HEALTH.service" "$HEALTH.timer")
SETTINGS_DIR=".openyam-install"
TXN_STAGE=0  # 0 none, 1 saved (only the doctor wrote), 2 settings/units/links changing, 3 service restarted
TXN_DIR="" TXN_NEW="" TXN_CUR="" TXN_PREV="" TXN_OLD="" TXN_RUN="" TXN_ENABLED="" TXN_TIMER="" TXN_CLI=0
TXN_BENCH_BEFORE="" TXN_BENCH_AFTER=""

save_settings() { # save_settings DIR: copy portal.env and the units as they are now (missing ones stay missing)
  local dir="$1" n
  { rm -rf -- "$dir" && install -d -m 0700 "$dir" "$dir/units"; } || return 1
  if [[ -f "$CONF" ]]; then install -m 0600 "$CONF" "$dir/portal.env" || return 1; fi
  for n in "${UNITS[@]}"; do
    if [[ -f "$(unit_dir)/$n" ]]; then install -m 0600 "$(unit_dir)/$n" "$dir/units/$n" || return 1; fi
  done
}

restore_settings() { # restore_settings DIR: portal.env and the units exactly as DIR holds them
  local dir="$1" n rc=0
  if [[ -f "$dir/portal.env" ]]; then atomic_write "$CONF" 0600 <"$dir/portal.env" || rc=1
  else rm -f -- "$CONF" || rc=1; fi
  for n in "${UNITS[@]}"; do
    if [[ -f "$dir/units/$n" ]]; then write_unit "$n" <"$dir/units/$n" || rc=1
    else remove_unit "$n" || rc=1; fi
  done
  return $rc
}

reload_settings() { # the restored portal.env is in force again: re-read it, ignoring this run's flags
  CFG=()
  load_config
  A_SOURCE_KIND="" A_SOURCE="" A_REF="" A_MODE="" A_HOST="" A_LISTEN="" A_PORT="" A_ROOT="" A_PYTHON=""
  A_INSTALLER="" A_INDEX="" A_FINDLINKS="" A_EXTRAS="" A_PREVIEW="" A_OFFLINE=""
  resolve_settings
}

bench_sig() { if [[ -f "$ROOT/bench.json" ]]; then sha256_of "$ROOT/bench.json"; else printf absent; fi; }

was_running() { case "$TXN_RUN" in active|activating|reloading|refreshing) return 0 ;; esac; return 1; }

txn_begin() { # txn_begin NEW_RELEASE_DIR|"": save what this run may change
  TXN_DIR="$(mktemp -d "$STATE_DIR/.txn.XXXXXX")"
  save_settings "$TXN_DIR/live" || die "could not save the current settings and units to $TXN_DIR"
  TXN_NEW="$1"
  TXN_CUR="$(current_release)"
  TXN_PREV="$(readlink "$PREFIX/previous" 2>/dev/null || true)"
  TXN_OLD=""
  if [[ -n "$TXN_CUR" && -f "$PREFIX/$TXN_CUR/RELEASE.json" ]]; then TXN_OLD="$TXN_CUR"; fi
  TXN_RUN="$(sc_ro is-active "$SERVICE.service" 2>/dev/null || true)"
  TXN_ENABLED="$(sc_ro is-enabled "$SERVICE.service" 2>/dev/null || true)"
  TXN_TIMER="$(sc_ro is-active "$HEALTH.timer" 2>/dev/null || true)"
  TXN_CLI=0
  if [[ -e "$BIN_DIR/openyam-portal" || -L "$BIN_DIR/openyam-portal" ]]; then TXN_CLI=1; fi
  TXN_BENCH_BEFORE="$(bench_sig)" TXN_BENCH_AFTER=""
  if [[ -f "$ROOT/bench.json" ]]; then cp -p "$ROOT/bench.json" "$TXN_DIR/bench.json"; fi
  TXN_STAGE=1
}

txn_note_bench() { # after the doctor: remember a bench.json it changed (put back on failure if still unchanged)
  local now; now="$(bench_sig)"
  if [[ "$now" != "$TXN_BENCH_BEFORE" ]]; then TXN_BENCH_AFTER="$now"; fi
}

txn_commit() {
  TXN_STAGE=0
  if [[ -n "$TXN_DIR" ]]; then rm -rf -- "$TXN_DIR"; fi
  TXN_DIR=""
}

# txn_rollback: undo this run. Call it only as `txn_rollback || ...` (it must never stop half way). Returns 0 when
# all is back (and healthy, if the service ran before), 1 when something could not be put back, 2 when all is
# back but /healthz does not answer.
txn_rollback() {
  local stage=$TXN_STAGE rc=0
  ((stage > 0)) || return 0
  TXN_STAGE=0
  if [[ -n "$TXN_BENCH_AFTER" && "$(bench_sig)" == "$TXN_BENCH_AFTER" ]]; then
    if [[ -f "$TXN_DIR/bench.json" ]]; then
      { cp -p "$TXN_DIR/bench.json" "$ROOT/.bench.json.restore" && mv -f "$ROOT/.bench.json.restore" "$ROOT/bench.json"; } || rc=1
    else
      rm -f -- "$ROOT/bench.json" || rc=1
    fi
    info "put $ROOT/bench.json back as it was before this run"
  fi
  if ((stage >= 2)); then
    info "restoring the previous settings ($CONF), units and release links"
    sc stop "$HEALTH.timer" >/dev/null 2>&1
    if [[ "$TXN_ENABLED" != enabled ]]; then sc disable "$SERVICE.service" >/dev/null 2>&1; fi
    restore_settings "$TXN_DIR/live" || rc=1
    if [[ -n "$TXN_CUR" ]]; then switch_link current "$TXN_CUR" || rc=1; else rm -f -- "$PREFIX/current"; fi
    if [[ -n "$TXN_PREV" ]]; then switch_link previous "$TXN_PREV" || rc=1; else rm -f -- "$PREFIX/previous"; fi
    if [[ $TXN_CLI -eq 0 && -L "$BIN_DIR/openyam-portal" && "$(readlink "$BIN_DIR/openyam-portal")" == "$PREFIX"/* ]]; then
      rm -f -- "$BIN_DIR/openyam-portal"
    fi
    sc daemon-reload || rc=1
    reload_settings
  fi
  if ((stage >= 3)); then
    if was_running && [[ -n "$TXN_OLD" ]]; then
      sc restart "$SERVICE.service" || rc=1
      if wait_healthy; then info "$(basename "$TXN_OLD") is running again: $(base_url)/healthz answers"
      else
        warn "$(basename "$TXN_OLD") is back but $(base_url)/healthz does not answer"
        ((rc)) || rc=2
      fi
    else
      sc stop "$SERVICE.service" >/dev/null 2>&1 || rc=1
      info "left $SERVICE.service stopped, as it was before this run"
    fi
  fi
  if ((stage >= 2)) && [[ "$TXN_TIMER" == active ]]; then sc start "$HEALTH.timer" || rc=1; fi
  # the failed release holds no logs (they are in the journal); never the release that runs again
  if ((stage >= 2)) && [[ -n "$TXN_NEW" && -d "$TXN_NEW" && "$TXN_NEW" != "$PREFIX/$TXN_CUR" && "$TXN_NEW" != "$PREFIX/$TXN_PREV" ]]; then
    rm -rf -- "$TXN_NEW"
    info "removed the failed release $(basename "$TXN_NEW") (its log stays in the journal)"
  fi
  rm -rf -- "$TXN_DIR"
  TXN_DIR=""
  return $rc
}

# ---------------------------------------------------------------------------------------------
# actions
# ---------------------------------------------------------------------------------------------
print_plan() {
  say ""
  say "Plan (dry run: nothing is downloaded, written, enabled or started):"
  case "$SOURCE_KIND" in
    local) plan "copy checkout $SOURCE (without .git, .venv, renders, caches)" ;;
    archive) plan "fetch archive $(redact_url "$SOURCE"), verify SHA-256, unpack safely (renders and caches left out)" ;;
    github) plan "resolve github.com/$SOURCE@$REF with gh and download that commit's tarball" ;;
  esac
  plan "into $PREFIX/releases/<UTC time>-<revision>"
  plan "create $INSTALLER_EFFECTIVE venv there with $PY_BASE and install -e '.[$(wanted_extras)]' (extras the source defines)"
  plan "smoke test: python -m openyam_bench.portal --help$([[ "$MODE" == mujoco ]] && printf ' and import mujoco')"
  if [[ "$MODE" == anvil && "$PREVIEW" != 1 && $SKIP_DOCTOR -eq 0 ]]; then
    doctor_args
    plan "doctor (read-only, no motion): python -m openyam_bench.doctor ${DOCTOR_ARGS[*]}"
  fi
  if [[ "$PREVIEW" == 1 ]]; then plan "preview: no operator key; data in $ROOT"
  else plan "keep or create the operator key $ROOT/operator.key (0600); recordings and bench.json in $ROOT stay"; fi
  if service_active; then plan "check the running portal is idle (not armed, busy or recording) before restarting"; fi
  plan "write $CONF (0600)"
  if [[ $SECRETS_FIX -eq 1 ]]; then plan "chmod 0600 $SECRETS"; fi
  plan "the service loads $SECRETS if it exists (EnvironmentFile=-; the installer never reads out or writes the key)"
  plan "write $(unit_dir)/{$SERVICE.service,$HEALTH.service,$HEALTH.timer}"
  plan "save the current $CONF and units first (restored if this run fails), and this release's copy in <release>/$SETTINGS_DIR (restored by --rollback)"
  if [[ "$SCOPE" == user && $NO_LINGER -eq 0 ]]; then plan "loginctl enable-linger --no-ask-password $USER_NAME (only if not enabled yet)"; fi
  sc daemon-reload
  sc enable "$SERVICE.service"
  plan "switch $PREFIX/current to the new release atomically (previous kept for rollback)"
  if [[ $NO_START -eq 0 ]]; then
    sc restart "$SERVICE.service"
    plan "wait up to ${HEALTH_TIMEOUT}s for $(base_url)/healthz; if it does not answer, put the previous release back with its settings, units and timer"
    sc enable --now "$HEALTH.timer"
    plan "print the local operator link once (stdout only)"
  fi
  plan "keep the newest $KEEP releases"
  say ""
  say "--- $(unit_dir)/$SERVICE.service"; render_service | sed 's/^/    /' >&2
  say "--- $(unit_dir)/$HEALTH.service"; render_health_service | sed 's/^/    /' >&2
  say "--- $(unit_dir)/$HEALTH.timer"; render_health_timer | sed 's/^/    /' >&2
  say "--- $CONF"; render_config | sed 's/^/    /' >&2
}

do_install() {
  acquire_lock
  install -d -m 0755 "$PREFIX" "$PREFIX/releases"
  local incoming="$PREFIX/releases/.incoming-$$" id rel rc
  BUILDING="$incoming"
  fetch_source "$incoming"
  id="$(date -u +%Y%m%dT%H%M%SZ)-$SRC_REV"
  local n=1 base="$id"
  while [[ -e "$PREFIX/releases/$id" ]]; do n=$((n + 1)); id="$base-$n"; done
  rel="$PREFIX/releases/$id"
  mv -T "$incoming" "$rel"
  BUILDING="$rel"
  install_deps "$rel"
  ensure_root
  txn_begin "$rel"  # from here on any failure puts back what changed (txn_rollback, also from the EXIT trap)
  run_doctor "$rel"
  txn_note_bench
  write_release_json "$rel" "$id"
  [[ -z "$TXN_CUR" ]] || require_idle update

  TXN_STAGE=2
  # releases installed by older installers have no saved settings yet: record the ones they run with now
  if [[ -n "$TXN_OLD" && ! -d "$PREFIX/$TXN_OLD/$SETTINGS_DIR" ]]; then
    save_settings "$PREFIX/$TXN_OLD/$SETTINGS_DIR" || warn "could not record the settings of $(basename "$TXN_OLD")"
  fi
  render_config | atomic_write "$CONF" 0600 || die "could not write $CONF"
  if [[ $SECRETS_FIX -eq 1 ]]; then chmod 0600 "$SECRETS"; info "set $SECRETS to mode 0600"; fi
  write_units
  save_settings "$rel/$SETTINGS_DIR" || die "could not record this release's settings in $rel/$SETTINGS_DIR"
  ensure_linger
  sc daemon-reload || die "systemctl daemon-reload failed"
  sc enable "$SERVICE.service" || die "could not enable $SERVICE.service"
  sc stop "$HEALTH.timer" >/dev/null 2>&1 || true
  switch_link current "releases/$id" || die "could not switch $PREFIX/current"
  [[ -z "$TXN_CUR" || "$TXN_CUR" == "releases/$id" ]] || switch_link previous "$TXN_CUR" || die "could not switch $PREFIX/previous"
  BUILDING=""
  install_ops_cli
  info "release $id is current ($SRC_DESC)"

  if [[ $NO_START -eq 1 ]]; then
    txn_commit
    info "--no-start: service enabled but not (re)started; start it with: openyam-portal start"
  else
    info "starting $SERVICE.service and waiting for $(base_url)/healthz"
    TXN_STAGE=3
    sc restart "$SERVICE.service" || warn "systemctl restart $SERVICE.service failed"
    if ! wait_healthy; then
      if [[ -n "$TXN_OLD" ]]; then
        warn "new release did not become healthy in ${HEALTH_TIMEOUT}s; rolling back to $(basename "$TXN_OLD") and the settings it ran with"
        rc=0
        txn_rollback || rc=$?
        case $rc in
          0) if was_running; then
               die "update failed its health check and was rolled back to $(basename "$TXN_OLD") with its settings; healthy again at $(base_url)/healthz; logs: $(journal_hint)"
             fi
             die "update failed its health check and was rolled back to $(basename "$TXN_OLD") with its settings (left stopped, as before); logs: $(journal_hint)" ;;
          2) die "update failed its health check and was rolled back to $(basename "$TXN_OLD") with its settings, but $(base_url)/healthz does not answer either; logs: $(journal_hint)" ;;
          *) die "update failed its health check; rolling back to $(basename "$TXN_OLD") hit errors (see above and $LOG_FILE); logs: $(journal_hint)" ;;
        esac
      fi
      txn_commit  # a first install has nothing to go back to: it stays installed so its logs can be read
      die "the portal did not answer $(base_url)/healthz within ${HEALTH_TIMEOUT}s; logs: $(journal_hint)"
    fi
    info "healthy: $(base_url)/healthz"
    sc enable --now "$HEALTH.timer" || die "could not enable and start $HEALTH.timer"
    txn_commit
  fi
  prune_releases
  info "installed: mode $MODE, $SCOPE unit $SERVICE.service, data $ROOT, code $PREFIX/current"
  info "manage it with: openyam-portal status|logs|link|restart|update|rollback|doctor (in $BIN_DIR)"
  [[ $NO_START -eq 1 ]] || print_link
}

journal_hint() {
  if [[ "$SCOPE" == system ]]; then printf 'journalctl -u %s -n 100' "$SERVICE"; else printf 'journalctl --user -u %s -n 100' "$SERVICE"; fi
}

relocation_guard() { # rollback/uninstall act on the installed scope and prefix only
  local reloc; reloc="$(relocation_problem)"
  [[ -z "$reloc" ]] || die "$reloc; run it without --system/--user/--prefix"
}

do_rollback() {
  acquire_lock
  find_python || die "Python >= 3.10 not found"
  ensure_user_bus
  relocation_guard
  local cur prev saved rc
  cur="$(current_release)"; prev="$(readlink "$PREFIX/previous" 2>/dev/null || true)"
  [[ -n "$prev" && -f "$PREFIX/$prev/RELEASE.json" ]] || die "no previous release to roll back to"
  saved="$PREFIX/$prev/$SETTINGS_DIR"
  if [[ $DRY_RUN -eq 1 ]]; then
    plan "switch $PREFIX/current from $(basename "$cur") to $(basename "$prev")"
    if [[ -d "$saved" ]]; then plan "restore the settings $(basename "$prev") ran with: $CONF and $(unit_dir)/{$SERVICE.service,$HEALTH.service,$HEALTH.timer}"
    else plan "keep the current settings ($(basename "$prev") was installed by an older installer and saved none)"; fi
    plan "daemon-reload, restart, wait for /healthz; if it does not answer, go back to $(basename "$cur") and its settings"
    return 0
  fi
  require_idle "roll back"
  txn_begin ""
  TXN_STAGE=2
  if [[ -n "$TXN_OLD" && ! -d "$PREFIX/$TXN_OLD/$SETTINGS_DIR" ]]; then
    save_settings "$PREFIX/$TXN_OLD/$SETTINGS_DIR" || warn "could not record the settings of $(basename "$TXN_OLD")"
  fi
  sc stop "$HEALTH.timer" >/dev/null 2>&1 || true
  if [[ -d "$saved" ]]; then
    restore_settings "$saved" || die "could not restore the settings of $(basename "$prev")"
    reload_settings
    info "restored the settings $(basename "$prev") ran with: mode $MODE, $(base_url)"
  else
    warn "$(basename "$prev") was installed by an older installer and saved no settings; keeping the current ones"
  fi
  switch_link current "$prev" || die "could not switch $PREFIX/current"
  [[ -z "$cur" ]] || switch_link previous "$cur" || die "could not switch $PREFIX/previous"
  sc daemon-reload || die "systemctl daemon-reload failed"
  TXN_STAGE=3
  sc restart "$SERVICE.service" || warn "systemctl restart $SERVICE.service failed"
  if ! wait_healthy; then
    warn "$(basename "$prev") did not become healthy in ${HEALTH_TIMEOUT}s; going back to $(basename "$cur") and its settings"
    rc=0
    txn_rollback || rc=$?
    case $rc in
      0) die "rollback to $(basename "$prev") failed its health check; still on $(basename "$cur") with its settings; logs: $(journal_hint)" ;;
      2) die "rollback to $(basename "$prev") failed its health check; back on $(basename "$cur"), but $(base_url)/healthz does not answer either; logs: $(journal_hint)" ;;
      *) die "rollback to $(basename "$prev") failed its health check, and going back to $(basename "$cur") hit errors (see above and $LOG_FILE); logs: $(journal_hint)" ;;
    esac
  fi
  if [[ "$TXN_TIMER" == active ]]; then sc start "$HEALTH.timer" || warn "could not start $HEALTH.timer again"; fi
  txn_commit
  info "rolled back to $(basename "$prev") with its settings; healthy"
  print_link
}

do_uninstall() {
  find_python || true
  ensure_user_bus
  relocation_guard
  [[ -e "$PREFIX/releases" || -L "$PREFIX/current" || ! -e "$PREFIX" ]] || die "$PREFIX does not look like a portal install; not removing it"
  if [[ $DRY_RUN -eq 1 ]]; then
    sc disable --now "$HEALTH.timer" "$SERVICE.service"
    plan "remove $(unit_dir)/{$SERVICE.service,$HEALTH.service,$HEALTH.timer}, $PREFIX and $BIN_DIR/openyam-portal"
    plan "keep $ROOT (recordings, operator key, bench.json), $CONF and $SECRETS"
    return 0
  fi
  acquire_lock
  if [[ -n "$PY_BASE" ]]; then require_idle uninstall; fi
  sc disable --now "$HEALTH.timer" >/dev/null 2>&1 || true
  sc disable --now "$SERVICE.service" >/dev/null 2>&1 || true
  local n
  for n in "${UNITS[@]}"; do remove_unit "$n" || warn "could not remove $(unit_dir)/$n"; done
  sc daemon-reload || true
  sc reset-failed "$SERVICE.service" "$HEALTH.service" >/dev/null 2>&1 || true
  if [[ -L "$BIN_DIR/openyam-portal" && "$(readlink "$BIN_DIR/openyam-portal")" == "$PREFIX"/* ]]; then rm -f "$BIN_DIR/openyam-portal"; fi
  rm -rf -- "$PREFIX"
  info "removed the service and $PREFIX"
  info "kept $ROOT (recordings, operator key, bench.json), $CONF and $SECRETS (if any); delete them yourself if you no longer need them"
  if [[ "$SCOPE" == user ]]; then info "lingering stays enabled for $USER_NAME (other user services may need it); turn it off with: loginctl disable-linger $USER_NAME"; fi
}

CLEANUP=() BUILDING=""
# shellcheck disable=SC2317  # invoked through the EXIT trap
on_exit() {
  local rc=$? f
  if ((TXN_STAGE > 0)); then
    ((rc != 0)) || rc=1  # an open transaction means this run did not finish
    if ((TXN_STAGE >= 2)); then say "[openyam-portal] stopped before finishing: putting back what this run changed"; fi
    txn_rollback || say "[openyam-portal] warning: could not put everything back (see above and ${LOG_FILE:-the output})"
  fi
  if [[ -n "$TXN_DIR" ]]; then rm -rf -- "$TXN_DIR"; fi
  for f in "${CLEANUP[@]}"; do rm -f -- "$f"; done
  if [[ -n "$BUILDING" && -d "$BUILDING" ]]; then rm -rf -- "$BUILDING"; fi
  exit "$rc"
}

main() {
  exec </dev/null
  trap on_exit EXIT
  INSTALLER_EFFECTIVE="pip"
  parse_args "$@"
  setup_paths
  load_config
  resolve_settings
  validate_settings
  if [[ $DRY_RUN -eq 0 && "$ACTION" != check ]]; then
    install -d -m 0700 "$STATE_DIR"
    LOG_FILE="$STATE_DIR/install.log"
  fi
  info "OpenYAM bench portal installer ($VERSION_TAG): $ACTION, mode $MODE, $SCOPE unit$([[ $DRY_RUN -eq 1 ]] && printf ', dry run')"
  case "$ACTION" in
    check)
      ensure_user_bus; preflight
      ((PF_ERRORS == 0)) ;;
    rollback) do_rollback ;;
    uninstall) do_uninstall ;;
    install)
      preflight
      if [[ $DRY_RUN -eq 1 ]]; then print_plan; ((PF_ERRORS == 0)) || die "preflight found $PF_ERRORS error(s)"; return 0; fi
      ((PF_ERRORS == 0)) || die "preflight found $PF_ERRORS error(s); nothing was changed"
      do_install ;;
  esac
}

main "$@"; exit $?
