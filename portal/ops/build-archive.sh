#!/usr/bin/env bash
# Build the portal's install bundle (what release.yml attaches to a GitHub Release): bench.tar.gz,
# bench.tar.gz.sha256 and install.sh.
#
#   portal/ops/build-archive.sh --out DIR [--src CHECKOUT] [--ref REF | --worktree] [--slim] [--no-jane]
#                               [--base-url https://host/path] [--python PATH]
#                               [--wheels --python-version 3.12 [--extras portal,twin]]
#
# Serve the three files from one HTTPS directory. With --base-url, the install.sh copy has the archive URL
# stamped in, so operators run:   curl -fsSL <base-url>/install.sh | bash -s -- --host <robot-ip>
# The archive is reproducible for a given commit (git archive + gzip -n). Both modes use the same rules
# (portal/ops/archive_select.py): renders/, caches, environments, credentials and logs never ship; --slim
# keeps only what an installed portal runs from (package, installer, specs, URDF/MJCF/meshes, Jane's pinned
# assets, licenses). Jane's pinned files must match MANIFEST.json; her large binaries (not in git) are left out
# unless a matching copy is in the worktree.
set -Eeuo pipefail
export GIT_TERMINAL_PROMPT=0 PIP_NO_INPUT=1

SRC="" REF="HEAD" WORKTREE=0 SLIM=0 NO_JANE=0 OUT="" BASE_URL="" WHEELS=0 PYVER="3.12" PLATFORM="manylinux_2_28_x86_64"
EXTRAS="portal" PY=""
die() { echo "build-archive: error: $*" >&2; exit 1; }
need() { [[ $# -ge 2 && -n "$2" ]] || die "$1 needs a value"; }
while [[ $# -gt 0 ]]; do
  case "$1" in
    --src) need "$@"; SRC="$2"; shift ;;
    --ref) need "$@"; REF="$2"; shift ;;
    --worktree) WORKTREE=1 ;;
    --slim) SLIM=1 ;;
    --no-jane) NO_JANE=1 ;;
    --out) need "$@"; OUT="$2"; shift ;;
    --base-url) need "$@"; BASE_URL="$2"; shift ;;
    --python) need "$@"; PY="$2"; shift ;;
    --wheels) WHEELS=1 ;;
    --python-version) need "$@"; PYVER="$2"; shift ;;
    --platform) need "$@"; PLATFORM="$2"; shift ;;
    --extras) need "$@"; EXTRAS="$2"; shift ;;
    -h|--help) sed -n '2,14p' "$0"; exit 0 ;;
    *) die "unknown option $1" ;;
  esac
  shift
done

# Any Python >= 3.8 runs the stdlib-only helpers (it need not be on PATH as python3).
find_py() {
  local c cands=()
  if [[ -n "$PY" ]]; then cands=("$PY"); else cands=(python3.12 python3.11 python3.10 python3.13 python3 python); fi
  for c in "${cands[@]}"; do
    command -v "$c" >/dev/null 2>&1 || [[ -x "$c" ]] || continue
    timeout 20 "$c" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 8) else 1)' </dev/null >/dev/null 2>&1 || continue
    PY="$(command -v "$c" 2>/dev/null || printf '%s' "$c")"
    return 0
  done
  return 1
}
find_py || die "no Python >= 3.8 found (pass --python PATH)"

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SELECT="$HERE/archive_select.py"
[[ -f "$SELECT" ]] || die "missing $SELECT"
[[ -n "$SRC" ]] || SRC="$(cd "$HERE/../.." && pwd)"
SRC="$(cd "$SRC" && pwd)"
[[ -f "$SRC/pyproject.toml" && -f "$SRC/portal/install.sh" ]] || die "$SRC is not an openyam-bench checkout with portal/install.sh"
[[ -n "$OUT" ]] || die "--out DIR is required"
[[ "$REF" =~ ^[A-Za-z0-9._/~^-]+$ ]] || die "--ref has unexpected characters"
[[ "$EXTRAS" =~ ^[a-z0-9_,-]+$ ]] || die "--extras must be a comma separated list"
if [[ -n "$BASE_URL" ]]; then
  [[ "$BASE_URL" =~ ^https://[A-Za-z0-9.-]+(:[0-9]+)?(/[A-Za-z0-9._~/-]*)?$ ]] || die "--base-url must be a plain https URL"
  BASE_URL="${BASE_URL%/}"
fi
mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"
STAGE="$(mktemp -d "${TMPDIR:-/tmp}/openyam-archive.XXXXXX")"
trap 'rm -rf -- "$STAGE"' EXIT

SEL_ARGS=()
[[ $SLIM -eq 0 ]] || SEL_ARGS+=(--slim)
[[ $NO_JANE -eq 0 ]] || SEL_ARGS+=(--no-jane)
TREE="$STAGE/openyam-bench"
if [[ $WORKTREE -eq 1 ]]; then
  # Working tree as it is (includes uncommitted files), with the same rules as a commit.
  "$PY" "$SELECT" copy "$SRC" "$TREE" "${SEL_ARGS[@]}"
  REV="worktree"
else
  timeout 60 git -C "$SRC" rev-parse --verify --quiet "$REF^{commit}" >/dev/null || die "unknown git ref $REF"
  REV="$(timeout 30 git -C "$SRC" rev-parse "$REF^{commit}")"
  timeout 30 git -C "$SRC" cat-file -e "$REV:portal/install.sh" 2>/dev/null \
    || die "$REF ($REV) has no portal/install.sh committed; commit it first or use --worktree"
  mkdir -p "$TREE"
  timeout 600 git -C "$SRC" archive --format=tar "$REV" -- . ':(exclude)renders' | tar -C "$TREE" -xf -
  "$PY" "$SELECT" prune "$TREE" "${SEL_ARGS[@]}"
fi
[[ -f "$TREE/portal/install.sh" && -f "$TREE/pyproject.toml" ]] || die "the selection lost portal/install.sh or pyproject.toml"
[[ $NO_JANE -eq 1 ]] || "$PY" "$SELECT" jane "$TREE" "$SRC"
printf '%s\n' "$REV" >"$TREE/SOURCE_REVISION"

if [[ $WHEELS -eq 1 ]]; then
  # Wheelhouse for hosts without a package index: install.sh uses wheels/ automatically.
  command -v uv >/dev/null 2>&1 || die "--wheels needs uv"
  extra_args=()
  IFS=',' read -r -a ex <<<"$EXTRAS"
  for e in "${ex[@]}"; do extra_args+=(--extra "$e"); done
  timeout 900 uv pip compile --quiet --python-version "$PYVER" --python-platform "x86_64-manylinux_2_28" \
    "${extra_args[@]}" "$TREE/pyproject.toml" -o "$STAGE/requirements.txt"
  printf 'setuptools>=68\nwheel\n' >>"$STAGE/requirements.txt"
  timeout 1800 "$PY" -m pip download --quiet --only-binary=:all: --implementation cp \
    --python-version "$PYVER" --platform "$PLATFORM" --platform manylinux2014_x86_64 --platform linux_x86_64 \
    -r "$STAGE/requirements.txt" -d "$TREE/wheels"
fi

# Never ship a configured model API key or archive token, whatever file it hides in.
"$PY" "$SELECT" scan "$TREE"

# Reproducible tarball: sorted names, fixed owner and mtime, gzip without name/time.
(cd "$STAGE" && tar --sort=name --owner=0 --group=0 --numeric-owner --mtime='@0' -cf - openyam-bench) \
  | gzip -n -9 >"$STAGE/bench.tar.gz"
(cd "$STAGE" && sha256sum bench.tar.gz >bench.tar.gz.sha256)

"$PY" - "$TREE/portal/install.sh" "$STAGE/install.sh" "$BASE_URL" <<'PY'
import re, sys
src, dst, base = sys.argv[1:4]
text = open(src, encoding="utf-8").read()
if base:
    line = 'OPENYAM_DEFAULT_ARCHIVE_URL="${OPENYAM_ARCHIVE_URL:-%s/bench.tar.gz}"' % base
    text, n = re.subn(r'^OPENYAM_DEFAULT_ARCHIVE_URL=.*$', lambda m: line, text, count=1, flags=re.M)
    if n != 1:
        sys.exit("install.sh has no OPENYAM_DEFAULT_ARCHIVE_URL line to stamp")
open(dst, "w", encoding="utf-8").write(text)
PY
chmod 0644 "$STAGE/install.sh" "$STAGE/bench.tar.gz" "$STAGE/bench.tar.gz.sha256"
mv -f "$STAGE/bench.tar.gz" "$STAGE/bench.tar.gz.sha256" "$STAGE/install.sh" "$OUT/"
echo "build-archive: $OUT/bench.tar.gz ($(du -h "$OUT/bench.tar.gz" | cut -f1), revision $REV$([[ $SLIM -eq 1 ]] && printf ', slim'))"
echo "build-archive: sha256 $(cut -d' ' -f1 "$OUT/bench.tar.gz.sha256")"
if [[ -n "$BASE_URL" ]]; then
  echo "build-archive: serve $OUT/* at $BASE_URL/ and run: curl -fsSL $BASE_URL/install.sh | bash -s -- --host <robot-ip>"
fi
