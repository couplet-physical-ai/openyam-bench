"""Jane's pinned assets: where they live, what they must hash to, and which compiled extension this machine uses.

The canonical directory is ``<checkout>/portal-assets/jane`` (override: ``$OPENYAM_JANE_ASSETS``). It holds exact copies
of the lineage-14 seed library ``3c8b1959`` and seed harness ``55be0610`` (see ``MANIFEST.json`` and ``README.md``
there). Nothing here is trusted unless it hashes to the manifest: a missing or changed file makes Jane unavailable
with the reason, never a silent fallback.

The two identities are recomputed with the lineage tools' own recipes:

- ``files_sha``: jane-hegemon ``stage/round.py`` (sha256 over sorted relative path + bytes, first 8 hex);
- ``sources_sha``: jane-hegemon ``night/jlbuild.py`` (sha256 over the Rust workspace's files), the identity a compiled
  ``jane_lib`` is bound to.
"""

from __future__ import annotations

import hashlib
import json
import os
import platform
import threading
from pathlib import Path

ASSETS_ENV = "OPENYAM_JANE_ASSETS"
MANIFEST = "MANIFEST.json"
FORMAT = "openyam-jane-assets/1"
LIBRARY_DIR = "seed-library"
HARNESS_DIR = "seed-harness"
NOTES_DIR = "notes"
EXT_DIR = "ext"
MODULE = "jane_lib"

_lock = threading.Lock()
_hash_cache: dict[tuple[str, int, int], str] = {}
_tree_cache: dict[tuple, str] = {}


def checkout_root() -> Path:
    """The openyam-bench checkout this package runs from (``openyam_bench/jane/assets.py`` -> two levels up)."""
    return Path(__file__).resolve().parents[2]


def assets_root() -> Path:
    env = os.environ.get(ASSETS_ENV)
    return Path(env).expanduser().resolve() if env else checkout_root() / "portal-assets" / "jane"


def sha256_file(p: Path) -> str:
    """sha256 of a file, cached by (path, size, mtime) for the life of the process."""
    st = p.stat()
    key = (str(p.resolve()), st.st_size, st.st_mtime_ns)
    with _lock:
        hit = _hash_cache.get(key)
    if hit is not None:
        return hit
    h = hashlib.sha256()
    with p.open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    out = h.hexdigest()
    with _lock:
        _hash_cache[key] = out
    return out


def tree_files(d: Path) -> list[Path]:
    """Every file below ``d`` but ``__pycache__``, sorted (the order files_sha hashes in)."""
    return sorted(x for x in Path(d).rglob("*") if x.is_file() and "__pycache__" not in x.parts)


def files_sha(d: Path) -> str:
    """jane-hegemon ``stage/round.py files_sha``: the 8-hex package identity (``jhlib_<files_sha>``)."""
    d = Path(d)
    h = hashlib.sha256()
    for p in tree_files(d):   # streamed (same digest): a 43 MB model is never copied while holding the GIL
        h.update(str(p.relative_to(d)).encode() + b"\0")
        with p.open("rb") as f:
            for block in iter(lambda: f.read(1 << 20), b""):
                h.update(block)
        h.update(b"\0")
    return h.hexdigest()[:8]


def source_files(rust_dir: Path) -> list[Path]:
    """jane-hegemon ``night/jlbuild.py source_files``: the workspace's files as they count for the artifact."""
    rust_dir = Path(rust_dir)
    out: list[Path] = []
    for dp, dn, fn in os.walk(rust_dir):
        rel = Path(dp).relative_to(rust_dir)
        dn[:] = sorted(d for d in dn if not (d == "target" and rel == Path(".")) and d not in (".git", "__pycache__"))
        out += [Path(dp) / n for n in sorted(fn) if (Path(dp) / n).is_file() and not (Path(dp) / n).is_symlink()]
    return out


def sources_sha(rust_dir: Path) -> str:
    """jane-hegemon ``night/jlbuild.py sources_sha``: sha256 over the Rust workspace (path + bytes)."""
    rust_dir = Path(rust_dir)
    h = hashlib.sha256()
    for p in source_files(rust_dir):
        h.update(p.relative_to(rust_dir).as_posix().encode() + b"\0" + p.read_bytes() + b"\0")
    return h.hexdigest()


def platform_tag() -> str:
    """``linux-x86_64`` / ``linux-aarch64`` (``amd64``/``arm64`` spellings folded)."""
    m = platform.machine().lower()
    m = {"amd64": "x86_64", "arm64": "aarch64"}.get(m, m)
    return f"{platform.system().lower()}-{m}"


ELF_MACHINES = {62: "x86_64", 183: "aarch64"}
X86_V3_FLAGS = ("avx", "avx2", "bmi1", "bmi2", "f16c", "fma", "abm", "movbe", "xsave")   # library/r1.py NEEDS


def elf_machine(p: Path) -> str | None:
    """The ELF file's machine (``x86_64`` / ``aarch64``), or None when it is not a 64-bit little-endian ELF."""
    try:
        with Path(p).open("rb") as f:
            head = f.read(20)
    except OSError:
        return None
    if len(head) < 20 or head[:4] != b"\x7fELF" or head[4] != 2 or head[5] != 1:
        return None
    return ELF_MACHINES.get(int.from_bytes(head[18:20], "little"), f"machine-{int.from_bytes(head[18:20], 'little')}")


def missing_cpu_flags(needs=X86_V3_FLAGS, cpuinfo: str | None = None) -> list[str]:
    """x86-64-v3 flags this CPU lacks (the champion's x86_64 build needs them; library/r1.py checks the same list)."""
    if cpuinfo is None:
        try:
            cpuinfo = Path("/proc/cpuinfo").read_text()
        except OSError:
            return []
    flags = next((ln.split(":", 1)[1].split() for ln in cpuinfo.splitlines() if ln.startswith("flags")), [])
    return [f for f in needs if f not in flags]


def load_manifest(root: Path | None = None) -> dict:
    root = Path(root) if root is not None else assets_root()
    m = json.loads((root / MANIFEST).read_text())
    if not isinstance(m, dict) or m.get("format") != FORMAT:
        raise ValueError(f"{root / MANIFEST}: not an {FORMAT} manifest")
    return m


def _check_tree(root: Path, sub: str, block: dict, optional: tuple[str, ...] = ()) -> dict:
    """Every pinned file of ``sub`` present and matching. A file in ``optional`` (the champion's pinned x86_64 build,
    which the public repository does not ship) may be absent; then every other file must still match its pin, and the
    tree's files_sha cannot be recomputed (reported as None, with the file under ``absent``)."""
    d = root / sub
    want = block.get("files") or {}
    missing, changed, extra, absent = [], [], [], []
    for rel, sha in sorted(want.items()):
        p = d / rel
        if not p.is_file():
            (absent if rel in optional else missing).append(rel)
        elif sha256_file(p) != sha:
            changed.append(rel)
    if d.is_dir():
        have = {p.relative_to(d).as_posix() for p in tree_files(d)}
        extra = sorted(have - set(want))
    ok = not (missing or changed or extra)
    got = None
    if ok and absent:
        return {"dir": str(d), "want": block.get("files_sha"), "files_sha": None, "ok": True, "files": len(want),
                "missing": [], "changed": [], "extra": [], "absent": absent}
    if ok:  # every file matches its pin: recompute the identity once per process for this exact content
        key = (str(d.resolve()), tuple(sorted(want.items())))
        with _lock:
            got = _tree_cache.get(key)
        if got is None:
            got = files_sha(d)
            with _lock:
                _tree_cache[key] = got
    return {"dir": str(d), "want": block.get("files_sha"), "files_sha": got,
            "ok": ok and got == block.get("files_sha"), "files": len(want),
            "missing": missing, "changed": changed, "extra": extra, "absent": absent}


def extension_for(root: Path, manifest: dict, tag: str | None = None) -> dict:
    """The compiled ``jane_lib`` this platform uses: the pinned x86_64 build inside the seed library on x86_64, else a
    build from the pinned Rust sources under ``ext/<tag>/`` (its ``build.json`` must name the pinned sources and lock and
    its sha256 must match the file). -> {ok, path, sha256, origin, detail, build}."""
    tag = tag or platform_tag()
    champ = manifest.get("champion") or {}
    d = root / EXT_DIR / tag
    if tag == "linux-x86_64":
        x = champ.get("x86_64_extension") or {}
        p = root / LIBRARY_DIR / x.get("path", "library/jane_lib.abi3.so")
        lacks = missing_cpu_flags() if tag == platform_tag() else []
        if lacks and (d / f"{MODULE}.abi3.so").is_file():
            pass   # this CPU cannot run the pinned x86-64-v3 build: use the generic rebuild below
        elif not p.is_file() and (d / f"{MODULE}.abi3.so").is_file():
            pass   # the pinned build is not shipped (public repository): use the rebuild from the pinned sources
        elif lacks:
            return {"ok": False, "path": str(p), "origin": "pinned",
                    "detail": f"the champion's x86_64 build needs x86-64-v3 (this CPU lacks {', '.join(lacks)}); run "
                              "tools/portal_jane_bundle.py build-ext --force on this machine for a generic build"}
        elif not p.is_file():
            return {"ok": False, "path": str(p), "origin": "pinned",
                    "detail": "no jane_lib for linux-x86_64: run tools/portal_jane_bundle.py build-ext on this machine"}
        else:
            sha = sha256_file(p)
            ok = sha == x.get("sha256") and elf_machine(p) == "x86_64"
            return {"ok": ok, "path": str(p), "sha256": sha, "origin": "pinned",
                    "build": {k: x.get(k) for k in ("target", "glibc", "abi3", "toolchain")},
                    "detail": "the champion's own x86_64 build (byte-identical to the seed)" if ok else
                    "the x86_64 jane_lib does not match its pin"}
    p, bj = d / f"{MODULE}.abi3.so", d / "build.json"
    if not p.is_file():
        return {"ok": False, "path": str(p), "origin": "rebuilt",
                "detail": f"no jane_lib built for {tag}: run tools/portal_jane_bundle.py build-ext on this machine"}
    try:
        build = json.loads(bj.read_text())
    except (OSError, ValueError):
        return {"ok": False, "path": str(p), "origin": "rebuilt", "detail": f"{bj} is missing or unreadable"}
    sha = sha256_file(p)
    probs = []
    want_machine = tag.split("-", 1)[-1]
    if elf_machine(p) != want_machine:
        probs.append(f"{p.name} is not a {want_machine} library ({elf_machine(p)})")
    if build.get("sha256") != sha:
        probs.append("the file does not match its build.json sha256")
    if build.get("sources_sha256") != champ.get("sources_sha256"):
        probs.append("built from other sources than the pinned seed library")
    if build.get("lock_sha256") != champ.get("lock_sha256"):
        probs.append("built from another Cargo.lock than the pinned one")
    pinned = (manifest.get("extensions") or {}).get(tag) or {}
    ref = pinned.get("sha256")
    detail = (f"built for {tag} from the pinned sources {str(champ.get('sources_sha256'))[:8]}"
              + (" (the bundle's reference build)" if ref == sha else " (a local rebuild; the bundle's reference build "
                 f"is {str(ref)[:12]})" if ref else ""))
    return {"ok": not probs, "path": str(p), "sha256": sha, "origin": "rebuilt", "build": build,
            "detail": "; ".join(probs) if probs else detail, "reference": ref == sha}


def verify(root: Path | None = None, *, tag: str | None = None) -> dict:
    """Check every pin. -> {ok, root, library, harness, notes, extension, problems: [str]}."""
    root = Path(root) if root is not None else assets_root()
    out: dict = {"ok": False, "root": str(root), "problems": []}
    try:
        m = load_manifest(root)
    except (OSError, ValueError) as e:
        out["problems"].append(f"no Jane assets manifest at {root} ({type(e).__name__}: {e})"[:300])
        return out
    pinned_x86 = ((m.get("champion") or {}).get("x86_64_extension") or {}).get("path", "library/jane_lib.abi3.so")
    out["library"] = _check_tree(root, LIBRARY_DIR, m.get("champion") or {}, optional=(pinned_x86,))
    out["harness"] = _check_tree(root, HARNESS_DIR, m.get("harness") or {})
    notes = {}
    for rel, info in sorted((m.get("notes") or {}).items()):
        p = root / NOTES_DIR / rel
        notes[rel] = p.is_file() and sha256_file(p) == info.get("sha256")
    out["notes"] = notes
    for name in ("library", "harness"):
        r = out[name]
        if not r["ok"]:
            parts = [f"{len(r[k])} {k}" for k in ("missing", "changed", "extra") if r[k]]
            first = (r["missing"] or r["changed"] or r["extra"] or [""])[0]
            out["problems"].append(f"{name} {r['want']}: " + (", ".join(parts) or "files_sha differs")
                                   + (f" (first: {first})" if first else ""))
    for rel, ok in notes.items():
        if not ok:
            out["problems"].append(f"notes/{rel} missing or changed")
    ext = extension_for(root, m, tag)
    out["extension"] = ext
    if not ext["ok"]:
        out["problems"].append(ext["detail"])
    out["ok"] = not out["problems"]
    out["manifest"] = m
    return out
