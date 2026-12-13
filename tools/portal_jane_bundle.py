#!/usr/bin/env python3
"""Jane's portal assets: stage the pinned seed, build the extension for this machine, verify, pack and install.

    python tools/portal_jane_bundle.py stage   --inputs BUILD_INPUTS --agent-md FILE --agent-source TEXT
    python tools/portal_jane_bundle.py fetch-weights [--from FILE.pth]
    python tools/portal_jane_bundle.py build-ext [--work DIR] [--jobs 2]
    python tools/portal_jane_bundle.py verify  [--root portal-assets/jane]
    python tools/portal_jane_bundle.py pack    --out DIR [--vendor CARGO_VENDOR_DIR]
    python tools/portal_jane_bundle.py install TARBALL [--sha256 HEX]

``stage`` copies the lineage-14 seed library (files_sha 3c8b1959) and seed harness (55be0610) out of a read-only
build-inputs directory into ``portal-assets/jane`` after checking every file against the build's own pin lists, and
writes MANIFEST.json. ``build-ext`` compiles ``jl-py`` (the PyO3 shim) from the staged, pinned Rust sources in a scratch
copy with an isolated CARGO_HOME and target dir (``cargo build --locked -p jl-py --release -j2``) and installs it as
``ext/<platform>/jane_lib.abi3.so`` with a build.json; on x86_64 the champion's own pinned build is used when it is
present (the public repository does not ship it, so there ``build-ext`` builds one). ``fetch-weights`` downloads
torchvision's ResNet-18 (download.pytorch.org), checks its sha256 and writes the checker backbone as safetensors,
checked against its MANIFEST.json pin. ``pack`` writes one tarball of the whole asset tree (+ optional vendored crates for offline rebuilds) with
a sha256 file; ``install`` checks the sha256, unpacks without links or absolute paths, and verifies every pin.

Every subprocess has a timeout; nothing prompts; nothing here touches git.
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import shutil
import subprocess
import sys
import tarfile
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from openyam_bench.jane import assets as A  # noqa: E402

LARGE = ("seed-library/library/jane_lib.abi3.so", "seed-library/models/resnet18.safetensors")
SEED_LIBRARY_SHA = "3c8b1959"
SEED_HARNESS_SHA = "55be0610"
TARBALL_PREFIX = "openyam-jane-l14"


def _pins(path: Path) -> dict[str, str]:
    out = {}
    for line in path.read_text().splitlines():
        if line.strip():
            sha, rel = line.split(None, 1)
            out[rel.strip()] = sha
    return out


def _tree_pins(d: Path) -> dict[str, str]:
    return {p.relative_to(d).as_posix(): A.sha256_file(p) for p in A.tree_files(d)}


def _now() -> str:
    return dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def cmd_stage(a) -> int:
    inputs = Path(a.inputs)
    root = Path(a.root)
    lib_src, harn_src = inputs / "seed-library", inputs / "seed-harness"
    for src, pins, want in ((lib_src, inputs / "pins/seed-library.SHA256SUMS", SEED_LIBRARY_SHA),
                            (harn_src, inputs / "pins/seed-harness.SHA256SUMS", SEED_HARNESS_SHA)):
        have, pinned = _tree_pins(src), _pins(pins)
        if have != pinned:
            print(f"refused: {src} does not match {pins}", file=sys.stderr)
            return 2
        if A.files_sha(src) != want:
            print(f"refused: {src} files_sha {A.files_sha(src)} != {want}", file=sys.stderr)
            return 2
    root.mkdir(parents=True, exist_ok=True)
    for name, src in (("seed-library", lib_src), ("seed-harness", harn_src)):
        dst = root / name
        if dst.exists():
            shutil.rmtree(dst)
        shutil.copytree(src, dst, ignore=shutil.ignore_patterns("__pycache__"))
    notes = root / A.NOTES_DIR
    notes.mkdir(exist_ok=True)
    shutil.copyfile(a.agent_md, notes / "AGENT.md")
    shutil.copyfile(a.veil_vocab, notes / "veil-vocabulary.txt")
    build = json.loads((lib_src / "library/build.json").read_text())
    lib_pins = _tree_pins(root / "seed-library")
    manifest = {
        "format": A.FORMAT,
        "staged_at": _now(),
        "champion": {
            "what": "Jane's fast layer (L1): the lineage-14 champion library, g0-jane-harness-seed (the seed, retained "
                    "after generation 1)",
            "files_sha": A.files_sha(root / "seed-library"),
            "package": f"jhlib_{SEED_LIBRARY_SHA}",
            "loader": "r6",
            "source": f"{inputs.name}/{lib_src.name}",
            "pins_file_sha256": A.sha256_file(inputs / "pins/seed-library.SHA256SUMS"),
            "sources_sha256": A.sources_sha(root / "seed-library/rust"),
            "lock_sha256": A.sha256_file(root / "seed-library/rust/Cargo.lock"),
            "x86_64_extension": {"path": "library/jane_lib.abi3.so", "sha256": build["sha256"],
                                 "target": build["target"], "glibc": build["glibc"], "abi3": build["abi3"],
                                 "toolchain": build["toolchain"], "built_at": build["built_at"]},
            "files": lib_pins,
        },
        "harness": {
            "what": "Jane's harness: escalation settings and the realtime + crystallizer skills of the same champion",
            "files_sha": A.files_sha(root / "seed-harness"),
            "source": f"{inputs.name}/{harn_src.name}",
            "pins_file_sha256": A.sha256_file(inputs / "pins/seed-harness.SHA256SUMS"),
            "files": _tree_pins(root / "seed-harness"),
        },
        "notes": {"AGENT.md": {"sha256": A.sha256_file(notes / "AGENT.md"), "source": a.agent_source,
                               "role": "Jane's identity notes; the realtime system prompt is AGENT.md + "
                                       "skills/realtime/SKILL.md, as jane-hegemon floor/realtime.py builds it"},
                  "veil-vocabulary.txt": {"sha256": A.sha256_file(notes / "veil-vocabulary.txt"),
                                          "source": a.veil_source,
                                          "role": "the Veil's forbidden vocabulary: no Jane-facing byte may match it "
                                                  "(openyam_bench/jane/veil.py; jane-hegemon AGENTS.md)"}},
        "extensions": {},
        "large_files": list(LARGE),
        "provenance": json.loads(Path(a.provenance).read_text()) if a.provenance else {},
    }
    old = root / A.MANIFEST
    if old.is_file():
        prev = json.loads(old.read_text())
        manifest["extensions"] = prev.get("extensions") or {}
    _write_json(old, manifest)
    if manifest["champion"]["files_sha"] != SEED_LIBRARY_SHA or manifest["harness"]["files_sha"] != SEED_HARNESS_SHA:
        print("refused: the staged copy does not reproduce the seed identities", file=sys.stderr)
        return 2
    print(json.dumps({"ok": True, "root": str(root), "library": manifest["champion"]["files_sha"],
                      "harness": manifest["harness"]["files_sha"], "files": len(lib_pins)}, indent=1))
    return 0


def _write_json(p: Path, obj) -> None:
    tmp = p.with_suffix(p.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, indent=1, sort_keys=False) + "\n")
    os.replace(tmp, p)


def _glibc_max(so: Path) -> str | None:
    try:
        r = subprocess.run(["objdump", "-T", str(so)], capture_output=True, text=True, timeout=60, check=False)
    except (OSError, subprocess.TimeoutExpired):
        return None
    import re

    vs = sorted({tuple(int(x) for x in v.split(".")) for v in re.findall(r"GLIBC_(\d+(?:\.\d+)+)", r.stdout)})
    return ".".join(map(str, vs[-1])) if vs else None


def cmd_build_ext(a) -> int:
    root = Path(a.root)
    tag = A.platform_tag()
    m = A.load_manifest(root)
    pinned = root / A.LIBRARY_DIR / (m["champion"].get("x86_64_extension") or {}).get("path", "library/jane_lib.abi3.so")
    if tag == "linux-x86_64" and pinned.is_file() and not a.force:
        print("x86_64: the champion's own pinned jane_lib is used; nothing to build (--force builds anyway)")
        return 0
    rust = root / "seed-library/rust"
    if A.sources_sha(rust) != m["champion"]["sources_sha256"]:
        print("refused: the staged Rust sources do not match their pin", file=sys.stderr)
        return 2
    work = Path(a.work).expanduser().resolve()
    work.mkdir(parents=True, exist_ok=True)
    # Never remove a caller's existing work/src directory.
    src = Path(tempfile.mkdtemp(prefix="jane-", dir=work)) / "src"
    shutil.copytree(rust, src)
    env = dict(os.environ)
    target_triple = {"linux-aarch64": "aarch64-unknown-linux-gnu", "linux-x86_64": "x86_64-unknown-linux-gnu"}.get(tag, tag)
    env.update({
        "CARGO_HOME": str(work / "cargo-home"), "CARGO_TARGET_DIR": str(work / "target"),
        "RUSTUP_TOOLCHAIN": a.toolchain, "RUSTC_WRAPPER": "", "CARGO_BUILD_RUSTC_WRAPPER": "",
        "CARGO_BUILD_JOBS": str(a.jobs), "CARGO_PROFILE_RELEASE_STRIP": "symbols", "GIT_TERMINAL_PROMPT": "0",
        "CARGO_TERM_COLOR": "never", "PYO3_PYTHON": a.python,
        # what jane_lib.build_info() reports (jl-py reads these at compile time; ops/build-ext.sh stamps the same)
        "JL_BUILD_ID": f"openyam-portal-{tag}-{m['champion']['sources_sha256'][:8]}",
        "JL_GIT_SHA": f"seed-files-{m['champion']['files_sha']}", "JL_TARGET": target_triple, "JL_CPU": "generic",
        "JL_TOOLCHAIN": a.toolchain, "JL_LOCK_SHA256": m["champion"]["lock_sha256"],
    })
    if a.vendor:
        cfg = src / ".cargo"
        cfg.mkdir(exist_ok=True)
        (cfg / "config.toml").write_text('[source.crates-io]\nreplace-with = "vendored"\n\n'
                                         f'[source.vendored]\ndirectory = "{Path(a.vendor).resolve()}"\n')
    extra_path = [str(p) for p in (Path.home() / ".cargo/bin", Path.home() / ".local/bin") if p.is_dir()]
    env["PATH"] = os.pathsep.join([*extra_path, env.get("PATH", "")])
    cargo = shutil.which("cargo", path=env["PATH"]) or str(Path.home() / ".cargo/bin/cargo")
    steps = [[cargo, "fetch", "--locked"]] if not a.vendor else []
    if a.glibc:
        # the night's own recipe (jane-hegemon night/jlbuild.py step 1): cargo zigbuild against a glibc floor
        env["ZIG_GLOBAL_CACHE_DIR"] = env["ZIG_LOCAL_CACHE_DIR"] = str(work / "zig-cache")
        build_cmd = [cargo, "zigbuild", "--locked", "--offline", "-p", "jl-py", "--release", "-j", str(a.jobs),
                     "--target", f"{target_triple}.{a.glibc}"]
        so = work / "target" / target_triple / "release" / f"lib{A.MODULE}.so"
    else:
        build_cmd = [cargo, "build", "--locked", "--offline", "-p", "jl-py", "--release", "-j", str(a.jobs)]
        so = work / "target/release" / f"lib{A.MODULE}.so"
    steps.append(build_cmd)
    log = work / "build-ext.log"
    t0 = dt.datetime.now(dt.timezone.utc)
    with log.open("w") as lf:
        for cmd in steps:
            lf.write("$ " + " ".join(cmd) + "\n")
            lf.flush()
            try:
                r = subprocess.run(cmd, cwd=src, env=env, stdout=lf, stderr=subprocess.STDOUT, timeout=a.timeout,
                                   stdin=subprocess.DEVNULL, check=False)
            except subprocess.TimeoutExpired:
                print(f"build timed out after {a.timeout} s (log {log})", file=sys.stderr)
                return 3
            if r.returncode:
                print(f"`{' '.join(cmd[1:3])}` failed rc {r.returncode} (log {log})", file=sys.stderr)
                return 3
    out_dir = root / A.EXT_DIR / tag
    out_dir.mkdir(parents=True, exist_ok=True)
    dst = out_dir / f"{A.MODULE}.abi3.so"
    shutil.copyfile(so, dst)
    sha = A.sha256_file(dst)
    build = {"format": "openyam-jane-ext/1", "module": A.MODULE, "platform": tag, "target": target_triple,
             "sha256": sha, "bytes": dst.stat().st_size, "glibc_max_needed": _glibc_max(dst),
             "abi3": m["champion"]["x86_64_extension"]["abi3"], "toolchain": a.toolchain, "profile": "release",
             "strip": "symbols", "py_crate": "jl-py", "sources_sha256": m["champion"]["sources_sha256"],
             "lock_sha256": m["champion"]["lock_sha256"], "seed_files_sha": m["champion"]["files_sha"],
             "glibc_floor": a.glibc, "command": " ".join(["cargo", *build_cmd[1:]]),
             "isolation": "scratch copy of portal-assets/jane/seed-library/rust; CARGO_HOME and CARGO_TARGET_DIR "
                          "under --work; no rustc wrapper",
             "built_at": _now(), "build_s": round((dt.datetime.now(dt.timezone.utc) - t0).total_seconds(), 1)}
    _write_json(out_dir / "build.json", build)
    if a.pin:
        m["extensions"][tag] = {"path": f"{A.EXT_DIR}/{tag}/{A.MODULE}.abi3.so", "sha256": sha,
                                "build_json_sha256": A.sha256_file(out_dir / "build.json")}
        _write_json(root / A.MANIFEST, m)
    print(json.dumps(build, indent=1))
    return 0


def cmd_fetch_weights(a) -> int:
    """seed-library/models/resnet18.safetensors from torchvision's published weights, checked against its pin."""
    root = Path(a.root)
    m = A.load_manifest(root)
    rel = "models/resnet18.safetensors"
    want = (m["champion"].get("files") or {}).get(rel)
    dst = root / A.LIBRARY_DIR / rel
    if dst.is_file() and A.sha256_file(dst) == want:
        print(f"{dst}: already present and matches its pin")
        return 0
    dst.parent.mkdir(parents=True, exist_ok=True)
    tmp = dst.with_name(dst.name + ".part")
    cmd = [sys.executable, str(ROOT / "tools" / "fetch_backbone.py"), str(tmp)] + (["--from", a.src] if a.src else [])
    r = subprocess.run(cmd, timeout=1800, check=False)
    if r.returncode != 0:
        tmp.unlink(missing_ok=True)
        return r.returncode
    if A.sha256_file(tmp) != want:
        tmp.unlink(missing_ok=True)
        print(f"refused: the converted weights do not match MANIFEST.json ({rel})", file=sys.stderr)
        return 2
    os.replace(tmp, dst)
    print(f"{dst}: written and verified")
    return 0


def cmd_verify(a) -> int:
    r = A.verify(Path(a.root))
    r.pop("manifest", None)
    print(json.dumps(r, indent=1, default=str))
    return 0 if r["ok"] else 1


def _safe_members(tf: tarfile.TarFile):
    for mem in tf.getmembers():
        p = Path(mem.name)
        if p.is_absolute() or ".." in p.parts or not (mem.isfile() or mem.isdir()):
            raise ValueError(f"refused tar member {mem.name!r}")
        yield mem


def cmd_pack(a) -> int:
    root = Path(a.root)
    v = A.verify(root)
    if not v["ok"]:
        print("refused: the asset tree does not verify: " + "; ".join(v["problems"]), file=sys.stderr)
        return 1
    m = v["manifest"]
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    name = f"{TARBALL_PREFIX}-{m['champion']['files_sha']}-{m['harness']['files_sha']}"
    tar_path = out / f"{name}.tar.gz"
    files = sorted(p for p in root.rglob("*") if p.is_file() and "__pycache__" not in p.parts)
    with tarfile.open(tar_path, "w:gz", compresslevel=6) as tf:
        for p in files:
            ti = tf.gettarinfo(str(p), arcname=f"jane/{p.relative_to(root).as_posix()}")
            ti.uid = ti.gid = 0
            ti.uname = ti.gname = ""
            ti.mtime = 0
            with p.open("rb") as f:
                tf.addfile(ti, f)
    sums = {tar_path.name: A.sha256_file(tar_path)}
    if a.vendor:
        vpath = out / f"{name}-vendor.tar.gz"
        with tarfile.open(vpath, "w:gz", compresslevel=6) as tf:
            tf.add(a.vendor, arcname="vendor", filter=lambda ti: (setattr(ti, "mtime", 0) or ti))
        sums[vpath.name] = A.sha256_file(vpath)
    (out / f"{name}.sha256").write_text("".join(f"{s}  {n}\n" for n, s in sums.items()))
    print(json.dumps({"ok": True, "files": len(files), "sha256": sums, "dir": str(out)}, indent=1))
    return 0


def cmd_install(a) -> int:
    tar_path = Path(a.tarball)
    want = a.sha256
    if not want:
        side = tar_path.with_name(tar_path.name.replace(".tar.gz", ".sha256"))
        if side.is_file():
            want = _pins(side).get(tar_path.name)
    if not want:
        print("refused: no sha256 given (--sha256) and no .sha256 file beside the tarball", file=sys.stderr)
        return 2
    have = A.sha256_file(tar_path)
    if have != want:
        print(f"refused: {tar_path.name} sha256 {have} != {want}", file=sys.stderr)
        return 2
    root = Path(a.root)
    with tempfile.TemporaryDirectory(dir=os.environ.get("TMPDIR")) as tmp:
        with tarfile.open(tar_path, "r:gz") as tf:
            tf.extractall(tmp, members=list(_safe_members(tf)), filter="data")
        src = Path(tmp) / "jane"
        v = A.verify(src)
        pins_ok = v.get("library", {}).get("ok") and v.get("harness", {}).get("ok") and all(v.get("notes", {}).values())
        if not pins_ok:   # only a platform build may be missing here (build-ext makes it after the install)
            print("refused: the unpacked tree does not verify: " + "; ".join(v["problems"]), file=sys.stderr)
            return 1
        root.mkdir(parents=True, exist_ok=True)
        for p in sorted(src.rglob("*")):
            if p.is_file():
                dst = root / p.relative_to(src)
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(p, dst)
    r = A.verify(root)
    r.pop("manifest", None)
    print(json.dumps({"installed": str(root), "ok": r["ok"], "problems": r["problems"]}, indent=1))
    return 0 if r["ok"] else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default=str(A.assets_root()), help="asset tree (default: %(default)s)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("stage")
    s.add_argument("--inputs", required=True, help="frozen seed build-inputs directory")
    s.add_argument("--agent-md", required=True)
    s.add_argument("--agent-source", required=True)
    s.add_argument("--veil-vocab", required=True, help="jane-hegemon veil/vocabulary.txt")
    s.add_argument("--veil-source", required=True)
    s.add_argument("--provenance", help="JSON file merged into MANIFEST.json under provenance")
    b = sub.add_parser("build-ext")
    b.add_argument("--work", default=str(Path(tempfile.gettempdir()) / "openyam-jane-ext"), help="directory for Rust build outputs")
    b.add_argument("--jobs", type=int, default=2)
    b.add_argument("--toolchain", default="1.99.0")
    b.add_argument("--python", default=sys.executable)
    b.add_argument("--vendor", help="a `cargo vendor` directory (offline build, no crates.io)")
    b.add_argument("--timeout", type=int, default=3600)
    b.add_argument("--glibc", help="build with cargo zigbuild against this glibc floor (e.g. 2.28, as the night's "
                   "gate builds x86_64); default: a plain cargo build for this machine's glibc")
    b.add_argument("--force", action="store_true")
    b.add_argument("--pin", action="store_true", help="record this build as the bundle's reference build")
    w = sub.add_parser("fetch-weights")
    w.add_argument("--from", dest="src", help="a local copy of resnet18-f37072fd.pth instead of downloading it")
    sub.add_parser("verify")
    p = sub.add_parser("pack")
    p.add_argument("--out", required=True)
    p.add_argument("--vendor")
    i = sub.add_parser("install")
    i.add_argument("tarball")
    i.add_argument("--sha256")
    a = ap.parse_args(argv)
    return {"stage": cmd_stage, "build-ext": cmd_build_ext, "fetch-weights": cmd_fetch_weights, "verify": cmd_verify,
            "pack": cmd_pack, "install": cmd_install}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
