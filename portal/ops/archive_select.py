"""What goes into the portal install archive (used by portal/ops/build-archive.sh; stdlib only).

One set of rules for both build modes, so ``--worktree`` and a git commit leave out exactly the same paths:

- always out: VCS data, local environments, media (``renders/``), caches, byte code, and anything that looks like a
  credential or a log (``.env``, ``*.key``, ``*.pem``, ssh keys, ``.netrc``, ``.pgpass``, ``*.log`` ...);
- ``--slim``: only what an installed portal runs from (``SLIM_PATHS``): the package, the installer, pyproject plus the
  readme it names, specs, URDFs, MJCF and meshes the SDK and the MuJoCo twin load, the mesh license
  notice, and Jane's pinned assets with the tool that rebuilds her extension on other CPUs;
- Jane: every file ``portal-assets/jane/MANIFEST.json`` pins must be in the archive with its pinned sha256, except the
  large files the manifest lists under ``large_files`` (not in git; an installed portal fetches or builds them with
  ``tools/portal_jane_bundle.py``); a worktree copy of one is included when it matches the manifest.

Commands::

    archive_select.py copy SRC DST [--slim] [--no-jane]    copy a worktree with these rules
    archive_select.py prune DIR [--slim] [--no-jane]       apply them to an unpacked tree (git archive)
    archive_select.py jane DIR SRC                         complete and verify Jane's pinned assets in DIR
    archive_select.py scan DIR                             refuse a tree that holds a credential value
"""

from __future__ import annotations

import fnmatch
import hashlib
import json
import os
import shutil
import sys

TOP_SKIP = {".git", ".venv", "venv", "renders", "site", "tmp", "node_modules"}
DIR_SKIP = {"__pycache__", ".pytest_cache", ".mypy_cache", ".ruff_cache", ".git", "node_modules", ".ipynb_checkpoints",
            # credential stores
            ".ssh", ".aws", ".gnupg", ".docker", ".kube"}
FILE_SKIP = ("*.pyc", "*.pyo", ".DS_Store")
# Credentials and logs never ship, in any mode (matched on the lower-cased file name).
SECRET_FILES = (".env", ".env.*", "*.env", "*.key", "*.pem", "*.p12", "*.pfx", "*.jks", "*.keystore", "*.kdbx",
                "id_rsa*", "id_dsa*", "id_ecdsa*", "id_ed25519*", ".netrc", "_netrc", ".pgpass", ".npmrc", ".pypirc",
                ".git-credentials", "credentials", "*credentials*.json", "*.secret", "*.secrets", "*.token",
                *(f"{n}.{x}" for n in ("credentials", "secrets") for x in ("env", "json", "yaml", "yml", "toml", "txt", "ini")))
LOG_FILES = ("*.log", "*.log.*")
LOG_DIRS = {"logs"}

# --slim: the paths an installed portal needs (files or whole directories), relative to the checkout.
SLIM_PATHS = (
    "LICENSE", "NOTICE", "LICENSES", "REUSE.toml",   # licence texts and attributions travel with every copy
    "pyproject.toml",
    "docs/quickstart.md",                        # pyproject's readme: the editable install needs it
    "openyam_bench",                             # the package (portal, SDK, Jane runtime, MuJoCo twin models)
    "portal/install.sh",                         # the installer
    "portal/ops",                                # operations CLI, archive tools and their README
    "specs/openyam.yaml",                        # yam-model specs (specs.repo_root, description)
    "assets/openyam/urdf/openyam.urdf",
    "assets/openyam/urdf/openyam_bimanual.urdf",
    "assets/openyam/mjcf",                       # MuJoCo twin arm (server/mujoco.py ARM_MJCF)
    "assets/openyam/meshes",                     # its meshes and the bracket's (ARM_MESHES)
    "orb/anvil-openyam/meshes/openyam/LICENSE",  # license and provenance of those meshes
    "portal-assets/jane",                        # Jane's pinned assets (MANIFEST.json)
    "tools/portal_jane_bundle.py",               # rebuilds jane_lib where the pinned build cannot run
    "wheels",                                    # build-archive.sh --wheels
)
JANE_PATHS = ("portal-assets/jane", "tools/portal_jane_bundle.py")
JANE_DIR = "portal-assets/jane"


def _match(name: str, patterns) -> bool:
    n = name.lower()
    return any(fnmatch.fnmatchcase(n, p) for p in patterns)


class Rules:
    def __init__(self, slim: bool, no_jane: bool):
        self.slim = slim
        self.no_jane = no_jane
        self.allow = [tuple(p.split("/")) for p in SLIM_PATHS]
        self.left_out: list[str] = []  # credential or log paths that were dropped (names only)

    def keep(self, parts: list[str], is_dir: bool) -> bool:
        rel = "/".join(parts)
        if parts[0] in TOP_SKIP:
            return False
        if any(p in DIR_SKIP or p.endswith(".egg-info") for p in (parts if is_dir else parts[:-1])):
            return False
        if is_dir and parts[-1] in DIR_SKIP:
            return False
        if is_dir and parts[-1] in LOG_DIRS:
            self.left_out.append(rel + "/")
            return False
        if not is_dir:
            if _match(parts[-1], FILE_SKIP):
                return False
            if _match(parts[-1], SECRET_FILES) or _match(parts[-1], LOG_FILES):
                self.left_out.append(rel)
                return False
        if self.no_jane and any(rel == j or rel.startswith(j + "/") for j in JANE_PATHS):
            return False
        if not self.slim:
            return True
        t = tuple(parts)
        for a in self.allow:
            if t[:len(a)] == a:          # inside an allowed path (or the path itself)
                return True
            if is_dir and a[:len(t)] == t:  # a directory on the way to an allowed path
                return True
        return False


def _rules(argv: list[str]) -> Rules:
    return Rules(slim="--slim" in argv, no_jane="--no-jane" in argv)


def cmd_copy(src: str, dst: str, rules: Rules) -> None:
    def ignore(d, names):
        rel = os.path.relpath(d, src)
        parts = [] if rel == "." else rel.split(os.sep)
        out = set()
        for n in names:
            p = os.path.join(d, n)
            if not rules.keep(parts + [n], os.path.isdir(p) and not os.path.islink(p)):
                out.add(n)
        return out

    shutil.copytree(src, dst, symlinks=True, ignore=ignore)
    _prune_empty(dst)


def cmd_prune(root: str, rules: Rules) -> None:
    for d, dirs, files in os.walk(root, topdown=True):
        rel = os.path.relpath(d, root)
        parts = [] if rel == "." else rel.split(os.sep)
        for n in list(dirs):
            p = os.path.join(d, n)
            if os.path.islink(p):
                if not rules.keep(parts + [n], False):
                    os.unlink(p)
                dirs.remove(n)
            elif not rules.keep(parts + [n], True):
                shutil.rmtree(p)
                dirs.remove(n)
        for n in files:
            if not rules.keep(parts + [n], False):
                os.unlink(os.path.join(d, n))
    _prune_empty(root)


def _prune_empty(root: str) -> None:
    for d, dirs, files in os.walk(root, topdown=False):
        if d != root and not os.listdir(d):
            os.rmdir(d)


def sha256_file(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def jane_pins(manifest: dict) -> dict[str, str]:
    """Every file MANIFEST.json pins, relative to portal-assets/jane -> sha256 (openyam_bench/jane/assets.py layout)."""
    pins: dict[str, str] = {}
    for sub, block in (("seed-library", manifest.get("champion") or {}), ("seed-harness", manifest.get("harness") or {})):
        for rel, sha in (block.get("files") or {}).items():
            pins[f"{sub}/{rel}"] = sha
    for rel, info in (manifest.get("notes") or {}).items():
        pins[f"notes/{rel}"] = info.get("sha256")
    for info in (manifest.get("extensions") or {}).values():
        pins[info["path"]] = info.get("sha256")
        if info.get("build_json_sha256"):
            pins[os.path.dirname(info["path"]) + "/build.json"] = info["build_json_sha256"]
    return pins


def cmd_jane(stage: str, src: str) -> None:
    root, src_root = os.path.join(stage, JANE_DIR), os.path.join(src, JANE_DIR)
    if not os.path.isfile(os.path.join(root, "MANIFEST.json")):
        if os.path.isfile(os.path.join(src_root, "MANIFEST.json")):
            print("build-archive: warning: this revision has no portal-assets/jane/MANIFEST.json (not committed?); the "
                  "archive has no Jane assets (use --worktree, or --no-jane to say so)", file=sys.stderr)
        return
    with open(os.path.join(root, "MANIFEST.json"), encoding="utf-8") as f:
        manifest = json.load(f)
    if manifest.get("format") != "openyam-jane-assets/1":
        sys.exit("build-archive: error: portal-assets/jane/MANIFEST.json is not an openyam-jane-assets/1 manifest")
    pins = jane_pins(manifest)
    large = {str(x) for x in manifest.get("large_files") or []}
    added, absent = 0, []
    for rel, sha in sorted(pins.items()):
        if ".." in rel.split("/") or rel.startswith("/"):
            sys.exit(f"build-archive: error: unsafe path in Jane manifest: {rel!r}")
        dst = os.path.join(root, rel)
        if not os.path.isfile(dst):
            cand = os.path.join(src_root, rel)
            if (not os.path.isfile(cand) or os.path.islink(cand)) and rel in large:
                absent.append(rel)   # not in git: the installed portal fetches or builds it (portal_jane_bundle.py)
                continue
            if not os.path.isfile(cand) or os.path.islink(cand):
                sys.exit(f"build-archive: error: Jane asset {JANE_DIR}/{rel} is missing (stage it with "
                         "tools/portal_jane_bundle.py install, or build with --no-jane)")
            if sha256_file(cand) != sha:
                sys.exit(f"build-archive: error: {JANE_DIR}/{rel} in the worktree does not match MANIFEST.json")
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            shutil.copyfile(cand, dst)
            added += 1
        elif sha256_file(dst) != sha:
            sys.exit(f"build-archive: error: {JANE_DIR}/{rel} does not match its MANIFEST.json pin")
    for sub in ("seed-library", "seed-harness"):  # assets.verify() rejects unpinned files there
        base = os.path.join(root, sub)
        for d, dirs, files in os.walk(base):
            dirs[:] = [x for x in dirs if x != "__pycache__"]
            for n in files:
                rel = os.path.relpath(os.path.join(d, n), root).replace(os.sep, "/")
                if rel not in pins:
                    sys.exit(f"build-archive: error: {JANE_DIR}/{rel} is not pinned by MANIFEST.json")
    print(f"build-archive: Jane assets: {len(pins) - len(absent)} pinned files verified"
          + (f" ({added} large file(s) taken from the worktree)" if added else ""), file=sys.stderr)
    if absent:
        print(f"build-archive: note: {len(absent)} large Jane file(s) not included ({', '.join(absent)}); on the robot run "
              "tools/portal_jane_bundle.py fetch-weights and build-ext (see portal-assets/jane/README.md)", file=sys.stderr)


def _secret_values() -> list[bytes]:
    vals = [os.environ.get(k, "") for k in ("JANE_LLM_API_KEY", "OPENYAM_ARCHIVE_TOKEN")]
    conf = os.environ.get("XDG_CONFIG_HOME") or os.path.join(os.path.expanduser("~"), ".config")
    path = os.path.join(conf, "openyam-portal", "secrets.env")
    try:
        with open(path, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if line and not line.startswith("#") and "=" in line:
                    vals.append(line.split("=", 1)[1].strip().strip("'\""))
    except OSError:
        pass
    return sorted({v.encode() for v in vals if len(v) >= 12})


def cmd_scan(root: str) -> None:
    values = _secret_values()
    if not values:
        return
    keep = max(len(v) for v in values)
    for d, _dirs, files in os.walk(root):
        for n in files:
            p = os.path.join(d, n)
            if os.path.islink(p):
                continue
            tail = b""
            with open(p, "rb") as f:
                for block in iter(lambda: f.read(1 << 20), b""):
                    buf = tail + block
                    if any(v in buf for v in values):
                        sys.exit(f"build-archive: error: {os.path.relpath(p, root)} contains a credential value "
                                 "(model API key or archive token); remove it from the source")
                    tail = buf[-keep:]


def main(argv: list[str]) -> None:
    if len(argv) < 2:
        sys.exit(__doc__)
    cmd, args = argv[0], [a for a in argv[1:] if not a.startswith("--")]
    rules = _rules(argv)
    if cmd == "copy" and len(args) == 2:
        cmd_copy(args[0], args[1], rules)
    elif cmd == "prune" and len(args) == 1:
        cmd_prune(args[0], rules)
    elif cmd == "jane" and len(args) == 2:
        cmd_jane(args[0], args[1])
        return
    elif cmd == "scan" and len(args) == 1:
        cmd_scan(args[0])
        return
    else:
        sys.exit(__doc__)
    if rules.left_out:
        print(f"build-archive: left out {len(rules.left_out)} credential or log path(s): "
              + ", ".join(sorted(rules.left_out)), file=sys.stderr)


if __name__ == "__main__":
    main(sys.argv[1:])
