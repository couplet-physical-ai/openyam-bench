"""Load the lineage-14 champion library exactly as the robot's supervisor loads it.

The supervisor imports ``jhlib_<files_sha>.library.r<K>`` (highest K; jane-hegemon ``stage/exam.py library_module``)
and calls its ``make(sup)``. Here that is ``jhlib_3c8b1959.library.r6`` from the pinned tree under
``portal-assets/jane/seed-library``, imported in place (the pinned files are never copied or edited). The compiled
``jane_lib`` comes from :func:`assets.extension_for`: the champion's own x86_64 build on x86_64, else the build from
the pinned Rust sources for this platform. It is loaded under the package's name before ``r6`` runs, so ``r6``'s own
``from . import bridge, jane_lib`` binds to it.

A compiled extension can be initialised once per process; :func:`load` therefore caches the module (and its error).

The portal process itself never calls :func:`load`: it checks the pins with :func:`check` and runs the library in a
child process (:mod:`.isolate`), which calls :func:`load`. :func:`status` stays for that child and for tools.
"""

from __future__ import annotations

import importlib
import importlib.machinery
import importlib.util
import sys
import threading
import time
import types
from dataclasses import dataclass, field
from pathlib import Path

from . import assets as A


class Unavailable(RuntimeError):
    """The champion cannot be loaded on this machine (the message says why)."""


@dataclass
class Champion:
    """The loaded champion package: ``make(sup)`` gives one library instance (one shift's memory and hand gate)."""

    module: str
    loader: types.ModuleType
    jane_lib: types.ModuleType
    root: Path
    verify: dict
    info: dict = field(default_factory=dict)

    def make(self, sup):
        return self.loader.make(sup)

    @property
    def files_sha(self) -> str:
        return self.verify["library"]["files_sha"]


_lock = threading.Lock()
_loaded: Champion | None = None
_error: str | None = None
_last_failure: tuple[float, str, str] | None = None   # (monotonic time, root, reason): re-checked after RECHECK_S
RECHECK_S = 15.0


def _package(name: str, path: Path) -> types.ModuleType:
    spec = importlib.machinery.ModuleSpec(name, None, is_package=True)
    spec.submodule_search_locations = [str(path)]
    mod = importlib.util.module_from_spec(spec)
    mod.__path__ = [str(path)]
    sys.modules[name] = mod
    return mod


def _load(root: Path) -> Champion:
    v = A.verify(root)
    if not v["ok"]:
        raise Unavailable("; ".join(v["problems"]))
    m = v["manifest"]
    champ = m["champion"]
    pkg_name = champ.get("package") or f"jhlib_{champ['files_sha']}"
    loader_name = champ.get("loader") or "r6"
    lib_dir = root / A.LIBRARY_DIR
    if pkg_name in sys.modules and getattr(sys.modules[pkg_name], "__path__", None) != [str(lib_dir)]:
        raise Unavailable(f"another {pkg_name} is already imported in this process")
    pkg = _package(pkg_name, lib_dir)
    lib_pkg = _package(f"{pkg_name}.library", lib_dir / "library")
    pkg.library = lib_pkg
    so = Path(v["extension"]["path"])
    spec = importlib.util.spec_from_file_location(f"{pkg_name}.library.{A.MODULE}", so)
    if spec is None or spec.loader is None:
        raise Unavailable(f"cannot load {so}")
    ext = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = ext
    try:
        spec.loader.exec_module(ext)
    except ImportError as e:
        sys.modules.pop(spec.name, None)
        raise Unavailable(f"jane_lib does not load here: {e}") from e
    lib_pkg.jane_lib = ext
    keep = sys.dont_write_bytecode
    sys.dont_write_bytecode = True   # the pinned tree stays exactly as shipped: no __pycache__ beside r6 / bridge
    try:
        loader = importlib.import_module(f"{pkg_name}.library.{loader_name}")
    except ImportError as e:
        raise Unavailable(f"{pkg_name}.library.{loader_name} does not import: {e}") from e
    finally:
        sys.dont_write_bytecode = keep
    info = {"module": f"{pkg_name}.library.{loader_name}", "abi": int(ext.abi_version()),
            "build_info": {k: str(x) for k, x in dict(ext.build_info()).items()},
            "extension": {k: v["extension"].get(k) for k in ("sha256", "origin", "detail")},
            "platform": A.platform_tag()}
    return Champion(module=info["module"], loader=loader, jane_lib=ext, root=root, verify=v, info=info)


def module_name(manifest: dict) -> str:
    """``jhlib_<files_sha>.library.r<K>``: the module the robot's supervisor imports, from the manifest."""
    champ = manifest.get("champion") or {}
    return f"{champ.get('package') or 'jhlib_' + str(champ.get('files_sha'))}.library.{champ.get('loader') or 'r6'}"


_last_check_failure: tuple[float, str, str] | None = None


def check(root: Path | None = None) -> tuple[dict | None, str]:
    """(verify result, "") when every pin holds, else (None, reason), without importing the extension. A failure
    is remembered for RECHECK_S seconds, so a state poll does not re-hash the assets on every call."""
    global _last_check_failure
    key = str(Path(root) if root is not None else A.assets_root())
    lf = _last_check_failure
    if lf is not None and lf[1] == key and time.monotonic() - lf[0] < RECHECK_S:
        return None, lf[2]
    try:
        v = A.verify(Path(key))
        if v["ok"]:
            return v, ""
        reason = "; ".join(v["problems"])
    except Exception as e:  # noqa: BLE001 - reported as unavailable, never raised into the portal
        reason = f"{type(e).__name__}: {e}"[:400]
    _last_check_failure = (time.monotonic(), key, reason)
    return None, reason


def load(root: Path | None = None) -> Champion:
    """The champion for this process (loaded once). Raises :class:`Unavailable` with the reason."""
    global _loaded, _error
    root = Path(root) if root is not None else A.assets_root()
    with _lock:
        if _loaded is not None:
            if _loaded.root != root:
                raise Unavailable(f"the champion was already loaded from {_loaded.root}")
            return _loaded
        if _error is not None:
            raise Unavailable(_error)
        try:
            _loaded = _load(root)
        except Unavailable as e:
            # a missing payload can be installed while the process runs: only a failed import is final
            if "does not load here" in str(e) or "does not import" in str(e):
                _error = str(e)
            raise
        return _loaded


def status(root: Path | None = None) -> tuple[Champion | None, str]:
    """(champion or None, reason when None) without raising. A failure is remembered for RECHECK_S seconds, so a
    state poll does not re-hash the assets on every call."""
    global _last_failure
    key = str(Path(root) if root is not None else A.assets_root())
    lf = _last_failure
    if _loaded is None and lf is not None and lf[1] == key and time.monotonic() - lf[0] < RECHECK_S:
        return None, lf[2]
    try:
        return load(root), ""
    except Unavailable as e:
        reason = str(e)
    except Exception as e:  # noqa: BLE001 - reported as unavailable, never raised into the portal
        reason = f"{type(e).__name__}: {e}"[:400]
    _last_failure = (time.monotonic(), key, reason)
    return None, reason
