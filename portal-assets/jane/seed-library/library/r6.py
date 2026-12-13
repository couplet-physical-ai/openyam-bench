""
from __future__ import annotations

import json
import platform
from pathlib import Path

HERE = Path(__file__).resolve().parent
MODELS = HERE.parent / "models"

NEEDS = ("avx", "avx2", "bmi1", "bmi2", "f16c", "fma", "abm", "movbe", "xsave")

def _built_for_v3() -> bool:
    stamp = HERE / "jane_lib.build.json"
    if not stamp.is_file():
        return False
    info = json.loads(stamp.read_text())
    return isinstance(info, dict) and info.get("cpu") == "x86-64-v3"

def _missing_flags() -> list[str]:
    if platform.machine() not in ("x86_64", "AMD64"):
        return [f"an x86_64 CPU (this is {platform.machine()})"]
    cpuinfo = Path("/proc/cpuinfo")
    if not cpuinfo.is_file():
        return []
    text = cpuinfo.read_text()
    flags = next((ln.split(":", 1)[1].split() for ln in text.splitlines() if ln.startswith("flags")), [])
    return [f for f in NEEDS if f not in flags]

if _built_for_v3():
    _missing = _missing_flags()
    if _missing:
        raise ImportError(f"jane_lib needs CPU support for {', '.join(_missing)} (built for x86-64-v3)")

from . import bridge, jane_lib

def procedure(sup) -> str | None:
    ""
    task = getattr(sup, "task", None)
    return task if isinstance(task, str) else None

def make(sup):

    loader = __name__.rpartition(".")[2]
    if jane_lib.r1_decides(procedure(sup)):
        return jane_lib.make(sup, "r1", MODELS, loader=loader)
    return jane_lib.make_generic(sup, bridge, MODELS, loader=loader)
