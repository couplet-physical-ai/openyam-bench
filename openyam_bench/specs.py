"""The bench's numbers, derived from sources of truth instead of constants.

Sources, in a repo checkout:

- ``specs/openyam.yaml``: poses (Anvil homing path, ready pose), MIT gains, gripper constants
  (pinion radius, feed-forward torque, error threshold).
- ``assets/openyam/urdf/openyam_bimanual.urdf``: frames in the bench frame ``world`` = Anvil's
  ``robot_mount`` (lift top-plate surface on the column axis = bracket bottom face): both arm
  bases (``follower_{l,r}_link0``) and the top camera optical frame (``cam_top_optical``).
- ``assets/openyam/urdf/openyam.urdf``: one arm (FK/IK, TCP ``hand_tcp``, wrist camera optical
  frame ``cam_wrist_optical`` in ``hand``).

Installs without the repo (a wheel on the Devbox, a laptop client) use the bundled snapshot
``models/openyam_bench.json`` + ``models/openyam_arm_kinematic.urdf``. ``tests/test_specs.py``
fails when the snapshot drifts from the repo; refresh it with::

    yam specs --sync      # rewrite the snapshot from the repo
    yam specs --check     # exit 1 if it is stale
    yam specs             # print what the SDK uses and where it came from

``OPENYAM_SPECS=bundled`` forces the snapshot; ``OPENYAM_REPO=<checkout>`` points at another
checkout.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path
from typing import Any

import numpy as np

from .geometry import Pose, rpy_to_matrix

__all__ = ["BenchSpecs", "load", "derive", "repo_root", "fixed_transform", "kinematic_urdf", "SNAPSHOT", "SNAPSHOT_URDF"]

_PKG = Path(__file__).resolve().parent
SNAPSHOT = _PKG / "models" / "openyam_bench.json"
SNAPSHOT_URDF = _PKG / "models" / "openyam_arm_kinematic.urdf"
SPECS_YAML = "specs/openyam.yaml"
ARM_URDF = "assets/openyam/urdf/openyam.urdf"
BIMANUAL_URDF = "assets/openyam/urdf/openyam_bimanual.urdf"
_SIDE = {"left": "follower_l_", "right": "follower_r_"}
# Anvil's homing path in specs `poses` (openyam_quest_teleop.yaml home_positions rows; the last is the ready pose)
HOME_PATH_POSES = ("zero", "anvil_home_a", "anvil_home_b")

BenchSpecs = dict  # the snapshot schema below (plain JSON so it ships as package data)


def repo_root() -> Path | None:
    """The openyam-bench checkout holding sources, if any (``$OPENYAM_REPO`` first)."""
    env = os.environ.get("OPENYAM_REPO")
    cands = [Path(env)] if env else []
    cands.append(_PKG.parent)
    for c in cands:
        if (c / SPECS_YAML).exists() and (c / BIMANUAL_URDF).exists() and (c / ARM_URDF).exists():
            return c
    return None


# ----------------------------------------------------------------------------- URDF frames
def _origin(el: ET.Element | None) -> np.ndarray:
    T = np.eye(4)
    if el is None:
        return T
    xyz = [float(v) for v in el.attrib.get("xyz", "0 0 0").split()]
    rpy = [float(v) for v in el.attrib.get("rpy", "0 0 0").split()]
    T[:3, :3] = rpy_to_matrix(*rpy)
    T[:3, 3] = xyz
    return T


def fixed_transform(urdf: str, frm: str, to: str) -> Pose:
    """Pose of link ``to`` in link ``frm`` through FIXED joints only (frames, mounts, sensors).

    Raises ``ValueError`` if the path crosses a movable joint or ``to`` is not below ``frm``.
    """
    root = ET.fromstring(urdf)
    by_child = {j.find("child").attrib["link"]: j for j in root.iter("joint")}
    T = np.eye(4)
    link = to
    while link != frm:
        j = by_child.get(link)
        if j is None:
            raise ValueError(f"link {to!r} is not below {frm!r}")
        if j.attrib.get("type") != "fixed":
            raise ValueError(f"{frm!r} -> {to!r} crosses movable joint {j.attrib.get('name')!r}")
        T = _origin(j.find("origin")) @ T
        link = j.find("parent").attrib["link"]
    return Pose.from_matrix(T)


def kinematic_urdf(urdf: str) -> str:
    """The URDF without visual/collision geometry (what FK/IK and the wire need)."""
    text = re.sub(r"\s*<visual\b.*?</visual>", "", urdf, flags=re.S)
    text = re.sub(r"\s*<collision\b.*?</collision>", "", text, flags=re.S)
    return text


def _round(v, nd=9):
    return [round(float(x), nd) for x in v]


# ----------------------------------------------------------------------------- derive
def _val(node: Any) -> Any:
    return node["value"] if isinstance(node, dict) and "value" in node else node


def derive(repo: Path) -> BenchSpecs:
    """Read specs + URDFs in ``repo`` into the snapshot schema."""
    import yaml  # noqa: PLC0415

    spec = yaml.safe_load((repo / SPECS_YAML).read_text())
    bim = (repo / BIMANUAL_URDF).read_text()
    arm = (repo / ARM_URDF).read_text()
    root = ET.fromstring(bim).find("link").attrib["name"]  # bimanual root link ("world")
    poses = spec["poses"]
    path = [[float(x) for x in _val(poses[k])] for k in HOME_PATH_POSES]
    drv = spec["drives"]["anvil_teleop"]
    grip = spec["gripper"]
    out: BenchSpecs = {
        "schema": 1,
        "world_frame": root,
        "frame": _val(spec["bracket"]["frame"]),
        "arms": {
            side: {"base_pose": _round(fixed_transform(bim, root, p + "link0").to_list())} for side, p in _SIDE.items()
        },
        "top_camera_pose": _round(fixed_transform(bim, root, "cam_top_optical").to_list()),
        "wrist_camera_in_hand": _round(fixed_transform(arm, "hand", "cam_wrist_optical").to_list()),
        "tcp_in_hand": _round(fixed_transform(arm, "hand", "hand_tcp").to_list()),
        "home_path": path,
        "kp": [float(x) for x in drv["kp"]] + [float(drv["gripper_kp"])],
        "kd": [float(x) for x in drv["kd"]] + [float(drv["gripper_kd"])],
        "gripper": {
            "m_per_rad": float(_val(grip["pinion_effective_radius"])),
            "feedforward_torque": float(_val(grip["feedforward_torque_default"])),
            "error_threshold": float(_val(grip["error_threshold_default"])),
        },
        "sources": {
            "specs": SPECS_YAML,
            "frames": BIMANUAL_URDF,
            "arm": ARM_URDF,
            "retrieved": str(spec.get("retrieved", "")),
        },
    }
    return out


def _bundled() -> tuple[BenchSpecs, str]:
    return json.loads(SNAPSHOT.read_text()), SNAPSHOT_URDF.read_text()


@lru_cache(maxsize=4)
def _load(force: str, repo_env: str) -> tuple[str, str, str]:
    repo = repo_root() if force != "bundled" else None
    if repo is not None:
        s = derive(repo)
        s["origin"] = f"repo {repo}"
        return json.dumps(s), kinematic_urdf((repo / ARM_URDF).read_text()), str(repo / ARM_URDF)
    s, urdf = _bundled()
    s["origin"] = f"bundled snapshot {SNAPSHOT.name}"
    return json.dumps(s), urdf, str(SNAPSHOT_URDF)


def load() -> tuple[BenchSpecs, str, str]:
    """``(specs, arm_urdf_text, arm_urdf_path)``: from the repo when present, else the snapshot."""
    s, urdf, path = _load(os.environ.get("OPENYAM_SPECS", "auto"), os.environ.get("OPENYAM_REPO", ""))
    return json.loads(s), urdf, path


# ----------------------------------------------------------------------------- CLI
def _snapshot_text(s: BenchSpecs) -> str:
    s = {k: v for k, v in s.items() if k != "origin"}
    return json.dumps(s, indent=1) + "\n"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="yam specs", description=__doc__.split("\n\n")[0])
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--sync", action="store_true", help="rewrite the bundled snapshot from the repo")
    g.add_argument("--check", action="store_true", help="exit 1 if the bundled snapshot differs from the repo")
    a = ap.parse_args(argv)
    if not (a.sync or a.check):
        s, _, path = load()
        print(json.dumps({**s, "arm_urdf": path}, indent=1))
        return 0
    repo = repo_root()
    if repo is None:
        print("no openyam-bench checkout with specs/ + assets/ found (set OPENYAM_REPO)", file=sys.stderr)
        return 2
    s = derive(repo)
    want_json, want_urdf = _snapshot_text(s), kinematic_urdf((repo / ARM_URDF).read_text())
    have_json = SNAPSHOT.read_text() if SNAPSHOT.exists() else ""
    have_urdf = SNAPSHOT_URDF.read_text() if SNAPSHOT_URDF.exists() else ""
    if a.check:
        stale = [p.name for p, w, h in ((SNAPSHOT, want_json, have_json), (SNAPSHOT_URDF, want_urdf, have_urdf)) if w != h]
        if stale:
            print(f"stale: {', '.join(stale)} (run yam specs --sync)", file=sys.stderr)
            return 1
        print("snapshot up to date")
        return 0
    SNAPSHOT.write_text(want_json)
    SNAPSHOT_URDF.write_text(want_urdf)
    print(f"wrote {SNAPSHOT} and {SNAPSHOT_URDF} from {repo}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
