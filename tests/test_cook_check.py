"""assets/openyam/tools/cook_check.py: the robot's collision hulls keep their faithful cooking (L12 world change).

Needs usd-core + scipy (skipped without them, like the Isaac tests without Isaac).
"""
from __future__ import annotations

import json
import shutil
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("pxr")
pytest.importorskip("scipy")
from pxr import Sdf, Usd, Vt  # noqa: E402

ASSET = Path(__file__).resolve().parents[1] / "assets" / "openyam"
sys.path.insert(0, str(ASSET / "tools"))
import cook_check as CK  # noqa: E402


def test_committed_robot_passes():
    rep = CK.check(ASSET)
    assert rep["ok"], [f for f in rep["findings"] if f["fail"]][:5]
    # 57 measured hull meshes, all fixed: 48 of the arm (link0-5, hand, wrist camera, fingers; both arms share them) and
    # the 9 of the two bracket variants (collision_<k> -> build/manifest.json)
    assert rep["counts"]["hulls measured and fixed (unique geometry)"] == 57
    assert "hulls unmeasured (unique geometry)" not in rep["counts"]


def test_build_path_cooks_every_hull():
    """The robot build already applies the fix: usd_post.py splits the hulls of build/cook_split.json and authors
    every collision hull x100 (asserted to be all of them)."""
    src = (ASSET / "tools/usd_post.py").read_text()
    assert "splits = split_dense_hulls(st, f\"/{root}\")" in src
    assert "cooked = faithful_cooking(st, f\"/{root}\")" in src and "assert len(cooked) == n_col" in src
    assert "faithful_cooking(st, geo)" in src            # the bracket variants


def test_predictor_validated_on_the_robot_measurements():
    v = CK.validate(ASSET)
    assert v["as_is"]["hulls"] == 48 and v["as_is"]["pos"] == 41 and v["as_is"]["fn"] == []   # 82 of 96 hulls (2 arms)
    assert len(v["as_is"]["fp"]) <= 2
    assert v["x100"]["cases"] == 228 and v["x100"]["fn"] == []


def test_table_hashes_are_the_meshes():
    cs = json.loads((ASSET / "build/cook_split.json").read_text())
    for k in cs["measured"]:
        assert cs["points_sha256"][k] == CK.points_sha256(CK.obj_points(ASSET / "meshes/collision" / f"{k}.obj")), k


@pytest.fixture
def arm_copy(tmp_path):
    """tmp/{usd/openyam_arm.usdc, build, meshes}: one arm, editable."""
    (tmp_path / "usd").mkdir()
    shutil.copy(ASSET / "usd/openyam_arm.usdc", tmp_path / "usd/openyam_arm.usdc")
    (tmp_path / "build").symlink_to(ASSET / "build")
    (tmp_path / "meshes").symlink_to(ASSET / "meshes")
    return tmp_path


def _edit(path: Path, fn) -> None:
    st = Usd.Stage.Open(str(path))
    fn(st)
    st.GetRootLayer().Save()


def _fails(rep):
    return sorted((f["rule"], f["where"].split("/")[-1]) for f in rep["findings"] if f["fail"])


def test_unfixed_hull_fails(arm_copy):
    assert CK.check(arm_copy)["ok"]

    def strip(st):   # the left pad hull as the 157b74e build had it: no x100 ops
        p = [q for q in st.Traverse() if q.GetName() == "left_finger_c0"][-1]
        p.GetAttribute("xformOpOrder").Set([x for x in p.GetAttribute("xformOpOrder").Get() if "cook" not in x])
    _edit(arm_copy / "usd/openyam_arm.usdc", strip)
    assert _fails(CK.check(arm_copy)) == [("a", "left_finger_c0")]


def test_missing_piece_and_broken_tiling_fail(arm_copy):
    def shrink(st):   # one piece of the split link3_c4 shrunk 2 %: the pieces no longer tile the mesh's hull
        p = [q for q in st.Traverse() if q.GetName() == "link3_c4_s3"][-1]
        X = np.array(p.GetAttribute("points").Get(), dtype=np.float32)
        p.GetAttribute("points").Set(Vt.Vec3fArray.FromNumpy(X * np.float32(0.98)))
    _edit(arm_copy / "usd/openyam_arm.usdc", shrink)
    assert _fails(CK.check(arm_copy)) == [("c", "link3_c4")]

    def drop(st):     # a piece gone: split depth 3 needs 8
        p = [q for q in st.Traverse() if q.GetName() == "link3_c4_s3"][-1]
        st.RemovePrim(p.GetPath())
    _edit(arm_copy / "usd/openyam_arm.usdc", drop)
    assert _fails(CK.check(arm_copy)) == [("a", "link3_c4")]


def test_build_never_trusts_a_new_or_changed_mesh(tmp_path):
    """usd_post.py split_dense_hulls logs every hull table_status() does not vouch for."""
    cs = json.loads((ASSET / "build/cook_split.json").read_text())
    assert all(CK.table_status(k, cs) is None for k in cs["measured"])
    assert CK.table_status("link9_c0", cs) == "not measured by tools/cook_split_probe.py"
    (tmp_path / "meshes/collision").mkdir(parents=True)
    src = (ASSET / "meshes/collision/link3_c4.obj").read_text().splitlines()
    i = next(n for n, ln in enumerate(src) if ln.startswith("v "))
    x, y, z = (float(v) for v in src[i].split()[1:4])
    src[i] = f"v {x * 1.01:.8f} {y:.8f} {z:.8f}"
    (tmp_path / "meshes/collision/link3_c4.obj").write_text("\n".join(src) + "\n")
    assert CK.table_status("link3_c4", cs, tmp_path) == "its mesh changed since the probe (points sha256)"
    assert "table_status(_hull_key(p.GetName()), table, ASSET)" in (ASSET / "tools/usd_post.py").read_text()
