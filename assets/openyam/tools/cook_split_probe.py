#!/usr/bin/env python3
"""Writes build/cook_split.json: the split depth per convex collision hull, from PhysX read-backs (L12 faithful cooking).

  source ~/isaaclab3/env.sh && python assets/openyam/tools/cook_split_probe.py      # on an Isaac box, then usd_post.py

For every hull in meshes/collision/*.obj (the meshes the URDF importer reads; the USD points are these vertices): the
hull authored x100 about its centroid with a 0.01 scale op (tools/cook_split.py), split to depth 0..--max-depth
(1, 2, 4, 8 pieces that tile the authored hull exactly), each case on its own kinematic body in a stage holding the
bench scene's PhysicsScene (GPU dynamics, as the lanes). One step, then PhysX's property query (cooked volume per
piece) and the cooking interface (cooked polygons / vertices). Rule: a hull whose x100 cooked volume is more than
--threshold-pct below authored gets the smallest depth whose cooked total is within --target-pct of authored (no
piece above its authored volume by more than --target-pct). Measurement-driven geometry only: nothing physical is tuned.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ASSET = HERE.parent
REPO = ASSET.parent.parent
sys.path.insert(0, str(HERE))


def _block(text, start):
    open_, close = text[start], {"(": ")", "{": "}"}[text[start]]
    depth = 0
    for i in range(start, len(text)):
        if text[i] == open_:
            depth += 1
        elif text[i] == close:
            depth -= 1
            if depth == 0:
                return text[start:i + 1]
    raise ValueError("unbalanced")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-json", default=str(ASSET / "build/cook_split.json"))
    ap.add_argument("--scene", default=str(REPO / "scenes/bench/openyam_bench.usda"), help="usda holding the PhysicsScene to copy")
    ap.add_argument("--max-depth", type=int, default=3)
    ap.add_argument("--threshold-pct", type=float, default=1.0)
    ap.add_argument("--target-pct", type=float, default=0.5)
    a = ap.parse_args()
    import numpy as np
    import trimesh
    from cook_split import split_depth, x100

    t = Path(a.scene).read_text()
    j = t.index('def PhysicsScene "PhysicsScene"')
    scene = t[j:t.index("{", t.index(")", j))] + _block(t, t.index("{", t.index(")", j)))
    tmp = Path(tempfile.mkdtemp(prefix="cooksplit_")) / "stage.usda"
    tmp.write_text('#usda 1.0\n(\n    defaultPrim = "World"\n    kilogramsPerUnit = 1\n    metersPerUnit = 1\n    upAxis = "Z"\n)\n\n'
                   'def Xform "World"\n{\n    ' + scene + '\n}\n')
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    import omni.kit.app
    import omni.physx
    import omni.usd
    from omni.physx import get_physx_property_query_interface
    from omni.physx.bindings._physx import PhysxPropertyQueryMode
    from pxr import Gf, PhysicsSchemaTools as PST, Sdf, UsdGeom, UsdPhysics
    from scipy.spatial import ConvexHull

    ctx = omni.usd.get_context()
    ctx.open_stage(str(tmp))
    for _ in range(10):
        app.update()
    st = ctx.get_stage()
    sc = [p for p in st.Traverse() if p.IsA(UsdPhysics.Scene)][0]
    sc.CreateAttribute("physics:gravityMagnitude", Sdf.ValueTypeNames.Float).Set(0.0)
    hulls = {}
    for f in sorted((ASSET / "meshes/collision").glob("*.obj")):
        V = np.asarray(trimesh.load(f, force="mesh", process=False).vertices, dtype=np.float32).astype(np.float64)
        hulls[f.stem] = V
    cases = []
    k = 0
    for nm, P in hulls.items():
        for depth in range(a.max_depth + 1):
            pieces = split_depth(P, depth)
            bp = f"/World/b{k:04d}"
            x = UsdGeom.Xform.Define(st, bp)
            x.AddTranslateOp().Set(Gf.Vec3d(1.5 * (k % 30), 1.5 * (k // 30), 1.0))
            UsdPhysics.RigidBodyAPI.Apply(x.GetPrim()).CreateKinematicEnabledAttr().Set(True)
            k += 1
            paths, auth = [], []
            for i, Q in enumerate(pieces):
                h = ConvexHull(Q)
                c, q = x100(Q[h.vertices])
                m = UsdGeom.Mesh.Define(st, f"{bp}/p{i}")
                m.CreatePointsAttr([Gf.Vec3f(*[float(v) for v in r]) for r in q])
                hq = ConvexHull(q.astype(np.float64))
                m.CreateFaceVertexCountsAttr([3] * len(hq.simplices))
                m.CreateFaceVertexIndicesAttr([int(v) for tri in hq.simplices for v in tri])
                m.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, "cookCentroid").Set(Gf.Vec3d(*[float(v) for v in c]))
                m.AddScaleOp(UsdGeom.XformOp.PrecisionDouble, "cookScale").Set(Gf.Vec3d(0.01, 0.01, 0.01))
                UsdPhysics.CollisionAPI.Apply(m.GetPrim())
                UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr("convexHull")
                paths.append(f"{bp}/p{i}")
                auth.append(float(h.volume) * 1e9)
            cases.append({"hull": nm, "depth": depth, "body": bp, "paths": paths, "authored_mm3": auth})
    for _ in range(5):
        app.update()
    simi = omni.physx.get_physx_simulation_interface()
    simi.attach_stage(ctx.get_stage_id())
    simi.simulate(1.0 / 480.0, 0.0)
    simi.fetch_results()
    cook_if = omni.physx.get_physx_cooking_interface()
    for cs in cases:
        vols = {}

        def col_fn(ci, vols=vols):
            vols[str(PST.intToSdfPath(ci.path_id))] = float(ci.volume) * 1e9
        get_physx_property_query_interface().query_prim(
            stage_id=ctx.get_stage_id(), prim_id=PST.sdfPathToInt(Sdf.Path(cs["body"])),
            query_mode=PhysxPropertyQueryMode.QUERY_RIGID_BODY_WITH_COLLIDERS, collider_fn=col_fn, timeout_ms=60000)
        cooked = [vols.get(p_) for p_ in cs["paths"]]
        assert all(v is not None for v in cooked), cs["body"]
        cs["cooked_mm3"] = cooked
        cs["loss_pct"] = 100.0 * (sum(cooked) - sum(cs["authored_mm3"])) / sum(cs["authored_mm3"])
        cs["piece_max_gain_pct"] = max(100.0 * (c_ - a_) / a_ for c_, a_ in zip(cooked, cs["authored_mm3"]))
        vp = []
        for pth in cs["paths"]:
            got = {}

            def on_result(result, convexes, got=got):
                got["c"] = [(len(cv.vertices), len(cv.polygons)) for cv in convexes]
            cook_if.request_convex_collision_representation(ctx.get_stage_id(), PST.sdfPathToInt(Sdf.Path(pth)), False, on_result)
            vp.append(got.get("c", [(None, None)])[0])
        cs["cooked_vertices_polygons"] = vp
        print(f"[cook_split_probe] {cs['hull']:<24} depth {cs['depth']} pieces {len(cs['paths']):2d} loss {cs['loss_pct']:+7.3f} % "
              f"max polygons {max((p_[1] or 0) for p_ in vp)}", flush=True)
    depth, measured, unmet = {}, {}, []
    for nm in hulls:
        rows = sorted((c for c in cases if c["hull"] == nm), key=lambda c: c["depth"])
        measured[nm] = {f"d{c['depth']}": {"loss_pct": round(c["loss_pct"], 4), "pieces": len(c["paths"]),
                                           "max_cooked_polygons": max((p_[1] or 0) for p_ in c["cooked_vertices_polygons"])}
                        for c in rows}
        if rows[0]["loss_pct"] >= -a.threshold_pct:
            continue
        ok = [c for c in rows if abs(c["loss_pct"]) <= a.target_pct and c["piece_max_gain_pct"] <= a.target_pct]
        depth[nm] = ok[0]["depth"] if ok else a.max_depth
        if not ok:
            unmet.append(nm)
    out = {"what": "split depth per convex collision hull (tools/cook_split.py split_depth; usd_post.py reads it)",
           "rule": f"x{100} cooking for every hull; a hull whose x100 cooked volume is more than {a.threshold_pct} % below authored "
                   f"gets the smallest depth (<= {a.max_depth}) whose cooked total is within {a.target_pct} % of authored",
           "measured_with": {"kit": omni.kit.app.get_app().get_build_version(), "scene": str(Path(a.scene).relative_to(REPO)),
                             "query": "PhysX property query (cooked volume) after one step, kinematic bodies"},
           "depth": depth, "target_not_met": unmet, "measured": measured,
           # the geometry each measurement is of (tools/cook_check.py: a hull whose mesh changed is not trusted)
           "points_sha256": {nm: hashlib.sha256(np.ascontiguousarray(np.asarray(P, dtype="<f4")).tobytes()).hexdigest()
                             for nm, P in hulls.items()}}
    Path(a.out_json).write_text(json.dumps(out, indent=1) + "\n")
    print("[cook_split_probe] wrote", a.out_json, "split", len(depth), "hulls; target not met:", unmet, flush=True)
    app.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
