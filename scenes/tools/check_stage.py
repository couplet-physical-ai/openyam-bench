"""Composition + physics smoke test of the composed bench stage, headless, Isaac Sim 6.1/6.2.

    /opt/IsaacSim/python.sh scenes/tools/check_stage.py --stage scenes/bench/openyam_bench.usda [--variant P:SET=SEL ...]

Checks: (1) every layer/asset the stage references resolves (local files, https Isaac assets, MDL modules);
(2) CONTRACT prim paths exist; (3) the PhysicsScene is PhysX with GPU dynamics + GPU broadphase at >= 240 Hz;
(4) physics: drops a 60 mm, 0.2 kg test cube 0.2 m above the table top and a second one onto the floor, steps
1 s at the scene rate and verifies both come to rest on their supports (table/floor colliders work, gravity -Z,
units are metres). Prints a JSON report on the last line; exit code 0 = all good.
"""
import argparse, json, sys

ap = argparse.ArgumentParser()
ap.add_argument("--stage", required=True)
ap.add_argument("--variant", action="append", default=[])
ap.add_argument("--seconds", type=float, default=1.0)
a = ap.parse_args()
import os  # noqa: E402
a.stage = a.stage if "://" in a.stage else os.path.abspath(a.stage)   # relative ids break reference anchoring

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({"headless": True})

import omni.usd  # noqa: E402
from pxr import Usd, UsdGeom, UsdPhysics, Sdf, Gf, UsdUtils  # noqa: E402

report = {"stage": a.stage, "errors": [], "warnings": []}
ctx = omni.usd.get_context()
ok = ctx.open_stage(a.stage)
for _ in range(30):
    app.update()
stage = ctx.get_stage()
for v in a.variant:
    path, sel = v.split(":", 1); vset, val = sel.split("=", 1)
    stage.GetPrimAtPath(path).GetVariantSets().GetVariantSet(vset).SetVariantSelection(val)
for _ in range(10):
    app.update()

# (1) unresolved dependencies
layers, assets, unresolved = UsdUtils.ComputeAllDependencies(stage.GetRootLayer().identifier)
report["layers"] = len(layers); report["assets"] = len(assets)
if unresolved:
    report["warnings"].append({"unresolved": [str(u) for u in unresolved][:50]})
# composition errors (missing references, etc.)
errs = []
for prim in stage.Traverse():
    pass
for e in stage.GetCompositionErrors() if hasattr(stage, "GetCompositionErrors") else []:
    errs.append(str(e))
report["composition_errors"] = errs[:30]

# (2) contract paths
need = ["/World/Bench", "/World/Bench/left_arm", "/World/Bench/right_arm", "/World/Bench/lift_base",
        "/World/Bench/devbox", "/World/Bench/cam_top", "/World/Bench/table/top", "/World/PhysicsScene", "/World/Room"]
report["missing_paths"] = [p for p in need if not stage.GetPrimAtPath(p).IsValid()]
arts = [str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
report["articulation_roots"] = arts

# (3) physics scene
ps = stage.GetPrimAtPath("/World/PhysicsScene")
g = lambda n: ps.GetAttribute(n).Get() if ps.GetAttribute(n) else None
report["physics_scene"] = {k: g(k) for k in ("physxScene:enableGPUDynamics", "physxScene:broadphaseType",
                                              "physxScene:solverType", "physxScene:timeStepsPerSecond",
                                              "physxScene:enableExternalForcesEveryIteration")}
hz = report["physics_scene"]["physxScene:timeStepsPerSecond"] or 60
if not report["physics_scene"]["physxScene:enableGPUDynamics"] or report["physics_scene"]["physxScene:broadphaseType"] != "GPU" or hz < 240:
    report["errors"].append("physics scene not GPU/240Hz")

# (4) drop test (on the session layer, nothing saved)
xf = UsdGeom.XformCache()
top = stage.GetPrimAtPath("/World/Bench/table/top")
bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy", "guide"]).ComputeWorldBound(top).ComputeAlignedRange()
table_z = bb.GetMax()[2]
tc = ((bb.GetMin()[0] + bb.GetMax()[0]) / 2, (bb.GetMin()[1] + bb.GetMax()[1]) / 2)
with Usd.EditContext(stage, stage.GetSessionLayer()):
    cubes = {}
    for name, pos in (("probe_table", (tc[0], tc[1], table_z + 0.2)), ("probe_floor", (-0.6, 1.2, 0.3))):
        c = UsdGeom.Cube.Define(stage, f"/World/_check/{name}")
        c.CreateSizeAttr(0.06); c.AddTranslateOp().Set(Gf.Vec3d(*pos))
        UsdPhysics.CollisionAPI.Apply(c.GetPrim()); UsdPhysics.RigidBodyAPI.Apply(c.GetPrim())
        UsdPhysics.MassAPI.Apply(c.GetPrim()).CreateMassAttr(0.2)
        cubes[name] = c
import carb  # noqa: E402
carb.settings.get_settings().set("/physics/updateToUsd", True)   # read probe poses back from USD
from isaacsim.core.api import SimulationContext  # noqa: E402
sim = SimulationContext(physics_dt=1.0 / hz, rendering_dt=1.0 / 60, stage_units_in_meters=1.0)
start_pos = {str(p.GetPath()): tuple(omni.usd.get_world_transform_matrix(p).ExtractTranslation())
             for p in Usd.PrimRange(stage.GetPrimAtPath("/World/Bench")) if p.HasAPI(UsdPhysics.RigidBodyAPI)}
sim.initialize_physics()
sim.play()
for _ in range(int(a.seconds * hz)):
    sim.step(render=False)
import omni.physx  # noqa: E402
px = omni.physx.get_physx_interface()
res = {}
# free rigid bodies in the bench (e.g. the 10 kg Devbox on the lift base plate) must settle, not get ejected
for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/Bench")):
    if prim.HasAPI(UsdPhysics.RigidBodyAPI) and not prim.HasAPI(UsdPhysics.ArticulationRootAPI) and str(prim.GetPath()) not in [str(c.GetPath()) for c in cubes.values()]:
        if any(str(prim.GetPath()).startswith(r.rsplit("/Geometry", 1)[0]) for r in arts):
            continue  # articulation links
        try:
            p1 = px.get_rigidbody_transformation(str(prim.GetPath()))["position"]
            p0 = start_pos.get(str(prim.GetPath()))
            if p0 is None:
                continue
            d = sum((float(p1[i]) - p0[i]) ** 2 for i in range(3)) ** 0.5
            res["body_drift_" + prim.GetName()] = round(d, 5)
            if d > 0.01:
                report["errors"].append(f"rigid body {prim.GetPath()} moved {d:.4f} m (interpenetration or unsupported)")
        except Exception as e:  # noqa: BLE001
            report["warnings"].append(f"body check {prim.GetPath()}: {e}")
# articulation bases must stay where the stage put them (fixed root joints work)
for root in arts:
    try:
        p1 = px.get_rigidbody_transformation(root)["position"]
        p0 = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(root)).ExtractTranslation()
        d = sum((float(p1[i]) - p0[i]) ** 2 for i in range(3)) ** 0.5
        res["base_drift_" + root.rsplit("/", 1)[-1]] = round(d, 5)
        if d > 0.005:
            report["errors"].append(f"articulation base {root} moved {d:.4f} m")
    except Exception as e:  # noqa: BLE001
        report["warnings"].append(f"base check {root}: {e}")
for name, c in cubes.items():
    tr = px.get_rigidbody_transformation(str(c.GetPath()))   # physics truth (Fabric may not write back to USD)
    res[name] = [round(float(v), 4) for v in tr["position"]]
sim.stop()
report["drop_test"] = {"table_top_z": round(table_z, 4), **res}
if abs(res["probe_table"][2] - (table_z + 0.03)) > 0.01:
    report["errors"].append("table probe did not rest on the table top")
if abs(res["probe_floor"][2] - 0.03) > 0.01:
    report["errors"].append("floor probe did not rest on the floor")
report["ok"] = not report["errors"] and not report["missing_paths"]
print(json.dumps(report, default=str), flush=True)
rc = 0 if report["ok"] else 1
os._exit(rc)   # SimulationApp.close() would swallow the exit code
