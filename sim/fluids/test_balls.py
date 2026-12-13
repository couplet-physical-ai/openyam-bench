"""Pitcher of rigid steel balls on a table, no arms: does it settle? argv: n_balls [variant]"""
import json, os, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np, omni.physx, omni.usd  # noqa: E402
from pxr import PhysxSchema, UsdGeom, UsdPhysics  # noqa: E402
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
from sim.fluids import pour_setup as ps, usdbuild as ub  # noqa: E402
n = int(sys.argv[1]) if len(sys.argv) > 1 else 200
variant = sys.argv[2] if len(sys.argv) > 2 else "base"
ctx = omni.usd.get_context(); ctx.new_stage(); stage = ctx.get_stage()
info = ps.build(stage, pitcher_kinematic=False, studio=False, cup_pos=(0.5, 0.5, 0.0005), pitcher_pos=(0.0, 0.0, 0.0005),
                balls=dict(n=n, d=0.006, rho=7850.0, ccd=False))
top = ub.add_box(stage, "/World/table", (0, 0, -0.02), (1.0, 1.0, 0.02))
if variant == "convex":
    b = stage.GetPrimAtPath(ps.PATHS["pitcher"] + "/body")
    UsdPhysics.MeshCollisionAPI(b).GetApproximationAttr().Set("convexDecomposition")
if variant == "nopitchercol":
    b = stage.GetPrimAtPath(ps.PATHS["pitcher"] + "/body")
    UsdPhysics.CollisionAPI(b).GetCollisionEnabledAttr().Set(False)
if variant == "cpu":
    sc = PhysxSchema.PhysxSceneAPI(stage.GetPrimAtPath(ps.PATHS["scene"]))
    sc.GetEnableGPUDynamicsAttr().Set(False); sc.GetBroadphaseTypeAttr().Set("MBP")
b = stage.GetPrimAtPath(ps.PATHS["pitcher"] + "/body")
print("BODY", {a.GetName(): a.Get() for a in b.GetAttributes() if a.HasAuthoredValue() and ("physx" in a.GetName() or "physics" in a.GetName())}, flush=True)
sim = omni.physx.get_physx_simulation_interface(); sim.attach_stage(ctx.get_stage_id())
from omni.physics import tensors  # noqa: E402
sim.simulate(1 / 480, 0); sim.fetch_results()
sv = tensors.create_simulation_view("numpy"); sv.set_subspace_roots("/")
bv = sv.create_rigid_body_view(ps.PATHS["balls"] + "/b_*"); pv = sv.create_rigid_body_view(ps.PATHS["pitcher"])
P0 = np.asarray(bv.get_transforms())[:, :3].copy()
t = 1 / 480
for k in range(1, 961):
    sim.simulate(1 / 480, t); sim.fetch_results(); t += 1 / 480
    if k in (8, 60, 240, 960):
        P = np.asarray(bv.get_transforms())[:, :3]; V = np.asarray(bv.get_velocities())[:, :3]
        pz = np.asarray(pv.get_transforms())[0, 2]
        print("STEP", k, json.dumps(dict(variant=variant, pitcher_z=float(pz), max_move_mm=float(np.linalg.norm(P - P0, axis=1).max() * 1000),
              max_v=float(np.linalg.norm(V, axis=1).max()), below_floor=int((P[:, 2] < 0).sum()))), flush=True)
app.close()
