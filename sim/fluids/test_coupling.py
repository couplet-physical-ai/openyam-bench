"""Does the PBD water's weight reach the glass? Pitcher (+/- water) on a spring scale (prismatic plate, k=2000 N/m)."""
import json, os, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np, omni.physx, omni.usd
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
from sim.fluids import pour_setup as ps, usdbuild as ub
water = sys.argv[1] == "water"
ub.WATER.update({"particle_contact_offset": 0.002})
fill_ml = float(sys.argv[3]) if len(sys.argv) > 3 else 500.0
if len(sys.argv) > 4:
    ub.WATER["rho_phys"] = float(sys.argv[4])
ctx = omni.usd.get_context(); ctx.new_stage(); stage = ctx.get_stage()
info = ps.build(stage, pitcher_kinematic=False, studio=False, cup_pos=(0.5, 0.5, 0.0), pitcher_pos=(0.0, 0.0, 0.0205), fill_ml=fill_ml)
mode = sys.argv[2] if len(sys.argv) > 2 else "default"
if not water:
    stage.RemovePrim(ps.PATHS["fluid"]); stage.RemovePrim(ps.PATHS["particles"])
else:
    mp = UsdPhysics.MassAPI(stage.GetPrimAtPath(ps.PATHS["particles"]))
    if mode == "density":
        mp.GetMassAttr().Set(0.0); mp.GetDensityAttr().Set(1000.0)
    elif mode.startswith("rho"):
        mp.GetMassAttr().Set(0.0); mp.GetDensityAttr().Set(float(mode[3:]))
    elif mode == "x10":
        mp.GetMassAttr().Set(mp.GetMassAttr().Get() * 10)
plate = ub.add_box(stage, "/World/plate", (0, 0, 0.01), (0.1, 0.1, 0.01))
UsdPhysics.RigidBodyAPI.Apply(plate.GetPrim()); UsdPhysics.MassAPI.Apply(plate.GetPrim()).CreateMassAttr(0.1)
ub.collision_offsets(plate.GetPrim(), 0.004, 0.0)
j = UsdPhysics.PrismaticJoint.Define(stage, "/World/scale"); j.CreateAxisAttr("Z")
j.CreateBody1Rel().SetTargets([Sdf.Path("/World/plate")]); j.CreateLocalPos0Attr(Gf.Vec3f(0, 0, 0.01))
d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear"); d.CreateStiffnessAttr(2000.0); d.CreateDampingAttr(60.0); d.CreateTargetPositionAttr(0.0)
sim = omni.physx.get_physx_simulation_interface(); sim.attach_stage(ctx.get_stage_id())
t = 0.0
for i in range(480 * 3):
    sim.simulate(1 / 480, t); sim.fetch_results(); t += 1 / 480
z = ps.world_pose(stage, "/World/plate")[0][2] - 0.01
m_eff = -z * 2000.0 / 9.81 - 0.1
print("RESULT", json.dumps(dict(water=water, mode=mode, plate_dz_mm=z * 1000, weighed_kg=m_eff, glass_kg=info["pitcher"]["mass"],
                                water_kg=info.get("water_mass", 0.0), liquid_ml=info.get("liquid_ml"), rho_phys=ub.WATER["rho_phys"],
                                expected_total_kg=info["pitcher"]["mass"] + info.get("water_mass", 0.0))), flush=True)
app.close()
