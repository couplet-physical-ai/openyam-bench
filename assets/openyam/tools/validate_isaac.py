#!/usr/bin/env python3
"""Validate the OpenYAM USD assets in Isaac Sim (6.2 primary, 6.1 compatibility).

  source ~/isaaclab3/env.sh && python assets/openyam/tools/validate_isaac.py --out assets/openyam/validation/isaac62
  /opt/IsaacSim/python.sh assets/openyam/tools/validate_isaac.py --out assets/openyam/validation/isaac61 --quick

Checks (results in <out>/report.json, renders <out>/*.png):
  1 articulation parses (DOF names/count, bodies, mass) at a non-origin placement (fixed root follows the prim)
  2 gravity hold under PD at Anvil's ready pose, both control variants (anvil_teleop / sim_hold)
  3 joint sweep: each arm joint tracks a +-0.4 rad step from the ready pose; no NaN / blow-up
  4 grasp: gripper closes on a 30 mm cylinder (0.10 kg) resting on a pedestal, arm lifts 6 cm, cylinder stays held
  5 bimanual asset loads: two articulations, follower_l_/follower_r_ joint names
No joint limits exist in the model (CONTRACT); the sweep only exercises tracking.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--quick", action="store_true", help="load + articulation + hold only")
ap.add_argument("--no-render", action="store_true")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "width": 1280, "height": 720})

import numpy as np  # noqa: E402
import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402

HERE = Path(__file__).resolve().parent
ASSET = HERE.parent
OUT = Path(args.out)
OUT.mkdir(parents=True, exist_ok=True)
REPORT: dict = {"isaac_version": None, "checks": {}}
try:
    from isaacsim.core.version import get_version

    REPORT["isaac_version"] = ".".join(str(x) for x in get_version()[:3]) if get_version() else None
except Exception:
    try:
        REPORT["isaac_version"] = omni.kit.app.get_app().get_build_version()
    except Exception:
        pass

DT = 1.0 / 240.0
HOME_B = [0.0, 0.55, 0.573, 0.2, 0.0, 0.0]
TABLE_TOP = 0.75
ARM_POS = (0.3, -0.2, TABLE_TOP + 0.010)  # link0 origin = TOP of the 10 mm base plate (Anvil convention)


def log(*a):
    print("[validate]", *a, flush=True)


def new_stage():
    ctx = omni.usd.get_context()
    ctx.new_stage()
    st = ctx.get_stage()
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(st, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(st, 1.0)
    UsdGeom.Xform.Define(st, "/World")
    scene = UsdPhysics.Scene.Define(st, "/World/physicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    try:
        from pxr import PhysxSchema

        ps = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
        ps.CreateTimeStepsPerSecondAttr(int(1 / DT))
        ps.CreateEnableCCDAttr(True)
    except Exception as e:
        log("PhysxSceneAPI not applied:", e)
    light = UsdLux.DomeLight.Define(st, "/World/Dome")
    light.CreateIntensityAttr(900)
    sun = UsdLux.DistantLight.Define(st, "/World/Sun")
    sun.CreateIntensityAttr(2500)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-35, 25, 0))
    # floor + table
    for name, size, pos, col in (("floor", (6, 6, 0.02), (0, 0, -0.01), (0.55, 0.55, 0.56)),
                                 ("table", (1.2, 0.8, 0.04), (0.45, -0.2, 0.73), (0.78, 0.74, 0.68))):
        cube = UsdGeom.Cube.Define(st, f"/World/{name}")
        cube.CreateSizeAttr(1.0)
        x = UsdGeom.Xformable(cube)
        x.AddTranslateOp().Set(Gf.Vec3d(*pos))
        x.AddScaleOp().Set(Gf.Vec3f(*size))
        cube.CreateDisplayColorAttr([Gf.Vec3f(*col)])
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return st


def add_ref(st, path, usd_file, pos=(0, 0, 0), variant=None):
    x = UsdGeom.Xform.Define(st, path)
    x.GetPrim().GetReferences().AddReference(str(usd_file))
    x.ClearXformOpOrder()
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    if variant:
        vs = x.GetPrim().GetVariantSets().GetVariantSet("control")
        if vs:
            vs.SetVariantSelection(variant)
    FF["on"] = (variant or "anvil_teleop") == "anvil_teleop"  # default variant needs the controller feed-forward
    FF["grip_variant"] = (variant or "anvil_teleop").startswith("anvil_teleop")  # Anvil gripper: weak PD + closing FF
    FF["grip_close"] = False
    return x.GetPrim()


def find_root(st, under):
    for p in Usd.PrimRange(st.GetPrimAtPath(under)):
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            return str(p.GetPath())
    return None


ARTS = []


def steps(n):
    from isaacsim.core.simulation_manager import SimulationManager as SM

    if not FF["on"] and not (FF.get("grip_variant") and FF.get("grip_close")):
        SM.step(steps=n)
        return
    for _ in range(n):
        for a in ARTS:
            apply_ff(a)
        SM.step(steps=1)


class Sim:
    """Physics via Isaac's SimulationManager (CPU PhysX, numpy tensors); physics steps without rendering."""

    def __init__(self, st, roots):
        from isaacsim.core.simulation_manager import SimulationManager as SM

        self.SM = SM
        try:
            if SM.get_active_physics_engine() != "physx":
                SM.switch_physics_engine("physx")
        except Exception as e:
            log("engine switch:", e)
        SM.set_backend("numpy")
        SM.setup_simulation(dt=DT, device="cpu")
        self.tl = omni.timeline.get_timeline_interface()
        self.tl.play()
        app.update()
        SM.initialize_physics()
        self.view = SM.get_physics_sim_view()
        if self.view is None:
            raise RuntimeError("no physics simulation view")
        self.arts = {r: self.view.create_articulation_view(r) for r in roots}
        ARTS.clear()
        ARTS.extend(self.arts.values())
        SM.step(steps=1)

    def art(self, r):
        return self.arts[r]

    def stop(self):
        self.tl.stop()
        app.update()


def gravity_ff(a):
    """Gravity compensation torques of the articulation model (the payload is not included, like Anvil)."""
    for fn in ("get_gravity_compensation_forces", "get_generalized_gravity_forces"):
        if hasattr(a, fn):
            g = np.asarray(getattr(a, fn)(), dtype=np.float32).reshape(1, -1)
            return g[:, -int(a.max_dofs):]  # PhysX returns 6 root entries first (also for a fixed base)
    raise RuntimeError("articulation view exposes no gravity-compensation forces")


FF = {"on": False}


GRIP_FF_N = 0.8 / 0.0174949  # Anvil gripper_feedforward_torque 0.8 N*m through r = 0.0174949 m/rad (specs: gripper)
GRIP_ERR = 0.003  # Anvil error_threshold: FF only while the finger is held off its target (blocked by an object)


def apply_ff(a):
    n = int(a.max_dofs)
    f = np.zeros((1, n), dtype=np.float32)
    if FF["on"]:
        f += gravity_ff(a)
    if FF.get("grip_variant") and FF.get("grip_close"):
        names = list(a.shared_metatype.dof_names)
        i = names.index([d for d in names if d.endswith("finger_joint1")][0])
        q = a.get_dof_positions()[0]
        tgt = a.get_dof_position_targets()[0]
        if q[i] - tgt[i] > GRIP_ERR:
            f[0, i] -= GRIP_FF_N
    a.set_dof_actuation_forces(f, np.arange(1, dtype=np.int32))


def dof_names(a):
    try:
        return list(a.shared_metatype.dof_names)
    except Exception:
        return None


def set_targets(a, q):
    a.set_dof_position_targets(np.asarray(q, dtype=np.float32)[None], np.arange(1, dtype=np.int32))


def set_state(a, q):
    idx = np.arange(1, dtype=np.int32)
    a.set_dof_positions(np.asarray(q, dtype=np.float32)[None], idx)
    a.set_dof_velocities(np.zeros((1, len(q)), dtype=np.float32), idx)
    set_targets(a, q)


def capture(st, cam_path, fname, eye, target):
    if args.no_render:
        return None
    try:
        cam = UsdGeom.Camera.Define(st, cam_path)
        cam.CreateFocalLengthAttr(28.0)
        cam.CreateHorizontalApertureAttr(36.0)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))  # USD default near plane is 1 m
        x = UsdGeom.Xformable(cam)
        x.ClearXformOpOrder()
        m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*[float(v) for v in eye]), Gf.Vec3d(*[float(v) for v in target]), Gf.Vec3d(0, 0, 1)).GetInverse()
        x.AddTransformOp().Set(m)
        import omni.replicator.core as rep

        rp = rep.create.render_product(cam_path, (1280, 720))
        ann = rep.AnnotatorRegistry.get_annotator("rgb")
        ann.attach([rp])
        for _ in range(6):
            app.update()
        rep.orchestrator.step(rt_subframes=16, delta_time=0.0, pause_timeline=False)
        data = ann.get_data()
        from PIL import Image

        img = Image.fromarray(np.asarray(data)[..., :3])
        img.save(OUT / fname)
        ann.detach()
        rp.destroy()
        return fname
    except Exception as e:  # rendering is evidence, not a gate
        log("capture failed", fname, e)
        return None


def check_arm(variant):
    st = new_stage()
    add_ref(st, "/World/openyam_arm", ASSET / "usd/openyam_arm.usda", ARM_POS, variant)
    root = find_root(st, "/World/openyam_arm")
    sim = Sim(st, [root])
    a = sim.art(root)
    names = dof_names(a)
    res = {"variant": variant, "gravity_feedforward": FF["on"], "articulation_root": root, "dof_count": int(a.max_dofs),
           "dof_names": names, "count": int(a.count)}
    try:
        res["body_names"] = list(a.shared_metatype.link_names)
        masses = a.get_masses()
        res["total_mass_kg"] = float(np.sum(masses))
    except Exception as e:
        res["mass_err"] = str(e)
    n = int(a.max_dofs)
    jidx = [names.index(j) for j in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")]
    fidx = names.index("finger_joint1")
    q0 = np.zeros(n, dtype=np.float32)
    for k, i in enumerate(jidx):
        q0[i] = HOME_B[k]
    q0[fidx] = 0.044
    if "finger_joint2" in names:
        q0[names.index("finger_joint2")] = 0.044
    set_state(a, q0)
    steps(int(3.0 / DT))
    q = a.get_dof_positions()[0]
    err = np.abs(q[jidx] - q0[jidx])
    res["hold_target"] = q0[jidx].tolist()
    res["hold_q_after_3s"] = q[jidx].tolist()
    res["hold_max_err_rad"] = float(err.max())
    res["hold_finger"] = [float(q[fidx]), float(q[names.index("finger_joint2")]) if "finger_joint2" in names else None]
    tf = a.get_link_transforms()[0]
    res["link0_world_pos"] = tf[0][:3].tolist()
    res["root_follows_prim"] = bool(np.allclose(tf[0][:3], ARM_POS, atol=2e-3))
    res["nan"] = bool(np.isnan(q).any())
    sim.stop()
    return res, st


def sweep():
    st = new_stage()
    add_ref(st, "/World/openyam_arm", ASSET / "usd/openyam_arm.usda", ARM_POS, "sim_hold")
    root = find_root(st, "/World/openyam_arm")
    sim = Sim(st, [root])
    a = sim.art(root)
    names = dof_names(a)
    n = int(a.max_dofs)
    jidx = [names.index(j) for j in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")]
    q0 = np.zeros(n, dtype=np.float32)
    for k, i in enumerate(jidx):
        q0[i] = HOME_B[k]
    set_state(a, q0)
    steps(int(1.0 / DT))
    out = {}
    for k, i in enumerate(jidx):
        rows = []
        for delta in (0.4, -0.4, 0.0):
            tgt = q0.copy()
            tgt[i] = q0[i] + delta
            set_targets(a, tgt)
            steps(int(1.5 / DT))
            q = a.get_dof_positions()[0]
            rows.append(dict(target=float(tgt[i]), reached=float(q[i]), err=float(abs(q[i] - tgt[i]))))
        out[names[i]] = rows
    q = a.get_dof_positions()[0]
    sim.stop()
    return {"steps": out, "max_err_rad": max(r["err"] for v in out.values() for r in v), "nan": bool(np.isnan(q).any())}


GRASP = dict(radius=0.015, height=0.10, mass=0.10, x=0.30)


def ik_top_down(z):
    """Top-down grasp pose (approach -Z, fingers along world Y) at (x, 0, z) in the arm frame, picked
    inside Anvil's reference ranges (the model itself is unlimited)."""
    sys.path.insert(0, str(HERE))
    from yam_kin import Chain

    ch = Chain(str(ASSET / "urdf/openyam.urdf"))
    R = np.column_stack([[1, 0, 0], [0, -1, 0], [0, 0, -1]]).astype(float)
    best = None
    for seed in ([0.0, 1.69, 1.35, -1.25, 0.0, 0.0], [0.0, 1.69, 1.35, -1.25, 0.0, 1.5708], [0.0, 1.69, 1.35, -1.25, 0.0, -1.5708],
                 [0.0, 1.2, 1.5, -0.8, 0.0, 0.0]):
        qq = ch.ik(np.array([GRASP["x"], 0.0, z]), R, seed, iters=300)
        e = float(np.linalg.norm(ch.fk(qq)[:3, 3] - [GRASP["x"], 0.0, z])) + float(np.linalg.norm(ch.fk(qq)[:3, :3] - R))
        if best is None or e < best[0]:
            best = (e, qq)
    q = best[1]
    q = (q + np.pi) % (2 * np.pi) - np.pi
    for j in (1, 2):
        if q[j] < 0:
            q[j] += 2 * np.pi
    err = float(np.linalg.norm(ch.fk(q)[:3, 3] - [GRASP["x"], 0.0, z]))
    return q, err


def grasp(variant="sim_hold"):
    st = new_stage()
    add_ref(st, "/World/openyam_arm", ASSET / "usd/openyam_arm.usda", ARM_POS, variant)
    r, h, m = GRASP["radius"], GRASP["height"], GRASP["mass"]
    base = np.array(ARM_POS)
    cpos = np.array([base[0] + GRASP["x"], base[1], TABLE_TOP + h / 2 + 0.0005])
    cyl = UsdGeom.Cylinder.Define(st, "/World/cylinder")
    cyl.CreateRadiusAttr(r)
    cyl.CreateHeightAttr(h)
    cyl.CreateAxisAttr("Z")
    cyl.CreateDisplayColorAttr([Gf.Vec3f(0.85, 0.35, 0.15)])
    UsdGeom.Xformable(cyl).AddTranslateOp().Set(Gf.Vec3d(*[float(x) for x in cpos]))
    UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(cyl.GetPrim())
    UsdPhysics.MassAPI.Apply(cyl.GetPrim()).CreateMassAttr(m)
    mat = UsdShade.Material.Define(st, "/World/Looks/plastic")
    pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pm.CreateStaticFrictionAttr(0.6)
    pm.CreateDynamicFrictionAttr(0.5)
    UsdShade.MaterialBindingAPI.Apply(cyl.GetPrim()).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")
    q_pre, e1 = ik_top_down(0.16)
    q_grip, e2 = ik_top_down(0.075)
    q_lift, e3 = ik_top_down(0.20)  # J4 stays inside Anvil's reference range
    root = find_root(st, "/World/openyam_arm")
    sim = Sim(st, [root])
    a = sim.art(root)
    cyl_view = sim.view.create_rigid_body_view("/World/cylinder")
    names = dof_names(a)
    n = int(a.max_dofs)
    jidx = [names.index(j) for j in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")]
    fidx = [names.index(f) for f in ("finger_joint1", "finger_joint2") if f in names]

    def make(qa, f):
        q = np.zeros(n, dtype=np.float32)
        q[jidx] = qa
        q[fidx] = f
        return q

    res = {"variant": variant, "gravity_feedforward": FF["on"], "gripper_feedforward_N": GRIP_FF_N if FF.get("grip_variant") else 0.0, "ik": {"pre": q_pre.tolist(), "grip": q_grip.tolist(), "lift": q_lift.tolist(), "err_m": [e1, e2, e3]}}
    set_state(a, make(q_pre, 0.045))
    steps(int(1.0 / DT))
    z_table = float(cyl_view.get_transforms()[0][2])
    res["cylinder_rest_z"] = z_table
    cam_eye = base + np.array([GRASP["x"] + 0.32, -0.42, 0.30])
    cam_tgt = base + np.array([GRASP["x"], 0.0, 0.08])
    capture(st, "/World/cam_grasp_a", f"grasp_{variant}_0_pre.png", cam_eye, cam_tgt)

    def move(q0, q1, f0, f1, secs):
        N = int(secs / DT)
        for s in range(N):
            al = min(1.0, (s + 1) / (0.8 * N))
            al = al * al * (3 - 2 * al)
            set_targets(a, make(q0 + (q1 - q0) * al, f0 + (f1 - f0) * al))
            steps(1)

    move(q_pre, q_grip, 0.045, 0.045, 1.5)
    FF["grip_close"] = True  # Anvil controller adds the closing feed-forward (anvil_teleop* variants)
    move(q_grip, q_grip, 0.045, -0.003, 1.5)  # Anvil closes to -0.003 (squeeze)
    steps(int(0.3 / DT))
    qq = a.get_dof_positions()[0]
    res["finger_after_close"] = [float(qq[i]) for i in fidx]
    res["expected_contact_q"] = r
    capture(st, "/World/cam_grasp_b", f"grasp_{variant}_1_closed.png", cam_eye, cam_tgt)
    move(q_grip, q_lift, -0.003, -0.003, 2.0)
    steps(int(1.0 / DT))
    t1 = cyl_view.get_transforms()[0]
    qq = a.get_dof_positions()[0]
    res["finger_after_lift"] = [float(qq[i]) for i in fidx]
    res["cylinder_after_lift"] = [float(x) for x in t1[:3]]
    res["cylinder_dz"] = float(t1[2] - z_table)
    res["commanded_dz"] = 0.20 - 0.075
    tf = a.get_link_transforms()[0]
    links = list(a.shared_metatype.link_names)
    hand = tf[links.index("hand")]
    res["hand_after_lift"] = [float(x) for x in hand[:3]]
    res["held"] = bool(res["cylinder_dz"] > 0.09 and min(res["finger_after_lift"]) > 0.010)
    capture(st, "/World/cam_grasp_c", f"grasp_{variant}_2_lifted.png", cam_eye, cam_tgt + np.array([0, 0, 0.1]))
    sim.stop()
    return res


def bimanual(bracket="middle_bracket"):
    st = new_stage()
    bench = add_ref(st, "/World/Bench", ASSET / "usd/openyam_bimanual.usda", (0.0, 0.0, 0.75))
    bench.GetVariantSets().GetVariantSet("bracket").SetVariantSelection(bracket)
    roots = []
    for p in Usd.PrimRange(st.GetPrimAtPath("/World/Bench")):
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            roots.append(str(p.GetPath()))
    sim = Sim(st, roots)
    res = {"roots": roots, "bracket": bracket}
    for r in roots:
        a = sim.art(r)
        res[r] = dof_names(a)
        names = dof_names(a)
        pre = "follower_l_" if "left" in r else "follower_r_"
        q = np.zeros(int(a.max_dofs), dtype=np.float32)
        for k, j in enumerate(("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")):
            q[names.index(pre + j)] = HOME_B[k]
        set_state(a, q)
    steps(int(2.0 / DT))
    for r in roots:
        q = sim.art(r).get_dof_positions()[0]
        res[r + ":nan"] = bool(np.isnan(q).any())
    capture(st, "/World/cam_bench", f"bimanual_{bracket}.png", (1.45, -1.05, 1.55), (0.15, 0.0, 1.0))
    sim.stop()
    return res


def main():
    t0 = time.time()
    for var in ("anvil_teleop", "anvil_teleop_nograv", "sim_hold"):
        try:
            r, st = check_arm(var)
            REPORT["checks"][f"articulation_hold_{var}"] = r
            log(var, "dofs", r["dof_count"], "hold err", r["hold_max_err_rad"], "root follows", r["root_follows_prim"])
        except Exception as e:
            import traceback

            REPORT["checks"][f"articulation_hold_{var}"] = {"error": repr(e), "tb": traceback.format_exc()}
            log("ERROR", var, e)
    if not args.quick:
        for name, fn in (("sweep_sim_hold", sweep), ("grasp_cylinder_30mm_sim_hold", lambda: grasp("sim_hold")),
                         ("grasp_cylinder_30mm_anvil_teleop", lambda: grasp("anvil_teleop")),
                         ("grasp_cylinder_30mm_anvil_teleop_nograv", lambda: grasp("anvil_teleop_nograv")), ("bimanual", bimanual),
                         ("bimanual_frame_with_handles", lambda: bimanual("frame_with_handles"))):
            try:
                REPORT["checks"][name] = fn()
                log(name, "ok")
            except Exception as e:
                import traceback

                REPORT["checks"][name] = {"error": repr(e), "tb": traceback.format_exc()}
                log("ERROR", name, e)
    else:
        try:
            REPORT["checks"]["bimanual"] = bimanual()
        except Exception as e:
            import traceback

            REPORT["checks"]["bimanual"] = {"error": repr(e), "tb": traceback.format_exc()}
    REPORT["wall_s"] = time.time() - t0
    (OUT / "report.json").write_text(json.dumps(REPORT, indent=1, default=str))
    log("report", OUT / "report.json")


main()
app.close()
