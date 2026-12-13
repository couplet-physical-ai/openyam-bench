#!/usr/bin/env python3
"""Validate the kit USD assets in Isaac Sim (6.2 primary, 6.1 compatibility).

  source ~/isaaclab3/env.sh && python assets/kit/tools/check_kit.py --out assets/kit/validation/isaac62
  /opt/IsaacSim/python.sh assets/kit/tools/check_kit.py --out assets/kit/validation/isaac61 --quick

Checks (-> <out>/report.json, renders <out>/*.png):
  1 load: every asset opens, defaultPrim / units / kind, prim + collider + rigid-body counts, fisheye lens schema resolves
  2 height variants: lift_base min / mid / max load side by side; /lift_base/lift/top_mount world z = 0.542 / 0.692 / 0.842
  3 drop test (2 s, dt 1/240, CPU PhysX via SimulationManager): ground, static lift_base, Devbox on devbox_mount dropped
    2 cm, camera module + Quest 3S items dropped onto a table box. Positions finite, bodies at rest, no penetration.
  4 renders (omni.replicator rgb): bench overview, Devbox front/side/rear, camera close-up, Quest kit, height variants,
    camera_module's own camera with the standard and fisheye lens variants.
"""
from __future__ import annotations

import argparse
import json
import math
import time
import traceback
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--quick", action="store_true", help="load + drop test + one render")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "width": 1280, "height": 720})

import numpy as np  # noqa: E402
import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402

HERE = Path(__file__).resolve().parent
KIT = HERE.parent
USD = KIT / "usd"
OUT = Path(args.out)
OUT.mkdir(parents=True, exist_ok=True)
DT = 1.0 / 240.0
REPORT: dict = {"isaac_version": None, "quick": args.quick, "checks": {}, "renders": []}
try:
    REPORT["isaac_version"] = omni.kit.app.get_app().get_build_version()
except Exception:
    pass
TABLE_TOP = 0.75
TABLE_C = (0.95, 0.0)


def log(*a):
    print("[check_kit]", *a, flush=True)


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
    dome = UsdLux.DomeLight.Define(st, "/World/Dome")
    dome.CreateIntensityAttr(380)
    sun = UsdLux.DistantLight.Define(st, "/World/Sun")
    sun.CreateIntensityAttr(1400)
    sun.CreateAngleAttr(2.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-40, 30, 20))
    key = UsdLux.RectLight.Define(st, "/World/Key")
    key.CreateIntensityAttr(3500)
    key.CreateWidthAttr(1.2)
    key.CreateHeightAttr(1.2)
    kx = UsdGeom.Xformable(key)
    kx.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(1.6, -1.4, 2.0), Gf.Vec3d(0.3, 0, 0.5), Gf.Vec3d(0, 0, 1)).GetInverse())
    mat = UsdShade.Material.Define(st, "/World/Looks/floor")
    sh = UsdShade.Shader.Define(st, "/World/Looks/floor/s")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.42, 0.42, 0.41))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.8)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    floor = UsdGeom.Cube.Define(st, "/World/floor")
    floor.CreateSizeAttr(1.0)
    fx = UsdGeom.Xformable(floor)
    fx.AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.01))
    fx.AddScaleOp().Set(Gf.Vec3f(8, 8, 0.02))
    UsdPhysics.CollisionAPI.Apply(floor.GetPrim())
    UsdShade.MaterialBindingAPI.Apply(floor.GetPrim()).Bind(mat)
    return st


def add_table(st):
    mat = UsdShade.Material.Define(st, "/World/Looks/table")
    sh = UsdShade.Shader.Define(st, "/World/Looks/table/s")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.30, 0.29, 0.28))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.55)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    t = UsdGeom.Cube.Define(st, "/World/table")
    t.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(t)
    x.AddTranslateOp().Set(Gf.Vec3d(TABLE_C[0], TABLE_C[1], TABLE_TOP / 2))
    x.AddScaleOp().Set(Gf.Vec3f(0.9, 0.75, TABLE_TOP))
    UsdPhysics.CollisionAPI.Apply(t.GetPrim())
    UsdShade.MaterialBindingAPI.Apply(t.GetPrim()).Bind(mat)


def add_ref(st, path, usd_file, mat=None, pos=None, yaw=None, variants=None):
    x = UsdGeom.Xform.Define(st, path)
    x.GetPrim().GetReferences().AddReference(str(usd_file))
    x.ClearXformOpOrder()
    if mat is not None:
        x.AddTransformOp().Set(mat)
    else:
        x.AddTranslateOp().Set(Gf.Vec3d(*pos))
        if yaw:
            x.AddRotateZOp().Set(float(yaw))
    for k, v in (variants or {}).items():
        x.GetPrim().GetVariantSets().GetVariantSet(k).SetVariantSelection(v)
    return x.GetPrim()


def world(st, path):
    return UsdGeom.Xformable(st.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())


def capture(st, name, eye, target, focal=28.0, cam_path=None, res=(1280, 720)):
    try:
        import omni.replicator.core as rep

        if cam_path is None:
            cam_path = f"/World/render_cams/{name}"
            cam = UsdGeom.Camera.Define(st, cam_path)
            cam.CreateFocalLengthAttr(focal)
            cam.CreateHorizontalApertureAttr(36.0)
            cam.CreateVerticalApertureAttr(36.0 * res[1] / res[0])
            cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))  # USD default near plane is 1 m
            x = UsdGeom.Xformable(cam)
            x.ClearXformOpOrder()
            m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse()
            x.AddTransformOp().Set(m)
        rp = rep.create.render_product(cam_path, res)
        ann = rep.AnnotatorRegistry.get_annotator("rgb")
        ann.attach([rp])
        for _ in range(6):
            app.update()
        rep.orchestrator.step(rt_subframes=16, delta_time=0.0, pause_timeline=False)
        data = np.asarray(ann.get_data())
        from PIL import Image

        fname = f"{name}.png"
        Image.fromarray(data[..., :3]).save(OUT / fname)
        ann.detach()
        rp.destroy()
        REPORT["renders"].append({"file": fname, "camera": cam_path, "mean_rgb": [float(v) for v in data[..., :3].reshape(-1, 3).mean(0)]})
        log("render", fname)
        return fname
    except Exception as e:  # rendering is evidence, not a gate
        log("capture failed", name, e)
        REPORT["renders"].append({"file": None, "name": name, "error": str(e)})
        return None


class Sim:
    def __init__(self):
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

    def step(self, n):
        self.SM.step(steps=n)

    def stop(self):
        self.tl.stop()
        app.update()


def collider_points_local(st, body_path):
    """All collision-geometry points of a rigid body, in the body frame (cubes -> 8 corners, meshes -> points)."""
    xc = UsdGeom.XformCache(Usd.TimeCode.Default())
    inv = xc.GetLocalToWorldTransform(st.GetPrimAtPath(body_path)).GetInverse()
    pts = []
    for q in Usd.PrimRange(st.GetPrimAtPath(body_path)):
        if not q.HasAPI(UsdPhysics.CollisionAPI):
            continue
        m = xc.GetLocalToWorldTransform(q) * inv
        if q.IsA(UsdGeom.Cube):
            h = UsdGeom.Cube(q).GetSizeAttr().Get() / 2
            loc = [Gf.Vec3d(sx * h, sy * h, sz * h) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
        elif q.IsA(UsdGeom.Mesh):
            loc = [Gf.Vec3d(*p) for p in UsdGeom.Mesh(q).GetPointsAttr().Get()]
        else:
            continue
        pts += [list(m.Transform(p)) for p in loc]
    return np.asarray(pts, dtype=np.float64)


def transform_points(p, tf):
    """Apply a rigid-body-view pose [x, y, z, qx, qy, qz, qw] to body-frame points."""
    x, y, z, w = tf[3], tf[4], tf[5], tf[6]
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return p @ R.T + np.asarray(tf[:3])


# ------------------------------------------------------------------ 1 load checks
def check_load():
    res = {}
    for name in ("lift_base", "devbox", "camera_module", "quest3s"):
        p = USD / f"{name}.usda"
        st = Usd.Stage.Open(str(p))
        root = st.GetDefaultPrim()
        r = {"file": p.name, "size_mb": round(p.stat().st_size / 1e6, 3), "defaultPrim": str(root.GetPath()) if root else None,
             "metersPerUnit": UsdGeom.GetStageMetersPerUnit(st), "kilogramsPerUnit": UsdPhysics.GetStageKilogramsPerUnit(st),
             "upAxis": str(UsdGeom.GetStageUpAxis(st)), "kind": Usd.ModelAPI(root).GetKind(), "root_schemas": list(root.GetAppliedSchemas())}
        n_mesh = n_coll = n_rb = 0
        rbs = []
        for q in Usd.PrimRange(root):
            if q.IsA(UsdGeom.Mesh):
                n_mesh += 1
            if q.HasAPI(UsdPhysics.CollisionAPI):
                n_coll += 1
            if q.HasAPI(UsdPhysics.RigidBodyAPI):
                n_rb += 1
                rbs.append(str(q.GetPath()))
        r.update(meshes=n_mesh, colliders=n_coll, rigid_bodies=rbs, variant_sets={vs: root.GetVariantSets().GetVariantSet(vs).GetVariantNames() for vs in root.GetVariantSets().GetNames()})
        bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]).ComputeWorldBound(root).ComputeAlignedRange()
        r["bbox_min"] = [round(v, 4) for v in bb.GetMin()]
        r["bbox_max"] = [round(v, 4) for v in bb.GetMax()]
        if name == "camera_module":
            cam = st.GetPrimAtPath("/camera_module/camera")
            lens = {}
            for v in ("standard", "pseudo_fisheye", "fisheye"):
                root.GetVariantSets().GetVariantSet("lens").SetVariantSelection(v)
                lens[v] = {"focalLength_mm": cam.GetAttribute("focalLength").Get(), "schemas": list(cam.GetAppliedSchemas()),
                           "fx": cam.GetAttribute("omni:lensdistortion:opencvFisheye:fx").Get() if cam.HasAttribute("omni:lensdistortion:opencvFisheye:fx") else None}
            r["lens_variants"] = lens
            r["fisheye_schema_registered"] = bool(Usd.SchemaRegistry().FindAppliedAPIPrimDefinition("OmniLensDistortionOpenCvFisheyeAPI"))
        r["ok"] = bool(r["defaultPrim"] and r["metersPerUnit"] == 1.0 and r["kilogramsPerUnit"] == 1.0 and r["upAxis"] == "Z"
                       and r["kind"] == "component" and r["colliders"] > 0 and r["size_mb"] < 5.0)
        res[name] = r
    res["ok"] = all(v["ok"] for v in res.values() if isinstance(v, dict))
    return res


# ------------------------------------------------------------------ 2 height variants
def check_heights(render=True):
    st = new_stage()
    out = {}
    for i, (v, y) in enumerate((("min", -0.7), ("mid", 0.0), ("max", 0.7))):
        add_ref(st, f"/World/lift_{v}", USD / "lift_base.usda", pos=(0, y, 0), variants={"height": v})
        z = world(st, f"/World/lift_{v}/lift/top_mount").ExtractTranslation()[2]
        out[v] = {"top_mount_z": round(float(z), 5)}
    exp = {"min": 0.542, "mid": 0.692, "max": 0.842}
    out["ok"] = all(abs(out[k]["top_mount_z"] - exp[k]) < 1e-6 for k in exp)
    sim = Sim()
    sim.step(60)
    out["physics_steps_ok"] = True
    if render and not args.quick:
        capture(st, "lift_heights_min_mid_max", (1.9, -0.25, 0.95), (0.0, 0.0, 0.42), 30)
    sim.stop()
    return out


# ------------------------------------------------------------------ 3 drop test + 4 renders
def check_scene():
    st = new_stage()
    add_table(st)
    UsdGeom.Xform.Define(st, "/World/Bench")
    lift = add_ref(st, "/World/Bench/lift_base", USD / "lift_base.usda", pos=(0, 0, 0))
    m_mount = world(st, "/World/Bench/lift_base/devbox_mount")
    drop = 0.02
    m_dev = Gf.Matrix4d(m_mount)
    m_dev.SetTranslateOnly(m_mount.ExtractTranslation() + Gf.Vec3d(0, 0, drop))
    add_ref(st, "/World/Bench/devbox", USD / "devbox.usda", mat=m_dev)
    cam_z = TABLE_TOP + 0.018 + drop
    add_ref(st, "/World/camera_module", USD / "camera_module.usda", pos=(0.62, 0.22, cam_z), yaw=200)
    add_ref(st, "/World/quest3s", USD / "quest3s.usda", pos=(1.02, 0.02, TABLE_TOP + drop), yaw=0)
    # a static camera module with the fisheye lens, looking at the bench (for the lens render)
    eye = Gf.Vec3d(1.55, -1.25, 1.55)
    tgt = Gf.Vec3d(0.55, 0.0, 0.62)
    fwd = (tgt - eye).GetNormalized()
    left = Gf.Cross(Gf.Vec3d(0, 0, 1), fwd).GetNormalized()
    up = Gf.Cross(fwd, left)
    mcam = Gf.Matrix4d(1.0)
    mcam.SetRow3(0, fwd)
    mcam.SetRow3(1, left)
    mcam.SetRow3(2, up)
    mcam.SetRow3(3, eye)
    add_ref(st, "/World/cam_rig", USD / "camera_module.usda", mat=mcam, variants={"physics": "static", "lens": "standard"})
    bodies = {"devbox": "/World/Bench/devbox", "camera_module": "/World/camera_module"}
    for c in ("headset", "controller_left", "controller_right", "power_adapter", "pd_splitter"):
        bodies[c] = f"/World/quest3s/{c}"
    expect_z = {"devbox": float(m_mount.ExtractTranslation()[2]), "camera_module": TABLE_TOP + 0.018}
    for c in ("headset", "controller_left", "controller_right", "power_adapter", "pd_splitter"):
        expect_z[c] = TABLE_TOP
    local_pts = {k: collider_points_local(st, p) for k, p in bodies.items()}
    sim = Sim()
    views = {k: sim.view.create_rigid_body_view(p) for k, p in bodies.items()}
    t0 = {k: np.asarray(v.get_transforms())[0].copy() for k, v in views.items()}
    sim.step(int(2.0 / DT))
    res = {"drop_m": drop, "duration_s": 2.0, "dt": DT, "bodies": {}}
    ok = True
    for k, v in views.items():
        tf = np.asarray(v.get_transforms())[0]
        vel = np.asarray(v.get_velocities())[0]
        finite = bool(np.isfinite(tf).all() and np.isfinite(vel).all())
        r = {"pos_start": [round(float(x), 5) for x in t0[k][:3]], "pos_end": [round(float(x), 5) for x in tf[:3]],
             "quat_end_xyzw": [round(float(x), 5) for x in tf[3:7]], "lin_speed": float(np.linalg.norm(vel[:3])),
             "ang_speed": float(np.linalg.norm(vel[3:])), "finite": finite,
             "dz_vs_rest_plane": round(float(tf[2] - expect_z[k]), 5), "xy_drift": round(float(np.linalg.norm(tf[:2] - t0[k][:2])), 5)}
        r["at_rest"] = r["lin_speed"] < 0.01 and r["ang_speed"] < 0.05
        zmin = float(transform_points(local_pts[k], tf)[:, 2].min())
        rest = expect_z[k] if k != "camera_module" else TABLE_TOP
        r["collider_min_z"] = round(zmin, 5)
        r["penetration_m"] = round(max(0.0, rest - zmin), 5)  # depth of the lowest collider point below its support plane
        r["gap_m"] = round(max(0.0, zmin - rest), 5)
        ok &= finite and r["at_rest"]
        res["bodies"][k] = r
    dv = res["bodies"]["devbox"]
    dv["no_penetration"] = dv["penetration_m"] < 0.002
    dv["settled_on_plate"] = abs(dv["dz_vs_rest_plane"]) < 0.003 and dv["xy_drift"] < 0.005
    cm = res["bodies"]["camera_module"]
    cm["on_table"] = cm["penetration_m"] < 0.002 and cm["gap_m"] < 0.002
    for c in ("headset", "controller_left", "controller_right", "power_adapter", "pd_splitter"):
        b = res["bodies"][c]
        b["on_table"] = b["penetration_m"] < 0.002 and b["gap_m"] < 0.002
        ok &= b["on_table"]
    ok &= dv["no_penetration"] and dv["settled_on_plate"] and cm["on_table"]
    res["ok"] = bool(ok)
    # renders (bodies at rest)
    capture(st, "bench_overview", (1.75, -1.35, 1.25), (0.0, 0.0, 0.42), 26)
    if not args.quick:
        capture(st, "devbox_front_screen", (-0.62, -0.95, 0.62), (-0.24, 0.0, 0.27), 38)
        capture(st, "devbox_rear", (-1.05, 0.55, 0.45), (-0.24, 0.0, 0.27), 45)
        capture(st, "lift_top_plate", (0.85, 0.55, 1.15), (-0.03, 0.0, 0.68), 40)
        capture(st, "casters_closeup", (0.55, -0.62, 0.22), (0.05, -0.12, 0.07), 40)
        p = res["bodies"]["camera_module"]["pos_end"]
        capture(st, "camera_module_closeup", (p[0] - 0.14, p[1] - 0.17, p[2] + 0.10), (p[0] - 0.02, p[1], p[2]), 55)
        capture(st, "quest3s_kit", (1.62, -0.55, 1.18), (1.0, 0.0, 0.78), 32)
        capture(st, "table_overview", (1.95, 0.85, 1.35), (0.9, 0.0, 0.76), 28)
        capture(st, "quest_controller_closeup", (1.32, -0.36, 0.92), (1.05, -0.18, 0.775), 50)
        capture(st, "cam_rig_standard_lens", None, None, cam_path="/World/cam_rig/camera")
        rig = st.GetPrimAtPath("/World/cam_rig")
        rig.GetVariantSets().GetVariantSet("lens").SetVariantSelection("fisheye")
        cam = st.GetPrimAtPath("/World/cam_rig/camera")
        res["fisheye_cam_schemas"] = list(cam.GetAppliedSchemas())
        capture(st, "cam_rig_fisheye_lens", None, None, cam_path="/World/cam_rig/camera")
    sim.stop()
    return res


def main():
    t = time.time()
    for name, fn in (("load", check_load), ("height_variants", check_heights), ("drop_scene", check_scene)):
        try:
            log("check", name)
            REPORT["checks"][name] = fn()
        except Exception as e:
            REPORT["checks"][name] = {"error": str(e), "trace": traceback.format_exc()}
            log("FAILED", name, e)
            traceback.print_exc()
    REPORT["elapsed_s"] = round(time.time() - t, 1)
    REPORT["ok"] = bool(REPORT["checks"].get("height_variants", {}).get("ok") and REPORT["checks"].get("drop_scene", {}).get("ok")
                        and REPORT["checks"].get("load", {}).get("ok"))
    (OUT / "report.json").write_text(json.dumps(REPORT, indent=2, default=str))
    log("REPORT ok =", REPORT["ok"])
    log(json.dumps({k: (v.get("ok") if isinstance(v, dict) else v) for k, v in REPORT["checks"].items()}))


main()
app.close()
