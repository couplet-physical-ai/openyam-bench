"""Render a baked pour cache (frames/f_NNNNN.npz) to PNG frames with Isaac Sim RTX.

/opt/IsaacSim/python.sh sim/fluids/render_cache.py --cache ~/yam-pour/cache/kin1 --out ~/yam-pour/frames/kin1_rt \
    --res 1920x1080 --mode rt --cam proof --step 1

Modes: rt = RTX real-time (fast preview), pt = path tracer (final; radiance cache OFF - Isaac 6.1 red-tint bug).
The scene is rebuilt with the same builder the bake used; per frame we set vessel poses and the water surface
mesh (PhysX isosurface captured during the bake). No physics runs here.
"""
import argparse
import json
import math
import os
import sys
import time

ap = argparse.ArgumentParser()
ap.add_argument("--cache", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--res", default="1920x1080")
ap.add_argument("--mode", default="rt", choices=["rt", "pt"])
ap.add_argument("--spp", type=int, default=64, help="pt: samples per subframe")
ap.add_argument("--subframes", type=int, default=0, help="rt_subframes per frame (0 = auto)")
ap.add_argument("--cam", default="proof")
ap.add_argument("--start", type=int, default=0)
ap.add_argument("--end", type=int, default=-1)
ap.add_argument("--step", type=int, default=1)
ap.add_argument("--hdri", default=os.path.expanduser("~/yam-pour/hdri/photo_studio_01_4k.hdr"))
ap.add_argument("--skip_existing", action="store_true")
ap.add_argument("--stage", default="", help="base stage to open (e.g. scenes/bench/openyam_bench.usda); default = studio")
ap.add_argument("--offset", default="0,0,0", help="world offset of the baked pour frame (bake table top = z 0)")
ap.add_argument("--variant", action="append", default=[], help="prim:set=value, e.g. /World/Bench/table:props=pour_task")
ap.add_argument("--hide", action="append", default=[], help="prim paths to make invisible")
ap.add_argument("--fstop", type=float, default=-1.0)
ap.add_argument("--shots", default="", help='JSON list of {"cam","start","end","step","out"}; overrides --cam/--start/--end/--step/--out')
ap.add_argument("--max_bounces", type=int, default=24)
ap.add_argument("--sync", default="update", choices=["none", "update", "async_off", "both"],
                help="update: one app.update() after authoring a frame so the annotator returns THIS frame (without it the image lags one render behind); async_off deadlocks in 6.1")
args = ap.parse_args()
W, H = map(int, args.res.lower().split("x"))

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "width": W, "height": H,
                     "renderer": "PathTracing" if args.mode == "pt" else "RaytracedLighting"})

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdPhysics, Vt  # noqa: E402

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
sys.path.append(os.environ.get("YAM_PYDEPS", os.path.expanduser("~/yam-pour/pydeps")))   # msgpack for openyam_bench
from sim.fluids import cameras, geom, pour_setup as ps, usdbuild as ub  # noqa: E402

try:
    from PIL import Image
except Exception:  # pragma: no cover
    Image = None

man = json.load(open(os.path.join(args.cache, "manifest.json")))
fps = man["fps"]
n = man["n_frames"]
end = n if args.end < 0 else min(n, args.end)
os.makedirs(args.out, exist_ok=True)

ctx = omni.usd.get_context()
OFF = np.array([float(x) for x in args.offset.split(",")])
if args.stage:
    ctx.open_stage(os.path.abspath(os.path.expanduser(args.stage)))
    stage = ctx.get_stage()
    for spec in args.variant:
        prim_path, sv = spec.split(":", 1)
        vset, val = sv.split("=", 1)
        stage.GetPrimAtPath(prim_path).GetVariantSets().GetVariantSet(vset).SetVariantSelection(val)
    for _ in range(5):
        app.update()
    ps.build(stage, render_only=True, studio=False)
else:
    ctx.new_stage()
    stage = ctx.get_stage()
    ps.build(stage, hdri=args.hdri if os.path.exists(args.hdri) else None, render_only=True)
for hp in args.hide:
    p = stage.GetPrimAtPath(hp)
    if p:
        UsdGeom.Imageable(p).MakeInvisible()
# arms (bimanual bakes): proxy visuals rebuilt from the URDF, or the real asset already in the stage
ARM_ROOTS = {}
if man.get("kind") == "bimanual_pour":
    from sim.demos import arm_proxy, pour_plan as pp
    for side in ("left", "right"):
        if man.get("arms") == "proxy":
            root = f"/World/PourArms/{side}_arm"
            arm_proxy.build_arm(stage, root, pp.URDF, base_T=pp.T(np.eye(3), pp.BASE[side]))
            for p in stage.GetPrimAtPath(root).GetChildren():
                if p.HasAPI(UsdPhysics.RigidBodyAPI):
                    p.RemoveAPI(UsdPhysics.RigidBodyAPI)
            ARM_ROOTS[side] = root
        else:
            ARM_ROOTS[side] = man["arm_roots"][side]
pour_root = UsdGeom.Xformable(stage.GetPrimAtPath("/World/Pour"))
pour_root.ClearXformOpOrder()
pour_root.AddTranslateOp().Set(Gf.Vec3d(*OFF.tolist()))
cam_path = "/World/RenderCam"
cam = UsdGeom.Camera.Define(stage, cam_path)
cam.CreateHorizontalApertureAttr(36.0)
cam.CreateVerticalApertureAttr(36.0 * H / W)
cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))
cam_xf = UsdGeom.Xformable(cam.GetPrim())

pit = UsdGeom.Xformable(stage.GetPrimAtPath(ps.PATHS["pitcher"]))
cup = UsdGeom.Xformable(stage.GetPrimAtPath(ps.PATHS["cup"]))
water = UsdGeom.Mesh(stage.GetPrimAtPath(ps.PATHS["water_mesh"]))

s = carb.settings.get_settings()
common = {
    "/rtx/post/aa/op": 3,
    "/rtx/translucency/maxRefractionBounces": 14,
    "/rtx/raytracing/fractionalCutoutOpacity": True,
    "/rtx/post/tonemap/op": 6,
    "/rtx/directLighting/sampledLighting/enabled": True,
}
for k, v in common.items():
    s.set(k, v)
if args.sync in ("async_off", "both"):
    s.set("/omni/replicator/asyncRendering", False)
    s.set("/app/asyncRendering", False)
    s.set("/app/asyncRenderingLowLatency", False)
if args.mode == "pt":
    for k, v in {
        "/rtx/rendermode": "PathTracing",
        "/rtx/pathtracing/spp": args.spp,
        "/rtx/pathtracing/totalSpp": args.spp,
        "/rtx/pathtracing/maxBounces": args.max_bounces,
        "/rtx/pathtracing/maxSpecularAndTransmissionBounces": args.max_bounces,
        "/rtx/pathtracing/optixDenoiser/enabled": True,
        "/rtx/pathtracing/cached/enabled": False,
        "/rtx/pathtracing/lightcache/cached/enabled": False,
        "/rtx/pathtracing/fractionalCutoutOpacity": True,
        "/rtx/pathtracing/clampSpp": 0,
    }.items():
        s.set(k, v)
else:
    s.set("/rtx/rendermode", "RaytracedLighting")

rp = rep.create.render_product(cam_path, (W, H))
rgb = rep.AnnotatorRegistry.get_annotator("rgb")
rgb.attach(rp)
sub = args.subframes or (2 if args.mode == "pt" else 8)

# warm-up so materials/shaders compile before frame 0
for _ in range(3):
    app.update()


def set_water(v, f):
    if v is None or len(v) == 0:
        water.GetPointsAttr().Set(Vt.Vec3fArray())
        water.GetFaceVertexCountsAttr().Set(Vt.IntArray())
        water.GetFaceVertexIndicesAttr().Set(Vt.IntArray())
        return
    v = v.astype(np.float64)
    nrm = geom.vertex_normals(v, f)
    water.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(v.astype(np.float32)))
    water.GetFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(np.full(len(f), 3, np.int32)))
    water.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(f.reshape(-1).astype(np.int32)))
    water.GetNormalsAttr().Set(Vt.Vec3fArray.FromNumpy(nrm.astype(np.float32)))
    water.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    lo, hi = v.min(0), v.max(0)
    water.GetExtentAttr().Set([Gf.Vec3f(*lo.tolist()), Gf.Vec3f(*hi.tolist())])


def set_world_xform(prim, pos, quat_xyzw):
    x, y, z, w = [float(v) for v in quat_xyzw]
    Mw = Gf.Matrix4d().SetRotate(Gf.Quatd(w, x, y, z)) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*map(float, pos)))
    xf = UsdGeom.Xformable(prim)
    Mp = xf.ComputeParentToWorldTransform(Usd.TimeCode.Default())
    local = Mw * Mp.GetInverse()
    ops = xf.GetOrderedXformOps()
    if len(ops) == 1 and ops[0].GetOpType() == UsdGeom.XformOp.TypeTransform:
        ops[0].Set(local)
    else:
        xf.ClearXformOpOrder()
        xf.AddTransformOp().Set(local)


def set_arms(d):
    for side, root in ARM_ROOTS.items():
        L = d[f"{side}_links"]
        rels = man.get("link_rel", {}).get(side, {})
        order = sorted(range(len(man["links"][side])), key=lambda k: rels.get(man["links"][side][k], "").count("/"))
        for k in order:                              # parents before children (nested link prims)
            name = man["links"][side][k]
            p = stage.GetPrimAtPath(f"{root}/{rels.get(name, name)}")
            if p:
                set_world_xform(p, L[k, :3], L[k, 3:7])


def render_shot(cam_name, start, end_, step, out_dir):
    global done
    os.makedirs(out_dir, exist_ok=True)
    prog = cameras.get(cam_name)
    end_ = n if end_ < 0 else min(n, end_)
    for fi in range(start, end_, step):
        outp = os.path.join(out_dir, f"{fi:05d}.png")
        if args.skip_existing and os.path.exists(outp):
            continue
        d = np.load(os.path.join(args.cache, "frames", f"f_{fi:05d}.npz"))
        ub.set_pose(pit, d["pitcher_pos"], d["pitcher_quat"])
        ub.set_pose(cup, d["cup_pos"], d["cup_quat"])
        set_water(d["iso_v"], d["iso_f"])
        set_arms(d)
        eye, tgt, focal, fstop, focus = prog(fi / fps, fi - start, max(end_ - start, 1))
        eye, tgt = np.asarray(eye) + OFF, np.asarray(tgt) + OFF
        if args.fstop >= 0:
            fstop = args.fstop
        ub.set_pose(cam_xf, eye, ub.look_at_quat(eye, tgt))
        cam.GetFocalLengthAttr().Set(float(focal))
        cam.GetFStopAttr().Set(float(fstop))
        cam.GetFocusDistanceAttr().Set(float(focus))
        if args.sync in ("update", "both"):
            app.update()
        img = None
        for attempt in range(6):          # the annotator can return an empty buffer while shaders still compile
            rep.orchestrator.step(rt_subframes=sub, delta_time=0.0, pause_timeline=True)
            img = np.asarray(rgb.get_data())
            if img.ndim == 3 and img.shape[0] == H and img.shape[1] == W:
                break
            print("EMPTY frame", fi, "attempt", attempt, img.shape, flush=True)
        if img is None or img.ndim != 3:
            print("FATAL empty image at frame", fi, flush=True)
            os._exit(3)
        Image.fromarray(img[..., :3]).save(outp)
        done += 1
        if done % 10 == 1:
            el = time.time() - t_wall
            print(f"FRAME {cam_name} {fi} done {done} {el / done:.2f}s/frame", flush=True)


t_wall = time.time()
done = 0
if args.shots:
    for sh in json.loads(args.shots):
        render_shot(sh["cam"], int(sh["start"]), int(sh["end"]), int(sh.get("step", 1)), os.path.expanduser(sh["out"]))
else:
    render_shot(args.cam, args.start, end, args.step, args.out)
print("DONE", done, "frames", round(time.time() - t_wall, 1), "s", flush=True)
rep.orchestrator.wait_until_complete()
app.close()
