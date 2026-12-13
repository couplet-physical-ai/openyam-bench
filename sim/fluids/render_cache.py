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
ap.add_argument("--out", default="", help="output dir (single shot; --shots carries its own)")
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
ap.add_argument("--look", default="", help="liquid look: water | blue | amber | mercury (default from the cache)")
ap.add_argument("--iso_taubin", type=int, default=-1,
                help="Taubin smoothing passes on the cached isosurface (-1: 12 for mercury, 0 otherwise)")
ap.add_argument("--arm_look", default="", help="override arm_black/gripper_body: 'diffuse,metallic,roughness'")
ap.add_argument("--focus_scale", type=float, default=1.0, help="multiply focus distance (unit check)")
ap.add_argument("--dim_stage", type=float, default=1.0, help="scale the stage's own lights (not the render rig)")
ap.add_argument("--rig", default="", help="render light rig from sim/fluids/lightrig.py, e.g. hero")
ap.add_argument("--rig_override", default="{}", help='JSON, e.g. {"rim":{"intensity":80000}}')
ap.add_argument("--exposure", type=float, default=None,
                help="fixed exposure: histogram auto-exposure off, filmIso = 100 * 2**EV (default: Kit auto-exposure)")
ap.add_argument("--pre_updates", type=int, default=3,
                help="app.update() calls after authoring a frame: with the path tracer, xform edits reach the renderer "
                     "only after 2+ updates (mesh points after 1); with fewer, arms/vessels show the previous frame")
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
if args.out:
    os.makedirs(args.out, exist_ok=True)

LOOK = args.look or ("mercury" if man.get("material") == "mercury" else "water")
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
    ps.build(stage, render_only=True, studio=False, liquid_look=LOOK)
else:
    ctx.new_stage()
    stage = ctx.get_stage()
    ps.build(stage, hdri=args.hdri if os.path.exists(args.hdri) else None, render_only=True, liquid_look=LOOK)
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
from pxr import UsdLux  # noqa: E402
STAGE_LIGHTS = []
for p in stage.Traverse():
    if p.HasAPI(UsdLux.LightAPI):
        a = UsdLux.LightAPI(p).GetIntensityAttr()
        if a and a.Get() is not None:
            STAGE_LIGHTS.append((a, float(a.Get())))


def dim_stage(k):
    for a, v in STAGE_LIGHTS:
        a.Set(v * k)
    print("DIM", len(STAGE_LIGHTS), "stage lights x", k, flush=True)


if args.dim_stage != 1.0:
    dim_stage(args.dim_stage)
from sim.fluids import lightrig  # noqa: E402
RIG_ROOTS = {}
_rigs = {args.rig} if args.rig else set()
for sh in (json.loads(args.shots) if args.shots else []):
    if sh.get("rig"):
        _rigs.add(sh["rig"])
for rname in sorted(_rigs):
    root = f"/World/RenderRig_{rname}"
    print("RIG", rname, lightrig.add_rig(stage, rname, json.loads(args.rig_override), root=root), flush=True)
    RIG_ROOTS[rname] = root


def use_rig(rname):
    for k, root in RIG_ROOTS.items():
        im = UsdGeom.Imageable(stage.GetPrimAtPath(root))
        (im.MakeVisible() if k == rname else im.MakeInvisible())
    print("USE RIG", rname or "-", flush=True)


use_rig(args.rig)
# wrist cameras of the asset (they ride on the hand links we pose every frame)
WRIST = {}
for side, root in ARM_ROOTS.items():
    rp_ = stage.GetPrimAtPath(root)
    for p in (Usd.PrimRange(rp_) if rp_ else []):
        if p.GetName() == "cam_wrist" and p.IsA(UsdGeom.Camera):
            WRIST[side] = p
            break
print("WRIST", {k: str(v.GetPath()) for k, v in WRIST.items()}, flush=True)
pour_root = UsdGeom.Xformable(stage.GetPrimAtPath("/World/Pour"))
pour_root.ClearXformOpOrder()
pour_root.AddTranslateOp().Set(Gf.Vec3d(*OFF.tolist()))
if args.arm_look:
    _d, _m, _r = (float(x) for x in args.arm_look.split(","))
    _n = 0
    for _root in ARM_ROOTS.values():
        for _p in Usd.PrimRange(stage.GetPrimAtPath(_root)):
            if _p.GetName() in ("arm_black", "gripper_body") and _p.GetAttribute("inputs:diffuseColor"):
                _p.GetAttribute("inputs:diffuseColor").Set(Gf.Vec3f(_d, _d, _d * 1.1))
                _p.GetAttribute("inputs:metallic").Set(_m)
                _p.GetAttribute("inputs:roughness").Set(_r)
                _n += 1
    print("ARM LOOK", args.arm_look, _n, flush=True)
BALLS_PI = None
if man.get("material") == "balls":
    BALLS_PI = UsdGeom.PointInstancer.Define(stage, ps.PATHS["balls"])
    proto = UsdGeom.Sphere.Define(stage, ps.PATHS["balls"] + "/proto")
    proto.CreateRadiusAttr(float(man["ball_radius"]))
    ub.bind_render_material(proto.GetPrim(), str(ub.steel_material(stage, ps.PATHS["looks"] + "/steel").GetPath()))
    BALLS_PI.CreatePrototypesRel().SetTargets([proto.GetPath()])
    print("BALLS instancer", man["balls"], flush=True)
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
def set_exposure(ev):
    if ev is None:
        s.set("/rtx/post/histogram/enabled", True)
    else:
        s.set("/rtx/post/histogram/enabled", False)
        s.set("/rtx/post/tonemap/filmIso", 100.0 * 2.0 ** float(ev))


if args.exposure is not None:
    set_exposure(args.exposure)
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

# warm-up: materials/shaders compile before frame 0; the annotator returns an empty buffer until then
t_warm = time.time()
k = 0
while time.time() - t_warm < 1200:           # cold shader cache (fresh box): RTX compiles for minutes
    k += 1
    rep.orchestrator.step(rt_subframes=1, delta_time=0.0, pause_timeline=True)
    _w = np.asarray(rgb.get_data())
    if _w.ndim == 3 and _w.shape[0] == H and _w.shape[1] == W:
        break
    app.update()
    if k % 50 == 0:
        print(f"WARMUP waiting {time.time() - t_warm:.0f}s", flush=True)
k -= 1
print(f"WARMUP {k + 1} steps {time.time() - t_warm:.1f}s", flush=True)


TAUBIN = args.iso_taubin if args.iso_taubin >= 0 else (12 if LOOK == "mercury" else 0)


def taubin(v, f, n, lam=0.55, mu=-0.58):
    """Volume-preserving Taubin smoothing (uniform weights): turns the faceted PBD isosurface into one rounded
    continuous surface. Render-only; the physics cache is untouched."""
    if n <= 0 or len(f) == 0:
        return v
    e = np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
    e = np.concatenate([e, e[:, ::-1]])
    deg = np.bincount(e[:, 0], minlength=len(v)).astype(np.float64)[:, None]
    deg[deg == 0] = 1.0
    for _ in range(n):
        for k in (lam, mu):
            acc = np.zeros_like(v)
            np.add.at(acc, e[:, 0], v[e[:, 1]])
            v = v + k * (acc / deg - v)
    return v


def set_water(v, f):
    if v is None or len(v) == 0:
        water.GetPointsAttr().Set(Vt.Vec3fArray())
        water.GetFaceVertexCountsAttr().Set(Vt.IntArray())
        water.GetFaceVertexIndicesAttr().Set(Vt.IntArray())
        return
    v = taubin(v.astype(np.float64), np.asarray(f), TAUBIN)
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


def render_shot(cam_name, start, end_, step, out_dir, span=None):
    """span = (s0, s1): the camera move's frame range when a shot is split over several boxes/runs."""
    global done
    os.makedirs(out_dir, exist_ok=True)
    wrist = cam_name.split(":", 1)[1] if cam_name.startswith("wrist:") else None
    prog = None if wrist else cameras.get(cam_name)
    end_ = n if end_ < 0 else min(n, end_)
    for fi in range(start, end_, step):
        outp = os.path.join(out_dir, f"{fi:05d}.png")
        if args.skip_existing and os.path.exists(outp):
            continue
        d = np.load(os.path.join(args.cache, "frames", f"f_{fi:05d}.npz"))
        ub.set_pose(pit, d["pitcher_pos"], d["pitcher_quat"])
        ub.set_pose(cup, d["cup_pos"], d["cup_quat"])
        set_water(d["iso_v"], d["iso_f"])
        if BALLS_PI is not None:
            P = d["P"].astype(np.float32)
            BALLS_PI.GetPositionsAttr().Set(Vt.Vec3fArray.FromNumpy(P))
            BALLS_PI.GetProtoIndicesAttr().Set(Vt.IntArray.FromNumpy(np.zeros(len(P), np.int32)))
        set_arms(d)
        if wrist:
            # the real wrist camera: its world pose (it rides on the posed hand) and its lens (hFOV kept)
            wc = UsdGeom.Camera(WRIST[wrist])
            Mw = UsdGeom.Xformable(WRIST[wrist]).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            q = Mw.RemoveScaleShear().ExtractRotationQuat()
            ub.set_pose(cam_xf, tuple(Mw.ExtractTranslation()), (q.GetReal(), *q.GetImaginary()))
            hfov = 2 * math.atan(wc.GetHorizontalApertureAttr().Get() / (2 * wc.GetFocalLengthAttr().Get()))
            focal, fstop, focus = 18.0 / math.tan(hfov / 2), 0.0, 1.0
            cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.03, 100.0))     # not the camera's own lens barrel
        else:
            s0, s1 = span if span else (start, end_)
            eye, tgt, focal, fstop, focus = prog(fi / fps, fi - s0, max(s1 - s0, 1))
            eye, tgt = np.asarray(eye) + OFF, np.asarray(tgt) + OFF
            ub.set_pose(cam_xf, eye, ub.look_at_quat(eye, tgt))
        if args.fstop >= 0:
            fstop = args.fstop
        cam.GetFocalLengthAttr().Set(float(focal))
        cam.GetFStopAttr().Set(float(fstop))
        cam.GetFocusDistanceAttr().Set(float(focus) * args.focus_scale)
        if args.sync in ("update", "both"):
            # sync passes render too: make them cheap (1 spp), then restore the shot's sample count
            if args.mode == "pt":
                s.set("/rtx/pathtracing/spp", 1)
                s.set("/rtx/pathtracing/totalSpp", 1)
            for _ in range(args.pre_updates):
                app.update()
            if args.mode == "pt":
                s.set("/rtx/pathtracing/spp", CUR_SPP[0])
                s.set("/rtx/pathtracing/totalSpp", CUR_SPP[0])
        img = None
        t_try = time.time()
        attempt = 0
        while True:                       # the annotator can return an empty buffer while shaders still compile
            rep.orchestrator.step(rt_subframes=sub, delta_time=0.0, pause_timeline=True)
            img = np.asarray(rgb.get_data())
            if img.ndim == 3 and img.shape[0] == H and img.shape[1] == W:
                break
            attempt += 1
            if attempt % 20 == 1:
                print("EMPTY frame", fi, "attempt", attempt, img.shape, flush=True)
            if time.time() - t_try > 900:
                img = None
                break
            app.update()
        if img is None or np.asarray(img).ndim != 3:
            print("FATAL empty image at frame", fi, flush=True)
            os._exit(3)
        Image.fromarray(img[..., :3]).save(outp)
        done += 1
        if done % 10 == 1:
            el = time.time() - t_wall
            print(f"FRAME {cam_name} {fi} done {done} {el / done:.2f}s/frame", flush=True)


CUR_SPP = [args.spp]
t_wall = time.time()
done = 0
if args.shots:
    for sh in json.loads(args.shots):
        if "rig" in sh:
            use_rig(sh["rig"])
        if "dim" in sh:
            dim_stage(float(sh["dim"]))
        if "exposure" in sh:
            set_exposure(sh["exposure"])
        if "spp" in sh and args.mode == "pt":
            CUR_SPP[0] = int(sh["spp"])
            s.set("/rtx/pathtracing/spp", int(sh["spp"]))
            s.set("/rtx/pathtracing/totalSpp", int(sh["spp"]))
        for _ in range(2):                          # let light/visibility edits reach the renderer
            app.update()
        render_shot(sh["cam"], int(sh["start"]), int(sh["end"]), int(sh.get("step", 1)), os.path.expanduser(sh["out"]),
                    span=tuple(sh["span"]) if "span" in sh else None)
else:
    render_shot(args.cam, args.start, end, args.step, args.out)
print("DONE", done, "frames", round(time.time() - t_wall, 1), "s", flush=True)
rep.orchestrator.wait_until_complete()
app.close()
