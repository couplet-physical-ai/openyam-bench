"""Headless 4K still renderer for USD stages (Isaac Sim 6.1, RTX real-time + path tracing).

Run with Isaac Sim's Python (on the GPU box):

    /opt/IsaacSim/python.sh scenes/tools/render_still.py --stage STAGE.usd[a] [options]

From a workstation use the wrapper ``scenes/tools/render_remote.sh`` instead (syncs the repo,
guards the shared GPU, runs this script with a hard timeout and pulls the images back).

Examples
--------
    # RT and PT stills from a temporary look-at camera
    render_still.py --stage https://.../Isaac/Environments/Simple_Room/simple_room.usd \\
        --view room:3.2,-2.6,1.9:0,0.4,0.6:18 --mode rt,pt --out /tmp/stills

    # every existing camera, a variant switched, an RTX setting overridden, PT only
    render_still.py --stage scenes/bench.usda --camera /World/Cameras/Front \\
        --camera /World/Cameras/Top --variant /World/Bench:finish=oak \\
        --setting /rtx/post/tonemap/filmIso=200 --mode pt --spp 128

Options (all optional except --stage)
-------------------------------------
--stage PATH            .usd/.usda/.usdc path or http(s) URL.
--out DIR               output dir (default ./renders). Writes DIR/<name>_<mode>.png
                        (8-bit sRGB RGB) and, with --hdr, DIR/<name>_<mode>.npy (float16
                        linear pre-tonemap RGB from the HdrColor AOV).
--width/--height        resolution (default 3840x2160).
--mode rt|pt|rt,pt      rt = RTX real-time ("RaytracedLighting"; in Isaac 6.1 this resolves to
                        RTX Real-Time 2.0, rendermode "RealTimePathTracing"); pt = "PathTracing".
                        Comma list renders every mode in one process (shares boot/load).
--spp N                 PT samples per pixel per frame (= totalSpp). Default 64.
--subframes N           frames accumulated before capture (default rt 32, pt 16).
--denoise on|off        PT OptiX denoiser (default on).
--camera PRIM           render an existing camera (repeatable).
--view NAME:ex,ey,ez:tx,ty,tz:focal_mm
                        temporary Z-up look-at camera, 36 x (36*H/W) mm sensor (repeatable).
                        Coordinates are stage units. If neither --camera nor --view is given the
                        first UsdGeom.Camera in the stage is used.
--variant PRIM:SET=SEL  variant selection, authored on the session layer (repeatable).
--setting KEY=JSON      carb setting override applied last (repeatable), e.g.
                        /rtx/post/tonemap/filmIso=200  /rtx/rtpt/maxBounces=4
--exposure auto|EV|off  auto = RTX histogram auto-exposure; a number = fixed exposure
                        (histogram off) with EV stops of compensation relative to the Kit
                        default camera (filmIso = 100 * 2**EV); off (default) = Kit defaults.
--warmup N              render frames after the stage reports fully loaded and before the
                        settle check (default 60). Remote https MDL/textures are fetched with
                        sync loads on; the settle check then waits until two consecutive
                        frames agree (bounded by --settle-max).
--hdr                   also save the linear HDR AOV (HdrColor, pre-tonemap but *including* the
                        camera exposure: it scales with filmIso, default ISO 100) as .npy.
                        Rendered in a second pass with its own render product.

Physics is never stepped: the timeline is not played and Replicator steps use delta_time=0.
"""

import argparse
import json
import os
import sys
import time

MODES = {"rt": "RaytracedLighting", "pt": "PathTracing"}


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--stage", required=True)
    ap.add_argument("--out", default="renders")
    ap.add_argument("--width", type=int, default=3840)
    ap.add_argument("--height", type=int, default=2160)
    ap.add_argument("--mode", default="rt", help="rt, pt or a comma list such as rt,pt")
    ap.add_argument("--spp", type=int, default=64)
    ap.add_argument("--subframes", type=int, default=None)
    ap.add_argument("--denoise", choices=("on", "off"), default="on")
    ap.add_argument("--camera", action="append", default=[])
    ap.add_argument("--view", action="append", default=[])
    ap.add_argument("--variant", action="append", default=[])
    ap.add_argument("--setting", action="append", default=[])
    ap.add_argument("--exposure", default="off")
    ap.add_argument("--warmup", type=int, default=60)
    ap.add_argument("--settle-max", type=int, default=240,
                    help="max extra frames waiting for the image to stop changing (default 240)")
    ap.add_argument("--load-timeout", type=float, default=900.0, help="seconds to wait for stage load")
    ap.add_argument("--hdr", action="store_true")
    a = ap.parse_args(argv)
    a.modes = [m.strip() for m in a.mode.split(",") if m.strip()]
    for m in a.modes:
        if m not in MODES:
            ap.error(f"unknown --mode {m!r}; use rt, pt or rt,pt")
    if a.exposure not in ("auto", "off"):
        try:
            a.exposure = float(a.exposure)
        except ValueError:
            ap.error("--exposure must be auto, off or a number (EV stops)")
    return a


def parse_view(spec):
    """NAME:ex,ey,ez:tx,ty,tz:focal_mm -> (name, eye, target, focal)."""
    try:
        name, eye, tgt, focal = spec.split(":")
        eye = tuple(float(v) for v in eye.split(","))
        tgt = tuple(float(v) for v in tgt.split(","))
        assert len(eye) == 3 and len(tgt) == 3
        return name, eye, tgt, float(focal)
    except Exception as exc:  # noqa: BLE001
        raise SystemExit(f"bad --view {spec!r} (want NAME:ex,ey,ez:tx,ty,tz:focal_mm): {exc}")


def log(msg):
    print(f"[render_still] {msg}", flush=True)


ARGS = parse_args()
T_START = time.time()

from isaacsim import SimulationApp  # noqa: E402  (must precede any omni.* import)

APP = SimulationApp({
    "headless": True,
    "renderer": MODES[ARGS.modes[0]],
    "width": ARGS.width,
    "height": ARGS.height,
    "anti_aliasing": 4,                       # DLAA
    "samples_per_pixel_per_frame": ARGS.spp,
    "denoiser": ARGS.denoise == "on",
    "max_bounces": 8,
    "max_specular_transmission_bounces": 8,
    "sync_loads": True,                       # block rendering until MDL/textures are resident
})

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, Tf, Usd, UsdGeom  # noqa: E402

S = carb.settings.get_settings()
log(f"boot {time.time() - T_START:.1f}s")

COMMON = {
    "/rtx/ecoMode/enabled": False,            # otherwise RTX stops refreshing a static scene
    "/app/asyncRendering": False,
    "/omni/replicator/asyncRendering": False,
    "/omni/replicator/captureOnPlay": False,
    "/omni/replicator/captureMotionBlur": False,
    "/rtx/post/motionblur/enabled": False,
    "/rtx/materialDb/syncLoads": True,
    "/rtx/hydra/materialSyncLoads": True,
    "/omni.kit.plugin/syncUsdLoads": True,
    "/rtx/raytracing/fractionalCutoutOpacity": True,
    "/rtx/pathtracing/fractionalCutoutOpacity": True,
    "/app/viewport/grid/enabled": False,
    "/app/viewport/displayOptions/axis": False,
}
RT = {
    "/rtx/rendermode": "RaytracedLighting",
    "/rtx/post/aa/op": 4,                     # DLAA: full-res temporal AA, accumulates over subframes
    "/rtx/post/dlss/execMode": 2,             # quality (only used if someone switches to DLSS)
    "/rtx/reflections/enabled": True,
    "/rtx/translucency/enabled": True,        # glass must be see-through
    "/rtx/indirectDiffuse/enabled": True,
    "/rtx/ambientOcclusion/enabled": True,
    "/rtx/directLighting/sampledLighting/enabled": True,
    "/rtx/rtpt/maxBounces": 6,
    "/rtx/rtpt/maxSpecularAndTransmissionBounces": 8,
}


DIAG = ("/rtx/post/histogram/enabled", "/rtx/post/tonemap/op", "/rtx/post/tonemap/filmIso",
        "/rtx/post/tonemap/cameraShutter", "/rtx/post/tonemap/fNumber", "/rtx/post/tonemap/exposureTime",
        "/rtx/pathtracing/clampSpp", "/rtx/rtpt/cached/enabled")


def pt_settings():
    return {
        "/rtx/rendermode": "PathTracing",
        "/rtx/pathtracing/spp": ARGS.spp,
        "/rtx/pathtracing/totalSpp": ARGS.spp,
        "/rtx/pathtracing/maxBounces": 8,
        "/rtx/pathtracing/maxSpecularAndTransmissionBounces": 8,
        "/rtx/pathtracing/cached/enabled": False,             # radiance cache tints the image
        "/rtx/pathtracing/lightcache/cached/enabled": False,
        "/rtx/pathtracing/optixDenoiser/enabled": ARGS.denoise == "on",
    }


def exposure_settings():
    if ARGS.exposure == "auto":
        return {"/rtx/post/histogram/enabled": True}
    if isinstance(ARGS.exposure, float):
        return {"/rtx/post/histogram/enabled": False, "/rtx/post/tonemap/filmIso": 100.0 * 2.0 ** ARGS.exposure}
    return {}


def user_settings():
    out = {}
    for spec in ARGS.setting:
        key, _, raw = spec.partition("=")
        if not key.startswith("/") or not _:
            raise SystemExit(f"bad --setting {spec!r} (want /carb/key=JSONVALUE)")
        try:
            out[key] = json.loads(raw)
        except json.JSONDecodeError:
            out[key] = raw  # bare string
    return out


def apply(settings):
    for k, v in settings.items():
        S.set(k, v)


def mode_settings(mode):
    return {**COMMON, **(RT if mode == "rt" else pt_settings()), **exposure_settings(), **user_settings()}


def pump(n):
    for _ in range(n):
        APP.update()


def wait_loaded(ctx, label):
    t = time.time()
    while True:
        _, loaded, total = ctx.get_stage_loading_status()
        if total == 0 or loaded >= total:
            break
        if time.time() - t > ARGS.load_timeout:
            log(f"WARNING: {label}: still loading {loaded}/{total} after {ARGS.load_timeout:.0f}s")
            break
        APP.update()
    log(f"{label}: loaded in {time.time() - t:.1f}s")


# ---------------------------------------------------------------- stage
apply(mode_settings(ARGS.modes[0]))
ctx = omni.usd.get_context()
stage_path = ARGS.stage if "://" in ARGS.stage else os.path.abspath(ARGS.stage)
t = time.time()
if not ctx.open_stage(stage_path):
    raise SystemExit(f"could not open stage {stage_path}")
wait_loaded(ctx, "stage")
stage = ctx.get_stage()
omni.timeline.get_timeline_interface().stop()   # never play: no physics stepping
log(f"opened {stage_path} in {time.time() - t:.1f}s (upAxis={UsdGeom.GetStageUpAxis(stage)}, "
    f"metersPerUnit={UsdGeom.GetStageMetersPerUnit(stage)})")
_box = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]) \
    .ComputeWorldBound(stage.GetPseudoRoot()).ComputeAlignedRange()
if not _box.IsEmpty():  # handy for picking --view eye/target values
    log("world bounds min=(%s) max=(%s)" % tuple(", ".join(f"{v:.2f}" for v in p)
                                                for p in (_box.GetMin(), _box.GetMax())))

if ARGS.variant:
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for spec in ARGS.variant:
            try:
                path, sel = spec.split(":", 1)
                vset, choice = sel.split("=", 1)
            except ValueError:
                raise SystemExit(f"bad --variant {spec!r} (want /Prim/Path:SET=SELECTION)")
            prim = stage.GetPrimAtPath(path)
            if not prim:
                raise SystemExit(f"--variant: no prim at {path}")
            vs = prim.GetVariantSets().GetVariantSet(vset)
            if choice not in vs.GetVariantNames():
                raise SystemExit(f"--variant: {path} set {vset!r} has no {choice!r}; have {vs.GetVariantNames()}")
            vs.SetVariantSelection(choice)
            log(f"variant {path} {vset}={choice}")
    wait_loaded(ctx, "variants")

# ---------------------------------------------------------------- cameras
cameras = []  # (name, prim path)
for path in ARGS.camera:
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsA(UsdGeom.Camera):
        raise SystemExit(f"--camera {path}: not a UsdGeom.Camera")
    cameras.append((prim.GetName(), path))
if ARGS.view:
    if UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
        log("WARNING: stage is not Z-up; --view uses +Z as up")
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for spec in ARGS.view:
            name, eye, tgt, focal = parse_view(spec)
            path = f"/RenderStillCams/{Tf.MakeValidIdentifier(name)}"
            cam = UsdGeom.Camera.Define(stage, path)
            cam.CreateFocalLengthAttr(focal)
            cam.CreateHorizontalApertureAttr(36.0)
            cam.CreateVerticalApertureAttr(36.0 * ARGS.height / ARGS.width)
            mpu = UsdGeom.GetStageMetersPerUnit(stage) or 1.0
            cam.CreateClippingRangeAttr(Gf.Vec2f(0.01 / mpu, 10000.0 / mpu))
            fwd = (Gf.Vec3d(*tgt) - Gf.Vec3d(*eye)).GetNormalized()
            up = Gf.Vec3d(0, 0, 1) if abs(fwd[2]) < 0.999 else Gf.Vec3d(0, 1, 0)  # straight down/up: +Y up
            view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*tgt), up)
            UsdGeom.Xformable(cam).AddTransformOp().Set(view.GetInverse())
            cameras.append((name, path))
if not cameras:
    first = next((p for p in stage.Traverse() if p.IsA(UsdGeom.Camera)), None)
    if first is None:
        raise SystemExit("no --camera/--view given and the stage has no camera")
    cameras.append((first.GetName(), str(first.GetPath())))
log("cameras: " + ", ".join(f"{n}={p}" for n, p in cameras))

# ---------------------------------------------------------------- render
os.makedirs(ARGS.out, exist_ok=True)
STEP = dict(delta_time=0.0, pause_timeline=True)


def read(annot, hdr=False):
    """Annotator data as an HxWx3 array (uint8 sRGB for LdrColor, float32 linear for HdrColor)."""
    img = np.asarray(annot.get_data())
    for _ in range(30):  # annotator can be empty for the first frame of a new product
        if img.ndim == 3 and img.shape[0] == ARGS.height:
            break
        rep.orchestrator.step(rt_subframes=1, **STEP)
        img = np.asarray(annot.get_data())
    return img[:, :, :3].astype(np.float32) if hdr else img[:, :, :3]


def settle(annot, hdr):
    """Step until two consecutive frames agree and are not black (shaders compiled,
    textures/MDL resident, auto-exposure converged). Returns frames used."""
    prev = read(annot, hdr)[::8, ::8].astype(np.float32)
    calm, rel = 0, float("nan")
    for i in range(0, ARGS.settle_max, 10):
        pump(10)
        rep.orchestrator.step(rt_subframes=1, **STEP)
        cur = read(annot, hdr)[::8, ::8].astype(np.float32)
        rel = float(np.abs(cur - prev).mean() / (np.abs(cur).mean() + 1e-6))
        prev = cur
        calm = calm + 1 if rel < 0.01 and cur.max() > 0 else 0
        if calm >= 2:
            return i + 10
    log(f"WARNING: image still changing after {ARGS.settle_max} settle frames (last rel diff {rel:.4f})")
    return ARGS.settle_max


def capture(cam_path, mode, settings, subframes, aov):
    """One render product + one annotator per capture. LdrColor and HdrColor are captured in
    separate passes: attaching HdrColor to the same product makes Isaac 6.1 return the
    LdrColor buffer without tonemapping/sRGB encoding."""
    t0 = time.time()
    if mode == "pt":
        # Isaac 6.1 quirk: a render product created while already in PathTracing never
        # accumulates (all-black output). Create it in RT mode, then switch to PT, which
        # resets the PT accumulation for the new product.
        S.set("/rtx/rendermode", MODES["rt"])
    rp = rep.create.render_product(cam_path, (ARGS.width, ARGS.height))
    annot = rep.AnnotatorRegistry.get_annotator(aov)
    annot.attach([rp])
    rep.orchestrator.step(rt_subframes=1, **STEP)
    if mode == "pt":
        apply(settings)
        rep.orchestrator.step(rt_subframes=1, **STEP)
    t_first = time.time() - t0
    pump(ARGS.warmup)
    settle_frames = settle(annot, aov == "HdrColor")
    t_ready = time.time() - t0
    t1 = time.time()
    rep.orchestrator.step(rt_subframes=subframes, **STEP)
    rep.orchestrator.wait_until_complete()
    img = read(annot, aov == "HdrColor")
    t_capture = time.time() - t1
    annot.detach()
    rp.destroy()
    return img, {"first_frame_s": round(t_first, 1), "warm_settle_s": round(t_ready - t_first, 1),
                 "settle_frames": settle_frames, "capture_s": round(t_capture, 1),
                 "total_s": round(time.time() - t0, 1)}


results = []
for mode in ARGS.modes:
    settings = mode_settings(mode)
    apply(settings)
    subframes = ARGS.subframes or (32 if mode == "rt" else 16)
    for name, cam_path in cameras:
        img, tm = capture(cam_path, mode, settings, subframes, "rgb")   # LdrColor, sRGB uint8
        png = os.path.join(ARGS.out, f"{name}_{mode}.png")
        Image.fromarray(np.ascontiguousarray(img), "RGB").save(png)
        rec = {
            "image": png, "mode": mode, "camera": cam_path, "size": [int(img.shape[1]), int(img.shape[0])],
            "rendermode": S.get("/rtx/rendermode"), "subframes": subframes, **tm,
            "mean_rgb": [round(float(v), 1) for v in img.reshape(-1, 3).mean(0)],
            "settings": {k: S.get(k) for k in {**settings, **{k: 0 for k in DIAG}}},
        }
        log(f"{name}_{mode}: first frame {tm['first_frame_s']}s, warmup+settle {tm['warm_settle_s']}s "
            f"({tm['settle_frames']} settle frames), capture {tm['capture_s']}s ({subframes} subframes), "
            f"total {tm['total_s']}s -> {png}")
        if ARGS.hdr:
            h, tm = capture(cam_path, mode, settings, subframes, "HdrColor")  # linear, incl. camera exposure
            npy = os.path.join(ARGS.out, f"{name}_{mode}.npy")
            np.save(npy, h.astype(np.float16))
            cy, cx = h.shape[0] // 2, h.shape[1] // 2
            rec.update(hdr=npy, hdr_total_s=tm["total_s"], hdr_center_mean=[
                round(float(v), 5) for v in h[cy - 8:cy + 8, cx - 8:cx + 8].reshape(-1, 3).mean(0)])
            log(f"{name}_{mode}: HDR pass {tm['total_s']}s, centre {rec['hdr_center_mean']} -> {npy}")
        results.append(rec)

summary = {
    "stage": stage_path, "total_s": round(time.time() - T_START, 1), "images": results,
    "pt_clampSpp": S.get("/rtx/pathtracing/clampSpp"),
}
with open(os.path.join(ARGS.out, "render_still.json"), "w") as f:
    json.dump(summary, f, indent=1, default=str)
log(f"done in {summary['total_s']}s")
sys.stdout.flush()
APP.close()
