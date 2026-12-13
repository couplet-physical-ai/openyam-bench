"""Physics check of an applied OpenYAM project in Isaac Sim: open the orb isaac seam's stage,
find the two arm articulations, command every arm joint and both grippers through a trajectory
with PhysX position drives, measure how the joints follow (and how finger_joint2 mimics
finger_joint1), and render a contact sheet from one of the stage's cameras.

Run with Isaac Sim's python on the GPU box (tools/drive_check_isaac.sh does the rsync + ssh):

    /opt/isaacsim-5.1/python.sh drive_check_isaac.py build/isaac/scene.usda --camera /World/orb_cameras/bench \
        --out /tmp/out/bench-drive-isaac

Writes <out>.png and <out>.json.
"""
import argparse
import json
import math
import os
import sys

ap = argparse.ArgumentParser()
ap.add_argument("stage")
ap.add_argument("--camera", default="/World/orb_cameras/bench")
ap.add_argument("--out", required=True)
ap.add_argument("--seconds", type=float, default=8.0)
ap.add_argument("--frames", type=int, default=6)
ap.add_argument("--arms", default="left_arm,right_arm", help="suffixes of the arm items' prims under /World")
a = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "width": 960, "height": 540, "renderer": "RaytracedLighting"})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import Articulation  # noqa: E402
from isaacsim.core.utils.stage import is_stage_loading  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402
from pxr import Sdf, Usd, UsdLux  # noqa: E402

omni.usd.get_context().open_stage(os.path.abspath(a.stage))
while is_stage_loading():
    app.update()
stage = omni.usd.get_context().get_stage()

if not any(p.HasAPI(UsdLux.LightAPI) or p.GetTypeName().endswith("Light") for p in stage.Traverse()):
    UsdLux.DomeLight.Define(stage, Sdf.Path("/World/check_dome")).CreateIntensityAttr(1200)
    sun = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/check_sun"))
    sun.CreateIntensityAttr(2500)

# hide scanned ceilings so the camera sees in
for p in stage.Traverse():
    if "ceiling" in p.GetName().lower():
        p.GetAttribute("visibility").Set("invisible") if p.GetAttribute("visibility") else None

roots = {}
for p in stage.Traverse():
    for suffix in a.arms.split(","):
        if p.GetName().endswith(suffix) and p.GetPath().pathString.count("/") == 2:
            roots[suffix] = p.GetPath().pathString
if len(roots) != len(a.arms.split(",")):
    sys.exit(f"drive_check_isaac: arm prims not found: {roots}")

world = World(stage_units_in_meters=1.0, physics_dt=1 / 240, rendering_dt=1 / 60)
arts = {k: Articulation(prim_paths_expr=v, name=k) for k, v in roots.items()}
world.reset()
for art in arts.values():
    art.initialize()

rp = rep.create.render_product(a.camera, (960, 540))
rgb = rep.AnnotatorRegistry.get_annotator("rgb")
rgb.attach([rp])
for _ in range(240):  # warm up the renderer: textures of a scanned room stream in for a while
    app.update()

SWING = {1: 0.4, 2: 0.35, 3: 0.4, 4: 0.5, 5: 0.6, 6: 0.9}
home = {k: art.get_joint_positions()[0].copy() for k, art in arts.items()}
names = {k: list(art.dof_names) for k, art in arts.items()}


def targets(k, t):
    q = home[k].copy()
    for i, n in enumerate(names[k]):
        if n.endswith("finger_joint1"):
            q[i] = 0.0275 + 0.0225 * math.sin(2 * math.pi * t / 4.0)
        elif n[-1].isdigit() and "finger" not in n:
            j = int(n[-1])
            mirror = -1 if (k.startswith("right") and j in (1, 5, 6)) else 1
            q[i] = home[k][i] + mirror * SWING[j] * math.sin(2 * math.pi * t / a.seconds + j)
    return q


steps = int(a.seconds * 60)
snap_every = max(1, steps // a.frames)
errs = {k: {n: [] for n in names[k]} for k in arts}
mimic = {k: [] for k in arts}
shots = []
for s in range(steps + 1):
    t = s / 60
    want = {}
    for k, art in arts.items():
        want[k] = targets(k, t)
        mask = [i for i, n in enumerate(names[k]) if not n.endswith("finger_joint2")]
        art.set_joint_position_targets(want[k][mask][None, :], joint_indices=np.array(mask))
    world.step(render=(s % snap_every == 0))
    if t > 0.5:
        for k, art in arts.items():
            q = art.get_joint_positions()[0]
            for i, n in enumerate(names[k]):
                if not n.endswith("finger_joint2"):
                    errs[k][n].append(abs(float(q[i] - want[k][i])))
            i1 = next(i for i, n in enumerate(names[k]) if n.endswith("finger_joint1"))
            i2 = next((i for i, n in enumerate(names[k]) if n.endswith("finger_joint2")), None)
            if i2 is not None:
                mimic[k].append(abs(float(q[i2] - q[i1])))
    if s % snap_every == 0 and len(shots) < a.frames:
        d = None
        for _ in range(12):  # the annotator trails the step by a frame or two
            app.update()
            d = rgb.get_data()
            if d is not None and getattr(d, "size", 0):
                break
        if d is not None and getattr(d, "size", 0):
            img = Image.fromarray(np.asarray(d)[:, :, :3])
            ImageDraw.Draw(img).text((12, 10), f"Isaac Sim PhysX, position-driven  t = {t:4.1f} s", fill=(255, 255, 255))
            shots.append(img)

cols = 3
rows = max(1, math.ceil(len(shots) / cols))
sheet = Image.new("RGB", (cols * 960, rows * 540), "black")
for k, img in enumerate(shots):
    sheet.paste(img, ((k % cols) * 960, (k // cols) * 540))
os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
sheet.save(a.out + ".png")
report = {
    "stage": os.path.abspath(a.stage), "seconds": a.seconds, "physics_dt": 1 / 240,
    "articulations": roots, "dof_names": names,
    "tracking_error_rad_or_m": {f"{k}/{n}": {"mean": float(np.mean(v)), "max": float(np.max(v))}
                                for k in errs for n, v in errs[k].items() if v},
    "finger_mimic_error_m": {k: float(max(v)) if v else None for k, v in mimic.items()},
    "frames": len(shots),
}
with open(a.out + ".json", "w") as f:
    json.dump(report, f, indent=1)
worst = max(report["tracking_error_rad_or_m"].items(), key=lambda kv: kv[1]["mean"])
print(f"ORBCHECK {len(roots)} articulations driven {a.seconds} s; worst mean tracking error {worst[0]} = "
      f"{worst[1]['mean']:.4f}; finger mimic max error {report['finger_mimic_error_m']}", flush=True)
app.close()
