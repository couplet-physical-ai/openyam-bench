#!/usr/bin/env python3
"""Physics check of an applied OpenYAM project in MuJoCo: the arms are position-driven
articulations, so command every arm joint and both grippers through a trajectory, step real
physics, and measure how the joints follow. Renders a contact sheet of the motion.

    python orb/tools/drive_check_mujoco.py orb/openyam-bimanual-bench/build/mujoco/scene.xml \
        --camera camera/bench --out orb/validation/bench-drive-mujoco

Needs `mujoco` and `pillow` (the Orb dev environment has both). Headless: MUJOCO_GL=egl.
Writes <out>.png (contact sheet), <out>.json (per-joint tracking error, finger mimic error).
"""
import argparse
import json
import math
import os

import mujoco
import numpy as np
from PIL import Image, ImageDraw

ARM = [f"joint{i}" for i in range(1, 7)]
# offsets from home (rad) the trajectory swings each arm joint through (inside the spec ranges)
SWING = {"joint1": 0.4, "joint2": 0.35, "joint3": 0.4, "joint4": 0.5, "joint5": 0.6, "joint6": 0.9}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scene")
    ap.add_argument("--camera", default=None, help="a model camera (default: a free camera on the arms)")
    ap.add_argument("--out", required=True, help="output path without extension")
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--frames", type=int, default=6)
    a = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(a.scene)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "initial"))
    mujoco.mj_forward(m, d)

    acts = {}
    for i in range(m.nu):
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
        acts[name] = i
    home = d.ctrl.copy()

    def jq(name):
        return d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)]]

    def target(name, t):
        base = home[acts[name]]
        leaf = name.rsplit("_", 1)[-1] if "finger" not in name else "finger_joint1"
        if name.endswith("finger_joint1"):
            v = 0.0275 + 0.0225 * math.sin(2 * math.pi * t / 4.0)       # open/close every 4 s
        else:
            k = int(leaf[-1])
            mirror = -1 if ("follower_r_" in name and k in (1, 5, 6)) else 1   # the arms swing apart, not into each other
            v = base + mirror * SWING[leaf] * math.sin(2 * math.pi * t / a.seconds + k)
        return float(v)   # no clamping: the model has no limits (CONTRACT)

    cam = mujoco.MjvCamera()
    if a.camera:
        cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
        cam.fixedcamid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, a.camera)
    else:
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    r = mujoco.Renderer(m, 540, 960)

    steps = int(a.seconds / m.opt.timestep)
    snap_every = max(1, steps // a.frames)
    errs = {n: [] for n in acts}
    mimic = []
    shots = []
    for s in range(steps + 1):
        t = s * m.opt.timestep
        for n, i in acts.items():
            d.ctrl[i] = target(n, t)
        mujoco.mj_step(m, d)
        if t > 0.5:   # after the first half second of settling
            for n, i in acts.items():
                errs[n].append(abs(jq(n) - d.ctrl[i]))
            for n in acts:
                if n.endswith("finger_joint1"):
                    f2 = n[:-1] + "2"
                    try:
                        mimic.append(abs(jq(f2) - jq(n)))
                    except Exception:
                        pass
        if s % snap_every == 0 and len(shots) < a.frames:
            r.update_scene(d, camera=cam)
            img = Image.fromarray(r.render())
            ImageDraw.Draw(img).text((12, 10), f"MuJoCo physics, position-driven  t = {t:4.1f} s", fill=(255, 255, 255))
            shots.append(img)

    cols = 3
    rows = math.ceil(len(shots) / cols)
    sheet = Image.new("RGB", (cols * 960, rows * 540), "black")
    for k, img in enumerate(shots):
        sheet.paste(img, ((k % cols) * 960, (k // cols) * 540))
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    sheet.save(a.out + ".png")

    report = {
        "scene": os.path.abspath(a.scene),
        "seconds": a.seconds,
        "timestep": m.opt.timestep,
        "actuators": len(acts),
        "tracking_error_rad_or_m": {n: {"mean": float(np.mean(v)), "max": float(np.max(v))} for n, v in errs.items() if v},
        "finger_mimic_error_m": {"max": float(max(mimic))} if mimic else None,
    }
    with open(a.out + ".json", "w") as f:
        json.dump(report, f, indent=1)
    worst = max(report["tracking_error_rad_or_m"].items(), key=lambda kv: kv[1]["mean"])
    print(f"{len(acts)} actuators driven for {a.seconds} s; worst mean tracking error {worst[0]} = {worst[1]['mean']:.4f}"
          + (f"; finger mimic max error {report['finger_mimic_error_m']['max']:.4f} m" if mimic else ""))
    print(f"wrote {a.out}.png and {a.out}.json")


if __name__ == "__main__":
    main()
