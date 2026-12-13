"""Fluid proof bake: a scripted (kinematic) pitcher pours 0.5 L of PhysX PBD water into a glass tumbler.

Run under Isaac Sim 6.1:  /opt/IsaacSim/python.sh sim/fluids/bake_kinematic.py --out ~/yam-pour/cache/kin1
Writes <out>/manifest.json and <out>/frames/f_NNNNN.npz (particles, isosurface mesh, vessel poses).
The pitcher is kinematic here (prescribed pose); the water, the cup and every contact are simulated.
"""
import argparse
import json
import math
import os
import sys
import time

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--fps", type=int, default=60)
ap.add_argument("--hz", type=int, default=480)
ap.add_argument("--target_ml", type=float, default=300.0)
ap.add_argument("--max_tilt", type=float, default=118.0)
ap.add_argument("--tilt_rate", type=float, default=11.0, help="deg/s during the pour")
ap.add_argument("--max_t", type=float, default=20.0)
ap.add_argument("--water", default="{}", help="JSON overrides for usdbuild.WATER")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
import omni.physx  # noqa: E402
import omni.usd  # noqa: E402
from pxr import UsdGeom  # noqa: E402

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
from sim.fluids import geom, pour_setup as ps, usdbuild as ub  # noqa: E402

ub.WATER.update(json.loads(args.water))
ctx = omni.usd.get_context()
ctx.new_stage()
stage = ctx.get_stage()
info = ps.build(stage, pitcher_kinematic=True)
print("BUILD", json.dumps(info, default=float), flush=True)
os.makedirs(os.path.join(args.out, "frames"), exist_ok=True)
stage.Export(os.path.join(args.out, "bake_stage.usda"))

pit = UsdGeom.Xformable(stage.GetPrimAtPath(ps.PATHS["pitcher"]))
Ps = np.array(info["pitcher"]["spout_tip"])           # spout tip in pitcher frame
S0 = np.array(ps.PITCHER_HOME) + Ps                    # spout tip world pos when standing on the table
S1 = S0 + np.array([0.02, 0.0, 0.05])                  # lifted
S2 = np.array([-0.028, 0.0, 0.168])                    # pour pivot: just inside the cup's near rim, 6 cm above it


def minjerk(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * s * (10 - 15 * s + 6 * s * s)


def pose(S, phi_deg):
    q = ub.quat_axis_angle((0, 1, 0), math.radians(phi_deg))
    base = S - ub.quat_rotate(q, Ps)
    return base, q


class Plan:
    """settle -> lift -> approach(pre-tilt) -> pour (rate, until target in cup) -> tilt back -> retreat -> set down."""

    def __init__(self):
        self.phase = "settle"
        self.t0 = 0.0
        self.phi = 0.0
        self.S = S0.copy()
        self.omega = 0.0
        self.phi_stop = None
        self.log = []

    def go(self, name, t):
        self.phase, self.t0 = name, t
        self.log.append((round(t, 4), name, round(self.phi, 2)))
        print("PHASE", t, name, self.phi, flush=True)

    def step(self, t, dt, n_cup_ml):
        T = t - self.t0
        if self.phase == "settle":
            if T >= 0.6:
                self.go("lift", t)
        elif self.phase == "lift":
            s = minjerk(T / 1.2)
            self.S = S0 + (S1 - S0) * s
            if T >= 1.2:
                self.go("approach", t)
        elif self.phase == "approach":
            s = minjerk(T / 1.6)
            self.S = S1 + (S2 - S1) * s
            self.phi = 38.0 * s
            if T >= 1.6:
                self.go("pour", t)
        elif self.phase == "pour":
            self.omega = min(args.tilt_rate, self.omega + args.tilt_rate / 0.5 * dt)
            self.phi = min(args.max_tilt, self.phi + self.omega * dt)
            if n_cup_ml >= args.target_ml or (self.phi >= args.max_tilt and T > 3.0):
                self.phi_stop = self.phi
                self.go("tilt_back", t)
        elif self.phase == "tilt_back":
            s = minjerk(T / 1.1)
            self.phi = self.phi_stop + (12.0 - self.phi_stop) * s
            if T >= 1.1:
                self.go("retreat", t)
        elif self.phase == "retreat":
            s = minjerk(T / 1.5)
            self.S = S2 + (S1 - S2) * s
            self.phi = 12.0 * (1 - s)
            if T >= 1.5:
                self.go("set_down", t)
        elif self.phase == "set_down":
            s = minjerk(T / 1.2)
            self.S = S1 + (S0 - S1) * s
            if T >= 1.2:
                self.go("rest", t)
        elif self.phase == "rest":
            if T >= 1.5:
                self.go("done", t)
        return pose(self.S, self.phi)


sim = omni.physx.get_physx_simulation_interface()
plan = Plan()
dt = 1.0 / args.hz
sub = args.hz // args.fps
sp = info["spacing"]
ml_per_particle = sp ** 3 * 1e6
t = 0.0
frame = 0
n_cup_ml = 0.0
wall0 = time.time()
curve = []
step = 0
while plan.phase != "done" and t < args.max_t:
    base, q = plan.step(t, dt, n_cup_ml)
    ub.set_pose(pit, base, q)
    sim.simulate(dt, t)
    sim.fetch_results()
    t += dt
    step += 1
    if step % sub == 0:
        P = ps.particles(stage)
        cpos, cq = ps.world_pose(stage, ps.PATHS["cup"])
        ppos, pq = ps.world_pose(stage, ps.PATHS["pitcher"])
        n_cup = ps.count_in_cup(P, cpos, cq)
        n_cup_ml = n_cup * ml_per_particle
        iv, ifc = ps.iso_mesh(stage)
        np.savez_compressed(os.path.join(args.out, "frames", f"f_{frame:05d}.npz"),
                            t=t, P=P.astype(np.float32), iso_v=iv, iso_f=ifc,
                            pitcher_pos=np.array(ppos), pitcher_quat=np.array(pq),
                            cup_pos=np.array(cpos), cup_quat=np.array(cq), phase=plan.phase, phi=plan.phi)
        spill = int((P[:, 2] < 0.004).sum() - 0)  # on the table (outside both vessels)
        curve.append(dict(f=frame, t=round(t, 4), phase=plan.phase, phi=round(plan.phi, 2), cup_ml=round(n_cup_ml, 1),
                          zmin=float(P[:, 2].min()), iso_v=int(len(iv) if iv is not None else 0)))
        if frame % 30 == 0:
            print("FRAME", frame, "t", round(t, 2), plan.phase, "phi", round(plan.phi, 1), "cup_ml", round(n_cup_ml, 1),
                  "zmin", round(float(P[:, 2].min()), 4), "iso_v", curve[-1]["iso_v"], "wall", round(time.time() - wall0, 1),
                  flush=True)
        frame += 1

man = dict(kind="kinematic_pour_proof", fps=args.fps, hz=args.hz, n_frames=frame, info=info, args=vars(args),
           water=ub.WATER, phases=plan.log, curve=curve, wall_s=time.time() - wall0)
with open(os.path.join(args.out, "manifest.json"), "w") as f:
    json.dump(man, f, indent=1, default=float)
print("DONE frames", frame, "wall", round(time.time() - wall0, 1), "final cup_ml", round(n_cup_ml, 1), flush=True)
app.close()
