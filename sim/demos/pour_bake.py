"""Bimanual OpenYAM pour, all physics: bake to a frame cache.

/opt/IsaacSim/python.sh sim/demos/pour_bake.py --out ~/yam-pour/cache/arms1 [--arms proxy|asset]

* Right arm grasps the glass pitcher by its handle (contact + friction only: no attachment, no kinematic
  parenting), lifts it, pours by rolling the wrist about the spout lip, puts it back.
* Left arm grasps the glass tumbler, lifts it under the spout, holds it while it fills, sets it down.
* Water: PhysX PBD particles (two-way coupled with the glass, so the arm feels the water's weight).
* Arms: PhysX articulations with joint PD drives (Anvil teleop MIT gains) + gravity/payload feed-forward,
  tracking joint targets from openyam_bench.control (min_jerk joint moves, Cartesian moves through the
  same damped-least-squares IK the API uses). NO LIMITS (CONTRACT): no clamps anywhere; the choreography
  keeps every planned configuration inside Anvil's vendor joint ranges.

Cache: <out>/manifest.json + <out>/frames/f_NNNNN.npz (particles, isosurface, vessel poses, arm link poses, q).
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
ap.add_argument("--ctrl_hz", type=int, default=120)
ap.add_argument("--arms", default="proxy", choices=["proxy", "asset"])
ap.add_argument("--asset", default="assets/openyam/usd/openyam_bimanual.usda")
ap.add_argument("--target_ml", type=float, default=230.0, help="start tilting back at this many mL in the cup")
ap.add_argument("--tilt_rate", type=float, default=7.0, help="deg/s while pouring")
ap.add_argument("--max_tilt", type=float, default=95.0)
ap.add_argument("--max_t", type=float, default=30.0)
ap.add_argument("--water", default="{}", help="JSON overrides for usdbuild.WATER")
ap.add_argument("--gain_scale", type=float, default=1.0, help="x Anvil MIT gains")
ap.add_argument("--grip_ff", type=float, default=30.0, help="N squeeze feed-forward per finger")
ap.add_argument("--no_water", action="store_true")
ap.add_argument("--liquid", default="water", choices=["water", "mercury"], help="physics preset of the liquid")
ap.add_argument("--fill_ml", type=float, default=500.0, help="liquid volume in the pitcher at the start")
ap.add_argument("--balls", type=int, default=0, help="pour N rigid steel balls instead of a liquid")
ap.add_argument("--ball_d", type=float, default=0.006)
ap.add_argument("--ball_rho", type=float, default=7850.0)
ap.add_argument("--cpu_dynamics", action="store_true",
                help="CPU PhysX (balls: GPU sphere-vs-SDF contacts blow up in PhysX 110.3; CPU SDF contacts are stable)")
ap.add_argument("--cup_on_table", action="store_true",
                help="left arm moves the tumbler under the spout and steadies it ON the table (heavy pours)")
ap.add_argument("--shake_deg", type=float, default=0.0, help="tilt oscillation amplitude while dwelling (granular pours)")
ap.add_argument("--shake_hz", type=float, default=2.5)
ap.add_argument("--ball_mu", type=float, default=0.15, help="steel friction (ball-ball and ball-glass, static=dynamic)")
ap.add_argument("--dwell", type=float, default=0.0, help="s to hold at max tilt before tilting back")
ap.add_argument("--stop_after", default="", help="stop after this phase name (debug)")
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
import omni.physics.tensors as tensors  # noqa: E402
import omni.physx  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)
# openyam_bench's import-time deps (msgpack, websockets) live outside Isaac's python: pip --target ~/yam-pour/pydeps
sys.path.append(os.environ.get("YAM_PYDEPS", os.path.expanduser("~/yam-pour/pydeps")))
from openyam_bench.control.trajectory import min_jerk  # noqa: E402
from sim.demos import arm_proxy, pour_plan as pp  # noqa: E402
from sim.fluids import geom, pour_setup as ps, usdbuild as ub  # noqa: E402

# liquid physics presets (PBD). Mercury: 13.534 g/mL exactly, strong cohesion/surface tension, low viscosity,
# no adhesion to glass. Water: the calibrated defaults in usdbuild.WATER.
LIQUID_PRESETS = dict(
    water={},
    # PBD weight transfer to the glass is not linear in particle mass: MassAPI density 5414 (= 400 x 13.534) weighed
    # 3.09 kg for 100 mL on the spring scale; 2000 -> 1.150, 2364 -> 1.370 kg, so 2336 -> 1.353 kg (test_coupling.py).
    mercury=dict(rho_phys=13534.0, api_density=2336.0, viscosity=0.002, cohesion=0.12, surface_tension=0.05, adhesion=0.0, friction=0.02,
                 vorticity=0.2),
)
ub.WATER.update(LIQUID_PRESETS[args.liquid])
ub.WATER.update(json.loads(args.water))
ap2 = dict(ccd=os.environ.get("YAM_BALL_CCD", "0") == "1", mu=args.ball_mu)
BALLS = dict(n=args.balls, d=args.ball_d, rho=args.ball_rho, **ap2) if args.balls > 0 else None
os.makedirs(os.path.join(args.out, "frames"), exist_ok=True)

# ------------------------------------------------------------------------------------------ layout
LAYOUT = pp.bench_layout()
pp.MOUNT = LAYOUT["mount"]                  # bimanual root on the lift-base top mount, from the composed stage
print("LAYOUT", {k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in LAYOUT.items()}, flush=True)
if args.arms == "asset":
    # yam-model twin v2 arms (link0 at (0.080, +-0.305, 0.94)). The anchors' y/z are used as published; x is set
    # so every planned configuration (grasp, carry, 100-deg pour, set-down) stays inside Anvil's joint ranges.
    X_OBJ = float(os.environ.get("YAM_POUR_X", "0.50"))
    PITCHER0 = np.array([X_OBJ, LAYOUT["pitcher"][1], LAYOUT["pitcher"][2] + 0.0005])
    CUP0 = np.array([X_OBJ, LAYOUT["cup"][1], LAYOUT["cup"][2] + 0.0005])
    CUP_HOLD = np.array([X_OBJ + 0.02, 0.05, LAYOUT["cup"][2] + (0.0015 if args.cup_on_table else 0.055)])
    FS = -1.0                                                   # finger-axis sign that keeps joint6 near 0
    pp.GRASP_DEPTH = 0.0          # twin v2: hand_tcp sits mid-pad (fingertips 23 mm further), grasp feature at the TCP
else:
    PITCHER0 = np.array([0.52, -0.20, pp.TABLE_Z + 0.0005])
    CUP0 = np.array([0.52, 0.20, pp.TABLE_Z + 0.0005])
    CUP_HOLD = np.array([0.455, 0.075, pp.TABLE_Z + 0.055])      # cup base while it is being filled
    FS = +1.0
GRASP_PITCH = math.radians(30.0)
PRE_TILT = math.radians(40.0)
PITCHER_Q = (math.cos(pp.PITCHER_YAW / 2), 0.0, 0.0, math.sin(pp.PITCHER_YAW / 2))

ctx = omni.usd.get_context()
ctx.new_stage()
stage = ctx.get_stage()
info = ps.build(stage, render_only=False, pitcher_kinematic=False, studio=False,
                cup_pos=tuple(CUP0), pitcher_pos=tuple(PITCHER0), pitcher_quat=PITCHER_Q,
                fill_ml=args.fill_ml, balls=BALLS)
if args.cpu_dynamics:
    _sc = PhysxSchema.PhysxSceneAPI(stage.GetPrimAtPath(ps.PATHS["scene"]))
    _sc.GetEnableGPUDynamicsAttr().Set(False)
    _sc.GetBroadphaseTypeAttr().Set("MBP")
    print("CPU dynamics", flush=True)
if args.no_water:
    stage.RemovePrim(ps.PATHS["fluid"])
    stage.RemovePrim(ps.PATHS["particles"])
# bench table (static), same box as scenes/bench /World/Bench/table/top
tmat = ub.physics_material(stage, "/World/Looks/table_phys", 0.5, 0.45, 0.0)
top = ub.add_box(stage, "/World/Bench/table_top", tuple(LAYOUT["table_center"]), tuple(LAYOUT["table_half"]))
ub.bind_physics_material(top.GetPrim(), str(tmat.GetPath()))
ub.collision_offsets(top.GetPrim(), 0.004, 0.0)
pad = ub.physics_material(stage, "/World/Looks/finger_pad", 1.0, 0.9, 0.0)

ARMS = {}
ASSET = os.path.join(REPO, args.asset)
for side in ("left", "right"):
    root = f"/World/Bench/{side}_arm"
    if args.arms == "proxy":
        res = arm_proxy.build_arm(stage, root, pp.URDF, base_T=pp.T(np.eye(3), pp.BASE[side]),
                                  pad_material=str(pad.GetPath()))
    else:
        # reference the arm from the bimanual asset; mount first, then the asset's own per-arm offset
        xf = UsdGeom.Xform.Define(stage, root)
        xf.GetPrim().GetReferences().AddReference(ASSET, f"/openyam_bimanual/{side}_arm")
        mount = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, "mount")
        mount.Set(Gf.Vec3d(*pp.MOUNT.tolist()))
        xf.SetXformOpOrder([mount] + [op for op in xf.GetOrderedXformOps() if op.GetOpName() != "xformOp:translate:mount"])
        ops = [o for o in UsdGeom.Xformable(xf.GetPrim()).GetOrderedXformOps()]
        # real gravity on every arm link (the asset's anvil_teleop variant disables it); our feed-forward compensates
        n_rb = 0
        for p in Usd.PrimRange(xf.GetPrim()):
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxRigidBodyAPI.Apply(p).CreateDisableGravityAttr().Set(False)
                n_rb += 1
        res = dict(link_paths={}, dof_names=[])
        print("ASSET", side, [o.GetOpName() for o in ops], "rigid bodies", n_rb, flush=True)
    ARMS[side] = dict(root=root, **res)
stage.Export(os.path.join(args.out, "bake_stage.usda"))
print("BUILD", json.dumps(info, default=float), flush=True)

# ------------------------------------------------------------------------------------------ physics handles
sim = omni.physx.get_physx_simulation_interface()
sim.attach_stage(ctx.get_stage_id())
DT = 1.0 / args.hz
sim.simulate(DT, 0.0)
sim.fetch_results()
sv = tensors.create_simulation_view("numpy")
sv.set_subspace_roots("/")
for side, A in ARMS.items():
    pat = A["root"] if args.arms == "proxy" else A["root"] + "/Geometry/" + pp.PREFIX[side] + "link0"
    av = sv.create_articulation_view(pat)
    if av.count == 0:
        av = sv.create_articulation_view(A["root"])
    full = [p.split("/")[-1] for p in av.dof_paths[0]]
    pref = pp.PREFIX[side] if args.arms == "asset" else ""
    names = [n[len(pref):] if n.startswith(pref) else n for n in full]
    A["view"] = av
    A["dof"] = names
    A["idx"] = {n: names.index(n) for n in names}
    A["chain"] = pp.Arm.make(side) if args.arms == "proxy" else pp.Arm.make_asset(side)
    A["links"] = [p.split("/")[-1] for p in av.link_paths[0]]
    A["link_rel"] = {p.split("/")[-1]: os.path.relpath(p, A["root"]) for p in av.link_paths[0]}
    print("ARM", side, av.count, full, A["links"], "stiff", np.round(av.get_dof_stiffnesses()[0], 3).tolist(),
          "damp", np.round(av.get_dof_dampings()[0], 3).tolist(), flush=True)

KP = np.array([40, 65, 65, 25, 12, 12.0]) * args.gain_scale
KD = np.array([3, 4.5, 4.5, 0.7, 0.2, 0.2]) * args.gain_scale
for side, A in ARMS.items():
    av = A["view"]
    st = av.get_dof_stiffnesses().copy()
    dp = av.get_dof_dampings().copy()
    for k, j in enumerate(["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]):
        st[0, A["idx"][j]] = KP[k]
        dp[0, A["idx"][j]] = KD[k]
    for f in ("finger_joint1", "finger_joint2"):
        if f in A["idx"] and (args.arms == "proxy" or f == "finger_joint1"):
            st[0, A["idx"][f]] = 2000.0 if args.arms == "proxy" else st[0, A["idx"][f]]
            dp[0, A["idx"][f]] = 50.0 if args.arms == "proxy" else dp[0, A["idx"][f]]
    ii = np.array([0], dtype=np.int32)
    av.set_dof_stiffnesses(st, ii)
    av.set_dof_dampings(dp, ii)
    q0 = np.zeros((1, len(A["dof"])), np.float32)
    for k, j in enumerate(["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]):
        q0[0, A["idx"][j]] = pp.HOME[k]
    for f in ("finger_joint1", "finger_joint2"):
        if f in A["idx"]:
            q0[0, A["idx"][f]] = 0.044
    av.set_dof_positions(q0, ii)
    av.set_dof_velocities(np.zeros_like(q0), ii)
    av.set_dof_position_targets(q0, ii)

M_PART = info["ball_mass"] if BALLS else ub.WATER["rho_phys"] * ub.fluid_spacing() ** 3
ANVIL_GRIP_FF = 45.7          # N on finger_joint1 (0.8 N*m default Anvil gripper torque through the 19.24 mm pinion... per yam-model)


# ------------------------------------------------------------------------------------------ controller
def ease(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * s * (10 - 15 * s + 6 * s * s)


class Joint:
    def __init__(self, q1, duration):
        self.q1, self.T = np.asarray(q1, float), duration

    def start(self, c, t):
        self.t0, self.traj = t, min_jerk(c.q, self.q1, self.T)

    def step(self, c, t):
        q, dq = self.traj.sample(t - self.t0)
        return q, dq, t - self.t0 >= self.T


class Cart:
    """TCP world pose path f(s), s in [0,1] eased over `duration`; online IK seeded by the last command."""

    def __init__(self, fn, duration, name=""):
        self.fn, self.T, self.name = fn, duration, name

    def start(self, c, t):
        self.t0 = t

    def step(self, c, t):
        s = ease((t - self.t0) / self.T)
        q = c.ik(self.fn(s))
        return q, None, t - self.t0 >= self.T


class Grip:
    def __init__(self, target, duration, ff=0.0):
        self.target, self.T, self.ff = target, duration, ff

    def start(self, c, t):
        self.t0, self.g0 = t, c.grip

    def step(self, c, t):
        s = min(1.0, (t - self.t0) / self.T)
        c.grip = self.g0 + (self.target - self.g0) * s
        c.grip_ff = self.ff * s
        return c.q, np.zeros(6), s >= 1.0


class Wait:
    def __init__(self, until):
        self.until = until  # callable(t) -> bool

    def start(self, c, t):
        pass

    def step(self, c, t):
        return c.q, np.zeros(6), self.until(t)


class Ctl:
    def __init__(self, side, script):
        self.side, self.A = side, ARMS[side]
        self.q = pp.HOME.copy()
        self.dq = np.zeros(6)
        self.grip, self.grip_ff = 0.044, 0.0
        self.payload = None          # callable -> (mass, com_world)
        self.script = script(self)
        self.cur = None
        self.done = False
        self.phase = "start"

    def ik(self, M):
        r = self.A["chain"].ik_world(M, self.q)
        if not r.success:
            print("IKWARN", self.side, round(r.position_error * 1000, 2), "mm", flush=True)
        return r.q

    def tick(self, t, dt):
        while not self.done:
            if self.cur is None:
                try:
                    item = next(self.script)
                except StopIteration:
                    self.done = True
                    break
                if isinstance(item, str):
                    self.phase = item
                    PHASES.append((round(t, 3), self.side, item))
                    print("PHASE", round(t, 3), self.side, item, flush=True)
                    if args.stop_after and item == args.stop_after:
                        STOP[0] = True
                    continue
                self.cur = item
                self.cur.start(self, t)
            q, dq, fin = self.cur.step(self, t)
            if dq is None:
                dq = (q - self.q) / dt
            self.q, self.dq = np.asarray(q, float), np.asarray(dq, float)
            if fin:
                self.cur = None
                continue
            break
        return self.q, self.dq


BALL_VIEW = sv.create_rigid_body_view(ps.PATHS["balls"] + "/b_*") if BALLS else None
if BALL_VIEW is not None:
    print("BALLS", BALL_VIEW.count, "x", round(info["ball_mass"] * 1000, 4), "g =", round(info["balls_mass"], 4), "kg", flush=True)


def items():
    """Positions of what is being poured: PBD particles or ball centres."""
    if BALL_VIEW is not None:
        return np.asarray(BALL_VIEW.get_transforms(), np.float32)[:, :3]
    return ps.particles(stage)


STATE = dict(cup_ml=0.0, pitcher_ml=0.0, pour_done=False, pour_started=False, cup_held=False, pitcher_back=False)
PHASES, STOP = [], [False]


def tcp_world(A, q):
    return A["chain"].fk_world(q)


def body_T(path):
    xf = UsdGeom.Xformable(stage.GetPrimAtPath(path))
    m = np.array(xf.ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
    return m


def measured_q(A):
    qa = A["view"].get_dof_positions()[0]
    return np.array([qa[A["idx"][j]] for j in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")])


def obj_in_hand(A, path):
    """Actual object pose in the TCP frame right now (used after the grasp closes)."""
    return pp.inv(tcp_world(A, measured_q(A))) @ body_T(path)


# ---------------------------------------------------------------- right arm: pitcher
def right_script(c):
    A = c.A
    P_table = pp.pitcher_world(PITCHER0)
    G = pp.pitcher_grasp(FS, GRASP_PITCH)
    pre = P_table @ G @ pp.T(np.eye(3), [0, 0, -0.10])
    grasp = P_table @ G
    yield "settle"
    yield Wait(lambda t: t >= 1.2)
    yield "reach_pitcher"
    yield Grip(0.018, 0.6)
    q_pre = A["chain"].ik_world(pre, pp.HOME).q
    yield Joint(q_pre, 2.6)
    yield "approach_handle"
    yield Cart(lambda s: pp.T(pre[:3, :3], pre[:3, 3] + (grasp[:3, 3] - pre[:3, 3]) * s), 1.2)
    yield "close_on_handle"
    yield Grip(-0.003, 0.6, ff=(1.0 if args.arms == "asset" else args.grip_ff))
    yield Wait(lambda t, t0=[None]: (t0.__setitem__(0, t0[0] or t) or t - t0[0] >= 0.3))
    H = obj_in_hand(A, ps.PATHS["pitcher"])          # measured grasp (object in TCP frame)
    Hinv = pp.inv(H)
    c.payload = lambda: payload("pitcher")
    yield "lift_pitcher"
    P0 = body_T(ps.PATHS["pitcher"])
    S_pour = CUP_HOLD + np.array([0.0, -0.030, 0.105 + 0.052])
    P_lift = P0.copy()
    P_lift[2, 3] += 0.08
    yield Cart(lambda s: pp.T(P0[:3, :3], P0[:3, 3] + (P_lift[:3, 3] - P0[:3, 3]) * s) @ Hinv, 1.8)
    yield Wait(lambda t: STATE["cup_held"])
    yield "bring_to_cup"

    S_hi = S_pour + np.array([0.0, -0.06, 0.06])
    P_hi = pp.pitcher_about_spout(S_hi, 0.0)

    def bring(s):
        # 1st half: carry the upright pitcher to a pose beside/above the cup; 2nd half: slide the spout over
        # the rim while tilting to the pre-pour angle (pivot path, keeps the pitcher clear of the tumbler)
        if s < 0.5:
            u = ease(s / 0.5)
            return pp.T(P_lift[:3, :3], P_lift[:3, 3] + (P_hi[:3, 3] - P_lift[:3, 3]) * u) @ Hinv
        u = ease((s - 0.5) / 0.5)
        return pp.pitcher_about_spout(S_hi + (S_pour - S_hi) * u, PRE_TILT * u) @ Hinv
    yield Cart(bring, 4.0)
    yield "pour"
    STATE["pour_started"] = True
    pour = Pour(S_pour, Hinv, PRE_TILT)
    yield pour
    yield "tilt_back"
    phi_end = pour.phi
    yield Cart(lambda s: pp.pitcher_about_spout(S_pour, phi_end + (math.radians(8.0) - phi_end) * s) @ Hinv, 1.3)
    STATE["pour_done"] = True
    yield "return_pitcher"
    P_back_hi = pp.pitcher_world(PITCHER0 + np.array([0, 0, 0.03]))
    P_up = pp.pitcher_about_spout(S_pour, math.radians(8.0))

    def ret(s):
        if s < 0.25:
            u = s / 0.25
            return pp.pitcher_about_spout(S_pour + np.array([0, 0, 0.03]) * u, math.radians(8.0) * (1 - u)) @ Hinv
        u = (s - 0.25) / 0.75
        Pc = pp.pitcher_about_spout(S_pour + np.array([0, 0, 0.03]), 0.0)
        return pp.T(Pc[:3, :3], Pc[:3, 3] + (P_back_hi[:3, 3] - Pc[:3, 3]) * u) @ Hinv
    yield Cart(ret, 2.6)
    P_down = pp.pitcher_world(PITCHER0 + np.array([0, 0, 0.002]))
    yield Cart(lambda s: pp.T(P_down[:3, :3], P_back_hi[:3, 3] + (P_down[:3, 3] - P_back_hi[:3, 3]) * s) @ Hinv, 0.9)
    yield "release_pitcher"
    c.payload = None
    yield Grip(0.018, 0.5)
    STATE["pitcher_back"] = True
    Mr = tcp_world(A, c.q)
    yield Cart(lambda s: Mr @ pp.T(np.eye(3), [0, 0, -0.10 * s]), 1.0)
    yield "home"
    yield Joint(pp.HOME, 2.0)
    yield "rest"


class Pour:
    """Online pour: tilt about the spout lip at a steady rate until the cup holds target_ml (or max tilt)."""

    def __init__(self, S, Hinv, phi0):
        self.S, self.Hinv, self.phi = S, Hinv, phi0
        self.w = 0.0

    def start(self, c, t):
        self.t0, self.tl = t, t
        self.t_max = None

    def step(self, c, t):
        dt = t - self.tl
        self.tl = t
        rate = math.radians(args.tilt_rate)
        self.w = min(rate, self.w + rate / 0.6 * dt)
        self.phi = min(math.radians(args.max_tilt), self.phi + self.w * dt)
        q = c.ik(pp.pitcher_about_spout(self.S, self.phi) @ self.Hinv)
        at_max = self.phi >= math.radians(args.max_tilt) - 1e-6
        if at_max and self.t_max is None:
            self.t_max = t
        if at_max and args.shake_deg > 0:
            ramp = min(1.0, (t - self.t_max) / 0.5)
            phi_s = self.phi + ramp * math.radians(args.shake_deg) * math.sin(2 * math.pi * args.shake_hz * (t - self.t_max))
            q = c.ik(pp.pitcher_about_spout(self.S, phi_s) @ self.Hinv)
        fin = STATE["cup_ml"] >= args.target_ml or (at_max and t - self.t0 > 2.5 and t - self.t_max >= args.dwell)
        return q, None, fin


# ---------------------------------------------------------------- left arm: tumbler
def left_script(c):
    A = c.A
    C_table = pp.T(np.eye(3), CUP0)
    G = pp.cup_grasp(FS, GRASP_PITCH)
    pre = C_table @ G @ pp.T(np.eye(3), [0, 0, -0.10])
    grasp = C_table @ G
    yield "settle"
    yield Wait(lambda t: t >= 0.8)
    yield "reach_cup"
    yield Grip(0.050, 0.6)
    yield Joint(A["chain"].ik_world(pre, pp.HOME).q, 2.6)
    yield "approach_cup"
    yield Cart(lambda s: pp.T(pre[:3, :3], pre[:3, 3] + (grasp[:3, 3] - pre[:3, 3]) * s), 1.2)
    yield "close_on_cup"
    if args.arms == "asset":
        yield Grip(-0.003, 0.6, ff=1.0)                # Anvil "closed with squeeze" command + blocked feed-forward
    else:
        yield Grip(0.030, 0.6, ff=args.grip_ff * 0.6)   # ~7 mm past contact on the 75 mm tumbler -> ~15 N PD + ff
    yield Wait(lambda t, t0=[None]: (t0.__setitem__(0, t0[0] or t) or t - t0[0] >= 0.3))
    H = obj_in_hand(A, ps.PATHS["cup"])
    Hinv = pp.inv(H)
    c.payload = lambda: payload("cup")
    yield "lift_cup"
    C0 = body_T(ps.PATHS["cup"])
    C_up = C0.copy()
    C_up[2, 3] += 0.04
    C_hold = pp.T(C0[:3, :3], CUP_HOLD)

    def lift(s):
        if s < 0.3:
            return pp.T(C0[:3, :3], C0[:3, 3] + (C_up[:3, 3] - C0[:3, 3]) * ease(s / 0.3)) @ Hinv
        u = ease((s - 0.3) / 0.7)
        return pp.T(C0[:3, :3], C_up[:3, 3] + (C_hold[:3, 3] - C_up[:3, 3]) * u) @ Hinv
    yield Cart(lift, 3.0)
    STATE["cup_held"] = True
    yield "hold_cup"
    yield Wait(lambda t: STATE["pour_done"])
    yield Wait(lambda t, t0=[None]: (t0.__setitem__(0, t0[0] or t) or t - t0[0] >= 0.8))
    yield "set_cup_down"
    C_place = pp.T(C0[:3, :3], np.array([CUP0[0] + 0.0, 0.13, pp.TABLE_Z + 0.002]))
    C_place_hi = C_place.copy()
    C_place_hi[2, 3] += 0.03

    def down(s):
        if s < 0.7:
            u = ease(s / 0.7)
            return pp.T(C0[:3, :3], CUP_HOLD + (C_place_hi[:3, 3] - CUP_HOLD) * u) @ Hinv
        u = ease((s - 0.7) / 0.3)
        return pp.T(C0[:3, :3], C_place_hi[:3, 3] + (C_place[:3, 3] - C_place_hi[:3, 3]) * u) @ Hinv
    yield Cart(down, 2.8)
    yield "release_cup"
    c.payload = None
    yield Grip(0.050, 0.5)
    Mr = tcp_world(A, c.q)
    yield Cart(lambda s: Mr @ pp.T(np.eye(3), [0, 0, -0.10 * s]), 1.0)
    yield "home"
    yield Joint(pp.HOME, 2.0)
    yield "rest"


def payload(which):
    """Mass and world COM of a held vessel incl. the water currently inside it (from the particle state)."""
    Tb = body_T(ps.PATHS[which])
    m_g = info[which]["mass"]
    com = (Tb @ np.r_[info[which]["com"], 1.0])[:3]
    if PARTS is None:
        return m_g, com
    spec = geom.cup_spec() if which == "cup" else geom.pitcher_spec()[0]
    R = Tb[:3, :3]
    L = (PARTS - Tb[:3, 3]) @ R
    r = np.hypot(L[:, 0], L[:, 1])
    inside = (L[:, 2] > spec.base - 0.003) & (L[:, 2] < spec.height + 0.01) & (r < spec.r_in(np.clip(L[:, 2], 0, spec.height)) + 0.002)
    n = int(inside.sum())
    if n == 0:
        return m_g, com
    m_w = n * M_PART
    com_w = PARTS[inside].mean(0)
    return m_g + m_w, (m_g * com + m_w * com_w) / (m_g + m_w)


PARTS = None
CTL = dict(left=Ctl("left", left_script), right=Ctl("right", right_script))


def apply(side, q_cmd, dq_cmd, ctl):
    A = ARMS[side]
    av = A["view"]
    n = len(A["dof"])
    tgt = np.zeros((1, n), np.float32)
    vel = np.zeros((1, n), np.float32)
    for k, j in enumerate(("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")):
        tgt[0, A["idx"][j]] = q_cmd[k]
        vel[0, A["idx"][j]] = dq_cmd[k]
    for f in ("finger_joint1", "finger_joint2"):
        if f in A["idx"]:
            tgt[0, A["idx"][f]] = ctl.grip
    ii = np.array([0], dtype=np.int32)
    av.set_dof_position_targets(tgt, ii)
    av.set_dof_velocity_targets(vel, ii)
    # feed-forward: arm gravity (PhysX) + held payload gravity (J^T at the payload COM) + gripper squeeze
    g = np.array(av.get_gravity_compensation_forces(), np.float32).reshape(-1)
    ff = g[-n:].reshape(1, n).copy()
    qm = measured_q(A)
    if ctl.payload is not None:
        m, com = ctl.payload()
        Mt = tcp_world(A, qm)
        J = A["chain"].chain.jacobian(qm)             # 6x6 at TCP, base frame (= world axes)
        r = com - Mt[:3, 3]
        rx = np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])
        Jv = J[:3] - rx @ J[3:]
        tau = Jv.T @ np.array([0.0, 0.0, m * 9.81])
        for k, j in enumerate(("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")):
            ff[0, A["idx"][j]] += tau[k]
    if args.arms == "proxy":
        for f in ("finger_joint1", "finger_joint2"):
            ff[0, A["idx"][f]] = -ctl.grip_ff
    else:
        # Anvil gripper (yam-model validate_isaac.apply_ff): -45.7 N on finger_joint1 while the gripper is
        # commanded closed and blocked more than 3 mm short of its target
        i1 = A["idx"]["finger_joint1"]
        qf = float(A["view"].get_dof_positions()[0][i1])
        if ctl.grip_ff > 0 and qf - ctl.grip > 0.003:
            ff[0, i1] -= ANVIL_GRIP_FF
    av.set_dof_actuation_forces(ff, ii)


# ------------------------------------------------------------------------------------------ main loop
sub = args.hz // args.fps
ctrl_every = args.hz // args.ctrl_hz
t, step, frame = DT, 1, 0
wall0 = time.time()
ml_pp = 1.0 if BALLS else ub.fluid_spacing() ** 3 * 1e6      # unit per item: mL per particle, or 1 ball
curve = []
has_water = (not args.no_water) or BALLS is not None
cmd = {s: (pp.HOME.copy(), np.zeros(6)) for s in CTL}
prev = {s: (pp.HOME.copy(), np.zeros(6)) for s in CTL}
link_names = {s: ARMS[s]["links"] for s in ARMS}
track_err = {s: [] for s in ARMS}
while t < args.max_t and not STOP[0]:
    if step % ctrl_every == 0 or step == 1:
        if has_water:
            PARTS = items()
        for s, c in CTL.items():
            prev[s] = cmd[s]
            cmd[s] = c.tick(t, ctrl_every * DT)
    for s, c in CTL.items():
        apply(s, cmd[s][0], cmd[s][1], c)
    sim.simulate(DT, t)
    sim.fetch_results()
    t += DT
    step += 1
    if step % sub == 0:
        P = items() if has_water else np.zeros((0, 3), np.float32)
        cpos, cq = ps.world_pose(stage, ps.PATHS["cup"])
        ppos, pq = ps.world_pose(stage, ps.PATHS["pitcher"])
        if has_water:
            STATE["cup_ml"] = ps.count_in_vessel(P, cpos, cq, geom.cup_spec()) * ml_pp
            STATE["pitcher_ml"] = ps.count_in_vessel(P, ppos, pq, geom.pitcher_spec()[0]) * ml_pp
            iv, ifc = ps.iso_mesh(stage) if not BALLS else (np.zeros((0, 3), np.float32), np.zeros((0, 3), np.int32))
        else:
            iv, ifc = np.zeros((0, 3), np.float32), np.zeros((0, 3), np.int32)
        rec = dict(t=t, P=P.astype(np.float32), iso_v=iv, iso_f=ifc, pitcher_pos=np.array(ppos), pitcher_quat=np.array(pq),
                   cup_pos=np.array(cpos), cup_quat=np.array(cq))
        for s, A in ARMS.items():
            lt = np.array(A["view"].get_link_transforms())[0]       # (links, 7) pos + quat xyzw
            rec[f"{s}_links"] = lt.astype(np.float32)
            rec[f"{s}_q"] = np.array(A["view"].get_dof_positions())[0].astype(np.float32)
            qm = measured_q(A)
            e = np.linalg.norm(tcp_world(A, qm)[:3, 3] - tcp_world(A, cmd[s][0])[:3, 3])
            track_err[s].append(float(e))
        np.savez_compressed(os.path.join(args.out, "frames", f"f_{frame:05d}.npz"), **rec)
        spill = int((P[:, 2] < pp.TABLE_Z + (0.0045 if BALLS else 0.006)).sum()) if has_water else 0
        curve.append(dict(f=frame, t=round(t, 4), right=CTL["right"].phase, left=CTL["left"].phase,
                          cup_ml=round(STATE["cup_ml"], 1), pitcher_ml=round(STATE["pitcher_ml"], 1),
                          spill_ml=round(spill * ml_pp, 1), err_r_mm=round(track_err["right"][-1] * 1000, 2),
                          err_l_mm=round(track_err["left"][-1] * 1000, 2), pitcher_z=round(ppos[2], 4), cup_z=round(cpos[2], 4)))
        if frame % 30 == 0:
            print("FRAME", json.dumps(curve[-1]), "wall", round(time.time() - wall0, 1), flush=True)
        frame += 1
    if all(c.done for c in CTL.values()):
        break

man = dict(kind="bimanual_pour", material=("balls" if BALLS else args.liquid), unit=("balls" if BALLS else "mL"),
           balls=BALLS, ball_radius=(0.5 * args.ball_d if BALLS else None), fps=args.fps, hz=args.hz, n_frames=frame, info=info, args=vars(args), water=ub.WATER,
           phases=PHASES, curve=curve, links=link_names, arms=args.arms,
           link_rel={s: ARMS[s]["link_rel"] for s in ARMS}, arm_roots={s: ARMS[s]["root"] for s in ARMS},
           dof={s: ARMS[s]["dof"] for s in ARMS}, link_paths={s: ARMS[s]["link_paths"] for s in ARMS},
           gains=dict(kp=KP.tolist(), kd=KD.tolist()), wall_s=time.time() - wall0)
with open(os.path.join(args.out, "manifest.json"), "w") as f:
    json.dump(man, f, indent=1, default=float)
print("DONE frames", frame, "wall", round(time.time() - wall0, 1), "cup_ml", round(STATE["cup_ml"], 1), flush=True)
app.close()
