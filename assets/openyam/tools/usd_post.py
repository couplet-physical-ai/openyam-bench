#!/usr/bin/env python3
"""Step 2 of the USD build: turn the Isaac URDF-importer output into the contract assets.

  source ~/isaaclab3/env.sh && python assets/openyam/tools/usd_post.py --imported /tmp/openyam_import

Writes assets/openyam/usd/:
  openyam_arm.usdc / .usda          single arm, root </openyam_arm>, joints joint1..6, finger_joint1/2
  openyam_follower_l.usdc, _r.usdc  prefixed arms (follower_l_joint1 ...), roots </left_arm>, </right_arm>
  openyam_bimanual.usda             root </openyam_bimanual>: left_arm, right_arm, bracket (+ cam_top)

Needs only pxr with the PhysxSchema plugin (Isaac Sim's python). No Kit app is started.
CONTRACT: no limits in the model - joints carry no position limits, drives no maxForce, no
max joint velocity. Vendor ranges stay in specs/openyam.yaml (reference only).
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np
import yaml

# Isaac Sim 6.x pip: Kit must start before any pxr import (else two USD builds clash) and the PhysX
# USD schemas register only once Kit is up. Plain usd-core works too (PhysX attributes then skipped).
try:
    from isaacsim import SimulationApp

    _APP = SimulationApp({"headless": True})
except ImportError:
    _APP = None
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt  # noqa: E402

try:
    from pxr import PhysxSchema
except ImportError:
    PhysxSchema = None

HERE = Path(__file__).resolve().parent
ASSET = HERE.parent
REPO = ASSET.parent.parent
SPEC = yaml.safe_load((REPO / "specs/openyam.yaml").read_text())

DEG = math.pi / 180.0
ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]

# visual look (UsdPreviewSurface): black anodized aluminium + matte printed shells, bead-blasted rails
LOOKS = {
    "arm_black": dict(diffuse=(0.022, 0.022, 0.024), metallic=0.35, roughness=0.42),
    "gripper_body": dict(diffuse=(0.020, 0.020, 0.022), metallic=0.4, roughness=0.38),
    "printed_black": dict(diffuse=(0.028, 0.028, 0.028), metallic=0.0, roughness=0.82),
    "aluminium_bead_blasted": dict(diffuse=(0.62, 0.63, 0.65), metallic=1.0, roughness=0.36),
    "camera_silver": dict(diffuse=(0.70, 0.71, 0.73), metallic=1.0, roughness=0.30),
    "lens_black": dict(diffuse=(0.005, 0.005, 0.006), metallic=0.0, roughness=0.08),
}


def log(*a):
    print("[usd_post]", *a, flush=True)


# ---- faithful convex cooking (L12 world change, jane-hegemon jh-l12-cookfix; why and the read-backs: tools/cook_split.py)
# Every convex-hull collider is authored x100 about its points' centroid with a 1/100 scale op; a dense hull that still
# cooks short of its authored volume at x100 (PhysX keeps <= 64 polygons per hull) is first split by planes into convex
# pieces that tile it exactly, the depth per hull read from build/cook_split.json (tools/cook_split_probe.py writes it
# from PhysX read-backs). Mass properties are authored per link (MassAPI) and contact / rest offsets act in world
# units, so neither moves. Geometry only: no limit, clamp or tuning.
sys.path.insert(0, str(HERE))
from cook_split import COOK_SCALE, hull_triangles, split_depth, x100  # noqa: E402

COOK_SPLIT = ASSET / "build/cook_split.json"


def _hull_key(name: str) -> str:
    """Hull key without the arm prefix: follower_l_link3_c4 -> link3_c4 (left / right / single arm share the meshes)."""
    for pre in ("follower_l_", "follower_r_"):
        if name.startswith(pre):
            return name[len(pre):]
    return name


def split_dense_hulls(st: Usd.Stage, root_path: str) -> list[tuple[str, int]]:
    """Every convex-hull collider listed in build/cook_split.json "depth" becomes its 2**depth pieces (split_depth):
    the prim keeps piece 0 (same name, same attributes), siblings <name>_s1.. are copies of its spec holding the other
    pieces. Run BEFORE the collision tuning and faithful_cooking."""
    import json

    table = json.loads(COOK_SPLIT.read_text()) if COOK_SPLIT.exists() else {}
    depth = table.get("depth", {})
    from cook_check import table_status  # noqa: PLC0415
    done = []
    lay = st.GetEditTarget().GetLayer()
    for p in list(Usd.PrimRange(st.GetPrimAtPath(root_path))):
        if not (p.IsA(UsdGeom.Mesh) and p.HasAPI(UsdPhysics.CollisionAPI)):
            continue
        why = table_status(_hull_key(p.GetName()), table, ASSET)
        if why:   # never silent: x100 only, split depth unverified; tools/cook_check.py fails it if it may cook short
            log(f"WARNING {p.GetName()}: {why}; split depth 0 assumed, re-run tools/cook_split_probe.py (Isaac); "
                "tools/cook_check.py judges it with its predictor until then")
        d = int(depth.get(_hull_key(p.GetName()), 0))
        if d <= 0:
            continue
        appx = p.GetAttribute("physics:approximation")
        assert appx and appx.Get() == "convexHull", p.GetPath()
        pieces = split_depth(np.array(UsdGeom.Mesh(p).GetPointsAttr().Get(), dtype=np.float64), d)
        for k, Q in enumerate(pieces):
            if k == 0:
                q = p
            else:
                dst = p.GetPath().GetParentPath().AppendChild(f"{p.GetName()}_s{k}")
                assert Sdf.CopySpec(lay, p.GetPath(), lay, dst), dst
                q = st.GetPrimAtPath(dst)
            V, tris = hull_triangles(Q)
            m = UsdGeom.Mesh(q)
            m.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(V.astype(np.float32)))
            m.GetFaceVertexCountsAttr().Set(Vt.IntArray([3] * (len(tris) // 3)))
            m.GetFaceVertexIndicesAttr().Set(Vt.IntArray(tris))
            m.CreateExtentAttr().Set([Gf.Vec3f(*[float(v) for v in V.min(axis=0)]), Gf.Vec3f(*[float(v) for v in V.max(axis=0)])])
            for nm in ("normals", "primvars:normals", "primvars:st"):
                if q.GetAttribute(nm) and q.GetAttribute(nm).HasAuthoredValue():
                    q.RemoveProperty(nm)
            q.SetCustomDataByKey("openyam:split", f"piece {k} of {len(pieces)} of {p.GetName()}: the authored hull cut by planes "
                                                  "(PhysX cooks <= 64 polygons per hull; build/cook_split.json)")
        done.append((str(p.GetPath()), len(pieces)))
    return done


def faithful_cooking(st: Usd.Stage, root_path: str) -> list[str]:
    """Every convex-hull collider mesh under root_path: points (p - c) * COOK_SCALE about their centroid c, plus the
    ops translate(c) . scale(1 / COOK_SCALE) appended after the prim's own ops (same authored shape at the same place),
    extent updated, customData openyam:cook recorded."""
    done = []
    for p in Usd.PrimRange(st.GetPrimAtPath(root_path)):
        if not (p.IsA(UsdGeom.Mesh) and p.HasAPI(UsdPhysics.CollisionAPI)):
            continue
        appx = p.GetAttribute("physics:approximation")
        if not appx or appx.Get() != "convexHull":
            raise SystemExit(f"faithful_cooking: {p.GetPath()} is not a convexHull collider ({appx.Get() if appx else None})")
        xf = UsdGeom.Xformable(p)
        if any(op.GetOpName().endswith((":cookCentroid", ":cookScale")) for op in xf.GetOrderedXformOps()):
            raise SystemExit(f"faithful_cooking: {p.GetPath()} is already authored x{COOK_SCALE:g}")
        m = UsdGeom.Mesh(p)
        c, q = x100(np.array(m.GetPointsAttr().Get(), dtype=np.float64))
        m.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(q))
        m.CreateExtentAttr().Set([Gf.Vec3f(*[float(v) for v in q.min(axis=0)]), Gf.Vec3f(*[float(v) for v in q.max(axis=0)])])
        xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, "cookCentroid").Set(Gf.Vec3d(*[float(v) for v in c]))
        xf.AddScaleOp(UsdGeom.XformOp.PrecisionDouble, "cookScale").Set(Gf.Vec3d(*([1.0 / COOK_SCALE] * 3)))
        p.SetCustomDataByKey("openyam:cook", f"points x{COOK_SCALE:g} about their centroid + scale op 1/{COOK_SCALE:g}: PhysX "
                                             "cooks the hull at 100x size, so its absolute ~0.7 mm plane tolerance does not "
                                             "shrink the piece (faithful convex cooking, L12)")
        done.append(str(p.GetPath()))
    return done


def flatten_import(top: Path) -> Sdf.Layer:
    st = Usd.Stage.Open(str(top))
    root = st.GetDefaultPrim()
    root.GetVariantSets().GetVariantSet("Physics").SetVariantSelection("physx")
    for prim in st.Traverse():
        if prim.IsInstanceable():
            prim.SetInstanceable(False)
    # second pass: newly exposed prims
    for prim in st.Traverse():
        if prim.IsInstanceable():
            prim.SetInstanceable(False)
    return st.Flatten()


def rename_root(layer: Sdf.Layer, old: str, new: str) -> Sdf.Layer:
    out = Sdf.Layer.CreateAnonymous(".usda")
    Sdf.CopySpec(layer, Sdf.Path(f"/{old}"), out, Sdf.Path(f"/{new}"))
    out.defaultPrim = new
    return out


def set_stage_meta(st: Usd.Stage, root: str):
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(st, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(st, 1.0)
    st.SetDefaultPrim(st.GetPrimAtPath(f"/{root}"))


def find(st, root, name):
    for p in Usd.PrimRange(st.GetPrimAtPath(f"/{root}")):
        if p.GetName() == name:
            return p
    return None


def post_arm(layer: Sdf.Layer, root: str, prefix: str) -> Usd.Stage:
    st = Usd.Stage.Open(layer)
    set_stage_meta(st, root)
    rp = st.GetPrimAtPath(f"/{root}")
    Usd.ModelAPI(rp).SetKind("component")
    phys = st.GetPrimAtPath(f"/{root}/Physics")
    J = {p.GetName(): p for p in phys.GetChildren()}

    # ---- joints: no limits, Anvil drives, armature
    tele = SPEC["drives"]["anvil_teleop"]
    for i, jn in enumerate(ARM_JOINTS):
        j = J[prefix + jn]
        for a in ("physics:lowerLimit", "physics:upperLimit"):
            if j.GetAttribute(a):
                j.RemoveProperty(a)
        d = UsdPhysics.DriveAPI.Apply(j, "angular")
        d.CreateTypeAttr("force")
        for a in ("drive:angular:physics:stiffness", "drive:angular:physics:damping"):
            if j.GetAttribute(a):
                j.RemoveProperty(a)  # gains are authored only inside the `control` variants (LIVRPS)
        if d.GetMaxForceAttr():
            j.RemoveProperty("drive:angular:physics:maxForce")
        if PhysxSchema:
            pj = PhysxSchema.PhysxJointAPI.Apply(j)
            pj.CreateArmatureAttr(SPEC["joints"][jn]["armature"]["value"])
            if j.GetAttribute("physxJoint:maxJointVelocity"):
                j.RemoveProperty("physxJoint:maxJointVelocity")
        # PhysX joint friction (PhysxJointAxisAPI, Isaac 6.1+): Coulomb effort in N*m, viscous per deg/s
        # (probed in Isaac 6.2: a 0.05 coefficient stops a 0.01 kg*m^2 body within one 1/240 s step).
        js = SPEC["joints"][jn]
        j.AddAppliedSchema("PhysxJointAxisAPI:angular")
        for nm, val in (("staticFrictionEffort", js["friction"]["value"]), ("dynamicFrictionEffort", js["friction"]["value"] * 0.85),
                        ("viscousFrictionCoefficient", js["damping"]["value"] * DEG)):
            j.CreateAttribute(f"physxJointAxis:angular:{nm}", Sdf.ValueTypeNames.Float).Set(float(val))
        # Newton-side damping/friction from the URDF stay (newton:*).
    g = SPEC["drives"]["gripper"]
    f1, f2 = J[prefix + "finger_joint1"], J[prefix + "finger_joint2"]
    for j in (f1, f2):
        # importer wrote lowerLimit = upperLimit = 0 for limit-less prismatic joints (= locked): make them free
        for a in ("physics:lowerLimit", "physics:upperLimit"):
            if j.GetAttribute(a):
                j.RemoveProperty(a)
        j.CreateAttribute("physics:lowerLimit", Sdf.ValueTypeNames.Float).Set(float("-inf"))
        j.CreateAttribute("physics:upperLimit", Sdf.ValueTypeNames.Float).Set(float("inf"))
        if PhysxSchema and j.GetAttribute("physxJoint:maxJointVelocity"):
            j.RemoveProperty("physxJoint:maxJointVelocity")
    d = UsdPhysics.DriveAPI.Apply(f1, "linear")
    d.CreateTypeAttr("force")
    for a_ in ("drive:linear:physics:stiffness", "drive:linear:physics:damping", "drive:linear:physics:targetPosition"):
        if f1.GetAttribute(a_):
            f1.RemoveProperty(a_)  # gains in `control`, target in `pose` variants
    if PhysxSchema:
        for j in (f1, f2):  # DM4310 rotor reflected through the rack pinion, split over the mimic pair
            PhysxSchema.PhysxJointAPI.Apply(j).CreateArmatureAttr(SPEC["joints"]["finger_joint1"]["armature"]["value"])
    if f1.GetAttribute("drive:linear:physics:maxForce"):
        f1.RemoveProperty("drive:linear:physics:maxForce")
    # finger_joint2 follows finger_joint1 through the importer's NewtonMimicAPI (rack-and-pinion coupling);
    # it carries no drive of its own. mimic_mode "independent" gives it a drive instead (clients then
    # command both fingers).
    mimic_mode = SPEC["drives"].get("gripper_mimic_mode", "newton_mimic")
    for prop in list(f2.GetPropertyNames()):
        if prop.startswith("drive:linear"):
            f2.RemoveProperty(prop)
    if f2.HasAPI(UsdPhysics.DriveAPI, "linear"):
        f2.RemoveAPI(UsdPhysics.DriveAPI, "linear")
    if mimic_mode == "independent":
        d2 = UsdPhysics.DriveAPI.Apply(f2, "linear")
        d2.CreateTypeAttr("force")
        d2.CreateStiffnessAttr(g["stiffness"])
        d2.CreateDampingAttr(g["damping"])
        d2.CreateTargetPositionAttr(SPEC["poses"]["anvil_home_b"]["value"][6])
    f2.SetCustomDataByKey("openyam:mimic", mimic_mode)

    # ---- articulation root solver settings, self-collision off
    link0 = find(st, root, prefix + "link0")
    if PhysxSchema:
        pa = PhysxSchema.PhysxArticulationAPI.Apply(link0)
        pa.CreateSolverPositionIterationCountAttr(32)
        pa.CreateSolverVelocityIterationCountAttr(1)
        pa.CreateEnabledSelfCollisionsAttr(False)

    # ---- pose variants: link xforms + joint state + drive targets (PhysX starts from the authored link poses)
    add_pose_variants(st, rp, prefix, J)

    # ---- collision tuning + physics materials (inside the arm subtree: self-contained for references)
    mats = st.DefinePrim(f"/{root}/PhysicsMaterials", "Scope")
    pad = UsdShade.Material.Define(st, f"/{root}/PhysicsMaterials/finger_pad")
    padp = UsdPhysics.MaterialAPI.Apply(pad.GetPrim())
    pf = SPEC["gripper"]["pad_friction"]["value"]
    padp.CreateStaticFrictionAttr(pf["static"])
    padp.CreateDynamicFrictionAttr(pf["dynamic"])
    padp.CreateRestitutionAttr(pf["restitution"])
    metal = UsdShade.Material.Define(st, f"/{root}/PhysicsMaterials/anodized_aluminium")
    mp = UsdPhysics.MaterialAPI.Apply(metal.GetPrim())
    mp.CreateStaticFrictionAttr(0.4)
    mp.CreateDynamicFrictionAttr(0.3)
    mp.CreateRestitutionAttr(0.05)
    if PhysxSchema:
        for m_ in (pad, metal):
            pm = PhysxSchema.PhysxMaterialAPI.Apply(m_.GetPrim())
            pm.CreateFrictionCombineModeAttr("max" if m_ is pad else "average")
    splits = split_dense_hulls(st, f"/{root}")
    log(root, "split", len(splits), "dense hulls into", sum(n for _, n in splits), "pieces")
    n_col = 0
    for p in Usd.PrimRange(rp):
        if p.HasAPI(UsdPhysics.CollisionAPI):
            n_col += 1
            is_pad = "_finger_c" in p.GetName()
            UsdShade.MaterialBindingAPI.Apply(p).Bind(pad if is_pad else metal, UsdShade.Tokens.weakerThanDescendants, "physics")
            if PhysxSchema:
                pc = PhysxSchema.PhysxCollisionAPI.Apply(p)
                pc.CreateContactOffsetAttr(0.002 if is_pad else 0.004)
                pc.CreateRestOffsetAttr(0.0)
                if is_pad:
                    pc.CreateTorsionalPatchRadiusAttr(0.008)
                    pc.CreateMinTorsionalPatchRadiusAttr(0.004)
    # fingers never collide with each other (they interleave when closed; pads meet at q = 0)
    lf, rf = find(st, root, prefix + "left_finger"), find(st, root, prefix + "right_finger")
    UsdPhysics.FilteredPairsAPI.Apply(lf).CreateFilteredPairsRel().SetTargets([rf.GetPath()])
    cooked = faithful_cooking(st, f"/{root}")
    assert len(cooked) == n_col, (len(cooked), n_col)
    log(root, "faithful cooking x%g:" % COOK_SCALE, len(cooked), "convex hulls")

    # ---- visual looks
    for p in Usd.PrimRange(rp):
        if p.IsA(UsdShade.Material) and p.GetName() in LOOKS:
            L = LOOKS[p.GetName()]
            m = UsdShade.Material(p)
            for nm, val in (("diffuseColor", Gf.Vec3f(*L["diffuse"])), ("metallic", L["metallic"]), ("roughness", L["roughness"])):
                a = p.GetAttribute(f"inputs:{nm}")
                if a:
                    a.Set(val)

    # ---- wrist camera: USD camera (looks -Z, +Y up) at the optical frame (ROS: +Z fwd, +Y down)
    hand = find(st, root, prefix + "hand")
    opt = find(st, root, prefix + "cam_wrist_optical")
    cam = UsdGeom.Camera.Define(st, hand.GetPath().AppendChild("cam_wrist"))
    xf_opt = UsdGeom.Xformable(opt).GetLocalTransformation()
    flip = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), 180.0))
    M = flip * xf_opt
    cx = UsdGeom.Xformable(cam)
    cx.ClearXformOpOrder()
    cx.AddTransformOp().Set(M)
    lens = SPEC["camera_module"]["lenses"]["value"]["standard"]
    ha = 20.955  # mm (Isaac default 35 mm-equivalent sensor width); fx from the hFOV
    focal = (ha / 2) / math.tan(math.radians(lens["hfov"]) / 2)
    cam.CreateHorizontalApertureAttr(ha)
    cam.CreateVerticalApertureAttr(ha * 9 / 16)
    cam.CreateFocalLengthAttr(focal)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 20.0))
    cam.GetPrim().SetCustomDataByKey("openyam:lens", "standard rectilinear (82 deg hFOV); fisheye/pseudo-fisheye in specs/openyam.yaml")
    cam.GetPrim().SetCustomDataByKey("openyam:resolution", "1280x720 @ 60 FPS (Anvil recommended)")

    # ---- control variants (gravity is real on every link unless the variant name says otherwise):
    #   anvil_teleop (default)  Anvil MIT gains, gravity ON; the controller/server adds the gravity feed-forward
    #                           torque each tick (PhysX articulation get_gravity_compensation_forces), like Anvil's stack
    #   anvil_teleop_nograv     Anvil gains, gravity OFF on the arm links (opt-in; not 1:1 with a heavy payload)
    #   sim_hold                stiff PD, gravity ON, no feed-forward needed
    vset = rp.GetVariantSets().AddVariantSet("control")
    links_grav = [p for p in Usd.PrimRange(link0) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    for p in links_grav:  # schema applied in the base layer; only the value varies per variant
        if PhysxSchema:
            PhysxSchema.PhysxRigidBodyAPI.Apply(p)
        else:
            p.AddAppliedSchema("PhysxRigidBodyAPI")
    for var in ("anvil_teleop", "anvil_teleop_nograv", "sim_hold"):
        vset.AddVariant(var)
        vset.SetVariantSelection(var)
        with vset.GetVariantEditContext():
            gains = SPEC["drives"]["anvil_teleop" if var.startswith("anvil_teleop") else var]
            rp.SetCustomDataByKey("openyam:gravity_feedforward", "required (controller adds gravity compensation torque per tick)" if var == "anvil_teleop" else "not used")
            if not var.startswith("anvil_teleop"):
                rp.SetCustomDataByKey("openyam:gripper_feedforward_N", 0.0)
            for i, jn in enumerate(ARM_JOINTS):
                j = st.GetPrimAtPath(J[prefix + jn].GetPath())
                j.CreateAttribute("drive:angular:physics:stiffness", Sdf.ValueTypeNames.Float).Set(gains["kp"][i] * DEG)
                j.CreateAttribute("drive:angular:physics:damping", Sdf.ValueTypeNames.Float).Set(gains["kd"][i] * DEG)
            gg = SPEC["drives"]["gripper_anvil" if var.startswith("anvil_teleop") else "gripper"]
            f1v = st.GetPrimAtPath(f1.GetPath())
            f1v.CreateAttribute("drive:linear:physics:stiffness", Sdf.ValueTypeNames.Float).Set(gg["stiffness"])
            f1v.CreateAttribute("drive:linear:physics:damping", Sdf.ValueTypeNames.Float).Set(gg["damping"])
            if var.startswith("anvil_teleop"):
                rp.SetCustomDataByKey("openyam:gripper_feedforward_N", gg["feedforward_close"])
            for p in links_grav:
                st.GetPrimAtPath(p.GetPath()).CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(var == "anvil_teleop_nograv")
    vset.SetVariantSelection(SPEC["drives"].get("default_variant", "anvil_teleop"))
    rp.SetCustomDataByKey("openyam:source", "assets/openyam/tools (build_openyam.py -> Isaac 6.2 URDF importer -> usd_post.py)")
    rp.SetCustomDataByKey("openyam:no_limits", "joints unlimited, drives uncapped (CONTRACT)")
    log(root, "collisions", n_col)
    return st


POSES = {"zero": [0.0] * 7, "anvil_home_b": None}


def _axis_vec(tok):
    return {"X": Gf.Vec3d(1, 0, 0), "Y": Gf.Vec3d(0, 1, 0), "Z": Gf.Vec3d(0, 0, 1)}[str(tok)]


def add_pose_variants(st, rp, prefix, J):
    """variantSet `pose` = {zero, anvil_home_b (default)}: every moving link's local xform, the joint state and the
    drive target. Base-layer opinions on those attributes are removed so that the variant (V) is not overridden by
    local (L) opinions."""
    POSES["anvil_home_b"] = SPEC["poses"]["anvil_home_b"]["value"]
    names = ARM_JOINTS + ["finger_joint1", "finger_joint2"]
    info = []
    for jn in names:
        j = J[prefix + jn]
        child = st.GetPrimAtPath(j.GetRelationship("physics:body1").GetTargets()[0])
        rot1 = Gf.Rotation(Gf.Quatd(j.GetAttribute("physics:localRot1").Get()))
        axis_child = rot1.TransformDir(_axis_vec(j.GetAttribute("physics:axis").Get()))
        pos1 = Gf.Vec3d(j.GetAttribute("physics:localPos1").Get())
        L0 = UsdGeom.Xformable(child).GetLocalTransformation()
        ops = {}
        for nm in ("xformOp:translate", "xformOp:orient"):
            at = child.GetAttribute(nm)
            ops[nm] = at.GetTypeName()
            child.RemoveProperty(nm)
        kind = "angular" if j.IsA(UsdPhysics.RevoluteJoint) else "linear"
        for a_ in (f"state:{kind}:physics:position", f"state:{kind}:physics:velocity", f"drive:{kind}:physics:targetPosition"):
            if j.GetAttribute(a_):
                j.RemoveProperty(a_)
        info.append((jn, j, child, axis_child, pos1, L0, ops, kind))
    vset = rp.GetVariantSets().AddVariantSet("pose")
    for var, q in POSES.items():
        vset.AddVariant(var)
        vset.SetVariantSelection(var)
        with vset.GetVariantEditContext():
            for jn, j, child, axis_child, pos1, L0, ops, kind in info:
                qi = q[6] if jn.startswith("finger") else q[ARM_JOINTS.index(jn)]
                if kind == "angular":
                    # rotate the child about the joint anchor (pos1, child frame) by q around axis_child
                    R = Gf.Matrix4d().SetTranslate(-pos1) * Gf.Matrix4d().SetRotate(Gf.Rotation(axis_child, math.degrees(qi))) * Gf.Matrix4d().SetTranslate(pos1)
                    val_state = math.degrees(qi)
                else:
                    R = Gf.Matrix4d().SetTranslate(axis_child * qi)
                    val_state = qi
                M = R * L0  # Gf row-vector order: child-local motion first, then the q=0 placement
                t = M.ExtractTranslation()
                quat = M.ExtractRotationQuat()
                cp = st.GetPrimAtPath(child.GetPath())
                tt = ops["xformOp:translate"]
                cp.CreateAttribute("xformOp:translate", tt).Set(Gf.Vec3d(t) if tt == Sdf.ValueTypeNames.Double3 else Gf.Vec3f(t))
                ot = ops["xformOp:orient"]
                cp.CreateAttribute("xformOp:orient", ot).Set(Gf.Quatf(quat) if ot == Sdf.ValueTypeNames.Quatf else quat)
                jp = st.GetPrimAtPath(j.GetPath())
                jp.CreateAttribute(f"state:{kind}:physics:position", Sdf.ValueTypeNames.Float).Set(float(val_state))
                jp.CreateAttribute(f"state:{kind}:physics:velocity", Sdf.ValueTypeNames.Float).Set(0.0)
                if jn != "finger_joint2":
                    jp.CreateAttribute(f"drive:{kind}:physics:targetPosition", Sdf.ValueTypeNames.Float).Set(float(val_state))
    vset.SetVariantSelection("anvil_home_b")
    # self-check against the URDF chain (yam_kin): TCP at the ready pose
    sys.path.insert(0, str(HERE))
    from yam_kin import Chain

    ch = Chain(str(ASSET / "urdf/openyam.urdf"))
    want = ch.fk(POSES["anvil_home_b"][:6])[:3, 3]
    link0 = st.GetPrimAtPath(info[0][2].GetPath()).GetParent()
    tcp = find(st, rp.GetName(), prefix + "hand_tcp")
    Mw = UsdGeom.Xformable(tcp).ComputeLocalToWorldTransform(0) * UsdGeom.Xformable(link0).ComputeLocalToWorldTransform(0).GetInverse()
    got = Mw.ExtractTranslation()
    err = math.dist(want, got)
    log(rp.GetName(), "pose check hand_tcp", [round(x, 4) for x in got], "urdf", [round(float(x), 4) for x in want], "err", err)
    assert err < 1e-4, "pose variant does not match the URDF FK"


def write_arm(st: Usd.Stage, root: str, out_usdc: Path, wrapper: Path | None):
    st.GetRootLayer().Export(str(out_usdc))
    if wrapper:
        w = Sdf.Layer.CreateNew(str(wrapper))
        w.defaultPrim = root
        w.customLayerData = {"openyam": "thin wrapper; content in " + out_usdc.name}
        pst = Usd.Stage.Open(w)
        set_stage_meta(pst, root) if pst.GetPrimAtPath(f"/{root}") else None
        p = pst.DefinePrim(f"/{root}")
        p.GetReferences().AddReference(f"./{out_usdc.name}")
        set_stage_meta(pst, root)
        w.Save()


def _mesh_prim(st, path, mesh, guide=False):
    m = UsdGeom.Mesh.Define(st, path)
    m.CreatePointsAttr([Gf.Vec3f(*v) for v in mesh.vertices])
    m.CreateFaceVertexCountsAttr([3] * len(mesh.faces))
    m.CreateFaceVertexIndicesAttr(mesh.faces.flatten().tolist())
    m.CreateSubdivisionSchemeAttr("none")
    if guide:
        m.CreatePurposeAttr("guide")
    return m


def _look(st, path, diffuse, metallic, roughness):
    mat = UsdShade.Material.Define(st, path)
    sh = UsdShade.Shader.Define(st, path + "/PreviewSurface")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*diffuse))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def build_bimanual(usd_dir: Path):
    """/openyam_bimanual: left_arm, right_arm, bracket. variantSet `bracket` = {middle_bracket (default, Anvil SDK),
    frame_with_handles (shop photos)} on the root; the same set exists on left_arm, right_arm and bracket (no
    selection authored there) so that consumers that reference those sub-prims one by one can switch them too."""
    import json

    import trimesh
    from scipy.spatial.transform import Rotation as Rot

    man = json.loads((ASSET / "build/manifest.json").read_text())["bracket"]
    variants = {"middle_bracket": dict(mounts=man["mounts"], vis=[(man["visual"], "black"), (man["visual_metal"], "metal")],
                                       cols=man["collisions"], cam_xyz=man["top_cam_xyz"], cam_rpy=man["top_cam_rpy"], mass=man["mass"]),
                "frame_with_handles": dict(mounts=man["frame_with_handles"]["mounts"], vis=[(man["frame_with_handles"]["visual"], "black")],
                                           cols=man["frame_with_handles"]["collisions"], cam_xyz=man["frame_with_handles"]["top_cam_xyz"],
                                           cam_rpy=man["frame_with_handles"]["top_cam_rpy"], mass=man["frame_with_handles"]["mass"])}
    path = usd_dir / "openyam_bimanual.usda"
    if path.exists():
        path.unlink()
    st = Usd.Stage.CreateNew(str(path))
    root = UsdGeom.Xform.Define(st, "/openyam_bimanual")
    set_stage_meta(st, "openyam_bimanual")
    Usd.ModelAPI(root.GetPrim()).SetKind("assembly")
    root.GetPrim().SetCustomDataByKey("openyam:frame", "Anvil robot_mount: lift top-plate surface on the column axis (= bracket bottom face), +X toward the workspace, +Y robot left, Z up; attach to lift_base.usda top_mount")
    arms = {}
    for side, fn in (("left", "openyam_follower_l.usdc"), ("right", "openyam_follower_r.usdc")):
        arm = UsdGeom.Xform.Define(st, f"/openyam_bimanual/{side}_arm")
        arm.GetPrim().GetReferences().AddReference(f"./{fn}")
        arm.CreateXformOpOrderAttr().Set(Vt.TokenArray(["xformOp:translate", "xformOp:rotateXYZ"]))
        arms[side] = arm.GetPrim()
    br = UsdGeom.Xform.Define(st, "/openyam_bimanual/bracket")
    br.ClearXformOpOrder()
    br.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0))
    br.AddRotateXYZOp().Set(Gf.Vec3f(0, 0, 0))
    looks = {"black": _look(st, "/openyam_bimanual/bracket/Looks/extrusion_black", (0.02, 0.02, 0.022), 0.3, 0.5),
             "metal": _look(st, "/openyam_bimanual/bracket/Looks/aluminium", (0.62, 0.63, 0.65), 1.0, 0.38)}
    mount = UsdGeom.Xform.Define(st, "/openyam_bimanual/bracket/cam_top_mount")
    mount.CreateXformOpOrderAttr().Set(Vt.TokenArray(["xformOp:translate", "xformOp:orient"]))
    mount.GetPrim().SetCustomDataByKey("openyam:frame", "ROS optical frame of the top camera (+Z forward, +Y down)")
    cam = UsdGeom.Camera.Define(st, "/openyam_bimanual/bracket/cam_top_mount/cam_top")
    cam.AddRotateXOp().Set(180.0)
    lens = SPEC["camera_module"]["lenses"]["value"]["standard"]
    ha = 20.955
    cam.CreateHorizontalApertureAttr(ha)
    cam.CreateVerticalApertureAttr(ha * 9 / 16)
    cam.CreateFocalLengthAttr((ha / 2) / math.tan(math.radians(lens["hfov"]) / 2))
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 20.0))
    targets = [root.GetPrim(), arms["left"], arms["right"], br.GetPrim()]
    vsets = {p.GetPath(): p.GetVariantSets().AddVariantSet("bracket") for p in targets}
    for var, V in variants.items():
        for p in targets:
            vsets[p.GetPath()].AddVariant(var)
        # root variant: selects the same variant on the children (whole-file consumers switch here)
        vs = vsets[root.GetPath()]
        vs.SetVariantSelection(var)
        with vs.GetVariantEditContext():
            for p in targets[1:]:
                st.OverridePrim(p.GetPath()).GetVariantSets().GetVariantSet("bracket").SetVariantSelection(var)
        for side in ("left", "right"):
            vs = vsets[arms[side].GetPath()]
            vs.SetVariantSelection(var)
            with vs.GetVariantEditContext():
                pose = V["mounts"][side]
                a = st.GetPrimAtPath(arms[side].GetPath())
                a.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3).Set(Gf.Vec3d(*pose["xyz"]))
                a.CreateAttribute("xformOp:rotateXYZ", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(*[math.degrees(x) for x in pose["rpy"]]))
        vs = vsets[br.GetPath()]
        vs.SetVariantSelection(var)
        with vs.GetVariantEditContext():
            geo = f"/openyam_bimanual/bracket/{var}"
            UsdGeom.Xform.Define(st, geo)
            for k, (fn, look) in enumerate(V["vis"]):
                m = _mesh_prim(st, f"{geo}/visual_{k}", trimesh.load(ASSET / "meshes/visual" / fn, force="mesh"))
                UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(looks[look])
            for k, fn in enumerate(V["cols"]):
                c = _mesh_prim(st, f"{geo}/collision_{k}", trimesh.load(ASSET / "meshes/collision" / fn, force="mesh"), guide=True)
                UsdPhysics.CollisionAPI.Apply(c.GetPrim())
                UsdPhysics.MeshCollisionAPI.Apply(c.GetPrim()).CreateApproximationAttr("convexHull")
            log("bracket", var, "faithful cooking x%g:" % COOK_SCALE, len(faithful_cooking(st, geo)), "convex hulls")
            q = Rot.from_euler("xyz", V["cam_rpy"]).as_quat()  # URDF rpy = fixed-axis xyz
            mp = st.GetPrimAtPath(mount.GetPath())
            mp.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3).Set(Gf.Vec3d(*V["cam_xyz"]))
            mp.CreateAttribute("xformOp:orient", Sdf.ValueTypeNames.Quatd).Set(Gf.Quatd(q[3], q[0], q[1], q[2]))
            st.GetPrimAtPath(br.GetPath()).SetCustomDataByKey("openyam:mass_kg", V["mass"])
    for p in targets[1:]:
        vsets[p.GetPath()].ClearVariantSelection()  # selection comes from the root (or from the referencing stage)
    vsets[root.GetPath()].SetVariantSelection("middle_bracket")
    st.GetRootLayer().Save()
    # self-check: both selection paths resolve
    chk = Usd.Stage.Open(str(path))
    for var in variants:
        chk.GetPrimAtPath("/openyam_bimanual").GetVariantSets().GetVariantSet("bracket").SetVariantSelection(var)
        t = chk.GetPrimAtPath("/openyam_bimanual/left_arm").GetAttribute("xformOp:translate").Get()
        assert chk.GetPrimAtPath(f"/openyam_bimanual/bracket/{var}"), var
        log("bimanual variant", var, "left_arm at", t)
    log("bimanual written", path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--imported", default="/tmp/openyam_import")
    args = ap.parse_args()
    imp = Path(args.imported)
    usd_dir = ASSET / "usd"
    usd_dir.mkdir(exist_ok=True)
    jobs = [("openyam", "openyam_arm", "", "openyam_arm.usdc", "openyam_arm.usda"),
            ("openyam_follower_l", "left_arm", "follower_l_", "openyam_follower_l.usdc", None),
            ("openyam_follower_r", "right_arm", "follower_r_", "openyam_follower_r.usdc", None)]
    for src, root, prefix, out, wrapper in jobs:
        top = imp / src / src / f"{src}.usda"
        flat = flatten_import(top)
        lay = rename_root(flat, src, root)
        st = post_arm(lay, root, prefix)
        write_arm(st, root, usd_dir / out, usd_dir / wrapper if wrapper else None)
        log("wrote", out)
    build_bimanual(usd_dir)
    if _APP is not None:
        _APP.close()


if __name__ == "__main__":
    sys.exit(main())
