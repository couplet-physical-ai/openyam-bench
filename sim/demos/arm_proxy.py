"""Provisional PhysX articulation of one OpenYAM arm, built from a URDF (kinematics) + box colliders.

Used only until yam-model publishes assets/openyam/usd/openyam_bimanual.usda. Same joint names as the
real stack (joint1..joint6, finger_joint1, finger_joint2), same kinematics as openyam_bench.control, so the
pour controller is unchanged when the real asset is swapped in.

Geometry/mass placeholders come from orb/anvil-openyam/spec.orb (link masses, finger 20x12x70 mm).
NO LIMITS (CONTRACT): joints are unlimited and drives have no force cap.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import numpy as np
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics, UsdShade

LINK_MASS = dict(link0=0.60, link1=0.50, link2=0.70, link3=0.50, link4=0.30, link5=0.25, link6=0.55)
FINGER = dict(mass=0.05, size=(0.020, 0.012, 0.070))   # x, y (closing direction), z (along approach)


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _T(xyz, R):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = xyz
    return T


def parse_urdf(path):
    root = ET.parse(path).getroot()
    joints = []
    for j in root.findall("joint"):
        o = j.find("origin")
        xyz = [float(v) for v in (o.attrib.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
        rpy = [float(v) for v in (o.attrib.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
        ax = j.find("axis")
        axis = [float(v) for v in (ax.attrib.get("xyz", "1 0 0") if ax is not None else "1 0 0").split()]
        joints.append(dict(name=j.attrib["name"], type=j.attrib["type"], parent=j.find("parent").attrib["link"],
                           child=j.find("child").attrib["link"], T=_T(xyz, _rpy(*rpy)), axis=np.array(axis)))
    return joints


def _quat(R):
    q = Gf.Matrix3d(*R.T.reshape(-1).tolist()).ExtractRotation().GetQuat()
    return Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary()))


def _axis_frame(axis):
    """Rotation whose X column is `axis` (joint frames use X as the drive axis)."""
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    h = np.array([0, 0, 1.0]) if abs(a[2]) < 0.9 else np.array([0, 1.0, 0])
    y = np.cross(h, a)
    y /= np.linalg.norm(y)
    z = np.cross(a, y)
    return np.stack([a, y, z], 1)


def _box(stage, path, center, half, R=None, color=(0.15, 0.15, 0.16), collide=True):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(2.0)
    c.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    if R is not None:
        c.AddOrientOp().Set(_quat(R))
    c.AddScaleOp().Set(Gf.Vec3f(*map(float, half)))
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if collide:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
        pc = PhysxSchema.PhysxCollisionAPI.Apply(c.GetPrim())
        pc.CreateContactOffsetAttr(0.002)
        pc.CreateRestOffsetAttr(0.0)
    return c


def _segment_box(stage, path, p0, p1, r, color):
    d = np.asarray(p1, float) - np.asarray(p0, float)
    L = float(np.linalg.norm(d))
    if L < 1e-4:
        return _box(stage, path, p0, (r, r, r), color=color)
    z = d / L
    R = _axis_frame(z)[:, [1, 2, 0]]  # columns: y, z, x(=d)  -> local Z along d
    return _box(stage, path, (np.asarray(p0) + np.asarray(p1)) / 2, (r, r, L / 2 + r * 0.5), R, color)


def build_arm(stage, root, urdf_path, base_T=np.eye(4), pad_material=None, kp=None, kd=None,
              finger_kp=2000.0, finger_kd=50.0, prefix=""):
    """Create the articulation under `root`. Returns dict(joint_paths, link_paths, dof_names)."""
    J = parse_urdf(urdf_path)
    by_child = {j["child"]: j for j in J}
    # world transforms of every URDF link at q = 0
    Tw = {"link0": base_T}
    order = ["link0"]
    changed = True
    while changed:
        changed = False
        for j in J:
            if j["parent"] in Tw and j["child"] not in Tw:
                Tw[j["child"]] = Tw[j["parent"]] @ j["T"]
                order.append(j["child"])
                changed = True
    # physics bodies: hand + hand_tcp merge into link6
    merge = {"hand": "link6", "hand_tcp": "link6"}
    bodies = [l for l in order if l not in merge]
    UsdGeom.Xform.Define(stage, root)
    paths = {}
    for l in bodies:
        p = f"{root}/{l}"
        xf = UsdGeom.Xform.Define(stage, p)
        T = Tw[l]
        xf.AddTranslateOp().Set(Gf.Vec3d(*T[:3, 3].tolist()))
        xf.AddOrientOp().Set(_quat(T[:3, :3]))
        UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
        m = UsdPhysics.MassAPI.Apply(xf.GetPrim())
        m.CreateMassAttr(FINGER["mass"] if "finger" in l else LINK_MASS.get(l, 0.3))
        paths[l] = p
    # link colliders: segment from the link origin to each child joint origin (in the link frame)
    kids = {}
    for j in J:
        kids.setdefault(j["parent"], []).append(j)
    for l in bodies:
        if "finger" in l:
            continue
        rad = 0.032 if l in ("link0", "link1") else 0.026 if l in ("link2", "link3") else 0.022
        for k, j in enumerate(kids.get(l, [])):
            if j["child"] in merge or "finger" in j["child"]:
                continue
            _segment_box(stage, f"{paths[l]}/col{k}", (0, 0, 0), j["T"][:3, 3], rad, (0.12, 0.12, 0.13))
    # hand (palm) on link6: 140 x 50 x 40 mm placeholder centred 40 mm out along the approach axis
    T_hand = np.linalg.inv(Tw["link6"]) @ Tw["hand"]
    _box(stage, f"{paths['link6']}/palm", T_hand[:3, 3] + T_hand[:3, :3] @ np.array([0, 0, 0.030]),
         (0.035, 0.030, 0.022), T_hand[:3, :3], (0.5, 0.5, 0.52))
    # fingers: inner face on the finger-joint plane, body extends outward along the travel axis
    fx, fy, fz = FINGER["size"]
    for l, sgn in (("left_finger", 1.0), ("right_finger", -1.0)):
        c = _box(stage, f"{paths[l]}/pad", (0, sgn * fy / 2, fz / 2), (fx / 2, fy / 2, fz / 2), None,
                 (0.05, 0.05, 0.05))
        if pad_material:
            UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(UsdShade.Material.Get(stage, pad_material),
                                                                UsdShade.Tokens.weakerThanDescendants, "physics")
    # joints
    jpaths, dof = {}, []
    kp = kp or dict(joint1=40, joint2=65, joint3=65, joint4=25, joint5=12, joint6=12)
    kd = kd or dict(joint1=3, joint2=4.5, joint3=4.5, joint4=0.7, joint5=0.2, joint6=0.2)
    fixed = UsdPhysics.FixedJoint.Define(stage, f"{root}/base_fixed")
    fixed.CreateBody1Rel().SetTargets([Sdf.Path(paths["link0"])])
    fixed.CreateLocalPos0Attr(Gf.Vec3f(*base_T[:3, 3].tolist()))
    fixed.CreateLocalRot0Attr(_quat(base_T[:3, :3]))
    for j in J:
        if j["type"] == "fixed":
            continue
        parent = merge.get(j["parent"], j["parent"])
        child = j["child"]
        # joint frame in parent body: parent body frame -> URDF parent link -> joint origin -> axis frame
        T_pb = np.linalg.inv(Tw[parent]) @ Tw[j["parent"]] @ j["T"]
        A = _axis_frame(j["axis"])
        name = prefix + j["name"]
        if j["type"] == "revolute" or j["type"] == "continuous":
            jt = UsdPhysics.RevoluteJoint.Define(stage, f"{root}/{name}")
            drive = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
            # USD angular drive gains are per degree
            drive.CreateStiffnessAttr(kp.get(j["name"], 20.0) * math.pi / 180.0)
            drive.CreateDampingAttr(kd.get(j["name"], 1.0) * math.pi / 180.0)
            drive.CreateTypeAttr("force")
            drive.CreateTargetPositionAttr(0.0)
        else:
            jt = UsdPhysics.PrismaticJoint.Define(stage, f"{root}/{name}")
            drive = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "linear")
            drive.CreateStiffnessAttr(finger_kp)
            drive.CreateDampingAttr(finger_kd)
            drive.CreateTypeAttr("force")
            drive.CreateTargetPositionAttr(0.0)
        jt.CreateAxisAttr("X")
        jt.CreateBody0Rel().SetTargets([Sdf.Path(paths[parent])])
        jt.CreateBody1Rel().SetTargets([Sdf.Path(paths[child])])
        jt.CreateLocalPos0Attr(Gf.Vec3f(*T_pb[:3, 3].tolist()))
        jt.CreateLocalRot0Attr(_quat(T_pb[:3, :3] @ A))
        jt.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        jt.CreateLocalRot1Attr(_quat(A))
        PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(1e6)
        jpaths[name] = f"{root}/{name}"
        dof.append(name)
    art = UsdPhysics.ArticulationRootAPI.Apply(stage.GetPrimAtPath(root))
    pa = PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(root))
    pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32)
    pa.CreateSolverVelocityIterationCountAttr(4)
    return dict(joint_paths=jpaths, link_paths=paths, dof_names=dof, link_world0=Tw)
