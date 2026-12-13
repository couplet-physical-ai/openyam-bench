#!/usr/bin/env python3
"""Build the OpenYAM twin (meshes, URDF, MJCF) from pinned upstream sources.

Inputs (cloned at pinned commits by --fetch, or pass --i2rt / --gripper paths):
  * i2RT YAM v1 (MIT): kinematics, link inertials and link meshes. The Anvil OpenYAM is a
    YAM derivative (same DM4340/DM4310 layout, same J1/J2/J5 ranges); see specs/README.md.
  * anvil-robotics/anvil-gripper-hw (CERN-OHL-S-2.0): Anvil's own gripper STEP CAD
    (gripper_base, finger mounts, finger flanges, camera mount).

Everything numeric that is not geometry comes from specs/openyam.yaml (single source of truth).

Outputs under assets/openyam/:
  meshes/visual/*.obj, meshes/collision/*.obj, urdf/openyam.urdf (single arm, Anvil names
  joint1..joint6 + finger_joint1/2), urdf/openyam_follower_{l,r}.urdf (prefixed),
  urdf/openyam_bimanual.urdf, mjcf/openyam.xml, build/manifest.json.

Run (aarch64 or x86_64, Python 3.12):
  uv venv /tmp/yamvenv && uv pip install --python /tmp/yamvenv cadquery-ocp trimesh numpy scipy \
      networkx fast-simplification coacd pyyaml lxml shapely
  /tmp/yamvenv/bin/python assets/openyam/tools/build_openyam.py --fetch
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import trimesh
import yaml
from trimesh.transformations import euler_matrix

sys.path.insert(0, str(Path(__file__).resolve().parent))
import strip_logo  # noqa: E402

HERE = Path(__file__).resolve().parent
ASSET = HERE.parent  # assets/openyam
REPO = ASSET.parent.parent
SPEC = REPO / "specs" / "openyam.yaml"
REF = REPO / "specs" / "reference" / "anvil_sdk_openyam_v2.yaml"

PINS = {
    "menagerie": ("https://github.com/google-deepmind/mujoco_menagerie.git", "370c43965323c0944b433b202aac5058b5f907a9"),
    "gripper": ("https://github.com/anvil-robotics/anvil-gripper-hw.git", "3dfd4c32b3c1831fd5b36051d8545b63415699b3"),
}


# ----------------------------------------------------------------------------- helpers
def T(xyz=(0, 0, 0), rpy=(0, 0, 0)) -> np.ndarray:
    M = euler_matrix(*rpy, "sxyz")
    M[:3, 3] = xyz
    return M


def fetch(dst: Path) -> dict[str, Path]:
    out = {}
    env = dict(os.environ, GIT_TERMINAL_PROMPT="0")
    for name, (url, sha) in PINS.items():
        d = dst / name
        if not d.exists():
            if name == "menagerie":  # large repo: blobless sparse clone of i2rt_yam only
                subprocess.run(["timeout", "900", "git", "clone", "-q", "--filter=blob:none", "--sparse", url, str(d)], check=True, env=env)
                subprocess.run(["timeout", "300", "git", "-C", str(d), "sparse-checkout", "set", "i2rt_yam"], check=True, env=env)
            else:
                subprocess.run(["timeout", "600", "git", "clone", "-q", url, str(d)], check=True, env=env)
        subprocess.run(["timeout", "300", "git", "-C", str(d), "checkout", "-q", sha], check=True, env=env)
        out[name] = d
    return out


def decimate(m: trimesh.Trimesh, target_faces: int) -> trimesh.Trimesh:
    if len(m.faces) <= target_faces:
        return m
    try:
        import fast_simplification

        ratio = 1.0 - target_faces / len(m.faces)
        v, f = fast_simplification.simplify(m.vertices.astype(np.float64), m.faces.astype(np.int64), ratio)
        out = trimesh.Trimesh(v, f, process=True)
        return out
    except Exception as e:  # pragma: no cover
        print("decimate failed, keeping full mesh:", e)
        return m


def convex_parts(m: trimesh.Trimesh, max_hulls: int, threshold: float) -> list[trimesh.Trimesh]:
    """CoACD approximate convex decomposition; falls back to one hull."""
    if max_hulls <= 1:
        return [m.convex_hull]
    try:
        import coacd

        coacd.set_log_level("error")
        mm = coacd.Mesh(m.vertices, m.faces)
        parts = coacd.run_coacd(mm, threshold=threshold, max_convex_hull=max_hulls, preprocess_mode="auto",
                                resolution=2000, mcts_iterations=60, mcts_max_depth=3, seed=1)
        hulls = [trimesh.Trimesh(v, f).convex_hull for v, f in parts]
        hulls = [h for h in hulls if h.volume > 1e-9]
        return hulls or [m.convex_hull]
    except Exception as e:  # pragma: no cover
        print("coacd failed, single hull:", e)
        return [m.convex_hull]


def step_shape(path: Path):
    from OCP.STEPControl import STEPControl_Reader

    r = STEPControl_Reader()
    r.ReadFile(str(path))
    r.TransferRoots()
    return r.OneShape()


def step_mesh(shape, lin=0.08, ang=0.25) -> trimesh.Trimesh:
    """Tessellate an OCP shape; returns mesh in metres (STEP is mm)."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS

    BRepMesh_IncrementalMesh(shape, lin, False, ang, True)
    V, F, off = [], [], 0
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        face = TopoDS.Face(e.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None:
            tr = loc.Transformation()
            n = tri.NbNodes()
            for i in range(n):
                p = tri.Node(i + 1).Transformed(tr)
                V.append((p.X(), p.Y(), p.Z()))
            rev = face.Orientation() == TopAbs_REVERSED
            for i in range(tri.NbTriangles()):
                a, b, c = tri.Triangle(i + 1).Get()
                F.append((a - 1 + off, c - 1 + off, b - 1 + off) if rev else (a - 1 + off, b - 1 + off, c - 1 + off))
            off += n
        e.Next()
    m = trimesh.Trimesh(np.asarray(V) / 1000.0, np.asarray(F), process=True)
    m.merge_vertices()
    return m


def step_massprops(shape):
    """Volume (m^3), centroid (m), inertia about centroid per unit density (kg m^2 per kg/m^3), STEP frame."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    p = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, p)
    vol = p.Mass() * 1e-9
    c = p.CentreOfMass()
    com = np.array([c.X(), c.Y(), c.Z()]) / 1000.0
    M = p.MatrixOfInertia()  # about centroid, mm^5 (density 1)
    I = np.array([[M.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]) * 1e-15
    return vol, com, I


def inertia_box(m, size):
    x, y, z = size
    return np.diag([m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12])


def combine(parts):
    """parts: list of (mass, com(3), I_about_com(3x3)) in a common frame -> (m, com, I)."""
    m = sum(p[0] for p in parts)
    com = sum(p[0] * np.asarray(p[1]) for p in parts) / m
    I = np.zeros((3, 3))
    for mi, ci, Ii in parts:
        d = np.asarray(ci) - com
        I += Ii + mi * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return m, com, I


def fmt(v, n=6):
    return " ".join(f"{x:.{n}g}" if abs(x) > 1e-12 else "0" for x in v)


# ----------------------------------------------------------------------------- build
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fetch", action="store_true", help="clone pinned sources into --src")
    ap.add_argument("--src", default="/tmp/openyam-src")
    ap.add_argument("--menagerie", default=None)
    ap.add_argument("--gripper", default=None)
    ap.add_argument("--fingers", default="fine_tip", choices=["fine_tip", "toothed", "wide_tip"],
                    help="finger flange set (Anvil ships one 'standard' pair; product photos show fine_tip)")
    args = ap.parse_args()

    spec = yaml.safe_load(SPEC.read_text())
    if args.fetch:
        src = fetch(Path(args.src))
        menagerie_dir, grip_dir = src["menagerie"], src["gripper"]
    else:
        menagerie_dir = Path(args.menagerie or "/tmp/yam-research/mujoco_menagerie")
        grip_dir = Path(args.gripper or "/tmp/yamsrc/anvil-robotics_anvil-gripper-hw")

    vis_dir = ASSET / "meshes/visual"
    col_dir = ASSET / "meshes/collision"
    for d in (vis_dir, col_dir):
        d.mkdir(parents=True, exist_ok=True)
        for f in d.glob("*.obj"):
            f.unlink()

    arm = spec["arm"]

    # ---------------------------------------------------------------- arm links: Anvil OpenYAM v2 frames + inertials
    # Frames, joint origins and inertials: Anvil SDK reference numbers (specs/reference/anvil_sdk_openyam_v2.yaml).
    # Visual/collision geometry: MuJoCo Menagerie i2rt_yam (MIT), whose body frames are the same legacy i2RT
    # yam_v0 frames Anvil's OpenYAM URDF uses (checked below, link_1 height differs by the v2 +3.3 mm).
    ref = yaml.safe_load(REF.read_text())
    from lxml import etree
    from trimesh.transformations import quaternion_matrix

    men = menagerie_dir / "i2rt_yam"
    mr = etree.parse(str(men / "yam.xml")).getroot()
    body_geoms, body_pose = {}, {}

    def walk(b):
        meshes = []
        for gg in b.findall("geom"):
            if gg.get("mesh") and gg.get("class", "") == "visual":
                mm = trimesh.load(men / "assets" / f"{gg.get('mesh')}.stl", force="mesh")
                q = np.array([float(x) for x in gg.get("quat", "1 0 0 0").split()])
                M = quaternion_matrix(q / np.linalg.norm(q))
                M[:3, 3] = [float(x) for x in gg.get("pos", "0 0 0").split()]
                mm.apply_transform(M)
                meshes.append(mm)
        body_geoms[b.get("name")] = meshes
        q = np.array([float(x) for x in b.get("quat", "1 0 0 0").split()])
        M = quaternion_matrix(q / np.linalg.norm(q))
        M[:3, 3] = [float(x) for x in b.get("pos", "0 0 0").split()]
        body_pose[b.get("name")] = M
        for c in b.findall("body"):
            walk(c)

    for b in mr.find("worldbody").findall("body"):
        walk(b)
    men_names = {"link0": "arm", "link1": "link_1", "link2": "link_2", "link3": "link_3", "link4": "link_4", "link5": "link_5"}
    sdk_names = {"link0": "base_link", "link1": "link_1", "link2": "link_2", "link3": "link_3", "link4": "link_4",
                 "link5": "link_5", "link6": "link_6"}
    sdk_joint = {f"joint{i}": f"joint_{i}" for i in range(1, 7)}
    # frame check: Menagerie body pose (parent->child) == SDK joint origin (rotation exact, translation <0.1 mm;
    # link_1 z: Menagerie 0.0631 = OpenYAM v1, SDK v2 = 0.0664)
    frame_check = {}
    for i in range(1, 7):
        jj = ref["joints"][sdk_joint[f"joint{i}"]]
        Ms = T(jj["xyz"], jj["rpy"])
        Mm = body_pose[f"link_{i}"]
        frame_check[f"joint{i}"] = dict(rot_err=float(np.abs(Ms[:3, :3] - Mm[:3, :3]).max()),
                                        pos_err_m=float(np.linalg.norm(Ms[:3, 3] - Mm[:3, 3])))
        assert frame_check[f"joint{i}"]["rot_err"] < 1e-4, (i, frame_check)
    links: dict[str, dict] = {}
    manifest = {"pins": PINS, "fingers": args.fingers, "links": {}, "frame_check_menagerie_vs_anvil": frame_check}

    inertia_fixes = {}

    def ref_inertial(name):
        """Anvil SDK inertial; tensors that are not physical (not positive definite or violating the triangle
        inequality of the principal moments, e.g. the fingers' 1e-6 placeholder off-diagonals) keep their diagonal."""
        L = ref["links"][name]
        ixx, ixy, ixz, iyy, iyz, izz = L["inertia"]
        I = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
        ev = np.sort(np.linalg.eigvalsh(I))
        if ev[0] <= 0 or ev[0] + ev[1] < ev[2] * (1 - 1e-9):
            inertia_fixes[name] = dict(principal=ev.tolist(), fix="off-diagonals dropped")
            I = np.diag(np.diag(I))
        return L["mass"], L["com"], I

    for dst, mname in men_names.items():
        m = trimesh.util.concatenate(body_geoms[mname])
        vis = decimate(m, 16000)
        vis.vertices, _n_logo = strip_logo.strip(vis.vertices, dst)   # no vendor wordmark on Exowatt's Anvil arms
        vis.export(vis_dir / f"{dst}.obj")
        hulls = convex_parts(decimate(m, 6000), max_hulls=arm["collision_hulls"]["value"].get(dst, 6), threshold=0.05)
        cols = []
        for k, h in enumerate(hulls):
            fn = f"{dst}_c{k}.obj"
            h.export(col_dir / fn)
            cols.append(fn)
        mass, com, I = ref_inertial(sdk_names[dst])
        links[dst] = dict(mass=mass, com=com, I=I, visuals=[(f"{dst}.obj", "arm_black")], collisions=cols)
        manifest["links"][dst] = {"faces_visual": len(vis.faces), "collision_hulls": len(cols),
                                  "geometry": f"menagerie i2rt_yam {mname}", "inertial": f"anvil sdk {sdk_names[dst]}"}

    # ---------------------------------------------------------------- Anvil gripper (STEP -> hand frame)
    g = spec["gripper"]
    stroke_deg = g["cad_stroke_axis_deg"]["value"]  # stroke axis direction in gripper_base.stp XY
    q_cad = g["cad_finger_q"]["value"]  # per-finger pad offset at the CAD pose (m)
    plate_t = g["camera_plate_thickness"]["value"]  # camera mount plate sandwiched J6 | plate | gripper
    a = math.radians(stroke_deg)
    u = np.array([math.cos(a), math.sin(a), 0.0])  # +Y_hand (left finger opening direction)
    zh = np.array([0.0, 0.0, -1.0])  # +Z_hand approach
    xh = np.cross(u, zh)
    R_oh = np.vstack([xh, u, zh])  # rows = hand axes in STEP coords
    # SDK `hand` origin in STEP coords (m): the J6 flange interface is at z = plate_t; Anvil's hand frame sits
    # flange_to_hand further along the approach (matched on the fingertip: SDK 0.1027 vs CAD 0.1542 from the flange)
    f_off = g["flange_to_hand"]["value"]
    o_h = np.array([0.0, 0.0, plate_t - f_off])
    M_step2hand = np.eye(4)
    M_step2hand[:3, :3] = R_oh
    M_step2hand[:3, 3] = -R_oh @ o_h
    S_mm = np.diag([1e-3, 1e-3, 1e-3, 1.0])

    def flange_to_step(side: str) -> np.ndarray:
        """Flange STEP local (mm) -> gripper_base STEP (mm). Derived from the 4xM3 hole pattern
        (15 x 21.6 mm) shared by the flange's y=0 face and the finger-mount plate bottom (z=-73.2)."""
        # columns = images of the flange axes: x_f -> (u_y, -u_x, 0), y_f -> -Z_step (finger hangs toward the
        # approach side), z_f -> u (pad face at z_f=0 faces the gripper centre). det = +1.
        Rf = np.column_stack([np.array([u[1], -u[0], 0.0]), np.array([0.0, 0.0, -1.0]), u])
        c0 = (49.4 if side == "left" else -49.4) * u + np.array([0, 0, -73.2])
        M = np.eye(4)
        M[:3, :3] = Rf
        M[:3, 3] = c0
        return M

    def load_step(fn):
        sh = step_shape(grip_dir / fn)
        return sh, step_mesh(sh)

    gparts = {}
    # gripper body (rail housing + gripper DM4310)
    sh, m = load_step("gripper_base.stp")
    vol, com, Iu = step_massprops(sh)
    gparts["gripper_base"] = dict(mesh=m, M=M_step2hand @ S_mm, vol=vol, com=com, Iu=Iu)
    # camera mount (camera.stp, own frame): a 3 mm disc clamped between the J6 flange and the gripper
    # motor, a 45-degree arm and the camera housing with an 11.5 mm lens bore along (0,1,-1)/sqrt2 whose
    # collar exits toward (0,-1,1)/sqrt2. Placed so the housing sits FORWARD of the flange on the 'up'
    # side with the lens aimed at the grasp point (product photo DSCF3808): flip 180 deg about X
    # (camera.stp +Z = approach), clock the arm (-Y after the flip) onto +X_hand, plate at z in [0, 3] mm.
    sh, m = load_step("camera.stp")
    vol, com, Iu = step_massprops(sh)
    cm = g["camera_mount_step_disc_center_mm"]["value"]
    ang = math.atan2(xh[1], xh[0]) + math.pi / 2  # rotate (flipped) STEP -Y (arm direction) onto +X_hand
    Mcam = T((0, 0, plate_t * 1000.0)) @ T((0, 0, 0), (0, 0, ang)) @ T((0, 0, 0), (math.pi, 0, 0)) @ T((-cm[0], -cm[1], -cm[2]))
    gparts["camera_mount"] = dict(mesh=m, M=M_step2hand @ S_mm @ Mcam, vol=vol, com=com, Iu=Iu, Mstep=Mcam)
    # finger mounts (assembly coordinates in their STEP files)
    for side in ("left", "right"):
        sh, m = load_step(f"{side}_finger_mount.stp")
        vol, com, Iu = step_massprops(sh)
        gparts[f"{side}_mount"] = dict(mesh=m, M=M_step2hand @ S_mm, vol=vol, com=com, Iu=Iu)
        fn = {"fine_tip": f"fine_tip_flange_{side}.stp", "toothed": f"toothed_flange_{side}.stp",
              "wide_tip": f"wide-tip flange_{side}.stp"}[args.fingers]
        sh, m = load_step(fn)
        vol, com, Iu = step_massprops(sh)
        gparts[f"{side}_flange"] = dict(mesh=m, M=M_step2hand @ S_mm @ flange_to_step(side), vol=vol, com=com, Iu=Iu)

    # recompute transforms explicitly (clear and testable)
    def xform(Mmm_to_hand_m, pts_mm):
        return (Mmm_to_hand_m @ np.c_[pts_mm, np.ones(len(pts_mm))].T).T[:, :3]

    hand_parts = {}
    for key, p in gparts.items():
        M = p["M"]  # mm (part STEP) -> m (hand)
        mesh = p["mesh"].copy()
        mesh.vertices = xform(M, mesh.vertices * 1000.0)
        Rrot = M[:3, :3] * 1000.0  # pure rotation
        com_h = xform(M, (p["com"] * 1000.0)[None])[0]
        I_h_unit = Rrot @ p["Iu"] @ Rrot.T  # per unit density
        hand_parts[key] = dict(mesh=mesh, com=com_h, Iu=I_h_unit, vol=p["vol"])

    # masses (official totals, split by volume where Anvil gives no split)
    m_finger = g["finger_mass_each"]["value"]
    m_mount_frac = g["finger_mount_mass_fraction"]["value"]
    masses = {
        "gripper_base": g["mass_without_camera_mount"]["value"] - 2 * m_finger,
        "camera_mount": g["mass_with_camera_mount"]["value"] - g["mass_without_camera_mount"]["value"],
        "left_mount": m_finger * m_mount_frac,
        "right_mount": m_finger * m_mount_frac,
        "left_flange": m_finger * (1 - m_mount_frac),
        "right_flange": m_finger * (1 - m_mount_frac),
    }

    def mp(key):
        hp = hand_parts[key]
        mass = masses[key]
        return mass, hp["com"], hp["Iu"] * (mass / hp["vol"])

    # camera module (Anvil 60 FPS module, 0.15 kg): its housing is the camera.stp holder box; add the M12 lens
    # barrel in the bore and the optical frame at the lens front.
    cam = spec["camera_module"]
    Mc = gparts["camera_mount"]["M"]  # camera.stp (mm) -> hand (m), includes the flip/clocking
    Rc = Mc[:3, :3] * 1000.0
    n_plate = np.array([0.0, 1.0, -1.0]) / math.sqrt(2)  # holder plate normal (camera.stp); body on +n side
    lens_step = -n_plate  # lens collar exits on the -n side
    hv = gparts["camera_mount"]["mesh"].vertices * 1000.0
    hv = hv[hv[:, 2] > cam["holder_min_z_step_mm"]["value"]]
    along = np.array([0.0, 1.0, 1.0]) / math.sqrt(2)
    axes = np.vstack([[1.0, 0, 0], along, n_plate])
    proj = hv @ axes.T
    lo, hi = proj.min(0), proj.max(0)
    bore = np.array(cam["lens_bore_center_step_mm"]["value"])  # a point on the bore axis
    bore_ax = bore + n_plate * (lo[2] - bore @ n_plate)  # bore axis at the collar end face
    box_ctr_step = axes.T @ np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (cam["body_offset_mm"]["value"][0] + hi[2]) / 2])
    lens_h = Rc @ lens_step
    up_h = Rc @ along
    collar_h = xform(Mc, bore_ax[None])[0]
    body_center = xform(Mc, box_ctr_step[None])[0]
    lr, ll = cam["lens_radius"]["value"], cam["lens_length"]["value"]
    lens = trimesh.creation.cylinder(radius=lr, height=ll, sections=48)
    Rb = np.column_stack([np.cross(up_h, lens_h), up_h, lens_h])
    Ml = np.eye(4)
    Ml[:3, :3] = Rb
    Ml[:3, 3] = collar_h + lens_h * (ll / 2)
    lens.apply_transform(Ml)
    ext = (hi - lo) / 1000.0
    cam_mass = cam["mass"]["value"]
    cam_parts = [(cam_mass * 0.9, body_center, inertia_box(cam_mass * 0.9, tuple(ext))),
                 (cam_mass * 0.1, Ml[:3, 3], np.eye(3) * cam_mass * 0.1 * (lr * lr / 2 + ll * ll / 12))]
    optical_origin = collar_h + lens_h * ll
    # camera optical frame (ROS/OpenCV: +Z forward, +X right, +Y down) in hand frame; image 'up' = toward the arm side
    y_cv = -up_h + lens_h * (up_h @ lens_h)
    y_cv /= np.linalg.norm(y_cv)
    Rcv = np.column_stack([np.cross(y_cv, lens_h), y_cv, lens_h])
    manifest_cam = dict(holder_extent_m=ext.tolist(), lens_dir_hand=lens_h.tolist(), body_center_hand=body_center.tolist())

    # hand link: Anvil SDK hand inertial (0.7 kg gripper incl. camera mount) + the 60 FPS camera module (0.15 kg)
    sdk_cam = ref["joints"]["wrist_cam_joint"]
    M_cam = T(sdk_cam["xyz"], sdk_cam["rpy"])  # Anvil wrist_cam frame in hand (+Z optical axis)
    hm_sdk, hcom_sdk, hI_sdk = ref_inertial("hand")
    hm, hcom, hI = combine([(hm_sdk, np.asarray(hcom_sdk), hI_sdk)] + cam_parts)

    def export_visual(mesh, name, faces):
        mm = decimate(mesh, faces)
        mm.export(vis_dir / f"{name}.obj")
        return f"{name}.obj"

    hand_vis = [
        (export_visual(hand_parts["gripper_base"]["mesh"], "hand_gripper_base", 24000), "gripper_body"),
        (export_visual(hand_parts["camera_mount"]["mesh"], "hand_camera_mount", 8000), "camera_silver"),
        (export_visual(lens, "hand_camera_lens", 200), "lens_black"),
    ]
    hand_cols = []
    gb = decimate(hand_parts["gripper_base"]["mesh"], 8000)
    for k, h in enumerate(convex_parts(gb, 4, 0.05)):
        h.export(col_dir / f"hand_c{k}.obj")
        hand_cols.append(f"hand_c{k}.obj")
    for k, h in enumerate(convex_parts(decimate(hand_parts["camera_mount"]["mesh"], 4000), 4, 0.05)):
        h.export(col_dir / f"hand_cam_c{k}.obj")
        hand_cols.append(f"hand_cam_c{k}.obj")

    m6, c6, I6 = ref_inertial("link_6")
    # J6 output flange (parametric, ours) between link5's DM4310 and the camera/gripper plate
    flange = trimesh.creation.cylinder(radius=0.0245, height=0.006, sections=64)
    flange.apply_translation([0, 0, (0.05 - f_off) - 0.003])  # ends at the gripper/camera plate face
    links["link6"] = dict(mass=m6, com=c6, I=I6, visuals=[(export_visual(flange, "link6_flange", 300), "arm_black")],
                          collisions=[])
    links["hand"] = dict(mass=hm, com=hcom, I=hI, visuals=hand_vis, collisions=hand_cols)

    # fingers: Anvil SDK finger frames (origins (0, -/+0.006, 0.015) in hand, finger_joint1 -> right_finger along -Y,
    # finger_joint2 mimics it on left_finger along +Y); Anvil CAD geometry placed so that q = 0 means pads touching.
    finger_info = {}
    for side, sgn, jn in (("left", 1.0, "finger_joint2"), ("right", -1.0, "finger_joint1")):
        jj = ref["joints"][jn]
        origin = np.asarray(jj["xyz"])
        shift = np.eye(4)
        shift[1, 3] = -sgn * q_cad
        shift[:3, 3] -= origin
        mount = hand_parts[f"{side}_mount"]["mesh"].copy()
        mount.apply_transform(shift)
        fl = hand_parts[f"{side}_flange"]["mesh"].copy()
        fl.apply_transform(shift)
        fmass, fcom, fI = ref_inertial(f"{side}_finger")
        vis = [(export_visual(mount, f"{side}_finger_mount", 3000), "aluminium_bead_blasted"),
               (export_visual(fl, f"{side}_finger_flange", 6000), "printed_black")]
        cols = []
        mount.convex_hull.export(col_dir / f"{side}_finger_mount_c0.obj")
        cols.append(f"{side}_finger_mount_c0.obj")
        for k, h in enumerate(convex_parts(fl, g["finger_collision_hulls"]["value"], 0.03)):
            h.export(col_dir / f"{side}_finger_c{k}.obj")
            cols.append(f"{side}_finger_c{k}.obj")
        links[f"{side}_finger"] = dict(mass=fmass, com=fcom, I=fI, visuals=vis, collisions=cols)
        finger_info[side] = dict(flange_bounds_in_hand=(fl.bounds + origin).tolist(), joint=jn)

    tip_z = max(finger_info["left"]["flange_bounds_in_hand"][1][2], finger_info["right"]["flange_bounds_in_hand"][1][2])
    manifest["camera_module"] = manifest_cam
    manifest["hand"] = dict(mass=hm, com=list(hcom), fingertip_z_in_hand=tip_z, sdk_fingertip_z_in_hand=0.1027,
                            cad_lens_front_in_hand=list(optical_origin), sdk_wrist_cam_in_hand=sdk_cam["xyz"],
                            finger_info=finger_info, masses=masses)

    # ---------------------------------------------------------------- joints (Anvil SDK origins, unlimited)
    J = spec["joints"]
    joints = []
    chain = [("joint1", "link0", "link1"), ("joint2", "link1", "link2"), ("joint3", "link2", "link3"),
             ("joint4", "link3", "link4"), ("joint5", "link4", "link5"), ("joint6", "link5", "link6")]
    for jn, parent, child in chain:
        jj = ref["joints"][sdk_joint[jn]]
        js = J[jn]
        joints.append(dict(name=jn, type="revolute", parent=parent, child=child, xyz=jj["xyz"], rpy=jj["rpy"],
                           axis=jj["axis"], damping=js["damping"]["value"], friction=js["friction"]["value"]))
    hj = ref["joints"]["hand_joint"]
    joints.append(dict(name="hand_joint", type="fixed", parent="link6", child="hand", xyz=hj["xyz"], rpy=hj["rpy"]))
    fj = J["finger_joint1"]
    for side, nm in (("right", "finger_joint1"), ("left", "finger_joint2")):
        jj = ref["joints"][nm]
        jd = dict(name=nm, type="prismatic", parent="hand", child=f"{side}_finger", xyz=jj["xyz"], rpy=jj["rpy"],
                  axis=jj["axis"], damping=fj["damping"]["value"], friction=fj["friction"]["value"])
        if nm == "finger_joint2":
            jd["mimic"] = "finger_joint1"
        joints.append(jd)
    tj = ref["joints"]["hand_tcp_joint"]
    joints.append(dict(name="hand_tcp_joint", type="fixed", parent="hand", child="hand_tcp", xyz=tj["xyz"], rpy=tj["rpy"]))
    links["hand_tcp"] = dict(mass=None, visuals=[], collisions=[])
    joints.append(dict(name="cam_wrist_joint", type="fixed", parent="hand", child="cam_wrist_optical",
                       xyz=sdk_cam["xyz"], rpy=sdk_cam["rpy"]))
    links["cam_wrist_optical"] = dict(mass=None, visuals=[], collisions=[])

    # ---------------------------------------------------------------- bracket (bimanual frame + top camera bar)
    bracket = build_bracket(spec, vis_dir, col_dir)
    manifest["bracket"] = bracket

    # ---------------------------------------------------------------- write URDFs / MJCF
    (ASSET / "urdf").mkdir(exist_ok=True)
    write_urdf(ASSET / "urdf/openyam.urdf", "openyam", links, joints, prefix="", mesh_rel="../meshes")
    for p in ("follower_l_", "follower_r_"):
        write_urdf(ASSET / f"urdf/openyam_{p[:-1]}.urdf", f"openyam_{p[:-1]}", links, joints, prefix=p, mesh_rel="../meshes")
    write_bimanual(ASSET / "urdf/openyam_bimanual.urdf", links, joints, spec, bracket)
    (ASSET / "mjcf").mkdir(exist_ok=True)
    write_mjcf(ASSET / "mjcf/openyam.xml", links, joints, spec)
    # manifest
    (ASSET / "build").mkdir(exist_ok=True)
    def jsonable(o):
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, (np.floating,)):
            return float(o)
        return str(o)
    man_links = {k: dict(mass=v.get("mass"), com=list(map(float, v["com"])) if v.get("com") is not None else None)
                 for k, v in links.items()}
    manifest["link_mass"] = man_links
    manifest["inertia_fixes"] = inertia_fixes
    manifest["total_arm_mass_with_gripper"] = sum(v["mass"] for v in links.values() if v.get("mass"))
    (ASSET / "build/manifest.json").write_text(json.dumps(manifest, indent=1, default=jsonable))
    print(json.dumps({"total_mass": manifest["total_arm_mass_with_gripper"], "hand_mass": hm, "tip_z": tip_z,
                      "cam": list(map(float, optical_origin))}, indent=1))


def _rbox(size, center, r=0.002):
    """Box with lightly rounded edges (visual only)."""
    try:
        import manifold3d  # noqa: F401
        b = trimesh.creation.box(size)
        return b.apply_translation(center)
    except Exception:
        return trimesh.creation.box(size).apply_translation(center)


def _extrusion(length, w, h, axis, center, slot_depth=0.006, slot_w=0.0082):
    """Aluminium T-slot extrusion approximated as a box with one centred slot per long face (visual)."""
    import trimesh.creation as tc

    # outline in the (u, v) cross-section plane, extruded along `axis`
    from shapely.geometry import box as sbox

    poly = sbox(-w / 2, -h / 2, w / 2, h / 2)
    for cu, cv, du, dv in ((0, h / 2, slot_w, 2 * slot_depth), (0, -h / 2, slot_w, 2 * slot_depth),
                           (w / 2, 0, 2 * slot_depth, slot_w), (-w / 2, 0, 2 * slot_depth, slot_w)):
        poly = poly.difference(sbox(cu - du / 2, cv - dv / 2, cu + du / 2, cv + dv / 2))
    m = tc.extrude_polygon(poly, length)
    m.apply_translation([0, 0, -length / 2])
    R = {"x": trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0]) @ trimesh.transformations.rotation_matrix(math.pi / 2, [0, 0, 1]),
         "y": trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0]),
         "z": np.eye(4)}[axis]
    m.apply_transform(R)
    m.apply_translation(center)
    return m


def build_bracket(spec, vis_dir, col_dir):
    """Anvil OpenYAM 'middle bracket' for the Wheeled Lift Base, rebuilt parametrically from the numbers of
    Anvil's own CAD/sim (specs/reference/anvil_sdk_openyam_v2.yaml: stand_lift_bracket).

    Frame = Anvil `robot_mount` = lift top-plate surface on the column axis; +X forward (the arms reach +X),
    +Y robot left, Z up. Rail 60x30 extrusion, 800 mm, x 0.05..0.11, z 0..0.03; YAM base plates (10 mm) sit on it,
    so the arm base frames are at z 0.04. Pole 30x30 from the rail top to z 0.765; camera mount + ball head on top.
    """
    ref = yaml.safe_load(REF.read_text())
    st = ref["stand_lift_bracket"]
    rail, pole = st["rail"], st["pole"]
    parts = []  # (mesh, material)
    rx = (rail["x"][0] + rail["x"][1]) / 2
    rw, rh = rail["x"][1] - rail["x"][0], rail["z"][1] - rail["z"][0]
    parts.append((_extrusion(rail["length"], rw, rh, "y", (rx, 0, rh / 2)), "arm_black"))
    px, py = (pole["x"][0] + pole["x"][1]) / 2, 0.0
    pw = pole["x"][1] - pole["x"][0]
    ph = pole["z"][1] - pole["z"][0]
    parts.append((_extrusion(ph, pw, pw, "z", (px, py, pole["z"][0] + ph / 2)), "arm_black"))
    cmb, bh = st["camera_mount_box"], st["ball_head_box"]
    parts.append((trimesh.creation.box(np.array(cmb["half"]) * 2).apply_translation(cmb["center"]), "arm_black"))
    ball = trimesh.creation.icosphere(subdivisions=3, radius=0.012).apply_translation([bh["center"][0] - 0.01, 0, bh["center"][2]])
    parts.append((ball, "aluminium_bead_blasted"))
    parts.append((trimesh.creation.box([0.02, 0.026, 0.022]).apply_translation([bh["center"][0] + 0.006, 0, bh["center"][2]]), "arm_black"))
    # 4 clamps gripping the lift top plate edge-on (under the rail)
    cl = st["clamps"]
    for xr in cl["x"]:
        for sy in (1, -1):
            cy = sy * (cl["y_abs"][0] + cl["y_abs"][1]) / 2
            parts.append((trimesh.creation.box([xr[1] - xr[0], cl["y_abs"][1] - cl["y_abs"][0], cl["z"][1] - cl["z"][0]])
                          .apply_translation([(xr[0] + xr[1]) / 2, cy, (cl["z"][0] + cl["z"][1]) / 2]), "aluminium_bead_blasted"))
    vis = trimesh.util.concatenate([m for m, _ in parts if _ == "arm_black"])
    vis.export(vis_dir / "bracket.obj")
    trimesh.util.concatenate([m for m, _ in parts if _ != "arm_black"]).export(vis_dir / "bracket_metal.obj")
    cols = []
    boxes = [((rw, rail["length"], rh), (rx, 0, rh / 2)), ((pw, pw, ph), (px, py, pole["z"][0] + ph / 2)),
             (tuple(np.array(cmb["half"]) * 2), tuple(cmb["center"])), (tuple(np.array(bh["half"]) * 2), tuple(bh["center"]))]
    for k, (size, ctr) in enumerate(boxes):
        bx = trimesh.creation.box(size).apply_translation(ctr)
        bx.export(col_dir / f"bracket_c{k}.obj")
        cols.append(f"bracket_c{k}.obj")
    # ---- alternative: the rectangular frame with U-handles seen in the shop/setup photos (measured-from-photo)
    fw = spec["bracket"]["frame_with_handles"]["value"]
    fparts = []
    L_, D_, bw, bh_ = fw["outer_y"], fw["outer_x"], fw["bar_x"], fw["bar_z"]
    for sx in (1, -1):  # front (+X) and back (-X) 4080 bars along Y
        fparts.append(_extrusion(L_, bw, bh_, "y", (sx * (D_ / 2 - bw / 2), 0, bh_ / 2)))
    ew = fw["end_member_y"]
    for sy in (1, -1):
        fparts.append(trimesh.creation.box([D_ - 2 * bw, ew, bh_]).apply_translation([0, sy * (L_ / 2 - ew / 2), bh_ / 2]))
        hl, hw, hh = fw["handle"]  # U-handle on each end member: grip along X
        y0 = sy * (L_ / 2 - ew / 2)
        fparts.append(trimesh.creation.box([hl, hw, 0.02]).apply_translation([0, y0, bh_ + hh - 0.01]))
        for lx in (1, -1):
            fparts.append(trimesh.creation.box([0.022, hw, hh]).apply_translation([lx * (hl / 2 - 0.011), y0, bh_ + hh / 2]))
    cbx, cby, cbh = fw["camera_bar"]
    cb_ctr = fw["camera_bar_base"]
    fparts.append(_extrusion(cbh, cbx, cby, "z", (cb_ctr[0], cb_ctr[1], cb_ctr[2] + cbh / 2)))
    tcf = fw["top_camera"]
    fparts.append(trimesh.creation.box([0.05, 0.06, 0.004]).apply_translation([cb_ctr[0] + cbx / 2 + 0.025, tcf["xyz"][1], cb_ctr[2] + cbh - 0.03]))
    trimesh.util.concatenate(fparts).export(vis_dir / "bracket_frame.obj")
    fcols = []
    fboxes = [((bw, L_, bh_), (D_ / 2 - bw / 2, 0, bh_ / 2)), ((bw, L_, bh_), (-D_ / 2 + bw / 2, 0, bh_ / 2)),
              ((D_ - 2 * bw, ew, bh_), (0, L_ / 2 - ew / 2, bh_ / 2)), ((D_ - 2 * bw, ew, bh_), (0, -L_ / 2 + ew / 2, bh_ / 2)),
              ((cbx, cby, cbh), (cb_ctr[0], cb_ctr[1], cb_ctr[2] + cbh / 2))]
    for k, (size, ctr) in enumerate(fboxes):
        trimesh.creation.box(size).apply_translation(ctr).export(col_dir / f"bracket_frame_c{k}.obj")
        fcols.append(f"bracket_frame_c{k}.obj")
    frame_info = dict(visual="bracket_frame.obj", collisions=fcols, mounts={"left": fw["left_arm_base"], "right": fw["right_arm_base"]},
                      top_cam_xyz=tcf["xyz"], top_cam_rpy=tcf["rpy"], mass=fw["mass"])
    pc = ref["bimanual_mounts"]["pole_cam_joint"]
    mounts = {side: ref["bimanual_mounts"][f"{side}_world_joint"] for side in ("left", "right")}
    return dict(visual="bracket.obj", visual_metal="bracket_metal.obj", collisions=cols, top_cam_xyz=pc["xyz"],
                top_cam_rpy=pc["rpy"], mounts=mounts, mass=spec["bracket"]["mass"]["value"], frame_with_handles=frame_info)


def rot_to_rpy(R):
    from trimesh.transformations import euler_from_matrix

    M = np.eye(4)
    M[:3, :3] = R
    return euler_from_matrix(M, "sxyz")


MATERIAL_RGBA = {
    "arm_black": (0.035, 0.035, 0.038, 1.0),
    "gripper_body": (0.03, 0.03, 0.033, 1.0),
    "printed_black": (0.045, 0.045, 0.045, 1.0),
    "aluminium_bead_blasted": (0.74, 0.745, 0.76, 1.0),
    "camera_silver": (0.78, 0.78, 0.8, 1.0),
    "lens_black": (0.01, 0.01, 0.012, 1.0),
}


def _inertial(v):
    I = v["I"]
    return (f'    <inertial>\n      <origin xyz="{fmt(v["com"])}" rpy="0 0 0"/>\n      <mass value="{v["mass"]:.6g}"/>\n'
            f'      <inertia ixx="{I[0][0]:.6g}" ixy="{I[0][1]:.6g}" ixz="{I[0][2]:.6g}" iyy="{I[1][1]:.6g}" '
            f'iyz="{I[1][2]:.6g}" izz="{I[2][2]:.6g}"/>\n    </inertial>\n')


def write_urdf(path, robot, links, joints, prefix, mesh_rel, header_extra="", wrap=False):
    s = [f'<?xml version="1.0"?>\n<!-- Generated by assets/openyam/tools/build_openyam.py; do not edit. -->\n'
         f'<!-- OpenYAM (Anvil Robotics) twin: i2RT YAM v1 kinematics/inertials (MIT) + Anvil gripper CAD '
         f'(CERN-OHL-S-2.0) + Anvil joint names/limits. See specs/openyam.yaml for every number and its source. -->\n'
         f'<robot name="{robot}">\n']
    for mat, rgba in MATERIAL_RGBA.items():
        s.append(f'  <material name="{mat}"><color rgba="{fmt(rgba, 4)}"/></material>\n')
    s.append(body_xml(links, joints, prefix, mesh_rel))
    s.append("</robot>\n")
    Path(path).write_text("".join(s))


def body_xml(links, joints, prefix, mesh_rel):
    s = []
    for name, v in links.items():
        s.append(f'  <link name="{prefix}{name}">\n')
        if v.get("mass"):
            s.append(_inertial(v))
        for fn, mat in v.get("visuals", []):
            s.append(f'    <visual name="{prefix}{fn[:-4]}">\n      <origin xyz="0 0 0" rpy="0 0 0"/>\n'
                     f'      <geometry><mesh filename="{mesh_rel}/visual/{fn}"/></geometry>\n'
                     f'      <material name="{mat}"/>\n    </visual>\n')
        for fn in v.get("collisions", []):
            s.append(f'    <collision name="{prefix}{fn[:-4]}">\n      <origin xyz="0 0 0" rpy="0 0 0"/>\n'
                     f'      <geometry><mesh filename="{mesh_rel}/collision/{fn}"/></geometry>\n    </collision>\n')
        s.append("  </link>\n")
    for j in joints:
        jtype = "continuous" if j["type"] == "revolute" else j["type"]
        s.append(f'  <joint name="{prefix}{j["name"]}" type="{jtype}">\n'
                 f'    <origin xyz="{fmt(j["xyz"], 9)}" rpy="{fmt(j["rpy"], 12)}"/>\n'
                 f'    <parent link="{prefix}{j["parent"]}"/>\n    <child link="{prefix}{j["child"]}"/>\n')
        if j["type"] != "fixed":
            # CONTRACT: no limits in the model, ever. Revolute joints are written as `continuous`, the
            # prismatic finger joints carry no <limit>. Vendor ranges/ratings live in specs/openyam.yaml only.
            s.append(f'    <axis xyz="{fmt(j["axis"])}"/>\n'
                     f'    <dynamics damping="{j["damping"]:.6g}" friction="{j["friction"]:.6g}"/>\n')
            if j.get("mimic"):
                s.append(f'    <mimic joint="{prefix}{j["mimic"]}" multiplier="1" offset="0"/>\n')
        s.append("  </joint>\n")
    return "".join(s)


def write_bimanual(path, links, joints, spec, bracket_info):
    b = spec["bracket"]
    s = ['<?xml version="1.0"?>\n<!-- Generated by assets/openyam/tools/build_openyam.py; do not edit. -->\n'
         '<!-- Bimanual OpenYAM on Anvil\'s lift bracket. Root "world" = Anvil robot_mount = lift top-plate surface on '
         'the column axis (= bracket bottom face), Z up, +X toward the workspace, +Y robot left. Mounts, pole camera '
         'and frames from Anvil SDK 2.0.0b4 (specs/reference/anvil_sdk_openyam_v2.yaml). -->\n<robot name="openyam_bimanual">\n']
    for mat, rgba in MATERIAL_RGBA.items():
        s.append(f'  <material name="{mat}"><color rgba="{fmt(rgba, 4)}"/></material>\n')
    s.append('  <link name="world"/>\n')
    s.append('  <link name="bracket">\n')
    bm = b["mass"]["value"]
    s.append(f'    <inertial><origin xyz="0 0 {b["com_z"]["value"]:.4f}"/><mass value="{bm:.4g}"/>'
             f'<inertia ixx="{bm*0.05:.4g}" ixy="0" ixz="0" iyy="{bm*0.02:.4g}" iyz="0" izz="{bm*0.06:.4g}"/></inertial>\n')
    s.append('    <visual name="bracket"><geometry><mesh filename="../meshes/visual/bracket.obj"/></geometry>'
             '<material name="arm_black"/></visual>\n')
    s.append('    <visual name="bracket_metal"><geometry><mesh filename="../meshes/visual/bracket_metal.obj"/></geometry>'
             '<material name="aluminium_bead_blasted"/></visual>\n')
    for fn in bracket_info["collisions"]:
        s.append(f'    <collision name="{fn[:-4]}"><geometry><mesh filename="../meshes/collision/{fn}"/></geometry></collision>\n')
    s.append("  </link>\n")
    s.append('  <joint name="world_bracket_joint" type="fixed"><parent link="world"/><child link="bracket"/>'
             '<origin xyz="0 0 0" rpy="0 0 0"/></joint>\n')
    s.append('  <link name="cam_top_optical"/>\n')
    s.append(f'  <joint name="cam_top_joint" type="fixed"><parent link="bracket"/><child link="cam_top_optical"/>'
             f'<origin xyz="{fmt(bracket_info["top_cam_xyz"])}" rpy="{fmt(bracket_info["top_cam_rpy"])}"/></joint>\n')
    for side, p in (("left", "follower_l_"), ("right", "follower_r_")):
        mnt = bracket_info["mounts"][side]
        s.append(f'  <joint name="{p}bracket_joint" type="fixed"><parent link="bracket"/><child link="{p}link0"/>'
                 f'<origin xyz="{fmt(mnt["xyz"])}" rpy="{fmt(mnt["rpy"])}"/></joint>\n')
        s.append(body_xml(links, joints, p, "../meshes"))
    s.append("</robot>\n")
    Path(path).write_text("".join(s))


def write_mjcf(path, links, joints, spec):
    """Single-arm MJCF (MuJoCo 3.x). Collision = convex hull meshes; equality couples the fingers."""
    J = {j["child"]: j for j in joints}
    children = {}
    for j in joints:
        children.setdefault(j["parent"], []).append(j["child"])
    act = spec["drives"]["anvil_teleop"]
    meshes, out = [], []

    def body(name, depth):
        v = links[name]
        ind = "  " * depth
        j = J.get(name)
        if j is not None:
            q = trimesh.transformations.quaternion_from_euler(*j["rpy"], "sxyz")
            gc = ' gravcomp="1"' if spec["drives"].get("mjcf_gravcomp", True) else ""
            out.append(f'{ind}<body name="{name}" pos="{fmt(j["xyz"], 9)}" quat="{fmt(q, 12)}"{gc}>\n')
        else:
            out.append(f'{ind}<body name="{name}" pos="0 0 0">\n')
        if v.get("mass"):
            I = np.asarray(v["I"])
            out.append(f'{ind}  <inertial pos="{fmt(v["com"])}" mass="{v["mass"]:.6g}" fullinertia="{I[0,0]:.6g} {I[1,1]:.6g} '
                       f'{I[2,2]:.6g} {I[0,1]:.6g} {I[0,2]:.6g} {I[1,2]:.6g}"/>\n')
        if j is not None and j["type"] != "fixed":
            typ = "hinge" if j["type"] == "revolute" else "slide"
            out.append(f'{ind}  <joint name="{j["name"]}" type="{typ}" axis="{fmt(j["axis"])}" limited="false" '
                       f'damping="{j["damping"]:.4g}" frictionloss="{j["friction"]:.4g}" armature="{spec["joints"][j["name"] if j["name"] in spec["joints"] else "finger_joint1"]["armature"]["value"]:.4g}"/>\n')
        for fn, mat in v.get("visuals", []):
            mn = fn[:-4]
            meshes.append(f'    <mesh name="{mn}" file="visual/{fn}"/>\n')
            out.append(f'{ind}  <geom type="mesh" mesh="{mn}" class="visual" material="{mat}"/>\n')
        for fn in v.get("collisions", []):
            mn = fn[:-4]
            meshes.append(f'    <mesh name="{mn}" file="collision/{fn}"/>\n')
            cls = "pad" if "finger_c" in fn else "collision"
            out.append(f'{ind}  <geom type="mesh" mesh="{mn}" class="{cls}"/>\n')
        if name == "hand_tcp":
            out.append(f'{ind}  <site name="hand_tcp" size="0.005"/>\n')
        if name == "cam_wrist_optical":
            out.append(f'{ind}  <camera name="cam_wrist" mode="fixed" quat="0 1 0 0" fovy="{spec["camera_module"]["default_lens_vfov_deg"]["value"]}"/>\n')
        for c in children.get(name, []):
            body(c, depth + 1)
        out.append(f"{ind}</body>\n")

    body("link0", 2)
    acts = []
    for i, jn in enumerate(["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]):
        kp, kd = act["kp"][i], act["kd"][i]
        acts.append(f'    <position name="{jn}" joint="{jn}" kp="{kp}" kv="{kd}" ctrllimited="false" forcelimited="false"/>\n')
    gp = spec["drives"]["gripper"]
    acts.append(f'    <position name="finger_joint1" joint="finger_joint1" kp="{gp["stiffness"]}" kv="{gp["damping"]}" '
                f'ctrllimited="false" forcelimited="false"/>\n')
    mats = "".join(f'    <material name="{k}" rgba="{fmt(v, 4)}"/>\n' for k, v in MATERIAL_RGBA.items())
    xml = f"""<mujoco model="openyam">
  <!-- Generated by assets/openyam/tools/build_openyam.py; do not edit. See specs/openyam.yaml. -->
  <compiler angle="radian" meshdir="../meshes" autolimits="false"/>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <default>
    <default class="visual"><geom contype="0" conaffinity="0" group="2" density="0"/></default>
    <default class="collision"><geom group="3" density="0" friction="0.4 0.005 0.0001"/></default>
    <default class="pad"><geom group="3" density="0" friction="1.0 0.01 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/></default>
  </default>
  <asset>
{mats}{''.join(sorted(set(meshes)))}  </asset>
  <worldbody>
    <light pos="0 0 2" dir="0 0 -1"/>
{''.join(out)}  </worldbody>
  <contact>
    <exclude body1="left_finger" body2="right_finger"/>
  </contact>
  <equality>
    <joint joint1="finger_joint1" joint2="finger_joint2" polycoef="0 1 0 0 0" solref="0.005 1"/>
  </equality>
  <actuator>
{''.join(acts)}  </actuator>
  <keyframe>
    <key name="home" qpos="{fmt(spec['poses']['anvil_home_a']['value'][:6])} {spec['poses']['anvil_home_a']['value'][6]} {spec['poses']['anvil_home_a']['value'][6]}"
         ctrl="{fmt(spec['poses']['anvil_home_a']['value'][:6])} {spec['poses']['anvil_home_a']['value'][6]}"/>
  </keyframe>
</mujoco>
"""
    Path(path).write_text(xml)


if __name__ == "__main__":
    main()
