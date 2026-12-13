#!/usr/bin/env python3
"""URDF -> OrbLang: write one arm's kinematic tree as an OrbLang library file.

    python orb/tools/urdf2orb.py assets/openyam/urdf/openyam.urdf \
        --spec specs/openyam.yaml --meshes orb/anvil-openyam/meshes/openyam \
        --out orb/anvil-openyam/openyam.gen.orb

What it writes (never hand-edit; rerun instead):
  * one `part "<part_prefix><link>"` per URDF link with mass: mass, com, inertia (rotated into the
    link frame when the URDF's inertial origin has an rpy), visual and collision meshes;
  * `module <module> { param prefix = ""  param gains = ... }`: everything below the root link,
    link by link, joints with type/axis/range/effort/velocity/damping/friction/armature, position
    drives (kp/kd from the spec's `drives`), `mimic` for URDF <mimic> joints; joint and link names
    get `${prefix}` so the same chain is `joint1` on a single arm and `follower_l_joint1` on the bench;
  * massless fixed leaf links become `sensor`s on their parent (the TCP frame; `*_optical` camera
    frames become `type = "camera"` sensors turned from the ROS optical convention, +Z forward /
    +Y down, to Orb's, +X forward / +Z up).
Mesh paths are rewritten to `--meshes` (relative to the output file's folder).
"""
import argparse
import hashlib
import math
import os
import xml.etree.ElementTree as ET

try:
    import yaml
except ImportError:  # the Orb venv may not have PyYAML; the spec is only needed for gains/armature
    yaml = None


def floats(s, n=3, default=0.0):
    if s is None:
        return [default] * n
    v = [float(x) for x in s.split()]
    return v


def rpy_to_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mat_t(a):
    return [[a[j][i] for j in range(3)] for i in range(3)]


def mat_to_quat(m):
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        w, x, y, z = (m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        w, x, y, z = (m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        w, x, y, z = (m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s
    if w < 0:
        w, x, y, z = -w, -x, -y, -z
    return [w, x, y, z]


def physical(I):
    """principal moments positive and satisfying the triangle inequality (Jacobi eigenvalues)."""
    a = [row[:] for row in I]
    for _ in range(50):
        p, q = max(((0, 1), (0, 2), (1, 2)), key=lambda pq: abs(a[pq[0]][pq[1]]))
        if abs(a[p][q]) < 1e-18:
            break
        th = 0.5 * math.atan2(2 * a[p][q], a[q][q] - a[p][p])
        c, s_ = math.cos(th), math.sin(th)
        J = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
        J[p][p] = J[q][q] = c
        J[p][q], J[q][p] = s_, -s_
        a = mat_mul(mat_t(J), mat_mul(a, J))
    e = sorted(a[i][i] for i in range(3))
    return e[0] > 0 and e[0] + e[1] >= e[2] * (1 - 1e-6)


def num(x):
    if abs(x) < 1e-12:
        return "0"
    return f"{x:.6g}"


def vec(v):
    return "[" + ", ".join(num(x) for x in v) + "]"


def leaf(spec, *path, default=None):
    """spec value at path; leaves are {value, unit, ...} dicts in specs/openyam.yaml."""
    cur = spec
    for p in path:
        if not isinstance(cur, dict) or p not in cur:
            return default
        cur = cur[p]
    if isinstance(cur, dict) and "value" in cur:
        return cur["value"]
    return cur


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf")
    ap.add_argument("--spec", default=None)
    ap.add_argument("--meshes", required=True, help="folder holding the URDF's meshes (visual/, collision/), as seen from --out")
    ap.add_argument("--out", required=True)
    ap.add_argument("--module", default="openyam_chain")
    ap.add_argument("--part-prefix", default="openyam_")
    ap.add_argument("--vendor", default="Anvil Robotics, Inc.")
    ap.add_argument("--links", default=None,
                    help="parts-only mode: comma-separated links to emit as parts (no module), plus a `let <frames-name>` "
                         "with the pose of every fixed child of those links (where arms and cameras mount)")
    ap.add_argument("--frames-name", default="openyam_mount_frames")
    a = ap.parse_args()

    raw = open(a.urdf, "rb").read()
    robot = ET.fromstring(raw)
    spec = {}
    spec_sha = "none"
    if a.spec:
        sraw = open(a.spec, "rb").read()
        spec_sha = hashlib.sha256(sraw).hexdigest()[:12]
        if yaml is None:
            raise SystemExit("urdf2orb: PyYAML is needed to read --spec (pip install pyyaml)")
        spec = yaml.safe_load(sraw)

    colors = {}
    for m in robot.findall("material"):
        c = m.find("color")
        if c is not None:
            colors[m.get("name")] = floats(c.get("rgba"), 4)

    links = {l.get("name"): l for l in robot.findall("link")}
    joints = robot.findall("joint")
    child_of = {j.find("child").get("link"): j for j in joints}
    kids = {}
    for j in joints:
        kids.setdefault(j.find("parent").get("link"), []).append(j)
    roots = [n for n in links if n not in child_of]
    assert len(roots) == 1, f"one root link expected, got {roots}"
    root = roots[0]
    urdf_dir = os.path.dirname(os.path.abspath(a.urdf))

    def mass_of(name):
        i = links[name].find("inertial")
        return float(i.find("mass").get("value")) if i is not None else 0.0

    def mesh_path(fn):
        absf = os.path.normpath(os.path.join(urdf_dir, fn))
        meshes_root = os.path.normpath(os.path.join(urdf_dir, "..", "meshes"))
        rel = os.path.relpath(absf, meshes_root)
        return f"{a.meshes.rstrip('/')}/{rel}"

    def geoms(name, ind):
        out = []
        for role in ("visual", "collision"):
            for g in links[name].findall(role):
                o = g.find("origin")
                xyz = floats(o.get("xyz")) if o is not None else [0, 0, 0]
                rpy = floats(o.get("rpy")) if o is not None else [0, 0, 0]
                geo = g.find("geometry")[0]
                attrs = []
                if geo.tag == "mesh":
                    shape = "mesh"
                    attrs.append(f'file = "{mesh_path(geo.get("filename"))}"')
                    if geo.get("scale"):
                        attrs.append(f"scale = {vec(floats(geo.get('scale')))}")
                elif geo.tag == "box":
                    shape = "box"
                    attrs.append(f"size = {vec(floats(geo.get('size')))} m")
                elif geo.tag == "cylinder":
                    shape = "cylinder"
                    attrs.append(f"radius = {num(float(geo.get('radius')))} m  length = {num(float(geo.get('length')))} m")
                elif geo.tag == "sphere":
                    shape = "sphere"
                    attrs.append(f"radius = {num(float(geo.get('radius')))} m")
                else:
                    continue
                if any(abs(x) > 1e-12 for x in xyz):
                    attrs.append(f"at = {vec(xyz)} m")
                if any(abs(x) > 1e-12 for x in rpy):
                    attrs.append(f"rpy = {vec(rpy)} rad")
                if role == "visual":
                    mat = g.find("material")
                    rgba = None
                    if mat is not None:
                        c = mat.find("color")
                        rgba = floats(c.get("rgba"), 4) if c is not None else colors.get(mat.get("name"))
                    if rgba:
                        attrs.append('color = "#%02x%02x%02x"' % tuple(int(round(max(0, min(1, x)) * 255)) for x in rgba[:3]))
                out.append(f'{ind}{role} "{shape}" {{ ' + "  ".join(attrs) + " }")
        return out

    def inertial(name, ind):
        i = links[name].find("inertial")
        if i is None:
            return []
        m = float(i.find("mass").get("value"))
        o = i.find("origin")
        com = floats(o.get("xyz")) if o is not None else [0, 0, 0]
        rpy = floats(o.get("rpy")) if o is not None and o.get("rpy") else [0, 0, 0]
        t = i.find("inertia")
        ixx, iyy, izz, ixy, ixz, iyz = (float(t.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"))
        I = [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]
        if any(abs(x) > 1e-12 for x in rpy):  # into the link frame: R I R^T
            R = rpy_to_mat(*rpy)
            I = mat_mul(mat_mul(R, I), mat_t(R))
        note = []
        if not physical(I):  # e.g. URDF off-diagonals larger than the body allows: keep the diagonal
            d = [I[0][0], I[1][1], I[2][2]]
            note = [f"{ind}# URDF inertia {vec([ixx, iyy, izz, ixy, ixz, iyz])} violates the triangle inequality"
                    f" (not a rigid body); off-diagonals dropped"]
            I = [[d[0], 0, 0], [0, d[1], 0], [0, 0, d[2]]]
        return note + [f"{ind}mass    = {num(m)} kg",
                f"{ind}com     = {vec(com)} m",
                f"{ind}inertia = {vec([I[0][0], I[1][1], I[2][2], I[0][1], I[0][2], I[1][2]])} kg*m2"]

    # gains and armature from the spec
    arm_joints = leaf(spec, "names", "arm_joints", default=[f"joint{i}" for i in range(1, 7)]) or []
    # initial pose: USD default (`pose` variant anvil_home_b, Anvil's ready waypoint)
    home = leaf(spec, "poses", "anvil_home_b", default=None) or leaf(spec, "poses", "anvil_home_a", default=None)
    drives = (spec.get("drives") or {}) if spec else {}
    jspec = (spec.get("joints") or {}) if spec else {}

    lines = []
    W = lines.append
    W("# GENERATED by orb/tools/urdf2orb.py; do not edit. Rerun it when the URDF or the spec changes.")
    W(f"#   urdf: {os.path.relpath(a.urdf)} (sha256:{hashlib.sha256(raw).hexdigest()[:12]})")
    W(f"#   spec: {os.path.relpath(a.spec) if a.spec else 'none'} (sha256:{spec_sha})")
    W("# Kinematics, inertials and meshes are the URDF's (see specs/openyam.yaml for each number's source")
    W("# and confidence); drives are the spec's `drives` gain sets.")
    W("")
    gain_sets = {k: v for k, v in drives.items() if isinstance(v, dict) and "kp" in v}
    if not a.links:
        if gain_sets:
            W("let openyam_gains = {")
            ga = drives.get("gripper_anvil") or {}
            gs = drives.get("gripper") or {}
            for k, v in gain_sets.items():
                # gripper (finger_joint1, N/m): Anvil's gains for the anvil_* sets, the stiff sim gripper for sim_hold
                gg = ga if (k.startswith("anvil") and ga) else gs
                W(f"  {k} = {{ kp = {vec(v['kp'])}, kd = {vec(v['kd'])}, "
                  f"gripper_kp = {num(gg.get('stiffness', 3000.0))}, gripper_kd = {num(gg.get('damping', 60.0))} }},")
            W("}")
        ga = drives.get("gripper_anvil") or {}
        if ga.get("feedforward_close"):
            W(f"# Anvil's gripper closing feed-forward (N on finger_joint1, applied by the controller, not the model):")
            W(f"let openyam_gripper_feedforward_close = {num(float(ga['feedforward_close']))} N")
        W(f'let openyam_model_source = {{ urdf_sha256 = "{hashlib.sha256(raw).hexdigest()}", spec_sha256 = "{spec_sha}" }}')
        W("")

    only = set(a.links.split(",")) if a.links else None
    # parts
    for name in links:
        if mass_of(name) <= 0 or (only is not None and name not in only):
            continue
        W(f'part "{a.part_prefix}{name}" {{')
        W(f'  pn     = "OY-{name.upper()}"')
        W(f'  vendor = "{a.vendor}"')
        W(f'  urdf_link = "{name}"')
        lines.extend(inertial(name, "  "))
        lines.extend(geoms(name, "  "))
        W("}")
        W("")

    if only is not None:
        W(f"# Where things mount on {', '.join(sorted(only))}: each fixed child's pose in its parent link frame")
        W(f"# (at in m, quat [w, x, y, z]; ROS optical camera frames turned to Orb's camera convention).")
        W(f"let {a.frames_name} = {{")
        for j in joints:
            par, c = j.find("parent").get("link"), j.find("child").get("link")
            if par not in only or j.get("type") != "fixed":
                continue
            o = j.find("origin")
            xyz = floats(o.get("xyz")) if o is not None else [0, 0, 0]
            R = rpy_to_mat(*(floats(o.get("rpy")) if o is not None and o.get("rpy") else [0, 0, 0]))
            if c.endswith("_optical"):
                R = mat_mul(R, [[0, -1, 0], [0, 0, -1], [1, 0, 0]])
            key = c.replace("_optical", "")
            W(f"  {key} = {{ at = {vec(xyz)} m, quat = {vec(mat_to_quat(R))} }},")
        W("}")
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        with open(a.out, "w") as f:
            f.write("\n".join(lines) + "\n")
        print(f"wrote {a.out}: parts {sorted(only)} + {a.frames_name}")
        return

    default_gains = "openyam_gains.anvil_teleop" if "anvil_teleop" in gain_sets else "null"
    W(f"module {a.module} {{")
    W('  param prefix = ""')
    W(f"  param gains  = {default_gains}")

    def sensor_for(j, ind):
        c = j.find("child").get("link")
        o = j.find("origin")
        xyz = floats(o.get("xyz")) if o is not None else [0, 0, 0]
        rpy = floats(o.get("rpy")) if o is not None else [0, 0, 0]
        if c.endswith("_optical"):
            # ROS optical frame (+Z forward, +X right, +Y down) -> Orb camera (+X forward, +Z up)
            R = rpy_to_mat(*rpy)
            fix = [[0, -1, 0], [0, 0, -1], [1, 0, 0]]  # columns: orb x,y,z in optical coords
            q = mat_to_quat(mat_mul(R, fix))
            label = "wrist_camera" if "wrist" in c else c.replace("_optical", "")
            return f'{ind}sensor "${{prefix}}{label}" {{ type = "camera"  at = {vec(xyz)} m  quat = {vec(q)}  urdf_frame = "{c}" }}'
        return f'{ind}sensor "${{prefix}}{c}" {{ at = {vec(xyz)} m  rpy = {vec(rpy)} rad }}'

    def emit(link, ind):
        for j in kids.get(link, []):
            c = j.find("child").get("link")
            jt = j.get("type")
            if jt == "fixed" and mass_of(c) <= 0 and not kids.get(c):
                W(sensor_for(j, ind))
                continue
            o = j.find("origin")
            xyz = floats(o.get("xyz")) if o is not None else [0, 0, 0]
            rpy = floats(o.get("rpy")) if o is not None else [0, 0, 0]
            W(f'{ind}link "${{prefix}}{c}" {{')
            if mass_of(c) > 0:
                W(f"{ind}  part = part.{a.part_prefix}{c}")
            if any(abs(x) > 1e-12 for x in xyz):
                W(f"{ind}  at   = {vec(xyz)} m")
            if any(abs(x) > 1e-12 for x in rpy):
                W(f"{ind}  rpy  = {vec(rpy)} rad")
            if jt in ("revolute", "continuous", "prismatic"):
                jn = j.get("name")
                lin = jt == "prismatic"
                ax = floats(j.find("axis").get("xyz")) if j.find("axis") is not None else [1, 0, 0]
                dyn = j.find("dynamics")
                mim = j.find("mimic")
                W(f'{ind}  joint "${{prefix}}{jn}" {{')
                W(f'{ind}    type     = "{"prismatic" if lin else "revolute"}"')
                W(f"{ind}    axis     = {vec(ax)}")
                # NO LIMITS (openyam-bench CONTRACT): the URDF's <limit> lower/upper/effort/velocity are
                # dropped; vendor ranges are reference data in specs/openyam.yaml, safety lives in controls.
                if dyn is not None:
                    if dyn.get("damping"):
                        W(f"{ind}    damping  = {num(float(dyn.get('damping')))}")
                    if dyn.get("friction"):
                        W(f"{ind}    friction = {num(float(dyn.get('friction')))}")
                if home and jn in arm_joints:
                    W(f"{ind}    initial  = {num(home[arm_joints.index(jn)])} rad")
                elif home and lin and mim is None and len(home) > len(arm_joints):
                    W(f"{ind}    initial  = {num(home[len(arm_joints)])} m")
                arm = leaf(jspec, jn, "armature")
                if arm:
                    W(f"{ind}    armature = {num(float(arm))}")
                if mim is not None:
                    W(f'{ind}    mimic      = "${{prefix}}{mim.get("joint")}"')
                    W(f"{ind}    multiplier = {num(float(mim.get('multiplier', 1)))}")
                    if float(mim.get("offset", 0)):
                        W(f"{ind}    offset     = {num(float(mim.get('offset')))} {'m' if lin else 'rad'}")
                elif jn in arm_joints and gain_sets:
                    k = arm_joints.index(jn)
                    W(f"{ind}    kp = gains.kp[{k}]")
                    W(f"{ind}    kd = gains.kd[{k}]")
                elif lin:
                    W(f"{ind}    kp = gains.gripper_kp")
                    W(f"{ind}    kd = gains.gripper_kd")
                W(f"{ind}  }}")
            emit(c, ind + "  ")
            W(f"{ind}}}")

    emit(root, "  ")
    W("}")
    W("")
    W(f"# The root link of the chain above: `link \"link0\" {{ part = part.{a.part_prefix}{root}  {a.module} \"arm\" {{}} }}`")
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, "w") as f:
        f.write("\n".join(lines) + "\n")
    print(f"wrote {a.out}: {sum(1 for n in links if mass_of(n) > 0)} parts, {len(joints)} joints, root {root}")


if __name__ == "__main__":
    main()
