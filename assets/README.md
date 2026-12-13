# assets/: OpenYAM bench kit models

All numbers come from `specs/openyam.yaml`. Each value there carries its source and a confidence level (official,
derived-from-official-CAD, measured-from-photo or inferred). The human dossier is `specs/README.md`.

**The model has no limits (CONTRACT).** Joints have no position limits. Drives have no effort cap and no velocity
cap. Anvil's ranges and the motor ratings appear in `specs/openyam.yaml` as reference data only (`ref_*`).

## openyam/: the arm (twin v2: Anvil OpenYAM v2 frames and inertials)

| Path | What |
|---|---|
| `usd/openyam_arm.usda` (+ `.usdc`) | Single arm with gripper and wrist camera. Root `/openyam_arm`, Isaac-ready articulation |
| `usd/openyam_follower_l.usdc`, `usd/openyam_follower_r.usdc` | Prefixed arms (`follower_l_joint1`, …). Roots are `/left_arm` and `/right_arm` |
| `usd/openyam_bimanual.usda` | Root `/openyam_bimanual` (kind=assembly) with children `left_arm`, `right_arm` and `bracket`; the top camera is `bracket/cam_top_mount/cam_top` |
| `urdf/openyam.urdf` | Single arm. Names `joint1..joint6`, `finger_joint1`, and `finger_joint2` (mimic of `finger_joint1`) |
| `urdf/openyam_follower_{l,r}.urdf`, `urdf/openyam_bimanual.urdf` | Prefixed arms. The bimanual URDF puts both arms on the bracket under a `world` root |
| `mjcf/openyam.xml` | MuJoCo 3.x single arm: position actuators with Anvil gains, gravcomp, finger equality, no limits |
| `meshes/visual/*.obj`, `meshes/collision/*.obj` | Decimated visual meshes and CoACD convex collision parts |
| `tools/` | Regeneration pipeline and QA (see below) |
| `validation/isaac62/`, `validation/isaac61/` | `report.json` and PNG renders from Isaac Sim 6.2 and 6.1. Logs are in `validation/isaac6x.txt` |

### Frames and names

- **Kinematics and inertials are Anvil's.** Every joint origin and axis, every link mass, centre of mass and inertia
  tensor, and the hand, finger, TCP and wrist-camera frames come from Anvil's OpenYAM v2 URDF numbers. We read
  these through the public API of Anvil's SDK (`anvil-robotics` 2.0.0b4, PyPI) and record them in
  `specs/reference/anvil_sdk_openyam_v2.yaml`. Anvil's files are proprietary, so they are not in this repo; only
  the numbers are.
- **Geometry comes from MIT-licensed or public CAD sources.**
  - Arm links: MuJoCo Menagerie `i2rt_yam`. Its body frames equal Anvil's link frames; the rotation check is
    exact. The one difference is that the v2 J1 is 3.3 mm higher.
  - Gripper: Anvil's public gripper STEP files (`anvil-gripper-hw`).
- **`link0` origin = the TOP face of the 10 mm arm base plate.** The plate occupies z −0.010…0. To stand an arm on a
  surface, put `link0` 10 mm above it. In the bimanual asset the arm bases sit at z 0.04001 on top of the 30 mm rail.
- **Zero pose:** the arm is folded back. **Default `pose` variant = `anvil_home_b`**, Anvil's ready pose
  `[0, 0.55, 0.573, 0.2, 0, 0]` rad with the gripper at 0.044 m. At that pose `hand_tcp` is at (0.2719, 0, 0.3638)
  in `link0`.
- **`hand`:**
  - Placed by `link6` + (0, 0, 0.05), rotated by rpy (0, 0, π/2).
  - Axes: +Z = approach; +X = the camera side; the fingers travel along ±Y.
  - `hand_tcp` = `hand` + 0.08 along Z. The fingertips are at `hand` z 0.1027.
- **Fingers:** `finger_joint1` moves `right_finger` along −Y and `finger_joint2` (its mimic) moves `left_finger` along
  +Y. The value is the opening per finger in metres: 0 = pads touching, 0.05 = Anvil's open. Anvil closes to −0.003.
- **Wrist camera:**
  - `.../hand/cam_wrist_optical` is Anvil's `wrist_cam` frame (ROS optical: +Z forward, +Y down). It sits at hand
    (0.074, 0.001, 0.009) and is tilted 47.3° toward the fingers.
  - `.../hand/cam_wrist` is a USD camera, set to the standard lens (82° hFOV).
- **USD paths:** links nest as the importer writes them, e.g. `/openyam_arm/Geometry/link0/link1/.../link6/hand`, and
  joints are at `/openyam_arm/Physics/<joint>`. In the bimanual file every name carries the `follower_l_` or
  `follower_r_` prefix. Each arm is self-contained: physics materials live under `<arm>/PhysicsMaterials` and the
  root joint is internal.
- **Variant sets on each arm root:**
  - `pose` = {`anvil_home_b` (default), `zero`}. Each variant authors the link xforms, the joint state and the drive
    targets. PhysX starts from these values.
  - `control` = {`anvil_teleop` (default), `anvil_teleop_nograv`, `sim_hold`}. Gravity is real on every link unless
    the variant name says otherwise.
    - `anvil_teleop` uses Anvil's MIT gains: kp `[40,65,65,25,12,12]`, kd `[3,4.5,4.5,0.7,0.2,0.2]`. The gripper
      gains are kp 0.1 and kd 0.04 N·m/rad, mapped through r = 0.0174949 m/rad to **326.7 N/m and 130.7 N·s/m** on
      `finger_joint1`. **The controller must add two feed-forwards every physics tick, as Anvil's stack does:**
      - gravity: `g = view.get_gravity_compensation_forces()[:, -num_dofs:]`. PhysX returns 6 root entries
        first, even for a fixed base.
      - grip, only while closing: −45.7 N on `finger_joint1` (0.8 N·m / r) whenever the finger is held more than
        3 mm short of its target.
      - Then call `view.set_dof_actuation_forces(g + grip, idx)`.

      `assets/openyam/tools/validate_isaac.py` (`apply_ff`) is the reference implementation.
    - `anvil_teleop_nograv` (opt-in): the same gains, with `physxRigidBody:disableGravity` on the arm links. This is
      not 1:1 when the arm carries a payload.
    - `sim_hold`: stiff PD (kp `[400,600,500,120,60,40]`, gripper 3000 N/m), gravity ON, no feed-forward needed.
- **Joint dynamics:**
  - Armature (rotor inertia × N²): 0.032 kg·m² on J1–J3, 0.0018 kg·m² on J4–J6, and 2.94 kg on each finger.
  - The finger inertias in Anvil's SDK use 1e-6 placeholder off-diagonals, which make the tensor non-physical (they
    violate the triangle inequality). We keep only the diagonal; see `build/manifest.json` `inertia_fixes`.
  - Friction (`PhysxJointAxisAPI`): static 0.30 / 0.06 N·m, dynamic 0.255 / 0.051 N·m, viscous 0.30 / 0.03 N·m·s/rad
    (authored per degree).
  - Angular drive gains are authored per degree (`stiffness = kp·π/180`).
- **Bracket variantSet `bracket`.** It is on `/openyam_bimanual` and, for consumers that reference the sub-prims one
  at a time, also on `left_arm`, `right_arm` and `bracket`. No selection is authored on those three, so the root's
  selection, or the referencing stage's, decides. The options:
  - `middle_bracket` (default): Anvil's SDK lift bracket, below.
  - `frame_with_handles`: the rectangular 4080 frame from the shop photos (measured-from-photo, ±15–40 mm).
    - The arms are staggered: the left arm sits on the front bar at (0.09, 0.216, 0.05), the right arm on the back bar
      at (−0.09, −0.215, 0.05).
    - The top camera sits on a 2040 bar, 65° down.

  Switch the variant once the real kit is measured. The URDF and MJCF model `middle_bracket` only.
- **The `middle_bracket` variant = Anvil's lift "middle bracket"** (from Anvil's CAD numbers):
  - an 800 mm 60×30 rail at x 0.05–0.11, z 0–0.03;
  - the arm bases at (0.07974, +0.3055, 0.04001) and (0.07974, −0.3045, 0.04001), 0.610 m apart;
  - a 30×30 pole up to z 0.765, carrying the top camera at (0.1441, 0, 0.7248), pitched 60° down toward +X.

  The root frame is Anvil's `robot_mount`, the lift top-plate surface on the column axis. Attach it to
  `assets/kit/usd/lift_base.usda` `top_mount`.

### Regenerate

```bash
# 1) meshes + URDF + MJCF (any machine; Python 3.12 venv)
uv venv /tmp/yamvenv && uv pip install --python /tmp/yamvenv cadquery-ocp trimesh numpy scipy networkx \
   fast-simplification coacd pyyaml lxml shapely mujoco pillow manifold3d
/tmp/yamvenv/bin/python assets/openyam/tools/build_openyam.py --fetch   # pinned Menagerie i2rt_yam + anvil-gripper-hw
# 2) USD (Isaac box, Sim 6.2 pip env)
ssh gpu-box; source ~/isaaclab3/env.sh; cd <clone>
python assets/openyam/tools/cook_split_probe.py                         # only when the collision meshes change: build/cook_split.json
python assets/openyam/tools/isaac_import.py --out /tmp/openyam_import   # Isaac URDF importer
python assets/openyam/tools/usd_post.py --imported /tmp/openyam_import  # drives, friction, materials, cameras, variants, bimanual,
#    faithful convex cooking; usd_post asserts that the pose variant's hand_tcp equals the URDF FK
# 3) validate (6.2 and 6.1)
python assets/openyam/tools/validate_isaac.py --out assets/openyam/validation/isaac62
/opt/IsaacSim/python.sh assets/openyam/tools/validate_isaac.py --out assets/openyam/validation/isaac61
```

**Faithful convex cooking (L12).** Isaac's convex cooking shrinks hulls in two ways, always inside the authored shape:
an absolute ~0.7 mm plane tolerance (small and thin pieces: the finger pad faces sat 0.23-0.37 mm behind the authored
surface, the hulls lost 0.03-10 % of their volume) and at most 64 polygons per cooked hull (dense CoACD hulls still lost
1-5 % at x100; `hullVertexLimit` changes nothing, the 64-vertex limit is never reached). `usd_post.py` therefore authors
every collision hull (arms and bracket) x100 about its points' centroid with a 1/100 scale op (`xformOp:*:cookCentroid`,
`cookScale`; customData `openyam:cook`), and first splits the hulls listed in `build/cook_split.json` into 2-8 convex
pieces (`<hull>_s1..`, customData `openyam:split`) that tile the authored hull exactly (`tools/cook_split.py`).
`tools/cook_split_probe.py` writes that file from PhysX read-backs: a hull whose x100 cooked volume is > 1 % short gets
the smallest split whose cooked total is within 0.5 %. Per arm: 48 hulls -> 114 convex shapes; every hull cooks within
0.92 % of authored (was up to 10 %), the closing pad faces within 0.011 mm (p95), and link masses, inertias and contact
offsets are unchanged (they are authored in world units). Read-backs: jane-hegemon `l12-world/cookfix.md`.

QA helpers:

- `tools/urdf_preview.py`: CPU renders with frames.
- `tools/yam_kin.py`: pure-numpy FK/IK on the URDF.

Validation results (`validation/*/report.json`) are identical in Isaac Sim 6.2.0-rc.14 and 6.1.0-rc.26:

- **Articulation:** 8 DOF, total mass 5.98 kg, and the fixed root follows the referencing prim.
- **Hold at the ready pose after 3 s:**
  - `anvil_teleop` with feed-forward: 0.004 rad (inside the static-friction band).
  - `anvil_teleop_nograv`: 0 rad.
  - `sim_hold`: 0.020 rad.
- **Step sweep:** ±0.4 rad on every joint (`sim_hold`) tracks within 0.021 rad.
- **Grasp:** a 30 mm × 100 mm, 0.1 kg cylinder standing on the table is grasped top-down, then lifted 0.125 m of the
  0.125 m commanded. It holds in all three variants, with the fingers at 14.2–14.6 mm per side.
- **Bimanual:** the file loads as two articulations with prefixed names, in both bracket variants.

### Provenance and licences

| Part | Source | Licence |
|---|---|---|
| Joint origins and axes; link, hand and finger inertials; hand, TCP and wrist-camera frames; bimanual mounts; pole camera; bracket and lift dimensions | Anvil SDK `anvil-robotics` 2.0.0b4, numbers only (`specs/reference/anvil_sdk_openyam_v2.yaml`) | facts; no Anvil files redistributed |
| Arm link meshes | MuJoCo Menagerie `i2rt_yam` @ `370c439` | MIT (© 2025 i2rt robotics) |
| Gripper body, finger mounts, fine-tip finger flanges, camera mount | `github.com/anvil-robotics/anvil-gripper-hw` @ `3dfd4c3` (STEP) | CERN-OHL-S-2.0: derived meshes are shared under the same licence |
| Joint names, gains, gripper mapping | Anvil docs and public repos (`anvil-loader`, `openarm`, `anvil-embodied-ai`) | facts |
| Motor armature and friction | Damiao manuals, Seeed wiki, i2RT, OpenArm (`specs/motors.md`) | facts |
| Bracket rail, pole, clamps, J6 flange disc, lens barrel | parametric, ours | — |

## kit/: camera module, Devbox 2.0, Quest 3S, Wheeled Lift Base

See `assets/kit/README.md`.

- `lift_base.usda`: origin is the floor point under the column. `top_mount` sits at the top-plate surface; this is
  where `/openyam_bimanual` attaches. Height variants run from 0.542 to 0.842 m.
- `devbox.usda`, `camera_module.usda` and `quest3s.usda` are also provided.
