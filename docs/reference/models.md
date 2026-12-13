# Models and assets

The twin's robot models live under [`assets/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/assets):
the OpenYAM arm with gripper and wrist camera in `assets/openyam/` (URDF, MJCF, USD) and the hardware around it in
`assets/kit/` (lift base, Devbox, camera module, Quest 3S, USD only). This page lists every file, the articulation
structure, the variant sets, drives and materials, how to rebuild and validate, provenance and licences, and the known
issues. Every number comes from the [specs dossier](specs.md).

![Both arms on the middle bracket in Isaac Sim 6.1, ready pose](../media/twin/bimanual_middle_bracket.jpg)

*`openyam_bimanual.usda`, bracket variant `middle_bracket`, pose `anvil_home_b`, rendered by `validate_isaac.py` in
Isaac Sim 6.1 ([`validation/isaac61`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/assets/openyam/validation/isaac61)).*

## Files

All paths are under [`assets/openyam/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/assets/openyam).
Everything except `tools/` and `validation/` is generated: edit the specs or the tools, never the outputs.

| File | What it is | Use it for |
|---|---|---|
| `urdf/openyam.urdf` | Single arm with gripper. Joints `joint1`..`joint6`, `finger_joint1`, `finger_joint2` (mimic of `finger_joint1`); fixed frames `hand`, `hand_tcp`, `cam_wrist_optical` | Kinematics (FK/IK in `openyam_bench`), ROS tools, any URDF importer |
| `urdf/openyam_follower_l.urdf`, `urdf/openyam_follower_r.urdf` | The same arm with the `follower_l_` / `follower_r_` prefix on every link and joint | One arm of the bench under Anvil's ROS names |
| `urdf/openyam_bimanual.urdf` | `world` → `bracket` → both followers at the `middle_bracket` mounts, plus `cam_top_optical` | Bench-frame geometry. `openyam_bench/specs.py` reads the arm bases and top camera from it |
| `mjcf/openyam.xml` | MuJoCo 3.x single arm: position actuators, `gravcomp="1"` on every body, finger equality constraint, no limits | MuJoCo experiments |
| `usd/openyam_arm.usda` (+ `openyam_arm.usdc`) | Single arm, root `/openyam_arm`. The `.usda` is a thin wrapper that references the `.usdc` | Isaac Sim, one arm |
| `usd/openyam_follower_l.usdc`, `usd/openyam_follower_r.usdc` | Prefixed arms, roots `/left_arm` and `/right_arm` | Referenced by the bimanual file |
| `usd/openyam_bimanual.usda` | Root `/openyam_bimanual` (kind `assembly`) with `left_arm`, `right_arm` and `bracket`; top camera at `bracket/cam_top_mount/cam_top` | Isaac Sim, the whole arm side of the bench. The composed stage references its sub-prims |
| `meshes/visual/*.obj` (17 files) | Decimated visual meshes: `link0`..`link5`, `link6_flange`, gripper base, finger mounts and flanges, camera mount and lens, two bracket variants | Shared by URDF, MJCF, USD and Orb |
| `meshes/collision/*.obj` (60 files) | CoACD convex parts per link | Collision |
| `build/manifest.json` | Pinned upstream commits, per-link source, collision hull counts, Menagerie-vs-Anvil frame check, inertia fixes, bracket mounts, total mass | Provenance and QA |
| `tools/` | The pipeline: `build_openyam.py`, `isaac_import.py`, `usd_post.py`, `looks.py`, `strip_logo.py`, `validate_isaac.py`, plus `urdf_preview.py` (CPU renders with frames) and `yam_kin.py` (numpy FK/IK) | Regenerating and checking |
| `validation/isaac62/`, `validation/isaac61/`, `validation/isaac6x.txt` | `report.json` and PNG renders per Isaac version, plus the run logs | Evidence |

The kit files are listed under [Kit USDs](#kit-usds).

## Articulation structure and prim paths

One arm is one articulation with 8 DOF: six revolute arm joints, the driven prismatic `finger_joint1`, and
`finger_joint2`, which follows it.

```text
link0 ─joint1─ link1 ─joint2─ link2 ─joint3─ link3 ─joint4─ link4 ─joint5─ link5 ─joint6─ link6
  link6 ─hand_joint (fixed)─ hand
    hand ─finger_joint1 (prismatic, along −Y)─ right_finger
    hand ─finger_joint2 (prismatic, along +Y, mimic of finger_joint1)─ left_finger
    hand ─hand_tcp_joint (fixed, +0.08 Z)─ hand_tcp
    hand ─cam_wrist_joint (fixed)─ cam_wrist_optical
```

Frames, from Anvil's SDK numbers:

- `link0` origin is the **top** face of the 10 mm arm base plate; the plate occupies z −0.010…0. To stand an arm on a
  surface, put `link0` 10 mm above it.
- `hand` = `link6` + (0, 0, 0.05), rotated rpy (0, 0, π/2). +Z is the approach, +X the camera side, the fingers move
  along ±Y.
- `hand_tcp` = `hand` + 0.08 along Z. The fine-tip fingertips are at `hand` z 0.1027.
- `finger_joint1` is the opening per finger in metres: 0 = pads touching, 0.05 = Anvil's open command; Anvil closes to
  −0.003 to squeeze.
- `cam_wrist_optical` is Anvil's `wrist_cam` frame (ROS optical, +Z forward, +Y down) at hand (0.074, 0.001, 0.009),
  tilted 47.3° toward the fingers.
- At the default ready pose `hand_tcp` is at (0.2719, 0, 0.3638) in `link0`.

USD paths follow the Isaac URDF importer:

| What | Single arm | Bimanual file (left; right uses `right_arm` / `follower_r_`) |
|---|---|---|
| Articulation root (fixed base) | `/openyam_arm/Geometry/link0` | `/openyam_bimanual/left_arm/Geometry/follower_l_link0` |
| Links | nested: `/openyam_arm/Geometry/link0/link1/.../link6/hand` | `.../Geometry/follower_l_link0/.../follower_l_link6/follower_l_hand` |
| Joints | `/openyam_arm/Physics/<joint>` | `/openyam_bimanual/left_arm/Physics/follower_l_<joint>` |
| Wrist camera (USD `Camera`) | `.../hand/cam_wrist` | `.../follower_l_hand/cam_wrist` |
| Physics materials | `/openyam_arm/PhysicsMaterials/{finger_pad, anodized_aluminium}` | `/openyam_bimanual/left_arm/PhysicsMaterials/...` |
| Top camera | (none) | `/openyam_bimanual/bracket/cam_top_mount/cam_top` |

Each arm is self-contained: no relationship points outside its subtree and the root joint is internal, so
`left_arm`, `right_arm` and `bracket` can be referenced one at a time. That is what the
[composed stage](scenes.md) does. In the composed bench the articulation roots are
`/World/Bench/{left,right}_arm/Geometry/follower_{l,r}_link0`. Find wrist cameras by name, not by a fixed path.

## Variant sets

| VariantSet | On | Values (default first) | What it switches |
|---|---|---|---|
| `pose` | each arm root | `anvil_home_b`, `zero` | Link xforms, joint state and drive targets. `anvil_home_b` is Anvil's ready pose `[0, 0.55, 0.573, 0.2, 0, 0]` rad, gripper 0.044 m. PhysX starts from these values |
| `control` | each arm root | `anvil_teleop`, `anvil_teleop_nograv`, `sim_hold` | Drive gains, gravity on the arm links, and the `openyam:gripper_feedforward_N` custom data |
| `bracket` | `/openyam_bimanual`, and also on `left_arm`, `right_arm`, `bracket` | `middle_bracket`, `frame_with_handles` | Arm mount poses, bracket geometry, top camera pose and bracket mass. The three sub-prims carry no selection of their own, so the root's (or the referencing stage's) selection decides |

### `control` variants and the feed-forward

| Variant | Arm gains | Gripper drive (`finger_joint1`) | Gravity on arm links | The controller must add |
|---|---|---|---|---|
| `anvil_teleop` (default) | Anvil MIT: kp `[40, 65, 65, 25, 12, 12]` N·m/rad, kd `[3, 4.5, 4.5, 0.7, 0.2, 0.2]` N·m·s/rad | 326.7 N/m, 130.7 N·s/m (Anvil kp 0.1, kd 0.04 through r = 0.0174949 m/rad) | on | Gravity feed-forward every physics tick, and −45.7 N on `finger_joint1` while closing |
| `anvil_teleop_nograv` (opt-in) | same | same | off (`physxRigidBody:disableGravity`) | The −45.7 N closing feed-forward only |
| `sim_hold` | kp `[400, 600, 500, 120, 60, 40]`, kd `[20, 30, 25, 4, 2, 1.2]` | 3000 N/m, 60 N·s/m | on | Nothing |

Anvil's real stack adds model-based gravity compensation as a feed-forward torque, so `anvil_teleop` is the 1:1
setting. The reference implementation is `apply_ff` in
[`validate_isaac.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/validate_isaac.py):

1. `g = view.get_gravity_compensation_forces()[:, -num_dofs:]`. PhysX returns 6 root entries first, even for a fixed
   base.
2. Grip, only while closing: −45.7 N (0.8 N·m / r) on `finger_joint1` whenever the finger is held more than 3 mm short
   of its target.
3. `view.set_dof_actuation_forces(g + grip, idx)`.

`anvil_teleop_nograv` is not 1:1 once the arm carries a payload, because the payload's weight is not compensated the
way Anvil's model would. `sim_hold` is a sim-only stiff PD for scenes without a controller; its gains are `inferred`.
The `openyam_bench` Isaac backend applies the feed-forward for you (see [Control overview](control.md)).

### `bracket` variants

| | `middle_bracket` (default) | `frame_with_handles` |
|---|---|---|
| Source | Anvil SDK lift-bracket scene, `official` | Shop and setup photos, `measured-from-photo`, ±15–40 mm |
| Structure | 800 mm 60×30 rail at x 0.05–0.11, z 0–0.03; 30×30 pole to z 0.765 | Rectangular 4080 frame 0.70 × 0.26 m laid flat, U-handles, 2040 camera bar |
| Left arm `link0` | (0.07974, 0.3055, 0.04001) | (0.090, 0.216, 0.050), on the front bar |
| Right arm `link0` | (0.07974, −0.3045, 0.04001) | (−0.090, −0.215, 0.050), on the back bar (staggered) |
| Top camera | (0.1441, 0, 0.7248), 60° down toward +X | (−0.035, −0.050, 0.665), 65° down |
| Mass (custom data) | 2.5 kg (`inferred`) | 5.5 kg |

The frame is Anvil's `robot_mount`: the lift top-plate surface on the column axis, which is also the bracket's bottom
face. Attach `/openyam_bimanual` to `top_mount` of `assets/kit/usd/lift_base.usda`. The URDF and MJCF model
`middle_bracket` only. Which bracket actually ships is open; switch the variant once the real kit is measured.

![Both arms on the frame-with-handles bracket, staggered](../media/twin/bimanual_frame_with_handles.jpg)

*Bracket variant `frame_with_handles` in Isaac Sim 6.1: the arms sit on different bars of the frame.*

## Drives, friction and armature

Drives are `force` type with no `maxForce`. Angular gains are authored per degree (`stiffness = kp·π/180`), as Isaac
expects. Joint friction uses `PhysxJointAxisAPI` (Isaac Sim 6.1 and later).

| Joint | Motor | Armature | Static friction | Dynamic friction | Viscous friction |
|---|---|---|---|---|---|
| `joint1`–`joint3` | DM-J4340P-2EC (40:1) | 0.032 kg·m² | 0.30 N·m | 0.255 N·m | 0.30 N·m·s/rad |
| `joint4`–`joint6` | DM-J4310-2EC (10:1) | 0.0018 kg·m² | 0.06 N·m | 0.051 N·m | 0.03 N·m·s/rad |
| `finger_joint1`, `finger_joint2` | DM-J4310-2EC (gripper) | 2.94 kg each | 1.0 N (URDF/MJCF) | | 5.0 N·s/m (URDF/MJCF) |

- Armature is rotor inertia × gear ratio² (`derived-from-official`). The finger value is the DM4310's 0.0018 kg·m²
  reflected through r = 0.0174949 m/rad (5.88 kg) and split over the two mimic-coupled joints.
- Friction and viscous damping are `inferred` (i2RT's Coulomb feed-forward values; between Damiao readouts and
  OpenArm identification). Dynamic friction is 0.85 × static. Nobody has measured them on a real arm.
- Articulation solver: 32 position iterations, 1 velocity iteration, self-collision off. The two fingers are a
  filtered pair (they interleave when closed).
- `finger_joint2` has no drive. It follows `finger_joint1` through the importer's mimic coupling.

Motor ratings and Anvil's zero-calibration ranges are reference data in `specs/openyam.yaml`, not part of the model:

| Joint | Reference range (deg) | Reference effort | No-load speed (24 V) |
|---|---|---|---|
| J1 | −150 … 180 | 28 N·m (MIT TMAX; rated 12, peak 40) | 5.864 rad/s |
| J2 | 0 … 210 | 28 N·m | 5.864 rad/s |
| J3 | 0 … 230 | 28 N·m | 5.864 rad/s |
| J4 | −95 … 95 | 10 N·m (MIT TMAX; rated 3.5, peak 12.5) | 20.94 rad/s |
| J5 | −90 … 90 | 10 N·m | 20.94 rad/s |
| J6 | −135 … 105 | 10 N·m | 20.94 rad/s |
| `finger_joint1` | 0 … 0.05 m per finger | | |

## No limits in the model

Per the NO LIMITS rule (2026-11-11), no joint in any asset carries a position, velocity or effort limit, and
no drive is capped. Safety limits belong to the controls layer, never here. How the build enforces it:

- `build_openyam.py` writes the revolute joints as URDF `continuous` and the prismatic finger joints with no `<limit>`.
  The MJCF has `limited="false"` on every joint, `ctrllimited="false" forcelimited="false"` on every actuator and
  `autolimits="false"`.
- `usd_post.py` removes `physics:lowerLimit` / `upperLimit` from the arm joints, sets the finger limits to −inf / +inf
  (the importer writes 0 / 0 for limit-less prismatic joints, which would lock them), removes `maxForce` and
  `physxJoint:maxJointVelocity`, and stamps `openyam:no_limits` on each arm root.
- `validate_isaac.py` notes that no limits exist; its sweep only checks tracking.
- On the Orb side, the generated OrbLang drops the URDF's limits and the apply is checked for 0 limit attributes in
  every seam (see [Orb](orb.md)).

See [Conventions and NO LIMITS](conventions.md) for the full rule.

## Materials and looks

Visual looks are `UsdPreviewSurface` inputs from
[`tools/looks.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/looks.py):

| Look | Diffuse | Metallic | Roughness | Used on |
|---|---|---|---|---|
| `arm_black` | (0.008, 0.008, 0.0088) | 0.10 | 0.40 | Arm links: black anodized aluminium, satin |
| `gripper_body` | (0.008, 0.008, 0.0088) | 0.10 | 0.40 | Gripper body |
| `printed_black` | (0.028, 0.028, 0.028) | 0.0 | 0.82 | Printed finger flanges |
| `aluminium_bead_blasted` | (0.62, 0.63, 0.65) | 1.0 | 0.36 | Finger mounts |
| `camera_silver` | (0.70, 0.71, 0.73) | 1.0 | 0.30 | Wrist camera mount and housing |
| `lens_black` | (0.005, 0.005, 0.006) | 0.0 | 0.08 | Lens |

The first arm look (0.022 / 0.35 / 0.42) rendered silver-grey under rim lights in the 4K pour; 0.008 / 0.10 / 0.40
was picked from a four-way render test (`e1a4f93`).
The MJCF uses its own plain `rgba` colours.

The Menagerie meshes carry an engraved "i2RT" wordmark on the −Y face of `link2` and `link3`. Exowatt's arms are
Anvil OpenYAMs, so [`tools/strip_logo.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/strip_logo.py)
fills the 0.5 mm engraving by moving 132 (`link2`) and 135 (`link3`) vertices back to the face plane, with topology
unchanged. `build_openyam.py` applies the same function on every rebuild
(`7753e93`).

Physics materials, inside each arm:

| Material | Static | Dynamic | Restitution | Combine | Contact offset |
|---|---|---|---|---|---|
| `finger_pad` (finger collision parts) | 1.0 | 0.8 | 0.0 | max | 2 mm, torsional patch radius 8 mm (min 4 mm) |
| `anodized_aluminium` (everything else) | 0.4 | 0.3 | 0.05 | average | 4 mm |

The pad values are `inferred` (foam or rubber pad against glazed ceramic or plastic).

## Cameras in the arm asset

The wrist camera is a USD `Camera` at `.../hand/cam_wrist`, placed from the optical frame and set to the standard
lens: horizontal aperture 20.955 mm, vertical 20.955 × 9/16, focal length for 82° hFOV, clipping range 0.01–20 m,
1280×720 at 60 FPS in custom data. The top camera on the bracket uses the same lens. The MJCF wrist camera uses
`fovy="57"`.

Which lens Anvil fits is not stated; the standard lens is an assumption. The fisheye and pseudo-fisheye lenses exist
as variants of `assets/kit/usd/camera_module.usda`, not in the arm asset.

## Regenerate

From [`assets/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/README.md):

```bash
# 1) meshes + URDF + MJCF (any machine; Python 3.12 venv)
uv venv /tmp/yamvenv && uv pip install --python /tmp/yamvenv cadquery-ocp trimesh numpy scipy networkx \
   fast-simplification coacd pyyaml lxml shapely mujoco pillow manifold3d
/tmp/yamvenv/bin/python assets/openyam/tools/build_openyam.py --fetch   # pinned Menagerie i2rt_yam + anvil-gripper-hw
# 2) USD (Isaac box, Sim 6.2 pip env)
ssh gpu-box; source ~/isaaclab3/env.sh; cd <clone>
python assets/openyam/tools/isaac_import.py --out /tmp/openyam_import   # Isaac URDF importer
python assets/openyam/tools/usd_post.py --imported /tmp/openyam_import  # drives, friction, materials, cameras, variants, bimanual
#    (usd_post asserts that the pose variant's hand_tcp equals the URDF FK)
# 3) validate (6.2 and 6.1)
python assets/openyam/tools/validate_isaac.py --out assets/openyam/validation/isaac62
/opt/IsaacSim/python.sh assets/openyam/tools/validate_isaac.py --out assets/openyam/validation/isaac61
```

`build_openyam.py --fetch` clones the pinned Menagerie (`370c439`) and anvil-gripper-hw (`3dfd4c3`) commits.
`usd_post.py` only needs `pxr` with the PhysX schemas; it starts no simulation. After a rebuild, also rerun
`scenes/bench/tools/build_bench.py`, `orb/tools/regen.sh` and `yam specs --sync` (see
[Specs dossier](specs.md#how-to-change-a-number)).

## Validation

`validate_isaac.py` runs headless and writes `report.json` and renders. Its checks:

1. **Articulation** for each `control` variant: DOF names and count, bodies, total mass, and that the fixed root
   follows the referencing prim at a non-origin placement.
2. **Hold**: error after 3 s at the ready pose under gravity.
3. **Sweep** (`sim_hold`): each arm joint steps ±0.4 rad from the ready pose; tracking error, no NaN.
4. **Grasp** in each variant: a 30 mm × 100 mm, 0.1 kg cylinder is grasped top-down and lifted.
5. **Bimanual**: the bimanual file loads as two articulations with prefixed joint names, in both bracket variants.

Results, identical on Isaac Sim 6.2.0-rc.14 and 6.1.0-rc.26 (reports from the 2ddb69c build, 2026-11-11):

| Check | Result |
|---|---|
| Articulation | 8 DOF, total mass 5.984 kg, root follows the prim, in all three variants |
| Hold, `anvil_teleop` with feed-forward | 0.0042 rad max error (inside the static-friction band) |
| Hold, `anvil_teleop_nograv` | 1e-12 rad |
| Hold, `sim_hold` | 0.0197 rad |
| Sweep, `sim_hold` | max error 0.0204 rad, no NaN |
| Grasp, `sim_hold` | held; fingers at 14.6 mm per side; cylinder lifted 0.1247 of 0.125 m |
| Grasp, `anvil_teleop` | held; fingers 14.2 mm; lifted 0.1224 m (feed-forward 45.7 N) |
| Grasp, `anvil_teleop_nograv` | held; fingers 14.2 mm; lifted 0.1226 m |
| Bimanual, `middle_bracket` and `frame_with_handles` | two roots, `follower_l_*` / `follower_r_*` joints |

Each `report.json` holds 9 checks. The logs `validation/isaac62.txt` and `isaac61.txt` print the three hold errors
and "ok" for the other six. After the wordmark strip and the
new look (`7753e93`) the asset was revalidated on
Isaac Sim 6.1 with 9/9 ok according to the commit message; the committed reports were not regenerated by that commit.

![Gripper closed on the 30 mm test cylinder, anvil_teleop variant](../media/twin/grasp_anvil_teleop_closed.jpg)

*Grasp check, `anvil_teleop` with both feed-forwards, fingers closed on the cylinder (Isaac Sim 6.1).*

## Kit USDs

[`assets/kit/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/assets/kit) (added in
`5dfa586`) models the hardware around the arms.
All four files: SI units, Z up, `defaultPrim` set, root kind `component`, `UsdPreviewSurface` looks matching the real
finish, collision geometry in `collision` scopes with `purpose = guide`. The geometry is our own parametric
modelling; no third-party meshes or CAD are included.

| File | Root | What | Physics |
|---|---|---|---|
| `usd/lift_base.usda` | `/lift_base` | Wheeled Lift Base ACC-LIFTBASE: base plate on 4 casters, 2 levelling feet, 2-stage column, top plate | Static collider; `MassAPI` 21.7 kg authored for anyone who makes it dynamic |
| `usd/devbox.usda` | `/devbox` | Anvil Devbox 2.0 tower with the side touchscreen, front and rear panels | Rigid body, 10 kg, one box collider |
| `usd/camera_module.usda` | `/camera_module` | 60 FPS camera, Sony IMX678, with a `UsdGeom.Camera` and an optical frame | Rigid body 0.15 kg (variant `physics` = `dynamic` / `static`) |
| `usd/quest3s.usda` | `/quest3s` | Quest 3S headset, two Touch Plus controllers, 20 W adapter, PD splitter | 5 rigid bodies, convex hulls |
| `tools/build_kit.py` | | Regenerates every USD from its `PARAMS` dict, and rewrites the parameter tables in `assets/kit/README.md` | |
| `tools/check_kit.py` | | Isaac validation: load, height variants, drop test, renders | |

Key prims and variants:

- `/lift_base` origin is the floor point under the column axis, +X forward. `/lift_base/lift` is the moving stage.
  **`/lift_base/lift/top_mount`** is the top-plate surface on the column axis, where `/openyam_bimanual` attaches.
  VariantSet `height` = `min` / `mid` (default) / `max` puts the top surface at 0.542 / 0.692 / 0.842 m. For any other
  height, author `xformOp:translate` on `/lift_base/lift` with Z = height − 0.542.
- **`/lift_base/devbox_mount`** is on the base-plate top (z 0.104) at (−0.245, 0), yaw −90°. Its yaw is `inferred`.
- `camera_module.usda` VariantSet `lens` = `standard` (default, 12.053 mm, pinhole) / `pseudo_fisheye` / `fisheye`. The
  fisheye variants apply `OmniLensDistortionOpenCvFisheyeAPI` with equidistant intrinsics at 1280×720.

Regenerate and validate:

```bash
source /tmp/yamvenv/bin/activate          # usd-core, numpy, trimesh, manifold3d (any env with these works)
python assets/kit/tools/build_kit.py      # writes usd/*.usda (< 5 MB each) and the README tables

# on gpu-box (Isaac Sim 6.2 primary, 6.1 compatibility)
source ~/isaaclab3/env.sh && python assets/kit/tools/check_kit.py --out assets/kit/validation/isaac62
/opt/IsaacSim/python.sh assets/kit/tools/check_kit.py --out assets/kit/validation/isaac61 --quick
```

`check_kit.py` passed on both: `load`, `height_variants` and `drop_scene` all true (6.2 full run with 12 renders; 6.1
`--quick`). In the drop scene the Devbox falls 2 cm onto `devbox_mount` and settles on the base plate.

![Lift base with the Devbox, and the Quest 3S kit on a table](../media/twin/kit_overview.jpg)

*`check_kit.py` overview render in Isaac Sim 6.2: lift base at mid height with the Devbox on its base plate, Quest 3S
kit on a box.*

The full parameter tables with every dimension, source and confidence are in
[`assets/kit/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/README.md). The
hardware itself is described on [Bracket, lift base, Devbox, Quest](hardware/kit.md).

## Provenance and licences

| Part | Source | Licence |
|---|---|---|
| Joint origins and axes; link, hand and finger inertials; hand, TCP and wrist-camera frames; bimanual mounts; pole camera; bracket and lift dimensions | Anvil SDK `anvil-robotics` 2.0.0b4, numbers only (`specs/reference/anvil_sdk_openyam_v2.yaml`) | Facts; no Anvil file is redistributed |
| Arm link meshes | MuJoCo Menagerie `i2rt_yam` @ `370c439` | MIT (© 2025 i2rt robotics) |
| Lineage reference, twin v1 geometry | i2RT `i2rt` @ `c8c29ce` | MIT |
| Gripper body, finger mounts, fine-tip flanges, camera mount | `anvil-robotics/anvil-gripper-hw` @ `3dfd4c3` (STEP) | CERN-OHL-S-2.0; the derived meshes are shared under the same licence |
| Joint names, gains, gripper mapping | Anvil docs and public repos (`anvil-loader`, `openarm`, `anvil-embodied-ai`) | Facts |
| Motor armature and friction | Damiao manuals, Seeed wiki, i2RT, OpenArm (`specs/motors.md`) | Facts |
| Bracket rail, pole, clamps, J6 flange disc, lens barrel; all kit USD geometry | Parametric, ours | |

## Known issues

- **Arm mass.** The model weighs 5.98 kg per arm (Anvil URDF inertials + hand + fingers + 0.15 kg camera); Anvil's
  docs say 5.3 kg with gripper. Unresolved.
- **Finger inertia.** Anvil's SDK gives the finger inertia tensors 1e-6 placeholder off-diagonals that violate the
  triangle inequality. The build keeps only the diagonal (`build/manifest.json` → `inertia_fixes`,
  `2ddb69c`).
- **Wrist camera sees its own lens.** Anvil's optical frame sits inside the asset's 12 mm lens-barrel visual, so with
  the asset's 1 cm near plane the camera rendered its own barrel as a black disc. The `openyam_bench` Isaac backend
  raises the near clip to 2 cm at startup
  (`41dc432`); the asset itself still has 0.01 m.
  If you render from the wrist camera outside `openyam_bench`, set the near clip yourself.
- **Camera vertical FOV.** With a 16:9 aperture and the focal length for 82° hFOV, the vertical FOV comes out at about
  52°, not the 57° Anvil lists. Only the horizontal FOV is matched.
- **Devbox orientation.** The kit's `devbox_mount` turns the Devbox −90° (screen outward, toward −X), while the
  composed stage turns it +90°. Both keep the long side clear of the lift column, but they differ by 180°: with the
  asset's screen on its −Y side, the stage's +90° puts the screen facing the column. Unresolved asset issue; the real
  placement is unverified (see [Bracket, lift base, Devbox, Quest](hardware/kit.md#orientation-on-the-lift-base-open-issue)
  and [Scenes](scenes.md#limitations)).
- **MJCF differences.** The MJCF keyframe `home` is `anvil_home_a` (`[0, 0.437, 0.437, −0.349, 0, 0]`, gripper
  0.022), not the USD default `anvil_home_b`; its gripper actuator uses the `sim_hold` gains (kp 3000, kv 60); it has
  no bracket variants and no feed-forward.
- **Inferred numbers.** Joint friction, damping, pad friction, `sim_hold` gains and the bracket mass are `inferred`.
  The real kit has not been measured.

## Source files

- [`assets/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/README.md)
- [`assets/kit/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/README.md)
- [`assets/openyam/tools/build_openyam.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/build_openyam.py)
- [`assets/openyam/tools/usd_post.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/usd_post.py)
- [`assets/openyam/tools/validate_isaac.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/validate_isaac.py)
- [`assets/openyam/tools/looks.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/looks.py)
- [`assets/openyam/tools/strip_logo.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/strip_logo.py)
- [`assets/openyam/build/manifest.json`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/build/manifest.json)
- [`assets/openyam/mjcf/openyam.xml`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/mjcf/openyam.xml)
- [`assets/openyam/validation/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/assets/openyam/validation)
- [`assets/kit/tools/build_kit.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/tools/build_kit.py)
- [`assets/kit/validation/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/assets/kit/validation)
- [`specs/openyam.yaml`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/openyam.yaml)
