# Orb

The kit is also described in OrbLang, so it can be dropped into any Orb scene and built for MuJoCo, Isaac Sim and
other targets from one source. This page covers the two project folders, their parameters,
how to use them, how the Isaac output relates to the twin's own USD, how to regenerate, and the validation results.

## What Orb is

[The Orb](https://github.com/couplet-physical-ai/orb) is a scene-as-code tool. You describe parts, articulated
assemblies, scenes, inventory items and their lifecycles in **OrbLang**; `orb apply --seam ...` compiles the same
source to MuJoCo, Isaac Sim (USD with PhysX articulations), glTF, USDZ, STEP, Minecraft and EMU. Install it with
`pip install orb-lang`. In this repo,
[`orb/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/orb) holds the OpenYAM library and one bench scene.
The twin's Isaac Sim work (the `openyam_bench` server, the pours) does not use Orb; it loads the hand-composed stage
described on [Scenes](scenes.md).


## The two folders

| Folder | What |
|---|---|
| [`orb/anvil-openyam/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/orb/anvil-openyam) | The library: parts (BOM), arm and bracket assemblies, the `openyam_bench()` scene function, lifecycles, generated `*.gen.orb` and meshes |
| [`orb/openyam-bimanual-bench/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/orb/openyam-bimanual-bench) | The bench on a plain floor with the table, pitcher and cup, plus a 12 s `wave` timeline that moves all 14 arm joints and both grippers |

The scene includes `../anvil-openyam`, the sibling folder.

### What the library contains

| What | Name in OrbLang |
|---|---|
| One arm + gripper + wrist camera; joints `joint1`..`joint6`, `finger_joint1`, `finger_joint2` (mimic) | `assembly.openyam` |
| Left and right followers with Anvil's ROS 2 names (`follower_l_joint1`, ...) and Anvil teleop gains | `assembly.openyam_follower_l`, `assembly.openyam_follower_r` |
| The same followers with stiff `sim_hold` gains | `assembly.openyam_follower_l_hold`, `assembly.openyam_follower_r_hold` |
| Both followers on the bracket as one articulation | `assembly.openyam_bimanual` |
| Bracket + camera bar + top camera, per bracket | `assembly.openyam_bracket_cam` (`middle_bracket`), `assembly.openyam_bracket_frame_cam` (`frame_with_handles`) |
| The bench as a scene: lift base, lift top, bracket with `cam_top`, Devbox, Quest 3S, `left_arm`, `right_arm` | `openyam_bench(left_joints = {}, right_joints = {}, units = {}, hold = false, lift_height = 0.842 m, bracket = "middle_bracket")` |
| The bench plus the stage's table and, with `props = true`, the pitcher and cup on the pour anchors | `openyam_bench_cell(props = true, units = {}, hold = false, lift_height = 0.842 m, bracket = "middle_bracket")` |
| Where an arm's `link0` sits in the bench frame | `openyam_arm_mount(side, lift_height, bracket)` (side +1 left, −1 right) |
| Parts | `part.openyam_link0`..`openyam_link6`, `openyam_hand`, `openyam_left_finger`, `openyam_right_finger`, `openyam_camera`, `openyam_bracket`, `openyam_bracket_frame_with_handles`, `anvil_lift_base`, `anvil_lift_top`, `anvil_devbox_2`, `quest_3s`, `dm4340`, `dm4310`, `dm_j4310_2ec`, `openyam_spares_kit`, `openyam_cable_set`, props `pitcher`, `cup`, `bench_table` |
| Lifecycles | `lifecycle.openyam_asset` (requested → ordered → shipped → received → inspected → commissioned → in_service ⇄ maintenance → retired), `lifecycle.openyam_spare` (ordered → received → stocked → installed → scrapped) |
| Generated numbers | `openyam_gains` (arm kp/kd and gripper kp/kd per gain set), `openyam_gripper_feedforward_close` (45.7 N), `openyam_bracket_frames`, `openyam_model_source` (URDF and spec hashes) |
| Hand-written kit numbers | `openyam_spec` and `openyam_cell` in [`spec.orb`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/anvil-openyam/spec.orb) |

### Where the numbers come from

- **Generated from the twin's model** by `orb/tools/regen.sh`: the arm, gripper, wrist camera and `middle_bracket`
  (`openyam.gen.orb`, `bracket.gen.orb`, from the URDFs and `specs/openyam.yaml`), the `frame_with_handles` bracket
  (`bracket_variants.gen.orb`) and the meshes under `meshes/openyam/` (licences in `meshes/openyam/LICENSE`). These
  are the same Anvil v2 frames and inertials, Menagerie meshes and Anvil gripper CAD as the
  [USD assets](models.md).
- **Hand-written in `spec.orb` and `parts.orb`**: the lift base (Anvil SDK dimensions, `official`), Devbox 2.0 (size
  `measured-from-photo`, mass `official`), Quest 3S (Meta numbers), the camera module box and the table and props.
  As of 2026-11-12 these are still primitive boxes and spheres. The detailed kit USDs under `assets/kit/usd`
  (landed in `5dfa586`) are not used by the Orb
  library; no orb commit has adopted them.
- **Placement** follows the composed stage: lift at max (0.842 m), table top 0.75 m spanning x 0.17–0.92, pour
  anchors at (0.42, ∓0.20). This is the layout of
  [the stage](scenes.md#frame-and-placement). One exception: `spec.orb` puts the Devbox box at x −0.195 (yaw 90°),
  while the stage and the kit USD's `devbox_mount` use x −0.245.

## Parameters

| Parameter | Where | Values | Default |
|---|---|---|---|
| `bracket` | `openyam_bench`, `openyam_bench_cell`, `openyam_arm_mount`; a `let` in both project files | `"middle_bracket"` (Anvil's lift middle bracket, SDK numbers) or `"frame_with_handles"` (4080 frame, staggered arms, photo-measured) | `"middle_bracket"` |
| `lift_height` | same functions; a `let` in both project files | Top-plate surface above the floor, 0.542–0.842 m. Outside that range the function raises an error | `openyam_spec.lift_base.stage_height` = 0.842 m |
| `hold` | `openyam_bench`, `openyam_bench_cell` | `false`: Anvil teleop gains (the arms sag in a plain sim, because Anvil's gravity feed-forward is missing). `true`: stiff `sim_hold` gains that hold pose under gravity | `false` |
| `units` | same | Inventory per unit id: `serial`, `stage`, `sku`, `lifecycle`, `owner`, `zip`. A unit without an entry is untracked geometry | `{}` |
| `left_joints`, `right_joints` | `openyam_bench` | Initial joint values by name | `{}` (Anvil ready pose `anvil_home_b`) |
| `props` | `openyam_bench_cell` | Add the pitcher and cup | `true` |

The gain sets in `openyam_gains`, generated from `specs/openyam.yaml`:

| Set | Arm kp (N·m/rad) | Arm kd (N·m·s/rad) | Gripper kp / kd |
|---|---|---|---|
| `anvil_teleop` (default) | 40, 65, 65, 25, 12, 12 | 3, 4.5, 4.5, 0.7, 0.2, 0.2 | 326.7 N/m / 130.7 N·s/m |
| `anvil_homing` | 10, 10, 10, 5, 5, 5 | 1, 1, 1, 0.5, 0.5, 0.5 | 326.7 / 130.7 |
| `sim_hold` | 400, 600, 500, 120, 60, 40 | 20, 30, 25, 4, 2, 1.2 | 3000 / 60 |

Anvil's 45.7 N gripper closing feed-forward belongs to the controller, not the model; the library only exports it as
`openyam_gripper_feedforward_close`.

## Use the kit from OrbLang

Copy or symlink `orb/anvil-openyam` next to your project and include it (from [`orb/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/README.md)):

```hcl
include "../anvil-openyam"

site "cell" { floor = [5, 4] m }

output "cell" {
  value = compose(
    instance(openyam_bench(), id = "bench"),                                   # two arms, lift base, Devbox, cameras
    instance(assembly.openyam, id = "solo_arm", at = [2, 0, 0.75] m,           # or one arm
             joints = { joint2 = 0.6 rad, finger_joint1 = 0.04 m }),
  )
}
```

```sh
orb validate . && orb plan . && orb apply . --seam all       # or --seam isaac / mujoco / usd / glb
orb run mujoco . --headless                                   # pictures; orb run isaac . on the GPU box
```

Use `import "../anvil-openyam" as yam` instead of `include` to keep the library's names under a prefix
(`yam.openyam_bench()`, `yam.assembly.openyam`).

Names follow Anvil's ROS 2 stack: per arm `joint1`..`joint6` (revolute), `finger_joint1` (prismatic, driven, metres
per finger, positive opens) and `finger_joint2` (mimics `finger_joint1`, sim only); links `link0`..`link6`, `hand`,
`left_finger`, `right_finger`; sensor frames `hand_tcp` (0.08 m from the hand) and `wrist_camera`; `cam_top` on the
bracket. On the bench the followers carry the `follower_l_` / `follower_r_` prefixes, matching
`/follower_{l,r}_forward_position_controller/commands`.

![The wave timeline in MuJoCo at 0, 3, 6 and 9 s](../media/twin/orb_wave_mujoco.jpg)

*`openyam-bimanual-bench`, `orb run mujoco --video`: the `wave` timeline (kinematic playback) at four times. Video:
[`orb/validation/bench-wave-mujoco.mp4`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/validation/bench-wave-mujoco.mp4).*

## How it maps to Isaac Sim

`orb apply --seam isaac` writes `build/isaac/scene.usda`:

- Each arm item is a PhysX articulation (`PhysicsArticulationRootAPI` on a fixed root joint).
- Each joint is a `PhysicsRevoluteJoint` or `PhysicsPrismaticJoint` with `PhysicsDriveAPI`; stiffness and damping
  are the selected kp/kd, converted per degree for angular drives, with no `maxForce`.
- `finger_joint2` carries `PhysxMimicJointAPI` referencing `finger_joint1`.
- Cameras are `Camera` prims on the wrist links and the bracket mast.

**Prim paths differ from the twin's stage; joint names do not.** Orb names prims after item labels:

| Build | Left arm prim | Right arm prim |
|---|---|---|
| `openyam-bimanual-bench` (Orb) | `/World/bench_left_arm` | `/World/bench_right_arm` |
| `scenes/bench/openyam_bench.usda` (the twin, CONTRACT paths) | `/World/Bench/left_arm` | `/World/Bench/right_arm` |

In the Orb builds the joints are under `<arm>/joints/`. Joint names (`follower_l_joint1` … `follower_r_finger_joint1`)
are identical everywhere, so address articulations by joint name or find the arm prim by suffix (`*left_arm`), never
by a hard-coded path.

The Orb build and the twin's USD come from the same URDF and the same OBJ meshes, so they agree link for link and
joint for joint. Orb writes its own articulation rather than referencing `assets/openyam/usd` (a `native "isaac"`
reference would bring in a second articulation). Use the twin's USD when you want its post-processing (control and
pose variants, friction, materials, cameras); use the Orb build when you want the kit inside an Orb scene, in
inventory, or in another seam. The `openyam_bench` Python server only drives the twin's stage.

## No limits

Per the NO LIMITS rule (2026-11-11), no joint carries a position, velocity or effort limit in any seam: no
MuJoCo `range`, `ctrlrange` or `forcerange`, no USD `lowerLimit`, `upperLimit`, `maxForce` or `maxJointVelocity`.
`urdf2orb.py` drops the URDF's ranges; vendor ranges and motor ratings stay in `specs/openyam.yaml` as reference data.
Safety limits belong to the controls layer only. The validation counts limit attributes in the applied output (see
below).

## Regenerate

After any change to `assets/openyam/urdf` or `specs/openyam.yaml`:

```sh
orb/tools/regen.sh                         # needs python3 + PyYAML; run from anywhere
```

[`regen.sh`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/tools/regen.sh) copies
`assets/openyam/meshes/{visual,collision}` into `orb/anvil-openyam/meshes/openyam/` and runs:

```sh
python3 orb/tools/urdf2orb.py assets/openyam/urdf/openyam.urdf --spec specs/openyam.yaml \
  --meshes meshes/openyam --out orb/anvil-openyam/openyam.gen.orb
python3 orb/tools/urdf2orb.py assets/openyam/urdf/openyam_bimanual.urdf --spec specs/openyam.yaml \
  --meshes meshes/openyam --out orb/anvil-openyam/bracket.gen.orb --links bracket --part-prefix openyam_ \
  --frames-name openyam_bracket_frames
python3 orb/tools/bracket_variants.py specs/openyam.yaml assets/openyam/meshes orb/anvil-openyam/bracket_variants.gen.orb
```

What [`urdf2orb.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/tools/urdf2orb.py) writes: one
`part` per URDF link with mass, CoM, inertia and meshes; a module with the kinematic tree whose joint and link names
take a `prefix`, with type, axis, damping, friction, armature, position drives (kp/kd from the spec's `drives`) and
`mimic` for URDF mimic joints; massless fixed leaf links become sensors (the TCP; `*_optical` frames become camera
sensors turned from the ROS optical convention to Orb's). It also drops the SDK's non-physical finger inertia
off-diagonals. Never hand-edit a `.gen.orb`.

The mimic joints need Orb at or after `986cc67` (Orb 0.9.1).

## Validation

Re-run on merged Orb main `986cc67` (orb PR 33), with the kit generated from twin v2 (`2ddb69c` URDF and specs) and
the stage layout (lift 0.842 m, table 0.75 m), on 2026-11-11. The commands, from `orb/README.md`, run from `orb/`:

```sh
orb plan openyam-bimanual-bench && orb apply openyam-bimanual-bench --seam all
orb run mujoco openyam-bimanual-bench --video validation/bench-wave-mujoco.mp4
ORB_ISAAC_HOST=<gpu-host> orb run isaac openyam-bimanual-bench --video validation/bench-wave-isaac.mp4
```

The drive checks (`tools/drive_check_mujoco.py`, `tools/drive_check_isaac.sh`) command all 14 position actuators of
the bench (`sim_hold` gains) through an 8 s
trajectory that swings each arm joint around the ready pose and opens and closes both grippers, step real physics, and
record per-joint tracking error and how well `finger_joint2` follows `finger_joint1`. The results below ran on a bench
scene that also held the office room used during development; that scene is not published, so rerun the checks on
`openyam-bimanual-bench`.

| Check | Result |
|---|---|
| `orb plan` + `orb apply --seam all` (mujoco, isaac, glb, usd, minecraft, step, emu), both projects | Plan: 0 to add, 0 to change, 0 to destroy; apply complete |
| Limit attributes in the MuJoCo, Isaac and USD output, both projects | 0 everywhere |
| MuJoCo drive check (2 ms step) | Worst mean arm tracking error 0.0185 rad (worst peak 0.031 rad); finger mimic error 0.9 mm |
| Isaac Sim PhysX drive check (GPU box, Isaac Sim 5.1, 240 Hz) | Worst mean arm tracking error 0.0471 rad (worst peak 0.081 rad); mimic error < 1e-6 m |
| `wave` timeline | Rendered in MuJoCo and in Isaac Sim RTX |
| `bracket = "frame_with_handles"` | Renders in MuJoCo with the staggered arms 0.05 m above the lift top |

Evidence files are in [`orb/validation/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/orb/validation):
`apply.txt`, `bench-wave-{mujoco,isaac}.mp4` with their `.orb.json`
provenance, `mujoco-wave-grid.png`, `isaac-wave-grid.png` and `bracket-frame-with-handles-mujoco.png`. The wave videos
were rendered from `openyam-bimanual-bench` r4 with `anvil-openyam` r5; later revisions changed parameters (the
`bracket` option in `5e60d08`), not the default
geometry.

Note that the Isaac drive check ran on Isaac Sim 5.1, not on the 6.1 and 6.2 builds the twin's own assets are
validated on.

## Upstream changes in Orb

What the kit needed from Orb itself landed in orb PR 33
(Orb pull request #33, "OrbLang: mimic joints (+ usd-core on
linux aarch64)", merge commit `986cc67`, 2026-11-11 21:04 UTC):

- **Mimic joints in OrbLang.** `finger_joint2` is declared with `mimic = "finger_joint1"` (`q = multiplier · q_leader
  + offset`). In MuJoCo the follower gets no actuator and a `<equality><joint>` constraint; in Isaac it gets no drive and
  `PhysxMimicJointAPI`. No seam injects a limit for it. PhysX refuses a mimic on an unlimited revolute pair, so the
  compiler warns instead of adding a limit; unlimited prismatic mimics (the gripper) work. Older Orb builds read
  `finger_joint2` as an undriven slide.
- **MuJoCo contact excludes.** A joint's parent and child links never collide. Without it, the OpenYAM `link0` and
  `link1` hulls jammed `joint1`, because MuJoCo's own parent filter skips a fixed base welded to the world.
- **`usd-core` on Linux aarch64** (usd-core 26.11 ships aarch64 wheels), plus headless MuJoCo rendering through EGL.

Orb 0.9.1 (released 2026-11-11 21:26 UTC) is the first release that contains it: its tag is one commit after
`986cc67`.

## History

| Commit | Change |
|---|---|
| `058ba3f` | NO LIMITS in OrbLang and seam output; first `urdf2orb` generator |
| `7f953e5` | Kit regenerated from twin v1 (`708a610`): arm, gripper, bracket, meshes, `cam_top`, `sim_hold` variants |
| `06bd795` | Regenerated from twin v2: Anvil v2 frames and inertials, Menagerie meshes, middle bracket and pole camera, ready pose, Anvil gripper gains, official lift base dimensions |
| `fb890de` | Matches the composed stage (`a202024`): `lift_height` parameter, lift split into base and top, stage table and pour anchors via `openyam_bench_cell()`; regenerated against `2ddb69c` |
| `b4a69ea` | Validation re-run on merged Orb main `986cc67` |
| `5e60d08` | `bracket` parameter matching the USD variantSet |

## Source files

- [`orb/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/README.md)
- [`orb/anvil-openyam/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/anvil-openyam/README.md)
- [`orb/anvil-openyam/bimanual.orb`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/anvil-openyam/bimanual.orb)
- [`orb/anvil-openyam/parts.orb`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/anvil-openyam/parts.orb)
- [`orb/anvil-openyam/spec.orb`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/anvil-openyam/spec.orb)
- [`orb/anvil-openyam/openyam.gen.orb`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/anvil-openyam/openyam.gen.orb)
- [`orb/openyam-bimanual-bench/bench.orb`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/openyam-bimanual-bench/bench.orb)
- [`orb/tools/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/orb/tools)
- [`orb/validation/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/validation/README.md)
