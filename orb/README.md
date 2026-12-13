# orb/: the OpenYAM kit in OrbLang

The bench as code for [the Orb](https://github.com/couplet-physical-ai/orb): every part of the kit
from Anvil Robotics, the arm and gripper as articulated assemblies with Anvil's joint names, and
the bimanual bench as a reusable scene. One source compiles to MuJoCo, Isaac Sim (USD +
PhysX articulations), glTF, USDZ, STEP, Minecraft and EMU (`orb apply --seam ...`).

| Folder | What |
| --- | --- |
| [`anvil-openyam/`](anvil-openyam/) | Library: parts (BOM), `assembly.openyam` (arm + gripper + wrist camera), the left/right followers (`_hold` variants with stiff sim gains), `assembly.openyam_bimanual`, `assembly.openyam_bracket_cam`, `openyam_bench()` scene, lifecycles; `*.gen.orb` + `meshes/openyam/` generated from the URDF, `spec.orb` provisional kit numbers |
| [`openyam-bimanual-bench/`](openyam-bimanual-bench/) | The bench on a plain floor with table, pitcher and cup; `wave` timeline moving all 14 arm joints and both grippers |
| [`tools/`](tools/) | `regen.sh` + `urdf2orb.py` (URDF + spec -> OrbLang) + `bracket_variants.py` (the frame_with_handles bracket), `drive_check_mujoco.py`, `drive_check_isaac.py` + `.sh` (physics checks: command every joint, measure tracking, render a contact sheet) |
| [`validation/`](validation/) | Evidence: renders, videos and tracking reports from the latest apply |

> **No limits.** Per the openyam-bench CONTRACT (2026-11-11) the model carries no joint
> position, velocity or effort limits in any seam (no MuJoCo `range`/`ctrlrange`/`forcerange`, no
> USD `lowerLimit`/`upperLimit`/`maxForce`/`maxJointVelocity`). Vendor ranges and motor ratings are
> reference data in `specs/openyam.yaml`; safety limits belong to the controls layer.
>
> **Numbers status.** The arm, gripper, wrist camera and bracket are **generated** from yam-model's
> `assets/openyam/urdf` + `specs/openyam.yaml` by `tools/regen.sh` (`tools/urdf2orb.py` writes
> `anvil-openyam/openyam.gen.orb` and `bracket.gen.orb`, and copies the meshes): Anvil's own OpenYAM
> v2 frames and inertials (Anvil SDK), Menagerie i2rt_yam meshes (MIT), Anvil's names, gains and
> gripper CAD; each number's source and confidence is in the spec. The bracket is Anvil's lift middle
> bracket (rail, arm mounts, pole camera); the bimanual root is the lift top-plate surface. Lift base
> numbers are Anvil's, the Devbox size is photo-measured. **Provisional:** the lift base, Devbox 2.0
> and Quest 3S are still primitive box/sphere shapes (`anvil-openyam/parts.orb`, numbers in `spec.orb`).
> The detailed kit USDs in `assets/kit/usd` (5dfa586) exist but are not used here: they are USD-only,
> and the Orb library has not been regenerated from them. Also provisional: the table/pitcher/cup props
> and the bench layout (follows the composed stage in `scenes/bench`).
> Never hand-edit a `.gen.orb`; change the spec/URDF and rerun `tools/regen.sh`.

## Use the kit from OrbLang

Install [Orb](https://github.com/couplet-physical-ai/orb) (`pip install orb-lang`), copy or symlink
`orb/anvil-openyam` next to your project, then include it:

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

Use `import` instead of `include` when you want the library's names under a prefix
(`import "../anvil-openyam" as yam` then `yam.openyam_bench()`, `yam.assembly.openyam`).

Names (Anvil's ROS2 stack): per arm `joint1`..`joint6` (revolute), `finger_joint1` (prismatic,
driven, m per finger, + opens) and `finger_joint2` (mimics finger_joint1, sim only); links `link0`
(base) .. `link6`, `hand`, `left_finger`, `right_finger`; sensor frames `hand_tcp` (Anvil's TCP, 0.08 m
from the hand) and `wrist_camera` (camera); the top camera is `cam_top` on the bracket. On the bench the followers are prefixed `follower_l_` / `follower_r_`
(`follower_l_joint1`, `follower_r_finger_joint1`, `follower_l_hand_tcp`), matching
`/follower_{l,r}_forward_position_controller/commands`.

## How it maps to Isaac Sim (and the openyam-bench assets)

> **Prim paths differ; joint names do not.** Orb names prims after item labels, so the stage
> `orb apply --seam isaac` writes puts the arms at **`/World/bench_left_arm`** and
> **`/World/bench_right_arm`** (openyam-bimanual-bench), joints under `<arm>/joints/`. The
> CONTRACT's **`/World/Bench/left_arm`** / **`/World/Bench/right_arm`** are the paths of yam-world's
> hand-composed stage `scenes/bench/openyam_bench.usda`, which the bench server drives. Joint names
> (`follower_l_joint1` ... `follower_r_finger_joint1`) are identical in both, so address
> articulations by joint name, or look the arm prim up by suffix (`*left_arm`), never by a
> hard-coded path.

`orb apply --seam isaac` writes `build/isaac/scene.usda`: each arm item is a PhysX articulation
(`PhysicsArticulationRootAPI` on a fixed root joint), each joint a `PhysicsRevoluteJoint` /
`PhysicsPrismaticJoint` with `PhysicsDriveAPI` (stiffness/damping = the teleop kp/kd, converted
to per-degree for angular drives; no maxForce), `finger_joint2` carries
`PhysxMimicJointAPI` referencing `finger_joint1`, and cameras are `Camera` prims on the wrist
links and the mast. Prim names come from item labels: in `openyam-bimanual-bench` the arms are
`/World/bench_left_arm` and `/World/bench_right_arm` with joints under `.../joints/`;
the hand-authored composed stage in `scenes/bench/openyam_bench.usda` uses the
CONTRACT paths `/World/Bench/left_arm`, `/World/Bench/right_arm`. Joint names are identical in
both, so a controller written against one drives the other.

The Orb build and own USD (`assets/openyam/usd/openyam_*.usd[ac]`) come from the same
URDF and the same OBJ meshes, so they agree link for link and joint for joint. Orb writes its own
articulation rather than referencing USD (a `native "isaac"` reference would bring a
second articulation along); use USD directly when you want their material/drive
post-processing, and the Orb build when you want the kit in a scene, in inventory, or in another seam.

Gains: `assembly.openyam*` use Anvil's teleop MIT gains (they rely on Anvil's gravity
feed-forward, so in a plain sim the arm sags); the `*_hold` assemblies and `openyam_bench(hold =
true)` use the spec's stiff `sim_hold` gains, which hold pose under gravity.

## Validate

```sh
orb plan openyam-bimanual-bench && orb apply openyam-bimanual-bench --seam all
orb run mujoco openyam-bimanual-bench --video validation/bench-wave-mujoco.mp4
ORB_ISAAC_HOST=<gpu-host> orb run isaac openyam-bimanual-bench --video validation/bench-wave-isaac.mp4
# physics drive checks (command every joint, measure tracking): tools/drive_check_mujoco.py, tools/drive_check_isaac.sh
```

See [`validation/README.md`](validation/README.md) for the latest results.
