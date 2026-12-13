# anvil-openyam: the Anvil Robotics OpenYAM kit as an OrbLang library

Parts, assemblies and scene functions for the **Anvil Robotics OpenYAM Quest Teleop Kit**
(OY1-QTKIT-D3C2G: two OpenYAM 6-DoF arms with grippers, bimanual bracket, Anvil Devbox 2.0,
three 60 FPS cameras, Quest 3S), the **Wheeled Lift Base** (ACC-LIFTBASE) and the **Backup Parts
Kit** (OY1-SPARES). Source of truth:
`couplet-physical-ai/openyam-bench`, folder `orb/anvil-openyam`.

> **Numbers status.** The arm, gripper, wrist camera and bracket are generated from openyam-bench's
> `assets/openyam/urdf` + `specs/openyam.yaml` (`openyam.gen.orb`, `bracket.gen.orb`,
> `meshes/openyam/`; licences in `meshes/openyam/LICENSE`): Anvil's own OpenYAM v2 frames and
> inertials (Anvil SDK), Menagerie i2rt_yam meshes, Anvil gripper CAD, Anvil names and gains. Lift base dimensions are Anvil's (official), Devbox size photo-measured; **provisional:**
> the box shapes standing in for lift base/Devbox/Quest 3S (openyam-bench's detailed kit USDs in
> `assets/kit/usd` are not used by this library yet) and the props.

## Use it

```hcl
include "../anvil-openyam"          # copy or symlink orb/anvil-openyam next to your project

site "lab" { floor = [6, 4] m }

output "lab" {
  value = compose(
    instance(openyam_bench(), id = "bench", at = [1, 0, 0] m),          # the whole bimanual bench
    instance(assembly.openyam, id = "arm", at = [3, 0, 0.8] m),         # or one arm
  )
}
```

`orb apply . --seam all` builds it for MuJoCo, Isaac Sim, glTF, USDZ, STEP, Minecraft and EMU.

| What | Name |
| --- | --- |
| One arm + gripper + wrist camera, joints `joint1..joint6`, `finger_joint1`, `finger_joint2` (mimic) | `assembly.openyam` |
| The bench's left / right follower, joints `follower_l_joint1` ... (Anvil's ROS2 names) | `assembly.openyam_follower_l`, `assembly.openyam_follower_r` |
| Both followers on the bracket as ONE articulation | `assembly.openyam_bimanual` |
| The bench as a scene: lift base, bracket (+ camera bar, `cam_top` camera), Devbox, Quest 3S, `left_arm`, `right_arm` | `openyam_bench(left_joints = {}, right_joints = {}, units = {}, hold = false, lift_height = 0.842 m, bracket = "middle_bracket")` |
| The bench + the composed stage table (+ pitcher/cup on the pour anchors), stage layout | `openyam_bench_cell(props = true, units = {}, hold = false, lift_height = 0.842 m, bracket = "middle_bracket")` |
| The bracket, as USD `bracket` variantSet: `"middle_bracket"` (default, Anvil's lift middle bracket, SDK numbers) or `"frame_with_handles"` (4080 frame with handles, staggered arms, photo-measured) | `bracket = ...` on the functions above; `assembly.openyam_bracket_cam` / `assembly.openyam_bracket_frame_cam`; mounts in `openyam_brackets` |
| Followers with stiff `sim_hold` gains (hold pose under gravity without feed-forward) | `assembly.openyam_follower_l_hold`, `assembly.openyam_follower_r_hold`, `openyam_bench(hold = true)` |
| Bracket + camera bar + top camera | `assembly.openyam_bracket_cam` |
| Inventory on the bench's units (serial, stage, sku, lifecycle, owner, zip) | `openyam_bench(units = { left_arm = { serial = "...", stage = "received" } })` |
| Where an arm's base sits on the bench | `openyam_arm_mount(side)` (+1 left, -1 right) |
| Parts (BOM) | `part.openyam_link0..6`, `openyam_hand`, `openyam_left_finger`, `openyam_right_finger`, `openyam_camera`, `openyam_bracket`, `anvil_devbox_2`, `anvil_lift_base` + `anvil_lift_top`, `quest_3s`, `dm4340`, `dm4310`, `dm_j4310_2ec`, `openyam_spares_kit`, `openyam_cable_set`, props `pitcher`, `cup`, `bench_table` |
| Lifecycles | `lifecycle.openyam_asset` (requested ... in_service, maintenance, retired), `lifecycle.openyam_spare` |
| Numbers | generated: `openyam_gains` (arm kp/kd + gripper_kp/kd per set), `openyam_gripper_feedforward_close`, `openyam_bracket_frames`, `openyam_model_source`; provisional: `openyam_spec` (spec.orb) |

Links: `link0` (base), `link1`..`link6`, `hand` (with the `hand_tcp` and `wrist_camera` sensor
frames), `left_finger`, `right_finger`. The gripper's `finger_joint1` is the driven
prismatic joint (metres per finger, + opens); `finger_joint2` mimics it (`mimic =
"finger_joint1"`), which needs Orb main >= 986cc67 (OrbLang mimic joints, PR #33);
older Orb builds read it as an undriven slide.

No limits: no joint carries a position, velocity or effort limit (openyam-bench CONTRACT); vendor
ranges live in `specs/openyam.yaml` as reference only, safety belongs to the controls layer.

Drives: every arm joint is position-driven, by default with Anvil's teleop MIT gains (kp
`[40, 65, 65, 25, 12, 12]` N·m/rad, kd `[3, 4.5, 4.5, 0.7, 0.2, 0.2]` N·m·s/rad); joints start at
Anvil's ready pose `anvil_home_b` `[0, 0.55, 0.573, 0.2, 0, 0]` rad, gripper 0.044 m (USD default). Gripper drive: Anvil's 326.7 N/m, 130.7 N·s/m in the anvil sets, 3000 N/m, 60 N·s/m in `sim_hold`; Anvil's closing feed-forward (45.7 N when the finger is > 3 mm short of target) belongs to the controller, not the model.

Regenerate after a URDF/spec change: `orb/tools/regen.sh` in openyam-bench.
