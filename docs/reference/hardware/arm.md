# Arms

The bench has two Anvil OpenYAM v2 arms, six revolute joints each. This page gives every joint's names, frame, motor
and reference range, the link masses, reach, frames, home poses, the Anvil control gains and how the twin maps them to
PhysX drives. Kinematics and inertials are Anvil's own numbers, read from Anvil's SDK (`anvil-robotics` 2.0.0b4)
through its public API.

## No limits in the twin

The twin carries **no** joint position, velocity or effort limits: not in the URDF, MJCF, USD or OrbLang, and not in
the `openyam_bench` server, backends or shared motion code. The ranges and motor ratings below are vendor reference
data kept in [specs/openyam.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/openyam.yaml)
(`ref_*` keys). They are not enforced anywhere in this repo. Safety limits belong to the controls layer: the
operator's controller or policy. See [Conventions and NO LIMITS](../conventions.md).

## Joints

Names follow Anvil's ROS 2 stack (`joint1`..`joint6`, prefixed `follower_l_` / `follower_r_` on the bench). Anvil's
SDK names the same joints `joint_1`..`joint_6` (bimanual: `left_joint_1`, `right_joint_1`, ...). Every joint rotates
about its local +Z axis.

| ROS joint | SDK joint | Parent -> child (ROS links) | Origin xyz (m) | Origin rpy (rad) |
|---|---|---|---|---|
| `joint1` | `joint_1` | `link0` -> `link1` | 0, 0, 0.0664 | 0, 0, 1.5708 |
| `joint2` | `joint_2` | `link1` -> `link2` | 0.000025, -0.02, 0.0409 | 1.5708, 0, 1.5708 |
| `joint3` | `joint_3` | `link2` -> `link3` | 0.264, 0, 0 | -3.14159, 0, 0 |
| `joint4` | `joint_4` | `link3` -> `link4` | -0.245, -0.0600003, 0 | 0, 0, 0 |
| `joint5` | `joint_5` | `link4` -> `link5` | -0.0739968, -0.0395003, 0.0000244738 | -1.5708, 1.5708, 0 |
| `joint6` | `joint_6` | `link5` -> `link6` | 0, 0.0353, 0.0395 | -1.5708, 0, 0 |

| Joint | Reference range (deg), NOT enforced | Motor | Gear ratio | CAN id send / receive | SDK `rest_pose_deg` |
|---|---|---|---|---|---|
| `joint1` | -150 .. 180 | DM-J4340P-2EC | 40:1 | 0x01 / 0x11 | 0 |
| `joint2` | 0 .. 210 | DM-J4340P-2EC | 40:1 | 0x02 / 0x12 | 50 |
| `joint3` | 0 .. 230 | DM-J4340P-2EC | 40:1 | 0x03 / 0x13 | 50 |
| `joint4` | -95 .. 95 | DM-J4310-2EC | 10:1 | 0x04 / 0x14 | -40 |
| `joint5` | -90 .. 90 | DM-J4310-2EC | 10:1 | 0x05 / 0x15 | 0 |
| `joint6` | -135 .. 105 | DM-J4310-2EC | 10:1 | 0x06 / 0x16 | 0 |
| gripper (`finger_joint1`) | motor -163.75 .. 0 | DM-J4310-2EC | (rack) | 0x08 / 0x18 | - |

- Ranges are Anvil's zero-calibration ranges, identical in the SDK's `openyam/v2` description and in Anvil's
  `openarm/damiao/config.py`. Origins, ranges and motor types are `official` (Anvil SDK); CAN ids are `official`
  (Anvil `openarm` config and gripper docs).
- Receive ids are send id + 0x10. The gripper is motor J8 (alternate J7).
- The gripper is described on [Grippers](gripper.md).

## Version and lineage

- Our arms are **v2** (inferred: Anvil changed the bracket arrow to point right and J1 to -150..180 degrees for orders
  after 2026-10-05, and ours was ordered later). v1 differs only in the `joint1` height (0.0631 vs 0.0664 m) and the
  J1 range (-225..90 degrees).
- Anvil's OpenYAM URDF reproduces i2RT's legacy `yam_v0` joint origins to every digit; MuJoCo Menagerie `i2rt_yam`
  was built from the same file. `link_3`..`link_6` are heavier in OpenYAM.
- The twin uses Anvil's numbers with Menagerie's MIT meshes (their body frames equal Anvil's link frames). Full
  comparison: [Specs dossier](../specs.md) and
  [specs/lineage.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/lineage.md).

## Links and masses

| ROS link | SDK link | Mass (kg) |
|---|---|---|
| `link0` | `base_link` | 0.822546 |
| `link1` | `link_1` | 0.12415 |
| `link2` | `link_2` | 1.24434 |
| `link3` | `link_3` | 1.22947 |
| `link4` | `link_4` | 0.67321 |
| `link5` | `link_5` | 0.39492 |
| `link6` | `link_6` | 0.57323 |
| `hand` (gripper body) | `hand` | 0.7 |
| `left_finger`, `right_finger` | same | 0.0360 each |

Centres of mass and inertia tensors are in
[anvil_sdk_openyam_v2.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/reference/anvil_sdk_openyam_v2.yaml).
The finger inertias in the SDK have placeholder off-diagonals that make the tensor non-physical; the twin keeps only
the diagonal (`assets/openyam/build/manifest.json`, `inertia_fixes`).

### The mass discrepancy

| Figure | Arm without gripper | With gripper |
|---|---|---|
| Anvil docs | 4.6 kg | 5.3 kg |
| Anvil's URDF (SDK) | 5.06 kg (`base_link`..`link_6`) | 5.06 + 0.70 hand + 2 x 0.036 fingers = 5.83 kg |
| The twin (URDF values + 0.15 kg wrist camera) | 5.06 kg | 5.98 kg (Isaac validation: articulation mass 5.98 kg) |

The URDF arm is 0.46 kg heavier than the docs figure. Dropping `base_link` gives 4.24 kg, which does not reproduce 4.6
either. The cause is unresolved and is an open question for Anvil.
Weighing an arm on delivery settles the total but not the per-link split.

## Reach

Computed by URDF forward kinematics in
[specs/lineage.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/lineage.md) section 3. "Radial"
is the horizontal distance from the J1 axis at full stretch.

| Point | Max radial (m) |
|---|---|
| J5 axis | 0.6102 |
| `link6` origin (J6 output) | 0.6455 |
| `hand` (`link6` + 50 mm) | 0.6955 |
| `hand_tcp` | 0.7755 |
| Fingertip (`hand` z 0.1027) | about 0.798 |

- Anvil's "610 mm without gripper" matches the J1 axis to J5 axis distance (0.6102 m). Which point Anvil measured to
  is inferred.
- Anvil's "680 mm with gripper" matches no frame within 5 mm. The nearest is J2 axis to `hand` in a straight
  configuration, 0.6755 m. Unresolved.
- Docs payload: 2.5 kg nominal, 2.0 kg with the gripper (official).

## Frames

| Frame | Defined as | Source |
|---|---|---|
| `link0` | Top face of the 10 mm arm base plate; the plate occupies z -0.010..0. J1 axis = +Z | Anvil SDK, `assets/README.md` |
| `link1`..`link6` | Anvil's link frames (joint origins above) | Anvil SDK |
| `hand` | `link6` + (0, 0, 0.05), rpy (0, 0, pi/2). +Z = approach, +X = camera side, fingers travel along +-Y | Anvil SDK |
| `hand_tcp` | `hand` + 0.08 along Z (Anvil's TCP; the fingertips are at `hand` z 0.1027) | Anvil SDK |
| `cam_wrist_optical` | Anvil's `wrist_cam`: `hand` (0.074, 0.001, 0.009), rpy (-0.8255, 0, 1.5708) | Anvil SDK |
| `world` | Bench frame = Anvil `robot_mount` = bracket bottom face; root of the bimanual URDF | Anvil SDK |

On the bench every frame carries the arm prefix: `follower_l_link0`, `follower_r_hand_tcp`. In the composed USD stage
the articulation roots are `/World/Bench/{left,right}_arm/Geometry/follower_{l,r}_link0` (see
[CONTRACT.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/CONTRACT.md)).

## Home and ready poses

Anvil's `anvil-loader` config `openyam_quest_teleop.yaml` has three `home_positions` rows (J1..J6 in rad, gripper in
m). The twin reads them from `specs/openyam.yaml` `poses`:

| Row | Pose key | J1..J6 (rad) | J1..J6 (deg, rounded) | Gripper (m) |
|---|---|---|---|---|
| 1 | `zero` | 0, 0, 0, 0, 0, 0 | 0, 0, 0, 0, 0, 0 | 0 |
| 2 | `anvil_home_a` | 0, 0.437, 0.437, -0.349, 0, 0 | 0, 25.0, 25.0, -20.0, 0, 0 | 0.022 |
| 3 | `anvil_home_b` (ready) | 0, 0.55, 0.573, 0.2, 0, 0 | 0, 31.5, 32.8, 11.5, 0, 0 | 0.044 |

- Reading the rows as a homing path that ends in the ready pose (row 3) is inferred from the OpenARM configs and
  Anvil's "homing"/"dehoming" release notes.
- `bench.home()` in `openyam_bench` moves both arms to the ready pose; `bench.home(path=True)` follows the rows;
  `bench.dehome()` runs the path backwards to zero ([Python API reference](../../api.md)).
- The USD arm assets default to `pose` variant `anvil_home_b`. At that pose `hand_tcp` is at (0.2719, 0, 0.3638) in
  `link0`, (0.352, +-0.305, 0.404) in `world`.
- Zero pose: the arm is folded back.
- Anvil's SDK has its own home sequence, which is **not** the same as the loader rows: (0, 0, 0, 0, 0, 0) ->
  (0, 12, 26, 15, 0, 0) -> (0, 31.5, 32.8, -1.3, 0, 0) degrees, gripper open, at 0.12 m/s TCP speed. J2 and J3 of the
  last row match the loader's ready pose; J4 differs (-1.3 vs 11.5 degrees). Which one the Devbox stack runs is
  answered by pulling its config on delivery.

## Control gains

Anvil runs every arm motor in MIT mode (position + velocity PD plus a feed-forward torque). Gains from `anvil-loader`
`openyam_quest_teleop.yaml` (official); the SDK's `joint`, `joint_trajectory` and `ee_pose` tunings carry the same arm
values.

| Set | J1 | J2 | J3 | J4 | J5 | J6 | Gripper |
|---|---|---|---|---|---|---|---|
| Teleop kp (N*m/rad) | 40 | 65 | 65 | 25 | 12 | 12 | 0.1 |
| Teleop kd (N*m*s/rad) | 3 | 4.5 | 4.5 | 0.7 | 0.2 | 0.2 | 0.04 |
| Homing kp | 10 | 10 | 10 | 5 | 5 | 5 | 5.0 |
| Homing kd | 1 | 1 | 1 | 0.5 | 0.5 | 0.5 | 0.1 |
| SDK leader-follower kp | 120 | 120 | 120 | 25 | 12 | 12 | - |
| Twin `sim_hold` kp (inferred) | 400 | 600 | 500 | 120 | 60 | 40 | 3000 N/m |
| Twin `sim_hold` kd (inferred) | 20 | 30 | 25 | 4 | 2 | 1.2 | 60 N*s/m |

The SDK lists gripper kd 0.05; the loader config, which the twin uses, has 0.04.

### How the gains map to PhysX drives

- MIT kp/kd act on the joint output side in rad, so they map 1:1 to Isaac Lab stiffness and damping (SI, per
  radian). Raw USD `DriveAPI` angular gains are per degree: the assets author `stiffness = kp * pi / 180` and
  `damping = kd * pi / 180` (J2: 1.134464 N*m/deg, 0.0785398 N*m*s/deg).
- Each USD arm root has a `control` variant set:

| Variant | Gains | Gravity | Feed-forward |
|---|---|---|---|
| `anvil_teleop` (default) | Anvil teleop | on every link | The controller adds gravity compensation every physics tick, and the gripper closing force |
| `anvil_teleop_nograv` (opt-in) | Anvil teleop | `physxRigidBody:disableGravity` on the arm links | none needed; not 1:1 with a payload |
| `sim_hold` | stiff PD above | on | none |

- **Gravity feed-forward.** Anvil's real stack adds model-based gravity compensation as a feed-forward torque. In
  Isaac the controller does the same each tick: `g = view.get_gravity_compensation_forces()[:, -num_dofs:]` (PhysX
  returns 6 root entries first even for a fixed base), then `view.set_dof_actuation_forces(g + grip, idx)`. The
  reference implementation is `apply_ff` in
  [validate_isaac.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/validate_isaac.py).
  Without it J2 sags by roughly tau_g / 65 rad.
- Validation (Isaac Sim 6.2 and 6.1): hold at the ready pose after 3 s drifts 0.004 rad with `anvil_teleop` plus
  feed-forward, 0 with `anvil_teleop_nograv`, 0.020 rad with `sim_hold`.
- `sim_hold` kd on J1-J3 is above the MIT `KD_MAX` of 5, so those gains cannot be sent to the real motors.

### Joint dynamics in the model

| | J1-J3 (DM-J4340P) | J4-J6 (DM-J4310) | Confidence |
|---|---|---|---|
| Armature (rotor inertia x gear ratio squared) | 0.032 kg*m^2 | 0.0018 kg*m^2 | derived-from-official |
| Static friction | 0.30 N*m | 0.06 N*m | inferred (i2RT YAM Coulomb feed-forward) |
| Dynamic friction | 0.255 N*m | 0.051 N*m | inferred |
| Viscous friction | 0.30 N*m*s/rad | 0.03 N*m*s/rad | inferred (between the Damiao readout and OpenArm identification) |

Backlash is not modelled and not published by Damiao (estimated 10-30 arcmin for this motor class).

## Control rates

| Loop | Rate | Source |
|---|---|---|
| Real joint loop | 500 Hz over CAN, 1 kHz over CAN-FD | Anvil docs (official) |
| Real `/joint_states` | 500 Hz | Anvil `anvil-embodied-ai` |
| Quest pose input | 90 Hz per controller | Anvil docs |
| Policy / dataset | 30 Hz default | Anvil inference launch file; `openyam_bench` `policy_hz` |
| Twin, Isaac backend | control rate = physics rate, default 240 Hz (`--physics-hz`) | `openyam_bench/server/isaac.py` |
| Twin, mock backend | 500 Hz | `openyam_bench/description.py` |
| Real arms through `anvil://` (legacy rosbridge) | local control loop 100 Hz; commands sent on change | `openyam_bench/server/anvil.py` |
| Real arms through the portal (Anvil web app, port 8026) | state streamed at 60 Hz; commands sent on change, newest only | `openyam_bench/server/anvil_web.py` |

The SDK's tuning also lists `max_dps` 216 (J1-J3) and 720 (J4-J6) degrees per second and `tcp_max_mps` 1.5. They are
Anvil's controller settings, recorded as reference; the twin does not apply them.

## Motor datasheets (reference)

From [specs/motors.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/motors.md) (Damiao manuals,
24 V, output side, official). Anvil does not state which hardware revision it ships.

| | DM-J4340P-2EC V1.1 | DM-J4340P-2EC V1.0 | DM-J4310-2EC V1.2 | DM-J4310-2EC V1.1 |
|---|---|---|---|---|
| Rated / peak torque (N*m) | 12 / 40 | 9 / 27 | 3.5 / 12.5 | 3 / 7 |
| No-load speed at 24 V | 56 rpm (5.86 rad/s) | 52.5 rpm (5.50 rad/s) | 200 rpm (20.94 rad/s) | 200 rpm (20.94 rad/s) |
| Rated speed | 36 rpm | 36 rpm | 120 rpm | 120 rpm |
| Gear ratio | 40:1 | 40:1 | 10:1 | 10:1 |
| Mass | about 381 g | about 381 g | about 306 g | about 306 g |
| Encoder | 2 x 16-bit | 2 x 14-bit | 2 x 16-bit | 2 x 14-bit |
| Factory MIT TMAX / VMAX | 28 N*m / 8 rad/s | same | 10 N*m / 30 rad/s | same |

"P" in the part number means a crossed-roller output bearing. The revision can be read from the motor registers
(`hw_ver`) on a real unit.

## Source files

- [specs/openyam.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/openyam.yaml)
- [specs/reference/anvil_sdk_openyam_v2.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/reference/anvil_sdk_openyam_v2.yaml)
- [specs/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/README.md)
- [specs/lineage.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/lineage.md)
- [specs/motors.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/motors.md)
- [assets/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/README.md)
- [openyam_bench/specs.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/specs.py)
- [openyam_bench/models/openyam_bench.json](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/models/openyam_bench.json)
- [openyam_bench/description.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/description.py)
- [openyam_bench/server/anvil.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/anvil.py)
- [docs/anvil-interface.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/docs/anvil-interface.md)
- [CONTRACT.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/CONTRACT.md)
