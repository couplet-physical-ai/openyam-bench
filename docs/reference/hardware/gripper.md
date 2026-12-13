# Grippers

Each arm carries one Anvil Customizable Gripper (`ACC-GRIPPER`): two parallel fingers driven by one Damiao motor. This
page covers the mechanism, stroke, joint naming and command range, Anvil's gripper control law as the twin implements
it, the force model, the finger options and what the product photos show.

## Mechanism

| Property | Value | Confidence |
|---|---|---|
| Drive | Linear direct drive: rack and pinion on linear rails, one DM-J4310-2EC motor (CAN id 0x08 / 0x18) | official |
| Mass | 0.72 kg (gripper page); 0.658 kg without and 0.7165 kg with the camera mount (OpenARM weights table) | official |
| Mass in the model | `hand` 0.7 kg + 2 x 0.036 kg fingers (Anvil SDK inertials) | official |
| Protection | IP20 | official |
| Motor housing | Black cylinder, diameter 57.0 x 48.0 mm; wrist face with 4 x 3 mm holes on PCD 38 | derived-from-official-CAD |
| Rail housing | Silver aluminium, 108.0 x 51.0 x 19.1 mm | derived-from-official-CAD |
| Body height (wrist face to finger face) | 67.14 mm | derived-from-official-CAD |
| Wrist interface to `hand` frame | `hand` origin is 51.5 mm beyond the gripper's wrist interface | derived-from-official |

The wrist camera's mount plate is clamped between the J6 flange and the gripper motor; see [Cameras](cameras.md).

## Stroke and travel

The sources disagree by 10 mm on the full opening:

| Source | Statement | Per finger | Implied travel per motor rad |
|---|---|---|---|
| Anvil docs (gripper control page) | Motor 0 rad = closed (0 mm), -2.858 rad (-163.8 deg) = open (110 mm) | 0..0.055 m | 0.019244 m/rad |
| Anvil SDK (`openyam/v2` gripper) | `finger = -0.0174949 x motor angle`, opening 0.100 m, motor -163.75..0 deg | 0..0.05 m | **0.0174949 m/rad** |

The twin uses the SDK value, 0.0174949 m per motor radian per finger (`gripper.pinion_effective_radius` in
[specs/openyam.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/openyam.yaml)). Which one is
right is an open question for Anvil; a caliper on the open jaws settles
it.

## Joints and command range

| Joint | Type | Parent -> child | Origin in `hand` | Axis | Notes |
|---|---|---|---|---|---|
| `finger_joint1` | prismatic | `hand` -> `right_finger` | (0, -0.006, 0.015) | (0, -1, 0) | Driven. Value = opening per finger in m; 0 = pads touching |
| `finger_joint2` | prismatic, mimic of `finger_joint1` | `hand` -> `left_finger` | (0, 0.006, 0.015) | (0, 1, 0) | Simulation only |

- Anvil's ROS stack commands and reports only `finger_joint1` (motor J7 of OpenYAM in the command array). Whether
  the real `/joint_states` also lists a `finger_joint2` is not public. The mimic name is inferred from Anvil's OpenARM
  URDF.
- **Command range: -0.003 (closed, with squeeze) to 0.05 (open)**, in metres per finger (Anvil docs, official). The
  negative target keeps the closing feed-forward active once the fingers touch something.
- The model has no joint limits on the fingers and no force cap on the gripper drive (NO LIMITS rule).
- In `openyam_bench`: `gripper.open()` sends 0.05, `gripper.close()` sends -0.003, `gripper.set(position)` and
  `gripper.set_width(width)` (width = 2 x position) send what you give them, unclamped
  ([Python API reference](../../api.md)).

## Anvil's gripper law

Anvil drives the gripper motor in MIT mode with deliberately tiny gains ("by design", Anvil docs) and closes with a
feed-forward torque. The twin implements the same law in
[openyam_bench/control/gripper.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/control/gripper.py),
seen on the `finger_joint1` coordinate (r = 0.0174949 m/rad):

| Parameter | Motor side | On `finger_joint1` | Source |
|---|---|---|---|
| kp | 0.1 N*m/rad | kp / r^2 = 326.7 N/m | `anvil-loader` teleop config |
| kd | 0.04 N*m*s/rad | kd / r^2 = 130.7 N*s/m | `anvil-loader` (the SDK lists 0.05) |
| Closing feed-forward `gripper_feedforward_torque` | 0.8 N*m (default; docs: up to 3 N*m is safe) | torque / r = 45.7 N | `anvil-loader`, Anvil docs |
| `gripper_error_threshold` | - | 0.003 m | `anvil-loader` |

The law, per physics tick (`gripper_force`):

```text
F = kp * (target - q) - kd * dq + FF
FF = -(torque / r) * min(1, (q - target) / threshold)   if q > target (closing)
FF = 0                                                   if q <= target (opening or at target)
```

The feed-forward is applied in full while the finger is more than 3 mm open of a closing target (an object holding it
off, or the -0.003 squeeze target) and ramps down linearly inside the threshold. In Isaac the backend adds it, with
the arm's gravity feed-forward, through `set_dof_actuation_forces` (see [Arms](arm.md#how-the-gains-map-to-physx-drives)).

On the real robot only the Devbox config sets the feed-forward torque: `openyam_bench`'s `ArmCommand.gripper_torque`
is not transmitted by the `anvil` backend
([openyam_bench/server/anvil.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/anvil.py)).

The SDK also describes a `grip_assist` (max torque 1.5 N*m, stiffness 50 N*m/m). The twin does not model it.

## Force model

One motor torque tau moves both fingers by r per radian. By virtual work, tau * dtheta = F_squeeze * 2 r * dtheta, so:

- **squeeze force on the object** (equal and opposite on each side): F = tau / (2 r);
- **generalized force on `finger_joint1`** (the sum of both rack forces, which PhysX's mimic coupling shares between the
  two fingers): tau / r, twice the squeeze.

Both assume 100 % mechanism efficiency; the real efficiency is unknown, so the numbers are upper bounds.

| Motor torque | Squeeze, SDK r 17.49 mm | tau / r, SDK r | Squeeze, docs r 19.24 mm | What it is |
|---|---|---|---|---|
| 0.8 N*m | **22.9 N** | **45.7 N** | 20.8 N | Anvil's default feed-forward |
| 3.0 N*m | 85.7 N | 171.5 N | 77.9 N | Anvil "safe" maximum; DM-J4310 V1.1 rated |
| 3.5 N*m | 100.0 N | 200.1 N | 90.9 N | DM-J4310 V1.2 rated |
| 7.0 N*m | 200.1 N | 400.1 N | 181.9 N | DM-J4310 V1.1 peak |
| 10 N*m | 285.8 N | 571.6 N | 259.8 N | MIT TMAX (factory setting) |

How the figures elsewhere in the repo fit together:

- **45.7 N** (`drives.gripper_anvil.feedforward_close` in `specs/openyam.yaml`, `gripper.py`, `assets/README.md`, the
  API reference) is the generalized force on `finger_joint1` at 0.8 N*m. It is not the squeeze.
- **About 23 N** (`gripper.squeeze_force_model`: 22.9 N) is the squeeze at 0.8 N*m with the SDK radius.
- **20.8 N** in [specs/motors.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/motors.md) section 4
  is the same formula with the docs-derived radius (110 mm over 2.858 rad). The 10 % difference is only the radius.
- **About 25 N per finger**, measured in Isaac on a 30 mm cylinder (API reference): the PD term adds to the
  feed-forward there, and `gripper.effort` reads about 0.9 N*m; 0.9 / (2 x 0.0175) = 25.7 N.
- **Anvil's 150 N rated / 350 N max** match tau / r at 3 and 7 N*m with the docs radius (156 and 364 N). Our reading
  (inferred): Anvil quotes the rack-force sum, and the squeeze on an object is about half, roughly 78-86 N at 3 N*m.

## Simulation parameters

| Parameter | Value | Confidence |
|---|---|---|
| Armature | 2.94 kg per finger joint (DM-J4310 reflected 0.0018 kg*m^2 / r^2 = 5.88 kg on the coupled coordinate, split over the two joints) | derived-from-official |
| Damping | 5.0 N*s/m | inferred |
| Friction | 1.0 N | inferred |
| `sim_hold` gripper drive | 3000 N/m, 60 N*s/m, no `maxForce` | inferred |
| Pad friction | static 1.0, dynamic 0.8, restitution 0 | inferred |

Validation in Isaac Sim 6.2 and 6.1
([assets/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/README.md)): a 30 mm x 100 mm,
0.1 kg cylinder standing on the table is grasped top-down and lifted the full 0.125 m commanded in all three control
variants, with the fingers at 14.2-14.6 mm per side.

## Fingers

| Option | CAD bounding box (mm) | In the twin |
|---|---|---|
| Fine-tip flange | 49.0 x 78.0 x 33.6 | Default (`build_openyam.py --fingers fine_tip`) |
| Toothed flange | 49.0 x 76.0 x 33.6 | `--fingers toothed` |
| Wide-tip flange | 49.2 x 33.9 x 76.0 | `--fingers wide_tip` |
| Hollow jaw | 73.8 x 34.2 x 68.0 | not offered by the build |

- CAD: [anvil-robotics/anvil-gripper-hw](https://github.com/anvil-robotics/anvil-gripper-hw) at `3dfd4c3` (STEP:
  body, finger mounts, the flanges above, camera mount). Licence **CERN-OHL-S-2.0**; the meshes the twin derives from it
  are shared under the same licence.
- The kit ships one "standard" pair of fingers per gripper (shop packing list).
- What the photos show: `specs/openyam.yaml` records the kit photos as showing a tapered wedge with a dark pad and
  maps it to the fine-tip flange (measured-from-photo).
  [specs/kit.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/kit.md) section 6 describes the
  docs photo's standard fingers as black 3D-printed triangular fins, about 85 mm above the rail and 95 mm long at the
  base, that are not in the GitHub CAD. The two notes do not fully agree; check the delivered fingers against the
  STEP files.
- Finger pads (docs photo): black textured elastomer sheet, apparently adhesive, on the upper inner jaw face, about
  55 x 30 x 2.5 mm. Anvil does not state the material.

## Source files

- [specs/openyam.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/openyam.yaml) (`gripper`, `joints.finger_joint1`, `drives`)
- [specs/reference/anvil_sdk_openyam_v2.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/reference/anvil_sdk_openyam_v2.yaml)
- [specs/motors.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/motors.md)
- [specs/kit.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/kit.md)
- [specs/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/README.md)
- [openyam_bench/control/gripper.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/control/gripper.py)
- [openyam_bench/server/anvil.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/anvil.py)
- [assets/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/README.md)
- [assets/openyam/tools/build_openyam.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/build_openyam.py)
- [docs/anvil-interface.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/docs/anvil-interface.md)
- [docs/api.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/docs/api.md)
