# The kit

This page lists the kit the twin models (as ordered from Anvil Robotics), every physical item in the boxes, where each item is
modelled in the repo, how the bench is put together, and how much we trust each hardware number. As of 2026-11-12 the
real kit has not been unpacked or set up; everything below comes from Anvil's docs, shop, SDK and CAD, plus photo
measurements.

![The kit twin: lift base with the Devbox, bracket, both arms, cameras and Quest 3S](../../media/twin/kit_overview.jpg)

## The order

| SKU | Item |
|---|---|
| `OY1-QTKIT-D3C2G` | OpenYAM Quest Teleop Kit, dual arms / 3 cameras / 2 grippers |
| `OY1-SPARES` | OpenYAM Backup Parts Kit |
| `ACC-LIFTBASE` | Wheeled Lift Base |

- Vendor: Anvil Robotics, Inc.
- Order date: 2026-10-24 to 2026-10-29 (`S_ZIP` in `specs/openyam.yaml`). Either date is after 2026-10-05, so the arms are OpenYAM **v2**
  (inferred from the order date; see [Arms](arm.md#version-and-lineage)).
- The kit ships from Taiwan.

## Inventory

Every physical item we expect in the boxes. "Model" is where the twin represents it.

| Qty | Item | SKU | Model in the repo | Page |
|---|---|---|---|---|
| 2 | OpenYAM 6-DoF arm (DM-J4340P-2EC on J1-J3, DM-J4310-2EC on J4-J6), black | `OY1-QTKIT-D3C2G` | [assets/openyam](https://github.com/couplet-physical-ai/openyam-bench/tree/main/assets/openyam) (URDF, MJCF, USD) | [Arms](arm.md) |
| 2 | Anvil Customizable Gripper (one DM-J4310-2EC each), one pair of standard fingers each | `OY1-QTKIT-D3C2G` | part of each arm asset (`hand`, `left_finger`, `right_finger`) | [Grippers](gripper.md) |
| 3 | Anvil 60 FPS camera module (Sony IMX678): two wrist cameras, one pole (top) camera | `OY1-QTKIT-D3C2G` | wrist cameras inside the arm assets; [assets/kit/usd/camera_module.usda](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/usd/camera_module.usda) | [Cameras](cameras.md) |
| 1 | Bimanual mounting bracket with camera pole or bar | `OY1-QTKIT-D3C2G` | `bracket` in [openyam_bimanual.usda](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/usd/openyam_bimanual.usda), variant set `bracket` | [Bracket, lift base, Devbox, Quest](kit.md#bracket) |
| 1 | Anvil Devbox 2.0 (120 V, software preinstalled, 13.3 in side touchscreen) | `OY1-QTKIT-D3C2G` | [assets/kit/usd/devbox.usda](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/usd/devbox.usda) | [Devbox 2.0](kit.md#devbox-20) |
| 1 | Meta Quest 3S headset with two Touch Plus controllers, 20 W USB-C adapter, USB-C PD/data splitter | `OY1-QTKIT-D3C2G` | [assets/kit/usd/quest3s.usda](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/usd/quest3s.usda) | [Quest 3S kit](kit.md#quest-3s-teleop-kit) |
| 1 | Wheeled Lift Base (lifting column, 4 locking casters, base plate that carries the Devbox) | `ACC-LIFTBASE` | [assets/kit/usd/lift_base.usda](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/usd/lift_base.usda) | [Wheeled Lift Base](kit.md#wheeled-lift-base) |
| 1 | Backup Parts Kit: 1 DM-J4340P motor, 1 DM-J4310 motor, cables J1-J2 through J6-J7 | `OY1-SPARES` | not modelled (Orb inventory item `OY1-SPARES-01`) | [Spares](kit.md#spares-kit) |

Notes on the inventory:

- Arm colour: the kit SKU does not encode it. Product photos of the teleop kit show black arms (`kit.arm_colour`,
  inferred). Confirm on delivery.
- Camera lenses: the shop's camera-module packing list ships the module "without lens" plus a fisheye, a
  wide-angle (pseudo-fisheye) and a standard M12 lens. Whether the kit cameras arrive with a lens fitted, and which,
  is not stated ([specs/kit.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/kit.md) section 4).
- The standalone OpenYAM product's packing list includes a 24 V PDU
  ([specs/lineage.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/lineage.md) section 8). The
  Devbox 2.0 has its own 800 W robot supply and four robot CAN+power ports, so whether a PDU is in our boxes is unknown.
- Cable lengths, power cords and tools are not listed anywhere in the repo.

## How the bench is arranged

From the floor up (frames and numbers from Anvil's SDK unless marked):

1. **Wheeled Lift Base.** A base plate (515 x 380 mm, top 0.104 m above the floor) on 4 locking casters, a 2-stage
   square lifting column, and a top plate (380 x 280 mm). The top-plate surface sits 0.542 to 0.842 m above the floor.
2. **Bracket on the top plate.** In the default model (Anvil's "middle bracket") a single 800 mm 60x30 rail is clamped
   to the top plate with 4 clamps. The bracket's bottom face is the bench frame `world` (Anvil `robot_mount`): +X
   forward toward the workspace, +Y robot left, Z up.
3. **Arms on the rail.** Both arm bases (`link0` = top of the 10 mm base plate) at x 0.07974, y +0.3055 (left) and
   -0.3045 (right), z 0.04001 in `world`: 0.610 m apart.
4. **Pole camera.** A 30x30 pole between the arms, to z 0.765, carries the top camera at (0.1441, 0, 0.7248), pitched
   60 degrees down toward +X.
5. **Devbox on the base plate**, behind the column (x about -0.245 m in the lift frame). The Quest headset and
   controllers are handheld; the headset connects to the Devbox over USB.

The shop and setup-guide photos show a different bracket: a rectangular 4080 frame with handles and a camera bar.
Which one ships is unknown; both are modelled. See [Bracket](kit.md#bracket).

In the twin bench ([scenes/bench](https://github.com/couplet-physical-ai/openyam-bench/tree/main/scenes/bench)) the lift
runs at its maximum, 0.842 m, so the arm bases sit 0.132 m above a 0.75 m work table placed in front of the lift.

## Confidence levels

Every number in [specs/openyam.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/openyam.yaml)
is a `{value, unit, source, confidence}` record. The confidence values:

| Level | Meaning |
|---|---|
| `official` | Published by the maker: Anvil (docs, shop, SDK, public repos), Meta, Sony or Damiao |
| `derived-from-official` | Computed by us from official files (for example armature = rotor inertia x gear ratio squared) |
| `derived-from-official-CAD` | Measured from official CAD: Anvil's gripper and camera STEP files, Anvil's lift-base CAD numbers |
| `measured-from-photo` | Scaled from a product or docs photo, with a stated scale reference and error band |
| `inferred` | Reasoning or a typical value. Measure these first |

## What we know, by confidence

| Fact | Confidence | Source |
|---|---|---|
| Joint origins, axes, link masses and inertias, hand, TCP, finger and wrist-camera frames | official | Anvil SDK `anvil-robotics` 2.0.0b4, numbers in [anvil_sdk_openyam_v2.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/reference/anvil_sdk_openyam_v2.yaml) |
| Arm mounts on the middle bracket (0.610 m apart), pole-camera pose | official | Anvil SDK workcell `OPENYAM_V2_BIMANUAL` |
| Motor types, CAN ids, MIT gains, home poses, gripper feed-forward | official | Anvil `anvil-loader`, `openarm`, docs |
| Vendor joint ranges and motor ratings (reference only, not in the model) | official | Anvil SDK, Damiao manuals |
| Lift base plate, column, top plate, stroke and heights | official / derived-from-official-CAD | Anvil SDK lift scene and Anvil's lift CAD numbers |
| Gripper body, finger flanges, camera mount geometry | derived-from-official-CAD | `anvil-gripper-hw` STEP (CERN-OHL-S-2.0) |
| Camera modes, lens FOVs, mass | official | Anvil docs |
| Camera intrinsics (focal length, principal point) | inferred | computed from the docs FOVs and the Sony pixel pitch |
| Our kit is OpenYAM v2 | inferred | order date after 2026-10-05 |
| Rectangular 4080 bracket, staggered arm layout, its camera pose | measured-from-photo | shop and docs photos |
| Devbox width and height | measured-from-photo | Anvil port diagram |
| Devbox depth, Devbox position on the base plate | inferred | screen-to-side ratio; fit behind the column |
| Joint friction (Coulomb and viscous) | inferred | i2RT feed-forward values, OpenArm identification |
| Gripper finger pads (size, friction) | measured-from-photo / inferred | docs photo |
| Fitted camera lens | inferred | the twin assumes the standard lens |
| Bracket mass, Quest controller and adapter sizes | inferred | typical values |

## Open uncertainties, ranked by sim impact

From [specs/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/README.md) and
[specs/kit.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/kit.md) section 8:

1. **Which bracket ships, the arm spacing and the pole-camera pose.** The two candidates differ by up to 180 mm in arm
   spacing and put the arms on one rail or on two bars. Measure on delivery.
2. **Arm mass.** Anvil's docs say 4.6 kg without the gripper; Anvil's own URDF sums to 5.06 kg. Whether the `link_3` to
   `link_6` inertials are CAD-derived is unknown. Ask Anvil.
3. **Motor hardware revision** (DM-J4340P V1.0 or V1.1, DM-J4310 V1.1 or V1.2). It changes the peak torque (the
   model does not enforce torque either way). Friction and backlash have not been measured.
4. **The fitted camera lens and its calibration.** The twin renders the standard lens; the photos suggest a fisheye or
   pseudo-fisheye.
5. **Lift base height range** (Anvil CAD stroke vs photo), the Devbox depth and the Devbox mass.

Measure these on the real kit before relying on them.

## Source files

- [CONTRACT.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/CONTRACT.md)
- [specs/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/README.md)
- [specs/openyam.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/openyam.yaml)
- [specs/SOURCES.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/SOURCES.md)
- [specs/kit.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/kit.md)
- [specs/reference/anvil_sdk_openyam_v2.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/reference/anvil_sdk_openyam_v2.yaml)
- [assets/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/README.md)
- [assets/kit/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/README.md)
- [scenes/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/scenes/README.md)
