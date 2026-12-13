# Bracket, lift base, Devbox, Quest

Everything around the arms: the bimanual bracket, the Wheeled Lift Base, the Anvil Devbox 2.0, the Quest 3S teleop kit
and the spares kit. Every number carries its confidence (see [the confidence levels](index.md#confidence-levels)). As
of 2026-11-12 none of these parts has been measured by us; the photo and inferred numbers are the first things to
check on delivery.

## Bracket

Two different brackets appear in Anvil's material, and **which one ships with our kit is unknown**. The twin models
both as the USD variant set `bracket`.

| | `middle_bracket` (default) | `frame_with_handles` |
|---|---|---|
| Where it comes from | Anvil SDK lift-bracket scene (`lift_bracket.xml`), "the 800 mm rail a pair of yams stands on" | Shop and setup-guide photos (img-kEZv, DSCF5013, DSCF4990) |
| Confidence | official | measured-from-photo (+-15 to 40 mm, pitch +-15 deg) |
| Structure | One 800 mm 60x30 rail on the lift top plate, 4 clamps, a 30x30 pole between the arms | Rectangular 4080 frame laid flat, about 700 x 260 x 40 mm, U-handles at both ends, a 2040 camera bar on the back bar |
| Arm layout | Both arms on the rail, side by side | Staggered: left arm on the front bar, right arm on the back bar (seen in 3 photos) |
| Left arm base (`link0`) in `world` | (0.07974, 0.3055, 0.04001) | (0.090, 0.216, 0.050) |
| Right arm base in `world` | (0.07974, -0.3045, 0.04001) | (-0.090, -0.215, 0.050) |
| Arm spacing | 0.610 m in Y | about 0.43 m in Y and 0.18 m in X |
| Camera support | Pole to z 0.765, camera mount and ball head on top | 2040 bar, about 650 mm long, top at z about 0.69 |
| Top camera | (0.1441, 0, 0.7248), 60 deg down | (-0.035, -0.050, 0.665), 65 deg down |
| Mass | 2.5 kg (inferred) | 5.5 kg +-1.5 (inferred) |

`world` is the bench frame: Anvil's `robot_mount`, the lift top-plate surface on the column axis, which is also the
bracket's bottom face. +X forward, +Y robot left, Z up.

### Middle bracket details (Anvil SDK)

| Part | Extent in `world` (m) |
|---|---|
| Rail, 60 x 30 profile, 0.8 m long | x 0.05..0.11, z 0..0.03 |
| Pole, 30 x 30 | x 0.05..0.08, y -0.015..0.015, z 0.03..0.765 |
| Camera mount box | centre (0.088, 0, 0.7375) |
| Ball head box | centre (0.1215, 0, 0.7185) |
| 4 clamps | x 0.032..0.041 and 0.118..0.128, abs(y) 0.1225..0.1325, z -0.017..0.02 |

The arm bases are 40 mm above the bracket bottom: the 30 mm rail plus the 10 mm arm base plate. i2RT's YAM stations
use the same 0.61 m arm spacing.

### Frame with handles details (photos)

- 4080 extrusion laid flat (80 mm wide, 40 mm tall), two T-slot channels at 40 mm pitch, M6 T-nuts pre-installed. The
  arm base plates (200 x 70 x 10 mm) bolt into the channels with M6x10 (OpenYAM guide) or M6x20 (Dream Labs guide)
  screws (official).
- Outer size 700 +-35 x 260 +-15 mm, inner opening about 580 x 100 mm; handles about 185 x 45 mm, rising about 50 mm.
- Docs: the bracket ships in two pieces (frame and camera bar). For orders after 2026-10-05 the arrow on the bracket
  points to the right of the workspace (official).
- Frame coordinates in [specs/kit.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/kit.md)
  section 1 use a different axis convention (frame B); `specs/openyam.yaml` `bracket.frame_with_handles` holds them
  mapped to robot axes.

### Where the variant is switched

- Arm asset: variant set `bracket` on `/openyam_bimanual`, and also on `left_arm`, `right_arm` and `bracket` for stages
  that reference those sub-prims ([assets/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/README.md)).
  The URDF and MJCF model `middle_bracket` only.
- Bench stage: variant set `bracket` on `/World/Bench` switches both arms, the bracket and `/World/Bench/cam_top`
  together (commit `d926a2b`).
- Orb: the `bracket` parameter (`middle_bracket` or `frame_with_handles`) on the bench (commit `5e60d08`).

## Wheeled Lift Base

`ACC-LIFTBASE`. A height-adjustable mobile stand; the wheels are not powered ("not a robot mobile base"). The
model ([assets/kit/usd/lift_base.usda](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/usd/lift_base.usda))
follows Anvil's CAD numbers.

| Property | Value | Confidence |
|---|---|---|
| Top-plate height above the floor | 0.542 (min) / 0.692 (mid) / 0.842 (max) m | mid official; min and max derived (mid +- half the stroke) |
| Stroke | 0.30 m | official |
| Base plate | 515 x 380 x 8 mm, x -0.365..0.15 in the lift frame, top 0.104 m above the floor | official |
| Column | 2-stage square column: outer 200 x 200 mm, 340 mm tall; inner 114 x 114 mm; foot flange 220 x 220 x 8 mm | official |
| Top plate | 380 x 280 x 8 mm, x -0.23..0.15 | official |
| Casters | 4 swivel casters with total-lock brakes; wheel about 75 mm and inset about 35 mm in Anvil's CAD (the photos suggest a 55 +-10 mm wheel); 2 levelling feet | count and brakes measured-from-photo; sizes derived-from-official-CAD |
| Mass | 21.7 kg (docs Wheeled Lift Base table); 18 kg (shop text and shipping weight); 14.75 kg ("lifting platform" row of the OpenARM weights table) | official, conflicting |
| Payload | 40 kg | official |
| Actuation | No crank visible in any photo; most likely an electric lifting column | inferred |
| OEM | Not identified | - |

Lift frame: origin on the floor under the column axis, +X forward (the side the arms reach toward), Z up.

**Photo vs CAD.** The photos give a minimum top height of about 0.51 m +-0.05 and 0.71 m +-0.07 extended (not
necessarily the maximum), a top plate of about 320 x 220 mm, and an inner stage that looks almost as wide as the outer
tube. The model follows the CAD (official numbers take priority); a tape measure settles it.

**In the USD.**

- Variant set `height` = `min` / `mid` (default) / `max` translates `/lift_base/lift` by 0 / 0.15 / 0.30 m. For any
  other height, author `xformOp:translate` Z = height - 0.542 on `/lift_base/lift` in a stronger layer.
- `/lift_base/lift/top_mount`: top-plate surface on the column axis; the bimanual bracket (`/openyam_bimanual`)
  attaches here.
- `/lift_base/devbox_mount`: on the base plate at (-0.245, 0, 0.104), yaw -90 degrees (see the Devbox orientation note
  below).
- Static collider by default, with `MassAPI` 21.7 kg and an inferred CoM (-0.03, 0, 0.26). Apply `RigidBodyAPI` to make
  it dynamic; the casters are boxes, so it slides rather than rolls.
- The bench stage runs the lift at `max` (0.842 m) so the arm bases sit 0.132 m above the 0.75 m work table.

## Devbox 2.0

The Anvil Devbox 2.0 (120 V, software preinstalled) drives both arms. Since late November 2026 it runs Anvil's SDK
(`anvil-robotics`) under the Anvil web app (`anvil-web`, port 8026); the older `anvil-loader` docker compose stack
(ROS 2, web app on port 3000, rosbridge on port 9090) is now Anvil's legacy software. Bring-up:
[Bring up the real bench](../../guides/integration.md). Model:
[assets/kit/usd/devbox.usda](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/usd/devbox.usda).

| Property | Value | Confidence |
|---|---|---|
| Body W x D x H | 180 +-8 x 355 +-30 x 326 +-15 mm (excluding handle and feet) | W and H measured-from-photo (port diagram at 2.72 px/mm); D inferred |
| Width including the screen | about 195 mm | measured-from-photo |
| Form factor | Black powder-coated steel industrial mini-tower, mITX board, 2 x 5.25 in bay covers, U carry handle on top | official + photo |
| Screen | 13 in touchscreen (fits 13.3 in 16:9), flush and vertical on the left side panel seen from the front, landscape, no tilt; USB-C x 2 and mini-HDMI on its rear edge | official (13 in) + measured-from-photo |
| Mass | 10 kg (docs tech-spec table); the 1.0-to-2.0 marketing table says 10 lb; shipping weight 18 kg | official, conflicting |
| Power supplies | 750 W PC + 800 W robot | official |
| Rear panel | mITX I/O; ATX PSU ("Devbox power"); PCIe: 4-port USB 3 camera card, CAN card, Wi-Fi; 4 XT30-style robot CAN+power ports (2 + 2); big red robot-power rocker; second IEC inlet ("Robot power") | official labels, positions from the diagram |
| Front panel | 2 x USB-A, rocker PC power switch, LEDs, perforated grille | measured-from-photo |
| CAN | PCIe CAN card, one dedicated line per arm, PREEMPT_RT capable (Devbox 1.0 used USB CAN adapters) | official |
| Placement | On the lift base plate behind the column | official (shop) + photo |

The rear robot-port heights in `specs/research/kit.yaml` (rocker about 105 mm, CAN block about 195 mm above the
bottom) were re-measured from the same diagram at 47 and 91 mm; the model uses the re-measured values.

### Orientation on the lift base (open issue)

What the repo says, as of 2026-11-12:

- **The Devbox asset.** Origin at the bottom centre, +X = front face. From photo img-5051 the screen is on the panel to
  your left when you face the front, which is the asset's **-Y** face (`customData.screenSide = "-Y"`).
- **The lift-base asset** (commit `5dfa586`). `devbox_mount` at (-0.245, 0, 0.104) with yaw **-90 degrees**: the
  Devbox front faces world -Y and its screen faces world -X, outward, away from the column (inferred placement).
- **The bench stage** (commit `92d4495`,
  [build_bench.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/scenes/bench/tools/build_bench.py)).
  `/World/Bench/devbox` references the Devbox at the same position, (-0.245, 0, 0.104), but with `rotateZ` **+90
  degrees**. The reason given: unrotated, the 0.355 m long side along X would intersect the column and flange
  (x >= -0.11); turned, the box spans x -0.335..-0.143 on the plate. Check_stage confirms the 10 kg Devbox settles on
  the plate (drift 0).
- **The disagreement.** Both yaws put the long side across the plate and clear the column, but they differ by 180
  degrees. The bench comment assumes the screen is on the asset's +Y side. With the asset's screen on -Y, a +90 degree
  turn makes the screen face +X, toward the column, not the operator behind the lift.

The real orientation is unknown. Note how the Devbox sits on the delivered base and which way its screen faces, then
fix `devbox_mount_yaw_deg` in `assets/kit/tools/build_kit.py` and the bench's `rotateZ` to agree.

## Quest 3S teleop kit

| Item | Value | Confidence |
|---|---|---|
| Contents | Meta Quest 3S headset and original Touch Plus controllers (teleop APK pre-provisioned), 20 W USB power adapter, USB-C PD/data splitter | official (shop) |
| Headset mass | 514 g | official (Meta) |
| Headset size without strap | about 191.5 x 102 x 142.5 mm | inferred (vr-compare estimate; Meta publishes none) |
| Touch Plus controller | 103 g each (unclear whether that includes the AA battery, about 23 g); 1 x AA each; about 130 x 70 x 95 mm | mass official, size inferred |
| Power adapter | 20 W USB-C PD (shop); the docs text says 30 W | official, conflicting |
| Kit mass | 1.4 kg (docs); shipping 2 kg | official |
| Link to the Devbox | USB (TCP over ADB) through the splitter; controller poses at 90 Hz each; controllers over Bluetooth; 15 ft | official |

Model: [assets/kit/usd/quest3s.usda](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/usd/quest3s.usda),
the five items laid out on a virtual table, each a rigid body with a convex hull of at most 60 vertices. The headset
strap is visual only. How Quest teleop drives the arms: [The real robot's interface](../../anvil-interface.md).

## Spares kit

`OY1-SPARES`, OpenYAM Backup Parts Kit (shop page, retrieved 2026-11-11):

| Qty | Item |
|---|---|
| 1 | DM-J4340P motor (the J1-J3 type) |
| 1 | DM-J4310 motor (the J4-J6 and gripper type) |
| 1 set | Joint cables J1-J2 through J6-J7 |

The spares are not modelled. The
spare motors can also answer the motor-revision question (V1.0 vs V1.1 for the 4340P, V1.1 vs V1.2 for the 4310) from
their labels or registers, without touching the arms.

## Source files

- [specs/openyam.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/openyam.yaml) (`bracket`, `lift_base`, `devbox`, `sources`)
- [specs/kit.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/kit.md)
- [specs/research/kit.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/research/kit.yaml)
- [specs/reference/anvil_sdk_openyam_v2.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/reference/anvil_sdk_openyam_v2.yaml)
- [specs/lineage.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/lineage.md)
- [assets/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/README.md)
- [assets/kit/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/README.md)
- [assets/kit/tools/build_kit.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/tools/build_kit.py)
- [scenes/bench/tools/build_bench.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/scenes/bench/tools/build_bench.py)
- [scenes/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/scenes/README.md)
- [docs/anvil-interface.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/docs/anvil-interface.md)
- [orb/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/README.md)
