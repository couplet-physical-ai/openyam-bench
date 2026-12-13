# assets/kit/ — the hardware around the arms

Isaac-ready USD models of the kit that surrounds the two OpenYAM arms: Wheeled Lift Base, Anvil Devbox 2.0,
the 60 FPS camera module and the Meta Quest 3S teleop kit. The arms, grippers and the bimanual bracket are in
`assets/openyam/`.

All four files share these conventions: SI units, `upAxis = Z`, `metersPerUnit = 1`, `kilogramsPerUnit = 1`,
`defaultPrim` set, root `kind = component`. Visuals use `UsdPreviewSurface` materials that match the real finish:
brushed or anodised aluminium, black powder coat, white plastic, rubber and glass. There are no debug colours.
The only saturated colours are the real ones: the red robot-power rocker, the blue USB 3 tongues and the LED lenses.
Collision geometry sits in `collision` scopes with `purpose = guide`, so it is never rendered.

| File | Root | What | Physics |
|---|---|---|---|
| `usd/lift_base.usda` | `/lift_base` | Wheeled Lift Base ACC-LIFTBASE | Static collider. `MassAPI` 21.7 kg is authored for anyone who makes it dynamic |
| `usd/devbox.usda` | `/devbox` | Anvil Devbox 2.0 tower with side touchscreen | Rigid body, 10 kg, one box collider |
| `usd/camera_module.usda` | `/camera_module` | Anvil 60 FPS camera (Sony IMX678) + `UsdGeom.Camera` | Rigid body 0.15 kg (variant `physics`: dynamic or static) |
| `usd/quest3s.usda` | `/quest3s` | Quest 3S headset, 2 Touch Plus controllers, 20 W adapter, PD splitter | 5 rigid bodies, convex hulls |
| `tools/build_kit.py` | | Regenerates every USD from the `PARAMS` dict at its top. Also rewrites the parameter tables below | |
| `tools/check_kit.py` | | Isaac Sim validation (load, height variants, drop test, renders) | |
| `validation/isaac62/`, `validation/isaac61/` | | `report.json` and renders. Logs are in `validation/isaac6x_log.txt` | |

## Regenerate and validate

```bash
source /tmp/yamvenv/bin/activate          # usd-core, numpy, trimesh, manifold3d (any env with these works)
python assets/kit/tools/build_kit.py      # writes usd/*.usda (< 5 MB each) and the README tables

# on gpu-box (Isaac Sim 6.2 primary, 6.1 compatibility)
source ~/isaaclab3/env.sh && python assets/kit/tools/check_kit.py --out assets/kit/validation/isaac62
/opt/IsaacSim/python.sh assets/kit/tools/check_kit.py --out assets/kit/validation/isaac61 --quick
```

Confidence labels are the same as in `specs/`:

- `official`: stated by Anvil, Meta or Sony.
- `derived-from-official-CAD`: taken from Anvil's own CAD. For the lift base, these are the numbers Anvil's CAD gives in Anvil's simulation.
- `measured-from-photo`: scaled from a product or docs photo.
- `inferred`: reasoning or a typical value.

The dossier with the scale references is `specs/kit.md`.

---

## 1. Wheeled Lift Base — `usd/lift_base.usda`

**What it represents.** Anvil's height-adjustable mobile stand (USD 800, ACC-LIFTBASE):

- a brushed-aluminium base plate on 4 swivel casters with total-lock brakes;
- 2 leveling feet (screw jacks with round pads), modelled retracted 5 mm above the floor;
- a white foot flange carrying a 2-stage square lifting column: a silver anodised outer tube with a light grey collar, and a light inner stage;
- a brushed-aluminium top plate with 3 cosmetic cut-outs at the −X end.

The wheels are not powered and not jointed. The Devbox stands on the base plate behind the column.

**Frames and prims**

| Prim | Meaning |
|---|---|
| `/lift_base` | Origin = floor point under the column axis. +X = robot forward (the side the arms reach toward). Z up. |
| `/lift_base/visual/*` | Static parts: plate, casters, feet, flange, outer column, collar |
| `/lift_base/collision/*` | Boxes: base plate, flange, outer column, one per caster (floor to plate underside) |
| `/lift_base/lift` | **Moving stage.** `xformOp:translate` Z = stroke offset above the fully retracted position, 0 … 0.30 m. Children are modelled at the retracted height. |
| `/lift_base/lift/visual/*`, `/lift_base/lift/collision/*` | Inner column and top plate (visual + boxes) |
| **`/lift_base/lift/top_mount`** | **Top surface of the top plate on the column axis**: the bimanual bracket origin attaches here. Height above the floor = 0.542 + lift translate Z. |
| **`/lift_base/devbox_mount`** | On the base-plate top (z = 0.104) at (−0.245, 0). Yaw −90°, so the Devbox front (+X) faces world −Y and its screen faces world −X (outward, away from the column). Put `devbox.usda` here. |

**Height.** VariantSet `height` = `min` / `mid` (default) / `max` sets the `lift` translate to 0 / 0.15 / 0.30 m. The top
surface is then 0.542 / 0.692 / 0.842 m above the floor. For any other height, author `xformOp:translate` on
`/lift_base/lift` in a stronger layer, with Z = height − 0.542. The variant opinions are weaker than local ones, so a
directly authored value wins. Root `customData`: `liftHeightMin = 0.542`, `liftHeightMax = 0.842`,
`liftHeightDefault = 0.692`, `strokeAxis = "Z"`, `liftTranslateRange = [0, 0.30]`, `mass_kg = 21.7`, `mass_kg_shop = 18`,
`payload_kg = 40`, plus `params` (every dimension with source and confidence).

The geometry follows **Anvil's lift frame**: z = 0 is the top of the base plate, which is 0.104 m above the floor, and the
column axis is at x = y = 0. `/lift_base` adds those 0.104 m, so its origin is on the floor.

**Physics.** The default is a static collider with no `RigidBodyAPI`. The root carries `MassAPI`: 21.7 kg (docs; the shop
says 18 kg), CoM (−0.03, 0, 0.26) (inferred), and box inertia. To make the stand dynamic, e.g. to push it around:
`UsdPhysics.RigidBodyAPI.Apply(prim)` on the referenced `/lift_base`. All colliders, including those under `lift`,
then become one compound body. The casters stay as boxes, so the stand slides instead of rolling. Add wheel joints
if rolling matters.

**Photo vs. CAD.** In the shop photos (img-5013/5017/5022) the upper (inner) stage looks almost as wide as the outer
tube. Anvil's CAD numbers give 0.114 m against 0.20 m. The model follows the CAD (official numbers take priority); a
tape measure settles it.

**What to measure on the real stand.** Values marked `inferred` or `measured-from-photo`:

- the real min/max top-surface heights;
- caster wheel width, swivel lead and brake-pedal geometry;
- the leveling-foot positions and pad thread;
- the Devbox position on the base plate, and which way its screen faces;
- the size and position of the top-plate cut-outs;
- weigh the stand (18 or 21.7 kg?);
- the inner-stage section, see the note above.

## 2. Anvil Devbox 2.0 — `usd/devbox.usda`

**What it represents.** A matte, textured black steel industrial mini-tower, 0.355 D × 0.180 W × 0.326 H, on 4 rubber
feet. It has a black U carry handle on top.

- **Front:** two 5.25″ bay covers, a perforated vent strip, a power button with a green ring, a reset button, 2 stacked USB-A ports, LEDs, a rocker switch and the lower perforated grille.
- **Rear**, from the Anvil port diagram:
  - the mITX I/O shield with its ports, including the blue USB 3 tongues;
  - a chassis vent;
  - the ATX PSU with a honeycomb fan grille, IEC inlet and switch;
  - 7 silver PCIe brackets: the 4-port USB 3 camera card, the CAN card connectors and vented blanks;
  - the robot panel: 4 XT30-style robot ports (2 + 2), the big **red robot-power rocker** and the robot IEC inlet.
- **Side:** a built-in 13.3″ touchscreen with a glossy black glass panel set in a matte bezel, and a USB-C/HDMI edge.

**Frame.** The origin is the bottom centre (feet contact). +X is the front face, Z is up, and +Y is the device's own left.

**Screen side (read this).** The photo (img-5051) shows the screen on the side panel that is on your **left when you face
the front**. In a right-handed frame with +X out of the front, that panel is **−Y**: you face −X, so your left is the
device's right. The task brief wrote "(i.e. on the +Y side face)". That is the device's own left, i.e. your left when
you look from the *rear*. The model follows the photo: the screen is on −Y and `customData.screenSide = "-Y"`. To flip
it, set `PARAMS["devbox"]["screen_side"] = +1` and rebuild.

**Bench stage disagrees (open).** `scenes/bench/tools/build_bench.py` (commit 92d4495) does not use `devbox_mount`'s
−90° yaw: it places the Devbox at the same point with `rotateZ` **+90°**, assuming the screen is on the asset's +Y
side. With the screen on −Y, that turns the screen toward the column (+X). The two orientations differ by 180°; settle
it on delivery and make both agree.

**Physics.** `RigidBodyAPI` on `/devbox`, `MassAPI` 10 kg. The CoM is 0.45 H above the body bottom (slightly low, because of
the PSUs; inferred), with solid-box inertia. There is one box collider, `/devbox/collision/body`, covering the body,
screen and feet (the handle is excluded), with a rubber physics material. In validation the Devbox is dropped 2 cm onto
`devbox_mount` and settles on the base plate.

**Rear-port heights.** `kit.yaml` lists the robot rocker at z ≈ 105 mm and the CAN ports at z ≈ 195 mm. Re-measuring the
same diagram puts the rocker at 47 mm and the CAN block at 91 mm above the body bottom: the panel spans the full 326 mm
image height. The model uses the re-measured values (measured-from-photo). Check them with a ruler.

**What to measure.** Depth (inferred, 0.355), mass (docs say 10 kg, marketing says 10 lb), the exact screen position
and bezel thickness, the handle profile, the rear-panel layout and the foot height.

## 3. 60 FPS camera module — `usd/camera_module.usda`

**What it represents.** Anvil's USB camera with a Sony IMX678 sensor:

- a 36 × 36 × 17.5 mm bead-blasted silver aluminium housing, with a stepped front plate, two pin holes and a finned rear;
- an M12 lens-holder boss (OD 18, bore 11.5, protruding 6 mm);
- a knurled black lens barrel, Ø14 × 12 mm beyond the boss, with a coated domed front element;
- a screw-lock USB plug and a cable stub on the back.

**Frames and prims**

| Prim | Meaning |
|---|---|
| `/camera_module` | Origin = **optical centre at the lens front** (apex of the front element). +X = optical axis (looking direction). Z = housing "up" (the edge with the two pin holes). Y = left. |
| `/camera_module/camera` | `UsdGeom.Camera`, rotated so that its −Z (USD look direction) = module +X and its +Y = module +Z |
| `/camera_module/optical` | **ROS optical frame** (REP-103): z forward = module +X, x right = module −Y, y down = module −Z |
| `/camera_module/collision/hull` | One convex hull: housing, boss, lens and plug, ≤ 60 vertices |

**Camera.**

- `horizontalAperture` = 20.955 mm and `verticalAperture` = 20.955·9/16 = 11.787 mm (16:9). Only the FOV matters.
- `clippingRange` = (0.01, 50).
- Standard lens: `focalLength = (ha/2)/tan(hFOV/2)` = **12.053 mm**, giving hFOV 82° (with that focal length the vertical FOV comes out at 52°, against the 57° Anvil lists).

VariantSet **`lens`**:

- `standard` (default): pinhole, 12.053 mm.
- `pseudo_fisheye`: `focalLength` = 7.278 mm (vFOV 78°, pinhole approximation). It also applies
  **`OmniLensDistortionOpenCvFisheyeAPI`** with `omni:lensdistortion:model = "opencvFisheye"`, fx = fy = 545.9, cx = 639.5,
  cy = 359.5, `imageSize = (1280, 720)` and k1..k4 = 0. With zero coefficients the OpenCV fisheye model is the pure
  equidistant model, r = f·θ.
- `fisheye`: `focalLength` = 6.103 mm (vFOV 88°), with the same API, fx = fy = 471.1.

The API names and types were checked in the schema registries of Isaac Sim 6.2 and 6.1, and
`validation/isaac62/cam_rig_fisheye_lens.png` was rendered through it. Use 1280×720 render products for the fisheye
variants.

VariantSet **`physics`**:

- `dynamic` (default): `RigidBodyAPI` on the root.
- `static`: no rigid body, for mounting the camera inside another body (bracket, wrist).

The wrist cameras inside the arm assets are separate prims; see `assets/openyam/README.md`.

`customData` on `camera` holds:

- all three lenses:
  - fisheye: 186/149/88° d/h/v FOV, equidistant, f = 471.1 px at 1280×720;
  - pseudo-fisheye: 151/133/78°, equidistant, f = 545.9 px;
  - standard: 92/82/57°, pinhole, f = 702.8 px;
  - cx = 639.5, cy = 359.5 for all three;
- the sensor data;
- the modes: 1920×1080@60, 1280×720@60 (recommended), 640×480@60, 3840×2160@30.

The intrinsics are `inferred` (from the docs FOVs and the Sony pixel pitch). Calibrate the lens that is actually fitted:
the kit ships the module without a lens, plus all three lenses.

**What to measure.** Which lens is fitted on each of the 3 cameras, a checkerboard calibration, the lens length beyond the
boss (photo, ±5 mm), the USB plug size and the mass (docs 0.15 kg, shipping 0.10 kg).

## 4. Meta Quest 3S teleop kit — `usd/quest3s.usda`

**What it represents.** The teleop kit as shipped: the headset, two Touch Plus controllers, the 20 W USB-C power adapter
and the USB-C PD/data splitter, laid out on a virtual table at **z = 0** with the headset at the origin.

| Prim | What | Mass | Size (collision hull) |
|---|---|---|---|
| `/quest3s/headset` | White front shell with 2 × 3 pill-shaped tracking-camera windows (triangle clusters) and a proximity sensor. Dark grey body, facial interface with nose cut-out and lenses, white strap simplified as a loop (visual only). Front = +X. | 0.514 kg (official) | 0.1425 × 0.1915 × 0.102 (D × W × H incl. visor) |
| `/quest3s/controller_left`, `controller_right` | Ring-less Touch Plus: grip, head with black face plate, thumbstick, 2 face buttons + menu, index trigger, grip button. Lying on their side. | 0.103 kg each (official, may exclude the AA) | ≈ 0.080 × 0.126 × 0.070 |
| `/quest3s/power_adapter` | White glossy 20 W USB-C brick, USB-C port | 0.060 kg (inferred) | 0.045 × 0.045 × 0.028 |
| `/quest3s/pd_splitter` | Black USB-C PD/data Y splitter: male plug + 2 female ports | 0.020 kg (inferred) | 0.060 × 0.025 × 0.012 (+ plug) |

Each child has its own `RigidBodyAPI`, `MassAPI` and a convex-hull collider (≤ 60 vertices; PhysX cooks at most 64,
and letting it simplify a dense hull sank the headset 5 mm into the table). The headset strap is visual only.

**What to measure.** Headset and controller envelopes (the Meta dimensions are vr-compare estimates), the adapter and
splitter sizes and masses, and whether the docs' "30 W" or the shop's "20 W" adapter is in the box.

---

## Parameters (every dimension, source, confidence)

Generated from `tools/build_kit.py` `PARAMS`; do not edit by hand.

<!-- BEGIN PARAMS (generated by tools/build_kit.py) -->

#### Lift base (`usd/lift_base.usda`)

| param | value | unit | confidence | source |
|---|---|---|---|---|
| `floor_to_plate_top` | 0.104 | m | derived-from-official-CAD | anvil-cad |
| `base_plate_x` | (-0.365, 0.15) | m | derived-from-official-CAD | anvil-cad |
| `base_plate_half_y` | 0.19 | m | derived-from-official-CAD | anvil-cad |
| `base_plate_t` | 0.008 | m | derived-from-official-CAD | anvil-cad |
| `base_plate_corner_r` | 0.012 | m | inferred | img-5017 (rounded corners visible) |
| `caster_count` | 4 | - | measured-from-photo | img-5017, img-5022 |
| `caster_inset` | 0.035 | m | derived-from-official-CAD | anvil-cad (~0.035) |
| `caster_wheel_d` | 0.075 | m | derived-from-official-CAD | anvil-cad (~0.075) |
| `caster_wheel_w` | 0.026 | m | inferred | typical 75 mm plate caster |
| `caster_swivel_lead` | 0.02 | m | inferred | typical swivel offset |
| `caster_mount_plate` | (0.062, 0.052, 0.004) | m | inferred | typical 75 mm plate caster |
| `caster_brake` | total-lock | - | measured-from-photo | img-5017 (pedal on each caster) |
| `leveling_foot_count` | 2 | - | derived-from-official-CAD | anvil-cad |
| `leveling_foot_pad_d` | 0.06 | m | derived-from-official-CAD | anvil-cad (~0.06) |
| `leveling_foot_x` | (0.12, -0.12) | m | inferred | near column front/back per anvil-cad; kept inside the plate |
| `leveling_foot_clearance` | 0.005 | m | inferred | pads retracted, casters carry the load |
| `flange_size` | (0.22, 0.22, 0.008) | m | derived-from-official-CAD | anvil-cad |
| `outer_col_size` | 0.2 | m | derived-from-official-CAD | anvil-cad |
| `outer_col_z` | (0, 0.34) | m | derived-from-official-CAD | anvil-cad |
| `outer_col_corner_r` | 0.01 | m | inferred | img-5017 |
| `collar_h` | 0.022 | m | measured-from-photo | img-5017 (light grey band at the stage joint) |
| `inner_col_size` | 0.114 | m | derived-from-official-CAD | anvil-cad |
| `inner_col_visible_from_mid` | 0.15 | m | derived-from-official-CAD | anvil-cad |
| `top_plate_x` | (-0.23, 0.15) | m | derived-from-official-CAD | anvil-cad |
| `top_plate_half_y` | 0.14 | m | derived-from-official-CAD | anvil-cad |
| `top_plate_t` | 0.008 | m | derived-from-official-CAD | anvil-cad |
| `top_plate_top_mid` | 0.588 | m | derived-from-official-CAD | anvil-cad |
| `top_plate_cutout` | (0.052, 0.024) | m | inferred | img-5017 (3 cut-outs at -X end, cosmetic) |
| `stroke` | 0.3 | m | derived-from-official-CAD | anvil-cad |
| `height_min` | 0.542 | m | derived-from-official-CAD | anvil-cad |
| `height_max` | 0.842 | m | derived-from-official-CAD | anvil-cad |
| `height_default` | 0.692 | m | derived-from-official-CAD | anvil-cad |
| `mass` | 21.7 | kg | official | docs (Wheeled Lift Base table); shop text + Shopify say 18 kg |
| `mass_shop` | 18 | kg | official | p-lift |
| `payload` | 40 | kg | official | docs |
| `wheels_powered` | False | - | official | p-lift ('not a robot mobile base') |
| `devbox_mount_xy` | (-0.245, 0) | m | inferred | fits plate behind column; img-5015/5022 |
| `devbox_mount_yaw_deg` | -90 | deg | inferred | screen faces outward (-X); front faces -Y |

#### Devbox 2.0 (`usd/devbox.usda`)

| param | value | unit | confidence | source |
|---|---|---|---|---|
| `body` | (0.355, 0.18, 0.326) | m | measured-from-photo | D inferred (kit.md §3); W,H img-diag @2.72 px/mm |
| `body_depth_conf` | 0.355 | m | inferred | 13.3in screen spans ~85-88% of the side (img-5051) |
| `edge_r` | 0.003 | m | inferred | folded steel edges |
| `foot` | (0.02, 0.005) | m | inferred | rubber feet dia, height |
| `handle` | (0.18, 0.04, 0.022) | m | measured-from-photo | img-5051/5043: length (X), height, grip dia |
| `mass` | 10 | kg | official | docs Devbox tech-spec table (marketing table says 10 lbs; Shopify 18 kg) |
| `com_z_frac` | 0.45 | - | inferred | PSUs low in chassis |
| `screen_side` | -1 | sign | measured-from-photo | img-5051 (left side panel seen from the front) |
| `screen_bezel` | (0.31, 0.195, 0.012) | m | inferred | 13.3in panel + bezel (kit.md §3) |
| `screen_active` | (0.2944, 0.1656) | m | official | 13.3in 16:9 active area |
| `screen_top_gap` | 0.015 | m | measured-from-photo | img-5051 |
| `screen_rear_gap` | 0.01 | m | measured-from-photo | img-5051, img-5043 |
| `bay_cover` | (0.146, 0.0415) | m | official | 5.25in bay bezel (2x, img-5051) |
| `rear_io_shield` | (0.04445, 0.15875) | m | official | ATX I/O shield (img-diag scale ref) |
| `rear_psu_face` | (0.086, 0.15) | m | official | ATX PSU, vertical (img-diag) |
| `pcie_pitch` | 0.02032 | m | official | PCIe slot pitch |
| `rear_robot_ports_uz` | (0.149, 0.091) | m | measured-from-photo | img-diag re-measured: u from rear-left edge, z above body bottom |
| `rear_robot_switch_uz` | (0.152, 0.047) | m | measured-from-photo | img-diag re-measured (kit.yaml had z 105; diagram gives ~47) |
| `rear_robot_switch` | (0.028, 0.021) | m | measured-from-photo | img-diag (bezel); rocker ~0.022 x 0.016 |

#### Camera module (`usd/camera_module.usda`)

| param | value | unit | confidence | source |
|---|---|---|---|---|
| `housing` | (0.0175, 0.036, 0.036) | m | derived-from-official-CAD | cad-cam camera.stp (36 x 36 x 17.5) |
| `front_lip` | 0.0035 | m | measured-from-photo | p-cam DSCF3781 (stepped front plate) |
| `rear_fins` | (0.0055, 5) | m | measured-from-photo | kit.yaml housing_colour (finned rear heat sink): depth, count |
| `boss` | (0.018, 0.0115, 0.006) | m | derived-from-official-CAD | cad-cam: OD, bore (M12), protrusion |
| `lens_barrel` | (0.014, 0.012) | m | measured-from-photo | p-cam / img-4997: dia, length beyond boss (lens-dependent ±5 mm) |
| `usb_stub` | (0.016, 0.011, 0.014) | m | inferred | screw-lock USB plug body (X, Y, Z) |
| `mass` | 0.15 | kg | official | docs (Shopify ships 0.1 kg) |
| `sensor` | Sony IMX678 1/1.8in, 2.0 um, 3856x2176 active | - | official | sony |
| `h_aperture_mm` | 20.955 | mm | inferred | Isaac/USD default 35mm-equiv aperture; only the FOV matters |
| `std_hfov` | 82 | deg | official | docs (standard lens 92/82/57 d/h/v) |
| `std_vfov` | 57 | deg | official | docs |
| `pfe_vfov` | 78 | deg | official | docs (pseudo-fisheye 151/133/78) |
| `fe_vfov` | 88 | deg | official | docs (fisheye 186/149/88) |
| `f_px_720p` | fisheye: 471.1; pseudo_fisheye: 545.9; standard: 702.8 | px | inferred | intr (kit.md §4) |
| `c_px_720p` | (639.5, 359.5) | px | inferred | intr (ideal centre) |

#### Quest 3S kit (`usd/quest3s.usda`)

| param | value | unit | confidence | source |
|---|---|---|---|---|
| `headset` | (0.1425, 0.1915, 0.102) | m | inferred | vrc 191.5 x 102 x 142.5 (estimate): D(X), W(Y), H(Z) |
| `headset_mass` | 0.514 | kg | official | meta-q3s |
| `strap_loop` | (0.19, 0.17, 0.032) | m | inferred | simplified head-strap loop: length behind headset, width, band height |
| `controller` | (0.095, 0.07, 0.13) | m | inferred | kit.md §5 130 x 70 x 95 ±15: depth(X), width(Y), height(Z) upright |
| `controller_mass` | 0.103 | kg | official | meta-tp (unclear if incl. AA ~0.023 kg) |
| `adapter` | (0.045, 0.045, 0.028) | m | inferred | 20 W USB-C brick (p-quest) |
| `adapter_mass` | 0.06 | kg | inferred | typical 20 W USB-C brick |
| `splitter` | (0.06, 0.025, 0.012) | m | inferred | kit.md §5 (dims unpublished) |
| `splitter_mass` | 0.02 | kg | inferred | typical inline USB-C splitter |
| `layout` | headset: (0.0, 0.0); controller_left: (0.03, 0.2); controller_right: (0.03, -0.2); power_adapter: (0.17, 0.07); pd_splitter: (0.17, -0.07) | m (x,y) | inferred | display layout (ours) |

<!-- END PARAMS -->

## Sources

| key | URL / location |
|---|---|
| anvil-cad | Anvil's own CAD numbers for the Wheeled Lift Base as used in Anvil's simulation (handed to yam-model by the overseer, 2026-11-11) |
| docs | https://docs.anvil.bot/llms-full.txt (Wheeled Lift Base, Anvil Devbox, Devbox 2.0, 60 FPS Camera Module, Quest Teleop Kit) |
| p-lift / p-devbox / p-cam / p-quest | https://shop.anvil.bot/products/{wheeled-lift-base, anvil-devbox-2-0, 60-fps-camera-module, quest-3s-teleop-kit} |
| img-5013 / 5015 / 5017 / 5022 | https://cdn.shopify.com/s/files/1/0716/3979/3841/files/DSCF50xx.jpg (lift base) |
| img-5051 / 5043 | https://cdn.shopify.com/s/files/1/0716/3979/3841/files/Copy_of_DSCF5051.jpg / Copy_of_DSCF5043.jpg (Devbox) |
| img-diag | Devbox rear port diagram, docs.anvil.bot (gitbook upload `6QcJ7p1Pq4aqkreEEUbK`, "Devbox diagram (Full).jpg") |
| cad-cam | https://github.com/anvil-robotics/anvil-gripper-hw `camera.stp` (CERN-OHL-S-2.0), measured with OCP |
| sony | https://www.sony-semicon.com/files/62/flyer_security/IMX678-AAQR_AAQR1_Flyer.pdf |
| intr | `specs/research/intrinsics.json` (specs/kit.md §4): intrinsics from the docs FOVs + Sony sensor geometry |
| meta-q3s / meta-tp | https://www.meta.com/quest/quest-3s/, https://www.meta.com/quest/accessories/quest-touch-plus-controller/ |
| vrc | https://vr-compare.com/headset/metaquest3s (dimensions flagged "estimate") |

All sources were retrieved 2026-11-11.

## License

All geometry here is our own parametric modelling: CSG and hulls from the numbers above, built by `tools/build_kit.py`.
The dimensions are facts taken from Anvil, Meta and Sony documentation and photos. No third-party meshes, textures or
CAD files are included or redistributed. The camera housing numbers were *measured* from Anvil's CERN-OHL-S-2.0
`camera.stp`. That file is not copied here, and the model is an independent re-creation from those dimensions.
