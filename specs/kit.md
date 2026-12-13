# Anvil OpenYAM Quest Teleop Kit + Wheeled Lift Base: dimension dossier for sim assets

> Research notes (yam-model, 2026-11-11). Paths under /tmp/ refer to the scratch workspace used during research; the numbers that drive the model are in specs/openyam.yaml.

Retrieved: **2026-11-11** for every source unless noted otherwise. The machine-readable twin is `kit.yaml` (same numbers, each as `{value, unit, source, confidence}`).
Hardware: OpenYAM Quest Teleop Kit `OY1-QTKIT-D3C2G` (2× OpenYAM, 3× 60 FPS cameras, 2× customizable grippers, Devbox 2.0, Quest 3S teleop kit, bimanual bracket) and Wheeled Lift Base `ACC-LIFTBASE`.

**Confidence labels.** `official` = stated by Anvil, Meta or Sony. `CAD` = derived-from-official-CAD: exact geometry from Anvil's or i2rt's published STEP/STL, measured with OCP `Bnd_Box`/`GProp` and trimesh sections. `photo` = measured-from-photo, with the scale reference and ± stated. `inferred` = reasoning or typical values; measure these first.

> Exowatt owns this hardware. Any `photo` or `inferred` number that drives sim contact or kinematics should be replaced by a tape or caliper reading. See the priority list in §8.

## Sources (short keys)

| key | URL |
|---|---|
| shop-json | https://shop.anvil.bot/products.json?limit=250 (also `/products/<handle>.json` for variant weights) |
| p-kit / p-lift / p-devbox / p-cam / p-grip / p-quest / p-yam | https://shop.anvil.bot/products/{openyam-quest-teleop-kit, wheeled-lift-base, anvil-devbox-2-0, 60-fps-camera-module, customizable-gripper, quest-3s-teleop-kit, openyam} |
| docs | https://docs.anvil.bot/llms-full.txt (sections: *OpenARM* weights table, *Anvil Devbox* tech specs, *Devbox 2.0*, *60 FPS Camera Module*, *Customizable Gripper*, *Quest Teleop Kit*, *Setting up the Anvil OpenYAM*, *Setting up the Anvil Dream Labs Kit*, *Controlling the Customizable Gripper*) |
| img-kEZv | bracket top view, docs: https://4223670213-files.gitbook.io/~/files/v0/b/gitbook-x-prod.appspot.com/o/spaces%2FT8swLPls6cg6zxcYD7sj%2Fuploads%2FkEZv5jjBZgudbpZiLvPG%2Fimage.png?alt=media |
| img-SmDW | assembled bracket photo, docs, OpenYAM bracket assembly (gitbook upload `SmDWnatAyhmNlo9VF0Ld`) |
| img-diag | Devbox rear port diagram, docs: https://4223670213-files.gitbook.io/~/files/v0/b/gitbook-x-prod.appspot.com/o/spaces%2FT8swLPls6cg6zxcYD7sj%2Fuploads%2F6QcJ7p1Pq4aqkreEEUbK%2FDevbox%20diagram%20(Full).jpg?alt=media |
| img-CedP | gripper with standard fingers, docs (gitbook upload `CedPnvCKFNk9VuiDjl1M`) |
| img-5013 / 5022 / 5015 / 5017 / 5025 | https://cdn.shopify.com/s/files/1/0716/3979/3841/files/DSCF50xx.jpg (lift-base product images) |
| img-4990 | https://cdn.shopify.com/s/files/1/0716/3979/3841/files/DSCF4990.jpg?v=1783394800 (kit, front) |
| img-5051 / 5043 | https://cdn.shopify.com/s/files/1/0716/3979/3841/files/Copy_of_DSCF5051.jpg / Copy_of_DSCF5043.jpg (Devbox) |
| cad-cam / cad-grip / cad-fingers | https://github.com/anvil-robotics/anvil-gripper-hw (`camera.stp`, `gripper_base.stp`, finger STEPs; local copy `/tmp/yamsrc/anvil-robotics_anvil-gripper-hw`) |
| i2rt | https://github.com/i2rt-robotics/i2rt/tree/main/i2rt/robot_models/arm/yam/v1 (`yam.urdf`, `assets/base.stl`) |
| sony | https://www.sony-semicon.com/files/62/flyer_security/IMX678-AAQR_AAQR1_Flyer.pdf |
| meta-q3s | https://www.meta.com/quest/quest-3s/ (fetched via r.jina.ai reader) |
| meta-tp | https://www.meta.com/quest/accessories/quest-touch-plus-controller/ |
| vrc | https://vr-compare.com/headset/metaquest3s |

---

## 1. Bimanual OpenYAM bracket

**Frame B.** The origin is the centre of the bracket's bottom face. +x points right as seen standing in front of the kit (scene camera facing you). +y points to the front/workspace bar, the bar *without* the two L connectors. +z points up.

| quantity | value | conf. | source / scale reference |
|---|---|---|---|
| Construction | Black anodised Al-extrusion rectangle with 2 long bars and 2 end members. A black 3D-printed U handle sits at each end. A vertical camera bar slides over 2 L connectors at the centre of the back bar and is locked with set screws. The black sheet-metal scene-camera mount is fixed with 2× M6×12. It ships in 2 pieces (frame + camera bar). | official | docs (OpenYAM + Dream Labs setup) |
| Long-bar profile | **4080 laid flat**: 80 mm (y) × 40 mm (z), 2 T-slot channels on top at 40 mm pitch | photo + CAD | The YAM base-plate end slots are 6×11 mm, elongated across the plate, with centres at ±17.5 mm, so they reach ±20 mm, exactly the 40 mm channel pitch (i2rt). Docs: "two in each of the frame's two channels". Top view shows 2 channels at ¼ and ¾ of the bar width (img-kEZv). |
| Fasteners | M6 T-nuts pre-installed. Arm screws are M6×10 (OpenYAM guide) or M6×20 (Dream Labs guide). | official | docs |
| Frame outer length (x) | **700 mm ± 35** | photo | img-5013: the 40 mm front face gives 681 mm. img-kEZv: 80 mm bar width gives 743, the 40 mm camera-bar face gives 703, and the Ø10 M6 heads give 684. |
| Frame outer depth (y) | **260 mm ± 15** | photo | img-kEZv: 241 px at ≈0.92 px/mm, i.e. 80 + ~100 opening + 80 |
| Frame height | 40 mm ± 3 | photo | 4080 laid flat |
| Inner opening | ~580 × 100 mm (±40, ±15) | photo | img-kEZv |
| Handles | Black FDM U-handle, grip running front–back. ~185 mm long (y) ± 25, ~45 mm wide ± 10, top ~50 mm ± 15 above the frame, ~30 mm hand clearance | photo | img-kEZv, img-SmDW, img-5013 |
| Arm mounting rule | Each 200×70×10 base plate is bolted along a long bar at the outer end, next to the handle. Grippers face the front bar. The arrow points right for orders after 2026-10-05. | official | docs |
| **Observed arm layout** | **Staggered**: left arm on the front bar, right arm on the back bar. Seen in 3 photos. **Verify on the delivered kit.** | photo | img-4990, img-5013, img-SmDW |
| Left J1 axis in B | (−216, +90, 40) mm; ±25 / ±15 / ±3 | photo | img-5013 (40 mm face scale) |
| Right J1 axis in B | (+215, −90, 40) mm | photo | same |
| **J1 spacing** | **430 mm ± 40 in x**, 180 mm ± 20 in y (0 if both arms are actually on one bar) | photo | J1 sits ~135 ± 20 mm from each frame end |
| YAM base plate (scale ref) | 200.0 × 70.0 × 10 mm plate (73.1 mm with the J1 bracket). End slots 6×11 at ±90 mm (180 c-c). J1 axis at the plate centre. | CAD | i2rt `base.stl` (trimesh bbox + sections) |
| Camera-bar profile | **2040**: 20 mm face to the front, 40 mm in y | photo | img-kEZv, img-4990 |
| Camera-bar length | **650 mm ± 25**, bottom centre at (0, −90, 40) | photo | img-kEZv (600 px), img-4990 |
| Camera-bar top | z ≈ 690 mm ± 30 | photo | img-4990 |
| **Scene (top) camera** | Optical centre ≈ **(+50, −35, 665) mm** (±15, ±20, ±40). Points toward +y (workspace) and **pitched ≈ 65° ± 15° down** from horizontal. Yaw ≈ 0, roll ≈ 0. Pitch is adjustable through a pivot and arc slot. | photo | img-5013, img-5025, img-4990. Pitch comes from foreshortening of the 36 mm cube front and top faces. |
| Frame mass | **5.5 kg ± 1.5** | inferred | 4080 ≈2.8 kg/m × 1.4 m = 3.9, end members 0.5, 2040 ≈0.85 kg/m × 0.65 = 0.55, handles and hardware ~0.55 |

Photos: `photos/bracket_topview_kEZv_annotated.jpg`, `bracket_topview_kEZv_grid.jpg`, `bracket_front_DSCF5013_annotated.jpg`, `bracket_front_DSCF4990_crop.jpg`, `bracket_assembled_SmDW_orig.png`, `bracket_Lconnector_oxMR_orig.png`, `yam_baseplate_M6x10_orig.png`, `scene_camera_mount_DSCF5013_grid.jpg`, `scene_camera_mount_DSCF5025_grid.jpg`.

## 2. Wheeled Lift Base (ACC-LIFTBASE, USD 800)

| quantity | value | conf. | source / scale reference |
|---|---|---|---|
| Mass | **21.7 kg** (docs Wheeled Lift Base table) vs **18 kg** (shop text; also the Shopify variant weight 18 000 g). The docs OpenARM weights table also lists "Lifting platform" at 14.75 kg. **Use 21.7 kg** and weigh the unit to confirm. | official (conflicting) | docs, p-lift |
| Supported payload | 40 kg | official | docs |
| Wheels powered | No ("not a robot mobile base") | official | p-lift |
| Devbox location | On the lower platform (the base plate beside the column) | official + photo | p-lift, img-5022 |
| OEM | **Not identified.** Bing, DDG and Mojeek were blocked from this host. It looks like a generic CN/TW mobile lifting-column stand. | — | — |
| Column | Single square 2-stage telescoping Al column (silver anodised, grooved extrusion) on a white square foot flange. Outer ≈120 mm, inner ≈105 mm square (±25). | photo | img-5013, img-5017, img-5022 |
| Actuation | **No crank visible** in any of the 6 photos. Most likely an electric DC lifting column (gas spring possible). Hand switch and cable not seen. | inferred | img-5015 |
| Column visible, retracted | 410 mm ± 45 | photo | img-5022. Scale: Devbox height 326 mm at the adjacent edge. |
| Column visible, extended (as photographed) | 606 mm ± 65, so stroke is **≥ ~200 mm ± 40** (true max unknown) | photo | img-5013 vs 5022: same camera pose, base plate pixel-identical |
| Top surface height (floor → top plate) | **min ≈ 510 mm ± 50**. Photographed extended ≈ 706 mm ± 70. | photo | caster 80 + plate 6 + flange 8 + column + plate 6 |
| Top plate | ≈ **320 × 220 × 6 mm** (±20 %), brushed Al with cut-outs. The bracket is C-clamped on top. | photo | img-5013 (vs 700 mm bracket), img-5017 |
| Base plate / lower platform | ≈ **450 × 500 × 6 mm** (±20 %), top ≈ 86 mm ± 15 above the floor. No separate shelf: the Devbox stands on the base plate. | photo | img-5015, img-5017 (strong perspective, low confidence) |
| Casters | **4** plate-mount swivel casters with total-lock brakes, black wheels, zinc forks. Wheel ≈ **55 mm ± 10** (2-in class). Caster height ≈ 80 mm ± 12. Near the corners, inset ~25 mm. | photo | img-5017, img-5022 |

Since these notes, Anvil's own CAD numbers for the lift base arrived (SDK lift scene; top plate 0.692 m at mid-stroke,
0.30 m stroke, base plate 515 × 380 mm, column 200 / 114 mm, top plate 380 × 280 mm). `specs/openyam.yaml` and
`assets/kit/usd/lift_base.usda` follow the CAD; the photo values above are kept for comparison.

Photos: `photos/liftbase_min_DSCF5022_annotated.jpg`, `liftbase_ext_DSCF5013_annotated.jpg`, `wheeled-lift-base__DSCF5015.jpg`, `wheeled-lift-base__DSCF5017.jpg`.

## 3. Anvil Devbox 2.0

| quantity | value | conf. | source / scale reference |
|---|---|---|---|
| Mass | **10 kg** (docs tech-spec table). "10 lbs" in the 1.0→2.0 marketing table conflicts with it. Shopify shipping weight is 18 kg. **Use 10 kg**: a steel tower with 750 W + 800 W PSUs and a monitor is not 4.5 kg. | official (conflicting) | docs |
| Form factor | Black powder-coated steel industrial mini-tower, fully enclosed, mITX industrial board. 2× 5.25″ bay covers top-front. Black U carry handle on top (≈180 mm long, ≈40 mm high ± 10). | official + photo | docs, img-5051, img-5043 |
| **Body H × W** | **326 mm ± 15 × 180 mm ± 8** (excluding handle and feet) | photo | img-diag at 2.72 px/mm. Calibrated on the I/O shield 158.75 × 44.45 mm, the vertical ATX PSU 150 × 86 mm, and the 20.32 mm PCIe pitch. Cross-check: in img-5051 the side height is 1.85–1.88× the 13.3″ active screen height, giving ≈306–330. |
| Body depth | **355 mm ± 30** | inferred | The 13.3″ monitor (≈310 mm) spans ~85–88 % of the side. Typical 4-slot industrial mini-tower. |
| Width incl. monitor | ≈195 mm ± 10 | photo | img-5051 |
| Screen | Built-in 13″ touch monitor (photo ratio fits 13.3″ 16:9). Mounted **flush and vertical on the LEFT side panel** (viewed from the front), landscape, **no tilt**. Top edge ~15 mm below the case top, ~10 mm from the rear. Bezel ≈310 × 195 × 12 mm (inferred). USB-C ×2 + mini-HDMI on the monitor's rear edge. | official (13″) + photo | docs, img-5051, img-5043 |
| Front face | 2× 5.25″ covers, vent, LEDs, 2× USB-A, rocker power switch, lower perforated grille | photo | img-5051 |
| Rear face (port diagram) | Top-left: mITX I/O. Top-right: ATX 750 W PSU (IEC + switch). Bottom-left: PCIe (4-port USB3 camera card, CAN card, Wi-Fi). Bottom-right: 4 robot ports (2+2 block, ≈ x 150, z 195 mm) and the **big red robot-power rocker** (≈ x 150, z 105 mm ± 8, from the rear-left-bottom corner) above a second IEC inlet (800 W robot PSU). | official labels + photo positions | img-diag, p-devbox |
| Finish | Matte textured black; silver PCIe brackets | photo | img-5051 |
| OEM chassis | Not identified (industrial 4-slot mini-tower; the monitor looks like an Anvil add-on) | — | — |

Photos: `photos/devbox_rear_diagram_annotated.jpg`, `devbox_rear_diagram_orig.jpg`, `devbox_front_side_DSCF5051_annotated.jpg`, `anvil-devbox-2-0__Copy_of_DSCF5043.jpg`.

## 4. 60 FPS camera module (×3: 2 wrist + 1 scene)

### Geometry (CAD-exact, `camera.stp` = "Camera+Camera Mount", single solid, 20.09 cm³)

| quantity | value | conf. |
|---|---|---|
| `camera.stp` bbox | **57.0 × 135.1 × 71.2 mm** (camera + wrist mount as exported) | CAD |
| Camera housing | **36.0 × 36.0 × 17.5 mm** Al box | CAD |
| Lens-holder boss | OD 18.0, bore 11.5 (M12), protrudes 6.0 mm | CAD |
| Lens beyond holder | ≈10 mm ± 5 (lens-dependent) | photo |
| Wrist mount plate | Ø56.96 × 2.0 mm, holes on PCD 38: 4× Ø3.2 at 45/135/225/315°, 2× Ø3.0 at 90/270°. Sandwiched between the wrist flange and the gripper. | CAD |
| Mount strip | 2 mm strip leaving the plate at r≈30, bent 45° toward the fingers | CAD |
| Mass | 0.15 kg (docs); Shopify shipping 0.1 kg | official |

**Wrist-camera pose in frame G.** Origin is the centre of the gripper's Ø57 wrist face. +z runs along the gripper toward the fingertips. +y points radially toward the camera. All values are CAD.

* Lens-holder front-face centre: **(0.06, 81.70, 56.67) mm**; holder tip (0.06, 77.44, 60.92); housing centre (0, 87.9, 50.5).
* Optical axis **(0, −0.708, +0.706)**: tilted **45.07°** inward from the gripper axis. It crosses the gripper axis at z ≈ **138 mm** (the fingertip region; gripper body is 67 mm, fingers about 85 mm more).
* Azimuth about the gripper axis: the camera sits **perpendicular to the finger-travel axis** and looks between the fingers (photo: DSCF3808, docs gripper photos). The CAD hole pattern is symmetric and cannot decide this on its own.

### Sensor (Sony IMX678-AAQR/AAQR1, official, sony)
Type 1/1.8 (8.86 mm diagonal). Unit cell **2.0 µm**. Active **3856 × 2176**; effective 3856 × 2180; recommended recording **3840 × 2160** (7.68 × 4.32 mm). 2×2 binning gives 1920 × 1080 at 72 fps.

### Intrinsics (inferred: `work/intr2.py` → `intrinsics.json`)
Assumptions: 16:9 modes use the full sensor, scaled. 640×480 is a 4:3 centre crop of the 16:9 field (same vertical FOV). The principal point is the ideal centre; real modules are off by ~20–40 px. Fisheye lenses use the **equidistant** model (r = f·θ), the standard lens uses **pinhole**. f is the mean of the values derived from the docs' h/v/d FOV; the ± is half the spread. **fx = fy** (square pixels).

| lens (docs FOV d/h/v) | model | 1280×720 f (cx, cy) | 1920×1080 f (cx, cy) | 640×480 f (cx, cy) | ±f |
|---|---|---|---|---|---|
| Fisheye 186/149/88 | equidistant | **471.1** (639.5, 359.5) | 706.7 (959.5, 539.5) | 314.1 (319.5, 239.5) | 4.3 % |
| Pseudo-fisheye 151/133/78 | equidistant | **545.9** (639.5, 359.5) | 818.8 (959.5, 539.5) | 363.9 (319.5, 239.5) | 2.6 % |
| Standard 92/82/57 | pinhole | **702.8** (639.5, 359.5) | 1054.2 (959.5, 539.5) | 468.5 (319.5, 239.5) | 5.2 % |

Equivalent focal lengths on the sensor are 2.83 mm, 3.28 mm and 4.22 mm. For pinhole-only simulators (MuJoCo `fovy`), use vFOV 88° / 78° / 57°, or render wide and remap with the equidistant model.

**Shipped default lens.** Not determinable. The shop packing list ships the module "without lens" plus a 180° fisheye, a 150° wide-angle and a standard M12 lens. Assembled product photos show a short black domed M12 lens, which fits the fisheye or pseudo-fisheye (inferred). Calibrate whichever lens is fitted.

Photos and renders: `photos/camera.png`, `camera_body_local.png`, `gripper_asm.png`, `gripper_with_wrist_camera_docs.jpg`, `customizable-gripper__DSCF3808.jpg`, `60-fps-camera-module__DSCF3781_….jpg`.

## 5. Meta Quest 3S + Touch Plus, and Anvil extras

| quantity | value | conf. | source |
|---|---|---|---|
| Kit contents | Quest 3S + original Touch Plus controllers (APK pre-provisioned), 20 W USB power adapter, USB PD/data splitter | official | p-quest |
| Kit mass | 1.4 kg (docs "full kit"); Shopify shipping 2 kg | official | docs |
| Headset mass | **514 g** | official | meta-q3s ("Headset weight 514 grams") |
| Headset dims (no strap) | **191.5 × 102 × 142.5 mm** (±5) | inferred | vrc, flagged "estimate" there; Meta publishes none |
| Touch Plus mass | **103 g each** (unclear if this includes the AA, ~23 g) | official | meta-tp |
| Touch Plus dims | ≈130 × 70 × 95 mm ± 15 each | inferred | no official figure |
| Power adapter | 20 W USB-C PD (shop). Docs text says "30W" (conflict). | official | p-quest / docs |
| PD/data splitter | Inline USB-C Y-splitter; dims unpublished. Model as ≈60 × 25 × 12 mm. | official / inferred | p-quest |
| Link | USB to Devbox (TCP over ADB), 90 Hz per controller, controllers over BT, 15 ft | official | docs |

## 6. Customizable gripper exterior

| quantity | value | conf. | source |
|---|---|---|---|
| Mass | **0.72 kg** (confirmed) | official | docs |
| Stroke | **0–110 mm** (confirmed) | official | docs |
| Force | 150 N rated / 350 N max; linear direct drive; DM-J4310-2EC; IP20 | official | docs |
| Motor housing | Black cylinder **Ø57.0 × 48.0 mm**; wrist face 4× Ø3 on PCD 38 | CAD | cad-grip |
| Rail housing | Silver Al **108.0 × 51.0 × 19.1 mm** | CAD | cad-grip |
| Body height (wrist face → finger face) | **67.14 mm** | CAD | cad-grip |
| `gripper_base.stp` bbox | 115.37 × 94.51 × 67.14 mm (rotated 30° in file), 180.1 cm³ | CAD | cad-grip |
| Finger carriage | 43.67 × 51.73 × 18.25 mm | CAD | cad-fingers |
| Standard fingers | Black 3D-printed triangular fins, **not in the GitHub CAD**. ≈85 mm ± 10 above the rail, ≈95 mm ± 15 long at the base. | photo | img-CedP (Ø57 housing = 7.7 px/mm) |
| **Finger pads** | Black textured (fine diamond-knurl) elastomer, rubber/foam anti-slip sheet, apparently adhesive, on the upper inner jaw face. Top edge ~3 mm below the tip. **≈55 × 30 × 2.5 mm** (±8, ±8, ±1). Material is not stated by Anvil. | photo | img-CedP, DSCF3808 |
| Alt. finger CAD bboxes | fine-tip 49.0 × 78.0 × 33.6 (29.1 cm³); wide-tip 49.2 × 33.9 × 76.0 (23.9 cm³); toothed 49.0 × 76.0 × 33.6 (41.4 cm³); hollow jaw 73.8 × 34.2 × 68.0 (29.2 cm³) | CAD | cad-fingers |

Photos: `photos/gripper_pad_CedP_annotated.jpg`, `gripper_standard_fingers_pads_docs.jpg`.

## 7. Method notes
* CAD: `work/cad.py` (OCP `STEPControl_Reader`, `BRepBndLib.AddOptimal`, `BRepGProp.VolumeProperties`) writes `cad_bbox.json`. `work/tess.py` writes STL, then `camgeo*.py` fits the camera frame with trimesh sections and a min-area rectangle.
* Photos: grid overlays (`work/grid.py`) on full-resolution Shopify originals (6000 px) and gitbook originals. Scale refs used: 40 mm extrusion face, 80 mm bar, Ø10 M6 heads, 200 × 70 mm YAM plate (i2rt), Ø57 gripper housing, ATX I/O shield, ATX PSU, PCIe pitch, 13.3″ panel.
* Not found (web search was blocked from this host): the OEMs of the lift column and the Devbox chassis, and official Touch Plus dimensions.

## 8. Measure-first list (largest sim impact)
1. Arm layout on the bracket (staggered vs same bar) and the J1–J1 vector.
2. Bracket L × W, handle envelope, and camera-bar height plus scene-camera pose and pitch.
3. Lift base: min/max top height (stroke), top and base plate sizes, caster positions, mass (18 or 21.7 kg), actuation type.
4. Devbox depth and mass.
5. Which lens is fitted on each camera, plus a checkerboard calibration (replaces §4 intrinsics).
6. Finger pad size and material, and standard finger geometry (no CAD).
