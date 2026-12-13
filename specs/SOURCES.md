# Sources (yam-model)

Every source used for the OpenYAM bench twin is listed below with what we took from it. Unless noted, each was
retrieved on **2026-11-11**. The short ids (`S_*`) match the `sources:` block in `openyam.yaml`.

## Anvil Robotics (the vendor)

| Id | Source | What we took |
|---|---|---|
| S_ANVIL_SDK | PyPI `anvil-robotics` **2.0.0b4** (uploaded 2026-11-11). We read it only through its documented public API: `ArmDescription.shipped("openyam/v2")`, `WorkcellConfig.OPENYAM_V2_{SINGLE,BIMANUAL}.composed_urdf`, and the `anvil/sim/scenes/{lift,lift_bracket}.xml` collision-box numbers | OpenYAM v2 joint origins and axes; link, hand and finger masses, CoMs and inertias; hand, TCP, finger and wrist-camera frames; finger m/rad; bimanual mounts; pole-camera pose; lift-bracket rail, pole and clamp boxes; lift base plate, column, top plate and stroke; Anvil names (`left_joint_1`, `pole_cam`, `left_wrist_cam`). All of it is in `reference/anvil_sdk_openyam_v2.yaml` |
| S_DOCS_* | https://docs.anvil.bot/llms-full.txt (mirror of docs.anvil.bot / docs-origin.anvil.bot): products/openyam, products/openarm (weights table), 60-fps-camera-module, customizable-gripper, anvil-devbox, devbox-2.0, quest-teleop-kit, user-guides/setting-up-the-anvil-openyam, technical-reference/* | Arm specs (reach, mass, payload, motors, control rates); gripper (0.72 kg, 0–110 mm, 150/350 N, DM-J4310, 0…−2.858 rad, feed-forward); camera (IMX678, modes, three lenses, 0.15 kg); Devbox 2.0 specs and port diagram; lift base mass and payload; ROS 2 topics and joint names; bracket assembly text (v2 arrow after 2026-10-05) |
| S_SHOPJSON | https://shop.anvil.bot/products.json?limit=250 plus product pages and `/products/<handle>.json` | SKUs, prices, variant weights, packing lists, product photos (DSCF*) |
| S_LOADER | github.com/anvil-robotics/anvil-loader @ `6851ec7` | `config/openyam_quest_teleop.yaml` (teleop/homing kp/kd, gripper feed-forward 0.8 N·m, error threshold, home poses); docker-compose (ros2/webapps images `:1.2.20`, `robot-meshes` volume) |
| S_OPENARM_CFG | github.com/anvil-robotics/openarm @ `859bf28` `openarm/damiao/config.py` (+ branch `set-zero-range`) | OPENYAM2 motor types, CAN ids, zero-calibration ranges |
| S_EAI_* | github.com/anvil-robotics/anvil-embodied-ai (main; branch `andre/inference-replay` @ `576ffdb`) | Converter configs (prefixes, camera topics); the openarm_v2 URDF naming pattern |
| S_GRIPPER_HW | github.com/anvil-robotics/anvil-gripper-hw @ `3dfd4c3` (**CERN-OHL-S-2.0**) | STEP files for the gripper body, finger mounts, fine-tip/toothed/wide-tip flanges and the camera mount. These are converted to meshes in the asset |
| — | github.com/anvil-robotics/{OpenYAM_description, OpenYAM_hardware} | "Coming Soon" stubs: no files on any branch |

**About the Anvil SDK.** The `anvil-robotics` package is **proprietary** (`LicenseRef-Proprietary`: no copying beyond
installation, no redistribution, no reverse engineering). Exowatt owns the hardware this twin models. We used the
SDK's documented public API, as an owner of the hardware, to read numeric parameters only.

- **No files from the package are redistributed.** That covers its URDF, meshes, MJCF and code.
- The numbers are recorded as facts in `reference/anvil_sdk_openyam_v2.yaml`.
- The twin's meshes come from MIT-licensed or CERN-OHL sources.

## Lineage, motors, geometry

| Id | Source | What we took |
|---|---|---|
| S_MENAGERIE | github.com/google-deepmind/mujoco_menagerie @ `370c439` `i2rt_yam` (**MIT**, © 2025 i2rt robotics) | Arm link visual meshes (body frames = Anvil link frames; checked in `assets/openyam/build/manifest.json`); armature convention |
| S_I2RT | github.com/i2rt-robotics/i2rt @ `c8c29ce` (MIT): `robot_models/arm/yam/v1`, `station/*`, `robots/config/*.yml`; legacy `robot_models/yam/yam.urdf` @ `d4efb66` | Lineage proof (yam_v0 = OpenYAM joint origins); Coulomb feed-forward values; station camera conventions; twin v1 geometry |
| S_MOTORS | github.com/dmBots/DM-J4340P-2EC @ `98a29a9`, DM-J4340-2EC @ `986209a`, DM-J4310-2EC @ `2da08d2` (manuals, drawings, T–N curves); damiaokeji.com product pages; https://wiki.seeedstudio.com/damiao_series/; github.com/enactic/openarm_teleop @ `eb2d493` + openarm_mujoco @ `1daab06`; mujocolab/mjlab @ `a6a76e5`; IsaacLab @ `8029e32` (USD drive units) | Torque, speed, gear ratio, rotor inertia → armature; friction estimates; MIT quantization; per-degree USD drive units (see `motors.md`) |
| S_KITDIMS | Photo measurements on full-resolution Shopify and GitBook originals (DSCF5013/5015/5017/5022/5025/4990/5043/5051/3808/3781, gitbook uploads kEZv/SmDW/CedP/Devbox diagram), scaled from known features (40/80 mm extrusion faces, 200×70 mm YAM plate, Ø57 gripper housing, ATX I/O shield) | Rectangular-frame bracket, lift base photo heights, Devbox body, pads (see `kit.md`) |
| S_SONY | https://www.sony-semicon.com/files/62/flyer_security/IMX678-AAQR_AAQR1_Flyer.pdf | IMX678: 2.0 µm pixels, 3856×2176 active |
| S_META | https://www.meta.com/quest/quest-3s/, …/quest-touch-plus-controller/, https://vr-compare.com/headset/metaquest3s | Quest 3S 514 g; Touch Plus 103 g; headset dimensions (estimate) |
| HF / LeRobot | huggingface.co datasets/models (anvil-robotics, kiteml/dual-openyam-close-box, lerobot/abc_130k_v3_train); huggingface/lerobot @ `e581c1d` (`yam_follower`, `bi_yam_follower`) | Naming conventions in the ecosystem (no Anvil OpenYAM dataset exists) |
| S_ZIP | The order of the kit from Anvil Robotics (2026-10-24): SKUs `OY1-QTKIT-D3C2G`, `OY1-SPARES`, `ACC-LIFTBASE` | What the kit contains |

## Not found or not accessible

- Anvil's OpenYAM ROS description in the Devbox image (`ros2:1.2.20`), to be pulled from a Devbox.
- The OEM part numbers for the lift column and the Devbox chassis.
- Official Touch Plus dimensions.
- Damiao friction and backlash figures.
