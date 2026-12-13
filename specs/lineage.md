# OpenYAM lineage and reference data for a simulation twin

> Research notes (yam-model, 2026-11-11). Paths under /tmp/ refer to the scratch workspace used during research; the numbers that drive the model are in specs/openyam.yaml.

Retrieved: **2026-11-11** (every source below was read that day unless noted).
Confidence tags: `official` (published by the maker), `derived-from-official` (computed by me from official files), `measured-from-photo`, `inferred` (my interpretation; check it before you rely on it).
Machine-readable companion: `/tmp/yam-research/lineage.yaml`. Raw evidence: `/tmp/yam-research/lineage_work/`.

---

## 0. Decision summary

1. **Anvil publishes an official OpenYAM model, but you can't redistribute it.** PyPI `anvil-robotics` 2.0.0b4 (uploaded 2026-11-11) ships OpenYAM v1/v2 arm descriptions, composed URDFs and meshes, and its public API exposes them. The license is `LicenseRef-Proprietary`: *"You may not copy it except as installing it does, redistribute it, or reverse engineer…"* I called only the documented public API (`ArmDescription.shipped`, `RobotConfig.composed_urdf`, `anvil.recorder.mesh`) to read the numbers. Use them as **reference values**. Don't vendor the URDF or meshes into the twin. `official`. Source: https://pypi.org/project/anvil-robotics/2.0.0b4/
2. **The OpenYAM descends from i2RT's original `yam_v0` URDF (Onshape doc `d3fe09210e54391ea739d547`), the same file MuJoCo Menagerie `i2rt_yam/yam.xml` was built from.**
   - Every OpenYAM v1 joint origin matches that legacy URDF to every printed digit.
   - `base_link`, `link_1` and `link_2` masses and COMs are identical.
   - `link_3` through `link_6` are heavier in OpenYAM, and the joint limits differ.
   - OpenYAM **v2** changes only the `joint_1` height, from 0.0631 to 0.0664 m.
   - `derived-from-official` (file comparison). See §2.
3. **Best i2RT starting point for an MIT-licensed twin:** MuJoCo Menagerie `i2rt_yam/yam.xml` (MIT). The equivalent source is the legacy i2RT `robot_models/yam/yam.urdf` at commit `d4efb66`.
   - Both have the same body names (`link_1…link_6`) and the same joint frames as OpenYAM.
   - To match OpenYAM v2: set `link_1` z to 0.0664; change limits to J1 −150..180, J3 0..230, J4 ±95, J6 −135..105; replace the `link_3…link_6` inertials; and model Anvil's gripper (0.7 kg hand, two prismatic fingers 0–50 mm each).
   - The current i2RT `arm/yam/v1` (and `yam_pro`, `yam_ultra`) have the same in-plane link lengths, but the frames are re-exported, the base is 6–9.5 mm taller and the inertials differ. Of those three, `yam`/`yam_pro` v1 are closest. `yam_ultra` v2 is ruled out because it has a DM4340 on J4, and `big_yam` because it uses DM6248 motors and is longer. `derived-from-official`.
4. **Reach check.**
   - Anvil's "610 mm without gripper" matches the radial distance from the joint-1 axis to the **joint-5 axis** at full extension: **0.6102 m** in both the Anvil URDF and the i2RT `yam` URDF.
   - Anvil's "680 mm with gripper" does not match any frame. The nearest are shoulder (J2) → `hand` at 0.6755 m and J1 axis → `hand` at 0.6955 m.
   - Full-stretch distances from the J1 axis: J6 frame 0.6455 m, flange (`hand`) 0.6955 m, `hand_tcp` 0.7755 m, fingertip ≈ 0.798 m.
   - `derived-from-official` (numbers) and `inferred` (which point Anvil measured to).
5. **Anvil's own naming.** No Anvil-published OpenYAM dataset exists on Hugging Face; the only Anvil dataset is an OpenARM one.
   - The SDK's LeRobot exporter writes `observation.images.<camera>`.
   - Actuator names are `left joint_1 … left joint_6, left gripper, right joint_1 … right gripper`.
   - URDF joints are `left_joint_1 … left_joint_6, left_finger_joint1` (with `right_` equivalents).
   - The bimanual preset's camera links are `pole_cam`, `left_wrist_cam` and `right_wrist_cam`.
   - The only OpenYAM datasets on Hugging Face are third-party (`kiteml/dual-openyam-close-box`, `huccal/…`). They use `left_joint1…6`, `left_arm/gripper` and cameras `top`, `left_wrist`, `right_wrist` at 640×480, 30 fps.
6. **Bimanual geometry (Anvil SDK `OPENYAM_V*_BIMANUAL`, stand `lift_bracket`).**
   - Arm bases are at (0.07974, ±0.305, 0.04001) m in the lift top-plate frame, so they are **0.610 m apart**. i2RT's YAM stations and yambox use the same 0.61 m.
   - `pole_cam` is at (0.1441, 0, 0.7248), pitched 60° down and facing +x.
   - Each wrist camera is 74 mm off the hand axis, tilted 47.3° toward the fingers.
   - `official`.

---

## 1. i2RT YAM family: official specs

### 1.1 Shop specs (i2rt.com Shopify `products.json`, product bodies dated 2026-11-11)

Source: https://i2rt.com/products.json (pages: https://i2rt.com/products/yam-6-dof-arm, …/yam-pro-6-dof-arm-copy, …/yam-ultra-6-dof-arm, …/big-yam-6-dof-arm, …/yam-7, …/yam-gripper-1, …/yam-gripper-crank-shaft). All `official`.

| Model (handle) | Nominal payload | Max workspace range | Arm weight incl. gripper | Gripper throw | Notes |
|---|---|---|---|---|---|
| YAM (`yam-6-dof-arm`) | 2 kg | 750 mm | 5.02 kg | 95 mm | |
| YAM Pro (`yam-pro-6-dof-arm-copy`) | 3 kg | 750 mm | 5.06 kg | 95 mm | |
| YAM Ultra 2 (`yam-ultra-6-dof-arm`) | 4 kg | 750 mm | 5.3 kg | 95 mm | "Upgraded J4 with 43x40P-10 actuator"; renamed from YAM Ultra |
| BIG YAM (`big-yam-6-dof-arm`) | 4 kg | 1100 mm | n/p | 95 mm | |
| YAM 7 (`yam-7`) | 4 kg | 802.7 mm | 6.64 kg | 95 mm | i2RT GF-series actuators, not Damiao |
| Linear Gripper (`yam-gripper-1`) = `linear_4310` | — | — | — | 95 mm | |
| Crank Shaft Gripper = `crank_4310` | — | — | — | 95 mm | |

The shop does **not** publish repeatability or max joint speeds for any YAM model (`official`, by absence). A "Repeatability <±0.2 mm" line in Anvil's docs belongs to the Linkerbot L6 hand, not to an arm.

### 1.2 Repo facts (i2rt-robotics/i2rt @ `c8c29ce`, tag v1.4.3, 2026-11-11; MIT)

Source: https://github.com/i2rt-robotics/i2rt/blob/c8c29ce470410135ba71029f28cdcbac1c787f14/README.md and `i2rt/robot_models/arm/*/v*/README.md`, `i2rt/robots/config/*.yml`. All `official`.

| Variant | Arm mass (no gripper) | Motors J1..J6 | J1 | J2 | J3 | J4 | J5 | J6 | Joint-1 origin z | J2 axis height | Last offset |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `yam` v1 | 4.292 kg | 4340,4340,4340,4310,4310,4310 | −150..180 | 0..210 | 0..180 | −97..90 | −90..90 | −120..120 | 0.068 | 0.1135 | 0.0356 |
| `yam_pro` v1 | 4.349 kg | same as yam | same | same | same | same | same | same | 0.068 | 0.1135 | 0.0356 |
| `yam_ultra` v1 | 4.521 kg | same as yam | same | same | same | same | same | same | 0.0733 | 0.1188 | 0.0419 |
| `yam_ultra` v2 ("YAM Ultra 2") | 4.597 kg | 4340 ×4, 4310 ×2 | same | same | same | same | same | same | 0.0733 | 0.1188 | 0.0419 |
| `big_yam` v1 | 5.307 kg | 6248,6248,4340,4340,4310,4310 | −165..165 | 0..180 | 0..173 | −97..90 | −90..90 | −120..120 | 0.0666 | 0.1306 | — (upper arm 0.385, forearm 0.382) |
| `yam_7dof_*` | 5.844 kg | DM6248 ×2, DM4340 ×3, DM4310 ×2 | 7 DOF | | | | | | | | |

- **Common in-plane geometry** of yam, yam_pro and yam_ultra (`official`):
  - upper arm 0.264 m;
  - forearm (−0.0600003, 0.244999), norm 0.2522 m;
  - J4→J5 offset 0.0740/0.0403 m;
  - J5→flange 0.0405 m, plus a last offset of 0.0356 m (0.0419 m on Ultra).
- **Differences** (`derived-from-official`):
  - `yam` vs `yam_pro`: same kinematics, but `yam_pro` mirrors some lateral offsets and has a heavier `link2` (1.526 vs 1.469 kg). Its J4 kp is 40 vs 10 (config).
  - `yam_ultra`: base 5.3 mm taller, last offset 6.3 mm longer, heavier base and link2.
  - Ultra v2 differs from Ultra v1 only in its link3/link4 inertials and a DM4340 on J4.
- **Gripper masses** (README, `official`): `linear_4310` 0.695 kg, `crank_4310` 0.600 kg, `flexible_4310` 0.697 kg, `linear_3507` 0.445 kg.
- **`linear_4310`** (`official`):
  - Motor DM4310.
  - `gripper_stroke: 0.096` m and `motor_stroke: 6.57` rad (`i2rt/robots/config/linear_4310.yml`).
  - MJCF fingers are slide joints, 0..0.0475 m each.
  - `grasp_site` is 144.65 mm along flange +Z.
  - **Force:** no published spec. The SDK default limiter is `limit_gripper_force=50.0` N (`i2rt/robots/get_robot.py:604`), and Menagerie describes it as "50 N per-pad grip force limit".
- **`crank_4310`**: `gripper_stroke: 0.071` (`official`). The shop says 95 mm of throw, a discrepancy I haven't resolved.
- **Joint speeds:** the i2RT URDFs carry placeholder `velocity="1"`. No i2RT max joint speed is published (`official`, by absence). LeRobot's `yam_follower` defaults to `max_joint_speed_deg_s: 17.0`, which is a LeRobot safety default, not a hardware limit.

### 1.3 Mass check (`derived-from-official`)

| Model | Arm links (base…J6 output) | + gripper | Source |
|---|---|---|---|
| i2RT `yam` v1 URDF | 4.292 kg | +0.695 (linear_4310) = 4.987 kg; shop says 5.02 kg | README |
| Legacy i2RT `yam_v0` URDF (`base_link`…`link_6`) | 4.4629 kg (`link_6` 0.60366 kg includes the gripper body) | — | `lineage_work/old_i2rt/yam_d4efb66.urdf` |
| Anvil OpenYAM v1/v2 URDF (`base_link`…`link_6`) | **5.0619 kg** | `hand` 0.7 + 2 × 0.036 fingers = **5.834 kg** total | Anvil SDK |
| Anvil docs | 4.6 kg | 5.3 kg | https://docs.anvil.bot/llms-full.txt |

The Anvil URDF arm is 0.46 kg heavier than the 4.6 kg doc claim, and the gripper delta (0.7 kg URDF vs 0.7 kg docs; 0.72 kg on the gripper page) agrees. `inferred`: the doc figure may exclude `base_link` (5.06 − 0.82 = 4.24 kg) or predate the current inertials. Neither reading reproduces 4.6, so I'm leaving it unresolved.

---

## 2. OpenYAM official model (Anvil SDK `anvil-robotics` 2.0.0b4)

How it was obtained: `uv venv /tmp/anvilvenv` (Python 3.12), then `pip install anvil-robotics==2.0.0b4` (aarch64 wheel). I called the documented API only. The dumps are in `/tmp/yam-research/lineage_work/anvil_sdk_dump/` (`openyam_v{1,2}_arm.json`, `OPENYAM_*_composed.urdf`, `OPENYAM_*_workcell.json`). License: proprietary; reading for reference is fine, redistribution is not (§0.1). `official`.

### 2.1 Arm description (`ArmDescription.shipped("openyam/v2")`)

| Joint | Motor | Model | CAN slave/master | Limits (deg) v2 | v1 | max_dps | rest_pose_deg |
|---|---|---|---|---|---|---|---|
| joint_1 | J1 | DM4340 | 1/17 | −150..180 | **−225..90** | 216 | 0 |
| joint_2 | J2 | DM4340 | 2/18 | 0..210 | same | 216 | 50 |
| joint_3 | J3 | DM4340 | 3/19 | 0..230 | same | 216 | 50 |
| joint_4 | J4 | DM4310 | 4/20 | −95..95 | same | 720 | −40 |
| joint_5 | J5 | DM4310 | 5/21 | −90..90 | same | 720 | 0 |
| joint_6 | J6 | DM4310 | 6/22 | −135..105 | same | 720 | 0 |
| gripper | J8 (alternate J7) | DM4310 | 8/24 | −163.75..0 (motor) | same | — | — |

- **Gripper** `anvil-gripper` v1:
  - opening 0.100 m; `fine_tip` fingers;
  - kp 0.1, kd 0.05; `grip_assist` max 1.5 Nm, 50 Nm/m;
  - inertial 0.7 kg, COM (0, 0.002, 0.03), I = (2.473e-4, 1e-6, 1e-6, 1.763e-5, 1e-6, 2.521e-4);
  - finger joint = −0.0174949 × motor angle (rad), so 0–0.05 m per finger.
- **Docs gripper spec** (https://docs.anvil.bot/llms-full.txt, "Customizable Gripper", `official`): 0.72 kg, operating range 0–110 mm, rated 150 N, max 350 N, linear direct.
- **Tuning** (all controllers): `tcp_max_mps` 1.5. Joint/trajectory/ee_pose kp [40, 65, 65, 25, 12, 12], kd [3, 4.5, 4.5, 0.7, 0.2, 0.2]. Leader-follower kp [120, 120, 120, 25, 12, 12].
- **Home sequence** (deg): [0,0,0,0,0,0] → [0,12,26,15,0,0] → [0,31.5,32.8,−1.3,0,0] with the gripper open, at 0.12 m/s.
- **Self-collision exclusions:** (base_link, link_1), (left_finger, right_finger). v1 also excludes (base_link, link_2).
- For comparison, the SDK's own `yam/v1` description: J3 0..180, J4 −97..90, J6 ±120, gravity scales 1.1/1.1/1.2 on J2–J4, linear gripper 0.553219 kg, opening 0.096 m.

### 2.2 Composed URDF (`OPENYAM_V2_SINGLE`; robot name `openyam_v2`)

| Joint | Parent → child | xyz (m) | rpy (rad) | axis | limit (rad) |
|---|---|---|---|---|---|
| joint_1 | base_link → link_1 | 0 0 **0.0664** (v1: 0.0631) | 0 0 1.5708 | 0 0 1 | −2.61799..3.14159 (v1 −3.92699..1.5708) |
| joint_2 | link_1 → link_2 | 0.000025 −0.02 0.0409 | 1.5708 0 1.5708 | 0 0 1 | 0..3.66519 |
| joint_3 | link_2 → link_3 | 0.264 0 0 | −3.14159 0 0 | 0 0 1 | 0..4.01426 |
| joint_4 | link_3 → link_4 | −0.245 −0.0600003 0 | 0 0 0 | 0 0 1 | −1.65806..1.65806 |
| joint_5 | link_4 → link_5 | −0.0739968 −0.0395003 0.0000244738 | −1.5708 1.5708 0 | 0 0 1 | ±1.5708 |
| joint_6 | link_5 → link_6 | 0 0.0353 0.0395 | −1.5708 0 0 | 0 0 1 | −2.35619..1.8326 |
| hand_joint (fixed) | link_6 → hand | 0 0 0.05 | 0 0 1.5708 | | |
| wrist_cam_joint (fixed) | hand → wrist_cam | 0.074 0.001 0.009 | −0.8255 0 1.5708 | | |
| finger_joint1 (prismatic) | hand → right_finger | 0 −0.006 0.015 | 0 0 0 | 0 −1 0 | 0..0.05 |
| finger_joint2 (prismatic, mimic j1) | hand → left_finger | 0 0.006 0.015 | | 0 1 0 | 0..0.05 |
| hand_tcp_joint (fixed) | hand → hand_tcp | 0 0 0.08 | | | |

The URDF effort/velocity values are placeholders (10 and 3/10).

Link masses (kg): base_link 0.822546, link_1 0.12415, link_2 1.24434, link_3 1.22947334, link_4 0.673213752, link_5 0.39491887, link_6 0.573229843, hand 0.7, each finger 0.0360255.

v1 and v2 share identical inertials. v2 changes only `joint_1` z and limits and switches visuals to `.obj` (anodized/matte/steel materials).

**Fingertip** (`derived-from-official`; bounding box of `fine_tip` finger meshes read via `anvil.recorder.mesh`, fingers closed): max z = **0.1027 m in the `hand` frame**, i.e. 0.1527 m beyond the `link_6` (J6) origin and 22.7 mm beyond `hand_tcp`. The hand mesh spans z −0.071..0.020 in the `hand` frame.

### 2.3 Lineage proof vs legacy i2RT URDF (`derived-from-official`)

Legacy file: https://github.com/i2rt-robotics/i2rt/blob/d4efb66d81bd8bde42909880b16591d4af82e8c0/robot_models/yam/yam.urdf. Robot `yam_v0`, "Generated using onshape-to-robot", Onshape document `d3fe09210e54391ea739d547`. The path existed from 2025-05-18 (commit `73e1b04`), moved under `i2rt/` in `1671702` (2025-08-25) and was deleted in `f68b07f` (2026-03-03). It was replaced by `i2rt/robot_models/arm/yam/v1/` in `b9d8704` (2026-08-06).

| Item | Legacy i2RT yam_v0 | Anvil OpenYAM v1 | Anvil OpenYAM v2 |
|---|---|---|---|
| joint1 origin z | 0.0631 | 0.0631 | 0.0664 |
| joint2…joint6 origins/rpy | (table above) | identical | identical |
| base_link / link_1 / link_2 mass | 0.822546 / 0.12415 / 1.24434 | identical | identical |
| link_3 / link_4 / link_5 / link_6 mass | 0.853698 / 0.463511 / 0.350962 / 0.60366 | 1.22947 / 0.67321 / 0.39492 / 0.57323 | same as v1 |
| Limits J1..J6 (deg) | −150..175, 0..180, 0..210, ±90, ±90, ±180 | −225..90, 0..210, 0..230, ±95, ±90, −135..105 | −150..180, … |

Anvil's own docs say "The OpenYAM is entirely designed in-house by Anvil Robotics" (https://docs.anvil.bot/llms-full.txt, `official`). The kinematic identity with i2RT `yam_v0` is a file-level fact. Whether Anvil re-derived or copied the URDF is `inferred`; I have no source for it.

### 2.4 Bimanual workcell (`WorkcellConfig.OPENYAM_V2_BIMANUAL`, stand `lift_bracket`; `official`)

- **Mounts** (lift top-plate frame, x forward, z up):
  - `left_`: (0.07974, 0.3055, 0.04001), yaw 0.
  - `right_`: (0.07974, −0.3045, 0.04001), yaw 0.
  - **Spacing 0.610 m**; the bases are 40 mm above the plate.
- **`pole_cam`** (fixed to world): xyz (0.1441, 0, 0.7248), rpy (−2.61799, 0, −1.5708).
  - Assuming +Z is the optical axis, it looks along (0.5, 0, −0.866): **60° below horizontal**, facing +x.
  - Its axis meets the arm-base plane at x = 0.5395, which is 0.460 m in front of the bases (`derived-from-official`).
- **Wrist cameras:** in the `hand` frame, (0.074, 0.001, 0.009), roll −0.8255 rad, yaw 90°. The optical axis (+Z) is tilted **47.3°** off the hand +Z axis, toward the fingers (`derived-from-official`).
- **Bracket** (`anvil/sim/scenes/lift_bracket.xml` collision boxes; `official`):
  - "the 800 mm rail a pair of yams stands on" — box half-size (0.03, 0.4, 0.015) at (0.08, 0, 0.015);
  - pole 30 × 30 mm from z 0.03 to 0.765 (box half (0.015, 0.015, 0.3675) at (0.065, 0, 0.3975));
  - camera mount box at (0.088, 0, 0.7375); ball head at (0.1215, 0, 0.7185).
- **Lift** (`parts/lift.xml`): top plate 692 mm above the ground at mid-stroke (0.3 m stroke).
- **Leader-follower presets:** leaders at x = −0.6 m, followers at y = 0.3055 / −0.3045, no stand.
- **Layout names** (`RobotConfig.layout()`):
  - `actuator_names` = `left joint_1 … left joint_6, left gripper, right joint_1 … right joint_6, right gripper`;
  - `actuator_joints` = `left_joint_1 … left_joint_6, left_finger_joint1, right_joint_1 …, right_finger_joint1`;
  - tcp links `left_hand_tcp` / `right_hand_tcp`.
- **Single-arm presets:** camera link `wrist_cam`, no prefixes.
- **Recorder/LeRobot export** (`anvil/recorder.py` docstrings): one frame per anchor-camera frame; `observation.state` = measured actuator positions; `action` = commanded; video key `observation.images.<camera>`; default codec AV1. The preset `cameras` list is empty because users name their own cameras. Docstring examples use `"head"` and `"wrist_l"`.
- **Bracket orientation:** "If your OpenYAM was ordered after October 5, 2026, align that arrow so it points to the right of your workspace; older… forward" (docs, `official`). This probably explains the v1 J1 range (−225..90) vs v2 (−150..180), but that link is `inferred`.

---

## 3. Reach computation (`derived-from-official`)

Script: `/tmp/yam-research/lineage_work/reach.py`. Results: `reach_results.json`.

Method: URDF forward kinematics in numpy, with joint limits enforced and multi-start L-BFGS-B. "Radial" means the horizontal distance from the joint-1 axis.

Two metrics in `reach_results.json` are unreliable and not used here:
- `dist_from_shoulder` measures from the home-pose J2 point, which J1 rotation moves, so it is inflated.
- `radial_at_shoulder_z` sometimes failed to converge; for example it gives 0.6223 for OpenYAM v2 `link_6`, but the straight pose at shoulder height reaches 0.6455.

| Point | i2RT `yam` v1 | i2RT `yam_ultra` v1 | Anvil OpenYAM v2 | Anvil OpenYAM v1 |
|---|---|---|---|---|
| J5 axis at full stretch (q = 0,180,166.2,13.8,0,0°) | 0.6102 | — | **0.6102** | 0.6102 |
| J6 output / `link_6` origin, max radial | 0.6458 | 0.6486 | 0.6455 | 0.6455 |
| Flange (`hand` = link_6 + 50 mm), max radial | — | — | 0.6955 | 0.6955 |
| TCP (i2RT `grasp_site` +144.65 mm; Anvil `hand_tcp`), max radial | 0.7905 | 0.7932 | 0.7755 | 0.7755 |
| Fingertip (i2RT +146.8 mm; Anvil `hand` +102.7 mm) | 0.7926 | 0.7954 | ≈0.7982 | ≈0.7982 |
| J2 axis (shoulder) → J6 output, straight config | 0.6268 | — | 0.6255 | 0.6255 |
| J2 axis (shoulder) → flange `hand`, straight config | — | — | 0.6755 | 0.6755 |
| Shoulder (J2 axis) height above base | 0.1135 | 0.1188 | 0.1073 | 0.1040 |
| big_yam flange max radial | 0.8982 | | | |

- **610 mm:** matches the J1 axis → J5 axis at full extension in every YAM-geometry model (0.6102 m). `inferred` as Anvil's definition.
- **680 mm:** no frame matches within 5 mm. Candidates are J2 → `hand` = 0.6755 m, or 610 + 70 mm. Unresolved; flag it to Anvil.
- **i2RT's "750 mm max workspace range"** for YAM/Pro/Ultra lies between our flange (0.646) and TCP (0.79) radials; its definition is unknown (`inferred`).
- The in-plane geometry of i2RT yam v1 and OpenYAM is identical (upper arm 0.264; forearm 0.245 & 0.060; wrist 0.074 & 0.0395/0.0403). That is why the radial reach agrees to 0.3 mm.

---

## 4. MuJoCo Menagerie `i2rt_yam` (`official`)

Source: https://github.com/google-deepmind/mujoco_menagerie/tree/370c43965323c0944b433b202aac5058b5f907a9/i2rt_yam (local copy `/tmp/yam-research/mujoco_menagerie/i2rt_yam`).

- **License:** MIT, "Copyright (c) 2025 i2rt robotics".
- **Changelog:** initial release 2025-05-19; `yam_linear_4310.xml` added 2026-10-02; spotlight removed 2026-10-30.
- **`yam.xml`** (model `yam_v0`):
  - Derived from legacy `yam.urdf` at commit `d4efb66`, so it is kinematically identical to OpenYAM v1 (link_1 at z 0.0631, etc.).
  - Gripper `linear_3507`.
  - Ranges: J1 −2.61799..3.05433, J2 0..3.66519, J3 0..3.66519, J4 ±1.5708, J5 ±1.5708, J6 ±2.0944.
  - Armature 0.032 (DM4340) / 0.0018 (DM4310), from "reflected inertia values provided by the manufacturer".
  - Position actuators: kp 40/kv 2.5, force ±28 (4340); kp 10/kv 1, force ±10 (4310). Frictionloss 0.1 is "not identified".
  - Home keyframe qpos (0, 1.047, 1.047, 0, 0, 0, 0, 0).
- **`yam_linear_4310.xml`:**
  - Same body frames.
  - Joint ranges set to the SDK's YAM Pro config: J3 0..π, J4 −1.69297..1.5708.
  - `linear_4310` gripper: 0–47.5 mm per finger, plus 5 mm squeeze; 50 N per-pad limit.
  - D405 wrist camera at `link_6` pos (0, 0.070435, 0.077006), quat (0, 0, 0.21644, −0.976296); focal 1.93 mm, sensor 3.896 × 2.140 mm, 1280×720. That gives fx ≈ 634 px, fy ≈ 649 px, vfov ≈ 58°, hfov ≈ 90.5° (`derived-from-official`).
- **Differences vs current i2RT `arm/yam/v1`** (`derived-from-official`):
  - Different frame conventions: Menagerie uses `link_N` with all axes on z; i2RT uses `linkN` with mixed axes.
  - Base height 0.0631 + 0.0409 vs 0.068 + 0.0455.
  - Inertials differ: link2 1.244 vs 1.469 kg; link3 0.854 vs 0.983 kg.
  - Menagerie has armature/actuators/keyframe; i2RT's arm-only MJCF has a placeholder gripper mount.
  - Joint ranges differ (Menagerie `yam.xml` J3 0..210°, J4 ±90°).

## 5. Hugging Face (searched 2026-11-11 via `/api/datasets?search=` and `/api/models?search=`, plus `?author=`)

- **Org `anvil-robotics`:**
  - Datasets: only `anvil-robotics/openarm-pick-and-place-ikea-red-block` (2026-06-12, Apache-2.0). `robot_type: anvil_openarm`, fps 50, 250 episodes. Cameras `observation.images.waist`, `wrist_r`, `chest` (480×640 h264). State/action names `right_finger_joint1, right_joint1…right_joint7`. `official`.
  - Models: act/diffusion/pi05 trained on that dataset.
  - **No OpenYAM dataset from Anvil.**
- **Other Anvil-associated accounts:**
  - `anvilbot-patrickhhh`: SO101 and workcell tests, plus models `quest-teleop-act-test` and `test-quest-policy`.
  - `philiplai/anvil-openarm-0602-testing`: `anvil_openarm`, 15 fps. Cameras `waist`, `wrist_r`, `chest`, `wrist_l`. Includes `observation.velocity` and `observation.effort`.
  - `ewinchell07/anvil-yam-pi05-*`: pi05 checkpoints, 2026-10-10/11, no license, no dataset linked.
  - `inferred` that these are Anvil staff/customers.
- **OpenYAM third-party datasets (`official` for their metadata):**
  - `kiteml/dual-openyam-close-box` (2026-09-28, Apache-2.0) and `huccal/dual-openyam-close-box` (2026-09-27, tag `dimos`).
  - `robot_type: dual_openyam`, codebase v3.0, fps 30. kiteml has 122 episodes / 97,440 frames.
  - State/action: `left_joint1…left_joint6, right_joint1…right_joint6, left_arm/gripper, right_arm/gripper` (14).
  - Cameras `observation.images.left_wrist`, `right_wrist`, `top`, each 480×640×3, AV1, 30 fps. Extra feature `complementary_info.is_filled`.
  - kiteml also published models `dual-openyam-close-box-{act,diffusion,xvla,vla_jepa,pi0,pi0_fast,pi05}`.
- **i2RT/YAM:**
  - `lerobot/abc_130k_v3_train` (Apache-2.0): `robot_type: yam_bimanual`, fps 30, 129,225 episodes. State `left_arm_joint_1…6, left_gripper, right_arm_joint_1…6, right_gripper`; action `left_arm_action_1…`, `left_gripper_action`. Cameras `top`, `left_wrist`, `right_wrist` at 224×224 AV1.
  - `XDOF/ABC-130k` is gated (401) — Apache-2.0, arXiv 2606.27375.
  - No i2RT org datasets on Hugging Face.

## 6. PyPI and LeRobot

- **PyPI** (https://pypi.org/pypi/<name>/json):
  - `anvil-robotics`: found; versions 0.0.1 (2026-10-08), 2.0.0b2/b3/b4 (2026-11-11); Python ≥ 3.12; extra `sim` pins `mujoco==3.13.0`. README mentions `anvil-web`. `official`.
  - Not on PyPI (404): `i2rt`, `i2rt-robotics`, `openyam`, `openyam-sdk`, `anvil-loader`, `anvil-embodied-ai`. Unrelated: `anvil` (cloud task runner), `yam` (seismology).
- **LeRobot** (huggingface/lerobot @ `e581c1d`, 2026-11-11, Apache-2.0; `official`):
  - `src/lerobot/robots/yam_follower` and `bi_yam_follower`. **No `openyam` robot.**
  - Motors `joint_1…joint_6, gripper`, features `<motor>.pos`, bimanual prefixes `left_` / `right_`. Top-level cameras are unprefixed; per-arm cameras get the arm prefix.
  - `JOINT_LIMITS_RAD` "from I2RT's yam/v1/yam.xml": (−2.61799, 3.14159), (0, 3.66519), (0, 3.14159), (−1.69297, 1.5708), (±1.5708), (±2.0944).
  - kp [80, 80, 80, 10, 10, 10], kd [5, 5, 5, 1.5, 1.5, 1.5]; gripper kp 20 / kd 0.5 / 50 N; CAN feedback id = motor id + 0x10.
  - Docs: MolmoAct2 BimanualYAM uses cameras `top`, `left`, `right` at 640×480, 30 fps.
- **anvil-embodied-ai** (local clone): `mcap-convert --robot-type anvil_openarm | anvil_yam` (`docs/data-conversion.md`). `official`.

## 7. i2RT station geometry (`official` unless marked)

- **i2rt `station/yam_station_{linear,crank}_4310_d405` README:**
  - `left_base` → `right_base` = (0, −0.61, 0).
  - Top D405 at (−0.166, −0.305, 0.954) from `left_base`, 60° below horizontal; its axis meets the base plane 0.384 m in front of the arms.
  - Wrist D405 (linear): (0, −0.07, 0.077), quat (−0.976, 0.216, 0, 0) = 25° cant.
  - Wrist D405 (crank): (0.0017, −0.08, 0.066) = 50° cant.
- **`yambox_linear_4310_d405_decxin`:** same 0.61 m spacing; DECXIN top camera at (0.027, −0.305, 0.627), 46° down.
- **`yam-abc-reproduce` @ `7d9f9d1`** (https://github.com/i2rt-robotics/yam-abc-reproduce, Apache-2.0; sim asset `third_party/policy/abc/assets/put_bottles/put_bottle.xml`, embedding the MIT i2rt_yam model):
  - Arm bases at (0.2525, ±0.31, 0.76): **0.62 m spacing, base 0.76 m above the floor**; table plane z 0.75.
  - Top camera on a gate bar: body z 0.75 + 0.915, camera at (0.086, 0, 1.704), pitched 60° down, axis hits the table at x 0.637 (`derived-from-official`), fovy 58.
  - Wrist cameras `left` / `right` on `link_6` at (−0.0107, ±0.095, 0.062), quat (0.906, 0.423, 0, 0) = 50° tilt, fovy 58.
  - `configs/cameras.yaml`: RealSense `top`, `left`, `right` at 640×480, 30 fps, depth off. `control_hz: 30`.
  - No explicit intrinsics: sim uses fovy 58°, and the D405 intrinsics are those in §4.
- **Anvil camera module** (docs, `official`): Sony IMX678; 720p60 recommended; lenses fisheye (186° dFOV, 149° hFOV, 88° vFOV), pseudo-fisheye (151/133/78°), standard (92/82/57°); 0.15 kg.

## 8. Photos, video and press

- **Explicit bracket dimensions:** only in the Anvil SDK sim scene (800 mm rail; pole to ≈0.765 m; §2.4, `official`). The docs bracket page gives no numbers.
- **anvil.bot home page:** "Bi-Manual OpenYAM Teleop", "OpenYAM with Quest Teleop"; no dimensions.
- **Shop:**
  - OpenYAM (Black/White): the packing list includes a 24 V PDU.
  - Quest Teleop Kit: dual kits include the "bi-manual mounting bracket".
  - "Devbox 2.0 ships Nov 30th" (https://shop.anvil.bot/products/openyam.json, https://shop.anvil.bot/products/openyam-quest-teleop-kit.json).
- **YouTube search titles** (no numbers): "Anvil Robotics: OpenYAM Threads and Tightens a Zip Tie", "OpenYAM Tidies Plush Toys Into a Basket", "Anvil Robotics: OpenYAM Tosses and Catches a Plush Toy", "OpenYAM Pulls LEGO Bricks Apart, Piece by Piece", "Building the Foundry for Physical AI | Mike Xia, Anvil Robotics".
- **Not attempted:** LinkedIn/X (login walls). No `measured-from-photo` claims were made here; product photos already downloaded by another worker are in `/tmp/yam-research/work/shop/`.

## 9. Open questions

1. What exactly does Anvil's 680 mm "with gripper" reach measure to?
2. Where does the 4.6 kg arm mass come from, given the URDF's 5.06 kg for base…link_6?
3. Are the URDF inertials for `link_3`…`link_6` CAD-derived or estimated? There's no source.
4. Can the Anvil URDF/meshes be redistributed? The license says no, so ask Anvil, or build from Menagerie (MIT) plus the published parameters.
5. The Anvil gripper-hw STEP (`/tmp/yamsrc/anvil-robotics_anvil-gripper-hw`) should be cross-checked against the SDK fingertip extent (0.1027 m in the hand frame) and the 0.7 kg hand mass.
