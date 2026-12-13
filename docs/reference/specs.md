# Specs dossier

The specs dossier under [`specs/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/specs) is where every
number in the twin comes from. This page covers what it contains, the record format, the sources, the lineage of the
arm model, the twin v1 to v2 change, what is still uncertain, and how to change a number safely.

## What it is and who reads it

[`specs/openyam.yaml`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/openyam.yaml) is the
machine-readable source of truth. The other files explain it.

| File | What |
|---|---|
| [`openyam.yaml`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/openyam.yaml) | Every number, each with its unit, source and confidence. Sections: `kit`, `names`, `arm`, `joints`, `gripper`, `camera_module`, `drives`, `poses`, `bracket`, `lift_base`, `devbox`, `sources` |
| [`reference/anvil_sdk_openyam_v2.yaml`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/reference/anvil_sdk_openyam_v2.yaml) | Anvil's own OpenYAM v2 URDF numbers (link inertials, joint origins), the bimanual mounts, the lift-bracket scene boxes and the SDK arm description, read from Anvil's SDK 2.0.0b4. Numbers only |
| [`README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/README.md) | Human summary of the kit and the open questions |
| [`SOURCES.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/SOURCES.md) | Every source: URL or commit, retrieval date, what was taken |
| [`lineage.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/lineage.md) | OpenYAM vs the i2RT YAM family vs MuJoCo Menagerie: what is identical, reach and mass checks |
| [`motors.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/motors.md) | Damiao DM-J4340P / DM-J4310 data, sim drive parameters, gripper force model |
| [`kit.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/kit.md) | Bracket, lift base, Devbox, camera, Quest and gripper dimensions from photos and CAD |
| [`research/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/specs/research) | Machine-readable versions of the research notes (`kit.yaml`, `lineage.yaml`, `motors.yaml`, `intrinsics.json`) |

Code that reads `specs/openyam.yaml` directly:

| Consumer | What it takes |
|---|---|
| [`assets/openyam/tools/build_openyam.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/build_openyam.py) | Non-geometry numbers for the meshes, URDF and MJCF (with `reference/anvil_sdk_openyam_v2.yaml` for frames and inertials) |
| [`assets/openyam/tools/usd_post.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/usd_post.py) | Drive gains per `control` variant, armature, joint friction, pad friction, the `anvil_home_b` pose, the wrist and top camera lens |
| [`openyam_bench/specs.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/specs.py) | Homing path (`zero`, `anvil_home_a`, `anvil_home_b`), `anvil_teleop` gains, gripper pinion radius, feed-forward torque and error threshold. Frames (arm bases, TCP, cameras) come from the generated URDFs |
| [`scenes/bench/tools/build_bench.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/scenes/bench/tools/build_bench.py) | Lift base top-plate range (`lift_base.top_height_min_m` / `top_height_max_m`) |
| [`orb/tools/urdf2orb.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/tools/urdf2orb.py), [`orb/tools/bracket_variants.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/orb/tools/bracket_variants.py) | Gain sets for OrbLang, the `frame_with_handles` bracket |

The kit USDs are an exception: [`assets/kit/tools/build_kit.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/tools/build_kit.py)
does not read `openyam.yaml`. It carries its own `PARAMS` dict with a source and confidence per value (see
[Models and assets](models.md#kit-usds)), so kit numbers live in both places.

### The Python snapshot: `yam specs`

The `openyam_bench` package never types these numbers in. `openyam_bench/specs.py` derives them from the repo
checkout: `specs/openyam.yaml`, `assets/openyam/urdf/openyam_bimanual.urdf` (arm bases and the top camera in the
bench frame) and `assets/openyam/urdf/openyam.urdf` (TCP and wrist camera in `hand`). Installs without the repo (a
wheel on the Devbox, a laptop client) use a bundled snapshot,
[`openyam_bench/models/openyam_bench.json`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/models/openyam_bench.json)
plus `openyam_arm_kinematic.urdf`.

```bash
yam specs             # print what the SDK uses and where it came from
yam specs --check     # exit 1 if the bundled snapshot is stale
yam specs --sync      # rewrite the snapshot from the repo
```

`OPENYAM_SPECS=bundled` forces the snapshot; `OPENYAM_REPO=<checkout>` points at another checkout.
[`tests/test_specs.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/tests/test_specs.py) fails when
the snapshot drifts from the repo.

## Record format

Every leaf in `openyam.yaml` is a record `{value, unit, source, confidence[, note]}`. `source` is one id or a list of
ids that resolve in the `sources:` block at the bottom of the file and in `SOURCES.md`. A real example (the left arm
mount on the bracket):

```yaml
bracket:
  left_arm_base: {value: {xyz: [0.07974, 0.3055, 0.04001], rpy: [0, 0, 0]}, unit: "m, rad", source: S_ANVIL_SDK,
                  confidence: official, note: "follower_l_link0 (= SDK left_base_link) in the bracket frame; base plate (10 mm) on the rail top"}
```

Joint records carry the dynamics the model uses (`damping`, `friction`, `armature`) next to vendor data that the
model does not use (`ref_lower_deg`, `ref_upper_deg`, `ref_effort`, `ref_velocity`), each marked
"reference only, NOT in the model". The `drives` and `poses` sections hold gain sets and joint vectors with a source
and confidence on each set.

## Confidence levels

| Confidence | Meaning | Records (2026-11-12) |
|---|---|---|
| `official` | Published by Anvil, Meta, Sony or Damiao, or read from Anvil's SDK | 108 |
| `derived-from-official` | Computed by us from official numbers or files | 13 |
| `derived-from-official-CAD` | Measured by us in Anvil's published CAD (gripper and camera STEP files) | 8 |
| `measured-from-photo` | Scaled from shop or docs photos | 6 |
| `inferred` | Our reasoning or a typical value; check before relying on it | 32 |
| | **Total records** | **167** |

The counts come from this one-off script (records = any mapping with both `source` and `confidence`, outside the
`sources:` block):

```bash
python3 -c "
import yaml, collections
d = yaml.safe_load(open('specs/openyam.yaml')); c = collections.Counter()
def walk(x):
    if isinstance(x, dict):
        if 'confidence' in x and 'source' in x: c[x['confidence']] += 1
        for v in x.values(): walk(v)
    elif isinstance(x, list):
        for v in x: walk(v)
walk({k: v for k, v in d.items() if k != 'sources'}); print(c, sum(c.values()))"
```

## Sources

The `sources:` block has 24 ids. Unless noted, everything was retrieved on 2026-11-11. Full URLs and commits are in
[`SOURCES.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/SOURCES.md).

| Id | Source | What we took |
|---|---|---|
| `S_ANVIL_SDK` | PyPI `anvil-robotics` 2.0.0b4, public API only | OpenYAM v2 joint origins, axes, link/hand/finger inertials; hand, TCP, finger and wrist-camera frames; finger m/rad; bimanual mounts; pole-camera pose; lift-bracket and lift-base boxes; SDK names |
| `S_DOCS_OPENYAM` | docs.anvil.bot, OpenYAM product page | Reach, mass, payload, control modes and rates |
| `S_DOCS_OPENARM` | docs.anvil.bot, OpenARM weights table | Gripper mass with and without camera mount; lift base mass and payload |
| `S_DOCS_CUSTGRIP`, `S_DOCS_GRIPPER` | docs.anvil.bot, gripper product page and technical reference | 0.72 kg, 0–110 mm stroke, 150/350 N, motor angle 0…−2.858 rad, feed-forward |
| `S_DOCS_CAM` | docs.anvil.bot, 60 FPS camera module | IMX678, modes, the three lenses, 0.15 kg |
| `S_DOCS_DEVBOX` | docs.anvil.bot, Devbox and Devbox 2.0 | Devbox model, mass, screen |
| `S_DOCS_TECHREF` | docs.anvil.bot, technical reference | ROS 2 joint names, topics, TCP frame |
| `S_DOCS_SETUP` | docs.anvil.bot, OpenYAM setup guide | v2 bracket arrow (orders after 2026-10-05) |
| `S_SHOPJSON`, `S_SHOP_GRIPPER`, `S_SPARES`, `S_PHOTOS` | shop.anvil.bot products and photos | SKUs, counts, packing lists, spare contents, default fingers |
| `S_LOADER` | anvil-loader @ `6851ec7`, `config/openyam_quest_teleop.yaml` | Teleop and homing kp/kd, gripper feed-forward 0.8 N·m, error threshold, home poses |
| `S_OPENARM_CFG` | anvil-robotics/openarm @ `859bf28` | Motor types, CAN ids, zero-calibration ranges |
| `S_EAI_CFG`, `S_EAI_OPENARM_URDF` | anvil-embodied-ai | Arm prefixes, camera topics, `finger_joint2` mimic and link naming pattern |
| `S_GRIPPER_HW` | anvil-gripper-hw @ `3dfd4c3` (CERN-OHL-S-2.0) | Gripper, finger and camera-mount STEP geometry |
| `S_MENAGERIE` | mujoco_menagerie @ `370c439` `i2rt_yam` (MIT) | Arm link visual meshes |
| `S_I2RT`, `S_I2RT_STATION` | i2rt @ `c8c29ce` (MIT) | Lineage reference, twin v1 geometry, station camera conventions |
| `S_MOTORS` | `specs/motors.md` (Damiao manuals, Seeed wiki, i2RT, Menagerie, OpenArm) | Torque, speed, armature, friction estimates |
| `S_KITDIMS` | `specs/kit.md` (photo measurements) | `frame_with_handles` bracket, lift base photo heights, Devbox body |
| `S_ZIP` | The kit as ordered from Anvil Robotics (SKUs) | What the kit contains |

### Anvil SDK licensing

The `anvil-robotics` package is proprietary (`LicenseRef-Proprietary`: no copying beyond installation, no
redistribution, no reverse engineering). Exowatt owns the hardware the twin models. The team called only the SDK's
documented public API (`ArmDescription.shipped("openyam/v2")`, `WorkcellConfig.OPENYAM_V2_{SINGLE,BIMANUAL}.composed_urdf`,
the `anvil/sim/scenes` collision-box numbers) and recorded the numbers as facts in
`reference/anvil_sdk_openyam_v2.yaml`.

- No file from the package is in the repo: no Anvil URDF, mesh, MJCF or code.
- The twin's meshes come from MIT (Menagerie) or CERN-OHL-S-2.0 (Anvil gripper STEP) sources.

## Lineage: i2RT yam_v0 to OpenYAM

Details and every table are in [`lineage.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/lineage.md).
The short version:

- Anvil's OpenYAM URDF reproduces i2RT's legacy `yam_v0` URDF (Onshape document `d3fe09210e54391ea739d547`, i2rt
  commit `d4efb66`) joint origins to every printed digit. `base_link`, `link_1` and `link_2` masses and CoMs are
  identical; `link_3`…`link_6` are heavier in OpenYAM. This is a file-level fact; whether Anvil re-derived or copied
  it is not known.
- MuJoCo Menagerie `i2rt_yam` (MIT) was built from the same `yam_v0`, so its body frames equal Anvil's link frames.
  The build checks this per joint in `assets/openyam/build/manifest.json` (`frame_check_menagerie_vs_anvil`): the only
  position difference is 3.3 mm at `joint1`.
- OpenYAM v2 (orders after 2026-10-05) raises `joint_1` from 0.0631 to 0.0664 m and changes the J1 range to
  −150…180°. Our kit was ordered 2026-10-24, so it is v2. That is inferred from the order date, not confirmed.
- Reach: Anvil's "610 mm" matches the J1 axis to J5 axis distance at full stretch (0.6102 m). The "680 mm with
  gripper" matches no frame; the TCP reaches 0.7755 m.
- Mass: Anvil's docs say 4.6 kg (5.3 kg with gripper). Anvil's URDF sums to 5.062 kg for `base_link`…`link_6`. The
  twin uses the URDF inertials plus the 0.7 kg hand, two 0.036 kg fingers and the 0.15 kg wrist camera: 5.98 kg per
  arm. The gap is unresolved.

## Twin v1 to v2

The arm model changed once, on 2026-11-11, in a breaking way.

- **Twin v1** (`708a610`): i2RT YAM v1 geometry
  and inertials, scaled to Anvil's 4.6 kg, with a provisional bracket. `CONTRACT.md` stated the provisional numbers
  as "arm bases at y = ±0.30 m on the bracket, TCP offset 0.13 m"; the v1 files themselves used bases at
  (−0.11, ±0.305, 0.04) and a TCP 0.135 m from the flange.
- **Twin v2** (`b67b39f`, refined in
  `2ddb69c`): Anvil SDK 2.0.0b4 numbers.

| Item | Twin v1 (708a610) | Twin v2 (b67b39f, 2ddb69c) |
|---|---|---|
| Kinematics | i2RT YAM v1 URDF (`c8c29ce`); J1 origin z 0.068; confidence inferred | Anvil OpenYAM v2 joint origins and axes; J1 origin z 0.0664; official |
| Link meshes | i2RT YAM v1 | MuJoCo Menagerie `i2rt_yam` @ `370c439` |
| Link inertials | i2RT masses and inertias scaled by 4.6 / 4.292 = 1.0718 | Anvil URDF inertials (arm 5.062 kg) |
| `link0` origin | i2RT convention | Top face of the 10 mm base plate (Anvil convention) |
| Bracket | Rectangular frame 0.80 × 0.30 m, all dimensions marked PROVISIONAL | Anvil lift middle bracket: 800 mm 60×30 rail, 30×30 pole to 0.765 m (`middle_bracket`); `frame_with_handles` added as a variant in 2ddb69c |
| Arm bases | (−0.11, ±0.305, 0.04), from i2RT station spacing | (0.07974, +0.3055 / −0.3045, 0.04001), 0.610 m apart |
| Top camera | 60° down, pose not measured | Pole camera at (0.1441, 0, 0.7248) in the bracket frame, 60° down toward +X |
| Hand and TCP | `hand` at the J6 flange; `hand_tcp` 0.135 m along +Z | `hand` = `link6` + (0, 0, 0.05), rpy (0, 0, π/2); `hand_tcp` = `hand` + 0.08 |
| Wrist camera | From the gripper CAD (45°) | Anvil `wrist_cam` frame: hand (0.074, 0.001, 0.009), 47.3° toward the fingers |
| Default pose | All joints zero | `pose` variantSet, default `anvil_home_b` `[0, 0.55, 0.573, 0.2, 0, 0]` rad, gripper 0.044 m |
| Gripper transmission | 0.01924 m/rad (110 mm over 2.858 rad) | 0.0174949 m/rad (SDK) |
| Gripper drive | 3000 N/m, 60 N·s/m | `anvil_teleop`: Anvil kp 0.1 / kd 0.04 through the pinion = 326.7 N/m, 130.7 N·s/m, plus a 45.7 N closing feed-forward from the controller. `sim_hold` keeps 3000 / 60 |
| Finger mass | 0.05 kg (inferred) | 0.036 kg (SDK). 2ddb69c drops the SDK's non-physical off-diagonal finger inertia terms |
| Joint friction | damping 0.10 / 0.02, Coulomb 0.20 / 0.05 (J1–3 / J4–6) | damping 0.30 / 0.03, Coulomb 0.30 / 0.06, authored as `PhysxJointAxisAPI` |

The `control` variant default also changed between the two, in
`a4dcc26`: v1's `anvil_teleop` turned gravity off on
the arm links; since a4dcc26 gravity is on and the controller adds the gravity feed-forward, and the old behaviour is
the opt-in `anvil_teleop_nograv`.

What downstream code had to change:

| Commit | Area | Change |
|---|---|---|
| `828f384` | `openyam_bench` | New `openyam_bench/specs.py`: bases, TCP, top and wrist camera frames derived from the v2 URDFs, homing path, gains and gripper constants from `openyam.yaml`; bundled snapshot; `yam specs --sync` and `--check`; Anvil gripper law (326.7 N/m, 130.7 N·s/m, 0.8 N·m → 45.7 N feed-forward) |
| `bc7b9b1` | `openyam_bench` | Snapshot synced to 2ddb69c (finger inertia fix; frames unchanged) |
| `a202024` | `scenes/` | Bench follows v2: arm bases at x 0.08, pose `anvil_home_b`, lift at max 0.842 m, Anvil SDK lift placeholder |
| `06bd795` | `orb/` | OrbLang regenerated from v2: Anvil frames and inertials, Menagerie meshes, middle bracket and pole camera, ready pose, Anvil gripper gains, official lift base dimensions |

## What is still uncertain

In order of simulation impact, from `specs/README.md` (as of 2026-11-12, before the kit has been unpacked):

1. Which bracket ships (Anvil's lift middle bracket in the SDK, or the rectangular 4080 frame with handles in the
   shop photos), the arm spacing and the pole-camera pose. Measure on delivery.
2. Arm mass (4.6 kg in the docs vs 5.06 kg in the URDF) and whether the `link_3`…`link_6` inertials are CAD-derived.
3. Motor hardware revision (4340P V1.0 vs V1.1, 4310 V1.1 vs V1.2). This changes the peak torque, which the model
   does not enforce anyway. Friction and backlash were never measured; the model's values are `inferred`.
4. The lens fitted to each camera and its calibration. The twin uses the standard lens (82° hFOV).
5. Lift base height range (Anvil CAD stroke vs photos), the Devbox depth and mass.

Also open: the twin's arm is v2 by inference from the order date; the 680 mm reach figure; `finger_joint2` as a mimic
joint is inferred from Anvil's OpenARM URDF.

## How to change a number

1. Edit the record in `specs/openyam.yaml`: new `value`, a `source` id (add it to the `sources:` block and
   `SOURCES.md` if it is new), the honest `confidence`, and a `note` if the reasoning is not obvious. Kit USD numbers
   (lift base, Devbox, camera module, Quest) live in `PARAMS` at the top of `assets/kit/tools/build_kit.py` instead.
2. Rebuild the assets (exact commands on [Models and assets](models.md#regenerate)): `build_openyam.py` for meshes,
   URDF and MJCF, then `isaac_import.py` and `usd_post.py` on an Isaac box for the USDs. `usd_post.py` asserts that
   the pose variant's `hand_tcp` matches the URDF forward kinematics. For kit numbers run `build_kit.py`.
3. Regenerate what depends on the assets: `python scenes/bench/tools/build_bench.py` for the composed stage and
   `orb/tools/regen.sh` for OrbLang.
4. Sync the Python snapshot and run the tests:

    ```bash
    yam specs --sync
    pytest tests/test_specs.py
    ```

5. Revalidate: `validate_isaac.py` on Isaac Sim 6.2 and 6.1, `check_kit.py` for kit changes, `check_stage.py` for the
   stage. Commit the new validation reports with the change.

A vendor range or motor rating is reference data. Record it as a `ref_*` field and never turn it into a limit in the
model (see [Conventions and NO LIMITS](conventions.md)).

## Source files

- [`specs/openyam.yaml`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/openyam.yaml)
- [`specs/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/README.md)
- [`specs/SOURCES.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/SOURCES.md)
- [`specs/lineage.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/lineage.md)
- [`specs/reference/anvil_sdk_openyam_v2.yaml`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/reference/anvil_sdk_openyam_v2.yaml)
- [`openyam_bench/specs.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/specs.py)
- [`assets/openyam/build/manifest.json`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/build/manifest.json)
- [`CONTRACT.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/CONTRACT.md)
- Commits 708a610, a4dcc26, b67b39f, 2ddb69c, 828f384, bc7b9b1, a202024, 06bd795
