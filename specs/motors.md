# OpenYAM actuator data for physics simulation (DM-J4340P / DM-J4310 / gripper)

> Research notes (yam-model, 2026-11-11). Paths under /tmp/ refer to the scratch workspace used during research; the numbers that drive the model are in specs/openyam.yaml.

Retrieved: **2026-11-11**. The machine-readable version is `/tmp/yam-research/motors.yaml`. Every leaf there has `value / unit / source / confidence`.

Confidence tags: **O** = official (Damiao manual or site, or a vendor table reproduced by Seeed), **D** = derived from official, **P** = measured from a photo or curve, **I** = inferred.

## Sources (pinned)

| Key | Source |
|---|---|
| DM-4340P-V1.1 | github.com/dmBots/DM-J4340P-2EC @98a29a9 `manual/DM-J4340P-2EC V1.1 Geared Motor User Manual V1.4 2026-09-14.pdf` p.6-9, 26; also damiaokeji.com/index.php?c=show&id=134 (spec image) |
| DM-4340P-V1.0 | same repo, `manual/DM-J4340P-2EC Geared Motor User Manual V1.2 2026-09-14.pdf` p.7; damiaokeji.com …id=101 |
| DM-4340-V1.0 / V1.1 | github.com/dmBots/DM-J4340-2EC @986209a, manuals V1.1 (2026-09-08) and "V1.1 … V1.3 (2026-08-13)" p.7; site id=100 / 135 |
| DM-4310-V1.1 / V1.2 | github.com/dmBots/DM-J4310-2EC @2da08d2, manuals "V1.1 … V1.3" and "V1.2 … V1.4" (2026-09-14) p.7, p.9; site id=84 / 125 (spec image `uploadfile/ueditor/image/202609/1789380777907481.png`) |
| DM-drawing | `dmBots/DM-J4340P-2EC/drawings/2d/DM 4340P 20250728-标注公差.PDF` |
| Seeed | https://wiki.seeedstudio.com/damiao_series/ "Specification" table. It reproduces the Damiao datasheet, including rotor inertia, flux linkage and Kt, but only for J4310 V1.1, J4340 and J4340P V1.0 |
| DM-screenshot | DM Debug Tool parameter-ID screenshot, manual p.26. It is the **same image (md5 76d846db90) in all 7 English 43xx manuals**, so we can't tell which motor it came from |
| i2rt | github.com/i2rt-robotics/i2rt @c8c29ce (2026-11-11): `motor_drivers/utils.py`, `robots/config/yam_v1.yml`, `linear_4310.yml`, `robot_models/arm/yam/v1/yam.xml`, `gripper/{linear,crank}_4310/*.xml` |
| Menagerie | github.com/google-deepmind/mujoco_menagerie @370c439 `i2rt_yam/yam.xml`, `yam_linear_4310.xml`, README |
| mjlab | github.com/mujocolab/mjlab @a6a76e5 `src/mjlab/asset_zoo/robots/i2rt_yam/yam_constants.py` |
| OpenArm | github.com/enactic/openarm_teleop @eb2d493 `config/follower.yaml`; openarm_mujoco @1daab06 `v2/openarm_bimanual.xml`. Same DM4340/DM4310 motors |
| USD | https://openusd.org/release/api/class_usd_physics_drive_a_p_i.html |
| IsaacLab | github.com/isaac-sim/IsaacLab @8029e32 `source/isaaclab/isaaclab/sim/schemas/schemas.py` L1497-1510, L1693-1695; `actuators/actuator_base_cfg.py` |
| Anvil | Facts from Anvil's OpenYAM code and docs, given as verified in the brief |

## 1. Motor datasheets

**What P means:** in Damiao part numbers, "P" = **crossed-roller output bearing**. No letter = deep-groove ball bearing (naming page, manual p.6, O). P and non-P have identical electrical and performance specs. P is 56.5 mm tall vs 53.3 mm and weighs ~381 g vs ~362 g.

**Hardware revisions matter.** Damiao sells two generations under the same part number:
- **V1.0** (2024): 9 / 27 N·m, 14-bit encoder.
- **V1.1** (current): 12 / 40 N·m, 16-bit encoder.

The 4310 has a similar split: V1.1 is 3 / 7 N·m, V1.2 (current, since 2025-10) is 3.5 / 12.5 N·m. Anvil's "4340P" label doesn't say which generation they ship. Read the `hw_ver(13)`, `Inertia(12)`, `Damp(11)`, `Flux(19)` and `KT_Value(1)` registers on a real unit (`i2rt/motor_config_tool/dm_motor_registers.py`) to settle it.

| Parameter (24 V, output side) | 4340P-2EC V1.1 | 4340P-2EC V1.0 | 4340-2EC V1.0 / V1.1 | 4310-2EC V1.2 | 4310-2EC V1.1 | conf |
|---|---|---|---|---|---|---|
| Rated torque [N·m] | 12 | 9 | 9 / 12 | 3.5 | 3 | O |
| Peak torque [N·m] | 40 | 27 | 27 / 40 | 12.5 | 7 | O |
| Rated speed [rpm] | 36 | 36 | 36 | 120 | 120 | O |
| No-load speed 24 V [rpm] (rad/s) | 56 (5.86) | 52.5 (5.50) | 52.5 / 56 | 200 (20.94) | 200 (20.94) | O (D for rad/s) |
| No-load speed 48 V drive [rpm] | 112 | 100 | 100 / 112 | 450 | 400 | O |
| Gear ratio | 40:1 | 40:1 | 40:1 | 10:1 | 10:1 | O (i2rt `Gr` register agrees) |
| Rated phase / supply current [A] | 4.11 / 3.1 | 3 / – | 3 / 4.11 | 4.9 / 3.1 | 2.5 (Seeed: 3.7) | O |
| Peak phase / supply current [A] | 19.85 / 16.0 | 8 / – | 8 / 19.85 | 20 / 16.5 | 7.5 (Seeed: 7.2) | O |
| Pole pairs | 14 | 14 | 14 | 14 | 14 | O |
| Phase R [Ω] / L [µH] | 0.72 / 290 | 0.88 / 360 | 0.88/360 ; 0.72/290 | ~0.58 / ~320 | 0.65 / 340 | O |
| OD × height [mm] | 57 × 56.5 (drawing 56.50 ±0.05) | 57 × 56.5 | 57 × 53.3 | 57 × 46 | 57 × 46 | O |
| Mass [g] | ~381 | ~381 (Seeed ~375) | ~362 | ~306 | ~306 | O |
| Encoder | 2 × 16-bit single-turn magnetic | 2 × 14-bit | 14 / 16-bit | 2 × 16-bit | 2 × 14-bit | O |
| Flux linkage ψf [Wb] | 0.00485 (I: V1.0 value) | 0.00485 | 0.00485 | n/a (I: ~0.0045) | 0.0045 | O (Seeed) |
| Kt, output, ideal = 1.5·Npp·ψf·GR·GREF [N·m/A] | 4.07 (I) | **4.074** | 4.074 | ~0.945 (I) | **0.945** | O (formula: manual p.9; values: Seeed) |
| Kt effective = rated T / rated I | 2.92 | 3.0 | – | 0.714 | 1.2 | D |
| Rotor inertia, motor side [kg·m²] | 2.0e-5 (I) | **2.0e-5** | 2.0e-5 | 1.8e-5 (I) | **1.8e-5** | O (Seeed) |
| **Reflected (armature) J·GR² [kg·m²]** | **0.032** | 0.032 | 0.032 | **0.0018** | 0.0018 | D (equals Menagerie/mjlab) |
| Backlash | not published | – | – | not published | – | I: 10–30 arcmin (see below) |
| Factory MIT TMAX / VMAX | 28 N·m / 8 rad/s (i2rt sets 10) | same | same | 10 N·m / 30 rad/s | same | O (Seeed, i2rt) |

Values marked (I) in a V1.1/V1.2 column were taken from the other generation. Both generations use the same 43 mm, 14-pole-pair stator, so they're probably close, but Damiao doesn't publish them for the newer revision.

### Measured from curves and photos

- **4340/4340P V1.1 T–N curve** (24 V, same image in both repos): 56.5 rpm at ~0.8 N·m, falling to 35.5 rpm at 18.2 N·m.
  - Slope: **−1.21 rpm/N·m**. Extrapolated zero-speed torque is ~47.6 N·m, so the 40 N·m current limit is reached first.
  - Peak efficiency is **~66 % at 8–9 N·m**. (P)
- **4310 V1.2 T–N curve**: ~220 rpm at 0.15 N·m, falling to 135 rpm at 4.9 N·m.
  - Slope: **−17.9 rpm/N·m**. Extrapolated stall is ~12.4 N·m, which matches the 12.5 N·m peak.
  - Peak efficiency is ~63 % at 2.2 N·m. (P)
- **Generic DM Debug Tool readout** (manual p.26). The motor unit is unknown, so use these only as a cross-check (P):
  - R = 687 mΩ, L = 316 µH, ψf = 0.00449 Wb.
  - **Inertia = 1.749e-5 kg·m²**, giving 0.0280 (×40²) or 0.00175 (×10²) kg·m² output side.
  - **Fri Coeff (viscous) = 1.386e-4 N·m·s/rad on the motor side**, giving 0.222 (×40²) or 0.0139 (×10²) N·m·s/rad output side. Damiao itself says this value is "for reference only".
- The datasheets give no Coulomb friction or backdrive torque. The T–N curves start at 0.5 N·m (4340) and 0.15 N·m (4310), which is only a weak hint of the gearbox drag floor.

**Backlash (I):** none of the Damiao manuals, product pages, the Seeed wiki, or the GitHub drawings publish a figure. For this class of single-stage, low-cost planetary QDD, I'd estimate ~10–30 arcmin (0.17–0.5°). Measure it before modelling it. In PhysX I recommend leaving backlash out and modelling only friction.

**MIT feedback quantization (D, i2rt mapping):**

| Quantity | Range / bits | Resolution |
|---|---|---|
| Position | ±12.5 rad, 16-bit | 3.8e-4 rad |
| Velocity, 4340 | ±10 rad/s, 12-bit | 0.0049 rad/s |
| Velocity, 4310 | ±30 rad/s, 12-bit | 0.0147 rad/s |
| Torque, 4340 | ±28 N·m, 12-bit | 0.0137 N·m |
| Torque, 4310 | ±10 N·m, 12-bit | 0.0049 N·m |
| kp | 0–500 | 0.122 |
| kd | 0–**5** | 0.00122 |

## 2. Simulation parameters others use

| Source | J1–J3 (DM4340) | J4–J6 (DM4310) | Gripper |
|---|---|---|---|
| **i2rt `yam/v1/yam.xml`** | no armature, damping or frictionloss; `actuatorfrcrange ±10` on **all** joints; no actuators | same | `linear_4310.xml`: two slide joints 0–0.0475 m, joint8 = joint7 via equality (polycoef 0 1). `crank_4310.xml`: 0–0.039574 m |
| **i2rt `yam_v1.yml`** | kp 80, kd 5; coulomb_friction **0.3 N·m**; grav_comp_kd 0.1; gravity_comp_factor 1.0/1.1/1.1 | kp 10, kd 1.5; coulomb **0.06 N·m**; grav_comp_kd 0.3/0.05/0.05; factor 1.2/1.0/1.0 | `linear_4310.yml`: kp 20, kd 0.5; motor_stroke 6.57 rad ↔ gripper_stroke 0.096 m; τ = F·stroke/motor_stroke |
| **i2rt MIT limits** | V ±10, T ±28, GR 40 | V ±30, T ±10, GR 10 | DM4310 |
| **Menagerie `yam.xml`** | armature **0.032**, frictionloss 0.1 ("not identified"), kp 40, kv 2.5, forcerange ±28 | armature **0.0018**, frictionloss 0.1, kp 10, kv 1 (J4: 20 / 0.5), ±10 | finger slide: armature 0.1, frictionloss 0.1, kp 100, kv 10, ctrl 0–0.041 |
| **Menagerie `yam_linear_4310.xml`** | kp 80, kv 5, ±28 | kp 10, kv 1.5 (J4: 40 / 1.5), ±10 | kp 2000, kv 150, forcerange ±100 N ("50 N per pad"), range −0.005–0.0475 |
| **mjlab** | armature 0.032; effort 28; vel 10; kp = I_eff·(2π·2 Hz)², ζ = 2 | armature 0.0018; effort 10; vel 30 | crank: reflect_rotary_to_linear, effort ×0.1 |
| mjlab I_eff [kg·m²] | 0.1232 / 0.2774 / 0.2328 | 0.0302 / 0.00913 / 0.00287 | 2.78 kg |
| RoboVerse (mjlab YAM) | stiffness 20, damping 2, effort 30, vel 10 | stiffness 10, damping 2 | – |
| tactile-genesis (Eden) | DM4340: rotor 2e-5 ("TODO"), GR 40, effort 27, no-load 5.45 rad/s | DM4310: rotor 1.8e-5, GR 10, effort 7, 20.94 rad/s | fingers on DM4310 |
| **OpenArm** (same motors, identified) | DM4340 joints: Fc 0.40 / 0.166 N·m, Fv 0.604 / 0.813 N·m·s/rad; MJCF armature 0.030, damping 0.9, frictionloss 0.1 | DM4310 joints: Fc 0.05–0.17, Fv 0.029–0.084; armature 0.002, frictionloss 0.04 | – |

Notes on this table:
- The Menagerie README says its armature is "based on reflected inertia values provided by the manufacturer". Those values reproduce exactly from Seeed's rotor inertia × GR²: 2e-5·40² = 0.032 and 1.8e-5·10² = 0.0018.
- I found **no YAM-specific Isaac Lab, LeRobot or ManiSkill config**. GitHub code search returned none before hitting its rate limit. The closest Isaac Lab reference is OpenArm (`openarm_isaac_lab`): stiffness 80, damping 4, effort 27 for DM4340 and 7 for DM4310, velocity 2.175 / 2.61 rad/s.

## 3. Isaac Sim (PhysX) drive parameters

> What the twin actually uses is in `specs/openyam.yaml` (`drives`, `joints`) and `assets/README.md`. Since twin v2,
> `sim_hold` there is kp `[400,600,500,120,60,40]`, kd `[20,30,25,4,2,1.2]` (not the table below), and dynamic
> friction is 0.255 / 0.051 N·m. The `anvil_teleop` gains match.

**Unit convention (O):**
- **USD:** `UsdPhysics.DriveAPI` angular **stiffness is N·m/deg** (`mass·DIST²/degrees/s²`) and **damping is N·m·s/deg** (USD API doc). Target position is in deg; `maxForce` is in N·m with no angle unit.
- **Isaac Lab:** `schemas.py` writes `stiffness_usd = kp·π/180` and `damping_usd = kd·π/180`, and writes `physxJoint:maxJointVelocity` as deg/s (`v·180/π`).
- **Which to use:** Isaac Lab `ActuatorCfg` values (stiffness, damping, effort, velocity, armature, friction) are **SI per-radian** and go through the PhysX tensor API. Use the per-degree numbers **only** when authoring raw USD.
- **Gains:** MIT kp/kd are output-side per-radian, so they map 1:1 to Isaac Lab stiffness/damping.
- **Friction (Isaac Lab):** `friction` (static) and `dynamic_friction` are in N·m; `viscous_friction` is in N·m·s/rad.
- **Not verified:** the per-degree convention for raw USD `physxJointAxis` viscous friction.

**Values used in every joint row below:**
- **max effort:** min(datasheet peak, MIT TMAX) = 28 N·m (4340 V1.1 is 40, capped by TMAX 28) and 10 N·m (4310 V1.2 is 12.5, capped by TMAX 10). Use **27 / 7** if your motors turn out to be V1.0 / V1.1.
- **max velocity:** 24 V no-load speed, 5.864 rad/s (336 °/s) and 20.944 rad/s (1200 °/s).
- **armature:** 0.032 / 0.0018 kg·m².
- **Friction (I):** static 0.3 / 0.06 N·m (i2rt's YAM Coulomb feedforward), dynamic 0.25 / 0.05 N·m, viscous 0.3 / 0.03 N·m·s/rad. The viscous values sit between the Damiao readout ×GR² (0.22 / 0.014) and OpenArm's identified values (0.6–0.8 / 0.03–0.08).

### `anvil_teleop` (copy of Anvil MIT teleop gains)

ζ is computed with the mjlab effective inertias.

| Joint | kp [N·m/rad] | kd [N·m·s/rad] | USD stiffness [N·m/deg] | USD damping [N·m·s/deg] | max effort [N·m] | max vel [rad/s] (USD °/s) | armature [kg·m²] | static / dyn / viscous friction | ωn, ζ |
|---|---|---|---|---|---|---|---|---|---|
| J1 | 40 | 3.0 | 0.698132 | 0.0523599 | 28 | 5.864 (336) | 0.032 | 0.30 / 0.25 / 0.30 | 2.9 Hz, 0.68 |
| J2 | 65 | 4.5 | 1.134464 | 0.0785398 | 28 | 5.864 (336) | 0.032 | 0.30 / 0.25 / 0.30 | 2.4 Hz, 0.53 |
| J3 | 65 | 4.5 | 1.134464 | 0.0785398 | 28 | 5.864 (336) | 0.032 | 0.30 / 0.25 / 0.30 | 2.7 Hz, 0.58 |
| J4 | 25 | 0.7 | 0.436332 | 0.0122173 | 10 | 20.944 (1200) | 0.0018 | 0.06 / 0.05 / 0.03 | 4.6 Hz, 0.40 |
| J5 | 12 | 0.2 | 0.209440 | 0.0034907 | 10 | 20.944 (1200) | 0.0018 | 0.06 / 0.05 / 0.03 | 5.8 Hz, 0.30 |
| J6 | 12 | 0.2 | 0.209440 | 0.0034907 | 10 | 20.944 (1200) | 0.0018 | 0.06 / 0.05 / 0.03 | 10.3 Hz, 0.54 |

Two things to match the real stack:
- **Gravity:** the real arm runs a gravity-comp feedforward. Add one in sim, either by applying the τ_g(q) feedforward or by giving the link gravity compensation. Without it, J2 sags roughly τ_g/65 rad.
- **Target velocity:** keep it at 0 unless Anvil's teleop sends v_des. With v_des = 0, kd is pure damping.
- **Homing gains:** kp [10,10,10,5,5,5] and kd [1,1,1,0.5,0.5,0.5] map 1:1 the same way.

### `sim_hold` (stiffer, sim-only)

kp is about 2–3× the teleop gains. kd = 2·0.7·√(kp·I_eff), i.e. ζ ≈ 0.7. Effort, velocity, armature and friction are the same as above.

| Joint | kp | kd | USD stiffness | USD damping | ωn |
|---|---|---|---|---|---|
| J1 | 120 | 5.4 | 2.094395 | 0.094248 | 5.0 Hz |
| J2 | 180 | 9.9 | 3.141593 | 0.172788 | 4.1 Hz |
| J3 | 180 | 9.1 | 3.141593 | 0.158825 | 4.4 Hz |
| J4 | 50 | 1.7 | 0.872665 | 0.029671 | 6.5 Hz |
| J5 | 25 | 0.67 | 0.436332 | 0.011694 | 8.3 Hz |
| J6 | 25 | 0.38 | 0.436332 | 0.006632 | 14.9 Hz |

On J1–J3, kd is above the MIT `KD_MAX` of 5, so these gains **can't be sent to the real motors**. If you need gains the hardware can use, cap kd at 5; ζ on J2 then drops to ~0.35. All kp values are within the MIT range of 500. (I)

**Optional DC-motor torque–speed model:**

| Motor | velocity_limit | effort_limit | saturation_effort (curve stall extrapolation, P) |
|---|---|---|---|
| 4340 V1.1 | 5.86 rad/s | 28 N·m | ~47 N·m |
| 4310 V1.2 | 20.9 rad/s | 10 N·m | ~12.4 N·m |

## 4. Gripper (DM-J4310-2EC, 110 mm stroke over 2.858 rad)

> Since twin v2 the twin uses the Anvil SDK's finger travel, **r = 0.0174949 m per motor rad** (0.100 m opening),
> not the docs-derived 19.244 mm below. With the SDK radius: 0.8 N·m gives 45.7 N on `finger_joint1` (τ/r) and a
> 22.9 N squeeze (τ/2r); the teleop gains map to 326.7 N/m and 130.7 N·s/m; armature is 2.94 kg per finger joint.
> See `specs/openyam.yaml` `gripper` and `drives.gripper_anvil`.

**Geometry and force formula (D):**
- Opening rate is 0.110 / 2.858 = **0.038488 m/rad** (total opening).
- Per-finger effective pinion or rack radius is **r = 0.055 / 2.858 = 19.244 mm**.
- By virtual work, the squeeze force on the object is **F = η·τ / (2r) = η·τ / 0.03849**. This is the same convention i2rt uses (`τ = F·gripper_stroke/motor_stroke`).
- The sum of both rack forces is τ/r, twice the squeeze force.
- The figures below assume η = 1. The real rack/guide efficiency is unknown, so treat them as upper bounds.

| Motor torque | Squeeze force on object | Rack-force sum τ/r |
|---|---|---|
| 0.8 N·m (Anvil feedforward default) | **20.8 N** | 41.6 N |
| 3.0 N·m (Anvil "safe" max; also V1.1 rated) | 77.9 N | 155.9 N |
| 3.5 N·m (V1.2 rated) | **90.9 N** | 181.9 N |
| 7.0 N·m (V1.1 peak) | 181.9 N | 363.7 N |
| 10 N·m (MIT TMAX cap, i2rt/factory) | **259.8 N** | 519.6 N |
| 12.5 N·m (V1.2 peak) | 324.8 N | 649.5 N |

**Comparison with Anvil's 150 N rated / 350 N max:**
- To produce 150 N of real squeeze you'd need 5.77 N·m, which is 1.6× the rated torque.
- To produce 350 N you'd need 13.5 N·m. That's above the 12.5 N·m peak and above the 10 N·m MIT cap.
- **Likely explanation (I):** Anvil's numbers match **τ/r at V1.1 torques**: 3/0.01924 = 156 N and 7/0.01924 = 364 N. So they probably quote the total rack force, or a single-finger force, which is about **2× the real object squeeze**.
- **For simulation, use** about 91 N continuous, about 260 N absolute (TMAX-limited), and about 21 N at the default feedforward.

**Isaac model (D).** Prismatic fingers with the right finger mimicking the left, and the drive on the left finger coordinate x = r·|θ|:

| Parameter | Value |
|---|---|
| Armature (J/r²) | 0.0018 / 0.019244² = **4.86 kg** (Menagerie uses 0.1 kg; mjlab uses the reflected value) |
| maxForce (generalized, τ/r) | 181.9 N rated, **519.6 N at TMAX**. The object squeeze is half of this |
| Max velocity | 200 rpm × r = **0.403 m/s** |
| Anvil teleop gains (kp, kd)/r² | **270 N/m, 108 N·s/m**, plus a constant closing effort of 41.6 N (0.8 N·m feedforward) |
| Homing gains | 13 501 N/m, 270 N·s/m |
| i2rt gains (kp 20, kd 0.5) | 54 004 N/m, 1 350 N·s/m |

**Stroke vs i2rt's own linear_4310 (O, noted for context):** i2rt's gripper is 6.57 rad ↔ 96 mm, i.e. 14.6 mm/rad, about 2.6× more reduction than Anvil's 38.5 mm/rad. So the Anvil gripper is faster but has about 2.6× less force per N·m.

## Open items and gaps

1. **Hardware revision:** whether the OpenYAM uses 4340P V1.0 or V1.1, and 4310 V1.1 or V1.2, is unconfirmed. Read the registers on a unit to settle it.
2. **Backlash and Coulomb friction:** the datasheets don't give either. The values used here are inferred, from i2rt's YAM feedforward and OpenArm's identification.
3. **Newer-revision constants:** rotor inertia, flux and Kt for V1.1 (4340) and V1.2 (4310) aren't published. The V1.0/V1.1 values are carried over and marked inferred.
4. **Gripper efficiency:** η for the gripper mechanism is unknown.
