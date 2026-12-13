# OpenYAM bench kit: spec dossier

This dossier covers the Anvil Robotics kit the twin models (ordered 2026-10-24):

- `OY1-QTKIT-D3C2G` OpenYAM Quest Teleop Kit, dual arms; `OY1-SPARES` backup parts kit; `ACC-LIFTBASE` Wheeled
  Lift Base. The kit ships from Taiwan.

**Machine-readable source of truth: [`openyam.yaml`](openyam.yaml).** Every value there is a
`{value, unit, source, confidence}` record. Confidence is one of:

- `official`: published by Anvil, Meta, Sony or Damiao
- `derived-from-official` / `derived-from-official-CAD`: computed by us from official files
- `measured-from-photo`
- `inferred`

| File | What |
|---|---|
| `openyam.yaml` | All numbers, consumed by `assets/openyam/tools/*`, `openyam_bench/specs.py`, `orb/tools/` and `scenes/bench/tools/build_bench.py` (lift range). `assets/kit/tools/build_kit.py` does not read it: it has its own `PARAMS` dict, so kit numbers live in both places |
| `reference/anvil_sdk_openyam_v2.yaml` | Anvil's own OpenYAM v2 URDF numbers, the bimanual workcell and the lift-bracket scene numbers (Anvil SDK 2.0.0b4, numbers only) |
| `lineage.md` | OpenYAM vs i2RT YAM family vs Menagerie: what is identical, what differs, reach and mass checks |
| `motors.md` | Damiao DM-J4340P / DM-J4310 data, sim drive parameters, gripper force model |
| `kit.md` | Bracket, lift base, Devbox, camera, Quest and gripper exterior dimensions (photo and CAD measurements) |
| `research/*.yaml`, `research/intrinsics.json` | Machine-readable versions of the three research notes |
| `SOURCES.md` | Every source: URL or commit, date retrieved, and what we took from it |

## The arm: Anvil OpenYAM v2 (×2)

- **Lineage**
  - Anvil's OpenYAM URDF reproduces i2RT's legacy `yam_v0` joint origins to every digit; this is a file-level
    fact. MuJoCo Menagerie `i2rt_yam` was built from the same `yam_v0`.
  - `link_3`…`link_6` are heavier in OpenYAM.
  - v2 (orders after 2026-10-05, when the bracket arrow changed to point right) raises J1 by 3.3 mm and uses
    J1 −150…180°.
  - Our kit was ordered in late October 2026, after 2026-10-05, so it is **v2** (inferred from the order date).
- **Kinematics and inertials in the twin are Anvil's own numbers.** We read them through the SDK's public API. The
  meshes come from Menagerie (MIT) and Anvil's public gripper STEP.
- **Motors and gains**
  - J1–J3 DM-J4340P-2EC (40:1); J4–J6 DM-J4310-2EC (10:1); gripper DM-J4310-2EC.
  - CAN ids 0x01–0x06 and 0x08; receive ids are +0x10.
  - Anvil MIT gains: kp `[40,65,65,25,12,12]`, kd `[3,4.5,4.5,0.7,0.2,0.2]`.
  - Anvil's real stack adds gravity compensation as a feed-forward.
- **Reference ranges, NOT in the model** (deg): J1 −150…180, J2 0…210, J3 0…230, J4 ±95, J5 ±90, J6 −135…105.
- **Mass**
  - Docs: 4.6 kg arm, 5.3 kg with gripper.
  - Anvil's own URDF: 5.06 kg + 0.70 kg hand + 2 × 0.036 kg fingers.
  - The twin uses the URDF values plus the 0.15 kg camera, for 5.98 kg total.
  - The discrepancy is unresolved (an open question for Anvil).
- **Reach**
  - "610 mm" equals the J1 axis → J5 axis distance at full stretch (0.6102 m).
  - "680 mm with gripper" matches no frame. The TCP reaches 0.7755 m.
- **Names**
  - ROS stack: `follower_{l,r}_joint1..6`, `follower_{l,r}_finger_joint1` (m, −0.003…0.05), TCP `follower_{l,r}_hand_tcp`.
  - Anvil SDK: `left_joint_1…`, `left_finger_joint1`, cameras `pole_cam` and `left_wrist_cam`.

## Gripper: Anvil Customizable Gripper (×2)

- Linear direct drive on a DM-J4310, 0.72 kg.
- Stroke: 0–110 mm (docs); the SDK uses 0–50 mm per finger, 0.0174949 m per motor rad.
- Force: "150 N rated / 350 N max" equals the summed rack force τ/r at 3 and 7 N·m. The actual squeeze on an
  object is about half that.
- Anvil defaults: kp 0.1, kd 0.04 N·m/rad, plus a 0.8 N·m closing feed-forward. That is about 23 N of squeeze.
- CAD (public, CERN-OHL-S-2.0): body, finger mounts, fine-tip, toothed and wide-tip flanges, camera mount. The kit
  ships one "standard" pair; the photos show fine-tip.

## Cameras: Anvil 60 FPS module (×3, two wrist and one pole/top)

- Sony IMX678 sensor.
- Modes: 1080p60, 720p60 (recommended), 480p60, 4K30. MJPEG/YUV422 over screw-lock USB 2.0 UVC. 0.15 kg.
- Lenses (dFOV / hFOV / vFOV): fisheye 186/149/88, pseudo-fisheye 151/133/78, standard 92/82/57. Approximate
  intrinsics at 720p are in `research/intrinsics.json`.
- The fitted lens is not stated; the twin uses the standard lens.
- Wrist camera: Anvil frame at hand (0.074, 0.001, 0.009), tilted 47.3° toward the fingers.
- Pole camera: at (0.1441, 0, 0.7248) in the bracket frame, 60° down.

## Bracket, lift base, Devbox, Quest

- **Bracket.** The SDK models Anvil's lift "middle bracket":
  - an 800 mm 60×30 rail on the lift top plate, with 4 clamps;
  - the arm bases at (0.07974, ±0.305, 0.04001), 0.610 m apart;
  - a 30×30 pole to 0.765 m.

  The shop and setup-guide photos show a rectangular 4080 frame of about 700×260 mm with handles. Check which one
  ships (an open question for Anvil).
- **Wheeled Lift Base**
  - Top plate 0.692 m above the floor at mid-stroke; 0.30 m stroke, so 0.542–0.842 m.
  - Base plate 515 × 380 mm; outer column 200 × 200 mm; inner column 114 mm; top plate 380 × 280 mm.
  - 4 locking casters.
  - Mass 21.7 kg (docs) or 18 kg (shop); payload 40 kg; wheels unpowered.
- **Devbox 2.0**
  - Body about 180 W × 355 D × 326 H mm (photo, ±).
  - 13.3″ touchscreen flush on the left side; red robot-power rocker on the rear; 10 kg.
- **Quest 3S kit:** headset 514 g, about 191.5 × 102 × 142.5 mm; Touch Plus controllers 103 g each; 20 W adapter;
  PD splitter.

## What is still uncertain (in order of sim impact)

1. Which bracket ships, the arm spacing, and the pole-camera pose. Measure on delivery.
2. Arm mass (4.6 kg in the docs vs 5.06 kg in the URDF) and whether link_3…link_6 inertials are CAD-derived. Ask Anvil.
3. Motor hardware revision (4340P V1.0 vs V1.1, 4310 V1.1 vs V1.2). This changes the peak torque, which the model
   does not enforce. Friction and backlash were not measured.
4. The fitted camera lens and its calibration.
5. Lift base height range (Anvil CAD stroke vs photo), the Devbox depth, and the Devbox mass.
