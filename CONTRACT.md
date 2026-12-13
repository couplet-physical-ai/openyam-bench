# openyam-bench: design contract

Goal: a reusable, documented, 1:1 controllable digital twin of the Anvil Robotics bimanual OpenYAM kit, behind one
Python API that drives Isaac Sim, the CPU MuJoCo twin, a GPU-free mock and the real arms:

| # | Item | SKU | Qty |
|---|---|---|---|
| 1 | OpenYAM Quest Teleop Kit — Dual OpenYAMs / 3 Cameras / 2 Grippers: 2x OpenYAM 6-DoF arms + bimanual mounting bracket, Anvil Devbox 2.0 (120 V, software preinstalled), 3x 60 FPS camera modules, 2x customizable grippers (one per arm), Quest 3S teleop kit | OY1-QTKIT-D3C2G | 1 |
| 2 | OpenYAM Backup Parts Kit (spare joint motors + full cable set) | OY1-SPARES | 1 |
| 3 | Wheeled Lift Base (height-adjustable mobile stand, holds the Devbox) | ACC-LIFTBASE | 1 |

Demo: one arm holds a pitcher of particle-simulated water and pours it into a cup held and steadied by the other arm,
all physics (PhysX articulation, contact-driven grasp, PBD particle fluid), rendered in 4K.

Every change follows the conventions and rules below.

## Conventions (fixed)

- Units SI (m, kg, s, rad, N·m). USD stage: `upAxis = Z`, `metersPerUnit = 1.0`, `kilogramsPerUnit = 1.0`.
- Isaac: **Isaac Sim 6.2 + Isaac Lab 3.0** (an Isaac Lab 3.0 environment on a GPU box) is the primary target;
  Isaac Sim 6.1 at `/opt/IsaacSim` is the path-tracer for final 4K stills/video (PT known-good there; disable
  `/rtx/pathtracing/cached/enabled` and `lightcache/cached/enabled` — radiance cache tints). Keep assets valid on both.
- Prim paths in the composed bench: `/World/Bench` root; arms `/World/Bench/left_arm`, `/World/Bench/right_arm`
  (arm prims; the PhysX articulation ROOTS are `/World/Bench/{left,right}_arm/Geometry/follower_{l,r}_link0`, links nest under
  Geometry as the Isaac URDF importer writes them, joints under `<arm>/Physics/<joint>`); grippers are part of each arm articulation; wrist cameras live INSIDE each arm so they follow it:
  `.../follower_{l,r}_hand/cam_wrist` (nested under `<arm>/Geometry/...`; find by name, not by a fixed path); scene camera `/World/Bench/cam_top`; lift base `/World/Bench/lift_base`; Devbox `/World/Bench/devbox`.
- Joint names = **Anvil's real ROS2 names** (from anvil-embodied-ai / anvil-loader / docs, confirmed by yam-model 2026-11-11):
  per arm `joint1`..`joint6` (revolute) + `finger_joint1` (prismatic, per-finger travel in m; command range -0.003 closed-with-squeeze
  .. 0.05 open; Anvil SDK travel 0..0.05 per finger = 100 mm opening; Anvil docs say a 110 mm stroke) + `finger_joint2` (mimic, sim only). Bimanual prefix
  `follower_l_` / `follower_r_` (e.g. `follower_l_joint1`, `follower_r_finger_joint1`). Links `link0` (base), `link1`..`link6`,
  `hand`, `left_finger`, `right_finger`; TCP frame `follower_{l,r}_hand_tcp`. Prim paths stay `/World/Bench/left_arm` / `right_arm`.
- Real ROS interface to mirror: `/joint_states` (names alphabetical — differs from command order!), commands
  `/follower_{l,r}_forward_position_controller/commands` Float64MultiArray `[joint1..joint6, finger_joint1]`, `/ee_pose_{left,right}`,
  `/commanded_ee_{left,right}` (CommandedEEPose: pose + gripper m), `/quest_teleop/{left,right}_target_pose`,
  cameras `/cam_wrist_{l,r}/image_raw/compressed` (top cam topic TBD; sim uses `/cam_top`). Real cameras are RGB-only MJPEG
  (480p/720p/1080p @ 60); depth is sim-only. `/ee_pose_*` and `/commanded_ee_*` are in frame `world`.
- Control interface (yam-api): WebSocket+msgpack `openyam-bench/1` on :8765, rosbridge-v2 facade on :9090 mirroring Anvil topics;
  `openyam_bench.connect("<isaac-host>" | "mock://" | "anvil://<devbox-ip>")`. Recording = MCAP with Anvil's topics + LeRobot v3
  (observation.state[14], action[14], observation.images.{wrist_l,wrist_r,top}, fps 30). Motion code for demos: `openyam_bench.control`.
- Geometry (twin v2, b67b39f; Anvil SDK 2.0.0b4 numbers): bench frame `world` = Anvil `robot_mount` (lift top-plate
  surface on the column axis = bracket bottom face). Arm bases `follower_l_link0` (0.07974, +0.3055, 0.04001) and
  `follower_r_link0` (0.07974, -0.3045, 0.04001); hand 0.05 m beyond link6, `hand_tcp` 0.08 m beyond the hand (0.13 m from
  the J6 flange); pole camera (0.1441, 0, 0.7248), 60 deg down. (Twin v1's provisional y = +-0.30 m is gone.)
- Motors: J1-J3 DM4340(P), J4-J6 DM4310, gripper DM-J4310-2EC (CAN 0x08). Teleop MIT gains kp `[40,65,65,25,12,12,0.1]`,
  kd `[3,4.5,4.5,0.7,0.2,0.2,0.04]`, gripper feed-forward 0.8 N·m. Home (anvil-loader `home_positions`, 3 rows = homing path from zero): ready pose = row 3 `[0,0.55,0.573,0.2,0,0,0.044]`;
  `[0,0.437,0.437,-0.349,0,0,0.022]` is an intermediate waypoint. SDK `home()` -> ready pose, `home(path=True)` follows the rows.
- Kinematics (twin v2, b67b39f) = Anvil's own OpenYAM v2 numbers (joint origins, axes, inertials, hand/TCP/camera frames)
  read from the Anvil SDK `anvil-robotics` 2.0.0b4 public API (numbers only, `specs/reference/`), with MuJoCo Menagerie
  `i2rt_yam` meshes (MIT) and the Anvil gripper CAD (anvil-gripper-hw, CERN-OHL-S-2.0). Twin v1 (708a610) was i2RT-derived.
  Anvil's own URDF and meshes still to be pulled from the Devbox (`robot-meshes` volume).
- Control rates mirror hardware: 500 Hz CAN / 1 kHz CAN-FD joint loop; policy/teleop rate 30-60 Hz; cameras 60 FPS.

## Rules

- **NO LIMITS in the server or the model, ever (2026-11-11).** No safety limits, soft limits, velocity/acceleration/
  effort clamps, workspace bounds, e-stop latches or servo rate limiting in `openyam_bench` server/backends/shared motion code,
  and no joint position/velocity/effort limits in URDF/MJCF/USD/OrbLang (joints unlimited, no limit-enforcing drives).
  Safety limits belong to the CONTROLS layer only (the operator's controller/policy), never here. Vendor ranges and motor
  ratings stay in `specs/openyam.yaml` as reference data only, not enforced.
- Truth over polish: every dimension in `specs/` carries its source and confidence; never invent a number silently.

## Workstream names

Comments, docs and commit notes name the workstreams that built each part of the repository: `yam-model` (specs,
arm and kit assets), `yam-world` (scenes), `yam-api` (SDK, server, CLI), `yam-pour` (pour demo, `sim/`), `yam-orb`
(`orb/`), `yam-docs` (documentation) and `yam-praxis` (the Praxis-1 policy experiment).
