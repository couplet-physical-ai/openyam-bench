# Conventions and NO LIMITS

The fixed conventions every part of the repository follows: units, frames, names, prim paths, interfaces, and the
NO LIMITS rule. The source of truth is
[`CONTRACT.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/CONTRACT.md) at the repository root; this
page explains it. If the two disagree, fix whichever is wrong in the same commit.

## NO LIMITS

The operator set this rule on 2026-11-11 (`2345a63`).
It applies to every file, thread and agent in the repository.

**Not allowed** in the `openyam_bench` server, its backends, the shared motion code (`openyam_bench.control`), or any
model (URDF, MJCF, USD, OrbLang):

- joint position, velocity or effort limits (joints are unlimited; no limit-enforcing drives)
- soft limits, velocity or acceleration clamps, effort clamps
- workspace bounds
- e-stop latches
- servo or command rate limiting

**Where limits do belong:** the controls layer only, meaning the operator's own controller or policy that sends
commands to the bench. A teleop session or a policy that needs limits implements them on its side.

**Vendor numbers stay as reference data.** Anvil's joint ranges, the gripper stroke, motor torque ratings and the
2.0 kg payload rating are recorded in
[`specs/openyam.yaml`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/openyam.yaml) with their
sources. Nothing reads them to clamp a command. Documentation may quote them, always as reference values, never as
"the twin's limit".

How the rule is held in place:

| Where | How |
|---|---|
| `openyam_bench` | Every clamp, bound, rate limit, e-stop and safety API was removed in `ed07f64`; tests assert that commands pass through exactly as sent. The mock gripper uses first-order dynamics instead of a slew clamp (`e92d8c1`). |
| Arm and kit models | `build_openyam.py` writes revolute joints as `continuous` and the finger joints without `<limit>` in the URDF, and `limited="false"`, `ctrllimited="false"`, `forcelimited="false"` in the MJCF ([Models and assets](models.md)). |
| Orb | No joint limits in OrbLang or its generated output; drive checks run unclamped (`058ba3f`, [Orb](orb.md)). |
| Physics demos | Arms run with real gravity and Anvil gains, no limits. The mercury pour shows what that means: the load pushed a held tumbler down 2.7 cm through the closed gripper, and the take was re-shot with the tumbler on the table rather than adding a clamp ([Pour videos](physics.md)). |

## Units and stage

- SI everywhere: m, kg, s, rad, N·m.
- USD stages: `upAxis = Z`, `metersPerUnit = 1.0`, `kilogramsPerUnit = 1.0`.
- Isaac Sim 6.2 with Isaac Lab 3.0 is the primary target (`source ~/isaaclab3/env.sh` on the GPU box). Isaac Sim 6.1 at
  `/opt/IsaacSim` is the path tracer for final 4K stills and video. Assets stay valid on both. With 6.1 path tracing,
  turn off `/rtx/pathtracing/cached/enabled` and `lightcache/cached/enabled`: the radiance cache tints the image.

## Names

Joint and link names are Anvil's real ROS 2 names, so code written for the twin reads the same as code for the real
robot.

| Thing | Name |
|---|---|
| Arm joints (revolute) | `joint1` … `joint6` |
| Gripper | `finger_joint1` (prismatic, per-finger travel in m) and `finger_joint2` (mimic, sim only) |
| Bimanual prefix | `follower_l_` and `follower_r_`, e.g. `follower_l_joint1`, `follower_r_finger_joint1` |
| Links | `link0` (base), `link1` … `link6`, `hand`, `left_finger`, `right_finger` |
| Tool frame | `follower_{l,r}_hand_tcp` |
| Anvil SDK names (for reference) | `left_joint_1` …, `left_finger_joint1`, cameras `pole_cam` and `left_wrist_cam` |

Gripper command range: `-0.003` m (closed, with squeeze) to `0.05` m (open). Anvil's SDK gives 0 to 0.05 m of travel
per finger (a 100 mm opening); Anvil's docs say a 110 mm stroke. Details: [Grippers](hardware/gripper.md).

## Frames and geometry (twin v2)

| What | Value | Source |
|---|---|---|
| Bench frame `world` | Anvil's `robot_mount`: the lift top-plate surface on the column axis, which is the bracket's bottom face; x forward, z up | Anvil SDK, [`openyam_bench/specs.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/specs.py) |
| Left arm base (`follower_l_link0`) | (0.07974, +0.3055, 0.04001) m in `world` | Anvil SDK |
| Right arm base (`follower_r_link0`) | (0.07974, −0.3045, 0.04001) m in `world` | Anvil SDK |
| Hand frame | 0.05 m along `link6` z, turned 90° about z | Anvil SDK |
| Tool point `hand_tcp` | 0.08 m along the hand z (0.13 m from the J6 flange) | Anvil SDK |
| Pole camera | (0.1441, 0, 0.7248) m in `world`, 60° down | Anvil SDK |

These replaced the provisional twin v1 numbers (bases at y = ±0.30 m, TCP 0.13 m) in
`b67b39f`. The numbers come from
[`specs/reference/anvil_sdk_openyam_v2.yaml`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/reference/anvil_sdk_openyam_v2.yaml).
`/ee_pose_*` and `/commanded_ee_*` are in frame `world`.

## Prim paths in the composed bench

| Prim | Path |
|---|---|
| Bench root | `/World/Bench` |
| Arms | `/World/Bench/left_arm`, `/World/Bench/right_arm` |
| Articulation roots | `/World/Bench/{left,right}_arm/Geometry/follower_{l,r}_link0` (links nest under `Geometry` as the Isaac URDF importer writes them) |
| Joints | `<arm>/Physics/<joint>` |
| Wrist cameras | `.../follower_{l,r}_hand/cam_wrist`, nested under `<arm>/Geometry/...`; find them by name, not by a fixed path |
| Scene (pole) camera | `/World/Bench/cam_top` |
| Lift base | `/World/Bench/lift_base` |
| Devbox | `/World/Bench/devbox` |

Grippers are part of each arm's articulation. Wrist cameras live inside the arm so they move with it.

## Interfaces

**The real ROS interface the bench mirrors** (details: [The real robot's interface](../anvil-interface.md)):

| Topic | Type and notes |
|---|---|
| `/joint_states` | names in alphabetical order, which differs from command order |
| `/follower_{l,r}_forward_position_controller/commands` | `Float64MultiArray` `[joint1..joint6, finger_joint1]` |
| `/ee_pose_{left,right}`, `/commanded_ee_{left,right}` | `CommandedEEPose`: pose plus gripper (m), frame `world` |
| `/quest_teleop/{left,right}_target_pose` | Quest 3S teleop targets |
| `/cam_wrist_{l,r}/image_raw/compressed` | wrist cameras; the real top-camera topic is not known yet, the sim uses `/cam_top` |

Real cameras are RGB-only MJPEG at 480p, 720p or 1080p, 60 FPS. Depth exists only in the sim.

**The bench's own interface** (details: [Control overview](control.md)):

- WebSocket plus msgpack, protocol `openyam-bench/1`, port 8765.
- A rosbridge v2 facade on port 9090 that mirrors Anvil's topics.
- `openyam_bench.connect(...)` targets: `"mock://"`, `"gpu-box"` or `"host:8765"`, `"ssh://gpu-box"`,
  `"anvil://<devbox-ip>"`.
- Recording: MCAP with Anvil's topics, and LeRobot v3 with `observation.state` (14), `action` (14),
  `observation.images.{wrist_l,wrist_r,top}`, 30 fps.

## Hardware constants used across the repo

- Motors: J1 to J3 Damiao DM-J4340P, J4 to J6 DM-J4310, gripper DM-J4310-2EC on CAN id 0x08.
- Anvil MIT teleop gains: kp `[40, 65, 65, 25, 12, 12, 0.1]`, kd `[3, 4.5, 4.5, 0.7, 0.2, 0.2, 0.04]` (six joints plus
  the gripper); gripper closing feed-forward 0.8 N·m.
- Home: anvil-loader `home_positions` has three rows, a homing path from zero. The ready pose is row 3,
  `[0, 0.55, 0.573, 0.2, 0, 0, 0.044]`; `[0, 0.437, 0.437, -0.349, 0, 0, 0.022]` is an intermediate waypoint.
  `bench.home()` in `openyam_bench` goes to the ready pose; `bench.home(path=True)` follows the rows. Anvil's own SDK
  home sequence ends at J4 -1.3 deg instead of 11.5 deg ([Arms](hardware/arm.md#home-and-ready-poses)); the twin uses
  the anvil-loader rows.
- Control rates mirror the hardware: 500 Hz CAN or 1 kHz CAN-FD joint loop, 30 to 60 Hz policy and teleop, cameras at
  60 FPS.

Details and sources: [Arms](hardware/arm.md).

## Truth over polish

Every dimension in `specs/` carries its source and a confidence level (official, derived, measured from a photo, or
inferred). Never invent a number silently. When a number is a guess, say so where it is used. See the
[Specs dossier](specs.md).

## Who owned what

The repository was built on 2026-11-11 by parallel agent threads, one owner per path. The threads are finished; the
table records who wrote what and is the place to look when a file's history needs context.

| Path | Owner thread | What |
|---|---|---|
| `specs/` | yam-model | Spec dossier; `specs/openyam.yaml` is the machine-readable source of truth |
| `assets/openyam/`, `assets/kit/` | yam-model | URDF, MJCF and USD of the arm, gripper, bracket, cameras, Devbox, Quest 3S, lift base |
| `scenes/bench/` | yam-world | The composed bench stage |
| `sim/`, `renders/` | yam-pour | Pour task, glassware, render pipeline, videos |
| `openyam_bench/`, `docs/api.md`, `docs/quickstart.md` | yam-api | Control interface and its reference |
| `orb/` | yam-orb | OrbLang kit |
| `openyam_bench/policies/praxis/`, `tools/praxis/` | yam-praxis | Praxis-1 experiment (archived) |
| `docs/` site, `mkdocs.yml` | yam-docs | This site |
| `README.md`, `CONTRACT.md` | overseer | Top-level docs |

## Working rules

- Small commits to `main`, each validated; `git pull --rebase origin main` before every push. Never force-push or
  rewrite someone else's files.
- Every shell command that can block has a timeout. Nothing interactive: `ssh -o BatchMode=yes -o ConnectTimeout=10`,
  `GIT_TERMINAL_PROMPT=0`, `apt-get -y`.
- No Docker or other containers.
- No colored borders, rails or tinted callout boxes in any UI or document. Show status with a glyph and the text
  color of the status word.
- GPU boxes are shared: never stop a box that shows other users' GPU processes.
