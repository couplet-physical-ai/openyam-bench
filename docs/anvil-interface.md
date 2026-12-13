# Anvil OpenYAM: the real robot's software interface

Legacy stack. This page was researched on 2026-11-11 against Anvil's ROS 2 stack (rosbridge on port 9090,
`anvil-loader`, the web app on `localhost:3000`). Anvil now files that stack under "Legacy Software Reference". The
current Devbox software is Anvil's SDK (`anvil-robotics`, proprietary) under the Anvil web app (`anvil-web`,
Apache-2.0), whose REST and WebSocket API on port 8026 the OpenYAM portal uses
([`openyam_bench/server/anvil_web.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/anvil_web.py)).
For the current bring-up, see [Bring up the real bench](guides/integration.md). The joint names, units, frames and
recording format below still describe the robot; the ROS topics and ports describe only the legacy stack.

What the real Anvil stack on the Devbox exposes, with sources, and how `openyam_bench` mirrors it
so code written against the twin runs on the real robot and back. Researched 2026-11-11 by thread
yam-api. Every fact cites a source key from the Sources section at the end. **INFERRED** marks
deductions; **NOT PUBLIC** marks gaps.

## How openyam_bench mirrors it

| Real Anvil stack | openyam_bench (sim and real) |
|---|---|
| `/joint_states` (JointState, 500 Hz, `follower_{l,r}_{finger_joint1,joint1..6}`) | `bench.left.q` / `.dq` / `.tau`, `bench.left.gripper.position`; rosbridge facade publishes the same topic and names |
| `/follower_{l,r}_forward_position_controller/commands` (Float64MultiArray `[joint1..6, finger_joint1]`) | `bench.left.servo(q)` + `gripper.set(m)`, `bench.act(vec14)`; the facade accepts this topic; the real-robot backend publishes it |
| `/commanded_ee_{left,right}` (CommandedEEPose, frame `world`, TCP `follower_{l,r}_hand_tcp`) | `bench.left.servo_to(pose)` / `move_to(pose)`; poses are in the `world` frame, TCP = `hand_tcp` |
| `/ee_pose_{left,right}` | `bench.left.tcp` |
| `/quest_teleop/{left,right}_target_pose` | Quest WebXR teleop (`/teleop` page) with Anvil's button mapping; the facade also accepts a `PoseStamped` on this topic and feeds it to the same IK |
| `/cam_<name>/image_raw/compressed` (JPEG, RGB only) | `bench.cameras.wrist_l/.wrist_r/.top.read()`; depth is a sim-only extra |
| Gripper `-0.003` (closed, squeeze) .. `0.05` (open), `gripper_feedforward_torque` 0.8 N·m | `gripper.close(torque=0.8)` / `open()` / `set(m)`; Isaac backend uses the same feed-forward law |
| MIT-mode impedance, teleop kp `[40,65,65,25,12,12,0.1]` kd `[3,4.5,4.5,0.7,0.2,0.2,0.04]`, gravity compensation | Isaac backend drives with exactly these gains plus ideal gravity compensation |
| `home_positions` rows (homing path, ready pose = last row `[0,0.55,0.573,0.2,0,0,0.044]`) | `bench.home()`, `home(path=True)`, `dehome()` (CONTRACT 31954a1) |
| MCAP episodes → `mcap-convert` → LeRobotDataset v3.0 (`anvil_yam`, float32[14] state/action, finger-first per arm) | server-side recorder writes the same LeRobot v3 features and/or the same MCAP layout |
| `lerobot_control` inference node (ACT / Diffusion / SmolVLA / Pi0 / Pi0.5, 30 Hz, absolute targets, `max_position_delta` 0.1 rad/step) | `PolicyRunner` + `LeRobotPolicy` (same loading, processors, delta-action restore; no per-step clamp, NO LIMITS) |
| rosbridge at `ws://<devbox>:9090` | `connect("anvil://<devbox>")` drives the real robot through it; the sim serves a rosbridge facade on :9090 |

No limits: the real stack imposes "minimal safety constraints" on programmatic control
([D-cmd]); openyam_bench adds none (CONTRACT). Safety belongs to the caller's controls layer.

Later the same day, twin v2 (`b67b39f`) read
Anvil's SDK on PyPI (`anvil-robotics` 2.0.0b4, proprietary, read through its public API; numbers in
[`specs/reference/anvil_sdk_openyam_v2.yaml`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/reference/anvil_sdk_openyam_v2.yaml)).
It answers several items this page marks NOT PUBLIC: OpenYAM v2 joint origins and inertials, the hand and TCP
frames, the arm-joint motor models (DM4340 on J1 to J3, DM4310 on J4 to J6; also in [O] `openarm/damiao/config.py`
`OPENYAM2_MOTOR_CONFIGS` and the spares kit), vendor joint ranges, the bimanual mounts and the camera frame names
(`pole_cam`, `left_wrist_cam`). The ROS-side items (topic names, `/joint_states` order, the top-camera topic) are
still unknown. See [Specs dossier](reference/specs.md).

As of 2026-11-12 none of this has been checked on our kit: the `anvil` backend has only run against our own rosbridge
facade. The bring-up procedure and the known differences are in [Switch to the real arms](guides/real-arms.md); the
stack map is in the [Control overview](reference/control.md).

Conventions

- Every fact cites a source. Short source keys such as `[L]` and `[E]` are defined in the Sources section at the end.
- **INFERRED** marks anything deduced rather than stated in a source.
- **NOT PUBLIC** marks anything no public source shows.
- Anvil's control stack (ros2_control hardware interface, controllers, IK, Quest bridge, recorder, web app) is not in any public repo. It ships only as closed Docker images: Anvil's container registry {ros2,webapps,influxdb,telegraf,fluent-bit}:1.2.20` ([L] `docker-compose.yml` L19, L53). Docs: "The repository is public, but only Anvil customers get access to the docker images referenced, which contain the logic driving our control stack, IK engine, and everything else" ([D-loader]). An anonymous registry query returned HTTP 401. `gh api repos/anvil-robotics/anvil-workcell` returned 404, so that repo is either private or does not exist; its name could not be verified.
- Much of the public detail is written for **OpenARM**, Anvil's 7-DoF arm. Docs say the same controllers and code paths serve OpenYAM: "Whether you're using the Anvil OpenARM, OpenYAM, or future to-be-released Anvil robots, the same controllers and codepaths will be used" ([D-ik]). Where this reference carries an OpenARM fact over to OpenYAM, it is marked INFERRED.

---

## 0. Summary for simulator implementers

| Item | Value | Source |
|---|---|---|
| ROS 2 distro | Jazzy (Ubuntu 24.04) | [E] README badge; [E] `docker/inference/Dockerfile` L2 `FROM ros:jazzy-ros-base`; [E] fixture `metadata.yaml` `ros_distro: jazzy`; [D-devbox] Ubuntu 24.04 |
| Robot state | `/joint_states`, `sensor_msgs/msg/JointState` (position, velocity, effort for every joint, 500 Hz) | [D-query]; [D-ik]; [E] `docs/inference.md` topology diagram "joint_states (500 Hz)" |
| Joint-space command, per arm | `/follower_l_forward_position_controller/commands` and `/follower_r_forward_position_controller/commands`, `std_msgs/msg/Float64MultiArray`. OpenYAM order is `[joint1..joint6, finger_joint1]` (7 values). | [D-cmd]; [D-ik] |
| Cartesian command | `/commanded_ee_left`, `/commanded_ee_right`, custom `CommandedEEPose` | [D-cmd]; [D-msg] |
| EE pose feedback | `/ee_pose_left`, `/ee_pose_right`, `CommandedEEPose` type, world frame, TCP frame `follower_{l/r}_hand_tcp` | [D-query] |
| Quest target pose | `/quest_teleop/left_target_pose`, `/quest_teleop/right_target_pose`, `geometry_msgs/msg/PoseStamped` | [D-query] |
| TF | `/tf`, `/tf_static` | [D-query] |
| Joint naming | `follower_{l,r}_{joint_id}`; gripper is `finger_joint1` | [E] converter configs; [E] fake_hardware_node; [D-cmd] |
| Gripper units | metres of linear finger travel; command range -0.003 (closed, with squeeze) to 0.05 (open) | [D-cmd]; [D-msg] |
| Camera topics | `/cam_<name>/image_raw/compressed`, `sensor_msgs/msg/CompressedImage`, `format: "jpeg"` | [E] configs; [E] fake_hardware_node |
| Recording | ROS 2 bag in MCAP format, one `.mcap` per episode (`<session>/<NNNN>/<NNNN>_0.mcap` + `metadata.yaml`) | [D-collect] |
| Training format | LeRobotDataset **v3.0** via `mcap-convert`; LeRobot `~=0.5.1`. fps is auto-detected from the first camera topic (30 in all docs examples; 60 would carry through unless `--fps 30`). h264 / yuv420p video, 640×480 letterbox. `observation.state` / `action` are float32[14] for OpenYAM, alphabetical per arm (`left_finger_joint1, left_joint1..6, right_…`). Verified by running the converter (§4.2.2). | [E] `docs/data-conversion.md`; [E] `cli/convert.py`; [A] |
| Other controllers | `follower_{l,r}_jtc` (FollowJointTrajectory action), `follower_{l,r}_gains/set_gains` action, `/arms_resetter/reset` action; hardware interfaces `follower_{l,r}_hardware_interface` | [D-collect] / [D-metrics] screenshots |
| Web/rosbridge | `ws://<devbox>:9090` (rosbridge INFERRED), web app on `:3000` | [L] `docker-compose.yml` |
| Policy runtime | ROS 2 node `lerobot_inference` (package `lerobot_control`), 30 Hz; publishes absolute joint positions on the same `forward_position_controller/commands` topics | [E] `ros2/src/lerobot_control` |

---

## 1. ROS 2 interface

### 1.1 Distro, middleware, packaging

- ROS 2 **Jazzy**. Sources: [E] README badge "ROS2-Jazzy"; [E] `docker/inference/Dockerfile` L2; [E] smoke fixture `tests/smoke/fixtures/test-session/0001/metadata.yaml` (`ros_distro: jazzy`, `storage_identifier: mcap`, rosbag2 `version: 9`).
- Robot stack runs as the `ros2` container with `network_mode: host` and `privileged: true`, and mounts `/dev`, `/run/cameras`, `./config:/config` and `./data:/data` ([L] `docker-compose.yml` L18-L50).
- DDS:
  - Default RMW on the Devbox is Fast DDS. Setting `ENABLE_CYCLONEDDS=true` "switches RMW to CycloneDDS with peer discovery" ([L] `.env.config`).
  - Inference containers default to `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` and `CYCLONEDDS_URI=file:///workspace/configs/cyclonedds/single_pc.xml` ([E] `docker-compose.yml` L16-17).
  - "Both sides must use the same RMW" ([E] `docs/inference.md`).
  - `ROS_DOMAIN_ID`: "If unset, communication is restricted to localhost" ([L] `.env.config`).
- Web app talks to ROS through a WebSocket at `ROS_WS_ENDPOINT=ws://host.docker.internal:9090` ([L] `docker-compose.yml` L63 for webapps and L125 for telegraf; the `ros2` container uses `network_mode: host`). This is very likely `rosbridge_server`, though still INFERRED:
  - 9090 is rosbridge_server's default port.
  - The live topic list in [D-collect] screenshots shows `/client_count` and `/connected_clients`, which are the topics rosbridge_server publishes.
  - The protocol is presumably rosbridge v2 JSON (`op: subscribe/publish/call_service`), the only protocol rosbridge_server speaks. No Anvil source names the package or protocol.
  - What the web app subscribes to is NOT PUBLIC. The web-app panels show data that matches the metric topics in §1.2 (`/hardware_metric`, `/camera_metric`, `/can_metrics`, `/controller_metric`, `/quest_metrics`, `/quest_health_checks_status`, `/recording_status`, `/robot_description`); that the app reads these is INFERRED from screen content ([D-metrics] screenshots).
- Control is built on `ros2_control`: "Anvil's control stack is tightly integrated into `ros2_control`" ([D-ik]). Leader-follower runs in "a single-threaded, 500 Hz control loop built in C++ on top of the `ros2_control` framework" ([D-teleop]).

### 1.2 Topics

| Topic | Type | Dir (from user's view) | Rate | Frame / notes | Source |
|---|---|---|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | sub | 500 Hz | All follower joints. In leader-follower mode it also carries `leader_*` joints. position/velocity/effort filled. | [D-query]; [D-ik]; [E] `configs/mcap_converter/openarm_bimanual.yaml` L4-8; [E] `docs/inference.md` |
| `/follower_l_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | pub | Not specified (teleop rate NOT PUBLIC; policy publishes at 30 Hz) | `data` = absolute joint targets (rad) plus gripper (m). Ignored in leader-follower mode. | [D-cmd]; [D-ik]; [E] `configs/lerobot_control/inference_default.yaml` L103-113 |
| `/follower_r_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | pub | same | same | same |
| `/commanded_ee_left`, `/commanded_ee_right` | `CommandedEEPose` (custom) | pub | n/a | Pose in `header.frame_id` (typically `world`) of `follower_{l/r}_hand_tcp` plus `gripper` (m). Requires `commanded_ee: true` config. | [D-cmd]; [D-msg] |
| `/ee_pose_left`, `/ee_pose_right` | `CommandedEEPose` (doc links to that definition) | sub | NOT PUBLIC | Current TCP pose, always the `world` frame | [D-query] |
| `/quest_teleop/left_target_pose`, `/quest_teleop/right_target_pose` | `geometry_msgs/msg/PoseStamped` | sub | NOT PUBLIC (input is 90 Hz per controller) | Quest controller pose transformed into robot space. Only during Quest teleop. | [D-query]; [D-quest] |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | sub | n/a | | [D-query] |
| `/cam_<name>/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | sub | 60 fps default since v1.1.7 (inference config assumes 30) | `format: "jpeg"` | [E] configs; [D-rel] v1.1.7 |
| `MotorStatus` (topic name NOT PUBLIC) | custom `MotorStatus` | sub | NOT PUBLIC | per-motor status, temperatures, raw CAN values | [D-msg] |
| `/monitor/obs_state`, `/monitor/raw_output`, `/monitor/control_cmd` | `std_msgs/msg/Float64MultiArray` | published by the inference node when `monitor_enable:=true` | 30 Hz | debug only | [E] `inference_node.py` L480-482 |
| `/eval/follower_{l,r}_forward_position_controller/commands`, `/eval/episode_ack` | Float64MultiArray / String | offline eval only | | | [E] `configs/lerobot_control/inference_eval.yaml`; [E] `eval_recorder_node.py` L169 |

**Full live topic list (OpenARM bimanual + Quest, 4 cameras, web app ~v1.0-1.1).** Transcribed from the "Recording Topics" screenshot in [D-collect] (`session_homepage.png`, "64 topics"; a later screenshot shows "66 topics"). Message types are not shown in the UI; where given below they are INFERRED from standard ROS 2 conventions.

```
/arms_resetter/reset/_action/feedback
/arms_resetter/reset/_action/status
/cam_{chest,waist,wrist_l,wrist_r}/camera_info
/cam_{chest,waist,wrist_l,wrist_r}/image_raw
/cam_{chest,waist,wrist_l,wrist_r}/image_raw/compressed
/cam_{chest,waist,wrist_l,wrist_r}/image_raw/compressedDepth
/cam_{chest,waist,wrist_l,wrist_r}/image_raw/theora
/cam_{chest,waist,wrist_l,wrist_r}/image_raw/zstd
/camera_metric
/can_metrics
/client_count
/connected_clients
/controller_manager/activity
/controller_manager/introspection_data/{full,names,values}
/controller_manager/statistics/{full,names,values}
/controller_metric
/diagnostics
/follower_{l,r}_forward_position_controller/commands
/follower_{l,r}_forward_position_controller/transition_event
/follower_{l,r}_gains/set_gains/_action/feedback
/follower_{l,r}_gains/set_gains/_action/status
/follower_{l,r}_jtc/follow_joint_trajectory/_action/feedback
/follower_{l,r}_jtc/follow_joint_trajectory/_action/status
/hardware_metric
/joint_states
/parameter_events
/quest_health_checks_status
/quest_metrics
/quest_teleop/left_controller_pose
/quest_teleop/right_controller_pose
/recording_status
/robot_description
/rosout
/tf
/tf_static
/topics
```

Notes on this list:

- `/ee_pose_*`, `/commanded_ee_*` and `/quest_teleop/*_target_pose` are documented in [D-query]/[D-cmd] but do not appear in this older list. They were probably added in later releases (INFERRED).
- The `compressedDepth`, `theora` and `zstd` sub-topics are standard `image_transport` plugin outputs, not a depth camera (INFERRED).

Actions visible from `_action/*` topics (types INFERRED):

- `/follower_{l,r}_jtc/follow_joint_trajectory`: ros2_control `joint_trajectory_controller`, so `control_msgs/action/FollowJointTrajectory`.
- `/follower_{l,r}_gains/set_gains`: custom, used for runtime gain changes.
- `/arms_resetter/reset`: custom, presumably homing/reset.

Services: none are documented. Homing, dehoming, pause and e-stop "can be triggered programmatically" ([D-rel] v1.1.19), but the exact interface is NOT PUBLIC.

### 1.3 Controllers

- Command topic names follow the ros2_control `forward_command_controller` convention `/<controller>/commands`. That gives controller names **`follower_l_forward_position_controller`** and **`follower_r_forward_position_controller`** (INFERRED from topic names in [D-cmd]). One controller per arm covers the arm joints and the gripper together; the gripper is the last element ([D-cmd]).
- A JointTrajectoryController per arm also exists: **`follower_l_jtc` / `follower_r_jtc`**, with action `/follower_{l,r}_jtc/follow_joint_trajectory` ([D-collect] screenshot topic list).
  - Its use (e.g. homing) and whether it is active at the same time as the forward controller are NOT PUBLIC.
  - `/follower_l_forward_position_controller/transition_event` confirms the forward controller is a ros2_control lifecycle controller (same screenshot).
- Hardware interfaces: `follower_l_hardware_interface (follower_l)` and `follower_r_hardware_interface (follower_r)`, at "500 read fps / 500 write fps" ([D-metrics] Arm Controls screenshot).
- No separate gripper controller or gripper action is visible.
- `control_mode` values in [L] configs:
  - `follower_arms_forward_position_control`: Quest teleop and inference.
  - `leader_follower_arms_teleop`: leader-follower.
- Low-level law: "Anvil's robots use the MIT-mode control law to implement joint-space impedance control" ([D-gains]). Gravity compensation is a feed-forward torque ([D-ik]).
- Controller YAML params: the internal `ros2_control` controller YAML is NOT PUBLIC. The user-facing arm config is in [L] `config/*.yaml`. Literal OpenYAM bimanual Quest config, from [L] `config/openyam_quest_teleop.yaml`:

```yaml
arm_type: openyam
control_mode: follower_arms_forward_position_control
arms:
  follower_l:
    can_interface_name: follower_l
    vr_controller: left
    torque_scaling: [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0]
    home_positions: [
      0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
      0.0, 0.437, 0.437, -0.349, 0.0, 0.0, 0.022,
      0.0, 0.55, 0.573, 0.2, 0.0, 0.0, 0.044]
    homing_kp: [10.0, 10.0, 10.0, 5.0, 5.0, 5.0, 5.0]
    homing_kd: [1.0, 1.0, 1.0, 0.5, 0.5, 0.5, 0.1]
    teleop_kp: [40.0, 65.0, 65.0, 25.0, 12.0, 12.0, 0.1]
    teleop_kd: [3.0, 4.5, 4.5, 0.7, 0.2, 0.2, 0.04]
    gripper_feedforward_torque: 0.8
    gripper_error_threshold: 0.003
    velocity_limit_approach: 1
  follower_r:   # identical except
    can_interface_name: follower_r
    vr_controller: right
```

Other OpenYAM configs in [L] `config/`, with what they differ in:

- `openyam_inference.yaml`: same gains, no `vr_controller` or `velocity_limit_approach`.
- `openyam_inference_single_{left,right}.yaml`
- `openyam_quest_teleop_single_{left,right}.yaml`
- `openyam_leader_follower_teleop.yaml`
  - Arms `leader_l`, `leader_r`, `follower_l`, `follower_r`.
  - Leader `teleop_kp/kd` are all 0.
  - Follower `teleop_kp: [120,120,120,25,12,12,0.1]`, `teleop_kd: [3,3,3,0.7,0.2,0.2,0.04]`, `gripper_error_threshold: 0.005`.
- `openyam_leader_follower_single_{left,right}.yaml`
- `openyam_leader_only.yaml`

Each array has 7 values: J1..J6 plus the gripper. The docs say "first value is J1, second value is J2, etc." and the last value is the gripper ([D-gains]). OpenARM arrays have 8 values ([L] `openarm_quest_teleop.yaml`). The OpenARM-only Cartesian-command config adds `commanded_ee: true` ([L] `openarm_quest_teleop_commanded_ee.yaml` L48). No `openyam_*_commanded_ee.yaml` exists at [L] HEAD, so Cartesian command on OpenYAM is NOT PUBLIC.

Selected via `ARMS_CONTROL_CONFIG_FILE=<file>` in `~/anvil-loader/.env.config` ([L] `.env.config`; [D-start]). Other env knobs ([L] `.env.config`):

- `ENABLE_VR_TELEOP=true`
- `TELEOP_POSITION_SCALE=1.0`
- `ENABLE_CYCLONEDDS`, `CYCLONEDDS_PEER_IP`, `CYCLONEDDS_*` tuning
- `ROS_DOMAIN_ID`

### 1.4 Launch files

The robot-stack launch files are NOT PUBLIC; the stack is started with `docker compose up` in `~/anvil-loader` ([D-start]). The only public launch file is the policy runner, [E] `ros2/src/lerobot_control/launch/inference.launch.py`:

- Node `package="lerobot_control"`, `executable="inference_node"`, `name="lerobot_inference"`.
- Launch args and defaults:
  - `model_path` (`""`)
  - `config_file` (`""`)
  - `device` (`cuda`)
  - `control_frequency` (`30.0`)
  - `deterministic` (`false`)
  - `deterministic_seed` (`42`)
  - `echo_topic_only` (`false`)
  - `debug` (`false`)
  - `debug_image_dir` (`""`)
  - `monitor_enable` (`false`)

### 1.5 Namespaces and left/right

- There are no ROS namespaces. Left and right are encoded in name prefixes:
  - `follower_l_` / `follower_r_` for joints, controllers and TCP frames.
  - `leader_l_` / `leader_r_` for leader joints.
  - `_left` / `_right` for EE topics.
  - Docs: "`{left/right}` (or `{l/r}`) indicates that two such topics … exist" ([D-tech]).
- CAN interface names match the arm keys: `follower_l`, `follower_r`, `leader_l`, `leader_r` ([L] configs `can_interface_name`; [O] `scripts/setup_can.sh`, README L74 `setup_can.sh leader_l leader_r follower_l follower_r`).
- Devbox 2.0 auto-assigns L/R for arms shipped after 2026-08-26. The assignment can be swapped on the web app "robot" page and persists ([D-yam-setup]).

### 1.6 Custom message definitions (literal, from [D-msg])

```
# CommandedEEPose.msg
# End-effector command: target pose + gripper opening.
# Pose is expressed in `header.frame_id` (typically "world").
# `gripper` is the target gripper joint position in metres,
# gripper range is [-0.003, 0.05].
std_msgs/Header header
geometry_msgs/Pose pose
float64 gripper
```

The ROS package name for these messages is NOT PUBLIC. Docs: "You can work with these trivially by re-defining them in your own code" ([D-msg]).

```
# MotorStatus (verbatim fields)
std_msgs/Header header
string[] name            # Motor name (corresponding to URDF/JointState name)
uint8[] can_id           # Controller ID (Feedback Frame: MST_ID)
uint8[] status_code      # ERR field: 0 Disabled, 1 Enabled, 8 Overvoltage, 9 Undervoltage,
                         # 10 Overcurrent, 11 MOSFET Overheating, 12 Motor Coil Overheating,
                         # 13 Communication Loss (Watchdog Timeout), 14 Overload
uint8[] temp_mos         # °C
uint8[] temp_rotor       # °C
uint16[] position_raw    # 16 bit
uint16[] velocity_raw    # 12 bit
uint16[] torque_raw      # 12 bit
```

The status codes match the Damiao feedback frame (INFERRED from field naming such as `MST_ID`, `T_MOS`, `T_Rotor` together with [D-grip]'s Damiao motor statement).

---

## 2. Joints, URDF, frames

### 2.1 Joint names

| Arm | Joint names (ROS) | Source |
|---|---|---|
| Left follower | `follower_l_joint1` … `follower_l_joint6`, `follower_l_finger_joint1` | Pattern `{source}_{arm}_{joint_id}`: [E] `configs/mcap_converter/openarm_bimanual.yaml` L20-25. Gripper is "J7 for OpenYAM, aka `finger_joint1`": [D-cmd]. Joint ids 1-6: INFERRED from "starts at the first joint (J1 aka `joint1`) and follows the arm naturally" [D-cmd] and the 7-element OpenYAM gain arrays [L]. |
| Right follower | `follower_r_joint1` … `follower_r_joint6`, `follower_r_finger_joint1` | same |
| Leader arms (leader-follower mode only) | `leader_l_*`, `leader_r_*`, on the same `/joint_states` | [E] `openarm_bimanual.yaml` L4-8, L20-35 |

For comparison, OpenARM uses `joint1..joint7` + `finger_joint1` (8 per arm) ([E] converter `joint_order`; [E] `fake_hardware_node.py` L95-112).

**Second finger, `finger_joint2`.** Anvil sources say nothing about a mimic second finger on OpenYAM (NOT PUBLIC). The Enactic-derived OpenARM URDF in Anvil's `openarm` repo has `openarm_left_finger_joint2` as a prismatic `<mimic joint="openarm_left_finger_joint1"/>` with limits 0.0..0.044 ([O] `urdf/openarm_bimanual.urdf` L548-561). Every Anvil config, the converter and the inference node use only `finger_joint1`, so a simulator only has to publish and accept `finger_joint1`. Whether the real `/joint_states` also lists `finger_joint2` is NOT PUBLIC.

### 2.2 Joint ordering (critical)

- **Command order** (`Float64MultiArray.data`): `[joint1, joint2, joint3, joint4, joint5, joint6, finger_joint1]` for OpenYAM. Docs: "the order of joints used when sending commands starts at the first joint (J1 aka `joint1`) and follows the arm naturally, ending with the gripper (J8 for OpenARM, J7 for OpenYAM, aka `finger_joint1` in both cases)" ([D-cmd]).
- **`/joint_states` order is different.** Docs: "This is **different** from the order in which joint state is received when querying the [/joint_states] topic" ([D-cmd]). The exact real order is NOT PUBLIC.
  - Anvil's own tooling assumes alphabetical order within each arm: `finger_joint1, joint1, …`. The converter sorts by joint id string ([E] `core/extractor.py` L294-302). The inference config's `model_joint_order` lists `finger_joint1` first ([E] `inference_default.yaml` L62-83). The fake-hardware node publishes `follower_l_finger_joint1, follower_l_joint1..7, follower_r_finger_joint1, follower_r_joint1..7` ([E] `fake_hardware_node.py` L95-112).
  - Alphabetical publishing on the real robot is INFERRED. Consumers should always index by name.

### 2.3 Units and gripper representation

- Arm joints: radians (from `JointState` convention; [E] `action_limiter.py` L33 "radians").
- Gripper `finger_joint1`: **metres, linear**. Command range **-0.003 (fully closed, with squeeze force) to 0.05 (fully open)** ([D-cmd]). `CommandedEEPose.gripper` uses the same range ([D-msg]).
- Gripper motor mapping, when bypassing Anvil's stack: "The motor is at 0° (0 rad) fully closed (0mm), and −163.8° (−2.858 rad) fully open (110mm)" ([D-grip]).
  - INFERRED: `finger_joint1` is per-finger travel, so 0.05 m per finger is roughly 100-110 mm total opening.
- Gripper force control: `gripper_feedforward_torque` (Nm, max closing torque, default 0.8, keep ≤ 3 Nm) and `gripper_error_threshold` (m; within this error the torque ramps down) ([D-grip]; [L]).
  - Gripper `teleop_kp`/`teleop_kd` are tiny (0.1 / 0.04) "by design" ([D-gains]).

### 2.4 Home pose

[L] `openyam_*.yaml` `home_positions` holds 3 rows of 7 values (J1..J6, gripper):

```
row 0: 0.0, 0.0,   0.0,   0.0,    0.0, 0.0, 0.0
row 1: 0.0, 0.437, 0.437, -0.349, 0.0, 0.0, 0.022
row 2: 0.0, 0.55,  0.573, 0.2,    0.0, 0.0, 0.044
```

- INFERRED: these are sequential homing waypoints from zero to the final ready pose, row 2 (the third row; CONTRACT.md counts from 1 and calls it row 3): `[0, 0.55, 0.573, 0.2, 0, 0, 0.044]`. The basis for this reading:
  - The OpenARM configs use 7 rows that end in the ready pose ([L] `openarm_quest_teleop.yaml` L12-19).
  - Docs describe "homing" to a ready pose and a "dehoming" that runs "the reverse of their homing motion, to safely return to zero" ([D-rel] v1.1.19).
- Left and right arms use identical home values ([L]).
- The robot homes on `docker compose up` ([D-start]). The Quest **Y** button re-homes ([D-control]).

### 2.5 Joint limits

- OpenYAM joint limits are NOT PUBLIC. `anvil-robotics/OpenYAM_description` contains only `README.md`: "URDF/xacro description files for the OpenYAM robot system. (Coming Soon)" ([Y] HEAD `db94155`).
- For reference only (not Anvil-confirmed), the upstream i2RT YAM URDF [I] `i2rt/robot_models/arm/yam/v1/yam.urdf` has:
  - `joint1` -2.61799..3.14159
  - `joint2` 0..3.66519
  - `joint3` 0..3.14159
  - `joint4` -1.69297..1.5708
  - `joint5` -1.5708..1.5708
  - `joint6` -2.0944..2.0944
  - `joint7`/`joint8` prismatic fingers -0.04695..0
  - Base link `base`; the gripper link is `gripper`.
- The Anvil OpenYAM home pose falls within these ranges. That is consistent with shared kinematics but does not prove it (INFERRED).

### 2.6 URDF / TF frames

- URDF location: NOT PUBLIC. It is inside the closed `ros2` image; a `robot-meshes` Docker volume is shared between the `ros2` and `webapps` containers ([L] `docker-compose.yml`).
- Frames named in docs:
  - `world`: the frame of `/ee_pose_*` and the default frame of `/commanded_ee_*`.
  - `follower_l_hand_tcp`, `follower_r_hand_tcp`: the EE/TCP frames used for `/ee_pose_*`, `/quest_teleop/*_target_pose` and `/commanded_ee_*` ([D-query]; [D-cmd]).
- The world-frame illustrations are for OpenARM ([D-query]). The OpenYAM `world` origin and base-link names are NOT PUBLIC.
- `/tf_static` contents from the Foxglove screenshots in [D-cmd]/[D-query] (OpenARM bimanual, 7 transforms):
  - `child_frame_id`s: `follower_body_link0`, `follower_l_link0`, `follower_l_hand`, `follower_l_hand_tcp`, `follower_r_link0`, `follower_r_hand`, `follower_r_hand_tcp`.
  - `follower_{l,r}_hand → follower_{l,r}_hand_tcp` is a translation of (0, 0, 0.08) m with identity rotation.
  - `world` is the root frame drawn at the base of the body.
  - For OpenYAM, arm frames `follower_{l,r}_link0` / `_hand` / `_hand_tcp` are INFERRED by analogy. The same docs page claims the same code paths, and the TCP frame names are stated for both robots ([D-cmd]).
- Upstream Enactic naming is `openarm_left_hand_tcp` ([O] `urdf/openarm_bimanual.urdf`). Anvil replaces the prefix with `follower_l_` (INFERRED).
- The fake hardware stub uses `JointState.header.frame_id = "base_link"` and image `frame_id = "camera_link"` ([E] `fake_hardware_node.py`). These are test values, not confirmed real frames.

---

## 3. Hardware rates and cameras

| Item | Value | Source |
|---|---|---|
| Control loop | 500 Hz over standard CAN; 1 kHz over CAN-FD (Anvil column of the OpenYAM table) | [D-yam] |
| Control loop (docs elsewhere) | "Anvil's robot control loop runs at 500Hz, sending data and getting information from every motor on each arm" | [D-metrics] |
| Marketing | "1kHz robot controllers", "500hz high speed ROS2 controls", "500-1000hz communication buss" | [S-devbox]; [S-home] |
| CAN topology | One dedicated CAN bus per arm; all buses go to "a single real-time control loop". Devbox 2.0 uses a PCIe CAN card ("dedicated line per arm", "USB out of the loop, PREEMPT_RT capable"); Devbox 1.0 used USB CAN adapters | [D-ik]; [D-devbox2] |
| CAN bitrate | Gripper motor: 1 Mbps. Anvil's openarm tools also set 1 Mbps on `follower_l` etc. Arm-joint bitrate for OpenYAM NOT PUBLIC | [D-grip]; [O] `scripts/setup_can.sh` L9, L30 |
| Motor modes | "MIT / POS" (OpenYAM) | [D-yam] |
| `/joint_states` rate | 500 Hz | [E] `docs/inference.md`; [E] `fake_hardware_node.py` L83 |
| Quest pose input | 90 Hz per controller (180 poses/s total) | [D-quest] |
| Policy loop | 30 Hz default | [E] `inference.launch.py` |

Cameras (Anvil 60 FPS Camera Module, [D-cam]):

- Imager: Sony IMX678. Connection: USB 2.0 screw-lock. Encoding options: MJPEG (recommended) or YUV422.
- Modes: 1080p60, 720p60 ("recommended"), 480p60, 4K30.
- Default framerate is 60 FPS since v1.1.7 ([D-rel]). Camera configuration moved from `.env.config` to the Web App in v1.2.3 ([D-rel]).
- Lenses:
  - Fisheye: 186° dFOV, 149° hFOV, 88° vFOV.
  - Pseudo-fisheye: 151° / 133° / 78°.
  - Standard: 92° / 82° / 57°.
- Depth: none. The spec is an RGB UVC camera and lists no depth (INFERRED). The separate "Dream Labs Kit" OpenYAM variant ships Intel RealSense D405 cameras instead ([D-dream]).
- Placement: one camera module per arm, mounted on the gripper ([S-yamkit] "1x 60-fps camera module per arm"; [D-grip-prod] camera mount on gripper). The bimanual bracket has a camera bar with "the camera mount at the top of the bar" ([D-yam-setup]). The 3-camera kit is therefore INFERRED to be 2 wrist cameras plus 1 scene/top camera.
- ROS topic and camera names:
  - Published only for OpenARM (4 cameras): `/cam_waist/image_raw/compressed` → `waist`, `/cam_chest/image_raw/compressed` → `chest`, `/cam_wrist_l/image_raw/compressed` → `wrist_l`, `/cam_wrist_r/image_raw/compressed` → `wrist_r` ([E] all converter and inference configs; [E] `fake_hardware_node.py` L59-64).
  - OpenYAM wrist topics are presumably `/cam_wrist_l/…` and `/cam_wrist_r/…` (INFERRED).
  - **The OpenYAM top/scene camera topic name is NOT PUBLIC.** It may be one of `cam_waist`/`cam_chest` or a new name.
  - The OpenYAM docs photo (`setting-up-the-anvil-openyam`, image "The image shows a robotic arm setup…") shows one camera at the top of a vertical extrusion mast between the two arm bases, looking down and forward, plus one camera on each gripper.
  - On OpenARM, `cam_chest` is mounted on the torso column above the shoulders (sees both arms) and `cam_waist` is lower, facing forward ([D-metrics] camera screenshot).
  - Simulator recommendation (INFERRED, not a fact): make the name configurable and default to `cam_chest`, the closest OpenARM analogue of a mast-top camera seeing both arms. Confirm on a real Devbox with `ros2 topic list | grep cam_`.
- Messages: `sensor_msgs/msg/CompressedImage`, `format: "jpeg"` ([E] fake hardware; [E] `image_worker.py` L62-63 subscribes with `qos_profile_sensor_data`). Native camera resolution on the robot topic is user-configurable.
  - Default until v1.2.3: `CAMERA_WIDTH=1920`, `CAMERA_HEIGHT=1080`, `CAMERA_FPS=60` (it was 30 in v1.0.0, then 60 from v1.1.7, commit `11b6b6e`). Camera settings were removed from `.env.config` in v1.2.3 (commit `4e5a812`) and moved to the web app ([L] git history of `.env.config`).
  - The converter docs mention "1920×1080 source cameras" ([E] `docs/data-conversion.md`).
  - Each camera also publishes `/cam_<name>/image_raw` (raw) and `/cam_<name>/camera_info` ([D-collect] topic list).
  - Web-app camera screenshots show 30 fps per camera on an older build ([D-metrics]).
- Health metrics shown in the web app: per-motor status, position, MOSFET/rotor temperature, CAN Tx/Rx FPS; camera fps and dropped frames; Quest pose rate ([D-metrics]).

---

## 4. Recording and dataset format

### 4.1 Recording

- Episodes are recorded as ROS 2 bags in **MCAP** through the Anvil Web App (`localhost:3000`). A session holds many episodes. Quest **A** starts an episode in the pinned session and **B** stops it ([D-collect]; [D-control]).
- On-disk layout: `~/anvil-loader/data/recordings/<session>/<NNNN>/<NNNN>_0.mcap` + `metadata.yaml` ([D-collect]). The smoke fixtures show `metadata.yaml` is the rosbag2 `rosbag2_bagfile_information` (version 9, `storage_identifier: mcap`, `ros_distro: jazzy`), plus a `metadata.json` like `{"version": 1, "status": "success", "note": null, "duration": 4}` ([E] `tests/smoke/fixtures/test-session/0001/`).
- "Some basic list of topics gets into every episode by default" ([D-rel] v1.1.19).
  - Sessions are created with a ROS-topic checklist that defaults to all topics, which was 64 topics on the OpenARM screenshot in §1.2 ([D-collect]).
  - So a real MCAP typically holds raw `image_raw` streams as well as `/compressed`, `/tf`, `/joint_states`, the commands, the metrics topics, etc. (INFERRED from the select-all default).
  - The current-release default list for OpenYAM is NOT PUBLIC.
- In Quest mode the recorded action source is the command topics `/follower_{l,r}_forward_position_controller/commands`. In leader-follower mode the leader joints in `/joint_states` are the action ([E] converter configs).
- Replay buffer: the last 2 minutes are always buffered ([D-replay]).
- Recording does not produce LeRobot directly. The LeRobot dataset is created offline by `mcap-convert` ([E] README; [D-train]). The Devbox shop page claims "MCAP and LeRobot format data collection tools" ([S-devbox]).

### 4.2 Converter (`mcap-convert`, package `mcap_converter`)

- Output format: **LeRobotDataset v3.0** ([E] `docs/data-conversion.md`; [E] `core/writer.py` L131 "Write data to LeRobot v3.0 format dataset"; [D-train]). The LeRobot library pin is `lerobot~=0.5.1` ([E] `packages/anvil_eval/pyproject.toml` L25; README "LeRobot-v0.5.1").
- Required gate: run `mcap-valid -i <session>` first; it writes `<session>/mcap_valid_reports/report.{json,md}` ([E] docs).
- Flags ([E] `docs/data-conversion.md`; [E] `cli/convert.py` L745-770):
  - `--fps` defaults to auto: the detected rate snapped to `[15,20,24,25,30,50,60]` ([E] `core/reader.py` L10-18). It "must not exceed source FPS". The docs example uses `--fps 30` and the writer default is `fps: int = 30`.
  - `--vcodec`: `h264` (default), `hevc`, `libsvtav1`.
  - `--robot-type`: `anvil_openarm` (default) or **`anvil_yam`**.
  - `--task` default `manipulation`.
- Published configs are all OpenARM:
  - `configs/mcap_converter/openarm_bimanual.yaml`
  - `openarm_bimanual_quest.yaml`
  - `openarm_bimanual_quest_16x9.yaml` (480×270)
  - `openarm_single_quest.yaml`
  - `openarm_single_quest_afo.yaml`
  - **No OpenYAM converter config is public.** For OpenYAM the `action_topics.*.joint_order` would be `["joint1",…,"joint6","finger_joint1"]` (INFERRED).
- Feature mapping rules ([E] `openarm_bimanual_quest.yaml`; [E] `core/writer.py` L297-405; [E] `core/extractor.py`):
  - `observation.state` comes from follower `position`. `observation.velocity` and `observation.effort` are optional (`observation_feature_mapping.others`, off by default since anvil-embodied-ai PR 36).
  - `action` comes from command topics (Quest) or leader positions (leader-follower). In AFO mode, `action[t] = observation.state[t+n]` with n=10.
  - Within an arm, joints are sorted by string (`finger_joint1` before `joint1`). Arms are concatenated in sorted key order (`left`, then `right`). Names get the arm prefix (`left_…`, `right_…`).
  - `observation.images.<name>`: `dtype: "video"`, `shape: (3, H, W)`, `names: ["channel","height","width"]`. Frames are resized with aspect-preserving letterbox to `image_resolution` (default `[640, 480]`) ([E] `utils/image_utils.py` L138-165).
  - All vector features: `dtype: "float32"`.
  - Idle-arm action gaps are forward-filled (anvil-embodied-ai PR 34, [E] PR list).

#### 4.2.1 Smoke fixtures (the only public real-format MCAPs)

The five fixtures in [E] `tests/smoke/fixtures/test-session/000{1..5}/000N_0.mcap` were decoded with `mcap` + `mcap-ros2-support` ([A] `artifacts/fixtures_decoded.txt`).

- They are synthetic stubs: single right arm, OpenARM 8 joints, 4×4 px JPEGs, 120 messages per topic, 30 Hz, 3.97 s each.
- They show the record layout but not real rates. The real `/joint_states` runs at 500 Hz, and the real Quest commands are published at a rate that is NOT PUBLIC.

| Topic | Type | n / rate | First message |
|---|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | 120 / 30 Hz | `name = [follower_r_finger_joint1, follower_r_joint1 … follower_r_joint7]` (finger first, alphabetical); position/velocity/effort each len 8; `header.frame_id=''`; stamp 0 |
| `/follower_r_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | 120 / 30 Hz | `layout.dim = []`, `data_offset = 0`; `data` len 8 in **controller order** (joint1..joint7, finger last). Positions `[0.10..0.17]` are re-used, which demonstrates the reorder in the converted dataset below. |
| `/cam_waist/image_raw/compressed`, `/cam_wrist_r/image_raw/compressed`, `/cam_chest/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | 120 / 30 Hz each | `format: "jpeg"`, `header.frame_id: ''`, 4×4 px |

The directory metadata matches what a real recording produces: rosbag2 `metadata.yaml` (`version: 9`, `storage_identifier: mcap`, `ros_distro: jazzy`) plus `metadata.json`.

#### 4.2.2 Actual `mcap-convert` runs (executed 2026-11-11)

Setup:

- Environment: a scratch Python 3.12 venv with `lerobot==0.5.1` (CPU torch 2.10); editable `mcap_converter` + `anvil_shared` from [E] @ `5d1c8eb`.
- Run 1 (real fixture, official config):
  ```
  mcap-valid -i raw/test-session
  mcap-convert -i raw/test-session \
    --config configs/mcap_converter/openarm_single_quest.yaml \
    --output-path out/openarm_single_quest --robot-type anvil_yam --task "pick block"
  ```
  - Result: rc=0, 5 episodes, 595 frames.
  - Output `meta/info.json` copied to [A] `artifacts/info.openarm_single_quest.fixture.json`.
- Run 2 (OpenYAM-shaped synthetic data):
  - Data generated by [A] `artifacts/gen_openyam_synth.py`: bimanual, 6 joints + `finger_joint1` per arm, `/joint_states` at 500 Hz in natural order (joint1..6, finger), commands at 100 Hz, 3 cameras `cam_wrist_l`, `cam_wrist_r`, `cam_top` at 640×480 / 30 Hz.
  - Converted with [A] `artifacts/openyam_bimanual_quest.SYNTH.yaml`, a straight 7-joint adaptation of `openarm_bimanual_quest.yaml`. **There is no official OpenYAM converter config.** The only YAM hook is `--robot-type anvil_yam` ([E] `cli/convert.py` L745-746).
  - Result: rc=0, 3 episodes, 270 frames.
  - Output `info.json` saved to [A] `artifacts/info.openyam_bimanual.SYNTHETIC.json`.

Verified facts from these runs. These are converter behaviour, not assumptions:

- `codebase_version: "v3.0"`, `chunks_size: 1000`, `data_files_size_in_mb: 100`, `video_files_size_in_mb: 200`.
- `data_path: "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet"`, `video_path: "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4"`.
- `splits: {"train": "0:N"}`.
- `robot_type` is whatever `--robot-type` gives: `anvil_openarm` by default, or `anvil_yam`.
- `fps`: auto-detected from the **first camera topic's** message rate in the MCAP summary, snapped to {15, 20, 24, 25, 30, 50, 60}, using the minimum across episodes. `--fps` may only lower it ([E] `cli/convert.py` L904-941). Both runs got 30 because the cameras were at 30 Hz. **With the real 60 fps cameras the default output would be `fps: 60` unless `--fps 30` is passed (INFERRED from that code).**
- Video features:
  - `dtype "video"`, `shape [3, 480, 640]`, `names ["channel","height","width"]`.
  - `info: video.codec "h264"`, `video.pix_fmt "yuv420p"`, `video.fps 30`, `video.channels 3`, `video.is_depth_map false`, `has_audio false`.
  - Frames are letterboxed to `image_resolution` (default [640, 480]).
- Vector features: `observation.state` and `action` are `float32`; `timestamp` is `float32[1]`; `frame_index`, `episode_index`, `index`, `task_index` are `int64[1]` (all with `names: null`).
- **Joint order inside the vectors is alphabetical per arm: `finger_joint1` first.** Arms are concatenated left then right, and names are prefixed `left_`/`right_`.
  - The order does not depend on the `/joint_states` message order. Run 2 published joint1..6 then the finger, and the output was still finger-first.
  - So a simulator may publish `/joint_states` in any order. Datasets come out identical as long as the names match.
  - The converter reorders `action` from the controller order given in `action_topics.*.joint_order` (finger last) into this canonical order.
  - Evidence from run 1, row 0: `observation.state = [0.10, 0.11, …, 0.17]` from `/joint_states` (finger first), while `action = [0.17, 0.10, …, 0.16]`. The last command element (finger) moved to index 0.
  - `model_joint_order` in the inference config therefore lists `finger_joint1` first, and the inference node reorders back to controller order before publishing.
- Task handling: `--task` (default `"manipulation"`) is written to `meta/tasks.parquet` (`[{task_index: 0, task: "pick block"}]`). Each episode's `tasks` list holds that one string.
- `meta/stats.json` holds per-feature `min, max, mean, std, count, q01, q10, q50, q90, q99`.
- `meta/episodes/chunk-000/file-000.parquet` has per-episode `length`, data/video chunk and file indices, and `from_timestamp`/`to_timestamp` per video key.
- A `conversion_config.yaml` copy is written next to `meta/`.
- Frame count is about duration × fps, minus edge frames trimmed by the aligner (119 of 120 per fixture episode).

OpenYAM bimanual `info.json` features. Values are verbatim from run 2, with the per-video `info` blocks collapsed. Camera key names depend on `camera_topic_mapping`; `top` is a placeholder for the unknown scene-camera name.

```json
"codebase_version": "v3.0", "robot_type": "anvil_yam", "fps": 30,
"features": {
  "observation.images.wrist_l": {"dtype": "video", "shape": [3, 480, 640], "names": ["channel", "height", "width"], "info": {"video.height": 480, "video.width": 640, "video.codec": "h264", "video.pix_fmt": "yuv420p", "video.is_depth_map": false, "video.fps": 30, "video.channels": 3, "has_audio": false}},
  "observation.images.wrist_r": { "...same..." },
  "observation.images.top":     { "...same..." },
  "observation.state": {"dtype": "float32", "shape": [14], "names": [
      "left_finger_joint1", "left_joint1", "left_joint2", "left_joint3", "left_joint4", "left_joint5", "left_joint6",
      "right_finger_joint1", "right_joint1", "right_joint2", "right_joint3", "right_joint4", "right_joint5", "right_joint6"]},
  "action": {"dtype": "float32", "shape": [14], "names": ["<identical to observation.state>"]},
  "timestamp": {"dtype": "float32", "shape": [1], "names": null},
  "frame_index": {"dtype": "int64", "shape": [1], "names": null},
  "episode_index": {"dtype": "int64", "shape": [1], "names": null},
  "index": {"dtype": "int64", "shape": [1], "names": null},
  "task_index": {"dtype": "int64", "shape": [1], "names": null}
}
```

For OpenARM bimanual the documented shape is `[16]` ([E] converter config "Quick Reference").

Other CLIs in the package: `mcap-valid`, `dataset-valid`, `mcap-to-video`, `merge-datasets`, `hf-upload`, `dataset-viz` (Rerun) ([E] `docs/data-conversion.md`, `docs/dataset-viz.md`).

---

## 5. Policies: training and running

### 5.1 Training (`anvil-trainer`, wraps `lerobot-train`) ([E] `docs/training.md`)

- Policies (`--policy.type`):
  - `act`, `diffusion`: base install.
  - `smolvla`: `--extra smolvla`.
  - `pi0`, `pi05`: `--extra pi`.
- Defaults:
  - `--steps=100000`, `--batch_size=8`
  - `--split-ratio=8,1,1`
  - `--backbone=resnet18` (ACT/Diffusion)
  - Auto-set: `--dataset.repo_id=local`, `--eval_freq=0`, `--policy.push_to_hub=false`
  - Output to `model_zoo/<dataset>/<job_name>/`
- Action types (`--action-type`, persisted to `anvil_config.json` in the checkpoint; inference inverts them automatically):
  - `absolute` (default): raw joint positions.
  - `delta_obs_t`: Δ[k] = action[t+k] − obs_state[t].
  - `delta_sequential`: Δ[0] = action[0] − obs[t]; Δ[k] = action[k] − action[k−1].
  - `--delta-exclude-joints=finger_joint1` keeps the gripper absolute.
- ACT `chunk_size` defaults to 100 (50 suggested for fine tasks). `n_action_steps` is an inference-time setting.
- Normalization: ACT/VLA use `ACTION: MEAN_STD`, Diffusion uses `MIN_MAX`, `VISUAL: IDENTITY`. Pi0.5's default `QUANTILE10` needs q01/q99 stats, which converted datasets lack.
- Observation exclusion: `--exclude-observs=images.wrist_r,velocity,effort`.
- Devbox 2.0 with an RTX 5060 Ti 16GB: "Train ACT and Diffusion Policy, and run inference on those plus Pi 0.5" ([D-devbox2]).

### 5.2 Inference node (`lerobot_control/inference_node.py`, ROS 2 Jazzy)

- Run with `scripts/run_inference.sh` (Docker image `ghcr.io/anvil-robotics/lerobot-inference:${IMAGE_TAG:-latest}`, [E] `docker-compose.yml` L3). The policy can run on the Devbox (single-PC) or on a separate GPU PC over CycloneDDS ([E] `docs/inference.md`; [D-deploy]).
- Devbox side ([D-deploy]):
  - `ENABLE_CYCLONEDDS=true`
  - `CYCLONEDDS_PEER_IP=<gpu ip>`
  - Same `ROS_DOMAIN_ID` on both machines
  - `ENABLE_VR_TELEOP=false`
  - `ARMS_CONTROL_CONFIG_FILE=openarm_inference.yaml`; `openyam_inference.yaml` exists in [L].
- Subscribes:
  - `joint_state_topic: "/joint_states"` (JointState, depth 10).
  - Each camera in `cameras.mapping` (CompressedImage, `qos_profile_sensor_data`, one decode worker process per camera) ([E] `image_worker.py` L62-63, L200-201).
- Builds `observation.state` from joints named `f"{observation_prefix}_{arm_key}_{joint_id}"`, with `observation_prefix` default `follower` and `arm_mapping {l: left, r: right}`, in `model_joint_order`. `state_features` defaults to `[position]` ([E] `strategies/multi_process.py` L206-225; [E] `inference_default.yaml`).
- Images: JPEG decode → RGB → aspect-preserving letterbox resize to the model's input shape → `observation.images.<name>` ([E] `image_worker.py` L70-95).
- Publishes absolute positions on each `arms.<side>.command_topic`:
  - `/follower_l_forward_position_controller/commands` gets slice `[0:8]`.
  - `/follower_r_forward_position_controller/commands` gets slice `[8:16]` (OpenARM values).
  - The action is reordered from `model_joint_order` (finger first) to `controller_joint_order` (finger last) ([E] `inference_node.py` L476, L769-807; [E] `action_limiter.py` L149-179).
  - For OpenYAM the slices would be 0:7 / 7:14 and the joint orders would drop `joint7` (INFERRED; no public OpenYAM inference config).
- Safety:
  - `safety.max_position_delta`, default **0.1 rad per step**, clamped against current position.
  - Optional `min_position_delta` deadband ([E] `inference_node.py` L186-187; `action_limiter.py` L22, L146).
- Timing:
  - Two timers at `control_frequency` (default 30 Hz): `_obs_update` (preprocess and inference for non-VLA) and `_publish_loop` (pop one action and publish) ([E] `inference_node.py` L105-120).
  - Camera fps warning when below 2/3 of `cameras.fps` (30.0) ([E] config).
- Chunking ([E] `inference_default.yaml`):
  - ACT: `n_action_steps` (null = checkpoint), optional `temporal_ensemble_coeff` (0.01).
  - Diffusion: `num_inference_steps: 10`.
  - VLAs (SmolVLA/Pi0/Pi0.5) always use RTC (real-time chunking) in a background thread: `inference_delay: 10`, `queue_trigger_threshold: 50`, `execution_horizon: 12`, `max_guidance_weight: 10.0`, `prefix_attention_schedule: EXP`.
  - VLAs need `model.task_description`; it is auto-read from `anvil_config.json`.
- Offline eval: `anvil-eval` (dataset replay) and `anvil-eval-ros` (MCAP replay via `mcap_player_node` + `eval_recorder_node`, predictions on `/eval/*`) ([E] `docs/evaluation.md`).

---

## 6. Quest 3S teleop

| Aspect | Fact | Source |
|---|---|---|
| App | Anvil's own "headless pose-streaming APK" (a native Android app, not WebXR). Installed and updated automatically over ADB when the stack starts. Access only for Devbox/kit customers. | [D-quest]; [D-questsetup] |
| Transport | USB cable to the Devbox. "TCP communication over the USB-ADB bridge … bypassing the local network". USB debugging must be "Always Allow"ed; developer mode required. | [D-quest]; [D-questsetup] |
| Rate | 90 Hz per controller (180 poses/s) | [D-quest] |
| Link setup | The web-app "Quest Health Checklist" (15 checks) names the pieces: "Teleop App Installed", "Teleop App Updated", "ADB Connected", "Quest App Stopped", "Quest App Launched", **"Quest Port Forwarding Configured"**, "Quest Proximity Sensor Disabled", "Quest Screen Timeout Configured", "Quest Brightness Configured", "Quest Boundary Disabled", "Quest Awake", "Headset Battery", "Controller Batteries", "Left/Right Controller Tracked". The Devbox therefore installs and launches the APK over ADB and sets up an ADB port forward (`adb forward`/`adb reverse`; which one, and the port, are NOT PUBLIC) to carry the TCP stream. The `ros2` container mounts `./.android:/root/.android` (ADB keys), `/dev` and `/dev/bus/usb`, so the ADB server and the Quest bridge run inside the `ros2` container (INFERRED from the mounts). | [D-metrics] screenshot `Screenshot from 2026-03-09 16-45-54`; [L] `docker-compose.yml` L36-38 and git history |
| ROS topics of the bridge | `/quest_teleop/left_controller_pose`, `/quest_teleop/right_controller_pose` (raw controller poses; type NOT PUBLIC, probably `geometry_msgs/PoseStamped`), `/quest_teleop/{left,right}_target_pose` (PoseStamped, documented), `/quest_metrics`, `/quest_health_checks_status`. The web app shows "Quest Controller Left 90 fps Right 90 fps". | [D-collect] topic-list screenshot; [D-query]; [D-metrics] |
| Wire message format | NOT PUBLIC. The APK payload schema, port number, coordinate conventions and button-field encoding are not published. A simulator does not need them: everything downstream of the bridge is the ROS topics above. | n/a |
| ROS side | Controller pose "transformed into robot space" → `/quest_teleop/{left,right}_target_pose` (PoseStamped, TCP `follower_{l/r}_hand_tcp`) → IK → joint commands. Config `vr_controller: left/right` binds a controller to an arm. `TELEOP_POSITION_SCALE=1.0`. | [D-query]; [L] |
| IK | Anvil IK engine (closed). SDLS (Selectively Damped Least Squares), joint-specific velocity limits, nullspace control (OpenARM). For OpenYAM, "6DOF IK / FK: Anvil only". IK output goes to the forward position controller topics. | [D-ik]; [D-yam]; [D-cmd] |
| Grip button ("clutch", button 4) | "While held, the robot mirrors your motion; release them, and you can freely reposition the controller." Relative/clutched mapping is INFERRED. | [D-control] |
| Trigger (button 1) | "press them down to close the grippers, release them to open." Analog vs binary NOT PUBLIC. | [D-control] |
| A / B | Start / stop episode recording | [D-control] |
| Y | Re-home | [D-control] |
| Tracking loss | Robot stops tracking and the controller vibrates | [D-control] |
| Headset | Not worn; "hang the headset around your neck" | [D-control] |
| Leader-follower alternative | `leader_follower_arms_teleop` with leader arms on CAN `leader_l`/`leader_r`, joint-space mapping, gravity comp on both. Supported on OpenYAM since v1.2.3. GELLO (YAM active GELLO CAD) listed for OpenYAM. | [L]; [D-rel]; [D-teleop]; [D-yam]; [G] `yam/yam_active_gello` |

---

## 7. SDKs, CLIs, user workflow

- **There is no public non-ROS Python SDK for OpenYAM.**
  - Docs list "Control SDKs: ROS2 controls, Python, and C++" and "Control SDK: Access with Anvil Devbox" ([D-yam]).
  - The public `anvil-robotics/openarm` repo has experimental OpenArm-only Damiao CLI tools, e.g. `python -m openarm.damiao control mit --motor-type DM4310 --iface follower_l …` ([O] README L107-133).
  - Docs warn: Anvil's stack is "NOT compatible with other open source controls … from Enactic and LeRobot … These repositories often re-calibrate motor positions" ([D-start]).
- Programmatic interface = ROS 2 topics (§1). Docs: "Anvil imposes minimal safety constraints over robot movement when the system is being controlled programmatically" ([D-cmd]).
- User guide flow ([D-start]; [D-collect]; [D-train]; [D-deploy]):
  1. Log in to the Devbox with Anvil's default account (listed on Anvil's Devbox page; change its password).
  2. `cd ~/anvil-loader`.
  3. Set `ARMS_CONTROL_CONFIG_FILE` (e.g. `openyam_quest_teleop.yaml`).
  4. `docker compose up`. The robots home.
  5. Teleop with Quest.
  6. Record in the Web App `localhost:3000` (or A/B buttons).
  7. Copy MCAPs.
  8. `uv run mcap-valid` → `uv run mcap-convert … --config …`.
  9. `uv run anvil-trainer --dataset.root=… --policy.type=act`.
  10. Deploy with `docker compose up` / `scripts/run_inference.sh` on a GPU machine against `*_inference.yaml`.
  11. Stop with Ctrl+C (the arms dehome) or `docker compose down`. Update with `git pull`.
- Web App features ([D-rel]; [D-webapp]):
  - Sessions and episodes, live recorder, robot visualizer.
  - Homing and dehoming, pause, e-stop.
  - Motor error reset, CAN statistics, diagnostics, replay buffer.
  - Camera configuration, L/R arm swap.
  - Launch/stop robots without restarting Docker (v1.2.7).

---

## 8. Heritage, motors, safety

- Heritage:
  - Anvil states: "The OpenYAM is entirely designed in-house by Anvil Robotics, Inc. We are the original manufacturers of the OpenYAM" ([D-yam]).
  - The only public link to i2RT is Anvil's GELLO fork, whose README says "YAM (from I2RT)" and includes `yam/yam_active_gello` ([G] README; contents API).
  - The name and the 6-DoF + linear gripper layout match i2RT YAM ([I]). Shared kinematics is INFERRED, not confirmed.
- Motors:
  - Gripper: Damiao `DM-J4310-2EC`, CAN 1 Mbps, Send ID `0x08`, Recv ID `0x18` ([D-grip]; IDs as documented, which matches the OpenARM J8 slot; OpenYAM gripper IDs NOT PUBLIC).
  - Arm-joint motor models for OpenYAM: NOT PUBLIC. "We're currently planning on integrating Damiao, Robstride, and MyActuator" ([D-yam]). The `MotorStatus` fields mirror the Damiao feedback frame ([D-msg]).
  - For reference, upstream i2RT YAM tooling uses Damiao DM4340/DM4310 at 1 Mbps ([I] `i2rt/motor_config_tool/utils.py` L15; `i2rt/robots/arm7_osc.py` L166-170).
- Specs ([D-yam]):
  - 6 DOF (+ gripper).
  - Reach 610 mm without gripper, 680 mm with.
  - 4.6 kg / 5.3 kg.
  - Payload 2.5 kg / 2 kg.
- Gripper: 0-110 mm stroke, rated 150 N, max 350 N, 0.72 kg ([D-grip-prod]).
- Safety:
  - MIT impedance with feed-forward gravity compensation (low gains, compliant) ([D-ik]; [D-gains]).
  - IK velocity capping (`velocity_limit_approach: 1` in the Quest configs, semantics NOT PUBLIC) ([L]; [D-ik]).
  - Software monitors "motor health and prevent over temperature, over current" ([D-yam]).
  - Web-app/programmatic pause and e-stop ([D-rel] v1.1.19).
  - Motor error reset ([D-rel] v1.1.3).
  - Inference `max_position_delta` 0.1 rad/step ([E]).
  - The Devbox has a large red robot power switch separate from the PC ([D-yam-setup]).
  - Hot-plugging CAN can drop the bus until reboot ([D-yam-setup]).
  - No hardware e-stop button is documented for the kit (NOT PUBLIC).

---

## 9. Not findable publicly

- OpenYAM URDF/xacro, link names below `follower_{l,r}_link0`, `world` placement, joint limits, full TF tree (OpenYAM_description is "Coming Soon").
- Exact `/joint_states` ordering on the real robot. The synthetic fixtures and fake hardware use alphabetical, finger-first order. Whether `finger_joint2` (mimic) appears is also unknown.
- OpenYAM camera topic names, especially the top/scene camera (the photo shows a mast-top camera; no OpenYAM topic list is published).
- Message types of `/quest_teleop/*_controller_pose`, the metric topics, `set_gains` and `arms_resetter/reset`; topic name of `MotorStatus`; ROS package name of the custom messages.
- Internal ros2_control YAML, controller manager config, hardware-interface plugin class, launch files, services (homing, e-stop, pause interfaces), and whether `follower_*_jtc` is meant for users.
- Quest APK protocol (port, payload, coordinate conventions), whether it is `adb forward` or `adb reverse`, controller-to-EE mapping math, trigger analog/binary behaviour.
- That the WebSocket on :9090 is rosbridge v2 (strongly suggested, never stated).
- OpenYAM arm motor models, CAN IDs and bitrate for arm joints; the CAN-FD configuration.
- Any OpenYAM-specific converter or inference config, and any real `info.json`.
- The existence and name of the private robot-stack repo. `anvil-robotics/anvil-workcell` returns 404, though the web app titles itself "Anvil Workcell 1.0.0" ([D-collect] screenshot) and `provision_workcell.sh` exists in [L].

---

## Sources (retrieved 2026-11-11)

Repositories (shallow clones taken 2026-11-11):

- [L] https://github.com/anvil-robotics/anvil-loader @ `6851ec7eb58ffe29d7855fd7780ff2bfead98406` (2026-11-10). `.env.config`, `docker-compose.yml`, `config/openyam_*.yaml`, `config/openarm*_*.yaml`.
- [E] https://github.com/anvil-robotics/anvil-embodied-ai @ `5d1c8eb1feeab7b9a9fa4926497176b49eff4a46` (2026-07-13). `docs/*.md`; `configs/mcap_converter/*.yaml`; `configs/lerobot_control/*.yaml`; `packages/mcap_converter/src/mcap_converter/core/{writer,extractor,reader}.py`, `cli/convert.py`, `utils/image_utils.py`; `ros2/src/lerobot_control/{launch/inference.launch.py, lerobot_control/inference_node.py, image_worker.py, action_limiter.py, strategies/multi_process.py, test/fake_hardware/fake_hardware_node.py}`; `tests/smoke/fixtures/`; PR list via `gh pr list`.
- [O] https://github.com/anvil-robotics/openarm @ `859bf289c3b988324ee542de74f8e1300835e979`. README, `scripts/setup_can.sh`, `urdf/openarm_bimanual.urdf`, `openarm/damiao/config.py`.
- [Y] https://github.com/anvil-robotics/OpenYAM_description @ `db9415555d62df75b3e4d18c7a9595a5bce2eb6a` (README only).
- https://github.com/anvil-robotics/openarm_description @ `a1e6bb625fd1b4a8345dc8ab95ffae05316da74f` (Enactic upstream copy, `openarm_` prefixes).
- https://github.com/anvil-robotics/anvil-prehensile @ `8f5ae0895919f179157a85fc6481cdac2684b8f0` (glove → dexterous hand; not YAM-relevant).
- https://github.com/anvil-robotics/anvil-gripper-hw @ `3dfd4c32b3c1831fd5b36051d8545b63415699b3` (STEP files).
- https://github.com/anvil-robotics/.github @ `aa2d719887198412d5bdc1f32f1a7b5ca650e414` (org profile).
- [G] https://github.com/anvil-robotics/gello_mechanical (README + `yam/` listing via GitHub API; not cloned).
- [I] https://github.com/i2rt-robotics/i2rt @ `c8c29ce470410135ba71029f28cdcbac1c787f14` (upstream i2RT YAM; reference only).
- Org repo list: `https://api.github.com/orgs/anvil-robotics/repos?per_page=100` (11 repos: openarm, anvil-embodied-ai, openarm_description, OpenYAM_description, openarm_hardware, OpenYAM_hardware, gello_mechanical, anvil-loader, .github, anvil-gripper-hw, anvil-prehensile).

Local artifacts (produced by this research, 2026-11-11):

- [A] research artifacts from 2026-11-11 (scratch workspace of thread yam-api, not committed; the converter config lives on as [`openyam_bench/record/configs/openyam_bimanual_quest.yaml`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/record/configs/openyam_bimanual_quest.yaml)):
  - `fixtures_decoded.txt` (decoded fixture MCAPs)
  - `info.openarm_single_quest.fixture.json` (real `mcap-convert` output on the official fixture)
  - `info.openyam_bimanual.SYNTHETIC.json`, `openyam_bimanual_quest.SYNTH.yaml`, `gen_openyam_synth.py` (OpenYAM-shaped synthetic run)
  - `convert1.log`, `convert2.log`
- Doc screenshots (topic lists, Quest health checklist, TF tree, arm controls) were downloaded to the scratch workspace. Key files:
  - `user-guides__collecting-data_54d450.png` (64-topic list)
  - `user-guides__collecting-data_e9e104.png` (Recorder)
  - `reference__system-metrics_df9e4b.png` (Quest checklist)
  - `reference__system-metrics_8a9b4e.png` (hardware interfaces)
  - `reference__technical-reference__commanding-robot-movement_ccde11.png` (tf_static)
  - `user-guides__setting-up-the-anvil-openyam_bba67c.png` (OpenYAM camera mast)
- [L] full history (22 commits, v1.0.0 `6ec68a8` 2026-03-06 … v1.2.20 `6851ec7`) was fetched to trace the `CAMERA_*` env vars.

Docs (`https://docs-origin.anvil.bot/…`, identical content at `docs.anvil.bot`; index at `llms.txt` / `llms-full.txt`):

- [D-tech] reference/technical-reference.md
- [D-query] reference/technical-reference/querying-robot-state.md
- [D-cmd] reference/technical-reference/commanding-robot-movement.md
- [D-msg] reference/technical-reference/custom-message-types.md
- [D-grip] reference/technical-reference/controlling-the-customizable-gripper.md
- [D-gains] reference/technical-reference/tuning-gains-for-high-precision-motion.md
- [D-yam] products/openyam.md
- [D-yam-setup] user-guides/setting-up-the-anvil-openyam.md
- [D-quest] products/quest-teleop-kit.md
- [D-questsetup] user-guides/setting-up-your-quest.md
- [D-cam] products/60-fps-camera-module.md
- [D-grip-prod] products/customizable-gripper.md
- [D-devbox] products/anvil-devbox.md
- [D-devbox2] introduction/devbox-2.0.md
- [D-ik] products/anvil-devbox/inverse-kinematics-and-controls.md
- [D-teleop] products/anvil-devbox/teleoperations.md
- [D-start] user-guides/starting-robot-operation.md
- [D-loader] user-guides/starting-robot-operation/anvil-loader.md
- [D-control] user-guides/controlling-the-robots.md
- [D-collect] user-guides/collecting-data.md
- [D-webapp] user-guides/collecting-data/anvil-web-app.md
- [D-train] user-guides/training-a-model.md
- [D-deploy] user-guides/deploying-a-model.md
- [D-metrics] reference/system-metrics.md
- [D-rel] reference/release-notes.md
- [D-replay] reference/troubleshooting/replay-buffer.md
- [D-dream] user-guides/setting-up-the-anvil-dream-labs-kit.md

Shop and site:

- [S-yamkit] https://shop.anvil.bot/products/openyam-quest-teleop-kit(.json)
- [S-devbox] https://shop.anvil.bot/products/anvil-devbox(.json)
- https://shop.anvil.bot/products/openyam(.json)
- [S-home] https://anvil.bot/
