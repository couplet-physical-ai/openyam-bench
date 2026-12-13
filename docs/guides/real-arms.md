# Switch to the real arms (legacy ROS 2 path)

This page covers the SDK's `anvil://` target, which talks to Anvil's legacy ROS 2 stack through rosbridge on port
9090. Since late November 2026 Anvil ships the Devbox with its SDK (`anvil-robotics`) under the Anvil web app
(`anvil-web`, port 8026), and files the ROS 2 stack under "Legacy Software Reference". A Devbox on the current software
runs no rosbridge, so `anvil://` cannot reach it. Bring such a Devbox up with the OpenYAM portal instead:
[Bring up the real bench](integration.md), with [Troubleshooting](troubleshooting.md). The rest of this page is kept for
Devboxes still on the legacy software.

How to take code that runs on the twin and run it on the real OpenYAM kit with the same calls. As of 2026-11-12 the kit
has not been set up and the `anvil` backend has never run against a real Devbox, so everything on this page that
touches the Devbox is untested. Statements marked INFERRED come from Anvil's public sources, not from our hardware. For
unpacking and assembly, see [Bring up the real bench](integration.md).

## How it works

```python
import openyam_bench as yam

bench = yam.connect("anvil://<devbox-ip>")      # or "anvil://<devbox-ip>:<port>", default port 9090
```

`anvil://` starts a `BenchServer` inside your Python process on the `AnvilBackend`
([server/anvil.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/anvil.py)). The
planner, IK, recorder and policy runner are the same code as on the twin, and they run on your machine. The Devbox only
sees Anvil's standard ROS 2 topics, reached over its rosbridge WebSocket:

| Direction | Topic | Use |
|---|---|---|
| read | `/joint_states` | joint positions, velocities, efforts, indexed by name (`follower_{l,r}_joint1..6`, `follower_{l,r}_finger_joint1`) |
| read | `/ee_pose_{left,right}` | TCP pose, used when its frame is `world` (or empty); otherwise the model FK is used |
| read, on first use | `/cam_<name>/image_raw/compressed` | JPEG frames for `camera.read`, `observe()` and recording |
| write | `/follower_{l,r}_forward_position_controller/commands` | `Float64MultiArray [joint1..joint6, finger_joint1]`, absolute rad and m, published only when that arm's command changes |

The local control loop runs at 100 Hz. During a planned move the backend publishes up to 100 commands per second;
while an arm holds, it publishes nothing, because ros2_control forward controllers keep the last command.

## Prerequisites

Steps 1-4 follow the `AnvilBackend` docstring and the [real robot's interface](../anvil-interface.md). None of them has
been done on our kit yet.

| Step | What | Source and status |
|---|---|---|
| 1 | Devbox on a network your machine can reach; note its IP | needed for any remote access |
| 2 | On the Devbox: log in with Anvil's default account (on Anvil's [Devbox page](https://docs.anvil.bot/products/anvil-devbox); change the password before the box goes on a network), `cd ~/anvil-loader`, set `ARMS_CONTROL_CONFIG_FILE=openyam_quest_teleop.yaml` or `openyam_inference.yaml` in `.env.config` | Anvil docs and anvil-loader. Both use `control_mode: follower_arms_forward_position_control`; leader-follower mode ignores the command topics |
| 3 | While scripting, set `ENABLE_VR_TELEOP=false` in `.env.config` so the Quest bridge does not publish competing commands | anvil-loader `.env.config`; recommended in `server/anvil.py` |
| 4 | `docker compose up` in `~/anvil-loader` (Anvil's own stack on the Devbox). The arms home | Anvil docs |
| 5 | TCP port 9090 on the Devbox reachable from your machine | the `ros2` container uses host networking, and the web app connects to `ws://...:9090`. That this is rosbridge v2 JSON is INFERRED |
| 6 | On your machine: `uv pip install -e '.[record]'` (Pillow decodes the JPEG frames; the `record` extra also brings the dataset writers) | [pyproject.toml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/pyproject.toml) |
| 7 | Set `OPENYAM_TOP_CAMERA` to the third camera's name, read from the Devbox (below) | the topic name is not public |

`ROS_DOMAIN_ID`, the RMW and CycloneDDS settings do not matter here: rosbridge is a plain WebSocket and no DDS discovery
crosses the network.

Check the port before connecting:

```bash
nc -z -w 5 <devbox-ip> 9090 && echo "9090 open"
```

Find the camera names on the Devbox, then set the top camera in the shell that runs your code (the description is
built in your process for `anvil://`):

```bash
# on the Devbox, inside the ros2 container or any shell with the Anvil ROS 2 environment
ros2 topic list | grep cam_
# on your machine
export OPENYAM_TOP_CAMERA=<name>     # for /cam_<name>/image_raw/compressed
```

## Connecting and first reads

```bash
yam status   -t anvil://<devbox-ip>
yam snapshot -t anvil://<devbox-ip> --camera wrist_l wl.png
yam snapshot -t anvil://<devbox-ip> --camera wrist_r wr.png
yam snapshot -t anvil://<devbox-ip> --camera "${OPENYAM_TOP_CAMERA:-top}" top.png
```

`yam status` only reads. If the backend cannot start, `yam.connect` raises `RuntimeError: server failed to start`
after 30 s, and the cause is printed above it as a traceback from the `openyam-control` thread (checked on 2026-11-12
against a closed port):

| Cause in the traceback | Meaning |
|---|---|
| `ConnectionError: cannot reach rosbridge at ws://...:9090 within 10 s` | nothing answers on that port |
| `RuntimeError: no /joint_states from ws://... within 10 s: is the Anvil stack up (docker compose up)?` | rosbridge answers but no joint states arrive |
| `RuntimeError: /joint_states from ws://... lacks [...] (got [...])` | the joint names differ from `follower_{l,r}_joint1..6` and `follower_{l,r}_finger_joint1` |

A camera whose topic does not exist or does not publish fails later, on the first read, after 5 s: on Python 3.11 and
newer the client raises `RemoteError: [timeout] camera.read timed out`.

## What maps 1:1 and what differs

The API surface, names, units and dataset layout are the same as on the twin. These points differ, from the code in
`server/anvil.py`, `server/net.py` and `server/core.py`:

| Item | On the real arms |
|---|---|
| Joint order | Read by name, so the order of `/joint_states` does not matter. Anvil's tooling assumes alphabetical order (finger first); that the real robot publishes it that way is INFERRED. Whether `finger_joint2` appears is unknown; it is ignored |
| Command layout | `[joint1..joint6, finger_joint1]` per arm, as documented by Anvil |
| Gripper | Same units: `finger_joint1` in m, `close()` sends -0.003, `open()` sends 0.05. The squeeze torque (`close(torque=...)`) is not transmitted; the Devbox config's `gripper_feedforward_torque` (0.8 N·m in the OpenYAM configs) applies. `gripper.effort` is whatever the Devbox puts in `/joint_states` effort; its unit is not documented |
| Cameras | RGB only (MJPEG on the robot): `depth` is always `None`. Frames arrive at the resolution the Devbox streams; the intrinsics are the 82° pinhole of the description scaled to that size, not a calibration. Frame `pose` is the identity, not the camera pose in `world`. `camera.add` answers `unsupported` |
| Top camera | Its topic is not public. If `OPENYAM_TOP_CAMERA` is wrong, `bench.observe()`, `start_recording()` and `PolicyRunner` fail too, because they read every described camera. Record with `cameras=["wrist_l", "wrist_r"]` until the name is known |
| Frames | SDK poses are in `world` = Anvil's `robot_mount` (the bracket's bottom face). Anvil publishes `/ee_pose_*` in a frame named `world`; whether it is the same frame is unknown (an open question for Anvil). Joint-space commands are unaffected |
| Cartesian moves | `move_to`, `move_by` and `servo_to` solve IK in our model (twin v2 geometry), from our arm base poses. `bench.left.tcp` comes from Anvil's `/ee_pose_left` when it is published. If the two frames differ, `move_by` (which starts from `tcp`) would aim at an offset target. Check this before any Cartesian move (below) |
| Homing | `bench.home()` plans a min-jerk move to the ready pose `[0, 0.55, 0.573, 0.2, 0, 0]`, gripper 0.044, and streams it on the command topics. It does not call Anvil's homing. Anvil homes on `docker compose up` and dehomes on Ctrl+C; the web app and the Quest Y button also home |
| Control modes | Position and servo: published as is. Velocity: integrated into position targets by the shared controller at 100 Hz. Effort: `unsupported` |
| Simulation | No `bench.sim`, `bench.world`, `fast`/`paused` modes or `sim.step`: they answer `unsupported`. `PolicyRunner(sync="sim")` raises `ValueError`; use `sync="wall"` |
| Clock | Backend time is your machine's monotonic clock, not ROS message stamps |
| Teleop | Our Quest WebXR page and the rosbridge facade are plugins of `yam serve` and are not loaded by `anvil://`. Use Anvil's own Quest app on the real robot |
| Other publishers | The SDK publishes only when its command changes, so an idle SDK does not fight Quest teleop. Two active publishers (SDK and Quest bridge) do fight; turn the Quest bridge off while scripting |

## The bench API enforces no limits

The server, the `anvil` backend and the motion library pass every command through as planned: no joint, velocity or
effort clamps, no workspace bounds, no rate limiting, no e-stop latch (NO LIMITS rule, see
[Conventions and NO LIMITS](../reference/conventions.md)). Anvil states it imposes "minimal safety constraints" on
programmatic control. The vendor ranges in `specs/openyam.yaml` are reference data and are not enforced anywhere.

On the real arms, safety is the job of the operator's controls layer: your own controller, script or policy wrapper,
plus the people and switches at the bench. For comparison, Anvil's own inference node limits each published step to
0.1 rad by default (`safety.max_position_delta`, [section 5.2 of the interface notes](../anvil-interface.md#52-inference-node-lerobot_controlinference_nodepy-ros-2-jazzy));
`PolicyRunner` does not. If you want such a limit, put it in your code, around the calls you make:

```python
import numpy as np

MAX_STEP_RAD = 0.1   # your controls-layer choice, not an openyam_bench setting

def checked_act(bench, action):
    """Operator-side guard: refuse an action that jumps too far from the measured state."""
    obs = np.asarray(bench.observe(images=False)["observation.state"])
    if np.max(np.abs(np.asarray(action) - obs)) > MAX_STEP_RAD:
        raise RuntimeError("action step exceeds the operator limit")
    bench.act(action)
```

Do not add limits to `openyam_bench` itself.

## Staged bring-up

Move one stage at a time. Do not go to the next stage until the current one behaves as expected.

| Stage | Target | What to do |
|---|---|---|
| 0. Mock | `mock://` | Run your script end to end. Run the unit tests |
| 1. Twin | an Isaac server ([Control overview](../reference/control.md#the-server)) | Run the same script with gravity, the real gripper law and rendered cameras. Record an episode and load it with `lerobot.datasets.LeRobotDataset` |
| 2. Real, read only | `anvil://<devbox-ip>` | `yam status`, one `yam snapshot` per camera, the frame check below. Nothing is published |
| 3. Real, first motion | `anvil://<devbox-ip>` | Your controls layer is in place; one person watches the arms with a hand on the Devbox's robot power switch or the web app's e-stop. Start with one small joint move, then the gripper |
| 4. Real, normal use | `anvil://<devbox-ip>` | `bench.home()`, small Cartesian moves (after the frame check), trajectories, then policies with `sync="wall"` |

Stage 3 commands (one joint, 0.05 rad, slow, then back; then the gripper):

```bash
yam jog -t anvil://<devbox-ip> --arm left --joint 6 --delta 0.05 --speed 0.2
yam jog -t anvil://<devbox-ip> --arm left --joint 6 --delta -0.05 --speed 0.2
yam jog -t anvil://<devbox-ip> --arm left --gripper open
yam jog -t anvil://<devbox-ip> --arm left --gripper close
```

`--speed` is the nominal peak joint speed used to time the move (rad/s), not a limit.

Frame check, before any Cartesian move: compare Anvil's reported TCP with our model's FK at the same joint angles. If
they disagree by more than a few millimetres, Cartesian targets need an offset, or the model needs Anvil's real
geometry.

```python
import numpy as np
import openyam_bench as yam

with yam.connect("anvil://<devbox-ip>") as bench:
    for arm in (bench.left, bench.right):
        reported = arm.tcp                 # from /ee_pose_* if published in frame "world"
        model = arm.fk(arm.q)              # our FK from the twin v2 URDF and base pose
        pos_m, rot_rad = reported.distance(model)
        print(arm.description.side, f"{pos_m * 1000:.1f} mm", f"{np.degrees(rot_rad):.2f} deg")
```

If `/ee_pose_*` is not published, `arm.tcp` is the model FK and the check prints 0; it tells you nothing then.

## Recording on the real robot

Two paths produce the same LeRobot v3 layout (`observation.state`/`action` float32[14], `wrist_l`, `wrist_r` and the
top camera as 640x480 h264 video):

| | Our recorder through `anvil://` | Anvil's recorder plus `mcap-convert` |
|---|---|---|
| Where it runs | your machine (the in-process server) | the Devbox (web app on `localhost:3000`, or Quest A/B) |
| Output | LeRobot v3 and/or a Devbox-layout MCAP session, on your machine | MCAP under `~/anvil-loader/data/recordings/<session>/<NNNN>/` on the Devbox, converted offline |
| `action` | the targets our controller commanded on each tick | the commands on `/follower_{l,r}_forward_position_controller/commands` |
| Use it for | scripted motions and policies driven through the SDK | Quest teleop demonstrations (our `action` would only hold the SDK's last target while Anvil's Quest app drives) |
| Status | tested on mock and Isaac; untested on hardware. The cost of three camera streams as base64 JPEG over rosbridge is unknown | Anvil's documented pipeline; converter tested on synthetic OpenYAM-shaped MCAPs on 2026-11-11 |

Our recorder:

```python
with bench.recording("datasets/real_pour", task="pour water into the cup", cameras=["wrist_l", "wrist_r"]):
    bench.left.move_joints(q_goal, duration=3.0)
```

Anvil's recorder: copy the session off the Devbox, then validate and convert it with Anvil's tools. No official
OpenYAM converter config is public; use ours,
[openyam_bench/record/configs/openyam_bimanual_quest.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/record/configs/openyam_bimanual_quest.yaml)
(or the `conversion_config.yaml` our recorder writes next to a dataset). Its top-camera topic is `/cam_top/...`;
regenerate it with `OPENYAM_TOP_CAMERA` set, or edit the topic.

```bash
mcap-valid -i <session>
mcap-convert -i <session> --config openyam_bimanual_quest.yaml \
  --output-path <dataset> --robot-type anvil_yam --fps 30 --task "pour water into the cup"
```

Pass `--fps 30`: the converter takes its rate from the first camera topic, and the real cameras default to 60 fps, so
without it the dataset would come out at 60 fps (INFERRED from the converter code, see
[the converter notes](../anvil-interface.md#422-actual-mcap-convert-runs-executed-2026-11-11)).

## What to check first

Record each answer in [anvil-interface.md](../anvil-interface.md):

- Port 9090 is rosbridge v2 JSON (`yam status` works).
- `ros2 topic list -t`: joint names, camera topics (the top camera's name), whether `/ee_pose_*` and `/commanded_ee_*`
  exist, and their message package.
- `ros2 topic echo --once /joint_states`: name order, whether `finger_joint2` appears, the effort unit.
- The frame check above (Anvil's `world` vs our `robot_mount`).
- The gripper: `open` reaches about 0.05, `close` squeezes, and `gripper.position` reads back in metres.
- Camera resolution and frame rate as streamed (`frame.rgb.shape`, the web app's camera page).

## Reporting problems

When something fails, collect:

- the exact command or script and the full error text;
- `yam -v status -t anvil://<devbox-ip> --json` output;
- on the Devbox: `ros2 topic list -t`, `ros2 topic echo --once /joint_states`, the Anvil stack version
  (`docker compose ls`, the image tag), and the `ARMS_CONTROL_CONFIG_FILE` in use;
- whether the same script works on `mock://` and on the twin.

Problems in `openyam_bench` go to the repository,
[couplet-physical-ai/openyam-bench](https://github.com/couplet-physical-ai/openyam-bench). Questions about Anvil's stack go to
Anvil support (support@anvil.bot).

## Source files

- [openyam_bench/server/anvil.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/anvil.py)
- [openyam_bench/server/net.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/net.py)
- [openyam_bench/server/core.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/core.py)
- [openyam_bench/client/__init__.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/client/__init__.py)
- [openyam_bench/description.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/description.py)
- [openyam_bench/ros/](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/ros)
- [openyam_bench/record/](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/record)
- [openyam_bench/policy/runner.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/policy/runner.py)
- [tests/test_ros.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/tests/test_ros.py)
- [CONTRACT.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/CONTRACT.md)
