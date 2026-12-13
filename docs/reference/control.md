# Control overview

This page maps the control stack in `openyam_bench`: what each module does, how a command travels from your code to an
arm, what each backend simulates or passes through, and what has been verified. For method signatures, op arguments
and return values, use the [Python API reference](../api.md).

## What openyam_bench is

`openyam_bench` is one Python package (client SDK, server, CLI) that drives the bimanual OpenYAM bench. The same calls
run against three targets:

| Target | What runs | Needs |
|---|---|---|
| `mock://` | an in-process server on the `mock` backend: numpy kinematics, first-order joint tracking, wireframe cameras | nothing (no GPU) |
| an Isaac server: `gpu-box`, `host:8765`, `ws://host:8765`, `ssh://gpu-box` | `yam serve --backend isaac` on a GPU box: Isaac Sim 6.2, PhysX, RTX cameras, the real OpenYAM asset | SSH to the box and a running server |
| `anvil://<devbox-ip>[:9090]` | an in-process server on the `anvil` backend, talking to the Devbox's rosbridge (Anvil's legacy ROS 2 stack) | a Devbox on Anvil's legacy software, on your network, with the stack up |

The current Devbox software (Anvil's SDK under the Anvil web app on port 8026, since late November 2026) has no
rosbridge. The OpenYAM portal drives it through the `AnvilWebBackend`
([server/anvil_web.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/anvil_web.py)),
configured by the doctor's `bench.json`: see [Bring up the real bench](../guides/integration.md).

`yam.connect(None)` uses `$OPENYAM_BENCH`, else `mock://`. Bare host names try a direct connection first and fall back
to an SSH tunnel (`ssh -N -L`, `BatchMode=yes`) if the port is closed
([client/transport.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/client/transport.py)).

For `mock://` and `anvil://` the server runs inside your Python process, on a free localhost port, and stops with
`bench.close()`. Everything above the backend (planner, IK, recorder, policy runner) therefore runs on your machine,
also when you drive the real arms.

## How a command reaches an arm

```mermaid
flowchart LR
  classDef default fill:transparent,stroke:#9e9e9e,stroke-width:1px
  code["your code / yam CLI"] --> client["Bench / AsyncBench<br/>(openyam_bench.client)"]
  client -- "WebSocket + msgpack<br/>openyam-bench/1, :8765" --> server["BenchServer<br/>control loop, planner, IK,<br/>recorder, plugins"]
  server --> mock["MockBackend<br/>numpy"]
  server --> isaac["IsaacBackend<br/>Isaac Sim 6.2 / PhysX"]
  server --> anvil["AnvilBackend"]
  anvil -- "rosbridge v2 JSON, :9090" --> devbox["Anvil Devbox, legacy software<br/>(real arms)"]
  server --> anvilweb["AnvilWebBackend<br/>(portal, bench.json)"]
  anvilweb -- "REST + WebSocket, :8026" --> devbox2["Anvil Devbox, current software<br/>(real arms)"]
  rostools["roslibpy / roslibjs / Foxglove"] -- "rosbridge v2, :9090" --> facade["RosbridgeFacade plugin<br/>(Anvil topic names)"]
  facade --> server
  quest["Quest Browser<br/>/teleop page"] -- "teleop.quest ops, :8765" --> server
```

- The client speaks protocol `openyam-bench/1`: WebSocket frames carrying msgpack maps (or JSON text frames with the
  same schema) on port 8765.
- The server turns requests into per-tick joint and gripper targets and hands them to one backend. Only the backend
  differs between the twin and the real robot.
- Plugins hook into the control loop. `yam serve` adds the rosbridge facade (port 9090, mirroring Anvil's topics) and
  the Quest WebXR teleop by default, and the native ROS 2 bridge with `--ros2`. The in-process `mock://` and `anvil://`
  servers start with no plugins; the recorder is added on the first `record.*` op.

## Module map

| Module | Responsibility | Key classes and functions |
|---|---|---|
| [`openyam_bench/__init__.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/__init__.py) | public exports | `connect`, `connect_async`, `Bench`, `Pose`, `Trajectory`, `RobotState`, `CameraFrame`, `RemoteError` |
| [`client/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/client) | target resolution, SSH tunnel, blocking and asyncio APIs, background state stream | `connect`, `resolve_target`, `SSHTunnel`, `Transport`, `Bench`, `Arm`, `Gripper`, `Camera`, `Motion`, `AsyncBench` |
| [`protocol.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/protocol.py) | wire format and the op table | `PROTOCOL`, `DEFAULT_PORT` (8765), `OPS`, `ERROR_CODES`, `RemoteError`, `encode`/`decode` |
| [`server/core.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/core.py) | the control loop, job queue, state and camera subscriptions, time modes | `BenchServer`, `Plugin` |
| [`server/net.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/net.py) | WebSocket front end: one handler per op, motion planning calls, `/teleop` page and `/health` on the same port | `NetworkServer` |
| [`server/controller.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/controller.py) | per-arm mode machine (`hold`, `servo`, `trajectory`, `velocity`, `effort`); produces one command per tick | `ArmController` |
| [`server/backend.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/backend.py) | the backend contract | `Backend`, `JointReading`, `ArmCommand`, `PropSpec`, `Unsupported` |
| [`server/mock.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/mock.py), [`isaac.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/isaac.py), [`anvil.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/anvil.py) | the three backends | `MockBackend`, `IsaacBackend`, `AnvilBackend` |
| [`control/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/control) | motion library: kinematics, trajectories, gripper law (pure numpy) | `Chain`, `IKResult`, `IKError`, `Trajectory`, `min_jerk`, `retime`, `cartesian_line`, `gripper_feedforward`, `finger_gains` |
| [`description.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/description.py) | what the bench is: names, home path, gains, frames, cameras, rates; sent in the `hello` handshake | `BenchDescription`, `ArmDescription`, `CameraDescription`, `GripperDescription`, `default_description` |
| [`specs.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/specs.py) | derives every number in the description from `specs/openyam.yaml` and the URDFs; the bundled snapshot | `load`, `derive`, `yam specs` |
| [`geometry.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/geometry.py), [`types.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/types.py) | poses (quaternions `[x, y, z, w]`) and state records | `Pose`, `RobotState`, `ArmState`, `GripperState`, `CameraFrame`, `PropState` |
| [`record/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/record) | server-side episode recording: LeRobot v3 and Devbox-layout MCAP | `Recorder`, `LeRobotV3Writer`, `AnvilMcapWriter`, `lerobot_features`, `converter_config` |
| [`policy/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/policy) | policy protocol, runner, LeRobot checkpoint loader, dataset action replay | `Policy`, `PolicyRunner`, `LeRobotPolicy`, `load_policy`, `load_actions` |
| [`policies/praxis/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/policies/praxis) | Praxis-1 adapter (experiment archived) | `PraxisPolicy` |
| [`ros/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/ros) | Anvil topic table, rosbridge v2 server facade and client, optional rclpy bridge | `anvil_topics`, `RosbridgeFacade`, `RosbridgeClient`, `Ros2Bridge` |
| [`teleop/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/teleop) | keyboard, SpaceMouse and Quest WebXR front ends; shared clutch math; the `/teleop` page | `run_keyboard`, `run_spacemouse`, `QuestTeleop`, `ClutchMapper`, `WebXRFrame` |
| [`cli.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/cli.py) | the `yam` command | `main`, `build_parser` |
| [`models/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/models) | bundled specs snapshot for installs without the repo | `openyam_bench.json`, `openyam_arm_kinematic.urdf` |

## The yam CLI

`yam` is installed with the package (`[project.scripts]` in
[pyproject.toml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/pyproject.toml)). Client commands take
`-t/--target` (default `$OPENYAM_BENCH`, else `mock://`).

| Command | What it does | Main flags |
|---|---|---|
| `yam serve` | run a bench server (default backend `isaac`) | `--backend isaac|mock|anvil`, `--host 0.0.0.0`, `--port 8765`, `--mode realtime|fast|paused`, `--stage`, `--robot auto|openyam|standin`, `--physics-hz 240`, `--device cpu`, `--gain-scale 1.0`, `--gravity ff|off|none`, `--gui`, `--rosbridge-port 9090` (0 = off), `--ros2`, `--no-teleop`, `--record-root`, `--devbox`, `--devbox-port 9090` |
| `yam status` | arms, grippers, TCP, sim clock, cameras | `--json` |
| `yam home` | both arms to Anvil's ready pose | `--path` (homing waypoints), `--dehome`, `--speed` |
| `yam jog` | one small move | `--arm`, `--dx/--dy/--dz` (m), `--droll/--dpitch/--dyaw` (deg), `--tool`, `--joint N --delta RAD`, `--gripper open|close|<mm>`, `--torque`, `--speed` |
| `yam snapshot` | save one camera frame | `--camera top`, `--depth`, `OUT` |
| `yam record` | record one LeRobot v3 episode on the server | `ROOT`, `--task manipulation`, `--fps`, `--seconds 10` |
| `yam replay` | replay one episode's `action` column | `DATASET`, `--episode 0`, `--speed 1.0` |
| `yam teleop` | `keyboard`, `spacemouse` or `quest` (`quest` only prints the setup steps) | `--arm` |
| `yam policy` | run a policy or LeRobot checkpoint | `CHECKPOINT`, `--task`, `--fps 30`, `--seconds 30`, `--device cuda` |
| `yam specs` | print the geometry and gains the SDK derives, and their sources | `--sync`, `--check` |

## The server

`BenchServer` ([server/core.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/core.py))
runs the control loop on the calling thread (Isaac requires its main thread) and the WebSocket server on a daemon
thread. Each tick:

1. run queued jobs (every op that touches the backend is shipped to the control thread),
2. read the backend, update both `ArmController`s, write their commands, `backend.tick()`,
3. publish a state snapshot, read cameras that are due, call state subscribers,
4. call plugins (`Recorder`, `RosbridgeFacade`, `Ros2Bridge`).

Time modes are `realtime` (simulation time follows the wall clock times `rate`), `fast` and `paused` (only `sim.step`
advances time). They need the backend's `sim` capability, so the `anvil` backend always runs `realtime` and paces
itself.

| Port | Protocol | Served by |
|---|---|---|
| 8765 | WebSocket `openyam-bench/1`; HTTP `GET /teleop` (Quest page) and `/health` on the same port | `NetworkServer` |
| 9090 | rosbridge v2 JSON with Anvil's topic names | `RosbridgeFacade` plugin (`yam serve` with a sim backend; not added for `--backend anvil`) |

Start a server without a GPU (the rosbridge facade and Quest page come up too):

```bash
yam serve --backend mock
```

Start the Isaac twin on a GPU box (Isaac Sim 6.2 / Isaac Lab 3.0), from a checkout, inside the Isaac Lab Python
environment, and stop it (Ctrl-C) when you are done:

```bash
ssh -o BatchMode=yes -o ConnectTimeout=10 gpu-box \
  'cd ~/openyam-bench && yam serve --backend isaac --port 8765'
```

A server uses about 2-3 GB of GPU memory. Extra arguments go to `yam serve`, for example
`--rosbridge-port 0 --no-teleop`.

## Backends

A backend only reads joints, writes per-tick targets, advances one control period and reads cameras
([server/backend.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/backend.py)).
Missing capabilities answer with error code `unsupported`.

| | `mock` | `isaac` | `anvil` |
|---|---|---|---|
| Capabilities | velocity, effort, depth, world, sim, cameras | velocity, effort, depth, world, fluid, sim, cameras | velocity |
| Control rate | 500 Hz (description default), simulated time | 240 Hz physics (`--physics-hz`), simulated time | 100 Hz local loop, wall clock |
| Joints | first-order tracking of the target (time constant 0.02 s), no dynamics | PhysX articulation with Anvil's teleop MIT gains as joint drives, plus gravity feed-forward (`--gravity ff`) | reads `/joint_states` by name; publishes `/follower_{l,r}_forward_position_controller/commands` only when that arm's command changes |
| Velocity mode | integrated into position targets | position target plus velocity target | integrated into position targets by the shared controller, then published as positions |
| Effort mode | unit-inertia viscous model | joint efforts on top of gravity feed-forward | `unsupported` |
| Gripper | first-order lag; stops on a prop between the fingers | Anvil's gripper law on `finger_joint1`, `finger_joint2` follows by mimic | sent as the 7th value of the command; the squeeze torque is not transmitted (the Devbox config sets it) |
| TCP pose | model FK | model FK from the stage arm bases | `/ee_pose_{left,right}` when published in frame `world`, else model FK |
| Cameras | wireframe render with the real pinhole model; depth | RTX render on demand; depth; runtime `camera.add` | `/cam_<name>/image_raw/compressed` JPEG, subscribed on first read; RGB only |
| World, sim clock | kinematic props (a grasped prop follows the TCP); no fluid | props, fluid particle counts, `fast`/`paused`/`step` | none |

Details that matter when moving to hardware:

- `anvil` camera frames carry `pose = identity`, not the camera pose in `world`, and the intrinsics are the described
  82° pinhole scaled to the streamed resolution. `frame.point_cloud()` needs depth and so does not work there.
- With the `anvil` backend the first tick publishes nothing: the controller starts from the measured position, and an
  idle SDK never republishes, so it does not fight Quest teleop or another publisher
  (`test_sim_as_real_loopback` in [tests/test_ros.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/tests/test_ros.py)).
- The Isaac backend removes joint limits from the arm articulations and sets efforts and velocities to unlimited. Its
  full description and twin v2 measurements are in the [API reference](../api.md#server-and-cli).

## Protocol

Requests are `{"id", "op", "args"}`, responses `{"id", "ok", "result" | "error"}`, and subscription events
`{"ev", "sub", "data"}`. The first request must be `hello`; its result carries the `BenchDescription`. numpy arrays
travel as msgpack ext type 1. Full schema: [Wire protocol](../api.md#wire-protocol).

| Group | Ops |
|---|---|
| Session and state | `hello`, `state.get`, `subscribe` (state, camera, events), `unsubscribe` |
| Arms | `arm.servo_joints`, `arm.servo_pose`, `arm.set_velocity`, `arm.set_effort`, `arm.move_joints`, `arm.move_pose`, `arm.trajectory`, `arm.stop`, `arm.ik` |
| Gripper and motions | `gripper.command`, `motion.wait`, `motion.cancel`, `robot.home` |
| LeRobot | `action.send`, `observation.get` |
| Cameras | `camera.read`, `camera.add`, `camera.remove` |
| World (sim) | `world.list`, `world.spawn`, `world.remove`, `world.set_pose`, `world.reset`, `world.fluid` |
| Simulation clock | `sim.info`, `sim.step`, `sim.mode`, `sim.reset` |
| Recording | `record.start`, `record.stop`, `record.status` |
| Plugin ops | `teleop.quest`, `teleop.status` (Quest plugin) |

The authoritative list is `OPS` in
[protocol.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/protocol.py). Errors carry one
of the codes in `ERROR_CODES`; none is ever raised for a limit.

## Teleoperation

| Device | Start | Notes |
|---|---|---|
| Keyboard | `yam teleop keyboard -t <target>` | raw tty, no X server. Each key press moves the integrated TCP target one step, streamed with `servo_to` |
| SpaceMouse | `yam teleop spacemouse --arm left -t <target>` | needs the `teleop` extra (`pyspacemouse`) and HID access |
| Quest 3S | open `http://<server>:8765/teleop` in the Quest Browser | WebXR needs a secure context: `adb reverse tcp:8765 tcp:8765`, then `http://localhost:8765/teleop`. Grip = clutch, trigger = gripper, A/B = start/stop recording (only if the server has `--record-root`), Y = home |

Anvil's own Quest app and its protocol are not public, so the Quest path is our WebXR page with Anvil's documented
button semantics. It is a plugin of `yam serve`; the in-process `anvil://` server does not load it. On the real robot,
use Anvil's Quest app. Teleop targets are not bounded. Key maps and details:
[Teleoperation](../api.md#teleoperation).

## Recording

Recording runs on the server, captures on the control thread, and is timed by backend time, so it is exact in `fast`
and `paused` modes. Encoding runs on a writer thread
([record/recorder.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/record/recorder.py)).

| `format` | Output |
|---|---|
| `lerobot` (default) | LeRobotDataset v3.0 at `root`, episodes appended, plus `conversion_config.yaml` (the `mcap-convert --config` YAML for this bench) |
| `mcap` | a Devbox-layout session at `<mcap_root or root>/<session>/<NNNN>/` |
| `both` | the dataset at `root` and the session under `mcap_root`, or `<root>_mcap` |

The LeRobot layout is the one Anvil's `mcap-convert` produces with `--robot-type anvil_yam`
([record/features.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/record/features.py)):

| Feature | Shape and type | Content |
|---|---|---|
| `observation.state` | float32 [14] | measured positions, `left_finger_joint1, left_joint1..6, right_finger_joint1, right_joint1..6` |
| `action` | float32 [14] | the targets commanded on that control tick (what the real robot receives), same order |
| `observation.images.{wrist_l,wrist_r,top}` | video [3, 480, 640], h264, yuv420p | letterboxed to 640x480 |
| `timestamp`, `frame_index`, `episode_index`, `index`, `task_index` | lerobot defaults | |

`robot_type` is `anvil_yam`. `fps` defaults to 30 (`BenchDescription.policy_hz`) and must be a whole number. The
camera topics themselves are described at 60 fps.

The MCAP session holds `/joint_states` (every control tick by default), both command topics, `/ee_pose_{left,right}`
and the cameras as JPEG `CompressedImage`. It is meant to look like what Anvil's own recorder writes, so the same
`mcap-valid` and `mcap-convert` pipeline turns it into the dataset above. On the real robot you can record with either
tool; see [Switch to the real arms](../guides/real-arms.md#recording-on-the-real-robot).

The `top` camera's dataset key follows `OPENYAM_TOP_CAMERA`, because the real topic name of the third camera is not
public.

## Policies

`PolicyRunner` ([policy/runner.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/policy/runner.py))
drives the bench with any object that has `reset()` and `select_action(obs)`, returning one 14-vector or a chunk
`(k, 14)` of absolute targets in the layout above. It streams rows to `bench.act` at `fps`, supports chunk execution
(`n_action_steps`), background inference with stale-row skipping (`async_inference`, `requery_at`), and two pacing
modes: `sync="wall"` (real time, also on the real robot) and `sync="sim"` (pauses the twin and steps exactly `1/fps`
per action, so results do not depend on machine speed).

A LeRobot checkpoint directory loads as `LeRobotPolicy` (ACT, Diffusion, SmolVLA, Pi0, Pi0.5) the way Anvil's
inference node loads it: class from `config.json`, the checkpoint's pre- and post-processors, `anvil_config.json`
delta actions, letterboxed images. This has not yet been run with a real Anvil-trained checkpoint (as of 2026-11-12).
Details: [Policies](../api.md#policies).

The Praxis-1 adapter (`openyam_bench.policies.praxis`, bridge server `tools/praxis/praxis_bridge.py`) still exists,
but the experiment is archived: on twin v2 it succeeded 0 of 6 times against 6 of 6 for the scripted baseline.

## Motion library

`openyam_bench.control` is pure numpy and runs anywhere. The server uses it for every planned move, and the pour demos
in [sim/demos](https://github.com/couplet-physical-ai/openyam-bench/tree/main/sim/demos) import it directly.

| Module | Contents |
|---|---|
| [`kinematics.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/control/kinematics.py) | `Chain.from_urdf(...)`: FK, frames, 6xN Jacobian, Levenberg-Marquardt damped least-squares IK with restarts. No joint limits are read; each joint is unwrapped to the branch nearest the seed |
| [`trajectory.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/control/trajectory.py) | `Trajectory`, `min_jerk`, `retime`, `cartesian_line`. Speeds and accelerations are nominal timing parameters; an explicit `duration` is used as given |
| [`gripper.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/control/gripper.py) | Anvil's gripper law: motor MIT gains to finger gains (kp 0.1 N·m/rad = 326.7 N/m, kd 0.04 = 130.7 N·s/m), closing feed-forward 0.8 N·m = 45.7 N, ramped out inside the 3 mm error threshold |

Server planning defaults ([server/net.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/net.py)):
1.0 rad/s peak joint speed and 4.0 rad/s² peak acceleration for joint moves, 0.2 m/s and 1.0 rad/s for linear moves.
They set timing only.

## Specs and geometry

No geometry is typed into the SDK.
[`specs.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/specs.py) derives arm bases, TCP,
camera frames, the homing path, gains and gripper constants from `specs/openyam.yaml`,
`assets/openyam/urdf/openyam_bimanual.urdf` and `assets/openyam/urdf/openyam.urdf` in a repo checkout. Outside a
checkout it uses the bundled snapshot in `openyam_bench/models/`.

```bash
yam specs           # print what the SDK uses and where it came from
yam specs --check   # exit 1 if the bundled snapshot is stale
yam specs --sync    # rewrite the snapshot from the checkout (after yam-model changes the twin)
```

`tests/test_specs.py` fails while the snapshot is stale. The values are listed in
[Frames and units](../api.md#frames-and-units) and in the [specs dossier](specs.md).

## Environment variables

| Variable | Effect |
|---|---|
| `OPENYAM_BENCH` | default target for `yam.connect()` and the CLI |
| `OPENYAM_TOP_CAMERA` | name of the third camera (default `top`); sets its topic `/cam_<name>/image_raw/compressed` and dataset key. Read when the description is built, so for `anvil://` set it in the client process |
| `OPENYAM_SPECS=bundled` | force the bundled specs snapshot |
| `OPENYAM_REPO` | checkout to derive specs from |
| `OPENYAM_ARM_URDF` | single-arm URDF to use for FK/IK |
| `OPENYAM_CACHE` | Isaac backend cache (default `~/.cache/openyam_bench`) |
| `OPENYAM_STANDIN_URDF` | URDF for `--robot standin` (the i2RT YAM) |

## Tests

```bash
uv venv -p 3.12 && uv pip install -e '.[dev]'
.venv/bin/python -m pytest -q          # unit suite, no GPU
```

`pyproject.toml` sets `addopts = "-m 'not isaac'"`, so plain `pytest` runs the unit suite. As of 2026-11-12 it gives
73 passed, 1 skipped in about a minute. The skipped test, `test_anvil_mcap_convert_equivalence`, runs only when Anvil's
converter is installed at `/tmp/yam-api-research/anvil/convenv`.

| File | Covers |
|---|---|
| `test_client_mock.py` | the SDK against `mock://`: moves, servo, cancel, gripper, cameras, observe/act, world, sim, async API, unclamped pass-through |
| `test_geometry.py`, `test_kinematics.py` | poses, Anvil names, Jacobian, IK, min-jerk timing, linear moves, no limits in the chain |
| `test_protocol.py` | msgpack and JSON round trips, op table |
| `test_specs.py` | the description derived from specs and URDFs, snapshot freshness, gripper law |
| `test_record.py` | LeRobot v3 features vs Anvil's converter, episodes, MCAP sessions |
| `test_ros.py` | rosbridge facade topics and commands; `anvil://` against the mock bench acting as a Devbox; unreachable Devbox fails fast |
| `test_policy.py`, `test_teleop.py` | runner chunking and sim sync; clutch math, keyboard, SpaceMouse, Quest end to end |
| `test_isaac.py` (marker `isaac`) | Isaac regression: prop spawn/remove, gravity hold, geometry vs specs, gripper mimic and squeeze |

The Isaac tests need a GPU box and run by hand there
([Tests](../api.md#tests)). CI runs the unit suite on pull requests and on pushes to `main`
(`.github/workflows/ci.yml`): Python 3.12.

## Performance

Measured on gpu-box on 2026-11-11, with the box shared with other Isaac processes: realtime factor 0.77 for an idle
server, 0.40 while recording three 640x480 cameras at 30 fps, 24 frames/s for the top camera as JPEG through an SSH
tunnel, 11.5 s server start. When the realtime factor is below 1, simulation time stays the clock: datasets stay
exactly 30 fps in sim time, and `PolicyRunner(sync="sim")` keeps rollouts reproducible. Full table:
[Performance](../api.md#performance).

## NO LIMITS

Nothing in the server, the backends or `openyam_bench.control` clamps, bounds, rate-limits, latches or rejects a
command for safety reasons, and there is no e-stop API:

- `ArmController` passes servo targets, trajectory samples, velocities and efforts through as sent.
- The Isaac backend removes joint limits and sets efforts and velocities to unlimited.
- The `anvil` backend publishes the planned targets unchanged; Anvil itself states it imposes "minimal safety
  constraints" on programmatic control.
- Gripper values are not clamped; `close()` sends -0.003, below the mechanical 0.
- Planning speeds and accelerations are timing parameters, not limits. IK has no joint ranges.

Vendor joint ranges and motor ratings live in `specs/openyam.yaml` as reference data only; they are not the joint
limits of the twin. Safety limits belong to the controls layer, meaning the operator's own controller or policy.
See [Conventions and NO LIMITS](conventions.md).

## Verified and untested

As of 2026-11-12:

| Item | Status |
|---|---|
| SDK, protocol, server, mock backend, recorder, rosbridge facade, teleop math, policy runner | unit-tested: 73 passed, 1 skipped locally (2026-11-12) |
| Isaac backend on twin v2 | measured with `tools/measure.py` and `tests/test_isaac.py` on gpu-box, 2026-11-11 ([numbers](../api.md#server-and-cli)) |
| `anvil` backend over rosbridge | tested only against the mock bench plus our rosbridge facade acting as a Devbox (`tests/test_ros.py`) |
| `anvil` backend against a real Devbox | never run on our Devbox |
| rosbridge v2 JSON on the Devbox's port 9090 | inferred from Anvil's `docker-compose.yml`, not confirmed; legacy stack only |
| `AnvilWebBackend` against the Anvil web app (port 8026) | written 2026-12-12 against anvil-web 2.2.0's public API; unit tests against a fake Anvil web app (`tests/test_portal_anvil.py`); not yet run on our Devbox ([Bring up the real bench](../guides/integration.md)) |
| OpenYAM portal on simulated arms | browser acceptance suite on 2026-12-12: 267 of 267 checks on the mock, 315 of 315 on the MuJoCo twin ([Acceptance evidence](../guides/acceptance.md)) |
| MCAP session through Anvil's `mcap-valid` and `mcap-convert` | matched the direct LeRobot output in a run on 2026-11-11; the automated check is skipped unless the converter is installed |
| LeRobot checkpoint loading | follows Anvil's loader; no real Anvil-trained checkpoint run yet |
| Quest WebXR teleop | end-to-end test against the mock; not tried with a headset on the real arms |

What to do when the kit arrives: [Switch to the real arms](../guides/real-arms.md).

## Source files

- [openyam_bench/](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench)
- [openyam_bench/cli.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/cli.py)
- [openyam_bench/server/](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/server)
- [openyam_bench/protocol.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/protocol.py)
- [openyam_bench/record/](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/record)
- [openyam_bench/policy/](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/policy)
- [openyam_bench/teleop/](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/teleop)
- [openyam_bench/ros/](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/ros)
- [openyam_bench/control/](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench/control)
- [openyam_bench/specs.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/specs.py)
- [tests/](https://github.com/couplet-physical-ai/openyam-bench/tree/main/tests)
- [tools/measure.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/tools/measure.py)
- [pyproject.toml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/pyproject.toml)
- [CONTRACT.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/CONTRACT.md)
