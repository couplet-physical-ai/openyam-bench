# openyam_bench API reference

See also: [Control overview](reference/control.md), the map of the stack (modules, backends, tests, what is verified).

One interface for the Anvil OpenYAM bimanual bench: the Isaac Sim digital twin, an in-process
stand-in, and the real robot. Code written against one runs on the others unchanged.
Start with [quickstart.md](quickstart.md). For what the real Anvil stack exposes (with
sources), see [anvil-interface.md](anvil-interface.md).

Contents: [Design](#design) · [Connecting](#connecting) · [Frames and units](#frames-and-units) ·
[Bench](#bench) · [Arm](#arm) · [Gripper](#gripper) · [Cameras](#cameras) · [World](#world) ·
[Simulation clock](#simulation-clock) · [Observations and actions](#observations-and-actions) ·
[Recording](#recording) · [Policies](#policies) · [Teleoperation](#teleoperation) ·
[Motion library](#motion-library-openyam_benchcontrol) · [Server and CLI](#server-and-cli) ·
[ROS compatibility](#ros-compatibility) · [Wire protocol](#wire-protocol) ·
[Errors](#errors) · [Performance](#performance) · [Real robot](#real-robot) · [Tests](#tests)

## Design

```
 your code ── openyam_bench.connect(target) ──► Bench (sync) / AsyncBench (asyncio)
                                                  │  WebSocket + msgpack, protocol openyam-bench/1
                                                  ▼
                       BenchServer: control loop, planner, IK, recorder, plugins
                       (rosbridge facade :9090, Quest teleop, ROS 2 bridge)
                                                  │  Backend: read / write / tick / cameras
                   ┌──────────────────────────────┼──────────────────────────────┐
              MockBackend                    IsaacBackend                    AnvilBackend
           (numpy, no GPU)          (Isaac Sim 6.2, PhysX, RTX)       (Devbox rosbridge :9090)
```

- Everything above the backend is shared: trajectory planning, IK, recording, the policy
  runner and the protocol. Sim and real differ only in the backend's read and write.
- **No limits** (CONTRACT): the server, the backends and the motion code never clamp, bound,
  rate-limit or reject a command for safety reasons, and there is no e-stop API. Commands
  are applied exactly as sent. Safety belongs to the caller's controls layer. The vendor
  ranges in `specs/openyam.yaml` are for reference only.
- Names follow Anvil's real ROS 2 stack: `follower_{l,r}_joint1..6` and
  `follower_{l,r}_finger_joint1`, the command and pose topics, and the camera topics.

## Connecting

```python
import openyam_bench as yam

bench = yam.connect(target=None, *, state_hz=100.0, timeout=15.0)       # blocking API
abench = await yam.connect_async(target=None, *, state_hz=100.0, timeout=15.0)   # asyncio API
```

| `target` | Meaning |
|---|---|
| `None` | `$OPENYAM_BENCH`, else `mock://` |
| `"mock://"` | in-process stand-in server (numpy kinematics, wireframe cameras, no GPU) |
| `"gpu-box"`, `"host:8765"` | a running `yam serve`. Bare names fall back to an SSH tunnel if the port is closed |
| `"ws://host:8765"` | direct WebSocket |
| `"ssh://gpu-box[:port]"` | always tunnel over SSH (`BatchMode`, your SSH config) |
| `"anvil://<devbox-ip>[:9090]"` | the real robot on Anvil's legacy ROS 2 software: an in-process server on the `AnvilBackend` (rosbridge). For the current software (Anvil web app, port 8026) use the portal, see [Bring up the real bench](guides/integration.md) |

`Bench` and `AsyncBench` have the same surface. Every blocking method has an `async`
twin. Both are context managers (`with yam.connect(...) as bench:`). A background state
stream (`state_hz`) keeps `bench.state`, `arm.q` and `arm.tcp` current without a round
trip. Call `bench.refresh()` for a fresh read.

## Frames and units

- SI units throughout: m, rad, s, kg, N, N·m. Gripper positions are Anvil's `finger_joint1`
  value, in metres of travel per finger.
- Every pose is in the bench frame **`world`** = Anvil's **`robot_mount`**: the lift
  top-plate surface on the column axis, which is also the bracket's bottom face and the root
  link of bimanual URDF. +X points toward the workspace, +Y robot-left, Z up.
  Anvil publishes `/ee_pose_*` and `/commanded_ee_*` in a frame named `world`; whether that
  equals `robot_mount` on the Devbox is an open question for Anvil. In the twin,
  `bench.description.stage_from_world` gives where `world` sits in the USD stage. The Isaac
  backend computes it at start from the world matrix of `/World/Bench/bracket`
  (`_init_frame` in `openyam_bench/server/isaac.py`). With the current stage (lift at 0.842 m,
  bracket at the mount) that is `[0, 0, 0.842, 0, 0, 0, 1]`, as recorded by the twin v2 Praxis runs
  (twin v1 gave `(0, 0, 0.9)`). The mock leaves it `None`.
- No geometry is typed into the SDK. Arm bases, TCP, camera frames, the homing path, gains
  and gripper constants are derived from `specs/openyam.yaml` and URDFs
  (`assets/openyam/urdf/openyam_bimanual.urdf`, `openyam.urdf`) by `openyam_bench.specs`.
  Outside a repo checkout the bundled snapshot (`openyam_bench/models/openyam_bench.json`)
  is used. `yam specs` prints the values and where they came from; `yam specs --sync`
  refreshes the snapshot after the twin changes (`tests/test_specs.py` fails
  while it is stale). The table below is twin v2 (yam-model b67b39f; the snapshot was re-synced to 2ddb69c, frames
  unchanged):

  | Frame | Value |
  |---|---|
  | arm bases `follower_{l,r}_link0` (top of the 10 mm base plate) | `(0.07974, 0.3055, 0.04001)` and `(0.07974, -0.3045, 0.04001)` in `world`; the Isaac backend reads them from the stage |
  | `hand` | `link6` + `(0, 0, 0.05)`, rpy `(0, 0, π/2)` |
  | TCP `follower_{l,r}_hand_tcp` | 0.08 m along hand +Z. At Anvil's ready pose it is at `(0.272, 0, 0.364)` in `link0`, `(0.352, 0.3055, 0.404)` (left) and `(0.352, -0.3045, 0.404)` (right) in `world` |
  | wrist camera optical | `(0.074, 0.001, 0.009)` in `hand` (Anvil's `wrist_cam` frame) |
  | top camera optical (bracket pole) | `(0.1441, 0, 0.7248)` in `world`, looking forward and 60° down |
- `Pose(position, quat)`: quaternions are `[x, y, z, w]`. Wire form is
  `[x, y, z, qx, qy, qz, qw]`. Helpers include `Pose.from_xyz_rpy(x, y, z, roll=, pitch=, yaw=)`,
  `.translated(dx=, dy=, dz=)`, `.rotated(...)`, `.inverse()`, `@` (compose),
  `.apply(points)`, `.distance(other) -> (m, rad)`, `.rpy`, `.matrix`, `.interpolate(other, s)`.
  Anywhere a pose is accepted, `PoseLike` also accepts a 7-list or a 4x4 matrix.
- Camera poses are optical frames: +Z forward, +X right, +Y down (ROS convention).

## Bench

| Member | Description |
|---|---|
| `bench.left`, `bench.right`, `bench.arms["left"]` | [Arm](#arm) handles |
| `bench.cameras` | [Cameras](#cameras): `bench.cameras.top`, `bench.cameras["wrist_l"]` |
| `bench.world` | [World](#world): props and fluid (sim) |
| `bench.sim` | [Simulation clock](#simulation-clock) (sim) |
| `bench.description` | `BenchDescription`: arms (joint names, home, gains, base pose, URDF), cameras, rates, capabilities, sources |
| `bench.backend` / `bench.simulated` | `"isaac"`, `"mock"` or `"anvil"` / `bool` |
| `bench.state` | latest `RobotState(t, seq, left, right, extra)` from the stream |
| `bench.refresh()` | fresh `RobotState` |
| `bench.home(*, speed=None, path=False, wait=True)` | both arms to Anvil's ready pose `[0, 0.55, 0.573, 0.2, 0, 0]`, gripper 0.044. `path=True` follows Anvil's homing waypoints (CONTRACT 31954a1) |
| `bench.dehome(*, speed=None, wait=True)` | Anvil's dehoming: the homing path backwards, to all-zero joints |
| `bench.state_names` | the 14 names of `observation.state`/`action` (see [Observations and actions](#observations-and-actions)) |
| `bench.observe(*, images=True, depth=False, encoding="raw")` | one LeRobot observation |
| `bench.act(action)` | apply one 14-vector (or a `{name: value}` dict) of absolute targets |
| `bench.start_recording(root, **kw)`, `bench.stop_recording(*, save=True)`, `with bench.recording(root, **kw):` | server-side episodes ([Recording](#recording)) |
| `bench.close()` | disconnect (stops a local `mock://` or `anvil://` server) |

`ArmState` fields: `q`, `dq`, `tau` (6,), `q_target`, `tcp` (world), `tcp_base` (in
`link0`), `gripper: GripperState(position, velocity, effort, target, grasped)`, `mode`
(`hold | servo | trajectory | velocity | effort`), `motion_id`.

## Arm

| Method | Description |
|---|---|
| `q`, `dq`, `tau`, `tcp`, `state` | latest joint positions/velocities/efforts, TCP pose (like `/ee_pose_{left,right}`), full `ArmState` |
| `joint_names`, `description`, `base`, `chain` | `joint1..joint6`, `ArmDescription`, `link0` pose in `world`, local kinematic `Chain` |
| `move_joints(q, *, duration=None, speed=None, accel=None, wait=True)` | min-jerk joint move. `duration` is used exactly as given. Otherwise it is timed from nominal `speed` (rad/s) and `accel` (rad/s²). These are planning parameters, not limits |
| `move_to(pose, *, frame="world", linear=False, duration=None, speed=None, lin_speed=None, wait=True)` | TCP move with server-side IK. `linear=True` gives a straight Cartesian line. `frame="base"` means `link0` |
| `move_by(dx=0, dy=0, dz=0, *, droll=0, dpitch=0, dyaw=0, tool=False, linear=True, ...)` | relative TCP move along world axes, or tool axes with `tool=True`; a straight Cartesian line unless `linear=False`. Starts from the current `tcp` |
| `follow(trajectory, *, wait=True, approach=False)` | execute a `Trajectory` exactly as given. `approach=True` prepends a lead-in move |
| `servo(q)` | stream a joint target, applied as sent at the next control tick (for teleop and policies, 30–500 Hz) |
| `servo_to(pose, *, frame="world")` | stream a TCP target. The server solves IK near the current configuration. Returns the solution |
| `set_velocity(dq, *, timeout=None)` | joint velocity command, held until `timeout` s |
| `set_effort(tau)` | joint torques in N·m, on top of gravity compensation. Sim only; the real robot answers `unsupported` |
| `stop()` | hold the current position |
| `ik(pose, *, frame="world", seed=None)` | server-side IK. Returns `{"q", "success", "position_error", "rotation_error"}` |
| `fk(q, frame="world")` | local forward kinematics |

With `wait=False`, motion methods return a `Motion` with `.wait(timeout=None)` and
`.cancel()`. A new command on an arm preempts the running motion, which then reports
`cancelled`.

IK is a Levenberg–Marquardt damped least-squares solver with restarts. With no joint
limits, it unwraps each joint to the branch nearest the seed, which keeps streamed targets
continuous.

## Gripper

`bench.left.gripper`, `bench.right.gripper`. Values are Anvil's `finger_joint1` command:
-0.003 = closed with squeeze, 0.05 = open. Travel is 0..0.05 m per finger in Anvil's SDK (100 mm opening); Anvil's docs say 110 mm.

| Member | Description |
|---|---|
| `open(*, wait=True, timeout=3.0)` | 0.05 |
| `close(*, torque=None, wait=True, timeout=3.0)` | -0.003. `torque` (N·m, default 0.8 = Anvil `gripper_feedforward_torque`) sets the squeeze |
| `set(position, *, torque=None, ...)`, `set_width(width, ...)` | per-finger position, or jaw width (= 2 × position). Nothing clamps the values |
| `position`, `width`, `grasped`, `state` | current values. `grasped` = stopped short of the target under load |

With `wait=True`, the call returns `{"target", "position", "grasped"}` once the target is
reached, or once the fingers stop on an object or a stop for 0.2 s.

In Isaac the gripper follows Anvil's law (`openyam_bench.control.gripper`, the same model as
asset). One motor drives `finger_joint1`; `finger_joint2` follows it through the
asset's mimic coupling. The rack pinion moves 0.0174949 m per motor radian (specs
`gripper.pinion_effective_radius`), so:

- Anvil's MIT gains (kp 0.1 N·m/rad, kd 0.04) act on the finger as 326.7 N/m and 130.7 N·s/m
  toward the commanded position.
- The closing feed-forward `gripper_feedforward_torque` (0.8 N·m) is 45.7 N on
  `finger_joint1`. It is applied in full while the fingers are held open of a closing
  target by more than `gripper_error_threshold` (3 mm), ramps down linearly inside it, and
  is zero when opening.
- On a 30 mm cylinder the fingers stop at 0.0143 (contact at 0.015) and each finger
  squeezes with about 25 N.
- `gripper.effort` is the motor torque in N·m, like the real MIT feedback: the joint forces
  on both fingers times 0.0174949 m/rad. It reads about 0.9 N·m on that cylinder (0.8
  feed-forward plus the PD term).

## Cameras

Bench cameras: `wrist_l`, `wrist_r` (`/cam_wrist_{l,r}/image_raw/compressed`) and `top`, on
the bracket pole at `(0.1441, 0, 0.7248)` in `world` (frames in [Frames and units](#frames-and-units)).
If the USD stage puts a camera somewhere else, the Isaac backend moves it to the spec frame
and logs how far it was off. The real topic name of the third camera
is not public: set `OPENYAM_TOP_CAMERA=<name>` and the name, topic and dataset key follow.
Each camera has 640×480 RGB and an 82° horizontal FOV (Anvil's standard lens). Depth is a
simulator-only extra; the real modules are RGB-only MJPEG.

| Member | Description |
|---|---|
| `cam.read(*, depth=False, encoding="raw")` | `CameraFrame(name, t, rgb (H,W,3) uint8, depth (H,W) float32 m or None, K 3×3, pose world)`. `encoding="jpeg"`/`"png"` compresses on the wire |
| `cam.stream(*, fps=None, depth=False, encoding="raw")` | iterator of the newest frames |
| `cam.intrinsics`, `cam.description` | K, `CameraDescription` (topic, prim, mount, resolution, fps) |
| `frame.save(path)`, `frame.point_cloud()` | PNG/JPEG/NPY, and an (N, 3) cloud in `world` (needs depth) |
| `bench.cameras.read_all(**kw)` | all cameras at once |
| `bench.cameras.add(name, *, mount="world", pose, width=640, height=480, fx=None, fy=None, cx=None, cy=None, hfov_deg=None, fps=30, depth=True)` | add a camera at runtime (sim). `mount`: `"world"`, `"follower_l_hand"` or `"follower_r_hand"`, in which case it moves with the hand. `pose`: the optical frame in the mount frame. Intrinsics come from fx/fy/cx/cy in pixels, or from `hfov_deg` with square pixels |
| `bench.cameras.remove(name)` | remove a camera added at runtime. Bench cameras cannot be removed |

Added cameras read exactly like bench cameras and appear in `bench.observe()` as
`observation.images.<name>`.

```python
cam = bench.cameras.add("praxis_wrist", mount="follower_r_hand",
                        pose=yam.Pose.from_xyz_rpy(0, -0.06, 0.03),
                        width=416, height=260, fx=260, fy=260, cx=208, cy=130, fps=15)
```

## World

Sim only. Props live under `/World/Props`. Poses are in `world`. Note that the table top is
at z = -0.092 in `world` (stage z 0.75, `world` at stage z 0.842), x 0.17..0.92, y -0.6..0.6.

| Method | Description |
|---|---|
| `bench.world.spawn(name, kind="box", *, size=(0.05,)*3, pose, mass=0.1, color, usd=None, friction=0.8)` | `box` (x, y, z), `sphere` (r), `cylinder` (r, h) or `usd` (reference a USD file). `mass=0` makes it static |
| `bench.world.list()` / `bench.world["name"]` | `PropState(name, kind, pose, linear_velocity, angular_velocity, extra)` |
| `bench.world.set_pose(name, pose)` | teleport, with velocities zeroed |
| `bench.world.remove(name)` | remove. In Isaac the prim is parked (hidden, no collisions, kinematic, far below the floor) rather than deleted, so live PhysX views stay valid. The name can be reused |
| `bench.world.reset()` | every prop back to its initial pose |
| `bench.world.fluid(container)` | Isaac with the pour demo's fluid scene: `{"container", "inside", "ml", "total_ml", "fraction"}` for task success |

```python
bench.world.spawn("cube", size=(0.04, 0.04, 0.04), pose=(0.40, 0.0, -0.07, 0, 0, 0, 1), mass=0.05)
```

## Simulation clock

`bench.sim`, on the twin and the mock.

| Method | Description |
|---|---|
| `info()` | `{"t", "mode", "rate", "seed", "steps", "dt"}` |
| `realtime(rate=1.0)` | follow the wall clock, scaled by `rate` |
| `fast()` | run as fast as the machine allows |
| `pause()` / `step(n=1)` | freeze. Then advance exactly `n` control ticks (`dt` = 1/240 s in Isaac) |
| `reset(seed=None, *, home=True)` | reset props, optionally home, and record the seed |
| `time` | simulation time in s |

Simulation time is the clock for everything: state timestamps, recordings, camera frames and
motions. In `fast` and `paused` modes, results are identical to `realtime`, only faster or
stepped.

## Observations and actions

The layout is exactly that of Anvil's datasets and `lerobot_control` inference node:

```
bench.state_names == ["left_finger_joint1", "left_joint1", ..., "left_joint6",
                      "right_finger_joint1", "right_joint1", ..., "right_joint6"]
```

Within each arm, entries are in alphabetical `/joint_states` order: the finger first, then
joints 1–6.

- `bench.observe()` returns `{"observation.state": float32 (14,), "observation.images.<cam>":
  uint8 (H, W, 3), "names": state_names, "t": sim time}`. Pass `depth=True` to add
  `observation.depth.<cam>` (sim).
- `bench.act(vec14)` sets absolute joint targets (rad) and gripper targets (m), applied as
  sent. This is what Anvil's inference node publishes on
  `/follower_{l,r}_forward_position_controller/commands`.

## Recording

Recording runs on the server, captured on the control thread and timed by backend time,
so it is exact in fast and paused modes. Encoding runs on a writer thread.

```python
bench.start_recording(root, *, task="", fps=None, repo_id="local/openyam_bench",
                      cameras=None, format="lerobot", session="session", mcap_root=None)
bench.stop_recording(*, save=True)   # -> {"saved", "frames", "duration", "episode_index", "paths", ...}
with bench.recording(root, task="pour water"): ...
```

- `format="lerobot"` writes a LeRobotDataset v3.0 at `root`, with episodes appended, in the
  same layout as Anvil's `mcap-convert`:
  - `robot_type: anvil_yam`, fps 30
  - `observation.state` and `action` float32[14] (names above)
  - `observation.images.{wrist_l,wrist_r,top}` as h264/yuv420p video, 3×480×640, letterboxed
  - the usual `timestamp/frame_index/episode_index/index/task_index`
- `action` is the target commanded on each tick, i.e. what the real robot receives.
- `format="mcap"` writes a Devbox-layout MCAP session at
  `<mcap_root or root>/<session>/<NNNN>/`. It contains `/joint_states` (every control tick),
  both command topics, `/ee_pose_*`, and the cameras as JPEG `CompressedImage`, with rosbridge
  metadata. `format="both"` writes both.
- Reported on 2026-11-11 by the thread that wrote this page (commit `a409030`); no log or artifact of the run is in
  the repo. An Isaac-recorded MCAP session passes Anvil's `mcap-valid`. Run through Anvil's own `mcap-convert` (lerobot 0.5.1), it produces the same dataset as the
  direct LeRobot output: identical features, 207/207 frames, state difference 0.0. Datasets
  load with `lerobot.datasets.LeRobotDataset`. The automated version of this check
  (`test_anvil_mcap_convert_equivalence`, on the mock) runs only where Anvil's converter is
  installed at `/tmp/yam-api-research/anvil/convenv`; elsewhere, CI included, it is skipped.
- CLI: `yam record ROOT --task "..." --seconds 20 -t <target>`. To replay an episode's
  actions: `yam replay DATASET --episode N`.

## Policies

A policy is any object with:

```python
class Policy(Protocol):
    def reset(self) -> None: ...
    def select_action(self, obs: dict) -> np.ndarray: ...   # (14,) or a chunk (k, 14)
    # optional: fps (float), cameras (list[str] | None), n_action_steps (int | None), task (str)
```

`obs` contains `observation.state` float32 (14,), `observation.images.<cam>` uint8 (H, W, 3),
`task` (str) and `timestamp`. Actions are absolute targets in the layout above.

```python
from openyam_bench.policy import PolicyRunner, load_policy

runner = PolicyRunner(bench, policy_or_spec, *, fps=None, task=None, cameras=None,
                      n_action_steps=None, async_inference=False, requery_at=0,
                      sync="wall", image_encoding="raw", device="cuda")
stats = runner.run(seconds=60)      # or steps=N; -> {"steps", "inferences", "infer_ms_mean", "overruns", ...}
```

- Chunks: the runner executes `n_action_steps` rows (default: the whole chunk) and then
  queries again. A 24-row chunk at `fps=15` therefore re-queries every 1.6 s.
- `async_inference=True` computes the next chunk on a worker thread while the current one
  executes, re-querying when `requery_at` rows remain. Rows that went stale during inference
  are skipped, which compensates for latency.
- `sync="wall"` paces by the wall clock (realtime twin or the real robot). `sync="sim"`
  pauses the twin and advances it exactly `1/fps` per action. That is deterministic and
  independent of machine speed ([Performance](#performance)).
- `policy_or_spec` can be a `Policy` instance, a `"package.module:ClassOrFactory"` string,
  or a LeRobot checkpoint directory. A checkpoint loads as `LeRobotPolicy` (ACT, Diffusion,
  SmolVLA, Pi0, Pi0.5) the way Anvil's inference node loads it: policy class from
  `config.json`, the checkpoint's pre/post-processor pipelines, `anvil_config.json` delta
  actions (`delta_obs_t`, `delta_sequential`, `delta_exclude_joints`), and images
  letterboxed to the model's input size.
- CLI: `yam policy CHECKPOINT_OR_SPEC -t ssh://gpu-box --fps 15 --seconds 60 --task "..."`.

## Teleoperation

| Device | How |
|---|---|
| Keyboard | `yam teleop keyboard -t <target>`. 1/2/b selects left/right/both. w/s, a/d, q/e move x, y, z. i/k, j/l, u/o change pitch, yaw, roll. Space toggles the gripper, h homes, [ ] halve/double the step. Works in a plain terminal |
| SpaceMouse | `yam teleop spacemouse --arm left -t <target>` (`pip install openyam-bench[teleop]`, HID access). Push the cap away = TCP +x. Left button toggles the gripper, right button switches arm |
| Quest 3S | open `http://<server>:8765/teleop` in the Quest Browser and press Enter VR (`yam teleop quest` prints these steps). WebXR needs a secure context: use `adb reverse tcp:8765 tcp:8765`, then `http://localhost:8765/teleop`. Grip = clutch (the TCP mirrors controller motion while held), trigger = gripper (analog), A/B = start/stop recording (only when the server runs with `--record-root DIR`), Y = home. Op `teleop.quest`, status `teleop.status`. A plugin of `yam serve`; not loaded by the in-process `mock://` and `anvil://` servers |

Anvil's own Quest app protocol is not public, so the Quest path is our WebXR page with
Anvil's button semantics. Teleop targets are not bounded (NO LIMITS).

## Motion library (`openyam_bench.control`)

These are pure numpy and run anywhere. The server uses them, and demo controllers (the pour demo in `sim/`)
use them directly.

- `Chain.from_urdf(urdf, base_link, tip_link, joint_prefix="")`, with `.fk(q) -> Pose`,
  `.frames(q)`, `.jacobian(q)` (6×N, `[v; w]`), and
  `.ik(target, seed=None, *, position_only=False, tol_m=1e-4, tol_rad=1e-3, ...) -> IKResult(q, position_error, rotation_error, iterations, success)`.
  `bench.description.arms["left"].chain()` builds it from URDF
  (`assets/openyam/urdf/openyam.urdf`, or the bundled copy outside a checkout).
- `min_jerk(q0, q1, duration=None, *, peak_vel=1.0, peak_acc=4.0, rate_hz=100)`,
  `retime(waypoints, *, peak_vel, peak_acc, speed=1.0)`,
  `cartesian_line(chain, q_start, target, *, duration=None, lin_speed=0.2, ang_speed=1.0)`.
  Each returns a `Trajectory(times, positions, velocities=None)` with `.sample(t)`,
  `.resample(hz)` and `.duration`. Timings are nominal: an explicit `duration` is used exactly, and nothing is
  stretched or clamped.

## Server and CLI

```
yam [-v] serve [--backend isaac|mock|anvil] [--host 0.0.0.0] [--port 8765] [--mode realtime|fast|paused]
          [--stage USD] [--robot auto|openyam|standin] [--physics-hz 240] [--device cpu|cuda:0]
          [--gain-scale 1.0] [--gravity ff|off|none] [--gui] [--rosbridge-port 9090] [--ros2]
          [--no-teleop] [--record-root DIR] [--devbox HOST --devbox-port 9090]
yam status | home [--path|--dehome] | jog | snapshot | record | replay | teleop keyboard|spacemouse|quest | policy   [-t TARGET]
yam specs [--sync | --check]   # the geometry/gains derived from specs + URDFs
```

The default backend of `yam serve` is `isaac`; use `--backend mock` on a machine without Isaac. Per-command flags:
[Control overview, the yam CLI](reference/control.md#the-yam-cli) or `yam <command> --help`.

Isaac backend (`openyam_bench/server/isaac.py`; Isaac Sim 6.2 / Isaac Lab 3.0, experimental
core API, headless):

- Loads `scenes/bench/openyam_bench.usda` with `robot=openyam`, i.e. yam-model's
  `assets/openyam/usd/openyam_bimanual.usda`. `--robot standin` uses the i2RT YAM instead.
- Physics runs at 240 Hz, stepped by the server. Rendering only happens when a camera is
  read or streamed.
- Actuation follows Anvil's MIT-mode impedance: PhysX drives with Anvil's teleop gains
  (kp `[40, 65, 65, 25, 12, 12]`, kd `[3, 4.5, 4.5, 0.7, 0.2, 0.2]`, times `--gain-scale`).
  Joint limits are removed and efforts/velocities are unlimited.
- `--gravity ff` (default): real gravity on every link, plus the PhysX gravity-compensation
  torque of the current pose added each physics tick. This matches Anvil's feed-forward
  compensation, and a held object is not compensated, as on the real robot.
  `--gravity off` (asset variant `anvil_teleop_nograv`) disables gravity on the arm links,
  which is not 1:1 with a payload. `--gravity none` applies no compensation.
- The gripper runs Anvil's law (see [Gripper](#gripper)) on the asset's `finger_joint1`
  drive; the mimic follower `finger_joint2` is never driven.
- Static props (`mass=0`) stay static: the backend only builds rigid-body views for prims
  that already have `RigidBodyAPI`.
- Wrist cameras get a 2 cm near plane. The SDK's optical frame sits inside the asset's
  12 mm lens-barrel visual, so with the asset's 1 cm near plane the camera renders its own
  barrel as a black disc.
- Measured on twin v2 (`tools/measure.py` through the SDK on a GPU box, 2026-11-11,
  gravity ff):

  | Check | Result |
  |---|---|
  | arm bases read from the stage vs URDF | exact to 0.01 mm: `(0.07974, 0.3055, 0.04001)`, `(0.07974, -0.3045, 0.04001)` |
  | home error | 0.0029 rad |
  | hold error, `[0.3, 1.0, 0.8, -0.3, 0.4, 0.5]` held 3 s | 0.0058 rad. v2 has PhysX joint friction (0.3-1 N·m) that the impedance gains do not fully overcome; own validation measures 0.0043 rad for `anvil_teleop` |
  | 5 cm linear `move_to` | 1.1 mm / 0.13° 0.3 s after the move, 1.3 mm / 0.15° at 1.3 s |
  | gripper close (no object) | -0.0009 in 0.15 s; inside the 3 mm threshold the feed-forward has ramped out and the PD stops against finger friction |
  | gripper open | 0.047 in 1.2 s (PD only: kd/kp = 0.4 s) |
  | 30 mm cylinder | stops at 0.0143, squeeze within 15% of 0.8 N·m + PD (`tests/test_isaac.py`) |
  | cameras | top at the spec frame, median depth 1.0 m; wrist median depth 0.77 m (fingers + table) |
  | realtime factor, idle server | 0.79 (box shared with a 4K path-traced render) |

On a GPU box run `yam serve --backend isaac --port N [serve args]` from a checkout, inside the Isaac Lab Python
environment (`$OPENYAM_REPO` points the server at another checkout). Each server uses about 2–3 GB of GPU memory.

## ROS compatibility

The server can look like an Anvil Devbox. The rosbridge v2 facade (`--rosbridge-port 9090`,
on by default for `yam serve` with a sim backend; not started for `--backend anvil` or by the
in-process `mock://`/`anvil://` servers) serves Anvil's topics, so roslibjs, roslibpy and Foxglove tools written for
the Devbox work on the twin:

| Topic | Type | Dir | Rate |
|---|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` (alphabetical names) | out | 500 Hz (capped by sim rate) |
| `/tf`, `/tf_static`, `/robot_description` | TF, URDF string | out | 100 Hz / latched |
| `/ee_pose_{left,right}` | `anvil_msgs/CommandedEEPose` (frame `world`; the package name `anvil_msgs` is our stand-in, Anvil's is not public) | out | 100 Hz |
| `/follower_{l,r}_forward_position_controller/commands` | `Float64MultiArray [joint1..6, finger_joint1]` | in | any |
| `/commanded_ee_{left,right}` | `anvil_msgs/CommandedEEPose` | in | any |
| `/quest_teleop/{left,right}_target_pose` | `geometry_msgs/PoseStamped` | in | any |
| `/cam_<name>/image_raw/compressed`, `/cam_<name>/camera_info` | JPEG `CompressedImage`, `CameraInfo` | out | 60 Hz (subscribe with `throttle_rate`) |

Services: `/rosapi/topics`, `/rosapi/topic_type`. `--ros2` additionally mirrors the same
topics on DDS through `rclpy` when ROS 2 Jazzy is available.

## Wire protocol

`openyam-bench/1` runs over WebSocket (default port 8765) using msgpack binary frames, or
JSON text frames with the same schema. The first request must be `hello`.

```
request   {"id": 7, "op": "arm.move_joints", "args": {...}}
response  {"id": 7, "ok": true, "result": ...}  |  {"id": 7, "ok": false, "error": {"code": "...", "message": "..."}}
event     {"ev": "state", "seq": 123, "data": {...}}
```

numpy arrays travel as msgpack ext type 1. Ops: `hello`, `state.get`, `subscribe`/`unsubscribe`
(state, camera, events), `arm.servo_joints`, `arm.servo_pose`, `arm.set_velocity`,
`arm.set_effort`, `arm.move_joints`, `arm.move_pose`, `arm.trajectory`, `arm.stop`, `arm.ik`,
`gripper.command`, `motion.wait`, `motion.cancel`, `robot.home`, `action.send`,
`observation.get`, `camera.read`, `camera.add`, `camera.remove`, `world.list`,
`world.spawn`, `world.remove`, `world.set_pose`, `world.reset`, `world.fluid`, `sim.info`,
`sim.step`, `sim.mode`, `sim.reset`, `record.start`, `record.stop`, `record.status`, plus
plugin ops (`teleop.quest`, `teleop.status`). The authoritative table is
`openyam_bench.protocol.OPS`.

Clients ignore unknown description fields, so older clients keep working against newer
servers.

## Errors

Every failure raises `openyam_bench.RemoteError(code, message)`. The codes are:
`bad_request`, `unknown_op`, `protocol`, `ik_failed`, `cancelled`, `timeout`,
`unsupported` (the backend cannot do this, e.g. effort control on the real robot),
`not_found` and `internal`. No error is ever raised for a "limit".

## Performance

The realtime factor (RTF) is simulation seconds per wall second. Measured on 2026-11-11 on
a GPU box (RTX PRO 4500 Blackwell 32 GB, CPU PhysX at 240 Hz, real OpenYAM asset in the
bench scene). The box was shared with three bench servers and another 17 GB Isaac
process.

| Workload | RTF |
|---|---|
| idle server, state stream at 100 Hz | 0.77 |
| recording 3 cameras at 30 fps, 640×480 RGB (LeRobot + MCAP) | 0.40 |
| top camera streamed as JPEG through an SSH tunnel | 24 frames/s |
| server start, asset cached | 11.5 s |

RTF depends on the box's CPU and GPU load. On a quiet box expect higher numbers, and
measure with `bench.sim.info()` twice over a known wall interval. When RTF is below 1:

- Simulation time stays the clock. Datasets are exactly 30 fps in sim time, and
  `action`/`observation.state` stay aligned with the images. Only wall-clock pacing slows
  down: teleop in `realtime` mode feels like slow motion.
- `PolicyRunner(sync="sim")` makes policy rollouts exact regardless of machine speed. The
  twin pauses, and each action is followed by exactly `1/fps` of simulation. Inference time
  does not leak into the dynamics, so results are reproducible from run to run.
- For scripted data generation, use `bench.sim.fast()` or `pause()` + `step(n)`. The
  recorder is driven by simulation time in every mode.

## Real robot

The steps below are for a Devbox on Anvil's legacy ROS 2 software (`anvil-loader`, rosbridge on port 9090). A Devbox on
the current software (Anvil's SDK under the Anvil web app on port 8026) has no rosbridge: bring it up with the OpenYAM
portal, see [Bring up the real bench](guides/integration.md).

The day a legacy Devbox arrives:

1. On the Devbox (Anvil docs): `cd ~/anvil-loader`. In `.env.config`, choose a
   forward-position arms config (`ARMS_CONTROL_CONFIG_FILE=openyam_quest_teleop.yaml` or
   `openyam_inference.yaml`). Set `ENABLE_VR_TELEOP=false` while scripting so the Quest
   bridge does not publish competing commands. Then run `docker compose up`, and the arms
   home. Open TCP 9090 (rosbridge) to your machine.
2. Read-only check first:
   `yam status -t anvil://<devbox-ip>`. This reads `/joint_states` and `/ee_pose_*`.
   `yam snapshot -t anvil://<devbox-ip> --camera wrist_l wl.png` reads a camera.
3. Set the third camera's name from `ros2 topic list` on the Devbox:
   `export OPENYAM_TOP_CAMERA=<name>`.
4. Small moves, with your own safety layer ready (NO LIMITS: nothing in this stack clamps).
   Joint space first: `yam jog -t anvil://<devbox-ip> --arm left --joint 6 --delta 0.05 --speed 0.2`.
   Before Cartesian moves (`yam jog ... --dz 0.01`, `move_to`), compare `arm.tcp` (Anvil's
   `/ee_pose_*`) with `arm.fk(arm.q)` (our model): Anvil's `world` frame may not be ours
   ([frame check](guides/real-arms.md#staged-bring-up)). Then `bench.home()`.
5. Record with the same calls as in sim. Episodes land on your machine (`anvil://` runs the
   server locally), or record MCAP on the Devbox with Anvil's own recorder and convert it
   with `mcap-convert`.

`anvil://` runs an in-process `BenchServer` on the `AnvilBackend`, which uses the same
planner, IK, recorder and policy runner as the twin. It reads `/joint_states` (by name),
`/ee_pose_*` and the camera topics. It writes
`/follower_{l,r}_forward_position_controller/commands` only when an arm's command changes,
because ros2_control forward controllers hold the last command.

| Item | Status |
|---|---|
| Anvil topic names, message layouts, joint order, gripper units, ready pose, gains | taken from public sources (anvil-embodied-ai, anvil-loader, docs.anvil.bot), see anvil-interface.md |
| `AnvilBackend` against a rosbridge server | verified in `tests/test_ros.py` against the mock bench plus our rosbridge facade acting as a fake Devbox: connect, state, commands only on change, cameras, unreachable host fails fast |
| `AnvilBackend` against a real Devbox | **never run** (as of 2026-11-12; the kit has not been set up) |
| Recording layout vs Anvil's converter | verified: MCAP → `mcap-valid` + `mcap-convert` == direct LeRobot output |
| LeRobot checkpoint loading | follows Anvil's `model_loader.py`. Not yet run with a real Anvil-trained checkpoint |
| the real Devbox: rosbridge v2 JSON on :9090 | **untested** (INFERRED from the web app's `ROS_WS_ENDPOINT`) |
| Anvil's `world` frame vs our bracket frame | **unknown** (an open question for Anvil). Joint-space commands are unaffected; Cartesian targets may need an offset |
| third camera topic name, `/ee_pose_*` on every build | **unknown** (env override; falls back to model FK) |
| gripper squeeze torque per command | **not transmitted**: the Devbox config sets `gripper_feedforward_torque` |
| effort control on the real arms | **unsupported** (forward position controllers only) |
| velocity control on the real arms | emulated: `set_velocity` is integrated into position targets by the shared controller at the local 100 Hz loop and published as positions |
| camera frames on the real arms | RGB only, at the streamed resolution (intrinsics scaled from the description, not calibrated); `frame.pose` is the identity, not the camera pose in `world` |
| Quest 3S with Anvil's own app | **not public**. Our WebXR page drives the twin; on the real robot use Anvil's app |

Step-by-step bring-up, what differs on hardware and how to record there:
[Switch to the real arms](guides/real-arms.md).

## Tests

```bash
.venv/bin/python -m pytest -q          # no GPU: protocol, client, kinematics, specs, recorder, ROS, teleop, policy
# on a GPU box, inside the Isaac venv (pydeps adds pytest/pyarrow/av/mcap without touching the venv):
PYTHONPATH=.:<pydeps-dir> python -m pytest -q -m isaac tests/test_isaac.py
```

The unit suite gives 73 passed, 1 skipped (as of 2026-11-12, about a minute on Python 3.12 with
`.[dev]`). `pyproject.toml` deselects the `isaac` marker by default. CI runs the unit suite on pull requests and on pushes to
`main` (Python 3.12).

`tests/test_isaac.py` is the Isaac regression suite:

- spawn 7 boxes, step, remove them, step, check the arms still read and track, and re-spawn
  a removed name;
- hold a pose under gravity feed-forward;
- arm bases and the top and wrist cameras sit at the spec frames;
- the gripper closes and opens with `finger_joint2` following `finger_joint1`;
- closing on a static 30 mm cylinder stops at its radius with the feed-forward squeeze.

Kit cannot shut down cleanly inside pytest, so `tests/conftest.py` ends the process after
the summary with pytest's own exit status.

`python tools/measure.py [ws://127.0.0.1:8766]` measures a running server through the
public client (home, hold, linear move, gripper, cameras, RTF) and prints JSON. It moves both
arms, so point it only at a server you own.
