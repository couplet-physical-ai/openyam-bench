# openyam_bench quickstart: zero to moving arms in 5 minutes

`openyam_bench` drives the Anvil OpenYAM bimanual bench with one Python API. The same
code runs against three targets:

| Target | What it is | Needs |
|---|---|---|
| `mock://` | in-process stand-in twin (numpy kinematics, wireframe cameras) | nothing |
| `gpu-box`, `ssh://gpu-box`, `host:8765` | the Isaac Sim 6.2 digital twin (real OpenYAM asset, PhysX, RTX cameras), served by `yam serve` on a GPU box | SSH to the box and a running server (step 3) |
| `anvil://<devbox-ip>` | the real robot, through the legacy Anvil ROS 2 stack (rosbridge, port 9090) | a Devbox still on Anvil's legacy software, on your network |

Devboxes on Anvil's current software (the Anvil web app on port 8026, since late November 2026) run no rosbridge.
Bring those up with the OpenYAM portal instead, installed on the Devbox with one command:

```bash
curl -fsSL https://raw.githubusercontent.com/couplet-physical-ai/openyam-bench/main/portal/install.sh \
  | bash -s -- --host 127.0.0.1
```

The full walk-through is [Bring up the real bench](guides/integration.md). To try the portal first, run it on the
MuJoCo twin on any machine: `python -m openyam_bench.portal --mode mujoco`.

Map of the stack: [Control overview](reference/control.md). Full reference: [api.md](api.md). What the real stack
exposes and how we mirror it: [anvil-interface.md](anvil-interface.md).

## 1. Install (1 minute)

```bash
git clone https://github.com/couplet-physical-ai/openyam-bench && cd openyam-bench
uv venv -p 3.12 && uv pip install -e '.[dev]'        # dev = record + images + pytest
.venv/bin/python -m pytest -q                         # 73 passed, 1 skipped; about a minute, no GPU
```

Extras: `record` (LeRobot v3 and MCAP writing: pyarrow, av, Pillow, mcap), `images` (Pillow, for JPEG/PNG frames),
`teleop` (SpaceMouse; keyboard teleop needs nothing), `lerobot` (to run LeRobot policies), `dev` (the test
dependencies plus everything `record` needs).

## 2. Move the arms without a GPU (1 minute)

```python
import openyam_bench as yam

bench = yam.connect("mock://")        # same API as the twin and the real robot
bench.home()                          # Anvil's ready pose [0, 0.55, 0.573, 0.2, 0, 0], gripper 0.044

print(bench.left.q)                   # joint1..joint6, rad
print(bench.left.tcp)                 # follower_l_hand_tcp in the bench "world" frame

bench.left.move_by(dz=-0.05)                               # 5 cm down, world axes
bench.right.move_to(bench.right.tcp.translated(dx=0.05), linear=True)
bench.right.gripper.close()                                # Anvil -0.003 m, squeeze 0.8 N*m
bench.right.gripper.open()                                 # 0.05 m

frame = bench.cameras.top.read(depth=True)                 # rgb (480, 640, 3), depth, K, pose
frame.save("top.png")
bench.close()
```

## 3. The Isaac twin on a GPU box (2 minutes)

`gpu-box` below stands for any machine with Isaac Sim 6.2 / Isaac Lab 3.0 and an NVIDIA GPU (a server uses about
2-3 GB of GPU memory). Start a server there from a clone of this repo, inside the Isaac Lab Python environment:

```bash
ssh -o BatchMode=yes -o ConnectTimeout=10 gpu-box \
  'cd ~/openyam-bench && yam serve --backend isaac --port 8765'
```

The script serves the checkout at `~/openyam-bench` on the box (override with
`OPENYAM_REPO`), so make sure that checkout has the code you want. Without a GPU box,
`yam serve --backend mock` gives you a local server with the same protocol.

Then from a workstation (or any machine with SSH to the box):

```python
bench = yam.connect("ssh://gpu-box")   # tunnels ws://localhost:8765 over SSH
bench.home()
bench.left.move_by(dx=0.04, dz=-0.04)
bench.left.gripper.close()
bench.cameras.wrist_l.read().save("wrist_l.png")
```

The CLI does the same:

```bash
yam status -t ssh://gpu-box
yam home   -t ssh://gpu-box
yam jog    -t ssh://gpu-box --arm left --dz -0.02
yam snapshot -t ssh://gpu-box --camera top top.png
```

## 4. Record a LeRobot episode (1 minute)

Recording happens on the server, timed by simulator time, in the layout Anvil's `mcap-convert`
produces (`observation.state`/`action` float32[14], 3 h264 videos, 30 fps):

```python
with bench.recording("datasets/pour", task="pour water into the cup"):
    bench.left.move_by(dz=-0.05)
    bench.left.gripper.close()
```

Paths are on the server. `format="mcap"` writes a Devbox-layout MCAP session instead, and
`format="both"` writes both.

## 5. Run a policy

```python
from openyam_bench.policy import PolicyRunner

runner = PolicyRunner(bench, "outputs/act_pour/checkpoints/last/pretrained_model", sync="sim")
runner.run(seconds=20)
```

Any LeRobot checkpoint (ACT, Diffusion, SmolVLA, Pi0, Pi0.5) loads the way Anvil's inference
node loads it. A plain object with `reset()` and `select_action(obs)` works too
([api.md, Policies](api.md#policies)).

## Next

- Teleop: `yam teleop keyboard`, `yam teleop spacemouse`, or the Quest 3S page at
  `http://<server>:8765/teleop` (`yam teleop quest` prints the setup steps;
  [api.md, Teleoperation](api.md#teleoperation)).
- ROS tools: `yam serve` also speaks rosbridge v2 on `:9090` with Anvil's topic names.
- How the pieces fit: [Control overview](reference/control.md).
- The real robot: [Switch to the real arms](guides/real-arms.md) (untested on hardware as of 2026-11-12).
