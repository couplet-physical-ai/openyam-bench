# openyam_bench quickstart: zero to moving arms in 5 minutes

`openyam_bench` drives the Anvil OpenYAM bimanual bench with one Python API. The same
code runs against three targets:

| Target | What it is | Needs |
|---|---|---|
| `mock://` | in-process stand-in twin (numpy kinematics, wireframe cameras) | nothing |
| `gpu-box` (any host name) | the Isaac Sim 6.2 digital twin (real OpenYAM asset, PhysX, RTX cameras) | SSH to a GPU box running `yam serve` |
| `anvil://<devbox-ip>` | the real robot, through the Anvil Devbox rosbridge | the Devbox on your network |

Full reference: [api.md](api.md). What the real stack exposes and how we mirror it:
[anvil-interface.md](anvil-interface.md).

## 1. Install (1 minute)

```bash
git clone https://github.com/couplet-physical-ai/openyam-bench && cd openyam-bench
uv venv -p 3.12 && uv pip install -e '.[dev]'        # dev = record + images + pytest
.venv/bin/python -m pytest -q                         # ~45 s, no GPU needed
```

Extras: `record` (LeRobot v3 writing: pyarrow, av), `images` (Pillow), `teleop`
(keyboard + SpaceMouse), `lerobot` (to run LeRobot policies).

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
ssh gpu-box 'cd ~/openyam-bench && yam serve --backend isaac --port 8765'
```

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

Recording happens on the server, timed by simulator time, in exactly the layout Anvil's
`mcap-convert` produces (`observation.state`/`action` float32[14], 3 h264 videos, 30 fps):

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
  `http://<server>:8765/teleop` ([api.md, Teleoperation](api.md#teleoperation)).
- ROS tools: the server also speaks rosbridge v2 on `:9090` with Anvil's topic names.
- The real robot: [api.md, Real robot](api.md#real-robot).
