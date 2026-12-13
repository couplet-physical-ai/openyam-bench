# openyam-bench

A 1:1, controllable Isaac Sim digital twin of the **Anvil Robotics bimanual OpenYAM Quest Teleop Kit**: two OpenYAM
6-DoF arms on Anvil's bimanual bracket, one gripper per arm, three 60 FPS cameras, Quest 3S teleop, the Anvil Devbox
2.0 and the Wheeled Lift Base. One Python API drives the Isaac twin, a CPU MuJoCo twin, a GPU-free mock, and the real
arms through the Devbox.

Use it to prototype two-handed tasks, record demonstrations (LeRobot v3 and MCAP) and run robot-learning policies
before and alongside the real robot.

**Documentation:** [`docs/index.md`](docs/index.md) (an mkdocs site, `mkdocs.yml` at the root). Rules and names
every change follows: [CONTRACT.md](CONTRACT.md).

## Quick start

```bash
git clone https://github.com/couplet-physical-ai/openyam-bench && cd openyam-bench
uv venv -p 3.12 && uv pip install -e '.[dev]'
.venv/bin/python -m pytest -q          # unit tests, no GPU needed
```

```python
import openyam_bench as yam

bench = yam.connect("mock://")         # or an Isaac server, or "anvil://<devbox-ip>" (legacy Anvil ROS 2 stack)
bench.home()
bench.left.move_by(dz=-0.05)
bench.right.gripper.close()
```

More in the [Quickstart](docs/quickstart.md).

## Operate the real bench

On Anvil's current Devbox software (the Anvil web app on port 8026), the real arms are run from the OpenYAM portal, a
local web app installed on the Devbox as a user service. It covers the doctor, camera mapping, arming, jog and home,
Jane tasks, and recording with LeRobot v3 and MCAP export. The installer is
[`portal/install.sh`](portal/install.sh); its reference is [`portal/ops/README.md`](portal/ops/README.md).

The portal listens on `127.0.0.1:8787`; reach it from the Devbox screen or an SSH tunnel.
`--listen <devbox-private-ip>` serves it on the VLAN over plain HTTP, so use it only on an isolated robot VLAN. The
portal passed its browser acceptance suite on simulated arms ([evidence](docs/guides/acceptance.md)); it has not
moved the real arms yet. Then follow [Bring up the real bench](docs/guides/integration.md) (unbox to first motion,
Jane and recording) and [Troubleshooting](docs/guides/troubleshooting.md). The one-page quickstart card is built
from [`tools/quickstart/`](tools/quickstart/).

## Layout

| Directory | Contents | Docs |
|---|---|---|
| [`specs/`](specs/) | Spec dossier: every number with its source and confidence (`openyam.yaml`) | [Specs dossier](docs/reference/specs.md) |
| [`assets/`](assets/) | URDF, MJCF and USD of the arms (twin v2, Anvil SDK numbers) and the kit (lift base, Devbox, cameras, Quest 3S) | [Models and assets](docs/reference/models.md) |
| [`scenes/`](scenes/) | The composed bench stage in a plain studio room | [Scenes](docs/reference/scenes.md) |
| [`openyam_bench/`](openyam_bench/) | Python control interface: SDK, CLI, server (mock, MuJoCo, Isaac, Anvil backends), teleop, recording, policies, ROS, the portal | [Control overview](docs/reference/control.md) |
| [`sim/`](sim/) | Physics tasks: the bimanual pours (water, mercury, steel balls) | [Pour videos](docs/reference/physics.md) |
| [`orb/`](orb/) | The kit in OrbLang | [Orb](docs/reference/orb.md) |
| [`tools/`](tools/) | Measurement and bundle tools, the quickstart card source (`tools/quickstart/`), the Praxis-1 bridge | |
| [`portal/`](portal/) | The portal installer, its `openyam-portal` ops command and the acceptance suite | [Bring up the real bench](docs/guides/integration.md) |
| [`docs/`](docs/) | The documentation site (`mkdocs.yml` at the root) | |
| [`tests/`](tests/) | Unit tests and Isaac tests (GPU box) | |

## Status

2026-12-12: the OpenYAM portal, its installer, the bring-up guide and the quickstart card target Anvil's current Devbox
software (Anvil web app, port 8026). The portal passed its acceptance suite on the mock (267 of 267 checks) and the
MuJoCo twin (315 of 315). None of it has run on a real Devbox yet.

2026-11-12: the twin, the control interface, the scene, the Orb kit and three 4K physics pour videos were done. The
`anvil` backend had not run against a Devbox. Praxis-1 was tried and dropped.

## NO LIMITS

No joint, velocity or effort limits, workspace bounds, e-stops or rate limits in the server, backends, shared motion
code or models. Safety limits live only in the controls layer. See
[Conventions and NO LIMITS](docs/reference/conventions.md).
