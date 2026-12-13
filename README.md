# openyam-bench

A controllable digital twin of the **Anvil Robotics bimanual OpenYAM Quest Teleop Kit** (two OpenYAM 6-DoF arms on
the bimanual bracket, a gripper per arm, three 60 FPS cameras, the Anvil Devbox 2.0 and the Wheeled Lift Base), and
one Python API that drives it. The same code talks to:

| Target | What it is | Needs |
|---|---|---|
| `mock://` | in-process stand-in: numpy kinematics, simple rendered cameras | nothing |
| MuJoCo twin | CPU physics twin of the bench, used by the portal's `--mode mujoco` | the `twin` extra |
| Isaac twin | Isaac Sim 6.2 / Isaac Lab 3.0 stage with the real OpenYAM asset, PhysX and RTX cameras | an NVIDIA GPU box |
| `anvil://<devbox-ip>` | the real arms through the Devbox | the kit |

It also ships the **OpenYAM portal**, a local web app for operating the bench (doctor, camera mapping, arming, jog and
home, recording to LeRobot v3 and MCAP, Jane tasks), the URDF/MJCF/USD models of the kit with a sourced spec dossier,
an OrbLang version of the kit, and the physics pour demos. Jane's lineages 13 and 14 ran against the version tagged
`jane/l13`.

## Install

Python 3.10 or newer (3.12 is what CI runs). From a clone:

```bash
git clone https://github.com/couplet-physical-ai/openyam-bench && cd openyam-bench
python3 -m venv .venv && . .venv/bin/activate
pip install -e '.[portal,twin,dev]'
```

or with [uv](https://docs.astral.sh/uv/):

```bash
uv venv -p 3.12 && uv pip install -e '.[portal,twin,dev]'
```

The extras: `portal` (the web app and recording), `twin` (MuJoCo for the CPU twin), `dev` (tests), `record` (LeRobot
v3 and MCAP writing without the portal), `images`, `teleop` (SpaceMouse), `lerobot` (policies).

## Run the portal on the MuJoCo twin

```bash
MUJOCO_GL=egl python -m openyam_bench.portal --mode mujoco
```

`MUJOCO_GL` picks MuJoCo's offscreen renderer for the camera images: `egl` on a machine with a GPU driver, `osmesa`
(`apt-get install libosmesa6`) anywhere else, nothing on macOS. The portal listens on `127.0.0.1:8787` and prints an
operator link once; open it in a browser (`python -m openyam_bench.portal --print-link` prints it again). State,
settings and recorded datasets live in `~/.local/share/openyam-portal` (`--root` to change it).

Without MuJoCo, the stand-in simulator needs nothing:

```bash
python -m openyam_bench.portal --mode mock
```

Both modes are simulation only. On the real bench the portal runs on the Devbox as a user service with
`--mode anvil`, installed from the latest GitHub Release:

```bash
curl -fsSL https://github.com/couplet-physical-ai/openyam-bench/releases/latest/download/install.sh | bash -s -- --host 127.0.0.1
```

See [Bring up the real bench](docs/guides/integration.md) and [`portal/ops/README.md`](portal/ops/README.md).
Jane's model layer is optional and provider-neutral (`JANE_LLM_API`, `JANE_LLM_BASE_URL`, `JANE_LLM_API_KEY`,
`JANE_LLM_MODEL`); without it she answers from her fast layer.

## Drive the bench from Python

```python
import openyam_bench as yam

bench = yam.connect("mock://")          # or "ssh://<gpu-host>" for an Isaac server, "anvil://<devbox-ip>" for the arms
bench.home()
bench.left.move_by(dz=-0.05)            # metres, in the bench frame
bench.right.gripper.close()
frame = bench.cameras.top.read()        # rgb, K, pose
print(bench.left.q)                     # joint positions, rad
bench.close()
```

The `yam` command does the same from a shell (`yam status -t mock://`, `yam serve --backend mock`, `yam --help`).
More in the [Quickstart](docs/quickstart.md) and the [Python API reference](docs/api.md).

## Tests

```bash
MUJOCO_GL=egl python -m pytest -q          # or MUJOCO_GL=osmesa; no GPU needed
```

The Isaac regression suite (`-m isaac`) runs only on a GPU box with Isaac Sim. Tests that need Jane's compiled library
and weights skip when those files are absent; get them with `python tools/portal_jane_bundle.py fetch-weights` and
`python tools/portal_jane_bundle.py build-ext` (needs `rustup`; see
[`portal-assets/jane/README.md`](portal-assets/jane/README.md#get-the-large-files)).
The browser acceptance suite for the portal is in [`portal/acceptance/`](portal/acceptance/README.md):

```bash
pip install playwright==1.66.0 && python -m playwright install chromium
python portal/acceptance/run.py --mode mock
```

## Layout

| Directory | Contents |
|---|---|
| [`openyam_bench/`](openyam_bench/) | The SDK, CLI, bench server (mock, MuJoCo, Isaac, Anvil backends), recording, teleop, policies, ROS bridge, the portal and the Jane integration |
| [`portal/`](portal/) | The portal installer, its `openyam-portal` ops command, the release archive builder and the acceptance suite |
| [`portal-assets/jane/`](portal-assets/jane/) | Jane's pinned champion library and harness, checked against `MANIFEST.json` |
| [`specs/`](specs/) | Spec dossier: every number with its source and confidence (`openyam.yaml`) |
| [`assets/`](assets/) | URDF, MJCF and USD of the arms and the kit (lift base, Devbox, cameras, Quest 3S) |
| [`scenes/`](scenes/) | The composed Isaac bench stage in a plain studio room |
| [`sim/`](sim/) | Physics pours (water, mercury, steel balls) on the Isaac twin |
| [`orb/`](orb/) | The kit in OrbLang ([Orb](https://github.com/couplet-physical-ai/orb)) |
| [`tools/`](tools/) | Measurement, Jane bundle and quickstart-card tools |
| [`docs/`](docs/) | The documentation (an mkdocs site: `pip install -r docs-requirements.txt && mkdocs serve`) |
| [`tests/`](tests/) | Unit and integration tests |

## NO LIMITS

No joint, velocity or effort limits, workspace bounds, e-stops or rate limits in the server, backends, shared motion
code or models. Vendor ranges are kept as reference data only. Safety limits live only in the controls layer: your
controller, policy wrapper or the portal's operator controls. See
[Conventions and NO LIMITS](docs/reference/conventions.md) and [CONTRACT.md](CONTRACT.md).

## Licence

Apache-2.0 ([LICENSE](LICENSE)), with per-path exceptions listed in [REUSE.toml](REUSE.toml): the Menagerie-derived arm
meshes are MIT, the gripper meshes derived from Anvil's anvil-gripper-hw (and the arm USDs that embed them) are
CERN-OHL-S-2.0, and the Inter font is OFL-1.1. Third-party content, the Anvil SDK provenance statement and trademarks are
in [NOTICE](NOTICE). This project is not affiliated with Anvil Robotics.
