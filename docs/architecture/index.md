# How the pieces fit

The repository is a pipeline. Numbers go into `specs/`, models are built from them in `assets/`, the stage in
`scenes/` composes the models into a studio room, and `openyam_bench` drives the stage, a mock, or the real robot
through one API. `orb/` and `sim/` are two more consumers of the same models.

```mermaid
flowchart TB
  classDef default fill:transparent,stroke:#9e9e9e,stroke-width:1px
  SRC[Sources: Anvil SDK 2.0.0b4 numbers, Menagerie meshes,<br/>Anvil gripper CAD, shop and setup photos]
  SPECS[specs/openyam.yaml]
  ASSETS[assets/openyam + assets/kit<br/>URDF, MJCF, USD]
  SCENE[scenes/bench/openyam_bench.usda<br/>bench in a studio room]
  ORB[orb/<br/>OrbLang kit]
  BENCH[openyam_bench<br/>SDK, CLI, server]
  SIM[sim/<br/>pour bakes]
  REN[stills, videos<br/>not in git]
  DEV[Anvil Devbox<br/>real arms]
  SRC --> SPECS --> ASSETS
  ASSETS --> ORB
  ASSETS --> SCENE
  SPECS --> BENCH
  SCENE --> BENCH
  SCENE --> SIM
  BENCH --> SIM
  SIM --> REN
  BENCH --> DEV
```

## The layers

| Layer | Directory | Input | Output | Page |
|---|---|---|---|---|
| Spec dossier | [`specs/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/specs) | Anvil SDK numbers, docs, shop data, CAD, photos | `openyam.yaml`: every number with its source and confidence | [Specs dossier](../reference/specs.md) |
| Models | [`assets/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/assets) | `specs/openyam.yaml`, Menagerie meshes, gripper STEP | Arm URDF, MJCF and USD (single arm, left and right followers, bimanual); kit USDs | [Models and assets](../reference/models.md) |
| Scenes | [`scenes/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/scenes) | The models | `scenes/bench/openyam_bench.usda` composed stage (bench, table, studio room) | [Scenes](../reference/scenes.md) |
| Control | [`openyam_bench/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/openyam_bench) | The stage, the URDFs, the specs | One Python API over three targets; recording; teleop; policies | [Control overview](../reference/control.md) |
| Orb | [`orb/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/orb) | The URDFs and specs | OrbLang library and the bench scene | [Orb](../reference/orb.md) |
| Physics tasks | [`sim/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/sim) | The bimanual USD, the stage, `openyam_bench.control` | Baked frame caches of the pours | [Pour videos](../reference/physics.md) |
| Renders | not in git | Stage and bakes | 4K stills and videos | [Rendering](../guides/rendering.md) |
| Tools | [`tools/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/tools) | | `measure.py` (server measurements), the Jane asset bundle tool, the quickstart card, the Praxis-1 bridge | |

## One API, three targets

```mermaid
flowchart LR
  classDef default fill:transparent,stroke:#9e9e9e,stroke-width:1px
  CODE[Your code<br/>openyam_bench.connect]
  CODE -->|mock://| MOCK[Mock backend<br/>in process, no GPU]
  CODE -->|WebSocket + msgpack<br/>openyam-bench/1, port 8765| SERVER[yam serve]
  SERVER --> ISAAC[Isaac backend<br/>scenes/bench/openyam_bench.usda]
  CODE -->|anvil://devbox-ip<br/>rosbridge, port 9090| LEGACY[Anvil Devbox, legacy software<br/>ROS 2 stack, real arms]
  PORTAL[OpenYAM portal<br/>on the Devbox] -->|REST + WebSocket<br/>port 8026| DEVBOX[Anvil Devbox, current software<br/>Anvil web app + SDK, real arms]
```

The real arms have two paths. On Anvil's current software (since late November 2026) the OpenYAM portal drives them
through the Anvil web app on port 8026: see [Bring up the real bench](../guides/integration.md). The SDK's
`anvil://` target still speaks to the legacy ROS 2 stack through rosbridge on port 9090.

The same calls (`bench.left.move_to(...)`, `bench.right.gripper.close()`, `bench.cameras.top.read()`) work against
each target. The Isaac server also runs a rosbridge v2 facade on port 9090 that mirrors the Devbox's ROS topics, so
tools written for the real robot can talk to the twin. Start with the [Quickstart](../quickstart.md).

## What regenerates what

When a number changes, rebuild downstream in this order. Each step has its own validation.

| You changed | Then run | Validates with |
|---|---|---|
| `specs/openyam.yaml` | `assets/openyam/tools/build_openyam.py`, then the USD post-processing on a GPU box | `assets/openyam/tools/validate_isaac.py` on Isaac 6.2 and 6.1 ([Models and assets](../reference/models.md)) |
| Kit numbers | the kit tools in `assets/kit/tools/` | Isaac drop and load checks ([Models and assets](../reference/models.md)) |
| Arm URDFs or specs | `yam specs --sync` to refresh the snapshot bundled with `openyam_bench` | `yam specs --check`; `tests/test_specs.py` fails when the snapshot drifts |
| Arm URDFs or specs | `orb/tools/regen.sh` | Orb drive checks in MuJoCo and Isaac ([Orb](../reference/orb.md)) |
| Assets or the stage | `scenes/bench/tools/build_bench.py`. The stage references the asset files, but the generator copies their op order, the camera-bar pose per bracket variant and the lift range | `scenes/tools/check_stage.py` ([Scenes](../reference/scenes.md)) |
| Anything the pours use | re-bake, re-render, re-encode | the bake report: poured, left, spilled ([Pour videos](../reference/physics.md)) |

## Where things run

| Machine | What runs there |
|---|---|
| Any laptop or workstation | The SDK and CLI, the mock backend, the unit tests, the asset build (`build_openyam.py`), Orb regeneration, this site |
| A GPU box (Isaac Sim 6.2 and 6.1) | The Isaac server, USD post-processing and validation, stage checks, pour bakes, renders ([Rendering](../guides/rendering.md)) |
| The Anvil Devbox | Anvil's SDK and web app (port 8026) driving the real arms, and the OpenYAM portal next to them ([Bring up the real bench](../guides/integration.md)); on Anvil's legacy software, the ROS 2 stack that `anvil://` reaches through rosbridge ([Switch to the real arms](../guides/real-arms.md)) |
| CI (GitHub Actions) | The unit tests and the portal acceptance suite on every push and pull request |
