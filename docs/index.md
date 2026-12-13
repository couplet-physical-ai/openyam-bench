# OpenYAM bench

A 1:1, controllable Isaac Sim digital twin of the bimanual OpenYAM teleop kit from Anvil Robotics. The same Python code
drives the Isaac twin, a CPU MuJoCo twin, a GPU-free mock, and the real arms through the Anvil Devbox.

![The kit twin: lift base with the Devbox, bracket, both arms, cameras and Quest 3S](media/twin/kit_overview.jpg)

## The kit

| SKU | Item |
|---|---|
| `OY1-QTKIT-D3C2G` | OpenYAM Quest Teleop Kit, dual arms / 3 cameras / 2 grippers: two OpenYAM 6-DoF arms on the bimanual bracket, Anvil Devbox 2.0 (120 V, software preinstalled), three 60 FPS camera modules, two customizable grippers, Meta Quest 3S teleop kit |
| `OY1-SPARES` | OpenYAM backup parts kit: spare joint motors and a full cable set |
| `ACC-LIFTBASE` | Wheeled Lift Base: height-adjustable mobile stand that also holds the Devbox |

Details: [The kit](reference/hardware/index.md).

## The three physics pours

Each pour is one simulation: the left arm grasps a tumbler, the right arm grasps a glass pitcher by its handle,
carries it over and pours. Arms, grasps (contact and friction only), glassware and the load are all simulated in Isaac
Sim 6.1 / PhysX at 480 Hz, then path-traced. The videos are not in the repository; stills of each pour are on
[Pour videos](reference/physics.md).

- **Dyed water.** 500 mL (0.50 kg) in the pitcher; 285.7 mL poured, 0.0 mL spilled.
- **Mercury.** 100 mL (1.353 kg) in the pitcher; 81.4 mL poured, 18.6 mL left clinging to the glass, 0.0 mL spilled.
- **Steel ball bearings.** 1000 balls of 6 mm (0.888 kg); 967 in the tumbler, 1 left in the pitcher, 32 bounced onto
  the table.

![Steel balls pouring from the pitcher into the tumbler](media/pour/poster_balls.jpg)

Numbers, findings and how to reproduce them: [Pour videos](reference/physics.md).

## Where to start

| You want to | Go to |
|---|---|
| Move the arms in five minutes, with or without a GPU | [Quickstart](quickstart.md) |
| See how specs, assets, scenes, the server and Orb fit together | [How the pieces fit](architecture/index.md) |
| Look up a joint name, gain, frame or dimension | [Hardware](reference/hardware/index.md) and the [specs dossier](reference/specs.md) |
| Write code against the bench | [Control overview](reference/control.md) and the [Python API reference](api.md) |
| Bring up the real bench: unbox to first motion, Jane and recording | [Bring up the real bench](guides/integration.md) and [Troubleshooting](guides/troubleshooting.md) |
| Try the operator portal on the simulated bench | `python -m openyam_bench.portal --mode mujoco` and the [acceptance evidence](guides/acceptance.md) |
| Render something on a GPU box | [Rendering](guides/rendering.md) |
| Know the rules every change follows | [Conventions and NO LIMITS](reference/conventions.md) |

## Status (2026-11-12, real robot row 2026-12-12)

| Area | State |
|---|---|
| Arm model | Twin v2: Anvil's own OpenYAM v2 joint origins and inertials (Anvil SDK 2.0.0b4), MuJoCo Menagerie meshes. URDF, MJCF and USD validated on Isaac Sim 6.2 and 6.1 |
| Kit models | Lift base, Devbox 2.0, camera module and Quest 3S as USD; bracket as a variant (Anvil middle bracket or the 4080 frame from the shop photos) |
| Scene | The composed bench stage in a plain studio room |
| Control | `openyam_bench` SDK, CLI and server with `mock`, `mujoco`, `isaac` and `anvil` backends; LeRobot v3 and MCAP recording; teleop; policy runner |
| Physics | Three 4K pour videos (water, mercury, steel balls) rendered |
| Orb | OrbLang kit `anvil-openyam` and the scene `openyam-bimanual-bench` |
| Real robot | The OpenYAM portal, its installer and the [bring-up guide](guides/integration.md) target Anvil's current software (Anvil web app, port 8026). On 2026-12-12 the portal passed its [acceptance suite](guides/acceptance.md) on the mock (267 of 267 checks) and the MuJoCo twin (315 of 315). It has not moved real arms yet |
| Praxis-1 | Tried and dropped: 0 of 6 on twin v2 versus 6 of 6 for the scripted baseline |

## The one rule

No limits in the server, the backends, the shared motion code or the models: no joint, velocity or effort clamps, no
workspace bounds, no e-stop latches, no rate limiting. Vendor ranges are kept as reference data only. Safety limits
belong to the controls layer. See [Conventions and NO LIMITS](reference/conventions.md).

## Repository

[`couplet-physical-ai/openyam-bench`](https://github.com/couplet-physical-ai/openyam-bench). These pages are built from
`docs/` with mkdocs (`pip install -r docs-requirements.txt && mkdocs serve`).
