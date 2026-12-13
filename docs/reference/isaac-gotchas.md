# Isaac Sim gotchas

Isaac Sim, PhysX and RTX behaviours that cost us time, with the fix and where each was found. Two sets are covered:
problems found in this repo, and problems found in the sibling repo couplet-physical-ai/jane-sim-lab. For each one,
the last column says whether openyam-bench is affected today (as of 2026-11-12). Isaac versions in use:

- **Isaac Sim 6.2 + Isaac Lab 3.0** (`~/isaaclab3` on gpu-box) is the primary target.
- **Isaac Sim 6.1** (`/opt/IsaacSim`) is the path tracer for final 4K stills and video, and it ran all the pour bakes.
  PT is known-good there.

Keep assets valid on both (CONTRACT).

## Physics (PhysX)

| Symptom | Cause | Fix | Found in | openyam-bench today |
|---|---|---|---|---|
| A pitcher of PBD water weighs about 8% of the water on a scale. The arm barely feels the water. | With an explicit MassAPI `mass` on the particle set, PhysX 110.3 transmits only about 8% of the liquid's weight to the container. | Set the particle mass through MassAPI **density**, then calibrate it on a spring scale (`sim/fluids/test_coupling.py`). Water: density 400 gives 0.50 kg for 0.5 L. | openyam-bench 2504dd0 | Fixed in `usdbuild.add_water_particles` (density mode). |
| A denser liquid weighs far too much. Mercury at the naive density 5414 weighed 3.09 kg for 100 mL. | PBD weight transfer is not linear in particle mass. | Calibrate each liquid separately. Mercury: 2000 -> 1.150 kg, 2364 -> 1.370 kg, 2336 -> 1.353 kg (used). | bc7b2ce | Fixed: `LIQUID_PRESETS["mercury"]["api_density"] = 2336`. A new liquid needs its own calibration. |
| PBD particles do not simulate. | PhysX particles need GPU dynamics. | `physxScene:enableGPUDynamics = 1`. The Isaac server needs `--device cuda:0` for fluids (CLI help: "cpu (fast for 2 arms) or cuda:0 (needed for particle fluids)"). | `sim/fluids/usdbuild.py`, `openyam_bench/cli.py` | The pour bakes author GPU dynamics. The server defaults to `--device cpu`. |
| Rigid 6 mm spheres resting in an SDF glass explode out: > 20 m/s, 30 m in 2 s. A convex-decomposition pitcher still ejects them up to 0.8 m. | Attributed to PhysX 110.3 GPU sphere-vs-SDF contacts gaining energy; not confirmed (the convex pitcher also fails on GPU). | CPU PhysX with MBP broadphase (`pour_bake.py --cpu_dynamics`). CPU with the same SDF is stable (max 0.004 m/s after 2 s). | `sim/fluids/test_balls.py`, bc7b2ce, d30cee2 | Worked around for the ball bake. Not retested with `gpuMaxNumPartitions = 32` (see (d) below). |
| Many small spheres make the broadphase crawl. | An unauthored `UsdGeom.Sphere` extent defaults to +-1 m, so every ball pair is a broadphase candidate. | Author `extent = [-r, r]` on every sphere. | `sim/fluids/usdbuild.py` `add_balls` | Fixed. |
| A granular bed of balls never leaves a pitcher at 88 deg tilt. | Real granular jamming at the spout (physics, not a PhysX bug). Steel friction was 0.3. | Friction 0.15 plus a +-4 deg, 2.5 Hz tilt oscillation at full tilt. | d30cee2 | Applies to any granular pour. |
| Arm links do not fall under gravity when you expect them to. | The asset's `anvil_teleop_nograv` control variant disables gravity on the links. Before a4dcc26 the default `anvil_teleop` did. | Use `anvil_teleop` (gravity on, the default) with a gravity feed-forward. `pour_bake.py` also forces `physxRigidBody:disableGravity = False` on every link. | `sim/demos/pour_bake.py`, `assets/openyam/tools/usd_post.py` | By design. Pick the control variant you need. The comment in `pour_bake.py` still describes the pre-a4dcc26 default. |
| `get_gravity_compensation_forces` returns more entries than the arm has DOFs. | PhysX returns 6 root-wrench entries first, even for a fixed base. | Keep the last n entries (`g[-n:]`). | `openyam_bench/server/isaac.py`, `sim/demos/pour_bake.py` | Handled in both. |
| Every articulation read fails after a prop is removed. | Deleting a prim that a PhysX tensor view references invalidates the whole simulation view. | Park removed props at z = -50 m instead of deleting them. | `openyam_bench/server/isaac.py`, e67cb38 | Handled in the server (`world.remove`). |
| Poses read back from USD do not move during simulation. | With Fabric, PhysX may not write back to USD. | Read physics truth from PhysX (`get_rigidbody_transformation`), or set `/physics/updateToUsd`. | `scenes/tools/check_stage.py` | Handled in the stage check. |

## Rendering (RTX, Replicator)

| Symptom | Cause | Fix | Found in | openyam-bench today |
|---|---|---|---|---|
| Path-traced image has a red tint. | The Isaac 6.1 PT radiance cache and light cache. | `/rtx/pathtracing/cached/enabled = false` and `/rtx/pathtracing/lightcache/cached/enabled = false`. | CONTRACT, `render_cache.py`, `render_still.py` | Fixed in both renderers. |
| Each rendered frame shows the previous frame's arms or vessels. | The Replicator annotator returns the previous render unless the app updates after the stage edit. Mesh points sync after 1 update, xforms only after 2 or more under PT. | `--sync update` with `--pre_updates 3`, rendered at 1 spp to stay cheap. | 2504dd0 (sync), a11d737 (PT xforms) | Fixed in `render_cache.py` (default). |
| Renderer hangs. | Turning async rendering off (`--sync async_off`) deadlocks in Isaac 6.1. | Use `--sync update`. | `sim/fluids/render_cache.py` | Avoided in `render_cache.py`. `render_still.py` also sets `/app/asyncRendering = false` with its own Replicator stepping, and no hang is recorded for it. |
| Annotator returns empty buffers for minutes on a fresh box. | Cold RTX shader cache: shaders compile before the first frame. | Poll until a full-size image arrives (up to 1200 s warm-up, 900 s per frame). | bc7b2ce | Handled in `render_cache.py`. Expect it on any new box. |
| All-black PT output. | In Isaac 6.1, a render product created while already in PathTracing never accumulates. | Create the product in RT mode, then switch to PT. | `scenes/tools/render_still.py` | Handled in `render_still.py`. |
| The HDR pass returns an LDR-looking image. | Attaching HdrColor to the same render product as LdrColor makes Isaac 6.1 return the LdrColor buffer without tonemapping or sRGB. | Use a separate render product and pass for HdrColor. | `scenes/tools/render_still.py` | Handled. |
| A static scene stops refreshing between captures. | RTX eco mode. | `/rtx/ecoMode/enabled = false`. | `scenes/tools/render_still.py` | Handled in `render_still.py`. |
| A render "succeeds" but the image is wrong. | RTX logs `Out of GPU memory`, `cudaErrorMemoryAllocation` or `NGX CreateFeature failed` and keeps writing. | Grep the log. `render_remote.sh` turns this into exit code 3. A 4K PT frame peaks at about 17 GB, so run one 4K PT camera per process. | `scenes/tools/render_remote.sh` | Handled for stills. Check `render_cache.py` logs yourself. |
| An imported mesh renders untextured grey. Log: "corrupted data in primvar 'st' ... faceVarying". | Kit RTX hydra (6.1 and 6.2) misreads vertex-interpolated `primvars:st` / normals on that mesh. | Author `st` and normals as faceVarying. | physical-ai-lab b394184, applied here in 5d4fd23 | Fixed in the scan layer of the office room used during development (not published). |
| The wrist camera view shows the inside of the camera housing. | The camera's near clip sits inside its own lens barrel. | Near clip 0.03 m for wrist shots. | `sim/fluids/render_cache.py` | Handled for renders. |
| Black anodized arms render silver-grey. | Point-blank rim lights on a low-roughness near-black material. The first look (0.022 / 0.35 / 0.42) also read grey. | Look 0.008 / 0.10 / 0.40, and keep rig lights away from the links (`pour2`). | e1a4f93, `assets/openyam/tools/looks.py` | Fixed in the asset look and the rigs. |
| A mirror material (mercury, chrome) looks flat or grey. | A mirror only shows what it reflects. | Dark-field rig (`metal5`): room dimmed to 5%, thin bright camera-invisible strips. | d30cee2 | Rig in `sim/fluids/lightrig.py`. |
| PBD water surface looks faceted. | The isosurface grid is 1.4 mm. | More isosurface smoothing in the bake, plus Taubin passes at render time (`--iso_taubin 30` for mercury). | d30cee2 | Render-only option. |

## USD, stage and scripting

| Symptom | Cause | Fix | Found in | openyam-bench today |
|---|---|---|---|---|
| References inside an opened stage fail to resolve. | A relative stage path as the layer identifier breaks reference anchoring. | Open stages by absolute path. | `scenes/tools/check_stage.py`, `render_still.py` | Handled in both tools. |
| A variant set on `/World/Bench` does not change the arms' bracket. | A variant set listed after `robot` cannot override the asset's own selection, because the arm references live inside the `robot` variant. | List the `bracket` variant set first and switch it at bench level. | `scenes/README.md` | Handled in `build_bench.py`. |
| A headless check always exits 0. | `SimulationApp.close()` swallows the exit code. | `os._exit(rc)` after printing the report. | `scenes/tools/check_stage.py` | Handled. |
| Captions lose their last characters. | ffmpeg 6.1 drawtext (harfbuzz) drops one trailing glyph per extra UTF-8 byte. Not Isaac, but part of the same pipeline. | Pad each caption with spaces. | bcf3ab3 | Handled in `encode_cut.py`. |

## Found in physical-ai-lab

These were found in couplet-physical-ai/jane-sim-lab. We grepped openyam-bench for `SimulationContext`,
`set_defaults`, `SimulationManager`, `gpuMaxNumPartitions`, `solverVelocityIterationCount`, `enableStabilization` and
`GeomSubset` to judge exposure. No code was run to confirm any of this.

| | Symptom | Cause | Fix | Found in | openyam-bench today |
|---|---|---|---|---|---|
| (a) | GPU scene silently runs on CPU. | `isaacsim` `SimulationContext` defaults to `set_defaults=True`, which rewrites `/World/PhysicsScene` to CPU dynamics + MBP broadphase without saying so. | `set_defaults=False`, then assert GPU dynamics and GPU broadphase are in effect. | physical-ai-lab 5e6ae04 | **Likely affected:** [`scenes/tools/check_stage.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/scenes/tools/check_stage.py) line 85 builds `SimulationContext(...)` without `set_defaults=False`. Its GPU check (step 3) reads the authored USD attributes before that call, so it reports "GPU dynamics + GPU broadphase" even if the drop test then runs on CPU/MBP. The bakes and the server do not use `SimulationContext`. |
| (b) | Physics runs on CPU, or on GPU with CCD silently off. | Isaac 6.1/6.2 `PhysicsContext` takes its device from `SimulationManager` (cpu by default). On cuda it disables CCD and sets `suppressReadback`. | Set the device explicitly, and expect no CCD on cuda. | physical-ai-lab 3a2bab5 | **Relevant to the server:** [`openyam_bench/server/isaac.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/isaac.py) calls `SimulationManager.setup_simulation(dt, device)` with `--device cpu` by default, so the stage's authored GPU dynamics are not used by default. With `--device cuda:0` (needed for fluids), the bench stage's authored `enableCCD = 1` is expected to be off. Not measured here. `assets/openyam/tools/validate_isaac.py` and `assets/kit/tools/check_kit.py` use `SimulationManager` on CPU on purpose. The bakes do not use it: they drive `omni.physx` directly. |
| (c) | Unrelated bodies get nonphysical impulses (benches at 370 km/s). | PhysX GPU TGS uses the maximum `solverVelocityIterationCount` of any body for the whole scene. One body above 4 (64 there) broke the rest. | Keep every body at 4 or less. | physical-ai-lab 40adba4 | **Not affected:** pour vessels 4, balls 2, twin v2 arm articulations 1 (`usd_post.py`), proxy arm 4. The bench stage authors only scene-level min/max clamps (1 / 255), not a body value. The kit USDs author no per-body count. |
| (d) | Heavy many-constraint bodies misbehave: keys sink 0.76 mm, ball piles blow up. | `gpuMaxNumPartitions` default 8 overflows. | `physxScene:gpuMaxNumPartitions = 32`. | physical-ai-lab 544eb1c | **Not set anywhere** in this repo (default 8) for the pour scene or the bench stage. No symptom was seen in the water pours. Open question: the GPU ball blow-up above was attributed to sphere-vs-SDF contacts but has not been retested with 32 partitions. |
| (e) | Balanced doors float. | `enableStabilization`. | Turn it off. | physical-ai-lab | **Not affected:** off in `usdbuild.physics_scene` and in `scenes/bench/openyam_bench.usda`. |
| (f) | Isaac 6.1 segfault on GPU. | A GeomSubset on a static triangle-mesh collider plus an implicit cylinder. | Avoid that combination. | physical-ai-lab 7e709d0 | **Not seen:** the repo's generators author no GeomSubset. The remote Isaac Office props referenced by the room were not checked. |
| (g) | Phone-scan mesh renders untextured grey. | Vertex-interpolated `st` / normals. | faceVarying. | physical-ai-lab b394184 | **Fixed** in 5d4fd23. |

## Source files

- [`CONTRACT.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/CONTRACT.md)
- [`sim/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/README.md)
- [`sim/fluids/usdbuild.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/usdbuild.py)
- [`sim/fluids/render_cache.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/render_cache.py)
- [`sim/fluids/test_coupling.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/test_coupling.py)
- [`sim/fluids/test_balls.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/test_balls.py)
- [`sim/demos/pour_bake.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/demos/pour_bake.py)
- [`scenes/tools/render_still.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/scenes/tools/render_still.py)
- [`scenes/tools/render_remote.sh`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/scenes/tools/render_remote.sh)
- [`scenes/tools/check_stage.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/scenes/tools/check_stage.py)
- [`scenes/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/scenes/README.md)
- [`openyam_bench/server/isaac.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/isaac.py)
- [`assets/openyam/tools/usd_post.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/usd_post.py)
- [`sim/fluids/encode_cut.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/encode_cut.py)
