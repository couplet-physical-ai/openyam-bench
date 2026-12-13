# Pour videos

Three path-traced 4K videos show the two OpenYAM twin arms pouring dyed water, mercury and steel ball bearings from a
glass pitcher into a glass tumbler. Every motion in them is simulated physics. This page covers the task, the
pipeline, the numbers, the water model and what we learned. To rebuild a video, see
`sim/README.md` (Reproduce).

## The task

All three videos use the same stage, arms, controller and choreography, and each video is one simulation:

- **Stage:** the bench stage, `scenes/bench/openyam_bench.usda` (see [Scenes](scenes.md)).
- **Arms:** the OpenYAM twin v2 asset, `assets/openyam/usd/openyam_bimanual.usda`, as PhysX articulations with real
  gravity on every link.
- **Physics:** Isaac Sim 6.1 / PhysX 110.3 at 480 Hz.

The choreography is scripted in
[`sim/demos/pour_bake.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/demos/pour_bake.py). Each arm
runs a sequence of named phases, and the bake logs every phase with its time:

| Right arm (pitcher) | Left arm (tumbler) |
|---|---|
| `settle` (until t = 1.2 s) | `settle` (until t = 0.8 s) |
| `reach_pitcher`: open to 18 mm, joint move to 10 cm before the handle (2.6 s) | `reach_cup`: open to 50 mm, joint move to the pre-grasp (2.6 s) |
| `approach_handle`: straight Cartesian line onto the handle (1.2 s), 30 deg pitched approach | `approach_cup`: Cartesian line onto the tumbler side (1.2 s) |
| `close_on_handle`: close to -3 mm (Anvil "closed with squeeze"), measure the grasp | `close_on_cup`: close to -3 mm, measure the grasp |
| `lift_pitcher`: lift 8 cm (1.8 s), wait until the tumbler is in place | `lift_cup`: lift 4 cm, carry to the fill position under the spout (3.0 s) |
| `bring_to_cup`: carry upright, then slide the spout over the rim while tilting to 40 deg (4.0 s) | `hold_cup`: hold (or steady it on the table with `--cup_on_table`) until the pour is done |
| `pour`: tilt about the spout lip at 7 deg/s until the tumbler holds the target, or max tilt plus dwell | |
| `tilt_back`: back to 8 deg (1.3 s) | |
| `return_pitcher`, `release_pitcher`, back off 10 cm | `set_cup_down` (0.8 s after the pour), `release_cup`, back off 10 cm |
| `home` (2.0 s), `rest` | `home` (2.0 s), `rest` |

The pour closes the loop on the measured fill. Every frame the bake counts the particles (or balls) inside the
tumbler's inner volume and stops tilting when the count reaches `--target_ml`. The tilt rate ramps up over 0.6 s.
For the ball pour, `--target_ml 950` is a ball count, because the bake counts balls instead of millilitres.

How the arms are driven:

- **Gains.** Joint PD drives use Anvil's teleop MIT gains: kp `[40, 65, 65, 25, 12, 12]`, kd `[3, 4.5, 4.5, 0.7, 0.2, 0.2]`.
- **Joint targets.** Targets come from `openyam_bench.control` at 120 Hz: `Chain.from_urdf` on
  `assets/openyam/urdf/openyam_bimanual.urdf`, damped-least-squares IK, min-jerk joint moves and Cartesian lines.
  This is the same motion code the [Python API](../api.md) uses.
- **Feed-forward.** Each physics tick adds two terms. The first is PhysX's arm gravity compensation
  (`get_gravity_compensation_forces`). The second is a payload term: J^T times the weight of the held vessel plus
  the liquid currently inside it, counted from the particle state.
- **Gripper.** The gripper follows Anvil's law. A 45.7 N closing feed-forward acts on `finger_joint1` while the
  finger is commanded closed and blocked more than 3 mm short of its target. The mimic finger is never driven.
- **Grasps.** Grasps are contact and friction only. Nothing is attached or kinematically parented.

There are no joint, velocity or effort limits anywhere in the bake (see [Conventions and NO LIMITS](conventions.md)).
The choreography places the vessels so that every planned configuration falls inside Anvil's vendor joint ranges. The
vessels sit at x = 0.50 m, 8 cm further out than the `pour_task` anchors. Those ranges
(`VENDOR_LO`/`VENDOR_HI` in
[`sim/demos/pour_plan.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/demos/pour_plan.py)) are
reference data that the planner keeps to. Nothing enforces them.

## Pipeline

The physics runs once and is saved. Rendering replays the saved frames and runs no physics.

```mermaid
flowchart LR
  classDef default fill:transparent,stroke:#9e9e9e,stroke-width:1px
  bake["pour_bake.py<br/>PhysX, 480 Hz"] --> cache["frame cache<br/>manifest.json + frames/f_NNNNN.npz, 60 fps"]
  cache --> report["analyze_cache.py<br/>slip, fill, spill"]
  cache --> render["render_cache.py<br/>path tracer, one PNG per frame"]
  render --> encode["encode_cut.py<br/>cut, captions, 4K H.264 + 1080p proxy"]
```

1. **Bake:** `sim/demos/pour_bake.py` builds the scene, runs the controller and PhysX, and writes the cache. Each
   60 fps cache frame holds the particle positions (or ball centres), the PhysX isosurface mesh, the vessel poses,
   every arm link pose and the joint positions. `manifest.json` adds the arguments, the water parameters, the phase
   log, the per-frame fill/spill/tracking curve and the gains.
2. **Frame cache:** one `.npz` per 60 fps frame. The real-arm water bake `pour4` is 1677 frames (27.9 s). The final
   cuts use frames up to 1800 (30 s).
3. **Render:** `sim/fluids/render_cache.py` rebuilds the same static scene with the same builder. For every frame it
   sets the vessel poses, the arm link poses and the water mesh, then renders with the Isaac 6.1 path tracer. Shots,
   light rigs and looks are render-time choices. See [Rendering](../guides/rendering.md).
4. **Encode:** `sim/fluids/encode_cut.py` puts the shots in edit order, adds captions and writes a 4K H.264 master
   and a 1080p proxy. The videos use every second bake frame, so they play at 30 fps in real time.

## The three videos

The videos (4K masters and 1080p proxies) are not in the repository. Stills from the test renders are under
[Test frames](#the-stages-before-the-final-videos) below.

![Steel balls pouring from the pitcher into the tumbler](../media/pour/poster_balls.jpg)

### Numbers


| | LIQUID | MERCURY | STEEL BALL BEARINGS |
|---|---|---|---|
| Bake | `pour5b` | `hgE` | `balls4` |
| Substance | dyed water, 1.000 g/mL | mercury, 13.534 g/mL | 1000 chrome-steel balls, 6 mm, 7.85 g/cm3 |
| Physics | PhysX PBD fluid, 37 276 particles | PhysX PBD fluid, 7 455 particles, cohesion 0.5, surface tension 0.3 | 1000 rigid bodies, sphere colliders, CPU PhysX |
| Load in the pitcher | 500 mL = 0.50 kg | 100 mL = 1.353 kg | 1000 x 0.888 g = 0.888 kg |
| Pitcher (0.625 kg glass) + load | 1.13 kg | 1.978 kg | 1.513 kg |
| vs payload rating (2.0 kg with gripper) | 56% | 99% | 76% |
| Transferred to the tumbler | 285.7 mL | 81.4 mL | 967 balls |
| Left in the pitcher | 214.3 mL | 18.6 mL (clings to the glass) | 1 ball |
| Spilled | 0.0 mL | 0.0 mL | 32 balls (bounced out onto the table) |
| Tumbler | held in the air by the left arm | steadied on the table by the left arm | steadied on the table by the left arm |
| Bake time (RTX PRO 4500) | ~9 min | ~11 min | ~19 min (CPU dynamics) |
| Video length | 16.5 s | 15.7 s | 16.0 s |
| 4K master | 81 MB, 41 Mbps | 69 MB, 37 Mbps | 77 MB, 40 Mbps |

The payload rating is reference data only. Nothing in the server, the bake or the model enforces it.

Each video has the same shot structure: an establishing wide, a medium on the grasp, one or more pour close-ups and a
wide on the return. The liquid video also cuts to the left wrist camera looking down into the tumbler. The mercury
and ball close-ups look down into the tumbler so the mirror surfaces reflect the dark arms and the light strips. 

## Water model

The liquid is a PhysX PBD (position-based dynamics) particle fluid, `omni.physx` 110.3 in Isaac Sim 6.1. Particles
need GPU dynamics. The water is two-way coupled with the glass, so the arm carries the water's real weight. Defaults
live in `WATER` in
[`sim/fluids/usdbuild.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/usdbuild.py). The bakes
override some of them with `--water '{...}'`.

### Particles

| Parameter | Value | Notes |
|---|---|---|
| Particle contact offset | 2.0 mm | passed by every bake. The code default is 2.5 mm, which gives 2.97 mm spacing and about 19k particles per 0.5 L. |
| Fluid rest offset | 1.19 mm | 0.594 x contact offset |
| Lattice spacing | 2.38 mm | 2 x 0.99 x 0.6 x contact offset (`fluid_spacing()`) |
| Particles for 0.5 L | 37 276 | each particle stands for spacing^3 of liquid |
| Particles for 100 mL | 7 455 | mercury |
| Fill | lattice inside the pitcher's inner volume, bottom-up, 2.5 mm wall margin, small random xy jitter | `sample_vessel_fill()` |
| Particle mass | MassAPI density: water 400, mercury 2336 | calibrated on a spring scale. See [Findings](#pbd-particle-mass-must-come-from-massapi-density). |

### PBD material

| Parameter | Water (default) | Liquid video `pour5b` | Mercury video `hgE` |
|---|---|---|---|
| Viscosity | 0.0091 | 0.0091 | 0.002 |
| Cohesion | 0.01 | 0.01 | 0.5 |
| Surface tension | 0.0074 | 0.0074 | 0.3 |
| Friction | 0.1 | 0.1 | 0.02 |
| Adhesion | 0.0 | 0.0 | 0.0 |
| Vorticity confinement | 0.5 | 0.5 | 0.2 |
| PBD material density | 1000 | 1000 | 1000 |
| Physical density used for bookkeeping (`rho_phys`) | 1000 kg/m3 | 1000 kg/m3 | 13 534 kg/m3 |

The mercury preset (`LIQUID_PRESETS["mercury"]` in `pour_bake.py`) sets cohesion 0.12 and surface tension 0.05. The
`hgE` bake command overrides them to 0.5 and 0.3.

### Solver and scene

- **Scene:** 480 Hz, TGS solver, GPU dynamics, GPU broadphase, CCD on, stabilization off (`physics_scene()`).
- **Particle system:** 16 position iterations, particle max velocity 4 m/s, CCD on.
- **Control and cache rates:** the controller runs at 120 Hz and the cache records at 60 fps.

The 4 m/s cap is a particle-solver setting on the water. It is not a limit on the robot.

### Isosurface (the visible water surface)

PhysX builds a triangle mesh around the particles every frame. The bake records it, and the renderer shades it.

| Parameter | Code default | Fluid proof `kin2`, real-arm `pour4` | Liquid `pour5b` | Mercury `hgE` |
|---|---|---|---|---|
| Grid spacing | 1.8 mm | 1.4 mm | 1.4 mm | 1.4 mm |
| Surface distance | 1.6 mm | 1.3 mm | 2.1 mm | 2.1 mm |
| Grid smoothing radius | 3.6 mm | 3.0 mm | 4.5 mm | 6.0 mm |
| Mesh smoothing passes | 4 | 6 | 10 | 16 |
| Normal smoothing passes | 4 | 4 | 8 | 12 |
| Anisotropy scale / min / max | 3.0 / 0.2 / 1.5 | 3.0 / 0.2 / 1.5 | 5.0 / 0.6 / 2.5 | 5.0 / 0.6 / 2.0 |
| Particle smoothing | 0.8 | 0.8 | 0.6 | 0.8 |

At render time the mercury mesh also gets 30 volume-preserving Taubin passes (`--iso_taubin 30`). The physics cache
is not changed.

### Glassware

The glassware is procedural and watertight
([`sim/fluids/geom.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/geom.py)). Each vessel is
a rigid body with mass and inertia computed from the mesh at a glass density of 2500 kg/m3.

| | Pitcher | Tumbler |
|---|---|---|
| Height | 170 mm | 105 mm |
| Outer radius bottom / top | 48 / 46 mm, plus a spout and a D handle | 35.5 / 39.5 mm |
| Wall / base | 3 / 8 mm | 2.5 / 10 mm |
| Glass mass | 0.625 kg | from the mesh (not stated in the READMEs) |
| Collider | SDF on the exact visual mesh, resolution 384, plus three box colliders on the handle | SDF on the exact visual mesh, resolution 320 |

- **SDF settings:** subgrid resolution 6, narrow band 10 mm, margin 2 mm, contact offset 4 mm.
- **Glass physics material:** static friction 0.7, dynamic 0.6, restitution 0.
- **Rigid-body solver:** 32 position iterations and 4 velocity iterations, CCD on.
- **Table:** a static box with friction 0.5 / 0.45.

The SDF collider keeps the water inside the glass, and the glass is also what the fingers touch.

Leak tests at 480 Hz: 0 of 32k particles escaped a dropped block, and 4 of 37k escaped during a full pour
([`sim/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/README.md)).

### Steel balls

The ball pour replaces the liquid with rigid bodies (`add_balls()` in `usdbuild.py`):

- **Bodies:** one rigid body per ball with a sphere collider.
- **Mass:** 7850 kg/m3 x pi/6 x d^3 = 0.888 g for d = 6 mm.
- **Solver:** 16 position and 2 velocity iterations, CCD off (set `YAM_BALL_CCD=1` to turn it on), contact offset 1.5 mm.
- **Steel material:** friction 0.15 (static = dynamic, `--ball_mu`) and restitution 0.25.
- **Extent:** every ball has an authored extent of +-r. See [Findings](#gpu-physx-resting-balls-blow-up).

## The real-arm pour preview and earlier proofs

The repo history has four stages. Each one came before the three final videos:

| Stage | Commit | What it showed |
|---|---|---|
| Fluid proof `kin2` | 88118c3 | A scripted (kinematic) pitcher pours 0.5 L of PBD water into a simulated tumbler (`sim/fluids/bake_kinematic.py`). 37k particles at 2.4 mm, 301 mL poured, 4 particles spilled. Rendered at 1080p in the bench stage. |
| Proxy-arm bimanual pour | 88118c3 | Same pour with both arms simulated, using the provisional `sim/demos/arm_proxy.py` articulation built from the kinematic URDF. `--arms proxy` is still the bake default. |
| Real-arm pour `pour4` | 2504dd0, 804d467 | The first pour on twin v2 arms (`--arms asset`). Results below. |
| 4K test frames | a11d737, bc7b2ce, d30cee2 | Path-traced stills used to choose the camera, light rig and material for each video. |

Results of `pour4` ([`sim/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/README.md)):

| Measure | Value |
|---|---|
| Water in the tumbler | 285.6 mL |
| Left in the pitcher | 214.3 mL |
| Spilled | 0.0 mL |
| Handle slip in the fingers | 8.4 mm / 4.4 deg as the pour starts (the water's moment), then holds |
| Tumbler slip | 0 |
| TCP tracking error | <= 20 mm in transit, <= 4 mm while pouring |
| Bake | 1677 frames at 60 fps (27.9 s), 480 Hz physics, 9 min on an RTX PRO 4500 |
| Payload | filled pitcher 1.125 kg (0.625 kg glass + 0.5 kg water) at the start of the pour, within the 2.0 kg with-gripper rating (reference only) |

Test frames in git, shown here at web size:

![4K path-traced close-up of the clear-water real-arm pour, frame 1140](../media/physics/test4k_pour_closeup_f1140.jpg)

*Clear-water material, close-up, frame 1140 (`test4k_pour_closeup_f1140.png`).*

![Left wrist camera looking down into the tumbler while water pours in, frame 1200](../media/physics/test1080_wristcam_left_f1200.jpg)

*Left wrist camera, frame 1200 (`test1080_wristcam_left_f1200.png`).*

![Dyed blue water pouring into the tumbler, 4K close-up, frame 1140](../media/physics/test4k_liquid_blue_closeup_f1140.jpg)

*Blue dye look used for the LIQUID video, close-up, frame 1140 (`test4k_liquid_blue_closeup_f1140.png`).*


![Mercury pouring from the pitcher into the tumbler on the table, dark-field lighting, frame 1300](../media/physics/test4k_mercury_closeup_f1300.jpg)

*Mercury test frame, close-up, frame 1300 (`test4k_mercury_closeup_f1300.png`).*

![Steel balls pouring into the tumbler, frame 1400](../media/physics/test4k_balls_closeup_f1400.jpg)

*Steel balls test frame, close-up, frame 1400 (`test4k_balls_closeup_f1400.png`).*

## Findings

These come from
[`sim/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/README.md). The Isaac-specific ones are
also collected in [Isaac Sim gotchas](isaac-gotchas.md).

### PBD particle mass must come from MassAPI density

With an explicit MassAPI `mass` on the particle set, PhysX 110.3 transmits only about 8% of the liquid's weight to the
container. This was measured with a simulated spring scale under the pitcher
([`sim/fluids/test_coupling.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/test_coupling.py):
a prismatic plate on a 2000 N/m spring, settled for 3 s at 480 Hz). With MassAPI density the weight does transmit,
but not linearly in particle mass, so each liquid is calibrated on the scale until the weighed load matches the
real one:

| Liquid | MassAPI density | Weighed load | Target |
|---|---|---|---|
| Water, 0.5 L | 413 | 0.518 kg | 0.50 kg |
| Water, 0.5 L | **400** (used, `WATER["mass_density"]`) | 0.50 kg | 0.50 kg |
| Mercury, 100 mL | 5414 (= 400 x 13.534, naive) | 3.09 kg | 1.353 kg |
| Mercury, 100 mL | 2000 | 1.150 kg | 1.353 kg |
| Mercury, 100 mL | 2364 | 1.370 kg | 1.353 kg |
| Mercury, 100 mL | **2336** (used, `LIQUID_PRESETS["mercury"]["api_density"]`) | 1.353 kg | 1.353 kg |

As a result, the arm carries the true weight of each load.

### Mercury knocks a held tumbler down

The first mercury takes (`hgA2`, `hgB2`) had the left arm hold the tumbler in the air, as in the water video. The
first slug of mercury, about 0.3 kg, pushed the tumbler about 2.7 cm down through the closed gripper (Anvil's gripper
squeezes with a 45.7 N closing feed-forward). 23-25 mL splashed out, and those pours ended with 61-65 mL in the
tumbler. Nothing clamps the motion, so this is the honest physics. The final take steadies the tumbler on the table
instead (`--cup_on_table`), which the brief allowed ("holds or steadies"). It spilled 0.0 mL.

### GPU PhysX: resting balls blow up

In PhysX 110.3 with GPU dynamics, rigid spheres resting inside an SDF glass collider gain energy and explode out of a
static pitcher. In
[`sim/fluids/test_balls.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/test_balls.py)
(200 balls, no arms), balls went faster than 20 m/s and travelled 30 m in 2 s. A pitcher with a convex-decomposition
collider did not keep them in either: balls were ejected up to 0.8 m. CPU PhysX with the same SDF collider is stable,
with a maximum speed of 0.004 m/s after 2 s. The ball bake therefore runs `--cpu_dynamics` (CPU, MBP broadphase,
480 Hz), which takes about 19 min.

The cause is not confirmed. The READMEs attribute it to GPU sphere-vs-SDF contacts, but the convex pitcher also
ejected balls on GPU, and the scene was never retried with `physxScene:gpuMaxNumPartitions` above its default of 8
(see [Isaac Sim gotchas](isaac-gotchas.md), item (d)). What the test shows is GPU unstable, CPU stable.

Ball extents must be authored. An unauthored `UsdGeom.Sphere` extent defaults to +-1 m, which makes every ball pair a
broadphase candidate.

### A granular bed jams at the spout

Without shaking (bake `balls3`, steel friction 0.3), not one ball had left the pitcher at 88 deg tilt, 9 s into the
pour, because the bed locked against the spout. The final bake lowers steel friction to 0.15 and adds a +-4 deg,
2.5 Hz tilt oscillation at full tilt (96 deg, `--shake_deg 4`). The oscillation ramps in over 0.5 s. The flow still
pauses once at about 15%, then runs until the pitcher is empty. The 32 of 1000 balls that bounced off the rim and the
tumbler wall rolled onto the table.

### Rendering

- **Path tracer settings.** Use the Isaac 6.1 path tracer with the radiance cache and the light cache off. They have
  a known red-tint bug.
- **Frame sync.** After authoring each frame, `app.update()` runs 3 times at 1 spp before the real render. Without
  this, the Replicator annotator returns the previous frame's image. Mesh points sync after 1 update, xforms after 2
  or more.
- **Cold shader cache.** On a fresh box the RTX shader cache compiles for minutes, and the annotator returns empty
  buffers until it finishes. The renderer waits for it, for up to 20 min.
- **Black-anodized arms.** The arm look is base 0.008, metallic 0.10, roughness 0.40
  ([`assets/openyam/tools/looks.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/looks.py)).
  The first set, 0.022 / 0.35 / 0.42, rendered silver-grey under rim lights.
- **Liquid close-up rig.** The `pour2` rig keeps every light away from the arm links. Point-blank rim lights had blown
  the black links out to silver.
- **Mercury material and rig.** Mercury is OmniPBR with metallic 1, base 0.78, roughness 0.03 and no transmission. A
  mirror only shows what it reflects, so the `metal5` rig dims the room to 5%. Thin, very bright, camera-invisible
  strips and cards then show in the metal as crisp highlights, and the high camera makes the pool mirror the dark
  arms.
- **Isosurface smoothing.** The PBD isosurface is faceted at 1.4 mm. Thirty Taubin passes at render time turn it into
  one rounded surface, so the mercury reads as a continuous ribbon.

## Source files

- [`sim/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/README.md)
- [`sim/demos/pour_bake.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/demos/pour_bake.py)
- [`sim/demos/pour_plan.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/demos/pour_plan.py)
- [`sim/demos/analyze_cache.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/demos/analyze_cache.py)
- [`sim/fluids/usdbuild.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/usdbuild.py)
- [`sim/fluids/pour_setup.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/pour_setup.py)
- [`sim/fluids/geom.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/geom.py)
- [`sim/fluids/render_cache.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/render_cache.py)
- [`sim/fluids/encode_cut.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/encode_cut.py)
- [`sim/fluids/test_coupling.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/test_coupling.py)
- [`sim/fluids/test_balls.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/test_balls.py)
- [`assets/openyam/tools/looks.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/looks.py)
