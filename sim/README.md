# sim/ — physics tasks: bimanual water pour

Everything here is physics: PhysX articulations driven by joint PD drives,
contact/friction grasps (no attachment, no kinematic parenting of objects), PhysX PBD particle water
two-way coupled with the glass, PhysX isosurface for the water surface. Rendering plays back a baked cache.

```
sim/fluids/geom.py           procedural watertight glassware: pitcher (spout + D handle) and tumbler; mass properties
sim/fluids/usdbuild.py       USD/PhysX builders: GPU scene, SDF glass colliders, PBD water (WATER params), materials, studio
sim/fluids/pour_setup.py     shared scene layout + hooks (fluid_in_vessel for openyam_bench world.fluid)
sim/fluids/bake_kinematic.py fluid proof: scripted pitcher, simulated water + cup -> frame cache
sim/fluids/render_cache.py   render a cache with Isaac 6.1 RTX (rt preview / pt final), studio or the bench stage
sim/fluids/cameras.py        camera programs
sim/demos/pour_plan.py       pour geometry + grasps + IK targets (openyam_bench.control, the API's motion code)
sim/demos/arm_proxy.py       provisional OpenYAM articulation from the kinematic URDF (until USD lands)
sim/demos/pour_bake.py       the bimanual pour, all physics -> frame cache
sim/demos/analyze_cache.py   grasp slip / fill / spill report for a cache
```

## Status (2026-11-11)

| Step | State |
|---|---|
| Fluid proof (kinematic pitcher, simulated water + cup) | works: 37k particles @ 2.4 mm, 301 mL poured, 4 particles spilled |
| Bimanual pour, real OpenYAM twin v2 arms (`assets/openyam/usd/openyam_bimanual.usda`) | works: bake `pour4` (below) |
| 1080p RT preview of the real-arm pour | rendered on a GPU render box |
| 4K path-traced hero | in progress |

### The real-arm pour (`sim/demos/pour_bake.py --arms asset`, cache `pour4`)

- Scene: the bench frame. Bimanual root on the lift-base top mount (z 0.842, read from
  `scenes/bench/openyam_bench.usda`), table box read from `/World/Bench/table/top`. Pitcher (0.5 L water, glass
  0.625 kg, filled 1.125 kg) and tumbler spawn at x 0.50 on the pour_task anchors' y/z (+-0.20, 0.75); x is 8 cm
  further out than the anchors so every planned configuration stays inside Anvil's joint ranges.
- Arms: the asset's articulations with **real gravity** and a PhysX gravity feed-forward each tick
  (`get_gravity_compensation_forces`), Anvil MIT gains from the asset (kp [40,65,65,25,12,12], kd [3,4.5,4.5,0.7,0.2,0.2]).
  Gripper = Anvil's law: the asset drive + 45.7 N closing feed-forward on `finger_joint1` while blocked > 3 mm short
  (same as `openyam_bench.control.gripper`), mimic finger never driven. No limits anywhere.
- Motion: `openyam_bench.control` (`Chain.from_urdf` on `assets/openyam/urdf/openyam_bimanual.urdf`, IK, min-jerk
  joint moves, Cartesian lines) at 120 Hz into the joint PD targets. The pour pivots the pitcher about its spout lip
  at 7 deg/s and closes the loop on the measured cup fill (target 230 mL; tilt back from there).
- Grasps are contact + friction only (no attachment, no kinematic parenting). Pitcher by its handle (30 deg pitched
  approach), tumbler from the side.
- Result: 285.6 mL in the tumbler, 214.3 mL left in the pitcher, **0.0 mL spilled**. Handle slips 8.4 mm / 4.4 deg in
  the fingers as the pour starts (the water's moment), then holds; tumbler slip 0. TCP tracking error <= 20 mm in
  transit, <= 4 mm while pouring. Bake: 1677 frames @ 60 fps (27.9 s), 480 Hz physics, 9 min on an RTX PRO 4500.
- Payload: filled pitcher 1.125 kg at the start of the pour, within the 2.0 kg with-gripper rating (reference only;
  nothing enforces it).

## Water model

PhysX PBD fluid (`omni.physx` 110.3 in Isaac Sim 6.1). GPU dynamics are required for particles.
Particle contact offset 2.0 mm -> fluid rest offset 1.19 mm -> lattice spacing 2.38 mm; 0.5 L = 37 276 particles,
each `1000 kg/m^3 x spacing^3`. Material: viscosity 0.0091, cohesion 0.01, surface tension 0.0074, friction 0.1,
vorticity confinement 0.5. Solver: 480 Hz, 16 position iterations, max particle speed 4 m/s.
Isosurface: grid 1.4 mm, surface distance 1.3 mm, smoothing radius 3 mm, 6 mesh smoothing passes.
Render: OmniGlass IOR 1.333 (water) and 1.52 (glass), Isaac 6.1 path tracer, radiance cache off.

**Particle mass must come from MassAPI density.** With an explicit MassAPI `mass` on the particle set, PhysX 110.3
transmits only ~8% of the water's weight to the container (measured with a spring scale under the pitcher,
`sim/fluids/test_coupling.py`). With density, the weight transmits; `WATER["mass_density"] = 400` is calibrated so
0.5 L resting in the pitcher weighs 0.50 kg on the scale (413 -> 0.518 kg). The arm therefore really carries the water.

Glassware colliders: SDF (signed distance field, resolution 320-384) on the exact visual mesh, so water stays
inside and the glass is what the fingers touch; the pitcher handle adds three box colliders.
Leak test (480 Hz): 0 of 32k particles escaped a dropped block; 4 of 37k escaped during a full pour.

## Reproduce (a GPU box with Isaac Sim 6.1 at /opt/IsaacSim)

```bash
# fluid proof bake (~6 min) and 1080p path-traced render in the bench stage
/opt/IsaacSim/python.sh sim/fluids/bake_kinematic.py --out ~/yam-pour/cache/kin2 --tilt_rate 7 --target_ml 250 \
  --water '{"particle_contact_offset":0.002,"iso_grid":0.0014,"iso_surface_distance":0.0013,"iso_smoothing_radius":0.003,"iso_mesh_smoothing":6}'
/opt/IsaacSim/python.sh sim/fluids/render_cache.py --cache ~/yam-pour/cache/kin2 --out ~/yam-pour/frames/kin2_proof1080 \
  --res 1920x1080 --mode pt --spp 16 --subframes 2 --cam proof --start 150 --end 820 --step 2 \
  --stage scenes/bench/openyam_bench.usda --variant /World/Bench/table:props=pour_task --offset 0.52,0.2,0.75 \
  --hide /World/Bench/left_arm --hide /World/Bench/right_arm --skip_existing
```

Real-arm pour bake (9 min) and renders (shots JSON; `--sync update` is the default and required: without one
`app.update()` after authoring a frame, the Replicator annotator returns the PREVIOUS frame's image):

```bash
/opt/IsaacSim/python.sh sim/demos/pour_bake.py --arms asset --out ~/yam-pour/cache/pour4 --max_t 40 \
  --water '{"particle_contact_offset":0.002,"iso_grid":0.0014,"iso_surface_distance":0.0013,"iso_smoothing_radius":0.003,"iso_mesh_smoothing":6}'
/opt/IsaacSim/python.sh sim/fluids/render_cache.py --cache ~/yam-pour/cache/pour4 --out ~/yam-pour/frames/pour4_prev1080 \
  --res 1920x1080 --mode rt --subframes 4 --stage scenes/bench/openyam_bench.usda --cam front3q --start 60 --step 2
```

`openyam_bench` needs `msgpack` and `websockets` at import time; Isaac's python does not ship them:
`/opt/IsaacSim/kit/python/bin/python3 -m pip install --target ~/yam-pour/pydeps msgpack websockets`
(the bake appends `~/yam-pour/pydeps`, override with `YAM_PYDEPS`).
