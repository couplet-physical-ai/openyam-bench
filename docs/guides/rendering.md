# Rendering

The repo has three rendering tools. `scenes/tools/render_still.py` renders 4K stills of a USD stage.
`sim/fluids/render_cache.py` renders video frames from a baked physics cache. `sim/fluids/encode_cut.py` turns those
frames into a captioned video. This page covers their settings, the RTX real-time versus path-tracer choices and
where outputs go. Every renderer here uses Isaac Sim 6.1 at `/opt/IsaacSim`, the path tracer the CONTRACT names for
final stills and video. `render_remote.sh` takes a shared GPU lock
(`/tmp/yam-gpu-render.lock`) on the box, so renders from several people queue instead of colliding.

## Stills (`render_still.py`)

[`scenes/tools/render_still.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/scenes/tools/render_still.py)
opens a stage headless and renders one PNG per camera and mode. It never plays the timeline, so no physics is
stepped. From a workstation, run it through `scenes/tools/render_remote.sh` (it syncs the repo to the box,
renders under the GPU lock and pulls the PNGs back). On the box:

```bash
/opt/IsaacSim/python.sh scenes/tools/render_still.py --stage STAGE.usd[a] [options]
```

| Option | Default | Meaning |
|---|---|---|
| `--stage PATH` | required | `.usd/.usda/.usdc` path or http(s) URL |
| `--out DIR` | `renders` | writes `DIR/<name>_<mode>.png` (8-bit sRGB) and `render_still.json` |
| `--width` / `--height` | 3840 / 2160 | resolution |
| `--mode` | `rt` | `rt`, `pt` or `rt,pt` (one process, shared boot and load) |
| `--spp N` | 64 | PT samples per pixel per frame (= `totalSpp`) |
| `--subframes N` | rt 32, pt 16 | frames accumulated before capture |
| `--denoise on\|off` | on | PT OptiX denoiser |
| `--camera PRIM` | first camera in the stage | render an existing `UsdGeom.Camera` (repeatable) |
| `--view NAME:ex,ey,ez:tx,ty,tz:focal_mm` | | temporary Z-up look-at camera, 36 mm wide sensor (repeatable) |
| `--variant PRIM:SET=SEL` | | variant selection on the session layer (repeatable) |
| `--setting KEY=JSON` | | carb setting override applied last (repeatable), e.g. `/rtx/post/tonemap/op=6` |
| `--exposure auto\|EV\|off` | `off` | `auto` = RTX histogram auto-exposure. A number = fixed exposure, histogram off, `filmIso = 100 x 2^EV`. `off` = Kit defaults. |
| `--warmup N` | 60 | frames rendered after the stage reports loaded, before the settle check |
| `--settle-max N` | 240 | most extra frames to wait for the image to stop changing |
| `--load-timeout S` | 900 | seconds to wait for the stage to load |
| `--hdr` | off | also save the linear HdrColor AOV as float16 `.npy`, in a second pass |

### RT and PT settings

| | RT (`--mode rt`) | PT (`--mode pt`) |
|---|---|---|
| Render mode | `RaytracedLighting`, which Isaac 6.1 resolves to RTX Real-Time 2.0 | `PathTracing` |
| Anti-aliasing | DLAA (`/rtx/post/aa/op = 4`), accumulates over subframes | |
| Samples / subframes | 32 subframes | 64 spp, 16 subframes |
| Bounces | `rtpt/maxBounces` 6, specular+transmission 8 | 8, specular+transmission 8 |
| Other | reflections, translucency (glass must be see-through), indirect diffuse, AO, sampled direct lighting on | OptiX denoiser on. Radiance cache (`/rtx/pathtracing/cached/enabled`) and light cache (`/rtx/pathtracing/lightcache/cached/enabled`) **off**: they tint the image. |

Both modes also apply these settings:

- **ecoMode off.** Otherwise RTX stops refreshing a static scene.
- **Async rendering off.**
- **Synchronous material, texture and USD loads.**
- **Motion blur off.**
- **Fractional cutout opacity on.**

Before capture, the script renders `--warmup` frames. It then steps until two consecutive frames differ by less than
1% and are not black. This waits for shaders, remote MDL/textures and auto-exposure to settle.

Two Isaac 6.1 quirks are handled in the script:

- A render product created while already in PathTracing never accumulates, so its output is all black. The script
  creates the product in RT and then switches to PT.
- Attaching HdrColor to the same product makes Isaac return the LdrColor buffer without tonemapping. HDR therefore
  gets its own render product and pass.

`render_still.json` records each image's timings: first frame, warm-up and settle, capture and total. It also records
the effective RTX settings.

### Bench stills

The settings below gave good 4K stills of the empty bench (rendered on 2026-11-11, before the public release, in the office
room the bench stood in then; the stills are not in the repository).

| Setting | RT | PT |
|---|---|---|
| Renderer | RTX Real-Time 2.0, 32 accumulated subframes, DLAA | path tracing, 64 spp, 8 bounces, OptiX denoiser |
| Exposure | `--exposure auto` | `--exposure auto` |
| Tonemapper | op 6 (`--setting /rtx/post/tonemap/op=6`) | op 6 |

Reproduce one camera (one camera per process for PT at 4K: a 4K PT run peaks at about 17 GB of GPU memory):

```bash
RENDER_HOST=<gpu-host> scenes/tools/render_remote.sh -o renders/stills -m 18000 -- \
    --stage scenes/bench/openyam_bench.usda --camera /World/Cameras/hero_wide --mode pt --spp 64 --subframes 32 \
    --width 3840 --height 2160 --exposure auto --setting /rtx/post/tonemap/op=6 [--variant /World/Room:lighting=evening]
```

The studio room on `/World/Room` has two lighting variants, `day` (default) and `evening`
([Scenes](../reference/scenes.md#the-studio-room)).

The cameras are `/World/Cameras/{hero_front,hero_side,hero_wide,hero_low,hero_top,room_overview}`
([Scenes](../reference/scenes.md)). `hero_top` is broken as generated (a degenerate straight-down look-at); do not
render from it ([Scenes, Limitations](../reference/scenes.md#limitations)).

Dome and rect light intensity equals the surface radiance. A DistantLight of intensity I gives normal irradiance
pi x I. So if intensities are read as nits, irradiance comes out in lux.

## Pour video frames (`render_cache.py`)

[`sim/fluids/render_cache.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/render_cache.py)
replays a bake cache and runs no physics. It rebuilds the static scene with the same builder as the bake, then for
each frame:

1. Sets the vessel poses, every arm link pose and the water isosurface mesh, or the ball positions for a ball bake.
2. Poses the camera.
3. Renders one PNG.

The commands for the three videos are in `sim/README.md` (Reproduce).

| Option | Default | Meaning |
|---|---|---|
| `--cache DIR` | required | bake cache (`manifest.json` + `frames/`) |
| `--out DIR` | | output dir for a single shot (`--shots` carries its own) |
| `--res WxH` | 1920x1080 | resolution |
| `--mode rt\|pt` | `rt` | RT = fast preview, PT = final |
| `--spp N` | 64 | PT samples per subframe. The videos use 16. |
| `--subframes N` | 0 = auto (pt 2, rt 8) | `rt_subframes` per frame. The videos use 1. |
| `--max_bounces N` | 24 | PT bounces, also used for specular and transmission. The videos use 12. |
| `--cam NAME` | `proof` | camera program, or `wrist:left` / `wrist:right` |
| `--start` / `--end` / `--step` | 0 / -1 / 1 | frame range of a single shot |
| `--shots JSON` | | list of `{cam, start, end, step, out, rig, dim, exposure, spp, span}`. It overrides the single-shot options. |
| `--stage USD` | studio | base stage, e.g. `scenes/bench/openyam_bench.usda`. Without it, a neutral studio with the HDRI from `--hdri` (`~/yam-pour/hdri/photo_studio_01_4k.hdr`). |
| `--offset x,y,z` | 0,0,0 | world offset of the baked pour (used for the studio-frame fluid proof) |
| `--variant PRIM:SET=VAL`, `--hide PRIM` | | stage variant selection, prims to hide (repeatable) |
| `--look` | from the cache | liquid look: `water`, `blue`, `amber` or `mercury` |
| `--iso_taubin N` | -1 = 12 for mercury, 0 otherwise | Taubin smoothing passes on the isosurface (render only). The mercury video uses 30. |
| `--arm_look d,m,r` | | override `arm_black` / `gripper_body` diffuse, metallic, roughness |
| `--rig NAME`, `--rig_override JSON` | | render-only light rig and per-light overrides |
| `--dim_stage K` | 1.0 | scale the stage's own lights |
| `--exposure EV` | Kit auto-exposure | fixed exposure: histogram off, `filmIso = 100 x 2^EV` |
| `--fstop`, `--focus_scale` | | depth-of-field overrides. The camera programs use f-stop 0 (no DoF). |
| `--sync` | `update` | `update` = extra `app.update()` after authoring a frame. `async_off` deadlocks in 6.1. |
| `--pre_updates N` | 3 | how many sync updates (rendered at 1 spp) |
| `--skip_existing` | off | skip frames whose PNG exists (resume) |

### Render settings

| | Value |
|---|---|
| All modes | `/rtx/post/aa/op = 3`, `/rtx/translucency/maxRefractionBounces = 14`, `/rtx/post/tonemap/op = 6`, sampled direct lighting on, fractional cutout opacity on |
| PT | `PathTracing`, `spp = totalSpp = --spp`, `maxBounces = maxSpecularAndTransmissionBounces = --max_bounces`, OptiX denoiser on, radiance cache off, light cache off, `clampSpp = 0` |
| RT | `RaytracedLighting` |
| Camera | 36 mm horizontal aperture, clipping 0.01-100 m. Wrist shots use the asset's `cam_wrist` pose and horizontal FOV with the near clip at 0.03 m, so the camera's own lens barrel does not show. |

Frame sync and warm-up:

- **Sync.** After authoring a frame, the renderer drops the PT sample count to 1, calls `app.update()`
  `--pre_updates` times (3 by default), restores the sample count and then renders. Without this, the Replicator
  annotator returns the previous frame's image. Mesh points reach the renderer after 1 update, xforms after 2 or more.
- **Warm-up.** Before frame 0, the renderer steps until the annotator returns a full-size image, for up to 1200 s.
  On a fresh box the RTX shader cache compiles for minutes, and it prints `WARMUP waiting` meanwhile. Per frame it
  retries an empty buffer for up to 900 s, then exits with code 3.
- **Between shots.** Changing the rig, dim or exposure is followed by 2 updates so the light edits take effect.

### Looks, rigs and cameras

Liquid looks (`LIQUID_LOOKS` in
[`sim/fluids/usdbuild.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/usdbuild.py)). The
glass is OmniGlass at IOR 1.52.

| Look | Material | IOR | Colour | Depth |
|---|---|---|---|---|
| `water` | OmniGlass | 1.333 | (0.82, 0.93, 0.975) | 0.15 m |
| `blue` (LIQUID video) | OmniGlass | 1.333 | (0.10, 0.42, 0.95) | 0.02 m |
| `amber` | OmniGlass | 1.34 | (0.98, 0.42, 0.04) | 0.02 m |
| `mercury` | OmniPBR, metallic 1, roughness 0.03, no transmission | | 0.78 grey | |
| steel balls | OmniPBR, metallic 1, roughness 0.06, drawn with a PointInstancer | | (0.78, 0.79, 0.80) | |

The colour is the transmission colour reached after `depth` metres of liquid.

Light rigs
([`sim/fluids/lightrig.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/lightrig.py)) are
render-only RectLights added on top of the stage. Rim, back and strip lights are invisible to camera rays
(`visibleInPrimaryRay = False`).

| Rig | Used for |
|---|---|
| `wide2` | the wides in all three videos: key and fill softboxes plus three back lights |
| `pour2` | liquid close-up and wrist shot: key, fill, one rim, back lights, warm bounce, all clear of the black arm links |
| `metal5` | mercury and ball close-ups: dark field. A 250-unit key, thin very bright strips, horizon and cards that only show as reflections, and back lights. Used with the stage dimmed to 5%. |
| `hero`, `pour`, `metal`, `metal2`, `metal3`, `metal4` | earlier iterations, kept in the file |

Camera programs
([`sim/fluids/cameras.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/cameras.py)) are
functions of time and frame index. They move slowly, with no cuts inside a program:

| Program | Shot |
|---|---|
| `estab_wide` | establishing wide, slow push in on the bench and the room |
| `grasp_med` | medium on the right arm reaching and lifting the pitcher |
| `pour_hero` | locked side-on close-up at the tumbler held in the air |
| `pour_hero_table` | same, 5.35 cm lower, for a tumbler on the table |
| `pour_hg_high`, `pour_hg_mid` | looking down into the tumbler (mercury and balls) |
| `return_wide` | wide from the front-left on the return |
| `front3q` | continuous front three-quarter dolly (the `pour4` preview) |
| `proof`, `proof_close` | fluid proof (studio frame) |
| `bench_wide`, `rear_wide`, `bench_side`, `pour_close`, `top_debug`, `front_debug` | other bench views and framing checks |
| `wrist:left`, `wrist:right` | the arm asset's own wrist camera |

Cost at 4K on an RTX PRO 4500 with the video settings: close-ups take 13-16 s per frame and wides take 9-12 s.

## Encoding (`encode_cut.py`)

[`sim/fluids/encode_cut.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/encode_cut.py) needs
only Python and ffmpeg:

```bash
python sim/fluids/encode_cut.py --frames ~/yam-pour/frames/final_liquid --cut cut.json --out liquid_4k.mp4 \
    --caption "line 1" --caption "line 2" [--font Inter-Regular.ttf] [--proxy liquid_1080p.mp4]
```

- **Cut.** `--cut` is a file or inline JSON: `[{"shot", "start", "end", "step"}]` in edit order (`step` defaults to
  2). The script symlinks `<frames>/<shot>/<NNNNN>.png` into one sequence and stops with `missing frames` if any is
  absent.
- **Frame rate.** Output is 30 fps (`--fps`), which is every second frame of the 60 fps bake, in real time.
- **4K master.** libx264, preset slow, CRF 16 (`--crf`), yuv420p, High profile level 5.1, `+faststart`.
- **1080p proxy** (`--proxy`). Lanczos-scaled to 1920x1080, libx264 preset slow, CRF 20.
- **Captions.** One `--caption` per line, bottom-left, in white Inter (`--font`, default
  `~/yam-pour/fonts/Inter-Medium.ttf`). Font size is 2.0% of the frame height, with a soft shadow, and the captions
  fade in over 0.6 s. A neutral black gradient behind them covers the bottom 32% of the frame. There is no box.
- **Caption text.** Text goes to ffmpeg through `textfile=`, so no filtergraph escaping is needed. ffmpeg 6.1
  drawtext drops one trailing glyph per extra UTF-8 byte, so the script pads each line with that many spaces.

## Where outputs go

| Output | Where | In git? |
|---|---|---|
| Bake caches | box `~/yam-pour/cache/<bake>/` | no |
| Rendered video frames (4K PNG) | box `~/yam-pour/frames/<video>/<shot>/` | no |
| 4K video masters and 1080p proxies | box `~/yam-pour/out/` | no |
| Still job dirs | box `~/openyam-bench-yw/render-jobs/<job>/`, pulled to `-o DIR` by `render_remote.sh` | no |

This docs site uses only web-sized JPEG copies under `docs/media/` (1600 px wide, about 100-200 KB). Never copy 4K
PNGs or videos into `docs/`.

## Source files

- [`scenes/tools/render_still.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/scenes/tools/render_still.py)
- [`scenes/tools/render_remote.sh`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/scenes/tools/render_remote.sh)
- [`scenes/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/scenes/README.md)
- [`sim/fluids/render_cache.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/render_cache.py)
- [`sim/fluids/lightrig.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/lightrig.py)
- [`sim/fluids/cameras.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/cameras.py)
- [`sim/fluids/usdbuild.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/usdbuild.py)
- [`sim/fluids/encode_cut.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/sim/fluids/encode_cut.py)
- [`assets/openyam/tools/looks.py`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/openyam/tools/looks.py)
