# Cameras

The kit has three Anvil 60 FPS camera modules: one on each wrist and one on the bracket pole looking down at the
workspace. This page covers the module, its lenses and approximate intrinsics, where each camera is mounted, the real
topics versus the twin, and how the twin renders cameras.

## The module

| Property | Value | Confidence |
|---|---|---|
| Product | Anvil 60 FPS camera module (`ACC-CAM60`) | official |
| Sensor | Sony IMX678, type 1/1.8 (8.86 mm diagonal), 2.0 um pixels, 3856 x 2176 active | official (Sony flyer) |
| Modes | 1920x1080 at 60 fps, 1280x720 at 60 fps (recommended), 640x480 at 60 fps, 3840x2160 at 30 fps | official |
| Encoding | MJPEG (recommended) or YUV422 | official |
| Interface | Screw-lock USB 2.0, UVC. The Devbox has a 4-port USB 3 camera card | official |
| Mass | 0.15 kg (docs; shop shipping weight 0.10 kg) | official |
| Housing | 36.0 x 36.0 x 17.5 mm aluminium, M12 lens-holder boss (OD 18.0, bore 11.5, protrudes 6.0 mm) | derived-from-official-CAD |
| Lens beyond the holder | about 10 mm +-5, depends on the lens | measured-from-photo |
| Depth | None: RGB only | inferred (the spec lists no depth) |

Since Anvil stack v1.1.7 the default frame rate is 60 fps; since v1.2.3 camera settings live in the Devbox web app
instead of `.env.config` ([The real robot's interface](../../anvil-interface.md)).

## Lenses

The camera-module packing list ships the module "without lens" plus three M12 lenses. Anvil does not say which lens is
fitted in the kit. Assembled product photos show a short black domed lens, which fits the fisheye or pseudo-fisheye
(inferred). **The twin uses the standard lens** until the delivered cameras are checked.

| Lens | dFOV / hFOV / vFOV (deg, official) | Projection model used | Focal length on the sensor |
|---|---|---|---|
| Fisheye | 186 / 149 / 88 | equidistant (r = f * theta) | 2.83 mm |
| Pseudo-fisheye | 151 / 133 / 78 | equidistant | 3.28 mm |
| Standard | 92 / 82 / 57 | pinhole | 4.22 mm |

## Intrinsics (inferred)

From [specs/research/intrinsics.json](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/research/intrinsics.json),
computed from the docs FOVs and the Sony pixel pitch. Assumptions: 16:9 modes use the full sensor, scaled; 640x480 is a
4:3 centre crop with the same vertical FOV; the principal point is the ideal image centre (real modules are typically
20-40 px off); square pixels (fx = fy). f is the mean of the values implied by the three FOVs; the spread column says
how well the three agree.

| Lens | 1280x720 f (px) | 1920x1080 f (px) | 640x480 f (px) | Spread |
|---|---|---|---|---|
| Fisheye | 471.1 | 706.7 | 314.1 | 8.5 % |
| Pseudo-fisheye | 545.9 | 818.8 | 363.9 | 5.2 % |
| Standard | 702.8 | 1054.2 | 468.5 | 10.4 % |

Principal points: (639.5, 359.5) at 1280x720, (959.5, 539.5) at 1920x1080, (319.5, 239.5) at 640x480. For
pinhole-only simulators use vFOV 88, 78 or 57 degrees, or render wide and remap with the equidistant model. Replace all
of this with a checkerboard calibration of the fitted lens.

## Mounting

### Wrist cameras

- Anvil's `wrist_cam` frame (SDK, official): in the `hand` frame at (0.074, 0.001, 0.009) m, rpy (-0.8255, 0, 1.5708)
  rad. The optical axis (+Z) is tilted 47.3 degrees off the hand's +Z axis, toward the fingers. In the twin this is
  `follower_{l,r}_hand/cam_wrist_optical` (ROS optical convention: +Z forward, +X right, +Y down).
- Mount (Anvil's `camera.stp`, CERN-OHL-S-2.0): a 2 mm plate (diameter 56.96 mm) sandwiched between the J6 flange and
  the gripper, with a strip bent 45 degrees toward the fingers carrying the housing. In the CAD the optical axis is
  tilted 45.07 degrees and crosses the gripper axis about 138 mm from the gripper's wrist face, in the fingertip region.
  The CAD placement puts the lens within about 6 mm of the SDK frame.
- The camera sits perpendicular to the finger-travel axis and looks between the fingers (product photo DSCF3808).

### Pole (top) camera

| Bracket variant | Optical frame in `world` (m) | rpy (rad) | Pitch | Confidence |
|---|---|---|---|---|
| `middle_bracket` (default) | (0.1441, 0, 0.7248) | (-2.618, 0, -1.5708) | 60 deg below horizontal, facing +X | official (Anvil SDK `pole_cam`) |
| `frame_with_handles` | (-0.035, -0.050, 0.665) | (-2.705, 0, -1.5708) | 65 deg down, +-15 | measured-from-photo |

`world` is the bench frame (bracket bottom face). On the middle bracket the camera's axis meets the arm-base plane
0.46 m in front of the arm bases. The camera mount has a pivot and arc slot, so the real pitch is adjustable; measure
it on delivery. Bracket details: [Bracket, lift base, Devbox, Quest](kit.md#bracket).

## Topics: real versus twin

| Camera | Real Devbox topic | Twin | LeRobot key |
|---|---|---|---|
| Left wrist | `/cam_wrist_l/image_raw/compressed` (inferred from Anvil's OpenARM configs) | same | `observation.images.wrist_l` |
| Right wrist | `/cam_wrist_r/image_raw/compressed` (inferred) | same | `observation.images.wrist_r` |
| Pole / top | **not public** (OpenARM uses `cam_waist` and `cam_chest`) | `/cam_top/image_raw/compressed` | `observation.images.top` |

- Real cameras publish `sensor_msgs/CompressedImage` with `format: "jpeg"`, plus `/cam_<name>/image_raw` and
  `/cam_<name>/camera_info`. They are RGB only.
- Depth exists only in the twin. The `anvil` backend switches depth off for every camera; policies meant for the real
  robot must not use it.
- Once `ros2 topic list | grep cam_` on the Devbox shows the top camera's name, set `OPENYAM_TOP_CAMERA=<name>`: the
  camera name, topic and dataset key follow
  ([openyam_bench/description.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/description.py)).

## Cameras in the twin

| Setting | Value | Where |
|---|---|---|
| Default resolution | 640 x 480 RGB (`IsaacBackend(width=, height=)` overrides it for bench cameras) | `CameraDescription` in `openyam_bench/description.py` |
| Default fps | 60 | same |
| Default FOV | 82 deg horizontal, rectilinear (the standard lens) | same |
| Intrinsics | square pixels from `hfov_deg`, or explicit `fx`, `fy`, `cx`, `cy` | `CameraDescription.intrinsics` |
| Depth | on (simulator extra) | same |
| Wrist camera near clip | 0.02 m | `openyam_bench/server/isaac.py` (`_WRIST_NEAR_CLIP`) |

- **Frames come from the specs.** The camera poses are read from URDFs by `openyam_bench.specs`. If the USD
  stage puts a camera more than 2 mm or 0.5 degrees away, the Isaac backend moves the prim to the spec frame and logs
  the offset.
- **Near-clip fix (commit `41dc432`).** Anvil's wrist optical frame sits inside the asset's 12 mm M12 lens-barrel
  visual. With the asset's 1 cm near plane the wrist camera rendered its own barrel as a black disc 12 mm away. A real
  sensor never sees its lens, so the backend raises the near plane of wrist cameras to 2 cm.
- **Camera module asset.** [assets/kit/usd/camera_module.usda](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/usd/camera_module.usda)
  has a `lens` variant set: `standard` (pinhole, focal length 12.053 mm on a 20.955 mm aperture, 82 deg hFOV),
  `pseudo_fisheye` and `fisheye` (pinhole focal length for the vFOV plus `OmniLensDistortionOpenCvFisheyeAPI` with
  zero distortion coefficients, which is the pure equidistant model; use 1280x720 render products). The arm assets'
  wrist cameras are separate prims set to the standard lens.
- **Known FOV mismatch.** At 16:9, an 82 degree hFOV pinhole gives a 52 degree vFOV, not the 57 degrees Anvil lists. The
  docs' three FOVs for the standard lens are not mutually consistent for a pinhole (10.4 % spread above).

### Adding a camera

In the twin you can add cameras at runtime with `bench.cameras.add(...)` (wire command `camera.add`). Mount them in
`world` or on a hand so they move with it; give intrinsics in pixels or as `hfov_deg`. They read like bench cameras
and appear in `bench.observe()` as `observation.images.<name>`:

```python
cam = bench.cameras.add("praxis_wrist", mount="follower_r_hand",
                        pose=yam.Pose.from_xyz_rpy(0, -0.06, 0.03),
                        width=416, height=260, fx=260, fy=260, cx=208, cy=130, fps=15)
```

Full signature and defaults: [Python API reference](../../api.md).

## Source files

- [specs/openyam.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/openyam.yaml) (`camera_module`, `bracket`)
- [specs/research/intrinsics.json](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/research/intrinsics.json)
- [specs/kit.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/kit.md) (section 4)
- [specs/reference/anvil_sdk_openyam_v2.yaml](https://github.com/couplet-physical-ai/openyam-bench/blob/main/specs/reference/anvil_sdk_openyam_v2.yaml)
- [assets/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/README.md)
- [assets/kit/README.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/assets/kit/README.md)
- [openyam_bench/description.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/description.py)
- [openyam_bench/server/isaac.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/isaac.py)
- [openyam_bench/server/anvil.py](https://github.com/couplet-physical-ai/openyam-bench/blob/main/openyam_bench/server/anvil.py)
- [docs/anvil-interface.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/docs/anvil-interface.md)
- [docs/api.md](https://github.com/couplet-physical-ai/openyam-bench/blob/main/docs/api.md)
