# orb/ validation evidence

Re-run on **merged Orb main `986cc67`** (couplet-physical-ai/orb PR #33: mimic joints, MuJoCo contact
excludes for jointed link pairs, usd-core on linux aarch64), kit generated from twin v2
(openyam-bench `2ddb69c` URDF + specs), layout = the composed stage (lift 0.842 m, table 0.75 m).

| File | What it shows |
| --- | --- |
| `apply.txt` | `orb plan` (no drift) + `orb apply --seam all` (mujoco, isaac, glb, usd, minecraft, step, emu) for both projects, and the count of joint-limit attributes in the MuJoCo / Isaac / USD output: **0** everywhere (CONTRACT: no limits) |
| `bench-wave-mujoco.mp4`, `mujoco-wave-grid.png` | openyam-bimanual-bench `wave` timeline (all 14 joints + both grippers) in MuJoCo (`orb run mujoco --video`) |
| `bench-wave-isaac.mp4`, `isaac-wave-grid.png` | the same timeline rendered by Isaac Sim RTX on a GPU box (`orb run isaac --video`) |
| `bracket-frame-with-handles-mujoco.png` | the `bracket = "frame_with_handles"` variant (staggered arms at (0.09, 0.216) / (-0.09, -0.215), 0.05 m above the lift top) in MuJoCo |
| `*.mp4.orb.json` | Orb's video provenance (project, includes, timeline) |

Reproduce: see `../README.md` → Validate. The physics drive checks (MuJoCo 0.0185 rad and Isaac Sim
0.0471 rad worst mean tracking error) ran on a scene that is not published; rerun `tools/drive_check_mujoco.py` /
`tools/drive_check_isaac.sh` on `openyam-bimanual-bench` to reproduce them.
