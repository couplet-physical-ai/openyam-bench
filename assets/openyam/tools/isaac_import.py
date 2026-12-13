#!/usr/bin/env python3
"""Step 1 of the USD build: run Isaac Sim 6.2's URDF importer on the generated URDFs.

Run on an Isaac box (gpu-box):
  source ~/isaaclab3/env.sh && python assets/openyam/tools/isaac_import.py --out /tmp/openyam_import
Then run tools/usd_post.py (pure pxr) to author drives, materials, cameras, variants and the
contract file names under assets/openyam/usd/.
"""
import argparse
import json
import os
import shutil
import sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--out", default="/tmp/openyam_import")
ap.add_argument("--robots", nargs="*", default=["openyam", "openyam_follower_l", "openyam_follower_r"])
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("isaacsim.asset.importer.urdf")
app.update()
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig  # noqa: E402

here = Path(__file__).resolve().parent.parent
out = Path(args.out)
if out.exists():
    shutil.rmtree(out)
out.mkdir(parents=True)
report = {}
for robot in args.robots:
    urdf = here / "urdf" / f"{robot}.urdf"
    cfg = URDFImporterConfig(urdf_path=str(urdf), usd_path=str(out / robot))
    for k, v in dict(merge_fixed_joints=False, merge_mesh=False, collision_from_visuals=False,
                     allow_self_collision=False, fix_base=True, debug_mode=False).items():
        if hasattr(cfg, k):
            setattr(cfg, k, v)
    imp = URDFImporter()
    imp.config = cfg
    path = imp.import_urdf()
    files = sorted(str(p.relative_to(out / robot)) for p in (out / robot).rglob("*") if p.is_file())
    report[robot] = dict(usd=str(path), files=files)
    print("IMPORTED", robot, path, len(files), "files", flush=True)
(out / "import_report.json").write_text(json.dumps(report, indent=1))
print(json.dumps(report, indent=1))
app.close()
