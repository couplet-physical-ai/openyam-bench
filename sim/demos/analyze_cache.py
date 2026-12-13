"""Grasp-slip / fill report for a pour bake cache (plain numpy, no Isaac needed).

python3 sim/demos/analyze_cache.py ~/yam-pour/cache/arms1
"""
import json
import os
import sys

import numpy as np


def qmat_xyzw(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def qmat_wxyz(q):
    w, x, y, z = q
    return qmat_xyzw((x, y, z, w))


def T(R, p):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, p
    return M


def main(cache, step=6):
    man = json.load(open(os.path.join(cache, "manifest.json")))
    links = man["links"]
    phases = man["phases"]
    t_grasp = {s: next((t for t, side, ph in phases if side == s and ph.startswith(("lift_",))), None) for s in ("left", "right")}
    obj = dict(right="pitcher", left="cup")
    ref = {}
    rows = []
    for f in range(0, man["n_frames"], step):
        d = np.load(os.path.join(cache, "frames", f"f_{f:05d}.npz"))
        t = float(d["t"])
        row = dict(t=round(t, 2))
        for s in ("left", "right"):
            L = d[f"{s}_links"]
            k = next(i for i, n in enumerate(links[s]) if n.endswith("link6"))
            Th = T(qmat_xyzw(L[k, 3:7]), L[k, :3])
            To = T(qmat_wxyz(d[f"{obj[s]}_quat"]), d[f"{obj[s]}_pos"])
            rel = np.linalg.inv(Th) @ To
            if t_grasp[s] is not None and t >= t_grasp[s]:
                if s not in ref:
                    ref[s] = rel
                dp = np.linalg.norm(rel[:3, 3] - ref[s][:3, 3]) * 1000
                dR = ref[s][:3, :3].T @ rel[:3, :3]
                ang = np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))
                row[f"{s}_slip_mm"] = round(dp, 2)
                row[f"{s}_slip_deg"] = round(ang, 2)
        rows.append(row)
    for r in rows:
        print(json.dumps(r))
    c = man["curve"][-1]
    print("FINAL", json.dumps(c))
    for s in ("left", "right"):
        vals = [r.get(f"{s}_slip_mm", 0) for r in rows]
        degs = [r.get(f"{s}_slip_deg", 0) for r in rows]
        print(s, "max slip mm", max(vals), "max slip deg", max(degs))


if __name__ == "__main__":
    main(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 6)
